# 当前地图统一实验管线

## 1. 数据流

```text
temporal_object_controller
  └─ /experiment/ground_truth_event
       └─ ground_truth_logger
            ├─ ground_truth/ground_truth.json
            ├─ ground_truth/events.jsonl
            └─ ground_truth/reference_map.json.gz

lifelong_map_update
  ├─ session_result
  ├─ semantic_delta
  ├─ planning_map
  ├─ localization_map
  └─ reference_map
       └─ session_logger
            ├─ session_log/sessions.jsonl
            ├─ session_log/algorithm_deltas.jsonl
            └─ session_log/snapshots/*.json.gz

上述两类归档
  └─ offline_evaluator
       ├─ unified_session_metrics.csv
       ├─ unified_report.json
       └─ integrity_report.json
```

真值和 Session Logger 只订阅话题，不向算法反馈任何数据，避免标签泄漏。
离线评估器不需要 ROS master，可对不同方法的归档运行相同计算。

## 2. 自动真值

动态物体控制器在 Gazebo 服务成功后发布实际的生成/删除时间、位姿和
尺寸。真值记录器使用 `/map` 的实际几何参数将物体 footprint 自动栅格化，
同时保存完整 footprint 和二维激光可观测边界。删除事件会关闭同名物体的
时间区间。

第一版支持确定性的矩形 addition/delete 事件。后续门、墙体和 removal
场景继续使用同一事件格式扩展。

## 3. Session Logger

每个 session 保存：

- run/scenario/method/session 身份和起止时间；
- scan 数、实际观测/遮挡栅格数、质量、地图版本和更新时间；
- addition/removal 候选栅格数与 region 数；
- 七种 publish state 的栅格数；
- 本 session 状态转换计数与原始 semantic delta；
- planning/localization/reference 三张地图的压缩快照和 SHA-256；
- 算法进程与 logger 进程 RSS。

地图快照采用 gzip JSON，保留 OccupancyGrid 的原始 `int8` 数据，避免
PGM 阈值化造成离线指标不可逆。

三张地图由算法节点使用 session 结束时间统一打戳。Logger 只接受与
session 时间相差不超过 0.05 秒的快照；在2秒内仍无法配对会明确报错，
不会静默使用旧地图。离线评估器会再次执行同样的时间戳检查，旧快照或
错位快照会使评估直接失败。

## 4. 运行

手动启动当前临时方块场景：

```bash
roslaunch lifelong_map_maintain tb3_transient_box_test.launch \
  run_id:=pipeline_box_seed0001 \
  box_spawn_after:=30.0 \
  box_lifetime:=120.0
```

实验结束后：

```bash
python3 src/lifelong_map_maintain/scripts/offline_evaluator.py \
  --result-dir experiments/results/pipeline_box_seed0001 \
  --boundary-tolerance-cells 1
```

推荐使用统一 wrapper。它创建 manifest、捕获有效参数，并在 ROS 退出后
自动运行离线评估器：

```bash
python3 src/lifelong_map_maintain/scripts/run_experiment.py \
  --run-id pipeline_box_seed0001 \
  --method proposed \
  --scenario S02_transient_box \
  --seed 1 \
  --config src/lifelong_map_maintain/config/fast_demo.yaml \
  --launch-file tb3_transient_box_test.launch \
  --launch-arg box_spawn_after:=30.0 \
  --launch-arg box_lifetime:=120.0
```

run ID 不允许覆盖。重复实验必须使用新 run ID。

## 5. 完整性门禁

统一 wrapper 在离线评估后自动运行：

```bash
python3 src/lifelong_map_maintain/scripts/validate_run_artifacts.py \
  --run-dir experiments/results/pipeline_box_seed0001
```

检查内容包括 manifest/config checksum、身份一致性、真值区间、session
连续性、三张快照的存在性/几何/时间戳/hash、delta归属、状态转换汇总、
map version单调性、报告和CSV行数。结果写入 `integrity_report.json`：

- `PASS`：无错误、无警告；
- `WARN`：数据一致，但存在 dirty Git 等可复现性警告；
- `FAIL`：归档缺失、错位、损坏或身份不一致。

默认警告不会使开发实验失败；正式论文实验使用
`run_experiment.py --strict-integrity`，任何警告也返回非零退出码。

## 6. B0 冻结地图基线

B0 始终把初始参考地图作为 localization/planning map 发布，不吸收任何
动态观测，也不产生 semantic delta 或新地图版本。它与提出方法使用相同
的 session 时钟、输出话题、Session Logger、自动真值和离线评估器。
因此其结果可直接量化“不做长期地图维护”时的动态障碍漏检能力，同时也是
静态场景零地图漂移的下界。

静态场景：

```bash
python3 src/lifelong_map_maintain/scripts/run_experiment.py \
  --run-id B0_static_seed0001 \
  --method frozen \
  --scenario S00_static \
  --seed 1 \
  --config src/lifelong_map_maintain/config/fast_demo.yaml \
  --launch-file tb3_temporal_test.launch \
  --launch-arg run_proposed:=false \
  --launch-arg run_baseline:=true \
  --launch-arg baseline_mode:=frozen \
  --launch-arg run_navigation:=true \
  --launch-arg run_test_box:=false \
  --launch-arg run_evaluator:=false
```

临时方块完整生命周期：

```bash
python3 src/lifelong_map_maintain/scripts/run_experiment.py \
  --run-id B0_transient_seed0001 \
  --method frozen \
  --scenario S10_transient_box \
  --seed 1 \
  --config src/lifelong_map_maintain/config/fast_demo.yaml \
  --launch-file tb3_transient_box_test.launch \
  --launch-arg run_proposed:=false \
  --launch-arg run_baseline:=true \
  --launch-arg baseline_mode:=frozen \
  --launch-arg box_spawn_after:=30.0 \
  --launch-arg box_lifetime:=120.0
```

`run_proposed` 与 `run_baseline` 必须恰好启用一个；同时启用会造成同名节点
冲突，同时关闭则没有地图方法节点。正式对比时应复用同一场景、巡检轨迹、
随机种子和持续时间，只改变方法及 run ID。

## 7. 指标

`unified_session_metrics.csv` 同时输出：

- strict TP/FP/FN、Precision、Recall、F1、IoU；
- 一格容差下的同类指标；
- 全局和排除参考墙边容差后的有效误检；
- addition/removal 面积、地图版本、delta 数和更新时间。

`unified_report.json` 输出每个事件的检测延迟、恢复延迟、右删失标记、
最大召回率及跨 session 汇总。没有达到检测或恢复条件的事件不会被写成
零延迟，而是使用 `null + right_censored=true`。
