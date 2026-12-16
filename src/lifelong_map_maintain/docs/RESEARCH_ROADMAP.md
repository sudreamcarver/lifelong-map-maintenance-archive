# 长期地图维护研究与论文实验路线图

## 1. 最终目标

从当前可运行的 C++/ROS 原型，推进到一套能够支持论文核心结论的可重复实验系统。最终应交付：

1. 冻结且有版本的数据结构、核心算法和参数；
2. 统一输入、输出、真值和评测格式；
3. 可公平运行的五种文献方法最小忠实复现；
4. 可自动生成变化和真值的 Gazebo 场景；
5. 多 seed、可恢复、可批量运行的实验框架；
6. OpenLORIS/LILocBench 和真实 TurtleBot3 结果；
7. 下游导航与长期资源实验；
8. 带置信区间、显著性和 effect size 的论文图表；
9. 可归档和复现的代码、配置、输入、结果与论文材料。

详细指标和比较协议见：

- `docs/CORE_ALGORITHM_REFERENCE.md`
- `docs/EXPERIMENTAL_VALIDATION_PLAN.md`

## 2. 总体阶段

| 阶段 | 名称             | 核心问题                   | 主要交付物                        | 进入下一阶段的门槛               |
| ---- | ---------------- | -------------------------- | --------------------------------- | -------------------------------- |
| R0   | 冻结与可复现基础 | 当前版本能否被唯一重现？   | 版本规范、manifest、固定配置      | 任意 run 可追溯到代码/参数/输入  |
| R1   | 日志与统一评测器 | 如何客观计算同一组指标？   | schema、logger、offline evaluator | 手工小样本与评测器结果一致       |
| R2   | 文献方法实现     | 与谁公平比较？             | L1–L5、统一 runner                | 所有方法通过定义测试             |
| R3   | Gazebo 真值场景  | 如何获得可控因果证据？     | scenario controller、truth logger | S0–S4、S7–S11 可确定性重放       |
| R4   | 小规模管线验证   | 实验链路是否可信？         | smoke comparison、诊断报告        | 重放一致、无标签泄漏、无指标错误 |
| R5   | 主比较实验       | 方法是否优于基线？         | 多 seed 主表、Pareto 曲线         | primary endpoints 与 CI 完整     |
| R6   | 导航与资源       | 是否有实际收益且开销可控？ | 导航 A/B、1–1000 session 曲线     | 安全、性能和资源指标完整         |
| R7   | 公开数据         | 是否跨场景泛化？           | adapters、chronological results   | 至少一个未见真实环境方向一致     |
| R8   | 真实长期运行     | 是否能在机器人上长期工作？ | 100+ sessions、A/B navigation     | 安全与恢复门槛通过               |
| R9   | 论文与发布       | 证据是否可审查复现？       | 图表、统计、artifact、论文        | 一键复现主结果或提供完整归档     |

## 3. R0：冻结与可复现基础

当前状态：R0/R1 所需的 manifest、统一日志和离线评测已经实现，并已完成受控
Gazebo 系列及 LILocBench 对比运行。本文档保留原始 R0–R9 规划，不再逐项维护
完成状态；实际实验范围以 `experiments/results/` 中的 manifest 和
`docs/EXPERIMENTAL_VALIDATION_PLAN.md` 为准。

### 3.1 任务

- 定义算法版本格式，例如 `v1.0.0`；
- 冻结当前 `types.hpp/core.hpp` 第一版公共 API；
- 将全部 `AlgorithmParameters` 暴露到统一 YAML；
- 增加配置加载后的完整参数 dump；
- 每次 run 记录 Git commit、dirty status、编译类型和主机信息；
- 为输入 rosbag/world/ground truth 计算 SHA-256；
- 固定随机 seed 并记录 Gazebo、算法和路径规划 seed；
- 禁止 final test 阶段静默改变默认参数。

### 3.2 当前目录

实际使用的布局如下；每个 run 的 manifest 位于其 `results/<run_id>/` 目录内，
不再单独设置顶层 `manifests/`、`schemas/` 或 `scripts/`。

```text
experiments/
  configs/
    formal_v1_accelerated.yaml
  results/
    <run_id>/
      manifest.yaml
      ...
  tests/
  run_*.sh
```

### 3.3 Run manifest

```yaml
run_id: S03_P_seed0001
method: proposed
algorithm_version: v1.0.0
git_commit: ...
git_dirty: false
build_type: Release
parameter_file: ...
scenario_file: ...
dataset_checksum: ...
seed: 1
start_time: ...
machine: ...
```

### 3.4 验收

- 同一 manifest 重跑两次得到一致的离散状态和 map version 序列；
- 结果目录中不存在无法确定代码或参数来源的 run；
- final test 配置设置只读副本。

## 4. R1：统一日志、真值格式和离线评测器

这是当前最高优先级。

### 4.1 Schema

定义四类稳定格式：

```text
GroundTruthMapSequence
GroundTruthChangeEvent
SessionResult
MethodOutputSnapshot
```

推荐使用 YAML 记录元数据、CSV/Parquet 记录表格、PGM/PNG+YAML 或压缩二进制记录栅格。格式必须带 schema version。

### 4.2 Session logger

每个 session 保存：

- session ID/time/quality；
- observed/candidate/semi/stable cell 数；
- addition/removal region 数；
- publish transitions 与 reference transitions；
- map version 和 delta size；
- evidence、memory、region、FSM、publication 分阶段耗时；
- RSS/CPU；
- localization/planning map snapshot 或 hash。

详细 cell 状态只在 debug run 保存。

### 4.3 Offline evaluator

实现以下模块：

```text
map_alignment
mask_generation
cell_confusion_metrics
boundary_metrics
event_matching
latency_metrics
trajectory_metrics
navigation_metrics
resource_metrics
statistical_aggregation
report_generation
```

### 4.4 测试

- 构造 5×5 人工地图，手算 TP/FP/FN、F1 和 IoU；
- 构造两个 region，验证 IoU 阈值匹配；
- 构造漏检事件，验证 latency 使用右删失；
- 构造一-cell 平移，验证 strict/tolerant mask；
- 构造多 run 数据，验证 bootstrap 层级为 scenario/seed 而不是 cell；
- evaluator 输入顺序改变时结果不变。

### 4.5 验收

- 全部人工例子的误差为零；
- evaluator 自身有单元测试和固定 golden report；
- 所有方法只能通过同一 evaluator 产生论文指标。

## 5. R2：文献方法最小忠实复现

### 5.1 实现顺序

1. L1 Arbuckle–Howard–Matarić Temporal Occupancy Grid；
2. L2 Biber–Duckett Dynamic Maps；
3. L3 Tipaldi-style Dynamic/HMM Grid；
4. L4 Safe and Robust Map Updating；
5. L5 Temporal Persistence Modeling；

### 5.2 统一接口

```cpp
class MapMaintenanceMethod {
 public:
  virtual void initialize(const OccupancyGrid&, double time) = 0;
  virtual MethodResult processSession(const EvidenceMap&, double time) = 0;
  virtual OccupancyGrid localizationMap() const = 0;
  virtual OccupancyGrid planningMap() const = 0;
  virtual MethodDiagnostics diagnostics() const = 0;
};
```

所有方法共享输入 scan、位姿、地图几何、session 边界、输出接口和统一评估器。方法内部观测更新必须保留原论文语义；若因输入条件限制采用简化实现，配置和论文中均明确记录简化边界。

### 5.3 公平调参

- 每种方法相同 validation trial 数；
- 相同输入位姿、scan、session 和地图分辨率；
- 相同可见区域和 unknown mask；
- test set 禁止调参；
- 同时报等延迟和等错误率 operating points；
- 保存每个方法完整 parameter search 记录。

### 5.4 基线定义测试

- L1 固定窗口退出后旧证据不再贡献，prototype 分类确定；
- L2 各遗忘率独立更新，不调用 P 的 episode/region/FSM；
- L3 transition/emission 概率归一化；
- L4 定位安全门关闭时地图不得改变；
- L5 稀疏观测下持续时间状态更新符合定义；
- 所有方法在相同输入上可确定重放。

### 5.5 验收

- 每个文献方法有定义测试和文献对应说明；
- 统一 runner 可以通过 `method:` 配置切换方法；
- 相同 bag 不需要修改输入代码即可运行全部方法。

## 6. R3：Gazebo 场景生成器与 Ground Truth

### 6.1 组件

```text
scenario_orchestrator
  ├── robot/path controller
  ├── object spawn/delete/move controller
  ├── pose/scan noise injector
  ├── occlusion/coverage controller
  ├── ground-truth rasterizer
  ├── event logger
  └── rosbag/run lifecycle manager
```

### 6.2 场景配置

```yaml
scenario_id: S03_persistent_addition
world: turtlebot3_world
seed: 1
reference_capture_end: 120.0
events:
  - id: wall_add_01
    polarity: ADDITION
    model: test_wall
    pose: [1.0, 2.0, 0.0]
    spawn_time: 300.0
    delete_time: null
    expected_class: persistent
robot_path: route_A
```

### 6.3 实现顺序

先实现：

- S0 静态；
- S2 transient addition；
- S3 persistent addition；
- S4 persistent removal；
- S7 单侧/少视角观测。

确认管线后补 S1、S8–S11。

### 6.4 Ground-truth rasterizer

- 使用与算法相同 origin/resolution/width/height；
- 从静态 world 和动态模型碰撞几何生成 `M_gt(t)`；
- 保存 strict mask 和一-cell tolerant mask；
- addition/removal mask 由 `M_ref_gt XOR M_gt(t)` 及极性生成；
- 人工抽查至少 20 个时间点与 Gazebo 俯视图一致。

### 6.5 验收

- 同一 seed 的 event 时间、模型位姿和真值 hash 一致；
- 不运行地图算法也能独立生成真值；
- 场景结束后自动输出完整 manifest、bag、truth 和 run status。

## 7. R4：小规模端到端验证

### 7.1 运行矩阵

```text
5 core scenarios × (L1–L5 + P) × 1 seed = 30 runs
```

### 7.2 人工检查

- 时间戳和 session 边界；
- map/scan/TF 完整；
- ground-truth event 与真实场景一致；
- method 输出坐标系和分辨率一致；
- event matching 没有错误配对；
- L1–L5 行为符合各自定义；
- P 的状态时间线符合 FSM；
- rosbag replay 与在线结果一致。

### 7.3 停止条件

任何 schema、真值、评测或基线错误都必须在 R4 修正。R4 通过前禁止运行大规模实验，避免生成不可用数据。

## 8. R5：论文主比较实验

### 8.1 第一批主实验

```text
P × 10 retained scenarios × 3 independent runs
```

文献方法主比较使用：

```text
5 core scenarios × (L1–L5 + P) × 3 independent runs = 90 runs
```

核心场景固定为 S0、S2、S3、S4、S11。S2 完整受控实验保留
1/3/10/50-session 四档，但文献比较固定使用10-session代表档。正式矩阵
以 `experiments/configs/formal_v1_accelerated.yaml` 为准。

### 8.2 输出

- addition/removal F1；
- false stable promotion；
- promotion/recovery latency；
- unchanged static corruption；
- boundary/region IoU；
- update latency/RSS/delta size；
- stability–plasticity Pareto；
- paired 95% CI。

### 8.3 决策点

| 结果                              | 后续动作                                 |
| --------------------------------- | ---------------------------------------- |
| P 在 Pareto 上优于主要文献方法    | 进入导航和资源实验                       |
| P 错误率低但延迟明显过高          | 调整 FSM/阈值，只能用 validation set     |
| region 提高精度但小物体 recall 差 | 增加尺寸分层结果，决定是否改 commit mask |
| removal FP 不满足安全要求         | 暂停主实验，修复 removal gate            |
| 结果对 seed 高敏感                | 增加 repetitions，并查定位/覆盖耦合      |

所有算法修改产生新版本，旧结果保留，不能用新版本覆盖失败 run。

## 9. R6：下游导航与资源占用

### 9.1 导航 A/B

使用相同初始位姿、goal 序列和动态事件，至少比较 frozen、表现最强的文献方法和 P。报告 goal success、collision、replan、路径长度、耗时、定位可用率和 lost events。

### 9.2 资源增长

以 1、10、100、1000 sessions 回放 L1–L5 和 P，使用 Release build、相同线程和日志等级，报告 update latency P50/P95、峰值 RSS、bytes/managed-cell、checkpoint 和 delta 大小。

### 9.3 验收

- P 的导航安全指标不得劣于 frozen；
- 资源曲线不存在非预期超线性增长；
- 所有失败场景照实归档，不追加鲁棒性或消融矩阵。

## 10. R7：公开长期数据

### 10.1 Adapter

统一输出：

```text
SessionScan[]
RegistrationResult
ground_truth_pose[]
optional ground_truth_change_mask
session metadata
```

### 10.2 顺序

1. OpenLORIS-Scene；
2. LILocBench；
3. NCLT 资源与跨季节压力测试。

### 10.3 协议

- chronological split；
- estimated pose 和 ground-truth pose 各跑一次；
- ground-truth pose 隔离地图维护误差；
- estimated pose 测端到端系统；
- 手工标注一个有代表性的变化子集；
- 未标注部分只报告定位/资源，不伪造变化真值。

### 10.4 验收

- 至少一个未见环境中，P 相对主要文献方法的改善方向与 Gazebo 一致；
- 若结果不一致，定位是传感器、位姿、参数或场景分布导致，并作为限制讨论。

## 11. R8：真实 TurtleBot3 长期运行

### 11.1 准备阶段

- 完成急停、碰撞监测和安全员流程；
- 固定场地参考地图与外部真值方案；
- 每天自动 checkpoint 和结果备份；
- 先完成 8 小时 soak test；
- 再完成 7 天 pilot，之后才开始正式 4 周实验。

### 11.2 正式协议

```text
duration: >= 4 weeks
sessions: >= 100
daily sessions: morning/noon/evening/night
controlled events: transient + persistent addition/removal
unchanged area: >= 50%
navigation goals: >= 30 per compared condition
```

### 11.3 A/B 条件

1. frozen localization + frozen planning；
2. P localization + frozen planning；
3. P localization + P planning。

路线和 goal 使用配对顺序并随机化，避免时间段和人员活动形成偏差。

### 11.4 验收

- collision 为零；
- 数据完整率达到预设值，例如 >95%；
- checkpoint/restore 经真实重启验证；
- 提供 map、localization、navigation、resource 全部指标。

## 12. R9：统计、论文与 artifact

### 12.1 统计流水线

- scenario/seed 层级 bootstrap；
- paired test；
- Holm correction；
- effect size；
- latency survival analysis；
- 自动生成 LaTeX/CSV 表和矢量图；
- 原始结果到论文数字可追踪。

### 12.2 论文材料

- 主比较表；
- 真实数据/下游表；
- stability–plasticity Pareto；
- 状态时间线；
- 长期资源曲线；
- 成功与失败地图案例；
- limitations 和 threats to validity。

### 12.3 Artifact

```text
source code
container/Dockerfile
dependency versions
method configs
scenario configs
dataset adapters
evaluation scripts
raw aggregated metrics
figure generation scripts
representative bags/checksums
reproduction instructions
```

## 13. 推荐时间安排

以下是单人开发的建议，不是硬性承诺。

| 周期        | 工作                                        |
| ----------- | ------------------------------------------- |
| 第 1 周     | R0：版本、manifest、参数 dump               |
| 第 2–3 周   | R1：schema、logger、evaluator、golden tests |
| 第 4–5 周   | R2：L1–L5 最小忠实复现和统一 runner         |
| 第 6–7 周   | R3：核心 Gazebo 场景和 truth rasterizer     |
| 第 8 周     | R4：30-run 小规模验证和修正                 |
| 第 9–10 周  | R5：90 runs 文献主比较                      |
| 第 11 周    | R6：导航 A/B 与 1–1000 session 资源测试     |
| 第 12 周    | R9：统计、论文图表、artifact                |

R7 公开数据和 R8 四周真实长期运行降为后续增强项，不阻塞当前论文主线。在 R0–R4 未通过前仍不应开始正式批量实验。

## 14. 当前状态与后续工作

R0/R1 的工程基础已经落地：

- 不可变 run manifest、Git/主机/构建元数据、配置与输入校验和；
- `session_logger.py`、`ground_truth_logger.py` 和统一离线评测器；
- `run_experiment.py` 与 `validate_run_artifacts.py` 的自动评测和完整性检查；
- 受控 S0、S2（1/3/10/50 sessions）、S3、S4 的正式多 seed 结果；
- LILocBench static/dynamics/long-term 运行与 Stefanini、CSMUL 外部比较。

当前论文主线不依赖以下未完成项，保留为后续扩展：

- L1–L5 全部文献方法的最小忠实复现与统一定义测试；
- S1、S7–S11 的完整场景矩阵；
- 下游导航 A/B、100–1000 session 资源曲线；
- 单 run HTML/Markdown 报告和统一 batch runner；
- OpenLORIS/NCLT 适配与真实长期运行。

原计划中的阶段验收门槛仍然有效：新增实验前先确认它对应哪个 claim，无法
支持或反驳 claim 的实验不进入主表。

## 15. 阶段管理规则

1. 每阶段必须有明确验收门槛；未通过不得用其结果写论文结论。
2. 核心算法、基线、真值和 evaluator 分版本管理。
3. final test 数据只运行冻结配置；调参只能使用 training/validation。
4. 失败 run 不删除，必须记录失败原因。
5. 人工排除数据必须在看方法结果前定义规则。
6. 论文中的每个数字必须能追溯到 manifest 和原始结果。
7. 新增实验前先确认它对应哪个 claim；无法支持或反驳 claim 的实验降低优先级。
8. 单元测试证明实现正确，基线比较证明相对性能，真实长期运行证明外部有效性；三者不能互相替代。
