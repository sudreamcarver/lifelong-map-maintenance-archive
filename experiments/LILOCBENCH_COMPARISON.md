# 按 bag 分开运行

外部方法的两个独立入口（各启动三个容器，只运行一个 bag）：

```bash
bash experiments/run_lilocbench_stefanini_static_0_parallel.sh
bash experiments/run_lilocbench_stefanini_dynamics_0_parallel.sh
```

本方法也提供对应的 `run_lilocbench_proposed_static_0_parallel.sh` 和
`run_lilocbench_proposed_dynamics_0_parallel.sh`，已有结果时无需重跑。
容器名包含序列名，两个入口可独立运行。旧 comparison 入口现在必须显式
传入 static_0 或 dynamics_0，不再自动连续运行两个包。

建议分别执行两条命令，避免六个容器同时竞争资源。默认播放速度 0.25、
采样周期 5 秒，使用原始 ROS 时间。可通过 IMAGE、BATCH、PLAYBACK_RATE、
SESSION_DURATION、RUN_TIMEOUT（每 bag 墙钟秒数，默认 14400）覆盖。
两种方法必须使用相同的回放和采样参数。BATCH 只能包含英文字母、数字、下划线。
里程计默认 `/dingo_velocity_controller/odom`，已从两个 bag 的连接记录核对，
可用 ODOM_TOPIC 覆盖。

方法入口：`lilocbench_proposed_comparison.launch` 和
`lilocbench_stefanini_comparison.launch`，参数 sequence 取 static_0 或 dynamics_0。
两者共享参考地图、固定地图 AMCL、前激光、TF 过滤和各序列初始位姿。
本方法使用 default.yaml；外部方法使用 stefanini_original.yaml，未使用 TB3 的
180 deg/s 运动门控适配，也不根据结果调整参数。
外部方法持续按自身扫描触发逻辑工作，5 秒仅用于采样输出，不改变其算法。
三个外部地图接口是同一 processed_map 的别名，不能解释为它实现了分层发布。

结果：`experiments/results/<batch>_<method>_<sequence>_seed000N/`。
保留 manifest（bag、参考图、配置和 launch 校验值）、有效 ROS 参数、完整日志、
Session 快照、离线评测报告和 comparison_status.json。外部方法额外保留原生
扫描处理诊断；无处理扫描、缺失快照、异常退出或评测失败会导致 worker 失败。
本脚本的完成检查不等同于已有正式实验的完整 integrity checker。
容器保留供 podman logs 检查，已有容器名和结果目录均拒绝覆盖。
启动前需在镜像中具备依赖，并将当前代码编译到工作区 devel。

已完成临时工作区的 Release 编译与三个隔离容器的短时回放检查，未启动正式实验。
本方法对两个序列前40秒各重复三次；外部方法另检查前150秒，确认原始
运动保护结束后能够处理扫描。前40秒无处理记录不能解释为成功过滤动态变化。现有初始位姿与雷达外参来自仓库中
已记录的配置，正式运行后仍需检查 AMCL 对齐、扫描处理数和完整回放覆盖。
论文是否能主张抑制地图污染，应由新增结果决定：同时报告静态修改、动态修改、
边界内外差异及地图空间分布；不能直接将所有参考差异当作错误变化。
