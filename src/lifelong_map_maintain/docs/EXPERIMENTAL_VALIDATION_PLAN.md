# 多时间尺度长期地图维护：完整实验验证方案

> 本文档的首要目的，是以尽量短的实现路线，为论文提供可重复、可比较、具有统计意义的证据。正式实验只保留完整受控变化、文献方法对比、下游导航和长期资源四部分；鲁棒性矩阵与消融实验不再执行。

## 0. 论文证据链与主实验

### 0.1 论文的核心主张

论文不应笼统声称“地图维护效果好”，而应提出并分别验证以下主张：

| Claim | 论文主张 | 关键对照 | 主要证据 | 若结果不成立应如何表述 |
|---|---|---|---|---|
| C1 | 完整方法在暂态到结构变化间取得更好的 stability–plasticity trade-off | L1–L5 | static corruption–promotion latency Pareto、event F1 | 若只在部分持续时间有效，应限制适用时间范围 |
| C2 | 完整方法能完成 addition/removal 的检测、晋升、否定和恢复闭环 | L1–L5 | false promotion、persistent recall、recovery latency、oscillation | 若延迟过高，只能声称更保守，不能声称全面更优 |
| C3 | 完整方法在未访问和不完整覆盖场景中保持较低伪变化 | L1–L5 在 S7/S10 的结果 | removal FP、unchanged corruption | 只报告受控场景结论，不外推到未测试噪声范围 |
| C4 | 完整方法输出的变化区域具有较好的空间完整性 | L1–L5 | region IoU、boundary distance、fragmentation、static corruption | 若小物体 recall 下降，必须报告代价 |
| C5 | 双地图发布改善定位与导航 | frozen、单地图更新、分层地图 | ATE/lost rate、goal success、collision/stale blockage | 地图精度提高但下游无收益时，不声称系统收益 |
| C6 | 固定 cell memory + sparse delta 支持长期在线运行 | B1/B2/B5、不同 session 数 | runtime、RSS、bytes/cell、delta growth | 若 delta 线性增长，需说明 checkpoint/压缩策略 |

### 0.2 论文主文保留的四组实验

| 主实验 | 数据 | 比较方法 | 回答的问题 | 推荐图表 |
|---|---|---|---|---|
| E1 Controlled Change Recognition | Gazebo S0–S4、S7–S11 | P | 完整方案能否处理全部保留的受控变化和恢复闭环？ | event 表、状态时间线 |
| E2 Literature Method Comparison | S0–S4、S7–S11 | L1–L5、P | 相对已有论文方法是否有更好的识别–延迟折中？ | 主表、Pareto 曲线 |
| E3 Downstream Navigation | Gazebo + TurtleBot3 navigation | frozen、代表性文献方法、P | 地图维护是否真正改善定位和规划？ | ATE/lost/goal/collision 表 |
| E4 Resource & Scalability | 1、10、100、1000 sessions | L1–L5、P | 时间、内存和存储开销是否支持长期运行？ | 资源增长曲线 |

公开数据和真实长期运行可作为后续增强，但不再阻塞当前论文主实验。鲁棒性网格、A1–A12 消融和大规模参数敏感性从执行计划删除；论文因此只主张完整系统相对文献方法的整体效果，不单独宣称每个内部组件的因果贡献。

### 0.3 Primary endpoints

为避免从大量指标中选择性报告，运行最终测试前冻结以下主指标：

1. `persistent event macro-F1`：addition/removal 的宏平均；
2. `false stable promotion rate`：transient 被错误提交的比例；
3. `median stable promotion latency`，漏检按右删失处理；
4. `unchanged-static corruption rate`；
5. `localization availability` 和 `lost events/km`；
6. `navigation success rate` 和 `collision count`；
7. `session update latency P95` 与 `bytes/managed-cell`。

其他指标是 secondary endpoints，用于解释主结果，不应替代失败的主指标。

## 1. 验证目标

本方案不以“某一次运行看起来地图更干净”为结论，而验证以下可证伪命题：

| 编号 | 研究命题 | 必须回答的问题 |
|---|---|---|
| H1 | 完整方法能过滤短期动态 | 行人等秒级动态是否更少污染长期地图？ |
| H2 | 完整方法取得良好稳定—适应折中 | 是否能快速适应真实变化并保留长期静态结构？ |
| H3 | addition/removal 闭环可靠 | 新增和移除是否都能可靠晋升、否定和恢复？ |
| H4 | 不完整观测下仍安全 | 未访问和低覆盖是否会被误当作变化？ |
| H5 | 输出区域空间完整 | 是否减少椒盐变化、边界破碎和小区域误提交？ |
| H6 | 地图分层提高下游性能 | localization map 是否更稳定，planning map 是否更及时？ |
| H7 | 版本事务可靠 | 失败、回滚、重基和恢复是否保持状态一致？ |
| H8 | 方法可长期在线运行 | 时间、内存和版本存储是否随运行时间保持有界？ |

只有同时给出地图、事件、定位、导航、系统和可靠性结果，才能声称方法适合长期运行。

## 2. 文献依据与比较对象

### 2.1 相关方法

1. Biber 与 Duckett 的 Dynamic Maps 用多个遗忘速度同时保存环境，是本方案“多时间尺度必要性”的直接基线。论文报告其目标是解决长期适应中的 stability–plasticity dilemma：<https://roboticsproceedings.org/rss01/p03.pdf>。
2. Tipaldi、Meyer-Delius 与 Burgard 使用概率动态模型/HMM 管理变化环境中的长期定位，是“动态概率地图”的强基线：<https://doi.org/10.1177/0278364913502830>。
3. Safe and Robust Map Updating 强调姿态不确定性、临时动态和丢失恢复，并同时报告地图质量、定位和恢复性能。本方案据此设置 pose corruption、lost/relocalization 和安全更新实验：<https://pmc.ncbi.nlm.nih.gov/articles/PMC10346461/>。

### 2.2 公开数据

| 数据集 | 用途 | 优点 | 局限 |
|---|---|---|---|
| OpenLORIS-Scene | 多 session 室内长期定位与地图稳定性 | 同一场景多次采集、真实人类活动变化、2D LiDAR、里程计和全局轨迹真值 | 没有逐时刻 occupancy change 标签，需要人工/半自动标注子集 |
| LILocBench | 大幅静态/动态变化下的长期定位 | 室内办公室、2D LiDAR、RGB-D、里程计、统一全局坐标真值 | 主要评定位，地图变化真值需补标 |
| NCLT | 月/季节尺度压力测试 | 27 sessions、15 个月、147.4 km、LiDAR、里程计和定位真值 | 室外且传感器配置不同，主要用于泛化与资源压力，不作为唯一地图精度结论 |

数据集入口：

- OpenLORIS-Scene：<https://lifelong-robotic-vision.github.io/dataset/scene.html>
- LILocBench：<https://www.ipb.uni-bonn.de/html/projects/localization_benchmark/>
- NCLT：<https://robots.engin.umich.edu/nclt/index.html>

## 3. 待比较的文献方法

所有方法必须使用相同 scan、位姿输入、地图分辨率、session 划分、可见区域和计算平台。禁止为本方法使用真值位姿、却为基线使用估计位姿。

| ID | 方法 | 文献定位 |
|---|---|---|
| L1 | Temporal Occupancy Grid (TOG) | Arbuckle、Howard、Matarić：多固定时间窗和原型分类 |
| L2 | Dynamic Maps | Biber、Duckett：多遗忘率动态记忆 |
| L3 | Dynamic/HMM Grid | Tipaldi 等：cell 二状态 HMM；只复现地图状态模型 |
| L4 | Safe and Robust Map Updating | Stefanini 等：beam 差异分类和定位安全门 |
| L5 | Temporal Persistence Modeling | 基于占据/空闲持续性的稀疏长期预测 |
| P | Proposed Full | 当前完整方案 |

Frozen Map 只保留在导航 A/B 中作为“不维护地图”的工程参照，不占用地图识别主表的方法名额。L1–L5 采用最小忠实复现；无法复现原论文完整定位器时必须明确标注复现边界，不能把 inspired 版本写成原论文完整实现。

### 3.1 基线的可复现实现约束

| 方法 | 最小忠实复现语义 | 需要调节的参数 |
|---|---|---|
| L1 | 多固定时间窗口 occupancy 向量；最近原型分类 | 窗口长度、prototype、阈值 |
| L2 | 多个不同遗忘率的 cell memory；不加入 P 的 episode/region/FSM | 遗忘率、稳健汇总阈值 |
| L3 | 每 cell FREE/OCCUPIED HMM，转移与发射概率归一化 | transition/emission probabilities |
| L4 | scan/map beam 差异分类；定位异常时暂停更新 | 差异距离、异常 beam 阈值 |
| L5 | 每 cell 占据/空闲持续时间模型 | persistence distribution、判定阈值 |

公平性要求：

- 各文献方法保留论文定义的更新规则，但共享原始 scan、输入位姿、地图几何、session 边界和真值；
- 所有方法具有相同的参数优化预算，例如每种方法最多 50 组 validation trials；
- 每种方法在 validation set 上选择自己的最佳参数，不能只调 P；
- 计算资源指标必须使用 release build、相同线程数和相同日志等级；
- 不允许根据 test ground truth 手工修正任何方法的输出；
- 基线代码、commit、配置和运行命令与论文结果一起归档。

### 3.2 两类比较必须同时报告

**等延迟比较：** 调节方法使 persistent promotion latency 接近，再比较 false promotion/static corruption。

**等错误率比较：** 调节方法使 false promotion 接近，再比较 persistent recall/promotion latency。

这样可以防止 P 仅通过更保守的阈值获得更低错误率，却把适应速度代价隐藏起来。最终还应给出完整 Pareto curve，而非只报告单个 operating point。

## 4. 真值定义与数据记录

### 4.1 时间索引真值

每次实验必须保存：

```text
M_gt(t):        当前真实 occupancy map
M_ref_gt:       实验开始时参考静态地图
change_events:
  event_id
  polarity      # ADDITION / REMOVAL
  region_mask
  start_time
  end_time      # 永久变化可为空
  expected_class # transient / semi-static / persistent / periodic
robot_pose_gt(t)
sensor_visibility_gt(t)
```

Gazebo 中直接从 world/model state 和已知几何体生成真值。真实实验使用测量平面图、固定顶视相机、外部定位或每个 session 前后的人工标注地图。没有时间索引真值时，不应报告“变化检测准确率”，只能报告定位、导航和一致性代理指标。

### 4.2 评测掩码

分别计算：

- `known_mask`：真值地图中已知区域；
- `visible_mask(t)`：本次 session 确实可观测区域；
- `change_mask(t)`：发生 addition/removal 的区域；
- `unchanged_static_mask`：整个实验中始终静态的区域；
- `boundary_mask`：障碍边界膨胀一至两个 cell 的容忍区域。

主结果在严格 cell 对齐和一个-cell 容忍两种设置下都报告，防止定位亚栅格误差主导结论。

### 4.3 统一日志

每个 session 输出一行机器可读记录：

```text
run_id, seed, method, scenario, session_id, sim_time,
map_version, session_quality, observed_cells, candidate_cells,
semi_static_cells, committed_cells, delta_entries,
update_ms, rss_mb, delta_bytes
```

每个 cell/region 的详细调试状态只在诊断模式保存，避免测量存储开销时被调试日志污染。

## 5. 指标体系

### 5.1 Occupancy 地图指标

对 occupied 类计算：

```text
Precision = TP / (TP + FP)
Recall    = TP / (TP + FN)
F1        = 2PR / (P + R)
IoU       = TP / (TP + FP + FN)
```

同时报告：

- free-class F1/IoU；
- macro-F1，避免 free cells 数量占优；
- balanced accuracy；
- Brier score：概率 occupancy 的校准误差；
- unchanged-static corruption rate：稳定区域被错误改变的 cell 比例；
- stale-map error：真实变化已发生但地图仍保持旧状态的面积×时间积分；
- boundary distance：预测与真值障碍边界的 Chamfer/平均最近距离。

Occupancy map 评估应同时使用 cell confusion 和几何特征/边界质量；NIST 的地图质量工作也强调相对 ground truth 的几何对应，而不是只看轨迹：<https://www.nist.gov/publications/map-quality-assessment>。

### 5.2 变化事件指标

预测 region 与真值 event 在空间 IoU ≥ 0.5 且时间重叠时匹配。另报告 IoU 0.25/0.75 的敏感性。

- addition event precision/recall/F1；
- removal event precision/recall/F1；
- transient rejection rate；
- false promotion rate：transient 被提交为 stable 的比例；
- promotion latency：`stable_commit_time - gt_change_start`；
- candidate latency、semi-static latency；
- recovery latency：变化消失到恢复 reference 的时间；
- wrong-polarity rate；
- state oscillation count：单位小时 publish state 切换数；
- partial commit IoU：`commit_mask` 与真值 region 的 IoU。

延迟必须与准确率成对报告。仅靠提高时间阈值可以降低误晋升，却会造成不可接受的适应延迟。

### 5.3 定位指标

- ATE RMSE/median/P95；
- RPE translation/rotation；
- tracking success ratio；
- lost events per km/hour；
- relocalization success rate；
- time/distance to relocalize；
- scan matching residual/inlier ratio；
- localization availability：误差低于安全阈值的运行时间比例。

OpenLORIS 明确将 lifelong SLAM 的 robustness 与 accuracy 分开，因此不能只报告成功片段的 ATE；失败序列也必须进入 robustness 指标。

### 5.4 规划与导航指标

- goal success rate；
- collision/contact count；
- emergency stop count；
- minimum obstacle clearance；
- path length / ground-truth shortest path；
- travel time；
- replanning count；
- blocked-by-stale-map time；
- unsafe-free-space error：被错误 removal 的障碍面积；
- dynamic obstacle avoidance success。

安全优先：错误删除静态障碍的代价应高于错误保留障碍。主文中 addition/removal 必须分开报告。

### 5.5 系统与长期资源指标

- session update latency P50/P95/P99；
- evidence 构建、memory 更新、region、FSM 各阶段耗时；
- CPU utilization；
- RSS memory；
- bytes per managed cell；
- delta bytes per session/day；
- checkpoint 大小和恢复时间；
- real-time factor；
- 运行 1、10、100、1000 sessions 后的内存斜率。

目标不是“内存不增长”，而是证明增长来源可解释：cell memory 固定，delta/checkpoint 随正式变化而非 scan 数量增长。

### 5.6 事务与故障指标

- atomicity violation count；
- reference grid 与 `reference_state` 不一致 cell 数；
- rollback 后 hash mismatch；
- replay determinism mismatch；
- crash/restart 恢复成功率；
- corrupted/partial delta 检测率；
- map version monotonicity violations。

## 6. 第一层：单元、属性与序列测试

现有 6 个 GTest 只是 smoke test。应扩展为以下测试集。

### 6.1 数值和栅格属性

| 测试 | 断言 |
|---|---|
| world-cell round trip | cell center 转换后回到原 ID |
| rotated map origin | 非零 yaw 下转换正确 |
| ray endpoint | hit endpoint 不同时累计 free |
| max-range beam | 不产生 occupied endpoint |
| out-of-map ray | 裁剪且不越界 |
| NaN/min-range | 无 evidence |
| weight clamp | 最终权重始终 `[0,1]` |
| empty/unknown map | 不建立非法 memory |

### 6.2 时间与 episode 序列

每个测试用人工 evidence 序列，不经过激光仿真：

1. 永久 addition：`FREE → OCC...`，应 candidate→semi→stable。
2. transient addition：短暂 OCC 后 FREE，不得 stable，并恢复 baseline。
3. 永久 removal：`OCC → FREE...`，应保守晋升为 stable free。
4. intermittent change：OCC/FREE 交替，应保持 candidate/semi 或 uncertain。
5. observation gap：UNVISITED/OCCLUDED 不推进 support、span、dwell。
6. uncertain posterior：不覆盖最近有效离散状态、不计 switch。
7. baseline-to-target 首次转换：不计 episode switch。
8. strong contradiction：episode reset，但 baseline recovery 不丢失。
9. true-time decay：相同证据、不同时间间隔得到预期 alpha/beta。
10. out-of-order time：应拒绝、钳制或明确处理，不能指数放大。

### 6.3 FSM 与事务

- 每次普通 decision 最多移动一级；
- stable removal 比 addition 需要更多确认；
- active candidate 不因 area/consistency filter 永久消失；
- UNCERTAIN 只能回 baseline 或对应 candidate；
- 同一 proposal 重放结果确定；
- proposal 是纯函数；
- 在事务的每个写入点注入失败，所有状态和 map hash 不变；
- 仅迟滞计数推进不生成 delta/version；
- 多 cell commit 只增加一次版本；
- checkout 不改变当前状态；
- activate 后 updater 必须暂停；
- rebase/restore 后 reference grid 与 cell reference 完全一致。

### 6.4 随机/属性测试

随机生成 10,000 条 evidence 序列，检查不变量：

```text
p_mean in [0,1]
confidence >= 0
switch_rate in [0,1]
reference_state == current_reference_map[cell]
publish stable changed state => reference state agrees
episode NONE => episode timestamps are unset
map version changes iff at least one reference cell changes
```

固定随机 seed，并在失败时输出最短可复现序列。

## 7. 第二层：Gazebo 可控因果实验

### 7.1 场景生成器

以 TurtleBot3 world/house 为基础，使用 Gazebo service 在已知时间生成、移动和删除模型。每个物体同时写入 ground-truth event log。

基础物体：箱体、托盘、桌椅、窄杆、长墙、门、移动行人代理。尺寸至少覆盖：

```text
small: 1–3 cells
medium: 0.25–1.0 m²
large: >1.0 m²
thin: 宽度接近 1 cell
```

### 7.2 核心场景

| ID | 场景 | 目的 |
|---|---|---|
| S0 | 完全静态，重复 100 sessions | 测静态地图污染、漂移和版本空增长 |
| S1 | 行人/移动箱穿过 scan | session 内动态过滤 |
| S2 | 箱体停留 1/3/10/50 sessions 后移走 | transient/semi/persistent 分界与恢复 |
| S3 | 新增长期墙体 | persistent addition、边界质量 |
| S4 | 移除原始箱体/墙段 | conservative removal 与安全性 |
| S7 | 只从单侧/少视角观察 | coverage 和 commit mask |
| S8 | 多个相邻变化合并/分裂 | region split/merge 稳定性 |
| S9 | 小物体紧邻静态墙 | 定位误差下空间容忍和误侵蚀 |
| S10 | 地图长期未访问后重访 | freshness、confidence decay |
| S11 | 同一区域 addition→commit→removal | reference 更新后的反向闭环 |

### 7.3 扰动因素

对每个核心场景至少改变：

| 因素 | 建议水平 |
|---|---|
| 位姿平移噪声 σ | 0, 0.02, 0.05, 0.10, 0.20 m |
| 位姿旋转噪声 σ | 0, 0.5°, 1°, 3°, 5° |
| 系统性位姿偏置 | 0, 0.05, 0.10 m |
| scan dropout | 0%, 10%, 30%, 50% |
| range noise σ | 0, 0.01, 0.03, 0.05 m |
| 遮挡率 | 0%, 25%, 50%, 75% |
| session 间隔 | 连续、小时级、天级不等间隔 |
| 路径覆盖 | 25%, 50%, 75%, 100% |
| 行人数量 | 0, 1, 5, 10 |
| 地图分辨率 | 0.02, 0.05, 0.10 m |

不需要运行完整笛卡尔积。采用分层设计：

1. 单因素 sweep 找失效边界；
2. 选择 pose noise × occlusion × duration 做 3 因素全组合；
3. 其他因素用 Latin hypercube/随机组合覆盖。

### 7.4 重复次数

- 确定性单元场景：每配置 1 次即可，但必须 bitwise replay 一致；
- 正式 Gazebo：每配置执行 seed 1、2、3 三次独立重复；当前 seed
  字段主要承担 run 身份，不声称控制 Gazebo/AMCL 的全部随机源；
- 导航闭环：每配置至少 30 个 goal episodes；
- 极低概率安全事件：累计至少 100 小时仿真或报告置信上界，不能用“0 次碰撞”直接声称绝对安全。

## 8. 第三层：公开数据集实验

### 8.1 时间顺序协议

必须按真实时间顺序处理 session，禁止随机打乱。推荐：

```text
earliest 30% sessions: parameter development
middle 20%: validation and threshold freeze
latest 50%: final test, only run once for reported result
```

不同场景采用 leave-one-environment-out：在若干办公室/家庭环境调参，在未见环境测试，验证参数不是只适合 TurtleBot3 world。

### 8.2 OpenLORIS/LILocBench

1. 将 2D LiDAR、odom、ground-truth pose 转为本系统的 session 输入。
2. 分别运行 estimated pose 与 ground-truth pose：前者测端到端，后者隔离地图维护算法本身。
3. 选取有明显家具/门/人群变化的子区域，人工标注每 session occupancy/change mask。
4. 报告地图事件指标、ATE/RPE、tracking success、丢失和恢复。
5. 用 frozen map、single-scale、multi-scale cell-only 和完整方法比较。

### 8.3 NCLT

将 planar/投影 LiDAR 统一到 2D 栅格，只做以下结论：

- 跨月/季节 localization robustness；
- confidence freshness 和长期记忆行为；
- 27 sessions 的运行时间、内存和 delta 增长；
- 参数跨环境泛化。

除非建立可靠时间索引 occupancy ground truth，否则不要使用 NCLT 宣称 cell change detection accuracy。

## 9. 第四层：真实 TurtleBot3 长期实验

### 9.1 场地

选择 50–150 m² 室内区域，包含走廊、门、桌椅、储物区。建立测量参考地图，标出不可移动结构和可控变化区。

### 9.2 时间安排

最低配置：

```text
持续时间: 4 周
sessions: 每天 4 次（早/午/晚/夜）
总 sessions: >= 100
每 session: 10–20 分钟
重复路线: 固定路线 + 20% 路径扰动
```

理想论文配置为 8–12 周、200–500 sessions。

### 9.3 变化计划

- 每天随机移动 1–3 把椅子；
- 箱体停留数小时、数天和永久三种；
- 每周新增/移除一个大结构；
- 门按工作时间开关；
- 正常人员活动不清场；
- 保留至少 50% 永不改变区域用于测 static corruption。

实验操作者维护盲化 event log；算法运行者在结果冻结前不查看测试日的真值标签。

### 9.4 下游 A/B 测试

相同 goal 序列分别使用：

1. frozen localization + frozen planning；
2. proposed localization + frozen planning；
3. proposed localization + proposed planning。

这样分别识别 localization layer 与 planning layer 的贡献。

## 10. 删除的实验范围

为加快进度，不执行定位噪声 × 遮挡 × coverage 鲁棒性矩阵、A1–A12 消融和大规模参数敏感性。仅在 validation 场景上为每个方法选择一个冻结配置；若某个正式场景失败，如实作为 failure case 报告，不再追加全因素 sweep。

## 12. 统计方法

1. 所有含随机性的实验使用相同 seeds 做 paired comparison。
2. 报告均值、标准差、中位数、IQR 和 95% bootstrap confidence interval。
3. 两方法用 paired permutation test 或 Wilcoxon signed-rank；多方法用 Friedman test，再做配对 post-hoc。
4. 多指标/多基线比较使用 Holm correction。
5. 同时报告 effect size；不能只报告 p-value。
6. 事件延迟含未检测事件时用 survival curve/右删失分析，不能把漏检样本从平均延迟中删除。
7. 以 scenario/seed/session 为层级做 bootstrap，避免把同一 run 的数千 cells 当成独立样本造成虚假显著性。

最终参数、排除规则、主指标和统计检验应在跑 final test 前冻结。

### 12.1 论文比较的统计判定

对每个 primary endpoint，先以 `scenario × seed` 聚合，再进行方法间配对比较。论文主结论的最低要求：

1. P 相对指定关键基线的 95% CI 不跨越“无差异”；
2. Holm 校正后的 `p < 0.05`；
3. effect size 达到预先规定的最小有意义差异；
4. 改善不能伴随安全指标显著恶化；
5. 至少在 Gazebo 和一个真实/公开数据来源上方向一致。

建议最小有意义差异：

| 指标 | 最小差异建议 |
|---|---:|
| persistent event macro-F1 | +0.03 absolute |
| false stable promotion | -30% relative |
| unchanged corruption | -30% relative |
| promotion latency | -20% relative（在等错误率比较中） |
| localization availability | +2 percentage points |
| lost events/km | -25% relative |
| navigation success | +5 percentage points |

如果统计显著但 effect size 小于实际意义门槛，应描述为“小幅改善”，不能作为主要贡献。

### 12.2 推荐主结果表模板

**表 A：可控变化识别**

| Method | Add F1 ↑ | Remove F1 ↑ | False promotion ↓ | Static corruption ↓ | Promotion latency ↓ | Recovery latency ↓ |
|---|---:|---:|---:|---:|---:|---:|
| B0 | | | | | | |
| B1 | | | | | | |
| B2 | | | | | | |
| B3 | | | | | | |
| B4 | | | | | | |
| P | | | | | | |

**表 B：真实长期数据与下游性能**

| Method | Map macro-F1 ↑ | ATE P95 ↓ | Availability ↑ | Lost/km ↓ | Goal success ↑ | Collision ↓ |
|---|---:|---:|---:|---:|---:|---:|
| Frozen | | | | | | |
| Cumulative | | | | | | |
| Single-scale | | | | | | |
| Multi-scale cell | | | | | | |
| Proposed | | | | | | |

**表 C：资源与长期增长**

| Method | Update P95 ms ↓ | RSS @1000 sessions ↓ | Bytes/cell ↓ | Delta/day ↓ | Restore time ↓ |
|---|---:|---:|---:|---:|---:|
| L1 TOG | | | | | |
| L2 Dynamic Maps | | | | | |
| L3 HMM | | | | | |
| L4 Safe Update | | | | | |
| L5 TPM | | | | | |
| P | | | | | |

所有表格应包含 95% CI；最佳值加粗不等于显著优于次优方法，显著性使用单独符号并在表注中明确比较对象。

### 12.3 论文图形模板

1. stability–plasticity Pareto：x 为 promotion latency，y 为 static corruption/false promotion；
2. 状态时间线：真值与 L1–L5/P 的检测和地图提交过程；
3. calibration curve：具有概率输出的方法之预测值与真实频率；
4. survival curve：persistent change 尚未被提交的比例；
5. long-run curve：sessions 增长时 memory、delta、latency；
6. qualitative maps：相同区域、相同色标，展示 TP/FP/FN；
7. failure cases：至少展示 P 明确失败的场景，而非只展示成功案例。

## 13. 建议验收门槛

以下是工程进入真实长期运行前的建议门槛，不是论文结果预设；可依据场地安全需求调整。

| 类别 | 门槛 |
|---|---|
| 单元/属性测试 | 全部通过；10,000 随机序列无不变量违反 |
| 静态污染 | S0 100 sessions 后 unchanged corruption < 0.5% |
| transient | false stable promotion < 1% events |
| persistent addition | event recall > 95%，无噪声场景最终 region IoU > 0.85 |
| persistent removal | precision > 99%；安全优先于 recall |
| 定位 | 相对 frozen map，ATE P95 不变差且 lost rate 显著下降 |
| 导航 | collision = 0；goal success 不低于 frozen baseline |
| 事务 | 所有故障注入点 0 atomicity violations |
| 版本 | checkout/replay/restore map 与 memory hash 完全一致 |
| 性能 | session update P95 < session 周期的 10%；无随 scan 数线性内存增长 |

论文结论使用置信区间和基线差异，不以是否刚好越过上述工程门槛代替统计分析。

## 14. 执行顺序与交付物

原计划的正式执行矩阵保存在
`experiments/configs/formal_v1_accelerated.yaml`。截至 2026-12，已完成的
正式范围是：S0、S2（1/3/10/50 sessions）、S3、S4 各 3 个 seed，以及
LILocBench static/dynamics/long-term 与 Stefanini、CSMUL 的外部比较。
S1、S7–S11、L1–L5 全矩阵、导航和长期资源实验尚未执行，不进入当前论文
主表。下列 T0–T6 保留为原计划阶段，不再表示当前进度。

| 阶段 | 工作 | 通过条件 | 交付物 |
|---|---|---|---|
| T0 | 扩展 GTest/属性测试 | 全绿 | XML、coverage、失败 seed |
| T1 | Gazebo scenario generator + truth logger | 真值可重复 | worlds、event YAML、bags |
| T2 | S0–S4、S7–S11 单方法验证 | 无逻辑/事务错误 | 每场景诊断报告 |
| T3 | L1–L5/P 小规模对比 | 方法和指标脚本冻结 | 原始 CSV、诊断报告 |
| T4 | L1–L5/P 正式多 seed 对比 | CI/test/effect size 完成 | 论文主表、Pareto 曲线 |
| T5 | 下游导航 A/B | goal 序列完整、collision 可审计 | 导航结果表 |
| T6 | 1–1000 session 资源测试 | latency/RSS/storage 完整 | 长期资源曲线 |

每次 run 必须归档：

```text
git commit hash
algorithm_version
parameter YAML
dataset/scenario version
random seed
ROS bag or immutable input checksum
ground-truth checksum
machine/CPU information
raw per-session metrics
final map/delta/checkpoint
```

## 15. 最小论文结果结构

1. 主表：L1–L5/P 的 map、event、latency 指标。
2. Addition/removal 分表：precision、recall、latency、安全错误。
3. Stability–plasticity Pareto：静态污染 vs persistent promotion latency。
4. 长期曲线：1/10/100/1000 sessions 的 accuracy、memory、delta size。
5. 失败案例：薄障碍、长期遮挡、低覆盖、定位偏置、region merge/split。
6. 下游结果：ATE/lost/relocalization 与 goal success/collision/path efficiency。

只有当完整方法在不同环境和 seeds 上同时改善“误提交—适应延迟”的 Pareto 前沿，并且定位/导航收益没有以安全性或无界资源为代价，才能支持该长期地图维护方法可靠有效的结论。
