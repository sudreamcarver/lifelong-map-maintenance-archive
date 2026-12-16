# C++ 核心算法库参考

本文档维护 `lifelong_map_maintain` 的 C++ 核心算法库接口，覆盖：

- `include/lifelong_map_maintain/types.hpp`
- `include/lifelong_map_maintain/core.hpp`
- `src/core.cpp`

ROS 适配层 `src/lifelong_map_update_node.cpp` 不属于本文档的 API 范围。适配层只负责参数、消息、TF、时间、回调和发布；算法状态与决策必须留在核心库。

## 1. 模块与数据流

| 阶段 | 输入 | 主函数 | 输出/持久状态 |
|---|---|---|---|
| 1. 栅格初始化 | 初始 `OccupancyGrid` | `InitializeTemporalMemory` | `TemporalMemory`、`VersionedMapStore` |
| 2. Session 质量门控 | 配准结果 | `EvaluateSessionQuality` | `ACCEPT/QUARANTINE/REJECT/RELOCALIZE` |
| 3. 帧内证据聚合 | scans、参考地图 | `BuildSessionEvidence` | `EvidenceMap` |
| 4. 跨 session 记忆 | evidence、session 时间 | `UpdateTemporalMemory` | 多尺度 posterior、episode、baseline recovery |
| 5. 候选选择 | temporal memory | `SelectCandidateCells` | addition/removal cells |
| 6. 空间区域构建 | candidate cells、grid | `BuildAndAssociateRegions` | `RegionCandidate[]` |
| 7. 状态机决策 | regions、memory | `UpdateFSM`、`ProposeHysteresis` | `PendingUpdate[]` |
| 8. 原子提交 | pending updates | `VersionedMapStore::applyPendingUpdatesAtomically` | publish/reference state、delta、map version |
| 9. 地图发布 | reference map、memory、局部观测 | `BuildPublishedMaps` | localization map、planning map、stability mask |
| 10. 版本操作 | version/checkpoint | `checkout/activate/rebaseMemory/restoreSystem` | 历史查询、暂停、重基、恢复 |

端到端调用关系：

```text
LifelongMapEngine::processSession
  -> BuildSessionEvidence
  -> UpdateTemporalMemory
  -> SelectCandidateCells
  -> BuildAndAssociateRegions
  -> UpdateFSM
       -> ProposeHysteresis
       -> VersionedMapStore::applyPendingUpdatesAtomically
```

## 2. 基础别名、常量与枚举

| 名称 | 定义 | 含义 |
|---|---|---|
| `CellId` | `std::uint32_t` | 栅格线性索引，`y * width + x` |
| `kNoTime` | `NaN` | optional 时间字段的未设置值，使用 `IsValidTime` 判断 |
| `EvidenceMap` | `unordered_map<CellId, CellEvidence>` | 单个 session 的 cell evidence |
| `TemporalMemory` | `unordered_map<CellId, TemporalCellState>` | 所有受管理 cell 的长期状态 |

| 枚举 | 值 | 用途 |
|---|---|---|
| `EvidenceStatus` | `OBSERVED_OCCUPIED`, `OBSERVED_FREE`, `UNCERTAIN`, `UNVISITED`, `OCCLUDED` | session 内 cell 可见性与直接证据状态 |
| `SessionQuality` | `ACCEPT`, `QUARANTINE`, `REJECT`, `RELOCALIZE` | session 是否允许进入正式 memory |
| `DiscreteState` | `FREE`, `OCCUPIED`, `UNCERTAIN` | 多尺度 posterior 的离散状态 |
| `ReferenceState` | `FREE`, `OCCUPIED` | 当前已提交参考地图状态 |
| `EpisodePolarity` | `ADDITION`, `REMOVAL`, `NONE` | 当前变化相对 reference 的极性 |
| `PublishState` | `STABLE_FREE`, `ADD_CANDIDATE`, `SEMI_STATIC_OCCUPIED`, `STABLE_OCCUPIED`, `REMOVE_CANDIDATE`, `SEMI_STATIC_FREE`, `UNCERTAIN` | 对外发布/FSM 状态 |

## 3. 数据结构变量列表

### 3.1 输入与 session evidence

| 结构 | 字段 | 类型 | 含义 |
|---|---|---|---|
| `SessionScan` | `timestamp` | `double` | scan 时间，秒 |
| | `pose` | `geometry_msgs::Pose2D` | scan 在 tracking/map frame 的 SE(2) 位姿 |
| | `pose_quality` | `double` | 单帧位姿质量 `[0,1]` |
| | `ranges` | `vector<float>` | 激光距离数组 |
| | `angles` | `vector<float>` | 每束激光相对角度 |
| | `range_min`, `range_max` | `float` | 传感器有效距离范围 |
| `RegistrationResult` | `quality` | `double` | session 配准质量 `[0,1]` |
| | `translational_error` | `double` | 平移误差估计，米 |
| | `rotational_error` | `double` | 旋转误差估计，弧度 |
| | `relocalization_recommended` | `bool` | 是否请求重新定位 |
| `CellEvidence` | `cell_id` | `CellId` | cell 索引 |
| | `session_id` | `uint64_t` | 来源 session |
| | `t_start`, `t_end` | `double` | session 时间范围 |
| | `h`, `f`, `u` | `double` | occupied hit、free traversal、有效覆盖量 |
| | `rho` | `double` | session occupancy ratio |
| | `status` | `EvidenceStatus` | evidence/可见性状态 |
| | `pose_quality` | `double` | session 配准质量 `[0,1]` |
| | `consistency` | `double` | hit/free 一致性 `[0,1]` |

### 3.2 多尺度与 cell 长期状态

| 结构 | 字段 | 类型 | 含义 |
|---|---|---|---|
| `TemporalScaleState` | `tau` | `double` | 当前时间尺度的衰减常数 |
| | `p_mean` | `double` | occupancy posterior mean |
| | `confidence_at_last_observation` | `double` | 最近观测时的有效证据量 |
| | `alpha`, `beta` | `double` | 衰减 occupied/free 证据 |
| | `last_evidence_time` | `double` | 最近有效 evidence 时间 |
| | `last_valid_discrete_time` | `double` | 最近有效离散状态时间 |
| | `last_valid_discrete_state` | `DiscreteState` | 最近 FREE/OCCUPIED 离散状态 |
| | `last_session_valid_for_dwell` | `bool` | 上一 session 是否可连接 dwell |
| | `episode_switch_count` | `uint32_t` | 当前 episode 内切换次数 |
| | `adjacent_valid_count` | `uint32_t` | 当前 episode 内相邻有效状态对数 |
| | `episode_has_valid_discrete` | `bool` | 是否已建立与 episode 极性一致的离散基线 |
| | `switch_rate` | `double` | `switch_count / adjacent_valid_count` |
| | `current_dwell_time` | `double` | 当前连续离散状态驻留时间 |
| `TemporalCellState` | `cell_id` | `CellId` | cell 索引 |
| | `initial_state` | `ReferenceState` | 最初地图状态，永久保留 |
| | `reference_state` | `ReferenceState` | 当前正式地图版本状态 |
| | `publish_state` | `PublishState` | 当前 FSM/发布状态 |
| | `scales` | `vector<TemporalScaleState>` | short/mid/long 等固定尺度摘要 |
| | `life_occ_sessions`, `life_free_sessions` | `uint64_t` | lifetime occupied/free session 数 |
| | `current_episode_polarity` | `EpisodePolarity` | 当前 addition/removal episode |
| | `episode_occ_sessions`, `episode_free_sessions` | `uint32_t` | episode 内两类原始观测计数 |
| | `episode_support_sessions` | `uint32_t` | 与 episode 极性一致的 session 数 |
| | `episode_contradiction_sessions` | `uint32_t` | 与 episode 极性相反的 session 数 |
| | `consecutive_contradiction_sessions` | `uint32_t` | 连续独立反证访问数（字段名为兼容旧 checkpoint 保留） |
| | `support_visit_count` | `uint32_t` | 当前 episode 的独立支持访问数 |
| | `contradiction_visit_count` | `uint32_t` | 当前 episode 的独立反证访问总数 |
| | `baseline_support_sessions` | `uint32_t` | active candidate 生命周期内独立 reference 支持访问总数（字段名兼容旧 checkpoint） |
| | `consecutive_baseline_support_sessions` | `uint32_t` | 连续独立 reference 支持访问数（字段名兼容旧 checkpoint） |
| | `episode_start_time` | `double/NaN` | episode 起始时间 |
| | `last_episode_support_time` | `double/NaN` | 最近 episode 支持时间 |
| | `last_support_visit_time` | `double/NaN` | 最近一次独立支持访问的起算时间 |
| | `last_contradiction_visit_time` | `double/NaN` | 最近一次独立反证访问的起算时间 |
| | `accumulated_visible_time` | `double` | 支持该变化的有效 session 时间累计值 |
| | `last_change_time` | `double` | 最近 episode 终止或状态变化时间 |
| | `max_observation_gap` | `double` | episode 支持观测的最大间隔 |
| | `has_pending_region_target` | `bool` | 是否存在迟滞待确认目标 |
| | `pending_region_target` | `PublishState` | 当前迟滞目标 |
| | `consecutive_region_decisions` | `uint32_t` | 连续相同 region decision 次数 |

### 3.3 Region、事务与发布结果

| 结构 | 字段 | 类型 | 含义 |
|---|---|---|---|
| `RegionCandidate` | `region_id` | `uint64_t` | 当前轮 region ID |
| | `cell_ids` | `set<CellId>` | region cell 集合 |
| | `polarity` | `EpisodePolarity` | addition/removal |
| | `area`, `perimeter`, `aspect_ratio` | `double` | 几何统计 |
| | `boundary_continuity` | `double` | 边界连续性摘要 |
| | `cell_state_consistency` | `double` | cell episode 极性一致比例 |
| | `session_support` | `double` | 证据充分 cell 比例 |
| | `current_spatial_conflict_ratio` | `double` | 当前区域冲突比例 |
| | `spatial_score` | `double` | 空间晋升分数 `[0,1]` |
| | `commit_mask` | `set<CellId>` | 实际允许状态推进/提交的 cells |
| | `has_associated_previous` | `bool` | 是否与上一轮 region 关联 |
| | `associated_previous_region_id` | `uint64_t` | IoU 最佳的上一轮 region ID |
| `CandidateCells` | `additions`, `removals` | `unordered_set<CellId>` | 两种极性的候选 cells |
| `HysteresisProposal` | `new_publish_state` | `PublishState` | 拟议 publish state |
| | `has_new_pending_target` | `bool` | 是否保留迟滞目标 |
| | `new_pending_target` | `PublishState` | 拟议迟滞目标 |
| | `new_decision_count` | `uint32_t` | 拟议连续判定数 |
| `PendingUpdate` | `cell_id` | `CellId` | 待更新 cell |
| | `expected_old_publish_state` | `PublishState` | 事务乐观前置条件 |
| | `new_publish_state` | `PublishState` | 新 publish state |
| | `has_new_pending_target`, `new_pending_target`, `new_decision_count` | 多类型 | 新迟滞内部状态 |
| | `region_id`, `polarity` | 多类型 | 决策来源 |
| `DeltaEntry` | `cell_id` | `CellId` | 变化 cell |
| | `old_publish_state`, `new_publish_state` | `PublishState` | publish 前后状态 |
| | `old_reference_state`, `new_reference_state` | `ReferenceState` | reference 前后状态 |
| | `polarity`, `region_id` | 多类型 | 变化极性和来源 region |
| `SemanticDelta` | `transaction_id` | `uint64_t` | 事务 ID |
| | `source_session_id` | `uint64_t` | 来源 session |
| | `timestamp` | `double` | 提交时间 |
| | `parent_map_version`, `new_map_version` | `uint64_t` | 地图版本关系 |
| | `algorithm_version` | `string` | 算法版本 |
| | `entries` | `vector<DeltaEntry>` | publish/reference 变化 |
| `PublishedMaps` | `localization` | `OccupancyGrid` | 仅正式 reference 变化的定位地图 |
| | `planning` | `OccupancyGrid` | reference + semi-static + local obstacle |
| | `stability_mask` | `vector<float>` | scan matching 稳定性权重 |
| `Checkpoint` | `map_version`, `reference_map` | 多类型 | checkpoint 地图状态 |
| | `memory`, `previous_regions`, `quarantine` | 多类型 | 完整算法恢复状态 |

## 4. AlgorithmParameters 变量列表

### 4.1 Session evidence

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `pose_quality_min` | 0.4 | 低于此值的 scan 不参与 evidence |
| `accept_quality_min` | 0.6 | session 正式接收阈值 |
| `quarantine_quality_min` | 0.4 | quarantine 下限，低于它直接 reject |
| `relocalize_translation` | 0.5 m | 请求 relocalization 的平移误差阈值 |
| `relocalize_rotation` | 0.35 rad | 请求 relocalization 的旋转误差阈值 |
| `hit_weight`, `free_weight` | 1.0 | hit/free evidence 权重 |
| `hit_endpoint_clearance` | 0.15 m | hit端点附近不产生free/removal证据的安全距离，避免厚墙边界腐蚀 |
| `boundary_uncertainty_radius` | 0.10 m | reference occupied/free边界两侧的不确定带宽度 |
| `boundary_evidence_weight` | 0.10 | 边界不确定带内证据的时间更新权重 |
| `visibility_weight` | 1.0 | 每次有效射线覆盖权重 |
| `u_min` | 1.0 | 直接 evidence 最小覆盖量 |
| `u0` | 10.0 | session evidence 权重饱和值 |
| `h_min_direct`, `f_min_direct` | 0.0 | 直接 hit/free 最小值 |
| `h_conflict`, `f_conflict` | 1.0 | 判定双向冲突的证据下限 |
| `rho_conflict` | 0.15 | `rho` 距 0.5 的冲突带宽 |
| `rho_occ`, `rho_free` | 0.65 / 0.35 | session occupied/free 阈值 |

### 4.2 Temporal memory

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `scale_taus` | 3600, 86400, 604800 s | short/mid/long 衰减常数 |
| `alpha0`, `beta0` | 1.0 / 1.0 | Beta 先验 |
| `kappa0` | 2.0 | 初始地图证据强度 |
| `p_init_occ`, `p_init_free` | 0.9 / 0.1 | 初始地图 occupancy 概率 |
| `theta_occ`, `theta_free` | 0.65 / 0.35 | posterior 离散化阈值 |
| `dwell_gap_max` | 86400 s | dwell 可连接的最大观测间隔 |
| `tau_consecutive_conflict` | 2 | 旧版连续反证阈值，保留用于配置兼容 |

### 4.3 Candidate、region 与 FSM

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `p_add`, `p_remove` | 0.62 / 0.38 | mid-scale candidate 概率阈值 |
| `c_min` | 0.2 | candidate 最小有效置信度 |
| `area_min` | 0.04 m² | 新 region 最小面积；active candidate 豁免 |
| `consistency_min` | 0.5 | region 状态一致性阈值 |
| `current_spatial_conflict_max` | 0.5 | 立即进入 UNCERTAIN 的当前冲突阈值 |
| `tau_iou` | 0.3 | 与上一轮 region 关联的 IoU 阈值 |
| `tau_valid_episode_fraction` | 0.5 | 允许 region 晋升的有效 episode 比例 |
| `tau_cell_coverage` | 1.0 | cell 覆盖阈值（预留参数） |
| `tau_cell_episode_support` | 2 | cell 证据充分所需 session 数 |
| `revisit_min_gap` | 300 s | 两次独立支持访问的最小时间间隔 |
| `tau_distinct_visits` | 2 | 半静态晋升所需独立支持访问数 |
| `tau_visible_time` | 60 s | 半静态晋升所需累计有效可见时间 |
| `tau_revisit_consistency` | 0.75 | 支持访问占全部支持/反证访问的最小比例 |
| `contradictory_visit_min_gap` | 300 s | 两次独立反证访问的最小时间间隔 |
| `tau_contradictory_visits` | 2 | 重置 episode 所需独立反证访问数 |
| `candidate_stale_timeout` | 86400 s | 未成熟 candidate 无支持后的过期时间；0 表示关闭 |
| `tau_baseline_consecutive` | 2 | baseline recovery 连续支持数 |
| `tau_baseline_total` | 2 | baseline recovery 总支持数 |
| `tau_baseline_region_fraction` | 0.6 | 撤销 region candidate 所需 cell 比例 |
| `tau_coverage`, `tau_support` | 0.6 / 0.6 | region 晋升覆盖率和支持率 |
| `tau_sessions` | 2 | region 晋升最小独立 session 数 |
| `tau_semi_span` | 3600 s | semi-static 最小跨度 |
| `tau_static_span` | 86400 s | stable 最小跨度 |
| `tau_switch_rate` | 0.25 | semi-static 最大切换率 |
| `tau_max_gap` | 172800 s | stable 晋升最大支持间隔 |
| `theta_long_confidence` | 0.1 | stable 晋升 long-scale 置信度下限 |
| `theta_fresh` | 172800 s | stable 晋升 evidence freshness |
| `tau_spatial` | 0.5 | stable 晋升空间分数阈值 |
| `tau_promotion` | 0.7 | 综合 promotion score 阈值 |
| `stable_additional_decisions` | 2 | addition stable 转移连续 region 判定数 |
| `stable_removal_decisions` | 3 | removal stable 转移连续 region 判定数 |
| `ordinary_decisions` | 1 | 其他逐级转移判定数 |

### 4.4 地图发布

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `theta_plan_occ` | 0.2 | semi-static occupied 加入 planning map 的置信度 |
| `theta_plan_free` | 0.4 | semi-static free 临时解除障碍的置信度 |
| `localization_candidate_weight` | 0.2 | candidate/uncertain 区域的定位权重 |

## 5. 公共函数列表

### 5.1 栅格与数值工具

| 函数 | 作用 |
|---|---|
| `Clamp01(value)` | 将数值限制到 `[0,1]` |
| `IsValidTime(value)` | 检查 optional 时间是否为有限值 |
| `CellIndex(grid,x,y)` | 二维坐标转线性 cell ID |
| `CellCoordinates(grid,id,x,y)` | cell ID 转二维坐标并检查边界 |
| `WorldToCell(grid,wx,wy,id)` | 世界坐标转 cell，支持带 yaw 的 map origin |
| `CellCenter(grid,id,wx,wy)` | cell 转世界坐标中心 |
| `RaycastCells(grid,x0,y0,x1,y1)` | Bresenham 射线；终点越界时裁剪到地图 |

### 5.2 Session evidence 与 temporal memory

| 函数 | 作用/副作用 |
|---|---|
| `EvaluateSessionQuality(registration,params)` | 根据配准质量与误差返回 session gate |
| `BuildSessionEvidence(...)` | 聚合 scan 的 hit/free/visibility，处理 max-range、endpoint、遮挡和冲突 |
| `InitializeTemporalMemory(map,time,params)` | 只为已知 free/occupied cells 建立多尺度状态 |
| `EffectiveConfidence(scale,time)` | 查询时进行 confidence 衰减，不原地修改状态 |
| `DiscretizeProbability(p,params)` | 双阈值输出 FREE/OCCUPIED/UNCERTAIN |
| `ResetCurrentEpisode(state)` | 清空 episode、switch/dwell 和 region 迟滞；保留 lifetime 与 baseline recovery |
| `ResetBaselineRecoveryEvidence(state)` | 清空 candidate baseline recovery 计数 |
| `UpdateTemporalMemory(...)` | 对 ACCEPT session 更新 episode、多尺度 posterior、switch/dwell，返回 changed cells |

### 5.3 Region、FSM 与发布

| 函数 | 作用/副作用 |
|---|---|
| `SelectCandidateCells(memory,time,params)` | 使用 mid-scale probability/confidence，并保持 active candidate 可维护性 |
| `BuildAndAssociateRegions(...)` | 4 邻域 connected components、几何/一致性统计、commit mask、上一轮 IoU 关联 |
| `ProposeHysteresis(cell,target,polarity,params)` | 纯函数；一次最多沿 FSM 路径移动一级，不修改 cell |
| `UpdateFSM(...)` | region 评估、baseline recovery、UNCERTAIN 路由、proposal 汇总和原子提交 |
| `BuildPublishedMaps(...)` | 构建 localization map、planning map 和 stability mask |

### 5.4 VersionedMapStore

| 方法/成员 | 作用 |
|---|---|
| 构造函数 | 保存 version 0 初始 reference map |
| `currentVersion()` | 当前激活/提交的地图版本 |
| `currentMap()` | 当前 reference map |
| `deltas()` | semantic delta 事件序列 |
| `checkout(version,map)` | 只读复制历史地图，不改变系统状态 |
| `activate(version,error)` | 激活历史 reference map；engine 负责暂停 updater |
| `restore(map,version,error)` | 恢复 checkpoint reference map/version |
| `applyPendingUpdatesAtomically(...)` | copy-on-write 更新迟滞、publish/reference、delta 和版本；失败不改变正式状态 |
| `mutex_` | 保护版本存储事务 |
| `current_map_`, `current_version_` | 当前 reference map/version |
| `next_transaction_id_` | 下一个 delta 事务 ID |
| `versions_`, `deltas_` | 历史 reference snapshots 与发布变化日志 |

### 5.5 LifelongMapEngine

| 方法/成员 | 作用 |
|---|---|
| 构造函数 | 初始化 parameters、memory 和 version store |
| `processSession(...)` | 核心端到端入口；非 ACCEPT session 不写正式 memory |
| `publishedMaps(...)` | 生成当前发布地图 |
| `checkout(...)` | 转发只读历史查询 |
| `activateMapVersion(...)` | 激活历史地图并将 updater 置为 paused |
| `rebaseMemory(timestamp,error)` | memory reference 对齐当前激活地图，清除候选后恢复 updater |
| `checkpoint()` | 获取 map、memory、regions、quarantine 的完整快照 |
| `restoreSystem(checkpoint,error)` | 完整恢复并解除 paused |
| `memory()`、`mapStore()` | 只读访问核心状态 |
| `lastSessionQuality()` | 最近 session gate 结果 |
| `updaterPaused()` | updater 是否因版本激活暂停 |
| `quarantinedSessions()` | quarantine evidence 列表 |
| `params_`, `algorithm_version_` | 算法配置与版本标签 |
| `memory_`, `map_store_` | cell memory 与正式地图版本 |
| `previous_regions_` | 上一轮短期 region 关联信息 |
| `quarantine_` | 未进入正式 memory 的 session evidence |
| `last_quality_`, `updater_paused_` | engine 运行状态 |

## 6. core.cpp 内部辅助函数列表

这些函数位于匿名 namespace，不属于稳定公共 API。

| 函数/结构 | 作用 |
|---|---|
| `Quantile` | 小样本稳健分位数 |
| `IsOccupied`, `ReferenceFromValue` | OccupancyGrid 值与 reference state 转换 |
| `StableFromReference`, `ExpectedPolarity` | reference 对应稳定状态/变化极性 |
| `IsActive` | candidate、semi-static、uncertain 状态判断 |
| `SupportsEpisode` | 离散状态是否支持 episode 极性 |
| `EvidenceMatchesReference`, `EvidenceOpposesReference` | evidence 与 reference 关系 |
| `ResetScaleEpisode`, `StartEpisode` | episode 生命周期辅助 |
| `UpdateBaselineRecovery`, `UpdateEpisode` | cell episode 与候选恢复计数更新 |
| `EpisodeConflictRatio`, `CellSwitchRate` | cell 统计查询 |
| `Path`, `CandidateFor`, `RequiredDecisions` | 双极性 FSM 路径与迟滞阈值 |
| `IoU` | region 关联重叠率 |
| `EpisodeStats` | 区域 episode 稳健统计临时结构 |
| `Aggregate` | 有效 episode cells 的 region 统计聚合 |
| `EvaluateRegion` | candidate/semi-static/stable 目标计算 |
| `ActiveCells`, `StrongBaseline` | active candidate 维护与 baseline recovery |

## 7. 关键状态流程表

### 7.1 Session gate

| 条件 | 结果 | 正式 memory | 额外动作 |
|---|---|---|---|
| relocalization flag 或位姿误差过大 | `RELOCALIZE` | 不更新 | 上层应重新定位 |
| quality ≥ accept threshold | `ACCEPT` | 更新 | 正常执行完整流程 |
| quarantine threshold ≤ quality < accept threshold | `QUARANTINE` | 不更新 | 保存 `EvidenceMap` |
| quality < quarantine threshold | `REJECT` | 不更新 | 丢弃 |

### 7.2 Cell evidence

| 条件优先级 | CellEvidence.status |
|---|---|
| 有 direct hit/free，且双向证据强、`rho≈0.5` | `UNCERTAIN` |
| direct evidence 且 `rho > rho_occ` | `OBSERVED_OCCUPIED` |
| direct evidence 且 `rho < rho_free` | `OBSERVED_FREE` |
| 有 direct evidence 但位于中间区间 | `UNCERTAIN` |
| 无 direct evidence 且位于参考障碍之后 | `OCCLUDED` |
| 其他 | `UNVISITED` |

对有限距离 hit，端点前 `hit_endpoint_clearance` 范围不生成free证据；只有
射线在旧障碍后继续传播超过该距离，才构成removal证据。
Reference occupied/free边界两侧 `boundary_uncertainty_radius` 范围内的
直接证据保留，但以 `boundary_evidence_weight` 降权进入时间后验，避免
栅格化与轻微定位偏差快速形成伪addition/removal。

### 7.3 Episode 与 baseline recovery

| reference | evidence | episode 行为 |
|---|---|---|
| FREE | OCCUPIED | 开始/支持 ADDITION |
| FREE | FREE，且 addition active | addition contradiction；active candidate 同时累计 baseline support |
| OCCUPIED | FREE | 开始/支持 REMOVAL |
| OCCUPIED | OCCUPIED，且 removal active | removal contradiction；active candidate 同时累计 baseline support |
| 任意 | UNCERTAIN/OCCLUDED/UNVISITED | 不推进 support/conflict；dwell 断开 |
| 连续 contradiction 达阈值 | 任意 | 终止 episode，但保留 baseline recovery evidence |

### 7.4 FSM

| 极性 | 路径 |
|---|---|
| Addition | `STABLE_FREE ↔ ADD_CANDIDATE ↔ SEMI_STATIC_OCCUPIED ↔ STABLE_OCCUPIED` |
| Removal | `STABLE_OCCUPIED ↔ REMOVE_CANDIDATE ↔ SEMI_STATIC_FREE ↔ STABLE_FREE` |

同极性的连通候选区域扩张时，新增且证据不足的边界栅格保持候选状态，
不会把已经达到 `SEMI_STATIC_OCCUPIED` 或 `SEMI_STATIC_FREE` 的成熟核心降回候选。
区域级空间冲突产生的 `UNCERTAIN` 同样只作用于未成熟栅格，不会批量拖动成熟
核心。强基线恢复先检查区域支持比例，但实际恢复只提交逐格满足基线证据阈值的
cell。证据射线仍仅使用 reference map 进行几何遮挡，避免规划层的临时状态
阻止物体消失后的自由空间证据传播。

| Region 决策 | 处理 |
|---|---|
| 强 baseline support | 立即恢复当前 reference stable state |
| active candidate 空间不一致 | 进入 `UNCERTAIN`，不能丢失维护路径 |
| 当前空间冲突过高 | 进入 `UNCERTAIN` |
| evidence 不足 | 保持/回退 candidate |
| span、support、confidence、freshness、spatial、promotion 达标 | 逐级进入 stable |

### 7.5 发布与版本

| 状态/事件 | Localization map | Planning map | Map version |
|---|---|---|---|
| candidate/uncertain | 保持 reference，降低 stability mask | 保守保持 reference | 不变 |
| semi-static occupied | 保持 reference | confidence 足够时加障碍 | 不变 |
| semi-static free | 保持 reference | confidence 足够且当前再次确认 free 时临时解除 | 不变 |
| stable reference 改变 | 原子更新 | 随 reference 更新 | 增加一次 |
| candidate 恢复 reference | occupancy 不变 | occupancy 不变 | 不变；记录 publish delta |
| 仅迟滞计数推进 | 不变 | 不变 | 不变；不生成 delta |

## 8. 文档维护规则

修改核心库时必须同步本文档：

1. `types.hpp` 新增/删除/重命名字段：更新第 2～4 节。
2. `core.hpp` 新增/删除公共函数：更新第 5 节和数据流表。
3. `core.cpp` 新增关键匿名函数：更新第 6 节。
4. FSM、事务或发布语义改变：更新第 7 节。
5. ROS topic、TF 或参数装载改变，但核心 API 未改变：只更新节点源码注释、YAML 和 README，不扩展本文档。
