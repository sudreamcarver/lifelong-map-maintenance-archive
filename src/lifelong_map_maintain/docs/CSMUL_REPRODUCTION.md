# CSMUL 地图监测后端：开发复现

来源：Jiang et al., Sensors 2024, 24(12), 3927，DOI 10.3390/s24123927。
全文：https://pmc.ncbi.nlm.nih.gov/articles/PMC11207876/
实现范围为 Section 3.2、公式11–14；不是作者代码，也不是完整CSMUL系统。
贡献采样、退化检测和PL-ICP前端未复现。外部AMCL固定地图定位用于隔离地图更新行为。

## 对应关系

- csmul_core.py：射线遍历、距离相关权重、多视点投票与更新。
- csmul_map_update_node.py：带时间戳TF的扫描输入与OccupancyGrid输出。
- csmul.yaml：Table 1给出 beta=2/3、alpha=0.2、tau_dis=2.0。
- lilocbench_csmul_comparison.launch：共用既有AMCL和TF链路，接入统一日志。
- test_csmul.py：阈值等号、距离权重、持续新增/移除、缺失观测、重复静止视点。

## 必须显式披露的复现假设

1. tau_dis的单位在表中不明确。本版本解释为2格，非确认的作者单位；不可据此宣称精确复现。
2. 固定最近5个选定视点，位移0.2m或旋转10度选择新视点。论文未给出N和视点选择规则。
3. 每格必须在窗口全部视点直接观测才投票。未观测为弃权，不以0补齐；该策略是实现补充。
4. 每视点同格多条射线去重，端点占据优先。未知地图格不更新。
5. 正变化：自由格端点距地图占据格超过tau_dis。负变化按原文字面采用“射线穿过占据格且附近没有自由格”；该定义对薄墙可能几乎不触发，需作为歧义保留，不能暗中换成另一规则。
6. 公式12严格按N而非权重和归一化，等于上下阈值时保留原状态。
7. 公式13随距离增大而减小；原文随后一句描述方向相反。本版本遵循公式。
8. 有更新时清空旧窗口，防止旧地图证据立即反向提交；该重置规则未在论文中规定。
9. 采用有限且小于range_max的有效回波；无返回射线弃权。有效距离取LaserScan的range_min/max。
10. 坐标采用平面雷达和地图yaw；没有扫描去畸变。处理速率取决于Python实现，不能与原文运行时间比较。

这些假设需要后续敏感性分析或作者信息确认。开发默认参数未依据static/dynamics结果调优。
两种现有外部输出适配器的三个地图接口均是单一地图别名，不代表分层发布。

## 运行

在runros.sh的镜像bba9dc4d2413中，source ROS和工作区后：

```bash
python3 experiments/tests/test_csmul.py
roslaunch lifelong_map_maintain lilocbench_csmul_comparison.launch sequence:=static_0 result_dir:=/tmp/csmul_new_run
```

切换sequence:=dynamics_0运行动态包。result_dir需为新路径。
依赖numpy、OpenCV和ROS Noetic；本次容器验证检查实际依赖可用性。
短时结果使用csmul_development前缀，仅验证工程链路，不纳入正式论文主表。

## 2026-12-02 容器验证

6项核心测试通过。镜像bba9dc4d2413，每个bag前35秒，0.25倍回放。

- csmul_development_20261202_dynamics_0: views=67, sessions=6, missing_snapshots=0, tf_failures=11, changed_cells_sum=43
- csmul_development_20261202_static_0: views=63, sessions=6, missing_snapshots=0, tf_failures=11, changed_cells_sum=11

报告均由统一离线评测器生成。每段有11次TF查询失败，需完善启动/消息同步后再做正式比较。
