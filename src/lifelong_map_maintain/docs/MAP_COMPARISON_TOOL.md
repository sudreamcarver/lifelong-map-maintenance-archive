# 地图对比工具

`compare_maps.py` 用 ROS `map_server` 的占用概率规则比较两份地图，而不是直接比较
PGM 灰度值。工具要求两张地图的尺寸、分辨率和原点完全一致，不会隐式重采样。

## 使用方法

编译并 `source devel/setup.bash` 后运行：

```bash
rosrun lifelong_map_maintain compare_maps.py \
  --reference src/lifelong_map_maintain/maps/temporal_benchmark/reference.yaml \
  --updated experiments/results/RUN_ID/updated_map.yaml \
  --output experiments/results/RUN_ID/map_diff
```

也可以直接执行源码目录中的脚本。`updated_map` 是节点 `map_output_prefix`
的默认前缀；调用 `~save_map` 服务会写出 `updated_map.pgm/.yaml`，启用
`auto_save_map_versions` 时还会写出 `updated_map_v000001.pgm/.yaml` 等版本
文件。输出文件为：

| 文件 | 内容 |
|---|---|
| `map_diff.png` | 彩色栅格差异图 |
| `map_diff.csv` | 每个变化栅格的行列号、世界坐标和前后状态 |
| `map_diff.yaml` | 汇总指标、完整状态转移矩阵和输出文件位置 |

颜色含义：红色为空闲变占用，蓝色为占用变空闲，黄色为未知变为已知，紫色为已知
变未知；没有变化的区域保持灰阶显示。

主要论文指标包括 `changed_cells`、`changed_area_m2`、
`added_occupied_cells`、`removed_occupied_cells` 和 `occupied_iou`。
