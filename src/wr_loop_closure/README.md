# wr_loop_closure

该包为FAST-LIO提供可选回环后端，保留原始无回环轨迹作为A/B基线。

处理链为：Scan Context候选检索 → GICP几何复核 → Ceres SE(2)位姿图优化。
温室作物行高度重复，Scan Context结果不能单独作为回环，必须同时满足GICP适配度、
平移修正量和航向修正量门限。

主要输出：

- `/loop_closure/raw_path`：FAST-LIO关键帧原始轨迹；
- `/loop_closure/optimized_path`：位姿图优化轨迹；
- `/loop_closure/markers`：RViz回环边；
- `/loop_closure/optimized_map`：优化后的关键帧地图；
- `/loop_closure/status`：关键帧和已接受回环数；
- `/loop_closure/save_optimized_map`：保存PCD地图服务。

第一阶段仅用于离线建图评估。未经E05假回环检查和E09重定位验证，不应直接向导航发布
`map->odom`。
