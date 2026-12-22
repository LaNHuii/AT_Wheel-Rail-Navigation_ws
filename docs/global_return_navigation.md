# 预建地图定位与固定起点返航

## 功能边界

人物跟随、对轨、进轨和轨内运动继续依赖局部感知与局部状态机，不要求在线全局建图。作业结束后，任务管理器先确认底盘已离轨，再使用预先建立的水泥通道地图定位并调用 Nav2 返回固定起点。

返航请求的优先级高于人物跟随和新的进离轨请求，但低于 STM32 遥控接管。定位失效、Nav2 拒绝目标或规划执行失败时，系统释放运动权并撤销自动控制授权。

## 当前基线与最终接口

- 当前可运行基线：MID-360S 点云投影为二维 `LaserScan`，AMCL 在预建二维地图中定位。
- 规划 A/B：默认 Smac2D，保留 NavFn。
- 控制 A/B：默认 MPPI Omni，保留 DWB。
- 生产方案接口：外部三维 LIO/重定位后端提供 `map -> odom` 和带协方差的 `PoseWithCovarianceStamped`。本仓库当前未内置或假定已安装某个三维 LIO。
- Nav2 最终 `cmd_vel` 经 `nav2_cmd_vel_adapter` 转到 `/cmd_vel_navigation`，再进入已有速度仲裁器和 CAN-FD 网关；STM32 协议不需要新增返航专用命令。

## 关键话题

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/return_home_request` | `std_msgs/Bool` | 请求或取消固定起点返航 |
| `/home_pose` | `geometry_msgs/PoseStamped` | 地图坐标系中的固定起点 |
| `/global_localization_status` | `wr_interfaces/GlobalLocalizationStatus` | 地图、定位可信度和后端状态 |
| `/return_home_status` | `wr_interfaces/ReturnHomeStatus` | 准备、导航、到达或失败状态 |
| `/cmd_vel_navigation` | `geometry_msgs/Twist` | 返航速度仲裁器输入 |

## 启动

建图是作业前的独立流程，不在人物跟随时同时执行。在底盘里程计与主IMU融合已运行的条件下，使用遥控器低速走遍水泥通道：

```bash
ros2 launch wr_global_navigation offline_mapping_baseline.launch.py \
  lidar_topic:=/livox/lidar
```

建图完成后用 `nav2_map_server` 的 `map_saver_cli` 保存地图，检查通道边界、回环一致性和返航起点所在的可通行区。

先标定 `config/home_pose.yaml`，并准备预建地图 YAML。二维定位基线：

```bash
ros2 launch wr_global_navigation return_navigation.launch.py \
  map:=/绝对路径/greenhouse_map.yaml use_amcl:=true
```

使用外部三维定位后端时，由后端发布 `map -> odom` 与全局位姿，并指定其位姿话题：

```bash
ros2 launch wr_global_navigation return_navigation.launch.py \
  map:=/绝对路径/greenhouse_map.yaml use_amcl:=false \
  global_pose_topic:=/localization/global_pose
```

实车统一启动可追加 `enable_global_return:=true map:=...`。发布返航请求前必须已有有效 `odom -> base_link`、地图定位、底盘安全状态和自动控制授权。

## 仍需现场标定

固定起点位姿、二维或三维定位后端选择、地图质量、MID-360S 实测外参、车体 footprint、代价地图膨胀半径和返航速度仍需用实车数据确认。当前配置是安全的首轮联调值，不代表最终验收参数。
