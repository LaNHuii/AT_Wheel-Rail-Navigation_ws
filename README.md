[2026-12-22 第二轮 · 返航重规划、多轨确认与现场采集](docs/resilience_20261222.md)

[2026-12-22 返航建图、定位、路径规划与退轨验证](docs/return_20261222.md)

[2026-12-22 E05 密集投影与离线路径规划](docs/e05_plan_20261222.md)

[2026-12-22 E09 连续运动与跨次定位复核](docs/e09_20261222.md)

[2026-12-17 Aldoubt 代码复用、轨道对照与跨次重定位](docs/reuse_field_20261217.md)

[2026-12-17 手持 MID-360S 旋转补偿与实测回放](docs/gyro_20261217.md)

[2026-12-16 离线任务回归与现场点云对照](docs/offline_20261216.md)

[2026-12-15 温室演示、静置夹轨与离线证据](docs/greenhouse_20261215.md)

# AT Wheel-Rail Navigation Workspace

ROS 2 Humble workspace for a person-following wheel-rail greenhouse carrier.

This repository contains the navigation-side software only. The STM32 chassis
repository and all external reference projects are treated as read-only inputs.

## Target platform

- ROS 2 Humble on Ubuntu 22.04
- Gazebo Classic 11 for the first simulation baseline
- Four independently driven and independently steered wheel modules
- Steering range: approximately -165 to +165 degrees in the supplied model
- Four inner rail rollers driven coaxially with the ground tyres
- Livox MID-360S point cloud, fixed 20 degrees forward/downward; its built-in
  IMU is not used as the primary localization IMU
- Chassis-mounted primary IMU sampled by STM32 and sent to the IPC over CAN-FD
- One front RGB-D camera (exact model pending) and one forward/downward MID-360S;
  only this sensor-front enters rails first

## Package layout

| Package | Responsibility |
| --- | --- |
| `wr_interfaces` | Stable messages and services between replaceable modules |
| `wr_description` | Xacro robot model, meshes and sensor frames |
| `wr_swerve_controller` | Gazebo-side swerve kinematics, steering recentering and joint commands |
| `wr_rail_controller` | Rail clamp state machine, rail-mode drive and entry/exit transition policies |
| `wr_chassis_gateway` | Dry-run/SocketCAN backends, CAN-FD codec and STM32 SDK contract |
| `wr_person_following` | Behavior-tree action endpoint and free/rail local follow state machine |
| `wr_lidar_safety` | MID-360S freshness, stop corridors and bounded free-surface bypass evidence |
| `wr_rail_perception` | Point-cloud rail pair detection, entrance pose and traversability estimate |
| `wr_localization` | Wheel odometry and chassis-IMU local EKF for control and trajectory audit |
| `wr_global_navigation` | Prebuilt-map localization guard and fixed-home Nav2 return navigation |
| `wr_task_manager` | BehaviorTree.CPP task sequencing and explicit motion ownership transfer |
| `wr_runtime_monitor` | Sensor freshness, autonomy readiness and runtime fault summary |
| `wr_bringup` | Unified real-vehicle launch with health-gated CAN-FD execution |
| `wr_gazebo` | Gazebo worlds, controller configuration and end-to-end workflow verification |

The RGB-D target producer remains owned by the vision group. A global map is
built offline before operation; normal person-following and rail transitions use
local perception, while Nav2 uses the prebuilt map only for fixed-home return.
Automatic crop-row coverage remains outside the person-following release.

Optional bag preparation tooling, local traversability output and runtime health
integration are documented in [`docs/reuse_integration.md`](docs/reuse_integration.md).

## Build

```bash
tools/stage_build.sh
source /tmp/at_wheel_rail_navigation/install/setup.bash
tools/stage_test.sh
```

The stage scripts keep generated ROSIDL artifacts in an ASCII-only path and
select the Ubuntu system Python, avoiding the known non-ASCII-path and active
Conda conflicts on this development machine.

## Current status

The earlier physical-model, clamp and fixed-front staged-entry Gazebo baseline is
preserved. The current real-vehicle branch now has stable vision/safety/follow
interfaces, a bounded person-follow local state machine, conservative point-cloud
safety zones, a single-owner velocity arbiter, an IPC-to-STM32 CAN-FD adapter and
primary chassis-IMU transport. It also includes bounded free-surface bypass,
rail-entrance point-cloud estimation, wheel/IMU local odometry, an executable
top-level behavior tree and a Gazebo workflow verifier covering follow, staged
entry, rail motion, exit and remote takeover/rearm. A fixed-home return branch,
AMCL/2D baseline, Smac2D/NavFn planners and MPPI/DWB controllers are now wired
through the existing velocity arbiter. The RGB-D target producer, production 3D
localization backend, measured home pose/map, real torque thresholds, measured
sensor extrinsics, CAN hardware bring-up and fault-code calibration remain
vehicle-integration work.
