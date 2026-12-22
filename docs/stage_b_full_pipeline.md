# 阶段 B：人物跟随与轮轨切换完整闭环

> 日期：2026-12-10  
> 范围：ROS 2 + Gazebo 仿真，人员、雷达轨道位姿和底盘反馈中仍有仿真替身。  
> 验收入口：`tools/stage_b_acceptance.sh`

## 1. 本阶段已完成

- 用产品路径的 `RuntimeRailTransition` 统一进轨、轨内和离轨编排；
- 进轨对准同时修正横向误差和航向误差，接近轨道时使用限幅修正；
- 后轮上轨和离轨距离改为“从当前阶段起点计算”，避免累计里程让阶段提前结束；
- 离轨释放四轮后清除 `FULLY_ENGAGED`，状态回到 `DISENGAGED`；
- 遥控接管时立即清除自主速度，释放遥控后不自动恢复旧指令，需 STM32 授权与上位机显式重新使能；
- 修复任务管理节点关闭时的析构顺序问题，整套演示可正常退出。

## 2. 完整自动验收结果

2026-12-10 本机复测结果：

```text
PASS: simulated chassis state available
PASS: free-surface forward follow
PASS: free surface never reverses toward person
PASS: bounded free-surface lateral bypass
PASS: behavior tree transfers control to rail entry
PASS: front-pair then four-module clamp entry completes
PASS: rail forward longitudinal follow
PASS: rail low-speed reverse gap keeping
PASS: rail obstacle causes hold without bypass
PASS: behavior tree transfers control to forward rail exit
PASS: forward rail exit completes
PASS: rail engagement clears after exit
PASS: remote takeover clears autonomous command
PASS: remote release does not resume old command
PASS: STM32-side autonomous grant restored
PASS: explicit host rearm restarts follow
ALL PERSON-FOLLOW WORKFLOW CHECKS PASSED
STAGE_B_FULL_PIPELINE_ACCEPTANCE_PASSED
```

同一版代码的阶段 A 回归也是 6/6 PASS，相关单元测试为
`18 tests, 0 errors, 0 failures, 0 skipped`；全工作空间测试为
`79 tests, 0 errors, 0 failures, 0 skipped`。

## 3. 运行方法

```bash
cd /home/lan/桌面/项目/轮轨/AT_Wheel-Rail-Navigation_ws
./tools/stage_b_acceptance.sh
```

需人工查看 Gazebo 画面时：

```bash
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash
source /tmp/at_wheel_rail_navigation/install/setup.bash
ros2 launch wr_gazebo demo_full_pipeline.launch.py gui:=true auto_run:=true
```

## 4. 验收边界

已证明的是仿真中的任务编排、运动约束、夹轨时序、异常停车和控制权切换。
仍不能声称完成的是：

- 真实视觉人员检测和跟踪；
- MID-360S 实时轨道检测与 `base_link` 外参闭环；
- 实车夹轨电流/转矩阈值及 CAN-FD 联调；
- 自由路面实时避障、全局定位和自主返航实车闭环。
