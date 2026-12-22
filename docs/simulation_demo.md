# 轮轨人物跟随仿真演示

## 构建与环境

工作空间位于中文路径，统一使用仓库提供的分阶段构建脚本：

```bash
cd /home/lan/桌面/项目/轮轨/AT_Wheel-Rail-Navigation_ws
./tools/stage_build.sh --packages-up-to wr_gazebo
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash
source /tmp/at_wheel_rail_navigation/install/setup.bash
```

ROS 2 运行时不要使用 Conda Python。

## 演示入口

### 基础全向运动

```bash
ros2 launch wr_gazebo demo_basic_motion.launch.py
```

自动演示前进、横移、旋转和停车，并执行现有平地验收。如果只需要手动发送指令，设置 `auto_run:=false`。

### 自由路面人物跟随

```bash
ros2 launch wr_gazebo demo_follow.launch.py
```

循环发布模拟人员观测，演示目标加速、减速、侧向变化、停止和恢复。该输入是视觉组输出的仿真替身，不代表真实人员检测已验证。

### 轮轨切换

```bash
ros2 launch wr_gazebo demo_rail_transition.launch.py
```

演示对准后的前轮夹轨验证、后轮上轨和四轮终验。夹轨接触是 Gazebo 中的仿真反馈，真实转矩/电流阈值仍需实车标定。

### 完整任务闭环

```bash
ros2 launch wr_gazebo demo_full_pipeline.launch.py
```

自动运行人物跟随、自由路面有界绕障、进轨、轨内前进/倒退、轨内遇障停车、离轨、遥控接管和显式恢复自主控制。

无界面一键验收：

```bash
./tools/stage_b_acceptance.sh
```

2026-12-10 本机结果为 `STAGE_B_FULL_PIPELINE_ACCEPTANCE_PASSED`，
验收节点结束后整套进程可正常退出。

## 状态面板

人物跟随和完整闭环入口默认启动终端状态面板，实时显示：

- 自由路面、进轨、轨内或离轨模式；
- 遥控或自主控制源；
- 当前任务与跟随距离；
- 底盘速度和四舍轮角度；
- 四轮夹轨接触、上轨阶段与安全状态。

## 验收边界

当前自动验收证明仿真中的任务编排、控制切换和安全处理可运行。以下项目仍属于后续真实性增强：

- MID-360S 真实点云轨道入口识别；
- 真实视觉人员检测与跟踪；
- STM32 真实转矩、电流与夹轨阈值；
- 真实自由路面绕障、全局定位与自主返航。
