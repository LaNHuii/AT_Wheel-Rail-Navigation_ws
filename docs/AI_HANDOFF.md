# AI 交接说明（codex ↔ DSH 协作）

> 最近更新：2026-12-10  
> 用途：让在不同 AI 之间轮换接手时不必重新摸索。  
> 上层需求与冻结技术路线见 `/home/lan/桌面/轮轨导航项目_AI交接文档_20261210.md`；本文件只记录**当前事实状态**与**不许破坏的东西**。

## 1. 当前状态（截至 2026-12-10）

已完成并在本机实测通过（全部为 Gazebo 无界面自动验收，非实车）：

| 能力 | 状态 | 验证入口 |
|---|---|---|
| 基础全向运动（前进/横移/旋转/停车） | 通过 | `demo_basic_motion.launch.py` |
| 自由路面模拟人物跟随（0.30 m 停车/恢复） | 通过 | `demo_follow.launch.py` |
| 轨道承载几何（内滚轮承轨、外胎离地 21.4–21.5 mm、无穿模） | 通过 | `verify_rail_motion.py` |
| 轨道内直线运行（漂移 <5 mm、横移指令被拒） | 通过 | `verify_rail_motion.py` |
| **可见分阶段夹轨（6.6°、1.2 s 保持、前对→后轮→四轮终验）** | **通过（新增）** | `tools/stage_a_acceptance.sh` |
| 夹轨失败退出（单轮无法接触 → TIMEOUT → OBSTRUCTED） | 通过（新增） | `tools/stage_a_acceptance.sh` |
| 分阶段进轨端到端（align→…→confirmed） | 通过 | `verify_staged_rail_entry.py` |
| 完整任务链（跟随→进轨→轨内→离轨） | 通过（新增） | `tools/stage_b_acceptance.sh` |
| 遥控优先、释放后显式重新授权 | 通过（新增） | `tools/stage_b_acceptance.sh` |

仍未完成（不要声称已完成）：

- 真实视觉人员检测与跟踪；
- MID-360S 实时点云轨道入口闭环；
- 实车夹轨转矩/电流阈值标定与 STM32 联调；
- 自由路面局部绕障、基于预建地图的全局定位与自主返航实车闭环；
- 完整任务链的真实传感器与实车闭环。

阶段 A 的详细改动见 `docs/stage_a_visible_clamp.md`，阶段 B 见
`docs/stage_b_full_pipeline.md`。

## 2. 不许破坏的不变量

改动后必须复跑 `tools/stage_a_acceptance.sh`，6 项全 PASS 才算没破坏基线：

| 不变量 | 判据 |
|---|---|
| 轨道直行不漂移 | `verify_rail_motion.py`：横向漂移 < 50 mm（实测约 5 mm）、偏航 < 0.10 rad |
| 停车不漂移 | 停车 2 s 位移 < 20 mm（实测约 0.5 mm） |
| 轨道内禁止横移 | vy=0.08 m/s 指令产生的位移 < 10 mm（实测约 0.8 mm） |
| 外侧橡胶轮离地 | 四轮 tire-bottom clearance > 0.2 mm（实测约 21.4 mm） |
| 夹轨动作可见 | 选中模块同角度连续保持 ≥ 0.8 s（实测 1.3 s） |
| 夹轨失败可退出 | 单轮不可接触时进入 TIMEOUT 且发布 OBSTRUCTED |
| 单元测试 | `stage_test.sh --packages-select wr_rail_controller wr_gazebo`：18 tests，0 failure |

### 参数联动陷阱（改夹轨参数前必读）

```text
limit_time = clamp_max_angle / clamp_angular_speed + limit_settle_time
```

`clamp_timeout` 必须大于 `limit_time`，否则轮组还没扫到位就被判 TIMEOUT。
当前仿真值：10 / 2 + 0.3 = 5.3 s < `clamp_timeout` 9.0 s。

### 协议陷阱

`RailClampFeedback.msg` 中 `ENGAGED=3` 与 `PROBE_CONFIRMED=3` 是同一个值。
分阶段流程里前对夹轨也会置 3，因此"state == ENGAGED 即夹轨完成"的判断是错的，
必须同时检查 `active_module_mask == 0x0F`。

## 3. 已知技术债

1. `FixedFrontStagedEntryPolicy` 旧类仍保留于仓库作回归参考，但演示和集成路径
   都已收敛到 `RuntimeRailTransition`，不应再新增对旧类的产品依赖。
2. `physical_rail_clamp` / `staged_rail_entry` 场景没有 `sim_chassis_backend`，
   面板"模式"显示"等待底盘"（该场景无 `chassis_state` 发布者）。
3. 仿真接触仍是 `simulate_contact: true` 的模拟反馈 + `simulated_rail_constraint.py`
   的 PD 等效力，不是真实转矩/碰撞闭环。

## 4. 协作约定（建议，可按需调整）

分工建议：

- **方案与架构决策**由提出方写进本文件或 `docs/stage_*.md`，另一方执行前先读；
- **执行方**每次交付必须区分四级状态：`代码已改` / `自动测试通过` / `Gazebo 人工观察通过` / `实车验证通过`；
  只写了代码不能报"已完成"。
- 交接时必须给出**可复跑的命令**，不允许只说"已验证"；
- 不允许用 `git reset --hard` / `git clean` / 覆盖式恢复，工作区有大量未提交成果；
  需要回滚时用本阶段自己的 `*.bak` 或明确说明要回滚哪些文件。

### 常用命令

```bash
cd /home/lan/桌面/项目/轮轨/AT_Wheel-Rail-Navigation_ws
./tools/stage_build.sh                                   # 构建到 /tmp/at_wheel_rail_navigation/install
source /opt/ros/humble/setup.bash
source /tmp/at_wheel_rail_navigation/install/setup.bash

# 一键验收（约 6 分钟，6 项）
./tools/stage_a_acceptance.sh

# 完整任务链验收
./tools/stage_b_acceptance.sh

# 人工看画面
ros2 launch wr_gazebo physical_rail_clamp.launch.py gui:=true
ros2 launch wr_gazebo demo_rail_transition.launch.py gui:=true

# 只看夹轨是否可见
ros2 run wr_gazebo verify_staged_clamp_visibility.py --ros-args -p timeout:=60.0
```

注意：`ros2` 与 Gazebo 需要可写的 `HOME` / `ROS_LOG_DIR`。若在受限沙箱里跑，
先 `export ROS_LOG_DIR=/tmp/ros_log`，否则 rclpy 会因为无法写 `~/.ros/log` 直接失败。
