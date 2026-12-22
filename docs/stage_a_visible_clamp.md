# 阶段 A：可见的分阶段夹轨

> 日期：2026-12-10  
> 范围：仅仿真路径。未修改 `config/rail_controller.yaml`（实车配置），未做任何实车标定。  
> 对应交接文档第 5.1 节「夹轨动作不可见、不够真实」与第 6 节阶段 A。  
> 验收脚本：`tools/stage_a_acceptance.sh`（一次性跑完 6 项，本机 6/6 通过）。

## 1. 先量化问题，再说改法

交接文档只说"夹轨动作不明显"。读代码后可以算出具体数值 —— 问题不在状态机，而在三个仿真参数的组合：

| 位置 | 参数 | 原值 | 后果 |
|---|---|---|---|
| `rail_controller_sim.yaml` | `simulated_contact_angles` | 2° | 轮组最大偏转只有 2°，肉眼看不出 |
| `rail_controller_sim.yaml` | `clamp_angular_speed` | 5°/s | 2° 只需 0.4 s 扫完 |
| `rail_controller_sim.yaml` | `contact_confirm_samples` | 5 @ 50 Hz | 再加 0.1 s 确认 |
| `rail_controller_sim.yaml` | `straighten_after_simulated_contact` | true | 确认瞬间 `hold_angles=[0,0,0,0]`，动作立即消失 |

合计：**可见窗口约 0.5 s，最大偏转 2°**。状态机确实在动，但画面上没有可看的东西。

另有两处更根本的问题：

1. `physical_rail_clamp.launch.py` 使用 `auto_start_probe: true` + `initial_probe_mask: 15`，
   **四轮同时探测**，因此该入口根本没有"前部—后部"的分阶段动作，只有一次性的四轮齐探。
2. `RailEngagementState` 里定义了 `ADVANCING_REAR=11` 和 `FINAL_VERIFYING=12`，
   `demo_dashboard.py` 也早就写了"后轮上轨中""四轮终验"的中文映射，
   但**没有任何节点发布过这两个值**（全仓 grep 只有 dashboard 引用）。
   所以面板永远看不到后轮上轨和四轮终验。

## 2. 改动清单

### 2.1 `src/wr_rail_controller/config/rail_controller_sim.yaml`（仅仿真）

| 参数 | 原值 | 新值 | 原因 |
|---|---|---|---|
| `simulated_contact_angles` | 2° | 6° | 偏转可见，且仍在 10° 探测限位内 |
| `clamp_angular_speed` | 5°/s | 2°/s | 扫到 6° 需 3 s，肉眼跟得上 |
| `clamp_timeout` | 5.0 s | 9.0 s | 见下方陷阱 |
| `simulation_stage_dwell` | 新增 | 1.2 s | 接触后、确认前的可见保持 |
| `simulated_uncontactable_modules` | 新增 | `[-1]` | 故障演示；-1 表示无故障 |

**必须同时改超时，否则会踩坑**：节点里的限位超时是

```text
limit_time = clamp_max_angle / clamp_angular_speed + limit_settle_time
```

原参数 10° / 5°/s + 0.3 s = 2.3 s，小于 `clamp_timeout` 5.0 s，没事；
把速度降到 2°/s 后变成 10 / 2 + 0.3 = **5.3 s > 5.0 s**，会在轮组还没扫到位之前就判 `TIMEOUT`。
**只放慢不改超时，夹轨必然失败。**

### 2.2 `src/wr_rail_controller/wr_rail_controller/rail_controller_node.py`

1. 新增两个**仅仿真**参数，默认值 0 / `[-1]`，实车配置不受影响：
   - `simulation_stage_dwell`：接触后、确认前的保持时间。
   - `simulated_uncontactable_modules`：指定模块永不报告接触。
2. 接触后的展示停留：四轮（或前对）全部接触后，先保持 probe 位姿 `dwell` 秒再上报确认。
   停留期间反馈状态保持 `PARTIAL_CONTACT`，上层状态机（`FixedFrontStagedEntryPolicy` /
   `RuntimeRailTransition`）**不会提前推进**，因此停留是可中断的，不改变时序正确性。
3. 阶段状态发布补全（此前从未发布过）：
   - 前对已接触并保持 / 已确认 → `FRONT_VERIFIED`
   - 后轮上轨推进中 → `ADVANCING_REAR`（原来误发 `FRONT_VERIFIED`）
   - 四轮终验探测中或保持中 → `FINAL_VERIFYING`
4. 阶段日志可量化：`[stage contact_hold]`、`[stage front_confirmed]`、
   `[stage final_confirmed]`，并打印四个模块的实际角度。

### 2.3 `src/wr_gazebo/launch/physical_rail_clamp.launch.py`

新增两个启动参数（默认行为与原文件一致）：

```bash
ros2 launch wr_gazebo physical_rail_clamp.launch.py gui:=true
ros2 launch wr_gazebo physical_rail_clamp.launch.py gui:=false auto_verify:=true
ros2 launch wr_gazebo physical_rail_clamp.launch.py gui:=false uncontactable:=3   # 故障演示
```

`uncontactable` 接受 `3` 或 `1,3` 形式（FL=0 FR=1 RR=2 RL=3）。

### 2.4 新增 `src/wr_gazebo/scripts/verify_staged_clamp_visibility.py`

自动验收脚本（已在 `CMakeLists.txt` 注册）。只订阅状态话题，不参与控制，检查三件事：

1. 动作是否可见：选中模块同时超过阈值的连续时间、探测角是否在限位内；
2. 阶段顺序是否正确：前对确认 → `FRONT_VERIFIED` → 后轮上轨/四轮终验 → `FULLY_ENGAGED`；
3. 故障场景：是否按超时失败并发布 `OBSTRUCTED`。

写这个脚本时踩到一个协议陷阱，记在这里：

> `RailClampFeedback.msg` 里 `ENGAGED=3` 与 `PROBE_CONFIRMED=3` **是同一个值**。
> 前对夹轨也会把状态置 3，所以任何"`state == ENGAGED` 即夹轨完成"的判断，
> 在分阶段流程里都会在前对阶段提前成立。必须同时检查 `active_module_mask == 0x0F`。
> 现有 `verify_rail_clamp.py` 也是这样判断的（它只在四轮场景用，目前没暴露问题）。

## 3. 验收结果（本机实测，全部无界面运行）

`tools/stage_a_acceptance.sh` 一次跑完 6 项，结果：

```text
1 正常夹轨可见性: PASS
2 单轮故障退出: PASS
3 分阶段阶段可观测性: PASS
4 夹轨状态+轨道运动回归: PASS
5 分阶段进轨端到端: PASS
6 单元测试: PASS
```

### 3.1 正常夹轨（四轮同时探测）

```text
[stage contact_hold] contacts held 1.2 s before confirmation, mask=15
[stage final_confirmed] Four steering modules confirmed rail contact at
    front_left=-6.6 deg, front_right=6.4 deg, rear_right=6.4 deg, rear_left=-6.4 deg
INFO: 探测角峰值 / 可见角阈值: 6.60° / 4.00°
INFO: 选中模块同时超阈值的连续时间: 1.31 s
INFO: 上轨状态序列: VERIFYING -> FINAL_VERIFYING -> FULLY_ENGAGED
STAGED_CLAMP_VISIBILITY_VERIFICATION_PASSED
```

### 3.2 单轮故障退出

```text
t= 4.71s mask=15 TIMEOUT  contacts=●●●○ angles(FL/FR/RR/RL)=-6.6/+6.4/+6.4/-10.0
[ERROR] clamp ended without requested contacts: rear_left
INFO: 上轨状态序列: VERIFYING -> OBSTRUCTED
STAGED_CLAMP_FAILURE_EXIT_VERIFICATION_PASSED
```

RL 模块扫到 −10° 仍无接触 → `TIMEOUT` → 发布 `OBSTRUCTED` 并退出进轨流程。

### 3.3 分阶段进轨路径（前对 → 后轮上轨 → 四轮终验）

```text
--- 夹轨状态时间线 ---
  t=22.88s mask= 3 PROBING         contacts=○○○○ angles=-8.6/-9.9/-0.4/-0.3
  t=26.09s mask= 3 PARTIAL_CONTACT contacts=○●○○ angles=-6.4/+6.4/-0.4/-0.3
  t=26.19s mask= 3 PARTIAL_CONTACT contacts=●●○○ angles=-6.6/+6.4/-0.4/-0.3
  t=27.39s mask= 3 PROBE_CONFIRMED contacts=●●○○ angles=-6.6/+6.4/-0.4/-0.3
  t=27.49s mask= 3 RELEASING       contacts=●●○○ angles=-6.6/+6.4/-0.4/-0.3
  t=42.74s mask= 3 IDLE            contacts=○○○○ angles=-0.5/+0.3/-0.4/-0.3
  t=53.68s mask=15 PROBING         contacts=○○○○ angles=+0.0/-0.0/+0.0/-0.0
  t=56.89s mask=15 PARTIAL_CONTACT contacts=○●●● angles=-6.4/+6.4/+6.4/-6.4
  t=56.99s mask=15 PARTIAL_CONTACT contacts=●●●● angles=-6.6/+6.4/+6.4/-6.4
  t=58.19s mask=15 PROBE_CONFIRMED contacts=●●●● angles=-6.6/+6.4/+6.4/-6.4
--- 上轨状态序列 ---
  SENSOR_FAULT -> VERIFYING -> FRONT_VERIFIED -> ADVANCING_REAR -> VERIFYING
  -> ADVANCING_REAR -> FINAL_VERIFYING -> FULLY_ENGAGED
STAGED_CLAMP_VISIBILITY_VERIFICATION_PASSED
```

状态面板（`demo_dashboard.py` 2 Hz 采样）实际显示到的阶段：

```text
上轨=验证中     82 次
上轨=后轮上轨中  22 次
上轨=四轮终验     9 次
上轨=前轮已验证   3 次
上轨=四轮已上轨   2 次
```

即：**面板与画面动作现在能对上**，这正是交接文档 5.1 要求的"状态面板和 Gazebo 动作同步"。

### 3.4 回归：确认没有破坏已通过的结果

| 检查 | 结果 |
|---|---|
| `verify_rail_clamp.py` | `RAIL_CLAMP_VERIFICATION_PASSED` |
| `verify_rail_motion.py` | `RAIL_MOTION_VERIFICATION_PASSED`：dx=0.4904 m、dy=−0.0047 m、dyaw=0.0021 rad、停车漂移 0.51 mm、横移指令位移 0.0007 m、四轮离地 21.44–21.50 mm |
| `verify_staged_rail_entry.py` | `STAGED_RUNTIME_RAIL_ENTRY_VERIFICATION_PASSED`，7 阶段齐全：align → approach → front_probe → front_release → rear_advance → final_probe → confirmed |
| 单元测试 | 18 tests，0 errors，0 failures，0 skipped |

与交接文档记录的基线（dx 0.4930 m、横向漂移 −0.0069 m、离地 21 mm）一致，没有退化。

## 4. 边界：这一阶段证明了什么、没证明什么

已证明（仿真 + 自动验收）：

- 夹轨动作在参数上可见：6.6° 偏转、同角度连续保持 1.3 s、接触后保持 1.2 s；
- 阶段顺序正确，且状态面板能显示前轮已验证 / 后轮上轨中 / 四轮终验；
- 单轮无法接触时按超时失败并退出进轨；
- 轨道直行、横移抑制和轮胎离地没有退化；最终全工作空间 79 项测试全部通过。

未证明：

- **画面级确认**：本轮全部是无界面（`gui:=false`）运行，只做了话题级量化。
  "肉眼可见"仍需要人工在 Gazebo 里看一眼才算了结。
- **物理真实性**：仍是 `simulate_contact: true` 的模拟接触 + `simulated_rail_constraint.py`
  的 PD 等效力，不是真实转矩/碰撞闭环。
- **实车阈值**：`clamp_timeout: 9.0`、6° 接触角、1.2 s 停留全部是仿真演示值，不得写进实车配置。
- 分阶段验收已改为调用产品路径的 `RuntimeRailTransition`，不再由验收脚本自己维护另一套时序。

## 5. 后续收敛结果

阶段 B 已将演示验收与集成路径统一为
`wr_rail_controller/runtime_transition.py` 中的 `RuntimeRailTransition`。
`FixedFrontStagedEntryPolicy` 仍保留为历史回归参考，但已不在完整演示和分阶段端到端验收中使用。
完整结果见 `docs/stage_b_full_pipeline.md`。

另外两处小债：

- `RailClampFeedback` 的 `ENGAGED` 与 `PROBE_CONFIRMED` 同为 3，语义只能靠 mask 区分（见第 2.4 节）。
- `physical_rail_clamp` / `staged_rail_entry` 场景里没有 `sim_chassis_backend`，
  面板的"模式"一栏显示"等待底盘"，因为该场景没有 `chassis_state` 发布者。

## 6. 回滚

改动前的原文件已备份为 `*.stage_a.bak`：

```bash
python3 ~/桌面/项目/轮轨/dsh-轮轨/stage_a/apply_stage_a.py \
  /home/lan/桌面/项目/轮轨/AT_Wheel-Rail-Navigation_ws --revert
```

注意：`--revert` 会恢复到阶段 A 之前的状态，包括丢掉本次的
`rail_controller_node.py` 阶段状态发布改进与新增验收脚本。
