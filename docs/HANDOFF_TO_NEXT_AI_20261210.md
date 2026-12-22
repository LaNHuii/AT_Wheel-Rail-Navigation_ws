# 轮轨导航项目 · 阶段 A 交接包（2026-12-10）

> **2026-12-10 完成态补充：**本文后文保留了阶段 A 结束时的调查与待办，
> 其中“阶段 B 未完成”和“两套进轨时序待收敛”已过时。当前事实状态以
> `docs/AI_HANDOFF.md` 和 `docs/stage_b_full_pipeline.md` 为准：完整任务链已自动验收通过，
> 演示与集成均使用 `RuntimeRailTransition`，全工作空间 79 项测试通过。

> 这份文件是给"接手的 AI"看的，自包含：不需要读过之前的对话。
> 前提背景见 `/home/lan/桌面/轮轨导航项目_AI交接文档_20261210.md`；本文件只写**本轮实际做了什么、验证到什么程度、踩过哪些坑**。

---

## 0. 三十秒背景

轮轨一体底盘用于温室采摘辅助：人手工干活，底盘只负责跟人走、驮果筐。

- **自由路面**（水泥地）：可前进、横移、转向；
- **作物行轨道**（双圆管）：靠内侧圆柱滚轮压轨、外侧橡胶轮离地，**轨道内只允许纵向运动**。

核心难点是"从自由路面切换到被轨道约束"的进轨过程：四组舍轮分别探测、接触、夹紧，顺序是
**前部探测 → 前对确认 → 释放 → 后轮上轨 → 四轮终验 → 才允许轨内运动**。

---

## 1. 工程位置与运行环境

```text
工作空间：/home/lan/桌面/项目/轮轨/AT_Wheel-Rail-Navigation_ws
ROS：     Humble      Gazebo：11.10.2       Python：3.10.12
```

**路径含中文，必须用仓库自带脚本构建**（rosidl 生成器对非 ASCII 路径有问题，所以产物放 `/tmp`）：

```bash
cd /home/lan/桌面/项目/轮轨/AT_Wheel-Rail-Navigation_ws
./tools/stage_build.sh          # 产物在 /tmp/at_wheel_rail_navigation/install，约 40 s
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash
source /tmp/at_wheel_rail_navigation/install/setup.bash
```

不要用 Conda 的 Python 跑 ROS 2。

---

## 2. 本轮验证通过的功能（全部为 Gazebo 无界面自动验收，非实车）

一键复跑：`./tools/stage_a_acceptance.sh`（约 6 分钟，6 项）

```text
1 正常夹轨可见性: PASS
2 单轮故障退出: PASS
3 分阶段阶段可观测性: PASS
4 夹轨状态+轨道运动回归: PASS
5 分阶段进轨端到端: PASS
6 单元测试: PASS
```

### 2.1 夹轨动作"可见"

| 指标 | 实测 |
|---|---|
| 四轮接触角 | FL −6.6° / FR +6.4° / RR +6.4° / RL −6.4° |
| 探测角峰值 | 6.60°（限位 10°） |
| 选中模块同角度连续保持 | 1.31 s |
| 接触确认前的展示停留 | 1.2 s |
| 夹轨状态序列 | `PARTIAL_CONTACT → PROBE_CONFIRMED` |
| 上轨状态序列 | `VERIFYING → FINAL_VERIFYING → FULLY_ENGAGED` |

改动前：接触角 2°、探测速度 5°/s、确认后立刻回正，**可见窗口约 0.5 s，肉眼不可辨**。

### 2.2 分阶段顺序真的按设计推进

分阶段进轨路径（`demo_rail_transition.launch.py`）实测时间线：

```text
t=22.88s mask= 3 PROBING          contacts=○○○○ angles=-8.6/-9.9/-0.4/-0.3   ← 前对开始探测
t=26.09s mask= 3 PARTIAL_CONTACT  contacts=○●○○ angles=-6.4/+6.4/-0.4/-0.3   ← 逐轮独立接触
t=26.19s mask= 3 PARTIAL_CONTACT  contacts=●●○○ angles=-6.6/+6.4/-0.4/-0.3
t=27.39s mask= 3 PROBE_CONFIRMED  contacts=●●○○ angles=-6.6/+6.4/-0.4/-0.3   ← 前对确认
t=27.49s mask= 3 RELEASING        contacts=●●○○                               ← 释放前对
t=42.74s mask= 3 IDLE             contacts=○○○○                               ← 后轮上轨推进
t=53.68s mask=15 PROBING          contacts=○○○○                               ← 四轮终验
t=56.99s mask=15 PARTIAL_CONTACT  contacts=●●●● angles=-6.6/+6.4/+6.4/-6.4
t=58.19s mask=15 PROBE_CONFIRMED  contacts=●●●●                               ← 全部确认
```

上轨状态序列：

```text
SENSOR_FAULT → VERIFYING → FRONT_VERIFIED → ADVANCING_REAR → VERIFYING
             → ADVANCING_REAR → FINAL_VERIFYING → FULLY_ENGAGED
```

状态面板（`demo_dashboard.py`，2 Hz 采样）实际显示到的阶段次数：

```text
上轨=验证中 82 / 上轨=后轮上轨中 22 / 上轨=四轮终验 9 / 上轨=前轮已验证 3 / 上轨=四轮已上轨 2
```

**"状态面板与画面动作同步"这一条，本轮才第一次真正做到**（原因见坑 B-3）。

### 2.3 单轮无法接触时停车并退出进轨

新增故障注入 `uncontactable:=3`（RL 永不报告接触）：

```text
t= 4.71s mask=15 TIMEOUT  contacts=●●●○ angles(FL/FR/RR/RL)=-6.6/+6.4/+6.4/-10.0
[ERROR] clamp ended without requested contacts: rear_left
上轨状态序列: VERIFYING -> OBSTRUCTED
```

即：扫到 −10° 仍无接触 → 判超时 → 发布 `OBSTRUCTED` → **不进入** `ON_RAIL`，不允许纵向运动。

### 2.4 回归：确认没有破坏既有成果

| 检查 | 实测值 | 判据 |
|---|---|---|
| `verify_rail_motion.py` | dx=0.4904 m、dy=−0.0047 m、dyaw=0.0021 rad | 漂移 <50 mm、偏航 <0.10 rad |
| 停车漂移（2 s） | 0.51 mm | <20 mm |
| 轨道内横移指令被拒 | 位移 0.0007 m | <10 mm |
| 外侧轮胎离地 | 21.44–21.50 mm | >0.2 mm |
| `verify_rail_clamp.py` | PASSED | — |
| `verify_staged_rail_entry.py` | PASSED，7 阶段齐全 | align→approach→front_probe→front_release→rear_advance→final_probe→confirmed |
| 单元测试 | 76 tests，0 errors，0 failures，0 skipped | 与改动前一致 |

改动前基线：dx 0.4930 m、横向漂移 −0.0069 m、离地约 21 mm —— **无退化**。

---

## 3. 本轮完善/新增的场景

1. **`physical_rail_clamp.launch.py` 新增两个启动参数**
   - `uncontactable:=3`（或 `1,3`，FL=0 FR=1 RR=2 RL=3）：故障演示，指定模块永不接触；
   - `auto_verify:=true`：随场景自动启动夹轨可见性验收。
   - 默认行为与原文件完全一致，`gui` 参数保持不变。
2. **新增验收脚本 `verify_staged_clamp_visibility.py`**（已注册进 `CMakeLists.txt`）：
   只订阅话题、不参与控制，判定"动作是否可见 + 阶段顺序是否正确 + 失败能否退出"。
3. **新增一键验收 `tools/stage_a_acceptance.sh`**：6 项串跑，每项给 PASS/FAIL。
4. **补全面板可显示的上轨阶段**：`FRONT_VERIFIED` / `ADVANCING_REAR` / `FINAL_VERIFYING`
   这三个值此前**从未被任何节点发布过**（详见坑 B-3）。
5. **阶段日志可量化**：`[stage contact_hold]`、`[stage front_confirmed]`、
   `[stage final_confirmed]`，均打印四个模块的实际角度。

---

## 4. 踩过的坑（接手的 AI 必须避免）

分成两类：**A = 项目逻辑/判据坑**（换任何环境都会踩），**B = 运行环境/工具坑**（换环境可能不同，但症状很像 bug，别浪费时间）。

### A 类：项目逻辑与判据坑

**A-1　`clamp_timeout` 与 `limit_time` 强耦合，只改探测速度必炸**

```text
limit_time = clamp_max_angle / clamp_angular_speed + limit_settle_time
```

原参数：10° / 5°/s + 0.3 s = 2.3 s < `clamp_timeout` 5.0 s，正常。
把速度降到 2°/s 做"慢动作"后：10 / 2 + 0.3 = **5.3 s > 5.0 s**，
轮组还没扫到位就被判 `TIMEOUT`，夹轨必然失败。
**做法**：任何调整 `clamp_angular_speed` / `clamp_max_angle` 的改动，都要重算 `limit_time` 并同步 `clamp_timeout`。

**A-2　`Engaged` 与 `ProbeConfirmed` 是同一个枚举值（=3）**

`RailClampFeedback.msg` 里：

```text
uint8 ENGAGED=3
uint8 PROBE_CONFIRMED=3      ← 同一个值
```

分阶段流程里，**前对夹轨也会把状态置 3**。所以"`state == ENGAGED` 即夹轨完成"这个判断在分阶段场景下会提前成立。
**做法**：必须同时检查 `active_module_mask`：只有 `mask == 0x0F`（全四轮）才算终态。
本轮我写的验收脚本就是因为这点，第一次在"前对确认"处误判成功。

**A-3　有三个阶段状态从来没人发布过（验证者与被验证者同源）**

`RailEngagementState` 里 `FRONT_VERIFIED=10`、`ADVANCING_REAR=11`、`FINAL_VERIFYING=12`，
`demo_dashboard.py` 连中文名（"前轮已验证""后轮上轨中""四轮终验"）都写好了，
但全仓 grep 只有 dashboard 引用 —— **没有任何节点发布过 11 和 12**。

后果：进轨是否真的走了"前对→后进→四轮终验"这个顺序，只能靠 `verify_staged_rail_entry.py`
自己打印的阶段字符串自证，而**打印阶段字符串的逻辑就是编排逻辑本身**，等于自己给自己发合格证。
**做法**：阶段状态必须由控制器依据真实反馈（选定掩码 + 接触位图 + 夹轨状态）计算并发布；
验收脚本只订阅话题，不参与控制、不自己产生阶段名。

**A-4　`physical_rail_clamp` 入口根本没有分阶段动作**

它用 `auto_start_probe: true` + `initial_probe_mask: 15` → **四轮一次性齐探**。
想演示"前部→后部"必须走 `staged_rail_entry` / `demo_rail_transition`。
**做法**：不要在这个入口上验收分阶段顺序，也不要为此改它的默认行为（它有自己的验收语义）。

**A-5　"把动作改慢/改大"其实是改了仿真的接触判定阈值**

`simulated_contact_angles` 从 2° 改到 6°，改的不是"看起来的角度"，而是**仿真里判定"接触了"的门槛**。
这属于功能参数改动，不是纯展示调参，必须显式说明，不能包装成"只是让它好看点"。
**做法**：任何仿真演示参数改动，都要在文档里写清"这是仿真值、不得写进实车配置"，并说明它改变了什么判定。

**A-6　验收脚本统计探测角，不能把对齐阶段的舍轮角度算进去**

进轨前的对准阶段，底盘为了横移/纠偏会把舍轮转到 ±70° 以上。
如果验收脚本对所有帧取 `max(|angle|)`，会得到"探测角 70.24° 超过 10° 限位"的假失败。
**做法**：探测角统计必须同时满足三个条件：① 状态属于探测/确认态；② **已出现至少一个接触**；
③ 只统计**当前夹轨任务选中的模块**（`active_module_mask` 展开），不统计未参与的模块。

**A-7　保持时间统计必须逐帧断链，否则会跨阶段连成一段**

前对探测与四轮终验之间隔着释放、后轮上轨一段很长的空档。
如果统计循环用 `if not any(contacts): continue` 跳过空档帧，两个阶段会被连成一段，
我第一版就得到了"连续保持 31.60 s"这种明显失真的数字。
**做法**：逐帧遍历，**任何**不满足"选中模块全部超过阈值"的帧都要打断连续段，
包括"无接触""非探测态"的帧。

### B 类：运行环境与工具坑

**B-1　`/tmp` 可能是每次命令的临时视图，构建产物会凭空消失**

症状：构建明明成功并打印了 overlay 路径，下一条命令 `ls /tmp/at_wheel_rail_navigation/install` 却说没有该目录；此前跑通的测试突然报 "Has this package been built before?"。
根因：受限沙箱给每条命令一个临时 `/tmp`。**这不是项目 bug。**
**做法**：① 构建与运行必须在同一进程内完成（一条命令 / 一个后台作业）；
② 若权限放开后 `/tmp` 变为真实持久目录，先做一次跨命令的写读探测确认；
③ 如需持久，用 `WR_NAV_ARTIFACT_ROOT` 指到真实磁盘路径（注意仍要 ASCII 路径）。

**B-2　`HOME` 只读会导致 `ros2` 命令静默失效**

症状：`ros2 topic list` 只输出一行 `Failed opening file /home/xxx/.ros/log/python3_xxxx.log for writing: Read-only file system`，然后**什么都没有**，看起来像"节点没起来"。
**做法**：先 `export ROS_LOG_DIR=/tmp/ros_log`（可写目录）。
同理 Gazebo 需要可写 HOME，`rail_simulation.py` 已给 Gazebo 单独设了 `HOME=/tmp/wr_gazebo_demo_home`，
但 **`ros2 launch` 自身和其它节点用的是外层 HOME**，仍需 `ROS_LOG_DIR`。

**B-3　`pkill -f "ros2 launch"` 会杀掉自己**

症状：后台脚本运行到清理阶段突然被 SIGTERM，日志只剩半截。
根因：`pkill -f` 匹配的是完整命令行，而脚本自身的命令行（或 heredoc 内容）里就包含 `ros2 launch`。
**做法**：用正则避免自匹配：`pkill -f "[r]os2 launch"`、`pkill -f "[r]os2 run"`。
更稳的做法是记录 PID 并 kill，而不是按名字杀。

**B-4　残留 `gzserver` 占住 11345，新实例 `exit code 255` 且几乎无错误输出**

症状：`gzserver` 起来就死，launch 日志里只有 `process has died ... exit code 255`，
后面一串 `spawner` 报 `Could not successfully call service /controller_manager/list_controllers`。
**做法**：启动前确认端口空：

```bash
ss -tln | grep 11345 || echo "free"
```

并彻底清理：`pkill -f gzserver; pkill -f gzclient; pkill -f "[r]os2 launch"`，等端口释放再起。

**B-5　上一轮会话可能留下"一直发速度指令"的进程**

本轮接手时发现：上一轮遗留了一个 `ros2 topic pub --rate 10 /cmd_vel`（持续发 0.10 m/s）
和一个卡住的 `ros2 service call /gazebo/get_link_state`，仿真车在画面外一直跑。
**做法**：接手第一件事是 `ps aux | grep -Ei "gazebo|ros2"`，
**确认没有残留的仿真与发指令进程**再开始；跑完自己也要清理干净。

**B-6　不要用 `git reset --hard` / `git clean`**

工作区有 50+ 项未提交改动，是长期持续开发的成果。
**做法**：只改明确范围内的文件；需要回滚就用自己的 `*.bak` 或说明要回滚哪几个文件。

**B-7　本地备份文件会污染 `git status`**

本轮留了 4 个 `*.stage_a.bak` 用于回滚，已加进 `.gitignore`。
**做法**：各类临时备份、产物目录一律进 `.gitignore`，避免被误提交。

---

## 5. 不许破坏的不变量（改动后必须复跑）

```bash
cd /home/lan/桌面/项目/轮轨/AT_Wheel-Rail-Navigation_ws
./tools/stage_a_acceptance.sh      # 6 项全 PASS 才算没破坏基线
```

| 不变量 | 判据 |
|---|---|
| 轨道直行不漂移 | 横向 <50 mm（实测 ~5 mm）、偏航 <0.10 rad |
| 停车不漂移 | 2 s 位移 <20 mm（实测 ~0.5 mm） |
| 轨道内禁止横移 | vy=0.08 m/s 造成的位移 <10 mm（实测 ~0.8 mm） |
| 外侧橡胶轮离地 | 四轮 clearance >0.2 mm（实测 ~21.4 mm） |
| 夹轨动作可见 | 选中模块同角度连续保持 ≥0.8 s（实测 1.31 s） |
| 夹轨失败可退出 | 单轮不可接触 → TIMEOUT → 发布 OBSTRUCTED |
| 单元测试 | 76 tests，0 failure |

---

## 6. 本轮改动文件清单

| 文件 | 改动 |
|---|---|
| `src/wr_rail_controller/config/rail_controller_sim.yaml` | 接触角 2°→6°、探测速度 5°/s→2°/s、`clamp_timeout` 5→9 s、新增 `simulation_stage_dwell: 1.2`、`simulated_uncontactable_modules: [-1]` |
| `src/wr_rail_controller/wr_rail_controller/rail_controller_node.py` | 新增两个仅仿真参数；接触后确认前的可中断停留；补发 `FRONT_VERIFIED`/`ADVANCING_REAR`/`FINAL_VERIFYING`；阶段日志带角度 |
| `src/wr_gazebo/launch/physical_rail_clamp.launch.py` | 新增 `uncontactable` / `auto_verify` 启动参数（默认行为不变） |
| `src/wr_gazebo/CMakeLists.txt` | 注册新验收脚本 |
| `src/wr_gazebo/scripts/verify_staged_clamp_visibility.py` | **新增**：夹轨可见性 + 阶段顺序 + 失败退出验收 |
| `tools/stage_a_acceptance.sh` | **新增**：6 项一键验收 |
| `docs/stage_a_visible_clamp.md` | **新增**：本轮改动的完整记录与数据 |
| `docs/AI_HANDOFF.md` | **新增**：双向交接说明（状态/不变量/技术债/协作约定） |
| `.gitignore` | 追加 `*.stage_a.bak` |

**实车配置 `config/rail_controller.yaml` 未改动。** 原文件备份为 `*.stage_a.bak`（4 个，已 gitignore）。

---

## 7. 本轮**没有**验证的东西（不要声称完成）

- **没有做画面级确认**：本轮全程 `gui:=false`，只做了话题级量化。
  "肉眼可见"仍需人工在 Gazebo 里看一次：`ros2 launch wr_gazebo physical_rail_clamp.launch.py gui:=true`
- **没有验证物理真实性**：接触仍是 `simulate_contact: true` 造出的模拟布尔量，
  夹持反力仍是 `simulated_rail_constraint.py` 的 PD 等效力，**不是真实转矩/碰撞闭环**。
- **没有实车标定**：6° 接触角、9 s 超时、1.2 s 停留全是仿真演示值。
- **没有接入真实视觉与雷达**：人物跟随仍用模拟 `TrackedPerson` 输入；轨道入口识别未进入实时闭环。
- **没有验证完整任务链**：跟随 → 进轨 → 轨内 → 离轨 → 恢复跟随 → 遥控接管，
  仍未在同一次运行中连续验收（这是阶段 B 的内容）。
- **验收阈值是自选的**：`min_visible_angle_deg=4.0`、`min_hold_time=0.8` 没有需求来源，
  是工程判断值，可按需调整。

---

## 8. 已知技术债（下一阶段开工前应先决策）

**最大的一个：两套进轨状态机并存**，同一业务流程有两份实现。

| 实现 | 位置 | 谁在用 |
|---|---|---|
| `FixedFrontStagedEntryPolicy` | `wr_rail_controller/transition_logic.py` | `verify_staged_rail_entry.py`（**演示脚本自己当编排器**） |
| `RuntimeRailTransition` | `wr_rail_controller/runtime_transition.py` | `rail_transition_node`（`person_follow_workflow` / `real_vehicle` 集成路径） |

两者阶段划分一致，但参数、容差、发命令时机不同。
阶段 B 要求"把进轨—轨内—离轨在同一次运行中串起来"，在此之前应先把编排逻辑收敛到
**产品代码里的一套实现**，否则"演示通过的时序"和"集成时的时序"不是同一件事。

其余小债：

- `RailClampFeedback` 的 `ENGAGED` 与 `PROBE_CONFIRMED` 同为 3，语义只能靠 mask 区分（坑 A-2）；
- `physical_rail_clamp` / `staged_rail_entry` 场景没有 `sim_chassis_backend`，
  面板"模式"一栏显示"等待底盘"（该场景无 `chassis_state` 发布者）；
- 分阶段编排逻辑住在验收脚本里，不在产品代码。

---

## 9. 给下一个 AI 的第一小时建议

1. 读本文件 + `docs/AI_HANDOFF.md` + `docs/stage_a_visible_clamp.md`。
2. `git status --short` 看清已有改动，**禁止清理**。
3. `ps aux | grep -Ei "gazebo|ros2"` 确认没有上一轮残留的仿真和发指令进程（坑 B-5）。
4. `./tools/stage_build.sh` 后 `./tools/stage_a_acceptance.sh`，确认 6 项仍全 PASS —— 先有基线再动手。
5. 请人在 `gui:=true` 下看一眼夹轨动作，把"肉眼可见"这一条真正了结。
6. 再决定：先收敛两套状态机，还是直接推进阶段 B（完整任务链连续验收）。
