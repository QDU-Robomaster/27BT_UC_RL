> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 哨兵接口数据流

本文回答一个问题：**决策层的每个输入输出走的是哪条接口、消息长什么样、怎么确认它真的有数据。**

设计原则（这是硬要求，不是风格偏好）：

1. **所有信息都从真实 ROS 话题进出。** 决策层里没有任何进程内注水通道。
   以前 `use_ros_ports:=false` 会走 `DemoPorts` + 内置 `demo_config()`，那条路径已删除。
2. **仿真也只通过真实接口进来。** `tools/arena_ros_bridge.py` 扮演实车上的定位/裁判/雷达/
   自瞄/导航/折叠这些部件，把仿真真值发成同样的 ROS 话题，再把决策层的指令翻译回仿真动作。
3. **`DebugPorts` / `StubPorts` 只给单元测试用**，节点里没有任何分支会走到它们。

---

## 1. 总览

```
                    ┌────────────────────────── tools/arena_ros_bridge.py ─────────────────────────┐
                    │  扮演：定位 / 裁判 / 雷达 / 自瞄 / 导航控制器 / 折叠机构                      │
   Arena-1 仿真     │                                                                              │
  (Rust 物理引擎)   │   Match.observation()  ──►  发 8 个输入话题  ──►  sentry_decide  ──►  收 9 个输出话题
   28 × 15 m        │                                                                     │        │
                    │   Match.step(commands) ◄── 翻译成 Arena 动作 ◄───────────────────────┘        │
                    └──────────────────────────────────────────────────────────────────────────────┘
                                                        │
                                                        ▼
                                          tools/iface_monitor.py
                                    订阅 /sentry/iface_status 渲染实时表
```

**没有第三条通路。** 仿真数据进决策层的唯一入口是那 8 个话题；决策层影响仿真的唯一出口是那 9 个话题。

---

## 2. 数据源开关 `data_source`

节点参数，取值 `sim` / `real`，**默认 `real`**（安全优先）。

| | `data_source:=sim` | `data_source:=real` |
|---|---|---|
| 用哪张话题表 | `decision.yaml` 的 `topics.sim` | `decision.yaml` 的 `topics.real` |
| 消息类型 | 完全相同 | 完全相同 |
| 数据通路 | 真实 ROS 话题 | 真实 ROS 话题 |
| 仿真数据守卫 | 关闭 | **开启** |
| 启动日志 | `WARN ==== 数据源 = sim（仿真/模拟）==== …不得用于实车` | `INFO ==== 数据源 = real（实车）==== 已开启仿真数据守卫` |

**这个开关只是换话题表，不是换实现。** 所以"打开接仿真、关掉接实车"不会改变任何解析逻辑，
上实车前只需要把 `topics.real` 里的 `TO_FILL` 逐项填成接口组给的真名。

### 仿真数据守卫（`real` 模式）

`RosPorts::enable_data_source_guard()` 订阅 `/sentry/data_source`（`std_msgs/String`）。
一旦收到内容恰好为 `sim`：

- 把 `ref_.valid` 置为 `false`；
- 既有的 Guard 于是按"裁判数据不可信"把 `target_point` 置 `-1` —— **车停下**；
- 限流 2 s 打一条 `ERROR` 提示可能误启动了仿真桥。

> 为什么用"作废裁判快照"而不是新加刹车：Guard 的这条路径已经存在且有测试覆盖，
> 复用它比新增一条停车逻辑更可靠。**已实测**：`real` 模式下同时起桥，决策层立即报错并停车。

---

## 3. 决策层订阅的 9 条（数据流方向：外部 → 决策层）

话题名以 `topics.sim` 为例；`topics.real` 里同名占位，待接口组确认。

| # | `Ports` 方法 | 话题 | 消息类型 | 关键字段 | 仿真侧来源 | 正常频率 |
|---|---|---|---|---|---|---|
| 1 | `nav_status()` | `/nav_status` | `std_msgs/Int32` | 0 idle / 1 running / 2 success / else failure | 桥的 `NavController` | 10 Hz |
| 2 | `odom()` | `/odom` | `nav_msgs/Odometry` | `pose.position.x/y`、`pose.orientation`(yaw)、`twist` | 哨兵真值经坐标映射 | 10 Hz |
| 3 | `current_region()` | `/current_region` | `std_msgs/Int32` | 0–4；**-1 = 定位侧没给** | **默认不发**；`--region-source nearest_point` 时由桥按"最近已标注点"编（仿真替身，非真实接口） | 10 Hz |
| 4 | `gimbal_angle()` | `/yawmotor_angle` | `std_msgs/Float32` | 弧度，相对底盘 | `aim − heading` | 10 Hz |
| 5 | `fold_state()` | `/gimbal_fold_state` | `std_msgs/Int32` | 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 | 引擎真实机构状态 `transform_progress`（无执行器的型号读 `crouched`） | 10 Hz |
| 6 | `referee()` | `/referee/summary` | `std_msgs/Float64MultiArray` | 见 §5 | 仿真 `referee` + `bases` + `teams` | 10 Hz |
| 7 | 自瞄视图 | `/sentry/aim_targets` | `std_msgs/Float64MultiArray` | 见 §6 | 视野内敌人 | 10 Hz |
| 8 | `radar_*()` | `/sentry/radar_snapshot` | `rm2026_vision_interface/SentryRadarSnapshot` | 见 §7 | `enemies` + `robots` + `outposts` | 10 Hz |
| 9 | 数据源声明 | `/sentry/data_source` | `std_msgs/String` | `sim` / `real` | 桥（每 1 s） | 1 Hz |

**读者要注意的两点：**

- `current_region` 是**唯一**的"我在哪片区域"来源。决策层明确规定不许按坐标自己猜
  （区域是拓扑概念："没有任何 free 边，所有跨区域移动都必须过洞"）。
  **仿真里桥默认不发这个码**，决策层退回 `start_region` + TunnelAction 的过洞记账。
  `--region-source nearest_point` 会按"离车最近的已标注点"编一个码，那是**桥发明的
  仿真替身**，真实定位侧不会这么算（它有自己的位姿和地图拓扑），只在单独调试区域
  相关行为时打开；且**区域翻转不等于过洞**，验收请用 `TunnelMonitor` 的几何判据。
- `stamp_ms` 一律由适配层用**本地到达时刻**打（GEN-03）。跨源时间戳不可比；如果照抄发送方
  的时间戳，`ref_age_ms` 会算成天文数字，Guard 会立刻停车。

---

## 4. 决策层发布的 10 条（数据流方向：决策层 → 外部）

| # | `Ports` 方法 | 话题 | 消息类型 | 关键字段 | 桥怎么用 |
|---|---|---|---|---|---|
| 1 | `nav_set_goal()` | `/goal_pose` | `geometry_msgs/PoseStamped` | `frame_id="map"`，`pose.position.x/y` | 转成 Arena 目标点交给 `NavController` |
| 2 | `nav_cancel()` | `/nav_cancel` | `std_msgs/Empty` | — | 清掉当前导航目标 |
| 3 | `base_velocity()` | `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` 前、`linear.y` 左、`angular.z` 逆时针 | 场地系 → Arena 系，除车速得单位方向 |
| 4 | `base_mode()` | `/move_mode` | `std_msgs/Int32` | 0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW | 只记录；仿真不区分底盘模式 |
| 5 | `base_spin()` | `/cmd_spin` | `std_msgs/Float32` | rad/s | → Arena `yaw_rate`（钳到 ±12） |
| 6 | 云台目标 | `/target_euler` | `std_msgs/Float32MultiArray`(9) | 只建发布器，当前不发 | — |
| 7 | `fold_set()` | `/gimbal_fold_cmd` | `std_msgs/UInt8` | 1 折叠 / 2 展开（0 = 保持，不发） | 驱动 `FoldMechanism` |
| 8 | `buy_ammo()` | `/sentry/buy_ammo` | `std_msgs/Int32` | 单位「发」 | → `buy_ammo={amount, remote:true}` |
| 9 | `buy_hp()` | `/sentry/buy_hp` | `std_msgs/Int32` | 单位「点」 | → `remote_heal=true` |
| 10 | `aim_set()` | `/sentry/attack_cmd` | `std_msgs/Int32MultiArray`(4) | `[type, id, fire, free_fire]` | 按 `id` 找敌人，算绝对 `aim`，置 `fire` |
| — | 接口统计 | `/sentry/iface_status` | `std_msgs/String` | 一行 JSON，见 §8 | 被 `tools/iface_monitor.py` 消费 |

---

## 5. `/referee/summary` 字段顺序

`Float64MultiArray`，至少 10 个元素；11、12 可选（`ports_adapter.cpp` 按长度判断）。

| 下标 | 含义 | 单位 | 缺省 |
|---|---|---|---|
| `[0]` | `game_progress` 比赛进程 | 0 未开始 / 4 进行中 / 5 结束 | 0 |
| `[1]` | 己方血量 | 点 | — |
| `[2]` | 血量上限 | 点 | — |
| `[3]` | 剩余弹丸 | 发 | — |
| `[4]` | 金币（经济） | 枚 | — |
| `[5]` | 己方前哨血量 | 点 | — |
| `[6]` | 己方前哨占领状态码 | 编码**未确认**（`core.cpp` 有 `TO_FILL`） | — |
| `[7]` | `[6]` 是否可信 | 非 0 = 有效 | 0 |
| `[8]` | 阶段剩余时间 | s | — |
| `[9]` | 发送方采样时刻 | ms | — |
| `[10]` | 己方基地血量（可选） | 点 | -1 未知 |
| `[11]` | 己方前哨控制度（可选） | 度 | -1 未知 |

**少于 10 个元素整帧丢弃**（计入 `dropped`）。缺字段按"未知"处理，**绝不用 0 填充**（GEN-05）。

> 仿真侧 `[6]/[7]/[11]` 现在填的是 Arena 真实的 `control` 控制度（0–100），因为裁判协议的
> 2-bit 编码还没确认。这是**诚实的选择**：给真值比编一个枚举更可靠。实车接入时必须换回协议定义。

---

## 6. `/sentry/aim_targets` 字段顺序

`Float64MultiArray`，变长，最多 5 组：

```
[count, (id, tracking, distance_m, bearing_body, stamp_us) × count]
```

`bearing_body` 是**车体系**方位角（0 = 正前，逆时针为正），不是场地系绝对角。
短帧整帧丢弃。与雷达快照不同，这里**没有** `visible`/`alive` 语义，只表示"自瞄当前跟得到的目标"。

`stamp_us` 是**这一帧观测的时刻**（仿真时钟 µs），不是发布时刻——原来填 `time.time()`
等于把目标永远报成"刚看到"，已改。`tracking` 由桥填 1 是因为这份列表本身只包含引擎
判定"本车相机看得到"的敌人（`observation.enemies` 已按视野/LOS 过滤）；仿真里没有独立
的跟踪器进程，若将来接入真实 ArmorTracker，这一位应由它自己给。

---

## 7. `/sentry/radar_snapshot` 校验规则

适配层对每一帧都做严格校验，**不合规的槽位整槽丢掉**（计入 `dropped`）：

- `header.frame_id` 必须等于 `radar_frame_id`（当前为 `referee_field`），否则整帧丢；
- `source_age_ms` 必须有限且非负；
- `faction` 表示己方，只能是 `FACTION_RED` / `FACTION_BLUE`，并且必须与开局人工指定的 `own_team` 一致；
- 敌人槽：`known` 为真、`robot_type == roles[i]`、`robot_id == id_base + roles[i]`、坐标有限；
  `roles = {1,3,4,6,7}`（重装/步兵/步兵/空中/哨兵，2027 阵容），**红方 `id_base = 100`、蓝方 `= 0`**；
- 队友槽：`known` 为真、坐标有限、`lane ≤ 2`；
- 前哨槽：`known` 为真、`owner ≤ 3`、`hp ≥ -1`、`control ≤ 100`；
- 旧帧保护：`pipeline_epoch` 变化即作废；`sequence` 不大于上一帧则丢；年龄超过 `radar_lost_ms` 丢。

> 桥的 `publish_radar()` 按同一契约填写。己方为 blue 时，`faction = FACTION_BLUE`，
> 敌方为 red，敌人 ID 是 1/3/4/7；己方为 red 时，敌人 ID 是 101/103/104/107。
> 裁判 robot_id 不确认、覆盖或否决这个人工队色。
>
> **雷达数据必须取全场真值，不能用 `obs["enemies"]`。** 后者是引擎按 `seen` 过滤过的
> **本车摄像头视野**（实测一局里只有 1 台），拿它当雷达会漏掉大半敌人。桥现在用
> `match.step()` 返回的全场帧里的 `robots` 列表。这个问题是查接口看板时发现的。
>
> **空中不报。** 2027 阵容 = 1 重装 / 3 步兵 / 4 步兵 / 6 空中 / 7 哨兵
> （引擎 `snapshot["roster"]` = `{"blue":[1,3,4,6,7],"red":[1,3,4,6,7]}`，与官方
> `rules.adaptations.roles` 一致）。空中 `damageable=false`，哨兵打不到它；而决策层挑
> 目标是"最近可见敌人"，把它放进雷达会让哨兵去锁一个打不死的目标。所以雷达只报
> 地面 4 台，队友只报地面 3 台（哨兵自己不算）。

---

## 8. `/sentry/iface_status` —— "每条接口都能看到数据流"

1 Hz 发布，`std_msgs/String`，内容是一行 JSON：

```json
{"data_source":"sim","sim_source_seen":true,"guard_triggered":false,
 "links":[{"name":"odom","topic":"/odom","type":"nav_msgs/msg/Odometry",
           "dir":"in","count":260,"rate_hz":10.01,"age_s":0.06,"dropped":0}, ...]}
```

| 字段 | 含义 |
|---|---|
| `data_source` | 当前模式（`sim` / `real`） |
| `sim_source_seen` | 是否听到过有人自称 `sim`（原始事实） |
| `guard_triggered` | **危险信号**：`real` 模式下听到了 `sim`。只有这个为真才该报警 |
| `dir` | `in` = 决策层订阅；`out` = 决策层发布 |
| `count` | 累计帧数（从启动算起） |
| `rate_hz` | 最近一个统计窗口的实测频率 |
| `age_s` | 距最近一帧多少秒；`-1` = 一帧都没收到过 |
| `dropped` | 帧到了但内容非法被丢弃的次数 |

看板：

```bash
python3 tools/iface_monitor.py                 # 持续刷新
python3 tools/iface_monitor.py --once          # 打一张表就退出
python3 tools/iface_monitor.py --stale-warn 1.0
```

看板把"订阅接口没数据 / 陈旧"标红、"丢过帧"标黄、出向接口压暗。
**这是判断"接口到底通没通"的唯一手段**——日志只会在出错时说话，看板会告诉你"安静地什么都没发生"。

---

## 9. 怎么跑

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# 终端 1：仿真桥（自带 Arena-1，会打印仿真数据源警告）
python3 tools/arena_ros_bridge.py --own-team blue --duration 420 --seed 1

# 终端 2：决策层
ros2 run sentry_decide sentry_decide_node --ros-args \
  -p data_source:=sim \
  -p own_team:=red -p config_file:=$(ros2 pkg prefix sentry_decide)/share/sentry_decide/config/decision.yaml

# 终端 3：接口数据流
python3 tools/iface_monitor.py
```

桥的参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `--own-team` | `blue` | 我方在 Arena 的队名；决定坐标映射（`blue` → `(x, 15−y)`，`red` → `(28−x, y)`） |
| `--seed` / `--duration` | `1` / `420` | 仿真种子与时长 |
| `--region-source` | `none` | 区域码来源；默认不发（决策层用 `start_region` + 过洞记账）。`nearest_point` = 仿真替身，仅调试用 |
| `--speed` | `1.0` | 仿真倍速 |
| `--no-realtime` | 关 | 不限速，尽可能快跑完（回归用） |
| `--fold-delay` | `0.6` | 折叠/展开耗时，s |
| `--arrive-m` | `0.35` | 导航到达判定距离，m |

---

## 10. 坐标映射（实测，不是猜的）

Arena 场地 28 × 15 m，`Arena_y` 向下；决策层场地系 `y` 向上。映射是**单轴镜像**：

| 我方 = Arena | 映射 | 验证（我方基地应落在 25.59, 7.50） |
|---|---|---|
| `blue`（默认） | `场地 = (x, 15 − y)` | blue_base (25.589, 7.5) → (25.589, 7.5) ✔ |
| `red` | `场地 = (28 − x, y)` | red_base (2.411, 7.5) → (25.589, 7.5) ✔ |

镜像翻转手性，所以角度要取反：`blue` 下 `yaw_场地 = −yaw_Arena`，`red` 下 `π − yaw_Arena`。

实测误差（我方 = blue）：基地 0.001 m、堡垒 0.001 m、前哨 0.004 m、补给区 0.000 m、制高点 0.000 m、
6 条隧道 0.02–0.13 m。独立佐证：STL 实测 `Arena_y = 15.5 − STL_y`，与上表一致。

---

## 11. 已知限制（明确标注，不猜）

1. **折叠是引擎里的真实机构，不是桥编的时序。** 带 `transform_allowed` 的型号（2732、2773）
   由引擎按 `transform_time_s` 推进 `transform_progress`，桥只发指令、状态一律读回引擎
   （见 §3 第 5 行与 §6）。**折叠失败也是真的**：顶上不够高时引擎拒绝推进，进度卡在中间，
   决策层看到"折叠中"并按时序兜底。无执行器的型号（2771）走引擎的 `crouch` 分支。
   > 历史更正：本文档曾写"Arena 没有折叠机构、桥按 `--fold-delay` 模拟"，那是错的——
   > 上游引擎已有 `transform_allowed`/`transform_progress`，桥的计时器回报"已折叠"是在编数据。
2. **200 mm 台阶：额定底盘都能上，靠引擎的爬台阶助力（`step_climb_m`）。** 助力对轮式与
   轮腿式一视同仁，因为两者卡住的原因相同：轮球/麦轮都落在台阶立面之前，向下的射线看不到
   上层地面，光靠轮胎或腿弹簧撬不过棱边。三个额定型号均已验证：
   - 2773（麦轮）：制高点三级台阶、六个隧道双向可过（12/12，测试
     `folded_sentry_passes_all_six_tunnels_in_both_directions`）。
   - 2731 / 2772（轮腿）：同样靠助力登顶（测试 `rated_chassis_climb_the_three_highland_steps` 覆盖
     2731/2772/2773 三型号，`wheel_legged_robots_climb_the_rated_edge` 覆盖 197 mm 梯形棱边）。
   - **过隧道是另一回事，只有能折叠的型号过得了**：2773/2732 有 `transform_allowed`，折叠后
     12/12 双向通过；**2731、2772 的 `transform_allowed = false`，展开状态过不了任何一条隧道**
     （实测六洞双向 0/12，卡在洞口，机身正立、不是翻车）。这是设计约束的正确表现，不是 bug。
     训练哨兵时要注意：选 2772 就等于放弃隧道机动。
   > **跳跃永远是控制器下发的动作，引擎不会自己起跳。** 上游 `physics.rs` 里 `jump` 只有
   > `a.jump > 0.0` 一个入口，本轮改动保持原样、未加任何自动触发；决策层目前没有跳跃指令，
   > 所以仿真里这四个轮子也从不跳（这是"没有接口"的正确表现，不是漏实现）。
   > 历史更正：本文件曾写"轮腿式用真实腿跳登阶"。那是把助力摘掉、改成纯弹道跳跃时的写法，
   > 实测两难——力度弱者不离地（0.31 强度只有 197 N，体重 234 N），力度强者越过踏面翻车
   > （`upright` −0.44 ~ −0.94）。该路径已整体删除，腿跳不再参与登阶。
3. **其余 9 台车默认静止。** 引擎给的是 idle 动作。它们位置仍真实，所以雷达/裁判数据是真值；
   要让对手动起来需要对手策略（Arena `Battle` + `examples/official_2027_*`）。
4. **`topics.real` 全是占位名。** 每项带 `# TO_FILL 待接口组确认`。**不要按名字相似去猜实车真名。**
5. **`[6]` 前哨状态码编码未确认**，仿真侧填的是真实控制度。见 §5。
6. **`move_mode` / `/target_euler` 未被仿真消费**，只统计不动作：
   Arena 不区分底盘模式（`RELAX`/`INDEPENDENT`/`ROTOR`/`FOLLOW`），云台目标角也由桥直接算，
   所以这两条只有发布计数、没有下游效果。它们仍在接口表里，因为实车上必须有。
