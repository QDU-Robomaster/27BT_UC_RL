> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 哨兵决策层 ↔ 导航层 交互接口

> 补交件。回答"决策和导航的交互到底怎么接"这一个问题。
> 本文所有结论都在括号里标了出处（文件名 + 大致行号/小节），**便于逐条核对**。
> 凡是代码里没有、或他方没书面确认过的，一律写 `TO_FILL` / **未实现**，不给默认值、不猜。

**一句话结论**：接口在**代码层面**是通的（决策层发 `PoseStamped` 目标、收 `Int32` 状态、收 `Odometry` 位姿），
但**对接层面尚未闭合**——12 条导航需求（NAV-01…NAV-12）目前**全部未关闭**，
其中最要紧的两条是：`/odom` 报的是底盘还是云台 frame **至今没有书面确认**（NAV-03），
以及**定位/导航断流没有任何超时兜底**（NAV-10 / GEN-08）。详见 §10。

---

## 0. 本文边界（先说清楚不写什么）

| 属于本文 | 不属于本文 |
|---|---|
| `nav_goal` / `nav_cancel` / `nav_status` / `odom` / `region` / `cmd_vel` | `fold_cmd` / `fold_state`（折叠机构，属电控） |
| 决策层与导航栈之间的话题、语义、超时、责任划分 | `chassis_mode` / `spin`（底盘模式与自旋，属电控） |
| | `referee` / `radar` / `aim`（属裁判、雷达、自瞄组） |

`chassis_mode` / `spin` / `fold_*` 的接线见 `docs/ec_iface_spec_2027.md` 与 `docs/iface_dataflow.md`。
本文只在对说明"速度所有权"时提到它们一句。

**导航栈本身不在本仓库**。`src/` 下只有 `sentry_decide` / `ros2_libxr` / `rm2027_interfaces` / `rm2026_vision_interface` 四个包
（`ls src/`），没有任何导航实现；文中提到的 `fake_vel_transform`、`gimbal_link_fake` 都是**导航组的参考实现名字**，
在本仓库里只以注释形式出现（`src/sentry_decide/src/bt_nodes.cpp:193`、`docs/sentry_bt_design_v1.md:5`），
**不是本仓库的代码，也不能当作已具备的能力**。

---

## 1. 坐标系与术语

### 1.1 三个"朝向"（`docs/sentry_bt_design_v1.md` §1.1）

| 说法 | 定义 |
|---|---|
| 车头朝向 | 底盘 +x 在场地系下的角度（车身几何正前方） |
| 云台朝向 | 云台在场地系下的角度 |
| 云台相对角 | 云台相对底盘的偏角 |

关系：`云台朝向 = 车头朝向 + 云台相对角`。
**过洞判的是车头**（整车几何），不是云台朝向（`docs/sentry_bt_design_v1.md:35-36`）。

### 1.2 两个坐标系（**这里是第一个容易踩的坑**）

| 系 | 谁在用 | 当前状态 |
|---|---|---|
| **场地系** | 点表 `points.yaml`、隧道表、前哨坐标、高地多边形 | 数值按 STL/图纸填，单位 m（`src/sentry_decide/config/decision.yaml:2`、`docs/handover_for_ai.md` §2 第 2 条） |
| **导航地图系** | 行为树所有点位、洞、对正点、禁区（GEN-01） | 由 `field_to_map` 从场地系变换而来 |

`field_to_map` 当前**关闭**，即两个系视为重合：

```yaml
field_to_map:
  enabled: false
  dx: 0.0
  dy: 0.0
  dyaw_deg: 0.0
```
（`src/sentry_decide/config/decision.yaml:4-8`；`enabled=false` 时当恒等变换，见 `types.hpp:179-186`）

⚠️ **代码里对这件事的注释是矛盾的**，这是 `TO_FILL`：

| 位置 | 说法 |
|---|---|
| `src/sentry_decide/include/sentry_decide/ports.hpp:111-112` | `x — 目标点场地 x`、`y — 目标点场地 y` |
| `src/sentry_decide/src/ports_adapter.cpp:381` | `x,y — map 系目标坐标` |
| `src/sentry_decide/src/ports_adapter.cpp:385` | `msg.header.frame_id = "map"` |

也就是说：**坐标数值是直接从点表透传的（场地系口径），但 `frame_id` 打的是 `map`**。
只要 `field_to_map.enabled` 一直是 `false` 两者等价；一旦地图做出来、`enabled` 改 `true`，
就必须确认"点表坐标是否也一起跟着变换"。**这条要导航组书面确认（对应 NAV-09）。**

### 1.3 `fake_vel_transform` 对决策层的影响（NAV-04）

导航组参考实现的架构是："栈内有固定朝向 frame，让导航**永远看到车头朝向 0**"
（`docs/handover_for_ai.md:15`、`docs/sentry_bt_design_v1.md:42`、`:394`）。它的三个后果：

1. **导航看不见、也控制不了底盘朝向**。所以点表里**没有 `yaw` 字段**
   （`docs/sentry_bt_design_v1.md:270-272`）。
2. 决策层在过洞段**不需要自己旋转速度**，也不需要自己闭环对正——原本这两件事是 BT 干的，
   现在整体交给导航（`docs/sentry_bt_design_v1.md:393-407`）。
3. 决策层原来为此准备的一批开关**全部成了死配置**：

    `has_fixed_frame` / `has_nav_enable` / `nav_idle_guard` / `nav_idle_s` / `velocity_frame` /
    `yaw_from_gimbal_frame` / `has_goal_orientation`
    —— `src/sentry_decide/include/sentry_decide/types.hpp:161-172` 原文写着
    **"【已验证 · 死配置】下面 5 个开关解析了但全工程没有一行逻辑读它们"**，
    只在 `config_loader.cpp:117-124` 解析、`core_test` 里被赋值。

**所以 `decision.yaml:17-24` 里那 7 个 `caps` 开关改了不会有任何效果。** 别把它们当接口契约。

### 1.4 单位与符号（GEN-02）

m / rad / s；yaw 逆时针为正，+x 为 0（ROS REP-103）（`docs/interface_requirements.md` GEN-02）。

⚠️ **`base_set_velocity` 的 `vy` 符号，两处注释自相矛盾**，`TO_FILL`：

| 位置 | 说法 |
|---|---|
| `src/sentry_decide/include/sentry_decide/ports.hpp:130` | `vy — 横移速度，正为向右` |
| `src/sentry_decide/include/sentry_decide/ports_adapter.hpp:165` | `vy — 本体 y 方向速度（横移），正为左` |
| `src/sentry_decide/src/ports_adapter.cpp:423` | `vy — 左向速度，车体系 y 向左；正值左移` |

2:1 多数指向"正为左"（ROS REP-103 标准），但**必须由电控/导航书面确认**，
因为实测时 vy 反了会直接撞墙。见 §10 NAV-05。

---

## 2. 逐话题表

### 2.1 决策层 → 导航层

话题名以 `decision.yaml` 的 `topics.real` 段为准；**该段每一项都是 `TO_FILL` 占位**
（`src/sentry_decide/config/decision.yaml:212-237`，原文注释："**下面每一项都还是占位名，必须由接口组确认后替换**，
不要凭猜测填真名"）。下表"是否占位"一列如实标出。

| # | 字段名 | 话题名（real） | 是否占位 | 消息类型 | 谁发 | 谁收 | 频率 | 坐标系 / 单位 | 缺失语义 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | `nav_goal` | `/goal_pose` | **TO_FILL** | `geometry_msgs/PoseStamped` | `sentry_decide`（`goal_pub_`） | 导航栈 | **按需**：仅当目标点 id 变化时发一次，不是周期发 | `frame_id="map"`；`position.x/y` 单位 m；`orientation` 恒填 `w=1.0`（yaw=0），**不代表任何朝向意图** | 不发 = 保持上一个目标（导航侧行为 `TO_FILL`） |
| 2 | `nav_cancel` | `/nav_cancel` | **TO_FILL** | `std_msgs/Empty` | `sentry_decide`（`cancel_pub_`） | 导航栈 | **按需**：换点前、停车路径每 tick | 无 payload | 不发 = 目标继续有效 |
| 3 | `cmd_vel` | `/cmd_vel` | **TO_FILL** | `geometry_msgs/Twist` | `sentry_decide`（`vel_pub_`）**仅发零速** | 桥 → 下位机 | **20 Hz**（停车路径每 tick 一次，tick 默认 20 Hz） | 车体系：`linear.x` 前、`linear.y` 左、`angular.z` 逆时针，m/s 与 rad/s | 见 §3 速度所有权 |

出处：话题表 `decision.yaml:216-219`；发布器 `ports_adapter.cpp:136-137`；
`nav_set_goal` 实现 `ports_adapter.cpp:381-396`；`nav_cancel` 实现 `ports_adapter.cpp:402-408`；
tick 20 Hz `src/sentry_decide/src/main.cpp:74-75`。

> 关于 #1 的频率：`nav_set_goal` **只在 `pid != applied_` 时调用**，
> 也就是"目标点变了才发"，不是每 tick 重发（`src/sentry_decide/src/bt_nodes.cpp:78-98`）。
> 所以导航侧**不能依赖收到下一帧来判断决策层还活着**。

### 2.2 导航层 → 决策层

| # | 字段名 | 话题名（real） | 是否占位 | 消息类型 | 谁发 | 谁收 | 频率要求 | 坐标系 / 单位 | 缺失 & 超时语义 |
|---|---|---|---|---|---|---|---|---|---|
| 4 | `nav_status` | `/nav_status` | **TO_FILL** | `std_msgs/Int32` | 导航栈 | `sentry_decide`（缓冲最后一帧） | **无频率要求**（决策层 20 Hz 轮询缓存值） | 0 idle / 1 running / 2 success / 其他（含 3）= failure | 上电初值 `kGoalIdle`；**没有任何超时判定**，断了就永远停在最后一帧 |
| 5 | `odom` | `/odom` | **TO_FILL** | `nav_msgs/Odometry` | 定位/导航栈 | `sentry_decide`（缓冲最后一帧） | **要求 ≥20 Hz（NAV-02），实际无校验** | `pose.pose.position.x/y` 单位 m；yaw 由四元数解算，rad；frame **未确认**（NAV-03） | `pose_.valid` 首次收到置 `true` 后**永不回 `false`**；无超时 |
| 6 | `region` | `/current_region` | **TO_FILL** | `std_msgs/Int32` | 定位侧 | `sentry_decide`（缓冲最后一帧） | 无要求 | 0 己方低 / 1 己方高 / 2 中间高地 / 3 敌方低 / 4 敌方高；**-1 = 未知** | 初值 `-1`；收到后保持；**无超时**；越界值一律按 `-1` 处理 |

出处：订阅器 `ports_adapter.cpp:152-192`（`nav_status` / `region` / `odom`）；
`nav_status` 解码 `ports_adapter.cpp:153-163`；`region` 解码 `ports_adapter.cpp:168-176`
（越界归 -1）；`odom` 解码 `ports_adapter.cpp:181-192`；缓冲成员
`ports_adapter.hpp:370`（`pose_`）、`:375`（`nav_state_`）、`:391`（`region_`）。

### 2.3 三个"缺失语义"的实情（GEN-05 / GEN-06 未满足）

| 话题 | 契约要求（`docs/interface_requirements.md`） | 代码实情 | 结论 |
|---|---|---|---|
| `odom` | GEN-06：超时由**消费方**判定 | 回调里只置 `valid = true`，**没有任何地方把它改回 `false`**（`ports_adapter.cpp:189`，全文再无 `pose_.valid =` 赋值） | ❌ **未实现** |
| `nav_status` | GEN-06：消费方判定超时 | `nav_state_` 只在收到消息时被覆盖（`ports_adapter.cpp:155-162`） | ❌ **未实现** |
| `region` | GEN-05：缺失 = 未知 | 初值 `-1` 正确，但收到一次后就永久保持 | ⚠️ 半实现（首帧前正确，断流后错误） |

**代码里唯一记录了"多久没更新"的地方是 `LinkStat::last_age_s`**（`ports_adapter.hpp:110`），
但它只被 `main.cpp:376` 拼进 `/sentry/iface_status` 的 JSON 给人看，
**安全逻辑（Guard）一行都没读它**（`grep link_stats` 只命中 `ports_adapter.cpp:775` 与 `main.cpp:376`）。

---

## 3. 速度所有权（唯一发布者）规则

这是 NAV-06 / NAV-07 / NAV-08 / NAV-12 的核心，也是**当前风险最高的一处**。

### 3.1 事实：决策层确实会发 `/cmd_vel`，但只发零速

`src/sentry_decide/include/sentry_decide/ports.hpp:134-137` 原文（【已验证】标记）：

> `base_set_velocity` 保留，但**只当"停车"信号用**，绝不下发巡航速度。
> 实测：`bt_nodes.cpp` 里全部 7 处调用实参都是 `(0,0,0)`，从不给非零速度。

复核 `src/sentry_decide/src/bt_nodes.cpp`，**8 处**调用点（`grep -n base_set_velocity` 去掉 6 处注释后）：

| 行 | 场景 |
|---|---|
| 75 | `NavAction`：`target_point = -1`（原地保持） |
| 90 | `NavAction`：跨区但没给隧道 id → 停车等决策 |
| 262 | `TunnelAction` 拒绝过洞：区域对不上 |
| 274 | `TunnelAction` 拒绝过洞：已在折叠区内且未折叠 |
| 376 | `TunnelAction`：出口导航到位，"先停住再展开" |
| 428 | `TunnelAction::onHalted` |
| 442 | `TunnelAction::abort` |
| 558 | `Standby::stop`（`Standby` 每 tick 调 `stop()`） |

（实际 8 处，`ports.hpp` 写的"7 处"是当时数目；**全部为 `(0,0,0)` 这一点不变**）

### 3.2 结论：按段划分的发布者

| 段 | `/cmd_vel` 非零值发布者 | 决策层发什么 | 是否已实现 |
|---|---|---|---|
| **正常导航段**（去点表里的点、巡逻、回防、补给） | **导航栈**（唯一） | 只发 `nav_goal`，之后不发速度 | ✅ 已实现（`bt_nodes.cpp:63-107`） |
| **过洞入口段 / 穿洞段 / 出口段** | **导航栈**（唯一） | 发 `nav_goal`（只给 x,y）+ `base_spin(0)` + 到位后发一次零速 | ✅ 已实现（`bt_nodes.cpp:306-400`） |
| **停车路径**（无目标 / 跨区无洞 / 过洞被拒 / 待机 / 比赛未开始） | **决策层**（发零） | 每 tick（20 Hz）发 `(0,0,0)` + `nav_cancel()` | ✅ 已实现 |

所以"唯一发布者"在**稳态下成立**：车在跑的时候只有导航在发 `/cmd_vel`；
车该停的时候决策层才发，且发的就是零。

### 3.3 但有一个**未关闭的双发布窗口**

切换瞬间是双发布，代码里**没有仲裁、没有优先级、没有等待窗口**：

```
决策层：nav_cancel()  +  每 20 ms 发一次 (0,0,0)
导航栈：收到 cancel 后还会不会继续发残留速度？发多久？
        ↓
同一个 /cmd_vel 话题上两路发布，后到者生效（ROS 2 无优先级）
```

- **导航取消后多久停、是否还会重发速度：`TO_FILL`**（NAV-07，从未实测）。
- **`nav_idle_guard` 是死配置**：`decision.yaml:19-20` 写了 `nav_idle_guard: true` / `nav_idle_s: 0.5`，
  但 `types.hpp:167` 明确标注"解析了但全工程没有一行逻辑读它们"。
  也就是说**设计里要的"取消 Goal 后等 0.5 s 稳定期再发 BT 速度"这段逻辑，代码里根本不存在**。
- **`has_nav_enable` 是死配置且为 `false`**（`decision.yaml:18`）：**没有"导航使能"开关**
  （参考实现里叫 `decision/navigation_enabled`，`docs/sentry_bt_design_v1.md:789`），
  所以 NAV-06 里"置 false 是否连外部速度一起清零"这个问题**当前无对象可问**。

### 3.4 NAV-12 的现状与建议

**当前实际做法（不是设计，是实现结果）**：双方共用一个 `/cmd_vel` 话题，无优先级，靠到达顺序。

**未实现**：独立话题 / 优先级 / 互斥锁中的任何一种。

**待导航组给方案**（三选一，我们配合改 `RosPortsConfig`）：

| 方案 | 内容 | 决策层改动量 |
|---|---|---|
| A | 导航侧提供"使能"参数，`false` 时导航完全不发 `/cmd_vel` | 决策层加一行参数发布（当前无入口，需新增） |
| B | 决策层零速发到**独立话题**（如 `/cmd_vel_override`），导航侧订阅并优先 | 改 `RosPortsConfig::cmd_vel_topic` + 导航侧改造 |
| C | 导航侧提供 `cmd_vel` 输出开关/多路复用节点（如 `twist_mux`） | 决策层零改动（只改话题名） |

> 推荐 C：它是 ROS 2 生态现成件（`twist_mux` 带优先级 + 超时），决策层与导航都不用改逻辑。

---

## 4. 导航状态机契约

### 4.1 状态编码（临时契约，非 Nav2 action）

| 值 | 枚举 | 决策层动作 |
|---:|---|---|
| 0 | `kGoalIdle` 空闲 | `obs.nav_running = 0` |
| 1 | `kGoalRunning` 运行中 | `obs.nav_running = 1` |
| 2 | `kGoalSuccess` 已到达 | 触发换点 / 过洞推进到下一状态 |
| 其他（含 3） | `kGoalFailure` 失败 | 取消 Goal、等上层换点 |

出处：`ports_adapter.cpp:153-163`；枚举 `ports.hpp:17-23`；`nav_running` 由 `core.cpp:732-733` 算出。

**这是一条临时契约，不是 Nav2 action**。代码里原本的注释就是
"TODO(接口组)：导航状态建议改为 Nav2 action 结果；这里是临时契约"（`ports_adapter.cpp:151`）。

### 4.2 产生方 = 导航栈

决策层**不产生** `/nav_status`，只订阅。决策层自己的"乐观状态"只有一个地方：
`nav_set_goal()` 发完目标后**本地把 `nav_state_` 置为 `kGoalRunning`**
（`ports_adapter.cpp:392-395`），`nav_cancel()` 发完**本地置回 `kGoalIdle`**（`ports_adapter.cpp:407`）。

⚠️ 这两个是**乐观置位**，不代表导航真的接受/真的停了。下一帧 `/nav_status` 一到就会被覆盖。

### 4.3 超时判据：**普通导航段没有任何超时**

| 位置 | 超时 | 出处 |
|---|---|---|
| 过洞·入口段导航 | **25 s** | `bt_nodes.cpp:337`、`:461` |
| 过洞·出口段导航 | **25 s** | `bt_nodes.cpp:384`、`:461` |
| 过洞·折叠/展开确认 | 3 s | `bt_nodes.cpp:357`、`:462` |
| 过洞失败后重试冷却 | 5 s | `bt_nodes.cpp:463` |
| **普通导航段（`NavAction`）** | **无超时** | `bt_nodes.cpp:64-107`：`step()` 恒返回 `RUNNING`，只有 `kGoalFailure` 才动 |

**后果**：如果导航栈在普通导航段里崩溃（进程挂了、`/nav_status` 断流），
`nav_state_` 会永远停在最后一帧：

- 若最后是 `kGoalRunning` → `NavAction` **永远 RUNNING，永远不发新目标、不停车**，车按导航最后下发的速度继续走（或直接不管）；
- 若最后是 `kGoalSuccess` → 决策层以为到了，按已到达继续跑下一段。

**这是一个实打实的安全缺口**，对应 NAV-10 与 GEN-08，见 §10。

### 4.4 失败后决策层怎么处理

| 场景 | 决策层行为 | 出处 |
|---|---|---|
| `NavAction` 收到 `kGoalFailure` | `nav_cancel()`，`applied_ = -2`，**不自动重发同一 Goal**，下一 tick 若 `target_point` 没变会重新发一次（`pid != applied_` 成立） | `bt_nodes.cpp:101-106` |
| `TunnelAction` 收到 `kGoalFailure` | `abort()`：零速 + `nav_cancel` + 解锁隧道 + 5 s 冷却 + 返回 FAILURE 交回上层 | `bt_nodes.cpp:331-335`、`:424-433` |
| `TunnelAction` 单段超时 25 s | 同上 `abort()` | `bt_nodes.cpp:337-340`、`:384-387` |
| 巡逻换点判断 | `obs.nav_state == kGoalSuccess` **或**在本点待够 `patrol_dwell_s`（默认 15 s）→ 换下一个点 | `core.cpp:928-937`；`decision.yaml:33` |

> 注意最后一行：**巡逻换点不完全依赖 `/nav_status`**。
> 即使导航一直不回 success，靠 `patrol_dwell_s` 到点计时也能换点——这是一层软兜底，
> 但它兜的是"换点"，不是"停车"。

---

## 5. 目标点与朝向

### 5.1 只发位置，不发朝向

`NavPort` 的签名就是两个参数：

```cpp
virtual bool nav_set_goal(double x, double y) = 0;
```
（`src/sentry_decide/include/sentry_decide/ports.hpp:115`）

实现里 `orientation` 是硬编码的合法占位：

```cpp
msg.pose.orientation.w = 1.0;   // 朝向由导航自己决定，这里只是占位（四元数必须合法）
```
（`src/sentry_decide/src/ports_adapter.cpp:388`；同函数 `:385` 打 `frame_id="map"`）

**即 yaw = 0，且与目标点方向、与洞轴都无关。**

### 5.2 谁保证朝向

| 场合 | 谁负责 | 状态 |
|---|---|---|
| 到点后车头朝哪 | **导航**（`fake_vel_transform` 架构下导航看不见车头，实际上"不保证"） | `TO_FILL` |
| 过洞前对正洞口 | **导航**（决策层只发对正点的 `(x,y)`） | 依赖导航对正能力，未实测 |
| 交战时车头朝向 | **不控制**（自瞄独立控云台） | 设计如此 |

`docs/sentry_bt_design_v1.md:405-407` 原文：

> **导航自己会识别洞口并完成对正**，所以决策层只发 `(x, y)`，不发朝向。
> 端口签名也砍掉了朝向参数：`nav_set_goal(x, y)`。
> `pass_offset_deg` 与 `caps.has_goal_orientation` 都不再使用。

### 5.3 NAV-01 的验收结论：**未满足**

NAV-01 要求"`NavigateToPose` 支持位置 + 朝向；**朝向即使不生效也要能接收**"。
现在连"接收"都不做——`orientation` 字段填的是 `w=1.0`（yaw=0），
**不是目标点方位角，也不是任何有意义的朝向**。所以：

- 如果导航组将来想做"到点朝向"，决策层**现在没给它任何信息**；
- 验收项"发一个带朝向 Goal，能到达"**当前发不出带朝向的 Goal**。

### 5.4 ⚠️ 设计文档内部自相矛盾（写本文时发现）

| 位置 | 说法 |
|---|---|
| `docs/sentry_bt_design_v1.md:273-274` | "BT 调 `NavPort::set_goal(x, y, orientation?)` 时的 orientation **一律填'当前点指向目标的方位角'**，自动算" |
| `docs/sentry_bt_design_v1.md:406-407` | "端口签名也砍掉了朝向参数：`nav_set_goal(x, y)`" |
| `ports.hpp:115` + `ports_adapter.cpp:388` | 实现是**两参数 + `w=1.0`** |

**以代码为准**：§4.1 那段（方位角）是旧文本，`docs/sentry_bt_design_v1.md:270-274` 与 §5 冲突，
`ports.hpp` / `ports_adapter.cpp` 才是实情。建议后续修设计文档 §4.1。

---

## 6. 取消语义（NAV-07）

### 6.1 决策层发的取消

```cpp
void RosPorts::nav_cancel()
{
  cancel_pub_->publish(std_msgs::msg::Empty{});
  note_tx("nav_cancel");
  std::lock_guard<std::mutex> lock(mtx_);
  nav_state_ = kGoalIdle;      // ← 本地乐观置位
}
```
（`src/sentry_decide/src/ports_adapter.cpp:402-408`）

### 6.2 取消后会发生什么

| 问题 | 答案 | 依据 |
|---|---|---|
| 消息类型 | `std_msgs/Empty`，无参数、无"急停"标志 | `ports_adapter.cpp:138` |
| 导航多久停 | **`TO_FILL`（从未实测）** | NAV-07 |
| 停之前还会不会重发速度 | **`TO_FILL`** | NAV-07 |
| 决策层是否等待 | **不等**。`nav_cancel()` 立即返回，本地直接当已取消 | `ports_adapter.cpp:402-408` |
| 有没有稳定期 | **没有**。`nav_idle_guard` / `nav_idle_s` 是死配置 | `types.hpp:167-168` |
| 取消后决策层会不会继续发零速 | **会**，最高 20 Hz，直到决策层换段 | `bt_nodes.cpp:75`、`:558` |

### 6.3 需要导航组回答的三问

1. 收到 `/nav_cancel` 后，导航是**立刻下发零速**，还是**直接停止发布**（让车按最后速度滑行）？
2. 从 cancel 到"最后一条 `/cmd_vel`"的最大时延是多少 ms？（决定我们要不要补一个等待窗口）
3. 取消后如果决策层紧接着发新 Goal，导航会不会因为"还没停稳"而丢弃新 Goal？

---

## 7. 安全边界

### 7.1 定位失效（NAV-10）

| 项 | 现状 |
|---|---|
| 检测机制 | **无**。`pose_.valid` 首次收到 odom 后恒为 `true`，没有任何超时/回退逻辑（`ports_adapter.cpp:189`，全文无第二处赋值） |
| 决策层行为 | `obs.pose_valid` 恒 `true` → **继续用最后已知坐标按距离选点**（`core.cpp:647`） |
| 速度侧 | 决策层不发速度（除停车），所以不会"发假速度"；但**导航可能仍在按过时定位行驶** |
| 结论 | ❌ **契约要求（"不要发假速度"）在决策层这侧形式上满足，实际风险在下游且无检测** |

### 7.2 导航崩溃 / `/nav_status` 断流

| 项 | 现状 |
|---|---|
| 检测机制 | **无超时**（§4.3） |
| 普通导航段后果 | `NavAction` 永远 RUNNING，决策层既不换点也不停车 |
| 过洞段后果 | 有 25 s 超时，会 `abort()` 停车 ✅ |
| 结论 | ❌ 普通导航段**未实现** GEN-08（"任何通信异常 → 输出零速"） |

### 7.3 通信超时（桥/下位机断）

这一层**不在本文范围**，但决策层依赖的下游保护是有的：

- `ros2_libxr` 桥有 `/cmd_vel` 断流零速保护，参数 `zero_vel_timeout_ms` 默认 **200 ms**
  （`src/ros2_libxr/config/bridge.yaml`），见 `docs/ec_iface_spec_2027.md`。
- 即：**决策层/导航都不发速度 200 ms 后，下位机会收到零速**。这是最后一道物理兜底。

### 7.4 决策层自己的兜底（已实现的部分）

| 场景 | 行为 | 出处 |
|---|---|---|
| 比赛未开始/已结束/自己死亡 | 整棵树 `ReactiveFallback` 落到 `Standby`，每 tick `stop()`：零速 + `nav_cancel` + 清自瞄 + 停自旋 | `trees/main.xml`、`bt_nodes.cpp:554-563` |
| 裁判数据过期（`ref_age_ms > 2000`） | 按最保守处理，Guard 把 `target_point` 置 -1 → 走停车路径 | `core.cpp:1303-1305`、`types.hpp:327` |
| 实车模式下听到 `sim` 数据源声明 | 作废裁判快照 → Guard 停车 + 限流 ERROR | `ports_adapter.cpp:120-133` |
| 过洞段无条件 `base_spin(0)` | 防止折叠中旋转撞洞 | `bt_nodes.cpp:313` |

---

## 8. 时序图（正常导航段 vs 过洞段）

```
【正常导航段】目标点变化时
  BT(20Hz) ──nav_cancel()──► 导航      ← 仅当之前有目标
  BT        ──nav_set_goal(x,y)──► 导航  ← 只发一次
  BT        ──nav_state_=kGoalRunning──► (本地乐观置位)
  导航      ──/cmd_vel 非零──► 桥 ──► 下位机   ★ 唯一非零发布者
  导航      ──/nav_status=1──► BT
  ...到达...
  导航      ──/nav_status=2──► BT
  导航      ──(停发 /cmd_vel)──►
  BT        ──换点判断：arrived → 选下一个点──►

【停车路径】pid<0 / 跨区无洞 / 过洞被拒 / 待机
  BT(每 20ms) ──nav_cancel()──► 导航
  BT(每 20ms) ──/cmd_vel (0,0,0)──► 桥 ──► 下位机
       ⚠️ 此时若导航还在发残留速度，两路抢同一个话题，后到者生效

【过洞段】
  BT ──nav_set_goal(入口点)──► 导航
  BT ──base_spin(0)──► (每 tick)
  导航 ──/cmd_vel──► 桥            ★ 穿洞速度全部由导航决定
  导航 ──/nav_status=2──► BT
  BT ──fold_set(true)──► 电控 ──► 等 folded（3 s 超时）
  BT ──nav_set_goal(出口点)──► 导航
  导航 ──/nav_status=2──► BT
  BT ──/cmd_vel (0,0,0)──► 一次性
  BT ──fold_set(false)──► 电控 ──► 等 unfolded（3 s 超时）
  BT ──改写 current_region，清 tunnel_id → FAILURE 交回 Parallel(Nav, Aim)
```
（出处：`bt_nodes.cpp` 的 `NavAction::step()` 与 `TunnelAction::onRunning()`，§3、§4 已逐行标注）

---

## 9. 频率与超时汇总表

| 项 | 值 | 归属 | 来源 |
|---|---|---|---|
| 行为树 tick | 20 Hz | 我们 | `main.cpp:74-75`、`interface_requirements.md` §7 |
| `nav_goal` 发布 | 事件驱动（点变化时） | 我们 | `bt_nodes.cpp:78-98` |
| `nav_cancel` 发布 | 事件驱动 + 停车路径 20 Hz | 我们 | `bt_nodes.cpp:75`、`:558` |
| `cmd_vel` 发布（决策层侧） | 20 Hz（仅零速） | 我们 | 同上 |
| `odom` 要求 | ≥20 Hz | 导航（NAV-02） | `interface_requirements.md` NAV-02 |
| `odom` 实际超时判定 | **无** | — | `ports_adapter.cpp:189` |
| `nav_status` 频率 | 无要求（轮询缓存） | — | `ports_adapter.cpp:152` |
| 普通导航段超时 | **无** | — | `bt_nodes.cpp:64-107` |
| 过洞单段导航超时 | 25 s | 我们 | `bt_nodes.cpp:461` |
| 折叠/展开确认超时 | 3 s | 我们 | `bt_nodes.cpp:462` |
| 过洞失败冷却 | 5 s | 我们 | `bt_nodes.cpp:463` |
| 巡逻换点驻留 | 15 s（`patrol_dwell_s`，yaml 未覆盖，取默认值） | 我们 | `types.hpp:313` |
| 桥侧零速保护 | 200 ms | 桥/电控 | `ros2_libxr/config/bridge.yaml` |
| `yaw_goal_tolerance` | **`TO_FILL`（无数值）** | 导航（NAV-11） | 全仓库 grep 无此参数 |
| `patrol_dwell_s` / `ref_stale_ms` | 15 s / 2000 ms | 我们 | **`decision.yaml` 里没有这两项**，取 `types.hpp:313` / `:327` 的默认值 |

---

## 10. 未关闭项清单（NAV-01 … NAV-12）

**12 条里 12 条未关闭。** 逐条给出"现在是什么"和"阻塞什么"。

| 编号 | 要求（`docs/interface_requirements.md` §1） | 现状 | 阻塞什么 |
|---|---|---|---|
| **NAV-01** | `NavigateToPose` 支持位置 + 朝向；朝向即使不生效也要能接收 | ⚠️ **部分实现**：位置通；`orientation` 硬编码 `w=1.0`（yaw=0），不承载任何朝向意图（`ports_adapter.cpp:388`）。设计文档 §4.1 与 §5 自相矛盾（§5.4） | 导航若想做"到点朝向"，决策层目前**发不出信息**。不阻塞 S1 跑通 |
| **NAV-02** | 底盘 frame 在世界系下的位姿（TF 或 odom），≥20 Hz | ⚠️ **订阅存在、频率无校验**。`/odom` 回调只解 `pose.pose`，不读 `header.frame_id`，不做 TF 查询（`ports_adapter.cpp:181-192`）。要求 ≥20 Hz 但**没有任何频率判据** | 过洞对正精度。若实际 <20 Hz，决策层的 `chassis_yaw` 会抖，但目前决策层已不自己闭环对正，影响小 |
| **NAV-03** | 明确 odom/TF 报的是**底盘**还是**云台** frame | ❌ **未确认**，且**三处注释互相矛盾**：`ports.hpp:32-33` 说"是底盘（车头）朝向"；`ports_adapter.hpp` 配置默认 `yaw_from_gimbal_frame=true`；`sentry_bt_design_v1.md:791` 说"odom frame = `gimbal_link`" | **最要紧的一条**。若是云台 frame，机头角 = `odom_yaw − 云台相对角`，现在这个减法**没做**。会让观测第 24 维 `chassis_yaw` 直接错，进而影响 RL 决策 |
| **NAV-04** | 是否存在"固定朝向 frame"机制（车永远朝 +x） | ❌ **未确认**。`has_fixed_frame` 默认 `true` 但**是死配置**（`types.hpp:165`），改了无效。`fake_vel_transform` 只存在于注释里 | 决定"世界系速度 vs 车体系速度"的假设。目前决策层已不发非零速度，实际影响被绕开了；但**设计文档的整个过洞流程建立在"导航有固定朝向 frame"这个未验证前提上** |
| **NAV-05** | 速度指令坐标系与单位（世界系/车体系；m/s 或归一化） | ⚠️ **代码按车体系 m/s 实现**，但 `vy` 符号**三处注释矛盾**（§1.4：`ports.hpp:130` 正为右 vs `ports_adapter.hpp:165`、`ports_adapter.cpp:423` 正为左） | 一旦决策层要发非零横移（目前不发），vy 反了会直接横撞。**必须书面确认** |
| **NAV-06** | 是否有"导航使能"开关；置 false 是否连外部速度一起清零 | ❌ **未实现，且无对象可问**：`has_nav_enable=false` 是死配置（`decision.yaml:18`、`types.hpp:166`），决策层**没有任何导航使能入口** | NAV-12 的方案 A 依赖这条。不解决就没有"干净接管速度"的办法 |
| **NAV-07** | 取消 Goal 后是否仍会重发速度、多久停 | ❌ **未实测**。`nav_idle_guard`/`nav_idle_s` 死配置，等待窗口逻辑不存在（`types.hpp:167-168`） | 决定了 §3.3 双发布窗口有多宽。**是 §3 风险能否消除的前提** |
| **NAV-08** | 是否支持"导航空闲 + 外部速度"共存（谁的指令生效） | ❌ **未实测**。当前实情：同一个 `/cmd_vel`，无优先级，后到者生效（§3.3） | S2 过洞安全。若导航空闲时仍在发残留速度，决策层发的零速可能被覆盖 |
| **NAV-09** | 地图原点/尺寸/朝向约定；是否与场地图纸一致 | ❌ **未确认**。`field_to_map.enabled=false`（两个系当重合），且"点表是场地系 vs `frame_id=map`"注释矛盾（§1.2） | 地图一旦做出来，所有点表坐标可能整体偏移/旋转。**这是标定类阻塞，影响全部点位** |
| **NAV-10** | 定位失效时的行为：不要发假速度 | ❌ **未实现**。`pose_.valid` 永不失效（`ports_adapter.cpp:189`），无定位超时检测 | 防失控。定位断了决策层看不出来，继续按旧坐标跑 |
| **NAV-11** | `yaw_goal_tolerance` 实际配置值 | ❌ **无任何数值**。全仓库 grep 无此参数；`sentry_bt_design_v1.md:763` 只写"足够小"这种定性说法 | 我们不依赖它，但"足够小"不能用于验收。需要导航组给数值 |
| **NAV-12** | 过洞段 BT 独占速度的推荐接线方式 | ❌ **未实现**。当前无优先级、无独立话题、无使能开关（§3.4） | S2 过洞。三个候选方案见 §3.4 |

### 按阻塞程度排序（我们的判断）

| 优先级 | 编号 | 理由 |
|---|---|---|
| **P0** | **NAV-03** | 直接决定观测第 24 维 `chassis_yaw` 对不对，进而决定 RL 训练数据是否有效 |
| **P0** | **NAV-09** | 影响全部点位坐标，越晚确认返工越大 |
| **P1** | **NAV-10** | 安全。定位失效无检测 = 失控无感知 |
| **P1** | **NAV-07 / NAV-08 / NAV-12** | 三者是同一件事的三个面：速度接管。S2 过洞前必须闭合 |
| **P2** | **NAV-05** | 当前决策层只发零速，vy 符号错了也暂时无害；但要发非零就是硬伤 |
| **P2** | **NAV-01 / NAV-02 / NAV-11** | 影响不到当前流程，属"知道就行" |
| **P3** | **NAV-04 / NAV-06** | 前提性的架构问题，已被"决策层不发非零速度"绕开，但设计文档仍建立在其上 |

---

## 11. 代码里已实现 / 未实现 一览（防误读）

容易被误以为"已实现"的部分，逐条澄清：

| 功能 | 是否实现 | 实情 |
|---|---|---|
| 发导航目标 | ✅ | `nav_set_goal(x,y)` → `PoseStamped`，`frame_id=map`（`ports_adapter.cpp:381-396`） |
| 发导航朝向 | ❌ | 硬编码 `w=1.0`（`ports_adapter.cpp:388`） |
| 取消导航 | ✅ | 发 `Empty` + 本地乐观置 idle（`ports_adapter.cpp:402-408`） |
| 读导航状态 | ✅ | 订阅 `Int32` 缓存（`ports_adapter.cpp:152-163`） |
| 导航状态超时 | ❌ | 无（`nav_state_` 只被消息覆盖） |
| 读位姿 | ✅ | 订阅 `Odometry`，解 x/y/yaw（`ports_adapter.cpp:181-192`） |
| 位姿失效检测 | ❌ | `valid` 永不回 false |
| 读区域 | ⚠️ | 订阅 `Int32`，初值 -1 正确，**但断流后永久保持旧值** |
| 发非零速度 | ❌（设计如此） | 8 处调用全为 `(0,0,0)`（`bt_nodes.cpp`） |
| 发零速停车 | ✅ | 20 Hz，停车路径每 tick 一次 |
| 车辆使能开关 | ❌ | `has_nav_enable` 死配置 |
| 取消后等待稳定期 | ❌ | `nav_idle_guard` 死配置 |
| 世界系↔车体系旋转 | ❌ | `velocity_frame` 死配置；设计上交给导航 `fake_vel_transform`（不在本仓库） |
| 过洞五步流程 | ✅ | `TunnelAction` 状态机（`bt_nodes.cpp:180-460`），11 例离线测试（`test/tunnel_test.cpp`） |
| 过洞段 25 s 超时 | ✅ | `bt_nodes.cpp:337`、`:384` |
| 普通导航段超时 | ❌ | 无 |

---

## 12. 怎么自己核对本文（可复现命令）

```bash
cd /home/chengdong/27BT-UC

# 1) 话题表（real 段全是 TO_FILL）
sed -n '212,237p' src/sentry_decide/config/decision.yaml

# 2) 决策层实际发什么（只有零速）
grep -n "base_set_velocity" src/sentry_decide/src/bt_nodes.cpp

# 3) nav 接口签名（只有两个参数）
grep -n "nav_set_goal" src/sentry_decide/include/sentry_decide/ports.hpp

# 4) 位姿/状态有没有超时（答案：没有）
grep -n "pose_.valid\|nav_state_ =" src/sentry_decide/src/ports_adapter.cpp

# 5) 死配置确认
sed -n '161,172p' src/sentry_decide/include/sentry_decide/types.hpp

# 6) 本仓库有没有导航栈（答案：没有）
ls src/
grep -rn "fake_vel_transform" src/
```

---

## 附录 A　术语表

| 缩写 | 全称 / 含义 |
|---|---|
| BT | BehaviorTree，行为树。本项目的执行与兜底层，20 Hz tick |
| RL | Reinforcement Learning，强化学习。5 Hz 出高层决策，BT 负责执行 |
| Nav2 | ROS 2 官方导航栈。**本项目尚未接入**，`/nav_status` 是临时契约不是 action |
| `fake_vel_transform` | 导航组参考实现里的一个节点，让导航**永远看到车头朝 +x**。**不在本仓库** |
| `gimbal_link_fake` | 同上，让导航看到的 yaw 恒为 0。**不在本仓库** |
| `twist_mux` | ROS 2 现成的多路速度复用节点，带优先级与超时。**尚未使用**，§3.4 方案 C |
| `TO_FILL` | 待填。本文里表示"他方尚未给出、我们也不猜" |
| 场地系 | STL/图纸坐标，单位 m，28×15 可通行（`docs/handover_for_ai.md` §2） |
| 导航地图系 | 导航栈内部地图的坐标系，由 `field_to_map` 从场地系变换（当前 `enabled: false`） |

## 附录 B　与其他文档的关系

| 文档 | 关系 |
|---|---|
| `docs/iface_dataflow.md` | 决策层 **8 进 9 出**全部话题的总览。本文是其中"导航"这一段的展开 |
| `docs/interface_requirements.md` §1 | NAV-01…NAV-12 的原始需求条文。本文 §10 是它的状态跟踪 |
| `docs/sentry_bt_design_v1.md` §1、§5 | 坐标系约定与过洞五步流程的**设计**。注意其 §4.1 与 §5 关于朝向的表述冲突（§5.4） |
| `docs/handover_for_ai.md` §1、§3 | 分工边界（"导航负责路径、对正、转向、坐标系换算"） |
| `docs/observation_v5.md` G2 | 导航相关观测维度：22 `pos.x`、23 `pos.y`、24 `chassis_yaw`、27 `region`、28 `nav_running` |
| `docs/ec_iface_spec_2027.md` | 桥与下位机的接口。本文的 `/cmd_vel` 最终经它下发，其 §3.1.1 讲 `wz` 复用 |
| `docs/decision_nav_iface.md`（本文） | 决策层 ↔ 导航层 |
