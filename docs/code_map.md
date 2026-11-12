> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 代码地图（哪个文件写了什么 / 有什么用 / 怎么关联）

> 工作区：`/home/chengdong/27BT-UC`　包：`src/sentry_decide`
> 本文只回答三件事：**这个文件是什么、有什么用、和谁关联**。想知道"为什么这么设计"看
> `docs/design_full.md`；想知道"训练侧接口"看 `docs/rl_training_doc.md`。
>
> 代码规模：C++ 约 4700 行 + Python 2 个工具 + 3 组测试（43 / 12 / 11 例）。

---

## 0. 一图看全

```
                ┌──────────────────────────── ROS 层 ────────────────────────────┐
                │ main.cpp ──► ports_adapter.cpp ──► 话题（裁判/导航/自瞄/折叠/买卖）│
                └───────────────┬────────────────────────────────────────────────┘
                                │ Ports 接口
                ┌───────────────▼──────────────── 决策层 ────────────────────────┐
                │ bt_nodes.cpp（15 个节点 + Context）                            │
                │      │                                                         │
                │      ├─ core.cpp.build_observation ──► Observation(118 维)      │
                │      ├─ core.cpp.build_mask        ──► Mask（变长）             │
                │      ├─ core.cpp.pick_* / pick_aim ──► 保底 Decision            │
                │      ├─ core.cpp.choose_decision   ──► 仲裁（RL vs 保底）        │
                │      └─ core.cpp.apply_guard       ──► 安全过滤后的 Decision    │
                │                                                                │
                │ types.hpp（所有数据结构）/ core.hpp（纯逻辑 API）                │
                │ config_loader.cpp ◄── decision.yaml（点表/隧道/阈值）            │
                └────────────────────────────────────────────────────────────────┘
```

**一句话分层**：`types.hpp` 定义数据 → `core.cpp` 是纯函数逻辑 → `bt_nodes.cpp` 把逻辑编排成行为树
→ `main.cpp` + `ports_adapter.cpp` 接 ROS → `config_loader.cpp` 把 yaml 变成 `Config`。

---

## 1. 头文件（数据结构与接口）

| 文件 | 行数 | 写了什么 | 有什么用 | 和谁关联 |
|---|---|---|---|---|
| `include/sentry_decide/types.hpp` | 385 | **所有数据结构**：`Vec2`、5 个枚举（Region/Zone/Phase/Profile/Source）、`PointDef`、`TunnelDef`、`Config`（全部参数）、`Observation`（118 维观测）、`Mask`、`Decision`（13 整数）、`PlanState`（跨帧记忆） | 全项目的数据契约，改字段先改这里 | 被**所有**文件包含；改它要同步 `main.cpp` 的观测序列化、`rl_integration.md`、训练侧 |
| `include/sentry_decide/core.hpp` | 106 | **纯逻辑 API**：几何（`wrap_pi`/`point_in_polygon`/`dist_to_segment`）、路由（`route_tunnels`/`regions_reachable`/`is_free_edge`）、观测（`build_observation`）、掩码（`build_mask`）、保底（`pick_supply_point`/`pick_task_point`/`assign_tunnel`/`pick_aim`）、仲裁（`choose_decision`）、Guard（`apply_guard`）、选点（`point_usable`/`pick_point`/`pick_point_patrol`/`pick_home`/`pick_disengage_point`） | 声明"决策层的全部能力"，测试直接打这些函数 | 实现全在 `core.cpp`；`bt_nodes.cpp` 和 3 个测试文件都调它 |
| `include/sentry_decide/ports.hpp` | 249 | **对外接口抽象**：`Ports` 基类（导航/底盘/云台/折叠/裁判/雷达/自瞄/买卖）+ `RefereeSnapshot`、`AimView`、`GoalState`、以及无硬件的 `DebugPorts` | 决策层只依赖这些接口，不依赖 ROS；仿真/训练环境可以实现同一套接口 | `ports_adapter.cpp` 实现 ROS 版；`main.cpp` 用 `DebugPorts` 做演示；测试用 `DebugPorts` |
| `include/sentry_decide/ports_adapter.hpp` | 131 | ROS 版 Ports 的声明（订阅/发布的话题名、消息类型） | 说明"每个数据从哪个话题来" | 实现 `ports_adapter.cpp` |
| `include/sentry_decide/bt_nodes.hpp` | 52 | `Context`（cfg/ports/obs/mask/fallback/raw/safe/plan/RL 缓存/钩子）+ 节点注册函数声明 | 行为树节点的共享状态容器 | `bt_nodes.cpp`、`main.cpp` |
| `include/sentry_decide/config_loader.hpp` | 30 | `LoadResult`（ok/warnings/error）+ `load_config()` | yaml → Config 的入口 | 实现 `config_loader.cpp`；`main.cpp` 启动时调用；`config_test.cpp` 测试它 |

---

## 2. 实现文件（干了什么）

### 2.1 `src/core.cpp`（1203 行）——全部纯逻辑，**改行为主要在这**

按文件内部分区：

| 区段（约） | 内容 | 关键函数 |
|---|---|---|
| 开头 ~60 | 内部工具（距离、`phase_bit`、`too_close_to_gate`、`key_fields_differ`、`buy_requested_but_blocked`、`same_decision`） | — |
| 60~200 | **几何**：`wrap_pi`、`deg2rad`、`apply_frame_transform`、`point_in_polygon`、`polygon_inside`、`dist_to_segment`、`dist_to_polygon`、`project_on`、`side_of_line` | 过洞对正/闸线判定都靠它 |
| 200~330 | **路由**：`collect_hops`、`route_tunnels`（洞数最少→入口最近的 Dijkstra）、`regions_reachable`、`is_free_edge`（恒 false：跨区必须过洞）、`find_tunnel` | 决定"要不要过洞、过哪条" |
| 330~420 | **买弹买血判定**：`buy_ammo_allowed`、`buy_hp_allowed`、`nearest_enemy_pos`、`pick_disengage_point`（脱战点） | 经济规则的唯一实现处 |
| 420~660 | **观测组装** `build_observation`：裁判→血量/弹/金币、位姿、折叠、区域（**以导航为准**）、前哨、雷达、敌人世界坐标、最近敌人/交战、家/补给距离、击杀统计、`supply_ready` 估计、`on_high`/`enemy_on_high` | 118 维观测的**唯一**生成处；训练环境必须复用 |
| 660~730 | **掩码** `build_mask`：可用点（`point_usable`）、可打目标（机器人 id）、隧道、4 个标志位 | RL 的可用动作集合，Guard 复用同一判定 |
| 730~1000 | **保底三段**：`pick_supply_point`（回血/补弹/脱战，含双阈值锁存）→ `pick_task_point`（夺回/回防/侧别/后段顺序/野位置恢复）→ `assign_tunnel`（配隧道）→ `pick_aim`（锁定打死为止→贴脸→自瞄→前哨）+ `planner_fallback`（三段组合） | **保底决策本体**；BT 的 `PickSupply/PickTaskPoint/PickAim` 调的就是这四个 |
| 1000~1203 | **仲裁 + Guard**：`choose_decision`（profile 0/1/2）、`apply_guard`（死亡/裁判过期/低电/点可用/前哨锁/隧道合法/买卖/开火/抖动抑制/过洞锁） | 所有安全规则集中在这里 |

### 2.2 `src/bt_nodes.cpp`（612 行）——把逻辑编排成树

| 内容 | 说明 |
|---|---|
| 5 个**有状态/执行**节点 | `NavAction`（发导航、跨区域没给隧道就拒绝）、`AimAction`（只发 `aim_set` 意图）、`TunnelAction`（过洞五段 + 过洞锁）、`BuySupply`（买弹买血，3 s 冷却）、`Standby`（停车停火） |
| 10 个**同步**节点 | `BuildObservation`、`BuildMask`、`SelectPhase`、`SelectSide`、`PrepareDecision`、`PickSupply`、`PickTaskPoint`、`PickAim`、`ChooseDecision`、`GuardDecision` |
| `register_nodes()` | 把上面 15 个节点注册进 BT 工厂（`main.cpp` 启动时调） |

> 约定：**所有状态放 `Context`，不放节点成员**——`ReactiveSequence` 每 tick 从头重跑，成员变量会被冲掉。

### 2.3 `src/main.cpp`——节点入口

- 声明参数（`config_file`（**必填**）、`data_source`、`profile`、`schema_hash`…）；
- 加载 `decision.yaml` → `Context.cfg`；
- 按 `data_source` 选话题表（`cfg.topics_sim` / `cfg.topics_real`）灌进 `RosPortsConfig`；
- 建 BT 工厂、注册节点、加载 `trees/main.xml`；
- **20 Hz tick**：`tree_.tickOnce()`；
- 发布 `/sentry/rl/observation`（118 维 `Float64MultiArray`）、`/sentry/rl/mask`、`/sentry/rl/schema_hash`；订阅 `/sentry/rl/decision` 写进 `Context.rl`（带锁和时效）；
- **1 Hz 发布 `/sentry/iface_status`**：把 `RosPorts::iface_report()` 的每条链路统计序列化成一行 JSON
  （`tools/iface_monitor.py` 订阅它渲染成表）。

> **没有进程内注水通道了。** 以前 `use_ros_ports:=false` 会走 `DemoPorts` + 内置 `demo_config()`，
> 那是"绕开真实接口"的路径，已随需求删除：`config_file` 现在是必填参数，`ctx_->ports` 恒为 `RosPorts`。
> `DebugPorts` / `StubPorts` 仍然存在，但**只给单元测试用**，节点里没有任何分支会走到它们。
>
> 数据源开关 `data_source`（`sim` / `real`，默认 `real`）**只切换话题表**，不切换端口实现：
> 两种模式下数据都从真实 ROS 话题进出，消息类型完全一致。`real` 模式下还会打开
> **仿真数据守卫**（`RosPorts::enable_data_source_guard()`）：一旦 `/sentry/data_source`
> 上有人自称 `"sim"`，立刻把裁判快照置为无效，让既有 Guard 停车并限流打 ERROR。

### 2.4 `src/ports_adapter.cpp`（276 行）——ROS 落地

订阅裁判/位姿/雷达/自瞄/折叠/导航状态，实现 `Ports` 的每个虚函数；文件头写了**每个话题名与消息类型**。这是"数据从哪来"的唯一真源。

### 2.5 `src/config_loader.cpp`（505 行）——yaml → Config

- 解析 `points / tunnels / keepouts / outposts / high_ground / caps / safety / field_to_map`；
- **校验**：id 重复、region 非法（`high`/`supply` 会报错）、隧道 corners 必须是 4 点、对正点必须在折叠区内、隧道两端的区域必须不同、`high_ground` 至少 3 顶点、`side_choice ∈ {0,1}` 等；
- 发出**告警**（如对正点区域 `TO_FILL` → 该隧道不参与路由）；
- 应用 `field_to_map`（把点/隧道/禁区/高地从场地系搬到导航地图系）。

---

## 3. 配置、树、测试、工具

| 文件 | 作用 | 关联 |
|---|---|---|
| `config/decision.yaml`（176 行） | **唯一运行配置**：strategy/side_choice、caps、safety 全部阈值、39 个点、6 条隧道、前哨坐标、高地多边形 | 点表段由 `tools/sync_points.py` 从 `docs/field/candidates.yaml` 生成；加载校验在 `config_loader.cpp` |
| `trees/main.xml`（35 行） | 主树：门控 → 观测 → 掩码 → 阶段/侧别 → 保底三段 → 仲裁 → Guard → 执行 | 节点名必须与 `bt_nodes.cpp` 注册名一致 |
| `test/core_test.cpp`（972 行 / 43 例） | 几何、路由、掩码、保底、瞄准、Guard、锁存、巡逻、看门狗判据 | 直接调 `core.hpp`，不接 ROS |
| `test/config_test.cpp`（328 行 / 12 例） | yaml 解析与非法值（`zone: high`、`zone: supply`、id 重复、隧道几何） | 调 `config_loader.cpp` |
| `test/tunnel_test.cpp`（331 行 / 11 例） | 过洞五段流程（含拒绝过洞、超时、冷却） | 用 `DebugPorts` 驱动 `TunnelAction` |
| `tools/rl_inference_node.py`（256 行） | RL 推理**参考实现**：订阅 obs/mask、校验 schema、解码 13 整数、5 Hz 发布 | 与 `rl_integration.md` 对应；训练侧照它写 |

---

## 4. 工作区里其它目录/工具

| 路径 | 作用 |
|---|---|
| `tools/sync_points.py` | `docs/field/candidates.yaml` → `decision.yaml` 的点表段（id 去字母前缀变整数） |
| `tools/align_map.py` | 导航建图系 → 场地系的对齐：给 3 个以上**洞中心**在建图里的坐标，解 SE(2)，写回 `field_to_map` |
| `tools/reward_audit.py` | 奖励权重回归审计：每局各项奖励累计值 + 胜负 → 逻辑回归，查符号反了的奖励项 |
| `docs/field/gen_high_ground.py` | 从 STL 高程图生成"高地"多边形候选 |
| `docs/field/render_candidates.py` | 重画候选点图（同 region 同色、zone 用不同标记、含对正点与双方关键点） |
| `docs/` | 设计/交接/训练/规则核对，见下表 |

---

## 5. 文档之间怎么关联

| 文档 | 谁该看 | 与代码的关系 |
|---|---|---|
| `docs/design_full.md` | 所有人 | **代码现在怎么跑**的全量说明（节点表、选点顺序、Guard 规则、参数） |
| `docs/handover_for_ai.md` | 接手的人/AI | 硬约束、数据状态、待办 |
| `docs/rl_training_doc.md` | 训练方（GPT） | 自包含：观测 118 维逐位、掩码、决策 13 位、奖励全表、课程、验收、Arena-1 要改的地方 |
| `docs/rl_integration.md` | 训练方 | 接口细节（话题、维度、自检清单） |
| `docs/rules_verified.md` | 所有人 | 2027 规则手册核对结果（金币/兑换/回血/前哨/哨兵/胜负） |
| `docs/sentry_bt_design_v1.md` | 追溯设计 | 早期设计文档，部分已被 `design_full.md` 取代 |
| `docs/field/README.md` | 场地/点位 | 坐标系、关键点、隧道表、候选点文件说明 |
| `docs/task_list.md` / `interface_requirements.md` | 各组 | 分工与待确认接口（早期文档） |
| `docs/code_map.md` | **本文** | 文件级索引 |

---

## 6. 「我想改 X，该动哪里」

| 需求 | 动这里 | 别忘同步 |
|---|---|---|
| 换/加点位 | `docs/field/candidates.yaml` → 跑 `tools/sync_points.py` | 重画 `render_candidates.py` |
| 改区域归属/隧道两端 | `decision.yaml` 的 `tunnels[].align[].region` | 过洞入口选择、路由测试 |
| 改保底任务优先级 | `core.cpp : pick_task_point` | `core_test.cpp` 对应用例、`design_full.md` §5.1 |
| 改 zone 内怎么挑点（巡逻/最近） | `core.cpp : pick_point` / `pick_point_patrol` | 同上 |
| 改回血/补弹/买卖阈值 | `decision.yaml` 的 `safety.*` | `rl_training_doc.md` 附录 A 的参数表 |
| 改安全规则 | `core.cpp : apply_guard` | `design_full.md` §8 的 Guard 表 |
| 改观测维度 | `common`: `types.hpp` Observation + `main.cpp` 序列化 | **必须**同步 `rl_integration.md`、`rl_training_doc.md`、`schema_hash`、训练侧 |
| 改目标/掩码语义 | `core.cpp : build_mask` + `pick_aim` | 两份 RL 文档 + `tools/rl_inference_node.py` |
| 改树结构/加节点 | `trees/main.xml` + `bt_nodes.cpp` 注册 +（如需共享状态）`Context` | `design_full.md` §4 |
| 改奖励 | 只在 `docs/rl_training_doc.md` §5（奖励在训练侧算，代码里没有） | `tools/reward_audit.py` 跑一遍审计 |
| 对齐建图坐标系 | `tools/align_map.py --write` | — |

---

## 6.5 外部依赖：桥（`ros2_libxr`）/ 导航 / 自瞄 / 雷达

**本工作区只有 `src/sentry_decide` 一个包**，桥、导航、自瞄、雷达都是**外部包**，源码不在这里。
决策层只通过话题与它们交互（`ports_adapter.hpp` 里的 `RosPortsConfig` 是默认话题表）：

| 方向 | 话题（默认） | 来自/去往 | 谁在用 |
|---|---|---|---|
| 订阅 | `/referee/summary` | **桥**（串口→ROS） | 血量/弹量/金币/阶段/前哨/增益 |
| 订阅 | `/odom`、`/yawmotor_angle` | **雷达定位（我方坐标）**、电控（云台角） | 观测 6–10 |
| 订阅 | `/nav_status` | 导航 | `nav_state`（巡逻到达判定） |
| 订阅 | `/sentry/radar_state`、`/sentry/aim_view`、`/sentry/aim_targets` | 雷达、自瞄 | 敌人/降级判定 |
| 订阅 | `/sentry/rl/decision` | RL 推理节点 | 仲裁输入 |
| 发布 | `/goal_pose`、`/nav_cancel` | → 导航 | 目标点、过洞对正点 |
| 发布 | `/cmd_vel`、`/move_mode`、`/cmd_spin` | → 电控 | 兜底直控（正常走导航） |
| 发布 | `/target_euler`、`/gimbal_fold_cmd`、`/sentry/attack_cmd` | → 云台/自瞄 | 瞄准意图、折叠指令、开火 |
| 发布 | `/sentry/buy_ammo`、`/sentry/buy_hp` | → **桥** | 兑换（桥转串口发裁判） |
| 发布 | `/sentry/rl/observation`、`/mask`、`/schema_hash` | → RL | 118 维观测 / 掩码 |

**桥侧还欠的活**（详见 `docs/task_list.md` G3–G6、`docs/interface_requirements.md` BRG-01~07）：

| 编号 | 缺口 | 影响 |
|---|---|---|
| G3 | 桥零速超时 3 s → 应 0.2–0.3 s | 链路断了车还在跑 |
| G4 | 桥缺买弹/回血/复活/切姿态入口 | 决策层只能发话题，桥转不出去 |
| G5 | `RfidStatus` 缺 8 个隧道增益点字段 | 过洞状态无法校验，只能靠区域记账 |
| G6 | 桥缺比赛开始/结束事件 | `IsMatchRunning` 门控依赖裁判，缺事件会晚起/晚停 |

> 所以"我的 ros2_libxr 桥呢"——**它不在这个仓库**。决策层这边只负责"把意图发成话题"，
> 桥负责"话题 → 串口 → 下位机"。两边靠上面这张表对接，改话题名只改 `RosPortsConfig`。

## 6.55 雷达接口（`rm2026_vision_interface`）

雷达组给了补丁，已合入。我们这边**只负责接收**（不启动雷达、不做客户端），对方用自定义客户端往同一个话题发同样的消息。

| 项 | 值 |
|---|---|
| 话题 | `/sentry/radar_snapshot` |
| 类型 | `rm2026_vision_interface/msg/SentryRadarSnapshot` |
| 坐标系 | `header.frame_id` 必须是 `referee_field`，与当前 `radar_frame_id` 配置一致 |
| 健康判定 | 未收到 → `kRadarLost`；年龄 > `radar_lost_ms`(1000) → lost；> `radar_stale_ms`(300) → stale |
| 数据落地 | `RosPorts::radar_enemies()/radar_mates()/radar_outposts()/kills()`，**过期时返回空** |
| 坐标变换 | 雷达直接输出裁判场地系，决策不转换雷达坐标；导航通过 `nav_to_field` 接入，`enemy_rel_frame` 必须是 1 |

**`src/rm2026_vision_interface/` 是占位包**：消息字段是按补丁用法反推的，等雷达组给正式 `.msg` 原文后**直接替换**（字段名/类型/常量值必须一致，否则解析对不上）。

补丁的关键约定：

- 敌人槽位按兵种固定顺序填充，`robot_type` 必须等于槽位兵种（`{1,3,4,6,7}` = 重装/步兵/步兵/空中/哨兵，2027 阵容），
  且 `robot_id` 必须等于 `id_base + 兵种号`，**红方 id_base = 100、蓝方 = 0**——不符合的帧会被整槽丢掉。
- 旧帧保护：`pipeline_epoch` 变化时作废，`sequence` 更小的帧丢弃。
- 决策侧两处小改（补丁带的）：① 只有 `visible` 的敌人才算可打目标；② 锁定目标必须 `visible` 才算"还看得见"。

## 6.6 整局跑通：靠 Arena-1 仿真桥，不靠进程内假硬件

以前是 `DemoPorts` 在进程里伪造"假车挪步 / 假裁判刷新 / 折叠即时反馈"。那条路径已删除，
现在整局跑通靠 `tools/arena_ros_bridge.py`：它把 Arena-1 仿真的真值发成 ROS 话题，
再把决策层的指令翻译回 Arena 动作，**双向都走真实话题**。

| 桥补的"实车部件" | 为什么需要 |
|---|---|
| 导航控制器（`NavController`） | 决策层下发的是**目标点**（实车上由 Nav2 执行），Arena 只吃 `move` 速度方向。实测直线开过去会撞在洞口墙脚上停住（场地 y 停在 12.62 上不去），所以用 Arena 自己的 `sdk.navigate()` 做膨胀墙角的避障寻路 |
| 折叠状态机（`FoldMechanism`） | Arena 2027 哨兵的 `posture` 只有 `move/attack/defense`，**没有折叠机构**，桥按 `--fold-delay` 模拟时序。注意决策层每 tick 重发折叠指令，状态机必须幂等，否则计时器被反复重置、永远停在"折叠中" |
| 裁判/雷达/区域/云台角 | 全部由桥从 `Match.observation()` 真值换算，随比赛动态变化（血量、经济、前哨控制度、击杀、剩余时间） |

实测（`--own-team blue --seed 1`，`data_source:=sim`）：车从出生点出发 → 避障绕行 →
`t≈12s` 折叠 → 穿我方路上洞 → `t≈18s` `region` 由 0(own_low) 变 2(mid) → 展开 →
继续前往下一个目标点，全程无"拒绝过洞"、无崩溃。

> `DebugPorts` 另有 `auto_arrive_s`（默认 0 = 永远 running）：设成 > 0 时"下发目标满这么多秒自动报到达"，
> 方便测试/回归跑到"到达之后"的分支（巡逻换点、过洞 kWaitEntry）。**仅供测试使用。**

## 7. 构建、测试、跑起来

```bash
cd /home/chengdong/27BT-UC
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sentry_decide --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select sentry_decide && colcon test-result --verbose

./build/sentry_decide/sentry_decide_tests          # 43 例：几何/路由/掩码/保底/瞄准/Guard/锁存/巡逻
./build/sentry_decide/sentry_decide_config_tests   # 14 例：yaml 解析/校验（含 topics 接线表）
./build/sentry_decide/sentry_decide_tunnel_tests   # 11 例：过洞五段

# 仿真联调：终端 1 起桥，终端 2 起决策层，终端 3 看接口数据流
python3 tools/arena_ros_bridge.py --own-team blue --duration 420 --seed 1
ros2 run sentry_decide sentry_decide_node --ros-args \
  -p data_source:=sim \
  -p own_team:=red -p config_file:=$(ros2 pkg prefix sentry_decide)/share/sentry_decide/config/decision.yaml
python3 tools/iface_monitor.py
```

**改完必须做的三件事**：`colcon build` 通过、三组测试全过、相关 `.md` 同步。
