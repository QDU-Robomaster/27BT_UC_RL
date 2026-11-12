> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 哨兵决策层 · AI 交接文档

> 写给接手的 AI（以及负责训练 RL 的那个 AI）。
> 更新时间：本会话结束时。**先读第 1、2 节再动手**，第 2 节是硬约束，违反会被打回。
> 代码在 `/home/chengdong/27BT-UC/src/sentry_decide`，场地数据在 `/home/chengdong/27BT-UC/docs/field`。

---

## 1. 这个项目在做什么

RoboMaster 2027 哨兵决策层：**RL 只出高层决策（去哪、打谁、过不过洞），行为树负责执行与兜底**。

- RL 下发：目标点 id、隧道 id、目标 id、是否开火、是否买弹/买血；
- 决策层自己算：掩码（什么能做）、安全过滤（Guard）、保底策略（RL 断联/降级时）；
- 导航负责：路径、对正、转向、坐标系换算（`fake_vel_transform` 让导航永远看到朝向 0）；
- 自瞄负责：瞄准、跟踪、扫描、开火时序；
- 电控负责：折叠机构、买弹买血的实际执行。

一句话：**决策层不发速度、不发云台角、不做路径规划**。

---

## 2. 硬约束（用户明确要求，必须遵守）

1. **不许猜坐标**。所有点位、对正点坐标由用户给。未给就是 `TO_FILL`，不要填默认值。
2. **Arena 脚本不可信**，已废弃。场地几何只看 **STL**（`RMUC2027_V1.0.0.STL`，mm）。
   STL 包围盒 y 为 0–16 m，但**上下各约 0.5 m 是场外边距**，可通行场地是 **28 m × 15 m**；
   场内换算 **`STL y = 场地 y + 0.5`**。
3. **不要改用户的点表判据**：`region` / `zone` 由用户标，AI 只做校验和提醒。
4. **区域不是几何**：不需要区域边界线。区域是"点"的属性。
5. 改完必须 `colcon build` + 跑测试；文档要同步。

---

## 3. 架构

```
main.cpp (20 Hz tick)
  └─ ReactiveFallback
       ├─ ReactiveSequence
       │    ├─ IsMatchRunning          门控（game_progress == 4）
       │    ├─ BuildObservation        组 Observation（118 维观测的源头）+ 发 /sentry/rl/observation
       │    ├─ BuildMask               算 Mask + 发 /sentry/rl/mask
       │    ├─ ChooseDecision          RL 新鲜就用 RL，否则保底；按 profile 仲裁
       │    ├─ GuardDecision           安全过滤（前哨锁、折叠、买弹买血合法性、换点驻留）
       │    └─ ReactiveFallback
       │         ├─ TunnelAction       有过洞请求时：五段流程（见 §4.2）
       │         └─ Parallel
       │              ├─ NavAction     导航到 target_point
       │              ├─ AimAction     aim_set(打谁/能否开火)
       │              └─ BuySupply     买弹/买血（带冷却）
       └─ Standby                     停火、停车
```

关键文件：

| 文件 | 职责 |
|---|---|
| `include/sentry_decide/types.hpp` | Region/Zone/Phase/Profile 枚举、`PointDef`、`TunnelDef`、`Config`、`Observation`、`Mask`、`Decision`、`PlanState` |
| `include/sentry_decide/ports.hpp` | 所有对外接口（导航/底盘/折叠/裁判/自瞄/买弹买血）+ `StubPorts`/`DebugPorts` |
| `include/sentry_decide/core.hpp` + `src/core.cpp` | 纯逻辑：几何、路由、观测、掩码、保底、Guard |
| `include/sentry_decide/bt_nodes.hpp` + `src/bt_nodes.cpp` | 行为树节点 + `Context` |
| `src/config_loader.cpp` | yaml → Config，含几何校验 |
| `src/ports_adapter.cpp` | ROS 实现（话题名见文件头） |
| `src/main.cpp` | 节点、参数、观测/掩码/决策收发 |
| `trees/main.xml` | 上面的树 |
| `tools/rl_inference_node.py` | RL 推理参考节点（OBS_DIM=118，决策 13 整数） |

---

## 4. 本会话确定的关键行为（**这些是结论，不要推翻**）

### 4.1 区域与区域记账

- Region 只有 5 个：`own_low / own_high / mid / enemy_low / enemy_high`（`-1`/`TO_FILL` = 未填）。
- **区域是点的属性**：车在哪个点/到达哪个点，区域就是那个点的 region。没有任何区域边界几何。
- **当前区域以导航为准**：`Ports::current_region()`（-1 = 没给）；导航不给时才用决策层记账兜底
  （开局 `start_region` / 过洞展开后的出口区域）。
- `plan.current_region` 三处更新：
  1. 开局 = `start_region`（**固定 `own_low`**，开赛一定在我方家旁边的低处）；
  2. 到达目标点（导航 SUCCESS）= 该点 region；站在已标点 1 m 内也校正；
  3. 过洞成功展开 = 出口对正点绑定的 region。
- **复活是原地复活**，区域不重设（曾错误地重设过，已删除）。
- 区域对不上隧道的两端 → **拒绝过洞**（不发导航、零速、清 tunnel_id、5 s 冷却）。**不做几何猜测**：猜错入口会从洞口另一侧接近，那时没折叠，云台必撞。

### 4.2 过洞（`TunnelAction`）

导航自己会识别洞口并完成对正，所以决策层**只发位置**：

```
① nav_set_goal(对正点一)        ← 只有 (x, y)，没有朝向参数
② fold_set(true)  → 等 FOLDED
③ nav_set_goal(对正点二)
④ fold_set(false) → 等 UNFOLDED
⑤ current_region = 出口点 region，清 tunnel_id → 返回 FAILURE（交回 Nav/Aim 去最终目标）
```

- 入口选择：`current_region == align_region[i]` → 用 `align[i]`，另一端是出口。
- 已在折叠区内且未折叠 → 停车不动；已折叠 → 只许往前开到出口点，不许倒车。
- 超时：单段导航 25 s、折叠/展开 3 s；失败后同一条隧道 5 s 冷却。
- 已删除参数（代码与 yaml 里都不存在了）：`pass_width_m`、`pass_offset_deg`（洞净宽/偏角校验没实现，过洞朝向由导航对正，决策层不发朝向）。
- 已废弃但仍存在、代码不读：`caps.has_goal_orientation`、`cross_speed_mps`、`lateral_tol_m`、`yaw_tol_deg`、`velocity_frame`、`yaw_from_gimbal_frame`、`nav_idle_guard/nav_idle_s`。

### 4.3 补给 / 回血 / 买弹买血

- **家 = 补给区，同一处**（代码里 home/supply 合并成一个池子，取最近）。
- ✅ **已核对 2027 规则 §5.4.2「补给区获取」**：哨兵**每分钟**可在己方补给区增益点免费领 **100 发**，
  未领的可累积（剩 30 s 首次激活即 +600）。所以"60 s 一次、弹数跳增 ≥80 估计领取时刻、`supply_ready` 最后 15 s 置 1"这套模型**与规则一致**，保留。
- 血：补给区增益点**每秒回 10% 上限**（开赛 4 min 后且脱战 25%/s）；远程买血是 50+ROUNDUP((420−t)/60×20) 币/次、6 s 到账。
- 已在补给点上且剩余等待 ≤ 30 s → 原地等，不往返。
- 血量 < 30%：家近（≤ 8 m）或没钱 → 直接回家；**激烈交火 + 家远 + 有钱 → 先脱战，脱战后买血**。
- 弹 ≤ 50 且币 ≥ 200 → 直接远程买 100 发，不等刷新。
- **买弹/买血必须脱战**：`since_hp_drop_s ≥ 1.5 s` 且最近敌人 ≥ 5 m（或无敌）。掩码 `allow_buy_ammo/allow_buy_hp` + Guard 双重把关。
- **脱战不是干等**：交火中要买东西（或弹见底）→ 主动导航到"脱战点"（同区域、离敌人尽量远、跑 ≤ 6 m）。

**买 vs 领 的取舍（金币是稀缺资源，先算清再动）**

| 场景 | 免费领（回家） | 花钱买（远程，提交后 6 s 到账） | 现在代码怎么做 |
|---|---|---|---|
| 弹 < 100，快可领（`supply_ready`） | 0 金币，跑一趟 | — | **领**（`ammo_supply_min=100`） |
| 弹 ≤ 50，走不开 | 要放弃位置 | 远程 150 币/100 发；补给区非远程 100 币/100 发 | 看金币，`ammo_buy_min_coins=200` 才允许 |
| 血 < 30%，家近（≤ 8 m） | 0 金币 | — | **回家**（`hp_home_ratio=0.30`） |
| 血 < 30%，家远 + 交火 | 硬闯风险 | 50+ROUNDUP((420−t)/60×20) 币/次，6 s 到账，越晚越便宜 | 先脱战，脱战后买（`hp_buy_min_coins=300`） |
| 血 30–50% | 不急 | — | 不买（`hp_buy_ratio=0.50` 门槛） |

- ✅ 单价已按规则核对：远程弹 1.5 币/发、补给区非远程 1.0 币/发、远程回血 50+ROUNDUP((420−t)/60×20) 币/次、立即复活 ROUNDUP((420−t)/60)×80+等级×20 币/台（见 `docs/rules_verified.md`）。
- ✅ 金币已核对：**初始 800**，每分钟 +100，最后 1 分钟 +300，全场 1600（不是 200）。
- 原则：**免费额度先吃满**（弹药每分钟 100 发可累积不收钱），只有"额度用光 + 走不开"才买；
  **回家回血免费且快（10%/s）**，远程买血只在"家远 + 已脱战"时用，且越晚买越便宜。

### 4.4 Zone（7 种）

`home / patrol / outpost / hole / defend / harass / retake`。**没有 `high`（制高点，哨兵上不去，写进去会报错）**；**也没有 `supply`**——补给区和家是同一处，已合并进 `home`，写 `supply` 同样报错。

- `home`：家 = 补给区（回血点 + 领弹点），位置 `(25.39, 13.48)`。
- `defend`：回防点（敌人压进我方半场时回的位置）。
- `retake`：**夺回点**——我方前哨被对面推掉/占领后，去夺回它的位置；
  判定 `our_outpost_lost()`：`outposts[0]` 已知且（`alive==false` 或 `owner==2`）。
  ⚠️ 裁判 `0x0101 outpost_state` 的 2-bit 编码没确认，控制权判据是 TO_FILL。
- `harass`：骚扰位（穿洞到对方半场的落点）。

保底选点顺序（**L/R 两条路并列，不互为兜底**）：

1. 血低 → `home`；弹低 → `home`
2. 我方前哨丢了 → `retake`
3. 敌人踩进高地多边形（入侵高地）→ `defend`
4. **开局选的那一边就是默认任务**：`side=L` → `outpost`（打前哨）；`side=R` → `hole`（压狗洞）
   —— 某一边没可用点就**保持驻留/停车**，不会自动换边
5. 前哨被推掉之后（post）→ `hole` → `harass` → `defend` → `patrol`

"要不要先去和步兵集合"是**按场面决定的可选项**，保底不强制；选择哪一侧在开局一次定下（`side_choice` 默认 0 = 左）。

### 4.5 保底（RL 断联/影子/降级）

| 步骤 | 规则 |
|---|---|
| 阶段 | **只看当前状态不看时间**：己方前哨需要防守，或对侧前哨 HP>0 且本队控制码为 2 → `outpost`；否则 → `post`。重建/控制变化会重新评估，不使用 `PlanState::outpost_down` 单次锁存。`pre` 已取消；`late` **不再按 `t>380 s` 进入**（等终局判据定下来再接，当前不会进入）；`outpost_lock_s` 保留仅作兼容 |
| 选点 | 见 §4.4；选中点跨区域时**必须配 tunnel_id**（`route_tunnels().front()`），否则 NavAction 停车 |
| 目标 | 雷达可见敌人 → 自瞄跟踪目标 → 雷达丢失时自由交火 |
| 换点 | 连续 3 帧一致 + 距上次换点 ≥ 2 s |
| 前哨锁 | 对方前哨未被推掉前只允许 `outpost / home / defend` 点（R 侧另加 `hole`）；无可用则保持驻留点，否则停车。**对面压过来时可以先去 defend 点防守** |

### 4.6 RL 接口（已升级，训练侧必须同步）

| 项 | 值 |
|---|---|
| 观测 | **118 维**，`schema_hash = sentry-obs-v4-118` |
| 新增观测 | `since_supply_s, supply_ready, dist_home, dist_supply, since_hp_drop_s, dist_nearest_enemy, in_combat` |
| 掩码 | `[allow_free_fire, allow_fire, allow_buy_ammo, allow_buy_hp, n_points, ids…, n_targets, ids…, n_tunnels, ids…]` |
| 决策 | **13 个整数**（第 11、12 位是 buy_ammo、buy_hp） |

`dist_supply` 与 `dist_home` 现在**恒等**（补给区就是家），字段保留是为了不挪动已有维度。

奖励新增项（详见 `docs/rl_training_handover.md` §7）：领弹窗口正中 +1.0、合理买弹/买血 +1.5、合理回血 +1.0、**脱战成功 +2.0、同区域脱战再 +2.0、脱战失败 −3.0**、**击杀 +3.0、2 min 内摧毁前哨 +5.0、2 min 内没摧毁 −6.0**、违规 −5.0。

---

## 5. 当前数据状态（**未完成项就在这里**）

### 5.1 隧道（6 条，已定）

`docs/field/tunnels.yaml`、`docs/field/align_points.csv` 都由 `decision.yaml` 镜像生成。

| 隧道 | 走向 | 折叠区范围 | 洞中心 | 两端区域（对正点） |
|---|---|---|---|---|
| `own_road_tunnel` | — | x 18.18–19.18，y 11.50–14.00 | (18.68, 12.85) | own_low / mid |
| `enemy_near_tunnel` | — | x 11.50–15.50，y 13.08–13.84 | (12.63, 13.46) | mid / enemy_low |
| `enemy_far_tunnel` | — | x 12.50–15.50，y 13.94–14.94 | (13.98, 14.44) | mid / enemy_high |
| `enemy_road_tunnel` | — | x 8.82–9.82，y 1.00–3.50 | (9.32, 2.15) | enemy_low / mid |
| `own_near_tunnel` | — | x 12.50–16.50，y 1.16–1.92 | (15.37, 1.54) | mid / own_low |
| `own_far_tunnel` | — | x 12.50–15.50，y 0.06–1.06 | (14.02, 0.56) | mid / own_high |

命名规则：隧道名 = 它服务的那一侧（`own_*` 通我方区域，`enemy_*` 通对方区域）。

- 坐标系：**我方在 x 大的一侧**，公路隧道在我方右手边；敌方三条 = 我方三条绕场心旋转 180°。
- STL 核对过：三个我方折叠区都框住了实际洞体结构（`docs/field/stl_tunnels_check.png`）。
- ⚠️ **12 个对正点的 `region` 全是 `TO_FILL`** → 现在所有隧道都不参与路由。
- **对正点 region 绑在 `decision.yaml` 的隧道里**：`tunnels[].align[i].region`（或简写
  `align: [[x,y],[x,y]] + connects: [own_high, mid]`）。`docs/field/align_points.csv` 只是
  A01–A12 的坐标表，**不承担绑定**；改完跑 `docs/field/render_candidates.py` 会重画到图上。

### 5.2 点表

- `docs/field/candidates.{png,csv,yaml}`：**38 个已标 region + zone 的点**
  （own_low 14 / own_high 3 / mid 15 / enemy_low 4 / enemy_high 2），同 region 同色、不同 zone 不同标记。
  zone 分布：defend 21 / harass 6 / patrol 4 / hole 3 / outpost 2 / retake 2（P030、P086）。
- 家/补给点：`id=100, (25.39, 13.48), region=own_low, zone=home`（已写进 `decision.yaml`）。
- ✅ **38 个点已导入 `decision.yaml`**（连同家共 39 个，id = P003→3 这种数字），
  由 `tools/sync_points.py` 从 `candidates.yaml` 生成；改点改 `candidates.yaml` 再跑一次即可。
- ✅ `zone` 已全部标好（defend 21 / harass 6 / patrol 4 / hole 3 / outpost 2 / retake 2 / home 1）；
  `phases` 统一 `[outpost, post, late]`（`pre` 已取消）。

### 5.3 其他

- 禁区 2 个（敌方基地、堡垒）坐标**来自已废弃的 Arena**，未校验，不要当真。
- `field_to_map` 默认关闭，等实车地图标定后再填。

---

## 6. 待办（按优先级）

1. **对正点 region（A01–A12）**：用户填 → 写进 `decision.yaml` → 跑连通性检查（从家出发，哪些区域走自由边、哪些必须过洞）。
2. **点的 zone/phases**：用户填 → 写进 `decision.yaml` 的 `points`。
3. **确认 mid 区域里 10 个点是否在中央高地**（地形 0.5–0.6 m，需经坡道上去）：`P028 P040 P045 P051 P070 P079 P086 P101 P114 P128`。若哨兵上不去，要删或改。
4. **禁区坐标**用 STL 重新核对。
5. **电控折叠接口**接入后把 `caps.has_fold` 改 `true`，实测一遍过洞。
6. **买弹/买血执行端**（裁判/客户端）接 `/sentry/buy_ammo`、`/sentry/buy_hp`。
7. RL 训练侧跟 v4-118 对齐（观测 118、决策 13、掩码多两位；新增两维需雷达接上，否则恒 -1）。

---

## 7. 验证与命令

```bash
cd /home/chengdong/27BT-UC
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sentry_decide --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select sentry_decide && colcon test-result --verbose

./build/sentry_decide/sentry_decide_tests          # 43 例：几何/掩码/保底/Guard
./build/sentry_decide/sentry_decide_config_tests   # 14 例：yaml 解析/校验/TO_FILL/接线表
./build/sentry_decide/sentry_decide_tunnel_tests   # 11 例：过洞流程（离线，不接 ROS）

# 仿真联调（Arena-1 仿真 → 真实 ROS 话题 → 决策层 → 再回仿真）
python3 tools/arena_ros_bridge.py --own-team blue --duration 420 --seed 1
ros2 run sentry_decide sentry_decide_node --ros-args \
  -p data_source:=sim \
  -p own_team:=red -p config_file:=$(ros2 pkg prefix sentry_decide)/share/sentry_decide/config/decision.yaml
python3 tools/iface_monitor.py          # 看每条接口的实时数据流
```

当前状态：**三组测试全过**（43 / 14 / 11）；仿真实跑可整局跑到"过洞 → 换区域 → 继续巡逻"。

> **`config_file` 现在是必填参数**，`use_ros_ports` / `debug_auto_start` / `debug_fold_available`
> 三个演示参数已删除。数据源开关换成 `data_source`（`sim` / `real`，默认 `real`），
> 它只切换 `decision.yaml` 里的 `topics.sim` / `topics.real` 两张话题表，
> **不改变数据通路**——两种模式都从真实 ROS 话题进出。

---

## 8. 文档地图

| 文档 | 内容 |
|---|---|
| `docs/sentry_bt_design_v1.md` | 主设计：坐标系、数据源、区域、隧道、过洞流程、参数、Guard、保底、RL 接口 |
| `docs/rl_training_doc.md` | **给训练方（GPT）：自包含训练文档**——环境模型、接口契约、架构、全部奖励、课程、验收、待接数据 |
| `docs/rl_training_handover.md` | 早期训练交接（红线、环境参数、奖励公式、课程），现以 `rl_training_doc.md` 为准 |
| `docs/rl_integration.md` | 接口细节：观测 118 维逐位表、掩码顺序、决策 13 位、自检清单 |
| `docs/task_list.md` | 给各方（自瞄/电控/导航/雷达/裁判/训练）的任务清单 |
| `docs/field/README.md` | 场地资料：坐标系约定、关键点、隧道表、文件说明 |
| `docs/interface_requirements.md` | 早期接口需求（与 task_list 有重叠，可删） |

---

## 9. 给下一位 AI 的工作方式建议

1. **先读 `src/sentry_decide/src/core.cpp` 和 `bt_nodes.cpp`**，别只看文档——文档曾经落后于代码。
2. 用户会直接给点、给判据；**你的工作是校验**（用 STL 查地形高度/障碍、检查间距与坡道、检查区域一致性），不是替他决定。
3. 用户对"猜"零容忍。任何"我觉得应该是这样"的数值都要先问。
4. 改完必须同步三处：代码 + `decision.yaml` + 文档；测试不许挂。
5. 场地几何只用 STL：可参考本次用过的做法（读 STL → 取三角形 → 高度/聚类查询）。
6. 行为树语义已实测：`ReactiveFallback` 在子节点 RUNNING 时不会 tick 兄弟；`ReactiveSequence` 每 tick 从头重跑（所以状态必须放 `Context`，不能放节点成员）。
