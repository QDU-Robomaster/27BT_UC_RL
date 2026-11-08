> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 哨兵决策层 · 全量功能说明书

> 版本：当前代码为准（`src/sentry_decide`）。**这份文档描述"代码现在怎么跑"**，
> 与设计意图不一致的地方用 ⚠️ 标出；未接的数据源用 **TO_FILL** 标出。
> 图例：✅ 已实现并测试 ｜ ⚠️ 实现了但有已知缺口 ｜ ❌ 未实现/仅有接口

---

## 0. 一句话总览

**RL 只出高层决策（去哪、打谁、开不开火、买不买），行为树负责执行、兜底与安全**。
决策层**不发速度、不发云台角、不做路径规划**；导航负责路径/对正/坐标换算，自瞄负责瞄准/开火时序，
电控负责折叠与买弹买血的实际执行。

数据流（20 Hz tick）：

```
Ports(ROS) ──► BuildObservation ──► Observation(118 维) ──► /sentry/rl/observation
                     │
                     ├──► SelectPhase  ─┐
                     ├──► SelectSide   ─┤
                     ├──► PrepareDecision ──► PickSupply ──► PickTaskPoint ──► PickAim
                     │                                        └──► 保底 Decision
                     └──► BuildMask ──► Mask ──► /sentry/rl/mask
                                              │
RL /sentry/rl/decision ──► ChooseDecision(仲裁) ──► GuardDecision(安全过滤) ──►
     ReactiveFallback(TunnelAction | Parallel(NavAction, AimAction, BuySupply)) ──► 执行
```

---

## 1. 模块与文件

| 文件 | 职责 |
|---|---|
| `include/sentry_decide/types.hpp` | 枚举（Region/Zone/Phase/Profile/Source）、`PointDef`/`TunnelDef`/`Config`/`Observation`/`Mask`/`Decision`/`PlanState` |
| `include/sentry_decide/ports.hpp` | 所有对外接口 + `StubPorts`/`DebugPorts`（无硬件跑通） |
| `include/sentry_decide/core.hpp` + `src/core.cpp` | 纯逻辑：几何、路由、观测组装、掩码、保底、Guard、仲裁 |
| `include/sentry_decide/bt_nodes.hpp` + `src/bt_nodes.cpp` | 行为树节点 + `Context` |
| `src/config_loader.cpp` | yaml → Config，含几何/一致性校验 |
| `src/ports_adapter.cpp` | ROS 实现（话题名见文件头） |
| `src/main.cpp` | 节点、参数、观测/掩码/决策收发、DebugPorts 演示配置 |
| `trees/main.xml` | 行为树结构 |
| `tools/align_map.py` | 建图系 → 场地系的对齐（用**洞中心**解 SE(2)） |
| `docs/field/gen_high_ground.py` / `render_candidates.py` | 从 STL 生成高地多边形 / 重画候选点图 |

---

## 2. 坐标系与场地

- 场地 **28 m × 15 m**；`x` 向右、`y` 向上，右手系。
- STL（`RMUC2027_V1.0.0.STL`）包围盒是 **28.000 m × 16.003 m**，但 y 方向上下各约 0.5 m 是
  **场外边界/围栏边距**（实测：`STL y 0–500` 与 `15500–16000` 两带三角面面积仅 23 m² / 21 m²，
  最高 z 只有 1.20 m；真正实体全在 `STL y 500–15500`）。所以可通行场地 y ∈ [0, 15]，
  换算关系 **`STL y = 场地 y + 0.5`，`场地 y = STL y − 0.5`** 只在场地内成立。
  独立佐证：官方规则手册图 4-5 / `config/rules.json` 均为 `28000 × 15000`。
- **我方在 x 大的一侧**；**敌方 = 绕场心 (14, 7.5) 旋转 180°：`(28−x, 15−y)`**（STL 逐结构验证，误差 < 4 cm）。
- 决策层内部一律用**场地系**；`field_to_map`（`dx/dy/dyaw_deg`）一次性把 points/tunnels/keepouts/
  high_ground/outposts 全部搬到导航地图系。
- 关键点：基地 `(25.59, 7.50)`、前哨 `(17.02, 11.40)`、补给/家 `(25.39, 13.48)`、堡垒 `(21.43, 7.50)`、
  制高点 `(26.70, 2.90)`、中央高地中心 `(14.00, 7.50)`、**对方前哨 `(10.98, 3.60)`**。

### 2.1 区域（5 个，只看"要不要过洞"，不是多边形）

`own_low(0) / own_high(1) / mid(2) / enemy_low(3) / enemy_high(4)`

**没有任何 free 边**：所有跨区域移动都必须过洞。
`route_tunnels()` 在"区域图"上做 BFS，边的来源只有隧道两端的 `align_region`。

连通性（当前 `decision.yaml`）。**同一对区域常常有多条等价路径**，`route_tunnels()` 取"洞数最少"，
洞数相同则取**入口对正点离车最近**的那条：

| 从 → 到 | 洞数 | 可选路径 |
|---|---|---|
| own_low ↔ mid | 1 | `own_road_tunnel` **或** `own_near_tunnel` |
| mid ↔ own_high | 1 | `own_far_tunnel` |
| mid ↔ enemy_low | 1 | `enemy_near_tunnel` **或** `enemy_road_tunnel` |
| mid ↔ enemy_high | 1 | `enemy_far_tunnel` |
| own_low → own_high | 2 | (`own_road` \| `own_near`) + `own_far` |
| own_low → enemy_low | 2 | (`own_road` \| `own_near`) + (`enemy_near` \| `enemy_road`) |
| own_low → enemy_high | 2 | (`own_road` \| `own_near`) + `enemy_far` |
| own_high → enemy_high | 2 | `own_far` + `enemy_far` |
| enemy_low → enemy_high | 2 | (`enemy_near` \| `enemy_road`) + `enemy_far` |

**选路规则（`route_tunnels(cfg, from, to, &pos, true)`）**：

1. **洞数最少**优先（每多一个洞 = 1000 的固定代价）；
2. 洞数相同 → 整条路上**对正点距离之和最短**；
3. 每一段的入口点必须是**绑定到"当前所在区域"的那个对正点**（`align_region[k] == 当前区域`），
   不能用两端里近的那个瞎选——否则会从错误的一侧进洞。

实测（同样的目的地，车位置不同 → 两条腿都跟着变）：

```
车在 (20, 12.8) 靠 own_road
  own_low→own_high    : own_road + own_far
  own_low→enemy_low   : own_road + enemy_near
车在 (15, 1.5)  靠 own_near
  own_low→own_high    : own_near + own_far
  own_low→enemy_low   : own_near + enemy_road   ← 第二段也跟着换了
```

### 2.2 隧道（6 条）

| 隧道 | 折叠区 | 洞中心 | 两端区域 |
|---|---|---|---|
| `own_road_tunnel` | x 18.18–19.18, y 11.50–14.00 | (18.68, 12.85) | own_low / mid |
| `enemy_near_tunnel` | x 11.50–15.50, y 13.08–13.84 | (12.63, 13.46) | mid / enemy_low |
| `enemy_far_tunnel` | x 12.50–15.50, y 13.94–14.94 | (13.98, 14.44) | mid / enemy_high |
| `enemy_road_tunnel` | x 8.82–9.82, y 1.00–3.50 | (9.32, 2.15) | enemy_low / mid |
| `own_near_tunnel` | x 12.50–16.50, y 1.16–1.92 | (15.37, 1.54) | mid / own_low |
| `own_far_tunnel` | x 12.50–15.50, y 0.06–1.06 | (14.02, 0.56) | mid / own_high |

- 命名 = 服务对象：`own_*` 通我方区域，`enemy_*` 通对方区域。
- `align_region` 绑在 `decision.yaml` 的 `tunnels[].align[i].region`（也支持 `align + connects` 简写）。
- `docs/field/tunnels.yaml`、`align_points.csv` 由 `decision.yaml` **镜像生成**，不是第二真源。

### 2.3 高地（几何判定，点表不参与）

`in_high_ground(cfg, p)` = ① 在 `high_ground` 多边形内 **或** ② 离"高地侧对正点"与"任一前哨"都 < `high_ground_near_m(3.0)`。

- **多边形口径（用户指定）**：**横轴 x ∈ [10, 18] m 全部算高地**，矩形 `[[10,0],[18,0],[18,15],[10,15]]`。
  之前用 STL 0.50–0.60 m 等高线生成的 12 顶点形状**已废弃**（太碎）。
- `Observation::on_high`：按上面的判据算自己的。
- `enemy_on_high`（"入侵高地"）：**敌人的位置由雷达直接给世界系坐标**（`enemy_rel_frame: 1`），
  决策层只做"点是否落在矩形里"的比较——**不用自己从车体位姿反推**。
  中央高地的位置也在我们这边（`high_ground` 矩形），雷达只负责给机器人坐标。
- ✅ **雷达坐标系与决策层一致**，雷达给的机器人 id 可以**直接当 `target_id` 用**（不需要 id 映射表）。
- ⚠️ `Observation::enemies[]` 目前**没有任何 port 在填**，所以 `enemy_on_high` 实际恒 false。

---

## 3. 阶段（Phase）与侧别（Side）

### 3.1 阶段：**状态驱动，不看时间**

| 阶段 | 值 | 进入条件 | 阶段内可选**任务**（task） |
|---|---|---|---|
| `kPhaseOutpost` | 1 | 对方前哨未被确认摧毁（或状态未知） | ① `retake`（我方前哨丢了 → 夺回）② `defend`（敌人入侵高地 → 回防）③ `outpost`（L 侧主任务）④ `hole`（R 侧主任务） |
| `kPhasePost` | 2 | 按当前裁判快照动态进入：己方前哨无需防守且对侧前哨不再是“存活且本队未控制”；不使用 `PlanState::outpost_down` 单次击毁锁存 | `hole` → `harass` → `defend` → `patrol` |
| `kPhaseLate` | 3 | ❌ 当前不进入（原 `t>380 s` 已废，等"实际情况"判据） | 终局 |
| ~~`kPhasePre`~~ | 0 | 已删除（原"开局 0–3 s 凝固期"取消） | — |

> **`retake` 不是阶段，是任务（zone）**。它挂在 `outpost` 阶段里，触发条件是
> `our_outpost_lost(obs)`：`outposts[0]` 已知且（`alive==false` 或 `owner==2`）。
> 触发后优先级高于"打前哨/压狗洞"——因为前哨丢了等于我方基地失去 100% 防御增益。

位序保持 `1/2/3`（bit0 空着），`0xF` 仍表示"全部阶段"。

### 3.2 侧别：开局一次定死

- `side_choice: 0`（默认，走左/近侧）｜`1`（走右/远侧）。
  ⚠️ **现在是固定值，不是随机**：早前那版"开局随机选边"在改为"开局走左"时被删掉了。
  需要随机的话把 `side_choice` 扩成 `-1 = 随机`（改动很小）。
- `PlanState::side`：`-1` 未选 / `0` L / `1` R，由 `SelectSide` 节点在第一个 tick 写入。
- **L/R 是并列的两条任务线，不互为兜底**：`L → outpost`（打前哨），`R → hole`（压狗洞）。
- "要不要先去和步兵集合"是按场面决定的可选项，**保底不强制**。

---

## 4. 行为树结构（当前）

```xml
<ReactiveFallback>
  <ReactiveSequence>
    <IsMatchRunning/>          <!-- game_progress == 4 门控 -->
    <BuildObservation/>        <!-- 组 Observation + 发 /sentry/rl/observation -->
    <BuildMask/>               <!-- 算 Mask + 发 /sentry/rl/mask -->
    <SelectPhase/>             <!-- 状态驱动的阶段 -->
    <SelectSide/>              <!-- 开局选边 -->
    <PrepareDecision/>         <!-- 初始化 Decision（含 alive 检查） -->
    <PickSupply/>              <!-- 保底第一段：回血/补弹/脱战 -->
    <PickTaskPoint/>           <!-- 保底第二段：任务选点（含隧道） -->
    <PickAim/>                 <!-- 保底第三段：打谁 -->
    <ChooseDecision/>          <!-- RL 新鲜就用 RL，否则保底；按 profile 仲裁 -->
    <GuardDecision/>           <!-- 安全过滤 -->
    <ReactiveFallback>
      <TunnelAction/>          <!-- 有 tunnel_id 时走过洞五段 -->
      <Parallel success_count="-1" failure_count="1">
        <NavAction/>           <!-- 导航到 target_point -->
        <AimAction/>           <!-- aim_set(打谁/能否开火) -->
        <BuySupply/>           <!-- 买弹/买血（3 s 冷却） -->
      </Parallel>
    </ReactiveFallback>
  </ReactiveSequence>
  <Standby/>                   <!-- 停火、停车 -->
</ReactiveFallback>
```

**节点状态全部放 `Context`，不放节点成员**——`ReactiveSequence` 每 tick 从头重跑，成员变量会被冲掉。

### 4.1 节点清单

| 节点 | 类型 | 输入 | 输出/副作用 | 失败 |
|---|---|---|---|---|
| `IsMatchRunning` | Condition | `referee().game_progress` | — | 非 4 → FAILURE（整棵 ReactiveSequence 不跑，落 Standby） |
| `BuildObservation` | Action | Ports | `ctx->obs` + 发布观测 | SUCCESS |
| `BuildMask` | Action | obs, cfg, plan | `ctx->mask` + 发布掩码 | SUCCESS |
| `SelectPhase` | Action | obs | `plan.phase`、`plan.phase_enter_s` | SUCCESS |
| `SelectSide` | Action | cfg | `plan.side` | SUCCESS |
| `PrepareDecision` | Action | obs, cfg | `ctx->fallback` 初始化（含 alive 检查） | SUCCESS |
| `PickSupply` | Action | obs, cfg, plan | 第一段：回血/补弹/脱战点 → `fallback.target_point` | 死亡时 FAILURE |
| `PickTaskPoint` | Action | obs, cfg, plan | 第二段：任务选点 + 隧道 → `fallback.target_point/tunnel_id` | 死亡时 FAILURE |
| `PickAim` | Action | obs, cfg, plan | 第三段：打谁 → `fallback.target_type/id/fire_allowed` | 死亡时 FAILURE |
| `ChooseDecision` | Action | `ctx->fallback` + RL 缓存 | `ctx->raw`、仲裁统计 | SUCCESS |
| `GuardDecision` | Action | raw, obs, cfg, plan | `ctx->safe`（+ RL 看门狗计数） | SUCCESS（除非无可执行 → FAILURE 落 Standby） |
| `TunnelAction` | Stateful Action | `ctx->raw.tunnel_id` | 调 nav/fold 五段流程 | RUNNING / SUCCESS / FAILURE |
| `NavAction` | Stateful Action | `target_point` | `nav_set_goal(x,y)` | RUNNING/SUCCESS/FAILURE |
| `AimAction` | Action | `target_type/id/fire_allowed` | `aim_set(...)` | SUCCESS |
| `BuySupply` | Stateful Action | `buy_ammo/buy_hp` | `buy_ammo(rounds)` / `buy_hp(amount)` | RUNNING→SUCCESS，带 3 s 冷却 |
| `Standby` | Action | — | 停火 + 停车 | SUCCESS |

### 4.2 决策链（什么决策接什么决策）

1. **阶段**（`SelectPhase`）→ 决定保底主任务类型（前哨 or 自由）。
2. **侧别**（`SelectSide`）→ 决定主任务的目标 zone（`L→outpost` / `R→hole`）。
3. **保底决策**（`PickSupply` → `PickTaskPoint` → `PickAim`，三者与 `planner_fallback` 共用同一组函数）产出完整 `Decision`：
   - 先判补给/回血/脱战 → 如果触发，`target_point` 就是家/脱战点，**不再走任务点**
   - 否则按"情况"选任务点：我方前哨丢 → `retake`；敌人入侵高地 → `defend`；否则走侧别任务
   - 再选打谁：锁定目标 → 贴脸敌人 → 自瞄目标 → 对方前哨(`target_type=2`)
   - 跨区域目标自动配 `tunnel_id = route_tunnels().front()`
4. **仲裁**（`ChooseDecision`）：RL 新鲜 → 用 RL；否则用保底；按 `profile`（0 影子/1 协助/2 安全）裁决
5. **Guard**：把不可执行的决策改写（回退驻留点/清隧道/清买卖/禁开火），并统计 RL 被改写次数
6. **执行**：`tunnel_id >= 0` → `TunnelAction` 五段；否则 `Parallel(Nav, Aim, Buy)`
7. **兜底**：`GuardDecision` 返回 FAILURE（无可执行）→ `Standby` 停车停火

✅ **已拆完**：补给/选点/瞄准三段都是独立节点（`PickSupply` / `PickTaskPoint` / `PickAim`），
它们与 `planner_fallback` **调用同一组函数**（`pick_supply_point` / `pick_task_point` / `pick_aim`），
所以"BT 走的路径"和单元测试走的路径完全一致，不会出现两套实现漂移。

---

## 5. Zone（点的语义分类，7 种）

| zone | 值 | 含义 | 参与的逻辑 |
|---|---|---|---|
| `home` | 0 | 家 = 补给区（同一处，管回血 + 领弹） | `dist_home` 观测、`pick_home()`、`stay_supply`、前哨锁白名单 |
| `patrol` | 1 | 巡逻点（中间区域待命、边走边打） | `post` 阶段最后一档兜底 |
| `outpost` | 2 | 前哨卡点（推/守前哨的站位） | 保底主任务（L 侧）；前哨锁强制只允许 outpost/home/defend/retake |
| `hole` | 3 | 洞口压制点 | 保底主任务（R 侧）；前哨锁在 R 侧也放行 |
| `defend` | 4 | 回防点（敌人压进我方半场时回的位置） | 入侵高地时优先；`post` 顺序第三 |
| `harass` | 5 | 骚扰位（穿洞后到对方半场的落点） | `post` 顺序第二 |
| `retake` | 6 | 夺回点（我方前哨被推掉/占领后去夺回） | 触发条件：`our_outpost_lost()` |

**没有 `high`**（制高点，哨兵上不去，写进去报错）；**没有 `supply`**（合并进 `home`，写进去也报错）。

### 5.1 保底选点顺序（`planner_fallback`）

```
1) 血 < hp_home_ratio(0.30)
     → 家近(≤ hp_home_max_dist_m 8 m) 或没钱 → home
     → 交火中 + 家远 + 有钱 → 先选"脱战点"（同区域、离敌人远、跑 ≤ 6 m）
2) 弹 < ammo_supply_min(100) 且 supply_ready → home（领免费弹）
   人已经在补给点上且剩余等待 ≤ supply_wait_max_s(30) → 原地等
3) 弹 ≤ ammo_buy_min_shots(50) 且 币 ≥ ammo_buy_min_coins(200) 且脱战 → 远程买 100 发
4) 想买但还在交火 → 先去脱战点
5) 阶段任务：
   outpost 阶段：our_outpost_lost → retake ｜ 敌人 invasion → defend ｜ 侧别 L→outpost / R→hole
   post 阶段  ：hole → harass → defend → patrol
6) 都没有 → patrol（末位兜底）
7) **野位置恢复**（RL 被弃用 / 刚出洞 / 站在点位之间）：驻留点可用就沿用它；
   否则取**同区域**最近的可达点（不需要过洞）；再没有就发 `-1` 停车（由 Guard 保持驻留）——
   **绝不随便发一个跨区域的点**（那会绕过隧道、直着开过去）
8) 回家/补给是**锁存**的：低于 `hp_home_ratio(0.30)` 或弹 < `ammo_supply_min(100)` 触发，
   必须回到 `hp_resume_ratio(0.60)` 且弹 ≥ `ammo_resume_min(200)` 才解除
```

⚠️ 第 5 步是**并列**的：某侧没有可用点的话不会自动换到另一侧。

---

## 6. 过洞（`TunnelAction`，五段）

导航自己识别洞口并完成对正，决策层**只发位置**：

```
① nav_set_goal(对正点一)      ← 只有 (x,y)，没有朝向参数
② fold_set(true)  → 等 FOLDED
③ nav_set_goal(对正点二)
④ fold_set(false) → 等 UNFOLDED
⑤ current_region = 出口点 region，清 tunnel_id → 返回 FAILURE（交回 Nav/Aim 去最终目标）
```

- 入口选择：`current_region == align_region[i]` → 用 `align[i]`，另一端是出口。
- 已在折叠区内且未折叠 → 停车不动；已折叠 → 只许往前开到出口点，不许倒车。
- 超时：单段导航 25 s、折叠/展开 3 s；失败后同一隧道 5 s 冷却。
- 拒绝过洞：区域对不上任一端 → 不发导航、零速、清 `tunnel_id`、5 s 冷却。

---

## 7. 补给与买弹买血（规则已核对）

### 7.1 规则数字（2027 规则手册，详见 `rules_verified.md`）

| 项 | 规则 |
|---|---|
| 金币 | 初始 **800**，05:59–01:59 每分钟 +100，00:59 +300；全场 1600 |
| 弹丸免费补给 | **哨兵每分钟可在己方补给区增益点领 100 发，可累积**（剩 30 s 首领即 +600） |
| 弹丸购买 | 远程 150 币/100 发；补给区非远程 10 币/10 发；兑换上限 1000 发/队 |
| 血量 | 补给区增益点 **10%/s**（开赛 4 min 后且脱战 25%/s）；远程兑换 `50+ROUNDUP((420−t)/60×20)` 币/次，6 s 到账，必须脱战 |
| 复活 | 读条（满进度只回 10% 血）或金币立即复活（**100% 血** + 3 s 无敌/虚弱），`ROUNDUP((420−t)/60)×80 + 等级×20` |
| 伤害 | 17mm 20 / 42mm 200 每发；机器人装甲模块 200、前哨中部装甲 200、前哨站总血 1000 |

### 7.2 决策规则

- 弹：**免费额度优先**（`supply_ready` 由"弹数跳增 ≥ 80"估计，最后 15 s 置 1），走不开且弹见底才买。
- 血：**回家优先**（10%/s，10 s 回满且免费）；家远 + 交火 → 先脱战再远程买血。
- 买弹/买血必须脱战：`since_hp_drop_s ≥ buy_need_peace_s(1.5)` 且 `dist_nearest_enemy ≥ combat_enemy_m(5)`（或无敌人）。
- **脱战不是干等**：交火中要买东西/弹见底 → 主动导航到脱战点（同区域、离敌 ≥ 6 m、跑 ≤ 6 m）。

---

## 8. Guard（安全过滤，硬约束）

`apply_guard()` 顺序执行：

| # | 规则 | 动作 |
|---|---|---|
| G0 | 死亡 | 清空 point/tunnel/target/fire/buy |
| G0b | **裁判数据过期**（`ref_age_ms > ref_stale_ms 2 s`） | 保持驻留点、不过洞、停火、停买 |
| G1 | 目标点不可用（`point_usable`） | 退回 `plan.last_point` |
| G2 | **前哨锁**：对方前哨未被确认摧毁 | 目标点必须属于 `outpost / home / defend / retake`（R 侧另加 `hole`）；强制改用最近的 outpost 点；没有则保持驻留点，再没有就 `-1`（停车） |
| G3 | 隧道非法 | 没折叠能力 / `strategy=0` / 下标越界 → 清 `tunnel_id` |
| G4 | 买弹买血 | 不满足脱战/金额条件 → 清标志 |
| G5 | 开火 | 折叠中 → 禁；`free_fire` 且雷达正常 → 降级为指定目标；`target_type=0` → 禁 |
| G6 | 换点抑制 | 需连续 `switch_confirm_frames(3)` 帧一致且驻留 `switch_dwell_s(2 s)`，否则退回 `last_point` |

`point_usable()` 的过滤条件（**深度已取消**）：

```
region >= 0（区域已填）
phases 含当前 phase
不在禁区（keepout 半径 1 m）
不贴闸线（gate_clear_m 0.5 m）
区域可达（regions_reachable）
需过洞时：strategy != 0 且 caps.has_fold
对方半场且 strategy == 0 → 不可用
```

---

### 8.5 断开/降级时会发生什么（雷达、RL、裁判）

| 故障 | 判据 | 行为 |
|---|---|---|
| **RL 断** | 距上次 `/sentry/rl/decision` > `rl_timeout_ms(500 ms)`，或 `obs_seq` 落后 > 2 帧 | `ChooseDecision` 直接用保底；`source = kSrcFallback`（观测里不体现） |
| **RL 被看门狗禁用** | 连续被 Guard 改写 ≥ `rl_reject_limit(25)` 帧 | 弃用 `rl_cooldown_s(10 s)`，期间一律保底 |
| **雷达 STALE** | 300 ms 没更新 | 掩码照常（敌人列表可能空）；`allow_free_fire` 仍为 0；打人靠自瞄 |
| **雷达 LOST** | 1000 ms 没更新 | ① 掩码：`allow_free_fire = (allowed_targets 为空)` ② `pick_aim`：`free_fire = true`（自瞄自选）③ 若此时 RL 仍给决策 → `source = kSrcRlDegraded`，`profile=2` 时与保底分歧就听保底 |
| **裁判数据过期** | `ref_age_ms > ref_stale_ms(2000)` | 保持驻留点、不过洞、停火、停买卖（最保守） |
| **电量危险** | `battery_ratio < 0.10` / `< 0.20` | 停车停火 / 强制回家 |

**雷达断时仍然可用的信息**（关键，别以为瞎了）：

- `dist_nearest_enemy` / `in_combat` 仍由**自瞄跟踪**提供（`build_observation` 里取雷达敌人与自瞄目标的最小值）；
- `since_hp_drop_s` 由血量变化推算，**不依赖雷达**；
- 所以"打谁/能不能开火"仍有依据，只是**看不到视野外的敌人**。

⚠️ **已知缺口（雷达断时会退化，尚未处理）**：

1. `any_enemy_on_high()`（入侵高地判据）依赖 `enemies[]`，雷达断 → 恒 false → **防守触发失效**；
   建议补一条：我方前哨血量在 5 s 内下降，或自瞄目标的方位指向我方半场 → 也判"被入侵"。
2. 雷达断时没有任何"退回守家/守洞口"的专门规则，完全靠阶段任务；建议加一档
   "雷达丢失 > 5 s 且无自瞄目标 → 回 `defend` 点驻留"。
3. `Observation` 里没有 `source`（当前是 RL 还是保底）这一维，训练侧看不到降级状态。

## 9. RL 接口

### 9.1 观测：**118 维**，`schema_hash = sentry-obs-v4-118`

| 区间 | 维数 | 内容 |
|---|---|---|
| 0–29 | 30 | 元信息 + 自身 + 补给 + 交战：`seq, stamp_ms, hp, hp_max, shots, alive, pos.x, pos.y, chassis_yaw, gimbal_relative, folded, region, phase, nav_running, t_match_s, phase_remain_s, radar_state, radar_age_ms, action_age_s, switch_count_5s, base_hp, control_deg, coins, since_supply_s, supply_ready, dist_home, dist_supply, since_hp_drop_s, dist_nearest_enemy, in_combat` |
| 30–39 | 10 | 前哨 ×2：owner / hp / control / alive / known |
| 40–64 | 25 | 队友 ×5：alive / known / rel.x / rel.y / lane → ⚠️ 未接数据源 |
| 65–94 | 30 | 敌人 ×5：visible / known / type / id / rel.x / rel.y → ⚠️ 未接数据源 |
| 95–115 | 21 | 自瞄：`aim_count` + 5×(tracking / id / distance_m / bearing_body) |
| **116–117** | 2 | **`kill_count`、`since_kill_s`（雷达灯条判死；未接时恒 −1）** |
| 合计 | **118** | |

> 逐位表见 `docs/rl_integration.md` §2（与本表一致）。

### 9.2 掩码

```
[0] allow_free_fire   [1] allow_fire
[2] allow_buy_ammo    [3] allow_buy_hp          ← 4 个标志位
[4] n_points     + 点 id 列表
[.] n_targets    + 目标 id 列表
[.] n_tunnels    + 隧道下标列表                  ← 3 个计数位 + 3 个列表
```

长度 = `7 + |points| + |targets| + |tunnels|`。**实测**（39 点已导入、own_low 开局、前哨阶段）：
`7 + 26 + 0 + 6 = 39`；上限（39 点全可用 + 5 目标 + 6 隧道）= **57**。

### 9.3 决策：13 个整数

`[0] point_id / -1`、`[1] tunnel_id / -1`、`[2] target_type`、`[3] target_id`、
`[4] fire_allowed`、`[5] free_fire`、`[6..9] op.*`、`[10] obs_seq`（必须回填）、
`[11] buy_ammo`、`[12] buy_hp`

- `target_id` 直接用雷达给的机器人 id（雷达与决策层同坐标系，无需映射）。
- `obs_seq` 落后当前 > 2 帧的决策会被丢弃（防用旧观测的动作）。
- 动作里用的是**掩码列表的下标**，不是原始 id。

**目标编码（唯一标准）**：

| 想打的东西 | `target_type` | `target_id` |
|---|---|---|
| 不打 | 0 | 0 |
| 机器人 | 1 | 雷达 id（直接可用，无偏移） |
| 己方前哨 | 2 | 0 |
| 对方前哨 | 2 | 1 |
| 基地 | 3 | 0/1（保留） |
| 自瞄自选 | 任意 | 任意（仅 `free_fire=1` 时生效） |

⚠️ **前哨不进 `allowed_targets`**：掩码列表只装机器人 id。
曾有一版 `typed-targets-v1`（用 `65536/65537` token 表示前哨、模型包带 `mask_schema`）已废弃——
`target_id` 是 `uint16`，token 漏解码会被截断成 0，直接打错目标。

---

## 10. RL 架构

### 10.1 两层动作分解（设计意图）

```
                ┌─────────────── 共享编码器（MLP/CNN+MLP）───────────────┐
Observation ───►│                                                        │
Mask        ───►│                                                        │
                └───────┬───────────────────────────────┬────────────────┘
                        ▼                               ▼
                 Critic: V(s)                     Actor: π(a|s)
                 评估"这个 zone 值多少"            选具体点 / 打谁 / 开火 / 买卖
                        │                               │
                        └────► zone（语义任务）◄────────┘
                                    │
                                    ▼
                        具体点 id（从掩码点表里选）+ 目标 id + 开火时机
```

- **Critic**：状态价值 + 各 zone 的期望回报（用来挑"这波该打前哨还是压洞口/回防/夺回"）。
- **Actor**：在选定的 zone 内挑**具体点 id**、挑**打击目标**、决定**开火时机**、决定**买弹/买血**。
- ⚠️ **当前接口是扁平的 13 个整数 + 点 id 列表，没有显式的"zone 输出位"**；
  critic 选 zone 这一层还没落到接口上（TO_FILL：要加 `zone_id` 或让点位按 zone 分组编码）。

### 10.2 决策源与降级链

| 源 | 输入 | 何时用 |
|---|---|---|
| RL | 雷达 + 裁判 + 本机 | 正常 |
| RL（退化） | 裁判 + 本机（雷达字段 mask 掉） | 雷达断 |
| 保底 | 裁判 + 本机 | RL 不可用 / 被仲裁否决 |

`RL → RL 退化 → 保底`，每层输入是上一层子集。

### 10.3 仲裁（`profile`）

| profile | 行为 |
|---|---|
| 0 `shadow` | 只听保底，RL 结果只记录（影子模式，新模型先这么跑） |
| 1 `assist` | 听 RL，分歧只记录 |
| 2 `safe`（比赛默认） | RL 退化且与保底分歧 → 听保底 |

RL 看门狗：连续被 Guard 改写 `rl_reject_limit(25)` 帧 → 弃用 `rl_cooldown_s(10 s)`。
仲裁与分歧统计通过 `arbitration_hook` 上报（赛后算采纳率/否决率）。

---

## 11. 奖励（训练侧）

### 11.1 阶段定义（按状态，不按时间）

```
P0 打前哨：对方前哨"已知存活"或"状态未知"
P1 自由  ：对方前哨已被确认摧毁（对手重建 500 血后回到 P0）
D  防守  ：有敌人进入我方半场，可与 P0/P1 并存
```

### 11.1.5 终局项（权重必须最大）

| 事件 | 分数 |
|---|---|
| 本局获胜 | **+20** |
| 本局失败 | **−20** |
| 终局基地血量差（归一化 [−1,1]） | +5 × 差值 |

- 胜负按规则判：基地被击毁 → 剩余血量；时间耗尽 → **累计控制度**；再相同 → 总伤害 → 总剩余血量。
- **必须大于任何单项**（当前最大是摧毁前哨 +8），否则"刷中间分但输比赛"仍是最优策略。
- 方差偏高，配合回报缩放 `/20` 使用，并用"控制度差"稠密项降压，而不是调小 R0。

另外每轮调参后跑一次**奖励权重回归审计**（`tools/reward_audit.py`，见训练文档 §5.7.5），
检查是否有项与胜负**负相关**（重点看"卡位"和"存活"这两项）。

### 11.2 主奖励

| 事件 | 分数 | 说明 |
|---|---|---|
| Δ前哨伤害 / 1000 | **+0.30** | 稠密，长期信号主要来源 |
| 首次摧毁对方前哨 | **+8.00** | 一次性 |
| 摧毁"重建后的前哨" | **+4.00** / 次，合计上限 +12 | 防反复刷重建 |
| 击杀步兵（P0 内） | `3.0 × 0.8^(n−1) × 0.5^(m−1)`，下限 1.0，P0 合计上限 6.0 | n = P0 内第 n 杀；m = 同一 id 第 m 次被我们打死 |
| 击杀步兵（P1 内） | **+3.00** | 固定 |
| 击杀对方哨兵 | **+1.00** | 任何阶段，固定，不递减 |
| 我方阵亡 | **−3.00** | 每次 |

### 11.3 我方前哨的丢失与夺回（`retake`）

单列这一组，是为了**防止"故意放掉前哨再抢回来"刷分**：

**关键：丢的惩罚必须大于夺回的奖励**，否则"故意放掉再抢回"就是正收益（早期版本 −4/+6 就有这个漏洞）。

| 事件 | 分数 | 反刷设计 |
|---|---|---|
| 我方前哨被摧毁 / 被对方完全控制 | **−8.00** | 丢的瞬间扣，无法通过后续夺回抹平 |
| 夺回我方前哨（重新完全控制） | **+6.00** | 必须**保持 20 s 未被再次摧毁**才结算 |
| 同一局第 2 次夺回 | +3.00 | 递减 |
| 同一局第 3 次及以后 | **0（不再结算）** | 每局最多结算 2 次夺回 |
| 夺回后 20 s 内又被摧毁 | −6.00 | 叠加惩罚 |
| 我方前哨存活 | **+0.01 / s**（约 +0.6/min） | 稠密；前哨没了就停，丢得越久亏得越多 |

净账：

```
从不丢失           : 0 + 存活 ≈ +1.6/2min
丢一次再夺回       : −8 + 6 − 丢失期间的存活分 ≈ −2.2   ← 明确劣于不丢
丢 + 立刻夺回 + 再丢: −8 + 6 − 6 = −8                  ← 刷分期望严重为负
```

**结论：夺回奖励可以"不随时间递减"，但必须有三个护栏**——① 丢 > 夺（符号正确）；② 每次"丢失事件"只结算一次夺回；③ 每局夺回结算次数有上限。

### 11.4 防守（D）

| 事件 | 分数 |
|---|---|
| 敌人在我方半场时被我方击杀 | **+2.00**（叠加在击杀分之上） |
| 卡位：敌已进我方半场且我方在敌与家之间 | **+0.20 / s**（稠密） |
| 敌人推到距家 < 8 m | **−2.00**（一次性，20 s 冷却） |

### 11.5 其它小奖励 / 惩罚（完整）

| 事件 | 分数 |
|---|---|
| 领到弹（一次性跳增 ≥ 80） | +1.00；若在 `supply_ready` 窗口内到达再 +0.20；提前空等 −0.05 |
| 在补给区空等 | −0.02 / s |
| 合理买弹 / 买血 | +1.50（买弹按弹量加权） |
| 合理回血（<30% 且脱战后回家回满） | +1.00 |
| 脱战成功 | +2.00；同区域脱战再 +2.00；脱战失败 −3.00 |
| 违规（越界/未折叠过洞/非法点/mask=0 时买东西） | −5.00 |
| 抖动（30 s 内换点 > 2 次） | −0.20 |
| 空转（有弹、在点位、无敌可打 > 10 s） | −0.10 |
| 敌人在我方半场时被我方击杀（防守击杀） | +2.00（叠加在击杀分上） |
| 卡位：我方在敌与家之间 | +0.20 / s |
| 敌人推到距家 < 8 m | −2.00（一次性，20 s 冷却） |
| 我方阵亡 | −3.00 |
| 击杀对方哨兵 | +1.00 |
| 击杀步兵（P0 内） | 递减公式（见 11.2） |
| 击杀步兵（P1 内） | +3.00 |
| 摧毁前哨（首次 / 重建后） | +8.00 / +4.00（合计上限 +12） |
| 夺回我方前哨 | +6.00 / +3.00 / +1.00（递减，见 11.3） |
| 丢失我方前哨 | −4.00 |

**不设时间限制**：不惩罚"在某点待太久"，也不奖励"待够多久"；换点只由 Guard 的驻留帧抑制管（防抖），不进奖励。

### 11.6 奖励的规则依据（重要）

- 对方"满血复活"= 金币立即复活：`ROUNDUP((420−t)/60)×80 + 等级×20`，随时间**下降**：
  t=60 → 500–580 币，t=300 → 180–260，t=380 → 100–180。全场金币收入 1600，
  **开局两次击杀就能抽掉对面一大半经济** → 这是 P0 内递减 + 时间权重的依据。
- 弹药成本：打掉前哨 ≈ 333 发（1000 血 / 20 伤害 / 15% 命中），打掉一台步兵 ≈ 67 发。
  免费额度约 700 发/场，所以**差别在时间，不在金币**。

---

## 12. 参数表（`decision.yaml`）

### 12.1 顶层

| 参数 | 默认 | 含义 |
|---|---|---|
| `strategy` | 1 | 0 = S1（不过洞、永不进对方半场）；1 = S2（允许过洞） |
| `side_choice` | 0 | 0 = 开局走左（打前哨）；1 = 走右（压狗洞） |
| `start_region` | own_low | 开局区域（复活原地复活，不重设） |
| `profile` | 2 | 仲裁档位 0/1/2 |
| `outposts` | [[17.02,11.40],[10.98,3.60]] | [己方, 对方] 前哨坐标（对方 = 180° 旋转） |
| `enemy_rel_frame` | 1 | 敌人坐标的系：1 = 雷达直给世界系（当前），0 = 车体系（需自己旋转+平移） |
| `high_ground_near_m` | 3.0 | 高地的附加判据距离 |
| `high_ground` | 12 顶点 | 高地多边形（场地系） |
| `field_to_map` | disabled | 建图系换算（`tools/align_map.py` 算出来后写进来） |

### 12.2 `caps`

| 参数 | 值 | 含义 |
|---|---|---|
| `has_fold` | true（仿真）/ false（实车未上线必须 false） | 折叠能力；决定能否过洞 |
| `has_fixed_frame` | true | 导航是固定朝向 frame |
| `has_nav_enable` | false | 导航有 enable 开关 |
| `nav_idle_guard` / `nav_idle_s` | true / 0.5 | 导航空转检测 |
| `has_spin` | true | 支持小陀螺 |
| `yaw_from_gimbal_frame` / `velocity_frame` | true / 0 | 已废弃（导航自己处理） |

### 12.3 `safety`（主要项）

`hp_home_ratio 0.30`、`ammo_supply_min 100`、`ammo_buy_min_shots 50`、`ammo_buy_min_coins 200`、
`ammo_buy_rounds 100`、`supply_cooldown_s 60`、`supply_claim_delta 80`、`supply_lead_s 15`、
`supply_wait_max_s 30`、`hp_home_max_dist_m 8.0`、`hp_buy_ratio 0.50`、`hp_buy_min_coins 300`、
`hp_buy_amount 100`、`combat_hp_drop_s 3.0`、`combat_enemy_m 5.0`、`buy_need_peace_s 1.5`、
`disengage_min_enemy_m 6.0`、`disengage_max_travel_m 6.0`、`disengage_keep_region_m 0.8`、
`region_tag_radius_m 1.0`、`engage_dist_m 8.0`、`lock_hold_s 3.0`、`rl_timeout_ms 500`、
`radar_stale_ms 300`、`radar_lost_ms 1000`、`switch_dwell_s 2.0`、`switch_confirm_frames 3`、
`rl_reject_limit 25`、`rl_cooldown_s 10`、`vehicle_width_m 0.592`、`gate_clear_m 0.5`

**已废弃**：`depth_limit_m`（不再拦点）、`outpost_lock_s`（锁定改看状态）、`cross_speed_mps`、
`lateral_tol_m`、`yaw_tol_deg`、`has_goal_orientation`、`nav_idle_guard/nav_idle_s`（`pass_width_m` / `pass_offset_deg` 已连同代码一起删除）。

---

## 13. 测试与命令

```bash
cd /home/chengdong/27BT-UC
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sentry_decide --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select sentry_decide && colcon test-result --verbose

./build/sentry_decide/sentry_decide_tests          # 36 例：几何/路由/掩码/保底/Guard/瞄准/夺回
./build/sentry_decide/sentry_decide_config_tests   # 12 例：yaml 解析/校验/zone 非法
./build/sentry_decide/sentry_decide_tunnel_tests   # 11 例：过洞五段（离线）
```

仿真联调（**推荐**；数据全部经真实 ROS 话题，不是进程内注水）：

```bash
python3 tools/arena_ros_bridge.py --own-team blue --duration 420 --seed 1
ros2 run sentry_decide sentry_decide_node --ros-args \
  -p data_source:=sim \
  -p own_team:=red -p config_file:=$(ros2 pkg prefix sentry_decide)/share/sentry_decide/config/decision.yaml
python3 tools/iface_monitor.py
```

`data_source` 开关：`sim` = 接仿真/模拟数据，`real` = 接实车真实数据（默认）。
它**只选话题表**（`topics.sim` / `topics.real`），消息类型与数据通路完全一致。
`real` 模式下还启用仿真数据守卫：一旦有人声明 `"sim"`，立刻作废裁判快照让 Guard 停车。

场地工具：

```bash
python3 docs/field/gen_high_ground.py --stl ~/RMUC2027_V1.0.0.STL --band 0.50 0.60
python3 docs/field/render_candidates.py          # 重画候选点/对正点图
python3 tools/align_map.py pairs.csv --write     # 建图系 → 场地系（用洞中心）
```

---

## 14. 未完成 / TO_FILL 清单

| # | 项 | 阻塞点 |
|---|---|---|
| 1 | `Observation::enemies[]` 无数据源 | 雷达 topic/字段未定；现在敌人永远为空 |
| 2 | `kills()` / `kill_count` / `since_kill_s` | 雷达灯条判死接口未接（未接时恒 −1） |
| 3 | `mates[]` 无数据源 | 队友位置/分路来源未定 |
| ~~4~~ | ~~`enemy_rel_frame`~~ | ✅ 已确认：雷达与决策层同坐标系，id 直接用 |
| 5 | `outpost_control`（0x0101 R bits 28–29、B bits 30–31） | 编码已确认；适配层只接受 0/1/2，3 降为 unknown；策略不把它映射成实体 `owner` |
| 6 | 38 个候选点未导入 `decision.yaml` | 点表里目前只有家 1 个点 |
| 7 | 保底三段未拆成 BT 节点 | 选点/瞄准/补给仍在 `planner_fallback` |
| 8 | `late`（终局）判据 | 时间判据已废，等"实际情况"定义 |
| 9 | critic 选 zone 的接口 | 现在是扁平 13 整数，没有 zone 输出位 |
| 10 | 补给/买弹买血执行端 | 需接 `/sentry/buy_ammo`、`/sentry/buy_hp` |
| 11 | 禁区坐标（敌方基地/堡垒） | 来自已废弃 Arena，未用 STL 复核 |
| 12 | `field_to_map` | 等导航建图后给洞中心坐标 |

---

## 15. 文档地图

| 文档 | 内容 |
|---|---|
| `docs/design_full.md` | **本文**：全量功能、决策链、奖励、架构 |
| `docs/code_map.md` | **文件级索引**：每个文件写了什么、有什么用、和谁关联、改 X 该动哪里 |
| `docs/handover_for_ai.md` | 交接：硬约束、当前数据状态、待办 |
| `docs/sentry_bt_design_v1.md` | 原始设计：坐标系、数据源、区域、隧道、过洞、Guard、保底、RL 接口 |
| `docs/rl_integration.md` | 接口细节：观测 118 维逐位表、掩码顺序、决策 13 位、自检清单 |
| `docs/rl_training_doc.md` | **给训练方的自包含文档**（环境/接口/架构/全部奖励/课程/验收） |
| `docs/rl_training_handover.md` | 早期训练交接（部分内容已被上表取代） |
| `docs/rules_verified.md` | 2027 规则手册核对结果（金币/兑换/回血/前哨/哨兵/胜负） |
| `docs/field/README.md` | 场地资料：坐标系、关键点、隧道表、文件说明 |
| `docs/field/candidates.png` | 候选点 + zone + 对正点 + 隧道 + 高地多边形总览 |
| `docs/task_list.md` | 各方任务清单（自瞄/电控/导航/雷达/裁判/训练） |
