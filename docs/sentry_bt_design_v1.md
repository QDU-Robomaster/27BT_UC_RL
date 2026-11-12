> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 哨兵决策层设计 v1（冻结候选）

> 状态：设计文档，对应实现为 `src/sentry_decide/`。
> 依据：2027 规则手册 V1.0.0、DOCTRINE V1，以及 2026-10 的讨论结论；
> `daohangxiaoche`（下位机）、`ros2_libxr`（桥）、`fake_vel_transform` 只作为**参考实现**，
> 具体话题/节点名一律不进正文，见附录 A。
> 冲突处理：**以最新规则手册为准**；接口不合适由电控侧改，决策层只负责发。

---

## 0. 一句话

决策层只输出「去哪个点、走哪条隧道、打谁、是否开火、做什么操作」；
BT 负责把它展开成「导航 → 对正 → 折叠 → 穿过 → 展开 → 导航」，
所有安全规则（前哨锁、闸线、禁区、折叠能力）在 Guard 里硬拦；
**深度（depth_limit）已取消**，不再拦点。

---

## 1. 坐标系、速度参考系与接口抽象

> 本节出现的具体名字（话题、节点、frame）都只是**参考实现的例子**。
> BT 只依赖 §1.5 的抽象接口；换队伍、换话题名、换导航实现时，只改附录 A 的映射表。

### 1.1 三个"朝向"（与实现无关）

| 说法 | 定义 |
|---|---|
| **车头朝向** | 底盘 +x 在世界系下的角度（车身几何正前方） |
| **云台朝向** | 云台在世界系下的角度 |
| **云台相对角** | 云台相对底盘的偏角 |

关系：`云台朝向 = 车头朝向 + 云台相对角`

> 过洞判的是**车头**（整车几何），不是云台朝向。
> 只把云台指向洞口没有意义（592 车 / 700 洞，过的是车身）。

### 1.2 速度指令的参考系（两种能力，BT 自适应）

| 模式 | 前提 | BT 怎么发 |
|---|---|---|
| **A. 世界系** | 栈内有"固定朝向 frame"（参考实现：`fake_vel_transform`） | 直接发世界系速度，栈内自动旋到车体系 |
| **B. 车体系** | 栈内没有固定朝向 frame | BT 用 `chassis_yaw` 自己旋转后再发 |

配置项 `velocity_frame ∈ {world, chassis}`。

两种模式下 BT 的**意图相同**：沿洞轴以 v 前进；差别只在最后一步谁做旋转。

能力开关（有才启用）：

| 能力 | 约束 |
|---|---|
| `has_nav_enable` | 过洞段保持"使能"，只取消 Goal（置 false 会把 BT 的速度一起清零） |
| `nav_idle_guard` | 栈在空闲后可能仍重发速度 → 取消 Goal 后等一个稳定期再发 BT 速度 |
| `has_spin` | 自旋叠加在 `w` 上 → 过洞段必须为 0 |

### 1.3 pose / yaw 的来源

BT 只要求 `BasePose { x, y, yaw, stamp }`，来源可以是：

1. TF `map → 底盘 frame` 的 yaw（最稳，优先）；
2. `odom_yaw − 云台相对角`（odom 报的是云台 frame 时）；
3. 裁判 `0x0203` 的 angle（1 Hz，只做校验）。

实现方在适配层选一个，BT 不关心。

### 1.4 对正的不变量：云台相对底盘 = 0

对正闭环要的是**车头朝向**。若 yaw 来源是 `odom_yaw − 云台相对角`，则相对角非 0 时需要相减；
若来源本身是底盘 frame 的 TF，则不需要这个不变量。

**只有"yaw 来源是云台 frame"时才要求**：对正/过洞期间保持云台相对底盘 = 0。

- 已经是 0 → 直接进对正；
- 不是 0 → 先把相对角拉到 0，再信任 yaw。

> 回正 ≠ 云台朝洞：回正只保证"云台正对车头"，朝洞靠转底盘。
> 过洞是整车通过（592 车 / 700 洞）。

### 1.5 抽象接口（BT 只依赖这些）

| Port | 操作 | 缺失时 |
|---|---|---|
| `NavPort` | `set_goal(x,y,orientation?)` / `cancel()` / `status()` | 必须 |
| `BasePort` | `set_velocity(vx,vy,w)` / `set_mode()` / `spin_override(w)` / `pose()` | 必须 |
| `GimbalPort` | `set_relative_yaw()` / `set_world_yaw()` / `center()` / `patrol(on)` / `read_relative()` | 必须 |
| `FoldPort` | `fold()` / `unfold()` / `state()` | 缺失 → `fold_available=false` |
| `RefereePort` | `snapshot()` | 必须 |
| `AimPort` | `visible_targets()` / `locked_target()` | 可空 |
| `ClockPort` | `now_monotonic()` | 必须 |

配置能力标志：`velocity_frame`、`has_fixed_frame`、`has_nav_enable`、`nav_idle_guard`、
`has_spin`、`has_fold`、`has_goal_orientation`、`has_world_yaw_gimbal`。

### 1.6 具体映射

**不在正文里写死**，统一放附录 A。BT 代码里不应出现任何具体话题名。

---

## 2. 数据源与可用性

### 2.1 真值表

> 帧号（`0x0001` 等）来自官方通信协议，跨队伍通用；
> **怎么送到 BT（串口 → 桥 → 话题名）由 `RefereePort` 适配层负责**。
> 表里出现的 `/our_outpost_hp` 之类只是参考实现的例子，不是契约。

| 量 | 来源 | 频率 | 可用性 | 备注 |
|---|---|---|---|---|
| 比赛阶段 `game_progress` | `0x0001` | 1 Hz | ✅ | 0 未开始 / 1 准备 / 2 自检 / 3 倒计时 / 4 进行 / 5 结束 |
| 阶段剩余时间 | `0x0001` | 1 Hz | ✅ | |
| 比赛结果 | `0x0002` | 结束触发 | ✅ | 结束确认 |
| 自身 HP / 上限 | `0x0003` | 3 Hz | ✅ | |
| **己方前哨 HP** | `0x0003` / `/our_outpost_hp` | 3 Hz | ✅ | 桥已发布 |
| **敌方前哨 HP** | — | — | ❌ | **只有雷达**，保底不可用 |
| 前哨阵地控制状态 | `0x0101` R bits 28–29 / B bits 30–31 | 1 Hz | ✅ | 0=本队完全、1=本队临时、2=本队未控制；3=保留/非法，适配层降为 unknown |
| 允许发弹量 | `0x0208` | 10 Hz | ✅ | |
| **金币** | `0x0208` `coin_remain` | 10 Hz | ✅ | |
| 本机位置 + 朝向 | `0x0203` | 1 Hz | ⚠️ | 太慢，只做校验 |
| 队友位置 | `0x020B` / `0x0305` | 1 / 5 Hz | ⚠️ | **雷达喂的**，雷达断则无 |
| 哨兵姿态 / 复活权限 | `0x020D` | 1 Hz | ✅ | |
| RFID 增益点（含 8 个隧道位） | `0x0209` | 3 Hz | ⚠️ | 桥的 `RfidStatus.msg` **缺隧道字段**，需补 |
| 敌方机器人位置/血量 | 雷达帧 `0x0A01/0x0A02` | — | ❌ | 需雷达能发，本项目大概拿不到 |

### 2.2 降级规则

**三来源分工**（雷达断了不是瞎了）：

| 来源 | 提供什么 | 雷达断后 |
|---|---|---|
| 雷达 | 敌方位置/身份、我方位、部分态势 | ❌ 失效 |
| 本机自瞄 | 当前可见目标 | ✅ 一直在 |
| 本机裁判 | 自身血量/弹量/金币/我方前哨/比赛阶段 | ✅ 一直在 |

**状态判据**

```
age = now - last_radar_rx
OK      age < 0.3s
STALE   0.3s ≤ age < 1.0s     → degraded = true，mask 立即收紧
LOST    age ≥ 1.0s            → 雷达字段全部无效
恢复    连续 3 帧有效且 age < 0.3s（滞回）
```

**Observation**：雷达字段带 `valid` 位；无效时 **mask 位置 0，禁止把它们置零当真实值**（否则网络会当成"敌人都在原点"）。

**Mask 变化**

| 能力 | 雷达 OK | 雷达 LOST |
|---|---|---|
| 打当前可见目标 | ✅ | ✅（自瞄） |
| 自由交火 `free_fire` | ✅ | ✅ 退化模式主用法 |
| 远距预判 / 绕后 / 追击 | ✅ | ❌ |
| `region=enemy_*` 骚扰点 | ✅（过 T1/T2） | ❌（只留白名单守洞口点） |
| 判断"对方是否进我方半场" | ✅ | ❌ → 回防改固定脚本 |
| T1/T2 触发 | ✅ | ❌ 自动禁用 |

**其它规则**

- `DecisionSource` 打标 `RL_DEGRADED`；分歧仲裁**一律听保底**；
- 换点 dwell 由 2 s 加长到 5 s；
- 比赛门控**完全不变**（只信本机裁判）；
- 保底**完全不变**（它本来不吃雷达）；
- 训练时对雷达字段做 30% dropout；门禁要求 degraded 得分 ≥ 全量的 70%；
- 若采用 `rl_subscribe` 模式，必须共享一个极小字段 `radar_health {state, age, seq}`，
  同时进 Observation 和 Guard。

**通用规则**

- 敌前哨状态缺失 → 一律按"敌方"处理，按固定顺序遍历；
- 队友位置缺失 → 用赛前配置的分路；3 s 超时仍无结论则默认一侧；
- 每字段带 `local_rx`（本机单调时间），跨源不比时间戳。

### 2.3 已知缺口（需他方补）

| 缺口 | 归属 |
|---|---|
| 折叠/展开指令 | **电控未实现** → `fold_available=false` |
| 买弹执行（裁判/客户端） | 决策层已发 `/sentry/buy_ammo`（发数），真正下单与到账确认仍缺 |
| `RfidStatus.msg` 隧道 8 位 | 桥补字段 |
| 姿态编码 1 移动 / 2 进攻 / 3 防御 | `SentryState.msg` 常量写反，按规则改 |
| `outpose_state` 2 bit 编码 | 协议侧确认 |
| `CMD_AUTO_CTRL` 默认开启 | `sentry.yaml` 默认改 `CMD_AUTO_CTRL` |

---

## 3. 区域模型与"要不要过洞"

### 3.1 五个区域

```
own_low   己方低地
own_high  己方高地
mid       中间高地
enemy_low 敌方低地
enemy_high 敌方高地
```

### 3.2 边（这张图决定一切）

| 边 | 类型 | 含义 |
|---|---|---|
| `own_low ↔ own_high` | **free** | 坡道，不过洞 |
| `enemy_low ↔ enemy_high` | **free** | 同上 |
| `own_low ↔ mid` | **tunnel** | 公路隧道 |
| `own_high ↔ mid` | **tunnel** | 近/远高地隧道 |
| `enemy_low ↔ mid` | **tunnel** | 公路隧道 |
| `enemy_high ↔ mid` | **tunnel** | 近/远高地隧道 |
| `own_* ↔ enemy_*` | **不存在** | 必须经 `mid` 中转 |

### 3.3 判定

```python
def need_tunnel(cur_region, target_region):
    if cur_region == target_region:
        return []                     # 同区域，直接导航
    legs = bfs(cur_region, target_region)   # 在 5 节点图上
    return [e for e in legs if e.type == "tunnel"]
```

- 一条 leg 可能有**多条候选隧道**（如 `own_high↔mid` 有 near/far 两条）；
  决策层可以指定 `tunnel_id`，不指定就用该 leg 的默认隧道。
- 跨半场（`own_* → enemy_*`）必然有 **2 条 tunnel leg**（经 `mid`），
  所以过洞流程要**按 leg 循环执行**，不是只跑一次。

---

### 3.5 高地判定（"上没上高地"）

**只用几何判，点表不参与**。区域是"点"的属性、不是多边形（交接文档 §2.4 硬约束），
所以**绝不能用 `region == own_high` 代替"在高地上"**——点表里标成 own_high 的点不代表高地轮廓，
实测就反证了这一点：用户标的三个 own_high 点 STL 顶面高度只有 0.35–0.40 m，不在 0.45 m 等高线内。

| 对象 | 判据 | 现状 |
|---|---|---|
| 我方 | `in_high_ground(cfg, obs.pos)` → `Observation::on_high`（`high_ground` 多边形，场地系） | 函数已实现；多边形**未填**（TO_FILL），此时恒 `false` |
| 敌方 | 世界坐标 → 同一多边形：`p_world = R(chassis_yaw)·rel + self_pos` | **已实现**（`enemy_world_pos()` / `any_enemy_on_high()`）；`rel` 坐标系由 `enemy_rel_frame` 指定（0 车体 / 1 世界，TO_FILL） |
| 入侵高地 | 任一已知存活敌人的世界坐标落在 `high_ground` 多边形内 → `Observation::enemy_on_high = true` | 已实现；前哨阶段据此先去 `defend` 点 |

> STL 实测（`docs/field/gen_high_ground.py`，0.45–0.65 m 带、0.1 m 栅格）：
> 主连通块 **81.9 m²**，范围 **x 9.1–18.8 / y 0.9–14.0**（场地系），与中央高地位置一致；
> 另有 4 块 1–2 m² 的小台（x 1.7–3.2 / 20.7–22.0 / 24.7–26.2 的 y≈7 一带等）。
> 图见 `docs/field/high_ground_check.png`、`docs/field/high_band_check.png`。

多边形的生成方式（三种，推荐 a）：

- **a. STL 高程图（推荐）**：把 `RMUC2027_V1.0.0.STL` 三角面在 0.1 m 网格上做投影，取 `h ≥ 0.45 m` 的连片区域，
  生成等高线多边形。准，能区分坡道/台阶；**离线一次，运行时 O(1)**。
- **b. 手画多边形**：直接在高程图上取点，写进 `high_ground`。简单可读，边界靠人工。
- **c. 只用区域标签**：即 `own_high`/`mid`。最省事，但点表的 region 是人工标的，台阶边界区分不出来。

> 高程阈值取 0.45 m 的理由：中央高地地形 0.5–0.6 m（见交接文档 §6 待办 3），取 0.45 留 5 cm 余量避开坡道。

---

## 4. 配置：点表与折叠区

### 4.1 点表 `points.yaml`

| 字段 | 含义 | 必填 |
|---|---|---|
| `id` | 点名/编号 | ✅ |
| `x, y` | 固定系坐标（m） | ✅ |

| `region` | 5 区之一 | ✅ |
| `zone` | 语义分类：`home / patrol / outpost / hole / defend / harass / retake`（**没有制高点**；**没有 supply**，补给区并入 `home`；`retake` = 夺回我方前哨） | ✅ |
| `phases` | 允许阶段 `[outpost, post, late]`（`pre` 已取消，写进去会被忽略） | ✅ |

> **没有 `yaw` 字段。** 在"固定朝向 frame"架构下，导航看到的车永远朝 +x，
> 它既看不见也控制不了底盘朝向，所以点表里存"车头朝向"没有意义。
> 需要底盘朝向的场合只有过洞对正，而那是由 `align_1→align_2` 现算 + BT 闭环，不进点表。
> BT 调 `NavPort::set_goal(x, y, orientation?)` 时的 orientation 一律填"当前点指向目标的方位角"，自动算。
> **这只是消息里的形式值，不保证到点朝向**：固定系架构下导航看不到真实车头，
> 也无法把车头转到该角。真正的朝向对齐由 §5 的 `ALIGN` 状态用 `w` 闭环完成。

示例：

```yaml
- { id: s2l_outpost,    x: 4.80, y: 12.30, region: enemy_high, zone: outpost, phases: [outpost] }
- { id: s2l_hole_guard, x: 6.20, y: 10.10, region: enemy_high, zone: hole,    phases: [post, late] }
- { id: own_home,       x: -1.00, y: 2.00, region: own_low,    zone: home,         phases: [outpost, post, late] }
```

> 点表里**没有**云台相关字段：瞄准、跟踪、扫描、开火时序全部归自瞄（见 §5、§6）。
> 底盘朝向也不在此表控制，过洞对正由导航完成。

### 4.2 折叠区（全场 6 条隧道：我方 3 + 敌方 3）

**坐标系约定**：我方在 x 大的一侧（基地 `25.59, 7.50`）；场地左右镜像后，敌方基地在 `2.41, 7.50`，敌方三条隧道 = 我方三条旋转 180°。

字段与代码 `TunnelDef` 一致（`src/sentry_decide/include/sentry_decide/types.hpp`）：

```yaml
tunnels:
  - name: own_road_tunnel          # 公路隧道，南北走向，在我方右手边
    corners: [[18.18, 11.50], [19.18, 11.50], [19.18, 14.00], [18.18, 14.00]]
    center:  [18.68, 12.85]        # 洞中心（参考，不要求在矩形正中）
    align:                          # 对正点 + 它服务的区域
      - {p: [18.68, 11.50], region: own_high}
      - {p: [18.68, 14.00], region: mid}
    pass_width_m: 0.80              # 洞净宽，仅用于加载期偏角校核
    pass_offset_deg: 0.0            # 过洞时车头相对洞轴的偏角

  - name: own_near_tunnel          # 近高地隧道，东西走向
    corners: [[11.50, 13.08], [15.50, 13.08], [15.50, 13.84], [11.50, 13.84]]
    center:  [12.63, 13.46]
    align:
      - {p: [15.50, 13.46], region: own_high}
      - {p: [11.50, 13.46], region: mid}
    pass_width_m: 0.80
    pass_offset_deg: 0.0

  - name: own_far_tunnel           # 远高地隧道，东西走向
    corners: [[12.50, 13.94], [15.50, 13.94], [15.50, 14.94], [12.50, 14.94]]
    center:  [13.98, 14.44]
    align:
      - {p: [15.50, 14.44], region: own_high}
      - {p: [12.50, 14.44], region: mid}
    pass_width_m: 0.80
    pass_offset_deg: 0.0
```

敌方三条 = 我方三条绕场心旋转 180°（`x→28−x`、`y→15−y`），已在配置里各列一条：

| 隧道 | 折叠区 | 洞中心 | `align[0]`（敌方自己那一侧） |
|---|---|---|---|
| `enemy_road_tunnel` | x 8.82–9.82，y 1.00–3.50 | (9.32, 2.15) | (9.32, 3.50) |
| `enemy_near_tunnel` | x 12.50–16.50，y 1.16–1.92 | (15.37, 1.54) | (12.50, 1.54) |
| `enemy_far_tunnel` | x 12.50–15.50，y 0.06–1.06 | (14.02, 0.56) | (12.50, 0.56) |

全场 6 条：我方 3 条在北侧（公路在我方右手边），敌方 3 条在南侧。

规则：

- 轴线 = `normalize(align[1] - align[0])`，**不额外配置**；
- 对正方向 = `atan2(align[1].y - align[0].y, align[1].x - align[0].x)`，**不手填、不存表**；
- 打人/驻留点距闸线（`align[0]—align[1]` 连线）**≥ 0.5 m**；
- **洞中心 ≠ 矩形中心**：折叠区两边可以不对称，`center` 只用于报点和判洞，不参与对正几何；
- 矩形远端要给车长留余量，保证到 `align_out` 时车尾已出洞；
- **偏角几何校验**（配置期报错，不等到场上）：

  ```
  占用宽度 = 592 × (|cos(offset)| + |sin(offset)|)   [mm]
  要求： 占用宽度 + 20mm ≤ pass_width_m × 1000
  ```

  592 方形车的临界值：700 洞 → **11.4°**；800 洞 → **18.5°**。
  实用上限取 8° / 16°（各留 20 mm 余量）。超出说明偏的不是整车，应改成云台相对角的偏移。

#### 几何不变量（`config_loader` 加载时校验，违反直接报错）

折叠区不是"以洞中心对称的矩形"，所以判据不能再用"离中心多远"来写。真正参与计算的只有
`align[0]`、`align[1]` 和 `corners`；`center` 只是**洞中心标量**（报点、给 RL 观测用），
不参与任何几何推导：

| 量 | 公式 | 用途 |
|---|---|---|
| 行进线方向 | `u = normalize(align[1] − align[0])` | 穿洞时车头朝向、`axis_yaw` |
| 行进线长度 | `len = |align[1] − align[0]|` | 判定"穿完" |
| 纵向进度 | `s = project_on(pos, align[0], align[1])` | `s ≥ len` → 已到出口 |
| 入/出口 | `s < len/2` → `align[0]` 为入口，否则 `align[1]` | 只依赖 `pos`，与洞中心无关 |
| 侧向偏差 | `lat = |cross(u, pos − align[0])|` | 超 `lateral_tol_m` 中止 |
| 折线判定 | 点是否在 `corners` 内 | 洞内打人位、折叠区语义 |

校验项：

1. `dist(center, 行进线) ≤ 0.10 m` —— 洞中心必须在车要走的那条线上，否则会撞洞壁；
2. `center`、`align[0]`、`align[1]` 都在 `corners` 内（压边算在内）；
3. 行进线与折叠区**长轴**夹角 ≤ 10° —— 防止车斜穿矩形；
4. `|align[1] − align[0]| ≥ 0.1 m`；
5. 洞中心**不要求**在折叠区中点，允许两边不对称（近高地隧道实况：洞中心 12.63，折叠区中点 13.50，偏 0.87 m）。

> 因此"洞中心变了"不需要改任何公式：公式里从没有出现过它。唯一要注意的是别再用
> `center` 去反推行进线方向或者矩形中垂线——那是旧的对称假设。

### 4.3 全局参数

| 参数 | 值 |
|---|---|
| `depth_limit` | **4.0 m** |
| 敌方基地禁区 | 圆心待填，r = **1.0 m**（按车中心算） |
| 基地前高台禁区（堡垒增益点平台） | 圆心待填，r = **1.0 m** |
| 对正容差 | 横向 < 30 mm，yaw < 2°，静止 200 ms |
| `pass_offset_deg` | 每条隧道单独，默认 **0**；上限 700 洞 ≤8°，800 洞 ≤16° |
| 过洞速度 | 慢爬（建议 0.2–0.3 m/s），**不追增益** |
| `fold_available` | 电控实现前 = `false` |

---

## 5. 过洞流程（导航负责对齐，决策层只管发点）

过洞不再由决策层手动闭环控速。**对齐、转向、走直线都交给导航**
（`fake_vel_transform` 让导航永远看到恒定朝向，`gimbal_link_fake` 的 yaw 恒为 0）。
决策层只做四件事：

```
① nav_goal(对正点一)           ← 只给位置，不给朝向
② fold_set(true)               ← 让电控折叠云台，等 FOLDED 确认
③ nav_goal(对正点二)           ← 只给位置，穿洞+对正都归导航
④ fold_set(false)              ← 出洞后展开，等 UNFOLDED 确认
   然后交回并行 Nav/Aim，去最终目标
```

**导航自己会识别洞口并完成对正**，所以决策层只发 `(x, y)`，不发朝向。
端口签名也砍掉了朝向参数：`nav_set_goal(x, y)`。`pass_offset_deg` 与
`caps.has_goal_orientation` 都不再使用，加载期也不再做"偏角占用宽度"的校验。

### 5.1 用到的量

| 量 | 定义 |
|---|---|
| 对正点 | 每端一个，各自绑定它服务的区域（`align_region`） |
| 洞轴 | `atan2(exit − entry)`，只用来给导航一个目标朝向 |
| 入口/出口 | 按 `current_region` 选（见 §6.5 区域记账） |

### 5.2 状态机

| # | 状态 | 动作 | 下一态 | 超时/失败 |
|---|---|---|---|---|
| 0 | `IDLE` | 校验 `tunnel_id` / `has_fold` / `strategy` / 冷却 / 区域匹配 | `NAV_ENTRY` | 任一项不满足 → 拒绝 |
| 1 | `NAV_ENTRY` | `nav_set_goal(入口, 洞轴朝向)` | `WAIT_ENTRY` | — |
| 2 | `WAIT_ENTRY` | 等导航 | 成功 → `FOLD` | 失败 或 **25 s** → 中止 |
| 3 | `FOLD` | `fold_set(true)` | `WAIT_FOLD` | — |
| 4 | `WAIT_FOLD` | 等 FOLDED | → `NAV_EXIT` | **3 s** → 中止 |
| 5 | `NAV_EXIT` | `nav_set_goal(出口, 洞轴朝向)` | `WAIT_EXIT` | — |
| 6 | `WAIT_EXIT` | 等导航 | 成功 → 零速 → `UNFOLD` | 失败 或 **25 s** → 中止 |
| 7 | `UNFOLD` | `fold_set(false)` | `WAIT_UNFOLD` | — |
| 8 | `WAIT_UNFOLD` | 等 UNFOLDED | 改 `current_region = 出口点区域`、清 `tunnel_id` → FAILURE（交回并行 Nav/Aim） | **3 s** → 中止 |
| 9 | `DONE` | — | — | — |

过洞成功返回 FAILURE 是刻意的：让外层 `ReactiveFallback` 落到 `Parallel(NavAction, AimAction)`
去执行"过洞后的那一段目标"。

### 5.3 参数

| 参数 | 现在的作用 |
|---|---|
| `caps.has_fold` | 折叠能力；`false` 时整条分支禁用 |
| `strategy` | 0 = S1 不过洞；1 = 允许过洞 |
| ~~`pass_offset_deg`~~ | **已不用**（不发朝向，对正归导航） |
| ~~`caps.has_goal_orientation`~~ | **已不用**：导航自己决定朝向，所有导航目标只发 `(x, y)` |
| `nav` 超时 25 s / 折叠 3 s | 写死在 `bt_nodes.cpp` |
| 重试冷却 5 s | 同一条隧道失败后 5 s 内不重试 |
| ~~`cross_speed_mps`~~ | **已不用**（穿洞由导航走，不再手动控速） |
| ~~`lateral_tol_m` / `yaw_tol_deg`~~ | **已不用**（对齐交给导航） |
| ~~`caps.velocity_frame` / `yaw_from_gimbal_frame` / `nav_idle_guard`~~ | **已不用**（fake_vel_transform 已处理坐标系与朝向） |

### 5.4 失败矩阵

| 情况 | 处理 |
|---|---|
| 区域对不上（`current_region` 不是两端之一） | 不发导航、零速、清 `tunnel_id`、5 s 冷却 |
| 已在折叠区内且未折叠 | 同上（一个轮子都不动） |
| 已在折叠区内且已折叠 | 跳过入口段，直接导航到出口对正点 |
| 折叠/展开 3 s 未确认 | 中止 + 冷却 |
| 任一段导航失败或 25 s 超时 | 中止 + 冷却 |
| `has_fold=false` 或 `strategy=0` | 清 `tunnel_id`，退化 |

### 5.5 时间预算

| 段 | 时间 |
|---|---|
| 入口段导航 | 由导航决定（超时 25 s） |
| 折叠确认 | 0.3–3 s（电控） |
| 穿洞段导航 | 由导航决定（超时 25 s）；洞长 2.5–4.0 m |
| 展开确认 | 0.3–3 s |

一条隧道从"决定过"到"已在对面"：**主要取决于导航**，决策层只增加折叠+展开的等待（正常 < 1 s）。

### 5.6 怎么自己验证

```bash
colcon build --packages-select sentry_decide --cmake-args -DBUILD_TESTING=ON
./build/sentry_decide/sentry_decide_tunnel_tests   # 11 例，离线
```

覆盖：两段导航的先后与坐标、到点后折叠、折叠确认后才发第二段、到出口后展开、区域改写、
区内未折叠拒绝、区内已折叠直接去出口、区域不匹配拒绝、折叠不确认超时、入口导航超时、冷却恢复、
以及 `NavAction` 跨区无隧道时停车。

### 5.7 已知缺口

1. 折叠指令还没接电控（`has_fold=false` 时整条分支不可用，属预期）。
2. 过洞段无条件 `base_spin(0)`，不读 `caps.has_spin`。
3. 穿洞段完全信任导航：如果导航规划出绕路（不进洞），折叠状态会保持到出口点，需要现场验证一次。
4. 没有运行时"未折叠却已在洞内"的机械兜底，这一层必须由电控保证。

## 6. 策略层与决策源

### 6.1 策略（赛前二选一）

```
S1（不过洞）
   前哨 → 贴高地巡逻 → 守点/回防
   永不过洞，永不进对方半场（对称轴硬禁）
S2（过洞）
   0:00       随机选一侧上高地（选路不奖惩；近/远高地隧道哪条为主不再写死）
   前哨阶段     L/R 分别执行
   前哨摧毁后   合流：守洞口 / 收前哨 / 回防 / 过洞骚扰
```

### 6.2 决策源（同一结构，两个实现）

| 源 | 输入 | 何时用 |
|---|---|---|
| **RL** | 雷达 + 裁判 + 本机 | 正常 |
| **RL（退化）** | 裁判 + 本机（雷达字段 mask） | 雷达断 |
| **保底** | 裁判 + 本机 | RL 不可用 / 仲裁否决 |

三条降级链：`RL → RL退化 → 保底`，每层输入是上一层子集。

### 6.3 仲裁

- RL 与保底**同时计算**；
- `degraded == true` 且两者分歧 → **保底赢**；
- 记录每次仲裁结果，赛后统计否决率；
- 新策略先跑影子模式（只记录不执行）。

---

### 6.4 RL 与 BT 的连接（单向三接口）

| 方向 | 内容 | 频率 | 谁产生 |
|---|---|---|---|
| BT → RL | `Observation` + `Mask` | 5 Hz | **BT 是唯一组装者** |
| RL → BT | `Decision` | 5 Hz | RL |
| BT 内部 | 保底 `Decision` | 20 Hz | BT 进程内纯函数 |

- **观测与掩码由 BT 组装/计算**：训练与部署必须同一份输入；掩码包含全部安全规则。
- **保底放在 BT 进程内**，RL 放独立节点：越靠近安全的越靠里。
- `Decision.obs_seq` 落后当前超过 2 帧 → 丢弃（防用旧观测的动作被执行）。
- 仲裁三档：`shadow`（只听保底）/ `assist`（听 RL，分歧记录）/ `safe`（分歧听保底）。

BT 树里的四个连接点（都是无状态节点，状态在 Context）：

```
门控 → BuildObservation → BuildMask → ChooseDecision → GuardDecision → 执行
```

对应实现：`src/sentry_decide/`（`core.cpp` 纯逻辑，`bt_nodes.cpp` 节点，`main.cpp` 接线）。

---


### 6.5 保底策略（RL 断联 / 影子 / 降级时用）

决策只出三件事：`target_point`、`tunnel_id`、`target_type/target_id/fire`。保底的规则：

| 步骤 | 规则 |
|---|---|
| 阶段 | 看状态不看时间：**对方前哨未被确认摧毁** → `outpost`；确认摧毁 → `post`。120 s 已废；`late` 不再按时间进入（等终局判据） |
| 回血 | `hp/hp_max < hp_home_ratio`（0.30）→ 两条路：**家近**（`dist_home ≤ hp_home_max_dist_m`）或没钱/没脱战条件 → 直接回家；**激烈交火 + 家远 + 有钱** → 先脱战，脱战后 `buy_hp` 自动成立 |
| 补弹（60 s 周期） | 补给区**每分钟**才能领一次：弹数跳增 ≥ `supply_claim_delta` 就记下时刻；只有 `t − 上次领取 ≥ 60 − supply_lead_s`（默认提前 15 s）才去补给点，否则白跑。`shots ≤ ammo_buy_min_shots`（50）且 `coins ≥ ammo_buy_min_coins`（200）→ 置 `buy_ammo` 直接远程买，不必等刷新 |
| 补给点等待 | 已经站在补给点上、剩余等待 ≤ `supply_wait_max_s`（30 s）→ 原地等，不往返 |
| 脱战导航 | 交火中且要买东西（或弹已见底、血量低但家太远）→ **主动**导航到脱战点：同区域、离敌人尽量远（`disengage_min_enemy_m`）、跑得不远（`disengage_max_travel_m`）；回血去 home、领弹去 supply 则直接导航过去 |
| 选点 | 前哨阶段 `outpost`；之后 `hole` → `harass` → `patrol`，取**可用且最近**的点 |
| 隧道 | 选中的点在别的区域时，`route_tunnels` 给出第一条要穿的隧道写进 `tunnel_id`；没有隧道就不允许跨区（`NavAction` 会停住） |
| 目标 | 雷达可见敌人 → 自瞄跟踪目标 → 雷达丢失时自由交火；被折叠 / 没有目标时不开火 |
| 买弹 | `Decision.buy_ammo` → `BuyAmmo` 节点按 3 s 冷却调 `Ports::buy_ammo(rounds)`，发布 `/sentry/buy_ammo` |
| 驻留 | 换点要连续 `switch_confirm_frames` 帧一致，且距上次换点超过 `switch_dwell_s` |
| 前哨锁 | 锁定期只允许前哨/补给点；没有可用的前哨点就保持驻留点，否则停车 |

### 6.6 未填区域的处理

`region: TO_FILL`（点位）和 `align.region: TO_FILL`（对正点）表示"由人来定，还没填"：

- 点位 region 未填 → `point_usable` 直接 false，不进掩码、保底不会选；
- 隧道两个对正点未填 → `find_tunnel`/掩码都跳过，等于这条隧道还不能用；
- 加载时逐条告警，不影响其它配置。

## 7. Guard 规则表

| # | 规则 | 触发 | 动作 |
|---|---|---|---|
| G1 | 比赛门控 | `game_progress != 4` | 待机，撤输出 |
| G2 | 死亡 | `alive == false` | 清目标/开火/导航，等复活 |
| G3 | 前哨锁 | `t < 120s` 且敌前哨未摧毁 | 目标点只允许前哨相关点 |
| G4 | 不推掉不走 | `t ≥ 120s` 且敌前哨未摧毁 | 继续以前哨为主 |
| G5 | 解锁 | 敌前哨摧毁 | 允许巡逻/守洞口/骚扰 |
| G6 | 临时回防 | 敌进入我方半场 | 允许中断当前计划回防，完成后回原阶段 |
| G7 | S1 半场 | S1 且点在对方半场 | 硬拒 |
| G8 | ~~S2 深度~~ | — | **已取消**：不再按深度拦点（用户确认这批点都可用），仅保留 S1"不进对方半场" |
| G9 | 禁区 | 车中心距两圆心 < 1.0 m | 禁入 / 回撤 |
| G10 | 闸线 | 穿闸线且未折叠 | 停车 |
| G11 | 打人位校验 | 距闸线 < 0.5 m | 该点不可用（配置期报错） |
| G12 | 抖动 | 换点未连续 3 帧一致 / 驻留 < 2 s | 维持上一条 |
| G13 | 补给覆盖 | HP < 35% 或弹量 < 100 | 强制回补给，完成后恢复原计划 |
| G14 | 折叠能力 | `fold_available == false` | 丢弃 tunnel，退化 S1 |
| G15 | 过洞段 | 处于 FOLD/CROSS | 禁开火、禁受击旋转、spin = 0 |
| G16 | 巡逻段 | zone = patrol | 允许边走边打 |
| G17 | 受击旋转 | HP 下降 | 触发旋转；FOLD/CROSS 时抑制 |
| G18 | 非法决策 | 未知点/目标/隧道 | 保持上一条有效决策 + 告警 |
| G19 | 降级收紧 | 雷达丢失 > 0.5 s | 禁用远距预判打击，只打可见目标 |

---

## 8. 保底时间线

### 8.1 S1（不过洞）

| 时间 | 行为 |
|---|---|
| 0:00 | 开局直接出发（无凝固期，无雷达也可直接开始） |
| 0:00–0:30 | 去前哨旁点位（上高地） |
| 0:30–2:00 | 打前哨（静态模块优先） |
| 2:00+ | 未摧毁 → 继续；已摧毁 → 贴高地巡逻 |
| 巡逻 | 固定点序列，每点 10–15 s；发现敌人/前哨被夺 → 打断转攻击 |
| 6:00–7:00 | 守家/守前哨 |
| 全程 | 补给覆盖优先（G13） |

### 8.2 S2（过洞）

| 时间 | L | R |
|---|---|---|
| 0:00 | 随机选路 | 随机选路（`side_choice`） |
| 0:03–0:40 | 折叠 → 过近高地隧道 → 前哨旁高地 | 折叠 → 过远高地隧道 → 敌前哨旁/洞口 |
| 0:40–2:00 | 打前哨 | 打前哨 + 压洞口 |
| 2:00+ | 未摧毁继续；已摧毁 → 合流 | 同左 |
| 合流后 | 守洞口 / 收前哨 / 回防 / T1–T2 过洞骚扰 | 同左 |
| 6:00–7:00 | 守洞口 + 守前哨 | 同左 |

**选边规则（开局第一帧）**：不再等、不再凝固。`side_choice=-1` 时随机取一侧上高地；
取哪侧**不奖惩**，也不强制去和步兵会合。侧别落在 `PlanState::side`（`-1` 未选 / `0` L / `1` R），
只作为保底的默认倾向：`L` → all in 前哨，`R` → 压狗洞。
上高地后是"去集合（+3）"还是"就地压制（+1）/ 打前哨（+1）"，由决策源按场上形式自主选——
对手不硬碰、改走另一侧迂回时，不集合去压制才是对的。

### 8.3 骚扰分级

| 档 | 条件 | 行为 | 奖励 |
|---|---|---|---|
| T1 | 敌前哨全灭 | 偶发过洞骚扰 | 对方半场奖励 ×2 |
| T2 | T1 + 敌存活 ≤2 + 我方存活 ≥2 | 持续骚扰 | ×3 |
| 退出 | HP<50% / 弹量<100 / 敌全员复活 / 剩 <60 s | 回撤 | — |

对方基地血量只作观测量，权重 **0.05**。

---

## 9. 决策接口

```cpp
struct Decision {
  int     target_point;   // 点表 id
  int     tunnel_id;      // 可空；非空时按该隧道过洞
  uint8_t target_type;    // 0 无 / 1 机器人 / 2 前哨 / 3 基地
  uint16_t target_id;
  bool    fire_allowed;
  bool    free_fire;      // ← 目标由自瞄自选（退化模式用，无需位置/ID）
  Operation op;           // 可扩展
};

struct Operation {
  uint8_t  type;          // 0 无 / 1 增益点购弹 / 2 远程购弹 / 3 远程回血 /
                          // 4 普通复活 / 5 立即复活 / 6 切姿态 / 未来继续加
  uint16_t param_a;       // 弹量 / 姿态 / 站点
  bool     param_b;       // 强化
  uint32_t id;            // 幂等号，跨重连/重启持久化
};
```

约束：

- 频率 5 Hz，动作最小保持 1 s；
- 同 `id` 同参数重发只执行一次；
- 非法 `target_point` / `tunnel_id` / `target` 被 Guard 拒绝。

---

## 10. RL 训练规格

### 10.1 动作

| 头 | 取值 |
|---|---|
| nav | 点表 id（按 phases/region 过滤）+ HOLD + SUPPLY + REVIVE |
| tunnel | 0..6（可空） |
| target | none / 5 敌机 / 2 前哨 / 基地 |
| fire | 0/1（target 非空才有效） |
| op | 6 类（可扩展） |

姿态交执行器固定策略，不进动作空间。

### 10.2 观测（约 90–110 维）

自机 14 + 时间 3 + 前哨 8 + 局面 5 + 队友 25 + 敌人 25 + 点表 K×6 + 上一步 4。
所有雷达字段带 mask；队友分路直接编码成"左/中/右 人数 + 最近队友相对方位"。

### 10.3 奖励

```
R = 1.0·Δ比分 + 0.3·Δ前哨伤害/1000 + 0.2·Δ控制度
  + 0.1·Δ区域进展(potential) + 0.02·存活
  - 1.0·违规(越界/未折叠过洞/非法点)
  - 0.2·抖动(30s 换点>2) - 0.1·空转(>10s)
  + T1/T2 期间对方半场奖励 ×2 / ×3
```

守家/守前哨驻留权重 ×2；对方基地血量权重 0.05。

### 10.4 课程

| 阶段 | 环境 |
|---|---|
| C0 | 无敌人、固定点表 |
| C1 | 单前哨 + 20% 命中 |
| C2 | 前哨 + 1–2 敌机骚扰 |
| C3 | 完整 7 分钟 |
| C4 | S1 / S2L / S2R 分别训 + 选边 |
| C5 | 雷达 dropout 30% |

### 10.5 验收门禁

- 0–2 min 内 ≥90% tick 在"前哨相关点"；
- ≥60% 的局 180 s 内摧毁首个前哨；
- 越界/未折叠过洞 = 0；
- 30 s 内 nav 切换 ≤ 2 次；
- 退化模式得分 ≥ 全量的 70%；
- 同种子下 RL ≥ 保底。

---

## 11. 测试与验收清单

| 类别 | 用例 |
|---|---|
| 门控 | 未开始/结束/死亡 → 待机并撤输出 |
| 策略 | S1 越轴被拒；S2 未选边时默认一侧 |
| 区域 | own_low → enemy_low 规划出 2 条 tunnel leg |
| 过洞 | 五步顺序正确；任一步超时能安全停 |
| 闸线 | 未折叠穿闸 → 停车；折叠后放行 |
| 对正 | 云台相对角 ≠ 0 时拒绝开始对正 |
| 偏角 | `pass_offset_deg` 超几何上限 → 配置期报错 |
| 深度 | 已取消（不再拦点） |
| 禁区 | 两圆内目标被拒 |
| 抖动 | 策略抖动不重发 Goal |
| 补给 | 低血/低弹强制补给，完成后回原阶段 |
| 折叠缺失 | `fold_available=false` 时不跨洞 |
| 仲裁 | degraded + 分歧 → 保底赢 |

---

## 12. 待填 / 待定

**你填：**

1. 6 条隧道 × (4 角点 + center + align_1 + align_2 + connects)；
2. 5 个区域里各点（id / x / y / region / zone / phases）；
3. 骚扰白名单点（region = enemy_*，depth 自动算）；
4. 两个禁区圆心。

**待他方：**

5. 电控：折叠/展开指令、姿态编码、`RfidStatus` 隧道位、`CMD_AUTO_CTRL` 默认值；
6. 桥：买弹/回血/复活的 ROS 入口；
7. 协议：`outpose_state` 2 bit 编码；
8. 规则：V1.1.0 正文（现有文件是 1 页空壳）。

**已确认：**

9. 敌方基地禁区按**车中心 1.0 m** 计（不按车边）；
10. 导航 `yaw_goal_tolerance` 足够小；且点表不再使用 goal 朝向，到点朝向不影响任务。

---

## 附录 A　具体接口映射（**仅示例，按本队实际改**）

> 这张表是「抽象 Port → 具体实现」的唯一落点。BT 逻辑里只应出现左列。
> 右列记录的是 2026-10 时点上的**参考实现**（北极熊 `fake_vel_transform` + 当前桥/下位机），
> **不是契约**。换话题名、换导航栈、换下位机，只改这张表。

| Port / 能力 | 参考实现（仅示例） | 本队实际（待填） |
|---|---|---|
| `NavPort::set_goal` | Nav2 `NavigateToPose` | |
| `NavPort::status` | Nav2 action 反馈 | |
| `BasePort::set_velocity` | `/cmd_vel`(Twist) → `chassis_data` | |
| `BasePort::set_mode` | `/move_mode`(Int32) → `chassis_mode` | |
| `BasePort::spin_override` | `cmd_spin`(Float32) | |
| `BasePort::pose` | `/odom` 或 TF `map→底盘` | |
| `GimbalPort::set_relative_yaw` | `target_euler`(36B) | |
| `GimbalPort::read_relative` | `yawmotor_angle`(float, rad) | |
| `GimbalPort::patrol` | `GimbalEvent::SET_MODE_AUTOPATROL` | |
| `FoldPort::fold/unfold` | **未实现** | |
| `RefereePort::snapshot` | `sentry_ref`(RobotGameRefereePack) | |
| `AimPort` | 自瞄反馈（含 visible） | |
| `has_fixed_frame` | 有（`gimbal_link_fake`） | |
| `nav_idle_guard` | 需要（`(odom, local_plan)` 同步 ≈0.5 s） | |
| `has_nav_enable` | 有（`decision/navigation_enabled`） | |
| `has_spin` | 有（`cmd_spin`） | |
| `yaw_from_gimbal_frame` | 是（odom frame = `gimbal_link`） | |
| 操作（买弹/回血/复活/姿态） | 桥里仅 `set_pose`，其余缺 | |

**落地规则**

1. 具体话题名只允许出现在这张表或适配层代码里，**BT 逻辑不感知**；
2. 适配层负责把抽象能力翻译成具体接口；同一份 BT 可跑在不同实现上；
3. 能力标志缺失时对应功能降级（没有 `FoldPort` → 不跨洞；没有固定 frame → 用模式 B）；
4. 本节数值（700/800 洞宽、0.5 s 等）同样属于"参考实现的观测值"，以本队实测为准。
