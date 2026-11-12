> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 哨兵决策层 观测维度定义 v5（132 维，定稿）

> 状态：**定稿**（数据源已全部落地，见 `docs/ec_iface_spec_2027.md`）
> 上游：`src/ros2_libxr`（转接桥）+ `src/rm2027_interfaces`（消息）
> 取代：`docs/rl_integration.md` §2 的 v4（118 维）
> 新 `schema_hash`：`sentry-obs-v5-132`

---

## 0. 为什么这一版才叫"定稿"

v1~v4 的观测里有相当一部分维度是**猜出来或空着**的，因为当时不知道真实数据从哪来：

| v4 里的字段 | v4 当时的状态 | 现在 |
|---|---|---|
| `outpost.control`（0-100） | 假设裁判给控制度百分比 | ❌ **协议里没有百分比**。`0x0101` bit28-29 / bit30-31 只有 3 档：0 己方完全控制 / 1 己方临时控制 / 2 己方未控制 → **改成 3 档枚举** |
| `in_combat`（掉血 3s 内 或 敌人 5m 内） | 启发式 | ✅ `0x020D` `sentry_info_2` bit0 = 脱战状态，**权威值** |
| `supply_ready` | 靠弹数跳增 + 60s 周期推 | ✅ `0x0101` bit0 己方补给区激活 + `0x0208` 堡垒储备允许发弹量 |
| `kill_count` / `since_kill_s` | 永远 -1（"雷达未接"） | ⚠️ 取决于自定义客户端能否从服务器 `Event` 话题里取到；取不到就还是 -1（**不猜**） |
| `mate[i]`（5 个） | 靠雷达 | ✅ `0x020B` 给己方 3 台地面机器人的**场地坐标**，1 Hz，精确；哨兵自己用 `0x0203` |
| `enemy[i].alive` | 靠雷达 | ❌ **拿不到**。`0x0003` 只给己方机器人血量 + 双方基地/前哨血量，**不给对方机器人血量**；`RadarInfoToClient` 只有位置和特殊标识 → 该维度删除，不要留一个恒 -1 的假维度 |
| 姿态/经济/复活 | 完全没建模 | ✅ `0x020D` + `0x0208` 全给了 |
| 隧道增益点 | 完全没建模 | ✅ `0x0209` 的 39 位里有 18 位是隧道增益点（2026 版没有） |

结论：**这版观测里没有任何一个维度是"占位"/"估算"的**。拿不到的字段就不设维度，或者用 `-1` 明确标未知。

---

## 1. 通用约定

### 1.1 缺失值

| 类型 | 未知表示 |
|---|---|
| 连续量（距离、血量、角度、计数） | `-1.0` |
| 0/1 布尔 | `-1.0`（三态：-1 未知 / 0 否 / 1 是） |
| 枚举（姿态、区域、控制状态） | `-1.0` |
| 归一化比例（`*_ratio`） | `-1.0` |

**绝对不允许把未知填 0。** 0 在数值上是有意义的值（0 m、0 血量、0 发弹），填 0 会让模型把"不知道"学成"真的是 0"。

### 1.2 坐标系

- `pos.x` / `pos.y`：场地系，m，来自导航 odom（`STL y = 场地 y + 0.5`，见 `handover_for_ai.md`）。
- `rel.x` / `rel.y`：**相对本车**，车体系，m。`x` 车头方向，`y` 车体左侧。
  场地系 → 车体系的换算在决策层做，观测里只放相对量（省得模型自己学旋转）。
- `chassis_yaw`：场地系车头朝向，rad，逆时针为正。
- `gimbal_relative`：云台相对底盘 yaw，rad（已减零位偏置，`gimbal_zero_offset`）。

### 1.3 归一化

**归一化不在这里做。** 观测按原始物理量（m、s、发、J、W、rad）填进去，
训练侧用运行均值/方差标准化。本文只标"量纲"，不标"已归一化"。
唯一的例外是 `*_ratio`（本身就是 0~1 比例）和枚举/布尔。

---

## 2. 维度表（132 维）

### G0 元信息（0–3，4 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 0 | `seq` | 决策层自生成 | 0-255 循环，**必须回填到 decision** | — |
| 1 | `stamp_ms` | 决策层时钟 | ms | — |
| 2 | `t_match_s` | `referee/game_status.stage_remain_time` 推算 | s，比赛已过秒数 | -1 |
| 3 | `phase` | 决策层阶段机 | 0 pre / 1 outpost / 2 post / 3 late | — |

### G1 自身状态（4–21，18 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 4 | `hp` | `referee/robot_status.current_hp` | 点 | -1 |
| 5 | `hp_max` | `referee/robot_status.maximum_hp` | 点 | -1 |
| 6 | `hp_ratio` | 上式相除 | 0~1 | -1 |
| 7 | `shots` | `referee/projectile_allowance.projectile_allowance_17mm` | 发 | -1 |
| 8 | `coins` | `referee/projectile_allowance.remaining_gold_coin` | 枚 | -1 |
| 9 | `fortress_allowance` | `referee/projectile_allowance.projectile_allowance_fortress` | 发 | -1 |
| 10 | `buffer_energy_j` | `referee/power_heat.buffer_energy` | J | -1 |
| 11 | `power_limit_w` | `referee/robot_status.chassis_power_limit` | W | -1 |
| 12 | `heat_17mm` | `referee/power_heat.shooter_17mm_heat` | 热量 | -1 |
| 13 | `heat_limit` | `referee/robot_status.shooter_barrel_heat_limit` | 热量 | -1 |
| 14 | `cooling_rate` | `referee/robot_status.shooter_barrel_cooling_value` | /s | -1 |
| 15 | `shooter_speed_limit` | `referee/robot_status.shooter_initial_speed` | m/s（float） | -1 |
| 16 | `posture` | `referee/sentry_info.posture` | 1 进攻 / 2 防御 / 3 移动 | -1 |
| 17 | `posture_strengthened` | `referee/sentry_info.posture_strengthened` | 0/1 | -1 |
| 18 | `posture_remain_s` | `sentry_info` 里对应姿态的剩余时长 | s | -1 |
| 19 | `out_of_combat` | `referee/sentry_info.out_of_combat` | 0 战斗中 / 1 脱战 | -1 |
| 20 | `out_of_combat_countdown_s` | `radar/snapshot.out_of_combat_countdown_ms` / 1000 | s | -1 |
| 21 | `alive` | `hp > 0` | 0/1 | -1 |

> `posture_remain_s` 的取法：`posture=1` → `attack_pose_remain_s`；`2` → `defence_pose_remain_s`；
> `3` → `move_pose_remain_s`；`posture_strengthened=1` 时改取对应的 `strengthened_*_remain_s`。

### G2 位姿（22–28，7 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 22 | `pos.x` | `/odom` | m | -1 |
| 23 | `pos.y` | `/odom` | m | -1 |
| 24 | `chassis_yaw` | `/odom` | rad | -1 |
| 25 | `gimbal_relative` | `/yawmotor_angle` − `gimbal_zero_offset` | rad | -1 |
| 26 | `fold_state` | `/gimbal_fold_state` | 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 | -1 |
| 27 | `region` | `/current_region` | 0 己方低 / 1 己方高 / 2 中间高地 / 3 敌方低 / 4 敌方高 | -1 |
| 28 | `nav_running` | `/nav_status` | 0/1 | -1 |

> `fold_state` 从 v4 的 `folded`（0/1）升级成 5 态：决策层需要区分"折叠中"和"已折叠"，
> 否则过隧道时无法判断"能不能进"。

### G3 裁判位置交叉校验（29–32，4 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 29 | `ref_pos_x` | `referee/robot_pos.x` | m | -1 |
| 30 | `ref_pos_y` | `referee/robot_pos.y` | m | -1 |
| 31 | `ref_pos_age_s` | 帧到达时刻差 | s | -1 |
| 32 | `ref_pos_diff` | `‖odom − ref_pos‖` | m | -1 |

> 为什么加这 4 维：`0x0203` 是裁判系统给的**独立定位源**（1 Hz，走测速模块）。
> 它和 odom 的差值能让模型和监控都看出"定位飘了"。也顺便给"odom 挂了"提供一个降级观测。

### G4 比赛与场地（33–41，9 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 33 | `game_progress` | `referee/game_status.game_progress` | 0-5 | -1 |
| 34 | `stage_remain_s` | `referee/game_status.stage_remain_time` | s | -1 |
| 35 | `supply_zone_active` | `referee/field_event.supply_zone_active` | 0 未激活 / 1 己方激活 | -1 |
| 36 | `small_energy_state` | `referee/field_event.small_energy_state` | 0 未激活 / 1 已激活 / 2 正在激活 | -1 |
| 37 | `big_energy_state` | `referee/field_event.big_energy_state` | 同上 | -1 |
| 38 | `own_highland_gain` | `referee/field_event.own_highland_gain` | 0/1 | -1 |
| 39 | `damage_difference` | `referee/robot_hp.damage_difference` | 点（i16，可负） | -1 |
| 40 | `ally_control_degree` | `referee/robot_hp.ally_control_degree` | **协议未写单位**（见 TO_FILL-5） | -1 |
| 41 | `enemy_control_degree` | `referee/robot_hp.enemy_control_degree` | 同上 | -1 |

### G5 前哨（42–51，10 维 = 2 × 5）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 42 | `outpost[0].owner` | 固定 1（己方前哨） | 1 | — |
| 43 | `outpost[0].hp` | `referee/robot_hp` R/B 前哨血量（按阵营选） | 点 | -1 |
| 44 | `outpost[0].control` | `field_event.outpost_r_control` / `outpost_b_control`（按阵营选） | **0 完全控制 / 1 临时控制 / 2 未控制** | -1 |
| 45 | `outpost[0].alive` | `hp > 0` | 0/1 | -1 |
| 46 | `outpost[0].known` | 收到 `0x0003` 后为 1 | 0/1 | — |
| 47 | `outpost[1].owner` | 固定 2（对方前哨） | 2 | — |
| 48 | `outpost[1].hp` | 同上，取对方那一侧 | 点 | -1 |
| 49 | `outpost[1].control` | 同上 | 0/1/2 | -1 |
| 50 | `outpost[1].alive` | `hp > 0` | 0/1 | -1 |
| 51 | `outpost[1].known` | 同上 | 0/1 | — |

> ⚠️ **`control` 的语义变了**：v4 假设 0-100 百分比，实际是 3 档。
> 代码里 `sentry_decide::Observation::Outpost::control` 的注释、`types.hpp` 的范围检查、
> 以及任何用 `control > 50` 之类的判断**都要改**。

### G6 队友（52–66，15 维 = 3 × 5）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 52 | `mate[0]` = 重装 | `referee/ground_robot_position.heavy_engineer` | — | — |
| 53 | `mate[0].alive` | `referee/robot_hp.ally_1_robot_hp > 0` | 0/1 | -1 |
| 54 | `mate[0].rel.x` | 场地系→车体系换算 | m | -1 |
| 55 | `mate[0].rel.y` | 同上 | m | -1 |
| 56 | `mate[0].lane` | 由场地点属性查表（`handover_for_ai.md` 的 zone 表） | 0 左 / 1 中 / 2 右 | -1 |
| 57-61 | `mate[1]` = 3 号步兵 | `ground_robot_position.standard_3` + `ally_3_robot_hp` | 同上 | -1 |
| 62-66 | `mate[2]` = 4 号步兵 | `ground_robot_position.standard_4` + `ally_4_robot_hp` | 同上 | -1 |

> v4 有 5 个 mate 槽位，其中 3 个永远是空的。2027 协议里己方地面机器人就是 3 台（重装 + 3 + 4），
> 哨兵自己是第 4 台（用 `pos` 表示）→ 砍到 3 个，省 10 维。
> 位置来自 `0x020B`（1 Hz），所以 `rel` 的最老数据年龄是 1 s，决策层可以容忍。

### G7 敌人（67–82，16 维 = 4 × 4）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 67 | `enemy[0].known` | `radar/snapshot.tracks[0].robot_id != 0 && position_valid` | 0/1 | — |
| 68 | `enemy[0].type` | 槽位固定：1 重装 | 1 | — |
| 69 | `enemy[0].rel.x` | 雷达 cm → 场地 m → 车体系 | m | -1 |
| 70 | `enemy[0].rel.y` | 同上 | m | -1 |
| 71-74 | `enemy[1]` = 3 号步兵 | `tracks[1]` | 同上 | -1 |
| 75-78 | `enemy[2]` = 4 号步兵 | `tracks[2]` | 同上 | -1 |
| 79-82 | `enemy[3]` = 哨兵 | `tracks[3]` | 同上 | -1 |

> **删除了 v4 的 `visible` / `alive_known` / `alive` / `id` 四个子字段：**
> - `visible` 与 `known` 重复；
> - `alive` / `alive_known` **在 2027 协议里根本拿不到**（`0x0003` 不给对方机器人血量，
>   `RadarInfoToClient` 只有位置和特殊标识）。留一个恒 -1 的维度等于给模型喂噪声。
> - `id` 是槽位常量，不需要学。
>
> 如果以后自定义客户端能拿到服务器 `Event`/`GlobalUnitStatus` 里的敌方血量或击杀事件，
> 再加 2 维（`enemy_hp_sum`、`enemy_alive_count`），schema 再 bump 一次。

### G8 雷达健康度（83–88，6 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 83 | `radar_state` | 决策层判据：`age < 500ms` → 0 OK，`< 2000ms` → 1 STALE，否则 2 LOST | 0/1/2 | 2 |
| 84 | `radar_age_ms` | `radar/snapshot.age_ms` + 本地到达时间差 | ms | -1 |
| 85 | `radar_visible_count` | `tracks[0..3]` 里 `position_valid` 的个数 | 0-4 | -1 |
| 86 | `radar_highlight_mask` | `tracks[0..3].highlight == 1` 组成的 4 位掩码 | 0-15 | -1 |
| 87 | `dist_nearest_enemy` | 雷达可见 ∪ 自瞄跟踪里最近的敌人距离 | m | -1 |
| 88 | `enemy_encryption_level` | `radar/snapshot.enemy_encryption_level` | 等级 | -1 |

> `radar_highlight_mask` = 被标记"双倍易伤"的敌人集合。打这些目标伤害翻倍，是很强的策略信号。

### G9 经济与复活（89–96，8 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 89 | `can_free_respawn` | `referee/sentry_info.can_free_respawn` | 0/1 | -1 |
| 90 | `can_buy_respawn` | `referee/sentry_info.can_buy_respawn` | 0/1 | -1 |
| 91 | `respawn_cost_coin` | `referee/sentry_info.respawn_cost_coin` | 枚 | -1 |
| 92 | `exchanged_allowance_total` | `referee/sentry_info.exchanged_projectile_allowance` | 发 | -1 |
| 93 | `remote_allowance_times` | `referee/sentry_info.remote_allowance_exchange_times` | 次 | -1 |
| 94 | `remote_hp_times` | `referee/sentry_info.remote_hp_exchange_times` | 次 | -1 |
| 95 | `team_allowance_exchangeable` | `referee/sentry_info.team_allowance_exchangeable` | 发 | -1 |
| 96 | `energy_mechanism_activatable` | `referee/sentry_info.energy_mechanism_activatable` | 0/1 | -1 |

> 这 8 维直接对应决策空间里的"买弹/买血/确认复活/激活能量机关"四类动作。
> v4 里这些动作的 mask 是有的，但**观测里没有任何反馈**，等于让模型盲操作。

### G10 RFID 与隧道（97–104，8 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 97 | `supply_zone_rfid` | `referee/rfid.supply_zone_own` | 0/1 | -1 |
| 98 | `own_tunnel_gain_count` | `rfid_status` bit22-30 里置位的个数 | 0-9 | -1 |
| 99 | `enemy_tunnel_gain_count` | `rfid_status_2` bit0-8 里置位的个数 | 0-9 | -1 |
| 100 | `in_tunnel_gain` | `own_tunnel_gain_count > 0` | 0/1 | -1 |
| 101 | `own_outpost_rfid` | `referee/rfid.outpost_r` / `outpost_b`（按阵营） | 0/1 | -1 |
| 102 | `own_base_rfid` | `base_gain_r` / `base_gain_b`（按阵营） | 0/1 | -1 |
| 103 | `own_fortress_rfid` | `fortress_r` / `fortress_b`（按阵营） | 0/1 | -1 |
| 104 | `own_highland_rfid` | `referee/rfid.highland_own` | 0/1 | -1 |

> **`in_tunnel_gain` 是过隧道流程的关键反馈**：它告诉模型"车已经进到隧道增益区了"，
> 与 `fold_state == 2` 一起构成"可以继续往深处走"的判据。
> 2026 版的 32 位 RFID 里没有这些位，所以这一项在 v4 里根本无法表达。

### G11 自瞄（105–125，21 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 105 | `aim_count` | `/sentry/aim_targets` 元素个数 | 0-5 | -1 |
| 106-109 | `aim[0]` | `tracking, id, distance_m, bearing_body` | 见下 | -1 |
| 110-113 | `aim[1]` | 同上 | | -1 |
| 114-117 | `aim[2]` | 同上 | | -1 |
| 118-121 | `aim[3]` | 同上 | | -1 |
| 122-125 | `aim[4]` | 同上 | | -1 |

`aim[i]` 四个子维度：

| 相对偏移 | 名称 | 量纲 |
|---:|---|---|
| +0 | `tracking` | 0/1 |
| +1 | `id` | 装甲/机器人编号 |
| +2 | `distance_m` | m，`‖position‖` |
| +3 | `bearing_body` | rad，`atan2(position.y, position.x)`，公开 B 系（x 右 / y 前） |

> 与 v4 完全一致，未改。转 ROS `base_link`：`x_ros = y_B`，`y_ros = -x_B`。

### G12 战斗推断（126–129，4 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 126 | `in_combat` | `!sentry_info.out_of_combat`（权威） | 0/1 | -1 |
| 127 | `since_hp_drop_s` | 决策层记录最近一次 `current_hp` 下降 | s | -1 |
| 128 | `since_supply_s` | 决策层记录最近一次 `shots` 跳增 | s | -1 |
| 129 | `supply_ready` | `supply_zone_active == 1` 且 `out_of_combat == 1` | 0/1 | -1 |

> v4 的 `in_combat` 是"掉血 3s 内 或 敌人 5m 内"的启发式；现在 `0x020D` bit0 直接给权威值。
> `since_hp_drop_s` 仍然保留，作为"刚刚被打"的强度信号。

### G13 击杀（130–131，2 维）

| 下标 | 名称 | 来源 | 量纲/取值 | 未知 |
|---:|---|---|---|---|
| 130 | `kill_count` | `radar/snapshot.kills`（`kills_valid` 为真时） | 次 | -1 |
| 131 | `since_kill_s` | 决策层记录 `kill_count` 跳增 | s | -1 |

> 这两维**只有在自定义客户端能从服务器 `Event` 话题取到击杀事件时才有效**。
> 取不到就是 -1 → 保持"未知"语义，不做任何估算。见 §5 RAD-5。

---

## 3. 与 v4（118 维）的差异汇总

| 变化 | 内容 | 维数变化 |
|---|---|---|
| 删除 | `mate[3]`、`mate[4]` 两个空槽位 | −10 |
| 删除 | `enemy[i].visible` / `alive_known` / `alive` / `id`（协议拿不到 / 冗余） | −16 |
| 删除 | `aim` 未变 | 0 |
| 语义修正 | `outpost.control` 0-100 → 0/1/2 三档 | 0 |
| 语义修正 | `in_combat` 启发式 → `0x020D` 权威值 | 0 |
| 语义修正 | `folded` (0/1) → `fold_state` (0-4) | 0 |
| 新增 | 自身功率/热量/初速上限（5） | +5 |
| 新增 | 姿态与强化姿态/剩余时长（3） | +3 |
| 新增 | 脱战倒计时（1） | +1 |
| 新增 | 裁判位置交叉校验（4） | +4 |
| 新增 | 场地事件（补给区/大小能量机关/制高点/伤害差/双方控制度）（7） | +7 |
| 新增 | 雷达健康度 4 项 + 加密等级（5，`dist_nearest_enemy` 保留） | +5 |
| 新增 | 经济与复活（8） | +8 |
| 新增 | RFID 与隧道（8） | +8 |
| 保留 | 其余 | — |
| **合计** | 118 − 26 + 41 | **132** |

> 净增 14 维，但其中 26 个是 v4 里永远填不出来的死维度，41 个是真实可得的信号。
> 有效信息量是显著提升的。

---

## 4. 落地改动点

按依赖顺序，每条都要改代码 + 改测试。

| # | 文件 | 改动 |
|---|---|---|
| 1 | `src/sentry_decide/include/sentry_decide/types.hpp` | `Observation` 加新字段；`Outpost::control` 注释改 3 档；删 `Mate[3..4]`、`Enemy::visible/alive/alive_known/id` |
| 2 | 同上 | `kObsDim` 118 → 132；新增 `phase_remain_s` 等保留项核对 |
| 3 | `src/sentry_decide/src/core.cpp` | 观测打包函数按 §2 下标重排（**最容易出错的地方，必须配 golden vector**） |
| 4 | `src/sentry_decide/src/ports_adapter.cpp` | 新增订阅：`referee/power_heat`、`referee/robot_hp`、`referee/rfid`、`referee/sentry_info`、`referee/ground_robot_position`、`referee/robot_pos`、`radar/snapshot`；`/referee/summary` 保留但只用 `[0][1][2][3][4][5][8][9][10][11]` |
| 5 | `src/sentry_decide/include/sentry_decide/ports_adapter.hpp` | 加 6 个新话题名参数 + 默认值 |
| 6 | `src/sentry_decide/src/ports_adapter.cpp` | `own_control_deg()` 改名/改语义为 `own_outpost_control()`，返回 0/1/2 |
| 7 | `src/sentry_decide/src/rl_inference_node.py` | `schema_hash` → `sentry-obs-v5-132`；维度校验 118 → 132 |
| 8 | `src/sentry_decide/test/*` | golden vector 重新生成；维度/顺序单测 |
| 9 | `docs/rl_integration.md` | §2 整段替换为本文；§1 头部那个"88 维"的过期说明一并删掉 |
| 10 | 训练侧 | 重新训练。旧模型不能直接用（维度变了） |

**建议做法**：先只改 `types.hpp` + `core.cpp` + golden vector，用 `StubPorts` 跑通单测；
再接 `RosPorts` 的新订阅；最后才动 `schema_hash`，避免中间状态把线上模型打挂。

---

## 5. 仍需确认（会直接改观测）

| 编号 | 待确认 | 影响维度 | 负责人 |
|---|---|---|---|
| **RAD-1** | 雷达坐标系原点与轴方向（`RadarInfoToClient` 的 x/y 是 uint32 cm，说明原点到目标不可能为负） | 69/70/73/74/77/78/81/82（敌人 rel 位置）**全部** | 雷达组 |
| **RAD-5** | 自定义客户端能否从服务器拿到：敌方血量、击杀事件、双方机器人存活状态 | 130/131 是否可用；可能再加 2 维 | 自定义客户端组 |
| **RAD-6** | `is_high_light == 2`（是但定位模块离线）时位置字段是否还有效 | 67-82 的 `known` 判定 | 雷达组 |
| **TO_FILL-5** | `0x0003` 的"累计控制度"单位与量级 | 40/41 | 规则组 |
| **TO_FILL-9** | `0x0203` 的 `angle` 是测速模块朝向，和导航 yaw 的零位/正方向是否一致 | 32（`ref_pos_diff` 只比位置，不受影响，但若要比角度就要确认） | 导航组 |
| **TO_FILL-10** | 队友 `lane` 查表用的场地点属性表是否已覆盖全场地 | 56/61/66 | 地图组 |

---

## 6. 版本管理

- `schema_hash`：`sentry-obs-v5-132`
- **任何一次改动**（加维、删维、改顺序、改语义、改缺失值约定）都必须 bump 版本号，
  **不允许**在同一个 hash 下改内容——训练侧和部署侧靠这个 hash 对齐。
- 观测向量必须是定长 132 的 `float32`，顺序严格按 §2。
- 决策输出不变：13 个 int32，见 `rl_integration.md` §3。
