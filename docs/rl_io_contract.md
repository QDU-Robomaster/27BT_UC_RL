# RL I/O Contract v1

本版已冻结，只记录观测、动作和输入输出关联。奖励与算法不写入本版。

## 观测

模型输入只来自 A、B、C。采用最近 **5 帧**，不额外注入速度、变化率等派生状态。

### A：裁判

```text
AObservation
├─ frame
│  ├─ game_progress
│  └─ stage_remain_time
├─ self
│  ├─ robot_level
│  ├─ remain_hp, max_hp
│  ├─ bullet_17_remain
│  ├─ current_state
│  ├─ posture_strengthened
│  ├─ attack_remain_s
│  ├─ defence_remain_s
│  ├─ move_remain_s
│  ├─ strengthened_attack_remain_s
│  ├─ strengthened_defence_remain_s
│  ├─ strengthened_move_remain_s
│  ├─ out_of_combat
│  ├─ out_of_combat_countdown
│  ├─ remaining_gold_coin
│  ├─ team_allowance_left
│  ├─ can_remote_heal
│  ├─ can_remote_ammo
│  ├─ own_mech_state
│  ├─ exchanged_bullet_num
│  ├─ exchanged_bullet_times
│  └─ exchanged_blood_times
├─ allies[3]
│  ├─ id: [1, 3, 4]
│  └─ per slot
│     ├─ x, y
│     ├─ hp
│     └─ remaining_ammo
├─ enemies[4]
│  ├─ id: [1, 3, 4, 7]
│  └─ per slot
│     ├─ position_known
│     ├─ x, y
│     ├─ hp
│     ├─ hp_unknown
│     ├─ remaining_ammo
│     ├─ ammo_unknown
│     ├─ healing_buff
│     ├─ cooling_buff
│     ├─ defence_buff
│     ├─ neg_defence_buff
│     ├─ attack_buff
│     ├─ major_status
│     └─ major_status_unknown
├─ enemy_sentry
│  ├─ posture
│  └─ posture_unknown
├─ enemy_economy
│  ├─ coins_remaining
│  └─ coins_cumulative
├─ field
│  ├─ ally_base_hp
│  ├─ enemy_base_hp
│  ├─ outpost_own_hp
│  ├─ outpost_enemy_hp
│  ├─ ally_base_status
│  ├─ enemy_base_status
│  ├─ ally_base_shield
│  ├─ enemy_base_shield
│  ├─ base_own_control
│  ├─ base_enemy_control
│  ├─ outpost_own_control
│  ├─ outpost_enemy_control
│  ├─ ally_control_degree
│  ├─ enemy_control_degree
│  ├─ total_damage_ally
│  ├─ total_damage_enemy
│  ├─ supply_zone_active
│  ├─ small_energy_state
│  ├─ big_energy_state
│  ├─ fortress_own_state
│  ├─ fortress_enemy_state
│  ├─ base_gain_own_state
│  ├─ base_gain_enemy_state
│  ├─ own_highland_gain
│  ├─ central_highland_own_state
│  ├─ central_highland_enemy_state
│  ├─ outpost_gain_own_state
│  ├─ outpost_gain_enemy_state
│  └─ mechanisms
│     ├─ fortress own/enemy: active, time
│     ├─ base own/enemy: active, time
│     └─ outpost own/enemy: active, time
├─ temporary
│  ├─ injury_total_damage
│  ├─ injury_killer_robot_id
│  ├─ latest_event_id
│  ├─ latest_event_param_1
│  ├─ latest_event_param_2
│  ├─ buff_robot_id
│  ├─ buff_type
│  ├─ buff_level
│  ├─ buff_max_time
│  ├─ buff_left_time
│  ├─ tech_core_max_difficulty
│  ├─ tech_core_basic_state
│  ├─ tech_core_putin_state
│  ├─ tech_core_move_state
│  ├─ tech_core_rotate_state
│  ├─ enemy_tech_core_status
│  ├─ tech_core_remain_time_all
│  ├─ tech_core_remain_time_step
│  ├─ has_operator_target
│  └─ operator_target_x, operator_target_y
└─ results[4]
   ├─ operation order:
   │  1. REMOTE_AMMO
   │  2. LOCAL_AMMO
   │  3. REMOTE_HP
   │  4. POSTURE
   └─ per slot:
      ├─ present
      ├─ status: NONE | SUCCEEDED | FAILED
      ├─ target_value
      ├─ observed_value
      ├─ target_strengthened
      └─ observed_strengthened
```

字段定义来自 [RefereeState.msg](../src/rm2027_interfaces/msg/RefereeState.msg) 和 [RefereeResult.msg](../src/rm2027_interfaces/msg/RefereeResult.msg)。

`referee_alive` 不作为策略输入特征。它为 `false` 时作为整帧有效性条件处理，不能把其余字段继续当作当前比赛事实。

### B：导航

```text
BObservation
├─ self_x
├─ self_y
├─ self_yaw
├─ navigation_phase
│  ├─ 0 IDLE
│  ├─ 1 NORMAL_NAVIGATION
│  ├─ 2 TUNNEL
│  └─ 3 OPERATOR_OCCUPIED
└─ navigation_status
   ├─ NONE
   ├─ RUNNING
   ├─ SUCCEEDED
   └─ CANCELLED
```

自身位姿来自 B 的 `/sentry_pose`。导航阶段和终态来自 B 的 feedback 与 action result。B 没有回传当前路线，模型不接收不存在的路线进度。

### C：自瞄

```text
CObservation
└─ current_command_acknowledged
```

该值表示当前 `request_id` 已收到 C 回执，只表示命令送达。[AimReceipt.msg](../src/rm2027_interfaces/msg/AimReceipt.msg)

## 去重与编码

- `ally_7_hp` 不输入，自身血量统一使用 `remain_hp`。
- `damage_difference` 不输入，以双方总伤害为完整来源。
- 所有 `request_id` 不进入模型输入，只用于关联请求、结果和奖励去重。
- 自身位置不使用原始 `/odom`，统一使用 B 的 `/sentry_pose`。
- 敌方位置必须同时保留 `position_known` 和坐标。未知时坐标置中性值，不能把 `(0,0)` 当真实位置。
- 敌方 HP、弹量 `65535` 转成未知标志；主要状态、哨兵姿态 `255` 转成未知类别。
- HP、弹量为 `0` 是真实零值。
- `latest_event_*` 表示最近事件快照；连续多帧相同，不代表事件重复发生。
- `game_progress`、姿态、控制状态、主要状态、Buff 类型等离散量使用类别编码，不按连续数值处理。

## RL 输出

RL 一次推理输出完整的 A/B/C 联合动作，现有客户端负责分配 `request_id` 和发送。

```text
RLAction
├─ A
│  ├─ ammo_mode
│  │  ├─ NONE
│  │  ├─ REMOTE_AMMO
│  │  └─ LOCAL_AMMO
│  ├─ local_ammo_units
│  │  └─ 1..6553，实际发送 ammo_amount = 10 * units
│  ├─ heal_mode
│  │  ├─ NONE
│  │  └─ REMOTE_HP
│  └─ posture
│     ├─ NONE
│     ├─ ATTACK_NORMAL
│     ├─ ATTACK_STRENGTHENED
│     ├─ DEFENCE_NORMAL
│     ├─ DEFENCE_STRENGTHENED
│     ├─ MOVE_NORMAL
│     └─ MOVE_STRENGTHENED
├─ B
│  ├─ nav_mode
│  │  ├─ SUBMIT_ROUTE
│  │  └─ CANCEL
│  ├─ target_point_id
│  ├─ route_length
│  │  └─ 0..4
│  └─ route_point_ids[0..4]
└─ C
   ├─ target_type
   ├─ target_id
   ├─ fire
   └─ free_fire
```

映射到执行器时：

| RL 输出 | 下发给执行器的字段 |
|---|---|
| `REMOTE_AMMO` | `operation=REMOTE_AMMO` |
| `LOCAL_AMMO` | `operation=LOCAL_AMMO`，`ammo_amount=10*local_ammo_units` |
| `REMOTE_HP` | `operation=REMOTE_HP` |
| 姿态 | `operation=POSTURE`，`posture=1/2/3`，`strengthened=bool` |
| B 路线 | `nav_submit(target_point_id, route_point_ids)` |
| B 取消 | 取消决策端提交给 B 的目标 |
| C | `aim_set(target_type, target_id, fire, free_fire)` |

B 的点、终点和途经点都来自固定点表。途经点按数组顺序先到达，允许为空、重复或绕行，最多 4 个。每次输出一条完整路线；相同路线由现有导航端口去重。

C 的目标选择按 A 提供的敌方实体建立，一对一映射成现有 `target_type + target_id`，映射本身不包含额外策略。无目标使用现有 `(0,0)` 组合。

## 输入输出关联

| 输出 | 使用的观测 |
|---|---|
| A 远程买弹 | 当前弹量、金币、队伍额度、远程买弹资格、最近买弹结果 |
| A 本地买弹 | 当前弹量、金币、队伍额度、累计兑换信息、最近买弹结果 |
| A 远程买血 | 当前 HP、最大 HP、金币、远程买血资格、最近买血结果 |
| A 姿态 | 当前姿态、强化状态、六个姿态计时、脱战状态、最近姿态结果 |
| B 路线 | B 自身位姿和导航阶段；A 的队友和敌方位置、建筑控制、增益点、机制、科技核心、事件及操作手目标 |
| B 取消 | B 当前导航阶段和导航终态；当前 A 比赛状态 |
| C 目标 | 敌方位置和位置已知性、HP、主要状态、弹量、Buff、敌方哨兵姿态 |
| C 开火字段 | C 目标观测、B 导航阶段、上一命令是否收到回执 |
| 下一轮 A 动作 | 上一轮 A 请求结果及之后变化的实时资源 |
| 下一轮 B 动作 | B 位姿、导航阶段、导航终态及变化后的 A 状态 |
| 下一轮 C 动作 | C 当前命令回执及变化后的敌方状态 |
