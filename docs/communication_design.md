# ros2_libxr 通信桥接口方案（唯一通信文档）

**版本：** v3.1（2026-11-13 定稿）
**代码基线：** 下位机 new_daohangxiaoche（QDU-Robomaster + LibXR）／上位机 27BT-UC
**本文档是通信接口的唯一事实源：** 电控要给的串口话题、桥与上位机的 ROS2 话题、里面所有数据和类型，全在这份里。

**范围（显式记录）：** 本文档只覆盖「电控（下位机）↔ 转接桥 ↔ 决策（上位机）」这一条链路。**与导航的通信、与自瞄的通信均未设计**——现状是决策在 ROS 内与导航/自瞄直连（话题见 sentry_decide 配置），不经桥、无正式契约，待后续另行立项定义，不在本文范围内。

---

## 1. 职责划分

| 角色 | 职责 |
|---|---|
| **电控（下位机）** | 解析裁判协议，聚合进 `RobotGameRefereePack` 经 `sentry_ref` 发上来；收到上行哨兵指令话题后编码 0x0120、组帧发裁判系统；折叠机构状态/命令 |
| **ros2_libxr 桥** | libxr 串口话题 ↔ ROS2 话题的纯字段搬运。不解析裁判协议、不编码裁判帧、无策略、不管时间 |
| **决策（上位机）** | 只面对 ROS2 话题。所有策略（何时发、发什么值、重发确认）归决策 |

**命名权：** 话题名由上位机定；数据的字段名和类型以 libxr / 固件现有定义为准，新增字段沿用固件 snake_case 风格。

## 2. 数据流

```
下行：裁判服务器 → 下位机解析 → 「sentry_ref」→ USB CDC → 桥 → ROS2「/referee/summary」→ 决策
      下位机折叠机构 → 「fold_state」→ USB CDC → 桥 → ROS2「/fold_state」→ 决策

上行：决策 → ROS2「/ref_tx」(4 字段) → 桥拆字段 → 「sentry_buy_bullet_num」
      「sentry_remote_buy_bullet_times」「sentry_remote_buy_hp_times」「sentry_state」
      → 下位机 SentryProtocol → 0x0120 组帧 → 裁判服务器
      （服务器 0x020D 回读从 sentry_ref.sentry_info 回来，决策据此确认）
      决策 → ROS2「/fold_cmd」→ 桥 → 「fold_cmd」→ 下位机折叠机构
```

下位机自动行为（不经接口）：阵亡（max_hp≠0 且 remain_hp==0）自动确认复活。

## 3. 传输与组帧

- 物理：USB CDC
- 帧 = LibXR `Topic::PackRaw()` 原生格式（`packet.hpp`），桥已按同格式实现：
  `prefix(1B 0x5A) + data_len(3B) + topic_name_crc32(4B) + timestamp_us(6B) + version(1B) + 头CRC8 + 载荷 + 尾CRC8`
- 话题寻址用**话题名的 CRC32**；时间戳随帧透传；坏帧自动重同步丢弃
- 电控用法即现有模块：发送 `SharedTopicClient`，接收 `SharedTopic`
- ⚠️ sentry_ref 扩展后约 290B，电控需确认 UART write port 容量足够

---

# 一、串口话题（电控 ↔ 桥，共 7 条）

## 话题总表

| # | 话题名 | 方向 | 载荷 | 电控动作 |
|---|---|---|---|---|
| 1 | `sentry_ref` | 电控→桥 | RobotGameRefereePack 扩展版（§4） | 已有模块；进发送清单 + 扩展 pack |
| 2 | `fold_state` | 电控→桥 | uint8（§5） | **新增** |
| 3 | `sentry_buy_bullet_num` | 桥→电控 | uint16 | 已有（SentryProtocol）；实例化+进接收清单 |
| 4 | `sentry_remote_buy_bullet_times` | 桥→电控 | uint8 | 同上 |
| 5 | `sentry_remote_buy_hp_times` | 桥→电控 | uint8 | 同上 |
| 6 | `sentry_state` | 桥→电控 | uint8 | 同上 |
| 7 | `fold_cmd` | 桥→电控 | uint8（§7） | **新增** |

## 4. `sentry_ref`：RobotGameRefereePack 扩展版（全部数据与类型）

### 4.1 已有部分（libxr 原样，RefereeTypes.hpp，92B）

```c
RobotStatus robot_status;      /* robot_id u8, robot_level u8, remain_hp u16, max_hp u16,
                                  shooter_cooling_value u16, shooter_heat_limit u16,
                                  chassis_power_limit u16,
                                  power_gimbal/chassis/launcher_output 各 1bit */
GameStatus  game_status;       /* game_type:4 + game_progress:4（同一字节位段）,
                                  stage_remain_time u16, sync_time_stamp u64 */
SentryInfo  sentry_info;       /* 位段: exchanged_bullet_num:11, exchanged_bullet_times:4,
                                  exchanged_blood_times:4, could_risen_free:1,
                                  could_risen_exchanged:1, risen_cost:10, res1:1,
                                  current_state:2, own_mech_state:1, res2:1
                                  （2027 补齐字段见 4.2） */
RFID        rfid;              /* 72 个位段，现名不动（own_base … enemy_tunnel_zrapezium_up） */
uint16_t    bullet_17_remain;  /* 17mm 剩余发弹量 */
uint16_t    our_outpose;       /* 固件基础段遗留；上位机以 outpost_r/b_hp（红蓝）为准 */
uint16_t    red_base;          /* 己方基地血量 */
float heavy_x, heavy_y;      /* 2027 阵容：己方重装（第 0 槽；2026 英雄/工程已不存在） */
float standard_3_x/y, standard_4_x/y;
float 保留位 ×4                /* 0x020B 共 10 个 float */
RobotPOS    robot_pos;         /* x float, y float, angle float（度，正北 0） */
```

### 4.2 新增部分（电控实现，命名沿用固件风格）

> **线格式定稿说明（v3.2）：** 载荷全部为**整字段**（小端、紧凑、无对齐填充，不使用 C 位段），历史位段信息以"原始字 + 位移"表示（game_type_progress 1B、sentry_w1/w2 各 u32、rfid_bits 5B 连续 34 位、power_outputs 1B）。**权威机器可读布局 = `src/ros2_libxr/include/ros2_libxr/referee_pack.hpp`**，总长 **299 字节**；Python 侧等价格式见 `test/bridge_integration_test.py`。field_event 等新增段各占整字节（u8/u16），不做位压缩。

```c
/* 裁判死活 */
bool referee_alive;            /* true=链路活/数据可信；判据电控自定；
                                  false 时 pack 照发（字段保持最后值），决策自行降级 */

/* 0x0003 全量血量补充 */
uint16_t ally_1_hp;            /* 己方 1 号重装 */
uint16_t ally_3_hp;            /* 己方 3 号步兵 */
uint16_t ally_4_hp;            /* 己方 4 号步兵 */
uint16_t enemy_base;           /* 对方基地 */
uint16_t outpost_r_hp;         // R 前哨血量（红蓝定死，own/enemy 由上位机按阵营换算）
uint16_t outpost_b_hp;         // B 前哨血量
int16_t  damage_difference;    /* 己方总伤害 − 对方总伤害 */
uint16_t ally_control_degree;  /* 己方累计控制度 */
uint16_t enemy_control_degree; /* 对方累计控制度 */
uint16_t remaining_gold_coin;  /* 0x0208 剩余金币（哨兵只用 17mm，无 42mm/堡垒弹量） */

/* 0x0101 场地事件（位段风格同 RFID，字段序同 2027 协议表 1-12） */
FieldEvent field_event;        /* supply_zone_active:1, small/big_energy_state:2+2,
                                  fortress_r/b_state:3+3, base_gain_r/b_state:3+3,
                                  own_highland_gain:1, central_highland_r/b_state:2+2,
                                  outpost_gain_r/b_state:3+3, outpost_r/b_control:2+2,
                                  base_r/b_control:2+2, enemy_dart_hit_time_s:9,
                                  enemy_dart_hit_target:3,
                                  rmul_r/b_highland_activate:2+2,
                                  rmul_r/b_highland_control:2+2,
                                  rmul_center_activate:2, rmul_center_control:2 */

/* 0x020D 补齐（并入 sentry_info 位段或并列，电控定结构） */
bool     out_of_combat;             /* 脱战（唯一权威） */
uint16_t team_allowance_left;       /* 队伍 17mm 可兑换数 */
bool     posture_strengthened;      /* 是否强化姿态 */
uint8_t  attack_pose_remain_s;      /* 姿态弱化前剩余秒 ×3 */
uint8_t  defence_pose_remain_s;
uint8_t  move_pose_remain_s;
uint8_t  strengthened_attack_remain_s;   /* 强化姿态剩余秒 ×3 */
uint8_t  strengthened_defence_remain_s;
uint8_t  strengthened_move_remain_s;

/* 0x0301 队内雷达快照（敌方四台，顺序：重装、3 步兵、4 步兵、敌哨兵） */
uint32_t radar_sequence;
struct { /* ×4 */
  uint16_t robot_id;  bool position_known;  bool visible;
  float x;  float y;                        /* 米，official 场地系 */
  bool hp_known;      uint16_t hp;          /* 未知=65535，不是 0 */
  bool buff_known;    uint8_t healing_buff; uint16_t cooling_buff;
  uint8_t defence_buff;  uint8_t neg_defence;  uint16_t attack_buff;
  bool major_known;   uint8_t major_status; /* 0 存活/1 阵亡/2 无敌/3 无敌且弱化 */
} radar[4];
uint16_t enemy_coins_remaining;
uint16_t enemy_coins_cumulative;
bool     enemy_sentry_posture_known;  uint8_t enemy_sentry_posture;
bool     armor_known;  uint16_t armor_x_mm;  uint16_t armor_y_mm;  uint16_t armor_radius_mm;

/* 0x0303 操作手地图指令 */
float    map_target_x;        /* 米；发 ID 时为 0 */
float    map_target_y;
uint8_t  map_target_robot_id; /* 点的敌方 ID；发坐标时为 0 */
uint8_t  map_cmd_keyboard;
uint16_t map_cmd_source;

/* 0x0311 自定义终端数据（60B v1 原样解析） */
uint8_t  cc_version;  uint8_t cc_message_type;  uint16_t cc_sequence;
uint8_t  r_outpost_status;  uint8_t b_outpost_status;   /* 官方 1..4 */
int32_t  r_mechanism_time;  int32_t b_mechanism_time;   /* 秒 */
uint8_t  cc_valid_mask;  uint16_t cc_age_ms;
int16_t  cc_event_id;   int32_t cc_event_param;
```

**扩展后合计约 290B。**

## 5. `fold_state`（电控→桥，1B）

```c
uint8_t fold_state;   /* 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 */
```

## 6. 上行哨兵指令（SentryProtocol 现成，保留 4 条）

| 话题 | 类型 | 固件行为 |
|---|---|---|
| `sentry_buy_bullet_num` | uint16 | SetNeedBullet → 0x0120 发弹量累计值 |
| `sentry_remote_buy_bullet_times` | uint8 | SetBulletRemote → 远程兑换弹量次数 |
| `sentry_remote_buy_hp_times` | uint8 | SetHPRemote（非 0 才发）→ 远程兑换血量次数 |
| `sentry_state` | uint8 | SetSwitchMode：1 进攻(ATTACH)/2 防御(DEFEND)/3 移动(GUERRILLA) |

每条到达即 `SendSentryPack()`。计数单调/+1 规则由裁判服务器校验，**取值合法性由决策层保证**。

## 7. `fold_cmd`（桥→电控，1B）

```c
uint8_t fold_cmd;   /* 0 保持 / 1 折叠 / 2 展开 */
```

---

# 二、ROS2 话题（桥 ↔ 上位机，共 4 条）

| 话题 | 消息类型 | 方向 | 内容 |
|---|---|---|---|
| `/referee/summary` | `rm2027_interfaces/RefereeSummary`（待建） | 桥发布 | 字段名/类型与串口 sentry_ref 载荷**一一对应**（§4 全部字段原样照抄，固件拼写：remain_hp、bullet_17_remain、our_outpose 等；固件位段在 ROS 消息里展开为具名 bool/uint 字段） |
| `/fold_state` | `std_msgs/UInt8` | 桥发布 | 折叠状态，值同 §5 |
| `/ref_tx` | `rm2027_interfaces/SentryCommand`（缩为 4 字段） | 桥订阅 | 见下 |
| `/fold_cmd` | `std_msgs/UInt8` | 桥订阅 | 0/1/2，原样下发 |

**SentryCommand.msg（缩定后）：**

```
uint16 buy_bullet_num           # 兑换发弹量 → sentry_buy_bullet_num
uint8  remote_buy_bullet_times  # 远程兑换弹量次数 → sentry_remote_buy_bullet_times
uint8  remote_buy_hp_times      # 远程兑换血量次数 → sentry_remote_buy_hp_times
uint8  state                    # 姿态 1/2/3 → sentry_state
```

桥收到一条 `/ref_tx` 即把 4 个字段各打包成一帧串口话题发出（无缓存、无重发、无校验）。

---

# 二·五、传输但决策未消费的字段（保留传输，按需取用）

> 原则：不需要的字段不删，决策收到不取即可。下表是按决策代码实际读取核实出的**真·未消费清单**（2026-11-13，对照 ports_adapter 全部 `m->` 读取）。新增消费需求时直接从 summary 取。

| 类别 | 字段 | 说明 |
|---|---|---|
| 比赛元数据 | `game_type`、`sync_time_stamp` | 只用 game_progress / stage_remain_time |
| 本机遥测 | `robot_id`、`robot_level` | 阵营=开局人工配置，robot_id 仅遥测 |
| 保留不用（已定） | `shooter_cooling_value`、`shooter_heat_limit`、`chassis_power_limit`、`power_gimbal/chassis/launcher_output` | 决策不取 |
| 前哨遗留 | `our_outpose` | 上位机以 outpost_r/b_hp（红蓝）为准 |
| 原始 RFID | 除 `own_blood_supply_unoverlapping/overlapping` 外全部 32 位 | 适配层的增益点判定从 field_event 推导，不读原始 RFID 位 |
| 队友位置 | `sentry_pos_res_1..4`（保留位） | 重装/3/4 已消费（mate 位置）；2026 英雄/工程槽位随阵容移除 |
| 本机裁判定位 | `x`、`y`、`angle`（0x0203） | 决策定位走 odom；此独立定位源可作交叉校验，未接 |
| ~~地图指令~~ | — | **已消费并裁剪（v3.7）**：只保留指点坐标 `map_target_x/y`（决策侧操作手覆盖导航目标，超时回落）；点机器人头像/键值/来源三字段已从接口删除 |
| 终端元数据 | `cc_version`、`cc_message_type`、`cc_sequence`、`cc_event_id`、`cc_event_param` | 前哨四态/激活计时/valid_mask/age_ms 已消费；版本与事件未接。**注意：纯映射桥与下位机目前都不做 cc_sequence 去重** |

---

# 三、电控侧改造清单

1. `xrobot.yaml`：SharedTopicClient 发送清单改 `{sentry_ref, fold_state}`；SharedTopic 接收清单改 `{sentry_buy_bullet_num, sentry_remote_buy_bullet_times, sentry_remote_buy_hp_times, sentry_state, fold_cmd}`；移除 `chassis_data/chassis_mode/target_euler/ahrs_quaternion/yawmotor_angle`
2. 扩展 `RobotGameRefereePack`（§4.2），确认 write port 容量
3. 实例化 `SentryProtocol`（4 话题；`sentry_buy_resurrection` 不接）
4. 新增折叠话题 `fold_state`（发布）、`fold_cmd`（订阅执行）
5. 0x020D/0x0003/0x0101/0x0301/0x0303/0x0311 按 §4.2 入 pack

# 四、已删除接口记录（本方案替代）

- 串口：`ref_frame`、`chassis_state`、`ref_tx`(cmd_id+内容段)、`chassis_data`、`chassis_mode`、`target_euler`、`ahrs_quaternion`、`yawmotor_angle`
- ROS2：`/cmd_vel`、`/cmd_spin`、`/move_mode` 订阅；全部裁判 typed 单项话题；`/yawmotor_angle`、`serial/gimbal_joint_state`、`referee/raw`、旧 14 元素 Float64 summary
- 桥内逻辑：裁判帧解析、0x0120 位编码、计数器同步/+1 校验/单调钳位、姿态兜底、2 秒新鲜度门禁、5Hz/3 秒重发、零速看门狗、小陀螺
- SentryProtocol 的 `sentry_buy_resurrection`（阵亡自动确认复活由固件完成）

# 五、变更记录

| 日期 | 版本 | 说明 |
|---|---|---|
| 2026-11-12 | v1.0 | 初版：桥做裁判解析与编码（已废弃删除） |
| 2026-11-12 | v2.0–2.1 | 桥退纯映射；裁判数据合为单话题 |
| 2026-11-13 | v3.0 | 按 new_daohangxiaoche 固件核实：对齐 LibXR 命名与类型 |
| 2026-11-13 | v3.1 | 定稿：并入电控话题文档，本文成为唯一通信事实源 |
| 2026-11-13 | v3.2 | 线格式冻结：整字段布局（referee_pack.hpp 为权威）；补 outpost_r/b_hp、金币；field_event 定为整字段 |
| 2026-11-13 | v3.3 | 删 allowance_42mm/allowance_fortress（哨兵只用 17mm，无 42mm/堡垒弹量），总长 309B |
| 2026-11-13 | v3.4 | 前哨血量定为红蓝定死（outpost_r/b_hp 为准，own/enemy 上位机按阵营换算）；删 enemy_outpose，our_outpose 标记为固件基础段遗留，总长 307B |
| 2026-11-13 | v3.5 | 删除有硬伤的 comm_interface_conflict_analysis.md；our_outpose 注释同步到 .msg；并入"真·未消费字段清单"（发现：地图指令决策侧从未接消费） |
| 2026-11-13 | v3.6 | sentry_pos 按重排为 2027 阵容（重装+3+4+保留×4，修正 mate[0] 槽位映射 bug）；删雷达弹量字段；删除 rm2026_vision_interface 视觉雷达包（雷达唯一来源=sentry_ref 内嵌快照），总长 303B |
| 2026-11-13 | v3.7 | 操作手指点接入决策（0x0303 常驻指令：值变化才算新点击，超时回落常规选点，最高人工权限直发坐标）；接口只留 map_target_x/y，删 map_target_robot_id/map_cmd_keyboard/map_cmd_source，总长 299B |
