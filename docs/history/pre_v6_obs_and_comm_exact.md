> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 维度与通信：最具体的对接信息

> 只写代码里真实存在的。分两部分：**A. 那几个话题到底有什么用**（回答问题），
> **B. 通信与维度的逐字节/逐维信息**。
> 接口现状总览见 `docs/architecture_current.md`。

---

# A. `/referee/summary`、`/chassis/state`、`/yawmotor_angle`、`/gimbal/joint_states` 有什么用

先给结论表，再逐条说。

| 话题 | 发布者 | 谁订阅 | 用途 | 对 RL 观测有用? |
|---|---|---|---|---|
| `/referee/summary` | 桥 | **`sentry_decide` 订阅** | 决策层**唯一的裁判数据入口** | ✅ **间接全用，主通道** |
| `/yawmotor_angle` | 桥 | **`sentry_decide` 订阅** | 云台相对底盘角 | ✅ 观测第 25 维 |
| `/gimbal_fold_state` | 桥 | **`sentry_decide` 订阅** | 折叠机构状态机 | ✅ 观测第 26 维 |
| `/chassis/state` | 桥 | **没人订阅** | 下位机底盘反馈原始值 | ❌ 纯调试 |
| `/gimbal/joint_states` | 桥 | **没人订阅** | 关节角，给 RViz/URDF | ❌ 纯可视化 |

## A.1 `/referee/summary` —— 不是调试用，是主通道

我上一版文档写"给快速调试用"，**这是错的**。实际是：`RosPorts` 订阅 `/referee/summary`
（`Float64MultiArray`），整包写进 `RefereeSnapshot`。桥发布的 13 个裁判话题里，
决策层只用了这一个 —— 因为一个数组比 13 个话题好处理。

12 个元素逐个映射：

| 下标 | 桥填的内容 | 决策层 `RefereeSnapshot` 字段 | 未知 |
|---:|---|---|---|
| 0 | `game_progress` | `game_progress` (0 未开始 / 4 进行中 / 5 结束) | -1 |
| 1 | 当前血量 | `hp` | -1 |
| 2 | 血量上限 | `hp_max` | -1 |
| 3 | 17mm 允许发弹量 | `shots` | -1 |
| 4 | 剩余金币 | `coins` | -1 |
| 5 | 己方前哨血量 | `own_outpost_hp` | -1 |
| 6 | 己方前哨控制状态（0 完全 / 1 临时 / 2 未控制） | `outpost_state` | -1 |
| 7 | `1.0`（表示 [6] 有效） | `outpost_state_valid` | — |
| 8 | 阶段剩余时间 s | `stage_remain_s` | -1 |
| 9 | 本机单调时钟 ms | `source_stamp_ms`（只做对账） | — |
| 10 | 己方基地血量 | （可选，v5 未进观测） | -1 |
| 11 | 己方累计控制度 | （可选，v5 未进观测） | -1 |

注意：`RefereeSnapshot.stamp_ms` 填的是**本机到达时刻**，不是 `[9]`。
`[9]` 只存进 `source_stamp_ms` 做对账 —— 两个时钟基准不同，直接相减会算出天文数字。

**所以 13 个裁判话题里，真正进模型的只有 summary 里这 10 个量。**
其余 12 个话题（`game_status` / `robot_hp` / `field_event` / `sentry_info` / `rfid` …）
目前**没有任何消费者**，是给我调试和以后扩展用的。

## A.2 `/yawmotor_angle` —— 有用，进观测

`RosPorts` 订阅它（`gimbal_angle_topic`），做一件事：

```
gimbal_rel_ = msg.data - cfg_.gimbal_zero_offset    // 单位 rad
```

写进观测第 25 维 `gimbal_relative`。

为什么需要它：决策层要算"敌人相对车头在哪"，但雷达/自瞄给的是**云台系**角度。
云台相对底盘的角就是这两套之间的差。没有它，敌人方向只能按云台系硬算，转不过车体系。

⚠️ 单位风险：代码假设电机角与 `gimbal_zero_offset` 同单位。下位机发的是弧度还是度，
必须由电控确认（`gimbal_zero_offset` 默认值在 `decision.yaml`）。

## A.3 `/gimbal_fold_state` —— 有用，进观测

`RosPorts` 订阅它（`fold_state_topic`，`Int32`），原样存进 `fold_state_`。5 态：

| 值 | 含义 |
|---|---|
| 0 | 未知 |
| 1 | 折叠中 |
| 2 | 已折叠 |
| 3 | 展开中 |
| 4 | 已展开 |

写进观测第 26 维。

为什么是 5 态而不是 0/1：过隧道必须先折叠。只给"折叠/未折叠"两态，
模型分不清"正在折"和"折好了"，就会在机构还没到位时就往隧道里开。
和观测第 100 维 `in_tunnel_gain` 一起构成"可以继续往深处走"的判据。

⚠️ 当前状态：下位机固件里**折叠机构完全没实现**（这是电控侧 P0 缺口），
所以这个值现在恒为 0（未知）。

## A.4 `/chassis/state` —— 没人用

`ChassisState` 下发机底盘反馈（22 字节的上行 `chassis_state` 解出来的）。
决策层不订阅，观测里也没有对应维度。

**留着的意义只有一个**：排查"底盘到底动没动"时可以直接 echo 看。
如果不需要，可以直接从桥里删掉。

## A.5 `/gimbal/joint_states` —— 没人用

`sensor_msgs/JointState`，来自下位机的关节角/云台角。只有 RViz 看模型姿态时用。
决策和 RL 都不碰。

---

# B. 通信逐字节信息

## B.1 三层封装

```
层 3  裁判系统原始帧         SOF + len + seq + CRC8 + cmd_id + data + CRC16
        ↑ 塞进 ref_frame.raw
层 2  SharedTopic 帧         prefix + len + topic_crc32 + ts + CRC8 + payload + CRC8
        ↑ USB CDC
层 1  串口字节流             /dev/ttyACM0
```

## B.2 SharedTopic 帧（18 字节头尾 + payload）

| 偏移 | 长度 | 字段 | 字节序/算法 |
|---:|---:|---|---|
| 0 | 1 | `prefix` = `0x5A` | — |
| 1 | 3 | `payload_len` | **大端** |
| 4 | 4 | `topic_crc32` | **小端**（本机字节序）；poly `0xEDB88320`，init `0xFFFFFFFF`，**无最终取反**（≠ zlib） |
| 8 | 8 | `timestamp_us` | **大端**，微秒 |
| 16 | 1 | `crc8` | 覆盖 `[0,16)`，poly `0x8C`，init `0xFF` |
| 17 | N | `payload` | 见 B.3 / B.5 |
| 17+N | 1 | `crc8` | 覆盖 `[0, 17+N)` |

自测向量（**下面这些是从源码编出来实测的，可直接写单测**）：

```
RefCrc8("123456789")     = 0x0B
RefCrc16("123456789")    = 0x6F91
TopicNameCrc32("ref_frame")       = 0x39CCA6F0
TopicNameCrc32("ahrs_quaternion") = 0xA6351AEA
TopicNameCrc32("yawmotor_angle")  = 0xB66ECCA5
TopicNameCrc32("chassis_state")   = 0xA2AB738A
TopicNameCrc32("chassis_data")    = 0x4149F404
TopicNameCrc32("chassis_mode")    = 0x7B7040CC
TopicNameCrc32("ref_tx")          = 0x35258E05
TopicNameCrc32("fold_cmd")        = 0xA150712C
```

复现命令：

```bash
g++ -std=c++17 -I src/ros2_libxr/include /tmp/crcchk.cpp \
    src/ros2_libxr/src/referee_2027.cpp src/ros2_libxr/src/shared_topic.cpp -o /tmp/crcchk
```

## B.3 下行 SharedTopic payload（STM32 → NUC）

| topic | 长度 | 布局 | topic_crc32 |
|---|---:|---|---|
| `ref_frame` | 136 | `uint8 bus; uint8 seq; uint16 len; uint32 tick_ms; uint8 raw[128]` | `0x39CCA6F0` |
| `ahrs_quaternion` | 16 | `float x, y, z, w`（Eigen coeffs 顺序） | `0xA6351AEA` |
| `yawmotor_angle` | 4 | `float rad` | `0xB66ECCA5` |
| `chassis_state` | 22 | 见 B.6 | `0xA2AB738A` |

`bus`：0 = 常规链路（USART1），1 = 图传链路（USART6）。
`len`：`raw` 里有效字节数（含裁判帧头尾）。
`tick_ms`：下位机收到该帧时的本地毫秒计数。

## B.4 裁判系统原始帧

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 1 | `SOF` = `0xA5` |
| 1 | 2 | `data_length` = **data 的字节数 n**（不含 cmd_id、不含 CRC16），**小端** |
| 3 | 1 | `seq` |
| 4 | 1 | `CRC8`（覆盖 `[0,4)`，poly `0x8C`，init `0xFF`） |
| 5 | 2 | `cmd_id`，**小端** |
| 7 | n | `data`（n = `data_length` 本身） |
| 7+n | 2 | `CRC16`（覆盖 `[0, 7+n)`，poly `0x8408`，init `0xFFFF`，无最终取反），**小端** |

总长 = `n + 9`。

## B.5 上行 SharedTopic payload（NUC → STM32）

| topic | 长度 | 布局 | topic_crc32 |
|---|---:|---|---|
| `chassis_data` | 12 | `float vx; float vy; float wz` | `0x4149F404` |
| `chassis_mode` | 1 | `uint8`：0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW | `0x7B7040CC` |
| `ref_tx` | 136 | **与 `ref_frame` 不同**：`uint16 cmd_id; uint16 len; uint8 bus; uint8 rsv[3]; uint8 data[128]` | `0x35258E05` |
| `fold_cmd` | 1 | `uint8` 折叠指令 | `0xA150712C` |

### `chassis_data.wz` 复用规则

| `chassis_mode` | `wz` 含义 | 来源 |
|---|---|---|
| 2 ROTOR | **小陀螺目标角速度**（rad/s） | `/cmd_spin` |
| 其它 | 底盘 yaw 角速度（rad/s） | `/cmd_vel.angular.z` |

ROTOR 模式下看门狗超时**不清 `wz`**。

`vx` / `vy`：车体系，`vx` 向前、`vy` **向左**（单位 m/s）。

## B.6 `chassis_state`（22 字节，下位机 → NUC）

`ChassisStateWire`，`static_assert(sizeof == 22)`：

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 4 | `float vx` | 车体系 m/s，向前为正 |
| 4 | 4 | `float vy` | 车体系 m/s，**向左为正** |
| 8 | 4 | `float wz` | rad/s |
| 12 | 1 | `uint8 fold_state` | 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 |
| 13 | 1 | `uint8 posture` | 0 未知 / 1 进攻 / 2 防御 / 3 移动 / 4–6 强化姿态 |
| 14 | 2 | `uint16 buffer_energy_j` | J |
| 16 | 2 | `uint16 power_w` | W |
| 18 | 4 | `uint32 tick_ms` | 下位机本地毫秒 |

> 注意 `fold_state` 和 `posture` 都在这一个包里 —— 决策层的 `/gimbal_fold_state`
> 就是桥从这里取 `fold_state` 再单独发的。

## B.7 我们收到的每个 cmd_id 的字节偏移

### `0x0001` 比赛状态（11 字节，1 Hz）

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 1 | `game_type` | 1 RMUL / 2 RMUC / 3 RMUT / 4 RMUA / 5 RMUL-3v3 / 6 RMUL-1v1 |
| 1 | 1 | `game_progress` | 0 未开始 / 1 准备 / 2 自检 / 3 倒计时 / 4 进行中 / 5 结束 |
| 2 | 2 | `stage_remain_time` | s |
| 4 | 8 | `sync_time_stamp` | 服务器 UNIX 时间 us |

### `0x0003` 全局血量（24 字节，**3 Hz**）

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 2 | `ally_1_robot_HP` | 己方重装 |
| 2 | 2 | `reserved` | 保留 |
| 4 | 2 | `ally_3_robot_HP` | 己方 3 号 |
| 6 | 2 | `ally_4_robot_HP` | 己方 4 号 |
| 8 | 2 | `damage_difference` | **int16**，己方总伤害 − 对方总伤害 |
| 10 | 2 | `ally_7_robot_HP` | 己方哨兵（自己） |
| 12 | 2 | `outpost_R_HP` | R 前哨 |
| 14 | 2 | `ally_base_HP` | 己方基地 |
| 16 | 2 | `outpost_B_HP` | B 前哨 |
| 18 | 2 | `enemy_base_HP` | 对方基地 |
| 20 | 2 | `ally_control_degree` | **己方累计控制度** |
| 22 | 2 | `enemy_control_degree` | 对方累计控制度 |

> 敌方机器人血量**这里没有**。2027 协议不在裁判数据里给。

### `0x0101` 场地事件（8 字节，1 Hz）

`event_data`（u32，偏移 0）：

| 位 | 含义 | 取值 |
|---|---|---|
| 0 | 己方补给区激活 | 0 未激活 / 1 己方激活 |
| 1–2 | 己方小能量机关 | 0 未激活 / 1 已激活 / 2 正在激活 |
| 3–4 | 己方大能量机关 | 同上 |
| 5–7 | R 堡垒增益点 | 0 未激活 / 1 己方 / 2 对方 / 3 同时 / 4 非己方控制 |
| 8–10 | B 堡垒增益点 | 同上 |
| 11–13 | R 基地增益点 | 同上 |
| 14–16 | B 基地增益点 | 同上 |
| 17 | 己方占领制高点 | 0/1 |
| 18–19 | 中央高地 R 状态 | 0/1/2 三档 |
| 20–21 | 中央高地 B 状态 | 同上 |
| 22–24 | 前哨增益点 R | 0–4 |
| 25–27 | 前哨增益点 B | 0–4 |
| 28–29 | R 前哨阵地控制状态 | **0 己方完全 / 1 己方临时 / 2 己方未控制** |
| 30–31 | B 前哨阵地控制状态 | 同上 |

`event_data_2`（u32，偏移 4）：基地增益点控制状态、对方飞镖命中时间/目标、RMUL 高地等。

> ⚠️ 前哨控制状态是 **3 档枚举，不是 0–100 百分比**。任何 `control > 50` 的判断都要改。

### `0x0201` 机器人状态（17 字节，10 Hz）

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 1 | `robot_id` | 7 红哨兵 / 107 蓝哨兵 |
| 1 | 1 | `robot_level` | 等级 |
| 2 | 2 | `current_HP` | 当前血量 |
| 4 | 2 | `maximum_HP` | 血量上限 |
| 6 | 2 | `shooter_barrel_cooling_value` | 冷却速率 /s |
| 8 | 2 | `shooter_barrel_heat_limit` | 热量上限 |
| 10 | 2 | `chassis_power_limit` | 底盘功率上限 W |
| 12 | 4 | `bullet_speed_limit` | **float**，射击初速度上限 m/s |
| 16 | 1 | 电源输出 | bit0 gimbal / bit1 chassis / bit2 shooter |

### `0x0202` 功率热量（14 字节，10 Hz）

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 2 | 保留 |
| 2 | 2 | 保留 |
| 4 | 4 | 保留（float） |
| 8 | 2 | `buffer_energy` J |
| 10 | 2 | `shooter_17mm_barrel_heat` |
| 12 | 2 | `shooter_42mm_barrel_heat` |

### `0x0203` 本机位置（12 字节，1 Hz）

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 4 | `x` | m，**字段偏移 0** |
| 4 | 4 | `y` | m |
| 8 | 4 | `angle` | **度**，正北为 0 度（≠ 数学角） |

> 这是裁判系统自带的独立定位源，和 odom 互为交叉校验（观测 29–32 维）。

### `0x0204` 回血增益（7 字节，3 Hz）

回血百分比 + 允许发弹量增益等。**注意：7 字节**，下位机旧结构体是 8 字节会整帧被拒。

### `0x0206` 受击伤害（7 字节）

伤害来源分类。

### `0x0208` 允许发弹量（8 字节，10 Hz）

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 2 | 自身 17mm 允许发弹量 |
| 2 | 2 | 42mm 允许发弹量 |
| 4 | 2 | 剩余金币 |
| 6 | 2 | 堡垒储备允许发弹量 |

### `0x0209` RFID（6 字节，3 Hz）

39 位 RFID 状态位图。2027 新增 18 位隧道增益点（bit22–30 己方、`rfid_2` bit0–8 对方）。

### `0x020B` 己方地面机器人位置（40 字节，1 Hz）

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 4 | 重装 `x`（float, m） |
| 4 | 4 | 重装 `y` |
| 8 | 4 | 保留 |
| 12 | 4 | 保留 |
| 16 | 4 | 3 号 `x` |
| 20 | 4 | 3 号 `y` |
| 24 | 4 | 4 号 `x` |
| 28 | 4 | 4 号 `y` |
| 32 | 4 | 保留 |
| 36 | 4 | 保留 |

**坐标系定义（协议原文）**：

> 场地围挡在**红方补给站附近的交点**为坐标原点，
> 沿场地**长边向蓝方为 X 轴正方向**，沿场地**短边向红方停机坪为 Y 轴正方向**。

⚠️ 这一条和"长边是 y、短边是 x"的说法**相反**。以协议为准，或者明确写出我们的
转换矩阵。这是 RAD-1，仍未关闭。

### `0x020D` 哨兵信息（14 字节，1 Hz）

`u32 sentry_info`（偏移 0）：

| 位 | 含义 |
|---|---|
| 0–10 | 成功兑换的允许发弹量（不含远程兑换），开局 0 |
| 11–14 | 远程兑换允许发弹次数 |
| 15–18 | 远程兑换血量次数 |
| 19 | 当前可确认免费复活 |
| 20 | 当前可兑换立即复活 |
| 21–30 | 兑换立即复活需花费金币 |
| 31 | 保留 |

`u16 sentry_info_2`（偏移 4）：

| 位 | 含义 |
|---|---|
| 0 | **脱战状态**（1 = 脱战） |
| 1–11 | 队伍 17mm 允许发弹量剩余可兑换数 |
| 12–13 | 姿态：1 进攻 / 2 防御 / 3 移动 |
| 14 | 己方能量机关当前可激活 |
| 15 | 当前是否强化姿态 |

`u64 sentry_info_3`（偏移 6）：

| 位 | 含义 |
|---|---|
| 0–7 | 进攻姿态弱化前剩余时长 s |
| 8–15 | 防御姿态剩余 s |
| 16–23 | 移动姿态剩余 s |
| 24–31 | 保留 |
| 32–39 | 强化进攻姿态剩余 s |
| 40–47 | 强化防御姿态剩余 s |
| 48–55 | 强化移动姿态剩余 s |
| 56–63 | 保留 |

## B.8 我们发出的 `0x0301` → 子内容 `0x0120`

`0x0301` data 段布局：

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 2 | `data_cmd_id` = `0x0120` |
| 2 | 2 | `sender_id` |
| 4 | 2 | `receiver_id` = `0x8080` |
| 6 | 4 | `0x0120` 的 4 字节位域 |

`0x0120` 位域：

| 位 | 含义 |
|---|---|
| 0 | 确认复活 |
| 1 | 确认兑换立即复活 |
| 2–12 | 兑换发弹量 |
| 13–16 | 远程兑换发弹次数 |
| 17–20 | 远程兑换血量次数 |
| 21–23 | 姿态（1/2/3 普通，4/5/6 强化） |
| 24 | 能量机关激活确认 |

---

# C. 观测 132 维逐维表

`schema_hash = sentry-obs-v5-132`

## G0 元信息（0–3）

| 下标 | 名称 | 精确来源 | 量纲 | 未知 |
|---:|---|---|---|---|
| 0 | `seq` | 决策层自生成，0–255 循环 | — | — |
| 1 | `stamp_ms` | 决策层单调时钟 | ms | — |
| 2 | `t_match_s` | `/referee/game_status.stage_remain_time` 推算 | s | -1 |
| 3 | `phase` | 决策层阶段机 0 pre / 1 outpost / 2 post / 3 late | — | — |

## G1 自身状态（4–21）

| 下标 | 名称 | 精确来源 | 量纲 | 未知 |
|---:|---|---|---|---|
| 4 | `hp` | `0x0201` 偏移 2 | 点 | -1 |
| 5 | `hp_max` | `0x0201` 偏移 4 | 点 | -1 |
| 6 | `hp_ratio` | 4 ÷ 5 | 0–1 | -1 |
| 7 | `shots` | `0x0208` 偏移 0 | 发 | -1 |
| 8 | `coins` | `0x0208` 偏移 4 | 枚 | -1 |
| 9 | `fortress_allowance` | `0x0208` 偏移 6 | 发 | -1 |
| 10 | `buffer_energy_j` | `0x0202` 偏移 8 | J | -1 |
| 11 | `power_limit_w` | `0x0201` 偏移 10 | W | -1 |
| 12 | `heat_17mm` | `0x0202` 偏移 10 | 热量 | -1 |
| 13 | `heat_limit` | `0x0201` 偏移 8 | 热量 | -1 |
| 14 | `cooling_rate` | `0x0201` 偏移 6 | /s | -1 |
| 15 | `shooter_speed_limit` | `0x0201` 偏移 12（float） | m/s | -1 |
| 16 | `posture` | `0x020D` `sentry_info_2` bit12–13 | 1/2/3 | -1 |
| 17 | `posture_strengthened` | `0x020D` `sentry_info_2` bit15 | 0/1 | -1 |
| 18 | `posture_remain_s` | `0x020D` `sentry_info_3` 对应字节（强化时取 bit32–55） | s | -1 |
| 19 | `out_of_combat` | `0x020D` `sentry_info_2` bit0（**1 = 脱战**） | 0/1 | -1 |
| 20 | `out_of_combat_countdown_s` | **当前无源**（原来取雷达快照，已删） | s | -1 |
| 21 | `alive` | 4 > 0 | 0/1 | -1 |

> 第 13/14/15 维（`heat_limit` / `cooling_rate` / `shooter_speed_limit`）是**每局常量**，
> 对决策没有信息量，只对自瞄有用。可以考虑删掉省 3 维（见 D 节）。

## G2 位姿（22–28）

| 下标 | 名称 | 精确来源 | 量纲 | 未知 |
|---:|---|---|---|---|
| 22 | `pos.x` | `/odom` `pose.pose.position.x` | m | -1 |
| 23 | `pos.y` | `/odom` `pose.pose.position.y` | m | -1 |
| 24 | `chassis_yaw` | `/odom` 四元数解算 | rad | -1 |
| 25 | `gimbal_relative` | `/yawmotor_angle` − `gimbal_zero_offset` | rad | -1 |
| 26 | `fold_state` | `/gimbal_fold_state` | 0–4 | -1 |
| 27 | `region` | `/current_region` | 0–4 | -1 |
| 28 | `nav_running` | `/nav_status` | 0/1 | -1 |

## G3 裁判位置交叉校验（29–32）

| 下标 | 名称 | 精确来源 | 量纲 | 未知 |
|---:|---|---|---|---|
| 29 | `ref_pos_x` | `0x0203` 偏移 0 | m | -1 |
| 30 | `ref_pos_y` | `0x0203` 偏移 4 | m | -1 |
| 31 | `ref_pos_age_s` | 帧到达时刻差 | s | -1 |
| 32 | `ref_pos_diff` | ‖odom − ref_pos‖ | m | -1 |

## G4 比赛与场地（33–41）

| 下标 | 名称 | 精确来源 | 量纲 | 未知 |
|---:|---|---|---|---|
| 33 | `game_progress` | `0x0001` 偏移 1 | 0–5 | -1 |
| 34 | `stage_remain_s` | `0x0001` 偏移 2 | s | -1 |
| 35 | `supply_zone_active` | `0x0101` bit0 | 0/1 | -1 |
| 36 | `small_energy_state` | `0x0101` bit1–2 | 0/1/2 | -1 |
| 37 | `big_energy_state` | `0x0101` bit3–4 | 0/1/2 | -1 |
| 38 | `own_highland_gain` | `0x0101` bit17 | 0/1 | -1 |
| 39 | `damage_difference` | `0x0003` 偏移 8（**int16**） | 点 | -1 |
| 40 | `ally_control_degree` | `0x0003` 偏移 20 | **协议未写单位** | -1 |
| 41 | `enemy_control_degree` | `0x0003` 偏移 22 | 同上 | -1 |

## G5 前哨（42–51，2 × 5）

| 下标 | 名称 | 精确来源 | 量纲 | 未知 |
|---:|---|---|---|---|
| 42 | `outpost[0].owner` | 常量 1（己方） | — | — |
| 43 | `outpost[0].hp` | `0x0003` 偏移 12 或 16（按阵营） | 点 | -1 |
| 44 | `outpost[0].control` | `0x0101` bit28–29 或 bit30–31（按阵营） | 0/1/2 | -1 |
| 45 | `outpost[0].alive` | 43 > 0 | 0/1 | -1 |
| 46 | `outpost[0].known` | 收到 `0x0003` 后为 1 | 0/1 | — |
| 47 | `outpost[1].owner` | 常量 2（对方） | — | — |
| 48 | `outpost[1].hp` | 同上，另一侧 | 点 | -1 |
| 49 | `outpost[1].control` | 同上，另一侧 | 0/1/2 | -1 |
| 50 | `outpost[1].alive` | 48 > 0 | 0/1 | -1 |
| 51 | `outpost[1].known` | 同上 | 0/1 | — |

## G6 队友（52–66，3 × 5）

| 下标 | 机器人 | 来源 |
|---:|---|---|
| 52 | 重装 存在 | `0x020B` 偏移 0/4 有效 |
| 53 | 重装 `alive` | `0x0003` 偏移 0 > 0 |
| 54–55 | 重装 `rel.x` / `rel.y` | `0x020B` 偏移 0/4 → 车体系 |
| 56 | 重装 `lane` | 场地点属性查表 |
| 57–61 | 3 号步兵 | `0x020B` 偏移 16/20 + `0x0003` 偏移 4 |
| 62–66 | 4 号步兵 | `0x020B` 偏移 24/28 + `0x0003` 偏移 6 |

## G7 敌人（67–82，4 × 4）

| 下标 | 名称 | 精确来源 | 未知 |
|---:|---|---|---|
| 67 | `enemy[0].known` | `radar/snapshot.tracks[0]` → **已删，无源** | — |
| 68 | `enemy[0].type` | 常量 1（重装） | — |
| 69–70 | `enemy[0].rel.x/y` | 同上 | -1 |
| 71–74 | `enemy[1]`（3 号） | 同上 | -1 |
| 75–78 | `enemy[2]`（4 号） | 同上 | -1 |
| 79–82 | `enemy[3]`（哨兵） | 同上 | -1 |

> **16 维全部无源**。原设计靠雷达 `RadarInfoToClient`，随解波那套一起删了。

## G8 雷达健康度（83–88）

| 下标 | 名称 | 精确来源 | 未知 |
|---:|---|---|---|
| 83 | `radar_state` | 决策层按 age 判 0 OK / 1 STALE / 2 LOST | 2 |
| 84 | `radar_age_ms` | 雷达帧到达间隔 | -1 |
| 85 | `radar_visible_count` | `tracks[0..3]` 有效数 | -1 |
| 86 | `radar_highlight_mask` | `tracks[0..3].highlight` 4 位 | -1 |
| 87 | `dist_nearest_enemy` | 雷达 ∪ 自瞄最近距离 | -1 |
| 88 | `enemy_encryption_level` | 雷达快照 | -1 |

> 83–86、88 共 **5 维无源**；87 还能靠自瞄顶层填。

## G9 经济与复活（89–96）

| 下标 | 名称 | 精确来源 | 量纲 | 未知 |
|---:|---|---|---|---|
| 89 | `can_free_respawn` | `0x020D` `sentry_info` bit19 | 0/1 | -1 |
| 90 | `can_buy_respawn` | `0x020D` `sentry_info` bit20 | 0/1 | -1 |
| 91 | `respawn_cost_coin` | `0x020D` `sentry_info` bit21–30 | 枚 | -1 |
| 92 | `exchanged_allowance_total` | `0x020D` `sentry_info` bit0–10 | 发 | -1 |
| 93 | `remote_allowance_times` | `0x020D` `sentry_info` bit11–14 | 次 | -1 |
| 94 | `remote_hp_times` | `0x020D` `sentry_info` bit15–18 | 次 | -1 |
| 95 | `team_allowance_exchangeable` | `0x020D` `sentry_info_2` bit1–11 | 发 | -1 |
| 96 | `energy_mechanism_activatable` | `0x020D` `sentry_info_2` bit14 | 0/1 | -1 |

## G10 RFID 与隧道（97–104）

| 下标 | 名称 | 精确来源 | 未知 |
|---:|---|---|---|
| 97 | `supply_zone_rfid` | `0x0209` 己方补给区位 | -1 |
| 98 | `own_tunnel_gain_count` | `0x0209` bit22–30 置位数 | -1 |
| 99 | `enemy_tunnel_gain_count` | `0x0209` `rfid_2` bit0–8 置位数 | -1 |
| 100 | `in_tunnel_gain` | 98 > 0 | -1 |
| 101 | `own_outpost_rfid` | `0x0209` 前哨位（按阵营） | -1 |
| 102 | `own_base_rfid` | `0x0209` 基地位（按阵营） | -1 |
| 103 | `own_fortress_rfid` | `0x0209` 堡垒位（按阵营） | -1 |
| 104 | `own_highland_rfid` | `0x0209` 高地位（按阵营） | -1 |

## G11 自瞄（105–125，1 + 5 × 4）

| 下标 | 名称 | 来源 |
|---:|---|---|
| 105 | `aim_count` | `/sentry/aim_targets[0]`，0–5 |
| 106–109 | `aim[0]`：`tracking, id, distance_m, bearing_body` | `/sentry/aim_targets[1+5i .. 1+5i+3]` |
| 110–113 | `aim[1]` | 同上 |
| 114–117 | `aim[2]` | 同上 |
| 118–121 | `aim[3]` | 同上 |
| 122–125 | `aim[4]` | 同上 |

`bearing_body` 是**公开 B 系**（x 右 / y 前）。转 ROS `base_link`：`x_ros = y_B`，`y_ros = -x_B`。

## G12 战斗推断（126–129）

| 下标 | 名称 | 精确来源 | 未知 |
|---:|---|---|---|
| 126 | `in_combat` | `!out_of_combat`，即 `0x020D` `sentry_info_2` bit0 取反 | 0/1 |
| 127 | `since_hp_drop_s` | 决策层记录 `hp` 最近下降 | s |
| 128 | `since_supply_s` | 决策层记录 `shots` 最近跳增 | s |
| 129 | `supply_ready` | `supply_zone_active == 1` 且 `out_of_combat == 1` | 0/1 |

## G13 击杀（130–131）

| 下标 | 名称 | 精确来源 | 未知 |
|---:|---|---|---|
| 130 | `kill_count` | `radar/snapshot.kills` → **已删，无源** | -1 |
| 131 | `since_kill_s` | 决策层记录跳增 → **无源** | -1 |

## C.1 汇总：无源的维度

| 组 | 维数 | 说明 |
|---|---:|---|
| G7 敌人 | 16 | 雷达删除后无源 |
| G8 雷达健康度 | 5（83–86, 88） | 同上 |
| G13 击杀 | 2 | 同上 |
| G1 第 20 维 | 1 | `out_of_combat_countdown_s` 原取雷达快照 |
| **合计** | **24 / 132** | 现在只能恒填 -1 |

---

# D. 待决

| 编号 | 问题 | 影响 |
|---|---|---|
| D-1 | 敌方信息（位置/血量）从哪来？雷达那套已删 | G7 + G8 共 21 维空着 |
| D-2 | `0x020B` 坐标系：协议写 **x 沿长边**、**y 沿短边**，和"长边 y / 短边 x"相反 | G6 队友位置不能出错，这是 RAD-1 |
| D-3 | G1 的 `heat_limit` / `cooling_rate` / `shooter_speed_limit` 是每局常量，要不要删 | 省 3 维，但自瞄可能要 |
| D-4 | `0x0003` 的 `control_degree` 单位协议没写 | 观测 40/41 维语义 |
| D-5 | 下位机折叠机构未实现，`fold_state` 恒 0 | 观测 26 维 + 过隧道逻辑 |
