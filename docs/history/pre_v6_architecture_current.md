> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 当前架构总览（2026-10-30 实际代码状态）

> 本文只描述**代码里真实存在、能编译、跑过**的东西。
> 凡是"文档写过但代码已删"的，单独在第 6 节列出，不要当成现状。
> 校验方式见第 7 节。

---

## 1. 物理链路

```
         ┌──────────────────┐
         │  裁判系统服务器    │
         └────────┬─────────┘
                  │ 常规链路 USART1（bus 0）  0x0001 / 0x0003 / 0x0101 / 0x0201 / 0x0202
                  │                          0x0203 / 0x0204 / 0x0206 / 0x0208 / 0x0209
                  │                          0x020B / 0x020D
                  │ 图传链路 USART6（bus 1）  0x0310 / 0x0311
                  ▼
         ┌──────────────────┐
         │  下位机 STM32     │  ← 电控维护
         │  只做搬运/校验     │     · 两个串口收到的每一帧，CRC 校验通过就整帧透传
         └────────┬─────────┘     · 不理解任何 2027 版位域
                  │ USB CDC 虚拟串口
                  │ SharedTopic 帧（见 §2）
                  ▼
         ┌──────────────────┐
         │  NUC  ros2_libxr  │  ← 本文档主体
         └────────┬─────────┘
                  │ ROS 2 话题
                  ▼
         ┌──────────────────┐
         │  sentry_decide    │  决策层（BT + RL 接口）
         └──────────────────┘
```

**核心设计**：2027 协议的所有位域解释都在 NUC 上做。下位机只把 CRC 通过的帧原样转发，
所以协议改字段不需要重烧固件。

---

## 2. 接口层：SharedTopic 线格式

一帧 = 18 字节头尾 + payload，总长 `18 + N`：

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 1 | `prefix` | 固定 `0x5A` |
| 1 | 3 | `payload_len` | **大端** |
| 4 | 4 | `topic_crc32` | topic 名的 CRC32，**本机字节序**（小端），poly `0xEDB88320`，init `0xFFFFFFFF`，**无最终取反**（≠ zlib） |
| 8 | 8 | `timestamp_us` | **大端**，微秒 |
| 16 | 1 | `crc8` | 覆盖前 16 字节 |
| 17 | N | `payload` | 见下表 |
| 17+N | 1 | `crc8` | 覆盖 `[0, 17+N)` |

方向约定：LibXR 的 `SharedTopic` 是**接收方**，`SharedTopicClient` 是**发送方**。

### 2.1 下行（STM32 → NUC）

| topic | 长度 | payload 布局 | topic CRC32 |
|---|---|---|---|
| `ref_frame` | 136 | `uint8 bus; uint8 seq; uint16 len; uint32 tick_ms; uint8 raw[128]` | `0x39CCA6F0` |
| `ahrs_quaternion` | 16 | `float w,x,y,z` | `0xA6351AEA` |
| `yawmotor_angle` | 4 | `float rad` | `0xB66ECCA5` |
| `chassis_state` | 22 | 见 `RefChassisStateWire` | `0xA2AB738A` |

`ref_frame.raw` 里是**裁判系统原始帧**，桥自己再算一遍 CRC8/CRC16 并解析：

```
SOF(0xA5) + data_length(uint16 LE) + seq(uint8) + CRC8(uint8)
+ cmd_id(uint16 LE) + data(n) + CRC16(uint16 LE)
```

- CRC8：poly `0x8C`，init `0xFF`，覆盖前 4 字节
- CRC16：poly `0x8408`，init `0xFFFF`，覆盖除最后 2 字节外的全部，无最终取反
- 总长 = `n + 9`

`bus` = 0 常规链路，= 1 图传链路。

### 2.2 上行（NUC → STM32）

| topic | 长度 | payload 布局 | topic CRC32 |
|---|---|---|---|
| `chassis_data` | 12 | `float vx, vy, wz` | `0x4149F404` |
| `chassis_mode` | 1 | `uint8` 0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW | `0x7B7040CC` |
| `ref_tx` | 136 | 同 `ref_frame`，NUC 填好 raw，STM32 原样发到对应串口 | `0x35258E05` |
| `fold_cmd` | 1 | `uint8` 折叠机构指令 | `0xA150712C` |

### 2.3 `chassis_data.wz` 的复用规则（已确认，不要改）

| `chassis_mode` | `wz` 语义 | 来源话题 |
|---|---|---|
| 2 ROTOR | **小陀螺目标角速度** | `/cmd_spin` |
| 其它 | 底盘 yaw 角速度 | `/cmd_vel` 的 `angular.z` |

看门狗超时下发零速时，ROTOR 模式下**不清 `wz`**，否则小陀螺会停。

---

## 3. 桥（`src/ros2_libxr`）发布的话题

### 3.1 裁判数据（13 个，来自 `ref_frame`）

| 话题 | 消息 | 来源 cmd | 协议频率 |
|---|---|---|---|
| `/referee/game_status` | `GameStatus` | `0x0001` | 1 Hz |
| `/referee/game_result` | `GameResult` | `0x0001` 附带 | 1 Hz |
| `/referee/robot_hp` | `RobotHP` | `0x0003` | 3 Hz |
| `/referee/field_event` | `FieldEvent` | `0x0101` | 1 Hz |
| `/referee/warning` | `RefereeWarning` | `0x0104` | 触发 |
| `/referee/robot_status` | `RobotStatus` | `0x0201` | 10 Hz |
| `/referee/power_heat` | `PowerHeat` | `0x0202` | 10 Hz |
| `/referee/robot_pos` | `RobotPosition` | `0x0203` | 1 Hz |
| `/referee/buff` | `RobotBuff` | `0x0204` | 3 Hz |
| `/referee/damage` | `RobotDamage` | `0x0206` | 触发 |
| `/referee/projectile_allowance` | `ProjectileAllowance` | `0x0208` | 10 Hz |
| `/referee/rfid` | `RfidStatus` | `0x0209` | 3 Hz |
| `/referee/ground_robot_position` | `GroundRobotPosition` | `0x020B` | 1 Hz |
| `/referee/sentry_info` | `SentryInfo` | `0x020D` | 1 Hz |
| `/referee/raw` | `RefereeFrame` | 每帧原始数据，调试用 | ≤ 全部 |

### 3.2 其它下行/内部话题

| 话题 | 消息 | 说明 |
|---|---|---|
| `/referee/summary` | `Float64MultiArray`(12) | 20 Hz 汇总，给快速调试用（布局见 §3.3） |
| `/chassis/state` | `ChassisState` | 下位机底盘反馈 |
| `/yawmotor_angle` | `Float32` | 云台 yaw 电机角 |
| `/gimbal_fold_state` | `Int32` | 折叠机构状态 |
| `/gimbal/joint_states` | `JointState` | 关节角 |

### 3.3 `/referee/summary` 数组布局

| 下标 | 内容 | 未知值 |
|---|---|---|
| 0 | `game_progress` | -1 |
| 1 | 当前血量 | -1 |
| 2 | 血量上限 | -1 |
| 3 | 17mm 允许发弹量 | -1 |
| 4 | 剩余金币 | -1 |
| 5 | 己方前哨血量 | -1 |
| 6 | 己方阵地控制状态（0 完全 / 1 临时 / 2 未控制） | -1 |
| 7 | 己方前哨在己方半场标志（1 是） | -1 |
| 8 | 阶段剩余时间 s | -1 |
| 9 | 本机单调时钟 ms | — |
| 10 | 己方基地血量 | -1 |
| 11 | 己方累计控制度 | -1 |

### 3.4 王要订阅的话题（决策层 → 桥）

| 话题 | 消息 | 作用 |
|---|---|---|
| `/cmd_vel` | `Twist` | 底盘速度（`linear.x/linear.y/angular.z`） |
| `/move_mode` | `Int32` | 0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW |
| `/cmd_spin` | `Float32` | ROTOR 模式的小陀螺目标角速度 |
| `/gimbal_fold_cmd` | `UInt8` | 折叠机构指令 |
| `/referee/sentry_command` | `SentryCommand` | 哨兵自主决策指令，桥包装成 `0x0301 + 0x0120` 发出 |

### 3.5 上行裁判指令 `0x0120`（4 字节位域）

| 位 | 含义 |
|---|---|
| 0 | 确认复活 |
| 1 | 确认兑换立即复活 |
| 2–12 | 兑换发弹量 |
| 13–16 | 远程兑换发弹次数 |
| 17–20 | 远程兑换血量次数 |
| 21–23 | 姿态（1/2/3 普通，4/5/6 强化） |
| 24 | 能量机关激活确认 |

包装方式：`0x0301` 的 data 段 = `data_cmd_id(2)=0x0120 + sender_id(2) + receiver_id(2)=0x8080` + 上述 4 字节。

---

## 4. 决策层（`src/sentry_decide`）

### 4.1 分层

```
Ports（抽象接口，行为树只认这个）
  ├─ RosPorts（真实实现，订阅话题）
  ├─ 仿真实现（训练用）
  └─ 其它实现
BT（行为树，负责执行）
RL（输出高层决策：去哪、打谁、买不买）
Guard（安全过滤，最后一道闸门）
```

`Ports` 的约定义务：位姿、裁判快照、敌人/队友列表、导航目标状态、下发速度。
行为树不直接看话题名，所以换数据源不动行为树。

### 4.2 对外 RL 接口（`docs/rl_integration.md`）

```
sentry_decide
  ├─ 发布 /sentry/rl/observation   Float64MultiArray
  ├─ 发布 /sentry/rl/mask          Int32MultiArray
  ├─ 发布 /sentry/rl/schema_hash   String（transient_local，只发一次）
  └─ 订阅 /sentry/rl/decision      Int32MultiArray(13)   ← 模型接这里

模型节点（独立进程）
  ├─ 订阅 obs + mask，校验 schema_hash
  ├─ 推理
  └─ 5 Hz 发 decision
```

500 ms 没有新 decision → 自动落保底。
`schema_hash` 不匹配 → **不发布任何决策**（让车走保底）。

### 4.3 动作头

| 头 | 长度 | 语义 |
|---|---|---|
| nav | `len(points)+1` | 前 N 个对应 `allowed_points`，最后一个是 HOLD |
| tunnel | `len(tunnels)+1` | 最后一个 = 不过洞 |
| target | `len(targets)+2` | 0 NONE / 1..K `allowed_targets` / K+1 FREE_FIRE |
| fire | 1 | sigmoid，>0.5 允许 |

### 4.4 决策 13 个整数

```
[0] target_point   [1] tunnel_id     [2] target_type   [3] target_id
[4] fire_allowed   [5] free_fire     [6] op.type       [7] op.param_a
[8] op.param_b     [9] op.id         [10] obs_seq      [11] buy_ammo
[12] buy_hp
```

`obs_seq` 必须回填，落后超过 2 帧会被丢弃。

### 4.5 决策 ↔ 导航（`docs/decision_nav_iface.md`）

| 方向 | 话题 | 内容 |
|---|---|---|
| 决策 → 导航 | 目标点 | 场地系 (x, y) + 容差 |
| 决策 → 导航 | 取消 | 取消当前目标 |
| 决策 → 导航 | 模式 | 跟随/独立等 |
| 导航 → 决策 | 状态 | `kGoalIdle / kGoalRunning / kGoalSuccess / kGoalFailure` |
| 导航 → 决策 | 位姿 | 场地系 x/y/yaw（来自 odom） |
| 导航 → 决策 | 诊断 | 失败原因 |

> ⚠️ 这 6 个话题名在 `decision.yaml` 里**全部是 `TO_FILL` 占位**，导航侧接口未最终确认（`docs/decision_nav_iface.md` 的 NAV-01..NAV-12 全部仍未关闭）。

---

## 5. RL 观测（v5，132 维）

`schema_hash = sentry-obs-v5-132`。分组：

| 组 | 范围 | 维数 | 内容 |
|---|---|---|---|
| G0 | 0–3 | 4 | 元信息 |
| G1 | 4–21 | 18 | 自身状态 |
| G2 | 22–28 | 7 | 位姿 |
| G3 | 29–32 | 4 | 裁判位置交叉校验 |
| G4 | 33–41 | 9 | 比赛与场地 |
| G5 | 42–51 | 10 | 前哨（2×5） |
| G6 | 52–66 | 15 | 队友（3×5） |
| G7 | 67–82 | 16 | 敌人（4×4） |
| G8 | 83–88 | 6 | 雷达健康度 |
| G9 | 89–96 | 8 | 经济与复活 |
| G10 | 97–104 | 8 | RFID 与隧道 |
| G11 | 105–125 | 21 | 自瞄 |
| G12 | 126–129 | 4 | 战斗推断 |
| G13 | 130–131 | 2 | 击杀 |

**缺失值约定**：所有未知一律 `-1`，**绝不用 0**。0 是有物理意义的值（0 m、0 血量、0 发弹），
填 0 会让模型把"不知道"学成"真的是 0"。

**归一化**：观测里放原始物理量（m / s / 发 / J / W / rad），训练侧用运行均值方差标准化。
只有 `*_ratio` 本身是 0–1 比例。

---

## 6. ⚠️ 文档写过但代码已删 / 已不存在

这一节必须看，否则会按旧文档去对接。

| 项目 | 状态 | 说明 |
|---|---|---|
| `0x0311` 自定义载荷（60 字节） | **代码已删** | 桥不解析图传链路的 `0x0311`，下跌数据里没有雷达/解波内容 |
| `/radar/snapshot`（`RadarSnapshot`） | **已删** | 话题不存在 |
| `/sentry/radar_snapshot`（`SentryRadarSnapshot`） | **无数据源** | 桥不再发布；`sentry_decide` 仍配着订阅 `/sentry/radar_snapshot`，**但没有发布者** |
| `/referee/decrypt_wave`（`DecryptWave`） | **已删** | 话题不存在 |
| 18 个解波相关消息 | **已删** | 只剩裁判协议里那 18 个消息 |
| `docs/ec_iface_spec_2027.md` §6 | **与代码不一致** | 还在写 `0x0311` 的 60 字节布局 |
| `docs/observation_v5.md` G7/G8/G12/G13 | **部分无数据源** | 敌方血量、击杀、雷达健康度依赖解波数据，现在拿不到 |
| `docs/rl_integration.md` §2 | **过时** | 还是 v4 的 118 维表，已被 v5 取代 |

**直接影响**：`sentry_decide` 订阅的 `/sentry/radar_snapshot` 现在没有发布者，
所以 `radar_enemies_` / `radar_mates_` 永远是空，G7 敌人组、G8 雷达健康度、G13 击杀
这几组（共 24 维）现在填不出有效值。

---

## 7. 复现校验

```bash
# 编译（从零）
cd /home/chengdong/27BT-UC
rm -rf build/rm2027_interfaces build/ros2_libxr install/rm2027_interfaces install/ros2_libxr
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rm2027_interfaces ros2_libxr --symlink-install

# 跑仿真下位机 + 桥
pkill -9 -x ros2_libxr_node
source install/setup.bash
python3 -u src/ros2_libxr/scripts/fake_lower_machine.py --spawn-bridge --seconds 30

# 验证接口
ros2 topic list | grep referee
ros2 topic hz /referee/robot_status        # 期望 ~10 Hz
ros2 topic echo /referee/robot_hp --once
ros2 topic echo /referee/sentry_info --once
```

实测结果（2026-10-30）：18 个裁判话题全部出现，`/referee/robot_hp` 有数据，
`ally_1_robot_hp: 204`、`outpost_r_hp: 300`、`ally_base_hp: 5000`、`damage_difference: -35`。

---

## 8. 文件索引

| 路径 | 内容 |
|---|---|
| `src/rm2027_interfaces/msg/*.msg` | 18 个裁判协议消息 |
| `src/ros2_libxr/include/ros2_libxr/shared_topic.hpp` | SharedTopic 线格式、CRC8/CRC32、增量解析器 |
| `src/ros2_libxr/include/ros2_libxr/referee_2027.hpp` | 裁判帧 CRC8/CRC16、解析、组帧、下行 wire 结构 |
| `src/ros2_libxr/src/bridge_node.cpp` | 桥主逻辑 |
| `src/ros2_libxr/config/bridge.yaml` | 桥参数 |
| `src/ros2_libxr/scripts/fake_lower_machine.py` | 仿真下位机（PTY），用于验证 |
| `src/sentry_decide/` | 决策层（BT + Ports + RL 接口） |
| `docs/observation_v5.md` | 观测维度定义（132 维） |
| `docs/rl_integration.md` | RL 接入方式（§2 已过时） |
| `docs/decision_nav_iface.md` | 决策 ↔ 导航接口（NAV-01..12 未关闭） |
| `docs/ec_iface_spec_2027.md` | 给电控的接口规格（§6 已过时） |
