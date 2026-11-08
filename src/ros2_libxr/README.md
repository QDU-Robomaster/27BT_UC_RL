# ros2_libxr — STM32 下位机 ↔ ROS 2 转接桥（2027）

把下位机（STM32F407 + 新版 LibXR）按白名单转发的**必要裁判系统原始帧**解析成 ROS 话题，并把上位机要发的帧组好交给下位机。

设计原则只有一条：**所有 2027 协议的位域解释都在上位机做**。
下位机按需搬运原始字节，位域变化由上位机处理；新增命令还需同步电控的转发白名单。

当前正式队内通信契约见[通信外部交接](../../docs/comm_handoff_20261105.md)，LibXR 线格式见[新版 LibXR 对接要求](../../docs/libxr_update_contract_20261104.md)。`0x0301/0x0201` 雷达快照和 `0x0311` 前哨快照的上位机解析、typed ROS 发布与 PTY 测试场景已经实现；电控转发、雷达解调与发送、自定义客户端订阅与发送仍须对应接口组实现并联调。软件路径的验证不代表电控、机构或实车已经闭环。

**本次迁移**：LibXR v1 头16B、LE24长度、LE48时间戳、version=1、固定开销17B；电控须关闭legacy并补齐ref_frame/ref_tx/fold_cmd/chassis_state。附件现有配置不能直接完成联调。Nav2与Odin1独立走ROS 2。

默认只收 `0x0001/0003/0101/0201/0208/0209/020B/020D/0301/0311`。其他既有解码话题仅在启动白名单 `referee_cmd_ids` 显式加入对应命令后发布。电控也须将 `0x0311` 的完整裁判帧按 `ref_frame(bus=1)` 转发；此“图传链路”承载自定义控制字节，不要求传送视频画面。

---

## 1. 编译与运行

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rm2027_interfaces ros2_libxr --symlink-install
source install/setup.bash

ros2 launch ros2_libxr bridge.launch.py port:=/dev/ttyACM0 own_team:=red
# 或
ros2 run ros2_libxr ros2_libxr_node --ros-args -p port:=/dev/ttyACM0 -p own_team:=red
```

开局由操作员显式指定 `own_team:=red` 或 `blue`，与决策节点保持一致。
桥据此选择己方／敌方前哨字段，并确定 `0x0120` 的发送者 ID（7／107）。
裁判 `0x0201.robot_id` 仍原样发布供诊断，但不核实、覆盖或否决人工队色；
缺省、`auto` 和其他值会启动失败，运行期间参数只读，换边需重启。
比赛状态、血量、弹量及兑换计数的时效和规则校验仍保留。

没有硬件也能跑：`scripts/fake_lower_machine.py` 是一个假下位机。

```bash
# 自己起伪终端 + 自动起桥，全链路自测
python3 src/ros2_libxr/scripts/fake_lower_machine.py --own-team red --spawn-bridge --verbose --seconds 30

# 或者手动：先跑假下位机，它会打印 /dev/pts/N，再把桥指过去
python3 src/ros2_libxr/scripts/fake_lower_machine.py --own-team red
ros2 run ros2_libxr ros2_libxr_node --ros-args -p port:=/dev/pts/N -p own_team:=red
```

> ⚠️ 伪终端的编号会被复用。测试时如果发现话题时有时无，先 `pkill -x ros2_libxr_node`
> 清掉上一次残留的节点——两个节点抢同一个 `/dev/pts/N` 会互相偷字节。

---

## 2. 参数（`config/bridge.yaml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `port` | `/dev/ttyACM0` | STM32 USB CDC 设备。多 CDC 时用 `/dev/serial/by-id/...` 更稳 |
| `baud` | `115200` | USB CDC 忽略波特率，保留只为兼容 |
| `own_team` | 空（必须显式填写） | 人工指定 `red`／`blue`，不核对裁判 ID |
| `publish_raw` | `true` | 是否把每个裁判帧发到 `referee/raw` |
| `cmd_vel_topic` | `/cmd_vel` | 底盘速度输入 |
| `move_mode_topic` | `/move_mode` | 底盘模式输入（0-3） |
| `spin_topic` | `/cmd_spin` | 小陀螺目标角速度输入 |
| `fold_cmd_topic` | `/gimbal_fold_cmd` | 折叠指令输入（1 折叠 / 2 展开） |
| `zero_vel_timeout_ms` | `200` | `/cmd_vel` 断流后多久下发零速 |
| `referee_timeout_ms` | `2000` | 必需裁判源过期后停止兼容摘要发布 |
| `outpost_timeout_ms` | `2500` | 终端前哨源年龄上限；同一服务器样本重发不刷新年龄 |
| `summary_rate_hz` | `20.0` | `/referee/summary` 频率 |
| `sentry_cmd_rate_hz` | `5.0` | `0x0120` 重发频率 |
| `sentry_cmd_hold_s` | `3.0` | `0x0120` 保持时间 |

---

## 3. 话题

### 3.1 发布（下位机 → 上位机）

| 话题 | 类型 | 说明 |
|---|---|---|
| `referee/raw` | `RefereeFrame` | 白名单内的原始帧（调试用） |
| `referee/robot_interaction` | `RobotInteraction` | 官方 `0x0301` 头和原始队内负载，仅己方雷达→本方哨兵；保留透明发布 |
| `referee/radar_telemetry` | `RadarTelemetry` | `0x0301` 子码 `0x0201` 的正式 104 B 队内快照，含四个敌方机器人的位置、可见性、HP、弹量、增益及主状态，并含宏观状态、哨兵姿态和装甲区域 |
| `referee/outpost_status` | `OutpostStatus` | `bus=1` 上 `0x0311` 的正式 16 B 队内前哨快照，固定 R/B HP、官方四态控制码、独立有效位、服务器样本序号和源年龄 |
| `referee/game_status` | `GameStatus` | `0x0001` |
| `referee/game_result` | `GameResult` | `0x0002` |
| `referee/robot_hp` | `RobotHP` | `0x0003`（己方/对方视角） |
| `referee/field_event` | `FieldEvent` | `0x0101` |
| `referee/warning` | `RefereeWarning` | `0x0104` |
| `referee/robot_status` | `RobotStatus` | `0x0201` |
| `referee/power_heat` | `PowerHeat` | `0x0202` |
| `referee/robot_pos` | `RobotPosition` | `0x0203` |
| `referee/buff` | `RobotBuff` | `0x0204` |
| `referee/damage` | `RobotDamage` | `0x0206` |
| `referee/projectile_allowance` | `ProjectileAllowance` | `0x0208` |
| `referee/rfid` | `RfidStatus` | `0x0209` |
| `referee/ground_robot_position` | `GroundRobotPosition` | `0x020B` |
| `referee/sentry_info` | `SentryInfo` | `0x020D` |
| `referee/summary` | `Float64MultiArray` | 决策层兼容摘要，14 元素，见 §3.3 |
| `chassis/state` | `ChassisState` | 下位机上报的底盘/机构状态 |
| `/yawmotor_angle` | `Float32` | 云台相对底盘 yaw |
| `/gimbal_fold_state` | `Int32` | 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 |
| `serial/gimbal_joint_state` | `JointState` | 由四元数 + yaw 合成的关节角 |

雷达的 `0x0201` 是 `0x0301.data_cmd_id`，与常规主命令 `0x0201`（本机状态）不同。每帧雷达数据是完整快照，各类 known 位独立；未知 HP 使用 `hp_known=false`、数值占位 `65535`，不能当成 HP=0。坐标从厘米转为米，敌方官方机器人 ID 根据人工 `own_team` 映射；宏观原始位字保持官方 `0x0A04` 的对方视角，装甲区域坐标仍是装甲模块局部毫米坐标。同一 `pipeline_epoch` 下重复或旧序号不发布 typed 消息；epoch 变化启用新的序号空间。数值相同的新广播仍可推进序号，不额外设置雷达来源年龄门禁。

前哨 `OutpostStatus` 保留 `GlobalUnitStatus` 官方 1–4 状态码，不得当成 `0x0101` 的本队 0–2 控制码。桥按首次本地收包时刻加终端报告年龄计算 `source_age_ms`，同序或旧序重发不会让样本变新；年龄未知或超过 `outpost_timeout_ms` 时清除四个有效位。定时发布的消息携带增长后的年龄，消费者仍需计入自己收到消息后的经过时间。16 B v1 没有会话 epoch，客户端应持久化序号；若重启回零被桥视为旧序，需要同步重启桥。

### 3.2 订阅（上位机 → 下位机）

| 话题 | 类型 | 转成 |
|---|---|---|
| `/cmd_vel` | `Twist` | `chassis_data`（12B） |
| `/move_mode` | `Int32` | `chassis_mode`（1B） |
| `/cmd_spin` | `Float32` | `chassis_data.wz`（仅 ROTOR 模式） |
| `/gimbal_fold_cmd` | `UInt8` | `fold_cmd`（1B） |
| `referee/sentry_command` | `SentryCommand` | `ref_tx` = `0x0301` + 子内容 `0x0120` |

### 3.3 `/referee/summary` 的 14 个元素

| 下标 | 含义 | 未知 |
|---:|---|---|
| 0 | `game_progress` | -1 |
| 1 | `hp` | -1 |
| 2 | `hp_max` | -1 |
| 3 | `shots`（17mm 允许发弹量） | -1 |
| 4 | `coins` | -1 |
| 5 | 己方前哨血量 | -1 |
| 6 | 己方前哨阵地控制状态：**0 完全控制 / 1 临时控制 / 2 未控制** | -1 |
| 7 | `[6]` 是否有效 | 0 |
| 8 | `stage_remain_s` | -1 |
| 9 | 源时间戳 ms | -1 |
| 10 | 己方基地血量 | -1 |
| 11 | 己方累计控制度（`0x0003` 偏移 20，**量纲以协议为准，不是百分比**） | -1 |
| 12 | 最旧必需源的年龄 ms；超过 `referee_timeout_ms` 停止发布摘要 | -1 |
| 13 | 敌方前哨血量（按人工队色选择） | -1 |

> ⚠️ `[6]` 在旧版里是 0-100 的"控制度百分比"，2027 协议里没有这个量，只有 3 档状态。
> 用 `[6]` 的地方要一起改。

---

## 4. 代码结构

| 文件 | 作用 |
|---|---|
| `include/ros2_libxr/shared_topic.hpp` + `src/shared_topic.cpp` | SharedTopic 线格式：CRC8/CRC32、组帧、增量自恢复解析器 |
| `include/ros2_libxr/referee_2027.hpp` + `src/referee_2027.cpp` | 裁判帧编解码 + 4 个线结构体（`RefFrameWire` / `RefTxWire` / `ChassisStateWire` / `MoveVecWire` / `QuatWire`） |
| `src/bridge_node.cpp` | 桥节点：串口线程 + 全部 cmd_id 解码 + 上行组帧 |
| `scripts/fake_lower_machine.py` | 假下位机（伪终端），无硬件自测 |
| `test/bridge_integration_test.py` | PTY 场景：基础裁判、`0x0311` 前哨验证/序号/年龄、折叠收发、购买与超时保护 |
| `test/radar_integration_test.py` | PTY 场景：104 B 雷达快照、红蓝 ID、独立 known 位、畸形包与序号/epoch |

编解码已与 LibXR 参考实现做过**逐字节对比**：话题名 CRC32、CRC8、CRC16、整包字节序列全部一致。

---

## 5. 已知限制

1. **常规 `0x0003` 不提供敌方机器人 HP**：它提供己方机器人 HP、双方基地/前哨 HP 和累计控制度等字段。敌方机器人 HP、弹量、增益及宏观信息可由雷达解调官方 `0x0A01–0x0A05` 后，通过正式 `0x0301/0x0201` 快照接入；上位机接收已实现，实际数据仍取决于雷达端和电控转发。
2. **原始帧与真实机构反馈仍依赖电控**：白名单内的裁判帧须校验后完整转发。折叠命令不能合成“折叠完成”；机构传感器须提供真实 `chassis_state.fold_state`。对接要求见[通信外部交接](../../docs/comm_handoff_20261105.md)。
3. **自定义客户端数据源仍需实现**：客户端须订阅官方 `GlobalUnitStatus` 并经 `0x0311` 发出 16 B 快照；仅重发缓存不能生成新服务器样本序号。
4. `0x0301` 上行仍使用 `0x0120` 哨兵自主决策指令；下行保留合法己方雷达 `0x0200..02FF` 封包的透明话题，并额外解码已确定的 `0x0201` 子码。其他私有子码不自动解释为雷达快照。
