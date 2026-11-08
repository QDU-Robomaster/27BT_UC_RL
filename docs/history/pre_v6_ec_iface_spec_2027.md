> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 2027 赛季 下位机 ↔ 上位机 接口需求（电控侧）

> 依据：《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）》
> 对应上位机实现：`src/ros2_libxr`（转接桥）、`src/rm2027_interfaces`（消息定义）
> 下位机代码基线：`daohangxiaoche`（STM32F407 + LibXR）
> 本文只写"电控要做什么"，所有字段解释都在上位机做。

---

## 0. 结论先行

**电控不需要再解析裁判协议的任何字段。** 只需要做四件事：

| 编号 | 要做的事 | 工作量 | 优先级 |
|---|---|---|---|
| **EC-1** | 两条裁判链路（USART1 常规链路、USART6 图传链路）上收到的**每个 CRC 通过的帧，整帧原样**通过 SharedTopic 话题 `ref_frame` 转发上来 | 约 60 行（比现在删掉的解析代码还少） | P0 |
| **EC-2** | 新增 SharedTopic 话题 `ref_tx`：收到上位机给的 `cmd_id + data`，组帧后按 `bus` 选串口发出 | 约 30 行 | P0 |
| **EC-3** | 把 USART6 从 VT13 遥控器改为**图传链路**（921600 8N1），并新增折叠机构模块（`fold_state` 上报 + `fold_cmd` 执行） | 1 个新模块 | P0 |
| **EC-4** | 新增 SharedTopic 话题 `chassis_state`：上报底盘实际速度、折叠状态、缓冲能量、功率 | 约 20 行 | P1 |

**为什么改成"转发原始帧"**：现在固件把每个 cmd_id 拷贝进自己的结构体，而 2027 协议改了至少 8 个命令的长度/位域（见 §10.2），
结果是 `0x0204`、`0x0209` 这类**整帧被拒**、`0x0003`、`0x0101`、`0x020D` 这类**字段错位**。
改成转发原始帧之后，协议再改（甚至赛季中改）只需要重新编译上位机，**不用重新烧录下位机**，也不需要电控跟着核对位域。

**同时必须清理的历史包袱**（详见 §10.1）：`sentry.yaml` 现在**根本不能构建**（引用了不存在的 `usb_otg_hs_cdc2`、`HostData` 少传参数），
真正在编的是 `User/xrobot.yaml`；`Modules/SentryProtocol` 源码不在仓库里。

---

## 1. 数据链路

### 1.1 三条链路

| 链路 | 物理接口 | 波特率 | 数据来源 | 现在固件 | 2027 目标 |
|---|---|---|---|---|---|
| 常规链路 | 电源管理模块 User 串口 → **USART1** | 115200 8N1 | 裁判系统服务器 | `Referee` 模块逐字段解析 | **只转发帧** |
| 图传链路 | 图传发送端串口 → **USART6** | 921600 8N1 | 图传模块（服务器 / 自定义终端） | USART6 绑给了 VT13 遥控器（且 VT13 从未实例化） | **只转发帧** |
| 雷达无线链路 | 裁判系统信号发射源 | — | 服务器 | `0x0A01~0x0A06` 解析进私有 `Data`，但 `radar_ref` 发布被注释，无出口 | **不做**。雷达数据改从图传链路 `0x0311` 进来 |

> 图传链路是**收发双向**的：`0x0311`（自定义终端 → 机器人）从这里进来，`0x0310`（机器人 → 自定义终端）从这里出去。

### 1.2 数据流

```
                        ┌──────────── 裁判系统服务器 ────────────┐
                        │                                       │
     常规链路 115200     │                       我方自定义客户端（PC）
          │             │                              │  MQTT 192.168.12.1:3333
          ▼             │                              ▼
     电源管理模块 ────────┤                          图传接收端
          │             │                              │
          ▼             │                              ▼
      USART1 ───────────┴─────────────────────── 图传发送端 ──921600──▶ USART6
          │                                                          │
          └──────────────────────┬───────────────────────────────────┘
                                 ▼
                        STM32（只搬字节，不解释）
                                 │  USB CDC（虚拟串口，115200 只是形式）
                                 ▼
                        NUC：ros2_libxr（在这里解析一切）
```

### 1.3 上位机侧的话题（决策层已经在用，不要改）

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/referee/summary` | `std_msgs/Float64MultiArray` | 桥 → 决策 | 12 个元素，见 §11.2 |
| `/yawmotor_angle` | `std_msgs/Float32` | 桥 → 决策 | 云台相对底盘 yaw，单位由电控定（现约定 rad） |
| `/gimbal_fold_state` | `std_msgs/Int32` | 桥 → 决策 | 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 |
| `/gimbal_fold_cmd` | `std_msgs/UInt8` | 决策 → 桥 | 0 保持 / 1 折叠 / 2 展开 |
| `/cmd_vel` | `geometry_msgs/Twist` | 导航 → 桥 | `linear.x` 前、`linear.y` 左、`angular.z` 逆时针 |
| `/move_mode` | `std_msgs/Int32` | 决策 → 桥 | 底盘模式：0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW |
| `/cmd_spin` | `std_msgs/Float32` | 决策 → 桥 | 小陀螺目标角速度，rad/s（只在 ROTOR 模式生效） |

---

## 2. 线格式：SharedTopic（USB CDC）

下位机与上位机之间**不是**裁判协议，而是 LibXR 的 SharedTopic 信封。格式必须逐字节一致。

### 2.1 帧结构

| 偏移 | 长度 | 字段 | 字节序 |
|---|---|---|---|
| 0 | 1 | `prefix = 0x5A` | — |
| 1 | 3 | payload 长度 | **大端** |
| 4 | 4 | `CRC32(话题名, strlen(话题名))` | **小端**（本机字节序） |
| 8 | 8 | 微秒时间戳（下位机开机起算） | **大端** |
| 16 | 1 | CRC8，覆盖 `[0,16)` | — |
| 17 | N | payload = `sizeof(struct)` 的原始内存，**零序列化** | 小端 |
| 17+N | 1 | CRC8，覆盖 `[0, 17+N)`（**包含**头部那个 CRC8 字节） | — |

整帧长度 = **18 + N**。

### 2.2 CRC 参数（照抄 LibXR，不要用别的库）

| 算法 | 多项式 | 初值 | 最终异或 | 备注 |
|---|---|---|---|---|
| CRC8 | `0x31`（反射写法 `0x8C`） | `0xFF` | 无 | 与裁判协议 CRC8 相同 |
| CRC32 | `0xEDB88320` | `0xFFFFFFFF` | **无** | ⚠️ 与标准 zlib CRC32 **不同**（zlib 会再异或一次 `0xFFFFFFFF`） |

自检向量（用来验证你的实现）：
- `CRC8("123456789") = 0x0B`
- `CRC16("123456789") = 0x6F91`（裁判帧用，反射 `0x8408`，初值 `0xFFFF`，无最终异或）
- `CRC32("ahrs_quaternion") = 0xA6351AEA`

### 2.3 常用话题名 CRC32（直接查表，别自己算）

| 话题名 | CRC32 | 方向 |
|---|---|---|
| `ahrs_quaternion` | `0xA6351AEA` | 下位机 → 上位机 |
| `yawmotor_angle` | `0xB66ECCA5` | 下位机 → 上位机 |
| `chassis_state` | `0xA2AB738A` | 下位机 → 上位机（**新**） |
| `ref_frame` | `0x39CCA6F0` | 下位机 → 上位机（**新**） |
| `chassis_data` | `0x4149F404` | 上位机 → 下位机 |
| `chassis_mode` | `0x7B7040CC` | 上位机 → 下位机 |
| `ref_tx` | `0x35258E05` | 上位机 → 下位机（**新**） |
| `fold_cmd` | `0xA150712C` | 上位机 → 下位机（**新**） |
| `sentry_ref` | `0x00D1FD79` | **废弃**，被 `ref_frame` 取代 |
| `sentry_state` | `0x9BF06A25` | **废弃**，被 `chassis_state` 取代 |

### 2.4 方向规则（LibXR 语义）

- `SharedTopic`（服务端）= **接收**，把收到的包写进本地话题 → 用于**上位机 → 下位机**的话题。
- `SharedTopicClient`（客户端）= **发送**，把本地话题发出去 → 用于**下位机 → 上位机**的话题。

所以下位机的 YAML 里：

```yaml
# 下位机 → 上位机：用 SharedTopicClient
- name: client_topic
  type: SharedTopicClient
  uart: usb_otg_fs_cdc        # 见 §10.1，sentry.yaml 里的 usb_otg_hs_cdc2 不存在
  topics: [ahrs_quaternion, yawmotor_angle, chassis_state, ref_frame]

# 上位机 → 下位机：用 SharedTopic
- name: sharetopic
  type: SharedTopic
  uart: usb_otg_fs_cdc
  topics: [chassis_data, chassis_mode, ref_tx, fold_cmd]
```

⚠️ **注意**：`SharedTopic` 的 `buffer_size` 必须 ≥ `18 + 最大 payload + 余量`。
`ref_frame` payload 是 136 字节 → 18+136 = 154，**现有 256 够用，不用改**。
`SharedTopicClient` 的 `slot_count` 从 3 加到 4 即可。

⚠️ 协议无 ACK、无重传、无序号，**payload 长度不匹配会静默丢包**，话题名没注册会 `ASSERT` 死机。
两侧结构体必须逐字节一致——这正是本方案要消灭的耦合点（现在只保留 4 个固定结构体，见 §3）。

---

## 3. 话题与结构体（电控照抄）

以下 4 个下行 + 4 个上行结构体就是全部契约。**全部 `[[gnu::packed]]`，小端。**

```cpp
#include <cstdint>

// ============ 下位机 → 上位机 ============

// 话题 ref_frame：裁判原始帧转发（EC-1）
constexpr size_t kRefRawCap = 128;   // 够放所有下行命令（最长 0x0301 = 118+9 = 127B）
struct [[gnu::packed]] RefFrameWire {
  uint8_t  bus;        // 0 = 常规链路(USART1)  1 = 图传链路(USART6)
  uint8_t  seq;        // 下位机侧递增序号，0-255 回绕，仅用于统计丢帧
  uint16_t len;        // 整帧字节数（9..128），从 SOF 到 CRC16 末尾
  uint32_t tick_ms;    // 下位机本地毫秒计数（收到该帧的时刻）
  uint8_t  raw[kRefRawCap];  // 原始帧：SOF(0xA5) ... CRC16
};                   // sizeof = 136

// 话题 chassis_state：底盘/机构状态（EC-4）
struct [[gnu::packed]] ChassisStateWire {
  float    vx, vy, wz;        // 车体系实际速度：前 m/s、左 m/s、逆时针 rad/s
  uint8_t  fold_state;        // 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开
  uint8_t  posture;           // 0 未知 / 1 进攻 / 2 防御 / 3 移动 / 4 强化进攻 / 5 强化防御 / 6 强化移动
  uint16_t buffer_energy_j;   // 超级电容缓冲能量，J
  uint16_t power_w;           // 当前底盘功率，W
  uint32_t tick_ms;
};                   // sizeof = 22

// 话题 ahrs_quaternion：沿用现有，LibXR::Quaternion<float> 的内存布局就是 (x,y,z,w)
struct [[gnu::packed]] QuatWire { float x, y, z, w; };   // sizeof = 16

// 话题 yawmotor_angle：沿用现有
// payload 就是一个 float（4 字节），云台相对底盘 yaw

// ============ 上位机 → 下位机 ============

// 话题 ref_tx：要求下位机发一帧（EC-2）
struct [[gnu::packed]] RefTxWire {
  uint16_t cmd_id;            // 命令码，例如 0x0301
  uint16_t len;               // data 的有效字节数
  uint8_t  bus;               // 0 = 常规链路  1 = 图传链路
  uint8_t  rsv[3];            // 必须置 0
  uint8_t  data[kRefRawCap];  // 内容数据段（**不含** SOF/长度/seq/CRC8/cmd_id/CRC16）
};                   // sizeof = 136

// 话题 chassis_data：沿用现有（HostData::HostChassisTarget）
struct [[gnu::packed]] MoveVecWire { float vx, vy, wz; };   // sizeof = 12

// 话题 chassis_mode：沿用现有
// payload 就是一个 uint8（1 字节）：0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW

// 话题 fold_cmd：折叠指令
// payload 就是一个 uint8：0 保持 / 1 折叠 / 2 展开
```

### 3.1 `ref_frame` 的转发规则

1. **两条链路都转发**，`bus` 字段区分。
2. **只转发 CRC 通过的帧**。下位机自己算一遍 CRC8（帧头 4 字节）和 CRC16（整帧去尾 2 字节），
   通过的才转发，不通过的直接丢——这样上位机拿到的一定是干净帧。
3. **不要解析、不要过滤 cmd_id**。新增命令、改位域都不需要改下位机。
4. `len > 128` 的帧（理论上只有 `0x0310` 的 300 字节，而它是**上行**，不会收到）直接丢并计数。
5. `seq` 每转发一帧 +1，用于上位机统计丢帧率。
6. `tick_ms` 填下位机本地毫秒计数，上位机用它算"下位机→上位机"这一段延迟。

参考实现（可直接放进 `Referee` 的接收循环里）：

```cpp
// 在 FindHeader() 找到帧头、ParseData() 读完整帧并通过 CRC16 校验之后：
void ForwardFrame(uint8_t bus, const uint8_t* frame, uint16_t len) {
  if (len > sizeof(RefFrameWire::raw)) { ++dropped_; return; }
  RefFrameWire w{};
  w.bus = bus;
  w.seq = fwd_seq_++;
  w.len = len;
  w.tick_ms = LibXR::Timebase::GetMilliseconds();
  LibXR::Memory::FastCopy(w.raw, frame, len);
  ref_frame_topic_.Publish(w);          // SharedTopicClient 上的话题
}
```

### 3.1.1 ⚠️ `chassis_data.wz` 是复用的（重要）

下位机的 `HostChassisTarget` 只有**一个** `wz` 字段，但上位机有两种语义要用它：

| 底盘模式 | `chassis_data.wz` 的含义 |
|---|---|
| 0 RELAX / 1 INDEPENDENT / 3 FOLLOW | 底盘转向角速度，rad/s（来自 `/cmd_vel.angular.z`） |
| 2 ROTOR（小陀螺） | **小陀螺目标自转角速度**，rad/s（来自 `/cmd_spin`） |

桥已经按这个规则做了复用：收到 `/move_mode = 2` 或 `/cmd_spin` 时，把 `/cmd_spin` 的值填进 `wz` 下发；
其他模式下 `wz` 就是 `/cmd_vel.angular.z`。

**请电控确认**：`HostChassisMode = 2 (ROTOR)` 时，下位机是不是把 `chassis_data.wz` 当作小陀螺目标角速度用？
如果下位机期望的是"ROTOR 模式下忽略 `wz`、用自己固定的转速"，请告知，桥改成不下发 `wz`。

### 3.2 `ref_tx` 的组帧规则

上位机给的 `data` 就是内容数据段，下位机负责补帧头帧尾：

```
SOF(0xA5) | data_length = len (2B 小端) | seq (1B) | CRC8 (1B) | cmd_id (2B 小端) | data (len B) | CRC16 (2B 小端)
```

- `data_length` = **data 的字节数**，不含 CRC16（协议表 1-4 原文："数据帧中 data 的长度"）。
- 整帧长度 = `len + 9`。
- CRC8 覆盖前 4 字节；CRC16 覆盖除最后 2 字节以外的全部字节。
- `seq` 用下位机自己的发送序号，递增即可。
- `bus = 1` 时从 USART6 发（图传链路），`bus = 0` 时从 USART1 发。

参考实现：

```cpp
void SendRefTx(const RefTxWire& w) {
  if (w.len > sizeof(w.data) || w.len + 9 > sizeof(tx_buf_)) return;
  uint8_t* p = tx_buf_;
  p[0] = 0xA5;
  p[1] = uint8_t(w.len & 0xFF);
  p[2] = uint8_t(w.len >> 8);
  p[3] = tx_seq_++;
  p[4] = LibXR::CRC8::Calculate(p, 4);
  p[5] = uint8_t(w.cmd_id & 0xFF);
  p[6] = uint8_t(w.cmd_id >> 8);
  LibXR::Memory::FastCopy(&p[7], w.data, w.len);
  const uint16_t crc = LibXR::CRC16::Calculate(p, 7 + w.len);
  p[7 + w.len]     = uint8_t(crc & 0xFF);
  p[8 + w.len]     = uint8_t(crc >> 8);
  auto& uart = (w.bus == 1) ? uart_video_ : uart_referee_;
  uart.Write({p, size_t(w.len) + 9}, tx_op_);
}
```

---

## 4. 折叠机构（EC-3，P0）

**背景**：过隧道需要把云台压低。裁判系统**不提供任何折叠信息**，全靠下位机上报。
现在固件里**完全没有**折叠相关代码，这是决策层"过洞五段流程"的唯一硬阻塞。

### 4.1 下位机要做的

1. 新增折叠执行机构（舵机/推杆/电机，具体由机械定）。
2. 维护一个状态机，通过 `chassis_state.fold_state` 上报：

   | 值 | 含义 |
   |---|---|
   | 0 | 未知（刚上电、机构故障、未标定） |
   | 1 | 折叠中（正在动） |
   | 2 | 已折叠（到位，可以过洞） |
   | 3 | 展开中（正在动） |
   | 4 | 已展开（到位，可以正常作战） |

3. 接收 `fold_cmd`（uint8）：`1` = 折叠，`2` = 展开，`0` = 保持。
4. **必须上报真实状态**，不要收到指令就直接把 `fold_state` 置成目标值——决策层要靠它判断"到位了没有"。
5. 建议加超时保护：指令发出后 N 秒仍未到位 → `fold_state = 0` 并上报故障。

### 4.2 决策层的用法（供参考）

```
折叠指令 → 轮询 /gimbal_fold_state → 变成 2（已折叠）才允许进隧道
                                    → 变成 4（已展开）才允许恢复攻击
```

---

## 5. `0x0120` 哨兵自主决策指令（上行，P0）

这不是一个独立 cmd_id，而是 `0x0301`（机器人交互数据，118 字节）里 `data_cmd_id = 0x0120` 的**子内容**。

### 5.1 内容数据段结构（10 字节）

| 偏移 | 长度 | 字段 | 值 |
|---|---|---|---|
| 0 | 2 | `data_cmd_id` | `0x0120` |
| 2 | 2 | `sender_id` | 本机器人 ID（红哨兵 7 / 蓝哨兵 107） |
| 4 | 2 | `receiver_id` | `0x8080`（裁判系统服务器） |
| 6 | 4 | `sentry_cmd` | 见 §5.2 |

**这 10 个字节全部由上位机组好**，通过 `ref_tx` 发给下位机，下位机只负责加帧头帧尾。
下位机**不需要**知道 `0x0120` 的存在。

### 5.2 `sentry_cmd`（uint32，小端）逐位定义

| 位 | 含义 | 说明 |
|---|---|---|
| 0 | 是否确认复活 | 0 = 确认不复活（即使读条完成）；1 = 确认复活 |
| 1 | 是否确认兑换立即复活 | 1 = 兑换（满足规则时立即消耗金币复活） |
| 2-12 | 将要兑换的允许发弹量**累计值** | 开局 0，**必须单调递增** |
| 13-16 | 远程兑换发弹量的请求次数 | 开局 0，**每次只能 +1** |
| 17-20 | 远程兑换血量的请求次数 | 开局 0，**每次只能 +1** |
| 21-23 | 姿态 | 1 进攻 / 2 防御 / 3 移动 / 4 强化进攻 / 5 强化防御 / 6 强化移动，默认 3 |
| 24 | 是否确认让能量机关进入正在激活状态 | 1 = 确认，默认 0 |
| 25-31 | 保留位 | 置 0 |

⚠️ **单调递增是硬要求**：服务器会把"变小"的请求判为非法。
上位机桥已经做了钳位（只增不减），电控不需要管。

⚠️ 服务器**按从低位到高位依次处理**这些指令，直到全部成功或不能处理为止。
例：金币为 0 时同时请求"确认复活 + 兑换立即复活 + 兑换 100 发弹量"，服务器会因金币不足而**忽略后续所有指令**，
等下一组指令。所以上位机每次只发一个意图，不要打包多个。

### 5.3 相关回读（下行 `0x020D`，见附录 B.4）

上位机靠 `0x020D` 判断指令是否生效：`exchanged_projectile_allowance`、`remote_allowance_exchange_times`、
`remote_hp_exchange_times`、`can_free_respawn`、`can_buy_respawn`、`respawn_cost_coin`。

---

## 6. `0x0311` 自定义控制数据 + 自定义客户端（P0）

### 6.1 链路

```
雷达 ──▶ 裁判系统服务器 ──MQTT/protobuf──▶ 我方自定义客户端(PC) ──▶ 打包 0x0311 ──▶ 图传发送端
                                                                          │
                                                                    921600 串口
                                                                          ▼
                                                                       USART6
                                                                          │
                                                                     ref_frame(bus=1)
                                                                          ▼
                                                                        NUC
```

- 协议只规定 `0x0311` 的 data 段是 **60 字节**、频率上限 75 Hz，**内容由本队自定义**。
- 自定义客户端从服务器订阅 `RadarInfoToClient` 拿到雷达数据（`repeated uint32`，每台机器人 3 个 uint32：
  `x(cm)`, `y(cm)`, `is_high_light`；顺序是**对方 1/3/4/7 号，己方 1/3/4/7 号**，共 8 台 × 3 = 24 个 uint32）。
- 自定义客户端把雷达数据按 §6.2 打包成 60 字节，通过图传链路发给机器人。

### 6.2 `0x0311` 载荷布局（本队约定 v1，60 字节）

| 偏移 | 长度 | 字段 | 说明 |
|---|---|---|---|
| 0 | 1 | `version` | `0x01` |
| 1 | 1 | `flags` | bit0 `RADAR_OK`，bit1 `HIGHLIGHT_VALID`，bit2 `COMBAT_VALID`，bit3 `KILLS_VALID` |
| 2 | 1 | `seq` | 自定义客户端侧递增序号 |
| 3 | 1 | `valid_mask` | bit i = 槽位 i 的位置有效 |
| 4 | 16 | `int16 pos_x_cm[8]` | 槽位 i 在 `4 + 2i` |
| 20 | 16 | `int16 pos_y_cm[8]` | 槽位 i 在 `20 + 2i` |
| 36 | 2 | `uint16 highlight_bits` | 每槽位 2 bit：0 否 / 1 是 / 2 是但定位模块离线 |
| 38 | 2 | `uint16 age_ms` | 数据在自定义客户端内的年龄 |
| 40 | 1 | `uint8 kills` | 累计击杀，`0xFF` = 未知 |
| 41 | 1 | `uint8 out_of_combat` | 0 未知 / 1 脱战 / 2 战斗中 |
| 42 | 2 | `uint16 out_of_combat_countdown_ms` | `0xFFFF` = 未知 |
| 44 | 1 | `uint8 enemy_encryption_level` | `0xFF` = 未知 |
| 45 | 15 | `reserved[15]` | 必须置 0 |

槽位顺序（与 `RadarInfoToClient` 一致）：

| 槽位 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| 对象 | 对方重装 | 对方 3 号 | 对方 4 号 | 对方哨兵 | 己方重装 | 己方 3 号 | 己方 4 号 | 己方哨兵 |

### 6.3 ⚠️ 待确认（必须由雷达组/自定义客户端组给出，不要猜）

| 编号 | 问题 | 影响 |
|---|---|---|
| **RAD-1** | `RadarInfoToClient` 里 x/y 是 **uint32 cm**，说明雷达坐标系里没有负值。原点在哪？x/y 轴分别指向哪？ | 不确认就无法把雷达坐标转成场地坐标，决策层拿不到敌人位置 |
| **RAD-2** | `is_high_light = 2`（是，但定位模块离线）时，位置字段还有效吗？ | 决定 `valid_mask` 怎么填 |
| **RAD-3** | 雷达数据本身延迟多少？`age_ms` 从哪一刻开始算？ | 决定决策层的新鲜度阈值 |
| **RAD-4** | 自定义客户端能否直接跑在 NUC 上（NUC 能否访问 `192.168.12.1:3333`）？ | 如果能，可以跳过 60 字节限制，直接订阅全部 protobuf 话题（含 `Event`、`RobotDynamicStatus`、`GlobalLogisticsStatus`），信息量大得多 |

> **建议**：先按 §6.2 走通链路，同时并行验证 RAD-4。如果 NUC 能直连 MQTT，后续可以升级成"自定义客户端跑在 NUC 上"，
> 那样连 `0x0311` 都不需要，`ros2_libxr` 直接订阅 MQTT。

### 6.4 电控要做的

- 把 USART6 从 VT13 改成图传链路（921600 8N1），`Referee` 模块的接收循环挂上去。
- **不需要**解析 `0x0311` 的内容，按 §3.1 原样转发即可。

---

## 7. 必须清理/修改的旧代码

### 7.1 阻塞项（不修就跑不起来）

| 编号 | 问题 | 处理 |
|---|---|---|
| **BLK-1** | `User/RobotConfig/sentry.yaml` 引用 `usb_otg_hs_cdc2`，但 `app_main.cpp` 只注册了 `usb_otg_fs_cdc` / `usb_otg_hs_cdc` | 统一到 `usb_otg_fs_cdc`（或注册 `usb_otg_hs_cdc2`） |
| **BLK-2** | `sentry.yaml` 里 `HostData` 少传 `host_chassis_mode_topic_name`（构造函数无默认值） | 补上参数 |
| **BLK-3** | `Modules/modules.yaml` 声明了 `qdu-future/SentryProtocol`，但 `Modules/SentryProtocol/` 源码不在仓库（CI 从 registry 拉） | 确认 CI 能拉到；否则 `sentry_state` 等 5 个话题无法核对 |
| **BLK-4** | `User/xrobot.yaml` 才是真正在编的配置，`User/xrobot_main.hpp` 已过期（含 yaml 里没有的 `SimReferee`） | 二选一：要么统一到 `sentry.yaml`，要么把新话题加进 `xrobot.yaml` |
| **BLK-5** | `VT13` 模块从未实例化，且 UART 名硬编码为 `uart_ext_controller`（= USART6） | 既然 USART6 改作图传链路后删除或明确禁用 VT13 |

### 7.2 2027 协议长度/位域不匹配（改成转发原始帧后**自动消失**，但列出来供核对）

固件 `COPY_PAYLOAD` 的判定是 `if (PAYLOAD_LEN < sizeof(dst)) return false;`，
所以**固件结构体比协议大 → 整帧被拒**；**比协议小 → 只拷贝前若干字节，字段错位**。

| cmd_id | 2027 协议长度 | 固件结构体 | 后果 |
|---|---|---|---|
| `0x0003` | 24 | `RobotHP` 16 | 只拷前 16 字节；且 2027 是"己方/对方"视角、偏移 8 是 `damage_difference`，**全部错位** |
| `0x0101` | 8 | `FieldEvents` 4 | 只拿到 `event_data`，`event_data_2` 全丢 |
| `0x0201` | 17 | `RobotStatus` 13 | 电源输出位错位；`bullet_speed_limit`(float) 缺失 |
| `0x0202` | 14 | `PowerHeat` 14 ✓ | 长度对，但 2027 前 8 字节是保留位，固件按 2026 从偏移 0 取 → **数值全错** |
| `0x0204` | 7 | `RobotBuff` 8 | **整帧被拒**（增益数据永远收不到） |
| `0x0206` | 7 | `RobotDamage` 1 | 只拿到 1 字节 |
| `0x0209` | 6 | `RFID` 5 | **整帧被拒**（RFID 永远为 0，且该轮 `sentry_ref` 不发） |
| `0x020D` | 14 | `SentryInfo` 5 | 姿态位错位；`sentry_info_2/3` 全丢 |
| `0x0303` | 12 | `ClientMap` 12 | `cmd_source` 是 `uint8`，2027 是 `uint16` → 后续字段错位 |
| `0x0311` | 60 | **未定义** | `default: return false`，图传链路的雷达数据完全收不到 |
| `0x0A03` | 10 | `RadarEnemyBullet` 12 | **整帧被拒**（雷达无线链路，本方案不用） |

### 7.3 建议删除的代码（可选，但推荐）

改成转发原始帧后，`Referee.hpp` 里这些都可以删掉，能少 800+ 行：

- `CommandID` 枚举里的 `0x0001~0x0311` 全部结构体（`GameStatus`/`GameResult`/`RobotHP`/.../`ClientMap`）
- `ParseData()` 里那个 300 行的 `switch (CMD_ID)` 分发
- `Publish()` 里 `sentry_ref` 的打包逻辑
- `SendSentryPack` / `SendSentryDecision` / `SendRadarDecision` / `SetNeedBullet` 等**全部 0 调用者**的 API

**保留**：`FindHeader()`、`ParseData()` 的读帧+CRC 校验部分、`SendFrame()`、`SendStudentCmd()`（UI 绘制还在用 `0x0100/0x0101~0x0104/0x0110`）。

---

## 8. 验收清单

按顺序做，每步都有明确的通过标准。

| 步骤 | 操作 | 通过标准 |
|---|---|---|
| 1 | 下位机上电，上位机跑 `ros2 launch ros2_libxr bridge.launch.py` | 串口连上，无坏帧告警 |
| 2 | `ros2 topic hz /referee/raw` | 稳定 ≥ 40 Hz，`cmd_id` 覆盖 `0x0001/0x0003/0x0101/0x0201/0x0202/0x0208/0x0209/0x020B/0x020D` |
| 3 | `ros2 topic echo /referee/robot_hp` | `ally_7_robot_hp` = 自己血量；`outpost_r_hp`/`outpost_b_hp` 与裁判系统显示一致 |
| 4 | `ros2 topic echo /referee/field_event` | `outpost_r_control` / `outpost_b_control` 随战况变化（0/1/2） |
| 5 | `ros2 topic echo /referee/rfid` | 手推车压增益点 RFID 卡，对应 bool 变 true（**现在永远是 false，这就是 `0x0209` 被拒的证据**） |
| 6 | `ros2 topic echo /referee/power_heat` | `buffer_energy` 与实际缓冲能量一致（**现在读的是保留位，恒为 0**） |
| 7 | `ros2 topic echo /referee/sentry_info` | `posture` 与选手端显示一致；`out_of_combat` 在脱战时为 true |
| 8 | 手动 `ros2 topic pub /gimbal_fold_cmd std_msgs/UInt8 "{data: 1}"` | 机构动作，`/gimbal_fold_state` 依次变成 1 → 2 |
| 9 | `ros2 topic pub /referee/sentry_command ...`（确认复活） | 选手端/服务器显示复活确认生效 |
| 10 | 自定义客户端发一帧 `0x0311` | `ros2 topic echo /radar/snapshot` 有数据，`tracks[i].position_valid` 正确 |
| 11 | `ros2 topic echo /referee/summary` | 12 个元素，`[1]` 血量、`[3]` 发弹量、`[4]` 金币随比赛变化 |

### 8.1 上位机侧已自测通过（用假下位机，无需硬件）

`src/ros2_libxr/scripts/fake_lower_machine.py` 会造一个伪终端冒充 STM32，
按协议真实频率灌帧并回读下位机方向的话题。实测结果：

| 话题 | 实测频率 | 协议频率 |
|---|---|---|
| `referee/raw` | 49.2 Hz | 各命令之和 |
| `referee/robot_status` | 9.8 Hz | 10 Hz |
| `referee/robot_hp` | 3.0 Hz | 3 Hz |
| `referee/power_heat` | 9.8 Hz | 10 Hz |
| `referee/rfid` | 3.0 Hz | 3 Hz |
| `referee/sentry_info` | 1.0 Hz | 1 Hz |
| `referee/robot_pos` | 1.0 Hz | 1 Hz |
| `referee/field_event` | 1.0 Hz | 1 Hz |
| `referee/ground_robot_position` | 1.0 Hz | 1 Hz |
| `radar/snapshot` | 9.8 Hz | 自定义 |
| `chassis/state` | 19.6 Hz | 自定义 |
| `/yawmotor_angle` | 98.2 Hz | 自定义 |
| `/referee/summary` | 20.0 Hz | 配置 |

下位机方向（桥 → 假下位机）也逐条核对过：

| 输入 | 下位机收到 | 校验 |
|---|---|---|
| `/cmd_vel` (0.5, 0.1, 0.2) | `chassis_data` vx=0.50 vy=0.10 wz=0.20 | ✅ |
| `/move_mode` = 2 | `chassis_mode` = 2 | ✅ |
| `/cmd_spin` = 6.28（ROTOR 模式） | `chassis_data` wz=6.28 | ✅ |
| `/gimbal_fold_cmd` = 2 | `fold_cmd` = 2 | ✅ |
| `referee/sentry_command` | `ref_tx` cmd=0x0301 len=10 bus=0，子内容 `0x0120` 位域逐位核对 | ✅ |

命令跑法：

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 src/ros2_libxr/scripts/fake_lower_machine.py --spawn-bridge --verbose --seconds 30
```

> 编解码另外与 LibXR 参考实现做过逐字节对比：话题名 CRC32、CRC8、CRC16、
> 整包字节序列（`ahrs_quaternion` 样例）全部一致。

---

## 9. 未确定项（TO_FILL）

**这些必须由对应负责人给出，不要用默认值糊过去。**

| 编号 | 待确认 | 负责人 | 阻塞什么 |
|---|---|---|---|
| TO_FILL-1 | `yawmotor_angle` 的单位（rad 还是 deg）与零位偏置 | 电控 | 决策层云台角 |
| TO_FILL-2 | 折叠机构的行程时间、到位判据、故障码 | 机械 + 电控 | 过隧道流程 |
| TO_FILL-3 | `chassis_state.vx/vy/wz` 的坐标系与正方向约定 | 电控 | 动作确认 |
| TO_FILL-4 | 雷达坐标系原点与轴方向（RAD-1） | 雷达组 | 敌人位置 |
| TO_FILL-5 | `0x0003` 的"累计控制度"量纲（协议未写单位） | 规则组 | 控制度相关决策 |
| TO_FILL-6 | NUC 能否直连 `192.168.12.1:3333`（RAD-4） | 软件组 | 是否升级到 MQTT 直连 |
| TO_FILL-7 | `0x0310`（机器人 → 自定义终端，300B）是否需要 | 决策组 | 是否要单独开一条大 payload 通道 |
| TO_FILL-8 | 图传链路 USART6 的 DMA/中断缓冲是否够（921600，峰值 ~75 Hz × 69B） | 电控 | 丢帧率 |

---

## 附录 A：2027 命令码总表

| cmd_id | data 长度 | 说明 | 方向 | 链路 | 频率 |
|---|---|---|---|---|---|
| `0x0001` | 11 | 比赛状态 | 服务器 → 全体 | 常规 | 1 Hz |
| `0x0002` | 1 | 比赛结果 | 服务器 → 全体 | 常规 | 触发 |
| `0x0003` | 24 | 机器人血量 | 服务器 → 全体 | 常规 | 3 Hz |
| `0x0101` | 8 | 场地事件 | 服务器 → 己方全体 | 常规 | 1 Hz |
| `0x0104` | 3 | 裁判警告 | 服务器 → 被判罚方 | 常规 | 触发 / 1 Hz |
| `0x0105` | 3 | 飞镖发射相关 | 服务器 → 己方全体 | 常规 | 1 Hz |
| `0x0201` | 17 | 机器人性能体系 | 主控 → 对应机器人 | 常规 | 10 Hz |
| `0x0202` | 14 | 缓冲能量与射击热量 | 主控 → 对应机器人 | 常规 | 10 Hz |
| `0x0203` | 12 | 机器人位置 | 主控 → 对应机器人 | 常规 | 1 Hz |
| `0x0204` | 7 | 机器人增益 | 服务器 → 对应机器人 | 常规 | 3 Hz |
| `0x0206` | 7 | 伤害状态 | 主控 → 对应机器人 | 常规 | 触发 |
| `0x0207` | 7 | 实时射击 | 主控 → 对应机器人 | 常规 | 触发 |
| `0x0208` | 8 | 允许发弹量与金币 | 服务器 → 己方重装/步兵/哨兵 | 常规 | 10 Hz |
| `0x0209` | 6 | RFID 模块状态 | 服务器 → 己方带 RFID 机器人 | 常规 | 3 Hz |
| `0x020A` | 6 | 飞镖选手端指令 | 服务器 → 己方飞镖 | 常规 | 3 Hz |
| `0x020B` | 40 | 地面机器人位置 | 服务器 → 己方哨兵 | 常规 | 1 Hz |
| `0x020C` | 2 | 雷达标记进度 | 服务器 → 己方雷达 | 常规 | 1 Hz |
| `0x020D` | 14 | 哨兵自主决策信息同步 | 服务器 → 己方哨兵 | 常规 | 1 Hz |
| `0x020E` | 8 | 雷达自主决策信息同步 | 服务器 → 己方雷达 | 常规 | 1 Hz |
| `0x0301` | 118 | 机器人交互数据 | 双向 | 常规 | ≤30 Hz |
| `0x0303` | 12 | 选手端小地图交互 | 选手端 → 机器人 | 常规 | 触发 |
| `0x0305` | 48 | 小地图接收雷达数据 | 雷达 → 服务器 → 选手端 | 常规 | ≤5 Hz |
| `0x0307` | 105 | 小地图接收路径数据 | 机器人 → 选手端 | 常规 | ≤1 Hz |
| `0x0308` | 34 | 小地图接收机器人数据 | 己方机器人 → 选手端 | 常规 | ≤3 Hz |
| `0x0310` | 300 | 机器人 → 自定义终端 | 机器人 → 图传 → 自定义终端 | 图传 | ≤50 Hz |
| `0x0311` | 60 | 自定义终端 → 机器人 | 自定义终端 → 图传 → 机器人 | 图传 | ≤75 Hz |
| `0x0A01` | 24 | 对方机器人位置 | 信号源 → 雷达 | 雷达无线 | 10 Hz |
| `0x0A02` | 12 | 对方机器人血量 | 信号源 → 雷达 | 雷达无线 | 10 Hz |
| `0x0A03` | 10 | 对方剩余发弹量 | 信号源 → 雷达 | 雷达无线 | 10 Hz |
| `0x0A04` | 12 | 对方宏观状态 | 信号源 → 雷达 | 雷达无线 | 10 Hz |
| `0x0A05` | 47 | 对方各机器人增益 | 信号源 → 雷达 | 雷达无线 | 10 Hz |
| `0x0A06` | 6 | 对方干扰波密钥 | 信号源 → 雷达 | 雷达无线 | 10 Hz |

`0x0301` 的子内容（`data_cmd_id`）：

| 子 ID | 长度 | 说明 | 方向 |
|---|---|---|---|
| `0x0100` | 118 | 机器人间通信 | 双向 |
| `0x0101` | 15 | 选手端删除图层 | 机器人 → 选手端 |
| `0x0102` | 30 | 选手端绘制一个图层 | 机器人 → 选手端 |
| `0x0103` | 15 | 选手端绘制两个图层 | 机器人 → 选手端 |
| `0x0104` | 15 | 选手端绘制五个图层 | 机器人 → 选手端 |
| `0x0110` | 15 | 选手端绘制字符 | 机器人 → 选手端 |
| `0x0120` | 4 | **哨兵自主决策指令** | 机器人 → 服务器 |
| `0x0121` | 13 | 雷达自主决策指令 | 雷达 → 服务器 |
| `0x0279` | 4 | 哨兵自主决策指令（旧） | — |

---

## 附录 B：关键位域速查

### B.1 `0x0003` 机器人血量（24 字节，**己方/对方视角**）

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0 | u16 | 己方 1 号重装血量 |
| 2 | u16 | 保留位 |
| 4 | u16 | 己方 3 号步兵血量 |
| 6 | u16 | 己方 4 号步兵血量 |
| 8 | i16 | 己方全队总伤害与对方之差 |
| 10 | u16 | 己方 7 号哨兵血量 |
| 12 | u16 | R 前哨血量 |
| 14 | u16 | 己方基地血量 |
| 16 | u16 | B 前哨血量 |
| 18 | u16 | 对方基地血量 |
| 20 | u16 | 己方累计控制度 |
| 22 | u16 | 对方累计控制度 |

### B.2 `0x0101` 场地事件（8 字节）

`event_data`（u32，偏移 0）：

| 位 | 含义 | 取值 |
|---|---|---|
| 0 | 己方补给区激活 | 0 未激活 / 1 己方激活 |
| 1-2 | 己方小能量机关 | 0 未激活 / 1 已激活 / 2 正在激活 |
| 3-4 | 己方大能量机关 | 同上 |
| 5-7 | R 堡垒增益点 | 0 未激活 / 1 己方 / 2 对方 / 3 双方 / **4 = 己方未控制该阵地** |
| 8-10 | B 堡垒增益点 | 同上 |
| 11-13 | R 基地增益点 | 同上 |
| 14-16 | B 基地增益点 | 同上 |
| 17 | 己方制高点增益点 | 0 / 1 |
| 18-19 | R 中央高地增益点 | 0 / 1 己方 / 2 对方 / **3 = 己方未控制** |
| 20-21 | B 中央高地增益点 | 同上 |
| 22-24 | R 前哨增益点 | 0 / 1 / 2 / 3 / **4 = 己方未控制** |
| 25-27 | B 前哨增益点 | 同上 |
| **28-29** | **R 前哨阵地控制状态** | **0 己方完全控制 / 1 己方临时控制 / 2 己方未控制** |
| **30-31** | **B 前哨阵地控制状态** | 同上 |

`event_data_2`（u32，偏移 4）：

| 位 | 含义 | 取值 |
|---|---|---|
| 0-1 | R 基地阵地控制状态 | 0 完全 / 1 临时 / 2 未控制 |
| 2-3 | B 基地阵地控制状态 | 同上 |
| 4-12 | 对方飞镖最后一次击中己方前哨/基地的时间 | 秒，0-420 |
| 13-15 | 对方飞镖最后击中目标 | 0 默认 / 1 R 前哨 / 2 基地固定 / 3 基地随机固定 / 4 基地随机移动 / 5 基地末端移动 / 6 B 前哨 |
| 16-17 | R 高地控制区激活（仅 RMUL） | 0 / 1 / 2 / 3 |
| 18-19 | R 高地控制区控制（仅 RMUL） | 0 中立 / 1 己方 / 2 对方 |
| 20-21 | B 高地控制区激活 | 同上 |
| 22-23 | B 高地控制区控制 | 同上 |
| 24-25 | 中央控制区激活 | 同上 |
| 26-27 | 中央控制区控制 | 同上 |

> ⚠️ **前哨"控制状态"只有 3 档，不是 0~100 的控制度**。决策层原来的 `Outpost::control`（0-100）语义要改。

### B.3 `0x0209` RFID（6 字节 = `rfid_status` u32 + `rfid_status_2` u16，共 39 位）

`rfid_status`：

| 位 | 增益点 | 位 | 增益点 |
|---|---|---|---|
| 0 | 己方补给区 | 16 | 对方地形跨越（中央高地下方） |
| 1 | 己方装配区 | 17 | 对方地形跨越（中央高地上方） |
| 2 | R 基地 | 18 | 己方地形跨越（公路下方） |
| 3 | B 基地 | 19 | 己方地形跨越（公路上方） |
| 4 | R 堡垒 | 20 | 对方地形跨越（公路下方） |
| 5 | B 堡垒 | 21 | 对方地形跨越（公路上方） |
| 6 | R 中央高地 | 22-24 | 己方隧道（靠近己方公路一侧 下/中/上） |
| 7 | B 中央高地 | 25-27 | 隧道（靠近中央高地，靠近己方梯形高地 低/中/高） |
| 8 | R 前哨 | 28-30 | 隧道（远离中央高地，距己方梯形高地 远/中/近） |
| 9 | B 前哨 | 31 | 保留 |
| 10 | 己方制高点 | | |
| 11 | R 高地控制区（仅 RMUL） | | |
| 12 | B 高地控制区（仅 RMUL） | | |
| 13 | 中央控制区（仅 RMUL） | | |
| 14 | 己方地形跨越（中央高地下方） | | |
| 15 | 己方地形跨越（中央高地上方） | | |

`rfid_status_2`：

| 位 | 增益点 |
|---|---|
| 0-2 | 对方隧道（靠近对方公路一侧 下/中/上） |
| 3-5 | 隧道（靠近中央高地，靠近对方梯形高地 低/中/高） |
| 6-8 | 隧道（远离中央高地，距对方梯形高地 远/中/近） |

> 2026 版只有 4 字节 / 32 位，**没有隧道增益点**。过隧道时判断"是否已进入隧道增益区"要靠这 9 位。

### B.4 `0x020D` 哨兵自主决策信息同步（14 字节）

`sentry_info`（u32，偏移 0）：

| 位 | 含义 |
|---|---|
| 0-10 | 除远程兑换外，已成功兑换的允许发弹量（开局 0） |
| 11-14 | 已成功远程兑换允许发弹量的次数 |
| 15-18 | 已成功远程兑换血量的次数 |
| 19 | 当前是否可以确认免费复活 |
| 20 | 当前是否可以兑换立即复活 |
| 21-30 | 当前兑换立即复活需要花费的金币数 |
| 31 | 保留 |

`sentry_info_2`（u16，偏移 4）：

| 位 | 含义 |
|---|---|
| **0** | **是否处于脱战状态（1 = 脱战）** ← "是否在战斗"的唯一权威来源 |
| 1-11 | 队伍 17mm 允许发弹量的剩余可兑换数 |
| 12-13 | 当前姿态：1 进攻 / 2 防御 / 3 移动 |
| 14 | 己方能量机关当前是否可以进入正在激活状态 |
| 15 | 当前姿态是否为强化姿态 |

`sentry_info_3`（u64，偏移 6）：

| 位 | 含义 |
|---|---|
| 0-7 | 进攻姿态弱化前剩余可持续时长，s |
| 8-15 | 防御姿态弱化前剩余可持续时长，s |
| 16-23 | 移动姿态弱化前剩余可持续时长，s |
| 24-31 | 保留 |
| 32-39 | 强化进攻姿态剩余可持续时长，s |
| 40-47 | 强化防御姿态剩余可持续时长，s |
| 48-55 | 强化移动姿态剩余可持续时长，s |
| 56-63 | 保留 |

### B.5 `0x0201` 机器人性能体系（17 字节）

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0 | u8 | 本机器人 ID |
| 1 | u8 | 机器人等级 |
| 2 | u16 | 当前血量 |
| 4 | u16 | 血量上限 |
| 6 | u16 | 射击热量每秒冷却值 |
| 8 | u16 | 射击热量上限 |
| 10 | u16 | 底盘功率上限，W |
| 12 | **f32** | 机器人射击初速度上限，m/s |
| 16 | u8 | bit0 gimbal 口 24V 输出 / bit1 chassis 口 / bit2 shooter 口 |

### B.6 `0x0202` 实时功率热量（14 字节）

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0-7 | — | **保留位**（2026 版这里是缓冲能量，2027 改了） |
| 8 | u16 | 缓冲能量，J |
| 10 | u16 | 17mm 发射机构射击热量 |
| 12 | u16 | 42mm 发射机构射击热量 |

### B.7 `0x020B` 地面机器人位置（40 字节，**只有己方**）

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0 | f32 | 己方重装 x，m |
| 4 | f32 | 己方重装 y，m |
| 8-15 | — | 保留 |
| 16 | f32 | 己方 3 号步兵 x，m |
| 20 | f32 | 己方 3 号步兵 y，m |
| 24 | f32 | 己方 4 号步兵 x，m |
| 28 | f32 | 己方 4 号步兵 y，m |
| 32-39 | — | 保留 |

坐标系：场地围挡在红方补给站附近的交点为原点，沿场地长边指向蓝方为 x 正方向，沿场地短边指向红方停机坪为 y 正方向。

---

## 附录 C：上位机侧已实现的内容（供对照）

| 文件 | 作用 |
|---|---|
| `src/rm2027_interfaces/msg/*.msg` | 2027 全部命令的 ROS 消息定义（20 个） |
| `src/ros2_libxr/include/ros2_libxr/shared_topic.hpp` | SharedTopic 线格式编解码（CRC8/CRC32/组帧/增量解析） |
| `src/ros2_libxr/include/ros2_libxr/referee_2027.hpp` | 裁判帧编解码 + 4 个线结构体 |
| `src/ros2_libxr/include/ros2_libxr/custom_client.hpp` | `0x0311` 载荷布局 |
| `src/ros2_libxr/src/bridge_node.cpp` | 转接桥节点 |
| `src/ros2_libxr/config/bridge.yaml` | 参数 |

编解码已与 LibXR 参考实现做过逐字节对比（话题名 CRC32、CRC8、CRC16、整包字节序列全部一致）。
