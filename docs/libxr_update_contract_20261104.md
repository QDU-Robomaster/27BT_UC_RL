# 电控、裁判与雷达通信更新（2026-11-04）

2026-11-05 更新：本文保留 LibXR v1 线格式和硬件分工依据；接收白名单现已加入 `0x0311`，雷达正式负载及前哨客户端路径已实现，最新要求以[正式通信交接](comm_handoff_20261105.md)为准。下文“九个命令”“雷达草案待确认”是旧基线，不再描述当前接收实现。

状态：上位机已实现新版 LibXR、按需裁判接收、雷达交互透明入口；电控尚待按本文实现并实机联调。雷达自定义封装是文末链接的待确认草案，不是已生效接口。

## 1. 分工

- 决策 ↔ Nav2：直接 ROS 2，目标、取消、状态、途经点沿用现有话题契约。本次不迁移导航。现有 `ports_adapter.cpp:nav_set_goal()` 发 `PoseStamped`；途经点是连续单点，不等于已实现 Nav2 `FollowWaypoints` action。
- Odin1 → 定位/导航 → 决策：ROS 2 位姿及坐标变换，不经过 LibXR；不根据附件里的 USB 名称决定导航接口。
- 决策/导航 → `ros2_libxr` → 电控：底盘控制、折叠控制、哨兵自主决策请求。
- 电控 → `ros2_libxr` → 决策：真实折叠状态、云台相对角、必要裁判数据；雷达多机通信到达电控后同路上送。
- 雷达 → 裁判多机通信 `0x0301` → 哨兵电控 → LibXR → 桥。官方雷达无线 `0x0A01/02` 并不直接投递哨兵；由雷达按队内约定转发。`0x0305` 的收件方是选手端，不作为本车接口。

## 2. 按当前代码确定裁判接收范围

默认只允许下表九个 cmd_id。字段继续按 `docs/protocol/通信协议V1.0.0_20261029.pdf` 解码，不能用附件旧结构体代替。命令 payload 保持官方完整长度，以避免重排字段；“只接需要的数据”落实在命令筛选，不自创缩减版裁判结构。

| cmd_id | 官方 data 长度 | 当前消费 | 主要依赖 |
|---|---:|---|---|
| `0x0001` | 11 | 比赛阶段、剩余时间 | bridge `publish_summary()`；决策阶段/时间 |
| `0x0003` | 24 | 己方机器人血量、双方基地/前哨、双方累计控制度、伤害差 | summary；ports `tactical_state()` |
| `0x0101` | 8 | 补给、能量机关、高地、双方前哨控制状态 | summary；ports `tactical_state()` |
| `0x0201` | 17 | 本机血量/上限；机器人ID仅诊断 | summary；ports robot_status 链路统计；人工队色不被覆盖 |
| `0x0208` | 8 | 17mm弹量、金币、堡垒储备弹量 | summary、兑换门控、tactical_state |
| `0x0209` | 6 | 补给/前哨/基地/堡垒 RFID | tactical_state |
| `0x020B` | 40 | 己方重装、3/4号步兵位置 | tactical_state；不读官方保留槽 |
| `0x020D` | 14 | 兑换计数、脱战、可兑换数、姿态/强化/剩余时长 | 兑换确认及战术状态 |
| `0x0301` | 6..118 | 雷达自定义数据外层 | 新增 `referee/robot_interaction`；内部字段待确认 |

依据：`src/sentry_decide/src/ports_adapter.cpp` 的裁判摘要订阅、typed 订阅、`buy_common()`/`service_purchase()`、`tactical_state()`；`core.cpp:collect_observation()`。可通过 `referee_cmd_ids` 启动参数显式扩展；运行时只读。未选中的命令既不解码，也不发到 `referee/raw`。保留旧解码器是显式扩展能力，不表示默认接收。

不要求电控转发比赛结果、警告、功率热量、本机裁判位置、buff、伤害、敌方弹量/金币/密钥。Odin1 才是本项目定位来源。现有 `ahrs_quaternion` 用于桥的关节状态，不替代 Odin1。

## 3. 电控必须收发的 LibXR 话题

下列都是电控链路，不是 Nav2 接口。沿用已存在的本仓库协议，新增要求是切到新版 LibXR 线格式并在电控补齐已缺失能力。

| 方向 | LibXR topic | payload | ROS 一端 / 行为 |
|---|---|---|---|
| 上→下 | `chassis_data` | 12B，LE float32 vx/vy/wz | `/cmd_vel` Twist；ROTOR 时 `/cmd_spin` 覆盖 wz；m/s、rad/s |
| 上→下 | `chassis_mode` | 1B u8 | `/move_mode` Int32；0 RELAX /1 INDEPENDENT /2 ROTOR /3 FOLLOW |
| 上→下 | `fold_cmd` | 1B u8 | `/gimbal_fold_cmd` UInt8；0保持/1折叠/2展开，其他值拒发 |
| 下→上 | `chassis_state` | 22B，见下表 | `/chassis/state`；fold_state 单独发布 `/gimbal_fold_state` Int32 |
| 下→上 | `yawmotor_angle` | 4B LE float32，rad | `/yawmotor_angle` Float32 |
| 下→上 | `ahrs_quaternion` | 16B，float32 x/y/z/w | `serial/gimbal_joint_state`；不充当定位 |
| 下→上 | `ref_frame` | 136B | 仅转发第2节白名单内实际收到且CRC通过的完整裁判帧 |
| 上→下 | `ref_tx` | 136B | 上位机组 `0x0301/0x0120` 内容；电控添加官方帧头/序号/CRC并发送 |

`chassis_state` 沿用 `referee_2027.hpp:ChassisStateWire`：offset0/4/8 float32 vx/vy/wz；12 u8 fold_state；13 u8 posture；14 u16 buffer_energy_j；16 u16 power_w；18 u32 tick_ms。均 LE packed，不插编译器对齐。功率/缓冲能量不是本次决策必需输入；不为了这些字段新增采集功能。

**折叠闭环**：fold_state=0未知、1折叠中、2已折叠、3展开中、4已展开。状态来自限位/编码器/真实机构控制结果；不能收到命令就回2/4。建议持续≥10Hz刷新；决策当前超过 `fold_stale_ms`（默认1000ms）返回未知，超时取消穿洞流程。桥将越界状态映射为0。上位机仅确认“命令已发出”；不合成完成回执。重复发送同一目标须幂等，不能再次触发翻转。机械限位、堵转及机构故障由电控本地处理，故障时不报已完成；当前0..4枚举没有细分故障码，不能擅自改变ROS枚举。

`ref_frame`：offset0 u8 bus（0常规，1图传），1 u8 seq（电控转发序号），2 u16 len，4 u32 tick_ms，8 raw[128]。raw 是 `0xA5` 开头、包含裁判CRC16的完整帧；len是有效整帧长度。未用尾字节填0。逐个来源收到才上报，禁止不断重发缓存摘要来伪造数据新鲜度。

`ref_tx`：offset0 u16 cmd_id，2 u16 data_len，4 u8 bus，5..7填0，8 data[128]。data只含裁判内容数据段，不含SOF/seq/CRC。当前桥的自主决策上行固定 `0x0301` 的 `0x0120`，sender按人工队色7/107，receiver=0x8080。按已有累计计数重发语义执行，禁止把每次重复包解释成一次新购买。

底盘 vx前、vy左、wz逆时针；必须为物理单位，不按摇杆[-1,1]再次缩放。上位机200ms断流发零速，电控还必须有独立本地超时。零速就是停车，不能因此切回遥控或保持旧速度。自旋0必须停止；同一物理串口只能有一个进程独占。

## 4. 新 LibXR v1 线格式

严格依据附件 `Middlewares/Third_Party/LibXR/src/middleware/message/packet/packet.hpp` 与 `packet.cpp`：

| offset | 类型 | 内容 |
|---:|---|---|
| 0 | u8 | 0x5A |
| 1 | LE24 | payload长度 |
| 4 | LE32 | topic名称CRC32 |
| 8 | LE48 | 开机起算微秒，低48位 |
| 14 | u8 | version=1 |
| 15 | u8 | CRC8覆盖offset0..14 |
| 16 | bytes | payload |
| 16+n | u8 | CRC8覆盖头+payload |

CRC8：反射poly0x8C/init0xFF；topic CRC32：反射poly0xEDB88320/init0xFFFFFFFF/无末异或。固定开销17B。旧格式的BE24长度、BE64时间戳和18B开销不再支持。电控两端 SharedTopic/Client 均须 `legacy_wire_format:false`，不能只更新其中一端。

不凭附件 `sentry.yaml` 或 `xrobot.yaml` 名称认定真实USB。电控在实际生成/烧录配置中挂载上表话题；现场确定 `/dev/serial/by-id/...` 后填写port参数。附件默认配置没有ref_frame/ref_tx/fold_cmd/chassis_state，哨兵预设也缺少这些话题；未经电控修改无法闭环。

## 5. 雷达透明入口与待确认事项

桥新增 `rm2027_interfaces/RobotInteraction`，仅按官方表1-25解析外层。发布 `/referee/robot_interaction`：bus、裁判帧seq、电控接收tick_ms、data_cmd_id、sender_id、receiver_id、最多112B user_data。

只接收常规链路、子ID0x0200..02FF、己方雷达9/109→本方哨兵7/107。队色仍由操作员指定。内容未知时不制造 `/sentry/radar_snapshot`、不报告“雷达已就绪”。`referee/raw` 可以保留被拒业务封包供诊断，不可作为已验证目标。

队内负载草案见 [雷达草案](radar_wire_proposal_20261104.md)。确认后再增加正式解析器与快照发布，不把草案当成既有雷达实现。
