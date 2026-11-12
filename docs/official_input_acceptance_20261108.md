# 第1张票：必要官方输入与字段有效性

**验收状态更新（2026-11-08）：本票未验收。** 用户确认官方解波经裁判系统到哨兵、摄像头识别经自定义客户端到哨兵两路来源后，复核发现客户端视觉位置解码和双路同时消费尚有软件缺口。下文记录已实现接收分支和软件测试，不代表整票软件接入均已完成；详见[两路来源与缺口](radar_input_routes_20261108.md)。真实链路待用户下周与接口组联调后才能记录成功。

本票依据《决策系统统一范围规格》及《决策与RL后续实现验收清单》，完成上位机接收端和决策树输入的必要字段接线。新模型schema、三模式仲裁、固定开局按局记忆、复活执行、姿态策略和训练均属于后续任务。

## 接线结果与实际来源

| 采用事实 | 生产接收路径 | 决策树可读结果 | 失效与边界 |
|---|---|---|---|
| 本机HP/上限、弹量、金币、比赛阶段 | 官方0001/0201/0208 → 电控ref_frame bus0 → 桥summary → RosPorts | 既有RefereeSnapshot | 保留已确认的最近比赛/资源快照行为；采购仍另查时效，不把输入补齐改成新的全局停车策略 |
| 双方前哨实体HP | 官方0003 → 电控ref_frame bus0 → 桥RobotHP → RosPorts::referee → RuleSense | own_outpost_hp/enemy_outpost_hp；0是已知毁坏HP | 采用人工队色映射；typed HP自身过期返回-1，摘要不能复活旧typed值。未使用过typed来源的旧摘要接口仍兼容，但其可选前哨事实必须新鲜 |
| 双方前哨三态控制 | 官方0101 → 同一常规裁判链 → FieldEvent | TacticalState的own/enemy_outpost_control | 只接受官方0/1/2，3保持unknown；不从三态伪造完整四态 |
| 前哨完整四态及独立HP | GlobalUnitStatus → 客户端CustomControl → 0311 bus1 → OutpostStatus → RuleSense.outposts | hp=-1或已知HP，status=0或官方1..4 | 仍使用既有v1的独立有效位与2500ms源年龄。样本去重延伸到ROS接收端，重复/旧序/半圈歧义不能续期 |
| 前哨阵地推进 | GlobalSpecialMechanism ID3/4 → 客户端v2 → 同一0311通道 → OutpostStatus | activation_known与int32 activation_time_s，另含activation_age_ms | 保留符号：负为对方推进、正为本队推进、0为无变化。缺失保持unknown；不是剩余占领秒数。HP/四态与推进分别维护源年龄 |
| 免费/金币复活资格及报价 | 官方020D → 常规裁判链 → SentryInfo | TacticalState.can_free_respawn/can_buy_respawn/respawn_cost_coin | 缺失/过期为-1，已知false和0金币报价为0；不重算资格、报价或复活进度 |
| 姿态、强化、六项官方时长/额度 | 同一020D → SentryInfo | posture/strengthened及普通、强化各3项数组 | 保留原当前姿态剩时用于旧接口；六项分别保留合法0。没有切姿态冷却倒计时或本地结算 |
| 己方队友位置 | 官方020B → 常规裁判链 → GroundRobotPosition | 每人mate_position_known和固定裁判坐标 | 整包valid=false时全部unknown；有效包中按每人有限性及场地范围判断，(0,0)合法。一人的坏坐标不清其他人；旧103维仍沿用原整体known编码 |
| 敌方位置及必要主要状态 | RF → 雷达 → 0301/0201 → 电控ref_frame bus0 → RadarTelemetry | 既有radar_enemies getter；旧actor尚未消费主要状态 | 保留既有完整快照、epoch/sequence和已知位。新业务消息携旧测量可续期；重复广播不可续期。消息源是否与客户端共享设备须外部核对 |

规则通过既有ReadRuleSense节点读取这些typed事实。没有将完整档雷达敌情塞进RuleSense或半档输入，也没有原地修改v8-103/六头/13整数动作契约。

## 客户端前哨v2（26字节）

这是本票新增的队内传输格式，官方0311仍是透明载荷。v1的16字节格式继续接收；v1的高位有效位仍为保留位，不重新解释。

| 偏移 | 类型 | v2含义 |
|---|---|---|
| 0 | u8 | version=2 |
| 1 | u8 | bit0..3沿用R_HP/R_status/B_HP/B_status；bit4/5为R/B推进已知位；bit6/7为0 |
| 2..3 | u16 | 保留0 |
| 4..7 | u32 | 整份客户端快照sample_seq；新接收的相关服务器消息使其前进，重复发送不前进 |
| 8..13 | 6B | 与v1相同的HP/四态布局与有效位 |
| 14..15 | u16 | HP/四态的GlobalUnitStatus源年龄ms；65535未知 |
| 16..19 | i32 | R前哨ID3的官方有符号时间参数s |
| 20..23 | i32 | B前哨ID4的官方有符号时间参数s |
| 24..25 | u16 | 推进的GlobalSpecialMechanism源年龄ms；65535未知 |

多字节均LE。v2的sample_seq延续v1同一序号空间与持久化/协调重启约定。客户端从两路缓存组包时保留各自年龄，另一源更新不能重置旧源年龄；未收到某源或ID缺失时清相应known位，不用0补造。发布者对“己方”的解释须与哨兵所属队一致，R/B仍是固定地图侧别。

桥与ROS端均增加本地经过时间，源年龄未知或超过门限时仅使该组字段unknown。ROS端只采纳新sample_seq，桥定时重复发布相同样本不会改变其起算时刻。ROS消息OutpostStatus新增字段后，发布与消费该消息的程序需要一同重新生成/构建；0311 v1字节格式仍兼容。

## 首毁证据边界

本票提供新鲜HP、独立控制状态及源年龄，后续固定开局可以据可靠存活→HP=0变化记录毁站。官方Event ID2/目标11或111当前没有客户端转发入口，本票不伪造这个事件，也不从晚接入只见HP=0、临时控制或到点推断本局首次完成。按局保存、证据冲突及固定目标门控仍在固定开局票实施。

## 验证

使用规格已确认的生产ROS接口、现有RosPorts/read_rule_sense端口测试及串口PTY桥测试作为验证入口。通过先失败的用例逐步补齐：

- 020D未接收为unknown；合法false/0报价、六项额度含0原样到达typed输入。
- 重复前哨sample_seq不重置源年龄；新样本的未知位清除上一样本事实。
- 前哨v1兼容、v2有符号值/已知0、红蓝侧别映射以及两路年龄独立失效。
- 部分队友坐标无效时保留其他已知位置，真实零坐标合法。
- 摘要保留比赛状态但不保留过期可选前哨事实；新鲜RobotHP在摘要断流后仍可读，HP到0保持真实已知值。
- 雷达断流时仍可读实际新鲜的队友/020D/HP；随后这些源自身过期则各自unknown，新摘要或FieldEvent不能为它们续期。
- 数据源守卫继续约束新接入字段。旧103维协议及已有回归继续验证。

审查发现“启动后从未有summary时，新鲜RobotHP仍被摘要valid阻挡”的边界，已补先失败的用例并修正：HP只受自身时效和源守卫约束，summary的valid不被虚构为true。

代码风格按用户要求采用本机LibXR的`.clang-format`（Google基础、90列、Allman大括号），`.clangd`沿用其可读性和命名检查，保留本工程C++17且不导入ARM交叉编译包含路径。只格式化本票涉及的C++范围，保留既有公开接口名称。

最终验证（2026-11-08）：

- `colcon build --packages-select rm2027_interfaces ros2_libxr sentry_decide --parallel-workers 2`：三个包构建成功；最终修改后再次构建两个消费包也成功。
- `colcon test --packages-select sentry_decide ros2_libxr` 与 `colcon test-result --verbose`：12项测试，0错误、0失败、0跳过。
- 规格审查发现的启动边界已修正并通过回归；复审无其他确认问题。规范审查无硬性违规或可操作的维护性问题。审查范围是本票相对本地既有源码的修改，不代表对首次上传的全部历史源码完成审计。

本轮不进行实车/真实客户端/雷达联调或正式训练。完整测试中发现旧桥测试以40ms等待50ms定时器导致时序断言失败，已改为在300ms上限内等待实际消息年龄变化，未放宽生产时效门限。

## 待外部联调（不能计为通过）

当前可验证的是生产接收代码与ROS/PTY软件链路。未获取正在运行的雷达/客户端发布者或实包，故以下仍待接口组验证：

1. 电控只将实际新收到的裁判原帧转发到正确bus，不能重发缓存冒充新帧；普通typed话题目前信任桥按此契约发布。
2. 客户端实际发送v1或v2、字段来自哪个服务器消息、序号持久化及两路源年龄更新是否符合上述格式。v1合法运行时推进明确unknown，不能宣称推进已实车接通。
3. 雷达104B、业务sequence/epoch的真实生成位置，以及RadarInfoToClient/MQTT等共享转发环节。现有接收格式不证明实际发布者已迁移，也不证明断雷达后队友位置必然还在。
4. 定位、折叠、自瞄和导航的真实反馈与标定，沿用原有待联调状态；本票不操作实车。

DeepSeek Harness会话79671以120秒上限执行两种消息来源的只读检查，退出124，仅得到部分报告。Codex核对并采用“v1无推进、ROS重复样本可刷新年龄”的证据，拒绝报告中“OutpostState默认HP为0”的错误推断（实际默认-1）；不计为独立审查通过。

按用户要求延长的复查：在`/home/chengdong/deepseek-harness`通过`timeout 600s pnpm dsh --profile headless '<限定第1票差异和接收文件的只读检查>'`运行，会话97374最终退出124。日志`/tmp/ticket01-deepseek-long-review.log`只有任务启动文本，没有可用报告，不能计为检查完成或通过；没有因此将真实联调改为成功。
