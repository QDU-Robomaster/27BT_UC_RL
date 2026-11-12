// ROS 适配层：把抽象 Ports 接到具体话题。
//
// 雷达唯一来源是裁判总话题 /referee/summary 内嵌的 0x0301 快照（rm2026 视觉雷达接口已删除）。
// 真实接口确认后，只改本文件与 RosPortsConfig，不动行为树/决策逻辑。
// 每个 TODO(接口组) 标出了需要替换成何种真实消息。
//
// 临时契约（都由本文件定义，接口组可整体替换）：
//   /nav_status        Int32          0 idle / 1 running / 2 success / 3 failure
//   /nav_cancel        Empty
//   /current_region    Int32          0 own_low / 1 own_high / 2 mid / 3 enemy_low / 4 enemy_high / -1 未知
//   /gimbal_fold_cmd   UInt8          0 保持 / 1 折叠 / 2 展开
//   /gimbal_fold_state Int32          0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开
//   /target_euler      Float32MultiArray(9)  rol,pit,yaw,drol,dpit,dyaw,ddrol,ddpit,ddyaw
//   /referee/summary   Float64MultiArray(10 或 12)
//                      [game_progress, hp, hp_max, shots, coins,
//                       own_outpost_hp, outpost_state, outpost_state_valid,
//                       stage_remain_s, source_stamp_ms,
//                       own_base_hp, own_control_deg]   ← 后两个可选，缺省 = 未知
//   /sentry/attack_cmd Int32MultiArray(4)  [target_type, target_id, fire, free_fire]
//   /sentry/aim_view   Int32MultiArray(4)  [visible, known, type, id]
//   /sentry/aim_targets Float64MultiArray  [count, 然后 5 组
//                       (id, tracking, distance_m, bearing_body_rad, stamp_us)]
//   /sentry/buy_ammo   Int32          买弹意图，单位「发」
//   /sentry/buy_hp     Int32          买血意图，单位「点」
//   /sentry/iface_status String(JSON) 1 Hz 接口数据流统计（每条接口的帧数/频率/年龄）
//
// 两条贯穿全文件的约定（对应 docs/interface_requirements.md 的 GEN-03 / GEN-05）：
//   1) 所有输入都从话题进来，本类是**唯一入口**；节点里不再有进程内注水的旁路。
//      仿真输入也必须由工作区外的 arena_ros_bridge.py 通过这些正式话题进入。
//   2) 未知就是未知：没收到过的量返回 -1 / valid=false，绝不用 0 顶替。
//
// 缩写先说明一次，后面不再展开：
//   ROS — Robot Operating System（机器人操作系统），本文件就是它与决策层之间的桥；
//   Ports — 决策层定义的抽象端口接口（见 ports.hpp），BT — BehaviorTree（行为树）只依赖它，
//           所以行为树对话题名一无所知，换接口只动本文件；
//   RL — Reinforcement Learning（强化学习），输出 13 个整数的高层决策，由本层翻译成底盘/云台动作，
//           本文件不做任何决策，只做「抽象动作 → 话题消息」的搬运；
//   msg — ROS 2 消息命名空间里的段（如 std_msgs::msg::Int32 = 标准消息包中的 Int32）。
//   守望/折叠这类流程本身（五段流程：入口对正 → 折叠 → 出口对正 → 展开 → 交回常规导航）
//   在行为树侧，本文件只提供 fold_set / fold_state 两个原语。
#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <rm2027_interfaces/msg/referee_summary.hpp>
#include <rm2027_interfaces/msg/sentry_command.hpp>

#include <cstdint>
#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "sentry_decide/ports.hpp"

namespace sentry_decide
{

// ROS 适配层的可配置项：话题名 + 两个需要标定的数值。
// 全部是值类型，构造 RosPorts 时值拷贝一份，运行期改外面的对象不再影响已建好的适配层。
// 这张表就是 docs/sentry_bt_design_v1.md 附录 A 里「抽象 Port → 具体话题」的落点：
// 换话题名只改这里，行为树与决策逻辑一行都不用动。
struct RosPortsConfig
{
  // 开局人工指定：1 red / 2 blue。裁判 robot_id 不参与确认、覆盖或否决。
  // 0 是未配置，构造 RosPorts 时拒绝，避免无意猜测敌我。
  int own_faction = 0;
  std::string nav_goal_topic = "/goal_pose";       // 导航目标点：PoseStamped，map 系，位置单位米
  std::string nav_status_topic = "/nav_status";    // 导航状态：Int32，0 idle/1 running/2 success/3 failure
  std::string nav_cancel_topic = "/nav_cancel";    // 取消导航：Empty，收到即取消当前目标
  std::string cmd_vel_topic = "/cmd_vel";          // 底盘速度指令：Twist，m/s 与 rad/s
  std::string chassis_mode_topic = "/move_mode";   // 底盘模式：Int32，0 RELAX/1 INDEPENDENT/2 ROTOR/3 FOLLOW
  std::string spin_topic = "/cmd_spin";            // 小陀螺自转指令：Float32，角速度 rad/s
  std::string odom_topic = "/odom";                // 里程计：Odometry，用于缓存位姿（x/y 米，yaw 弧度）
  std::string region_topic = "/current_region";    // 当前区域：Int32，0–4；-1 = 定位侧没给（未知）
  std::string gimbal_angle_topic = "/yawmotor_angle";   // 云台 yaw 实际角：Float32，弧度，可能含零位偏差
  std::string gimbal_target_topic = "/target_euler";    // 云台欧拉目标：Float32MultiArray(9)，本层只建发布器不发
  std::string fold_cmd_topic = "/fold_cmd";             // 折叠指令：UInt8，0 保持/1 折叠/2 展开（桥转串口 fold_cmd）
  std::string fold_state_topic = "/fold_state";         // 折叠状态：UInt8，0 未知/1 折叠中/2 已折叠/3 展开中/4 已展开
  std::string referee_topic = "/referee/summary";       // 裁判总话题：rm2027_interfaces/RefereeSummary，桥自串口 sentry_ref 纯搬运
  std::string aim_cmd_topic = "/sentry/attack_cmd";     // 自瞄指令：Int32MultiArray(4)，[type, id, fire, free_fire]
  std::string aim_view_topic = "/sentry/aim_view";      // 自瞄视图（当前实现未订阅，视图来自 aim_targets_topic）
  std::string aim_targets_topic = "/sentry/aim_targets"; // 自瞄跟踪列表：Float64MultiArray，变长，最多 5 组
  std::string buy_ammo_topic = "/sentry/buy_ammo";      // 买弹意图：Int32，单位「发」
  std::string buy_hp_topic = "/sentry/buy_hp";          // 买血意图：Int32，单位「点」
  std::string radar_topic = "/sentry/radar_snapshot";    // 同帧目标与健康数据
  std::string radar_frame_id = "referee_field";            // 拒收其他坐标系
  // 数据源声明：String，"sim" / "real"（或空/未知）。
  // 干什么用：节点参数 data_source=real（实车模式）时，本层会订阅这个话题；一旦听到
  // 发送方自称 "sim"，说明**仿真数据正在驱动实车**，本层立刻把裁判快照置为无效，
  // 让既有的 Guard 把车停住，并限流打 ERROR。这是"开关关掉就必须接实车"的硬保护。
  std::string data_source_topic = "/sentry/data_source";
  double pose_stale_ms = 500.0;
  double aim_stale_ms = 300.0;
  double fold_stale_ms = 1000.0;
  double ref_stale_ms = 2000.0;
  double radar_stale_ms = 300.0;
  double radar_lost_ms = 1000.0;

  double gimbal_zero_offset = 0.0;  // 如果 yawmotor_angle 未减零位，在这里补
  int mode_independent = 1;         // 底盘模式枚举中的 INDEPENDENT
};

// ---------------------------------------------------------------------------
// 裁判数据的本地镜像结构：字段名沿用旧 typed 消息（下游读取零改动），
// 唯一入口是 /referee/summary（RefereeSummary），由适配层回调填充。
// 结构属于适配层私有的过渡形态；决策逻辑只经 Ports 抽象读。
struct RobotHpState
{
  uint16_t ally_1_robot_hp = 0, ally_3_robot_hp = 0, ally_4_robot_hp = 0;
  uint16_t ally_7_robot_hp = 0;
  int16_t damage_difference = 0;
  uint16_t outpost_r_hp = 0, ally_base_hp = 0, outpost_b_hp = 0, enemy_base_hp = 0;
  uint16_t ally_control_degree = 0, enemy_control_degree = 0;
};
struct FieldEventState
{
  uint8_t supply_zone_active = 0, small_energy_state = 0, big_energy_state = 0;
  uint8_t fortress_r_state = 0, fortress_b_state = 0;
  uint8_t base_gain_r_state = 0, base_gain_b_state = 0;
  bool own_highland_gain = false;
  uint8_t central_highland_r_state = 0, central_highland_b_state = 0;
  uint8_t outpost_gain_r_state = 0, outpost_gain_b_state = 0;
  uint8_t outpost_r_control = 0, outpost_b_control = 0;
  uint8_t base_r_control = 0, base_b_control = 0;
};
struct RfidState
{
  bool supply_zone_own = false;
  bool base_gain_r = false, base_gain_b = false;
  bool fortress_r = false, fortress_b = false;
  bool outpost_r = false, outpost_b = false;
};
struct GroundPoint
{
  float x = 0.0F, y = 0.0F;
};
struct GroundPosState
{
  GroundPoint heavy_engineer, standard_3, standard_4;
  bool valid = false;
};
struct AllowanceState
{
  uint16_t projectile_allowance_17mm = 0;
  uint16_t remaining_gold_coin = 0;
};
struct SentryInfoState
{
  uint16_t exchanged_projectile_allowance = 0;
  uint8_t remote_allowance_exchange_times = 0;
  uint8_t remote_hp_exchange_times = 0;
  bool can_free_respawn = false, can_buy_respawn = false;
  uint16_t respawn_cost_coin = 0;
  bool out_of_combat = false;
  uint16_t team_allowance_exchangeable = 0;
  uint8_t posture = 0;
  bool posture_strengthened = false;
  bool energy_mechanism_activatable = false;
  uint8_t attack_pose_remain_s = 0, defence_pose_remain_s = 0, move_pose_remain_s = 0;
  uint8_t strengthened_attack_remain_s = 0, strengthened_defence_remain_s = 0,
           strengthened_move_remain_s = 0;
};
struct OutpostStatusState
{
  uint32_t sample_seq = 0;
  uint32_t source_age_ms = 0;
  uint16_t outpost_r_hp = 0, outpost_b_hp = 0;
  uint8_t outpost_r_status = 0, outpost_b_status = 0;
  bool outpost_r_hp_valid = false, outpost_r_status_valid = false;
  bool outpost_b_hp_valid = false, outpost_b_status_valid = false;
  bool outpost_r_activation_known = false, outpost_b_activation_known = false;
  int32_t outpost_r_activation_time_s = 0, outpost_b_activation_time_s = 0;
  uint32_t activation_source_age_ms = 0;
};

// 单条接口链路的运行统计，用来回答"这条接口现在有没有数据、多久没更新"。
// 由 RosPorts 内部维护，节点每秒把整张表发到 /sentry/iface_status，
// tools/iface_monitor.py 把它渲染成一张表——这就是"每条接口都能看到数据流"。
struct LinkStat
{
  std::string name;       // Ports 侧语义名，如 "referee"（与 ports.hpp 的方法名对应）
  std::string topic;      // 实际话题名
  std::string msg_type;   // 消息类型，如 "std_msgs/msg/Float64MultiArray"
  bool outbound = false;  // true = 决策层发布（out），false = 决策层订阅（in）
  uint64_t count = 0;     // 从启动到现在的累计帧数
  double last_age_s = -1.0;  // 距最近一帧过去多少秒；-1 = 一帧都没收到过
  double rate_hz = 0.0;      // 最近一个统计窗口内的实测频率
  uint64_t dropped = 0;      // 帧到达但因内容非法被丢弃的次数（解析失败/长度不够）
};

// Ports 的 ROS 2 实现：决策层只认 ports.hpp 的抽象接口，话题名全部走 RosPortsConfig。
// 线程模型：订阅回调在本类内部加 mtx_ 写缓存，决策线程通过下面的方法加锁读快照，
//   所以所有 getter 都不阻塞、不等话题，只是把最近一次收到的值拷出来。
// 语义约定：所有「下发」类接口都是发出去就返回 true，没有确认回合（ack）；真实是否生效
//   要看对应的状态接口（nav_state / fold_state / aim_view / radar_state 等）。
class RosPorts : public Ports
{
public:
  // 构造函数：按配置建好所有 publisher，并订阅全部状态类话题。
  // 参数：node — 非拥有的 ROS 2 节点指针，只用来 create_publisher / create_subscription
  //             以及取 now()、logger；生命周期由调用方保证，本类不 delete 它；
  //       cfg — 话题名与零位/底盘模式等标定值，构造时值拷贝到成员 cfg_。
  // 返回：无。
  // 副作用：创建 10 个 publisher、7 个 subscription（每条回调都在锁内写缓存）；
  //         最后打一条 RCLCPP_INFO 打印几个关键话题名；构造完成后外部再改 cfg 不会生效。
  RosPorts(rclcpp::Node* node, const RosPortsConfig& cfg);

  // 导航
  // 发布一个 map 系目标点，并乐观地把内部状态改成 running。
  // 参数：x — 目标点 map 系 x 坐标，单位米（场地 28 m × 15 m，原点与轴向以定位侧约定为准）；
  //       y — 目标点 map 系 y 坐标，单位米，范围同上。
  // 返回：true 只表示消息已经发出，不代表导航侧已接受（占位契约没有 ack）。
  // 副作用：publish /goal_pose（PoseStamped，orientation.w 硬填 1.0，朝向由导航自己决定）；
  //         加锁把 nav_state_ 置为 kGoalRunning，之后以 /nav_status 回调的值为准。
  bool nav_set_goal(double x, double y) override;  // x/y — 裁判系坐标，米

  // 取消当前导航目标。
  // 参数：无。
  // 返回：无（原接口如此，取消失败不会回报）。
  // 副作用：publish /nav_cancel（Empty 空消息）；加锁把 nav_state_ 立刻置为 kGoalIdle，
  //         不等导航侧确认，所以紧接着调 nav_state() 会看到 idle。
  void nav_cancel() override;

  // 读缓存里的导航状态，不主动查询导航侧。
  // 参数：无。
  // 返回：GoalState，kGoalIdle=0 / kGoalRunning=1 / kGoalSuccess=2 / kGoalFailure=3。
  // 副作用：仅加锁读 nav_state_，不发任何话题，可以高频调用。
  GoalState nav_state() override;

  // 底盘
  // 下发底盘速度指令。BT 当前只发 (0,0,0) 表示停车。
  // 副作用：publish cfg_.cmd_vel_topic（Twist）。
  void base_set_velocity(double vx, double vy, double w) override;  // m/s, m/s, rad/s

  // 切换底盘运动模式。
  // 参数：mode — 底盘模式枚举，0 RELAX 松弛 / 1 INDEPENDENT 独立 / 2 ROTOR 小陀螺 / 3 FOLLOW 跟随；
  //              一般用 cfg.mode_independent（默认 1）。
  // 返回：恒 true（占位实现不校验取值，也不等待模式切换完成）。
  // 副作用：publish /move_mode（Int32）。
  bool base_set_mode(int mode) override;  // mode — 0 松弛/1 独立/2 小陀螺/3 跟随

  // 下发小陀螺（原地自转）的角速度。
  // 参数：w — 自转角速度，单位 rad/s，正为逆时针；实现里会转成 float 再发。
  // 返回：无。
  // 副作用：publish /cmd_spin（Float32）。
  void base_spin(double w) override;  // w — rad/s

  // 读最近一帧里程计缓存的位姿快照。
  // 参数：无。
  // 返回：BasePose 值拷贝，x/y 单位米、yaw 单位弧度、stamp_ms 毫秒时间戳、
  //       valid 表示是否收到过至少一帧 odom（没收到前为 false，坐标全 0 不可信）。
  // 副作用：仅加锁读 pose_；stamp_ms 为本机接收毫秒，过期定位valid=false。
  BasePose base_pose() override;

  // 读云台相对底盘的 yaw 偏角。
  // 参数：无。
  // 返回：double，单位弧度，已经减过 cfg.gimbal_zero_offset；没收到过 /yawmotor_angle 时是 0.0。
  // 副作用：仅加锁读 gimbal_rel_。
  double gimbal_relative() override;

  // 云台

  // 云台归自瞄控制，决策层不下发云台指令（与 ports.hpp 的约定一致），
  // 所以这一段只有文件前面建好的 gimbal_pub_，没有对应的方法。
  // 折叠
  // 说明：下面两个买弹接口夹在「折叠」段标记和折叠接口之间，是文件原有的排列，这里未作调整。

  // 请求买弹（占位实现：只发意图，不处理结果）。
  // 参数：rounds — 本次想兑换的弹量，单位发，应 > 0（不做校验，<=0 也会原样发出）。
  // 返回：恒 true，只表示消息已发出，不代表兑换成功。
  // 副作用：publish /sentry/buy_ammo（Int32）。注意话题名在实现里写死，不在 RosPortsConfig 中；
  //         远程兑换有约 6 s 延迟，别在同一 tick 里反复买。
  bool buy_ammo(int rounds) override;  // rounds — 兑换发数

  // 请求买血（占位实现：只发意图，等待裁判计数回执）。
  // 参数：hp — 本次想兑换的血量值，不做校验；实际单价/上限由裁判侧规则决定。
  // 返回：已提交返回true；前次未确认、时效/规则门控未通过返回false。
  // 副作用：publish /sentry/buy_hp（Int32），话题名同样写死在实现里，不在配置中；
  //         与买弹一样有远程兑换延迟。
  bool buy_hp(int hp) override;  // hp — 兑换血量

  // 下发折叠/展开指令。过洞流程里由行为树在某一步调用，本层不管流程，只管发一条指令。
  // 参数：fold — true 折叠（发 1）；false 展开（发 2）；0 表示「保持」，本接口不会发。
  // 返回：恒 true，只表示指令已发出；云台是否真有折叠能力要用 fold_state() 判断。
  // 副作用：publish /gimbal_fold_cmd（UInt8）；不改 fold_state_，那个值只由话题回调更新。
  bool fold_set(bool fold) override;  // fold — true 折叠 / false 展开

  // 读缓存里的折叠状态。
  // 参数：无。
  // 返回：int，0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开（对应 ports.hpp 的 kFold* 枚举）。
  // 副作用：仅加锁读 fold_state_；没收到过 /gimbal_fold_state 时是 0（kFoldUnknown），
  //         所以流程里别把 0 当成「已展开」。
  int fold_state() override;

  // 裁判
  // 读最近一次裁判摘要的快照。
  // 参数：无。
  // 返回：RefereeSnapshot 值拷贝，字段含义见 ports.hpp（game_progress、hp、hp_max、shots、coins、
  //       own_outpost_hp、outpost_state、outpost_state_valid、stage_remain_s、stamp_ms、valid）。
  // 副作用：仅加锁读 ref_。注意适配层没填 battery_ratio 与 power_limit_w，这两个字段一直是 -1（未知）；
  //         没收到过 /referee/summary 时 valid 为 false。
  RefereeSnapshot referee() override;
  // 读操作手小地图指令（来自 /referee/summary 的 map_target_x/y；值变化才算新指令）。
  // 参数：无。返回值：OperatorCommand 值拷贝（含变化时刻 since_s）。
  // 副作用：仅加锁读。
  OperatorCommand operator_command() override;
  std::array<OutpostState, 2> outpost_status() override;

  // 读雷达健康状态。
  // 参数：无。
  // 返回：int，0 kRadarOk 正常 / 1 kRadarStale 数据陈旧 / 2 kRadarLost 丢数据；
  //       未收到快照前为 kRadarLost。
  // 副作用：仅加锁读最近快照的单调时钟年龄。
  int radar_state() override;

  // 读雷达数据年龄，用来判断上面的状态是不是真的新鲜。
  // 参数：无。
  // 返回：double，单位毫秒；未收到快照前为 1e9。
  // 副作用：仅加锁读快照时间缓存。
  double radar_age_ms() override;
  int kills() override;
  std::array<Observation::Enemy, 5> radar_enemies() override;
  RadarTeamState radar_team_state() override;
  std::array<Observation::Mate, 5> radar_mates() override;
  std::array<Observation::Outpost, 2> radar_outposts() override;
  void configure_navigation_frame(const FrameTransform& transform);

  void configure_radar(double stale_ms, double lost_ms);

  // 自瞄
  // 下发自瞄目标与开火开关。
  // 参数：type — 目标类型（装甲/前哨等，编码由自瞄侧定义），uint8，取值 0–255；
  //       id — 目标编号（通常是机器人 ID），uint16，取值 0–65535；
  //       fire — 是否允许开火，true 发 1 / false 发 0；
  //       free_fire — 是否允许自由开火（不管命中率阈值），true 发 1 / false 发 0。
  // 返回：无。
  // 副作用：publish /sentry/attack_cmd（Int32MultiArray(4)，顺序 [type, id, fire, free_fire]）；
  //         本层不记录上次发了什么，重复调用就是重复发。
  void aim_set(uint8_t type, uint16_t id, bool fire, bool free_fire) override;

  // 读自瞄跟踪结果的快照。
  // 参数：无。
  // 返回：AimView 值拷贝，count 为有效目标数（0–5），targets[0..count-1] 每个含
  //       id、tracking、distance_m（米）、bearing_body（B 系方位角，弧度）、stamp_us（曝光微秒）；
  //       只保留已确认敌方的地面跟踪目标，紧凑排列；valid 表示至少有一个目标。
  //       自瞄过期时返回空视图；敌我按开局人工配置过滤，不依赖裁判身份。
  // 副作用：仅加锁读缓存，数据来自 /sentry/aim_targets（不是 aim_view_topic）。
  AimView aim_view() override;
  TacticalState tactical_state() override;
  double aim_age_ms() override;

  // 取单调时钟的当前时间，给决策/超时计时用（不走 ROS 时钟，避免被仿真时间影响）。
  // 参数：无。
  // 返回：double，秒，steady_clock 起的单调秒，只保证差值有意义。
  // 副作用：无。
  double now_s() override;  // 单调秒

  // ---------------------------------------------------------------- 当前区域
  // 读定位/导航侧判定的当前所在区域（来源：cfg_.region_topic，Int32）。
  // 为什么由外部给而不是自己算：区域是"我在场地的哪一片"的空间判断，只有定位侧
  // （或 RFID 增益点）知道真实答案；决策层自己按坐标猜会与导航理解不一致。
  // 参数：无。
  // 返回：int — 0 own_low / 1 own_high / 2 mid / 3 enemy_low / 4 enemy_high；
  //       -1 = 还没收到过，或定位侧明确给了 -1（未知）。返回 -1 时决策层用自己的记账兜底。
  // 副作用：无，只加锁读 region_。
  int current_region() override;

  // ---------------------------------------------------------------- 局面量
  // 读己方基地血量（来源：/referee/summary 第 10 个元素，可选字段）。
  // 参数：无。
  // 返回：double — 血量点数；-1 = 发送方没给这个字段（未知），绝不是"基地满血"。
  // 副作用：无，只加锁读 base_hp_。
  double own_base_hp() override;

  // 读己方前哨的阵地控制度（来源：/referee/summary 第 11 个元素，可选字段）。
  // 参数：无。
  // 返回：double — 控制度（量纲以裁判协议 0x0101 的定义为准）；-1 = 未知。
  // 副作用：无，只加锁读 control_deg_。
  double own_control_deg() override;

  // ---------------------------------------------------------------- 接口统计
  // 取全部接口链路的数据流统计快照（供 1 Hz 发到 /sentry/iface_status）。
  // 参数：无。
  // 返回：std::vector<LinkStat>，按注册顺序（先出后入），每条含帧数/频率/年龄/丢弃数。
  // 副作用：会推进内部的统计窗口（每次调用代表"一个统计窗口结束"），所以别高频调用；
  //         节点里固定 1 Hz 调一次。
  std::vector<LinkStat> iface_report();

  // ---------------------------------------------------------------- 数据源守卫
  // 开启"实车模式"守卫：订阅 cfg_.data_source_topic，一旦发送方自称 "sim"，
  // 就把裁判快照置为无效（ref_.valid = false），让 Guard 立刻停车，并限流打 ERROR。
  // 为什么要它：节点参数 data_source=real 表示"这台上的是实车"，此时任何仿真数据
  // 都不许驱动它。开关不能只是"选话题"这么软，必须有一条硬保护。
  // 参数：无。
  // 返回：无。
  // 副作用：创建一条 String 订阅；此后收到 "sim" 会持续把 ref_.valid 压成 false。
  void enable_data_source_guard();

  // 查"是否听到过自称仿真"的发送方（供节点启动日志/接口统计展示）。
  // 参数：无。
  // 返回：true = 至少收到过一次 "sim" 声明。
  // 副作用：仅加锁读。
  bool sim_source_seen();


private:
  // 做一条链路的注册与计数。三条都是内部工具，调用方不用管。
  // 参数：name — Ports 侧语义名（与 ports.hpp 方法名一致，如 "referee"）；
  //       topic — 实际话题名；msg_type — 消息类型字符串；outbound — true = 发布，false = 订阅
  // 返回：无
  // 副作用：往 links_ 里追加一项
  void register_link(const std::string& name, const std::string& topic,
                     const std::string& msg_type, bool outbound);
  // 记一次"收到一帧"。**调用方必须已持有 mtx_**（名字里的 locked 就是这个意思）。
  // 参数：name — register_link 时用的语义名
  // 返回：无
  // 副作用：count 自增、窗口计数自增、刷新最近到达时刻
  void note_rx_locked(const std::string& name);
  // 记一次"发出/丢弃一帧"，内部自己加锁。
  // 参数：name — register_link 时用的语义名；dropped — true 表示这帧因内容非法被丢弃
  // 返回：无
  // 副作用：count（或 dropped）自增、刷新最近时刻
  void note_tx(const std::string& name, bool dropped = false);
  // 按语义名找链路，找不到返回 end()。调用方必须已持有 mtx_。
  std::vector<LinkStat>::iterator find_link_locked(const std::string& name);

  rclcpp::Node* node_;  // 非拥有节点指针，用来建 pub/sub 和取 now()/logger，调用方保证存活
  RosPortsConfig cfg_;  // 构造时的配置副本；改这个成员不影响已建好的 publisher

  // 下面 10 个 publisher 都在构造函数里按 cfg_ 建好，话题名见各自注释。
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;      // /goal_pose
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr cancel_pub_;               // /nav_cancel
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;             // /cmd_vel
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr mode_pub_;                 // /move_mode
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr spin_pub_;               // /cmd_spin
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr gimbal_pub_;   // /target_euler
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr fold_pub_;                 // /gimbal_fold_cmd
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr buy_ammo_pub_;             // /sentry/buy_ammo（写死）
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr buy_hp_pub_;               // /sentry/buy_hp（写死）
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr aim_pub_;        // /sentry/attack_cmd
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;

  // 下面全部是通过订阅回调更新的状态缓存，读写都要加 mtx_。
  mutable std::mutex mtx_;  // mutable：getter 是 const 语义也要能加锁；构造后不可拷贝
  BasePose pose_{};         // 位姿缓存：x/y 米、yaw 弧度、stamp_ms 为本机接收毫秒、valid 由 odom 回调置 true
  // 云台相对偏角，rad，= /yawmotor_angle 减去 cfg.gimbal_zero_offset
  // 仅供内部过洞对正判定；v6 的 RL 观测不包含此角度。
  double gimbal_rel_ = 0.0;
  int fold_state_ = kFoldUnknown;  // 0 未知/1 折叠中/2 已折叠/3 展开中/4 已展开
  GoalState nav_state_ = kGoalIdle;  // 导航状态缓存，0 idle/1 running/2 success/3 failure
  RobotHpState robot_hp_;
  bool have_robot_hp_ = false;
  FieldEventState field_event_;
  OutpostStatusState outpost_status_;
  bool have_outpost_status_ = false;
  GroundPosState ground_pos_;
  AllowanceState allowance_;
  RfidState rfid_;
  SentryInfoState sentry_info_;
  rm2027_interfaces::msg::RefereeSummary summary_;   // 最近一帧裁判总话题（权威入口）
  bool have_summary_ = false;
  OperatorCommand op_cmd_;  // 操作手指点缓存（0x0303 常驻，值变化时更新 since_s）
  RefereeSnapshot ref_{};   // 裁判快照缓存，字段见 ports.hpp；收到第一帧前 valid=false
  AimView aim_{};           // 自瞄视图缓存：最多 5 个目标，count=0 且 valid=false 表示没数据
  std::array<Observation::Enemy, 5> radar_enemies_{};
  std::array<Observation::Mate, 5> radar_mates_{};
  std::array<Observation::Outpost, 2> radar_outposts_{};
  int radar_kills_ = -1;
  FrameTransform nav_to_field_{};
  std::chrono::steady_clock::time_point radar_received_{};
  double radar_source_age_ms_ = 0.0;
  uint32_t radar_epoch_ = 0;
  uint64_t radar_sequence_ = 0;
  bool radar_received_valid_ = false;
  bool radar_typed_active_ = false;
  RadarTeamState radar_team_;
  double radar_age_locked() const;
  double input_age_locked(const char* name) const;
  bool request_purchase(bool ammo, int amount);
  void service_purchase();
  rm2027_interfaces::msg::SentryCommand purchase_command_;
  bool purchase_pending_ = false;
  bool purchase_ammo_ = false;
  double purchase_started_s_ = 0.0;
  double purchase_ready_s_ = 0.0;
  rclcpp::Publisher<rm2027_interfaces::msg::SentryCommand>::SharedPtr purchase_pub_;
  rclcpp::TimerBase::SharedPtr purchase_timer_;

  // 当前区域：-1 = 定位侧没给（未知），不要当成 own_low 用。
  int region_ = -1;
  // 局面量，来自 /referee/summary 的可选字段；-1 = 发送方没给（未知）。
  double base_hp_ = -1.0;
  double control_deg_ = -1.0;

  // 接口数据流统计（与 links_ 等长，下标一一对应）。
  std::vector<LinkStat> links_;      // 对外报出去的那张表
  std::vector<double> link_last_s_;  // 每条链路最近一帧的单调秒；<0 = 一帧都没收到过
  std::vector<uint64_t> link_win_;   // 当前统计窗口里收到的帧数（算 rate_hz 用）
  double link_win_start_s_ = 0.0;    // 当前统计窗口的起点，单调秒

  // 数据源守卫状态。
  bool sim_source_seen_ = false;   // 是否听到过发送方自称 "sim"
  bool guard_enabled_ = false;     // 是否已开启守卫（enable_data_source_guard 置位）
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr source_sub_;  // 数据源声明订阅
};

}  // namespace sentry_decide
