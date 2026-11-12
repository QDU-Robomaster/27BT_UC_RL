// 哨兵决策层：数据模型与配置
// 说明：本文件不依赖 ROS，训练环境也可以直接包含。
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace sentry_decide
{

// 统一的"没有值"哨兵（kNaN = NaN，Not a Number，非数字）。
// 需要参与加减乘除的 double 字段默认填它，避免"没值"被悄悄当成 0；读之前用 std::isnan 判一下。
// 纯占位字段（下标/id 之类）习惯用 -1 表示未知，不强求用 kNaN。
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// Only confirmed enemy ground robots can be named attack targets. Faction is
// supplied by the operator at startup: 0 unknown, 1 red, 2 blue.
inline bool is_attackable_enemy_robot(int robot_id, int own_faction)
{
  if (own_faction != 1 && own_faction != 2) return false;
  const int enemy_base = own_faction == 1 ? 100 : 0;
  const int role = robot_id - enemy_base;
  return role == 1 || role == 3 || role == 4 || role == 7;
}

// Vec2 — 二维点 / 二维向量。
// 单位 m，不带坐标系信息：场地系（图纸系，场地 28×15 m）和导航地图系都用它，
// 具体属于哪个系由使用现场决定，跨系之前先过 Config::field_to_map。
struct Vec2
{
  double x = 0.0;  // X 坐标，单位 m
  double y = 0.0;  // Y 坐标，单位 m
};

// 五个区域：区域只用来判断"要不要过洞"，不是几何多边形
// Region — 区域编号（0–4）。只做"车现在在我方/敌方半场的哪一侧"这种粗判，
// 决定该用哪个隧道对正点进洞；不是几何体，别拿它做几何运算。
enum Region : int
{
  kOwnLow = 0,      // 己方低处（我方半场、靠近自家一侧）
  kOwnHigh = 1,     // 己方高处（我方半场、靠近高地一侧）
  kMid = 2,         // 中央区域（场地中间一片）
  kEnemyLow = 3,    // 敌方低处（对面半场、靠近对面家一侧）
  kEnemyHigh = 4,   // 敌方高处（对面半场、靠近对面高地一侧）
  kRegionCount = 5  // 区域总数，用来开数组 / 校验下标，本身不是一个区域
};

// 点的语义分类：只给决策层分类用，不参与过洞判断
// Zone — 点的用途分类（0–6）。写点表时给每个 PointDef 打标记，保底和掩码按类别挑点。
// 与 Region 区别：Zone 说"这个点是干嘛用的"，Region 说"这个点在场地的哪一侧"。
enum Zone : int
{
  kZoneHome = 0,       // 家 = 补给区（同一处，一个 zone 管两件事）
  kZonePatrol = 1,     // 巡逻点（平时来回走的点）
  kZoneOutpost = 2,    // 前哨攻击位（打前哨时站的点）
  kZoneHole = 3,       // 洞口待命点（在洞附近守着 / 等过洞时机）
  kZoneDefend = 4,     // 回防点（我方半场，敌人压进来时回的位置）
  kZoneHarass = 5,     // 骚扰位（穿过洞去对面的落点）
  kZoneRetake = 6,     // 夺回点：我方前哨被对面占领后去夺回它的位置
  kZoneCount = 7       // 分类总数，用来开数组 / 校验下标
};

// 比赛阶段（局内战术阶段，不是裁判的 game_progress）
// 原"开局 0-3 s 凝固期"已取消：开局第一帧就随机选路上高地。
// bit0 保留不用，其余位序不变（0xF 仍表示"全部阶段"）。
// Phase — 战术阶段编号，同时就是位掩码的位序号（子集用 bit(phase) 表示，见 PointDef::phases）。
enum Phase : int
{
  kPhaseOutpost = 1,  // 前哨站（0 - outpost_lock_s，对方前哨未掉则继续）
  kPhasePost = 2,     // 前哨之后（巡逻/守洞口/回防）
  kPhaseLate = 3,     // 终局
  kPhaseCount = 4     // 阶段总数（kPhaseLate + 1），用来开数组 / 校验下标
};

// 决策来源
// Source — 这一帧决策是谁给的。写进 Decision::source，日志和回放靠它区分 RL 与保底。
enum Source : int
{
  kSrcFallback = 0,   // 保底：规则决策（不依赖 RL）
  kSrcRl = 1,         // RL：神经网络正常输出
  kSrcRlDegraded = 2  // RL 降级：RL 不可用或只拿到部分输出，按降级路径给的结果
};

// 雷达健康状态
// RadarState — 雷达数据新鲜度分档。由 radar_age_ms 和 Config 里两个阈值比较得出，
// 用来决定还敢不敢信雷达给的目标。
enum RadarState : int
{
  kRadarOk = 0,     // 正常：数据新鲜，可以照常用
  kRadarStale = 1,  // 陈旧：超过 radar_stale_ms 没更新，按"有延迟"降权使用
  kRadarLost = 2    // 丢失：超过 radar_lost_ms 没更新，当作没有雷达
};

// 仲裁策略
// Profile — RL 与保底分歧时听谁的（仲裁 = 把 RL 决策和保底决策摆一起比较后取一个）。
// 运行期由 Config::profile 选择，改配置即可切换，不用改代码。
enum Profile : int
{
  kProfileShadow = 0,  // 只听保底，记录 RL
  kProfileAssist = 1,  // 听 RL，分歧记录
  kProfileSafe = 2     // 分歧听保底
};

// PointDef — 点表里的一条记录：一个可以导航过去的点。
// 坐标为场地系，单位 m。RL 只在 Decision::target_point 里输出点的 id，Guard 再拿这里的
// region / zone / phases 做合法性过滤（例如不许跨区域乱跳、不许去对方半场）。
struct PointDef
{
  int id = -1;                  // 点唯一 id（-1 = 未填）；Decision::target_point 就填这个
  Vec2 pos;                     // 点的位置，场地系，单位 m
  int region = -1;              // 五个区域之一；-1 = 未指定（不进掩码，等你填）
  int zone = kZoneHome;         // 语义分类
  uint32_t phases = 0xFu;       // bit(Phase)
  bool enemy_half = false;      // 是否属于"对方半场"（S2 骚扰白名单）
};

// TunnelDef — 一段洞（穿越通道）的定义，只描述几何。
// 过洞是固定五段流程：导航到入口对正点 → 折叠云台 → 导航到出口对正点 → 展开云台 → 交回常规导航。
// 这里给的是几何：四个角点算闸线/净宽，align 两个对正点是进洞出洞的导航目标。
struct TunnelDef
{
  std::string name;               // 隧道名，日志和配置里用，不参与逻辑
  std::array<Vec2, 4> corners{};  // 任意朝向四边形
  Vec2 center;                    // 几何中心，场地系 m，用来算"离哪个洞近"和排序
  Vec2 align[2];                  // 两个对正点，不分前后
  // 每个对正点服务哪个区域：车在哪个区域，就用该区域对应的那个对正点进洞。
  // 例：align_region = {own_high, mid} → align[0] 是 own_high 侧入口、align[1] 是 mid 侧。
  int align_region[2] = {kOwnHigh, kMid};  // align[0]/align[1] 各自服务的 Region
};

// Operation — 一条"场外操作"指令（买弹 / 买血 / 复活 / 切姿态）。
// 由裁判系统或客户端执行，带幂等号：重发同一条不会重复生效（远程兑换本身有延迟）。
struct Operation
{
  uint8_t type = 0;       // 0 无 / 1 增益点购弹 / 2 远程购弹 / 3 远程回血 /
                          // 4 普通复活 / 5 立即复活 / 6 切姿态
  uint16_t param_a = 0;   // 弹量 / 姿态 / 站点（跟着 type 解释）
  bool param_b = false;   // 强化
  uint32_t id = 0;        // 幂等号
};

// Decision — 高层决策的一帧，也就是 RL 的输出格式：13 个整数（含等价于 0/1 的开关）。
// 数据流：RL（或保底）产出 Decision → 仲裁 → Guard 安全过滤 → 才下发给执行层。
// 操作手小地图指令（0x0303：服务器 5 连发后 1Hz 持续重发最后一次 = 常驻指令，
// 只有操作手的新点击才替换旧值，协议无"撤销"）。只消费指点坐标（发点），
// 点机器人头像/键值/来源不在接口内。适配层只报告数值与其变化时刻，
// 超时/生效策略由决策层（Config::operator_cmd_timeout_s）决定。
struct OperatorCommand
{
  bool valid = false;        // 存在有效指令（裁判活着且坐标非零）
  double x = 0.0;            // 场地系坐标 m
  double y = 0.0;
  double since_s = -1.0;     // 指令数值最后一次变化的单调秒；-1 = 还没收到过
};

struct Decision
{
  int target_point = -1;    // 点表 id；-1 = 原地保持
  int tunnel_id = -1;       // 隧道下标；-1 = 不过洞
  uint8_t target_type = 0;  // 0 无 / 1 机器人 / 2 前哨 / 3 基地
  uint16_t target_id = 0;   // 目标编号：机器人填雷达 id；前哨 0 = 己方 / 1 = 对方
  bool fire_allowed = false;  // 是否允许开火（Guard 已确认此刻可扣扳机）
  bool free_fire = false;   // 目标由自瞄自选（退化模式）
  bool buy_ammo = false;    // 请求购买弹药（裁判/客户端执行，远程兑换有延迟）
  bool buy_hp = false;      // 请求购买血量
  bool op_goal = false;     // 操作手指点坐标生效：NavAction 直接以此坐标为目标（不查点表/隧道）
  double op_goal_x = 0.0;   // 指点坐标 x，m（op_goal 时有效）
  double op_goal_y = 0.0;   // 指点坐标 y，m
  Operation op;             // 场外操作明细（买弹/买血/复活/切姿态），与上面两个 buy_* 互补
  // 元数据
  uint32_t obs_seq = 0;     // 对应观测的序号，用来把 obs 与 action 对齐
  uint32_t stamp_ms = 0;    // 决策生成时刻，单位 ms（与观测同一时钟源，用来算延迟）
  int source = kSrcFallback;  // 决策来源，取值见 Source
};

// 能力开关：换队伍/换实现时只改这里与话题映射
// Capabilities — 描述"这套底层实现支持哪些能力"。决策层不预设能力，先看开关再决定发不发
// 某条指令（例如没有折叠指令，过洞流程就退化成不折叠）。
struct Capabilities
{
  bool has_fold = false;            // 折叠指令是否存在
  // 【已验证 · 死配置】下面 5 个开关**解析了但全工程没有一行逻辑读它们**，
  // 只在 config_loader 里存进 Config、在 core_test 里被赋值。
  // 保留原因：它们是给接口组填的"能力问卷答案"，等 NAV-03/04/06 书面确认后
  // 才会真正接线（例如 has_nav_enable 一旦为真，过洞段要先关导航再接管速度）。
  // 在那之前它们不影响任何行为，别以为改了会有效果。
  bool has_fixed_frame = true;      // 导航是否有"固定朝向 frame"（NAV-04，未接线）
  bool has_nav_enable = false;      // 是否有导航使能开关（NAV-06，未接线）
  bool nav_idle_guard = false;      // 取消 Goal 后是否要等一段稳定期
  double nav_idle_s = 0.5;          // 上面那段稳定期多长，单位 s
  bool has_spin = false;            // 是否有自旋叠加
  bool yaw_from_gimbal_frame = true;  // yaw 是否来自云台 frame
  int velocity_frame = 0;           // 0 = 世界系, 1 = 车体系
  bool has_goal_orientation = true; // 导航 Goal 是否支持指定朝向
};

// 场地系（STL/图纸，单位 m）→ 导航地图系
// 右手系到右手系只需要：绕原点旋转 dyaw → 平移 (dx, dy)
// FrameTransform — 两个坐标系之间的 2D 刚体变换（旋转 + 平移，无缩放）。
// 通用几何函数对disabled按恒等处理；nav_to_field单独要求enabled，否则定位无效且不发目标。
struct FrameTransform
{
  bool enabled = false;  // nav_to_field: false表示尚未标定，必须停车
  double dx = 0.0;       // 平移量 x，单位 m
  double dy = 0.0;       // 平移量 y，单位 m
  double dyaw_deg = 0.0; // 旋转量，单位度，逆时针为正
};

// Config — 决策层的全部可调参数 + 配置表（一份 yaml 大致对应这个结构）。
// 加载后当常量用，运行期不改；标"已废弃"的字段只为兼容旧配置保留，别再依赖。
// 话题表：抽象 Port → 具体话题名。
// 为什么单独抽出来：**仿真数据和实车数据走不同的话题名**，由节点参数 data_source 二选一
// （见 Config::topics_sim / topics_real）。这样"接仿真"和"接实车"是同一个决策层、
// 同一套消息契约，只是接线表不同；不允许也不需要绕到进程内直接注水。
// 这里只有字符串，不含任何 ROS 类型 —— 解析在 config 层（config_loader），
// 填进适配层在 main.cpp，所以本文件仍然不依赖 ROS。
struct TopicMap
{
  std::string nav_goal;       // 导航目标点（发布）：PoseStamped，map 系
  std::string nav_status;     // 导航状态（订阅）：Int32 0 idle/1 running/2 success/3 failure
  std::string nav_cancel;     // 取消导航（发布）：Empty
  std::string cmd_vel;        // 底盘速度（发布）：Twist
  std::string chassis_mode;   // 底盘模式（发布）：Int32
  std::string spin;           // 小陀螺自转（发布）：Float32
  std::string odom;           // 位姿（订阅）：Odometry
  std::string region;         // 当前区域（订阅）：Int32 0–4，-1 未知
  std::string gimbal_angle;   // 云台 yaw 实际角（订阅）：Float32，rad
  std::string gimbal_target;  // 云台欧拉目标（发布，当前不发）：Float32MultiArray(9)
  std::string fold_cmd;       // 折叠指令（发布）：UInt8 1 折叠 / 2 展开
  std::string fold_state;     // 折叠状态（订阅）：Int32 0–4
  std::string referee;        // 裁判摘要（订阅）：Float64MultiArray(10 或 12)
  std::string aim_cmd;        // 自瞄指令（发布）：Int32MultiArray(4)
  std::string aim_view;       // 自瞄视图（当前未订阅）：Int32MultiArray(4)
  std::string aim_targets;    // 自瞄跟踪列表（订阅）：Float64MultiArray 变长
  std::string buy_ammo;       // 买弹意图（发布）：Int32
  std::string buy_hp;         // 买血意图（发布）：Int32
  std::string radar;          // 雷达快照（订阅）：SentryRadarSnapshot
  std::string radar_frame_id; // 雷达快照要求的 header.frame_id，不匹配整帧丢弃
  std::string data_source;    // 数据源声明（订阅）：String，"sim" / "real"
  std::string iface_status;   // 接口数据流统计（发布）：String，JSON，1 Hz

  // 做什么：把本表里所有**必填**话题名做一遍非空检查。
  // 参数：err — 输出，第一个空字段的名字；成功时不改。
  // 返回：true = 全部非空；false = 有空字段（err 里是字段名，比如 "referee"）。
  // 副作用：失败时写 err。
  bool all_named(std::string& err) const
  {
    struct Item { const char* n; const std::string* v; };  // 名字 + 值，便于报错定位
    const Item items[] = {
        {"nav_goal", &nav_goal}, {"nav_status", &nav_status}, {"nav_cancel", &nav_cancel},
        {"cmd_vel", &cmd_vel}, {"chassis_mode", &chassis_mode}, {"spin", &spin},
        {"odom", &odom}, {"region", &region}, {"gimbal_angle", &gimbal_angle},
        {"fold_cmd", &fold_cmd}, {"fold_state", &fold_state}, {"referee", &referee},
        {"aim_cmd", &aim_cmd}, {"aim_targets", &aim_targets},
        {"buy_ammo", &buy_ammo}, {"buy_hp", &buy_hp}, {"radar", &radar},
        {"radar_frame_id", &radar_frame_id}, {"data_source", &data_source},
        {"iface_status", &iface_status}};
    for (const auto& it : items)
    {
      if (it.v->empty())
      {
        err = it.n;
        return false;
      }
    }
    return true;
  }
};

// 做什么：给出"仿真/实车"两套话题表的出厂默认值（与当前临时契约一致）。
// 返回：TopicMap，字段全部填好、可直接用。
// 副作用：无。
inline TopicMap default_topic_map()
{
  TopicMap t;
  t.nav_goal = "/goal_pose";
  t.nav_status = "/nav_status";
  t.nav_cancel = "/nav_cancel";
  t.cmd_vel = "/cmd_vel";
  t.chassis_mode = "/move_mode";
  t.spin = "/cmd_spin";
  t.odom = "/odom";
  t.region = "/current_region";
  t.gimbal_angle = "/yawmotor_angle";
  t.gimbal_target = "/target_euler";
  t.fold_cmd = "/gimbal_fold_cmd";
  t.fold_state = "/gimbal_fold_state";
  t.referee = "/referee/summary";
  t.aim_cmd = "/sentry/attack_cmd";
  t.aim_view = "/sentry/aim_view";
  t.aim_targets = "/sentry/aim_targets";
  t.buy_ammo = "/sentry/buy_ammo";
  t.buy_hp = "/sentry/buy_hp";
  t.radar = "/sentry/radar_snapshot";
  t.radar_frame_id = "referee_field";
  t.data_source = "/sentry/data_source";
  t.iface_status = "/sentry/iface_status";
  return t;
}

struct Config
{
  Capabilities caps;              // 底层能力开关，见 Capabilities
  FrameTransform nav_to_field;  // 一次红方导航 map → 固定裁判坐标标定 T；蓝方由适配层组合 S∘T
  FrameTransform field_to_map;  // 仅兼容旧配置的离线点表迁移；新部署必须关闭

  // 安全阈值
  double depth_limit_m = 4.0;      // 已废弃：不再拦点（仅兼容旧配置）
  double gate_clear_m = 0.5;       // 打人位到闸线的最小距离
  // 【已验证 · 你判断正确】下面 4 个**全是死配置**：只在 config_loader 解析 + 校验、
  // 在 tunnel_test 里被赋值，没有任何一行逻辑读它们。实测 grep 结果就是"2 处引用"，
  // 且两处都不是消费者。车速闭环、横向容差、对正容差、车宽膨胀都属于导航侧
  // （interface_requirements.md："决策层不直接发速度、不做路径规划"）。
  // 留着只为兼容旧配置不报错；不要指望改它们能改变过洞行为。
  // 注：真正的过洞几何约束在 decision.yaml 的隧道表里（洞宽/洞高由对正点与区域绑定体现）。
  double cross_speed_mps = 0.25;   // 过洞爬行速度（已废弃，导航侧决定）
  double lateral_tol_m = 0.03;     // 过洞横向容差（已废弃）
  double yaw_tol_deg = 2.0;        // 对正容差（已废弃）
  double vehicle_width_m = 0.592;  // 车宽（已废弃，导航自己知道）

  // 补给 / 回血 / 买弹
  double hp_home_ratio = 0.30;    // HP 低于此比例 → 回家补血
  int ammo_supply_min = 100;      // 弹丸低于此数 → 去补给点免费领
  int ammo_buy_min_shots = 50;    // 弹丸低于此数、且有钱 → 直接买
  int ammo_buy_min_coins = 150;   // 余额低于此数不买
  int ammo_buy_rounds = 100;      // 每次买多少发
  double supply_cooldown_s = 60.0; // 补给区免费领弹的周期（规则：60 s 一次）
  int supply_claim_delta = 80;     // 弹数一次跳增多少算"刚领过"（领 100 发，留余量）
  double supply_lead_s = 15.0;     // 提前多少秒去补给点（赶在可领的时刻到）
  double supply_wait_max_s = 30.0; // 已经站在补给点时，剩余等待不超过这个值就原地等
  // 买血 / 脱战
  double hp_home_max_dist_m = 8.0;  // 家比这更远、又在交火 → 不硬闯回去，先脱战再花钱买血
  double hp_buy_ratio = 0.50;      // HP 低于此比例才考虑买血
  int hp_buy_min_coins = 0;      // 余额下限
  int hp_buy_amount = 1;         // 每次买多少血
  double patrol_dwell_s = 15.0;    // 巡逻：每个点待够这么久（或到达）才换下一个
  double combat_hp_drop_s = 3.0;   // 掉血后多少秒内算"仍在交战"
  double combat_enemy_m = 5.0;     // 敌人多近算"交战"
  double buy_need_peace_s = 1.5;   // 要买弹/买血，必须连续脱战这么久
  double disengage_min_enemy_m = 6.0;   // 脱战点理想上离敌人这么远（不够远会降权）
  double disengage_max_travel_m = 6.0;  // 脱战点最远跑这么远（为了能迅速回战）
  double disengage_keep_region_m = 0.8; // 同区域优先的权重（相对"远离敌人"）
  double region_tag_radius_m = 1.0;     // 已废弃：区域由导航给（Ports::current_region），不再自己校正

  // 交战
  double engage_dist_m = 8.0;      // 敌人进这个距离就算"贴上来了"：停打前哨先打人
  double lock_hold_s = 3.0;        // 锁定目标从雷达消失后还继续打多久

  // 时间
  double pose_stale_ms = 500.0;
  double aim_stale_ms = 300.0;
  double fold_stale_ms = 1000.0;
  double nav_timeout_s = 25.0;
  double nav_retry_s = 5.0;
  double ref_stale_ms = 2000.0;    // 裁判数据超过这么久没更新 → 降级（停车/停火）
  double operator_cmd_timeout_s = 60.0;  // 操作手指点生效时长；超时回落常规选点。<0 = 常驻到被新点击替换
  double battery_home_ratio = 0.20; // 电量低于此比例 → 强制回家（阈值待确认）
  double battery_stop_ratio = 0.10; // 电量低于此比例 → 原地停车（阈值待确认）
  double hp_resume_ratio = 0.60;   // 回家后血量回到这里才解除"回家"锁存（旧决策层的 resume 阈值）
  int ammo_resume_min = 200;       // 回家后弹量回到这里才解除锁存
  int rule_ammo_home_min = 50;     // BBT 保底低弹回家阈值
  int rule_ammo_resume_min = 150;  // 保底回家锁存解除的弹量阈值
  double outpost_lock_s = 120.0;   // 已废弃：锁定改为"对面哨未被推掉"，保留仅兼容旧配置
  double rl_timeout_ms = 500.0;    // RL 决策过期
  double radar_stale_ms = 300.0;   // 雷达超这么久没更新 → 判"陈旧"（kRadarStale），单位 ms
  double radar_lost_ms = 1000.0;   // 雷达超这么久没更新 → 判"丢失"（kRadarLost），单位 ms
  double switch_dwell_s = 2.0;     // 换点最小驻留
  int switch_confirm_frames = 3;   // 换点需连续一致帧数

  // RL 自动弃用（比赛中无人切换，靠系统自己兜）
  int rl_reject_limit = 25;        // 不同观测序号的连续非法 RL 请求数
  double rl_cooldown_s = 10.0;     // 弃用后进入影子恢复检查
  int rl_recover_samples = 3;      // 连续有效的新决策才恢复接管
  double match_restart_confirm_s = 2.0; // 持续准备/自检/倒计时后才确认新一局

  // 运行模式
  int side_choice = 0;             // 进攻侧：0 = 走左（默认）, 1 = 走右
  int profile = kProfileAssist;    // 仲裁策略，取值见 Profile
  int strategy = 0;                // 0 = S1（不过洞）, 1 = S2（过洞）
  int start_region = 0;            // 开局所在区域：固定 own_low（我方家旁边的低处）

  // 配置表
  std::vector<PointDef> points;    // 点表：所有可导航过去的点
  // BBT 风格巡逻环；未配置时使用这组默认点，保底规则不依赖 RL 点掩码。
  std::vector<int> patrol_point_ids;
  std::vector<TunnelDef> tunnels;  // 隧道表：下标即 Decision::tunnel_id

  // 用户已指定的战术高地矩形：[10,18]×[0,15]；用于防守与RL判定。
  // 这是战术范围，不是 Arena 物理台面的碰撞轮廓；两者不互相覆盖。
  // 附加判据：离高地侧对正点和任一前哨都 < high_ground_near_m。
  std::vector<Vec2> high_ground;   // 高地多边形顶点（场地系，单位 m），空 = 未填
  double high_ground_near_m = 3.0;   // 附加判据的距离阈值
  // 前哨位置（场地系）：下标 0 = 己方前哨, 1 = 对方前哨。判定高地附加条件用。
  std::vector<Vec2> outposts;      // 前哨坐标（场地系，单位 m），下标 0 己方 / 1 对方
  // 雷达给的敌人相对坐标是哪个系：0 = 车体系（x 前 / y 左），1 = 世界系。TO_FILL，待与雷达确认。
  int enemy_rel_frame = 0;

  // 接线表：data_source=sim 用 topics_sim，=real 用 topics_real。
  // 两套默认值相同（都等于当前临时契约的话题名）；实车真名一旦确认，只改 yaml 的 topics.real。
  TopicMap topics_sim = default_topic_map();   // 仿真/模拟数据源的话题表
  TopicMap topics_real = default_topic_map();  // 实车真实数据源的话题表
};

// 一帧观测：扁平化，便于序列化给 RL
// Observation — 观测结构体（一帧 = 一个对象）：wire为v7-103，旧结构字段可供BT内部使用，动作掩码变长。
// 单位约定：距离一律 m，角度一律 rad，时间一律 s（名字里带 _ms 的按 ms），比例 0–1。
// 未知用 -1 或 kNaN；嵌套数组里 known=false 的槽位表示这帧没数据，别读其余字段。
// 官方四态控制，保留 GlobalUnitStatus 的 1..4 编码；0 表示未知。
struct OutpostState
{
  int hp = -1;
  int status = 0;  // 1己方完全 / 2己方临时 / 3对方临时 / 4对方完全
  double source_age_ms = -1;  // 客户端样本年龄；未知/过期时不提供事实
  bool activation_known = false;
  int32_t activation_time_s = 0;  // 官方有符号参数；未知与已知0用known区分
  double activation_age_ms = -1;
};

struct RadarTeamState
{
  bool macro_known = false;
  int coins = -1, cumulative_coins = -1;
  uint32_t gain_word = 0, detection_control_word = 0; // 官方0x0A04原始对方视角
  int sentry_posture = -1;
  bool armor_known = false;
  uint16_t armor_x_mm = 0, armor_y_mm = 0, armor_radius_mm = 0;
};

// Referee values used by the tactical policy. -1 means no fresh authoritative value.
struct TacticalState
{
  double fortress_allowance = -1, posture = -1, strengthened = -1, posture_remain_s = -1;
  double can_free_respawn = -1;  // -1未知、0不可确认、1可确认
  double can_buy_respawn = -1;
  double respawn_cost_coin = -1;  // 直接使用官方报价，0也是合法值
  // 固定顺序：进攻、防御、移动；弱化前剩时与强化额度分别保存。
  std::array<double, 3> posture_normal_remain_s{{-1, -1, -1}};
  std::array<double, 3> posture_strengthened_remain_s{{-1, -1, -1}};
  double out_of_combat = -1, exchangeable = -1, remote_ammo_times = -1, remote_hp_times = -1;
  double enemy_base_hp = -1, enemy_control = -1, damage_difference = -1;
  double own_outpost_control = -1, enemy_outpost_control = -1;
  double supply_active = -1, small_energy = -1, big_energy = -1, highland_gain = -1;
  double supply_rfid = -1, own_outpost_rfid = -1, enemy_outpost_rfid = -1;
  double base_rfid = -1, fortress_rfid = -1;
  std::array<double, 3> mate_hp{{-1, -1, -1}};
  std::array<Vec2, 3> mate_pos{};
  std::array<bool, 3> mate_position_known{};  // 重装、3号、4号分别有效
  bool mates_known = false;
  bool purchase_busy = false;
  int faction = 0;  // 0 unknown / 1 red / 2 blue
};

struct Observation
{
  TacticalState tactical;
  RadarTeamState radar_team; // 接收保留，v8 actor尚未包含；升级schema时显式加入
  double aim_age_ms = -1;
  uint32_t seq = 0;         // 观测序号，单调递增，用来和 Decision::obs_seq 对齐
  uint32_t stamp_ms = 0;    // 采集时刻，单位 ms

  // 自机
  double hp = 0.0;              // 当前血量（HP，Hit Point）
  double hp_max = 1.0;          // 血量上限，用来算比例（默认 1.0 只是占位，别当真实上限）
  int shots = 0;                // 剩余弹丸数，单位发
  bool alive = false;           // 自己是否存活
  Vec2 pos;                     // 自己在 referee_field 的位置，单位 m
  double chassis_yaw = 0.0; // 兼容内部字段名，实车是导航虚拟yaw，v6不发布此值     // 车头朝向（世界系）
  double gimbal_relative = 0.0; // 云台相对角
  bool fold_ready = true;  // 无折叠机构或已确认展开；不占用 RL 维度
  bool folded = false;          // 云台/机构是否处于折叠状态（过洞时要折叠）
  int region = kOwnLow;         // 当前所在区域，取值见 Region
  bool enemy_on_high = false;   // 有敌人踩进了高地多边形（= 入侵高地）
  bool pose_valid = false;      // 定位是否有效；无效时暂停依赖距离的选点
  bool on_high = false;         // 是否站在高地上（由 high_ground 多边形判；未填时恒 false）
  int phase = kPhaseOutpost;    // 当前战术阶段，取值见 Phase
  bool nav_running = false;     // 导航是否正在跑（有活动 Goal）

  // 时间
  double t_match_s = 0.0;        // 开赛至今的时间，比赛秒
  double phase_remain_s = 0.0;   // 当前阶段还剩多久，单位 s

  // 前哨（0 = 己方, 1 = 对方）
  // Outpost — 单个前哨站的状态快照。场上两个：outposts[0] 己方、outposts[1] 对方。
  struct Outpost
  {
    int owner = 0;      // 0 未知 / 1 己方 / 2 对方 / 3 争夺
    int hp = -1;        // -1 未知
    int control = 0;    // 占领进度，0–100（%）；0 = 没人推进
    bool alive = false;  // 是否还在场（没被推掉）
    bool known = false;  // 这帧是否拿到有效数据；false 时上面几个字段别信
  } outposts[2];  // 下标 0 = 己方前哨, 1 = 对方前哨

  // 局面
  double base_hp = -1.0;     // 基地血量；-1 = 未知
  double control_deg = -1.0;  // 控制度，单位度（规则里的控制进度，0–360）；-1 = 未知
  int coins = -1;            // 剩余金币，用于买弹 / 买血；-1 = 未知

  // 队友（存活/类型/相对位置/分路）
  // Mate — 队友快照：只知道活着没、相对位置、走哪条路，不带具体 id。
  struct Mate
  {
    bool alive = false;  // 是否存活
    bool known = false;  // 这帧是否有该槽位的有效数据
    Vec2 rel;            // 相对坐标，单位 m（参考系同敌人 rel，见 enemy_rel_frame）
    int lane = 1;  // 0 左 / 1 中 / 2 右
  } mates[5];  // 队友槽位，空槽位 known = false
  // 【已验证 · 你判断正确】2027 阵容是 1 重装 / 3 步兵 / 4 步兵 / 6 空中 / 7 哨兵
  // （引擎 snapshot["roster"] = {"blue":[1,3,4,6,7]}，与官方 rules.adaptations.roles 一致），
  // 全场只有 4 台地面队友，其中哨兵是自己 → **地面队友实际只有 3 台**。
  // 现在的处理：数组仍留 5 个槽位（消息类型 SentryRadarMate[5] 固定），
  // 但适配层 roles={1,3,4,6,7} 且仿真桥**跳过 aerial(slot 6)**，所以槽位 3 恒空、
  // 槽位 4 恒空。无人机完全不进观测——它打不到，而且会让"最近敌人"选到打不死的目标。
  // 它对基地/前哨的伤害通过裁判的前哨血量/基地血量间接反映，不需要单独观测。

  // 敌人
  // Enemy — 敌人快照。rel 是相对坐标，不是绝对点。
  struct Enemy
  {
    bool visible = false;  // 这帧是否被看到（看得到不代表活着）
    bool known = false;    // 这帧是否有该槽位的有效数据
    int type = 0;          // 兵种编号；0 = 未知，具体标号见雷达接口
    int id = 0;            // 雷达 id，用来锁定 / 追踪；0 = 没有
    Vec2 rel;              // 相对坐标，单位 m（系由 Config::enemy_rel_frame 指定）
    // 死活：雷达按灯条判（TO_FILL——雷达侧接口未接，alive_known 恒 false）
    // alive_known=false 表示"不知道死活"，绝不能当成死
    bool alive = true;     // 估计是否存活；只有 alive_known=true 时才可信
    bool alive_known = false;  // 死活是否已知（当前恒 false：雷达灯条判死还没接）
    int hp = -1, allowance = -1; // 独立于位置是否已知；-1为未知
    bool buff_known = false;
    uint8_t healing_buff = 0, defence_buff = 0, negative_defence_buff = 0;
    uint16_t cooling_buff = 0, attack_buff = 0;
    int major_status = -1; // 官方0x0A05: 0存活/1战亡/2无敌/3无敌且虚弱
  } enemies[5];  // 五个敌人槽位，空槽位 known = false

  // 自瞄跟踪（B 系，来自 target_frame）
  // AimObs — 自瞄当前跟踪目标的信息。只看前 aim_count 条，后面是脏数据。
  struct AimObs
  {
    bool tracking = false;     // 是否正在跟踪某个目标
    int id = 0;                // 目标 id（自瞄 / 雷达 id）
    double distance_m = 0.0;   // 目标距离，单位 m
    double bearing_body = 0.0; // 目标方位角，单位 rad（车体系）
  } aim[5];  // 自瞄跟踪槽位
  int aim_count = 0;  // aim[] 里有效条目数（0–5）

  // 雷达与动作历史
  // 补给与交战（给 RL 判断"该不该去领弹/买弹/脱战"）
  double since_supply_s = -1.0;   // 距上次领到弹多久；-1 = 未知
  bool supply_ready = true;       // 现在去补给区能不能领到（由弹数跳增估计）
  double dist_home = -1.0;        // 到家/回血点的距离
  double dist_supply = -1.0;      // 到补给点的距离
  double since_hp_drop_s = 1e9;   // 距上次掉血多久（估算脱战）
  double dist_nearest_enemy = -1.0; // 最近已知/自瞄敌人的距离；-1 = 无
  bool in_combat = false;         // 是否处于交战（掉血中或敌人很近）

  // 击杀（雷达灯条判死累计；TO_FILL，雷达未接时 kill_count=-1）
  int kill_count = -1;            // 雷达灯条累计击杀；-1 = 未知
  double since_kill_s = -1.0;     // 距上次确认击杀多久；-1 = 未知

  int radar_state = kRadarOk;   // 雷达健康状态，取值见 RadarState
  double radar_age_ms = 0.0;    // 雷达数据上次更新距今多少 ms
  double ref_age_ms = 0.0;      // 裁判数据新鲜度（超过 ref_stale_ms 就降级）
  int nav_state = 0;            // 导航目标状态：0 idle / 1 running / 2 success / 3 failure
  double battery_ratio = -1.0;  // 电量比例；-1 = 未知
  double power_limit_w = -1.0;  // 底盘功率上限；-1 = 未知
  double action_age_s = 0.0;    // 上一帧动作下发距今多少 s（超 rl_timeout_ms 视为过期）
  int switch_count_5s = 0;      // 最近 5 s 内的换点次数（抖动检测）
};

// 动作掩码：由 BT 计算，RL 只消费
// 术语：BT — BehaviorTree，行为树（这里的哨兵行为树）；Mask 就是行为树算出来交给 RL 的"可选项"。
// allowed_targets **只装机器人 id**（雷达 id，直接可用）。
// **前哨不进掩码列表**：用 Decision.target_type=2 + target_id=0(己方)/1(对方) 选择。
constexpr int kMaskTargetOutpostBase = 65536;   // 已废弃：旧 outpost token，保留仅为兼容编译
// Mask — 一帧动作掩码：把 RL 的输出限制在当前确实可选的范围内（白名单 + 布尔许可）。
// RL 只在这套范围里挑，Guard 事后还会再校验一遍，两层都不放行的动作会被改写。
struct Mask
{
  std::vector<int> allowed_points;    // 可选目标点 id（PointDef::id）白名单
  bool allow_free_fire = false;       // 是否允许自瞄自选目标
  // 此刻是否存在可开火的目标（指定目标或自由交火）。
  // 与 allow_free_fire 的区别：free_fire 是"允许自瞄自选"，allow_fire 是"现在可以扣扳机"。
  bool allow_fire = false;
  bool allow_buy_ammo = false;  // 现在买弹是否合理（弹少、有钱、脱战）
  bool allow_buy_hp = false;    // 现在买血是否合理（血少、有钱、脱战）
  std::vector<int> allowed_targets;   // 可打目标 id 白名单（只含机器人，不含前哨）
  std::vector<int> allowed_tunnels;   // 可选隧道下标（Config::tunnels 的下标）
};

// PlanState — 保底决策和过洞之间共享的跨帧记忆，集中保存在 Context。
// ReactiveSequence 抢占会 halt 后续动作，但不销毁节点；共享战术记忆不随单个动作清理。
struct PlanState
{
  int phase = kPhaseOutpost;   // 当前战术阶段，取值见 Phase
  bool outpost_down = false;   // 兼容旧回放字段；保底不再写入或依赖该单向锁存
  bool home_latched = false;   // 回家/补给任务锁存（低阈值触发，高阈值才解除）
  bool opening_high_reached = false;  // 定位/过洞证实已从出生低地登上高地
  int rule_committed_point = -1;
  double rule_point_since_s = -1.0; // 本机单调时间；裁判慢更新不冻结巡逻计时
  int tunnel_lock_id = -1;     // 正在过的洞（>=0 表示五段流程进行中，此期间不许换洞/换点）
  int tunnel_lock_point = -1;  // 上锁时锁定的目标点（穿完洞之前一直用它，避免被改成 -1）
  int side = -1;          // 进攻侧：0 = S2L（近侧隧道）, 1 = S2R（远侧隧道）, -1 = 未选
  int current_region = kOwnLow;  // 车当前所在区域，取值见 Region
  double phase_enter_s = 0.0;    // 进入当前阶段的时刻，比赛秒（用来算阶段驻留）
  int last_point = -1;           // 上一个真正下发的目标点 id；-1 = 还没有
  double last_point_s = 0.0;     // 上一个目标点下发/到达的时刻，比赛秒
  int pending_point = -1;        // 待确认的候选点 id；-1 = 没有候选
  int pending_count = 0;         // 候选点连续一致的帧数（到 switch_confirm_frames 才换）
  int switch_count = 0;          // 窗口内换点次数（防抖用）
  double switch_window_s = 0.0;  // 换点计数的窗口长度，单位 s
  bool supply_override = false;  // 补给任务临时接管中（压过常规选点）
  double last_supply_credit_s = 0.0; // 最近领取包含的整分钟额度
  double last_supply_s = -1e9;   // 上次领到弹的时间（比赛秒）
  int last_shots = -1;           // 上一帧弹数，用来检测"刚领到"
  int lock_enemy_id = 0;         // 锁定中的敌人 id（打死为止）；0 = 没锁
  double lock_seen_s = -1e9;     // 上次看到该目标的时间
  double last_kill_s = -1e9;     // 上次确认击杀的时间
  int last_kill_count = -1;      // 上一帧击杀数，用来检测"刚击杀"
  bool supply_ready = true;      // 现在去补给点能不能领到
  double last_hp = -1.0;         // 上一帧血量
  double last_hp_drop_s = -1e9;  // 上次掉血的时间（估算脱战）
};

}  // namespace sentry_decide
