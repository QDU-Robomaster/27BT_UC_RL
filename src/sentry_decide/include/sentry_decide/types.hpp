// 哨兵决策层：数据模型与配置
// 说明：本文件不依赖 ROS，训练环境也可以直接包含。
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "sentry_decide/nav_degrade_guard.hpp"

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
// Zone — 点的用途分类（0–6）。写点表时给每个 PointDef 打标记，Goal 按类别约束最终点。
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
  kPhaseOutpost = 1,  // 前哨站（对方前哨未掉则继续）
  kPhasePost = 2,     // 前哨之后（巡逻/守洞口/回防）
  kPhaseLate = 3,     // 终局
  kPhaseCount = 4     // 阶段总数（kPhaseLate + 1），用来开数组 / 校验下标
};

// 仅 RL 可以生成动作；暂停状态不提交 A/B/C 意图。
enum Source : int { kSrcPaused = 0, kSrcRl = 1 };

// 雷达健康状态
// RadarState — 雷达数据新鲜度分档。由 radar_age_ms 和 Config 里两个阈值比较得出，
// 用来决定还敢不敢信雷达给的目标。
enum RadarState : int
{
  kRadarOk = 0,     // 正常：数据新鲜，可以照常用
  kRadarStale = 1,  // 陈旧：超过 radar_stale_ms 没更新，按"有延迟"降权使用
  kRadarLost = 2    // 丢失：超过 radar_lost_ms 没更新，当作没有雷达
};

// 统一四态三段轨迹估计状态（RobotTrackEstimator）
enum TrackState : int
{
  kTrackFresh = 0,     // 当前帧有雷达或视觉量测更新，visible=1
  kTrackCoasting = 1,  // 丢失 0 < age <= 1.5 s，阻尼外推，仍可进可打名单与预瞄
  kTrackMemory = 2,    // 丢失 1.5 < age <= 15.0 s，停推定格，仅作 RL 记忆，禁进可打/预瞄
  kTrackLost = 3       // 未初始化、超时 >15.0 s 或确认阵亡
};

// 轴对齐 2D 矩形区域（场地/决策系，单位 m）
struct Rect2D
{
  double x_min = 0.0;
  double x_max = 0.0;
  double y_min = 0.0;
  double y_max = 0.0;

  bool contains(const Vec2& p) const
  {
    return p.x >= x_min && p.x <= x_max && p.y >= y_min && p.y <= y_max;
  }
};

// 轨迹估计器参数（2D CV-KF + 三段状态机）
struct TrackEstimatorConfig
{
  double coasting_max_s = 1.5;
  double memory_max_s = 15.0;
  double vel_damp_tau_s = 0.8;
  double field_max_x = 28.0;
  double field_max_y = 15.0;
  double field_margin_m = 0.5;
  double q_accel = 4.0;
  double r_radar = 0.25;
  double r_visual = 0.09;
  double max_speed_mps = 6.0;
};

// 底盘交战自转控制参数（CombatSpinController，20 Hz 发 /sentry/spin_omega）
struct CombatSpinConfig
{
  bool enabled = true;
  double under_fire_hold_s = 2.0;
  double engaged_hold_s = 4.0;
  double dir_flip_cooldown_s = 0.8;
  double move_scale = 0.75;
  double under_fire_base_rad_s = 6.5;
  double under_fire_amp_rad_s = 1.5;
  double under_fire_freq_hz = 0.9;
  double engaged_base_rad_s = 4.5;
  double engaged_amp_rad_s = 1.0;
  double engaged_freq_hz = 0.5;
  double max_omega_rad_s = 10.0;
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

// 完整 RL 联合动作及传输关联；只有合法动作才能提交既有执行器。
// 操作手小地图指令由 B 直接从 /referee/summary 读取并优先执行，不进入决策。
struct Decision
{
  // 完整 RL v1 动作；暂停不等于 CANCEL，只有真实策略动作才允许取消。
  int goal_id = 0;
  int ammo_mode = 0;       // 0 NONE / 1 REMOTE / 2 LOCAL
  int local_ammo_units = 0;
  int heal_mode = 0;       // 0 NONE / 1 REMOTE_HP
  int posture_action = 0; // 0 NONE / 1..6 普通/强化进攻、防御、移动
  int nav_mode = 1;        // 0 SUBMIT_ROUTE / 1 CANCEL
  std::vector<int> route_point_ids;

  int target_point = -1;    // 点表 id；-1 = 原地保持
  int tunnel_id = -1;       // 隧道下标；-1 = 不过洞
  uint8_t target_type = 0;  // 0 无 / 1 机器人 / 2 前哨 / 3 基地
  uint16_t target_id = 0;   // 目标编号：机器人填雷达 id；前哨 0 = 己方 / 1 = 对方
  bool fire_allowed = false;  // 是否允许开火（Guard 已确认此刻可扣扳机）
  bool free_fire = false;   // 目标由自瞄自选（退化模式）
  bool buy_ammo = false;    // 请求购买弹药（裁判/客户端执行，远程兑换有延迟）
  bool buy_hp = false;      // 请求购买血量
  Operation op;             // 场外操作明细（买弹/买血/复活/切姿态），与上面两个 buy_* 互补
  // 元数据
  uint32_t obs_seq = 0;     // 对应观测的序号，用来把 obs 与 action 对齐
  uint32_t stamp_ms = 0;    // 决策生成时刻，单位 ms（与观测同一时钟源，用来算延迟）
  int source = kSrcPaused;  // 决策来源，取值见 Source
};

// 能力开关：换队伍/换实现时只改这里与话题映射
// Capabilities — 描述"这套底层实现支持哪些能力"。决策层不预设能力，先看开关再决定发不发
// 某条指令（例如没有折叠指令，过洞流程就退化成不折叠）。
struct Capabilities
{
  bool has_fold = false;            // 折叠指令是否存在
};

// 相似变换：统一缩放、绕原点旋转 dyaw、平移 (dx, dy)。
// nav_to_field 用于 map → 己方 decision；其逆变换由B用于目标出口。
// FrameTransform — 两个坐标系之间的 2D 相似变换（旋转 + 平移 + 统一缩放）。
// 通用几何函数对disabled按恒等处理；nav_to_field单独要求enabled，否则定位无效且不发目标。
struct FrameTransform
{
  bool enabled = false;  // nav_to_field: false表示尚未标定，必须停车
  double dx = 0.0;       // 平移量 x，单位 m
  double dy = 0.0;       // 平移量 y，单位 m
  double dyaw_deg = 0.0; // 旋转量，单位度，逆时针为正
  double scale = 1.0;    // map -> decision uniform scale
};

// Config — 决策层的全部可调参数 + 配置表（一份 yaml 大致对应这个结构）。
// 加载后当常量用，运行期不改。
// 话题表：抽象 Port → 具体话题名。
// 为什么单独抽出来：**仿真数据和实车数据走不同的话题名**，由节点参数 data_source 二选一
// （见 Config::topics_sim / topics_real）。这样"接仿真"和"接实车"是同一个决策层、
// 同一套消息契约，只是接线表不同；不允许也不需要绕到进程内直接注水。
// 这里只有字符串，不含任何 ROS 类型 —— 解析在 config 层（config_loader），
// 填进适配层在 main.cpp，所以本文件仍然不依赖 ROS。
struct TopicMap
{
  std::string odom;           // 位姿（订阅）：Odometry
  std::string fold_state;     // 折叠状态（订阅）：UInt8 0–4
  std::string aim_cmd;        // 自瞄指令（发布）：AimCommand
  std::string aim_targets;    // 自瞄跟踪列表（订阅）：Float64MultiArray 变长
  std::string data_source;    // 数据源声明（订阅）：String，"sim" / "real"
  std::string iface_status;   // 接口数据流统计（发布）：String，JSON，1 Hz
  std::string aim_cue = "/aim_executor/cue";     // 水平预瞄流（发布）：AimCue
  std::string spin_omega = "/sentry/spin_omega"; // 底盘交战自转角速度（发布）：Float32
  std::string chassis_mode = "/chassis_mode";    // 电控底盘模式只读缓存（订阅）：UInt8

  // 做什么：把本表里所有**必填**话题名做一遍非空检查。
  // 参数：err — 输出，第一个空字段的名字；成功时不改。
  // 返回：true = 全部非空；false = 有空字段（err 里是字段名，比如 "odom"）。
  // 副作用：失败时写 err。
  bool all_named(std::string& err) const
  {
    struct Item { const char* n; const std::string* v; };  // 名字 + 值，便于报错定位
    const Item items[] = {
        {"odom", &odom},
        {"fold_state", &fold_state},
        {"aim_cmd", &aim_cmd},
        {"aim_targets", &aim_targets},
        {"data_source", &data_source},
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

// 做什么：给出"仿真/实车"两套话题表的出厂默认值（仅包含决策实际收发的话题）。
// 返回：TopicMap，字段全部填好、可直接用。
// 副作用：无。
inline TopicMap default_topic_map()
{
  TopicMap t;
  t.odom = "/sentry_pose";
  t.fold_state = "/fold_state";
  t.aim_cmd = "/sentry/attack_cmd";
  t.aim_targets = "/sentry/aim_targets";
  t.data_source = "/sentry/data_source";
  t.iface_status = "/sentry/iface_status";
  t.aim_cue = "/aim_executor/cue";
  t.spin_omega = "/sentry/spin_omega";
  t.chassis_mode = "/chassis_mode";
  return t;
}

struct Config
{
  Capabilities caps;              // 底层能力开关，见 Capabilities
  FrameTransform nav_to_field;  // 一次 map → 己方决策坐标相似标定 T；不随阵营改变
  FrameTransform field_to_map;  // 仅兼容旧配置的离线点表迁移；新部署必须关闭

  // 安全阈值
  double gate_clear_m = 0.5;       // 打人位到闸线的最小距离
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

  // 交战
  double engage_dist_m = 8.0;      // 敌人进这个距离就算"贴上来了"：停打前哨先打人
  double lock_hold_s = 3.0;        // 锁定目标从雷达消失后还继续打多久

  // 时间
  double pose_stale_ms = 500.0;
  double aim_stale_ms = 300.0;
  double fold_stale_ms = 1000.0;
  double ref_stale_ms = 2000.0;    // 裁判数据超过这么久没更新 → 降级（停车/停火）
  double battery_home_ratio = 0.20; // 电量低于此比例 → 强制回家（阈值待确认）
  double battery_stop_ratio = 0.10; // 电量低于此比例 → 原地停车（阈值待确认）
  double hp_resume_ratio = 0.60;   // 回家后血量回到这里才解除"回家"锁存（旧决策层的 resume 阈值）
  int ammo_resume_min = 200;       // 回家后弹量回到这里才解除锁存
  int rule_ammo_home_min = 50;     // BBT 保底低弹回家阈值
  int rule_ammo_resume_min = 150;  // 保底回家锁存解除的弹量阈值
  double rl_timeout_ms = 500.0;    // RL 决策过期
  double radar_stale_ms = 300.0;   // 雷达超这么久没更新 → 判"陈旧"（kRadarStale），单位 ms
  double radar_lost_ms = 1000.0;   // 雷达超这么久没更新 → 判"丢失"（kRadarLost），单位 ms
  double switch_dwell_s = 2.0;     // 换点最小驻留
  int switch_confirm_frames = 3;   // 换点需连续一致帧数
  double aim_switch_min_hold_s = 0.35;  // 指定敌车目标互跳防抖最小保持（s），安全打破零延迟

  // RL 自动弃用（比赛中无人切换，靠系统自己兜）
  int rl_reject_limit = 25;        // 不同观测序号的连续非法 RL 请求数
  double rl_cooldown_s = 10.0;     // 弃用后进入影子恢复检查
  int rl_recover_samples = 3;      // 连续有效的新决策才恢复接管
  double match_restart_confirm_s = 2.0; // 持续准备/自检/倒计时后才确认新一局

  // 运行模式
  int side_choice = 0;             // 进攻侧：0 = 走左（默认）, 1 = 走右
  int strategy = 0;                // 0 = S1（不过洞）, 1 = S2（过洞）
  int start_region = 0;            // 开局所在区域：固定 own_low（我方家旁边的低处）
  // 首次毁站前固定开局前哨门控开关：false = 开局直接自由决策；true = 首次毁站前由固定开局接管
  bool fixed_opening_enabled = false;

  // 配置表
  std::vector<PointDef> points;    // 点表：所有可导航过去的点
  // BBT 风格巡逻环；未配置时使用这组默认点，保底规则不依赖 RL 点掩码。
  std::vector<int> patrol_point_ids;
  std::vector<TunnelDef> tunnels;  // 隧道表：下标即 Decision::tunnel_id
  std::string geometry_dir;        // 几何真源目录（config/geometry）；内联点表时为空。B 从这里读区域划分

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
  // 两套默认值相同；导航经 B 的 NavigationTarget action，裁判与雷达经 A 的 /referee/state。
  TopicMap topics_sim = default_topic_map();   // 仿真/模拟数据源的话题表
  TopicMap topics_real = default_topic_map();  // 实车真实数据源的话题表

  // 轨迹估计器、交战自转与 Q91 对方补给/装配禁火区域（决策系）
  TrackEstimatorConfig track_estimator;
  CombatSpinConfig combat_spin;
  NavDegradeConfig nav_degrade;
  Rect2D enemy_supply_zone{24.49, 28.00, 11.805, 15.00};
  Rect2D enemy_assembly_zone{14.08, 15.36, 6.14, 7.42};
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
  double total_damage_ally = -1, total_damage_enemy = -1;
  bool self_weapon_heat_known = false;
  double self_17mm_heat_ratio = 0;
  double own_outpost_control = -1, enemy_outpost_control = -1;
  double supply_active = -1, small_energy = -1, big_energy = -1, highland_gain = -1;
  std::array<double, 3> mate_hp{{-1, -1, -1}};
  std::array<Vec2, 3> mate_pos{};
  std::array<bool, 3> mate_position_known{};  // 重装、3号、4号分别有效
  bool mates_known = false;
  bool purchase_busy = false;
  int can_remote_ammo = -1;  // -1 未知 / 0 不可用 / 1 可用
  int can_remote_heal = -1;  // -1 未知 / 0 不可用 / 1 可用
  int faction = 0;  // 0 unknown / 1 red / 2 blue
  uint32_t injury_total_damage = 0;
  bool has_injury_damage = false;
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
  Vec2 pos;                     // 自己在 decision 的位置，单位 m
  double chassis_yaw = 0.0; // 兼容内部字段名，实车是导航虚拟yaw，v6不发布此值     // 车头朝向（世界系）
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
    Vec2 vel{0.0, 0.0};    // 2D CV-KF 估计速度（decision 系，m/s）
    int track_state = kTrackLost;
    double age_s = -1.0;   // 最近一次量测距今（s），未知 -1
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
  double dist_home = -1.0;        // 到家/回血点的距离
  double dist_supply = -1.0;      // 到补给点的距离
  double since_hp_drop_s = 1e9;   // 距上次掉血多久（估算脱战）
  double dist_nearest_enemy = -1.0; // 最近已知/自瞄敌人的距离；-1 = 无
  bool in_combat = false;         // 是否处于交战（掉血中或敌人很近）

  int radar_state = kRadarOk;   // 雷达健康状态，取值见 RadarState
  double radar_age_ms = 0.0;    // 雷达数据上次更新距今多少 ms
  double ref_age_ms = 0.0;      // 裁判数据新鲜度（超过 ref_stale_ms 就降级）
  int nav_state = 0;            // 导航目标状态：0 idle / 1 running / 2 success / 3 failure
  int navigation_phase = 0;     // B 执行阶段：0 IDLE / 1 NORMAL / 2 TUNNEL / 3 OPERATOR
  int fold_state = 0;           // 折叠状态：0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开
  double action_age_s = 0.0;    // 上一帧动作下发距今多少 s（超 rl_timeout_ms 视为过期）
  int switch_count_5s = 0;      // 最近 5 s 内的换点次数（抖动检测）
};

// 动作掩码：由 BT 计算，RL 只消费
// 术语：BT — BehaviorTree，行为树（这里的哨兵行为树）；Mask 就是行为树算出来交给 RL 的"可选项"。
// allowed_targets **只装机器人 id**（雷达 id，直接可用）。
// **前哨不进掩码列表**：用 Decision.target_type=2 + target_id=0(己方)/1(对方) 选择。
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

// PlanState — 决策观测与动作提交的跨帧记账。
// ReactiveSequence 抢占会 halt 后续动作，但不销毁节点；共享战术记忆不随单个动作清理。
struct PlanState
{
  int phase = kPhaseOutpost;   // 当前战术阶段，取值见 Phase
  int side = -1;          // 进攻侧：0 = S2L（近侧隧道）, 1 = S2R（远侧隧道）, -1 = 未选
  int current_region = kOwnLow;  // 车当前所在区域，取值见 Region
  int last_point = -1;           // 上一个真正下发的目标点 id；-1 = 还没有
  double last_point_s = 0.0;     // 上一个目标点下发/到达的时刻，比赛秒
  int switch_count = 0;          // 窗口内换点次数（防抖用）
  double switch_window_s = 0.0;  // 换点计数的窗口长度，单位 s
  double last_hp = -1.0;         // 上一帧血量
  double last_hp_drop_s = -1e9;  // 上次掉血的时间（估算脱战）
};

}  // namespace sentry_decide
