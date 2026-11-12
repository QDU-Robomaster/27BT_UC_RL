// 纯逻辑核心：几何、观测组装、掩码、保底、仲裁、安全过滤。
// 不依赖 ROS，也不持有任何状态（状态都在 Context / PlanState 里）。
//
// 术语速查（下文第一次出现处还会解释一次）：
//   RL — Reinforcement Learning，强化学习：吃 v6观测、吐 13 个整数的高层决策；
//   BT — BehaviorTree，行为树：把决策展开成一串可执行动作（导航/折叠/开火……）；
//   Guard — 安全过滤层：执行前把不合法、不安全的决策改写成保守动作；
//   保底 — 纯规则决策，不依赖 RL，RL 掉线或不可信时由它接管；
//   仲裁 — 把 RL 决策和保底决策放一起比较，按 profile 选一个执行；
//   Observation — 一帧观测（v6 wire 为 103 维，掩码变长）；Decision — 13 个整数的决策。
//
// 区域（Region；坐标单位 m，场地 28 x 15）：
//   own_low 己方低地 / own_high 己方高地 / mid 中间 / enemy_low 对方低地 /
//   enemy_high 对方高地。区域只用来判断"要不要过洞"，不是几何多边形。
// 过洞：必须先把云台折叠起来，五段流程 =
//   导航到入口对正点 → 折叠 → 导航到出口对正点 → 展开 → 交回常规导航。
#pragma once

#include <vector>

#include "sentry_decide/ports.hpp"
#include "sentry_decide/types.hpp"

namespace sentry_decide
{
// 点/洞ID保留己方战术含义；蓝方开局把红方模板旋转到固定裁判坐标。
void rotate_tactical_geometry(Config& cfg);
// 将一次红方 NAV→裁判标定 T 组合为当前阵营的变换：红 T；蓝 S∘T。
FrameTransform navigation_to_referee(const FrameTransform& red_calibration, int own_faction);

// ---------- 几何 ----------
// 角度归一化：把任意角度折回 [-pi, pi]。
// 所有"两个角度差多少"的比较都先过这一道，避免 ±180° 附近出现 2pi 的假跳变。
// 参数 a — 待归一化的角度，单位 rad；可正可负、可远超出 ±pi。
// 返回 — 归一化后的角度，单位 rad，范围 [-pi, pi]。
// 副作用 — 无（纯函数，不改入参）。
double wrap_pi(double a);  // a: 待折叠角度（rad）
// 把一个点从场地系变换到地图系
// 顺序：先按 t.dyaw_deg 绕原点旋转，再平移 (t.dx, t.dy)；t.enabled == false 时原样返回。
// 参数 p — 场地系（STL/图纸）下的点，单位 m。
// 参数 t — 场地系到地图系的变换，通常取 Config::field_to_map；旋转角 t.dyaw_deg 单位是度。
// 返回 — 地图系（导航用的那个系）下的点，单位 m。
// 副作用 — 无（纯函数）。
Vec2 apply_frame_transform(const Vec2& p, const FrameTransform& t);

// 高地判定：cfg.high_ground 为空时恒 false（未配置时不要当作"不在高地"来用）
// 两条判据任一成立就算在高地：
//   ① 落在 cfg.high_ground 多边形内（0.5–0.6 m 高的中央台面，由 STL 高程图生成）；
//   ② 同时离"高地侧对正点"和任一前哨都 < cfg.high_ground_near_m（台面进出口/坡道口）。
// 参数 cfg — 全局配置，只读；用到 high_ground / tunnels / outposts / high_ground_near_m。
// 参数 map_pos — 待判定的位置，地图系，单位 m；注意这里是按值传 Vec2，不是 const 引用。
// 返回 — true = 在高地上；false = 不在。多边形没填时也是 false，别拿 false 反推"不在高地"。
// 副作用 — 无（纯函数）。
bool in_high_ground(const Config& cfg, Vec2 map_pos);

// 敌人世界坐标（按 cfg.enemy_rel_frame 换算）
// 雷达一般给车体系相对坐标（x 前 / y 左）：这里按 obs.chassis_yaw 旋到世界系，再加自机位置；
// cfg.enemy_rel_frame == 1 时认为雷达已经给了世界系，直接原样返回 rel。
// 参数 obs — 当前观测，只读；只用到 pos（自机位置）和 chassis_yaw（车头朝向，rad）。
// 参数 cfg — 全局配置，只读；只用到 enemy_rel_frame（0 = 车体系 / 1 = 世界系）。
// 参数 rel — 敌人相对坐标，单位 m；到底是哪个系由 cfg.enemy_rel_frame 决定。
// 返回 — 敌人世界系坐标，单位 m。
// 副作用 — 无（纯函数）。
Vec2 enemy_world_pos(const Observation& obs, const Config& cfg, Vec2 rel);

// 是否有敌人踩进高地多边形（"入侵高地"）
// 遍历 obs.enemies，只看 known 的；已知死了（alive_known && !alive）不算入侵；
// 不知道死活（alive_known == false）按"还活着"算，宁可多防一次。
// 参数 obs — 当前观测，只读；用到 enemies，以及 pos / chassis_yaw（换算世界坐标）。
// 参数 cfg — 全局配置，只读；传给 in_high_ground 和 enemy_world_pos。
// 返回 — true = 至少有一个敌人按当前判据在高地上。
// 副作用 — 无（纯函数）。
bool any_enemy_on_high(const Observation& obs, const Config& cfg);
// 角度制转弧度制。
// 参数 d — 角度，单位 deg（度），可正可负。
// 返回 — 弧度，单位 rad；就是 d * pi / 180。
// 副作用 — 无（纯函数）。
double deg2rad(double d);  // d: 角度（deg）
// 点是否在四边形内（射线交叉法；压边结果不保证，需要"确实在里面"请用 polygon_inside）
// 参数 p — 待测点，单位 m，一般与 poly 用同一个坐标系。
// 参数 poly — 四边形的 4 个顶点，单位 m；顶点顺序任意，非凸四边形不保证正确。
// 返回 — true = 在内部；false = 在外部（压边时可能落在任意一侧）。
// 副作用 — 无（纯函数）。
// 【已验证】poly 全部来自配置，不是代码里写死的：
//   - 高地判定：Config::high_ground（decision.yaml 的 high_ground，4 顶点矩形）；
//   - 区域/点位判定：dist_to_polygon / polygon_inside 的调用方传入（当前用于 zone 内外判定）。
// 顶点必须由人给，代码不生成几何（项目硬规则：不猜坐标）。
bool point_in_polygon(const Vec2& p, const std::array<Vec2, 4>& poly);
// 点到四边形的距离：在内部（含压边）返回 0，否则返回到最近边的距离
// 参数 p — 待测点，单位 m。
// 参数 poly — 四边形的 4 个顶点，单位 m。
// 返回 — 距离，单位 m；内部为 0，外部为到最近边的距离。
// 副作用 — 无（纯函数）。
double dist_to_polygon(const Vec2& p, const std::array<Vec2, 4>& poly);
// 是否"确实在内部"：在内部且离每条边都超过 margin（压边/贴边都算否）
// 用途：判断"车进洞了没有"这类需要余量的场景，压边不算进去。
// 参数 p — 待测点，单位 m。
// 参数 poly — 四边形的 4 个顶点，单位 m。
// 参数 margin — 到边的安全余量，单位 m，一般取车宽的一半左右。
// 返回 — true = 在内部且离每条边的距离都 > margin。
// 副作用 — 无（纯函数）。
bool polygon_inside(const Vec2& p, const std::array<Vec2, 4>& poly, double margin);
// 点在有向线段 a->b 的哪一侧：叉积符号（正 = 左）
// 参数 p — 待测点，单位 m。
// 参数 a — 有向线段起点，单位 m。
// 参数 b — 有向线段终点（方向是 a->b），单位 m。
// 返回 — 叉积值，量纲 m^2：> 0 = p 在 a->b 左侧，< 0 = 右侧，== 0 = 共线。
//        只看符号就行，不要当距离用；要距离请用 dist_to_segment。
// 副作用 — 无（纯函数）。
double side_of_line(const Vec2& p, const Vec2& a, const Vec2& b);
// 点到线段的距离
// 参数 p — 待测点，单位 m。
// 参数 a — 线段起点，单位 m。
// 参数 b — 线段终点，单位 m。
// 返回 — 距离，单位 m；投影落到端点外时返回到端点的距离，a == b 时退化成点距。
// 副作用 — 无（纯函数）。
double dist_to_segment(const Vec2& p, const Vec2& a, const Vec2& b);
bool too_close_to_gate(const Config& cfg, const Vec2& point);
// 沿 a->b 方向的投影长度
// 参数 p — 待测点，单位 m。
// 参数 a — 投影原点，单位 m。
// 参数 b — 投影方向（只用 a->b 的方向，长度只用于归一化），单位 m。
// 返回 — 有符号投影长度，单位 m：> 0 表示 p 在 a->b 方向的前方，< 0 表示在后方。
//        a == b（零向量）时返回 0。
// 副作用 — 无（纯函数）。
double project_on(const Vec2& p, const Vec2& a, const Vec2& b);

// ---------- 区域路由 ----------
// 返回需要经过的隧道下标列表；空表示同区域或"无需过洞即可到达"
// 这是不带位置的版本（等价于 use_pos = false 的重载）：只按洞数最少，不管远近。
// 参数 cfg — 全局配置，只读；隧道两端属于哪个区域由 TunnelDef::align_region 给出。
// 参数 from — 出发区域，取 Region 枚举 0–4。
// 参数 to — 目标区域，取 Region 枚举 0–4。
// 返回 — 按通过顺序排列的隧道下标；from == to 或不可达都返回空（调用方要自己区分这两种）。
// 副作用 — 无（纯函数，不写 cfg、不改入参）。
std::vector<int> route_tunnels(const Config& cfg, int from, int to);
// 带位置：洞数最少优先，洞数相同选入口对正点离 from_pos 最近的那条
// 参数 cfg — 全局配置，只读；隧道两端区域来自 align_region。
// 参数 from — 出发区域，取 Region 枚举 0–4。
// 参数 to — 目标区域，取 Region 枚举 0–4。
// 参数 from_pos — 自机当前位置，地图系，单位 m；use_pos == false 时可以不传（传 nullptr）。
// 参数 use_pos — 是否按位置挑路；true = 洞数相同再比入口距离，false = 只比洞数。
// 返回 — 要过的隧道下标，按通过顺序；不可达返回空。
// 副作用 — 无（纯函数）。内部跑一次最短路，洞数加了很大的常数权重，所以"洞数最少"永远优先。
std::vector<int> route_tunnels(const Config& cfg, int from, int to, const Vec2* from_pos,
                              bool use_pos);  // use_pos: true=按距离挑路
// 两个区域之间是否可到达（含 free 边）
// 在"区域图"上做 BFS：两区域之间有隧道（find_tunnel >= 0）或存在 free 边才算连通。
// 参数 cfg — 全局配置，只读；只关心隧道表的 align_region。
// 参数 from — 出发区域，取 Region 枚举 0–4。
// 参数 to — 目标区域，取 Region 枚举 0–4。
// 返回 — true = 可达（from == to 也返回 true）；false = 按这份配置走不过去。
// 副作用 — 无（纯函数）。
bool regions_reachable(const Config& cfg, int from, int to);
// 是否为无需过洞的自由边（如己方低地 <-> 己方高地）
// 注意：当前实现恒返回 false —— 场上没有任何 free 边，跨区域移动都必须折叠过洞。
// 参数 a — 区域 A，取 Region 枚举 0–4（当前实现不使用）。
// 参数 b — 区域 B，取 Region 枚举 0–4（当前实现不使用）。
// 返回 — 恒 false。保留这个函数是为了路由代码里语义清楚，将来放开 free 边只改这里。
// 副作用 — 无（纯函数）。
bool is_free_edge(int a, int b);
// 找连接两个区域的隧道下标，找不到返回 -1
// 方向无关：align_region 写成 (a,b) 或 (b,a) 都算命中；未定区域（< 0）的隧道直接跳过。
// 参数 cfg — 全局配置，只读；查 cfg.tunnels。
// 参数 a — 区域 A，取 Region 枚举 0–4。
// 参数 b — 区域 B，取 Region 枚举 0–4。
// 返回 — 第一个匹配的隧道下标；没有就返回 -1。
// 副作用 — 无（纯函数）。
int find_tunnel(const Config& cfg, int a, int b);

// ---------- 观测 ----------
// 从 Ports 抓一帧状态，组装成扁平化的 Observation（RL 和规则层共用）
// 决策层唯一"读外部世界"的地方：裁判 / 位姿 / 云台 / 雷达 / 自瞄都从 ports 取。
// 参数 ports — 抽象接口（实现是 ROS 适配层 / 仿真 / 测试桩），会读它的一串 getter。
// 参数 cfg — 全局配置，只读；用到补给节奏、脱战、高地判定等阈值。
// 参数 seq — 本帧序号，原样写进 obs.seq，用于和 RL 的决策对齐。
// 参数 now_s — 当前单调时间，单位 s；用来算 stamp_ms 和一堆"距上次多久"。
// 返回 — 组装好的 Observation；各字段单位和取值见 types.hpp 里的注释。
// 副作用 — **会写 plan**：last_kill_s / last_kill_count / current_region / last_supply_s /
//          last_shots / last_hp / last_hp_drop_s 都在这里更新，所以每 tick 只能调一次。
Observation build_observation(Ports& ports, const Config& cfg, PlanState& plan,
                              uint32_t seq, double now_s);  // now_s: 单调秒

// ---------- 掩码 ----------
// 算这一帧的动作掩码：哪些点能去、哪些洞能选、哪些目标能打、能不能开火/买卖
// 训练时作为 RL 的采样约束，执行时 Guard 用同一套口径判，保证"采样出来的动作不会被改写"。
// 参数 obs — 当前观测，只读。
// 参数 cfg — 全局配置，只读；策略（strategy）和能力开关（caps）都会影响结果。
// 参数 plan — 保底计划状态，只读（本函数不改 plan）。
// 返回 — Mask；字段含义见 types.hpp。注意前哨**不进** allowed_targets，用 target_type=2 选。
// 副作用 — 无（不写 plan、不发话题）。
Mask build_mask(const Observation& obs, const Config& cfg, const PlanState& plan);

// ---------- 保底 ----------
// RuleSense 是保底的唯一输入。它由 Ports 直接读取裁判、定位、区域和自瞄执行所需的
// 裁判字段，故保底不依赖 RL 的 Observation、序号、掩码或雷达目标列表。
struct RuleSense
{
  RefereeSnapshot referee;
  TacticalState tactical;
  BasePose pose;
  int region = kOwnLow;
  GoalState nav_state = kGoalIdle;
  bool pose_valid = false;
  int fold_state = kFoldUnknown;
  bool fold_ready = true;
  std::array<OutpostState, 2> outposts{};
  OperatorCommand op;   // 操作手指点（常驻指令）
};

RuleSense read_rule_sense(Ports& ports, const Config& cfg, PlanState& plan);

// 只用 RuleSense，每 tick 调用一次。
// 纯规则决策：回家锁存 → 己方前哨防守 → 对方前哨争夺 → BBT 巡逻环 → 配洞；
// 自瞄目标由执行层自主选择，保底只发区域/前哨意图。
Decision planner_fallback(const RuleSense& sense, const Config& cfg, PlanState& plan,
                          double now_s);

enum RuleTask : int { kRuleHome = 0, kRuleOwnOutpost = 1, kRuleEnemyOutpost = 2, kRulePatrol = 3 };
bool rule_outpost_needs(const RuleSense& sense, int index);
int rule_phase(const RuleSense& sense);
void update_rule_home(const RuleSense& sense, const Config& cfg, PlanState& plan);
Decision select_rule_task(const RuleSense& sense, const Config& cfg, PlanState& plan,
                          RuleTask task, double now_s);
Decision apply_rule_guard(const Decision& decision, const RuleSense& sense,
                          const Config& cfg, PlanState& plan, double now_s);
// RL navigation helper. Rules use the typed variant internally.
void assign_tunnel(const Observation& obs, const Config& cfg, Decision& decision);

// ---------- 仲裁 ----------
// 仲裁：把 RL 决策和保底决策放一起比，按 cfg.profile 选一个
// kProfileShadow = 只听保底（RL 只记录，用来评估）；kProfileAssist = 听 RL，分歧只记录；
// kProfileSafe = RL 退化（雷达丢了）且与保底不一致时听保底。
// 参数 rl — RL（强化学习）给出的决策，只读。
// 参数 rl_fresh — RL 是否新鲜（未超过 cfg.rl_timeout_ms）；false 时直接返回保底。
// 参数 fb — 保底决策（planner_fallback 的结果），只读。
// 参数 obs — 当前观测，只读；只用 radar_state 判断要不要标成"退化"。
// 参数 cfg — 全局配置，只读；只用 profile。
// 返回 — 选中的 Decision 副本；走 RL 时 source 改写成 kSrcRl / kSrcRlDegraded。
// 副作用 — 无（入参全 const，不改 plan、不改 cfg）。
Decision choose_decision(const Decision& rl, bool rl_fresh, const Decision& fb,
                         const Observation& obs, const Config& cfg);

// ---------- 安全过滤 ----------
// 六个"关键字段"是否有差异（去哪/过洞/打什么/打谁/开火/自由开火）
// 这六个字段一变、车的行为就变，所以仲裁和 Guard 只关心它们，不管时间戳之类的元数据。
// 参数 a — 决策 A，只读。
// 参数 b — 决策 B，只读。
// 返回 — true = 六个字段里至少有一个不同（购买、Operation 这类不算关键字段）。
// 副作用 — 无（纯函数）。
bool key_fields_differ(const Decision& a, const Decision& b);  // a、b: 待比较的两个决策

// RL 要求买东西、但 Guard 之后没买成（钱不够 / 在交战 / 掩码不允许）——算一次"RL 犯错"
// 用于 rl_reject_limit：连续被 Guard 改写的帧数攒够就自动弃用 RL。
// 参数 raw — RL 的原始决策（Guard 之前），只读。
// 参数 safe — 经过 apply_guard 之后的决策，只读。
// 返回 — true = 买弹或买血至少有一项被 Guard 拦掉了。
// 副作用 — 无（纯函数）；计数由调用方自己累加。
bool buy_requested_but_blocked(const Decision& raw, const Decision& safe);

// 安全过滤（Guard）：执行前把不合法、不安全的决策改写成保守动作
// 依次检查：死了 → 裁判数据过期 → 电量过低 → 过洞锁定 → 点是否可用 → 前哨锁 →
//           隧道是否合法 → 买卖是否允许 → 开火条件 → 换点抖动抑制。
// 原则是宁可站一会儿，也不拿旧数据或非法目标硬打。
// 参数 in — 待过滤的决策（一般是仲裁结果），只读。
// 参数 obs — 当前观测，只读；血量 / 电量 / 折叠 / 雷达状态都参与判定。
// 参数 cfg — 全局配置，只读；ref_stale_ms / battery_* / switch_* 等阈值。
// 参数 plan — 保底计划状态，会**被写**：pending_point / pending_count / last_point /
//              last_point_s / switch_count（换点确认与抖动抑制的记账）。
// 返回 — 过滤后的 Decision 副本；**入参 in 本身不会被改**。
// 副作用 — 写 plan 的换点记账字段；不调用 Ports，所以不发话题。
Decision apply_guard(const Decision& in, const Observation& obs, const Config& cfg,
                     PlanState& plan);  // plan: 会被写（换点记账）

// ---------- 工具 ----------
// 按 id 在配置的点表里找点定义
// 参数 cfg — 全局配置，只读；查 cfg.points。
// 参数 id — 点表 id（PointDef::id）。
// 返回 — 指向 cfg.points 里那个元素的指针；找不到返回 nullptr。**指针指进 cfg 内部，
//        cfg 必须活得比它久，别跨帧存起来用。**
// 副作用 — 无（纯函数）。
const PointDef* find_point(const Config& cfg, int id);  // id: 点表 id
// 现在买弹 / 买血是否合理（弹少/血少、有钱、已脱战）
// 条件：弹量 <= ammo_buy_min_shots、金币 >= ammo_buy_min_coins、连续脱战够 buy_need_peace_s、
// 且最近敌人不近于 combat_enemy_m（不知道敌人在哪也允许）。
// 参数 obs — 当前观测，只读；shots / coins / since_hp_drop_s / dist_nearest_enemy。
// 参数 cfg — 全局配置，只读；就是上面那几个阈值。
// 返回 — true = 现在下单不会白花钱。
// 副作用 — 无（纯函数）。
bool buy_ammo_allowed(const Observation& obs, const Config& cfg);
// 挑一个"用来脱战"的点：同区域、离敌人尽量远、跑得不太远；找不到返回 -1
// 打分 = 离敌人距离 - 0.5*跑动距离 - 2*(离理想距离的差额)；达不到理想距离只是降权不排除。
// 参数 obs — 当前观测，只读；pos / region 决定候选。
// 参数 cfg — 全局配置，只读；disengage_* 三个阈值。
// 参数 plan — 保底计划状态，只读（point_usable 要用 phase）。
// 返回 — 点表 id；一个可用点都没有时返回 -1，调用方自己决定怎么办。
// 副作用 — 无（纯函数）。
int pick_disengage_point(const Observation& obs, const Config& cfg, const PlanState& plan);
// 最近已知敌人的世界坐标；没有返回 false
// 只算雷达里 known 且 visible 的敌人；自瞄目标不计（自瞄只有距离和方位，给不出位置）。
// 参数 obs — 当前观测，只读。
// 参数 cfg — 全局配置，只读；用于 enemy_rel_frame 换算。
// 参数 out — **输出参数**：成功时写入最近敌人的世界坐标，单位 m；失败时不动它。
// 返回 — true = 找到了，out 有效；false = 没有可见敌人，out 内容无意义。
// 副作用 — 写 out。
bool nearest_enemy_pos(const Observation& obs, const Config& cfg, Vec2& out);
// 买血是否合理：血量比例 < hp_buy_ratio、金币 >= hp_buy_min_coins、
// 已连续脱战 buy_need_peace_s、且最近敌人不近于 combat_enemy_m。
// 参数 obs — 当前观测，只读；hp / hp_max / coins / since_hp_drop_s / dist_nearest_enemy。
// 参数 cfg — 全局配置，只读；就是上面那几个阈值。
// 返回 — true = 现在可以花钱买血。
// 副作用 — 无（纯函数）。
bool buy_hp_allowed(const Observation& obs, const Config& cfg);
// 这个点当前能不能用：区域已定、阶段允许、不贴闸线、可达且策略允许过洞
// 离洞闸线太近（< gate_clear_m）、跨区域但 S1 不过洞 / 没有折叠能力、S1 进对方半场。
// 参数 obs — 当前观测，只读；region（当前区域）决定可达性。
// 参数 plan — 保底计划状态，只读；只用 phase 查点表的 phases 位。
// 参数 p — 待判定的点定义，只读。
// 返回 — true = 这一帧可以去；false = 别去。
// 副作用 — 无（纯函数）。
bool point_usable(const Observation& obs, const Config& cfg, const PlanState& plan,
                  const PointDef& p);  // p: 待判定的点
// 巡逻版选点：**到达（nav success）或待够 patrol_dwell_s 才换下一个点**，否则保持当前点。
// 与 pick_point 的区别：pick_point 永远选"最近的"，会永远停在同一个点。
// 参数 cfg — 全局配置，只读；点表和 patrol_dwell_s。
// 参数 obs — 当前观测，只读；nav_state（到没到）、t_match_s（这本点待了多久）。
// 参数 plan — 保底计划状态，只读；last_point（当前点）、last_point_s（到点时刻）。
// 参数 zone — 点位语义分类，取 Zone 枚举（kZonePatrol / kZoneDefend 等）。
// 参数 phase — 阶段，取 Phase 枚举；只用来过滤点表的 phases 位，不改 plan.phase。
// 返回 — 点表 id；该 zone 一个可用点都没有时返回 -1。
// 副作用 — 无（内部只复制一份 PlanState，不写 plan）。
int pick_point_patrol(const Config& cfg, const Observation& obs, const PlanState& plan,
                      int zone, int phase);  // phase: 阶段位过滤

// 选该 zone 里"最近的"可用点（不做巡逻轮换，会一直停在同一个点）
// 参数 cfg — 全局配置，只读；点表。
// 参数 obs — 当前观测，只读；pos（自机位置）、region（可达性）。
// 参数 plan — 保底计划状态，只读（phase 由下面那个参数覆盖）。
// 参数 zone — 点位语义分类，取 Zone 枚举。
// 参数 phase — 阶段，取 Phase 枚举；只用来过滤点表的 phases 位，不改 plan.phase。
// 返回 — 点表 id；没有可用点返回 -1。
// 副作用 — 无（纯函数，内部复制 PlanState）。
int pick_point(const Config& cfg, const Observation& obs, const PlanState& plan,
               int zone, int phase);
// 洞出口到目标点的距离。**已不参与可行性判定**（depth_limit 不再拦点），保留给调试/日志用。
// 同区域返回 0；跨区域取路线里最后一条隧道的出口对正点到目标点的距离；不可达返回极大值。
// 参数 obs — 当前观测，只读；region（当前区域）和 pos（挑远端对正点用）。
// 参数 cfg — 全局配置，只读；隧道表。
// 参数 p — 目标点定义，只读。
// 返回 — 距离，单位 m；不可达时是个 1e9 量级的大数，别当真实距离用。
// 副作用 — 无（纯函数）。
double point_depth(const Observation& obs, const Config& cfg, const PointDef& p);

}  // namespace sentry_decide
