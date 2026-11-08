// 纯逻辑核心实现：不依赖 ROS，所有状态由调用方持有。
#include "sentry_decide/core.hpp"

#include <algorithm>
#include <set>
#include <cmath>
#include <stdexcept>

// 术语速查（本文件出现的缩写，后文不再重复解释）：
//   RL    — Reinforcement Learning，强化学习策略：吃观测向量、吐 13 个整数的高层指令；
//   BT    — BehaviorTree，行为树：把决策翻译成导航 / 过洞 / 开火等动作并执行；
//   Guard — 安全过滤层（apply_guard）：对任何来源的决策做最后一道合法性裁剪；
//   BFS   — Breadth-First Search，广度优先搜索：route_tunnels / regions_reachable 用它；
//   S1/S2 — 两套打法：S1 不过洞（只在自己半场活动），S2 允许折叠云台过洞去对面；
//   Ports — 数据端口抽象：把决策层与 ROS 话题隔开（裁判 / 位姿 / 雷达 / 自瞄 / 导航）；
//   保底  — 纯规则决策（planner_fallback），完全不依赖 RL；
//   仲裁  — 在 RL 决策与保底决策之间按 profile 选一个（choose_decision）。
namespace sentry_decide
{
namespace
{
// π（弧度制）：角度换算与角度归一化用
constexpr double kPi = 3.14159265358979323846;
// 无穷远 / 不可达的占位大数：距离或代价无解时用它表示
constexpr double kFar = 1e9;

// 求两点间的欧氏距离。
// 参数：a、b — 两个点，地图系坐标（单位 m）。
// 返回：两点直线距离（单位 m）。
// 副作用：无。
double dist(const Vec2& a, const Vec2& b) { return std::hypot(a.x - b.x, a.y - b.y); }

bool has_valid_pose(const Observation& obs)
{
  return obs.pose_valid && std::isfinite(obs.pos.x) && std::isfinite(obs.pos.y);
}

// 判断阶段位掩码里某个阶段是否被允许。
// 参数：mask — 阶段位掩码，bit(Phase) 置位表示允许该阶段；phase — 阶段编号（kPhaseOutpost=1 等）。
// 返回：true = 该阶段被允许；phase 越界（<0 或 >= kPhaseCount）时返回 false。
// 副作用：无。
bool phase_bit(uint32_t mask, int phase)  // mask — 阶段位掩码；phase — 阶段编号
{
  if (phase < 0 || phase >= kPhaseCount) return false;
  return ((mask >> phase) & 1u) != 0u;
}

// 判断两个决策的六个关键字段是否完全一致（仲裁时比较 RL 与保底用）。
// 参数：a、b — 待比较的两个决策。
// 返回：true = 目标点、隧道、目标类型、目标 id、开火、自由开火六项全部相同。
// 副作用：无。
bool same_decision(const Decision& a, const Decision& b)  // a、b — 待比较的两个决策
{
  return a.target_point == b.target_point && a.tunnel_id == b.tunnel_id &&
         a.target_type == b.target_type && a.target_id == b.target_id &&
         a.fire_allowed == b.fire_allowed && a.free_fire == b.free_fire;
}

}  // namespace

// 判断打人位是否离洞口的闸线太近（太近会挡在过洞路径上）。
// 参数：cfg — 配置，提供 tunnels 表与 gate_clear_m 阈值（单位 m）；p — 待判定点，地图系（m）。
// 返回：true = 到某条隧道两个对正点连线的距离小于 gate_clear_m，该点不可用。
// 副作用：无。
// 打人位离闸线（两个对正点连线）太近则不可用
bool too_close_to_gate(const Config& cfg, const Vec2& p)  // cfg — 配置；p — 待判定点（地图系，m）
{
  for (const auto& t : cfg.tunnels)
  {
    if (dist_to_segment(p, t.align[0], t.align[1]) < cfg.gate_clear_m) return true;
  }
  return false;
}


// 判断两个决策的六个关键字段是否存在差异（即 same_decision 的取反）。
// 参数：a、b — 待比较的两个决策。
// 返回：true = 至少有一项关键字段不同。
// 副作用：无。
bool key_fields_differ(const Decision& a, const Decision& b)  // a、b — 待比较的两个决策
{
  return a.target_point != b.target_point || a.tunnel_id != b.tunnel_id ||
         a.target_type != b.target_type || a.target_id != b.target_id ||
         a.fire_allowed != b.fire_allowed || a.free_fire != b.free_fire;
}

// 判断 RL 是否“想买东西但被 Guard 拦下”（用于统计 RL 犯错次数）。
// 参数：raw — Guard 之前的原始决策；safe — Guard 之后的决策。
// 返回：true = raw 请求买弹或买血，而 safe 里对应请求被取消。
// 副作用：无。
bool buy_requested_but_blocked(const Decision& raw, const Decision& safe)  // raw / safe
{
  return (raw.buy_ammo && !safe.buy_ammo) || (raw.buy_hp && !safe.buy_hp);
}

// ---------------------------------------------------------------- 几何
// 把任意角度归一化到 [-π, π] 区间（两端等价）。
// 参数：a — 待归一化的角度（弧度，可为任意大小）。
// 返回：归一化后的角度（弧度）。
// 副作用：无。
double wrap_pi(double a)  // a — 待归一化角度（弧度）
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

// 角度转弧度。
// 参数：d — 角度（单位：度）。
// 返回：对应的弧度值。
// 副作用：无。
double deg2rad(double d) { return d * kPi / 180.0; }  // d — 角度（度）

// 把场地系（图纸 / STL）坐标变换到导航地图系：先绕原点旋转 dyaw，再平移 (dx, dy)。
// 参数：p — 场地系坐标（单位 m）；t — 变换参数，enabled 为 false 时原样返回 p。
// 返回：地图系坐标（单位 m）。
// 副作用：无。
Vec2 apply_frame_transform(const Vec2& p, const FrameTransform& t)  // p — 场地系点；t — 变换参数
{
  if (!t.enabled) return p;
  const double x = p.x;
  const double y = p.y;
  const double a = deg2rad(t.dyaw_deg);
  const double c = std::cos(a);
  const double s = std::sin(a);
  const double xr = x * c - y * s;
  const double yr = x * s + y * c;
  return Vec2{xr + t.dx, yr + t.dy};
}

void rotate_tactical_geometry(Config& cfg)
{
  const auto mirror = [](Vec2& p) { p.x = 28.0 - p.x; p.y = 15.0 - p.y; };
  for (auto& p : cfg.points) mirror(p.pos);
  for (auto& p : cfg.outposts) mirror(p);
  for (auto& p : cfg.high_ground) mirror(p);
  for (auto& t : cfg.tunnels)
  {
    mirror(t.center);
    for (auto& p : t.corners) mirror(p);
    for (auto& p : t.align) mirror(p);
  }
}

// T is measured once with red deployment. Blue NAV axes also turn by pi.
// Compose S(T(p)), never T(S(p)): the calibration translation must rotate too.
FrameTransform navigation_to_referee(const FrameTransform& red_calibration, int own_faction)
{
  if (own_faction != 1 && own_faction != 2)
    throw std::invalid_argument("navigation transform requires red or blue faction");
  auto result = red_calibration;
  if (own_faction == 2)
  {
    result.dx = 28.0 - result.dx;
    result.dy = 15.0 - result.dy;
    result.dyaw_deg += 180.0;
  }
  return result;
}

// 判断点是否在四边形内部（射线法；压边结果不保证）。
// 参数：p — 待判定点，地图系（m）；poly — 四个顶点组成的四边形（地图系，m）。
// 返回：true = 点在多边形内部。
// 副作用：无。
bool point_in_polygon(const Vec2& p, const std::array<Vec2, 4>& poly)  // p；poly — 四边形
{
  bool inside = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
  {
    const Vec2& a = poly[i];
    const Vec2& b = poly[j];
    const bool cross = ((a.y > p.y) != (b.y > p.y)) &&
                       (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x);
    if (cross) inside = !inside;
  }
  return inside;
}

// 把雷达给的敌人相对坐标换算成地图系坐标。
// 参数：obs — 当前观测（用 chassis_yaw 把车体系转到世界系）；
//       cfg — 配置（enemy_rel_frame：0 = 车体系 x 前 / y 左，1 = 已是世界系）；
//       rel — 敌人相对位置（单位 m）。
// 返回：敌人的地图系坐标（单位 m）。
// 副作用：无。
Vec2 enemy_world_pos(const Observation& obs, const Config& cfg, Vec2 rel)  // rel — 相对坐标（m）
{
  if (cfg.enemy_rel_frame == 1) return rel;      // 已经是世界/地图系
  const double c = std::cos(obs.chassis_yaw);
  const double s = std::sin(obs.chassis_yaw);
  return Vec2{obs.pos.x + c * rel.x - s * rel.y, obs.pos.y + s * rel.x + c * rel.y};
}

// 判断是否有敌人踩进了高地（“入侵高地”）。
// 参数：obs — 当前观测（遍历 enemies）；cfg — 配置（提供高地多边形与敌人相对坐标口径）。
// 返回：true = 至少有一个已知、且未确认死亡的敌人位于高地上。
// 副作用：无。
bool any_enemy_on_high(const Observation& obs, const Config& cfg)  // obs — 观测；cfg — 配置
{
  for (const auto& e : obs.enemies)
  {
    if (!e.known || e.type == 6) continue;
    if (e.alive_known && !e.alive) continue;      // 已知死了不算入侵
    if (in_high_ground(cfg, enemy_world_pos(obs, cfg, e.rel))) return true;
  }
  return false;
}

// 判断一个地图系点是否算“在高地上”，两条判据取或：
//   判据一：落在 cfg.high_ground 多边形内（0.5–0.6 m 台面）；
//   判据二：同时靠近“高地侧对正点”和任一前哨（台面进出口 / 坡道口）。
// 参数：cfg — 配置（high_ground 多边形、tunnels、outposts、high_ground_near_m，单位 m）；
//       map_pos — 待判定点，地图系（m）。
// 返回：true = 在高地上；cfg.high_ground 为空且不满足判据二时恒 false。
// 副作用：无。
bool in_high_ground(const Config& cfg, Vec2 map_pos)  // cfg — 配置；map_pos — 地图系点（m）
{
  // 判据一：在 0.5–0.6 m 台面的多边形内
  const auto& poly = cfg.high_ground;
  if (poly.size() >= 3)
  {
    bool inside = false;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
    {
      const Vec2& a = poly[i];
      const Vec2& b = poly[j];
      const bool cross = ((a.y > map_pos.y) != (b.y > map_pos.y)) &&
                         (map_pos.x < (b.x - a.x) * (map_pos.y - a.y) / (b.y - a.y) + a.x);
      if (cross) inside = !inside;
    }
    if (inside) return true;
  }

  // 判据二：同时离"高地侧对正点"和任一前哨都 < 阈值（台面进出口/坡道口）
  bool near_align = false;
  for (const auto& t : cfg.tunnels)
  {
    for (int k = 0; k < 2; ++k)
    {
      if (t.align_region[k] != kOwnHigh && t.align_region[k] != kEnemyHigh) continue;
      if (dist(t.align[k], map_pos) < cfg.high_ground_near_m) near_align = true;
    }
  }
  if (!near_align) return false;
  for (const auto& o : cfg.outposts)
  {
    if (dist(o, map_pos) < cfg.high_ground_near_m) return true;
  }
  return false;
}

// 求点到四边形的距离。
// 参数：p — 待判定点，地图系（m）；poly — 四边形四个顶点（地图系，m）。
// 返回：点在内部（含压边）返回 0；否则返回到最近边的距离（单位 m）。
// 副作用：无。
double dist_to_polygon(const Vec2& p, const std::array<Vec2, 4>& poly)  // p；poly — 四边形
{
  if (point_in_polygon(p, poly)) return 0.0;
  double best = 1e9;
  for (int i = 0; i < 4; ++i)
  {
    best = std::min(best, dist_to_segment(p, poly[i], poly[(i + 1) % 4]));
  }
  return best;
}

// 判断点是否“确实在四边形内部”：在内部且离每条边都超过 margin。
// 参数：p — 待判定点，地图系（m）；poly — 四边形四个顶点（m）；
//       margin — 安全边距（单位 m），离每条边都要超过它。
// 返回：true = 在内部且到最近边的距离大于 margin；压边 / 贴边都算 false。
// 副作用：无。
bool polygon_inside(const Vec2& p, const std::array<Vec2, 4>& poly, double margin)
{
  if (!point_in_polygon(p, poly)) return false;
  double nearest = 1e9;
  for (int i = 0; i < 4; ++i)
  {
    nearest = std::min(nearest, dist_to_segment(p, poly[i], poly[(i + 1) % 4]));
  }
  return nearest > margin;
}

// 判断点在有向线段 a→b 的哪一侧（叉积符号）。
// 参数：p — 待判定点；a、b — 有向线段的起点与终点（均为地图系，m）。
// 返回：叉积值；> 0 表示 p 在 a→b 左侧，< 0 表示右侧，0 表示共线。
// 副作用：无。
double side_of_line(const Vec2& p, const Vec2& a, const Vec2& b)  // p — 点；a、b — 有向线段
{
  return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
}

// 求点 p 在 a→b 方向上的投影长度（带符号，不截断到线段范围内）。
// 参数：p — 待投影点；a、b — 参考线段的起点与终点（均为地图系，m）。
// 返回：投影长度（单位 m）；a、b 重合（长度平方 < 1e-12）时返回 0。
// 副作用：无。
double project_on(const Vec2& p, const Vec2& a, const Vec2& b)  // p — 点；a、b — 参考线段
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-12) return 0.0;
  return ((p.x - a.x) * dx + (p.y - a.y) * dy) / std::sqrt(len2);
}

// 求点到线段的最短距离（投影参数截断到 [0,1]，因此也考虑两个端点）。
// 参数：p — 待判定点；a、b — 线段的起点与终点（均为地图系，m）。
// 返回：最短距离（单位 m）；a、b 重合时退化为到 a 的距离。
// 副作用：无。
double dist_to_segment(const Vec2& p, const Vec2& a, const Vec2& b)  // p — 点；a、b — 线段
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-12) return dist(p, a);
  double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
  t = std::clamp(t, 0.0, 1.0);
  const Vec2 proj{a.x + t * dx, a.y + t * dy};
  return dist(p, proj);
}

// ---------------------------------------------------------------- 区域路由
// 判断两个区域之间是否存在“不用过洞就能开过去”的自由边。
// 参数：a、b — 两个区域编号（Region 枚举值）。
// 返回：本实现恒为 false —— 当前配置下没有任何自由边，所有跨区域移动都必须过洞。
// 副作用：无（两个参数都被显式忽略）。
bool is_free_edge(int a, int b)  // a、b — 区域编号
{
  // 没有任何 free 边：**所有跨区域移动都必须过洞（折叠穿隧道）**。
  // 具体走哪条洞、要过几条，由每条隧道两端的 align_region 配置决定（route_tunnels 做 BFS），
  // 不存在"固定几段"的说法：低→中、中→高、低→低 各要几条，全看对正点怎么绑区域。
  // mid 只是中间的区域；没有任何两个区域能直接开过去。
  (void)a;
  (void)b;
  return false;
}

// 找一条连接区域 a 与区域 b 的隧道（两端对正点绑定的区域正好是 a 和 b，不分前后）。
// 参数：cfg — 配置（提供 tunnels 表）；a、b — 两个区域编号（Region）。
// 返回：隧道下标；找不到返回 -1；对正点区域未定（<0）的隧道跳过。
// 副作用：无。
int find_tunnel(const Config& cfg, int a, int b)  // a、b — 区域编号
{
  for (size_t i = 0; i < cfg.tunnels.size(); ++i)
  {
    const auto& t = cfg.tunnels[i];
    if (t.align_region[0] < 0 || t.align_region[1] < 0) continue;  // 对正点区域未定
    const bool ab = (t.align_region[0] == a && t.align_region[1] == b);
    const bool ba = (t.align_region[0] == b && t.align_region[1] == a);
    if (ab || ba) return static_cast<int>(i);
  }
  return -1;
}

// 洞内的一条“有向穿越”：从绑定到 region_in 的入口对正点进，从另一端的对正点出去。
// collect_hops 会把每条隧道展开成两条有向 Hop（正反各一条）。各字段含义见行尾注。
// 洞内的一条“有向穿越”：从 region_in 的入口对正点进，到另一端 region_out 出去。
// 注意：入口点必须是**绑定到 region_in 的那个对正点**（align_region[k] == region_in），
// 不能拿两端里近的那个瞎选——否则会用错侧的对正点。
struct Hop
{
  int tunnel = -1;  // 隧道下标（cfg.tunnels 的下标）；-1 = 无效
  int region_in = -1;  // 入口侧区域编号（Region）；-1 = 未定
  int region_out = -1;  // 出口侧区域编号（Region）；-1 = 未定
  Vec2 entry;  // 入口对正点坐标（地图系，m）
  Vec2 exit;  // 出口对正点坐标（地图系，m）
};

// 把配置里所有隧道展开成有向 Hop 列表，供路由搜索使用。
// 参数：cfg — 配置（提供 tunnels 表）；out — 输出参数，函数只 push_back 追加，不先清空。
// 返回：无。
// 副作用：修改 out（追加若干 Hop）；对正点区域未定（<0）的隧道整条跳过。
static void collect_hops(const Config& cfg, std::vector<Hop>& out)  // out — 输出：追加有向 Hop
{
  for (size_t i = 0; i < cfg.tunnels.size(); ++i)
  {
    const auto& t = cfg.tunnels[i];
    if (t.align_region[0] < 0 || t.align_region[1] < 0) continue;   // 对正点区域未定
    for (int k = 0; k < 2; ++k)
    {
      Hop h;
      h.tunnel = static_cast<int>(i);
      h.region_in = t.align_region[k];
      h.region_out = t.align_region[1 - k];
      h.entry = t.align[k];
      h.exit = t.align[1 - k];
      out.push_back(h);
    }
  }
}

// 路由（不带位置版本）：只按“洞数最少”求 from → to 的隧道序列。
// 参数：cfg — 配置；from、to — 起点 / 终点区域编号（Region）。
// 返回：需要依次经过的隧道下标列表；同区域或不可达时返回空。
// 副作用：无（内部转调带位置的重载，use_pos=false）。
// 不说话的位置版本：纯按洞数最少（不管距离），给不需要位置的地方用
std::vector<int> route_tunnels(const Config& cfg, int from, int to)  // from、to — 区域编号
{
  return route_tunnels(cfg, from, to, nullptr, false);
}

// 路由（带位置版本）：洞数最少优先，洞数相同则整条路走下来对正点距离最短。
// 参数：cfg — 配置；from、to — 起点 / 终点区域编号（Region）；
//       from_pos — 起点位置（地图系，m），use_pos 为 false 时可为 nullptr；
//       use_pos — 是否把“走到入口对正点的距离”计入代价。
// 返回：依次经过的隧道下标列表；同区域或不可达时返回空。
// 副作用：无（搜索用的数组都是局部变量）。
// 带位置的路由：**洞数最少优先，洞数相同则整条路走下来对正点距离最短**。
// 每一段的入口都取"绑定到当前区域"的那个对正点（对正点 ↔ region 的对应关系在这里体现）。
std::vector<int> route_tunnels(const Config& cfg, int from, int to, const Vec2* from_pos,
                              bool use_pos)  // use_pos — 是否计入距离
{
  std::vector<int> tunnels;
  if (from == to) return tunnels;

  std::vector<Hop> hops;
  collect_hops(cfg, hops);
  if (hops.empty()) return tunnels;

  const double kHopPenalty = 1000.0;     // 洞数优先：多一个洞代价远超距离
  std::vector<double> best(kRegionCount, kFar * 1000.0);
  std::vector<int> best_parent(kRegionCount, -1);
  std::vector<int> best_tunnel(kRegionCount, -1);
  std::vector<Vec2> best_entry_at(kRegionCount);   // 到达该区域时用的出口点
  std::vector<bool> done(kRegionCount, false);

  best[from] = 0.0;
  best_entry_at[from] = from_pos ? *from_pos : Vec2{0.0, 0.0};

  for (int iter = 0; iter < kRegionCount; ++iter)
  {
    int cur = -1;
    for (int r = 0; r < kRegionCount; ++r)
    {
      if (done[r] || best[r] >= kFar * 1000.0) continue;
      if (cur < 0 || best[r] < best[cur]) cur = r;
    }
    if (cur < 0) break;
    done[cur] = true;
    if (cur == to) break;

    for (const auto& h : hops)
    {
      if (h.region_in != cur) continue;
      const int nxt = h.region_out;
      if (nxt < 0 || nxt >= kRegionCount || done[nxt]) continue;
      const double travel = use_pos ? dist(best_entry_at[cur], h.entry) : 0.0;
      const double cand = best[cur] + kHopPenalty + travel;
      if (cand < best[nxt])
      {
        best[nxt] = cand;
        best_parent[nxt] = cur;
        best_tunnel[nxt] = h.tunnel;
        best_entry_at[nxt] = h.exit;
      }
    }
  }

  if (best[to] >= kFar * 1000.0) return {};   // 不可达

  std::vector<int> rev;
  int node = to;
  while (node != from && node >= 0)
  {
    if (best_tunnel[node] >= 0) rev.push_back(best_tunnel[node]);
    node = best_parent[node];
  }
  tunnels.assign(rev.rbegin(), rev.rend());
  return tunnels;
}

// 判断两个区域之间是否可达（BFS，边 = 隧道 或 自由边）。
// 参数：cfg — 配置；from、to — 起点 / 终点区域编号（Region）。
// 返回：true = 可达（from == to 也算可达）。
// 副作用：无。
bool regions_reachable(const Config& cfg, int from, int to)  // from、to — 区域编号
{
  if (from == to) return true;
  const int n = kRegionCount;
  std::vector<bool> visited(n, false);
  std::vector<int> queue;
  queue.push_back(from);
  visited[from] = true;
  while (!queue.empty())
  {
    const int cur = queue.front();
    queue.erase(queue.begin());
    if (cur == to) return true;
    for (int nxt = 0; nxt < n; ++nxt)
    {
      if (nxt == cur || visited[nxt]) continue;
      if (find_tunnel(cfg, cur, nxt) < 0 && !is_free_edge(cur, nxt)) continue;
      visited[nxt] = true;
      queue.push_back(nxt);
    }
  }
  return false;
}

// ---------------------------------------------------------------- 深度
// 求“洞出口到目标点”的距离。已不参与可行性判定，保留给调试 / 日志用。
// 参数：obs — 当前观测（用 obs.region 与 obs.pos）；cfg — 配置；p — 目标点定义。
// 返回：同区域返回 0；不可达返回 kFar；否则返回“目标点 → 最后一段洞的出口对正点”的距离（m）。
// 副作用：无。
double point_depth(const Observation& obs, const Config& cfg, const PointDef& p)  // p — 目标点
{
  if (p.region == obs.region) return 0.0;
  const auto route = route_tunnels(cfg, obs.region, p.region);
  if (route.empty()) return kFar;
  const auto& t = cfg.tunnels[route.back()];
  // 出口对正点：取离当前车更远的那个
  const Vec2 exit_align =
      dist(obs.pos, t.align[0]) >= dist(obs.pos, t.align[1]) ? t.align[0] : t.align[1];
  return dist(p.pos, exit_align);
}

// ---------------------------------------------------------------- 买弹 / 买血
// 判断现在直接远程买弹是否合理（弹少、有钱、已脱战）。
// 参数：obs — 当前观测（弹数、金币、掉血时间、最近敌人距离）；
//       cfg — 配置（ammo_buy_* / buy_need_peace_s / combat_enemy_m 等阈值）。
// 返回：true = 允许买弹。
// 副作用：无。
bool buy_ammo_allowed(const Observation& obs, const Config& cfg)  // obs — 观测；cfg — 配置
{
  if (obs.tactical.purchase_busy || obs.tactical.out_of_combat != 1 || obs.tactical.exchangeable < 100 ||
      obs.tactical.remote_ammo_times < 0 || obs.tactical.remote_ammo_times >= 15) return false;
  if (obs.shots > cfg.ammo_buy_min_shots) return false;
  if (obs.coins < std::max(150, cfg.ammo_buy_min_coins)) return false;
  if (obs.since_hp_drop_s < cfg.buy_need_peace_s) return false;              // 刚掉血
  if (obs.dist_nearest_enemy >= 0 && obs.dist_nearest_enemy < cfg.combat_enemy_m) return false;
  return true;
}

// 判断现在直接远程买血是否合理（血少、有钱、已脱战）。
// 参数：obs — 当前观测（血量、血量上限、金币、掉血时间、最近敌人距离）；
//       cfg — 配置（hp_buy_* / buy_need_peace_s / combat_enemy_m 等阈值）。
// 返回：true = 允许买血。
// 副作用：无。
bool buy_hp_allowed(const Observation& obs, const Config& cfg)  // obs — 观测；cfg — 配置
{
  if (obs.tactical.purchase_busy || obs.tactical.out_of_combat != 1 || obs.tactical.remote_hp_times < 0 ||
      obs.tactical.remote_hp_times >= 15) return false;
  const double ratio = obs.hp / std::max(1.0, obs.hp_max);
  if (ratio >= cfg.hp_buy_ratio) return false;
  const double cost = 50.0 + std::ceil(std::clamp(obs.t_match_s, 0.0, 420.0) / 60.0 * 20.0);
  if (obs.coins < std::max(cost, double(cfg.hp_buy_min_coins))) return false;
  if (obs.since_hp_drop_s < cfg.buy_need_peace_s) return false;
  if (obs.dist_nearest_enemy >= 0 && obs.dist_nearest_enemy < cfg.combat_enemy_m) return false;
  return true;
}

// ---------------------------------------------------------------- 脱战选点
// 找最近的“雷达可见”敌人的世界坐标。
// 参数：obs — 当前观测；cfg — 配置（敌人相对坐标口径）；
//       out — 输出参数，找到时写入敌人地图系坐标（m）。
// 返回：true = 找到；false = 没有可见敌人（此时 out 不被写入）。
// 副作用：修改 out。
bool nearest_enemy_pos(const Observation& obs, const Config& cfg, Vec2& out)  // out — 输出坐标
{
  if (!has_valid_pose(obs)) return false;
  bool found = false;
  double best = 1e9;
  for (const auto& e : obs.enemies)
  {
    if (!e.known || !e.visible || e.type == 6) continue;
    const double d = dist(obs.pos, enemy_world_pos(obs, cfg, e.rel));
    if (d < best)
    {
      best = d;
      out = enemy_world_pos(obs, cfg, e.rel);
      found = true;
    }
  }
  return found;
}

// 挑一个“用来脱战”的点：同区域、离敌人尽量远，又别跑太远（保留迅速回战的能力）。
// 参数：obs — 当前观测；cfg — 配置（disengage_* 阈值）；plan — 计划状态（供 point_usable 判阶段）。
// 返回：选中的点 id；没有合适点返回 -1。
// 副作用：无（只读 plan）。
int pick_disengage_point(const Observation& obs, const Config& cfg, const PlanState& plan)
{
  if (!has_valid_pose(obs)) return -1;
  Vec2 enemy;
  const bool have_enemy = nearest_enemy_pos(obs, cfg, enemy);
  int best_id = -1;
  double best_score = -1e9;
  for (const auto& p : cfg.points)
  {
    if (!point_usable(obs, cfg, plan, p)) continue;
    if (p.region != obs.region) continue;                    // 同区域才能迅速回战
    const double travel = dist(obs.pos, p.pos);
    if (travel > cfg.disengage_max_travel_m) continue;
    const double away = have_enemy ? dist(p.pos, enemy) : 0.0;
    // 主项：离敌人越远越好；次项：别跑太远（保留迅速回战的能力）。
    // 达不到"理想距离"只是降权，不是直接排除 —— 场上常常没有完美的点。
    const double short_of_ideal = (have_enemy && away < cfg.disengage_min_enemy_m)
                                      ? (cfg.disengage_min_enemy_m - away)
                                      : 0.0;
    const double score = away - 0.5 * travel - 2.0 * short_of_ideal;
    if (score > best_score)
    {
      best_score = score;
      best_id = p.id;
    }
  }
  return best_id;
}

// ---------------------------------------------------------------- 点位
// 按 id 在点表里查点。
// 参数：cfg — 配置（提供 points 表）；id — 点 id。
// 返回：指向该点的指针（指向 cfg.points 内部元素，cfg 生命周期内有效）；找不到返回 nullptr。
// 副作用：无。
const PointDef* find_point(const Config& cfg, int id)  // id — 点 id
{
  for (const auto& p : cfg.points)
  {
    if (p.id == id) return &p;
  }
  return nullptr;
}

// 判断一个点当前是否可选：区域已定、阶段允许、不贴闸线、可达
// （S1 策略或无折叠能力时排除需要过洞的点），且 S1 不进对方半场。
// 参数：obs — 当前观测；cfg — 配置；plan — 计划状态（提供 phase）；p — 待判定点。
// 返回：true = 该点当前可用。
// 副作用：无。
bool point_usable(const Observation& obs, const Config& cfg, const PlanState& plan,  // obs/cfg/plan
                  const PointDef& p)  // p — 待判定点
{
  if (p.region < 0) return false;               // 区域还没定：不可选
  if (!phase_bit(p.phases, plan.phase)) return false;
  if (too_close_to_gate(cfg, p.pos)) return false;

  if (!regions_reachable(cfg, obs.region, p.region)) return false;
  const auto route = route_tunnels(cfg, obs.region, p.region);
  if (!route.empty())
  {
    if (cfg.strategy == 0) return false;        // S1：不过洞
    if (!cfg.caps.has_fold) return false;       // 折叠未实现
  }

  // 对方半场的点不再做深度拦截（用户确认过这批点都是可用的）：
  // 只保留 S1 的"绝不进对方半场"这一条策略约束。
  const bool enemy_side = p.enemy_half || p.region >= kEnemyLow;
  if (enemy_side && cfg.strategy == 0) return false;   // S1：绝不进对方半场
  return true;
}

// 判断某个 zone 是否算“家”（补给区就是家，同一个 zone 兼管回血与领弹）。
// 参数：zone — 点位语义分类（Zone 枚举值）。
// 返回：true = zone == kZoneHome。
// 副作用：无。
// 补给区就是家：home 一个 zone 同时承担"回血点/领弹点"，不再有 supply zone
static bool is_home_like(int zone)  // zone — 点位语义分类
{
  return zone == kZoneHome;
}

// 在“家（补给）”类点里挑一个当前可用的，优先离车最近的。
// 参数：cfg — 配置；obs — 当前观测；plan — 计划状态；
//       phase — 用哪个阶段去判点的可用性（不改 plan）。
// 返回：选中的点 id；没有可用点返回 -1。
// 副作用：无（内部用 plan 的副本，不改调用方的 plan）。
int pick_home(const Config& cfg, const Observation& obs, const PlanState& plan,  // cfg / obs / plan
                     int phase)  // phase — 判定用阶段
{
  int best = -1;
  double best_d = kFar;
  for (const auto& p : cfg.points)
  {
    if (!is_home_like(p.zone)) continue;
    PlanState tmp = plan;
    tmp.phase = phase;
    if (!point_usable(obs, cfg, tmp, p)) continue;
    // 定位无效时不能用距离（位置是垃圾值）→ 距离当作 0，退化成"按点表顺序取第一个可用点"
    const double d = has_valid_pose(obs) ? dist(obs.pos, p.pos) : 0.0;
    if (best < 0 || d < best_d)
    {
      best_d = d;
      best = p.id;
    }
  }
  return best;
}

// 在指定 zone 的点里挑一个当前可用的，取离车最近的。
// 参数：cfg — 配置；obs — 当前观测；plan — 计划状态；zone — 点位语义分类（Zone）；
//       phase — 判定可用性时用的阶段。
// 返回：选中的点 id；没有可用点返回 -1。
// 副作用：无。
int pick_point(const Config& cfg, const Observation& obs, const PlanState& plan, int zone,
               int phase)  // phase — 判定用阶段
{
  if (!has_valid_pose(obs)) return -1;
  int best = -1;
  double best_d = kFar;
  for (const auto& p : cfg.points)
  {
    if (p.zone != zone) continue;
    PlanState tmp = plan;
    tmp.phase = phase;
    if (!point_usable(obs, cfg, tmp, p)) continue;
    const double d = dist(obs.pos, p.pos);
    if (d < best_d)
    {
      best_d = d;
      best = p.id;
    }
  }
  return best;
}

// ---------------------------------------------------------------- 观测
// 组装一帧观测：把 Ports 里的裁判 / 位姿 / 雷达 / 自瞄数据拍平成 Observation，
// 同时更新 PlanState 里的记账（当前区域、补给节奏、掉血时间、击杀时间）。
// 参数：ports — 数据端口（裁判、位姿、云台、雷达、自瞄、导航状态）；
//       cfg — 配置（阈值与点表）；plan — 计划状态，本函数会读写它；
//       seq — 本帧观测序号（由调用方递增）；now_s — 当前时间（比赛秒，用于算各 since_* 字段）。
// 返回：组装好的 Observation。
// 副作用：写 plan（current_region / last_kill_s / last_kill_count / last_supply_s /
//         last_shots / last_hp / last_hp_drop_s）。
Observation build_observation(Ports& ports, const Config& cfg, PlanState& plan,  // ports — 数据端口
                              uint32_t seq, double now_s)  // seq — 帧序号；now_s — 比赛秒
{
  (void)cfg;
  Observation o;
  o.seq = seq;
  o.tactical = ports.tactical_state();
  o.radar_team = ports.radar_team_state();
  o.aim_age_ms = ports.aim_age_ms();
  o.stamp_ms = static_cast<uint32_t>(static_cast<uint64_t>(now_s * 1000.0));

  const RefereeSnapshot ref = ports.referee();
  o.battery_ratio = ref.battery_ratio;
  o.power_limit_w = ref.power_limit_w;
  o.ref_age_ms = ref.valid ? std::max(0.0, static_cast<double>(static_cast<uint32_t>(static_cast<uint64_t>(now_s * 1000.0)) - ref.stamp_ms)) + ref.source_age_ms : 1e9;
  o.hp = ref.hp;
  o.hp_max = std::max(1, ref.hp_max);
  o.shots = ref.shots;
  o.coins = ref.coins;
  o.alive = ref.valid && ref.hp > 0;

  if (ref.valid && ref.stage_remain_s >= 0.0)
  {
    o.phase_remain_s = ref.stage_remain_s;
    o.t_match_s = std::max(0.0, 420.0 - ref.stage_remain_s);
  }

  const BasePose pose = ports.base_pose();
  o.pos = Vec2{pose.x, pose.y};
  o.pose_valid = pose.valid && std::isfinite(pose.x) && std::isfinite(pose.y);
  o.chassis_yaw = pose.yaw;
  o.gimbal_relative = ports.gimbal_relative();
  const int fold_state = ports.fold_state();
  o.folded = fold_state == kFoldFolded;
  o.fold_ready = !cfg.caps.has_fold || fold_state == kFoldUnfolded;
  o.region = plan.current_region;
  const auto enemies = ports.radar_enemies();
  const auto mates = ports.radar_mates();
  std::copy(enemies.begin(), enemies.end(), o.enemies);
  std::copy(mates.begin(), mates.end(), o.mates);
  o.base_hp = ports.own_base_hp();
  o.control_deg = ports.own_control_deg();
  o.on_high = o.pose_valid && in_high_ground(cfg, o.pos);
  o.enemy_on_high = any_enemy_on_high(o, cfg);
  o.phase = plan.phase;
  o.nav_state = ports.nav_state();
  o.nav_running = (o.nav_state == kGoalRunning);

  o.outposts[0].hp = ref.own_outpost_hp;
  o.outposts[0].known = ref.valid && ref.own_outpost_hp >= 0;
  o.outposts[0].alive = ref.own_outpost_hp > 0;
  // 0x0101 is a team-relative control state, not the entity owner.
  o.outposts[0].owner = (o.tactical.own_outpost_control == 0 ||
                         o.tactical.own_outpost_control == 1) ? 1 : 0;
  if (ref.outpost_state_valid)
  {
    o.outposts[0].control = ref.outpost_state;
  }
  if (o.tactical.own_outpost_control >= 0)
    o.outposts[0].control = static_cast<int>(o.tactical.own_outpost_control);
  // 无有效雷达数据时保持裁判值/未知；仿真和实车适配层使用同一入口。
  o.outposts[1].hp = ref.enemy_outpost_hp;
  o.outposts[1].known = ref.valid && ref.enemy_outpost_hp >= 0;
  o.outposts[1].alive = ref.enemy_outpost_hp > 0;
  o.outposts[1].owner = (o.tactical.enemy_outpost_control == 0 ||
                         o.tactical.enemy_outpost_control == 1) ? 1 : 0;
  if (o.tactical.enemy_outpost_control >= 0)
    o.outposts[1].control = static_cast<int>(o.tactical.enemy_outpost_control);
  const auto terminal_posts = ports.outpost_status();
  for (size_t i = 0; i < terminal_posts.size(); ++i)
  {
    const auto& p = terminal_posts[i];
    if (p.hp >= 0)
    {
      o.outposts[i].hp = p.hp;
      o.outposts[i].known = true;
      o.outposts[i].alive = p.hp > 0;
    }
    if (p.status >= 1 && p.status <= 4)
    {
      const int control = p.status == 1 ? 0 : p.status == 2 ? 1 : 2;
      o.outposts[i].control = control;
      if (i == 0) o.tactical.own_outpost_control = control;
      else o.tactical.enemy_outpost_control = control;
    }
  }
  const auto posts = ports.radar_outposts();
  for (size_t i = 0; i < posts.size(); ++i)
    if (!o.outposts[i].known && posts[i].known) o.outposts[i] = posts[i];

  o.radar_state = ports.radar_state();
  o.radar_age_ms = ports.radar_age_ms();

  // 击杀：雷达按灯条判死；未接雷达时 kills() 返回 -1，两个维度保持 -1（未知）
  const int kills = ports.kills();
  o.kill_count = kills;
  if (kills >= 0 && plan.last_kill_count >= 0 && kills > plan.last_kill_count)
  {
    plan.last_kill_s = now_s;
  }
  if (kills >= 0) plan.last_kill_count = kills;
  o.since_kill_s = (plan.last_kill_s > -1e8) ? (now_s - plan.last_kill_s) : -1.0;

  // **区域以导航为准**：导航/定位侧给出 current_region 时直接采用（它才知道车真正在哪）。
  // 导航没给（返回 -1）时，才用决策层自己的记账兜底：
  // 开局 start_region、过洞展开后由 TunnelAction 写入的出口区域。
  // 这样既不会用"普通导航成功"去猜区域，也不会在导航能提供时各算一套。
  const int nav_region = ports.current_region();
  if (nav_region >= 0 && nav_region < kRegionCount) plan.current_region = nav_region;
  o.region = plan.current_region;

  // 补给节奏：弹数跳增 = 领到了（官方不给"可领取"字段，只能自己估）
  if (plan.last_shots >= 0 && o.shots >= plan.last_shots + cfg.supply_claim_delta &&
      o.tactical.supply_rfid == 1 && !o.tactical.purchase_busy)
  {
    plan.last_supply_s = o.t_match_s;
    plan.last_supply_credit_s = std::floor(o.t_match_s / cfg.supply_cooldown_s) * cfg.supply_cooldown_s;
  }
  plan.last_shots = o.shots;
  o.since_supply_s = (plan.last_supply_s < 0) ? -1.0 : o.t_match_s - plan.last_supply_s;
  const double last_claim = plan.last_supply_credit_s;
  o.supply_ready = o.t_match_s >= last_claim + cfg.supply_cooldown_s - cfg.supply_lead_s;

  // 掉血时间（估算是否脱战）
  if (plan.last_hp >= 0.0 && o.hp < plan.last_hp - 0.5) plan.last_hp_drop_s = o.t_match_s;
  plan.last_hp = o.hp;
  o.since_hp_drop_s = (plan.last_hp_drop_s < 0) ? 1e9 : o.t_match_s - plan.last_hp_drop_s;

  // 自瞄跟踪（B 系）：距离与方位都是位置直接算出来的，不需要外部再推
  const AimView view = ports.aim_view();
  for (int i = 0; view.valid && i < std::clamp(view.count, 0, 5); ++i)
  {
    const auto& target = view.targets[i];
    if (!target.tracking || !is_attackable_enemy_robot(target.id, o.tactical.faction) ||
        !std::isfinite(target.distance_m) || target.distance_m < 0.0 ||
        !std::isfinite(target.bearing_body)) continue;
    auto& accepted = o.aim[o.aim_count++];
    accepted.tracking = true;
    accepted.id = static_cast<int>(target.id);
    accepted.distance_m = target.distance_m;
    accepted.bearing_body = target.bearing_body;
  }


  // 最近敌人（雷达可见 + 自瞄跟踪取最小）
  double dmin = -1.0;
  for (const auto& e : o.enemies)
  {
    if (!o.pose_valid || !e.known || !e.visible || e.type == 6) continue;
    const double d = dist(o.pos, enemy_world_pos(o, cfg, e.rel));
    dmin = (dmin < 0 || d < dmin) ? d : dmin;
  }
  for (int i = 0; i < o.aim_count && i < 5; ++i)
  {
    if (!o.aim[i].tracking || o.aim[i].id <= 0) continue;
    const double d = o.aim[i].distance_m;
    dmin = (dmin < 0 || d < dmin) ? d : dmin;
  }
  o.dist_nearest_enemy = dmin;
  o.in_combat = o.tactical.out_of_combat >= 0
                    ? o.tactical.out_of_combat == 0
                    : (o.since_hp_drop_s < cfg.combat_hp_drop_s) ||
                      (dmin >= 0 && dmin < cfg.combat_enemy_m);

  // 到家 / 到补给点的距离（没有该 zone 的点就是 -1）
  for (const auto& p : cfg.points)
  {
    if (!o.pose_valid) break;
    const double d = dist(o.pos, p.pos);
    if (p.zone == kZoneHome && (o.dist_home < 0 || d < o.dist_home)) o.dist_home = d;
  }
  // 补给区就是家：内部 dist_supply 与 dist_home 同值。
  o.dist_supply = o.dist_home;
  o.action_age_s = plan.last_point >= 0 ? std::max(0.0, o.t_match_s - plan.last_point_s) : -1.0;
  if (o.t_match_s - plan.switch_window_s >= 5.0 || o.t_match_s < plan.switch_window_s)
  {
    plan.switch_count = 0;
    plan.switch_window_s = o.t_match_s;
  }
  o.switch_count_5s = plan.switch_count;


  return o;
}

// 前哨锁：按当前对侧阵地控制码判断某个 zone 是否允许去。
// 参数：obs — 当前观测（控制码来自 typed FieldEvent/summary）；cfg — 配置（side_choice 兜底）；
//       plan — 计划状态（side 优先）；zone — 待判定的点位语义分类。
// 返回：true = 允许（对侧已非“本队未控制且存活”，或 zone 属于前哨 / 家 / 回防 / 夺回，或 R 侧的洞口）。
// 副作用：无。
// 同一前哨锁判定用于训练掩码和执行 Guard，避免采样后必被改写。
static bool outpost_lock_allows(const Observation& obs, const Config& cfg,
                                const PlanState& plan, int zone)  // plan、zone
{
  const bool enemy_control_known = obs.outposts[1].known &&
      (obs.outposts[1].control == 0 || obs.outposts[1].control == 1 ||
       obs.outposts[1].control == 2);
  const bool enemy_contest = enemy_control_known && obs.outposts[1].alive &&
      obs.outposts[1].control == 2;
  if (!enemy_contest && enemy_control_known) return true;
  const int side = plan.side >= 0 ? plan.side : cfg.side_choice;
  return zone == kZoneOutpost || zone == kZoneHome || zone == kZoneDefend ||
         zone == kZoneRetake || (side == 1 && zone == kZoneHole);
}

// ---------------------------------------------------------------- 掩码
// 构建动作掩码：告诉 RL 这一步哪些点 / 洞 / 目标 / 操作是合法的。
// 参数：obs — 当前观测；cfg — 配置；plan — 计划状态（只读）。
// 返回：Mask（allowed_points / allowed_tunnels / allowed_targets /
//        allow_free_fire / allow_fire / allow_buy_ammo / allow_buy_hp）。
// 副作用：无。
Mask build_mask(const Observation& obs, const Config& cfg, const PlanState& plan)  // obs/cfg/plan
{
  Mask m;
  if (!has_valid_pose(obs) || !std::isfinite(obs.ref_age_ms) || obs.ref_age_ms > cfg.ref_stale_ms) return m;
  for (const auto& p : cfg.points)
  {
    if (!point_usable(obs, cfg, plan, p)) continue;
    if (!outpost_lock_allows(obs, cfg, plan, p.zone)) continue;
    m.allowed_points.push_back(p.id);
  }

  if (cfg.caps.has_fold && cfg.strategy == 1)
  {
    for (size_t i = 0; i < cfg.tunnels.size(); ++i)
    {
      const auto& t = cfg.tunnels[i];
      if (t.align_region[0] < 0 || t.align_region[1] < 0) continue;  // 未定区域，不可选
      if (!regions_reachable(cfg, obs.region, t.align_region[0]) &&
          !regions_reachable(cfg, obs.region, t.align_region[1]))
        continue;
      m.allowed_tunnels.push_back(static_cast<int>(i));
    }
  }

  // 可打目标 = 雷达已知 ∪ 自瞄当前跟踪到的
  std::set<int> ids;
  for (const auto& e : obs.enemies)
  {
    if (e.type == 6 || (e.alive_known && !e.alive)) continue;
    if (e.known && e.visible && is_attackable_enemy_robot(e.id, obs.tactical.faction)) ids.insert(e.id);
  }
  for (int i = 0; i < obs.aim_count && i < 5; ++i)
  {
    if (obs.aim[i].tracking && is_attackable_enemy_robot(obs.aim[i].id, obs.tactical.faction)) ids.insert(obs.aim[i].id);
  }
  // 前哨**不进** allowed_targets：RL 用 target_type=2 + target_id=0/1 选前哨，
  // 掩码列表保持"只装机器人 id"，这样动作头语义不变、也不需要 token 解码。
  m.allowed_targets.assign(ids.begin(), ids.end());
  // 没有任何可命名的目标，才退化成"自瞄自选"
  const bool faction_known = obs.tactical.faction == 1 || obs.tactical.faction == 2;
  m.allow_free_fire = faction_known && (obs.radar_state == kRadarLost) && m.allowed_targets.empty();

  // 现在能不能扣扳机：有目标可打（指定或自由），且活着、没折叠、有弹
  bool hostile_outpost = false;
  for (const auto& post : obs.outposts)
    hostile_outpost |= post.known && post.alive && post.control == 2;
  m.allow_fire = faction_known && obs.alive && obs.fold_ready && !obs.folded && obs.shots > 0 &&
                 (m.allow_free_fire || !m.allowed_targets.empty() || hostile_outpost);

  // 买弹 / 买血：只在与规则一致时才允许（RL 选了也要过 Guard）
  m.allow_buy_ammo = obs.alive && buy_ammo_allowed(obs, cfg);
  m.allow_buy_hp = obs.alive && buy_hp_allowed(obs, cfg);
  return m;
}

// 巡逻版选点：到达（导航 SUCCESS）或在本点待够 patrol_dwell_s 才换下一个，否则保持当前点。
// 参数：cfg — 配置；obs — 当前观测；plan — 计划状态（读 last_point / last_point_s）；
//       zone — 点位语义分类（Zone）；phase — 判定可用性时用的阶段。
// 返回：选中的点 id；该 zone 没有可用点返回 -1。
// 副作用：无。
// 以下为旧观测驱动选点工具；手写保底在 rule_planner.cpp 中使用独立事实与规则。

int pick_point_patrol(const Config& cfg, const Observation& obs, const PlanState& plan, int zone,
                      int phase)  // phase — 判定用阶段
{
  std::vector<const PointDef*> cand;
  for (const auto& p : cfg.points)
  {
    if (p.zone != zone) continue;
    PlanState tmp = plan;
    tmp.phase = phase;
    if (!point_usable(obs, cfg, tmp, p)) continue;
    cand.push_back(&p);
  }
  if (cand.empty()) return -1;
  if (cand.size() == 1) return cand.front()->id;

  // 到达（导航回 SUCCESS）或在本点待够 patrol_dwell_s → 换下一个；否则保持当前点
  const bool arrived = (obs.nav_state == kGoalSuccess);
  const bool dwelled = (obs.t_match_s - plan.last_point_s) >= cfg.patrol_dwell_s;
  if (!(arrived || dwelled) && plan.last_point >= 0)
  {
    for (const auto* p : cand)
    {
      if (p->id == plan.last_point) return p->id;    // 还在路上：继续去这个点
    }
  }

  size_t idx = 0;
  bool found = false;
  for (size_t i = 0; i < cand.size(); ++i)
  {
    if (cand[i]->id == plan.last_point) { idx = i; found = true; break; }
  }
  if (!found) return cand.front()->id;               // 没有历史点：从第一个开始
  return cand[(idx + 1) % cand.size()]->id;          // 环形取下一个
}

// 给跨区域的目标点配一条隧道（洞数最少优先，洞数相同选入口离车最近的）。
// 参数：obs — 当前观测（提供当前区域与车位）；cfg — 配置；d — 决策，本函数会写 d.tunnel_id。
// 返回：无。
// 副作用：修改 d.tunnel_id（目标同区域或找不到路由时保持原值不变）。
void assign_tunnel(const Observation& obs, const Config& cfg, Decision& d)  // d — 待填决策
{
  if (!has_valid_pose(obs)) { d.tunnel_id = -1; return; }
  // 跨区域的目标必须配一条隧道，否则 NavAction 会直着开过去（未折叠穿洞 = 撞云台）
  const int point = d.target_point;
  if (point >= 0)
  {
    const PointDef* p = find_point(cfg, point);
    if (p != nullptr && p->region >= 0 && p->region != obs.region)
    {
      // 带位置：洞数最少优先，洞数相同选入口离车最近的那条（低↔中都有两座洞）
      const auto route = route_tunnels(cfg, obs.region, p->region, &obs.pos, true);
      if (!route.empty()) d.tunnel_id = route.front();
    }
  }

}

// ---------------------------------------------------------------- 仲裁
// 仲裁：在 RL 决策与保底决策之间按 profile 选一个。
// 参数：rl — RL 给出的决策；rl_fresh — RL 决策是否新鲜（超时则一律用保底）；
//       fb — 保底决策；obs — 当前观测（雷达丢失时给 RL 决策打降级标记）；cfg — 配置（profile）。
// 返回：最终采用的决策（可能是 rl 的副本，也可能是 fb）。
// 副作用：无。
Decision choose_decision(const Decision& rl, bool rl_fresh, const Decision& fb,  // rl — RL 决策
                         const Observation& obs, const Config& cfg)  // obs — 观测；cfg — 配置
{
  if (!rl_fresh) return fb;

  Decision out = rl;
  out.source = (obs.radar_state == kRadarLost) ? kSrcRlDegraded : kSrcRl;

  if (cfg.profile == kProfileShadow) return fb;
  if (cfg.profile == kProfileAssist) return out;

  // safe：退化且分歧时听保底
  if (obs.radar_state != kRadarOk && !same_decision(out, fb)) return fb;
  return out;
}

// ---------------------------------------------------------------- 安全过滤
// 安全过滤层：对进来的决策做最后一道裁剪，约束任何来源的决策；碰撞与制动仍依赖导航和电控。
// 依次处理：阵亡、裁判数据过期、电量、过洞锁定、点可用性、前哨锁、隧道合法性、
//           买弹买血、开火条件、换点抖动抑制。
// 参数：in — 待过滤的决策（RL 或保底）；obs — 当前观测；cfg — 配置；
//       plan — 计划状态，本函数会写 pending_point / pending_count / last_point /
//       last_point_s / switch_count。
// 返回：过滤后的决策。
// 副作用：修改 plan（换点确认与驻留记账）。
Decision apply_guard(const Decision& in, const Observation& obs, const Config& cfg,
                     PlanState& plan)  // plan — 计划状态
{
  Decision d = in;

  if (!obs.alive)
  {
    d.buy_ammo = false;
    d.buy_hp = false;
    d.target_point = -1;
    d.tunnel_id = -1;
    d.target_type = 0;
    d.target_id = 0;
    d.fire_allowed = false;
    d.free_fire = false;
    return d;
  }

  // 裁判数据过期（> ref_stale_ms）：不知道血量/弹量/金币，按最保守处理——
  // 保持驻留点、不过洞、不开火、买卖全部取消。宁可站一会儿，也不拿旧数据硬打。
  if (!has_valid_pose(obs) || !std::isfinite(obs.ref_age_ms) || obs.ref_age_ms > cfg.ref_stale_ms)
  {
    d.target_point = -1;
    d.tunnel_id = -1;
    d.target_type = 0;
    d.target_id = 0;
    d.fire_allowed = false;
    d.free_fire = false;
    d.buy_ammo = false;
    d.buy_hp = false;
    return d;
  }

  // 电量：低于危险值直接回家，低于极限值原地停车（比任何战术都优先）
  if (obs.battery_ratio >= 0.0 && obs.battery_ratio < cfg.battery_stop_ratio)
  {
    d.target_point = -1;
    d.tunnel_id = -1;
    d.fire_allowed = false;
    d.free_fire = false;
    d.buy_ammo = false;
    d.buy_hp = false;
    return d;
  }
  if (obs.battery_ratio >= 0.0 && obs.battery_ratio < cfg.battery_home_ratio)
  {
    const int home = pick_home(cfg, obs, plan, plan.phase);
    if (home >= 0) d.target_point = home;
    d.buy_ammo = false;
    d.buy_hp = false;
  }

  // 过洞进行中（五段流程）：**锁定隧道与目标点**。
  // 否则 RL 只要改一次点/洞，TunnelAction 就会被打断重来——跨区域要"洞1→中→洞2"三段，
  // 中途换目标 = 导航被反复重下发 + 折叠状态错乱，这是最危险的一种抖动。
  if (plan.tunnel_lock_id >= 0)
  {
    d.tunnel_id = plan.tunnel_lock_id;
    // 用上锁时记下的目标点（不是 plan.last_point：首帧 last_point 可能还是 -1）
    if (plan.tunnel_lock_point >= 0) d.target_point = plan.tunnel_lock_point;
    // 开火/买卖照常走后面的过滤
  }

  // 点必须可用，否则退回上一个有效点
  if (d.target_point >= 0)
  {
    const PointDef* p = find_point(cfg, d.target_point);
    if (p == nullptr || !point_usable(obs, cfg, plan, *p))
    {
      d.target_point = plan.last_point;
    }
  }

  // 前哨锁：对面前哨还没被推掉之前，只允许前哨 / 家 / 洞口（R 侧） / 回防点。
  // 对面太强时允许先回防（回防点不受锁限制）。
  const bool enemy_control_known = obs.outposts[1].known &&
      (obs.outposts[1].control == 0 || obs.outposts[1].control == 1 ||
       obs.outposts[1].control == 2);
  const bool enemy_outpost_down = enemy_control_known &&
      (!obs.outposts[1].alive || obs.outposts[1].control != 2);
  if (!enemy_outpost_down)
  {
    const auto lock_ok = [&](int zone) {
      return outpost_lock_allows(obs, cfg, plan, zone);
    };
    const PointDef* p = d.target_point >= 0 ? find_point(cfg, d.target_point) : nullptr;
    if (p == nullptr || !lock_ok(p->zone))
    {
      const int forced = pick_point(cfg, obs, plan, kZoneOutpost, plan.phase);
      if (forced >= 0)
      {
        d.target_point = forced;
      }
      else
      {
        const PointDef* last = plan.last_point >= 0 ? find_point(cfg, plan.last_point) : nullptr;
        d.target_point = (last != nullptr && lock_ok(last->zone)) ? plan.last_point : -1;
      }
    }
  }

  // 隧道：没折叠能力 / 下标非法 / 不允许 → 丢弃
  if (d.tunnel_id >= 0)
  {
    const bool valid = d.tunnel_id < static_cast<int>(cfg.tunnels.size());
    if (!cfg.caps.has_fold || cfg.strategy == 0 || !valid) d.tunnel_id = -1;
  }

  // 买弹/买血：钱不够、或在交战中 → 不许下单（脱战才能买）
  if (d.buy_ammo && !buy_ammo_allowed(obs, cfg)) d.buy_ammo = false;
  if (d.buy_hp && !buy_hp_allowed(obs, cfg)) d.buy_hp = false;

  // 开火
  if (obs.folded || !obs.fold_ready) d.fire_allowed = false;
  if (d.free_fire && obs.radar_state != kRadarLost) d.free_fire = false;
  if (d.target_type == 0 && !d.free_fire) d.fire_allowed = false;

  const int requested_point = d.target_point;
  // 过洞锁定期间不再防抖，否则会把锁定目标改回出发侧。
  if (plan.tunnel_lock_id >= 0) return d;

  // 抖动抑制：换点需连续 N 帧一致
  if (d.target_point != plan.pending_point)
  {
    plan.pending_point = d.target_point;
    plan.pending_count = 1;
  }
  else if (plan.pending_count < cfg.switch_confirm_frames)
  {
    ++plan.pending_count;
  }
  const bool dwell_ok = (obs.t_match_s - plan.last_point_s) >= cfg.switch_dwell_s;
  if (plan.pending_count < cfg.switch_confirm_frames && plan.last_point >= 0)
  {
    d.target_point = plan.last_point;                 // 连续帧数不够
  }
  else if (!dwell_ok && plan.last_point >= 0 && d.target_point != plan.last_point)
  {
    d.target_point = plan.last_point;                 // 驻留时间不够，别乱换
  }
  if (d.target_point != plan.last_point &&
      plan.pending_count >= cfg.switch_confirm_frames && dwell_ok)
  {
    plan.last_point = d.target_point;
    plan.last_point_s = obs.t_match_s;
    ++plan.switch_count;
  }

  // 目标被规则或防抖改写时，隧道必须按最终目标一起重算。
  if (d.target_point != in.target_point || d.target_point != requested_point)
  {
    d.tunnel_id = -1;
    if (cfg.caps.has_fold && cfg.strategy == 1) assign_tunnel(obs, cfg, d);
  }
  if (d.target_point < 0) d.tunnel_id = -1;
  // Independent heads cannot name a tunnel unrelated to the final target.
  if (d.tunnel_id >= 0)
  {
    const auto* p = find_point(cfg, d.target_point);
    const auto& tunnel = cfg.tunnels[d.tunnel_id];
    int exit = -1;
    if (tunnel.align_region[0] == obs.region) exit = tunnel.align_region[1];
    if (tunnel.align_region[1] == obs.region) exit = tunnel.align_region[0];
    if (!p || exit < 0 || p->region == obs.region || !regions_reachable(cfg, exit, p->region))
    { d.tunnel_id = -1; d.target_point = -1; }
  }
  return d;
}

}  // namespace sentry_decide
