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

// 应用相似变换：统一缩放、绕原点旋转dyaw，再平移(dx,dy)。B用于map -> decision。
// 参数：p — 场地系坐标（单位 m）；t — 变换参数，enabled 为 false 时原样返回 p。
// 返回：目标坐标系坐标（单位 m）。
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
  return Vec2{t.scale * xr + t.dx, t.scale * yr + t.dy};
}

Vec2 inverse_frame_transform(const Vec2& p, const FrameTransform& t)
{
  if (!t.enabled) return p;
  const double a = deg2rad(t.dyaw_deg);
  const double x = p.x - t.dx, y = p.y - t.dy;
  return {(std::cos(a) * x + std::sin(a) * y) / t.scale,
          (-std::sin(a) * x + std::cos(a) * y) / t.scale};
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
bool buy_ammo_allowed(const Observation& obs, const Config& cfg)
{
  (void)cfg;
  return obs.alive && !obs.tactical.purchase_busy && obs.tactical.out_of_combat == 1 &&
         obs.tactical.can_remote_ammo != 0 &&
         obs.tactical.exchangeable >= 100 && obs.tactical.remote_ammo_times >= 0 &&
         obs.tactical.remote_ammo_times < 65535 && obs.coins >= 150;
}

bool buy_hp_allowed(const Observation& obs, const Config& cfg)
{
  (void)cfg;
  const double cost = 50.0 + std::ceil(std::clamp(obs.t_match_s, 0.0, 420.0)/60.0*20.0);
  return obs.alive && !obs.tactical.purchase_busy && obs.tactical.out_of_combat == 1 &&
         obs.tactical.can_remote_heal != 0 &&
         obs.tactical.remote_hp_times >= 0 && obs.tactical.remote_hp_times < 65535 && obs.coins >= cost;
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
  (void)plan; // 战术阶段不限制 RL 的合法点。
  if (too_close_to_gate(cfg, p.pos)) return false;

  if (!regions_reachable(cfg, obs.region, p.region)) return false;
  const auto route = route_tunnels(cfg, obs.region, p.region);
  if (!route.empty())
  {
    if (!cfg.caps.has_fold) return false;       // 折叠未实现
  }

  return true;
}

// ---------------------------------------------------------------- 观测
// 组装一帧观测：把 Ports 里的裁判 / 位姿 / 雷达 / 自瞄数据拍平成 Observation，
// 同时更新 PlanState 里的记账（当前区域、掉血时间）。
// 参数：ports — 数据端口（裁判、位姿、云台、雷达、自瞄、导航状态）；
//       cfg — 配置（阈值与点表）；plan — 计划状态，本函数会读写它；
//       seq — 本帧观测序号（由调用方递增）；now_s — 当前时间（比赛秒，用于算各 since_* 字段）。
// 返回：组装好的 Observation。
// 副作用：写 plan（current_region / last_hp / last_hp_drop_s）。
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
  if (!ref.valid)
  {
    o.ref_age_ms = 1e9;
  }
  else if (ref.stamp_s >= 0.0)
  {
    o.ref_age_ms = std::max(0.0, (now_s - ref.stamp_s) * 1000.0) + ref.source_age_ms;
  }
  else
  {
    o.ref_age_ms = std::max(0.0, static_cast<double>(o.stamp_ms - ref.stamp_ms)) + ref.source_age_ms;
  }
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
  const int nav_phase = ports.nav_phase();
  const int fold_state = ports.fold_state();
  o.navigation_phase = nav_phase;
  o.fold_state = fold_state;
  o.folded = fold_state == kFoldFolded;
  // 洞中或折叠过程中（B 反馈 phase=2）一律不算 fold_ready，禁火。
  o.fold_ready = nav_phase != kNavPhaseTunnel &&
                 (!cfg.caps.has_fold || fold_state == kFoldUnfolded);
  o.region = plan.current_region;
  const auto enemies = ports.radar_enemies();
  std::copy(enemies.begin(), enemies.end(), o.enemies);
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

  o.radar_state = ports.radar_state();
  o.radar_age_ms = ports.radar_age_ms();

  // 区域由 Ports 按位姿与分区自算（不再订阅 /current_region），洞中保持出发侧不翻面。
  // 返回 -1（位姿无效等）时才用决策层自己的记账兜底：开局 start_region。
  const int nav_region = ports.current_region();
  if (nav_region >= 0 && nav_region < kRegionCount) plan.current_region = nav_region;
  o.region = plan.current_region;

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


  // 最近敌人（FRESH/COASTING 估计轨迹 + 自瞄跟踪取最小，MEMORY/LOST 不计入）
  double dmin = -1.0;
  for (const auto& e : o.enemies)
  {
    const bool active_track = e.visible || e.track_state == kTrackFresh || e.track_state == kTrackCoasting;
    if (!o.pose_valid || !e.known || !active_track || e.type == 6) continue;
    if (!std::isfinite(e.rel.x) || !std::isfinite(e.rel.y)) continue;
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
// ---------------------------------------------------------------- 掩码
// 构建动作掩码：告诉 RL 这一步哪些点 / 洞 / 目标 / 操作是合法的。
// 参数：obs — 当前观测；cfg — 配置；plan — 计划状态（只读）。
// 返回：Mask（allowed_points / allowed_tunnels / allowed_targets /
//        allow_free_fire / allow_fire / allow_buy_ammo / allow_buy_hp）。
// 副作用：无。
FireSafetyTier evaluate_fire_safety(const RefereeSnapshot& ref, int nav_phase, int fold_state,
                                    bool has_fold)
{
  const bool ref_received = ref.valid || ref.referee_alive.has_value();
  const bool ref_alive = ref.referee_alive.value_or(ref.valid);
  if (!ref_received || ref.game_progress != 4 || ref.hp <= 0 ||
      nav_phase == kNavPhaseTunnel || (has_fold && fold_state != kFoldUnfolded))
  {
    return kFireTierHardCease;
  }
  if (!ref_alive || nav_phase == kNavPhaseOperator)
  {
    return kFireTierAutoDefense;
  }
  return kFireTierNormal;
}

bool is_target_q91_blocked(const Observation::Enemy& e, const Observation& obs, const Config& cfg)
{
  if (e.major_status == 2 || e.major_status == 3) return true;
  if (e.major_status == 0) return false;
  if (e.major_status < 0 && e.type == 1 && e.known &&
      std::isfinite(e.rel.x) && std::isfinite(e.rel.y))
  {
    const Vec2 wp = enemy_world_pos(obs, cfg, e.rel);
    return cfg.enemy_supply_zone.contains(wp) || cfg.enemy_assembly_zone.contains(wp);
  }
  return false;
}

Mask build_mask(const Observation& obs, const Config& cfg, const PlanState& plan)  // obs/cfg/plan
{
  Mask m;
  if (!has_valid_pose(obs) || !std::isfinite(obs.ref_age_ms) || obs.ref_age_ms < 0 || obs.ref_age_ms > cfg.ref_stale_ms) return m;
  for (const auto& p : cfg.points)
  {
    if (!point_usable(obs, cfg, plan, p)) continue;
    m.allowed_points.push_back(p.id);
  }

  if (cfg.caps.has_fold)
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

  // 可打目标 = (FRESH/COASTING/visible 估计轨迹 ∪ 自瞄当前跟踪) \ (阵亡 ∪ Q91 无敌/重装装配补给区禁火)
  std::set<int> ids;
  const auto slot_blocked = [&](int robot_id) -> bool {
    for (const auto& e : obs.enemies)
    {
      if (e.id != robot_id) continue;
      if (e.alive_known && !e.alive) return true;
      if (is_target_q91_blocked(e, obs, cfg)) return true;
    }
    return false;
  };
  for (const auto& e : obs.enemies)
  {
    if (e.type == 6 || (e.alive_known && !e.alive)) continue;
    const bool in_range_state = e.visible || e.track_state == kTrackFresh || e.track_state == kTrackCoasting;
    if (e.known && in_range_state && is_attackable_enemy_robot(e.id, obs.tactical.faction) &&
        !is_target_q91_blocked(e, obs, cfg))
    {
      ids.insert(e.id);
    }
  }
  for (int i = 0; i < obs.aim_count && i < 5; ++i)
  {
    const int aid = obs.aim[i].id;
    if (obs.aim[i].tracking && is_attackable_enemy_robot(aid, obs.tactical.faction) &&
        !slot_blocked(aid))
    {
      ids.insert(aid);
    }
  }
  // 前哨**不进** allowed_targets：RL 用 target_type=2 + target_id=0/1 选前哨，
  // 掩码列表保持"只装机器人 id"，这样动作头语义不变、也不需要 token 解码。
  m.allowed_targets.assign(ids.begin(), ids.end());
  // 新规则：满足基本开火前提即允许 free_fire 警戒反击（不再要求 allowed_targets 为空），
  // 避免有目标时自由开火被掩码死锁；free_fire==1 仍要求 target_type==0（apply_guard 不变）。
  const bool faction_known = obs.tactical.faction == 1 || obs.tactical.faction == 2;
  const bool can_fire_base = faction_known && obs.alive && obs.fold_ready && !obs.folded &&
                             obs.navigation_phase != kNavPhaseTunnel && obs.shots > 0;
  m.allow_free_fire = can_fire_base;

  // 现在能不能扣扳机：有目标可打（指定或自由），且活着、没折叠、有弹
  bool hostile_outpost = false;
  for (const auto& post : obs.outposts)
    hostile_outpost |= post.known && post.alive && post.control == 2;
  m.allow_fire = can_fire_base &&
                 (m.allow_free_fire || !m.allowed_targets.empty() || hostile_outpost);

  // 买弹 / 买血：只在与规则一致时才允许（RL 选了也要过 Guard）
  m.allow_buy_ammo = obs.alive && buy_ammo_allowed(obs, cfg);
  m.allow_buy_hp = obs.alive && buy_hp_allowed(obs, cfg);
  return m;
}

// 联合动作合法性检查；拒绝整条动作，不产生战术替代或改写原始样本。
Decision apply_guard(const Decision& in, const Observation& obs, const Config& cfg,
                     PlanState& plan)
{
  Decision d = in;
  const auto mask = build_mask(obs, cfg, plan);
  const auto contains = [](const auto& ids, int id) {
    return std::find(ids.begin(), ids.end(), id) != ids.end();
  };
  // 不挑替代目标，不恢复历史动作。整条非法联合动作拒绝提交。
  bool valid = has_valid_pose(obs) && std::isfinite(obs.ref_age_ms) &&
               obs.ref_age_ms >= 0 && obs.ref_age_ms <= cfg.ref_stale_ms && obs.alive;
  if (d.nav_mode == 0) {
    valid = valid && contains(mask.allowed_points, d.target_point) && d.route_point_ids.size() <= 4;
    for (int id : d.route_point_ids) valid = valid && contains(mask.allowed_points, id);
  }
  if (d.target_type >= 3 || (d.free_fire && d.target_type != 0)) valid = false;
  if (d.fire_allowed && !mask.allow_fire) valid = false;
  if (d.free_fire && !mask.allow_free_fire) valid = false;
  if (d.target_type == 1 && !contains(mask.allowed_targets, d.target_id)) valid = false;
  if (d.target_type == 2 && (d.target_id >= 2 || !obs.outposts[d.target_id].known ||
      !obs.outposts[d.target_id].alive || obs.outposts[d.target_id].control != 2)) valid = false;
  if (d.fire_allowed && d.target_type == 0 && !d.free_fire) valid = false;
  if ((d.buy_ammo && !mask.allow_buy_ammo) || (d.buy_hp && !mask.allow_buy_hp)) valid = false;
  if (!valid) return Decision{};
  d.source = kSrcRl;
  d.tunnel_id = -1;  // 洞与物理执行由 B 自主管理。
  return d;
}

}  // namespace sentry_decide
