#include "sentry_decide/navigation_executor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sentry_decide
{
namespace nav
{
namespace
{
constexpr double kFar = 1e9;

// 两区域是否存在不用过洞的自由边。当前场地没有任何自由边：
// 跨区一律走洞，所以 own_low↔own_high 必然经过 mid 中转。
bool is_free_edge(int, int) { return false; }

// 一条有向穿越：从绑定到 region_in 的入口对正点进，从另一端出去。
struct Hop
{
  int tunnel = -1;
  int region_in = -1;
  int region_out = -1;
  Vec2 entry{};
  Vec2 exit{};
};

void collect_hops(const Config& cfg, std::vector<Hop>& out)
{
  for (std::size_t i = 0; i < cfg.tunnels.size(); ++i)
  {
    const auto& t = cfg.tunnels[i];
    if (t.align_region[0] < 0 || t.align_region[1] < 0) continue;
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
}  // namespace

const PointDef* find_point_def(const Config& cfg, int id)
{
  if (id < 0) return nullptr;
  for (const auto& p : cfg.points)
    if (p.id == id) return &p;
  return nullptr;
}

std::vector<int> route_tunnels(const Config& cfg, int from, int to)
{
  std::vector<int> route;
  if (from == to) return route;
  std::vector<Hop> hops;
  collect_hops(cfg, hops);
  if (hops.empty()) return route;

  // 每过一个洞代价相同，只按洞数选路；相同洞数按洞表顺序确定。
  const double kHopPenalty = 1000.0;
  std::vector<double> best(kRegionCount, kFar);
  std::vector<int> best_parent(kRegionCount, -1);
  std::vector<int> best_tunnel(kRegionCount, -1);
  std::vector<bool> done(kRegionCount, false);
  best[from] = 0.0;

  for (int iter = 0; iter < kRegionCount; ++iter)
  {
    int cur = -1;
    for (int r = 0; r < kRegionCount; ++r)
    {
      if (done[r] || best[r] >= kFar) continue;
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
      if (is_free_edge(cur, nxt)) continue;
      const double cand = best[cur] + kHopPenalty;
      if (cand < best[nxt])
      {
        best[nxt] = cand;
        best_parent[nxt] = cur;
        best_tunnel[nxt] = h.tunnel;
      }
    }
  }

  if (best[to] >= kFar) return route;
  std::vector<int> rev;
  int node = to;
  while (node != from && node >= 0 && rev.size() < kRegionCount)
  {
    if (best_tunnel[node] >= 0) rev.push_back(best_tunnel[node]);
    node = best_parent[node];
  }
  route.assign(rev.rbegin(), rev.rend());
  return route;
}

// 要不要过洞只看"当前这一段"落在哪个区域：决策点的途经点本身就是导航目标，
// 所以第一段可能同区（先走完），之后某一段跨区时再过洞。
int stage_region(const ExecState& ex)
{
  return ex.stage_region >= 0 ? ex.stage_region : ex.target_region;
}

bool needs_tunnel(const NavContext& ctx)
{
  if (ctx.ex.tunnel.active) return true;
  if (!ctx.ex.have_target) return false;
  const int region = stage_region(ctx.ex);
  return region >= 0 && region != ctx.current_region;
}

}  // namespace nav
}  // namespace sentry_decide
