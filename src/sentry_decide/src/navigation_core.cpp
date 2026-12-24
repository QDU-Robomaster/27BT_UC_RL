#include "sentry_decide/navigation_core.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>

#include "sentry_decide/config_loader.hpp"

namespace sentry_decide
{
namespace nav
{
namespace
{
constexpr double kFieldW = 28.0;
constexpr double kFieldH = 15.0;

// 射线法。压边结果不保证；分区边界缝隙已在生成时并入 mid，不影响全覆盖。
bool inside(const std::vector<Vec2>& poly, const Vec2& p)
{
  bool in = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
  {
    const Vec2& a = poly[i];
    const Vec2& b = poly[j];
    if (((a.y > p.y) != (b.y > p.y)) &&
        (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x))
      in = !in;
  }
  return in;
}

int swap_side(int region)
{
  switch (region)
  {
    case kOwnLow: return kEnemyLow;
    case kEnemyLow: return kOwnLow;
    case kOwnHigh: return kEnemyHigh;
    case kEnemyHigh: return kOwnHigh;
    default: return region;
  }
}
}  // namespace

int select_next_tunnel(const Config& cfg, int from, int to, const Vec2& position)
{
  if (from < 0 || to < 0 || from == to ||
      !std::isfinite(position.x) || !std::isfinite(position.y)) return -1;
  std::unordered_map<int, int> hops{{to, 0}};
  std::queue<int> pending;
  pending.push(to);
  while (!pending.empty())
  {
    const int region = pending.front();
    pending.pop();
    for (const auto& tunnel : cfg.tunnels)
      for (int side = 0; side < 2; ++side)
        if (tunnel.align_region[side] == region)
        {
          const int next = tunnel.align_region[1 - side];
          if (next >= 0 && hops.emplace(next, hops.at(region) + 1).second)
            pending.push(next);
        }
  }
  if (!hops.count(from)) return -1;
  int best = -1;
  double distance = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < cfg.tunnels.size(); ++i)
  {
    const auto& tunnel = cfg.tunnels[i];
    int next = -1;
    if (tunnel.align_region[0] == from) next = tunnel.align_region[1];
    else if (tunnel.align_region[1] == from) next = tunnel.align_region[0];
    if (!hops.count(next) || hops.at(next) != hops.at(from) - 1) continue;
    const double d = std::hypot(position.x - tunnel.center.x, position.y - tunnel.center.y);
    if (!std::isfinite(d)) continue;
    if (d < distance - 1e-12 ||
        (std::abs(d - distance) <= 1e-12 && best >= 0 && tunnel.name < cfg.tunnels[best].name))
    {
      best = static_cast<int>(i);
      distance = d;
    }
  }
  return best;
}

bool RegionMap::load(const std::string& partition_yaml, std::string& error)
{
  try
  {
    const YAML::Node doc = YAML::LoadFile(partition_yaml);
    const YAML::Node layers = doc["coverage_layers"];
    if (!layers || !layers.IsSequence() || layers.size() == 0)
    {
      error = "区域划分缺少 coverage_layers";
      return false;
    }
    std::vector<Layer> out;
    for (const auto& n : layers)
    {
      Layer l;
      l.order = n["order"].as<int>();
      if (!region_from_name(n["region"].as<std::string>(), l.region))
      {
        error = "区域划分 region 名非法: " + n["region"].as<std::string>();
        return false;
      }
      if (!region_from_name(n["mirror_region"].as<std::string>(), l.mirror_region))
      {
        error = "区域划分 mirror_region 名非法";
        return false;
      }
      for (const auto& poly : n["polygons"])
      {
        std::vector<Vec2> pts;
        for (const auto& pt : poly) pts.push_back(Vec2{pt[0].as<double>(), pt[1].as<double>()});
        if (pts.size() < 3)
        {
          error = "区域划分多边形顶点少于 3 个";
          return false;
        }
        l.polygons.push_back(std::move(pts));
      }
      out.push_back(std::move(l));
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const Layer& a, const Layer& b) { return a.order < b.order; });
    layers_ = std::move(out);
    return true;
  }
  catch (const std::exception& e)
  {
    error = std::string("读取区域划分失败: ") + e.what();
    return false;
  }
}

int RegionMap::classify(const Vec2& field, int own_faction) const
{
  int region = -1;
  const Vec2 mirrored{kFieldW - field.x, kFieldH - field.y};
  for (const auto& layer : layers_)
    for (const auto& poly : layer.polygons)
    {
      if (inside(poly, field)) region = layer.region;
      // 镜像多边形命中等价于把点镜像回红半场后再测原多边形。
      if (inside(poly, mirrored)) region = layer.mirror_region;
    }
  return own_faction == 2 ? swap_side(region) : region;
}

bool operator_is_new(OperatorState& st, bool referee_alive, double x, double y)
{
  if (!referee_alive) return false;
  if (!std::isfinite(x) || !std::isfinite(y)) return false;
  if (st.has_last && st.last.x == x && st.last.y == y) return false;  // 1 Hz 重发
  st.has_last = true;
  st.last = Vec2{x, y};
  return true;
}

void operator_assign(OperatorState& st, const Vec2& target)
{
  st.active = true;
  st.target = target;
  st.arrived = false;
  st.calm_since_s = -1.0;
  st.pending.reset();
}

void operator_observe(OperatorState& st, bool out_of_combat, double now_s)
{
  if (!st.active || !st.arrived)
  {
    st.calm_since_s = -1.0;
    return;
  }
  if (!out_of_combat) st.calm_since_s = -1.0;
  else if (st.calm_since_s < 0.0) st.calm_since_s = now_s;
}

bool operator_clear_due(const OperatorState& st, double now_s, double hold_s)
{
  return st.active && st.arrived && st.calm_since_s >= 0.0 &&
         now_s - st.calm_since_s >= hold_s;
}

void operator_release(OperatorState& st)
{
  st.active = false;
  st.arrived = false;
  st.calm_since_s = -1.0;
  st.pending.reset();
}

void operator_clear_last(OperatorState& st)
{
  st.has_last = false;
  st.last = Vec2{};
}

}  // namespace nav
}  // namespace sentry_decide
