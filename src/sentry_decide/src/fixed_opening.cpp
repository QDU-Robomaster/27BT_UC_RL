#include "sentry_decide/fixed_opening.hpp"
#include "sentry_decide/navigation_core.hpp"
#include <cmath>
#include <limits>

namespace sentry_decide {
namespace {
// 沿B同样的最少洞数/最近中心规则估算配置路线长度，含入口、中心与出口。
// 不是无障碍直线替代跨区路程，也不声称是Nav2实际绕障后的路径长度。
double recovery_distance(const Observation& obs, const Config& cfg, int point_id) {
  const auto* point = find_point(cfg, point_id);
  const double unknown = std::numeric_limits<double>::infinity();
  if (!point || !obs.pose_valid || obs.region < 0) return unknown;
  Vec2 position = obs.pos;
  int region = obs.region;
  double total = 0.;
  auto distance = [](Vec2 a, Vec2 b) { return std::hypot(a.x-b.x, a.y-b.y); };
  for (size_t count = 0; region != point->region; ++count) {
    if (!cfg.caps.has_fold || cfg.strategy == 0 || count >= cfg.tunnels.size()) return unknown;
    const int id = nav::select_next_tunnel(cfg, region, point->region, position);
    if (id < 0) return unknown;
    const auto& tunnel = cfg.tunnels[id];
    const int side = tunnel.align_region[0] == region ? 0 : 1;
    total += distance(position, tunnel.align[side]) + distance(tunnel.align[side], tunnel.center) +
             distance(tunnel.center, tunnel.align[1-side]);
    position = tunnel.align[1-side];
    region = tunnel.align_region[1-side];
  }
  total += distance(position, point->pos);
  return std::isfinite(total) ? total : unknown;
}
}

bool FixedOpeningRecovery::update(const Observation& obs, const Config& cfg) {
  if (!std::isfinite(obs.hp) || !std::isfinite(obs.hp_max) || obs.hp < 0 || obs.hp_max <= 0 ||
      obs.shots < 0) return false;
  const double ratio = obs.hp / obs.hp_max;
  if (ratio < cfg.hp_home_ratio || obs.shots < cfg.rule_ammo_home_min) active = true;
  if (active && ratio >= cfg.hp_resume_ratio && obs.shots >= cfg.rule_ammo_resume_min) reset();
  if (!active) return true;

  // 免费弹仍回家；只有弹已达到解除线时才比较两侧9号增益点回血。
  auto eligible = [&](int id) {
    if (id == 100) return true;
    if (obs.shots < cfg.rule_ammo_resume_min) return false;
    const int index = id == 201 ? 0 : 1;
    return (id == 201 || id == 203) && obs.outposts[index].known && obs.outposts[index].control == 0;
  };
  // 在途保持恢复点；控制权失去或新增补弹需求时重新选择。
  if (target >= 0 && eligible(target) && std::isfinite(recovery_distance(obs,cfg,target))) return true;
  target = -1;
  double best = std::numeric_limits<double>::infinity();
  for (int id : {100,201,203}) {
    if (!eligible(id)) continue;
    const double distance = recovery_distance(obs,cfg,id);
    if (distance < best) { best = distance; target = id; }
  }
  return true;
}
}
