#include "sentry_decide/gimbal_cue.hpp"

#include <cmath>

namespace sentry_decide
{

GimbalCue solve_gimbal_cue(uint64_t request_id, uint8_t target_type, uint16_t target_id,
                           bool hard_cease_fire, bool free_fire, const Observation& obs,
                           const Config& cfg)
{
  GimbalCue cue;
  cue.request_id = request_id;
  if (hard_cease_fire || free_fire || target_type == 0) return cue;
  if (!obs.pose_valid || !std::isfinite(obs.pos.x) || !std::isfinite(obs.pos.y)) return cue;

  if (target_type == 1)
  {
    for (const auto& e : obs.enemies)
    {
      if (e.id != static_cast<int>(target_id) || e.type == 6) continue;
      if (e.alive_known && !e.alive) return cue;
      // MEMORY(2) / LOST(3) 严禁触发云台转枪预瞄
      if (!e.known || (!e.visible && e.track_state != kTrackFresh && e.track_state != kTrackCoasting))
      {
        return cue;
      }
      if (!std::isfinite(e.rel.x) || !std::isfinite(e.rel.y)) return cue;
      if (is_target_q91_blocked(e, obs, cfg)) return cue;
      const Vec2 target_pos = enemy_world_pos(obs, cfg, e.rel);
      if (!std::isfinite(target_pos.x) || !std::isfinite(target_pos.y)) return cue;
      const double dx = target_pos.x - obs.pos.x;
      const double dy = target_pos.y - obs.pos.y;
      if (std::hypot(dx, dy) < 1e-4) return cue;
      cue.valid = true;
      cue.target_yaw = wrap_pi(std::atan2(dy, dx));
      return cue;
    }
    return cue;
  }

  if (target_type == 2)
  {
    if (target_id >= 2 || cfg.outposts.size() != 2) return cue;
    const auto& post = obs.outposts[target_id];
    if (!post.known || !post.alive || post.control != 2) return cue;
    const Vec2& p = cfg.outposts[target_id];
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return cue;
    const double dx = p.x - obs.pos.x;
    const double dy = p.y - obs.pos.y;
    if (std::hypot(dx, dy) < 1e-4) return cue;
    cue.valid = true;
    cue.target_yaw = wrap_pi(std::atan2(dy, dx));
    return cue;
  }

  return cue;
}

}  // namespace sentry_decide
