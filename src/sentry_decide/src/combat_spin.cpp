#include "sentry_decide/combat_spin.hpp"

#include <algorithm>
#include <cmath>

namespace sentry_decide
{
namespace
{
constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
}  // namespace

void CombatSpinController::clear_timers()
{
  state_ = kSpinIdle;
  under_fire_until_s_ = -1.0;
  engaged_until_s_ = -1.0;
}

void CombatSpinController::reset()
{
  clear_timers();
  dir_ = 1;
  last_match_gen_ = 0;
  baseline_valid_ = false;
  was_alive_ = false;
  last_injury_ = 0;
  has_last_injury_ = false;
  last_hp_ = 0;
  last_hit_detected_ = false;
  last_flip_s_ = -1.0;
}

float CombatSpinController::update(const CombatSpinInput& in, const CombatSpinConfig& cfg)
{
  if (!std::isfinite(in.now_s))
  {
    last_hit_detected_ = false;
    clear_timers();
    return 0.0f;
  }

  // 新局或复活瞬间仅同步伤害/血量基线，避免上一条命结束到复活时的跳变误触发受击
  if (in.match_generation != last_match_gen_)
  {
    last_match_gen_ = in.match_generation;
    baseline_valid_ = false;
    was_alive_ = false;
    has_last_injury_ = false;
    clear_timers();
  }

  const bool alive = in.hp > 0;
  bool hit_detected = false;
  if (in.ref_received && in.referee_alive && in.game_progress == 4 && alive)
  {
    if (!baseline_valid_ || !was_alive_)
    {
      baseline_valid_ = true;
      last_hp_ = in.hp;
      has_last_injury_ = in.has_injury_damage;
      if (in.has_injury_damage) last_injury_ = in.injury_total_damage;
    }
    else
    {
      const bool injury_up =
          in.has_injury_damage && has_last_injury_ && in.injury_total_damage > last_injury_;
      const bool hp_drop = in.hp < last_hp_;
      hit_detected = injury_up || hp_drop;
      last_hp_ = in.hp;
      if (in.has_injury_damage)
      {
        last_injury_ = in.injury_total_damage;
        has_last_injury_ = true;
      }
      else
      {
        has_last_injury_ = false;
      }
    }
    was_alive_ = true;
  }
  else
  {
    if (!alive) was_alive_ = false;
    baseline_valid_ = false;
    has_last_injury_ = false;
  }
  last_hit_detected_ = hit_detected;

  // 硬安全门控：任一不满足立即置 0 并清空保持计时
  const bool hard_gate = !cfg.enabled || !in.ref_received || in.game_progress != 4 || !alive ||
                         in.nav_phase == kNavPhaseTunnel ||
                         (in.has_fold && in.fold_state != kFoldUnfolded) ||
                         in.chassis_mode != 2;
  if (hard_gate)
  {
    clear_timers();
    return 0.0f;
  }

  const double now = in.now_s;
  const bool ref_disconnected_in_match = !in.referee_alive && in.game_progress == 4;
  const bool combat_active = ref_disconnected_in_match || in.visual_enemy_locked ||
                             (in.out_of_combat == 0 && !in.opening_outpost_only);

  if (hit_detected)
  {
    under_fire_until_s_ = now + cfg.under_fire_hold_s;
    engaged_until_s_ = std::max(engaged_until_s_, now + cfg.engaged_hold_s);
    if (last_flip_s_ < 0.0 || (now - last_flip_s_) >= cfg.dir_flip_cooldown_s)
    {
      dir_ = -dir_;
      last_flip_s_ = now;
    }
  }
  else if (combat_active)
  {
    engaged_until_s_ = std::max(engaged_until_s_, now + cfg.engaged_hold_s);
  }

  const double move_scale = (in.nav_state == kGoalRunning) ? cfg.move_scale : 1.0;
  double omega = 0.0;
  if (under_fire_until_s_ >= 0.0 && now < under_fire_until_s_)
  {
    state_ = kSpinUnderFire;
    omega = static_cast<double>(dir_) * move_scale *
            (cfg.under_fire_base_rad_s +
             cfg.under_fire_amp_rad_s * std::sin(kTwoPi * cfg.under_fire_freq_hz * now));
  }
  else if (engaged_until_s_ >= 0.0 && now < engaged_until_s_)
  {
    state_ = kSpinEngaged;
    omega = static_cast<double>(dir_) * move_scale *
            (cfg.engaged_base_rad_s +
             cfg.engaged_amp_rad_s * std::sin(kTwoPi * cfg.engaged_freq_hz * now));
  }
  else
  {
    state_ = kSpinIdle;
    omega = 0.0;
  }

  if (cfg.max_omega_rad_s > 0.0)
  {
    omega = std::clamp(omega, -cfg.max_omega_rad_s, cfg.max_omega_rad_s);
  }
  return static_cast<float>(omega);
}

}  // namespace sentry_decide
