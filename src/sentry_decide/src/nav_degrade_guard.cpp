#include "sentry_decide/nav_degrade_guard.hpp"

#include <algorithm>
#include <cmath>

namespace sentry_decide
{

int remote_heal_cost_gold(double stage_remain_time_s)
{
  if (!std::isfinite(stage_remain_time_s)) stage_remain_time_s = 0.0;
  const double clamped = std::clamp(420.0 - stage_remain_time_s, 0.0, 420.0);
  return 50 + static_cast<int>(std::ceil(clamped / 60.0 * 20.0));
}

uint8_t degraded_posture_code(bool low_hp, bool under_fire, bool engaged)
{
  if (low_hp || under_fire) return 2;  // DEFENCE
  if (engaged) return 1;               // ATTACK
  return 2;                            // DEFENCE (禁止 MOVE)
}

void NavDegradeGuard::reset()
{
  mode_ = NavDegradeMode::Normal;
  has_anchor_ = false;
  anchor_x_ = 0.0;
  anchor_y_ = 0.0;
  has_stall_since_ = false;
  stall_since_sec_ = 0.0;
  alt_attempts_used_ = 0;
}

void NavDegradeGuard::notify_alt_unavailable()
{
  mode_ = NavDegradeMode::DegradedTurret;
  has_stall_since_ = false;
}

NavDegradeOutput NavDegradeGuard::update(const NavHealthInput& in, const NavDegradeConfig& cfg)
{
  NavDegradeOutput out;
  if (!cfg.enabled || !in.match_running)
  {
    reset();
    return out;
  }

  const bool pose_fresh = in.has_pose && std::isfinite(in.pose_x) && std::isfinite(in.pose_y) &&
                          std::isfinite(in.pose_age_sec) && in.pose_age_sec >= 0.0 &&
                          in.pose_age_sec <= cfg.pose_stale_sec;

  // 过洞期间冻结：不累计停滞时间、不进降级、不触发恢复，避免干扰洞内机构安全。
  if (in.nav_phase == 2)
  {
    has_stall_since_ = false;
    out.mode = mode_;
    out.alt_attempts_used = alt_attempts_used_;
    out.freeze_target = (mode_ == NavDegradeMode::DegradedTurret);
    out.forbid_move_posture = (mode_ == NavDegradeMode::DegradedTurret);
    out.allow_emergency_remote_heal = false;
    return out;
  }

  // 已在降级原地炮台模式：目标实际已到达且定位恢复，或车体相对锚点真实位移 >= recover_dist_m 即自动恢复 Normal。
  if (mode_ == NavDegradeMode::DegradedTurret && pose_fresh)
  {
    if (in.active_target_reached)
    {
      reset();
      return out;
    }
    if (!has_anchor_)
    {
      has_anchor_ = true;
      anchor_x_ = in.pose_x;
      anchor_y_ = in.pose_y;
    }
    else if (std::hypot(in.pose_x - anchor_x_, in.pose_y - anchor_y_) >= cfg.recover_dist_m)
    {
      reset();
      has_anchor_ = true;
      anchor_x_ = in.pose_x;
      anchor_y_ = in.pose_y;
      return out;
    }
  }

  // 操作手接管期间冻结停滞计时，不误判降级。
  if (in.nav_phase == 3)
  {
    has_stall_since_ = false;
    if (mode_ != NavDegradeMode::DegradedTurret)
    {
      has_anchor_ = false;
    }
    out.mode = mode_;
    out.alt_attempts_used = alt_attempts_used_;
    out.freeze_target = (mode_ == NavDegradeMode::DegradedTurret);
    out.forbid_move_posture = (mode_ == NavDegradeMode::DegradedTurret);
    out.allow_emergency_remote_heal = false;
    return out;
  }

  // B 进程自身死在 phase==0（nav_status_stale）且仍有未到达目标时，同样纳入停滞判定。
  const bool nav_ready_effective = in.nav_ready && !in.nav_status_stale;
  const bool expect_motion =
      in.has_active_goal && !in.active_target_reached && (in.nav_phase == 1 || in.nav_status_stale);
  if (!expect_motion)
  {
    has_stall_since_ = false;
    if (mode_ != NavDegradeMode::DegradedTurret)
    {
      mode_ = NavDegradeMode::Normal;
      has_anchor_ = false;
      alt_attempts_used_ = 0;
    }
  }
  else if (pose_fresh)
  {
    if (!has_anchor_)
    {
      has_anchor_ = true;
      anchor_x_ = in.pose_x;
      anchor_y_ = in.pose_y;
      has_stall_since_ = true;
      stall_since_sec_ = in.now_sec;
    }
    else
    {
      const double moved = std::hypot(in.pose_x - anchor_x_, in.pose_y - anchor_y_);
      const double move_thresh =
          (mode_ == NavDegradeMode::DegradedTurret) ? cfg.recover_dist_m : cfg.progress_dist_m;
      if (moved >= move_thresh)
      {
        mode_ = NavDegradeMode::Normal;
        alt_attempts_used_ = 0;
        anchor_x_ = in.pose_x;
        anchor_y_ = in.pose_y;
        has_stall_since_ = true;
        stall_since_sec_ = in.now_sec;
      }
      else
      {
        if (!has_stall_since_)
        {
          has_stall_since_ = true;
          stall_since_sec_ = in.now_sec;
        }
        else if (mode_ != NavDegradeMode::DegradedTurret &&
                 (in.now_sec - stall_since_sec_) >= cfg.stall_sec)
        {
          if (!nav_ready_effective || alt_attempts_used_ >= cfg.max_alt_attempts)
          {
            mode_ = NavDegradeMode::DegradedTurret;
          }
          else
          {
            mode_ = NavDegradeMode::StalledTryAlt;
            ++alt_attempts_used_;
            out.request_alt_target = true;
            stall_since_sec_ = in.now_sec;
          }
        }
      }
    }
  }
  else
  {
    // 位姿停更/无效：不刷新锚点，累计停滞后直接进 DegradedTurret。
    if (!has_stall_since_)
    {
      has_stall_since_ = true;
      stall_since_sec_ = in.now_sec;
    }
    else if (mode_ != NavDegradeMode::DegradedTurret &&
             (in.now_sec - stall_since_sec_) >= cfg.stall_sec)
    {
      mode_ = NavDegradeMode::DegradedTurret;
    }
  }

  out.mode = mode_;
  out.alt_attempts_used = alt_attempts_used_;
  out.freeze_target = (mode_ == NavDegradeMode::DegradedTurret);
  out.forbid_move_posture = (mode_ == NavDegradeMode::DegradedTurret);
  out.allow_emergency_remote_heal = (mode_ == NavDegradeMode::DegradedTurret);
  return out;
}

}  // namespace sentry_decide
