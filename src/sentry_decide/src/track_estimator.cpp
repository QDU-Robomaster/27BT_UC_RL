#include "sentry_decide/track_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace sentry_decide
{
namespace
{
constexpr int kRoles[4] = {1, 3, 4, 7};
constexpr int kEnemySlots[4] = {0, 1, 2, 4};

int role_to_slot_index(int robot_id, int own_faction)
{
  if (own_faction != 1 && own_faction != 2) return -1;
  const int enemy_base = (own_faction == 1) ? 100 : 0;
  const int role = robot_id - enemy_base;
  for (int i = 0; i < 4; ++i)
  {
    if (kRoles[i] == role) return i;
  }
  return -1;
}
}  // namespace

RobotTrackEstimator::RobotTrackEstimator(const TrackEstimatorConfig& cfg) : cfg_(cfg) {}

void RobotTrackEstimator::reset()
{
  last_step_s_ = -1.0;
  last_vis_stamp_us_.fill(0);
  for (auto& s : slots_) clear_slot(s);
}

void RobotTrackEstimator::configure(const TrackEstimatorConfig& cfg) { cfg_ = cfg; }

void RobotTrackEstimator::init_1d(Kalman1D& k, double z, double r)
{
  k.pos = z;
  k.vel = 0.0;
  k.p00 = r;
  k.p01 = 0.0;
  k.p11 = 4.0;
}

void RobotTrackEstimator::predict_1d(Kalman1D& k, double dt, double q_accel)
{
  if (dt <= 0.0) return;
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;
  k.pos += k.vel * dt;
  const double p00_new = k.p00 + 2.0 * dt * k.p01 + dt2 * k.p11 + 0.25 * q_accel * dt4 + 1e-6;
  const double p01_new = k.p01 + dt * k.p11 + 0.5 * q_accel * dt3;
  const double p11_new = k.p11 + q_accel * dt2;
  k.p00 = p00_new;
  k.p01 = p01_new;
  k.p11 = p11_new;
}

void RobotTrackEstimator::update_1d(Kalman1D& k, double z, double r)
{
  const double s = k.p00 + r;
  if (!(s > 0.0) || !std::isfinite(s)) return;
  const double k0 = k.p00 / s;
  const double k1 = k.p01 / s;
  const double innov = z - k.pos;
  k.pos += k0 * innov;
  k.vel += k1 * innov;
  const double p00_new = (1.0 - k0) * k.p00;
  const double p01_new = (1.0 - k0) * k.p01;
  const double p11_new = std::max(1e-6, k.p11 - k1 * k.p01);
  k.p00 = std::max(1e-6, p00_new);
  k.p01 = p01_new;
  k.p11 = p11_new;
}

void RobotTrackEstimator::clamp_slot(SlotState& s) const
{
  s.kx.pos = std::clamp(s.kx.pos, 0.0, cfg_.field_max_x);
  s.ky.pos = std::clamp(s.ky.pos, 0.0, cfg_.field_max_y);
  const double speed = std::hypot(s.kx.vel, s.ky.vel);
  if (cfg_.max_speed_mps > 0.0 && speed > cfg_.max_speed_mps)
  {
    const double scale = cfg_.max_speed_mps / speed;
    s.kx.vel *= scale;
    s.ky.vel *= scale;
  }
}

void RobotTrackEstimator::clear_slot(SlotState& s) const
{
  s.initialized = false;
  s.track_state = kTrackLost;
  s.age_s = -1.0;
  s.kx = Kalman1D{};
  s.ky = Kalman1D{};
}

void RobotTrackEstimator::step(double now_s, int own_faction, const Observation& obs,
                               const AimView& aim_view,
                               std::array<Observation::Enemy, 5>& enemies_in_out,
                               bool radar_meas_new, bool visual_meas_new, double fresh_grace_s)
{
  step_impl(now_s, own_faction, obs, aim_view, enemies_in_out.data(),
            radar_meas_new, visual_meas_new, fresh_grace_s);
}

void RobotTrackEstimator::step(double now_s, int own_faction, const Observation& obs,
                               const AimView& aim_view,
                               Observation::Enemy (&enemies_in_out)[5],
                               bool radar_meas_new, bool visual_meas_new, double fresh_grace_s)
{
  step_impl(now_s, own_faction, obs, aim_view, enemies_in_out,
            radar_meas_new, visual_meas_new, fresh_grace_s);
}

void RobotTrackEstimator::step_impl(double now_s, int own_faction, const Observation& obs,
                                    const AimView& aim_view,
                                    Observation::Enemy* enemies_in_out,
                                    bool radar_meas_new, bool visual_meas_new, double fresh_grace_s)
{
  double dt = 0.0;
  if (last_step_s_ >= 0.0 && std::isfinite(now_s) && now_s >= last_step_s_)
  {
    dt = now_s - last_step_s_;
  }
  const double kf_dt = std::min(1.0, dt);
  if (std::isfinite(now_s)) last_step_s_ = now_s;

  const auto in_field_with_margin = [&](double x, double y) {
    return std::isfinite(x) && std::isfinite(y) &&
           x >= -cfg_.field_margin_m && x <= cfg_.field_max_x + cfg_.field_margin_m &&
           y >= -cfg_.field_margin_m && y <= cfg_.field_max_y + cfg_.field_margin_m;
  };

  // 先提取自瞄视觉量测（按槽位聚合，跳过非新帧与重复曝光时间戳）
  bool vis_valid[4] = {false, false, false, false};
  Vec2 vis_pos[4]{};
  if (visual_meas_new && obs.pose_valid && std::isfinite(obs.pos.x) && std::isfinite(obs.pos.y) &&
      aim_view.valid && aim_view.gimbal_yaw_valid && std::isfinite(aim_view.gimbal_yaw))
  {
    const int cnt = std::clamp(aim_view.count, 0, 5);
    for (int j = 0; j < cnt; ++j)
    {
      const auto& t = aim_view.targets[j];
      if (!t.tracking || !std::isfinite(t.distance_m) || t.distance_m < 0.0 ||
          !std::isfinite(t.bearing_body))
      {
        continue;
      }
      const int slot_idx = role_to_slot_index(static_cast<int>(t.id), own_faction);
      if (slot_idx < 0 || vis_valid[slot_idx]) continue;
      if (t.stamp_us > 0 && t.stamp_us == last_vis_stamp_us_[slot_idx]) continue;
      const double world_angle = aim_view.gimbal_yaw + t.bearing_body;
      const double tx = obs.pos.x + t.distance_m * std::cos(world_angle);
      const double ty = obs.pos.y + t.distance_m * std::sin(world_angle);
      if (!in_field_with_margin(tx, ty)) continue;
      vis_valid[slot_idx] = true;
      vis_pos[slot_idx] = Vec2{std::clamp(tx, 0.0, cfg_.field_max_x),
                               std::clamp(ty, 0.0, cfg_.field_max_y)};
      if (t.stamp_us > 0) last_vis_stamp_us_[slot_idx] = t.stamp_us;
    }
  }

  for (int i = 0; i < 4; ++i)
  {
    const int enemy_idx = kEnemySlots[i];
    auto& e = enemies_in_out[enemy_idx];
    auto& s = slots_[i];
    e.type = kRoles[i];
    if (own_faction == 1 || own_faction == 2)
    {
      e.id = ((own_faction == 1) ? 100 : 0) + kRoles[i];
    }

    // 阵亡清零优先按 major_status == 1；仅 major_status 未知（<0/255）且明确确认 hp == 0 时兜底。
    const bool dead = (e.major_status == 1) || (e.major_status < 0 && e.hp == 0);
    if (dead)
    {
      clear_slot(s);
      last_vis_stamp_us_[i] = 0;
      e.known = false;
      e.visible = false;
      e.rel = Vec2{kNaN, kNaN};
      e.vel = Vec2{0.0, 0.0};
      e.track_state = kTrackLost;
      e.age_s = -1.0;
      continue;
    }

    const bool radar_ok = radar_meas_new && e.known && in_field_with_margin(e.rel.x, e.rel.y);
    const Vec2 radar_meas{
        radar_ok ? std::clamp(e.rel.x, 0.0, cfg_.field_max_x) : 0.0,
        radar_ok ? std::clamp(e.rel.y, 0.0, cfg_.field_max_y) : 0.0,
    };

    if (radar_ok || vis_valid[i])
    {
      if (!s.initialized || s.track_state == kTrackMemory || s.track_state == kTrackLost)
      {
        const double z0_x = radar_ok ? radar_meas.x : vis_pos[i].x;
        const double z0_y = radar_ok ? radar_meas.y : vis_pos[i].y;
        const double r0 = radar_ok ? cfg_.r_radar : cfg_.r_visual;
        init_1d(s.kx, z0_x, r0);
        init_1d(s.ky, z0_y, r0);
        if (radar_ok && vis_valid[i])
        {
          update_1d(s.kx, vis_pos[i].x, cfg_.r_visual);
          update_1d(s.ky, vis_pos[i].y, cfg_.r_visual);
        }
        s.initialized = true;
      }
      else
      {
        predict_1d(s.kx, kf_dt, cfg_.q_accel);
        predict_1d(s.ky, kf_dt, cfg_.q_accel);
        if (radar_ok)
        {
          update_1d(s.kx, radar_meas.x, cfg_.r_radar);
          update_1d(s.ky, radar_meas.y, cfg_.r_radar);
        }
        if (vis_valid[i])
        {
          update_1d(s.kx, vis_pos[i].x, cfg_.r_visual);
          update_1d(s.ky, vis_pos[i].y, cfg_.r_visual);
        }
      }
      clamp_slot(s);
      s.track_state = kTrackFresh;
      s.age_s = 0.0;
    }
    else if (s.initialized)
    {
      const double prev_age = std::max(0.0, s.age_s);
      const double next_age = prev_age + dt;
      // 本 tick 无新包但尚在新鲜宽限期（如 10 Hz 雷达在 20 Hz tick 间隙）时仅做预测，不重复喂旧量测。
      const bool in_fresh_grace =
          !radar_meas_new && s.track_state == kTrackFresh && fresh_grace_s > 0.0 && next_age <= fresh_grace_s;
      if (next_age > cfg_.memory_max_s)
      {
        clear_slot(s);
        last_vis_stamp_us_[i] = 0;
      }
      else if (in_fresh_grace)
      {
        predict_1d(s.kx, kf_dt, cfg_.q_accel);
        predict_1d(s.ky, kf_dt, cfg_.q_accel);
        clamp_slot(s);
        s.track_state = kTrackFresh;
        s.age_s = next_age;
      }
      else if (next_age <= cfg_.coasting_max_s)
      {
        predict_1d(s.kx, dt, cfg_.q_accel);
        predict_1d(s.ky, dt, cfg_.q_accel);
        if (cfg_.vel_damp_tau_s > 0.0 && dt > 0.0)
        {
          const double damp = std::exp(-dt / cfg_.vel_damp_tau_s);
          s.kx.vel *= damp;
          s.ky.vel *= damp;
        }
        clamp_slot(s);
        s.track_state = kTrackCoasting;
        s.age_s = next_age;
      }
      else
      {
        // 从 COASTING 跨入 MEMORY 时，只外推到 1.5s 边界，随后冻结位置并清零速度。
        if (prev_age < cfg_.coasting_max_s)
        {
          const double dt_coast = std::max(0.0, cfg_.coasting_max_s - prev_age);
          predict_1d(s.kx, dt_coast, cfg_.q_accel);
          predict_1d(s.ky, dt_coast, cfg_.q_accel);
          clamp_slot(s);
        }
        s.kx.vel = 0.0;
        s.ky.vel = 0.0;
        s.track_state = kTrackMemory;
        s.age_s = next_age;
      }
    }

    if (!s.initialized || s.track_state == kTrackLost)
    {
      e.known = false;
      e.visible = false;
      e.rel = Vec2{kNaN, kNaN};
      e.vel = Vec2{0.0, 0.0};
      e.track_state = kTrackLost;
      e.age_s = -1.0;
    }
    else
    {
      e.known = true;
      e.visible = (s.track_state == kTrackFresh);
      e.rel = Vec2{s.kx.pos, s.ky.pos};
      e.vel = Vec2{s.kx.vel, s.ky.vel};
      e.track_state = s.track_state;
      e.age_s = s.age_s;
    }
  }
}

}  // namespace sentry_decide
