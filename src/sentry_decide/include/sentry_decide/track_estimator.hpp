// 统一四态三段敌方轨迹估计器（2D CV-KF，纯 C++，不依赖 ROS）
// 为全系统（allowed_targets / GimbalCueSolver / RL v2 / 仿真）提供一致的敌方位置与速度估计。
#pragma once

#include <array>
#include "sentry_decide/ports.hpp"
#include "sentry_decide/types.hpp"

namespace sentry_decide
{

class RobotTrackEstimator
{
public:
  explicit RobotTrackEstimator(const TrackEstimatorConfig& cfg = TrackEstimatorConfig{});

  void reset();
  void configure(const TrackEstimatorConfig& cfg);

  // 对 4 个敌方地面槽位（1/3/4/7 -> enemies[0,1,2,4]）执行一步估计并写回 enemies_in_out。
  void step(double now_s, int own_faction, const Observation& obs, const AimView& aim_view,
            std::array<Observation::Enemy, 5>& enemies_in_out,
            bool radar_meas_new = true, bool visual_meas_new = true,
            double fresh_grace_s = 0.0);
  void step(double now_s, int own_faction, const Observation& obs, const AimView& aim_view,
            Observation::Enemy (&enemies_in_out)[5],
            bool radar_meas_new = true, bool visual_meas_new = true,
            double fresh_grace_s = 0.0);

private:
  void step_impl(double now_s, int own_faction, const Observation& obs, const AimView& aim_view,
                 Observation::Enemy* enemies_in_out,
                 bool radar_meas_new, bool visual_meas_new, double fresh_grace_s);
  struct Kalman1D
  {
    double pos = 0.0;
    double vel = 0.0;
    double p00 = 1.0;
    double p01 = 0.0;
    double p11 = 4.0;
  };

  struct SlotState
  {
    bool initialized = false;
    int track_state = kTrackLost;
    double age_s = -1.0;
    Kalman1D kx;
    Kalman1D ky;
  };

  static void init_1d(Kalman1D& k, double z, double r);
  static void predict_1d(Kalman1D& k, double dt, double q_accel);
  static void update_1d(Kalman1D& k, double z, double r);
  void clamp_slot(SlotState& s) const;
  void clear_slot(SlotState& s) const;

  TrackEstimatorConfig cfg_;
  double last_step_s_ = -1.0;
  std::array<SlotState, 4> slots_{};
  std::array<uint64_t, 4> last_vis_stamp_us_{};
};

}  // namespace sentry_decide
