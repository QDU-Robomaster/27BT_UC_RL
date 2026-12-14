// 云台水平粗指向预瞄解算（仅 target_yaw，不含 target_pitch）
#pragma once

#include <cstdint>
#include "sentry_decide/core.hpp"
#include "sentry_decide/types.hpp"

namespace sentry_decide
{

struct GimbalCue
{
  uint64_t request_id = 0;
  bool valid = false;
  double target_yaw = 0.0;  // 绝对偏航角（rad，[-pi, pi]，己方朝对方 +X 为 0，左正右负）
};

GimbalCue solve_gimbal_cue(uint64_t request_id, uint8_t target_type, uint16_t target_id,
                           bool hard_cease_fire, bool free_fire, const Observation& obs,
                           const Config& cfg);

}  // namespace sentry_decide
