#pragma once
#include <optional>
#include <vector>
#include "sentry_decide/types.hpp"

namespace sentry_decide {
// 决策侧 wire v1，18 个 int32；不改 A/B/C 的任何消息。
// version, seq, goal, ammo, units, heal, posture, nav, target, length,
// waypoint[4], target_type, target_id, fire, free_fire.
std::optional<Decision> parse_rl_action(const std::vector<int32_t>& wire);
}
