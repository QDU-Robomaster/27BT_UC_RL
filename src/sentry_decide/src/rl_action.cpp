#include "sentry_decide/rl_action.hpp"

namespace sentry_decide {
std::optional<Decision> parse_rl_action(const std::vector<int32_t>& w)
{
  if (w.size() != 18 || w[0] != 1 || w[1] <= 0 || w[2] < 1 || w[2] > 12 ||
      w[3] < 0 || w[3] > 2 || w[5] < 0 || w[5] > 1 || w[6] < 0 || w[6] > 6 ||
      w[7] < 0 || w[7] > 1 || w[9] < 0 || w[9] > 4 ||
      w[14] < 0 || w[14] > 2 || w[15] < 0 || w[15] > 65535 ||
      w[16] < 0 || w[16] > 1 || w[17] < 0 || w[17] > 1) return std::nullopt;
  if (w[3] == 2 ? (w[4] < 1 || w[4] > 6553) : w[4] != 0) return std::nullopt;
  if (w[7] == 0 ? w[8] < 0 : (w[8] != -1 || w[9] != 0)) return std::nullopt;
  for (int i = 0; i < 4; ++i)
    if (i < w[9] ? w[10+i] < 0 : w[10+i] != 0) return std::nullopt;
  if ((w[14] == 0 && w[15] != 0) || (w[14] == 2 && w[15] > 1) ||
      (w[14] != 0 && w[17]) || (w[16] && w[14] == 0 && !w[17])) return std::nullopt;
  Decision d;
  d.source = kSrcRl;
  d.obs_seq = static_cast<uint32_t>(w[1]);
  d.goal_id = w[2]; d.ammo_mode = w[3]; d.local_ammo_units = w[4];
  d.heal_mode = w[5]; d.posture_action = w[6]; d.nav_mode = w[7];
  d.target_point = w[8];
  d.route_point_ids.assign(w.begin()+10, w.begin()+10+w[9]);
  d.target_type = static_cast<uint8_t>(w[14]);
  d.target_id = static_cast<uint16_t>(w[15]);
  d.fire_allowed = w[16]; d.free_fire = w[17];
  d.buy_ammo = d.ammo_mode == 1;
  d.buy_hp = d.heal_mode == 1;
  return d;
}
}
