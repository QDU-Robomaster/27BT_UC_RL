#include "sentry_decide/observation_wire.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace sentry_decide {
std::array<double, kObservationDim> observation_wire(const Observation& o)
{
  std::array<double, kObservationDim> values{};
  size_t n = 0;
  const auto put = [&](double value) { values.at(n++) = std::isfinite(value) ? value : -1.0; };
  const auto age = [](double value) { return !std::isfinite(value) || value < 0 || value >= 1e9 ? -1.0 : value; };
  const auto& t = o.tactical;
  const bool pose_known = o.pose_valid && std::isfinite(o.pos.x) && std::isfinite(o.pos.y);
  put(o.seq);  // seq
  put(o.stamp_ms);  // stamp_ms
  put(o.t_match_s);  // t_match_s
  put(o.phase_remain_s);  // phase_remain_s
  put(o.phase);  // phase
  put(o.hp);  // hp
  put(o.hp_max);  // hp_max
  put(o.shots);  // shots
  put(o.coins);  // coins
  put(o.alive);  // alive
  put(pose_known);  // pose_known
  put(pose_known ? o.pos.x : -1);  // pos_x
  put(pose_known ? o.pos.y : -1);  // pos_y
  put(o.region);  // region
  put(o.nav_state);  // nav_state
  put(age(o.ref_age_ms));  // ref_age_ms
  put(o.radar_state);  // radar_state
  put(age(o.radar_age_ms));  // radar_age_ms
  put(age(o.aim_age_ms));  // aim_age_ms
  put(o.base_hp);  // own_base_hp
  put(t.enemy_base_hp);  // enemy_base_hp
  put(o.control_deg);  // ally_control_degree
  put(t.enemy_control);  // enemy_control_degree
  put(t.total_damage_ally);
  put(t.total_damage_enemy);
  put(t.posture);  // posture
  put(t.strengthened);  // posture_strengthened
  put(t.posture_remain_s);  // posture_remain_s
  put(t.out_of_combat);  // out_of_combat
  put(t.fortress_allowance);  // fortress_allowance
  put(t.exchangeable);  // team_allowance_exchangeable
  put(t.remote_ammo_times);  // remote_ammo_times
  put(t.remote_hp_times);  // remote_hp_times
  put(t.supply_active);  // supply_zone_active
  put(t.small_energy);  // small_energy_state
  put(t.big_energy);  // big_energy_state
  put(t.highland_gain);  // highland_gain
  put(t.supply_rfid);  // supply_rfid
  put(t.own_outpost_rfid);  // own_outpost_rfid
  put(t.enemy_outpost_rfid);  // enemy_outpost_rfid
  put(t.base_rfid);  // base_rfid
  put(t.fortress_rfid);  // fortress_rfid
  put(pose_known ? o.dist_home : -1);  // dist_home
  put(o.dist_nearest_enemy);  // dist_nearest_enemy
  put(o.action_age_s);  // action_age_s
  put(o.switch_count_5s);  // switch_count_5s
  for (size_t i = 0; i < 2; ++i)
  {
    const auto& p = o.outposts[i];
    put(p.known);
    put(p.known ? p.hp : -1);
    put(i == 0 ? t.own_outpost_control : t.enemy_outpost_control);
  }
  for (size_t i = 0; i < 3; ++i)
  {
    const bool known = t.mate_position_known[i] && pose_known &&
        std::isfinite(t.mate_pos[i].x) && std::isfinite(t.mate_pos[i].y);
    put(known);
    put(t.mate_hp[i]);
    put(known ? t.mate_pos[i].x - o.pos.x : -1);
    put(known ? t.mate_pos[i].y - o.pos.y : -1);
  }
  // The wire stays 2027 canonical order (1,3,4,6,7); aerial slot 6 is not a ground target.
  for (int i : {0, 1, 2, 4})
  {
    const auto& e = o.enemies[i];
    const bool known = e.known && pose_known && std::isfinite(e.rel.x) && std::isfinite(e.rel.y);
    put(known);
    put(known && e.visible);
    put(known ? e.rel.x - o.pos.x : -1);
    put(known ? e.rel.y - o.pos.y : -1);
  }
  put(o.aim_count);
  for (int i = 0; i < 5; ++i)
  {
    const bool tracked = i < o.aim_count && o.aim[i].tracking &&
        std::isfinite(o.aim[i].distance_m) && o.aim[i].distance_m >= 0 &&
        std::isfinite(o.aim[i].bearing_body);
    put(tracked);
    put(tracked ? o.aim[i].id : -1);
    put(tracked ? o.aim[i].distance_m : -1);
    put(tracked ? o.aim[i].bearing_body : -1);
  }
  put(t.faction);
  put(t.purchase_busy);
  const bool heat_known = t.self_weapon_heat_known && std::isfinite(t.self_17mm_heat_ratio) && t.self_17mm_heat_ratio >= 0;
  put(heat_known);
  put(heat_known ? t.self_17mm_heat_ratio : 0);
  if (n != values.size()) throw std::logic_error("observation dimension mismatch");
  return values;
}
}
