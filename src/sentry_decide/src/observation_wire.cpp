#include "sentry_decide/observation_wire.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sentry_decide
{
std::array<double, kObservationDim> observation_wire(const Observation& o)
{
  std::array<double, kObservationDim> values{};
  size_t n = 0;
  const auto put = [&](double value) { values.at(n++) = std::isfinite(value) ? value : -1.0; };
  const auto age = [](double value) {
    return !std::isfinite(value) || value < 0.0 || value >= 1e9 ? -1.0 : value;
  };
  const auto& t = o.tactical;
  const bool pose_known = o.pose_valid && std::isfinite(o.pos.x) && std::isfinite(o.pos.y);

  // [0..1] 元数据（不进入模型特征）
  put(o.seq);       // 0 seq
  put(o.stamp_ms);  // 1 stamp_ms

  // [2..19] 时间、自身资源、位姿与链路状态
  put(o.t_match_s);                                  // 2
  put(o.phase_remain_s);                             // 3
  put(o.hp);                                         // 4
  put(o.hp_max);                                     // 5
  put(o.shots);                                      // 6
  put(o.coins);                                      // 7
  put(o.alive);                                      // 8
  put(pose_known);                                   // 9
  put(pose_known ? o.pos.x : -1.0);                  // 10
  put(pose_known ? o.pos.y : -1.0);                  // 11
  put(o.region);                                     // 12
  put(o.nav_state);                                  // 13
  put(o.navigation_phase);                           // 14
  put(o.fold_state);                                 // 15
  put(age(o.ref_age_ms));                            // 16
  put(o.radar_state);                                // 17
  put(age(o.radar_age_ms));                          // 18
  put(age(o.aim_age_ms));                            // 19

  // [20..38] 全局局势、姿态、补给与距离（基地字段已按 M2 移除）
  put(o.control_deg);                                // 20 ally_control_degree
  put(t.enemy_control);                              // 21 enemy_control_degree
  put(t.total_damage_ally);                          // 22
  put(t.total_damage_enemy);                         // 23
  put(t.posture);                                    // 24
  put(t.strengthened);                               // 25
  put(t.posture_remain_s);                           // 26
  put(t.out_of_combat);                              // 27
  put(t.exchangeable);                               // 28
  put(t.remote_ammo_times);                          // 29
  put(t.remote_hp_times);                            // 30
  put(t.supply_active);                              // 31
  put(t.small_energy);                               // 32
  put(t.big_energy);                                 // 33
  put(t.highland_gain);                              // 34
  const bool home_valid = pose_known && std::isfinite(o.dist_home) && o.dist_home >= 0.0;
  put(home_valid ? o.dist_home : -1.0);              // 35 dist_home（修复 -1 泄漏）
  put(o.dist_nearest_enemy);                         // 36
  put(o.action_age_s);                               // 37
  put(o.switch_count_5s);                            // 38

  // [39..46] 两侧前哨站
  for (size_t i = 0; i < 2; ++i)
  {
    const auto& p = o.outposts[i];
    const int control = (i == 0) ? static_cast<int>(t.own_outpost_control)
                                 : static_cast<int>(t.enemy_outpost_control);
    put(p.known);
    put(p.known ? p.hp : -1.0);
    put(p.known ? (p.alive ? 1.0 : 0.0) : 0.0);
    put(control);
  }

  // [47..58] 队友 3 槽位（1/3/4）
  for (size_t i = 0; i < 3; ++i)
  {
    const bool known = t.mate_position_known[i] && pose_known &&
                       std::isfinite(t.mate_pos[i].x) && std::isfinite(t.mate_pos[i].y);
    put(known);
    put(t.mate_hp[i]);
    put(known ? t.mate_pos[i].x - o.pos.x : -1.0);
    put(known ? t.mate_pos[i].y - o.pos.y : -1.0);
  }

  // [59..122] 敌方 4 地面槽位（1/3/4/7 -> enemies[0,1,2,4]，每槽 16 维：三段轨迹 + 战斗属性）
  for (int i : {0, 1, 2, 4})
  {
    const auto& e = o.enemies[i];
    const int effective_track =
        (e.track_state == kTrackLost && e.known && e.visible) ? kTrackFresh : e.track_state;
    const bool known = e.known && pose_known && (effective_track != kTrackLost) &&
                       std::isfinite(e.rel.x) && std::isfinite(e.rel.y);
    put(known);                                                        // +0 known
    put(known && e.visible);                                           // +1 visible
    put(known ? effective_track : kTrackLost);                         // +2 track_state
    const double eff_age =
        (effective_track == kTrackFresh && e.age_s < 0.0) ? 0.0 : age(e.age_s);
    put(known ? eff_age : -1.0);                                       // +3 age_s
    put(known ? e.rel.x - o.pos.x : -1.0);                             // +4 dx_map
    put(known ? e.rel.y - o.pos.y : -1.0);                             // +5 dy_map
    put(known && std::isfinite(e.vel.x) ? e.vel.x : -1.0);             // +6 vx_map
    put(known && std::isfinite(e.vel.y) ? e.vel.y : -1.0);             // +7 vy_map
    put(e.hp);                                                         // +8 enemy_hp
    put(e.allowance);                                                  // +9 enemy_bullet_17_remain
    put(e.major_status);                                               // +10 enemy_major_status
    put(e.buff_known ? static_cast<double>(e.healing_buff) : -1.0);    // +11 healing_buff
    put(e.buff_known ? static_cast<double>(e.cooling_buff) : -1.0);    // +12 cooling_buff
    put(e.buff_known ? static_cast<double>(e.defence_buff) : -1.0);    // +13 defence_buff
    put(e.buff_known ? static_cast<double>(e.negative_defence_buff) : -1.0);  // +14 neg_defence
    put(e.buff_known ? static_cast<double>(e.attack_buff) : -1.0);     // +15 attack_buff
  }

  // [123] 敌方哨兵全局姿态
  put(o.radar_team.macro_known ? o.radar_team.sentry_posture : -1.0);

  // [124..144] 自瞄视觉跟踪（bearing_gimbal = atan2(-x, y) 相对云台光轴）
  put(o.aim_count);
  for (int i = 0; i < 5; ++i)
  {
    const bool tracked = i < o.aim_count && o.aim[i].tracking &&
                         std::isfinite(o.aim[i].distance_m) && o.aim[i].distance_m >= 0.0 &&
                         std::isfinite(o.aim[i].bearing_body);
    put(tracked);
    put(tracked ? o.aim[i].id : -1.0);
    put(tracked ? o.aim[i].distance_m : -1.0);
    put(tracked ? o.aim[i].bearing_body : -1.0);
  }

  // [145..148] 阵营、采购状态与 17mm 枪管热量
  put(t.faction);
  put(t.purchase_busy);
  const bool heat_known = t.self_weapon_heat_known &&
                          std::isfinite(t.self_17mm_heat_ratio) &&
                          t.self_17mm_heat_ratio >= 0.0;
  put(heat_known);
  put(heat_known ? t.self_17mm_heat_ratio : 0.0);

  if (n != values.size()) throw std::logic_error("observation dimension mismatch");
  return values;
}
}  // namespace sentry_decide
