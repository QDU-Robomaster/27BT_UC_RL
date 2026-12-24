// 底盘交战自转角速度控制器（CombatSpinController，20 Hz 发布 /sentry/spin_omega）
// 纯确定性三态逻辑（IDLE / ENGAGED / UNDER_FIRE），受击绝不触发云台预瞄反推。
#pragma once

#include <cstdint>
#include "sentry_decide/ports.hpp"
#include "sentry_decide/types.hpp"

namespace sentry_decide
{

struct CombatSpinInput
{
  double now_s = 0.0;
  uint64_t match_generation = 0;
  bool ref_received = false;
  bool referee_alive = false;
  int game_progress = 0;
  int hp = 0;
  uint32_t injury_total_damage = 0;
  bool has_injury_damage = false;
  int out_of_combat = -1;  // -1 unknown, 0 combat, 1 out_of_combat
  int nav_phase = kNavPhaseIdle;
  int nav_state = kGoalIdle;
  bool has_fold = true;
  int fold_state = kFoldUnknown;
  int chassis_mode = -1;   // 只读缓存 /chassis_mode：2 = ROTOR 才允许自转
  bool visual_enemy_locked = false;
  bool opening_outpost_only = false;
};

class CombatSpinController
{
public:
  enum SpinState : int
  {
    kSpinIdle = 0,
    kSpinEngaged = 1,
    kSpinUnderFire = 2,
  };

  void reset();
  float update(const CombatSpinInput& in, const CombatSpinConfig& cfg);
  SpinState state() const { return state_; }
  int direction() const { return dir_; }
  bool last_hit_detected() const { return last_hit_detected_; }

private:
  void clear_timers();

  SpinState state_ = kSpinIdle;
  int dir_ = 1;
  uint64_t last_match_gen_ = 0;
  bool baseline_valid_ = false;
  bool was_alive_ = false;
  uint32_t last_injury_ = 0;
  bool has_last_injury_ = false;
  int last_hp_ = 0;
  bool last_hit_detected_ = false;
  double under_fire_until_s_ = -1.0;
  double engaged_until_s_ = -1.0;
  double last_flip_s_ = -1.0;
};

}  // namespace sentry_decide
