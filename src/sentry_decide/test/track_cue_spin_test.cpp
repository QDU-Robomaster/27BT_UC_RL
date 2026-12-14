// 单元测试：RobotTrackEstimator / GimbalCueSolver / CombatSpinController / Three-Tier Fire Safety（无 ROS）
#include "sentry_decide/combat_spin.hpp"
#include "sentry_decide/core.hpp"
#include "sentry_decide/gimbal_cue.hpp"
#include "sentry_decide/track_estimator.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace sentry_decide;

namespace
{
void check(bool ok, const char* msg)
{
  if (!ok) throw std::runtime_error(msg);
}
}  // namespace

int main()
{
  try
  {
    // 1) RobotTrackEstimator：FRESH -> COASTING (<=1.5s 阻尼+裁剪) -> MEMORY (<=15s 定格 vx=vy=0) -> LOST
    {
      TrackEstimatorConfig tcfg;
      RobotTrackEstimator est(tcfg);

      Observation obs;
      obs.pose_valid = true;
      obs.pos = Vec2{5.0, 5.0};
      obs.tactical.faction = 1;  // 己方红，敌方 101/103/104/107

      std::array<Observation::Enemy, 5> enemies{};
      enemies[0].id = 101;
      enemies[0].type = 1;
      enemies[0].known = true;
      enemies[0].visible = true;
      enemies[0].rel = Vec2{10.0, 5.0};

      AimView empty_aim;
      est.step(1.0, 1, obs, empty_aim, enemies);
      check(enemies[0].known && enemies[0].visible && enemies[0].track_state == kTrackFresh,
            "first radar measurement creates FRESH track");
      check(enemies[0].age_s == 0.0, "FRESH track age_s is 0");

      // 移动一步，让 KF 学习 x 方向速度
      enemies[0].known = true;
      enemies[0].rel = Vec2{11.0, 5.0};
      est.step(1.5, 1, obs, empty_aim, enemies);
      check(enemies[0].track_state == kTrackFresh && enemies[0].vel.x > 0.1,
            "KF estimates positive vx");

      // 雷达 NaN 丢失 0.5 s -> COASTING，速度阻尼且位置保持更新
      enemies[0].known = false;
      enemies[0].rel = Vec2{kNaN, kNaN};
      const double vx_before_coast = enemies[0].vel.x;
      est.step(2.0, 1, obs, empty_aim, enemies);
      check(enemies[0].known && !enemies[0].visible && enemies[0].track_state == kTrackCoasting,
            "0.5s lost enters COASTING");
      check(std::abs(enemies[0].age_s - 0.5) < 1e-9, "COASTING age_s tracks 0.5s");
      check(enemies[0].vel.x < vx_before_coast && enemies[0].vel.x > 0.0,
            "COASTING damps velocity");

      // 丢失 2.0 s (>1.5s) -> MEMORY，定格位置且速度清零
      enemies[0].known = false;
      enemies[0].rel = Vec2{kNaN, kNaN};
      est.step(3.5, 1, obs, empty_aim, enemies);
      check(enemies[0].known && !enemies[0].visible && enemies[0].track_state == kTrackMemory,
            "2.0s lost enters MEMORY");
      check(enemies[0].vel.x == 0.0 && enemies[0].vel.y == 0.0, "MEMORY zeroes velocity");
      const Vec2 frozen_pos = enemies[0].rel;

      enemies[0].known = false;
      enemies[0].rel = Vec2{kNaN, kNaN};
      est.step(4.5, 1, obs, empty_aim, enemies);
      check(enemies[0].track_state == kTrackMemory &&
                std::abs(enemies[0].rel.x - frozen_pos.x) < 1e-9 &&
                std::abs(enemies[0].rel.y - frozen_pos.y) < 1e-9,
            "MEMORY keeps frozen position");

      // 超过 15.0 s 仍按小步长（dt<=1.0）推进到 >15s -> LOST
      for (double t = 5.5; t <= 18.0; t += 1.0)
      {
        enemies[0].known = false;
        enemies[0].rel = Vec2{kNaN, kNaN};
        est.step(t, 1, obs, empty_aim, enemies);
      }
      check(!enemies[0].known && enemies[0].track_state == kTrackLost,
            ">15s enters LOST");

      // 视觉目标（gimbal_yaw + bearing_gimbal）融合更新敌 3 号（103 -> enemies[1]）
      enemies[1].id = 103;
      enemies[1].type = 3;
      enemies[1].known = false;
      enemies[1].rel = Vec2{kNaN, kNaN};
      AimView vis;
      vis.valid = true;
      vis.count = 1;
      vis.gimbal_yaw_valid = true;
      vis.gimbal_yaw = 0.0;
      vis.targets[0].id = 103;
      vis.targets[0].tracking = true;
      vis.targets[0].distance_m = 4.0;
      vis.targets[0].bearing_body = 0.0;  // +X 4m -> (9.0, 5.0)
      est.step(18.1, 1, obs, vis, enemies);
      check(enemies[1].known && enemies[1].visible && enemies[1].track_state == kTrackFresh,
            "visual measurement produces FRESH track");
      check(std::hypot(enemies[1].rel.x - 9.0, enemies[1].rel.y - 5.0) < 1e-6,
            "visual gimbal_yaw + bearing transforms correctly to decision frame");

      // 阵亡清零：major_status == 1 优先清零；未知 major_status 时 hp == 0 也清零
      enemies[1].major_status = 1;
      enemies[1].hp = 100;
      est.step(18.2, 1, obs, vis, enemies);
      check(!enemies[1].known && enemies[1].track_state == kTrackLost,
            "major_status=1 clears track to LOST");

      enemies[2].id = 104;
      enemies[2].type = 4;
      enemies[2].known = true;
      enemies[2].rel = Vec2{12.0, 7.0};
      enemies[2].major_status = -1;
      enemies[2].hp = 200;
      est.step(18.3, 1, obs, empty_aim, enemies);
      check(enemies[2].track_state == kTrackFresh, "alive fallback keeps FRESH");
      enemies[2].major_status = -1;
      enemies[2].hp = 0;
      est.step(18.4, 1, obs, empty_aim, enemies);
      check(!enemies[2].known && enemies[2].track_state == kTrackLost,
            "unknown major_status with hp=0 fallback clears track");
    }

    // 2) GimbalCueSolver：仅 target_yaw（无俯仰），受限于 FRESH/COASTING & Q91 & 前哨 & 硬撤火
    {
      Config cfg;
      cfg.outposts = {Vec2{10.98, 3.6}, Vec2{17.02, 11.4}};
      cfg.enemy_rel_frame = 1;

      Observation obs;
      obs.pose_valid = true;
      obs.pos = Vec2{10.0, 10.0};
      obs.tactical.faction = 1;
      obs.enemies[0].id = 101;
      obs.enemies[0].type = 1;
      obs.enemies[0].known = true;
      obs.enemies[0].visible = false;
      obs.enemies[0].track_state = kTrackCoasting;
      obs.enemies[0].rel = Vec2{10.0, 12.0};  // dx=0, dy=+2 -> +pi/2

      const double kHalfPi = 1.57079632679489661923;
      auto c1 = solve_gimbal_cue(77, 1, 101, false, false, obs, cfg);
      check(c1.valid && c1.request_id == 77 && std::abs(c1.target_yaw - kHalfPi) < 1e-6,
            "COASTING enemy yields horizontal target_yaw=+pi/2");

      obs.enemies[0].track_state = kTrackMemory;
      check(!solve_gimbal_cue(78, 1, 101, false, false, obs, cfg).valid,
            "MEMORY enemy must not emit cue");

      obs.enemies[0].track_state = kTrackFresh;
      obs.enemies[0].visible = true;
      obs.enemies[0].major_status = 2;
      check(!solve_gimbal_cue(79, 1, 101, false, false, obs, cfg).valid,
            "Q91 invulnerable enemy must not emit cue");

      obs.enemies[0].major_status = 0;
      check(!solve_gimbal_cue(80, 1, 101, true, false, obs, cfg).valid,
            "hard cease fire disables cue");
      check(!solve_gimbal_cue(81, 1, 101, false, true, obs, cfg).valid,
            "free_fire disables designated cue");

      obs.outposts[1].known = true;
      obs.outposts[1].alive = true;
      obs.outposts[1].control = 2;
      auto co = solve_gimbal_cue(82, 2, 1, false, false, obs, cfg);
      check(co.valid && std::abs(co.target_yaw - std::atan2(1.4, 7.02)) < 1e-6,
            "hostile outpost produces horizontal cue");
    }

    // 3) CombatSpinController：6 项硬门控、受击 2.0s + 0.8s 换向冷却、交战 4.0s、移动降档 0.75
    {
      CombatSpinController spin;
      CombatSpinConfig cfg;
      CombatSpinInput in;
      in.match_generation = 1;
      in.ref_received = true;
      in.referee_alive = true;
      in.game_progress = 4;
      in.hp = 400;
      in.out_of_combat = 1;
      in.nav_phase = kNavPhaseNormal;
      in.nav_state = kGoalIdle;
      in.has_fold = true;
      in.fold_state = kFoldUnfolded;
      in.chassis_mode = 2;  // ROTOR
      in.now_s = 10.0;

      check(spin.update(in, cfg) == 0.0f && spin.state() == CombatSpinController::kSpinIdle,
            "peace idle omega=0");

      // 开局在 153 纯拆前哨且 out_of_combat=0：豁免，仍 IDLE
      in.now_s = 10.1;
      in.out_of_combat = 0;
      in.opening_outpost_only = true;
      check(spin.update(in, cfg) == 0.0f && spin.state() == CombatSpinController::kSpinIdle,
            "opening outpost only exempts spin");

      // 进入视觉锁敌 -> ENGAGED
      in.now_s = 10.2;
      in.visual_enemy_locked = true;
      const float eng_omega = spin.update(in, cfg);
      check(spin.state() == CombatSpinController::kSpinEngaged && std::abs(eng_omega) >= 3.4f,
            "visual lock triggers ENGAGED");

      // 受击掉血 -> UNDER_FIRE，且 0.8s 冷却才换向
      const int dir_before = spin.direction();
      in.now_s = 10.3;
      in.hp = 380;
      const float fire_omega = spin.update(in, cfg);
      check(spin.state() == CombatSpinController::kSpinUnderFire && spin.direction() != dir_before,
            "HP drop triggers UNDER_FIRE and flips spin direction");
      check(std::abs(fire_omega) >= 4.9f, "UNDER_FIRE amplitude applies");

      // 0.3s 后再次受击 -> 仍在 0.8s 冷却内，不换向
      const int dir_after_first = spin.direction();
      in.now_s = 10.6;
      in.injury_total_damage = 30;
      in.has_injury_damage = true;
      spin.update(in, cfg);
      check(spin.direction() == dir_after_first, "flip cooldown blocks rapid reversal");

      // 超过 0.8s 后再次受击（injury_total_damage 增加） -> 允许换向
      in.now_s = 11.2;
      in.injury_total_damage = 50;
      in.nav_state = kGoalRunning;
      const float moving_omega = spin.update(in, cfg);
      check(spin.direction() != dir_after_first, "injury_total_damage flips direction after cooldown");
      check(std::abs(moving_omega) <= cfg.move_scale * (cfg.under_fire_base_rad_s + cfg.under_fire_amp_rad_s) + 1e-4,
            "moving scales spin down by 0.75");

      // 非 ROTOR 模式立即硬门控清零
      in.chassis_mode = 3;  // FOLLOW
      in.now_s = 11.3;
      check(spin.update(in, cfg) == 0.0f && spin.state() == CombatSpinController::kSpinIdle,
            "non-ROTOR chassis mode hard gates spin to 0");

      // 过洞期间同样清零；比赛中裁判失联（referee_alive=false, game_progress=4）进 ENGAGED
      in.chassis_mode = 2;
      in.nav_phase = kNavPhaseTunnel;
      in.now_s = 11.4;
      check(spin.update(in, cfg) == 0.0f, "tunnel hard gates spin to 0");
      in.nav_phase = kNavPhaseNormal;
      in.referee_alive = false;
      in.visual_enemy_locked = false;
      in.out_of_combat = 1;
      in.now_s = 11.5;
      check(spin.update(in, cfg) != 0.0f && spin.state() == CombatSpinController::kSpinEngaged,
            "referee disconnect during match triggers ENGAGED spin");
    }

    // 4) 三级开火安全优先级
    {
      RefereeSnapshot ref;
      check(evaluate_fire_safety(ref, kNavPhaseIdle, kFoldUnfolded, true) == kFireTierHardCease,
            "unreceived ref triggers Tier 1 hard cease");
      ref.valid = true;
      ref.referee_alive = true;
      ref.game_progress = 4;
      ref.hp = 400;
      check(evaluate_fire_safety(ref, kNavPhaseTunnel, kFoldUnfolded, true) == kFireTierHardCease,
            "tunnel triggers Tier 1 hard cease");
      check(evaluate_fire_safety(ref, kNavPhaseNormal, kFoldFolding, true) == kFireTierHardCease,
            "folding triggers Tier 1 hard cease");
      check(evaluate_fire_safety(ref, kNavPhaseNormal, kFoldUnknown, false) == kFireTierNormal,
            "has_fold=false ignores fold_state");
      ref.referee_alive = false;
      ref.valid = false;
      check(evaluate_fire_safety(ref, kNavPhaseNormal, kFoldUnfolded, true) == kFireTierAutoDefense,
            "disconnect during match triggers Tier 2 auto defense");
      ref.referee_alive = true;
      ref.valid = true;
      check(evaluate_fire_safety(ref, kNavPhaseOperator, kFoldUnfolded, true) == kFireTierAutoDefense,
            "operator takeover triggers Tier 2 auto defense");
      check(evaluate_fire_safety(ref, kNavPhaseNormal, kFoldUnfolded, true) == kFireTierNormal,
            "normal match triggers Tier 3 normal control");
    }

    // 5) 重复量测去重（20 Hz tick 间隙不拉零速度、重复 stamp_us 不拖偏位置）+ 纯视觉回写 id/type + Guard 禁止前哨与 free_fire 并存
    {
      TrackEstimatorConfig tcfg;
      RobotTrackEstimator est(tcfg);
      Observation obs;
      obs.pose_valid = true;
      obs.pos = Vec2{5.0, 5.0};
      obs.tactical.faction = 1;
      AimView empty_aim;

      std::array<Observation::Enemy, 5> enemies{};
      enemies[0].known = true;
      enemies[0].visible = true;
      enemies[0].rel = Vec2{10.0, 5.0};
      est.step(1.0, 1, obs, empty_aim, enemies, true, false, 0.3);
      check(enemies[0].id == 101 && enemies[0].type == 1, "estimator writes id and type back");
      enemies[0].known = true;
      enemies[0].rel = Vec2{11.0, 5.0};
      est.step(1.5, 1, obs, empty_aim, enemies, true, false, 0.3);
      const double vx_after_two = enemies[0].vel.x;
      // 模拟 50 ms 后未收到新包（radar_meas_new=false）：仍在 0.3s 宽限期内，应保持 FRESH 且不把速度拉零
      enemies[0].known = true;
      enemies[0].rel = Vec2{11.0, 5.0};
      est.step(1.55, 1, obs, empty_aim, enemies, false, false, 0.3);
      check(enemies[0].track_state == kTrackFresh && std::abs(enemies[0].vel.x - vx_after_two) < 1e-6,
            "grace step preserves velocity without duplicate KF update");

      // 重复 stamp_us 的视觉帧不能被自身移动拖着跑
      std::array<Observation::Enemy, 5> vis_enemies{};
      AimView vis;
      vis.valid = true;
      vis.count = 1;
      vis.gimbal_yaw_valid = true;
      vis.gimbal_yaw = 0.0;
      vis.targets[0].id = 107;
      vis.targets[0].tracking = true;
      vis.targets[0].distance_m = 4.0;
      vis.targets[0].bearing_body = 0.0;
      vis.targets[0].stamp_us = 777;
      est.step(2.0, 1, obs, vis, vis_enemies, false, true, 0.3);
      check(vis_enemies[4].id == 107 && vis_enemies[4].type == 7 && vis_enemies[4].track_state == kTrackFresh,
            "visual-only track writes id=107, type=7");
      const double init_x = vis_enemies[4].rel.x;
      obs.pos = Vec2{8.0, 5.0};  // 本车向前移动了 3m，但视觉 stamp_us 仍是旧的 777
      est.step(2.05, 1, obs, vis, vis_enemies, false, true, 0.3);
      check(std::abs(vis_enemies[4].rel.x - init_x) < 1e-6,
            "duplicate visual stamp_us does not drag enemy with ego motion");

      // Guard 拒绝 target_type=2 与 free_fire=true 共存
      Config cfg;
      cfg.points.push_back(PointDef{100, Vec2{2.6, 1.5}, kOwnLow, kZoneHome, 0xFu, false});
      obs.alive = true;
      obs.hp = 400;
      obs.hp_max = 400;
      obs.shots = 100;
      obs.ref_age_ms = 10.0;
      obs.outposts[1].known = true;
      obs.outposts[1].alive = true;
      obs.outposts[1].control = 2;
      PlanState plan;
      Decision bad;
      bad.source = kSrcRl;
      bad.nav_mode = 1;
      bad.target_type = 2;
      bad.target_id = 1;
      bad.fire_allowed = true;
      bad.free_fire = true;
      check(apply_guard(bad, obs, cfg, plan).source == kSrcPaused,
            "apply_guard rejects target_type=2 combined with free_fire=true");
    }

    std::cout << "PASS: RobotTrackEstimator, GimbalCueSolver, CombatSpinController, evaluate_fire_safety\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
