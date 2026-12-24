#include "sentry_decide/bt_nodes.hpp"
#include <algorithm>
#include <cmath>

namespace sentry_decide {
namespace {
using BT::NodeStatus;
template<class T> T input(BT::TreeNode& node, const char* port) {
  auto value = node.getInput<T>(port);
  if (!value) throw BT::RuntimeError(node.name(), " input [", port, "]: ", value.error());
  return value.value();
}
template<class T> void output(BT::TreeNode& node, const char* port, const T& value) {
  auto result = node.setOutput(port, value);
  if (!result) throw BT::RuntimeError(node.name(), " output [", port, "]: ", result.error());
}
}

BT::Blackboard::Ptr create_blackboard(BT::Blackboard::Ptr parent) {
  auto bb = BT::Blackboard::create(std::move(parent));
  bb->set("obs", Observation{}); bb->set("mask", Mask{});
  bb->set("raw", Decision{}); bb->set("safe", Decision{});
  return bb;
}

void register_nodes(BT::BehaviorTreeFactory& factory, std::shared_ptr<Context> ctx) {
  // 独立的意图适配叶供接口联调；生产树只从 SubmitRlDecision 提交。
  factory.registerSimpleAction("SubmitAimIntent", [ctx](BT::TreeNode& node) {
    const auto d = input<Decision>(node, "safe");
    if (d.source == kSrcRl)
      ctx->ports->aim_set(d.target_type, d.target_id, d.fire_allowed, d.free_fire);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Decision>("safe", "{safe}", "显式RL自瞄意图")});
  factory.registerSimpleCondition("IsMatchRunning", [ctx](BT::TreeNode&) {
    const auto ref = ctx->ports->referee();
    const double now = ctx->ports->now_s();
    if (!ref.valid || (ref.referee_alive && !*ref.referee_alive)) {
      ctx->prematch_since_s = -1;
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      ctx->rl_reason = "referee_unavailable";
      return NodeStatus::FAILURE;
    }
    if (ref.game_progress != 4) {
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      ctx->rl_reason = "match_not_running";
      if (ref.game_progress >= 1 && ref.game_progress <= 3) {
        if (ctx->prematch_since_s < 0) ctx->prematch_since_s = now;
        if (now - ctx->prematch_since_s >= ctx->cfg.match_restart_confirm_s)
          ctx->waiting_for_match = true;
      } else ctx->prematch_since_s = -1;
      return NodeStatus::FAILURE;
    }
    ctx->prematch_since_s = -1;
    if (!ctx->match_seen || ctx->waiting_for_match) {
      ctx->business_arrival.clear();
      ctx->nav_degrade_guard.reset();
      ctx->nav_degrade_out = NavDegradeOutput{};
      ctx->degraded_locked_target = -1;
      ctx->pending_alt_target = false;
      ctx->tried_alt_ids.clear();
      ctx->has_last_emergency_heal_s = false;
      ctx->has_last_emergency_ammo_s = false;
      ctx->has_last_emergency_posture_s = false;
      ctx->pending_degrade_referee = Decision{};
      ctx->ports->nav_clear();
      ++ctx->match_generation;
      ctx->plan = PlanState{};
      ctx->plan.current_region = ctx->cfg.start_region;
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      ctx->rl_valid = false;
      ctx->pause_after_seq = ctx->seq;
    }
    ctx->match_seen = true; ctx->waiting_for_match = false;
    return NodeStatus::SUCCESS;
  });
  factory.registerSimpleAction("BuildObservation", [ctx](BT::TreeNode& node) {
    auto obs = build_observation(*ctx->ports, ctx->cfg, ctx->plan,
                                 ++ctx->seq, ctx->ports->now_s());
    if (ctx->adapt_policy_observation) ctx->adapt_policy_observation(obs);
    output(node, "obs", obs);
    return NodeStatus::SUCCESS;
  }, {BT::OutputPort<Observation>("obs", "{obs}", "当前观测")});
  factory.registerSimpleAction("BuildMask", [ctx](BT::TreeNode& node) {
    const auto obs = input<Observation>(node, "obs");
    const auto mask = build_mask(obs, ctx->cfg, ctx->plan);
    output(node, "mask", mask);
    if (ctx->publish) ctx->publish(obs, mask);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "当前观测"),
      BT::OutputPort<Mask>("mask", "{mask}", "合法性掩码")});
  factory.registerSimpleAction("ReadRlDecision", [ctx](BT::TreeNode& node) {
    const auto obs = input<Observation>(node, "obs");
    Decision rl;
    bool fresh;
    {
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      rl = ctx->rl;
      const int64_t lag = int64_t(obs.seq) - rl.obs_seq;
      const double age = ctx->ports->now_s() - ctx->rl_rx_s;
      fresh = ctx->rl_valid && lag >= 0 && lag <= ctx->max_rl_seq_lag &&
              age >= 0 && age * 1000 < ctx->cfg.rl_timeout_ms &&
              rl.obs_seq > ctx->pause_after_seq;
    }
    const bool controlled = ctx->ports->nav_phase() == kNavPhaseOperator;
    ctx->business_arrival.observe(ctx->ports->nav_state(), ctx->ports->nav_phase());
    const bool valid = obs.alive && obs.pose_valid && std::isfinite(obs.ref_age_ms) &&
                       obs.ref_age_ms >= 0 && obs.ref_age_ms <= ctx->cfg.ref_stale_ms;
    if (!controlled && valid && ctx->run_fixed_opening && ctx->run_fixed_opening(obs)) {
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      ctx->pause_after_seq = obs.seq;
      ctx->rl_reason = "fixed_opening";
      output(node, "raw", Decision{});
      return NodeStatus::SUCCESS;
    }
    {
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      ctx->rl_reason = controlled ? "operator_control" : !valid ? "critical_input" :
                       !fresh ? "missing_or_stale" : "accepted";
      if (controlled || !valid) ctx->pause_after_seq = obs.seq;
    }
    if (!fresh || controlled || !valid) rl = Decision{};
    output(node, "raw", rl);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "当前观测"),
      BT::OutputPort<Decision>("raw", "{raw}", "原始RL动作或暂停")});
  factory.registerSimpleAction("GuardDecision", [ctx](BT::TreeNode& node) {
    const auto raw = input<Decision>(node, "raw");
    const auto obs = input<Observation>(node, "obs");
    const auto nav_state = ctx->ports->nav_state();
    const int nav_phase = ctx->ports->nav_phase();
    const int reached_pt = ctx->business_arrival.reached(nav_state, nav_phase);
    const double now_s = ctx->ports->now_s();

    NavHealthInput nh;
    nh.now_sec = now_s;
    nh.match_running = true;
    nh.nav_phase = static_cast<uint8_t>(std::max(0, nav_phase));
    nh.has_active_goal = (ctx->degraded_locked_target >= 0) || obs.nav_running;
    nh.active_target_id = ctx->degraded_locked_target;
    nh.active_target_reached = (reached_pt >= 0);
    nh.has_pose = obs.pose_valid;
    nh.pose_x = obs.pos.x;
    nh.pose_y = obs.pos.y;
    nh.pose_age_sec = ctx->ports->pose_age_s();
    nh.nav_ready = ctx->ports->nav_ready();
    nh.nav_status_stale = (ctx->ports->nav_phase_age_s() > ctx->cfg.nav_degrade.pose_stale_sec);
    ctx->nav_degrade_out = ctx->nav_degrade_guard.update(nh, ctx->cfg.nav_degrade);
    auto& nd = ctx->nav_degrade_out;
    if (nd.mode == NavDegradeMode::Normal) {
      ctx->tried_alt_ids.clear();
      ctx->pending_alt_target = false;
    }
    if (nd.request_alt_target) {
      ctx->pending_alt_target = true;
    }

    int alt_picked = -1;
    bool update_normal_locked_target = false;
    int normal_locked_target = -1;
    auto safe = raw.source == kSrcRl ? apply_guard(raw, obs, ctx->cfg, ctx->plan) : Decision{};
    if (safe.source == kSrcRl) {
      const auto mask = build_mask(obs, ctx->cfg, ctx->plan);
      auto pick_alt = [&](int exclude_id) -> int {
        if (exclude_id >= 0 &&
            std::find(ctx->tried_alt_ids.begin(), ctx->tried_alt_ids.end(), exclude_id) ==
                ctx->tried_alt_ids.end()) {
          ctx->tried_alt_ids.push_back(exclude_id);
        }
        const double min_alt_dist = std::max(
            ctx->cfg.nav_degrade.recover_dist_m, 2.0 * ctx->cfg.nav_degrade.progress_dist_m);
        for (const auto& pt : ctx->cfg.points) {
          if (pt.region != obs.region) continue;
          if (obs.pose_valid &&
              std::hypot(pt.pos.x - obs.pos.x, pt.pos.y - obs.pos.y) < min_alt_dist) continue;
          if (std::find(ctx->tried_alt_ids.begin(), ctx->tried_alt_ids.end(), pt.id) !=
              ctx->tried_alt_ids.end()) continue;
          if (std::find(mask.allowed_points.begin(), mask.allowed_points.end(), pt.id) ==
              mask.allowed_points.end()) continue;
          return pt.id;
        }
        return -1;
      };
      if (ctx->pending_alt_target) {
        const int cur = ctx->degraded_locked_target >= 0 ? ctx->degraded_locked_target : safe.target_point;
        const int alt = pick_alt(cur);
        if (alt >= 0) {
          alt_picked = alt;
          safe.nav_mode = 0;
          safe.target_point = alt;
          safe.route_point_ids.clear();
        } else {
          ctx->nav_degrade_guard.notify_alt_unavailable();
          ctx->pending_alt_target = false;
          nd.mode = NavDegradeMode::DegradedTurret;
          nd.request_alt_target = false;
          nd.freeze_target = true;
          nd.forbid_move_posture = true;
          nd.allow_emergency_remote_heal = (nav_phase != kNavPhaseTunnel);
        }
      } else if ((nd.freeze_target || nd.mode == NavDegradeMode::StalledTryAlt) &&
                 ctx->degraded_locked_target >= 0) {
        safe.nav_mode = 0;
        safe.target_point = ctx->degraded_locked_target;
        safe.route_point_ids.clear();
      } else if (nd.mode == NavDegradeMode::Normal) {
        if (safe.nav_mode == 0 && safe.target_point >= 0) {
          update_normal_locked_target = true;
          normal_locked_target = safe.target_point;
        } else if (safe.nav_mode == 1) {
          update_normal_locked_target = true;
          normal_locked_target = -1;
        }
      }

      if (nd.forbid_move_posture) {
        const bool low_hp = obs.hp_max > 0.0 && (obs.hp / obs.hp_max) < ctx->cfg.hp_home_ratio;
        const bool under_fire = obs.since_hp_drop_s < ctx->cfg.combat_hp_drop_s;
        if (safe.posture_action == 5 || safe.posture_action == 6) {
          const uint8_t code = degraded_posture_code(low_hp, under_fire, obs.in_combat);
          safe.posture_action = (code == 1) ? 1 : 3;
        } else if (safe.posture_action == 0 && obs.tactical.posture == 3 &&
                   (!ctx->has_last_emergency_posture_s ||
                    (now_s - ctx->last_emergency_posture_s) >= 1.5)) {
          const uint8_t code = degraded_posture_code(low_hp, under_fire, obs.in_combat);
          const int wanted = (code == 1) ? 1 : 3;
          Decision probe = safe;
          probe.posture_action = wanted;
          if (!ctx->referee_permitted || ctx->referee_permitted(probe)) {
            safe.posture_action = wanted;
          }
        }
        const bool at_supply = reached_pt >= 0 &&
            local_ammo_at_point(reached_pt, static_cast<int>(obs.tactical.own_outpost_control),
                                static_cast<int>(obs.tactical.enemy_outpost_control));
        if (!at_supply) {
          if (safe.ammo_mode == 2) {
            safe.ammo_mode = 0;
            safe.local_ammo_units = 0;
          }
          if (safe.ammo_mode == 0 && obs.shots >= 0 && obs.shots < ctx->cfg.rule_ammo_home_min &&
              obs.tactical.out_of_combat == 1) {
            Decision probe = safe;
            probe.ammo_mode = 1;
            if (!ctx->referee_permitted || ctx->referee_permitted(probe)) safe.ammo_mode = 1;
          }
          if (nd.allow_emergency_remote_heal && safe.heal_mode == 0 && low_hp &&
              obs.tactical.out_of_combat == 1 &&
              (!ctx->has_last_emergency_heal_s || (now_s - ctx->last_emergency_heal_s) >= 10.0)) {
            Decision probe = safe;
            probe.heal_mode = 1;
            if (!ctx->referee_permitted || ctx->referee_permitted(probe)) {
              safe.heal_mode = 1;
            }
          }
        }
      }
    }
    ctx->pending_degrade_referee = Decision{};
    if (safe.source == kSrcRl && ctx->referee_permitted && !ctx->referee_permitted(safe))
      safe = Decision{};
    if (safe.source == kSrcRl) {
      if (alt_picked >= 0) {
        ctx->tried_alt_ids.push_back(alt_picked);
        ctx->degraded_locked_target = alt_picked;
        ctx->pending_alt_target = false;
      } else if (update_normal_locked_target) {
        ctx->degraded_locked_target = normal_locked_target;
      }
    }
    if (raw.source == kSrcRl && safe.source != kSrcRl) {
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      ctx->rl_reason = "action_rejected";
      ctx->pause_after_seq = std::max(ctx->pause_after_seq, raw.obs_seq);
    }
    // RL 断流/暂停期间，仅在 DegradedTurret 且非过洞/非操作手且存活时，做有限裁判保命接管（不开火、不改导航）。
    if (safe.source != kSrcRl && nd.mode == NavDegradeMode::DegradedTurret && obs.alive &&
        nav_phase != kNavPhaseTunnel && nav_phase != kNavPhaseOperator) {
      const bool low_hp = obs.hp_max > 0.0 && (obs.hp / obs.hp_max) < ctx->cfg.hp_home_ratio;
      const bool under_fire = obs.since_hp_drop_s < ctx->cfg.combat_hp_drop_s;
      const bool at_supply = reached_pt >= 0 &&
          local_ammo_at_point(reached_pt, static_cast<int>(obs.tactical.own_outpost_control),
                              static_cast<int>(obs.tactical.enemy_outpost_control));
      Decision emerg;
      const bool need_exit_move = (obs.tactical.posture == 3);
      const bool need_defence = (low_hp || under_fire) && obs.tactical.posture != 2;
      if ((need_defence || need_exit_move) &&
          (!ctx->has_last_emergency_posture_s || (now_s - ctx->last_emergency_posture_s) >= 1.5)) {
        const uint8_t code = degraded_posture_code(low_hp, under_fire, obs.in_combat);
        const int wanted = need_defence ? 3 : ((code == 1) ? 1 : 3);
        Decision probe = emerg;
        probe.posture_action = wanted;
        if (!ctx->referee_permitted || ctx->referee_permitted(probe)) emerg.posture_action = wanted;
      }
      if (!at_supply && obs.tactical.out_of_combat == 1) {
        if (obs.shots >= 0 && obs.shots < ctx->cfg.rule_ammo_home_min &&
            (!ctx->has_last_emergency_ammo_s || (now_s - ctx->last_emergency_ammo_s) >= 10.0)) {
          Decision probe = emerg;
          probe.ammo_mode = 1;
          if (!ctx->referee_permitted || ctx->referee_permitted(probe)) emerg.ammo_mode = 1;
        }
        if (nd.allow_emergency_remote_heal && low_hp &&
            (!ctx->has_last_emergency_heal_s || (now_s - ctx->last_emergency_heal_s) >= 10.0)) {
          Decision probe = emerg;
          probe.heal_mode = 1;
          if (!ctx->referee_permitted || ctx->referee_permitted(probe)) emerg.heal_mode = 1;
        }
      }
      ctx->pending_degrade_referee = emerg;
    }
    output(node, "safe", safe);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "当前观测"),
      BT::InputPort<Decision>("raw", "{raw}", "原始RL动作"),
      BT::OutputPort<Decision>("safe", "{safe}", "合法RL动作或暂停")});
  factory.registerSimpleAction("SubmitRlDecision", [ctx](BT::TreeNode& node) {
    const auto d = input<Decision>(node, "safe");
    if (d.source != kSrcRl) {
      const auto emerg = ctx->pending_degrade_referee;
      ctx->pending_degrade_referee = Decision{};
      if ((emerg.posture_action || emerg.ammo_mode || emerg.heal_mode) && ctx->submit_referee) {
        const double now_s = ctx->ports->now_s();
        ctx->submit_referee(emerg);
        if (emerg.posture_action) {
          ctx->has_last_emergency_posture_s = true;
          ctx->last_emergency_posture_s = now_s;
        }
        if (emerg.ammo_mode == 1) {
          ctx->has_last_emergency_ammo_s = true;
          ctx->last_emergency_ammo_s = now_s;
        }
        if (emerg.heal_mode == 1) {
          ctx->has_last_emergency_heal_s = true;
          ctx->last_emergency_heal_s = now_s;
        }
      }
      return NodeStatus::SUCCESS;
    }
    ctx->pending_degrade_referee = Decision{};
    // 暂停没有外设副作用；同一动作只消费一次，采购不会被树频率重复提交。
    if (d.obs_seq <= ctx->last_submitted_seq) return NodeStatus::SUCCESS;
    ctx->last_submitted_seq = d.obs_seq;
    if (ctx->submit_referee) ctx->submit_referee(d);
    if (d.posture_action != 0 && ctx->nav_degrade_out.forbid_move_posture) {
      ctx->has_last_emergency_posture_s = true;
      ctx->last_emergency_posture_s = ctx->ports->now_s();
    }
    if (d.heal_mode == 1 && ctx->nav_degrade_out.allow_emergency_remote_heal) {
      ctx->has_last_emergency_heal_s = true;
      ctx->last_emergency_heal_s = ctx->ports->now_s();
    }
    if (d.nav_mode == 0) {
      const bool locked_same = (ctx->nav_degrade_out.mode != NavDegradeMode::Normal) &&
                               (d.target_point == ctx->plan.last_point) &&
                               d.route_point_ids.empty() &&
                               (ctx->ports->nav_state() == kGoalRunning);
      if (!locked_same) {
        ctx->ports->nav_submit(d.target_point, d.route_point_ids);
        ctx->business_arrival.submit(d.target_point, d.route_point_ids);
      }
    } else {
      ctx->business_arrival.clear();
      ctx->ports->nav_clear();
    }
    const auto obs = input<Observation>(node, "obs");
    const bool hard_cease_aim =
        obs.navigation_phase == kNavPhaseTunnel ||
        (ctx->cfg.caps.has_fold && obs.fold_state != kFoldUnfolded);
    if (hard_cease_aim) {
      ctx->ports->aim_set(0, 0, false, false);
    } else {
      ctx->ports->aim_set(d.target_type, d.target_id, d.fire_allowed, d.free_fire);
    }
    if (d.target_point != ctx->plan.last_point) {
      ctx->plan.last_point = d.target_point;
      ctx->plan.last_point_s = obs.t_match_s;
      ++ctx->plan.switch_count;
    }
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "动作使用的观测"),
      BT::InputPort<Decision>("safe", "{safe}", "合法RL动作")});
  factory.registerSimpleAction("PausePolicy", [ctx](BT::TreeNode& node) {
    ctx->pause_after_seq = ctx->seq;
    output(node, "raw", Decision{}); output(node, "safe", Decision{});
    return NodeStatus::SUCCESS;
  }, {BT::OutputPort<Decision>("raw", "{raw}", "暂停"),
      BT::OutputPort<Decision>("safe", "{safe}", "暂停")});
}
}
