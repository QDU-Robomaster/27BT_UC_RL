#include "sentry_decide/bt_nodes.hpp"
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
      ctx->rl_reason = "referee_unavailable";
      return NodeStatus::FAILURE;
    }
    if (ref.game_progress != 4) {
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
      ctx->pause_after_seq = obs.seq;
      ctx->rl_reason = "fixed_opening";
      output(node, "raw", Decision{});
      return NodeStatus::SUCCESS;
    }
    ctx->rl_reason = controlled ? "operator_control" : !valid ? "critical_input" :
                     !fresh ? "missing_or_stale" : "accepted";
    if (controlled || !valid) ctx->pause_after_seq = obs.seq;
    if (!fresh || controlled || !valid) rl = Decision{};
    output(node, "raw", rl);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "当前观测"),
      BT::OutputPort<Decision>("raw", "{raw}", "原始RL动作或暂停")});
  factory.registerSimpleAction("GuardDecision", [ctx](BT::TreeNode& node) {
    const auto raw = input<Decision>(node, "raw");
    auto safe = raw.source == kSrcRl ? apply_guard(raw, input<Observation>(node, "obs"),
                                                 ctx->cfg, ctx->plan) : Decision{};
    if (safe.source == kSrcRl && ctx->referee_permitted && !ctx->referee_permitted(safe))
      safe = Decision{};
    if (raw.source == kSrcRl && safe.source != kSrcRl) {
      ctx->rl_reason = "action_rejected";
      ctx->pause_after_seq = std::max(ctx->pause_after_seq, raw.obs_seq);
    }
    output(node, "safe", safe);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "当前观测"),
      BT::InputPort<Decision>("raw", "{raw}", "原始RL动作"),
      BT::OutputPort<Decision>("safe", "{safe}", "合法RL动作或暂停")});
  factory.registerSimpleAction("SubmitRlDecision", [ctx](BT::TreeNode& node) {
    const auto d = input<Decision>(node, "safe");
    // 暂停没有外设副作用；同一动作只消费一次，采购不会被树频率重复提交。
    if (d.source != kSrcRl || d.obs_seq <= ctx->last_submitted_seq) return NodeStatus::SUCCESS;
    ctx->last_submitted_seq = d.obs_seq;
    if (ctx->submit_referee) ctx->submit_referee(d);
    if (d.nav_mode == 0) {
      ctx->ports->nav_submit(d.target_point, d.route_point_ids);
      ctx->business_arrival.submit(d.target_point, d.route_point_ids);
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
