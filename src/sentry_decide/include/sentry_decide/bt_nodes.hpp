#pragma once
#include <behaviortree_cpp/bt_factory.h>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include "sentry_decide/core.hpp"
#include "sentry_decide/business_arrival.hpp"
#include "sentry_decide/nav_degrade_guard.hpp"
#include "sentry_decide/ports.hpp"

namespace sentry_decide {
// 只持有决策运行态和缓存；A/B/C的在途任务归各自执行器。
struct Context {
  Config cfg;
  std::shared_ptr<Ports> ports;
  std::function<BT::NodeStatus()> tick_decision;
  std::function<void()> halt_decision;
  std::function<bool(const Decision&)> referee_permitted;
  std::function<void(const Decision&)> submit_referee;
  std::function<void(const Observation&, const Mask&)> publish;
  std::function<void(Observation&)> adapt_policy_observation;
  // 返回true表示外部固定开局仍占用决策；不得生成或冒充RL采样。
  std::function<bool(const Observation&)> run_fixed_opening;
  BusinessArrival business_arrival;
  NavDegradeGuard nav_degrade_guard;
  NavDegradeOutput nav_degrade_out;
  int degraded_locked_target = -1;
  bool pending_alt_target = false;
  std::vector<int> tried_alt_ids;
  bool has_last_emergency_heal_s = false;
  double last_emergency_heal_s = 0.0;
  bool has_last_emergency_ammo_s = false;
  double last_emergency_ammo_s = 0.0;
  bool has_last_emergency_posture_s = false;
  double last_emergency_posture_s = 0.0;
  Decision pending_degrade_referee;
  PlanState plan; // 观测历史与比赛记账，不生成战术动作。
  bool match_seen = false;
  bool waiting_for_match = false;
  double prematch_since_s = -1;
  std::atomic<uint32_t> seq{0};
  uint64_t match_generation = 0;
  uint32_t rl_min_seq = 0;
  uint32_t last_submitted_seq = 0;
  uint32_t pause_after_seq = 0;
  int max_rl_seq_lag = 10;
  mutable std::mutex rl_mtx;
  Decision rl;
  bool rl_valid = false;
  double rl_rx_s = 0;
  std::string rl_reason = "startup";
};
BT::Blackboard::Ptr create_blackboard(BT::Blackboard::Ptr parent = {});
void register_nodes(BT::BehaviorTreeFactory& factory, std::shared_ptr<Context> ctx);
}
