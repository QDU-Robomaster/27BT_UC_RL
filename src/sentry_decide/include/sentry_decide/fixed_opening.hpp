#pragma once
#include "sentry_decide/business_arrival.hpp"
#include "sentry_decide/core.hpp"

namespace sentry_decide {
// 仅用于首次毁站前的外部固定区间；自由阶段恢复完全由HRL决定。
struct FixedOpeningRecovery {
  bool active = false;
  int target = -1;
  void reset() { active = false; target = -1; }
  // 未知资源返回false，不用未知默认值新建或解除恢复。
  bool update(const Observation& obs, const Config& cfg);
};

// 固定开局的两段导航；战术阶段/毁站事实由调用方持有，B只接收普通点ID。
struct FixedOpeningNavigation {
  uint64_t generation = 0;
  bool near_reached = false;
  void reset(uint64_t match) { generation = match; near_reached = false; }
  void tick(Ports& ports, BusinessArrival& arrival, uint64_t match, int recovery_target = -1) {
    if (generation != match) reset(match);
    const auto status = ports.nav_state();
    const int phase = ports.nav_phase();
    arrival.observe(status, phase);
    if (phase == kNavPhaseOperator) return;
    if (recovery_target >= 0) {
      ports.nav_submit(recovery_target, {});
      arrival.submit(recovery_target, {});
      return;
    }
    if (!near_reached && arrival.reached(status, phase) == 136) near_reached = true;
    const int target = near_reached ? 153 : 136;
    ports.nav_submit(target, {});
    arrival.submit(target, {});
  }
};

// 外部固定开局意图，不生成Decision/RL样本；沿用与自由策略相同的开火资格。
inline void submit_fixed_opening_aim(Ports& ports, const BusinessArrival& arrival,
                                    const Observation& obs, const Config& cfg,
                                    const PlanState& plan) {
  const int phase = ports.nav_phase();
  if (phase == kNavPhaseOperator) return;
  const auto& enemy = obs.outposts[1];
  const bool hostile = enemy.known && enemy.alive && enemy.control == 2;
  const bool arrived = arrival.reached(ports.nav_state(), phase) == 153;
  const bool fire = arrived && hostile && phase != kNavPhaseTunnel &&
                    build_mask(obs, cfg, plan).allow_fire;
  // 未到位或目标不合法时撤掉开局火力，不启用自由开火或其他机器人目标。
  ports.aim_set(hostile && arrived ? 2 : 0, hostile && arrived ? 1 : 0, fire, false);
}
}
