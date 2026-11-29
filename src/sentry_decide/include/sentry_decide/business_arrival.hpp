#pragma once
#include <vector>
#include "sentry_decide/ports.hpp"

namespace sentry_decide {
// 只关联决策自己的当前完整路线；历史成功不作为当前位置事实。
struct BusinessArrival {
  int target = -1;
  std::vector<int> route;
  bool submitted = false;
  bool wait_for_running = false;
  void clear() { target = -1; route.clear(); submitted = false; wait_for_running = false; }
  void operator_takeover() { if (submitted) wait_for_running = true; }
  void observe(GoalState status, int phase) {
    if (phase == kNavPhaseOperator) operator_takeover();
    else if (submitted && status == kGoalRunning) wait_for_running = false;
  }
  void submit(int point, const std::vector<int>& via) {
    if (!submitted || target != point || route != via) wait_for_running = false;
    target = point; route = via; submitted = true;
  }
  int reached(GoalState status, int phase) const {
    return submitted && !wait_for_running && status == kGoalSuccess && phase != kNavPhaseOperator ? target : -1;
  }
};
// 只有具体增益点可办理站点业务，攻击/防守用途的其他点不算。
inline bool local_ammo_at_point(int point, int own_control, int enemy_control) {
  return point == 100 || point == 210 ||
      (point == 201 && own_control == 0) ||
      (point == 203 && enemy_control == 0);
}
}
