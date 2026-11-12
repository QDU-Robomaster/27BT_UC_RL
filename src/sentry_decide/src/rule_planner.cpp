// 手写规则只读 Ports 的类型化事实；本文件不接收 RL Observation 或动作掩码。
#include <algorithm>
#include <cmath>

#include "sentry_decide/core.hpp"

namespace sentry_decide {
namespace {
double distance(Vec2 a, Vec2 b) { return std::hypot(a.x - b.x, a.y - b.y); }

bool referee_fresh(const RuleSense& s, const Config& c, double now) {
  const auto now_ms = static_cast<uint32_t>(static_cast<uint64_t>(now * 1000.0));
  return s.referee.valid && std::isfinite(s.referee.source_age_ms) &&
         s.referee.source_age_ms >= 0 &&
         double(uint32_t(now_ms - s.referee.stamp_ms)) + s.referee.source_age_ms <= c.ref_stale_ms;
}

bool usable(const Config& c, int region, const PointDef& p) {
  // 前哨优先级由本帧规则判断，不能由 RL 阶段或其历史改变保底可用点。
  if (p.region < 0 || p.region >= kRegionCount || !std::isfinite(p.pos.x) ||
      !std::isfinite(p.pos.y) || too_close_to_gate(c, p.pos) ||
      !regions_reachable(c, region, p.region))
    return false;
  if (region != p.region && (c.strategy == 0 || !c.caps.has_fold)) return false;
  return !(c.strategy == 0 && (p.enemy_half || p.region >= kEnemyLow));
}

OutpostState post(const RuleSense& s, int i) {
  auto p = s.outposts.at(i);
  if (p.hp < 0) p.hp = i == 0 ? s.referee.own_outpost_hp : s.referee.enemy_outpost_hp;
  if (p.status < 1 || p.status > 4) {
    p.status = 0;
    const double code = i == 0 ? s.tactical.own_outpost_control : s.tactical.enemy_outpost_control;
    if (code == 0)
      p.status = 1;
    else if (code == 1)
      p.status = 2;
    // 0x0101=2 只证明对方控制，不能伪造临时或完全；判断需求直接读三态码。
  }
  return p;
}

int zone_point(const RuleSense& s, const Config& c, int zone) {
  // 与 BBT 相同：任务位按人工点表顺序，不按全图敌人位置另算。
  for (const auto& p : c.points)
    if (p.zone == zone && usable(c, s.region, p)) return p.id;
  return -1;
}

int patrol(const RuleSense& s, const Config& c, const PlanState& plan, double now_s) {
  std::vector<const PointDef*> candidates;
  if (c.patrol_point_ids.empty()) {
    for (const auto& p : c.points)
      if (p.zone == kZonePatrol && usable(c, s.region, p)) candidates.push_back(&p);
  } else {
    for (int id : c.patrol_point_ids) {
      const auto* p = find_point(c, id);
      if (p && p->zone == kZonePatrol && usable(c, s.region, *p)) candidates.push_back(p);
    }
  }
  if (candidates.empty()) return zone_point(s, c, kZoneHome);
  const auto cur = std::find_if(candidates.begin(), candidates.end(),
                                [&](const auto* p) { return p->id == plan.last_point; });
  if (cur != candidates.end()) {
    // 仅最终点的到达证据算数，洞口/出口的 SUCCESS 不得推进巡逻环。
    const bool arrived = plan.tunnel_lock_id < 0 && (*cur)->region == s.region && s.pose_valid &&
                         distance({s.pose.x, s.pose.y}, (*cur)->pos) <= 0.5 &&
                         s.nav_state == kGoalSuccess;
    if (arrived || (plan.rule_committed_point == (*cur)->id && plan.rule_point_since_s >= 0 &&
                    now_s - plan.rule_point_since_s >= c.patrol_dwell_s))
      return candidates[(std::distance(candidates.begin(), cur) + 1) % candidates.size()]->id;
    return (*cur)->id;
  }
  const PointDef* nearest = candidates.front();
  if (s.pose_valid)
    for (const auto* p : candidates)
      if (distance({s.pose.x, s.pose.y}, p->pos) < distance({s.pose.x, s.pose.y}, nearest->pos))
        nearest = p;
  return nearest->id;
}

void assign_rule_tunnel(Decision& d, const RuleSense& s, const Config& c, const PlanState& plan) {
  d.tunnel_id = -1;
  const auto* p = find_point(c, d.target_point);
  if (!p || p->region == s.region || !s.pose_valid || !c.caps.has_fold || c.strategy == 0) return;
  const Vec2 origin{s.pose.x, s.pose.y};
  const auto route = route_tunnels(c, s.region, p->region, &origin, true);
  if (route.empty()) return;
  d.tunnel_id = route.front();
  // 开局保底确定走近高地的左洞；之后按 BBT 最少洞数、近入口选路。
  if (!plan.opening_high_reached && s.region == kOwnLow && p->zone != kZoneHome) {
    const char* name = c.side_choice == 1 ? "own_road_tunnel" : "own_near_tunnel";
    for (size_t i = 0; i < c.tunnels.size(); ++i) {
      const auto& t = c.tunnels[i];
      int next = -1;
      if (t.align_region[0] == s.region) next = t.align_region[1];
      if (t.align_region[1] == s.region) next = t.align_region[0];
      if (t.name == name && next >= 0 && regions_reachable(c, next, p->region)) {
        d.tunnel_id = static_cast<int>(i);
        break;
      }
    }
  }
}

double match_time(const RuleSense& s) { return std::max(0.0, 420.0 - s.referee.stage_remain_s); }
}  // namespace

RuleSense read_rule_sense(Ports& ports, const Config& cfg, PlanState& plan) {
  RuleSense s;
  s.referee = ports.referee();
  s.tactical = ports.tactical_state();
  s.pose = ports.base_pose();
  if (s.tactical.own_outpost_control < 0 && s.referee.outpost_state_valid &&
      s.referee.outpost_state >= 0 && s.referee.outpost_state <= 2)
    s.tactical.own_outpost_control = s.referee.outpost_state;
  s.outposts = ports.outpost_status();
  const int reported = ports.current_region();
  if (reported >= 0 && reported < kRegionCount) plan.current_region = reported;
  s.region = plan.current_region;
  if (s.region == kMid || s.region == kOwnHigh) plan.opening_high_reached = true;
  s.pose_valid = s.pose.valid && std::isfinite(s.pose.x) && std::isfinite(s.pose.y);
  s.nav_state = ports.nav_state();
  s.fold_state = ports.fold_state();
  s.fold_ready = !cfg.caps.has_fold || s.fold_state == kFoldUnfolded;
  s.op = ports.operator_command();
  return s;
}

bool rule_outpost_needs(const RuleSense& s, int index) {
  if (index < 0 || index >= 2) return false;
  const auto p = post(s, index);
  if (p.status >= 1 && p.status <= 4) return p.status != 1 || (index == 0 && p.hp == 0);
  const double code =
      index == 0 ? s.tactical.own_outpost_control : s.tactical.enemy_outpost_control;
  return code == 2;
}
int rule_phase(const RuleSense& s) {
  return rule_outpost_needs(s, 0) || rule_outpost_needs(s, 1) ? kPhaseOutpost : kPhasePost;
}
void update_rule_home(const RuleSense& s, const Config& cfg, PlanState& plan) {
  if (!s.referee.valid) return;
  const double ratio = s.referee.hp / double(std::max(1, s.referee.hp_max));
  const bool ammo = cfg.rule_ammo_home_min >= 0 && s.referee.shots >= 0;
  if (ratio < cfg.hp_home_ratio || (ammo && s.referee.shots < cfg.rule_ammo_home_min))
    plan.home_latched = true;
  else if (ratio >= cfg.hp_resume_ratio && (!ammo || s.referee.shots >= cfg.rule_ammo_resume_min))
    plan.home_latched = false;
}

Decision select_rule_task(const RuleSense& s, const Config& c, PlanState& plan, RuleTask task,
                          double now) {
  Decision d;
  d.source = kSrcFallback;
  d.stamp_ms = static_cast<uint32_t>(static_cast<uint64_t>(std::max(0.0, now) * 1000.0));
  if (!s.referee.valid) return d;
  if (task == kRuleHome)
    d.target_point = zone_point(s, c, kZoneHome);
  else if (task == kRuleOwnOutpost)
    d.target_point = zone_point(s, c, kZoneRetake);
  else if (task == kRuleEnemyOutpost)
    d.target_point = zone_point(s, c, kZoneOutpost);
  else
    d.target_point = patrol(s, c, plan, now);
  assign_rule_tunnel(d, s, c, plan);
  // 自动购买只用裁判字段，执行器继续校验余额、次数、脱战和6秒到账窗口。
  const auto& t = s.tactical;
  const bool can_buy = referee_fresh(s, c, now) && !t.purchase_busy && s.referee.hp > 0;
  d.buy_ammo = can_buy && s.referee.shots >= 0 && s.referee.shots < 30 && s.referee.coins >= 200 &&
               t.out_of_combat == 1 && t.exchangeable >= 100 && t.remote_ammo_times >= 0 &&
               t.remote_ammo_times < 15;
  const double hp = s.referee.hp / double(std::max(1, s.referee.hp_max));
  d.buy_hp = can_buy && hp < 0.4 && s.referee.coins >= 300 && t.out_of_combat == 1 &&
             t.remote_hp_times >= 0 && t.remote_hp_times < 15;
  d.fire_allowed = s.referee.hp > 0 && s.referee.shots > 0 && s.fold_ready && d.target_point >= 0;
  d.free_fire = d.fire_allowed;  // 两处前哨颜色及机器人目标识别全部由自瞄负责。
  return d;
}
Decision planner_fallback(const RuleSense& s, const Config& c, PlanState& plan, double now) {
  if (plan.side < 0) plan.side = c.side_choice == 1 ? 1 : 0;
  update_rule_home(s, c, plan);
  RuleTask task = kRulePatrol;
  if (plan.home_latched)
    task = kRuleHome;
  else if (rule_outpost_needs(s, 0))
    task = kRuleOwnOutpost;
  else if (!plan.opening_high_reached || rule_outpost_needs(s, 1))
    task = kRuleEnemyOutpost;
  Decision d = select_rule_task(s, c, plan, task, now);
  // 操作手指点（0x0303 常驻指令）：最高人工权限，直接以指点坐标为导航目标，
  // 不查点表可用性；超时（operator_cmd_timeout_s，<0 = 常驻到被新点击替换）后回落常规选点。
  const bool op_fresh = s.op.valid && s.op.since_s >= 0.0 &&
                        (c.operator_cmd_timeout_s < 0.0 ||
                         now - s.op.since_s <= c.operator_cmd_timeout_s);
  if (op_fresh)
  {
    d.op_goal = true;
    d.op_goal_x = s.op.x;
    d.op_goal_y = s.op.y;
  }
  return d;
}
Decision apply_rule_guard(const Decision& in, const RuleSense& s, const Config& c, PlanState& plan,
                          double now) {
  Decision d = in;
  if (!s.referee.valid || s.referee.game_progress != 4) {
    d = Decision{};
    return d;
  }
  if (d.op_goal) {
    // 操作手指点：坐标直接生效，不查点表、不配隧道、不动点表记账
    d.tunnel_id = -1;
  } else if (plan.tunnel_lock_id >= 0) {
    d.tunnel_id = plan.tunnel_lock_id;
    d.target_point = plan.tunnel_lock_point;
  } else {
    const auto* p = find_point(c, d.target_point);
    if (!p || !usable(c, s.region, *p) || (!s.pose_valid && d.target_point != plan.last_point)) {
      d.target_point = -1;
      d.tunnel_id = -1;
    } else
      assign_rule_tunnel(d, s, c, plan);
    if (d.target_point != plan.rule_committed_point) {
      plan.rule_committed_point = d.target_point;
      plan.rule_point_since_s = now;
    }
    if (d.target_point != plan.last_point) {
      plan.last_point = d.target_point;
      plan.last_point_s = match_time(s);
      ++plan.switch_count;
      plan.pending_point = d.target_point;
      plan.pending_count = c.switch_confirm_frames;
    }
  }
  // 每次过滤都恢复自主自瞄分工，任何旧机器人目标都不能渗进保底。
  d.target_type = 0;
  d.target_id = 0;
  d.fire_allowed = d.fire_allowed && s.referee.hp > 0 && s.referee.shots > 0 && s.fold_ready &&
                   plan.tunnel_lock_id < 0 && (d.target_point >= 0 || d.op_goal);
  d.free_fire = d.fire_allowed;
  if (!referee_fresh(s, c, now)) {
    d.buy_ammo = false;
    d.buy_hp = false;
  }
  d.source = kSrcFallback;
  return d;
}
}  // namespace sentry_decide
