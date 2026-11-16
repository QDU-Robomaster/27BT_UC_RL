// Pure handwritten rules use referee/pose/fold snapshots, never the RL observation.
#include "sentry_decide/core.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace sentry_decide;

namespace
{
void check(bool value, const char* why)
{
  if (!value) throw std::runtime_error(why);
}

Config config()
{
  Config cfg;
  cfg.strategy = 1;
  cfg.points = {
      PointDef{1, {0, 0}, kOwnLow, kZoneHome, 0xFu, false},
      PointDef{2, {2, 0}, kOwnLow, kZoneRetake, 0xFu, false},
      PointDef{3, {3, 0}, kOwnLow, kZoneOutpost, 0xFu, false},
      PointDef{4, {4, 0}, kOwnLow, kZonePatrol, 0xFu, false},
      PointDef{5, {5, 0}, kOwnLow, kZonePatrol, 0xFu, false},
      // A closer arbitrary defense point must not replace the actual own-post point.
      PointDef{6, {0.1, 0}, kOwnLow, kZoneDefend, 0xFu, false}};
  cfg.patrol_point_ids = {4, 5};
  cfg.switch_confirm_frames = 1;
  cfg.switch_dwell_s = 0;
  return cfg;
}

RuleSense sense(double now_s = 1)
{
  RuleSense s;
  s.referee.valid = true;
  s.referee.game_progress = 4;
  s.referee.hp = s.referee.hp_max = 400;
  s.referee.shots = 300;
  s.referee.coins = 800;
  s.referee.stamp_ms = static_cast<uint32_t>(static_cast<uint64_t>(now_s * 1000));
  s.referee.own_outpost_hp = s.referee.enemy_outpost_hp = 500;
  s.pose.valid = true;
  s.pose_valid = true;
  s.region = kOwnLow;
  s.fold_state = kFoldUnfolded;
  s.fold_ready = true;
  s.tactical.faction = 1;
  s.tactical.out_of_combat = 1;
  s.tactical.exchangeable = 1000;
  s.tactical.remote_ammo_times = s.tactical.remote_hp_times = 0;
  s.tactical.own_outpost_control = s.tactical.enemy_outpost_control = 0;
  return s;
}

PlanState established_plan()
{
  PlanState p;
  p.opening_high_reached = true;
  return p;
}

void control_tables()
{
  const Config cfg = config();
  for (int own = -1; own <= 2; ++own)
    for (int enemy = -1; enemy <= 2; ++enemy)
    {
      auto s = sense();
      s.tactical.own_outpost_control = own;
      s.tactical.enemy_outpost_control = enemy;
      const bool own_needs = own == 1 || own == 2;
      const bool enemy_needs = enemy == 1 || enemy == 2;
      check(rule_outpost_needs(s, 0) == own_needs,
            "legacy own control: temporary/uncontrolled needs the own-post point");
      check(rule_outpost_needs(s, 1) == enemy_needs,
            "legacy enemy control: temporary/uncontrolled still needs full control");
      auto p = established_plan();
      const auto d = planner_fallback(s, cfg, p, 1);
      check(d.target_point == (own_needs ? 2 : enemy_needs ? 3 : 4),
            "all legacy control pairs follow own-post, enemy-post, patrol priority");
      check(d.target_type == 0 && d.target_id == 0,
            "rules leave combat target selection to self aim");
    }

  // GlobalUnitStatus is team-relative: 1 own full, 2 own temporary,
  // 3 opposing temporary, 4 opposing full. Preserve all 16 valid pairs.
  for (int own = 1; own <= 4; ++own)
    for (int enemy = 1; enemy <= 4; ++enemy)
    {
      auto s = sense();
      s.outposts[0] = OutpostState{500, own};
      s.outposts[1] = OutpostState{500, enemy};
      // Contradicting legacy values must not supersede fresh four-state data.
      s.tactical.own_outpost_control = own == 1 ? 2 : 0;
      s.tactical.enemy_outpost_control = enemy == 1 ? 2 : 0;
      check(rule_outpost_needs(s, 0) == (own != 1) &&
            rule_outpost_needs(s, 1) == (enemy != 1),
            "official four-state status takes precedence over legacy control");
      auto p = established_plan();
      const auto d = planner_fallback(s, cfg, p, 1);
      check(d.target_point == (own != 1 ? 2 : enemy != 1 ? 3 : 4),
            "all official control pairs choose the proper outpost point");
    }
  auto unknown = sense();
  unknown.referee.own_outpost_hp = unknown.referee.enemy_outpost_hp = -1;
  unknown.tactical.own_outpost_control = unknown.tactical.enemy_outpost_control = -1;
  check(!rule_outpost_needs(unknown, 0) && !rule_outpost_needs(unknown, 1),
        "unknown outpost values do not fabricate a lost outpost");
}

void repeat_contest()
{
  Config cfg = config();
  auto s = sense();
  auto p = established_plan();
  check(planner_fallback(s, cfg, p, 1).target_point == 4,
        "both fully controlled posts permit patrol");
  s.outposts[1] = OutpostState{0, 2};
  check(planner_fallback(s, cfg, p, 1).target_point == 3 && rule_phase(s) == kPhaseOutpost,
        "enemy post at zero HP still requires completion of temporary control");
  s.outposts[1] = OutpostState{500, 1};
  check(planner_fallback(s, cfg, p, 1).target_point == 4 && rule_phase(s) == kPhasePost,
        "full control releases the post task");
  s.outposts[1] = OutpostState{500, 4};
  check(planner_fallback(s, cfg, p, 1).target_point == 3 && rule_phase(s) == kPhaseOutpost,
        "opposing recapture returns to the post task without a death latch");
  s.outposts[0] = OutpostState{500, 2};
  check(planner_fallback(s, cfg, p, 1).target_point == 2,
        "own temporary control goes to its actual outpost before contesting the other");
  s.outposts[0] = OutpostState{0, 1};
  check(rule_outpost_needs(s, 0), "zero own-post HP retains the own-post response");
}

void opening_and_resources()
{
  auto cfg = config();
  auto s = sense();
  Config opening = cfg;
  opening.caps.has_fold = true;
  opening.points[2].region = kMid;
  TunnelDef left;
  left.name = "own_near_tunnel";
  left.align_region[0] = kOwnLow;
  left.align_region[1] = kMid;
  left.align[0] = {10, 10};
  left.align[1] = {12, 10};
  left.center = {11, 10};
  TunnelDef right = left;
  right.name = "own_road_tunnel";
  right.align[0] = {1, 10};
  right.align[1] = {3, 10};
  right.center = {2, 10};
  opening.tunnels = {left, right};
  PlanState initial;
  const auto start = planner_fallback(s, opening, initial, 1);
  check(start.target_point == 3 && start.tunnel_id < 0,
        "opening goes toward the opposing outpost; tunnels are B's job, not the decision's");
  auto p = established_plan();
  s.referee.hp = 100;
  check(planner_fallback(s, cfg, p, 1).target_point == 1 && p.home_latched,
        "low HP takes precedence over outpost tasks");
  s.referee.hp = 200;
  planner_fallback(s, cfg, p, 1);
  check(p.home_latched, "home task holds between low and recovery thresholds");
  s.referee.hp = 260;
  s.referee.shots = cfg.rule_ammo_resume_min - 1;
  planner_fallback(s, cfg, p, 1);
  check(p.home_latched, "HP recovery alone cannot release insufficient ammunition");
  s.referee.shots = cfg.rule_ammo_resume_min;
  planner_fallback(s, cfg, p, 1);
  check(!p.home_latched, "both BBT resource recovery thresholds release home task");
  s.referee.shots = cfg.rule_ammo_home_min - 1;
  check(planner_fallback(s, cfg, p, 1).target_point == 1 && p.home_latched,
        "low ammunition independently triggers home task");

  // Return home must assign the crossing just like an attack destination.
  cfg.caps.has_fold = true;
  TunnelDef tunnel;
  tunnel.align_region[0] = kOwnLow;
  tunnel.align_region[1] = kMid;
  tunnel.align[0] = {10, 10};
  tunnel.align[1] = {12, 10};
  tunnel.center = {11, 10};
  cfg.tunnels = {tunnel};
  s.region = kMid;
  p.current_region = kMid;
  s.referee.hp = 100;
  const auto home = planner_fallback(s, cfg, p, 1);
  check(home.target_point == 1 && home.tunnel_id < 0,
        "cross-region home navigation submits points only; tunnels belong to B");
  const auto safe_home = apply_rule_guard(home, s, cfg, p, 1);
  check(safe_home.target_point == 1 && safe_home.tunnel_id < 0,
        "rule guard keeps the home target and never invents a tunnel");
}

void guard_and_freshness()
{
  auto cfg = config();
  auto s = sense();
  auto p = established_plan();
  s.outposts[0] = OutpostState{500, 2};
  auto d = planner_fallback(s, cfg, p, 1);
  auto safe = apply_rule_guard(d, s, cfg, p, 1);
  check(safe.target_point == 2 && safe.fire_allowed && safe.free_fire &&
        safe.target_type == 0 && safe.target_id == 0,
        "own temporary control allows self aim to engage attackers without choosing the post");
  cfg.caps.has_fold = true;
  s.fold_state = kFoldUnknown;
  s.fold_ready = false;
  safe = apply_rule_guard(d, s, cfg, p, 1);
  check(!safe.fire_allowed && !safe.free_fire, "unknown fold confirmation forbids firing");
  s.fold_state = kFoldUnfolded;
  s.fold_ready = true;
  s.referee.shots = 0;
  check(!apply_rule_guard(d, s, cfg, p, 1).fire_allowed, "zero ammunition forbids firing");
  s.referee.shots = 300;
  s.pose_valid = false;
  safe = apply_rule_guard(d, s, cfg, p, 1);
  check(safe.target_point == d.target_point && safe.tunnel_id < 0,
        "BBT ordinary navigation can retain a known task while local pose is unavailable");
  s.pose_valid = true;
  s.referee.valid = false;
  safe = apply_rule_guard(d, s, cfg, p, 1);
  check(safe.target_point < 0 && !safe.fire_allowed && !safe.buy_ammo && !safe.buy_hp,
        "invalid referee snapshot cancels actions");
  s = sense();
  s.referee.source_age_ms = 2501;
  d.buy_ammo = d.buy_hp = true;
  safe = apply_rule_guard(d, s, cfg, p, 1);
  check(safe.target_point == d.target_point && !safe.buy_ammo && !safe.buy_hp,
        "slow referee retains BBT task but cannot authorize remote purchases");
  s = sense();
  s.referee.source_age_ms = std::numeric_limits<double>::quiet_NaN();
  safe = apply_rule_guard(d, s, cfg, p, 1);
  check(safe.target_point == d.target_point && !safe.buy_ammo && !safe.buy_hp,
        "non-finite source age cannot authorize a purchase or erase the BBT task");
  const uint64_t now_ms = uint64_t(std::numeric_limits<uint32_t>::max()) + 2000;
  const double now = now_ms / 1000.0;
  s = sense(now);
  s.referee.stamp_ms = static_cast<uint32_t>(now_ms - 100);
  p = established_plan();
  check(planner_fallback(s, cfg, p, now).target_point >= 0,
        "32-bit local stamp wrap does not make fresh rule data stale");
}

class RuleOnlyPorts : public DebugPorts
{
public:
  std::array<OutpostState, 2> posts{};
  std::array<OutpostState, 2> outpost_status() override { return posts; }
  int radar_state() override { throw std::runtime_error("rules called radar_state"); }
  double radar_age_ms() override { throw std::runtime_error("rules called radar_age_ms"); }
  int kills() override { throw std::runtime_error("rules called kills"); }
  std::array<Observation::Enemy, 5> radar_enemies() override
  { throw std::runtime_error("rules called radar_enemies"); }
  std::array<Observation::Mate, 5> radar_mates() override
  { throw std::runtime_error("rules called radar_mates"); }
  std::array<Observation::Outpost, 2> radar_outposts() override
  { throw std::runtime_error("rules called radar_outposts"); }
  AimView aim_view() override { throw std::runtime_error("rules called aim_view"); }
  double aim_age_ms() override { throw std::runtime_error("rules called aim_age_ms"); }
};

void direct_inputs_only()
{
  RuleOnlyPorts ports;
  const auto seed = sense();
  ports.ref = seed.referee;
  ports.pose = seed.pose;
  ports.tactical = seed.tactical;
  ports.posts = {OutpostState{500, 2}, OutpostState{500, 4}};
  ports.time_s = 1;
  auto cfg = config();
  auto p = established_plan();
  const auto read = read_rule_sense(ports, cfg, p);
  const auto d = planner_fallback(read, cfg, p, 1);
  const auto safe = apply_rule_guard(d, read, cfg, p, 1);
  check(read.outposts[0].status == 2 && read.outposts[1].status == 4 &&
        safe.target_point == 2 && safe.fire_allowed && safe.free_fire,
        "rule sensing, planning and filtering work with unavailable radar and aim inputs");
}
}  // namespace

int main()
{
  try
  {
    control_tables();
    repeat_contest();
    opening_and_resources();
    guard_and_freshness();
    direct_inputs_only();
    std::cout << "PASS: rule control tables, repeated contest, opening, resources, crossing, guard and input isolation\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
