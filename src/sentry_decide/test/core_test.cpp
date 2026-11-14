// 决策核心单元测试：几何/路由/掩码/Guard/保底/仲裁 + 过洞状态机（无 ROS）
#include <behaviortree_cpp/bt_factory.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "sentry_decide/bt_nodes.hpp"
#include "sentry_decide/core.hpp"

using namespace sentry_decide;

namespace
{

void check(bool ok, const char* why)
{
  if (!ok) throw std::runtime_error(why);
}

Config make_cfg(bool fold)
{
  Config c;
  c.caps.has_fold = fold;
  c.caps.has_fixed_frame = true;
  c.caps.yaw_from_gimbal_frame = true;
  c.caps.velocity_frame = 0;
  c.strategy = 1;
  c.side_choice = 0;   // 测试固定 L，避免随机选边导致断言抖动
  c.profile = kProfileAssist;

  TunnelDef t1;
  t1.name = "test_a";
  t1.corners = {Vec2{3.0, 8.6}, Vec2{4.2, 8.6}, Vec2{4.2, 9.4}, Vec2{3.0, 9.4}};
  t1.center = Vec2{3.6, 9.0};
  t1.align[0] = Vec2{3.6, 8.6};
  t1.align[1] = Vec2{3.6, 9.4};
  t1.align_region[0] = kOwnHigh;
  t1.align_region[1] = kMid;
  c.tunnels.push_back(t1);

  TunnelDef t2;
  t2.name = "test_b";
  t2.corners = {Vec2{6.8, 8.6}, Vec2{8.0, 8.6}, Vec2{8.0, 9.4}, Vec2{6.8, 9.4}};
  t2.center = Vec2{7.4, 9.0};
  t2.align[0] = Vec2{7.4, 8.6};
  t2.align[1] = Vec2{7.4, 9.4};
  t2.align_region[0] = kMid;
  t2.align_region[1] = kEnemyHigh;
  c.tunnels.push_back(t2);

  TunnelDef t0;
  t0.name = "test_low_to_mid";
  t0.corners = {Vec2{0.0, 8.6}, Vec2{1.2, 8.6}, Vec2{1.2, 9.4}, Vec2{0.0, 9.4}};
  t0.center = Vec2{0.6, 9.0};
  t0.align[0] = Vec2{0.6, 8.6};
  t0.align[1] = Vec2{0.6, 9.4};
  t0.align_region[0] = kOwnLow;
  t0.align_region[1] = kMid;
  c.tunnels.push_back(t0);

  c.points.push_back(PointDef{10, Vec2{4.8, 12.3}, kEnemyHigh, kZoneOutpost, 0x3u, true});
  c.points.push_back(PointDef{11, Vec2{6.2, 10.1}, kEnemyHigh, kZoneHole, 0xCu, true});
  c.points.push_back(PointDef{12, Vec2{2.0, 6.0}, kOwnHigh, kZonePatrol, 0xCu, false});
  c.points.push_back(PointDef{13, Vec2{-1.0, 2.0}, kOwnLow, kZoneHome, 0xFu, false});

  return c;
}

// 对方前哨已被推掉（阶段才能进 post）
void mark_enemy_outpost_down(Observation& o)
{
  o.outposts[1].known = true;
  o.outposts[1].alive = false;
}

Observation make_obs(double t_match, double hp, int shots)
{
  Observation o;
  o.alive = true;
  o.tactical.faction = 2;  // Tests use red enemy IDs (1/3/4/7).
  o.tactical.out_of_combat = 1;
  o.tactical.exchangeable = 1000;
  o.tactical.remote_ammo_times = 0;
  o.tactical.remote_hp_times = 0;
  o.hp = hp;
  o.hp_max = 400.0;
  o.shots = shots;
  o.t_match_s = t_match;
  o.pos = Vec2{0.0, 0.0};
  o.pose_valid = true;      // 单元测试默认定位有效；无效定位有专门用例
  o.region = kOwnLow;
  o.phase = kPhaseOutpost;
  o.radar_state = kRadarOk;
  return o;
}

}  // namespace

int main()
{
  int count = 0;
  try
  {
    // 1) 区域路由：高低不互通，必须经中央高地(mid)中转；mid 是坡道枢纽
    {
      const Config c = make_cfg(true);
      check(!is_free_edge(kOwnLow, kMid) && !is_free_edge(kMid, kOwnHigh),
            "no free edges: every region change needs a tunnel");
      check(!is_free_edge(kOwnLow, kOwnHigh), "high<->low has no direct edge");

      Config bare;   // 没有任何隧道 → 区域之间根本走不通
      check(!regions_reachable(bare, kOwnLow, kOwnHigh), "without tunnels low->high is unreachable");

      // 低 →(洞)→ 中 →(洞)→ 高：两段，必须是两个洞
      check(route_tunnels(c, kOwnLow, kOwnHigh).size() == 2, "low->high = 2 tunnels via mid");
      check(route_tunnels(c, kOwnLow, kMid).size() == 1, "low->mid = 1 tunnel");
      check(route_tunnels(c, kOwnHigh, kMid).size() == 1, "high->mid = 1 tunnel");
      // 低↔低（跨半场）同样是两段
      check(route_tunnels(c, kOwnLow, kEnemyHigh).size() == 2, "own_low->enemy_high = 2 tunnels");
      ++count;
    }

    // 2) 掩码：折叠不可用时，对方区域点全部不可选
    {
      PlanState plan;
      plan.phase = kPhasePost;
      Observation obs = make_obs(200.0, 400.0, 300);
      mark_enemy_outpost_down(obs);  // post phase is determined by observed state
      const Mask no_fold = build_mask(obs, make_cfg(false), plan);
      bool has_enemy = false;
      for (int id : no_fold.allowed_points) has_enemy |= (id == 10 || id == 11);
      check(!has_enemy, "mask: enemy points blocked without fold");
      check(!no_fold.allow_free_fire || obs.radar_state != kRadarOk, "mask: free fire only degraded");

      const Mask with_fold = build_mask(obs, make_cfg(true), plan);
      bool has_hole = false;
      for (int id : with_fold.allowed_points) has_hole |= (id == 11);
      check(has_hole, "mask: hole point allowed with fold");
      ++count;
    }

    // 3) S1 绝不进对方半场
    {
      Config c = make_cfg(true);
      c.strategy = 0;
      PlanState plan;
      Observation obs = make_obs(200.0, 400.0, 300);
      Decision d;
      d.target_point = 10;  // 对方高地
      d.target_type = 1;
      d.target_id = 3;
      d.fire_allowed = true;
      const Decision g = apply_guard(d, obs, c, plan);
      check(g.target_point < 0, "guard: S1 rejects enemy-half point");
      ++count;
    }

    // 4) 前哨锁：锁定期只能去前哨点
    {
      Config c = make_cfg(true);
      PlanState plan;
      Observation obs = make_obs(60.0, 400.0, 300);
      Decision d;
      d.target_point = 12;  // 巡逻点
      const Decision g = apply_guard(d, obs, c, plan);
      check(g.target_point == 10, "guard: outpost lock forces outpost point");
      ++count;
    }

    // 5c) RL Guard：R 侧的合法洞口点不会被前哨锁改写。
    {
      Config c = make_cfg(true);
      c.side_choice = 1;
      c.points.push_back(PointDef{14, Vec2{5.5, 11.0}, kEnemyHigh, kZoneHole, 0xFu, true});
      Observation obs = make_obs(60.0, 400.0, 300);
      PlanState plan;
      plan.side = 1;

      // R 侧压狗洞时，前哨锁不能把它拦回前哨点
      Decision rl;
      rl.target_point = 14;
      const Decision g = apply_guard(rl, obs, c, plan);
      check(g.target_point == 14, "guard: R side may rush hole inside outpost lock");
      ++count;
    }

    // 5f) 高地判定：多边形内为真，空配置恒 false
    {
      Config c = make_cfg(true);
      check(!in_high_ground(c, Vec2{0.0, 0.0}), "high: empty polygon is never on high");

      c.high_ground = {Vec2{0.0, 8.0}, Vec2{6.0, 8.0}, Vec2{6.0, 14.0}, Vec2{0.0, 14.0}};
      check(in_high_ground(c, Vec2{3.0, 11.0}), "high: inside polygon");
      check(!in_high_ground(c, Vec2{3.0, 6.0}), "high: outside polygon");
      check(!in_high_ground(c, Vec2{-1.0, 11.0}), "high: left of polygon");
      ++count;
    }

    // 5g) RL Guard：前哨锁保留合法的己方夺回点。
    {
      Config c = make_cfg(true);
      c.points.push_back(PointDef{64, Vec2{3.4, 12.0}, kOwnHigh, kZoneRetake, 0xFu, false});
      Observation obs = make_obs(60.0, 400.0, 300);
      obs.outposts[0].known = true;
      obs.outposts[0].alive = true;
      obs.outposts[0].owner = 1;
      PlanState plan;
      obs.outposts[0].control = 2;

      // 前哨锁也必须放行 retake 点
      Decision rl;
      rl.target_point = 64;
      const Decision g = apply_guard(rl, obs, c, plan);
      check(g.target_point == 64, "guard: retake point allowed inside outpost lock");
      ++count;
    }

    // 5h) RL 高地判据：敌人进入多边形才记为高地入侵。
    {
      Config c = make_cfg(true);
      c.high_ground = {Vec2{1.0, 1.0}, Vec2{4.0, 1.0}, Vec2{4.0, 4.0}, Vec2{1.0, 4.0}};
      c.points.push_back(PointDef{65, Vec2{2.5, 2.5}, kOwnLow, kZoneDefend, 0xFu, false});
      Observation obs = make_obs(60.0, 400.0, 300);
      obs.pos = Vec2{0.0, 0.0};
      obs.chassis_yaw = 0.0;
      obs.enemies[0].known = true;
      obs.enemies[0].visible = true;
      obs.enemies[0].id = 3;
      obs.enemies[0].rel = Vec2{9.0, 0.0};          // 远处，不在高地
      check(!any_enemy_on_high(obs, c), "high: far enemy is not an intrusion");

      obs.enemies[0].rel = Vec2{2.5, 2.5};          // 踩进高地多边形
      check(any_enemy_on_high(obs, c), "high: enemy inside polygon = intrusion");
      ++count;
    }

    // 5k) 裁判数据过期 → 停车/停火/不买卖（降级）
    {
      Config c = make_cfg(true);
      Observation obs = make_obs(60.0, 400.0, 300);
      obs.ref_age_ms = 5000.0;                          // > ref_stale_ms(2000)
      PlanState plan;
      plan.last_point = 12;
      Decision rl;
      rl.target_point = 10;
      rl.tunnel_id = 0;
      rl.target_type = 1;
      rl.target_id = 7;
      rl.fire_allowed = true;
      rl.buy_ammo = true;
      const Decision g = apply_guard(rl, obs, c, plan);
      check(g.target_point == -1, "stale ref: stop navigation");
      check(g.tunnel_id < 0, "stale ref: no tunnel");
      check(!g.fire_allowed, "stale ref: no fire");
      check(!g.buy_ammo && !g.buy_hp, "stale ref: no buying");
      ++count;
    }

    // 5n) 看门狗判据：六个关键字段 + "想买但没买成"都算 RL 犯错
    {
      Decision a, b;
      check(!key_fields_differ(a, b), "guard: identical decisions do not differ");
      b.target_point = 12;
      check(key_fields_differ(a, b), "guard: point change counts");
      b = Decision{};
      b.fire_allowed = true;
      check(key_fields_differ(a, b), "guard: fire change counts");

      Decision raw, safe;
      check(!buy_requested_but_blocked(raw, safe), "guard: no buy request, nothing blocked");
      raw.buy_ammo = true;                       // 想买，但 Guard 没给
      check(buy_requested_but_blocked(raw, safe), "guard: blocked ammo purchase counts");
      raw = Decision{};
      raw.buy_hp = true;
      check(buy_requested_but_blocked(raw, safe), "guard: blocked hp purchase counts");
      safe.buy_hp = true;                        // 真的买了 → 不算
      check(!buy_requested_but_blocked(raw, safe), "guard: honoured purchase does not count");
      ++count;
    }

    // 5o) 巡逻：没到达也没待够 → 保持当前点；到达 → 换下一个（环形）
    {
      Config c = make_cfg(true);
      c.points.clear();
      c.points.push_back(PointDef{70, Vec2{1.0, 3.0}, kOwnLow, kZonePatrol, 0xFu, false});
      c.points.push_back(PointDef{71, Vec2{2.0, 3.0}, kOwnLow, kZonePatrol, 0xFu, false});
      c.points.push_back(PointDef{72, Vec2{3.0, 3.0}, kOwnLow, kZonePatrol, 0xFu, false});

      Observation obs = make_obs(200.0, 400.0, 300);
      obs.region = kOwnLow;
      obs.nav_state = kGoalRunning;
      PlanState plan;
      plan.last_point = 71;
      plan.last_point_s = 190.0;                  // 10 s 前采用，未到 patrol_dwell_s(15)
      const int p1 = pick_point_patrol(c, obs, plan, kZonePatrol, kPhasePost);
      check(p1 == 71, "patrol: hold current point while travelling");

      obs.nav_state = kGoalSuccess;               // 到达 → 换下一个
      const int p2 = pick_point_patrol(c, obs, plan, kZonePatrol, kPhasePost);
      check(p2 == 72, "patrol: advance to next point on arrival");

      plan.last_point = 72;
      plan.last_point_s = 190.0;
      obs.nav_state = kGoalRunning;
      obs.t_match_s = 210.0;                      // 待够 20 s > 15 s → 也换
      const int p3 = pick_point_patrol(c, obs, plan, kZonePatrol, kPhasePost);
      check(p3 == 70, "patrol: advance after dwell time (wrap around)");
      ++count;
    }

    // 6) 仲裁：shadow 听保底；stale 听保底；safe+退化+分歧听保底
    {
      Config c = make_cfg(true);
      Observation obs = make_obs(200.0, 400.0, 300);
      Decision fb;
      fb.target_point = 10;
      Decision rl;
      rl.target_point = 11;
      rl.target_type = 1;
      rl.target_id = 7;

      c.profile = kProfileShadow;
      check(choose_decision(rl, true, fb, obs, c).target_point == 10, "arb: shadow -> fallback");
      c.profile = kProfileAssist;
      check(choose_decision(rl, true, fb, obs, c).target_point == 11, "arb: assist -> rl");
      check(choose_decision(rl, false, fb, obs, c).target_point == 10, "arb: stale -> fallback");
      c.profile = kProfileSafe;
      obs.radar_state = kRadarLost;
      check(choose_decision(rl, true, fb, obs, c).target_point == 10, "arb: degraded -> fallback");
      ++count;
    }

    // 7) 过洞：无折叠能力时直接失败
    {
      Config c = make_cfg(false);
      auto ports = std::make_shared<DebugPorts>();
      auto ctx = std::make_shared<Context>();
      ctx->cfg = c;
      ctx->ports = ports;
      auto bb = create_blackboard();
      Decision safe;
      safe.tunnel_id = 0;
      bb->set("safe", safe);
      BT::BehaviorTreeFactory f;
      register_nodes(f, ctx);
      f.registerBehaviorTreeFromText(
          R"(<root BTCPP_format="4"><BehaviorTree ID="T"><TunnelAction/></BehaviorTree></root>)");
      auto tree = f.createTree("T", bb);
      const BT::NodeStatus st = tree.tickOnce();
      check(st == BT::NodeStatus::FAILURE, "tunnel: fail when fold unavailable");
      check(ports->goal_count == 0, "tunnel: no goal when fold unavailable");
      ++count;
    }

    // 8) 过洞：有能力时按五步推进（发入口 Goal → 折叠）
    {
      Config c = make_cfg(true);
      auto ports = std::make_shared<DebugPorts>();
      ports->ref.valid = true;
      ports->ref.game_progress = 4;
      ports->ref.hp = 400;
      ports->ref.hp_max = 400;
      auto ctx = std::make_shared<Context>();
      ctx->cfg = c;
      ctx->ports = ports;
      auto bb = create_blackboard();
      Decision safe;
      safe.tunnel_id = 0;
      bb->set("safe", safe);
      // 区域必须和这条隧道的对正点绑定一致（test_a = own_high ↔ mid）
      ctx->plan.current_region = kOwnHigh;
      ports->pose = BasePose{3.4, 8.6, M_PI / 2.0, 0, true};
      Observation obs;
      obs.region = kOwnHigh;
      obs.pos = Vec2{3.4, 8.6};
      obs.chassis_yaw = M_PI / 2.0;  // 车头已对正洞轴
      obs.gimbal_relative = 0.0;
      bb->set("obs", obs);

      BT::BehaviorTreeFactory f;
      register_nodes(f, ctx);
      f.registerBehaviorTreeFromText(
          R"(<root BTCPP_format="4"><BehaviorTree ID="T"><TunnelAction/></BehaviorTree></root>)");
      auto tree = f.createTree("T", bb);

      ports->time_s = 1.0;
      tree.tickOnce();  // 发入口 Goal
      check(ports->goal_count == 1, "tunnel: entry goal issued");

      ports->goal = kGoalSuccess;
      for (int i = 0; i < 4; ++i)
      {
        ports->time_s += 0.3;
        tree.tickOnce();
      }
      check(ports->fold == kFoldFolded, "tunnel: fold requested after align");
      ++count;
    }

    // 12) 区域未填（-1）的点不进掩码
    {
      Config c = make_cfg(true);
      PlanState plan;
      plan.phase = kPhaseOutpost;
      Observation obs = make_obs(60.0, 400.0, 300);
      c.points.push_back(PointDef{40, Vec2{4.0, 10.0}, kZoneOutpost, 0xFu, false});
      const Mask m = build_mask(obs, c, plan);
      bool found = false;
      for (int id : m.allowed_points) found |= (id == 40);
      check(!found, "mask: unassigned region point excluded");
      ++count;
    }

    // 13) 换点驻留：驻留时间没到不许换
    {
      Config c = make_cfg(true);
      Observation obs = make_obs(200.0, 400.0, 300);
      PlanState plan;
      plan.last_point = 12;
      plan.last_point_s = 199.5;          // 刚换过 0.5 s，dwell 需要 2 s
      Decision d;
      d.target_point = 11;
      const Decision out = apply_guard(d, obs, c, plan);
      check(out.target_point == 12, "guard: dwell blocks fast switch");
      ++count;
    }

    // 19) 弹数跳增 → 观测里记下"刚领过"，并且短时间内部可再领
    {
      Config c = make_cfg(true);
      auto ports = std::make_shared<DebugPorts>();
      ports->ref.valid = true;
      ports->ref.game_progress = 4;
      ports->ref.hp = 400;
      ports->ref.hp_max = 400;
      ports->ref.stage_remain_s = 200.0;    // t_match ≈ 220 s
      ports->time_s = 220.0;
      ports->ref.shots = 160;
      ports->tactical.supply_rfid = 1;
      PlanState plan;
      plan.last_shots = 60;                 // 上一帧 60 → 这一帧 160：领到了
      const Observation o = build_observation(*ports, c, plan, 1, 220.0);
      check(o.since_supply_s < 1.0, "supply: claim detected in observation");
      check(!o.supply_ready, "supply: not ready right after claim");
      ++count;
    }

    // 21) 买弹/买血必须在脱战后：交战中一律不许
    {
      Config c = make_cfg(true);
      Observation obs = make_obs(200.0, 120.0, 40);   // 血 30%，弹 40
      obs.coins = 800;
      obs.since_hp_drop_s = 0.5;                      // 刚掉血 = 交战中
      obs.dist_nearest_enemy = 8.0;
      check(!buy_ammo_allowed(obs, c), "buy: no ammo purchase in combat");
      check(!buy_hp_allowed(obs, c), "buy: no hp purchase in combat");

      obs.since_hp_drop_s = 10.0;                     // 脱战 10 s
      check(buy_ammo_allowed(obs, c), "buy: ammo ok when out of combat");
      check(buy_hp_allowed(obs, c), "buy: hp ok when out of combat");
      obs.tactical.remote_ammo_times = 300;
      obs.tactical.remote_hp_times = 513;
      check(buy_ammo_allowed(obs, c) && buy_hp_allowed(obs, c),
            "uint16 accumulated exchange counts do not impose a 15-call policy cap");

      obs.dist_nearest_enemy = 3.0;                   // 敌人贴脸
      check(!buy_ammo_allowed(obs, c), "buy: enemy too close");

      obs.dist_nearest_enemy = 9.0;
      obs.coins = 100;                                // 钱不够
      check(!buy_ammo_allowed(obs, c), "buy: not enough coins");
      check(!buy_hp_allowed(obs, c), "buy: not enough coins for hp");
      ++count;
    }

    // 22) RL 掩码里带买弹/买血许可，交战时关闭
    {
      Config c = make_cfg(true);
      PlanState plan;
      Observation obs = make_obs(200.0, 120.0, 40);
      obs.coins = 800;
      obs.since_hp_drop_s = 10.0;
      obs.dist_nearest_enemy = 9.0;
      const Mask m = build_mask(obs, c, plan);
      check(m.allow_buy_ammo && m.allow_buy_hp, "mask: buy flags allowed");

      PlanState plan2;
      Observation obs2 = obs;
      obs2.since_hp_drop_s = 0.2;            // 交战
      const Mask m2 = build_mask(obs2, c, plan2);
      check(!m2.allow_buy_ammo && !m2.allow_buy_hp, "mask: buy blocked in combat");
      ++count;
    }

    // 27) 靠近另一区域点位不能绕过过洞执行器确认
    {
      Config c = make_cfg(true);
      c.points.push_back(PointDef{96, Vec2{1.0, 12.0}, kOwnHigh, kZonePatrol, 0xFu, false});
      auto ports = std::make_shared<DebugPorts>();
      ports->ref.valid = true;
      ports->ref.game_progress = 4;
      ports->ref.hp = 400;
      ports->ref.hp_max = 400;
      ports->ref.shots = 300;
      ports->ref.stage_remain_s = 200.0;
      ports->time_s = 220.0;
      ports->pose.x = 1.2;
      ports->pose.y = 11.9;                  // 就在 96 旁边
      PlanState plan;
      plan.current_region = kOwnLow;          // 开局区域
      const Observation o = build_observation(*ports, c, plan, 1, 220.0);
      check(o.region == kOwnLow && plan.current_region == kOwnLow,
            "region: nearby point cannot override executor state");
      ++count;
    }

    // 28) 普通导航成功不是过洞完成；确认后的区域不被旧回执覆盖
    {
      Config c = make_cfg(true);
      c.points.push_back(PointDef{97, Vec2{1.0, 12.0}, kOwnHigh, kZonePatrol, 0xFu, false});
      auto ports = std::make_shared<DebugPorts>();
      ports->ref.valid = true;
      ports->ref.game_progress = 4;
      ports->ref.hp = 400;
      ports->ref.hp_max = 400;
      ports->ref.shots = 300;
      ports->ref.stage_remain_s = 200.0;
      ports->time_s = 220.0;
      ports->pose.x = 1.05;
      ports->pose.y = 12.0;
      ports->goal = kGoalSuccess;
      PlanState plan;
      plan.current_region = kOwnLow;
      plan.last_point = 97;                    // 刚到达 97
      const Observation o = build_observation(*ports, c, plan, 1, 220.0);
      check(o.region == kOwnLow && plan.current_region == kOwnLow,
            "region: navigation success cannot commit a region change");
      plan.current_region = kMid;  // 执行器确认展开后提交出口区域
      const Observation confirmed = build_observation(*ports, c, plan, 2, 220.05);
      check(confirmed.region == kMid && plan.current_region == kMid,
            "region: confirmed exit survives stale goal and nearby point");
      ++count;
    }

    std::cout << "PASS: " << count << " core cases\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "FAIL after " << count << " cases: " << e.what() << "\n";
    return 1;
  }
}
