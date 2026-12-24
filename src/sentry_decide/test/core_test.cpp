// 决策核心单元测试：几何/路由/掩码/Guard/保底/仲裁 + 过洞状态机（无 ROS）
#include <behaviortree_cpp/bt_factory.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "sentry_decide/bt_nodes.hpp"
#include "sentry_decide/core.hpp"
#include "sentry_decide/aim_debounce.hpp"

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
  c.strategy = 1;
  c.side_choice = 0;   // 测试固定 L，避免随机选边导致断言抖动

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
      check(no_fold.allow_free_fire, "mask: empty allowed_targets allows free_fire even with radar ok");

      // Q91 无敌与敌重装装配/补给区禁火规则
      {
        Config qcfg = make_cfg(true);
        qcfg.enemy_rel_frame = 1;
        Observation qobs = make_obs(200.0, 400.0, 300);
        qobs.enemies[0].id = 1; qobs.enemies[0].type = 1; qobs.enemies[0].known = true; qobs.enemies[0].visible = true;
        qobs.enemies[0].rel = Vec2{25.0, 13.0}; qobs.enemies[0].major_status = -1;  // 未知状态重装在对方补给区 -> 禁火
        check(build_mask(qobs, qcfg, plan).allowed_targets.empty(),
              "Q91: unknown major_status heavy in enemy supply zone blocked");
        qobs.enemies[0].major_status = 0;  // 明确普通存活 -> 即使在补给区也放行
        check(build_mask(qobs, qcfg, plan).allowed_targets == std::vector<int>{1},
              "Q91: major_status=0 heavy in enemy supply zone allowed");
        qobs.enemies[0].major_status = 2;  // 无敌 -> 禁火
        check(build_mask(qobs, qcfg, plan).allowed_targets.empty(),
              "Q91: invulnerable status=2 blocked");
        qobs.enemies[1].id = 3; qobs.enemies[1].type = 3; qobs.enemies[1].known = true; qobs.enemies[1].visible = true;
        qobs.enemies[1].rel = Vec2{25.0, 13.0}; qobs.enemies[1].major_status = -1;  // 非重装在补给区且未知 -> 不禁止
        const Mask qm = build_mask(qobs, qcfg, plan);
        check(qm.allowed_targets == std::vector<int>{3} && qm.allow_free_fire,
              "Q91: non-heavy unknown allowed; free_fire stays enabled with targets");
      }

      const Mask with_fold = build_mask(obs, make_cfg(true), plan);
      bool has_hole = false;
      for (int id : with_fold.allowed_points) has_hole |= (id == 11);
      check(has_hole, "mask: hole point allowed with fold");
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

    // 过洞（TunnelAction）整段已迁到常驻执行器 B，用例见 test/tunnel_test.cpp。

    // 12) 区域未填（-1）的点不进掩码
    {
      Config c = make_cfg(true);
      PlanState plan;
      plan.phase = kPhaseOutpost;
      Observation obs = make_obs(60.0, 400.0, 300);
      c.points.push_back(PointDef{40, Vec2{4.0, 10.0}, -1, kZoneOutpost, 0xFu, false});
      const Mask m = build_mask(obs, c, plan);
      bool found = false;
      for (int id : m.allowed_points) found |= (id == 40);
      check(!found, "mask: unassigned region point excluded");
      ++count;
    }

    // 21) 买弹/买血必须在脱战后：交战中一律不许
    {
      Config c = make_cfg(true);
      Observation obs = make_obs(200.0, 120.0, 40);   // 血 30%，弹 40
      obs.coins = 800;
      obs.tactical.out_of_combat = 0; obs.since_hp_drop_s = 0.5;                      // 刚掉血 = 交战中
      obs.dist_nearest_enemy = 8.0;
      check(!buy_ammo_allowed(obs, c), "buy: no ammo purchase in combat");
      check(!buy_hp_allowed(obs, c), "buy: no hp purchase in combat");

      obs.tactical.out_of_combat = 1; obs.since_hp_drop_s = 10.0;                     // 脱战 10 s
      check(buy_ammo_allowed(obs, c), "buy: ammo ok when out of combat");
      check(buy_hp_allowed(obs, c), "buy: hp ok when out of combat");
      obs.tactical.remote_ammo_times = 300;
      obs.tactical.remote_hp_times = 513;
      check(buy_ammo_allowed(obs, c) && buy_hp_allowed(obs, c),
            "uint16 accumulated exchange counts do not impose a 15-call policy cap");

      obs.tactical.out_of_combat = 0; obs.dist_nearest_enemy = 3.0;                   // 敌人贴脸
      check(!buy_ammo_allowed(obs, c), "buy: enemy too close");

      obs.tactical.out_of_combat = 1; obs.dist_nearest_enemy = 9.0;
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
      obs.tactical.out_of_combat = 1; obs.since_hp_drop_s = 10.0;
      obs.tactical.out_of_combat = 1; obs.dist_nearest_enemy = 9.0;
      const Mask m = build_mask(obs, c, plan);
      check(m.allow_buy_ammo && m.allow_buy_hp, "mask: buy flags allowed");

      PlanState plan2;
      Observation obs2 = obs;
      obs2.tactical.out_of_combat = 0; obs2.since_hp_drop_s = 0.2;            // 交战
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

    // 29) 目标切换防抖：有效目标互跳拖延，安全打破零延迟
    {
      AimDebounceGate g;
      g.min_hold_s = 0.35;
      check(g.accept(1, 3, true, false, 0.0), "debounce: first target commits");
      check(!g.accept(1, 4, true, false, 0.10), "debounce: valid->valid switch held within min_hold");
      check(!g.accept(1, 4, true, false, 0.30), "debounce: still held at 0.30s");
      check(g.accept(1, 4, true, false, 0.40), "debounce: commits after min_hold elapsed");
      check(g.accept(0, 0, false, false, 0.41), "debounce: stop-fire bypasses hold");
      check(g.accept(1, 5, true, false, 0.42), "debounce: fire rising edge commits immediately");
      check(!g.accept(1, 6, true, false, 0.43), "debounce: setup hold before Q91 break");
      g.break_q91 = true;
      check(g.accept(1, 6, true, false, 0.44), "debounce: Q91 break commits immediately");
      g.break_q91 = false;
      check(!g.accept(1, 7, true, false, 0.45), "debounce: setup hold before closer break");
      g.break_closer = true;
      check(g.accept(1, 7, true, false, 0.46), "debounce: closer-threat break commits immediately");
      g.break_closer = false;
      check(g.accept(0, 0, true, true, 0.47), "debounce: free_fire intent not debounced");
      check(g.accept(2, 1, true, false, 0.48), "debounce: outpost target not debounced");
      g.min_hold_s = 0.0;
      check(g.accept(1, 3, true, false, 0.49), "debounce: disabled commits immediately");
      check(g.accept(1, 4, true, false, 0.49), "debounce: disabled switch immediate");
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
