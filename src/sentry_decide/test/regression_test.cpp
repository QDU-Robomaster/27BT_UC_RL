#include "sentry_decide/bt_nodes.hpp"
#include "sentry_decide/observation_wire.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace sentry_decide;
void check(bool value, const char* why) { if (!value) throw std::runtime_error(why); }
int main() {
  try {
    Observation o;
    o.seq=42; o.stamp_ms=1000; o.alive=true; o.hp=100; o.hp_max=400; o.shots=20;
    o.coins=500; o.pose_valid=true; o.pos={10,20}; o.t_match_s=120;
    o.tactical.out_of_combat=1; o.tactical.exchangeable=100;
    o.tactical.remote_ammo_times=0; o.tactical.remote_hp_times=0;
    o.tactical.mates_known=true; o.tactical.mate_pos[0]={13,24};
    o.tactical.mate_hp[0]=300;
    o.enemies[0].known=true; o.enemies[0].visible=true; o.enemies[0].rel={11,22};
    auto v=observation_wire(o);
    check(v.size()==103 && v[0]==42 && v[1]==1000, "v6 dimension/metadata");
    check(v[52]==1 && v[53]==300 && v[54]==3 && v[55]==4, "mate map displacement");
    check(v[64]==1 && v[66]==1 && v[67]==2 && v[80]==0, "enemy slots and aim offset");
    o.chassis_yaw=2.5; o.gimbal_relative=-0.5;
    check(v==observation_wire(o), "virtual yaw must not rotate observations");
    check(v[70]==-1 && v[71]==-1, "unknown coordinates sentinel");
    Config cfg; PlanState plan; Decision d; d.target_point=7; d.fire_allowed=true; d.buy_hp=true;
    o.pose_valid=false;
    auto safe=apply_guard(d,o,cfg,plan);
    check(safe.target_point==-1 && !safe.fire_allowed && !safe.buy_hp, "lost pose stops actions");
    o.pose_valid=true; o.ref_age_ms=3000; plan.last_point=7;
    safe=apply_guard(d,o,cfg,plan);
    check(safe.target_point==-1, "stale referee cancels old goal");
    o.ref_age_ms=0; o.fold_ready=false; o.radar_state=kRadarLost;
    check(!build_mask(o,cfg,plan).allow_fire, "folding/unknown fold forbids fire");
    o.fold_ready=true; o.tactical.out_of_combat=-1;
    check(!build_mask(o,cfg,plan).allow_buy_ammo && !build_mask(o,cfg,plan).allow_buy_hp,
          "unknown referee peace state blocks remote purchase");
    o.tactical.out_of_combat=1; o.coins=89; o.t_match_s=120;
    check(!build_mask(o,cfg,plan).allow_buy_hp, "HP cost at 120s is 90");
    o.coins=90;
    check(build_mask(o,cfg,plan).allow_buy_hp, "HP cost is increasing with elapsed time");

    auto ports=std::make_shared<DebugPorts>();
    auto ctx=std::make_shared<Context>(); ctx->ports=ports;
    ctx->cfg.nav_timeout_s=1; ctx->cfg.nav_retry_s=1;
    ctx->cfg.points.push_back(PointDef{7,{1,2},kOwnLow,kZoneHome,0xFu,false});
    auto bb=create_blackboard();
    Decision command;command.target_point=7;bb->set("safe",command);
    Observation frame;frame.region=kOwnLow;bb->set("obs",frame);
    BT::BehaviorTreeFactory factory; register_nodes(factory,ctx);
    auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="M"><NavAction/></BehaviorTree></root>)",bb);
    ports->time_s=1; tree.tickOnce(); check(ports->goal_count==1,"initial navigation goal");
    ports->time_s=2.1; tree.tickOnce(); check(ports->goal==kGoalIdle,"nav timeout cancels");
    ports->time_s=2.2; tree.tickOnce(); check(ports->goal_count==1,"nav retry cooldown");
    ports->time_s=3.2; tree.tickOnce(); check(ports->goal_count==2,"bounded retry resumes");
    tree.haltTree();
    // 操作手指点：规划器覆盖 + Guard 放行 + 超时回落 + NavAction 直发坐标
    {
      RuleSense rs;
      rs.referee.valid = true; rs.referee.game_progress = 4;
      rs.referee.hp = 100; rs.referee.hp_max = 400; rs.referee.shots = 50; rs.referee.coins = 500;
      rs.pose_valid = true; rs.region = kOwnLow; rs.fold_ready = true;
      PlanState lp;
      ports->op_cmd.valid = true; ports->op_cmd.x = 12.0; ports->op_cmd.y = 6.0;
      ports->op_cmd.since_s = 10.0;
      rs.op = ports->op_cmd;
      auto od = planner_fallback(rs, ctx->cfg, lp, 20.0);
      check(od.op_goal && od.op_goal_x == 12.0 && od.op_goal_y == 6.0,
            "operator point overrides planner");
      auto osafe = apply_rule_guard(od, rs, ctx->cfg, lp, 20.0);
      check(osafe.op_goal && osafe.tunnel_id == -1 && osafe.fire_allowed,
            "guard keeps operator goal and allows fire");
      rs.op.since_s = 0.0;
      od = planner_fallback(rs, ctx->cfg, lp, 120.0);
      check(!od.op_goal, "expired operator command falls back to normal planning");
      Decision opdec; opdec.op_goal = true; opdec.op_goal_x = 12.0; opdec.op_goal_y = 6.0;
      opdec.fire_allowed = true;
      bb->set("safe", opdec);
      auto optree = factory.createTreeFromText(
          R"(<root BTCPP_format="4"><BehaviorTree ID="OP"><NavAction/></BehaviorTree></root>)", bb);
      const int op_gc0 = ports->goal_count;
      ports->time_s = 1; optree.tickOnce();
      check(ports->goal_count == op_gc0 + 1 && ports->goal_x == 12.0 && ports->goal_y == 6.0,
            "NavAction sends operator coordinates directly");
      optree.tickOnce();
      check(ports->goal_count == op_gc0 + 1, "same operator point is not resent");
      optree.haltTree();
      ports->op_cmd = OperatorCommand{};
      bb->set("safe", command);
    }
    auto phase=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="P"><Sequence><ReadRuleSense/><SelectPhase/></Sequence></BehaviorTree></root>)",bb);
    ports->ref.own_outpost_hp=100; ports->ref.enemy_outpost_hp=0;
    ports->tactical.own_outpost_control=0; ports->tactical.enemy_outpost_control=0;
    frame.outposts[1].known=true;frame.outposts[1].alive=false;bb->set("obs",frame);
    phase.tickOnce();check(bb->get<Observation>("obs").phase==kPhasePost,"fully controlled outposts allow patrol phase");
    ports->ref.enemy_outpost_hp=500; ports->tactical.enemy_outpost_control=2;
    phase.tickOnce();
    check(ctx->plan.phase==kPhaseOutpost,"recaptured outpost re-enters outpost phase");
    ports->tactical.enemy_outpost_control=0;
    phase.tickOnce();check(ctx->plan.phase==kPhasePost,"control restoration releases outpost phase again");
    // A fresh referee, unknown/invalid state, and a new match must have distinct effects.
    auto match=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="G"><IsMatchRunning/></BehaviorTree></root>)",bb);
    ports->ref.valid=true; ports->ref.game_progress=4; ports->ref.stamp_ms=3200;
    check(match.tickOnce()==BT::NodeStatus::SUCCESS,"valid match");
    ctx->plan.home_latched=true;
    ports->ref.valid=false;
    check(match.tickOnce()==BT::NodeStatus::FAILURE && ctx->plan.home_latched,"dropout stops but does not reset match");
    ports->ref.valid=true;ports->ref.game_progress=5;match.tickOnce();
    ports->ref.game_progress=4;match.tickOnce();
    check(ctx->plan.home_latched,"single non-running frame must not reset match");
    ports->ref.game_progress=2; match.tickOnce();
    ports->time_s+=2.1; ports->ref.stamp_ms=static_cast<uint32_t>(ports->time_s*1000); match.tickOnce();
    ports->ref.game_progress=4; match.tickOnce();
    check(!ctx->plan.home_latched,"confirmed prematch resets phase and purchase history");
    // Distinct RL observations, not repeated ticks; recovery is shadow evaluation.
    auto arb=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="A"><ChooseDecision/></BehaviorTree></root>)",bb);
    ctx->cfg.profile=kProfileAssist; ctx->cfg.rl_recover_samples=3; ctx->cfg.rl_reject_limit=2;
    frame=bb->get<Observation>("obs");
    frame.alive=true;frame.pose_valid=true;frame.ref_age_ms=0;frame.radar_state=kRadarOk;
    bb->set("obs",frame);
    Decision fallback;fallback.source=kSrcFallback;bb->set("fallback",fallback);
    ctx->rl=Decision{};ctx->rl.target_point=7;
    Mask action_mask;action_mask.allowed_points={7};bb->set("mask",action_mask);
    ctx->rl_valid=true;ctx->rl_rx_s=ports->time_s;
    const auto advance_frame=[&](uint32_t seq){ctx->seq=seq;frame.seq=seq;bb->set("obs",frame);};
    for(int i=1;i<=3;++i){advance_frame(i);ctx->rl.obs_seq=i;arb.tickOnce();
      check((bb->get<Decision>("raw").source!=kSrcFallback)==(i==3),"three distinct valid samples recover");}
    advance_frame(8);arb.tickOnce();
    check(bb->get<Decision>("raw").source!=kSrcFallback,"5Hz output tolerates one 20Hz tick of jitter within deadline");
    advance_frame(4);ctx->rl.obs_seq=4;ctx->rl.fire_allowed=true;arb.tickOnce();
    check(bb->get<Decision>("raw").source==kSrcFallback && ctx->rl_reject_streak==1,"illegal action immediately falls back");
    for(int i=0;i<30;++i) arb.tickOnce();
    check(ctx->rl_reject_streak==1 && ctx->rl_trust_until==0,"same output counts once");
    advance_frame(5);ctx->rl.obs_seq=5;arb.tickOnce();
    check(ctx->rl_trust_until>ports->time_s,"distinct invalid decisions trip cooldown");
    ctx->rl.fire_allowed=false;ports->time_s=ctx->rl_trust_until+0.1;ctx->rl_rx_s=ports->time_s;
    for(int i=6;i<=8;++i){advance_frame(i);ctx->rl.obs_seq=i;arb.tickOnce();
      check((bb->get<Decision>("raw").source!=kSrcFallback)==(i==8),"cooldown requires fresh recovery samples");}
    ports->time_s+=0.6;arb.tickOnce();check(bb->get<Decision>("raw").source==kSrcFallback,"RL timeout falls back");
    ctx->cfg.profile=kProfileSafe;frame.radar_state=kRadarStale;bb->set("obs",frame);
    check(choose_decision(ctx->rl,true,bb->get<Decision>("fallback"),frame,ctx->cfg).source==kSrcFallback,
          "stale radar disagreement also degrades");
    // A pending new point cannot retain its new tunnel while executing the old point.
    Config gc;gc.strategy=1;gc.caps.has_fold=true;
    gc.points={PointDef{1,{1,1},kOwnLow,kZoneHome,0xFu,false},PointDef{2,{5,1},kMid,kZoneHome,0xFu,false}};
    TunnelDef gt;gt.align_region[0]=kOwnLow;gt.align_region[1]=kMid;gc.tunnels.push_back(gt);
    Observation go;go.alive=true;go.pose_valid=true;go.ref_age_ms=0;go.region=kOwnLow;go.t_match_s=10;
    PlanState gp;gp.last_point=1;gp.last_point_s=0;
    Decision gd;gd.target_point=2;gd.tunnel_id=0;
    auto gs=apply_guard(gd,go,gc,gp);
    check(gs.target_point==1 && gs.tunnel_id==-1,"debounce preserves point/tunnel consistency");
    gp.tunnel_lock_id=0;gp.tunnel_lock_point=2;
    gs=apply_guard(gd,go,gc,gp);
    check(gs.target_point==2 && gs.tunnel_id==0,"active tunnel target is not debounced back");
    ports->ref.enemy_outpost_hp=0;
    const auto sourced=build_observation(*ports,cfg,plan,1,ports->time_s);
    check(sourced.outposts[1].known && !sourced.outposts[1].alive,"enemy outpost from referee summary");

    // Mixed aim messages retain valid ground enemies without poisoning the frame.
    DebugPorts aiming;aiming.ref.valid=true;aiming.ref.hp=100;
    aiming.pose.valid=true;aiming.tactical.faction=1;aiming.aim.valid=true;aiming.aim.count=5;
    const int mixed_ids[5]={106,101,3,103,107};
    for(int i=0;i<5;++i){aiming.aim.targets[i].id=mixed_ids[i];aiming.aim.targets[i].tracking=i!=4;
      aiming.aim.targets[i].distance_m=i+1;}
    PlanState ap;
    auto accepted=build_observation(aiming,cfg,ap,1,0);
    check(accepted.aim_count==2 && accepted.aim[0].id==101 && accepted.aim[1].id==103 &&
          !accepted.aim[2].tracking,"observation compacts ground enemy aim slots");
    const auto aim_wire=observation_wire(accepted);
    check(aim_wire[80]==2 && aim_wire[82]==101 && aim_wire[86]==103 && aim_wire[89]==0,
          "wire count and slots describe only accepted aim targets");
    Observation mixed; mixed.alive=true;mixed.pose_valid=true;mixed.shots=100;mixed.tactical.faction=1;
    mixed.aim_count=5;
    for(int i=0;i<5;++i){mixed.aim[i].id=mixed_ids[i];mixed.aim[i].tracking=i!=4;}
    mixed.enemies[0].known=true;mixed.enemies[0].visible=true;mixed.enemies[0].id=3;
    mixed.enemies[1].known=true;mixed.enemies[1].visible=true;mixed.enemies[1].id=106;
    check(build_mask(mixed,cfg,ap).allowed_targets==std::vector<int>({101,103}),
          "mask independently excludes friendly and aerial IDs from both inputs");
    mixed.tactical.faction=2;
    check(build_mask(mixed,cfg,ap).allowed_targets==std::vector<int>({3}),
          "blue mask interprets ground enemy IDs with the same contract");
    mixed.tactical.faction=0;mixed.radar_state=kRadarLost;
    const auto unknown_mask=build_mask(mixed,cfg,ap);
    check(unknown_mask.allowed_targets.empty() && !unknown_mask.allow_fire && !unknown_mask.allow_free_fire,
          "unknown faction cannot authorize named or free fire");
    aiming.tactical.faction=0;
    check(build_observation(aiming,cfg,ap,2,0).aim_count==0,"unknown faction cannot leak raw aim slots");
    // Lost localization must not select points by stale or non-finite coordinates.
    Config pc;pc.points={PointDef{1,{1,1},kOwnLow,kZoneOutpost,0xFu,false}};
    Observation invalid;invalid.region=kOwnLow;invalid.pos={1,1};invalid.pose_valid=false;
    PlanState pp;
    check(pick_point(pc,invalid,pp,kZoneOutpost,kPhaseOutpost)==-1 &&
          pick_disengage_point(invalid,pc,pp)==-1,
          "invalid pose cannot select nearest or disengage points");
    invalid.pose_valid=true;invalid.pos.x=kNaN;
    check(pick_point(pc,invalid,pp,kZoneOutpost,kPhaseOutpost)==-1 &&
          pick_disengage_point(invalid,pc,pp)==-1,
          "non-finite pose cannot participate in distance scoring");
    aiming.pose.valid=false;aiming.pose.x=100;aiming.pose.y=100;
    pc.points[0].zone=kZoneHome;
    check(build_observation(aiming,pc,pp,3,0).dist_home==-1,"lost pose reports home distance unknown");
    Config geometry;
    geometry.points={PointDef{1,{2.61,1.52},kOwnLow,kZoneHome,0xFu,false}};
    geometry.outposts={{6,7}};geometry.high_ground={{8,9}};
    TunnelDef tunnel; tunnel.center={9,2};tunnel.align[0]={9,1};tunnel.align[1]={9,3};
    geometry.tunnels.push_back(tunnel);
    geometry.nav_to_field={true,2.61,1.52,23};
    rotate_tactical_geometry(geometry);
    check(std::abs(geometry.points[0].pos.x-25.39)<1e-8 &&
          std::abs(geometry.points[0].pos.y-13.48)<1e-8 &&
          geometry.points[0].id==1 && geometry.points[0].region==kOwnLow &&
          geometry.outposts[0].x==22 && geometry.high_ground[0].y==6 &&
          geometry.tunnels[0].center.x==19 && geometry.tunnels[0].align[0].y==14 &&
          geometry.tunnels[0].corners[0].x==28 && geometry.nav_to_field.dx==2.61,
          "blue tactical geometry rotates to referee coordinates without changing IDs, regions or base calibration");
    rotate_tactical_geometry(geometry);
    check(std::abs(geometry.points[0].pos.x-2.61)<1e-8 && geometry.tunnels[0].center.x==9,
          "field-centre rotation is its own inverse");
    bool bad_side=false;
    try {navigation_to_referee(geometry.nav_to_field,0);} catch(const std::invalid_argument&) {bad_side=true;}
    check(bad_side,"unknown side cannot invent a navigation transform");

    int publications=0; ctx->publish=[&](const Observation&,const Mask&){++publications;};
    auto obs_tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="O"><Sequence><BuildObservation/><BuildMask/></Sequence></BehaviorTree></root>)",bb);
    obs_tree.tickOnce(); check(publications==1,"publish current observation/mask once per tick");
    std::cout << "PASS: v8 schema, guard, purchase rules, navigation timeout, phase and atomic publication\n";
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
