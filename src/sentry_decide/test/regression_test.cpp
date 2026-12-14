#include "sentry_decide/navigation_core.hpp"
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
    o.navigation_phase=1; o.fold_state=4; o.dist_home=-1.0;
    o.tactical.out_of_combat=1; o.tactical.exchangeable=100;
    o.tactical.remote_ammo_times=0; o.tactical.remote_hp_times=0;
    o.tactical.mates_known=true; o.tactical.mate_position_known[0]=true; o.tactical.mate_pos[0]={13,24};
    o.tactical.mate_hp[0]=300;
    o.enemies[0].known=true; o.enemies[0].visible=true; o.enemies[0].track_state=kTrackFresh; o.enemies[0].age_s=0.0;
    o.enemies[0].rel={11,22}; o.enemies[0].vel={0.5,-0.25}; o.enemies[0].hp=280; o.enemies[0].major_status=0;
    o.tactical.total_damage_ally=4294967295.; o.tactical.total_damage_enemy=4294967294.;
    o.tactical.self_weapon_heat_known=true; o.tactical.self_17mm_heat_ratio=1.25;
    auto v=observation_wire(o);
    check(v[22]==4294967295. && v[23]==4294967294., "uint32 damage precision preserved without normalization");
    check(v[147]==1 && v[148]==1.25, "heat ratio definition permits values above one when validity is established");
    check(v.size()==149 && v[0]==42 && v[1]==1000 && v[14]==1 && v[15]==4 && v[35]==-1, "v11 dimension/metadata/nav/fold/dist_home");
    check(v[47]==1 && v[48]==300 && v[49]==3 && v[50]==4, "mate map displacement");
    check(v[59]==1 && v[60]==1 && v[61]==kTrackFresh && v[63]==1 && v[64]==2 && v[65]==0.5 && v[66]==-0.25 && v[67]==280 && v[124]==0, "enemy track/attrs and aim offset");
    o.chassis_yaw=2.5;
    check(v==observation_wire(o), "virtual yaw must not rotate observations");
    check(v[75]==0 && v[79]==-1 && v[80]==-1, "unknown enemy slot sentinel");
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
    auto bb=create_blackboard();
    Decision command;command.target_point=7;bb->set("safe",command);
    Observation frame;frame.region=kOwnLow;bb->set("obs",frame);
    BT::BehaviorTreeFactory factory; register_nodes(factory,ctx);

    // 导航与过洞已迁到常驻执行器 B，旧的 NavAction/TunnelAction 用例随节点一并删除。
    // 操作手指点同样归 B，这里直接测它的纯逻辑：去重、到点、连续脱战 10 秒交还。
    {
      nav::OperatorState op;
      check(nav::operator_is_new(op,true,12.0,6.0), "first operator point is a new command");
      check(!nav::operator_is_new(op,true,12.0,6.0), "repeated identical point is not a new command");
      check(nav::operator_is_new(op,true,12.0,7.0), "different point is a new command");
      check(!nav::operator_is_new(op,false,13.0,7.0), "dead referee link is not a command");
      check(nav::operator_is_new(op,true,0.0,0.0), "canonical origin is a valid operator target after A decoding");

      nav::operator_assign(op, Vec2{12.0, 6.0});
      check(op.active && !op.arrived, "operator task starts not arrived");
      nav::operator_observe(op, true, 100.0);
      check(!nav::operator_clear_due(op, 105.0), "no release before reaching the point");
      op.arrived = true;
      nav::operator_observe(op, true, 100.0);
      check(!nav::operator_clear_due(op, 105.0), "needs ten continuous seconds");
      check(nav::operator_clear_due(op, 110.0), "ten continuous seconds releases control");
      nav::operator_observe(op, false, 106.0);
      check(!nav::operator_clear_due(op, 115.0), "combat restarts the ten second window");

      // 释放只清任务、不清去重记录：服务器下一秒重发同一坐标不能被当成新点击。
      const Vec2 last = op.last;
      nav::operator_release(op);
      check(!op.active, "release clears the task");
      check(op.has_last && op.last.x == last.x && op.last.y == last.y,
            "release keeps the dedupe record");
      check(!nav::operator_is_new(op,true,last.x,last.y),
            "resend after release is not a new command");
    }
    // A fresh referee, unknown/invalid state, and a new match must have distinct effects.
    auto match=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="G"><IsMatchRunning/></BehaviorTree></root>)",bb);
    ports->ref.valid=true; ports->ref.game_progress=4; ports->ref.stamp_ms=3200;
    check(match.tickOnce()==BT::NodeStatus::SUCCESS,"valid match");
    ctx->plan.last_point=5;
    ports->ref.valid=false;
    check(match.tickOnce()==BT::NodeStatus::FAILURE && ctx->plan.last_point==5,"dropout stops but does not reset match");
    ports->ref.valid=true;ports->ref.game_progress=5;match.tickOnce();
    ports->ref.game_progress=4;match.tickOnce();
    check(ctx->plan.last_point==5,"single non-running frame must not reset match");
    ports->ref.game_progress=2; match.tickOnce();
    ports->time_s+=2.1; ports->ref.stamp_ms=static_cast<uint32_t>(ports->time_s*1000); match.tickOnce();
    ports->ref.game_progress=4; match.tickOnce();
    check(ctx->plan.last_point==-1,"confirmed prematch resets phase and purchase history");
    // 换点防抖仍在；洞改由 B 推导，决策侧任何 tunnel_id 都被清成 -1。
    Config gc;gc.strategy=1;gc.caps.has_fold=true;
    gc.points={PointDef{1,{1,1},kOwnLow,kZoneHome,0xFu,false},PointDef{2,{5,1},kMid,kZoneHome,0xFu,false}};
    TunnelDef gt;gt.align_region[0]=kOwnLow;gt.align_region[1]=kMid;gc.tunnels.push_back(gt);
    Observation go;go.alive=true;go.pose_valid=true;go.ref_age_ms=0;go.region=kOwnLow;go.t_match_s=10;
    PlanState gp;gp.last_point=1;gp.last_point_s=0;
    Decision gd;gd.target_point=2;gd.tunnel_id=0;gd.nav_mode=0;
    auto gs=apply_guard(gd,go,gc,gp);
    check(gs.target_point==2 && gs.tunnel_id==-1,"legal RL route is not delayed by rule dwell/debounce");
    apply_guard(gd,go,gc,gp);
    gs=apply_guard(gd,go,gc,gp);
    check(gs.target_point==2 && gs.tunnel_id==-1,"confirmed switch adopts the point, still no tunnel from decision");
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
    check(aim_wire[124]==2 && aim_wire[126]==101 && aim_wire[130]==103 && aim_wire[133]==0,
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
    check(build_mask(invalid,pc,pp).allowed_points.empty(),
          "invalid pose cannot select nearest or disengage points");
    invalid.pose_valid=true;invalid.pos.x=kNaN;
    check(build_mask(invalid,pc,pp).allowed_points.empty(),
          "non-finite pose cannot participate in distance scoring");
    aiming.pose.valid=false;aiming.pose.x=100;aiming.pose.y=100;
    pc.points[0].zone=kZoneHome;
    check(build_observation(aiming,pc,pp,3,0).dist_home==-1,"lost pose reports home distance unknown");
    FrameTransform calibration{true, 1.2, -2.4, 37.0, 1.03};
    const Vec2 map_point{3.4, 7.1};
    const auto decision_point = apply_frame_transform(map_point, calibration);
    const auto round_trip = inverse_frame_transform(decision_point, calibration);
    check(std::hypot(map_point.x - round_trip.x, map_point.y - round_trip.y) < 1e-10,
          "map similarity rotation translation and scale round-trip");

    int publications=0; ctx->publish=[&](const Observation&,const Mask&){++publications;};
    auto obs_tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="O"><Sequence><BuildObservation/><BuildMask/></Sequence></BehaviorTree></root>)",bb);
    obs_tree.tickOnce(); check(publications==1,"publish current observation/mask once per tick");
    std::cout << "PASS: v8 schema, guard, purchase rules, navigation timeout, phase and atomic publication\n";
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
