#include "sentry_decide/application.hpp"
#include "sentry_decide/rl_action.hpp"
#include "sentry_decide/fixed_opening.hpp"
#include <behaviortree_cpp/xml_parsing.h>
#include <iostream>
#include <stdexcept>
#include <limits>
using namespace sentry_decide;
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
int main() {
 try {
  {
    Config cfg;cfg.caps.has_fold=true;cfg.strategy=1;
    cfg.points={{100,{0,0},kOwnLow,kZoneHome,0xFu,false},
                {201,{10,0},kMid,kZoneRetake,0xFu,false},
                {203,{12,0},kMid,kZoneOutpost,0xFu,false}};
    TunnelDef tunnel;tunnel.name="recovery";tunnel.center={5,0};
    tunnel.align[0]={4,0};tunnel.align[1]={6,0};
    tunnel.align_region[0]=kOwnLow;tunnel.align_region[1]=kMid;
    cfg.tunnels={tunnel};
    Observation o;o.pose_valid=true;o.pos={10,0};o.region=kMid;
    o.hp=80;o.hp_max=400;o.shots=300;
    o.outposts[0].known=true;o.outposts[0].control=0;
    o.outposts[1].known=true;o.outposts[1].control=0;
    FixedOpeningRecovery recovery;
    check(recovery.update(o,cfg) && recovery.active && recovery.target==201,
          "低血在可用9号点与家之间比较含洞路程");
    o.hp=200;recovery.update(o,cfg);
    check(recovery.active && recovery.target==201,"HP未达解除阈值保持恢复，不按到位解除");
    o.outposts[0].control=1;recovery.update(o,cfg);
    check(recovery.target==203,"丢失完全控制不能继续在201回血");
    o.shots=140;recovery.update(o,cfg);
    check(recovery.target==100,"需要免费补弹时回家，不用前哨代替");
    o.hp=240;o.shots=149;recovery.update(o,cfg);
    check(recovery.active,"血够但弹未够不能解除");
    o.shots=150;recovery.update(o,cfg);
    check(!recovery.active && recovery.target==-1,"真实HP和弹达到解除线才结束恢复");
    o.shots=49;recovery.update(o,cfg);
    check(recovery.active && recovery.target==100,"既定低弹阈值触发恢复");
    o.hp=std::numeric_limits<double>::quiet_NaN();
    check(!recovery.update(o,cfg) && recovery.active,"未知资源不虚构恢复完成");
    recovery.reset();o.hp=80;o.shots=300;o.outposts[0].known=false;o.outposts[1].known=false;
    recovery.update(o,cfg);
    check(recovery.target==100,"未知前哨控制不授予回血资格");
    recovery.reset();cfg.caps.has_fold=false;recovery.update(o,cfg);
    check(recovery.active && recovery.target==-1,"所有恢复点跨区不可达时不伪造路线");
    DebugPorts p;BusinessArrival arrival;FixedOpeningNavigation opening;
    opening.tick(p,arrival,1,100);
    check(p.submitted_target==100 && !opening.near_reached,"恢复抢占不推进近洞到位事实");
    p.goal=kGoalSuccess;opening.tick(p,arrival,1,100);
    check(!opening.near_reached,"恢复到点成功不是136成功");
    opening.tick(p,arrival,1);
    check(p.submitted_target==136,"恢复完成继续开局而非自由RL");
  }
  {
    DebugPorts p; BusinessArrival arrival; FixedOpeningNavigation opening;
    p.goal = kGoalSuccess; // 旧成功不属于136，不能跳过第一段。
    opening.tick(p,arrival,1);
    check(p.submitted_target==136 && !opening.near_reached,"开局先发136，旧成功不推进");
    opening.tick(p,arrival,1);
    check(p.goal_count==1,"136在途不重发");
    p.phase=kNavPhaseOperator;p.goal=kGoalSuccess;
    opening.tick(p,arrival,1);
    p.phase=kNavPhaseIdle;
    opening.tick(p,arrival,1);
    check(!opening.near_reached,"人工任务成功不能推进136");
    p.goal=kGoalRunning;opening.tick(p,arrival,1);
    p.goal=kGoalSuccess;opening.tick(p,arrival,1);
    check(opening.near_reached && p.submitted_target==153,"136本次到达才发送153");
    p.goal=kGoalSuccess;opening.tick(p,arrival,1);
    check(p.goal_count==2,"153到达保持，不自动开放RL");
    arrival.clear();opening.tick(p,arrival,2);
    check(!opening.near_reached && p.submitted_target==136,"新局重走136");
  }
  {
    DebugPorts p;BusinessArrival arrival;Observation o;Config cfg;PlanState plan;
    o.alive=true;o.shots=300;o.fold_ready=true;o.folded=false;o.tactical.faction=1;
    o.pose_valid=true;o.pos={1,1};o.ref_age_ms=0;
    o.outposts[1].known=true;o.outposts[1].alive=true;o.outposts[1].control=2;
    arrival.submit(153,{});p.goal=kGoalRunning;
    submit_fixed_opening_aim(p,arrival,o,cfg,plan);
    check(p.last_aim_fire && p.last_aim_free && p.last_aim_type==0,"153在途允许free_fire自卫");
    p.goal=kGoalSuccess;submit_fixed_opening_aim(p,arrival,o,cfg,plan);
    check(p.last_aim_type==2 && p.last_aim_id==1 && p.last_aim_fire && !p.last_aim_free,
          "153本次到位后只指定敌方前哨");
    p.phase=kNavPhaseTunnel;submit_fixed_opening_aim(p,arrival,o,cfg,plan);
    check(!p.last_aim_fire && !p.last_aim_free,"洞中即使旧成功也禁火");
    p.phase=kNavPhaseIdle;o.fold_ready=false;submit_fixed_opening_aim(p,arrival,o,cfg,plan);
    check(!p.last_aim_fire && !p.last_aim_free,"折叠未确认不能开火");
    o.fold_ready=true;o.shots=0;submit_fixed_opening_aim(p,arrival,o,cfg,plan);
    check(!p.last_aim_fire && !p.last_aim_free,"无弹禁火");
    o.shots=300;o.outposts[1].control=0;submit_fixed_opening_aim(p,arrival,o,cfg,plan);
    check(p.last_aim_fire && p.last_aim_free && p.last_aim_type==0,"己方控制前哨切回free_fire自卫");
    o.outposts[1].control=2;o.outposts[1].known=false;submit_fixed_opening_aim(p,arrival,o,cfg,plan);
    check(p.last_aim_fire && p.last_aim_free && p.last_aim_type==0,"未知前哨切回free_fire自卫");
  }
  auto ports = std::make_shared<DebugPorts>();
  auto ctx = std::make_shared<Context>(); ctx->ports = ports;
  ctx->cfg.points = {{7,{1,2},kOwnLow,kZonePatrol,0xFu,false},
                     {8,{2,3},kOwnLow,kZoneHome,0xFu,false}};
  ports->ref.valid=true; ports->ref.referee_alive=true; ports->ref.game_progress=4;
  ports->ref.hp=400; ports->ref.hp_max=400; ports->ref.shots=300;
  ports->pose.valid=true; ports->tactical.faction=1;
  BT::BehaviorTreeFactory f; register_nodes(f,ctx);
  auto bb=create_blackboard();
  auto tree=f.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="P"><ReactiveSequence>
<BuildObservation obs="{sensed}"/><BuildMask obs="{sensed}" mask="{permission}"/>
<ReadRlDecision obs="{sensed}" raw="{request}"/>
<GuardDecision obs="{sensed}" raw="{request}" safe="{executed}"/>
<SubmitRlDecision obs="{sensed}" safe="{executed}"/>
</ReactiveSequence></BehaviorTree></root>)",bb);
  ports->nav_submit(8,{}); const int before=ports->goal_count;
  int a_requests=0; ctx->submit_referee=[&](const Decision&){++a_requests;};
  tree.tickOnce();
  check(ports->goal_count==before && ports->cancel_count==0 && !ports->last_aim_fire && a_requests==0,
        "no model must produce no replacement, cancellation or purchases");
  check(bb->get<Decision>("executed").source==kSrcPaused,"missing RL is explicitly paused");
  auto action=parse_rl_action({1,1,13,0,0,0,0,0,7,4,8,8,7,8,0,0,0,0});
  check(action.has_value(),"full route parses including duplicate waypoints");
  ctx->rl=*action;ctx->rl_valid=true;ctx->rl_rx_s=ports->time_s;
  tree.tickOnce();
  check(ports->submitted_target==7 && ports->submitted_route==std::vector<int>({8,8,7,8}),
        "RL whole route reaches existing B port unchanged");
  const int submitted=ports->goal_count;
  for(int i=0;i<5;++i) tree.tickOnce();
  check(ports->goal_count==submitted && a_requests==1,"one RL sequence is consumed exactly once");
  // A new illegal action must not become a historical goal or cancellation.
  ctx->rl.obs_seq=ctx->seq;ctx->rl.target_point=999;
  tree.tickOnce();
  check(ports->goal_count==submitted && ports->cancel_count==0 && a_requests==1,
        "invalid action has no substitute command or partial side effect");
  check(bb->get<Decision>("request").target_point==999 &&
        bb->get<Decision>("executed").source==kSrcPaused,"retain raw action separately from rejection");
  // Operator ownership suppresses every new A/B/C command and fences old packets.
  ctx->rl.target_point=8;ctx->rl.obs_seq=ctx->seq;ports->phase=kNavPhaseOperator;
  tree.tickOnce(); ports->phase=kNavPhaseIdle;tree.tickOnce();
  check(ports->goal_count==submitted,"operator release cannot replay a cached action");
  ctx->rl.obs_seq=ctx->seq;ctx->rl.nav_mode=1;ctx->rl.target_point=-1;ctx->rl.route_point_ids.clear();
  tree.tickOnce();
  check(ports->cancel_count==1,"explicit new RL CANCEL reaches B");
  ports->time_s+=1;tree.tickOnce();
  check(ports->cancel_count==1 && a_requests==2,"timeout pauses without manufacturing CANCEL");
  // Tactical preferences cannot reappear inside the legality mask/Guard.
  Observation tactical; tactical.alive=true; tactical.pose_valid=true; tactical.ref_age_ms=0;
  tactical.region=kOwnLow; tactical.hp=1;
  ctx->cfg.points[0].phases=0; ctx->cfg.strategy=0;
  PlanState history; history.last_point=8; history.last_point_s=100;
  Decision desired; desired.source=kSrcRl; desired.nav_mode=0; desired.target_point=7;
  check(apply_guard(desired,tactical,ctx->cfg,history).target_point==7,
        "low HP, old phase labels and recent destination cannot choose a rule target");
  // 到位统一记录业务点，但购弹只允许对应的站点和控制条件。
  BusinessArrival arrival;
  for (int point : {100,201,203,205,207,210,212}) {
    arrival.submit(point, {7,8});
    check(arrival.reached(kGoalRunning,kNavPhaseNormal)==-1,"in-transit is not arrival");
    check(arrival.reached(kGoalSuccess,kNavPhaseIdle)==point,"success belongs to exact current point");
    check(arrival.reached(kGoalSuccess,kNavPhaseOperator)==-1,"operator control invalidates occupancy");
    arrival.clear();
    check(arrival.reached(kGoalSuccess,kNavPhaseIdle)==-1,"old success cannot revive cleared arrival");
  }
  arrival.submit(100,{}); arrival.operator_takeover(); arrival.submit(100,{});
  check(arrival.reached(kGoalSuccess,kNavPhaseIdle)==-1,"same-route dedup cannot revive pre-operator success");
  arrival.observe(kGoalRunning,kNavPhaseNormal);
  check(arrival.reached(kGoalSuccess,kNavPhaseIdle)==100,"new running then success restores arrival");
  check(local_ammo_at_point(100,2,2) && local_ammo_at_point(210,2,2),"supply and own base support local ammo");
  check(local_ammo_at_point(201,0,2) && local_ammo_at_point(203,2,0),"fully controlled outpost business points support local ammo");
  check(!local_ammo_at_point(201,1,0) && !local_ammo_at_point(203,0,2),"outpost arrival alone does not prove control");
  check(!local_ammo_at_point(109,0,0) && !local_ammo_at_point(114,0,0),"attack points are not business occupancy");
  // No legacy behavior can be selected in a reloaded decision tree.
  for (const auto* name : {"ChooseDecision","FallbackDecision","ReadRuleSense","SelectPhase",
                           "SelectSide","UpdateRuleHome","SelectRuleTask","Standby"})
    check(f.manifests().count(name)==0,"legacy decision node must be unregistered");
  check(!bb->getEntry("fallback") && !bb->getEntry("rule_sense"),"no fallback slots in blackboard");
  check(BT::writeTreeNodesModelXML(f,false).find("ReadRlDecision")!=std::string::npos,
        "exported editor model describes actual pure RL nodes");
  for(auto wire : {std::vector<int32_t>(13,0),
                  std::vector<int32_t>{1,1,13,2,0,0,0,1,-1,0,0,0,0,0,0,0,0,0},
                  std::vector<int32_t>{1,1,13,0,0,0,0,1,-1,0,8,0,0,0,0,0,0,0}})
    check(!parse_rl_action(wire),"legacy, invalid conditional and noncanonical padded actions rejected");
  std::cout << "PASS: pure RL, full routes, pause, invalid actions, operator control, sequence dedup and retired nodes\n";
 } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
