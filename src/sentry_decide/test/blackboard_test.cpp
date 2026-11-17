#include "sentry_decide/application.hpp"
// Verify that XML ports, rather than hidden Context frame fields or fixed key names,
// carry current-frame data through the production behavior-tree nodes.
#include <behaviortree_cpp/xml_parsing.h>

#include <algorithm>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <vector>

#include "sentry_decide/bt_nodes.hpp"

using namespace sentry_decide;

namespace
{
void check(bool ok, const char* why)
{
  if (!ok) throw std::runtime_error(why);
}

template <typename F>
void must_reject(F&& action, const char* why)
{
  bool rejected = false;
  try { action(); }
  catch (const std::exception&) { rejected = true; }
  check(rejected, why);
}

struct Harness
{
  std::shared_ptr<DebugPorts> ports = std::make_shared<DebugPorts>();
  std::shared_ptr<Context> ctx = std::make_shared<Context>();
  BT::Blackboard::Ptr bb = create_blackboard();
  BT::BehaviorTreeFactory factory;

  Harness()
  {
    ctx->ports = ports;
    ctx->cfg.points = {
      PointDef{7, {1, 2}, kOwnLow, kZoneHome, 0xFu, false},
      PointDef{8, {2, 3}, kOwnLow, kZoneHome, 0xFu, false}};
    ctx->cfg.profile = kProfileShadow;
    ports->ref.valid = true;
    ports->ref.game_progress = 4;
    ports->ref.hp = 400;
    ports->ref.hp_max = 400;
    ports->ref.shots = 300;
    ports->ref.enemy_outpost_hp = 0;
    ports->pose.valid = true;
    ports->tactical.faction = 1;
    register_nodes(factory, ctx);
  }
};

void remapped_pipeline()
{
  Harness h;
  Observation sentinel;
  sentinel.seq = 9000;
  h.bb->set("obs", sentinel);
  Decision untouched;
  untouched.target_point = 9000;
  for (const auto* key : {"fallback", "raw", "safe"}) h.bb->set(key, untouched);
  Mask canonical_mask;
  canonical_mask.allowed_points = {9000};
  h.bb->set("mask", canonical_mask);
  int published = 0;
  h.ctx->publish = [&](const Observation& obs, const Mask&) {
    check(obs.seq == h.ctx->seq && obs.seq != 9000, "publication must use the connected observation");
    ++published;
  };
  auto tree = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="P"><Sequence>
  <ReadRuleSense sense="{rules}"/>
  <BuildObservation obs="{sensed}"/>
  <SelectPhase obs="{sensed}" sense="{rules}"/>
  <BuildMask obs="{sensed}" mask="{permission}"/>
  <FallbackDecision sense="{rules}" fallback="{planned}"/>
  <ChooseDecision obs="{sensed}" mask="{permission}" fallback="{planned}" raw="{request}"/>
  <GuardDecision obs="{sensed}" mask="{permission}" sense="{rules}" raw="{request}" safe="{executed}"/>
</Sequence></BehaviorTree></root>)", h.bb);
  check(tree.tickOnce() == BT::NodeStatus::SUCCESS, "remapped pipeline must complete");
  check(published == 1, "connected observation/mask are published once");
  const auto sensed = h.bb->get<Observation>("sensed");
  check(sensed.seq == 1 && sensed.phase == kPhasePost,
        "output and inout observation ports must share the selected key");
  check(h.bb->get<Decision>("planned").obs_seq == sensed.seq &&
        h.bb->get<Decision>("request").obs_seq == sensed.seq &&
        h.bb->get<Decision>("executed").obs_seq == sensed.seq,
        "observation provenance must survive the connected decision pipeline");
  check(h.bb->get<Observation>("obs").seq == 9000 &&
        h.bb->get<Mask>("mask").allowed_points == std::vector<int>{9000} &&
        h.bb->get<Decision>("fallback").target_point == 9000 &&
        h.bb->get<Decision>("raw").target_point == 9000 &&
        h.bb->get<Decision>("safe").target_point == 9000,
        "explicit remapping must not read or overwrite the canonical frame keys");
}

void remapped_guard()
{
  Harness h;
  Observation obs;
  obs.alive = true;
  obs.pose_valid = true;
  obs.ref_age_ms = 0;
  obs.shots = 100;
  obs.tactical.faction = 1;
  h.bb->set("localized", obs);
  Mask mask;
  mask.allowed_points = {7};
  h.bb->set("permission", mask);
  Decision raw;
  raw.source = kSrcRl;
  raw.target_point = 7;
  raw.target_type = 1;
  raw.target_id = 101;
  raw.fire_allowed = true;
  h.bb->set("request", raw);
  auto tree = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="G">
  <GuardDecision obs="{localized}" mask="{permission}" raw="{request}" safe="{executed}"/>
</BehaviorTree></root>)", h.bb);
  tree.tickOnce();
  check(h.bb->get<Decision>("executed").target_point == 7 &&
        !h.bb->get<Decision>("executed").fire_allowed,
        "guard must apply the mask to the explicitly supplied request");
  obs.pose_valid = false;
  h.bb->set("localized", obs);
  tree.tickOnce();
  check(h.bb->get<Decision>("executed").target_point == -1,
        "guard must read the new connected observation each tick");
}

void fallback_guard_ignores_rl_inputs()
{
  Harness h;
  h.ctx->plan.opening_high_reached = true;
  h.ctx->cfg.points.push_back(PointDef{9, {3, 4}, kOwnLow, kZoneRetake, 0xFu, false});
  h.ports->ref.own_outpost_hp = 500;
  h.ports->tactical.own_outpost_control = 1;
  h.ports->tactical.enemy_outpost_control = 0;
  Observation poisoned;
  poisoned.seq = 12345;
  poisoned.alive = false;
  poisoned.pose_valid = false;
  poisoned.region = kEnemyHigh;
  poisoned.ref_age_ms = 1e9;
  poisoned.radar_state = kRadarOk;
  h.bb->set("poisoned", poisoned);
  h.bb->set("rl_permission", Mask{});
  auto tree = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="R"><ReactiveSequence>
  <ReadRuleSense sense="{direct_inputs}"/>
  <FallbackDecision sense="{direct_inputs}" fallback="{request}"/>
  <GuardDecision sense="{direct_inputs}" obs="{poisoned}" mask="{rl_permission}"
                 raw="{request}" safe="{executed}"/>
  <Parallel success_count="-1" failure_count="1">
    <NavigateToTarget safe="{executed}"/>
    <SubmitAimIntent safe="{executed}"/>
  </Parallel>
</ReactiveSequence></BehaviorTree></root>)", h.bb);
  tree.tickOnce();
  const auto safe = h.bb->get<Decision>("executed");
  check(safe.source == kSrcFallback && safe.target_point == 9 &&
        safe.fire_allowed && safe.free_fire && safe.target_type == 0 && safe.target_id == 0 &&
        h.ports->last_aim_fire && h.ports->last_aim_free && h.ports->goal_count == 1,
        "handwritten fallback and guard ignore invalid RL observation and empty RL mask");
  h.ports->ref.shots = 0;
  tree.tickOnce();
  check(!h.ports->last_aim_fire,
        "fallback still reads current referee ammunition when RL inputs stay unchanged");
}

void stateful_actions_read_current_ports()
{
  Harness h;
  Observation obs;
  obs.region = kOwnLow;
  h.bb->set("localized", obs);
  Decision command;
  command.target_point = 7;
  h.bb->set("executed", command);
  auto nav = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="N">
  <NavigateToTarget safe="{executed}"/>
</BehaviorTree></root>)", h.bb);
  nav.tickOnce();
  check(h.ports->goal_count == 1 && h.ports->submitted_target == 7 &&
        h.ports->submitted_route.empty(),
        "navigation must submit the remapped safe target point ID");
  command.target_point = 8;
  h.bb->set("executed", command);
  nav.tickOnce();
  check(h.ports->goal_count == 2 && h.ports->submitted_target == 8 &&
        h.ports->submitted_route.empty(),
        "running navigation must submit a changed decision through the port");
  command.target_point = -1;
  h.bb->set("executed", command);
  nav.tickOnce();
  check(h.ports->goal == kGoalIdle && h.ports->cancel_count == 1,
        "connected stop decision cancels the previous navigation target without velocity output");
  nav.haltTree();

  command.target_type = 1;
  command.target_id = 101;
  command.fire_allowed = true;
  h.bb->set("executed", command);
  auto aim = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="A">
  <Parallel success_count="-1" failure_count="1">
    <KeepRunningUntilFailure><NavigateToTarget safe="{executed}"/></KeepRunningUntilFailure>
    <SubmitAimIntent safe="{executed}"/>
  </Parallel>
</BehaviorTree></root>)", h.bb);
  aim.tickOnce();
  check(h.ports->last_aim_id == 101 && h.ports->last_aim_fire,
        "aim action reads its connected decision");
  command.target_id = 103;
  command.fire_allowed = false;
  h.bb->set("executed", command);
  aim.tickOnce();
  check(h.ports->last_aim_id == 103 && !h.ports->last_aim_fire,
        "Parallel must continue reading new aim decisions on subsequent ticks");
  command.fire_allowed = true;
  h.bb->set("executed", command);
  aim.tickOnce();
  aim.haltTree();
  check(h.ports->last_aim_fire, "halting decision submission must not replace C's pending command");
}

void standby_writes_connected_output_ports()
{
  Harness h;
  Decision command;
  command.target_point = 7;
  command.fire_allowed = true;
  h.bb->set("idle_raw", command);
  h.bb->set("idle_safe", command);
  h.ports->ref.valid = false;
  auto standby = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="S"><ReactiveFallback>
  <Sequence><IsMatchRunning/><BuildObservation obs="{not_built}"/></Sequence>
  <Standby raw="{idle_raw}" safe="{idle_safe}"/>
</ReactiveFallback></BehaviorTree></root>)", h.bb);
  standby.tickOnce();
  check(h.bb->get<Decision>("idle_raw").target_point == -1 &&
        h.bb->get<Decision>("idle_safe").target_point == -1 &&
        !h.bb->get<Decision>("idle_safe").fire_allowed && h.ctx->seq == 0,
        "standby resets connected outputs without depending on an earlier observation node");

  // 明确的 false + 4 立即交权：不依赖到点、过洞、折叠、HP 或弹量。
  h.ports->nav_submit(7, {});
  const int goals = h.ports->goal_count;
  const int cancels = h.ports->cancel_count;
  h.ports->phase = kNavPhaseTunnel;
  h.ports->ref.hp = 0;
  h.ports->ref.shots = 0;
  h.ports->ref.referee_alive = false;
  standby.tickOnce();
  check(h.ports->last_aim_type == 0 && h.ports->last_aim_id == 0 &&
        h.ports->last_aim_fire && h.ports->last_aim_free,
        "explicit dead referee during match immediately delegates firing to autoaim");
  check(h.bb->get<Decision>("idle_raw").fire_allowed &&
        h.bb->get<Decision>("idle_safe").free_fire && h.ctx->seq == 0,
        "standby blackboard records the actual autonomous command without advancing policy");
  check(h.ports->goal_count == goals && h.ports->cancel_count == cancels &&
        h.ports->goal == kGoalRunning,
        "dead-referee standby neither replaces nor cancels the current navigation");
  for (int progress : {0, 1, 2, 3, 5}) {
    h.ports->ref.game_progress = progress;
    standby.tickOnce();
    check(!h.ports->last_aim_fire && !h.ports->last_aim_free,
          "dead referee outside stage four must remain disarmed");
  }
  h.ports->ref.game_progress = 4;
  standby.tickOnce();
  check(h.ports->last_aim_fire, "stage four re-enables explicit dead-referee delegation");
  h.ports->ref.referee_alive = true;
  standby.tickOnce();
  check(!h.ports->last_aim_fire && !h.ports->last_aim_free,
        "other invalid snapshots with an alive referee do not enable firing");
  h.ports->ref.referee_alive.reset();
  standby.tickOnce();
  check(!h.ports->last_aim_fire && !h.ports->last_aim_free,
        "missing or source-blocked liveness is not an explicit dead report");
}

// The old navigation_tunnel_handoff case exercised NavAction/TunnelAction and
// tunnel lock state. B now owns the entire tunnel transaction, so those
// assertions no longer describe a decision-layer responsibility.

void invalid_wiring_is_rejected()
{
  Harness h;
  must_reject([&] {
    auto tree = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="M"><BuildMask obs="{missing}" mask="{permission}"/></BehaviorTree></root>)", h.bb);
    tree.tickOnce();
  }, "missing connected input must not silently use canonical observation defaults");
  h.bb->set("malformed", 17);
  must_reject([&] {
    auto tree = h.factory.createTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="W"><BuildMask obs="{malformed}" mask="{permission2}"/></BehaviorTree></root>)", h.bb);
    tree.tickOnce();
  }, "wrongly typed blackboard input must be rejected");
  check(h.ports->goal_count == 0 && !h.ports->last_aim_fire,
        "invalid wiring cannot issue actions");
}

void production_names_and_model()
{
  Harness h;
  register_application_nodes(h.factory, h.ctx, nullptr);
  h.factory.registerBehaviorTreeFromFile(SENTRY_MAIN_TREE_FILE);
  auto tree = h.factory.createTree("Main", h.bb);
  std::set<std::string> names;
  for (const auto& subtree : tree.subtrees)
    for (const auto& node : subtree->nodes)
    {
      check(names.insert(node->name()).second, "production node names must be unique");
      check(std::any_of(node->name().begin(), node->name().end(),
                        [](unsigned char c) { return c >= 0x80; }),
            "production node instances must have readable Chinese names");
    }
  const auto& manifests = h.factory.manifests();
  const auto& guard_ports = manifests.at("GuardDecision").ports;
  check(guard_ports.at("obs").type() == std::type_index(typeid(Observation)) &&
        guard_ports.at("mask").type() == std::type_index(typeid(Mask)) &&
        guard_ports.at("sense").type() == std::type_index(typeid(RuleSense)) &&
        guard_ports.at("raw").type() == std::type_index(typeid(Decision)) &&
        guard_ports.at("safe").direction() == BT::PortDirection::OUTPUT,
        "registered model must expose typed guard data dependencies");
  const auto& fallback_ports = manifests.at("FallbackDecision").ports;
  check(fallback_ports.at("sense").type() == std::type_index(typeid(RuleSense)) &&
        fallback_ports.count("obs") == 0 && fallback_ports.count("mask") == 0,
        "fallback interface must not admit the RL observation or action mask");
  check(manifests.count("PrepareDecision") == 0 && manifests.count("PickSupply") == 0 &&
        manifests.count("PickTaskPoint") == 0 && manifests.count("PickAim") == 0,
        "retired observation-based fallback leaves must not remain selectable in XML");
  for (const auto* executor : {"NavigateToTarget", "SubmitAimIntent", "BuySupply"})
    check(manifests.at(executor).ports.count("obs") == 0 &&
          manifests.at(executor).ports.count("mask") == 0,
          "executors must not expose RL observation or mask ports");
  check(manifests.at("NavigateToTarget").ports.at("safe").direction() == BT::PortDirection::INPUT &&
        manifests.at("SelectPhase").ports.at("obs").direction() == BT::PortDirection::INOUT,
        "registered model must mark shared frame updates as inout");
  const auto model = BT::writeTreeNodesModelXML(h.factory, false);
  check(model.find("TreeNodesModel") != std::string::npos &&
        model.find("GuardDecision") != std::string::npos &&
        model.find("input_port name=\"raw\"") != std::string::npos &&
        model.find("output_port name=\"safe\"") != std::string::npos &&
        model.find("inout_port name=\"obs\"") != std::string::npos,
        "editor metadata must include actual input, output and inout ports");
}
}  // namespace

int main()
{
  try
  {
    remapped_pipeline();
    remapped_guard();
    fallback_guard_ignores_rl_inputs();
    stateful_actions_read_current_ports();
    standby_writes_connected_output_ports();
    invalid_wiring_is_rejected();
    production_names_and_model();
    std::cout << "PASS: typed blackboard wiring, remapping, current-frame execution and production names/model\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
