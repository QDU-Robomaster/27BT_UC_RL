#include "sentry_decide/application.hpp"
#include "sentry_decide/referee_executor.hpp"

#include <chrono>
#include <iostream>
#include <set>
#include <stdexcept>
#include <thread>

using namespace sentry_decide;
using namespace std::chrono_literals;
namespace
{
void check(bool value, const char* description)
{
  if (!value) throw std::runtime_error(description);
}
}
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<rclcpp::Node>("application_lifecycle_test");
    auto executor_a = std::make_shared<RefereeExecutor>(rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("own_team", "red")}));
    auto client = std::make_shared<RefereeClient>(*node);
    auto context = std::make_shared<Context>();
    BT::BehaviorTreeFactory factory;
    register_nodes(factory, context);
    register_application_nodes(factory, context, client);
    factory.registerBehaviorTreeFromFile(SENTRY_MAIN_TREE_FILE);
    // The exact permanent production application surrounds a minimal decision
    // probe, so the test isolates lifecycle from tactical policy/physical IO.
    bool submit = false;
    std::optional<std::uint64_t> queued;
    factory.registerSimpleAction("DecisionProbe", [&](BT::TreeNode&) {
      if (submit)
      {
        RefereeClient::Intent intent;
        intent.operation = RefereeClient::Intent::REMOTE_AMMO;
        queued = client->enqueue(intent);
        submit = false;
      }
      return BT::NodeStatus::SUCCESS;
    });
    factory.registerBehaviorTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="Probe"><DecisionProbe/></BehaviorTree></root>)");
    auto host = std::make_shared<DecisionTreeHost>(factory, context, client);
    host->load("Probe");
    context->tick_decision = [host] { return host->tick(); };
    auto app = factory.createTree("Main", host->root_blackboard());
    auto root = host->root_blackboard();
    auto pub = node->create_publisher<rm2027_interfaces::msg::RefereeSummary>("/referee/summary", 1);
    std::vector<RefereeClient::Intent> intents;
    auto unique_intent_ids = [&]() {
      std::set<std::uint64_t> ids;
      for (const auto& intent : intents) ids.insert(intent.request_id);
      return ids;
    };
    std::vector<rm2027_interfaces::msg::SentryCommand> commands;
    auto intent_sub = node->create_subscription<RefereeClient::Intent>("/referee/intent", 10,
        [&](RefereeClient::Intent::ConstSharedPtr value) { intents.push_back(*value); });
    auto command_sub = node->create_subscription<rm2027_interfaces::msg::SentryCommand>("/ref_tx", 100,
        [&](rm2027_interfaces::msg::SentryCommand::ConstSharedPtr value) { commands.push_back(*value); });
    rclcpp::executors::SingleThreadedExecutor ros;
    ros.add_node(node);
    ros.add_node(executor_a);
    auto pump = [&](int milliseconds) {
      auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
      do {
        ros.spin_some();
        app.tickOnce();
        std::this_thread::sleep_for(2ms);
      } while (std::chrono::steady_clock::now() < end);
    };
    pump(200);  // Let the A interface finish idle; it must still tick later.
    rm2027_interfaces::msg::RefereeSummary summary;
    summary.game_progress = 4;
    summary.current_state = 3;
    summary.exchanged_bullet_times = 300;
    summary.exchanged_blood_times = 500;
    summary.remain_hp = 400;
    pub->publish(summary); pump(100);
    check(root->get<std::optional<RefereeClient::State>>("referee_state")->exchanged_bullet_times == 300,
          "permanent root receives A observations after initial idle");
    submit = true; pump(80);
    check(queued.has_value() && intents.size() == 1, "application subtree submits one new request");
    const auto old_id = *queued;
    check(commands.back().remote_buy_bullet_times == 301, "A uses latest baseline");
    const auto previous_commands = commands.size();
    // Pausing decision/application ticks does not pause A's independent timer.
    for (int i = 0; i < 40; ++i) { ros.spin_some(); std::this_thread::sleep_for(2ms); }
    check(commands.size() > previous_commands && commands.back().remote_buy_bullet_times == 301,
          "A keeps sending while decision tree is not ticking");

    context->plan.last_point = 7;
    context->plan.switch_count = 5;
    context->seq = 123;
    context->last_submitted_seq = 42;
    context->rl_valid = true;
    auto frame = host->decision_blackboard();
    Decision stale; stale.buy_ammo = true; stale.fire_allowed = true;
    frame->set("safe", stale);
    host->load("Probe");
    check(root == host->root_blackboard() && frame != host->decision_blackboard(),
          "only decision frame blackboard is replaced");
    check(host->decision_blackboard()->get<std::shared_ptr<Context>>("context") == context &&
              host->decision_blackboard()->get<std::uint64_t>("decision_epoch") == host->epoch(),
          "explicit parent remapping exposes permanent state without inheriting frame actions");
    check(context->plan.last_point == 7 && context->plan.switch_count == 5 && context->seq == 123 &&
              context->last_submitted_seq == 42, "match memory, seq and consumed RL sequence survive");
    check(!context->rl_valid && context->rl_min_seq == 123, "old inference invalidated");
    auto fresh = host->decision_blackboard()->get<Decision>("safe");
    check(!fresh.buy_ammo && !fresh.fire_allowed, "old actions are not inherited");
    check(client->busy() && !client->waiting(), "old submitted request survives but is not a new wait");
    submit = true; pump(50);
    {
      const auto ids = unique_intent_ids();
      check(!queued && ids.size() == 1 && ids.count(old_id) == 1,
            "new tree cannot duplicate an in-flight purchase");
    }
    summary.exchanged_bullet_times = 301;
    pub->publish(summary); pump(80);
    check(!client->busy() && client->results().empty(), "old result releases busy but never enters new epoch");
    check(root->get<std::vector<RefereeClient::Result>>("referee_results").empty(),
          "old result absent from permanent blackboard's new epoch view");
    submit = true; pump(80);
    {
      const auto ids = unique_intent_ids();
      check(queued && *queued > old_id && ids.size() == 2 && ids.count(*queued) == 1,
            "IDs keep increasing after rebuild");
    }
    check(commands.back().remote_buy_bullet_times == 302, "new request observes completed old purchase");
    pump(1150);
    check(client->results().size() == 1 && client->results()[0].status == RefereeClient::Result::FAILED,
          "A timeout reported through nonblocking wait");
    check(root->get<std::vector<RefereeClient::Result>>("referee_results").size() == 1,
          "terminal failure visible in public blackboard");
    host->load("Probe");
    auto unsent = client->enqueue(RefereeClient::Intent{}.set__operation(RefereeClient::Intent::REMOTE_HP));
    check(unsent.has_value(), "local unsent intent queued");
    host->load("Probe");
    check(!client->busy(), "old unsent intent discarded on replacement");
    const auto epoch = host->epoch();
    // Tunnel lock state moved into the permanent B executor; decision rebuild no
    // longer has a tunnel-lock refusal path. The following bad-tree load still
    // checks replacement atomicity and epoch preservation.
    bool refused = false;
    try { host->load("MissingTree"); } catch (const std::exception&) { refused = true; }
    check(refused && host->epoch() == epoch, "bad replacement leaves current tree and epoch intact");
    summary.game_progress = 5;
    pub->publish(summary); pump(100);
    check(!client->busy() && !client->waiting() && client->results().empty(),
          "match end clears client slots and old results");
    check(!client->enqueue(RefereeClient::Intent{}.set__operation(RefereeClient::Intent::REMOTE_HP)),
          "postmatch client rejects new tasks");
    summary.game_progress = 4;
    summary.exchanged_bullet_times = 0;
    summary.exchanged_blood_times = 0;
    pub->publish(summary); pump(100);
    check(client->enqueue(RefereeClient::Intent{}.set__operation(RefereeClient::Intent::REMOTE_HP)).has_value(),
          "new match accepts fresh requests");
    app.haltTree(); host->halt(); context->tick_decision = {};
    std::cout << "PASS: permanent application/A, isolated decision rebuild, no duplicate purchase, epoch results, fresh frame and retained match memory\n";
  }
  catch (const std::exception& error)
  {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
