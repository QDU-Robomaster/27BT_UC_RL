#include "sentry_decide/application.hpp"
#include "sentry_decide/ports_adapter.hpp"

#include <chrono>
#include <iostream>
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
    using Command = AimExecutor::Command;
    using Receipt = AimExecutor::Receipt;
    auto node = std::make_shared<rclcpp::Node>("aim_executor_test");
    auto context = std::make_shared<Context>();
    RosPortsConfig config;
    config.own_faction = 1;
    auto ports = std::make_shared<RosPorts>(node.get(), config);
    context->ports = ports;
    auto client = ports->aim_client();
    check(!client->submit(1, 101, true, false), "undiscovered C keeps intent pending");
    auto executor_c = std::make_shared<AimExecutor>();
    BT::BehaviorTreeFactory factory;
    register_nodes(factory, context);
    register_application_nodes(factory, context, ports->referee_client());
    // C 独立进程自驱接口子树：D 不再进程内托管 C，这里显式注册 C 节点并单独建树。
    register_aim_executor_nodes(factory, executor_c);
    factory.registerBehaviorTreeFromFile(SENTRY_MAIN_TREE_FILE);
    factory.registerBehaviorTreeFromFile(SENTRY_AIM_TREE_FILE);
    factory.registerBehaviorTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="AimProbe">
  <SubmitAimIntent safe="{safe}"/>
</BehaviorTree></root>)");
    auto host = std::make_shared<DecisionTreeHost>(factory, context, ports->referee_client());
    host->load("AimProbe");
    Decision safe;
    safe.source = kSrcRl;
    safe.target_type = 1; safe.target_id = 101; safe.fire_allowed = true;
    host->decision_blackboard()->set("safe", safe);
    context->tick_decision = [host] { return host->tick(); };
    auto app = factory.createTree("Main", host->root_blackboard());
    auto c_tree = factory.createTree("AimExecutorSubTree");

    std::vector<Command> intents, commands;
    std::vector<Receipt> results;
    std::vector<std::chrono::steady_clock::time_point> send_times;
    auto intent_sub = node->create_subscription<Command>("/aim_executor/intent", aim_qos(),
        [&](Command::ConstSharedPtr value) { intents.push_back(*value); });
    auto command_sub = node->create_subscription<Command>("/aim_executor/command", aim_qos(),
        [&](Command::ConstSharedPtr value) {
          commands.push_back(*value);
          send_times.push_back(std::chrono::steady_clock::now());
        });
    auto result_sub = node->create_subscription<Receipt>("/aim_executor/result", aim_qos(),
        [&](Receipt::ConstSharedPtr value) { results.push_back(*value); });
    auto receipt_pub = node->create_publisher<Receipt>("/aim_executor/receipt", aim_qos());
    auto intent_pub = node->create_publisher<Command>("/aim_executor/intent", aim_qos());
    auto result_pub = node->create_publisher<Receipt>("/aim_executor/result", aim_qos());
    rclcpp::executors::SingleThreadedExecutor ros;
    ros.add_node(node);
    ros.add_node(executor_c);
    auto pump = [&](int milliseconds, bool tick = true) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
      do {
        ros.spin_some();
        if (tick) {
          check(app.tickOnce() == BT::NodeStatus::RUNNING, "main never fails or completes");
          c_tree.tickOnce();  // C 接口子树独立推进（对齐独立 C 进程自驱）
        }
        std::this_thread::sleep_for(2ms);
      } while (std::chrono::steady_clock::now() < end);
    };
    pump(350, false);
    check(commands.empty() && results.empty(), "idle C emits no command or result");
    const auto configured_qos = aim_qos().get_rmw_qos_profile();
    check(configured_qos.history == RMW_QOS_POLICY_HISTORY_KEEP_LAST && configured_qos.depth == 10,
          "C configures KeepLast(10)");
    // DDS discovery exposes reliability/durability, but Fast DDS reports history/depth UNKNOWN.
    for (const auto* topic : {"/aim_executor/intent", "/aim_executor/command",
                             "/aim_executor/receipt", "/aim_executor/result"})
    {
      for (const auto& endpoint : node->get_publishers_info_by_topic(topic))
      {
        const auto qos = endpoint.qos_profile().get_rmw_qos_profile();
        check(qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE &&
                  qos.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE, "C publisher QoS contract");
      }
      for (const auto& endpoint : node->get_subscriptions_info_by_topic(topic))
      {
        const auto qos = endpoint.qos_profile().get_rmw_qos_profile();
        check(qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE &&
                  qos.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE, "C subscription QoS contract");
      }
    }
    pump(350);
    check(intents.size() == 1 && commands.size() >= 10, "one intent, independent 20 ms command retries");
    const auto first_id = intents.back().request_id;
    for (const auto& command : commands)
      check(command.request_id == first_id && command.target_type == 1 && command.target_id == 101 &&
                command.fire && !command.free_fire, "forward command fields unchanged");
    const auto average_ms = std::chrono::duration<double, std::milli>(
        send_times.back() - send_times.front()).count() / (send_times.size() - 1);
    check(average_ms >= 17 && average_ms < 30, "timer cadence remains about 20 ms with rapid BT ticks");
    check(results.empty(), "no receipt never generates a result");

    Receipt receipt;
    receipt.request_id = first_id + 100;
    receipt_pub->publish(receipt);
    auto previous = commands.size();
    pump(120);
    check(commands.size() > previous && results.empty(), "wrong request_id is ignored");
    previous = commands.size();
    app.haltTree();
    pump(160, false);
    check(commands.size() >= previous + 5, "C timer retries even when main tree is halted");

    host->load("AimProbe");
    host->decision_blackboard()->set("safe", safe);
    pump(120);
    check(intents.size() == 1 && commands.back().request_id == first_id,
          "Decision rebuild preserves pending command, deduplication and ID");
    receipt.request_id = first_id;
    receipt_pub->publish(receipt);
    pump(100);
    check(results.size() == 1 && results.back().request_id == first_id,
          "matching receipt reported once from independent subtree");
    check(client->result() && client->result()->request_id == first_id,
          "decision client receives correlated result");
    previous = commands.size();
    receipt_pub->publish(receipt);
    pump(80);
    check(commands.size() == previous && results.size() == 1,
          "duplicate receipt does not reopen completed command or repeat result");
    intent_pub->publish(intents.front());
    pump(80);
    check(commands.size() == previous && results.size() == 2 && results.back().request_id == first_id,
          "duplicate intent does not reopen completed command but replays result");

    // Each payload field changes the ID; same payload never creates another request.
    for (int field = 0; field < 4; ++field)
    {
      const auto old_id = intents.back().request_id;
      const auto previous_intents = intents.size();
      if (field == 0) safe.target_type = 2;
      if (field == 1) safe.target_id = 103;
      if (field == 2) safe.fire_allowed = false;
      if (field == 3) safe.free_fire = true;
      host->decision_blackboard()->set("safe", safe);
      pump(90);
      check(intents.size() == previous_intents + 1 &&
                intents.back().request_id > old_id && commands.back() == intents.back(),
            "any command payload change creates and forwards a new ID");
      check(!client->result(), "new command clears previous result");
      receipt.request_id = old_id;
      receipt_pub->publish(receipt);
      // Also test that an old result cannot complete the latest decision intent.
      result_pub->publish(receipt);
      previous = commands.size();
      pump(70);
      check(commands.size() > previous && !client->result(), "old receipt/result cannot finish new command");
    }
    const auto last_id = intents.back().request_id;
    receipt.request_id = last_id;
    receipt_pub->publish(receipt);
    // Receipt stops the node even before ReportAimReceipt gets another tick.
    pump(60, false);
    previous = commands.size();
    pump(80, false);
    check(commands.size() == previous, "receipt stops timer without tree ticks");
    pump(80);
    check(client->result() && client->result()->request_id == last_id, "new command result delivered");

    // Pure RL pause emits no replacement C command; independent C semantics stay unchanged.
    factory.registerBehaviorTreeFromText(R"(
<root BTCPP_format="4"><BehaviorTree ID="AimPause"><PausePolicy/></BehaviorTree></root>)");
    host->load("AimPause");
    const auto paused_intents = intents.size();
    pump(100);
    check(intents.size() == paused_intents, "policy pause does not replace C's acknowledged command");
    app.haltTree();
    host->halt();
    context->tick_decision = {};
    c_tree.haltTree();

    // 模拟 ros2 bag 提前订阅且存在短暂重传间隔：AimClient::republish_pending() 按 100 ms 幂等重发同一 request_id，收到 result 后停止。
    {
      check(client->submit(1, 104, true, false), "submit with active subscriber");
      const auto rep_id = client->current_request_id();
      pump(40, false);
      const auto before_intents = intents.size();
      std::this_thread::sleep_for(110ms);
      check(client->republish_pending(), "republish_pending re-emits unacknowledged command after 100 ms");
      pump(40, false);
      check(intents.size() == before_intents + 1 && intents.back().request_id == rep_id,
            "republished intent preserves request_id");
      Receipt done;
      done.request_id = rep_id;
      result_pub->publish(done);
      pump(40, false);
      std::this_thread::sleep_for(110ms);
      check(!client->republish_pending(), "acknowledged command stops republishing");
    }

    std::cout << "PASS: C topology/QoS, dedup/IDs, 20 ms retry, stale/duplicate receipts, results, rebuild and standby\n";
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
