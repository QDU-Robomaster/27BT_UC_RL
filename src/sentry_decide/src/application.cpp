#include "sentry_decide/application.hpp"

#include <stdexcept>

namespace sentry_decide
{
DecisionTreeHost::DecisionTreeHost(BT::BehaviorTreeFactory& factory,
                                 std::shared_ptr<Context> context,
                                 std::shared_ptr<RefereeClient> referee)
    : factory_(factory), context_(std::move(context)), referee_(std::move(referee)),
      root_(BT::Blackboard::create())
{
  root_->set("context", context_);
  root_->set("decision_epoch", epoch_);
  root_->set("referee_state", std::optional<RefereeClient::State>{});
  root_->set("referee_results", std::vector<RefereeClient::Result>{});
}

void DecisionTreeHost::load(const std::string& tree_id)
{
  // 导航与过洞由常驻的 B 持有，重建决策树不影响 B 正在执行的导航或过洞，因此不再拒绝洞中重建。
  auto local = create_blackboard(root_);
  for (const auto* key : {"context", "decision_epoch", "referee_state", "referee_results"})
    local->addSubtreeRemapping(key, key);
  auto replacement = factory_.createTree(tree_id, local);  // 失败则保留当前实例。
  if (tree_) tree_->haltTree();
  if (tree_) ++epoch_;
  referee_->begin_epoch(epoch_);
  // 旧推理输出不可直接作为新树动作；保留序号与长期比赛/计划记忆。
  {
    std::lock_guard<std::mutex> lock(context_->rl_mtx);
    context_->rl_valid = false;
    context_->rl = Decision{};
    context_->rl_checked = false;
    context_->rl_good_samples = 0;
    context_->rl_recovering = true;
    context_->rl_reject_streak = 0;
    context_->rl_trust_until = 0.0;
    context_->rl_reason = "decision_tree_rebuilt";
    context_->rl_min_seq = context_->seq;
  }
  root_->set("decision_epoch", epoch_);
  root_->set("referee_results", std::vector<RefereeClient::Result>{});
  local_ = std::move(local);
  tree_ = std::move(replacement);
}

BT::NodeStatus DecisionTreeHost::tick()
{
  if (!tree_) throw std::logic_error("decision tree has not been loaded");
  tree_->tickOnce();
  return BT::NodeStatus::RUNNING;
}

void DecisionTreeHost::halt()
{
  if (tree_) tree_->haltTree();
}

namespace
{
class TickDecisionSubTree : public BT::StatefulActionNode
{
 public:
  TickDecisionSubTree(const std::string& name, const BT::NodeConfig& config,
                     std::shared_ptr<Context> context)
      : BT::StatefulActionNode(name, config), context_(std::move(context)) {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus onStart() override { return advance(); }
  BT::NodeStatus onRunning() override { return advance(); }
  void onHalted() override
  {
    if (context_->halt_decision) context_->halt_decision();
  }
 private:
  BT::NodeStatus advance()
  {
    if (!context_->tick_decision) throw std::logic_error("decision host missing");
    return context_->tick_decision();
  }
  std::shared_ptr<Context> context_;
};

class WaitRefereeResult : public BT::StatefulActionNode
{
 public:
  WaitRefereeResult(const std::string& name, const BT::NodeConfig& config,
                    std::shared_ptr<RefereeClient> client)
      : BT::StatefulActionNode(name, config), client_(std::move(client)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<std::vector<RefereeClient::Result>>(
        "results", "{referee_results}", "本代请求的终态，按request_id关联")};
  }
  BT::NodeStatus onStart() override { return poll(); }
  BT::NodeStatus onRunning() override { return poll(); }
  void onHalted() override {}  // 不取消A在途请求，也不销毁客户端。
 private:
  BT::NodeStatus poll()
  {
    if (!client_) throw std::logic_error("A client missing");
    const auto results = client_->results();
    setOutput("results", results);
    if (client_->waiting()) return BT::NodeStatus::RUNNING;
    for (const auto& result : results)
      if (result.status == RefereeClient::Result::FAILED) return BT::NodeStatus::FAILURE;
    return BT::NodeStatus::SUCCESS;
  }
  std::shared_ptr<RefereeClient> client_;
};
}

void register_application_nodes(BT::BehaviorTreeFactory& factory,
                                std::shared_ptr<Context> context,
                                std::shared_ptr<RefereeClient> referee,
                                std::shared_ptr<AimExecutor> aim)
{
  register_aim_executor_nodes(factory, std::move(aim));
  factory.registerNodeType<TickDecisionSubTree>("TickDecisionSubTree", context);
  factory.registerSimpleAction("ReadRefereeState", [referee](BT::TreeNode& node) {
    if (!referee) throw std::logic_error("A client missing");
    node.setOutput("state", referee->state());
    return BT::NodeStatus::SUCCESS;
  }, {BT::OutputPort<std::optional<RefereeClient::State>>(
          "state", "{referee_state}", "A最新业务观测；未收到为nullopt")});
  factory.registerSimpleAction("SubmitRefereeIntent", [referee](BT::TreeNode&) {
    if (!referee) throw std::logic_error("A client missing");
    referee->submit_pending();
    return BT::NodeStatus::SUCCESS;
  });
  factory.registerNodeType<WaitRefereeResult>("WaitRefereeResult", referee);
}
}  // namespace sentry_decide
