#pragma once

#include "sentry_decide/bt_nodes.hpp"
#include "sentry_decide/aim_executor.hpp"
#include "sentry_decide/referee_client.hpp"

namespace sentry_decide
{
// 应用拥有根黑板、Context和A客户端；只替换子树实例，不替换这些长期对象。
class DecisionTreeHost
{
 public:
  DecisionTreeHost(BT::BehaviorTreeFactory& factory, std::shared_ptr<Context> context,
                   std::shared_ptr<RefereeClient> referee);
  void load(const std::string& tree_id);
  BT::NodeStatus tick();
  void halt();
  const BT::Blackboard::Ptr& root_blackboard() const { return root_; }
  const BT::Blackboard::Ptr& decision_blackboard() const { return local_; }
  std::uint64_t epoch() const { return epoch_; }

 private:
  BT::BehaviorTreeFactory& factory_;
  std::shared_ptr<Context> context_;
  std::shared_ptr<RefereeClient> referee_;
  BT::Blackboard::Ptr root_;
  BT::Blackboard::Ptr local_;
  std::optional<BT::Tree> tree_;
  std::uint64_t epoch_ = 0;
};

// 节点注册也用于编辑器模型生成；nullptr客户端只允许导出模型，不能执行。
void register_application_nodes(BT::BehaviorTreeFactory& factory,
                                std::shared_ptr<Context> context,
                                std::shared_ptr<RefereeClient> referee,
                                std::shared_ptr<AimExecutor> aim = nullptr);
}  // namespace sentry_decide
