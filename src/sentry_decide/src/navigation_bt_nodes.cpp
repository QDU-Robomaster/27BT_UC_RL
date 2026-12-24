// B 的行为树节点。全部很薄：状态存在 NavContext 里，顺序由树决定。
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/condition_node.h>
#include <behaviortree_cpp/bt_factory.h>

#include <cmath>
#include <cstdio>

#include "sentry_decide/navigation_executor.hpp"

namespace sentry_decide
{
namespace nav
{
namespace
{
using Status = BT::NodeStatus;

// 读取输入并刷新派生状态：操作手去重、脱战计时、区域记账、阶段。
class ReadNavInputs : public BT::SyncActionNode
{
 public:
  ReadNavInputs(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    const auto& in = c.in;

    if (c.goal_pending) c.decision_active = true;
    // 对侧对正点展开和ROTOR确认后，立即采用洞中最后一个人工点。
    if (!c.ex.tunnel.active && c.op.pending)
    {
      const auto target = *c.op.pending;
      operator_assign(c.op, target);
    }

    // 操作手新坐标：洞中只暂存，洞外直接建立/替换人工任务。
    if (in.referee_alive && !in.has_operator)
    {
      operator_clear_last(c.op);
    }
    if (in.has_operator &&
        operator_is_new(c.op, in.referee_alive, in.operator_field.x, in.operator_field.y))
    {
      if (c.ex.tunnel.active && c.ex.tunnel.entry_arrived)
        c.op.pending = in.operator_field;
      else
        operator_assign(c.op, in.operator_field);
    }

    // 区域记账：到达入口进入过洞后冻结，与 phase=2 及 D 侧冻结时机一致，避免洞内判区中途翻面。
    if (!(c.ex.tunnel.active && c.ex.tunnel.entry_arrived) && in.pose_valid)
    {
      const int r = c.regions.classify(in.pose_field, c.own_faction);
      if (r >= 0) c.current_region = r;
    }
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

class ObserveOperator : public BT::SyncActionNode
{
 public:
  ObserveOperator(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    operator_observe(ctx_->op, ctx_->in.referee_alive && ctx_->in.out_of_combat, ctx_->in.now_s);
    return Status::SUCCESS;
  }
 private:
  std::shared_ptr<NavContext> ctx_;
};

class IsMatchRunning : public BT::ConditionNode
{
 public:
  IsMatchRunning(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return ctx_->in.match_running ? Status::SUCCESS : Status::FAILURE;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

class HasOperatorTask : public BT::ConditionNode
{
 public:
  HasOperatorTask(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return ctx_->op.active ? Status::SUCCESS : Status::FAILURE;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 到点后连续脱战满 10 秒才释放控制权。
class OperatorClearDue : public BT::ConditionNode
{
 public:
  OperatorClearDue(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return operator_clear_due(ctx_->op, ctx_->in.now_s, 10.0) ? Status::SUCCESS : Status::FAILURE;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 释放人工任务；洞中攒下的最新坐标立刻转为新任务。
class ConsumeOperator : public BT::SyncActionNode
{
 public:
  ConsumeOperator(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    const auto pending = c.op.pending;
    operator_release(c.op);
    if (pending) operator_assign(c.op, *pending);
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 选择操作手目标：坐标直接作为目的地，区域按同一套判区算。
class SelectOperatorTarget : public BT::SyncActionNode
{
 public:
  SelectOperatorTarget(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    auto& ex = c.ex;
    const Vec2 t = c.op.target;
    const int region = c.regions.classify(t, c.own_faction);
    if (ex.operator_target && ex.have_target && ex.target_field.x == t.x && ex.target_field.y == t.y)
    {
      // 人已经把车带到点上：记下来，脱战计时才从这里开始。
      if (ex.arrived) c.op.arrived = true;
      return Status::SUCCESS;  // 已指向同一点，保持
    }
    // 决策请求保留，人工任务释放后重新执行最新请求。
    if (c.decision_active) c.goal_pending = true;
    if (ex.nav_sent || ex.tunnel.active) c.io->cancel_navigation();
    ex.tunnel = {};
    ex.have_target = true;
    ex.operator_target = true;
    ex.target_point = -1;
    ex.target_field = t;
    ex.target_region = region;
    ex.route.clear();
    ex.route_index = 0;
    // 操作手点没有点表 ID，当前段就是这串坐标本身。
    ex.stage_point = -1;
    ex.stage_field = t;
    ex.stage_region = region;
    ex.arrived = false;
    ex.nav_sent = false;
    ex.purpose = 0;
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 选择决策目标：接受新提交、沿途经点推进、到达最终点后结束这次 action。
class SelectDecisionTarget : public BT::SyncActionNode
{
 public:
  SelectDecisionTarget(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    auto& ex = c.ex;

    // 洞中收到的新目标只暂存：当前洞必须走到对侧对正点并展开和ROTOR确认后才换。
    if (c.goal_pending && ex.tunnel.active && ex.tunnel.entry_arrived)
    {
      c.goal_pending = false;
      c.held = true;
      c.held_point = c.goal_point;
      c.held_route = c.goal_route;
    }
    // 出洞后才把暂存目标提升为当前目标。
    if (!ex.tunnel.active && c.held)
    {
      c.held = false;
      if (!c.goal_pending)
      {
        c.goal_pending = true;
        c.goal_point = c.held_point;
        c.goal_route = c.held_route;
      }
    }
    // 锁定当前洞时，选择节点只能放行既有过洞子树。
    if (ex.tunnel.active && ex.tunnel.entry_arrived) return Status::SUCCESS;
    if (!c.decision_active)
    {
      if (ex.have_target)
      {
        c.io->cancel_navigation();
        ex = {};
      }
      return Status::FAILURE;
    }

    // 1) 新提交：换目标。同一目标同一条路线且已到达，直接算完成。
    if (c.goal_pending)
    {
      c.goal_pending = false;
      const PointDef* p = find_point_def(c.cfg, c.goal_point);
      if (p == nullptr) return Status::FAILURE;  // 接受阶段已拦；这里防御
      const bool same = ex.have_target && !ex.operator_target &&
                        ex.target_point == c.goal_point && ex.route == c.goal_route;
      if (same && ex.arrived && ex.route_index >= ex.route.size())
      {
        c.decision_active = false;
        if (c.finish_goal) c.finish_goal();
        ex.have_target = false;
        ex.arrived = false;
        ex.nav_sent = false;
        ex.purpose = 0;
        return Status::FAILURE;
      }
      if (!same)
      {
        if (ex.nav_sent || ex.tunnel.active) c.io->cancel_navigation();
        ex.have_target = true;
        ex.operator_target = false;
        ex.target_point = c.goal_point;
        ex.target_field = p->pos;
        ex.target_region = p->region;
        ex.route = c.goal_route;
        ex.route_index = 0;
        ex.stage_point = -1;
        ex.arrived = false;
        ex.nav_sent = false;
        ex.purpose = 0;
        ex.tunnel = {};
      }
    }

    if (!ex.have_target || ex.operator_target) return Status::FAILURE;

    // 2) 当前段：先走途经点，最后才走最终点。每一段本质都是一次导航目标。
    const int stage =
        ex.route_index < ex.route.size() ? ex.route[ex.route_index] : ex.target_point;
    if (stage != ex.stage_point)
    {
      const PointDef* p = find_point_def(c.cfg, stage);
      if (p == nullptr) return Status::FAILURE;
      if (ex.nav_sent) c.io->cancel_navigation();
      ex.stage_point = stage;
      ex.stage_field = p->pos;
      ex.stage_region = p->region;
      ex.arrived = false;
      ex.nav_sent = false;
      ex.purpose = 0;
    }

    // 3) 到达当前段：还有途经点就推进，否则结束整次调用。
    if (ex.arrived)
    {
      if (ex.route_index < ex.route.size())
      {
        ++ex.route_index;
        ex.stage_point = -1;  // 连续相同 ID 也作为下一段处理
        ex.arrived = false;
        ex.nav_sent = false;
        ex.purpose = 0;
        const int next = ex.route_index < ex.route.size() ? ex.route[ex.route_index] : ex.target_point;
        const auto* p = find_point_def(c.cfg, next);
        if (!p) return Status::FAILURE;
        ex.stage_point = next;
        ex.stage_field = p->pos;
        ex.stage_region = p->region;
        return Status::SUCCESS;
      }
      c.decision_active = false;
      if (c.finish_goal) c.finish_goal();
      ex.have_target = false;
      ex.arrived = false;
      ex.nav_sent = false;
      ex.purpose = 0;
      return Status::FAILURE;
    }
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

class NeedsTunnelNode : public BT::ConditionNode
{
 public:
  NeedsTunnelNode(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return needs_tunnel(*ctx_) ? Status::SUCCESS : Status::FAILURE;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

class NoTunnelNeeded : public BT::ConditionNode
{
 public:
  NoTunnelNeeded(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return needs_tunnel(*ctx_) ? Status::FAILURE : Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

class HasTarget : public BT::ConditionNode
{
 public:
  HasTarget(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return ctx_->ex.have_target ? Status::SUCCESS : Status::FAILURE;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 准备过洞：算路线、定入口出口。入口取绑定当前区域的那个对正点。
class PrepareTunnel : public BT::SyncActionNode
{
 public:
  PrepareTunnel(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    auto& ex = c.ex;
    auto& t = ex.tunnel;
    const int stage_region = ex.stage_region >= 0 ? ex.stage_region : ex.target_region;
    if (t.active)
    {
      if (!t.entry_arrived && stage_region >= 0 && c.current_region == stage_region)
      {
        c.io->cancel_navigation();
        t = {};
        ex.nav_sent = false;
        ex.purpose = 0;
        return Status::FAILURE;
      }
      return Status::SUCCESS;
    }
    if (!ex.have_target || stage_region < 0) return Status::FAILURE;

    if (!c.in.pose_valid) return Status::FAILURE;
    const int id = select_next_tunnel(c.cfg, c.current_region, stage_region, c.in.pose_field);
    if (id < 0 || id >= static_cast<int>(c.cfg.tunnels.size())) return Status::FAILURE;
    const auto& def = c.cfg.tunnels[id];

    int side = -1;
    if (def.align_region[0] == c.current_region) side = 0;
    else if (def.align_region[1] == c.current_region) side = 1;
    if (side < 0) return Status::FAILURE;

    t = {};
    t.active = true;
    t.tunnel = id;
    t.entry_side = side;
    t.entry = def.align[side];
    t.exit = def.align[1 - side];
    t.exit_region = def.align_region[1 - side];
    ex.nav_sent = false;
    ex.purpose = 0;
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 导航到入口对正点。
class NavigateEntry : public BT::StatefulActionNode
{
 public:
  NavigateEntry(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { return step(); }
  Status onRunning() override { return step(); }
  void onHalted() override {}

 private:
  // 换目标会把 nav_sent 清掉：无论节点自己是不是还在 RUNNING，都按"没下发过"重发一次，
  // 否则旧 Goal 的运行状态会让它一直等一个已经不存在的目标。
  Status step()
  {
    auto& c = *ctx_;
    auto& t = c.ex.tunnel;
    if (!t.active) return Status::RUNNING;
    if (t.entry_arrived) return Status::SUCCESS;
    if (c.ex.purpose != 2 || !c.ex.nav_sent)
    {
      ctx_->io->submit_to_pose(t.entry);
      c.ex.purpose = 2;
      c.ex.nav_sent = true;
      return Status::RUNNING;
    }
    if (ctx_->io->nav_state() == kGoalSuccess)
    {
      t.entry_arrived = true;
      return Status::SUCCESS;
    }
    return Status::RUNNING;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

class Folded : public BT::ConditionNode
{
 public:
  Folded(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return ctx_->in.fold == kFoldFolded ? Status::SUCCESS : Status::FAILURE;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

class Unfolded : public BT::ConditionNode
{
 public:
  Unfolded(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    return ctx_->in.fold == kFoldUnfolded ? Status::SUCCESS : Status::FAILURE;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 使用最近一次电控反馈。未达目标时每 tick 发送，确认后停止。
class SetChassisMode : public BT::StatefulActionNode
{
 public:
  SetChassisMode(const std::string& n, const BT::NodeConfig& c,
                 std::shared_ptr<NavContext> ctx, uint8_t mode)
      : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)), mode_(mode) {}
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { return step(); }
  Status onRunning() override { return step(); }
  void onHalted() override {}

 private:
  Status step()
  {
    if (ctx_->in.chassis_mode == mode_) return Status::SUCCESS;
    ctx_->io->chassis_mode_set(mode_);
    return Status::RUNNING;
  }
  std::shared_ptr<NavContext> ctx_;
  uint8_t mode_;
};

class SetFollow : public SetChassisMode
{
 public:
  SetFollow(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : SetChassisMode(n, c, std::move(ctx), kChassisFollow) {}
};

class SetRotor : public SetChassisMode
{
 public:
  SetRotor(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : SetChassisMode(n, c, std::move(ctx), kChassisRotor) {}
};

// 折叠/展开均持续发送到目标状态确认，没有等待时限。
class RequestFold : public BT::StatefulActionNode
{
 public:
  RequestFold(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { return step(); }
  Status onRunning() override { return step(); }
  void onHalted() override {}

 private:
  Status step()
  {
    if (ctx_->in.fold == kFoldFolded) return Status::SUCCESS;
    ctx_->io->fold_set(true);
    return Status::RUNNING;
  }
  std::shared_ptr<NavContext> ctx_;
};

class RequestUnfold : public BT::StatefulActionNode
{
 public:
  RequestUnfold(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { return step(); }
  Status onRunning() override { return step(); }
  void onHalted() override {}

 private:
  Status step()
  {
    if (ctx_->in.fold == kFoldUnfolded) return Status::SUCCESS;
    ctx_->io->fold_set(false);
    return Status::RUNNING;
  }
  std::shared_ptr<NavContext> ctx_;
};

// 穿洞：只提交出侧对正点（兼容 easynav_nav2_bridge，不再下发洞中心）。
class TraverseTunnel : public BT::StatefulActionNode
{
 public:
  TraverseTunnel(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { return step(); }
  Status onRunning() override { return step(); }
  void onHalted() override {}

 private:
  Status step()
  {
    auto& c = *ctx_;
    auto& t = c.ex.tunnel;
    if (!t.active) return Status::RUNNING;
    if (t.exit_reached) return Status::SUCCESS;
    if (c.ex.purpose != 3 || !c.ex.nav_sent)
    {
      ctx_->io->submit_to_pose(t.exit);
      c.ex.purpose = 3;
      c.ex.nav_sent = true;
      t.crossing_started = true;
      return Status::RUNNING;
    }
    if (ctx_->io->nav_state() == kGoalSuccess)
    {
      t.exit_reached = true;
      return Status::SUCCESS;
    }
    return Status::RUNNING;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 展开和ROTOR确认后完成本次过洞：区域切到出口侧。
class CompleteTunnel : public BT::SyncActionNode
{
 public:
  CompleteTunnel(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    if (c.ex.tunnel.exit_region >= 0) c.current_region = c.ex.tunnel.exit_region;
    c.ex.tunnel = {};
    c.ex.purpose = 0;
    c.ex.nav_sent = false;
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 普通导航到当前段目标。
class NavigateToPoint : public BT::StatefulActionNode
{
 public:
  NavigateToPoint(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { return step(); }
  Status onRunning() override { return step(); }
  void onHalted() override {}

 private:
  Status step()
  {
    auto& c = *ctx_;
    if (!c.ex.have_target) return Status::FAILURE;
    // 换了目标或换到下一段，nav_sent 已被清掉 → 重发；否则等当前 Goal 的结果。
    if (c.ex.purpose != 1 || !c.ex.nav_sent)
    {
      ctx_->io->submit_to_pose(c.ex.stage_field);
      c.ex.purpose = 1;
      c.ex.nav_sent = true;
      c.ex.arrived = false;
      return Status::RUNNING;
    }
    if (c.ex.arrived) return Status::SUCCESS;
    if (ctx_->io->nav_state() == kGoalSuccess)
    {
      c.ex.arrived = true;
      if (c.ex.operator_target) c.op.arrived = true;
      return Status::SUCCESS;
    }
    return Status::RUNNING;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 无目标时兜底取消；有目标但因缺少定位等条件暂无法执行时保留目标等待。
class HoldPending : public BT::SyncActionNode
{
 public:
  HoldPending(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    if (!c.ex.have_target)
    {
      if (c.ex.nav_sent || c.ex.tunnel.active)
      {
        ctx_->io->cancel_navigation();
        c.ex = {};
      }
      return Status::SUCCESS;
    }
    if (c.ex.nav_sent)
    {
      ctx_->io->cancel_navigation();
      c.ex.nav_sent = false;
      c.ex.purpose = 0;
    }
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

// 不在比赛或无法继续：取消自己的导航，B 不发速度。
class Standby : public BT::SyncActionNode
{
 public:
  Standby(const std::string& n, const BT::NodeConfig& c, std::shared_ptr<NavContext> ctx)
      : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() { return {}; }
  Status tick() override
  {
    auto& c = *ctx_;
    if (c.ex.nav_sent || c.ex.tunnel.active || c.ex.have_target)
    {
      ctx_->io->cancel_navigation();
      c.ex = {};
    }
    return Status::SUCCESS;
  }

 private:
  std::shared_ptr<NavContext> ctx_;
};

}  // namespace

void register_navigation_nodes(BT::BehaviorTreeFactory& factory, std::shared_ptr<NavContext> ctx)
{
  factory.registerNodeType<ReadNavInputs>("ReadNavInputs", ctx);
  factory.registerNodeType<ObserveOperator>("ObserveOperator", ctx);
  factory.registerNodeType<IsMatchRunning>("IsMatchRunning", ctx);
  factory.registerNodeType<HasOperatorTask>("HasOperatorTask", ctx);
  factory.registerNodeType<OperatorClearDue>("OperatorClearDue", ctx);
  factory.registerNodeType<ConsumeOperator>("ConsumeOperator", ctx);
  factory.registerNodeType<SelectOperatorTarget>("SelectOperatorTarget", ctx);
  factory.registerNodeType<SelectDecisionTarget>("SelectDecisionTarget", ctx);
  factory.registerNodeType<NeedsTunnelNode>("NeedsTunnel", ctx);
  factory.registerNodeType<NoTunnelNeeded>("NoTunnelNeeded", ctx);
  factory.registerNodeType<HasTarget>("HasTarget", ctx);
  factory.registerNodeType<PrepareTunnel>("PrepareTunnel", ctx);
  factory.registerNodeType<NavigateEntry>("NavigateEntry", ctx);
  factory.registerNodeType<Folded>("Folded", ctx);
  factory.registerNodeType<Unfolded>("Unfolded", ctx);
  factory.registerNodeType<SetFollow>("SetFollow", ctx);
  factory.registerNodeType<SetRotor>("SetRotor", ctx);
  factory.registerNodeType<RequestFold>("RequestFold", ctx);
  factory.registerNodeType<RequestUnfold>("RequestUnfold", ctx);
  factory.registerNodeType<TraverseTunnel>("TraverseTunnel", ctx);
  factory.registerNodeType<CompleteTunnel>("CompleteTunnel", ctx);
  factory.registerNodeType<NavigateToPoint>("NavigateToPoint", ctx);
  factory.registerNodeType<HoldPending>("HoldPending", ctx);
  factory.registerNodeType<Standby>("Standby", ctx);
}

}  // namespace nav
}  // namespace sentry_decide
