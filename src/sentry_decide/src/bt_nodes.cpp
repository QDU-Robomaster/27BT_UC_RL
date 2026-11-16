// 行为树节点实现
// 每帧数据走强类型黑板端口；Context保存配置、计划和有锁的RL缓存。
// 执行节点保留各自的导航、过洞和购买冷却状态。
#include "sentry_decide/bt_nodes.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace sentry_decide
{
namespace  // 匿名命名空间：下面这些节点实现只在本文件内可见
{

// BT — BehaviorTree，行为树；NodeStatus 是节点每 tick 返回的状态。
using BT::NodeStatus;
// 输入缺失或类型错误即抛出异常，由主节点统一停止动作；不回退到隐式Context数据。
template <typename T>
T input(BT::TreeNode& node, const char* port)
{
  auto value = node.getInput<T>(port);
  if (!value) throw BT::RuntimeError(node.name(), " input [", port, "]: ", value.error());
  return value.value();
}

template <typename T>
void output(BT::TreeNode& node, const char* port, const T& value)
{
  auto result = node.setOutput(port, value);
  if (!result) throw BT::RuntimeError(node.name(), " output [", port, "]: ", result.error());
}

// ------------------------------------------------------------ 导航动作
// NavigateToTarget：把决策选中的目标点 ID 提交给 B（NavigationExecutor）。
// 决策只给点 ID；坐标、判区、过洞、折叠、操作手接管都由 B 处理，这里不发任何速度或停车指令。
// 到达该点返回 SUCCESS，其余全部 RUNNING；B 只有成功和取消两种终态，没有失败分支。
// 本节点被 halt（含决策树重建）时不取消 B 的目标：物理执行进度归 B，不随决策树重建丢失。
class NavigateToTarget : public BT::StatefulActionNode
{
public:
  NavigateToTarget(const std::string& name, const BT::NodeConfig& config,
                   std::shared_ptr<Context> ctx)
    : BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
  {
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Decision>("safe", "{safe}", "过滤后的执行决策")};
  }

private:
  NodeStatus onStart() override { return step(); }
  NodeStatus onRunning() override { return step(); }
  void onHalted() override {}

  NodeStatus step()
  {
    const auto safe = input<Decision>(*this, "safe");
    if (safe.target_point < 0)
    {
      ctx_->ports->nav_clear();  // 决策不再要求导航：取消自己提交的目标，不发停车
      return NodeStatus::RUNNING;
    }
    ctx_->ports->nav_submit(safe.target_point, {});  // 同一目标重复提交是空操作
    return ctx_->ports->nav_state() == kGoalSuccess ? NodeStatus::SUCCESS : NodeStatus::RUNNING;
  }

  std::shared_ptr<Context> ctx_;
};

// ------------------------------------------------------------ 攻击动作
// AimAction：把决策里的开火意图转发给自瞄，自己不负责瞄准。
// 有状态动作：onStart/onRunning 都只是把最新意图重发一次。
class AimAction : public BT::StatefulActionNode
{
public:
  // 构造：绑定节点名、BT 配置和共享上下文。
  // 参数 name — 节点实例名，由行为树 XML 指定。
  // 参数 config — BT 的端口/黑板映射配置。
  // 参数 ctx — 共享上下文。
  // 副作用：把 ctx 存进成员 ctx_。
  AimAction(const std::string& name, const BT::NodeConfig& config,
            std::shared_ptr<Context> ctx)
    : BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
  {
  }
  // 声明本节点使用的强类型黑板端口。
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Decision>("safe", "{safe}", "过滤后的攻击许可")};
  }

private:
  // 节点首次进入：发一次意图，然后保持 RUNNING。
  // 返回：恒为 RUNNING（开火是持续行为，由上层 halt 结束）。
  // 副作用：调用 step()，进而下发自瞄意图。
  NodeStatus onStart() override
  {
    step();
    return NodeStatus::RUNNING;
  }
  // 每个 tick 重发一次意图（自瞄侧按最新值执行）。
  // 返回：恒为 RUNNING。
  // 副作用：调用 step()。
  NodeStatus onRunning() override
  {
    step();
    return NodeStatus::RUNNING;
  }
  // 被 halt 时清空自瞄意图：不打目标、不开火、不自由开火。
  // 副作用：调用 aim_set(0, 0, false, false)。
  void onHalted() override { ctx_->ports->aim_set(0, 0, false, false); }

  // 把当前决策里的开火意图下发给自瞄。
  // 参数：无（数据取自 safe）。
  // 返回：无。
  // 副作用：调用 aim_set(target_type, target_id, fire_allowed, free_fire)。
  void step()
  {
    const Decision d = input<Decision>(*this, "safe");  // Guard 过滤后的最终决策
    // 只发意图：打谁、能不能开火、允不允许自选目标。
    // 瞄准/跟踪/开火时序都在自瞄内部完成。
    ctx_->ports->aim_set(d.target_type, d.target_id, d.fire_allowed, d.free_fire);
  }

  std::shared_ptr<Context> ctx_;  // 共享上下文
};

// ------------------------------------------------------------ 买弹 / 买血
// 决策层给标志就下单；两类各带冷却，避免每 tick 重复买
// PrepareRefereeIntent：按决策标志排入A客户端，节拍保留在长期Context。
// 同步动作：一个 tick 内完成，恒返回 SUCCESS。
class BuySupply : public BT::SyncActionNode
{
public:
  // 构造：绑定节点名、BT 配置和共享上下文。
  // 参数 name — 节点实例名，由行为树 XML 指定。
  // 参数 config — BT 的端口/黑板映射配置。
  // 参数 ctx — 共享上下文。
  // 副作用：把 ctx 存进成员 ctx_。
  BuySupply(const std::string& name, const BT::NodeConfig& config, std::shared_ptr<Context> ctx)
    : BT::SyncActionNode(name, config), ctx_(std::move(ctx))
  {
  }
  // 声明本节点使用的强类型黑板端口。
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Decision>("safe", "{safe}", "过滤后的采购请求")};
  }

private:
  // 每个 tick 检查买弹/买血请求，沿用现有决策10秒采购节拍。
  // 参数：无（读 safe.buy_ammo / buy_hp 与 ctx_->cfg 的购买参数）。
  // 返回：恒为 SUCCESS（买不成也不阻塞行为树）。
  // 副作用：意图成功入队后更新Context节拍；兑换成功由A结果确认。
  BT::NodeStatus tick() override
  {
    const auto safe = input<Decision>(*this, "safe");
    const double now = ctx_->ports->now_s();  // 单调秒
    if (safe.buy_ammo && now - ctx_->last_ammo_request_s >= kCooldownS)
    {
      if (ctx_->ports->buy_ammo(ctx_->cfg.ammo_buy_rounds)) ctx_->last_ammo_request_s = now;
    }
    if (safe.buy_hp && now - ctx_->last_hp_request_s >= kCooldownS)
    {
      if (ctx_->ports->buy_hp(ctx_->cfg.hp_buy_amount)) ctx_->last_hp_request_s = now;
    }
    return BT::NodeStatus::SUCCESS;
  }

  std::shared_ptr<Context> ctx_;   // 共享上下文
  static constexpr double kCooldownS = 10.0;  // 两类购买的共同冷却，单位 s
};

// ------------------------------------------------------------ 待机
// Standby：待机节点，清空决策输出与自瞄意图。不取消导航、不发速度：物理执行归 B，B 自己按比赛状态待机。
// 有状态动作：只要还在 RUNNING 就每 tick 重复执行 stop()。
class Standby : public BT::StatefulActionNode
{
public:
  // 构造：绑定节点名、BT 配置和共享上下文。
  // 参数 name — 节点实例名，由行为树 XML 指定。
  // 参数 config — BT 的端口/黑板映射配置。
  // 参数 ctx — 共享上下文。
  // 副作用：把 ctx 存进成员 ctx_。
  Standby(const std::string& name, const BT::NodeConfig& config,
          std::shared_ptr<Context> ctx)
    : BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
  {
  }
  // 声明本节点使用的强类型黑板端口。
  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<Decision>("raw", "{raw}", "清空仲裁决策"),
            BT::OutputPort<Decision>("safe", "{safe}", "清空执行决策")};
  }

private:
  // 首次进入：执行一次 stop()，然后保持 RUNNING。
  // 返回：恒为 RUNNING。
  // 副作用：见 stop()。
  NodeStatus onStart() override
  {
    stop();
    return NodeStatus::RUNNING;
  }
  // 每个 tick 重复 stop()，防止其他来源把车动起来。
  // 返回：恒为 RUNNING。
  // 副作用：见 stop()。
  NodeStatus onRunning() override
  {
    stop();
    return NodeStatus::RUNNING;
  }
  // 被 halt 时不做额外清理（stop() 已经在持续执行）。
  // 参数：无；返回：无；副作用：无。
  void onHalted() override {}
  // 让整车进入静止待机：停车、取消导航、清空自瞄意图、停自旋。
  // 参数：无。
  // 返回：无。
  // 副作用：aim_set(0,0,false,false)；
  //         若配置了 has_spin 还会 base_spin(0.0)。
  void stop()
  {
    Decision safe;
    safe.source = kSrcFallback;
    output(*this, "safe", safe);
    output(*this, "raw", safe);
    ctx_->rl_recovering = true;
    ctx_->rl_good_samples = 0;
    ctx_->ports->aim_set(0, 0, false, false);
  }
  std::shared_ptr<Context> ctx_;  // 共享上下文
};

}  // namespace

BT::Blackboard::Ptr create_blackboard(BT::Blackboard::Ptr parent)
{
  auto blackboard = BT::Blackboard::create(std::move(parent));
  blackboard->set("rule_sense", RuleSense{});
  blackboard->set("obs", Observation{});
  blackboard->set("mask", Mask{});
  blackboard->set("fallback", Decision{});
  blackboard->set("raw", Decision{});
  blackboard->set("safe", Decision{});
  return blackboard;
}

// ------------------------------------------------------------ 注册
// 把本文件里所有节点类型和 lambda 动作注册进 BT 工厂。
// 参数 factory — 行为树工厂，注册后 XML 里就能按名字引用这些节点。
// 参数 ctx — 共享上下文，所有 lambda 节点都捕获它来读写状态。
// 返回：无。
// 副作用：向 factory 注册节点；tick 时通过端口传递帧数据，更新长期计划并触发发布钩子。
void register_nodes(BT::BehaviorTreeFactory& factory, std::shared_ptr<Context> ctx)
{
  // 比赛门控：只信本机裁判
  // 条件节点：裁判 game_progress == 4（比赛进行中）返回 SUCCESS，否则 FAILURE。
  // 参数：BT::TreeNode& — BT 传入的节点句柄，这里不使用。
  // 返回：SUCCESS/FAILURE。副作用：无（只读裁判快照）。
  factory.registerSimpleCondition("IsMatchRunning", [ctx](BT::TreeNode&) {
    const auto ref = ctx->ports->referee();
    if (!ref.valid)
    { ctx->prematch_since_s = -1.0; ctx->rl_reason = "referee_unavailable"; return NodeStatus::FAILURE; }
    const double now = ctx->ports->now_s();
    if (ref.game_progress != 4)
    {
      ctx->rl_reason = "match_not_running";
      // 结束/未知/单帧异常只停止动作，不据此重置战术记忆。
      if (ref.game_progress >= 1 && ref.game_progress <= 3)
      {
        if (ctx->prematch_since_s < 0) ctx->prematch_since_s = now;
        if (now - ctx->prematch_since_s >= ctx->cfg.match_restart_confirm_s)
          ctx->waiting_for_match = true;
      }
      else ctx->prematch_since_s = -1.0;
      return NodeStatus::FAILURE;
    }
    ctx->prematch_since_s = -1.0;
    if (!ctx->match_seen || ctx->waiting_for_match)
    {
      ctx->plan = PlanState{};
      ctx->plan.current_region = ctx->cfg.start_region;
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      ctx->rl_valid = false;
      ctx->rl_reject_streak = 0;
      ctx->rl_trust_until = 0.0;
      ctx->rl_checked = false;
      ctx->rl_recovering = true;
      ctx->rl_good_samples = 0;
    }
    ctx->match_seen = true;
    ctx->waiting_for_match = false;
    return NodeStatus::SUCCESS;
  });

  // 观测
  // 动作节点：组装一帧观测并自增序号（发布侧压平成 v8 的 103 维 double 向量）。
  // 参数：BT::TreeNode& — 当前节点，用于读取/写入声明的黑板端口。返回：恒为 SUCCESS。
  // 副作用：写黑板obs并自增ctx->seq；BuildMask随后发布观测和掩码。
  factory.registerSimpleAction("BuildObservation", [ctx](BT::TreeNode& node) {
    const double now = ctx->ports->now_s();  // 单调秒
    const auto obs = build_observation(*ctx->ports, ctx->cfg, ctx->plan, ++ctx->seq, now);
    output(node, "obs", obs);
    return NodeStatus::SUCCESS;
  }, {BT::OutputPort<Observation>("obs", "{obs}", "当前帧观测")});

  // 掩码（由 BT 算，RL 只消费）
  // 动作节点：按当前观测/配置/计划计算变长动作掩码，然后发布。
  // 参数：BT::TreeNode& — 当前节点，用于读取/写入声明的黑板端口。返回：恒为 SUCCESS。
  // 副作用：写 黑板mask；若设置了 publish 钩子则发布观测+掩码。
  factory.registerSimpleAction("BuildMask", [ctx](BT::TreeNode& node) {
    const auto obs = input<Observation>(node, "obs");
    const auto mask = build_mask(obs, ctx->cfg, ctx->plan);
    output(node, "mask", mask);
    if (ctx->publish) ctx->publish(obs, mask);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "当前帧观测"),
      BT::OutputPort<Mask>("mask", "{mask}", "当前帧合法动作掩码")});

  // 规则输入直接取端口；无需构建、解包或订阅 RL 观测向量。
  factory.registerSimpleAction("ReadRuleSense", [ctx](BT::TreeNode& node) {
    output(node, "sense", read_rule_sense(*ctx->ports, ctx->cfg, ctx->plan));
    return NodeStatus::SUCCESS;
  }, {BT::OutputPort<RuleSense>("sense", "{rule_sense}", "独立裁判、定位和执行反馈")});

  factory.registerSimpleAction("SelectPhase", [ctx](BT::TreeNode& node) {
    auto obs = input<Observation>(node, "obs");
    const auto sense = input<RuleSense>(node, "sense");
    const int phase = rule_phase(sense);
    if (ctx->plan.phase != phase) {
      ctx->plan.phase = phase;
      ctx->plan.phase_enter_s = ctx->ports->now_s();
    }
    obs.phase = phase;
    output(node, "obs", obs);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<RuleSense>("sense", "{rule_sense}", "当前规则事实"),
      BT::BidirectionalPort<Observation>("obs", "{obs}", "向RL提供本帧战术阶段")});

  factory.registerSimpleAction("SelectSide", [ctx](BT::TreeNode&) {
    if (ctx->plan.side < 0) ctx->plan.side = ctx->cfg.side_choice == 1 ? 1 : 0;
    return NodeStatus::SUCCESS;
  }, {});
  factory.registerSimpleAction("UpdateRuleHome", [ctx](BT::TreeNode& node) {
    update_rule_home(input<RuleSense>(node, "sense"), ctx->cfg, ctx->plan);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<RuleSense>("sense", "{rule_sense}", "规则输入")});
  factory.registerSimpleCondition("RuleHomeNeeded", [ctx](BT::TreeNode&) {
    return ctx->plan.home_latched ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  });
  factory.registerSimpleCondition("RuleOwnOutpostNeeded", [](BT::TreeNode& node) {
    return rule_outpost_needs(input<RuleSense>(node, "sense"), 0)
        ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }, {BT::InputPort<RuleSense>("sense", "{rule_sense}", "规则输入")});
  factory.registerSimpleCondition("RuleEnemyOutpostNeeded", [ctx](BT::TreeNode& node) {
    return (!ctx->plan.opening_high_reached ||
            rule_outpost_needs(input<RuleSense>(node, "sense"), 1))
        ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }, {BT::InputPort<RuleSense>("sense", "{rule_sense}", "规则输入")});
  factory.registerSimpleAction("SelectRuleTask", [ctx](BT::TreeNode& node) {
    const int task = input<int>(node, "task");
    if (task < kRuleHome || task > kRulePatrol) throw BT::RuntimeError("invalid rule task");
    auto decision = select_rule_task(input<RuleSense>(node, "sense"), ctx->cfg,
        ctx->plan, static_cast<RuleTask>(task), ctx->ports->now_s());
    decision.obs_seq = ctx->seq; // 仅用于日志对账，未参与规则规划
    output(node, "fallback", decision);
    return decision.target_point >= 0 || task == kRuleHome
        ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }, {BT::InputPort<RuleSense>("sense", "{rule_sense}", "独立规则输入"),
      BT::InputPort<int>("task", "0家/1己方前哨/2对方前哨/3巡逻"),
      BT::OutputPort<Decision>("fallback", "{fallback}", "手写规则结果")});
  factory.registerSimpleAction("FallbackDecision", [ctx](BT::TreeNode& node) {
    auto decision = planner_fallback(input<RuleSense>(node, "sense"), ctx->cfg,
                                     ctx->plan, ctx->ports->now_s());
    decision.obs_seq = ctx->seq;
    output(node, "fallback", decision);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<RuleSense>("sense", "{rule_sense}", "独立规则输入"),
      BT::OutputPort<Decision>("fallback", "{fallback}", "完整规则规划")});

  // 动作节点：仲裁。取 RL 缓存判新鲜度，与保底对比后调用 choose_decision。
  // 参数：BT::TreeNode& — 当前节点，用于读取/写入声明的黑板端口。返回：恒为 SUCCESS。
  // 副作用：读/写 ctx->rl_valid、ctx->rl；写 黑板raw；
  //         若设置了 arbitration_hook 则上报（新鲜度/来源/是否分歧）。
  factory.registerSimpleAction("ChooseDecision", [ctx](BT::TreeNode& node) {
    const auto fallback = input<Decision>(node, "fallback");
    if (ctx->cfg.profile == kProfileShadow) {
      output(node, "raw", fallback);
      ctx->rl_reason = "shadow";
      if (ctx->arbitration_hook) ctx->arbitration_hook(false, kSrcFallback, false);
      return NodeStatus::SUCCESS;
    }
    const auto obs = input<Observation>(node, "obs");
    const auto mask = input<Mask>(node, "mask");
    const double now = ctx->ports->now_s();  // 单调秒
    const Decision fb = fallback;       // 本 tick 的保底决策（拷贝一份）

    bool fresh = false;
    Decision rl;
    {
      std::lock_guard<std::mutex> lock(ctx->rl_mtx);
      rl = ctx->rl;
      const int64_t delta = static_cast<int64_t>(obs.seq) - rl.obs_seq;
      fresh = ctx->rl_valid && now >= ctx->rl_rx_s &&
          (now - ctx->rl_rx_s) * 1000.0 < ctx->cfg.rl_timeout_ms && delta >= 0 && delta <= ctx->max_rl_seq_lag;
    }
    bool usable = false;
    if (!fresh)
    {
      ctx->rl_reason = "missing_or_stale";
      ctx->rl_recovering = true;
      ctx->rl_good_samples = 0;
    }
    else if (now < ctx->rl_trust_until)
    {
      ctx->rl_reason = "cooldown";
    }
    else
    {
      const auto contains = [](const auto& ids, int id) {
        return std::find(ids.begin(), ids.end(), id) != ids.end();
      };
      std::string reason;
      if (!obs.pose_valid || !obs.alive || !std::isfinite(obs.ref_age_ms) ||
          obs.ref_age_ms > ctx->cfg.ref_stale_ms) reason = "critical_input";
      else if (rl.target_point >= 0 &&
               !contains(mask.allowed_points, rl.target_point)) reason = "point_not_allowed";
      else if (rl.fire_allowed && !mask.allow_fire) reason = "fire_not_allowed";
      else if (rl.free_fire && !mask.allow_free_fire) reason = "free_fire_not_allowed";
      else if (rl.fire_allowed && rl.target_type == 1 &&
               !contains(mask.allowed_targets, rl.target_id)) reason = "target_not_allowed";
      else if (rl.fire_allowed && rl.target_type == 2 &&
               (rl.target_id >= 2 || !obs.outposts[rl.target_id].known ||
                !obs.outposts[rl.target_id].alive || obs.outposts[rl.target_id].control != 2))
        reason = "outpost_not_allowed";
      else if (rl.fire_allowed && rl.target_type == 0 && !rl.free_fire) reason = "no_fire_target";
      else if ((rl.buy_ammo && !mask.allow_buy_ammo) ||
               (rl.buy_hp && !mask.allow_buy_hp)) reason = "purchase_not_allowed";
      const bool new_sample = !ctx->rl_checked || rl.obs_seq > ctx->rl_checked_seq;
      if (new_sample)
      {
        ctx->rl_checked = true;
        ctx->rl_checked_seq = rl.obs_seq;
        if (!reason.empty())
        {
          ctx->rl_good_samples = 0;
          ctx->rl_recovering = true;
          if (++ctx->rl_reject_streak >= std::max(1, ctx->cfg.rl_reject_limit))
          {
            ctx->rl_reject_streak = 0;
            ctx->rl_trust_until = now + ctx->cfg.rl_cooldown_s;
            if (ctx->rl_untrusted_hook) ctx->rl_untrusted_hook(ctx->cfg.rl_cooldown_s);
          }
        }
        else
        {
          ctx->rl_reject_streak = 0;
          if (++ctx->rl_good_samples >= std::max(1, ctx->cfg.rl_recover_samples))
            ctx->rl_recovering = false;
        }
      }
      usable = reason.empty() && !ctx->rl_recovering && now >= ctx->rl_trust_until;
      ctx->rl_reason = !reason.empty() ? reason : (usable ? "accepted" : "recovering");
    }
    // 分歧判定只对"新鲜 RL"有意义：影子模式靠它统计采纳率
    bool diverged = false;  // RL 与保底在关键字段上是否分歧
    if (fresh)
    {
      diverged = !(rl.target_point == fb.target_point &&
                   rl.target_type == fb.target_type && rl.target_id == fb.target_id &&
                   rl.fire_allowed == fb.fire_allowed && rl.free_fire == fb.free_fire);
    }

    const auto raw = choose_decision(rl, usable, fb, obs, ctx->cfg);
    if (usable && ctx->cfg.profile == kProfileShadow) ctx->rl_reason = "shadow";
    else if (usable && raw.source == kSrcFallback) ctx->rl_reason = "radar_degraded_disagreement";
    if (ctx->arbitration_hook) ctx->arbitration_hook(fresh, raw.source, diverged);
    output(node, "raw", raw);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<Observation>("obs", "{obs}", "当前帧观测"),
      BT::InputPort<Mask>("mask", "{mask}", "当前帧动作掩码"),
      BT::InputPort<Decision>("fallback", "{fallback}", "本帧保底决策"),
      BT::OutputPort<Decision>("raw", "{raw}", "RL与保底仲裁结果")});

  // 安全过滤
  // 按来源过滤：保底只读规则事实；仅 RL 分支用同帧观测和掩码。
  // 参数：BT::TreeNode& — 当前节点，用于读取/写入声明的黑板端口。返回：恒为 SUCCESS。
  // 副作用：写黑板safe（最终执行决策），更新共享计划的过滤记忆。
  factory.registerSimpleAction("GuardDecision", [ctx](BT::TreeNode& node) {
    const auto raw = input<Decision>(node, "raw");
    if (raw.source == kSrcFallback) {
      const auto sense = input<RuleSense>(node, "sense");
      output(node, "safe", apply_rule_guard(raw, sense, ctx->cfg, ctx->plan, ctx->ports->now_s()));
      return NodeStatus::SUCCESS;
    }
    const auto obs = input<Observation>(node, "obs");
    const auto mask = input<Mask>(node, "mask");
    auto safe = apply_guard(raw, obs, ctx->cfg, ctx->plan);
    // 掩码说不能开火，就一律不许开火（训练侧同一份 mask）
    if (!mask.allow_fire) safe.fire_allowed = false;
    if (safe.target_type == 1 &&
        std::find(mask.allowed_targets.begin(), mask.allowed_targets.end(), safe.target_id) == mask.allowed_targets.end())
      safe.fire_allowed = false;
    if (safe.target_type == 2)
    {
      const auto id = safe.target_id;
      if (id >= 2 || !obs.outposts[id].known || !obs.outposts[id].alive ||
          obs.outposts[id].control != 2) safe.fire_allowed = false;
    }
    if (safe.free_fire && !mask.allow_free_fire) safe.free_fire = false;

    output(node, "safe", safe);
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<RuleSense>("sense", "{rule_sense}", "规则来源执行过滤"),
      BT::InputPort<Observation>("obs", "{obs}", "当前帧观测"),
      BT::InputPort<Mask>("mask", "{mask}", "当前帧动作掩码"),
      BT::InputPort<Decision>("raw", "{raw}", "仲裁结果"),
      BT::OutputPort<Decision>("safe", "{safe}", "最终执行决策")});

  // 把上面几个自定义节点类型注册进工厂（XML 里按名字引用）。
  factory.registerNodeType<NavigateToTarget>("NavigateToTarget", ctx);
  factory.registerNodeType<AimAction>("AimAction", ctx);
  factory.registerNodeType<BuySupply>("BuySupply", ctx);  // 兼容已有测试XML
  factory.registerNodeType<BuySupply>("PrepareRefereeIntent", ctx);
  factory.registerNodeType<Standby>("Standby", ctx);
}

}  // namespace sentry_decide
