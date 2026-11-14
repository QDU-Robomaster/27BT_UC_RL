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
// 把决策里的目标点变成一次 Nav Goal；目标点变化时先取消旧 Goal
// NavAction：把「决策选中的目标点 id」翻译成导航的一次 Goal，并跟踪导航状态。
// 有状态动作：跨 tick 记住已下发的目标点，避免每 tick 重复发 Goal。
class NavAction : public BT::StatefulActionNode
{
public:
  // 构造：绑定节点名、BT 配置和共享上下文。
  // 参数 name — 节点实例名，由行为树 XML 指定。
  // 参数 config — BT 的端口/黑板映射配置。
  // 参数 ctx — 长期上下文，持有配置、计划和 Ports 接口。
  // 副作用：把 ctx 存进成员 ctx_，后续 tick 都通过它读写状态。
  NavAction(const std::string& name, const BT::NodeConfig& config,
            std::shared_ptr<Context> ctx)
    : BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
  {
  }
  // 声明本节点使用的强类型黑板端口。
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Decision>("safe", "{safe}", "过滤后的执行决策")};
  }

private:
  // 节点第一次进入时调用：重置「已下发目标」记录，然后走一次 step。
  // 返回：step() 的结果（正常情况恒为 RUNNING，导航是长动作）。
  // 副作用：把 applied_ 置为 -2，表示当前没有生效的 Goal。
  NodeStatus onStart() override
  {
    applied_ = -2;
    return step();
  }
  // 节点处于 RUNNING 时每个 tick 调用，直接转给 step。
  // 返回：step() 的结果。
  NodeStatus onRunning() override { return step(); }
  // 节点被 halt（抢占/切换）时调用：取消已下发的导航 Goal。
  // 副作用：若 applied_ >= 0 则调用 nav_cancel()，并把 applied_ 复位为 -2。
  void onHalted() override
  {
    if (applied_ >= 0 || applied_ == -3) ctx_->ports->nav_cancel();
    applied_ = -2;
  }

  // 导航动作的核心逻辑，每个 tick 执行一次。
  // 读 safe.target_point 作为目标点 id，必要时下发/取消导航 Goal。
  // 返回：恒为 RUNNING（导航是否完成由导航侧状态决定，本节点不判成败）。
  // 副作用：可能调用 nav_cancel()、nav_set_goal()、base_set_velocity()，
  //         并更新成员 applied_（-2 = 尚未下发，>=0 = 已下发的点 id）。
  NodeStatus step()
  {
    const auto safe = input<Decision>(*this, "safe");
    // 操作手指点：以任意坐标直接为目标，不查点表/隧道（最高人工权限）
    if (safe.op_goal)
    {
      const double now = ctx_->ports->now_s();
      if (now < retry_after_s_)
      {
        ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
        return NodeStatus::RUNNING;
      }
      if (applied_ != -3 || op_x_ != safe.op_goal_x || op_y_ != safe.op_goal_y)
      {
        if (applied_ >= 0 || applied_ == -3) ctx_->ports->nav_cancel();
        if (!ctx_->ports->nav_set_goal(safe.op_goal_x, safe.op_goal_y))
        {
          applied_ = -2;  // 下一 tick 重试
          return NodeStatus::RUNNING;
        }
        applied_ = -3;
        op_x_ = safe.op_goal_x;
        op_y_ = safe.op_goal_y;
        goal_started_s_ = now;
      }
      const auto op_nav = ctx_->ports->nav_state();
      if (op_nav == kGoalFailure || op_nav == kGoalIdle ||
          (op_nav != kGoalSuccess && now - goal_started_s_ > ctx_->cfg.nav_timeout_s))
      {
        ctx_->ports->nav_cancel();
        ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
        retry_after_s_ = now + ctx_->cfg.nav_retry_s;
        applied_ = -2;
      }
      return NodeStatus::RUNNING;
    }
    const int pid = safe.target_point;  // 决策给出的目标点 id；-1 = 原地保持
    if (pid < 0)
    {
      if (applied_ >= 0)
      {
        ctx_->ports->nav_cancel();
        applied_ = -2;
      }
      ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);  // 无目标：停车
      return NodeStatus::RUNNING;
    }
    const double now = ctx_->ports->now_s();
    if (now < retry_after_s_)
    {
      ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
      return NodeStatus::RUNNING;
    }
    if (pid != applied_)
    {
      const PointDef* p = find_point(ctx_->cfg, pid);  // 到点表里查该 id 的定义
      if (p == nullptr) return NodeStatus::RUNNING;
      // 目标在别的区域却没给隧道：直着开过去会未折叠穿洞，停住等决策层
      if (p->region >= 0 && p->region != ctx_->plan.current_region && safe.tunnel_id < 0)
      {
        if (applied_ >= 0)
        {
          ctx_->ports->nav_cancel();
          applied_ = -2;
        }
        ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);  // 跨区但无洞：停车等决策
        return NodeStatus::RUNNING;
      }
      if (applied_ >= 0) ctx_->ports->nav_cancel();  // 换点前先取消旧 Goal
      if (!ctx_->ports->nav_set_goal(p->pos.x, p->pos.y))  // 坐标单位 m，地图系
      {
        applied_ = -2;  // 下一 tick 重试
        return NodeStatus::RUNNING;
      }
      applied_ = pid;
      goal_started_s_ = now;
    }
    const auto nav_state = ctx_->ports->nav_state();
    if (nav_state == kGoalFailure || nav_state == kGoalIdle ||
        (nav_state != kGoalSuccess && now - goal_started_s_ > ctx_->cfg.nav_timeout_s))
    {
      // 不自动重发同一 Goal；等上层换点
      ctx_->ports->nav_cancel();
      ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
      retry_after_s_ = now + ctx_->cfg.nav_retry_s;
      applied_ = -2;
    }
    return NodeStatus::RUNNING;
  }

  std::shared_ptr<Context> ctx_;  // 共享上下文（配置/观测/Ports）
  double goal_started_s_ = 0.0;
  double retry_after_s_ = 0.0;
  int applied_ = -2;              // 已下发目标：-2 尚未下发，>=0 点表 id，-3 操作手指点
  double op_x_ = 0.0;             // 已下发指点坐标（applied_ == -3 时有效）
  double op_y_ = 0.0;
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

// ------------------------------------------------------------ 过洞
// TunnelAction：入口对正点 → 折叠确认 → 配置中的洞中心 → 出口对正点 → 展开。
// 三个目标都交给导航；过洞期间禁止自旋，失败后冷却避免每 tick 重试。
// 有状态动作：用内部状态机 State 记录当前走到哪一步。
class TunnelAction : public BT::StatefulActionNode
{
public:
  // 构造：绑定节点名、BT 配置和共享上下文。
  // 参数 name — 节点实例名，由行为树 XML 指定。
  // 参数 config — BT 的端口/黑板映射配置。
  // 参数 ctx — 共享上下文。
  // 副作用：把 ctx 存进成员 ctx_。
  TunnelAction(const std::string& name, const BT::NodeConfig& config,
               std::shared_ptr<Context> ctx)
    : BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
  {
  }
  // 声明本节点使用的强类型黑板端口。
  static BT::PortsList providedPorts()
  {
    return {BT::BidirectionalPort<Decision>("safe", "{safe}", "执行决策；结束或中止时清过洞请求")};
  }

private:
  // 流程：导航到入口 → 折叠云台 → 洞中心 → 出口 → 展开 → 交回常规导航
  // 对齐/转向由导航自己完成（fake_vel_transform 保证导航看到的朝向恒定），
  // 决策层不再手动闭环控速。
  // 状态机各阶段（kWait* 是等待外部动作确认的过渡态）。
  enum State
  {
    kIdle,        // 空闲：尚未开始
    kNavEntry,    // 下发「去入口对正点」的导航目标
    kWaitEntry,   // 等待导航到达入口对正点
    kFold,        // 下发折叠云台指令
    kWaitFold,    // 等待云台折叠到位
    kNavCenter,   // 下发配置中的洞中心目标
    kWaitCenter,  // 等待导航到达洞中心，期间保持折叠
    kNavExit,     // 下发「去出口对正点」的导航目标（穿洞）
    kWaitExit,    // 等待导航到达出口对正点
    kUnfold,      // 下发展开云台指令
    kWaitUnfold,  // 等待云台展开到位
    kDone         // 流程结束（无论成败，本节点都返回 FAILURE 交回上层）
  };

  // 节点首次进入：校验请求、选定入口/出口对正点，然后进入状态机。
  // 参数：无（读 safe.tunnel_id 与 ctx_->plan.current_region）。
  // 返回：FAILURE = 请求非法/能力不足/冷却中/区域对不上，直接放弃；
  //       其余情况转 onRunning() 的返回值（正常为 RUNNING）。
  // 副作用：可能清 safe.tunnel_id、置 ctx_->plan.tunnel_lock_id，
  //         state_enter_/block_until_，并可能调用 base_set_velocity()/nav_cancel()。
  NodeStatus onStart() override
  {
    auto safe = input<Decision>(*this, "safe");
    const auto status = start(safe);
    output(*this, "safe", safe);
    return status;
  }

  NodeStatus start(Decision& safe)
  {
    state_ = kIdle;
    steady_from_ = -1.0;
    crossing_enter_ = -1.0;
    const int id = safe.tunnel_id;  // 决策指定的隧道下标；-1 = 不过洞
    if (id < 0 || id >= static_cast<int>(ctx_->cfg.tunnels.size()))
    {
      return NodeStatus::FAILURE;  // 下标越界：请求无效
    }
    if (!ctx_->cfg.caps.has_fold || ctx_->cfg.strategy == 0)
    {
      safe.tunnel_id = -1;  // 无折叠能力或 S1 策略：过洞不可用
      return NodeStatus::FAILURE;
    }
    // 同一条隧道刚失败过：冷却期内不再重试，避免每 tick 重新导航/折叠
    if (ctx_->ports->now_s() < block_until_)
    {
      safe.tunnel_id = -1;
      return NodeStatus::FAILURE;
    }
    // 过洞恢复的几何只读真实定位；RL 观测缺失或被改写不能改变入口判断。
    const auto pose = ctx_->ports->base_pose();
    if (!pose.valid || !std::isfinite(pose.x) || !std::isfinite(pose.y))
      return abort(safe);
    const Vec2 pos{pose.x, pose.y};

    tunnel_ = id;  // 记录本次处理的隧道（当前仅记录，未参与判定）
    ctx_->plan.tunnel_lock_id = id;   // 上锁：五段流程期间不许换洞/换点
    // 同时锁住"穿完洞要去哪个点"：Guard 在锁期间会用这个值，
    // 不能直接用 plan.last_point —— 首帧 last_point 还是 -1，会把目标点清掉。
    ctx_->plan.tunnel_lock_point = safe.target_point;
    const TunnelDef& t = ctx_->cfg.tunnels[id];  // 本次要过的隧道定义
    center_ = t.center;

    // 入口怎么选：每个对正点绑定它服务的区域（`align_region`），
    // 车在哪个区域就用那个区域对应的对正点进洞 —— 不靠"s 过半"、也不靠最近距离。
    // 例：align_region = {own_high, mid}，车在 own_high 就从 align[0] 进、align[1] 出。
    const int cur_region = ctx_->plan.current_region;  // 当前区域 0..4
    // 用带 margin 的"确实在区内"：入口点就在矩形边上，贴边不能当成"已在区内"
    const bool inside_zone = polygon_inside(pos, t.corners, 0.05);  // margin 0.05 m
    const bool folded = ctx_->ports->fold_state() == kFoldFolded;  // 云台是否已折叠

    // 目标出口下标：cur 在 align_region[0] → 去 align_region[1]，反之亦然。
    // 对不上就**直接拒绝**：不做几何猜测。猜错了入口会在洞口另一侧，
    // 导航过去必然要穿过洞体（此时还没折叠）—— 云台就撞了。
    int exit_idx = -1;  // 出口对正点下标 0/1；-1 = 无法判定
    if (cur_region == t.align_region[0]) exit_idx = 1;
    else if (cur_region == t.align_region[1]) exit_idx = 0;
    if (exit_idx < 0)
    {
      // 区域对不上：原地不动，清掉请求，等区域记账被修正（开局 start_region / 过洞出口写入）
      // 注意：复活是**原地复活**，区域不变，所以这里没有"复活重设"这条路径。
      ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
      ctx_->ports->nav_cancel();
      safe.tunnel_id = -1;
      ctx_->plan.tunnel_lock_id = -1;
      ctx_->plan.tunnel_lock_point = -1;
      block_until_ = ctx_->ports->now_s() + kRetryCooldownS;  // 冷却 5 s
      std::fprintf(stderr, "[sentry_decide] 拒绝过洞：%s 的对正点绑定的区域不含当前区域 %d\n",
                   t.name.c_str(), cur_region);
      return NodeStatus::FAILURE;
    }

    // 已经在折叠区里：绝不允许再沿洞轴跑（无论朝哪个方向都会穿过洞体，云台必撞）。
    if (inside_zone && !folded)
    {
      ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
      ctx_->ports->nav_cancel();
      safe.tunnel_id = -1;
      block_until_ = ctx_->ports->now_s() + kRetryCooldownS;
      ctx_->plan.tunnel_lock_id = -1;
      ctx_->plan.tunnel_lock_point = -1;
      return NodeStatus::FAILURE;
    }
    if (inside_zone && folded)
    {
      // 恢复流程只访问前方的中心点；已经过中心或已在中心则直接去出口。
      const int e = 1 - exit_idx;  // 入口对正点下标（与出口相反）
      entry_ = t.align[e];
      exit_ = t.align[exit_idx];
      exit_region_ = t.align_region[exit_idx];
      const double ahead = (center_.x - pos.x) * (exit_.x - entry_.x) +
                           (center_.y - pos.y) * (exit_.y - entry_.y);
      const double center_distance = std::hypot(center_.x - pos.x, center_.y - pos.y);
      state_ = ahead > 0.0 && center_distance > kCenterArriveM ? kNavCenter : kNavExit;
      state_enter_ = ctx_->ports->now_s();
      crossing_enter_ = state_enter_;
      return run(safe);
    }

    const int entry_idx = 1 - exit_idx;  // 入口对正点下标
    entry_ = t.align[entry_idx];
    exit_ = t.align[exit_idx];
    const int exit_region = t.align_region[exit_idx];  // 出口一侧的区域 id
    exit_region_ = exit_region;

    state_ = kNavEntry;
    state_enter_ = ctx_->ports->now_s();
    return run(safe);
  }

  // 状态机主循环，每个 tick 执行一次。
  // 参数：无（读成员状态与 ctx_）。
  // 返回：RUNNING = 流程进行中；FAILURE = 流程结束或中途失败（交回上层重选）。
  // 副作用：调用 nav_set_goal()/fold_set()/base_spin()/base_set_velocity()；
  //         完成时写 ctx_->plan.current_region，清 safe.tunnel_id 与
  //         ctx_->plan.tunnel_lock_id；并推进成员 state_/state_enter_。
  NodeStatus onRunning() override
  {
    auto safe = input<Decision>(*this, "safe");
    const auto status = run(safe);
    output(*this, "safe", safe);
    return status;
  }

  NodeStatus run(Decision& safe)
  {
    const double now = ctx_->ports->now_s();  // 单调秒
    if (state_enter_ <= 0.0) state_enter_ = now;
    if (safe.tunnel_id < 0) return abort(safe);
    ctx_->ports->aim_set(0, 0, false, false);
    ctx_->ports->base_spin(0.0);  // 过洞段禁止自旋

    const bool crossing = state_ == kNavCenter || state_ == kWaitCenter ||
                          state_ == kNavExit || state_ == kWaitExit;
    if (crossing && (ctx_->ports->fold_state() != kFoldFolded ||
                     now - crossing_enter_ > kNavTimeoutS)) return abort(safe);

    switch (state_)
    {
      case kNavEntry:
      {
        // 导航到对正点一：只给位置。导航自己会识别洞口并对正，不需要我们发朝向
        if (!ctx_->ports->nav_set_goal(entry_.x, entry_.y)) return abort(safe);
        state_ = kWaitEntry;
        state_enter_ = now;
        return NodeStatus::RUNNING;
      }
      case kWaitEntry:
      {
        const GoalState g = ctx_->ports->nav_state();  // 导航目标状态
        if (g == kGoalSuccess)
        {
          state_ = kFold;  // 到位 → 折叠
          state_enter_ = now;
        }
        else if (g == kGoalFailure)
        {
          return abort(safe);  // 导航失败 → 中止并进冷却
        }
        else if (now - state_enter_ > kNavTimeoutS)  // 单段导航超时 25 s
        {
          return abort(safe);
        }
        return NodeStatus::RUNNING;
      }
      case kFold:
      {
        ctx_->ports->fold_set(true);           // 让电控折叠云台
        state_ = kWaitFold;
        state_enter_ = now;
        return NodeStatus::RUNNING;
      }
      case kWaitFold:
      {
        if (ctx_->ports->fold_state() == kFoldFolded)
        {
          state_ = kNavCenter;  // 折叠到位 → 先经配置中的洞中心
          state_enter_ = now;
          crossing_enter_ = now;
        }
        else if (now - state_enter_ > kFoldTimeoutS)  // 折叠确认超时 3 s
        {
          return abort(safe);
        }
        return NodeStatus::RUNNING;
      }
      case kNavCenter:
      {
        if (!ctx_->ports->nav_set_goal(center_.x, center_.y)) return abort(safe);
        state_ = kWaitCenter;
        state_enter_ = now;
        return NodeStatus::RUNNING;
      }
      case kWaitCenter:
      {
        const GoalState g = ctx_->ports->nav_state();
        if (g == kGoalSuccess)
        {
          state_ = kNavExit;
          state_enter_ = now;
        }
        else if (g == kGoalFailure) return abort(safe);
        return NodeStatus::RUNNING;
      }
      case kNavExit:
      {
        // 到中心后继续去出口；与中心段共用25秒穿越预算。
        if (!ctx_->ports->nav_set_goal(exit_.x, exit_.y)) return abort(safe);
        state_ = kWaitExit;
        state_enter_ = now;
        return NodeStatus::RUNNING;
      }
      case kWaitExit:
      {
        const GoalState g = ctx_->ports->nav_state();
        if (g == kGoalSuccess)
        {
          ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);  // 到位先停住再展开
          state_ = kUnfold;
          state_enter_ = now;
        }
        else if (g == kGoalFailure)
        {
          return abort(safe);
        }
        return NodeStatus::RUNNING;
      }
      case kUnfold:
      {
        ctx_->ports->fold_set(false);          // 出洞后展开
        state_ = kWaitUnfold;
        state_enter_ = now;
        return NodeStatus::RUNNING;
      }
      case kWaitUnfold:
      {
        if (ctx_->ports->fold_state() == kFoldUnfolded)
        {
          // 区域改成出口对正点绑定的区域，然后交回并行的 Nav/Aim 去下一个目标
          ctx_->plan.current_region =
              exit_region_ >= 0 ? exit_region_ : ctx_->plan.current_region;
          safe.tunnel_id = -1;        // 清掉过洞请求
          ctx_->plan.tunnel_lock_id = -1;   // 过洞完成，解锁
          ctx_->plan.tunnel_lock_point = -1;
          state_ = kDone;
          return NodeStatus::FAILURE;  // 用 FAILURE 结束本节点，让上层重新决策
        }
        if (now - state_enter_ > kFoldTimeoutS)
        {
          return abort(safe);
        }
        return NodeStatus::RUNNING;
      }
      default:
        return NodeStatus::FAILURE;  // kIdle/kDone 等非运行态：直接结束
    }
  }

  // 被 halt（抢占/比赛结束/切 Standby）时调用：停车、取消导航、解锁隧道。
  // 参数：无。
  // 返回：无。
  // 副作用：base_set_velocity(0,0,0)、nav_cancel()、ctx_->plan.tunnel_lock_id = -1；
  //         故意不改折叠状态（退出节点不等于离开洞口）。
  void onHalted() override
  {
    ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
    ctx_->ports->nav_cancel();
    ctx_->plan.tunnel_lock_id = -1;   // 被 halt（例如比赛结束/切 Standby）也要解锁
    ctx_->plan.tunnel_lock_point = -1;
    // 折叠状态保持不动：退出节点不等于离开洞口，不能自动展开
  }

  // 中止当前过洞流程：停车、取消导航、清请求、进入重试冷却。
  // 参数：无。
  // 返回：恒为 FAILURE（调用方直接把它当节点结果返回）。
  // 副作用：base_set_velocity(0,0,0)、nav_cancel()、safe.tunnel_id = -1、
  //         ctx_->plan.tunnel_lock_id = -1、block_until_ = now + 5 s、state_ = kDone。
  NodeStatus abort(Decision& safe)
  {
    ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
    ctx_->ports->nav_cancel();
    safe.tunnel_id = -1;
    block_until_ = ctx_->ports->now_s() + kRetryCooldownS;
    ctx_->plan.tunnel_lock_id = -1;
    ctx_->plan.tunnel_lock_point = -1;
    state_ = kDone;
    return NodeStatus::FAILURE;
  }

  std::shared_ptr<Context> ctx_;  // 共享上下文
  State state_ = kIdle;           // 当前状态机阶段
  int tunnel_ = -1;               // 本次处理的隧道下标；-1 = 无（当前仅记录）
  Vec2 entry_;                    // 入口对正点坐标，单位 m（地图系）
  Vec2 center_;                   // 配置中的洞中心，不生成或改写地图坐标
  Vec2 exit_;                     // 出口对正点坐标，单位 m（地图系）
  double state_enter_ = 0.0;      // 进入当前状态的时刻，单位 s（单调秒）
  double crossing_enter_ = -1.0;  // 中心与出口两段共用的穿越计时起点
  double steady_from_ = -1.0;     // 预留的稳定期起点，单位 s；当前只赋值未使用
  int exit_region_ = -1;                      // 出口一侧的区域，穿完写到 current_region
  double block_until_ = 0.0;                  // 本条隧道重试冷却截止时刻
  static constexpr double kNavTimeoutS = 25.0;   // 入口预算；中心+出口合计预算
  static constexpr double kCenterArriveM = 0.08; // 恢复时已在中心附近则不回头
  static constexpr double kFoldTimeoutS = 3.0;   // 折叠/展开确认超时
  static constexpr double kRetryCooldownS = 5.0;  // 失败后重试冷却，单位 s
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
// Standby：待机节点，持续让底盘停住、取消导航、清空自瞄意图。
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
  // 副作用：base_set_velocity(0,0,0)、nav_cancel()、aim_set(0,0,false,false)；
  //         若配置了 has_spin 还会 base_spin(0.0)。
  void stop()
  {
    Decision safe;
    safe.source = kSrcFallback;
    output(*this, "safe", safe);
    output(*this, "raw", safe);
    ctx_->rl_recovering = true;
    ctx_->rl_good_samples = 0;
    ctx_->ports->base_set_velocity(0.0, 0.0, 0.0);
    ctx_->ports->nav_cancel();
    ctx_->ports->aim_set(0, 0, false, false);
    if (ctx_->cfg.caps.has_spin) ctx_->ports->base_spin(0.0);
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
      else if (ctx->plan.tunnel_lock_id < 0 && rl.tunnel_id >= 0 &&
               !contains(mask.allowed_tunnels, rl.tunnel_id)) reason = "tunnel_not_allowed";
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
      // 多动作头各自合法不等于组合合法；过洞中的新导航意图延后执行。
      if (reason.empty() && ctx->plan.tunnel_lock_id < 0 && rl.tunnel_id >= 0)
      {
        const auto* point = find_point(ctx->cfg, rl.target_point);
        const auto& tunnel = ctx->cfg.tunnels[rl.tunnel_id];
        int exit = -1;
        if (tunnel.align_region[0] == obs.region) exit = tunnel.align_region[1];
        if (tunnel.align_region[1] == obs.region) exit = tunnel.align_region[0];
        if (!point || exit < 0 || point->region == obs.region ||
            !regions_reachable(ctx->cfg, exit, point->region)) reason = "point_tunnel_mismatch";
      }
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
      diverged = !(rl.target_point == fb.target_point && rl.tunnel_id == fb.tunnel_id &&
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

  // WhileDoElse 先 halt 旧执行分支，再 tick 新分支，避免旧导航取消新洞口目标。
  factory.registerSimpleCondition("HasTunnelRequest", [](BT::TreeNode& node) {
    return input<Decision>(node, "safe").tunnel_id >= 0
        ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }, {BT::InputPort<Decision>("safe", "{safe}", "最终过洞请求")});

  // 把上面几个自定义节点类型注册进工厂（XML 里按名字引用）。
  factory.registerNodeType<NavAction>("NavAction", ctx);
  factory.registerNodeType<AimAction>("AimAction", ctx);
  factory.registerNodeType<BuySupply>("BuySupply", ctx);  // 兼容已有测试XML
  factory.registerNodeType<BuySupply>("PrepareRefereeIntent", ctx);
  factory.registerNodeType<TunnelAction>("TunnelAction", ctx);
  factory.registerNodeType<Standby>("Standby", ctx);
}

}  // namespace sentry_decide
