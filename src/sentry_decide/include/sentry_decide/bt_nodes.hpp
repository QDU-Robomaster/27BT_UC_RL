// 行为树节点与共享上下文
// 术语速查（缩写第一次出现时解释一次）：
//   BT — BehaviorTree，行为树；tick — 行为树的一次推进（通常每帧一次）；
//   RL — Reinforcement Learning，这里指上位强化学习策略网络；
//   ROS — Robot Operating System，机器人操作系统；
//   Guard — 安全过滤层，对最终决策做最后一道改写。
// 决策链路：RL 输出 13 个整数（高层决策）→ 仲裁（RL 与保底对比）→ Guard 过滤 → 下发执行。
// 保底 = 不依赖 RL 的规则决策；RL 缺席 / 过期 / 被判不可信时由它兜底。
#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <functional>
#include <memory>
#include <mutex>

#include "sentry_decide/core.hpp"
#include "sentry_decide/ports.hpp"

namespace sentry_decide
{

// 长期运行上下文：配置、外设、计划记忆和有锁的ROS回调缓存。
// 每帧 obs/mask/fallback/raw/safe 只保存在 BT::Blackboard，通过节点端口传递。
// ReactiveSequence 抢占时会 halt 运行中的后续节点，不会销毁节点成员；
// 共享战术记忆留在 Context，各执行节点保留自身导航/过洞进度并负责 onHalted 清理。
struct Context
{
  Config cfg;                    // 配置：点表 / 隧道 / 阈值 / 运行模式，由 ROS 参数加载后填入
  std::shared_ptr<Ports> ports;  // 端口集合（ROS 适配层）：裁判 / 位姿 / 自瞄 / 导航的读写入口

  // 采购节拍属于长期决策记忆，不随节点销毁归零。
  double last_ammo_request_s = -1e9;
  double last_hp_request_s = -1e9;
  std::function<BT::NodeStatus()> tick_decision;
  std::function<void()> halt_decision;
  uint32_t rl_min_seq = 0;  // 重建前生成的推理结果不可进入新树

  PlanState plan;  // 保底与过洞流程的状态 / 锁存（如 tunnel_lock_id），跨 tick 保留
  bool match_seen = false;
  bool waiting_for_match = false;
  double prematch_since_s = -1.0;
  int max_rl_seq_lag = 10; // 主节点按 tick_hz * rl_timeout_ms 推导，默认500ms/10帧
  uint32_t seq = 0;  // 观测帧号：BuildObservation 每次 +1；RL 用它判断决策是否太旧

  // RL 决策缓存（ROS 线程写、tick 线程读）
  mutable std::mutex rl_mtx;  // 保护下面 rl / rl_valid / rl_rx_s（mutable：只读访问也要加锁）
  Decision rl;                // RL 最近一帧原始决策（由 13 个整数解码而来）
  bool rl_valid = false;      // 是否收到过 RL 决策；false 时仲裁一律走保底
  double rl_rx_s = 0.0;       // 收到该决策的时刻（秒），与 Ports::now_s() 同一时间源

  // RL 可信度看门狗：连续被 Guard 改写 → 自动弃用一段时间再试
  int rl_reject_streak = 0;   // 不同观测的非法请求，正常驻留/锁定不计错
  uint32_t rl_checked_seq = 0;
  bool rl_checked = false;
  bool rl_recovering = true;
  int rl_good_samples = 0;
  std::string rl_reason = "startup";
  double rl_trust_until = 0.0;  // 弃用截止时刻（秒）；now < 它时一律不信 RL
  std::function<void(double)> rl_untrusted_hook;  // 参数：冷却秒数（cfg.rl_cooldown_s）

  // 观测/掩码发布钩子（可空）
  std::function<void(const Observation&, const Mask&)> publish;  // 参数：(观测, 掩码)

  // 仲裁观测钩子（可空）：(rl 是否新鲜, 实际采用的来源, RL 与保底是否分歧)
  // 影子模式靠它统计"如果听 RL 会怎样"
  std::function<void(bool, int, bool)> arbitration_hook;  // (RL 新鲜, 来源 Source, 分歧)
};

// 创建根黑板，初始化规则事实、RL旁路和决策槽位，待机日志也可安全读取。
BT::Blackboard::Ptr create_blackboard(BT::Blackboard::Ptr parent = {});

// 注册全部节点
// 做什么：把决策层用到的所有 BT 节点注册进工厂；节点通过端口读写每帧数据，通过 ctx 共享长期状态。
// 参数：
//   factory — BT 工厂（BehaviorTreeFactory 的引用）；必须先注册、之后才能从 XML 加载树，
//             同一个名字重复注册会抛异常，所以本函数整棵树只调用一次。
//   ctx — 所有节点共享的 Context（shared_ptr）；按值传入，被每个节点回调捕获，
//         因此它的生命周期必须覆盖整棵树（main 里由成员 shared_ptr 持有）。
// 返回值：无。
// 副作用：① 注册比赛门控、独立规则事实与任务条件/选点、RL观测/掩码/仲裁、按来源过滤，
//   以及执行节点 NavAction / AimAction / BuySupply / TunnelAction / Standby；
//   ② 注册动作本身不改 ctx；tick 时读写黑板端口及 ctx 的 plan / seq，
//   并通过 publish 发话题、通过 arbitration_hook / rl_untrusted_hook 打日志。
void register_nodes(BT::BehaviorTreeFactory& factory, std::shared_ptr<Context> ctx);

}  // namespace sentry_decide
