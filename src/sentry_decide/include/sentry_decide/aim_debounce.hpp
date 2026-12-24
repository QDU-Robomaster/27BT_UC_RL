#pragma once

namespace sentry_decide {
// 决策侧"提交给 AimClient"处的目标切换防抖（纯逻辑，无 ROS）。
// 只拖延"两个均有效可打的指定敌车目标(target_type==1, fire==true, free_fire 不变)
// 之间的互跳"，最小保持 min_hold_s。以下情况零延迟打破、立即提交：
//   - 停火(fire==false)/free_fire/前哨(target_type!=1)意图：不构成有效目标互跳；
//   - 开火许可 false->true 上升沿（内部检测）；
//   - 当前保持目标触发 Q91 禁火（break_q91，调用方每帧喂）；
//   - 出现 <4m 且更近的贴脸敌车（break_closer，调用方每帧喂）。
// 三级安全撤火/自动防御档位变化与 keep_fire==false 都由调用方下发停火或 type==0
// 意图，天然不走防抖。A 执行器节点内部稳锁/反转/禁转逻辑不受影响。
struct AimDebounceGate {
  double min_hold_s = 0.35;
  bool break_q91 = false;
  bool break_closer = false;

  // 返回 true=立即提交新意图；false=防抖期内保持旧目标。now_s 为单调秒。
  // 调用方仅在返回 true 且内容变化时生成新指令；返回 false 时继续发旧指令。
  bool accept(int type, int id, bool fire, bool free_fire, double now_s) {
    const bool changed = !has_ || type != type_ || id != id_ || fire != fire_ || free_fire != free_;
    if (!changed) return true;  // 内容相同走重发，不算切换
    const bool switching_valid_target =
        type == 1 && fire && has_ && type_ == 1 && fire_ && free_fire == free_ && id != id_;
    const bool fire_rising = fire && !fire_;
    const bool broke = break_q91 || break_closer || fire_rising;
    if (switching_valid_target && min_hold_s > 0.0 && !broke && (now_s - last_switch_s_) < min_hold_s)
      return false;
    if (!has_ || type != type_ || id != id_) last_switch_s_ = now_s;
    has_ = true; type_ = type; id_ = id; fire_ = fire; free_ = free_fire;
    return true;
  }

 private:
  bool has_ = false;
  int type_ = 0, id_ = 0;
  bool fire_ = false, free_ = false;
  double last_switch_s_ = 0.0;
};
}  // namespace sentry_decide
