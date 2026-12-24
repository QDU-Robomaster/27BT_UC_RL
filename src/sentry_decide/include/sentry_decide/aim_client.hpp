#pragma once

#include <chrono>

#include "sentry_decide/aim_debounce.hpp"
#include "sentry_decide/aim_executor.hpp"

namespace sentry_decide
{
// 长期持有的决策侧 C 接口。内容去重和 request_id 不依赖 Decision 树实例。
class AimClient
{
 public:
  using Command = AimExecutor::Command;
  using Receipt = AimExecutor::Receipt;
  explicit AimClient(rclcpp::Node& node);
  // 内容变化才生成编号；DDS 尚未发现 C 时保留新意图，后续提交或定时补发再发布。
  bool submit(int target_type, int target_id, bool fire, bool free_fire);
  bool republish_pending();
  // 目标切换防抖：最小保持时长与每帧零延迟打破信号（Q91 禁火 / <4m 更近贴脸威胁）。
  void set_min_hold_s(double v);
  void set_break_context(bool q91_blocked, bool closer_threat);
  std::optional<Receipt> result() const;
  std::optional<Command> current_command() const;
  uint64_t current_request_id() const;

 private:
  mutable std::mutex mutex_;
  std::optional<Command> command_;
  std::optional<Receipt> result_;
  bool submitted_ = false;
  std::chrono::steady_clock::time_point last_sent_{};
  AimDebounceGate gate_;
  rclcpp::Publisher<Command>::SharedPtr intent_pub_;
  rclcpp::Subscription<Receipt>::SharedPtr result_sub_;
};
}  // namespace sentry_decide
