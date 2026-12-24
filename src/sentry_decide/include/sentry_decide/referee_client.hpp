#pragma once

#include <array>
#include <chrono>
#include <map>
#include <mutex>
#include <optional>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rm2027_interfaces/msg/referee_intent.hpp>
#include <rm2027_interfaces/msg/referee_result.hpp>
#include <rm2027_interfaces/msg/referee_state.hpp>

namespace sentry_decide
{
// 应用长期持有的A话题客户端；不持有A的队列、固定目标或计时器。
class RefereeClient
{
 public:
  using Intent = rm2027_interfaces::msg::RefereeIntent;
  using Result = rm2027_interfaces::msg::RefereeResult;
  using State = rm2027_interfaces::msg::RefereeState;
  explicit RefereeClient(rclcpp::Node& node);
  std::optional<std::uint64_t> enqueue(Intent intent);
  void submit_pending();
  bool busy() const;
  bool ammo_busy() const;
  bool hp_busy() const;
  bool posture_busy() const;
  bool waiting() const;
  std::optional<State> state() const;
  std::vector<Result> results() const;
  void begin_epoch(std::uint64_t epoch);

 private:
  struct Entry
  {
    Intent intent;
    std::uint64_t epoch;
    bool submitted = false;
    std::chrono::steady_clock::time_point last_sent{};
    std::optional<Result> result;
  };
  static std::size_t slot(std::uint8_t operation);
  mutable std::mutex mutex_;
  std::uint64_t epoch_ = 0;
  std::optional<State> state_;
  std::map<std::uint64_t, Entry> entries_;
  std::array<std::optional<std::uint64_t>, 3> active_{};
  rclcpp::Publisher<Intent>::SharedPtr intent_pub_;
  rclcpp::Subscription<State>::SharedPtr state_sub_;
  rclcpp::Subscription<Result>::SharedPtr result_sub_;
};
}  // namespace sentry_decide
