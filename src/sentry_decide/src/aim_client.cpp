#include "sentry_decide/aim_client.hpp"

#include <atomic>
#include <chrono>

namespace sentry_decide
{
namespace
{
std::atomic<std::uint64_t> next_request_id{static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count())};
}

AimClient::AimClient(rclcpp::Node& node)
{
  intent_pub_ = node.create_publisher<Command>("/aim_executor/intent", aim_qos());
  result_sub_ = node.create_subscription<Receipt>("/aim_executor/result", aim_qos(),
      [this](Receipt::ConstSharedPtr receipt) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (command_ && submitted_ && command_->request_id == receipt->request_id) result_ = *receipt;
      });
}

bool AimClient::submit(int target_type, int target_id, bool fire, bool free_fire)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!command_ || command_->target_type != target_type || command_->target_id != target_id ||
      command_->fire != fire || command_->free_fire != free_fire)
  {
    Command command;
    command.request_id = next_request_id.fetch_add(1);
    command.target_type = target_type;
    command.target_id = target_id;
    command.fire = fire;
    command.free_fire = free_fire;
    command_ = command;
    result_.reset();
    submitted_ = false;
  }
  if (submitted_ || intent_pub_->get_subscription_count() == 0) return false;
  intent_pub_->publish(*command_);
  submitted_ = true;
  return true;
}

std::optional<AimClient::Receipt> AimClient::result() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return result_;
}
}  // namespace sentry_decide
