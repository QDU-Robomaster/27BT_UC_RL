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
  const double now_s = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  const bool commit = gate_.accept(target_type, target_id, fire, free_fire, now_s);
  const bool content_changed = !command_ || command_->target_type != target_type ||
      command_->target_id != target_id || command_->fire != fire || command_->free_fire != free_fire;
  if (commit && content_changed)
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
  last_sent_ = std::chrono::steady_clock::now();
  return true;
}

void AimClient::set_min_hold_s(double v)
{
  std::lock_guard<std::mutex> lock(mutex_);
  gate_.min_hold_s = v;
}

void AimClient::set_break_context(bool q91_blocked, bool closer_threat)
{
  std::lock_guard<std::mutex> lock(mutex_);
  gate_.break_q91 = q91_blocked;
  gate_.break_closer = closer_threat;
}

bool AimClient::republish_pending()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!command_ || result_.has_value() || intent_pub_->get_subscription_count() == 0) return false;
  const auto now = std::chrono::steady_clock::now();
  if (submitted_ && (now - last_sent_) < std::chrono::milliseconds(100)) return false;
  intent_pub_->publish(*command_);
  submitted_ = true;
  last_sent_ = now;
  return true;
}

std::optional<AimClient::Receipt> AimClient::result() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return result_;
}

std::optional<AimClient::Command> AimClient::current_command() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return command_;
}

uint64_t AimClient::current_request_id() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return command_ ? command_->request_id : 0ULL;
}
}  // namespace sentry_decide
