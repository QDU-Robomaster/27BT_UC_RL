#include "sentry_decide/referee_client.hpp"

#include <atomic>
#include <chrono>

namespace sentry_decide
{
namespace
{
// 跨树/模式不重置；时间种子避免应用重启立刻重用上一进程的小编号。
std::atomic<std::uint64_t> next_request_id{static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count())};
}

RefereeClient::RefereeClient(rclcpp::Node& node)
{
  intent_pub_ = node.create_publisher<Intent>("/referee/intent", 10);
  state_sub_ = node.create_subscription<State>("/referee/state", 1,
      [this](State::ConstSharedPtr value) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = *value;
        if (value->game_progress != 4)
        {
          entries_.clear();
          active_ = {};
        }
      });
  result_sub_ = node.create_subscription<Result>("/referee/result", 10,
      [this](Result::ConstSharedPtr value) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto found = entries_.find(value->request_id);
        if (found == entries_.end() || !found->second.submitted ||
            found->second.intent.operation != value->operation || found->second.result) return;
        found->second.result = *value;
        auto& active = active_[slot(value->operation)];
        if (active == value->request_id) active.reset();
        // 旧代结果只用于释放在途状态，不能作为新树的业务结果。
        if (found->second.epoch != epoch_) entries_.erase(found);
      });
}

std::size_t RefereeClient::slot(std::uint8_t operation)
{
  return operation == Intent::POSTURE ? 2 : operation == Intent::REMOTE_HP ? 1 : 0;
}

std::optional<std::uint64_t> RefereeClient::enqueue(Intent intent)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ && state_->game_progress != 4) return std::nullopt;
  if (intent.operation < Intent::REMOTE_AMMO || intent.operation > Intent::POSTURE)
    return std::nullopt;
  auto& active = active_[slot(intent.operation)];
  if (active) return std::nullopt;
  intent.request_id = next_request_id.fetch_add(1);
  active = intent.request_id;
  entries_.emplace(intent.request_id, Entry{intent, epoch_, false, std::chrono::steady_clock::time_point{}, std::nullopt});
  return intent.request_id;
}

void RefereeClient::submit_pending()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ && state_->game_progress != 4) return;
  // DDS尚未匹配A时保留本地新意图，不把没有接收者的发布当作已提交。
  if (intent_pub_->get_subscription_count() == 0) return;
  const auto now = std::chrono::steady_clock::now();
  for (auto& item : entries_)
  {
    auto& entry = item.second;
    if (entry.result) continue;
    // 未提交的新意图仅限本代；已提交但未收到终态的旧代在途请求也继续按 100 ms 幂等补发，
    // 避免换代前后丢帧导致对应槽位整局保持 busy。
    if (entry.epoch != epoch_ && !entry.submitted) continue;
    if (!entry.submitted || (now - entry.last_sent) >= std::chrono::milliseconds(100))
    {
      intent_pub_->publish(entry.intent);
      entry.submitted = true;
      entry.last_sent = now;
    }
  }
}

bool RefereeClient::busy() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& active : active_) if (active) return true;
  return false;
}

bool RefereeClient::ammo_busy() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_[0].has_value();
}

bool RefereeClient::hp_busy() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_[1].has_value();
}

bool RefereeClient::posture_busy() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_[2].has_value();
}

bool RefereeClient::waiting() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& active : active_)
    if (active && entries_.at(*active).epoch == epoch_) return true;
  return false;
}

std::optional<RefereeClient::State> RefereeClient::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::vector<RefereeClient::Result> RefereeClient::results() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<Result> values;
  for (const auto& item : entries_)
    if (item.second.epoch == epoch_ && item.second.result) values.push_back(*item.second.result);
  return values;
}

void RefereeClient::begin_epoch(std::uint64_t epoch)
{
  std::lock_guard<std::mutex> lock(mutex_);
  epoch_ = epoch;
  for (auto it = entries_.begin(); it != entries_.end();)
  {
    if (it->second.result || !it->second.submitted)
    {
      auto& active = active_[slot(it->second.intent.operation)];
      if (active == it->first) active.reset();
      it = entries_.erase(it);
    }
    else ++it;  // 已提交的旧请求继续等A终态，期间不接受同槽重复购买。
  }
}
}  // namespace sentry_decide
