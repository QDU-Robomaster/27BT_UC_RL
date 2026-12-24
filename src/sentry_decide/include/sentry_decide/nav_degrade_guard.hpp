// 纯 C++ 导航降级保护状态机（零 ROS 依赖；与 BBT 同构）。
// 只基于决策侧可观测的物理事实（/sentry_pose、nav_phase、目标到达与可选 nav_ready/nav_status_stale）判断位移停滞，
// 防止导航进程掉线/假死/拒单时无限换点、浪费 MOVE 姿态或错过保命远程补给。
#pragma once

#include <cstdint>

namespace sentry_decide
{

struct NavDegradeConfig
{
  bool enabled = true;
  double stall_sec = 10.0;
  double progress_dist_m = 0.25;
  double pose_stale_sec = 2.0;
  int max_alt_attempts = 2;
  double recover_dist_m = 0.35;
  double retry_backoff_sec = 2.0;
};

enum class NavDegradeMode : uint8_t
{
  Normal = 0,
  StalledTryAlt = 1,
  DegradedTurret = 2,
};

struct NavHealthInput
{
  double now_sec = 0.0;
  bool match_running = false;
  uint8_t nav_phase = 0;  // 0 空闲 / 1 普通导航 / 2 过洞 / 3 操作手占用
  bool has_active_goal = false;
  int32_t active_target_id = -1;
  bool active_target_reached = false;
  bool has_pose = false;
  double pose_x = 0.0;
  double pose_y = 0.0;
  double pose_age_sec = 0.0;
  bool nav_ready = true;
  bool nav_status_stale = false;  // /navigation_executor/phase 长时间未更新（B 进程自身可能已挂在 phase=0）
};

struct NavDegradeOutput
{
  NavDegradeMode mode = NavDegradeMode::Normal;
  bool request_alt_target = false;
  int alt_attempts_used = 0;
  bool freeze_target = false;
  bool forbid_move_posture = false;
  bool allow_emergency_remote_heal = false;
};

// 远程回血金币代价：50 + ceil(clamp(420 - stage_remain_time, 0, 420) / 60 * 20)。
int remote_heal_cost_gold(double stage_remain_time_s);

// 降级原地炮台模式下的姿态选择（严禁返回 3 MOVE）：低血或受击 -> 2 DEFENCE，交战 -> 1 ATTACK，脱战 -> 2 DEFENCE。
uint8_t degraded_posture_code(bool low_hp, bool under_fire, bool engaged);

class NavDegradeGuard
{
public:
  void reset();
  NavDegradeOutput update(const NavHealthInput& input, const NavDegradeConfig& cfg);
  // 当前区域已无新的安全备选点时调用，立即切入 DegradedTurret，不再空等剩余 alt 窗口。
  void notify_alt_unavailable();
  NavDegradeMode mode() const { return mode_; }
  int alt_attempts_used() const { return alt_attempts_used_; }

private:
  NavDegradeMode mode_ = NavDegradeMode::Normal;
  bool has_anchor_ = false;
  double anchor_x_ = 0.0;
  double anchor_y_ = 0.0;
  bool has_stall_since_ = false;
  double stall_since_sec_ = 0.0;
  int alt_attempts_used_ = 0;
};

}  // namespace sentry_decide
