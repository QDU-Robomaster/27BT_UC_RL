// B（NavigationExecutor）的执行层：目标选择、过洞流程、操作手占用。
// 只做导航与折叠，不发速度；成败由导航 action 决定，B 不产生失败终态。
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>

#include "sentry_decide/navigation_core.hpp"
#include "sentry_decide/ports.hpp"
#include "sentry_decide/types.hpp"

namespace sentry_decide
{
namespace nav
{

constexpr uint8_t kChassisRotor = 2;
constexpr uint8_t kChassisFollow = 3;

// B 对外部世界的动作接口。真车由 RosNavIo 实现，测试用桩替换。
// 所有坐标均为 referee_field 系，单位 m；实现负责换算到导航地图系。
class NavIo
{
 public:
  virtual ~NavIo() = default;
  // 下发单个目标；实现内部先取消自己上一个未完成目标。
  virtual void submit_to_pose(const Vec2& field) = 0;
  // 一次提交多个目标，途中不停车；用于穿洞 [洞中心, 对侧对正点]。
  virtual void submit_through_poses(const std::vector<Vec2>& field) = 0;
  // 取消自己下发的导航目标。
  virtual void cancel_navigation() = 0;
  // 当前导航状态。B 只会看到 Idle / Running / Success。
  virtual GoalState nav_state() = 0;
  // 折叠（true）或展开（false）。
  virtual void fold_set(bool fold) = 0;
  virtual void chassis_mode_set(uint8_t mode) = 0;
  virtual double now_s() = 0;
};

// 每 tick 采集一次的输入快照。
struct NavInputs
{
  bool match_running = false;   // 比赛进行中
  bool referee_valid = false;   // 收到过裁判摘要
  bool referee_alive = false;   // 裁判链路正常
  bool out_of_combat = false;   // 脱战
  bool has_operator = false;    // 操作手坐标非零且链路正常
  Vec2 operator_field{};        // 操作手坐标，referee_field 系
  int fold = kFoldUnknown;      // 折叠状态
  int chassis_mode = -1;       // 最近一次模式反馈，-1 表示尚未收到
  bool pose_valid = false;      // 定位有效
  Vec2 pose_field{};            // 自身位置，referee_field 系
  double now_s = 0.0;
};

// 一次过洞的进行中状态。穿越期间区域冻结在这里，不看几何判区。
struct TunnelProgress
{
  bool active = false;
  int tunnel = -1;
  int entry_side = 0;        // 0/1：用 align[entry_side] 作为入口
  int exit_region = -1;      // 穿完要记到 current_region 的区域
  Vec2 entry{};
  Vec2 exit{};
  Vec2 center{};
  bool entry_arrived = false;
  bool crossing_started = false;
  bool exit_reached = false;
};

// 执行状态：当前目标、当前导航用途、过洞进度。
struct ExecState
{
  // 当前目标（决策点或操作手坐标解析后的结果）
  bool have_target = false;
  bool operator_target = false;   // 目标来自操作手
  int target_point = -1;          // 点表 ID；操作手目标为 -1
  Vec2 target_field{};
  int target_region = -1;
  std::vector<int> route;         // 决策给的途经点（同样是要到达的点）
  std::size_t route_index = 0;

  // 当前正在走的那一段（途经点或最终点）
  int stage_point = -1;
  Vec2 stage_field{};
  int stage_region = -1;

  int purpose = 0;                // 0 无 / 1 普通导航 / 2 进洞导航 / 3 穿洞
  bool nav_sent = false;          // 当前这一段是否已经下发过导航目标
  bool arrived = false;           // 当前这一段已到达
  TunnelProgress tunnel;
};

// B 的共享上下文，行为树各节点都通过它读写。
struct NavContext
{
  Config cfg;
  RegionMap regions;
  OperatorState op;
  ExecState ex;
  NavInputs in;
  int current_region = kOwnLow;
  int own_faction = 1;
  NavIo* io = nullptr;             // 真车或测试桩

  // 决策提交的目标（由 action 服务端写入，行为树消费）
  bool decision_active = false;  // 最新决策请求仍有效，操作手占用不消耗它
  bool goal_pending = false;
  int goal_point = -1;
  std::vector<int> goal_route;
  // 洞中收到的新目标先暂存，等当前洞展开及ROTOR确认后再生效。
  bool held = false;
  int held_point = -1;
  std::vector<int> held_route;

  // 本次 action 完成时回调，由服务端置为 succeeded。
  std::function<void()> finish_goal;
};

// 按点表查找点；找不到返回 nullptr。
const PointDef* find_point_def(const Config& cfg, int id);

// 区域路由：从 from 到 to 需要依次经过的洞下标；同区返回空。
std::vector<int> route_tunnels(const Config& cfg, int from, int to);

// 目标区域与当前区域不同（或正在过洞）就需要过洞。
bool needs_tunnel(const NavContext& ctx);

// 注册 B 的全部行为树节点。
void register_navigation_nodes(BT::BehaviorTreeFactory& factory, std::shared_ptr<NavContext> ctx);

}  // namespace nav
}  // namespace sentry_decide
