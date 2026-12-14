#include "sentry_decide/navigation_ros.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "rm2027_interfaces/action/navigation_target.hpp"
#include "rm2027_interfaces/msg/referee_state.hpp"
#include "sentry_decide/config_loader.hpp"
#include "sentry_decide/core.hpp"
#include "sentry_decide/navigation_executor.hpp"

namespace sentry_decide
{
namespace nav
{
namespace
{
using ToPose = nav2_msgs::action::NavigateToPose;
using Through = nav2_msgs::action::NavigateThroughPoses;
}  // namespace

// 把 B 的动作落到 Nav2 action 客户端和折叠话题上。
class RosNavIo : public NavIo
{
 public:
  RosNavIo(rclcpp::Node& node, const FrameTransform& nav_to_field)
      : node_(node), nav_to_field_(nav_to_field)
  {
    to_pose_ = rclcpp_action::create_client<ToPose>(&node_, "/navigate_to_pose");
    through_ = rclcpp_action::create_client<Through>(&node_, "/navigate_through_poses");
    fold_pub_ = node_.create_publisher<std_msgs::msg::UInt8>("/fold_cmd", 10);
    chassis_mode_pub_ = node_.create_publisher<std_msgs::msg::UInt8>("/chassis_mode_cmd", 10);
  }

  void submit_to_pose(const Vec2& field) override
  {
    cancel_navigation();
    pending_ = {field};
    pending_through_ = false;
    nav_state_ = kGoalRunning;
    dispatch_pending();
  }

  void dispatch_pending()
  {
    if (pending_.empty() || !nav_to_field_.enabled) return;
    if (pending_through_)
    {
      if (!through_->action_server_is_ready()) return;
      send_through();
      return;
    }
    if (!to_pose_->action_server_is_ready()) return;
    const Vec2 field = pending_.front();
    pending_.clear();
    const auto generation = generation_;
    ToPose::Goal goal;
    goal.pose = make_pose(field);
    nav_state_ = kGoalRunning;
    rclcpp_action::Client<ToPose>::SendGoalOptions opt;
    opt.goal_response_callback = [this, generation](const rclcpp_action::ClientGoalHandle<ToPose>::SharedPtr& h) {
      if (generation != generation_)
      {
        if (h) to_pose_->async_cancel_goal(h);
        return;
      }
      if (!h)
      {
        RCLCPP_ERROR(node_.get_logger(), "Nav2 拒绝导航目标");
        nav_state_ = kGoalIdle;
        return;
      }
      to_handle_ = h;
    };
    opt.result_callback = [this, generation](const rclcpp_action::ClientGoalHandle<ToPose>::WrappedResult& r) {
      if (generation != generation_) return;
      to_handle_.reset();
      nav_state_ = r.code == rclcpp_action::ResultCode::SUCCEEDED ? kGoalSuccess : kGoalIdle;
    };
    to_pose_->async_send_goal(goal, opt);
  }

  void submit_through_poses(const std::vector<Vec2>& field) override
  {
    cancel_navigation();
    pending_ = field;
    pending_through_ = true;
    nav_state_ = kGoalRunning;
    dispatch_pending();
  }

  void send_through()
  {
    const auto generation = generation_;
    Through::Goal goal;
    for (const auto& p : pending_) goal.poses.push_back(make_pose(p));
    pending_.clear();
    nav_state_ = kGoalRunning;
    rclcpp_action::Client<Through>::SendGoalOptions opt;
    opt.goal_response_callback =
        [this, generation](const rclcpp_action::ClientGoalHandle<Through>::SharedPtr& h) {
          if (generation != generation_)
          {
            if (h) through_->async_cancel_goal(h);
            return;
          }
          if (!h)
          {
            RCLCPP_ERROR(node_.get_logger(), "Nav2 拒绝穿洞目标");
            nav_state_ = kGoalIdle;
            return;
          }
          through_handle_ = h;
        };
    opt.result_callback = [this, generation](const rclcpp_action::ClientGoalHandle<Through>::WrappedResult& r) {
      if (generation != generation_) return;
      through_handle_.reset();
      nav_state_ = r.code == rclcpp_action::ResultCode::SUCCEEDED ? kGoalSuccess : kGoalIdle;
    };
    through_->async_send_goal(goal, opt);
  }

  void cancel_navigation() override
  {
    ++generation_;
    pending_.clear();
    if (to_handle_) to_pose_->async_cancel_goal(to_handle_);
    if (through_handle_) through_->async_cancel_goal(through_handle_);
    to_handle_.reset();
    through_handle_.reset();
    nav_state_ = kGoalIdle;
  }

  GoalState nav_state() override { return nav_state_; }

  void fold_set(bool fold) override
  {
    std_msgs::msg::UInt8 msg;
    msg.data = fold ? 1 : 2;
    fold_pub_->publish(msg);
  }

  void chassis_mode_set(uint8_t mode) override
  {
    std_msgs::msg::UInt8 msg;
    msg.data = mode;
    chassis_mode_pub_->publish(msg);
  }

  double now_s() override { return node_.now().seconds(); }

 private:
  // decision -> map is the inverse of the persisted similarity calibration.
  geometry_msgs::msg::PoseStamped make_pose(const Vec2& decision) const
  {
    const Vec2 map = inverse_frame_transform(decision, nav_to_field_);
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = node_.now();
    msg.header.frame_id = "map";
    msg.pose.position.x = map.x;
    msg.pose.position.y = map.y;
    msg.pose.orientation.w = 1.0;
    return msg;
  }

  rclcpp::Node& node_;
  FrameTransform nav_to_field_;
  rclcpp_action::Client<ToPose>::SharedPtr to_pose_;
  rclcpp_action::Client<Through>::SharedPtr through_;
  rclcpp_action::ClientGoalHandle<ToPose>::SharedPtr to_handle_;
  rclcpp_action::ClientGoalHandle<Through>::SharedPtr through_handle_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr fold_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr chassis_mode_pub_;
  uint64_t generation_ = 0;
  std::vector<Vec2> pending_;
  bool pending_through_ = false;
  GoalState nav_state_ = kGoalIdle;
};

// B 节点：加载几何、订阅输入、提供 action、按固定频率推进执行树。
class NavigationExecutor : public rclcpp::Node
{
 public:
  using Target = rm2027_interfaces::action::NavigationTarget;
  using TargetHandle = rclcpp_action::ServerGoalHandle<Target>;

  explicit NavigationExecutor(const rclcpp::NodeOptions& options)
      : rclcpp::Node("navigation_executor", options)
  {
    const auto share = ament_index_cpp::get_package_share_directory("sentry_decide");
    const std::string cfg_path = declare_parameter<std::string>("config", share + "/config/decision.yaml");
    ctx_ = std::make_shared<NavContext>();
    ctx_->own_faction = 1;  // Region geometry is always the own-side template.

    const LoadResult lr = load_config(cfg_path, ctx_->cfg);
    if (!lr.ok) throw std::runtime_error("B 配置加载失败: " + lr.error);

    std::string err;
    const std::filesystem::path dir =
        std::filesystem::path(ctx_->cfg.geometry_dir) / "rmuc2027-region-partition.yaml";
    if (!ctx_->regions.load(dir.string(), err))
      throw std::runtime_error("B 区域划分加载失败: " + err);
    ctx_->current_region = ctx_->cfg.start_region;

    const FrameTransform to_field =
        ctx_->cfg.nav_to_field;
    io_ = std::make_shared<RosNavIo>(*this, to_field);
    ctx_->io = io_.get();

    // 发布决策视角的位姿给决策层订阅
    decision_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>("/sentry_pose", 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this, to_field](nav_msgs::msg::Odometry::SharedPtr m) {
          const Vec2 nav{m->pose.pose.position.x, m->pose.pose.position.y};
          if (!to_field.enabled || m->header.frame_id != "map" ||
              !std::isfinite(nav.x) || !std::isfinite(nav.y))
          {
            ctx_->in.pose_valid = false;
            return;
          }

          const Vec2 decision = apply_frame_transform(nav, to_field);

          ctx_->in.pose_field = decision;
          ctx_->in.pose_valid = true;

          // 发布决策视角的位姿给决策层
          auto pose_msg = std::make_shared<nav_msgs::msg::Odometry>();
          pose_msg->header = m->header;
          pose_msg->header.frame_id = "decision";
          pose_msg->pose.pose.position.x = decision.x;
          pose_msg->pose.pose.position.y = decision.y;
          pose_msg->pose.pose.position.z = 0.0;
          // Left-multiply the map quaternion by the calibration yaw rotation.
          const auto& q = m->pose.pose.orientation;
          const double half = deg2rad(to_field.dyaw_deg) / 2.0;
          const double c = std::cos(half), s = std::sin(half);
          auto& out = pose_msg->pose.pose.orientation;
          out.x = c * q.x - s * q.y;
          out.y = c * q.y + s * q.x;
          out.z = c * q.z + s * q.w;
          out.w = c * q.w - s * q.z;
          decision_pose_pub_->publish(*pose_msg);
        });
    ref_sub_ = create_subscription<rm2027_interfaces::msg::RefereeState>(
        "/referee/state", 10, [this](rm2027_interfaces::msg::RefereeState::SharedPtr m) {
          auto& in = ctx_->in;
          in.referee_valid = true;
          in.referee_alive = m->referee_alive != 0;
          in.out_of_combat = m->out_of_combat != 0;
          in.match_running = m->game_progress == 4;
          in.has_operator =
              m->referee_alive != 0 && m->has_operator_target;
          in.operator_field = Vec2{m->operator_target_x, m->operator_target_y};
        });
    chassis_mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/chassis_mode", 10, [this](std_msgs::msg::UInt8::SharedPtr m) {
          ctx_->in.chassis_mode = m->data;
        });
    fold_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/fold_state", 10, [this](std_msgs::msg::UInt8::SharedPtr m) { ctx_->in.fold = m->data; });
    phase_pub_ = create_publisher<std_msgs::msg::UInt8>("/navigation_executor/phase", 10);

    register_navigation_nodes(factory_, ctx_);
    factory_.registerBehaviorTreeFromFile(share + "/trees/navigation_executor.xml");
    tree_ = factory_.createTree("NavigationExecutor");

    server_ = rclcpp_action::create_server<Target>(
        this, "/navigation_executor/navigate",
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const Target::Goal> goal) {
          if (find_point_def(ctx_->cfg, goal->target_point_id) == nullptr ||
              std::any_of(goal->route_point_ids.begin(), goal->route_point_ids.end(),
                          [this](int id) { return find_point_def(ctx_->cfg, id) == nullptr; }))
          {
            RCLCPP_ERROR(get_logger(), "拒绝目标 %d：点 ID 不在点表里", goal->target_point_id);
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<TargetHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<TargetHandle> h) { on_accepted(h); });

    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "NavigationExecutor 就绪：%zu 点 / %zu 洞", ctx_->cfg.points.size(),
                ctx_->cfg.tunnels.size());
  }

 private:
  void on_accepted(const std::shared_ptr<TargetHandle> handle)
  {
    // 释放旧请求最后一个引用：rclcpp_action 的析构契约会将未结束请求置为 CANCELED。
    ctx_->finish_goal = {};
    held_handle_.reset();
    held_handle_ = handle;
    const auto goal = handle->get_goal();
    ctx_->goal_point = goal->target_point_id;
    ctx_->goal_route.assign(goal->route_point_ids.begin(), goal->route_point_ids.end());
    ctx_->decision_active = true;
    ctx_->goal_pending = true;
    ctx_->finish_goal = [weak = std::weak_ptr<TargetHandle>(handle)]() {
      if (auto h = weak.lock(); h && h->is_executing())
        h->succeed(std::make_shared<Target::Result>());
    };
  }

  void tick()
  {
    ctx_->in.now_s = now().seconds();
    if (!ctx_->in.match_running)
    {
      ctx_->decision_active = false;
      ctx_->goal_pending = false;
      ctx_->held = false;
      ctx_->finish_goal = {};
      held_handle_.reset();  // 比赛结束属于取消，析构使未完成 action 返回 CANCELED
      operator_release(ctx_->op);
    }
    if (held_handle_ && held_handle_->is_canceling())
    {
      ctx_->decision_active = false;
      ctx_->goal_pending = false;
      ctx_->held = false;
      ctx_->finish_goal = {};
      held_handle_->canceled(std::make_shared<Target::Result>());
      held_handle_.reset();
    }

    tree_.tickOnce();
    io_->dispatch_pending();
    if (held_handle_ && !held_handle_->is_active())
    {
      ctx_->finish_goal = {};
      held_handle_.reset();
    }

    std_msgs::msg::UInt8 phase;
    // 洞外前往入口对正点期间保持 Operator(3)/Normal(1) 允许开火；到达入口后（SetFollow..SetRotor）才报 phase=2 禁火。
    if (ctx_->ex.tunnel.active && ctx_->ex.tunnel.entry_arrived) phase.data = kNavPhaseTunnel;
    else if (ctx_->op.active) phase.data = kNavPhaseOperator;
    else if (ctx_->ex.have_target) phase.data = kNavPhaseNormal;
    else phase.data = kNavPhaseIdle;
    phase_pub_->publish(phase);
    if (held_handle_ && held_handle_->is_executing())
    {
      auto feedback = std::make_shared<Target::Feedback>();
      feedback->phase = phase.data;
      held_handle_->publish_feedback(feedback);
    }
  }

  std::shared_ptr<NavContext> ctx_;
  std::shared_ptr<RosNavIo> io_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  rclcpp_action::Server<Target>::SharedPtr server_;
  std::shared_ptr<TargetHandle> held_handle_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<rm2027_interfaces::msg::RefereeState>::SharedPtr ref_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr fold_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr chassis_mode_sub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr phase_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr decision_pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

std::shared_ptr<rclcpp::Node> make_navigation_executor(const rclcpp::NodeOptions& options)
{
  return std::make_shared<NavigationExecutor>(options);
}

}  // namespace nav
}  // namespace sentry_decide
