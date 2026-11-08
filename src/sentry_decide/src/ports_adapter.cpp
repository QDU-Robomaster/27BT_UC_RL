// ROS 适配层实现（占位接口，见头文件顶部说明）
//
// 名词对照（本文件里第一次出现的英文缩写，在这里统一解释一次）：
//   ROS 2 — Robot Operating System 2，机器人操作系统；本层只做话题收发，不含决策
//   QoS 深度 — publisher/subscription 的发送/接收缓冲队列长度（下面默认 10，云台角用 50）
//   BT — BehaviorTree，行为树；本层不感知行为树，只实现 Ports 抽象接口
//   RL — Reinforcement Learning，强化学习；13 个整数的高层决策由 RL 出，本层不涉及
//   Guard — 安全过滤层；它读本层缓存的状态，过滤动作不在本文件做
//   HP — Hit Point，血量；ID — 装甲板/机器人编号；ms — 毫秒；us — 微秒
//   yaw — 绕 Z 轴的偏航角，单位 rad（弧度）；quaternion — 四元数 (x, y, z, w)
//   odom — Odometry，导航定位位姿，出生点对应的 map 坐标系，单位 m
#include "sentry_decide/ports_adapter.hpp"
#include "sentry_decide/core.hpp"

// 多数端口仍用临时的标准消息；雷达端口改用带类型的快照消息。
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace sentry_decide
{
namespace
{

// 把四元数转成偏航角（yaw），只取平面朝向。
// 做什么：用 odom 姿态四元数算出 map 系下的车头朝向，供导航/云台对正判断使用。
// 参数：
//   x — 四元数 x 分量，无量纲，直接取 odom.pose.pose.orientation.x
//   y — 四元数 y 分量，无量纲，直接取 odom.pose.pose.orientation.y
//   z — 四元数 z 分量，无量纲，直接取 odom.pose.pose.orientation.z
//   w — 四元数 w 分量（实部），无量纲；要求调用方给的已是归一化四元数
// 返回：偏航角，单位 rad，范围 (-π, π]，0 指 map 系 +x 方向，逆时针为正
// 副作用：无，纯函数，不改任何状态
double yaw_from_quaternion(double x, double y, double z, double w)  // x,y,z,w — 四元数分量
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

}  // namespace

// 构造函数：把 Ports 抽象接口接到具体 ROS 2 话题上。
// 做什么：保存节点指针与配置，创建全部 publisher（10 个），再订阅上位机/导航/裁判/
//         自瞄/雷达的状态话题（7 个），回调统一加锁写进本对象的缓存字段。
// 参数：
//   node — 属主的 ROS 2 节点指针，非空，publisher/subscription 都挂在它名下；
//          生命周期必须长于本对象（本对象只存裸指针，不接管所有权）
//   cfg — 话题名与校准参数（RosPortsConfig），默认值见头文件；一般直接传默认构造的
//         配置，接口组换话题名时只改它
// 返回：无（构造函数，构造完成即完成注册）
// 副作用：
//   - 在 node 上创建 10 个 publisher、7 个 subscription；
//   - 数据到达时回调会整段加锁写：pose_ / nav_state_ / gimbal_rel_ / fold_state_ /
//     ref_ / aim_ / 雷达目标快照；
//   - 末尾打一条 INFO 日志，把四个关键话题名打印出来，方便现场核对接线。
RosPorts::RosPorts(rclcpp::Node* node, const RosPortsConfig& cfg) : node_(node), cfg_(cfg)
{
  if (cfg_.own_faction != 1 && cfg_.own_faction != 2)
    throw std::invalid_argument("RosPorts requires manually configured own_faction: 1 red / 2 blue");
  // ROS 回调占位符 _1；本文件回调都写成 lambda，这里保留不影响编译
  using std::placeholders::_1;

  // ---------------- publisher 一览（队列深度统一 10） ----------------
  //   goal_pub_      PoseStamped  导航目标点，map 系（cfg_.nav_goal_topic）
  //   cancel_pub_    Empty        取消当前导航目标
  //   vel_pub_       Twist        底盘速度（vx, vy, w），车体系
  //   mode_pub_      Int32        底盘模式（0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW）
  //   spin_pub_      Float32      小陀螺目标角速度，rad/s
  //   gimbal_pub_    Float32MultiArray(9) 云台目标角 rol,pit,yaw + 一二阶导（当前决策层不主动发）
  //   fold_pub_      UInt8        折叠指令（0 保持 / 1 折叠 / 2 展开）
  //   buy_ammo_pub_  Int32        买弹意图，单位「发」
  //   buy_hp_pub_    Int32        买血意图，单位「点」
  //   aim_pub_       Int32MultiArray(4) 自瞄指令 [type, id, fire, free_fire]
  //
  // 先按顺序登记所有链路（出 → 入），这样 /sentry/iface_status 里的表格顺序是固定的，
  // 现场看表时不需要每次都重新找位置。
  register_link("nav_goal", cfg_.nav_goal_topic, "geometry_msgs/msg/PoseStamped", true);
  register_link("nav_cancel", cfg_.nav_cancel_topic, "std_msgs/msg/Empty", true);
  register_link("cmd_vel", cfg_.cmd_vel_topic, "geometry_msgs/msg/Twist", true);
  register_link("move_mode", cfg_.chassis_mode_topic, "std_msgs/msg/Int32", true);
  register_link("cmd_spin", cfg_.spin_topic, "std_msgs/msg/Float32", true);
  register_link("gimbal_target", cfg_.gimbal_target_topic,
                "std_msgs/msg/Float32MultiArray", true);
  register_link("fold_cmd", cfg_.fold_cmd_topic, "std_msgs/msg/UInt8", true);
  register_link("buy_ammo", cfg_.buy_ammo_topic, "std_msgs/msg/Int32", true);
  register_link("buy_hp", cfg_.buy_hp_topic, "std_msgs/msg/Int32", true);
  register_link("aim_cmd", cfg_.aim_cmd_topic, "std_msgs/msg/Int32MultiArray", true);
  register_link("nav_status", cfg_.nav_status_topic, "std_msgs/msg/Int32", false);
  register_link("odom", cfg_.odom_topic, "nav_msgs/msg/Odometry", false);
  register_link("region", cfg_.region_topic, "std_msgs/msg/Int32", false);
  register_link("gimbal_angle", cfg_.gimbal_angle_topic, "std_msgs/msg/Float32", false);
  register_link("fold_state", cfg_.fold_state_topic, "std_msgs/msg/Int32", false);
  register_link("referee", cfg_.referee_topic, "std_msgs/msg/Float64MultiArray", false);
  register_link("aim_targets", cfg_.aim_targets_topic, "std_msgs/msg/Float64MultiArray", false);
  register_link("radar", cfg_.radar_topic,
                "rm2026_vision_interface/msg/SentryRadarSnapshot", false);
  register_link("data_source", cfg_.data_source_topic, "std_msgs/msg/String", false);
  link_win_start_s_ = now_s();

  // 数据源声明订阅：**两种模式都建**。理由有两个：
  //   1) 接口表要诚实——注册了这条链路就得真有数据流，否则看板上永远是"从未"，
  //      分不清是"没接"还是"没启用"；
  //   2) 仿真模式下也需要知道"谁在喂我"，只是不动手（guard_enabled_ 为 false）。
  source_sub_ = node_->create_subscription<std_msgs::msg::String>(
      cfg_.data_source_topic, 10,
      [this](std_msgs::msg::String::SharedPtr m)  // m — 数据源声明，如 "sim"
      {
        const bool is_sim = (m->data == "sim");  // 只认小写精确匹配，别把 SIM/simulation 算进来
        bool guard = false;
        {
          std::lock_guard<std::mutex> lock(mtx_);
          note_rx_locked("data_source");
          if (is_sim)
          {
            sim_source_seen_ = true;
            guard = guard_enabled_;
            if (guard) ref_.valid = false;  // 关键：让 Guard 按「裁判不可信」停车
          }
        }
        if (guard)
        {
          RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                "收到数据源声明 \"sim\"：实车模式下禁止仿真数据驱动本车，"
                                "已作废裁判快照并停车。请检查是否误启动了 tools/arena_ros_bridge.py");
        }
      });

  goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(cfg_.nav_goal_topic, 10);
  cancel_pub_ = node_->create_publisher<std_msgs::msg::Empty>(cfg_.nav_cancel_topic, 10);
  vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(cfg_.cmd_vel_topic, 10);
  mode_pub_ = node_->create_publisher<std_msgs::msg::Int32>(cfg_.chassis_mode_topic, 10);
  spin_pub_ = node_->create_publisher<std_msgs::msg::Float32>(cfg_.spin_topic, 10);
  gimbal_pub_ =
      node_->create_publisher<std_msgs::msg::Float32MultiArray>(cfg_.gimbal_target_topic, 10);
  fold_pub_ = node_->create_publisher<std_msgs::msg::UInt8>(cfg_.fold_cmd_topic, 10);
  buy_ammo_pub_ = node_->create_publisher<std_msgs::msg::Int32>(cfg_.buy_ammo_topic, 10);
  buy_hp_pub_ = node_->create_publisher<std_msgs::msg::Int32>(cfg_.buy_hp_topic, 10);
  aim_pub_ = node_->create_publisher<std_msgs::msg::Int32MultiArray>(cfg_.aim_cmd_topic, 10);
  purchase_pub_ = node_->create_publisher<rm2027_interfaces::msg::SentryCommand>("/referee/sentry_command", 10);
  purchase_timer_ = node_->create_wall_timer(std::chrono::milliseconds(200), [this]() { service_purchase(); });

  // 订阅导航状态。m — 导航侧回报的状态码（Int32）。
  // 副作用：加锁更新 nav_state_（kGoalIdle/kGoalRunning/kGoalSuccess/kGoalFailure）。
  // TODO(接口组)：导航状态建议改为 Nav2 action 结果；这里是临时契约
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Int32>(
      cfg_.nav_status_topic, 10, [this](std_msgs::msg::Int32::SharedPtr m) {  // m — 状态码
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("nav_status");
        switch (m->data)
        {
          case 0: nav_state_ = kGoalIdle; break;
          case 1: nav_state_ = kGoalRunning; break;
          case 2: nav_state_ = kGoalSuccess; break;
          default: nav_state_ = kGoalFailure; break;
        }
      }));

  // 订阅"当前所在区域"。m — 区域码（Int32）：0 own_low / 1 own_high / 2 mid /
  // 3 enemy_low / 4 enemy_high；-1 = 定位侧明确说不知道。**区域只有定位侧知道**，
  // 决策层不按坐标自己猜，否则会和导航的理解不一致。
  // 副作用：加锁写 region_（越界值按 -1 处理，宁可当未知也不要塞一个假区域）。
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Int32>(
      cfg_.region_topic, 10, [this](std_msgs::msg::Int32::SharedPtr m) {  // m — 区域码
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("region");
        region_ = (m->data >= 0 && m->data < kRegionCount) ? m->data : -1;
      }));

  // 订阅里程计。m — Odometry 消息，只取 pose.pose 里的位置和姿态。
  // 副作用：加锁写 pose_.x / pose_.y（map 系，m）、pose_.yaw（rad），
  //         并把 pose_.stamp_ms 填成本机到达时刻（与 now_s() 同基准），置 valid = true。
  subscriptions_.push_back(node_->create_subscription<nav_msgs::msg::Odometry>(
      cfg_.odom_topic, 10, [this](nav_msgs::msg::Odometry::SharedPtr m) {  // m — 里程计
        const auto& p = m->pose.pose.position;
        const auto& q = m->pose.pose.orientation;
        const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(norm) ||
            std::abs(norm - 1.0) > 0.05)
        {
          note_tx("odom", true);
          return;
        }
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("odom");
        if (!nav_to_field_.enabled) { pose_.valid = false; return; }
        const auto field = apply_frame_transform({p.x, p.y}, nav_to_field_);
        pose_.x = field.x;
        pose_.y = field.y;
        pose_.yaw = wrap_pi(yaw_from_quaternion(q.x, q.y, q.z, q.w) + deg2rad(nav_to_field_.dyaw_deg));
        pose_.stamp_ms = static_cast<uint32_t>(static_cast<uint64_t>(now_s() * 1000.0));
        pose_.valid = true;
      }));

  // 订阅云台 yaw 电机角。m — 电机绝对角，deg 或 rad 取决于电控侧。
  // 副作用：加锁写 gimbal_rel_（相对底盘偏航角，rad），已减掉 cfg_.gimbal_zero_offset。
  // 注意：这里假设电机角单位与 gimbal_zero_offset 一致，单位对不上会在配置里出问题。
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Float32>(
      cfg_.gimbal_angle_topic, 50, [this](std_msgs::msg::Float32::SharedPtr m) {  // m — 角度
        std::lock_guard<std::mutex> lock(mtx_);
        if (!std::isfinite(m->data)) return;
        note_rx_locked("gimbal_angle");
        gimbal_rel_ = static_cast<double>(m->data) - cfg_.gimbal_zero_offset;  // 减零位偏置
      }));

  // 订阅折叠状态。m — 状态码（Int32）：0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开，
  // 与 FoldState 枚举一一对应。副作用：加锁写 fold_state_（原样存，不做校验）。
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Int32>(
      cfg_.fold_state_topic, 10, [this](std_msgs::msg::Int32::SharedPtr m) {  // m — 折叠状态
        std::lock_guard<std::mutex> lock(mtx_);
        if (m->data < kFoldUnknown || m->data > kFoldUnfolded) return;
        note_rx_locked("fold_state");
        fold_state_ = m->data;
      }));

  // 订阅裁判摘要（临时契约，见头文件）。m — Float64MultiArray，至少 10 个元素，
  // 顺序：[game_progress, hp, hp_max, shots, coins, own_outpost_hp, outpost_state,
  //        outpost_state_valid, stage_remain_s, source_stamp_ms,
  //        (可选) own_base_hp, own_control_deg]。
  // 副作用：加锁整段覆盖 ref_（RefereeSnapshot）并置 ref_.valid = true；元素不足 10 个时
  //         记一次 dropped 并丢弃；只给 10 个时后两个局面量保持 -1（未知）。
  // 关键：ref_.stamp_ms 填的是**本机到达时刻**，不是消息里的 [9]。
  //       [9] 是发送方的采样时刻，存进 ref_.source_stamp_ms 只做对账；两者时钟基准不同，
  //       直接相减会算出天文数字的年龄，Guard 会把整台车按"裁判数据过期"停住。
  // TODO(接口组)：换成真实裁判消息（RobotStatus / GameStatus / 场地事件等）
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      cfg_.referee_topic, 10, [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {  // m — 裁判
        if (m->data.size() < 10 ||
            !std::all_of(m->data.begin(), m->data.end(), [](double v) { return std::isfinite(v); }) ||
            m->data[0] < 0 || m->data[0] > 5 || m->data[1] < 0 ||
            m->data[1] > 65535 || m->data[2] <= 0 || m->data[2] > 65535 ||
            m->data[3] < 0 || m->data[3] > 65535 || m->data[4] < -1 || m->data[4] > 65535 ||
            m->data[5] < -1 || m->data[5] > 65535 || m->data[6] < -1 || m->data[6] > 2 ||
            (m->data[7] != 0.0 && m->data[7] != 1.0) ||
            m->data[8] < 0 || m->data[8] > 65535 || m->data[9] < 0 || m->data[9] > UINT32_MAX ||
            (m->data.size() > 12 && (m->data[12] < 0 || m->data[12] > UINT32_MAX)) ||
            (m->data.size() > 13 && (m->data[13] < -1 || m->data[13] > 65535)))
        {
          note_tx("referee", true);  // 长度不够，记一次丢弃，方便现场发现"发错格式了"
          return;
        }
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("referee");
        ref_.game_progress = static_cast<int>(m->data[0]);  // [0] 比赛进程 0 未开始/4 进行中/5 结束
        ref_.hp = static_cast<int>(m->data[1]);             // [1] 己方当前血量
        ref_.hp_max = static_cast<int>(m->data[2]);         // [2] 己方血量上限
        ref_.shots = static_cast<int>(m->data[3]);          // [3] 本局剩余允许发弹数
        ref_.coins = static_cast<int>(m->data[4]);          // [4] 经济/金币，用于买弹买血
        ref_.own_outpost_hp = static_cast<int>(m->data[5]); // [5] 己方前哨血量
        ref_.outpost_state = static_cast<int>(m->data[6]);  // [6] 己方前哨占领状态码
        ref_.outpost_state_valid = m->data[7] == 1.0;       // [7] 非 0 表示前面状态码有效
        ref_.stage_remain_s = m->data[8];                   // [8] 当前阶段剩余时间，s
        ref_.source_stamp_ms = static_cast<uint32_t>(m->data[9]);  // [9] 发送方采样时刻，ms
        ref_.stamp_ms = static_cast<uint32_t>(static_cast<uint64_t>(now_s() * 1000.0));   // 本机到达时刻，判新鲜度用
        // [10] 己方基地血量、[11] 己方前哨控制度：可选，缺省就是未知（-1），不填 0
        base_hp_ = m->data.size() > 10 ? m->data[10] : -1.0;
        control_deg_ = m->data.size() > 11 ? m->data[11] : -1.0;
        ref_.source_age_ms = m->data.size() > 12 ? m->data[12] : 0.0;
        ref_.enemy_outpost_hp = m->data.size() > 13 ? static_cast<int>(m->data[13]) : -1;
        ref_.valid = !(guard_enabled_ && sim_source_seen_);
      }));

  // 自瞄跟踪列表（方案 A：由自瞄进程把 target_frame 序列化到 ROS）
  // m — Float64MultiArray：[count, 然后 count 组
  //                          (id, tracking, distance_m, bearing_body, stamp_us)]。
  // 副作用：加锁重写 aim_.count / aim_.valid / aim_.targets[0..n-1]；越界或元素不足时整包丢弃。
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      cfg_.aim_targets_topic, 10, [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {  // 跟踪表
        if (m->data.empty() || !std::isfinite(m->data[0]) || m->data[0] < 0 ||
            m->data[0] > 5 || m->data[0] != std::floor(m->data[0]))
        {
          note_tx("aim_targets", true);
          return;
        }
        const int n = static_cast<int>(m->data[0]);  // 目标个数，AimView 最多装 5 个
        if (static_cast<int>(m->data.size()) != 1 + n * 5 ||
            !std::all_of(m->data.begin(), m->data.end(), [](double v) { return std::isfinite(v); }))
        {
          note_tx("aim_targets", true);
          return;
        }
        std::lock_guard<std::mutex> lock(mtx_);
        for (int i = 0; i < n; ++i)
        {
          const size_t k = 1 + static_cast<size_t>(i) * 5;
          if (m->data[k] < 0 || m->data[k] > 65535 || m->data[k] != std::floor(m->data[k]) ||
              m->data[k + 2] < 0 || m->data[k + 4] < 0 || m->data[k + 4] >= 18446744073709551616.0)
            return;
        }
        note_rx_locked("aim_targets");
        aim_ = AimView{};
        aim_.count = n;
        aim_.valid = n > 0;
        for (int i = 0; i < n; ++i)
        {
          const size_t k = 1 + static_cast<size_t>(i) * 5;  // 第 i 组的起始下标，每组 5 个 double
          aim_.targets[i].id = static_cast<uint16_t>(m->data[k + 0]);     // +0 装甲/机器人编号
          aim_.targets[i].tracking = m->data[k + 1] != 0.0;              // +1 非 0 表示正在跟踪
          aim_.targets[i].distance_m = m->data[k + 2];                   // +2 距离 |position|，m
          aim_.targets[i].bearing_body = m->data[k + 3];                 // +3 车体系方位角，rad
          aim_.targets[i].stamp_us = static_cast<uint64_t>(m->data[k + 4]);  // +4 曝光时刻，us
        }
      }));

  // Typed referee topics supplement the legacy summary without inventing missing values.
  register_link("robot_hp", "/referee/robot_hp", "rm2027_interfaces/msg/RobotHP", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::RobotHP>(
      "/referee/robot_hp", 10, [this](rm2027_interfaces::msg::RobotHP::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        robot_hp_ = *msg;
        have_robot_hp_ = true;
        note_rx_locked("robot_hp");
      }));
  register_link("outpost_status", "/referee/outpost_status", "rm2027_interfaces/msg/OutpostStatus", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::OutpostStatus>(
      "/referee/outpost_status", 10, [this](rm2027_interfaces::msg::OutpostStatus::SharedPtr msg) {
        if ((msg->outpost_r_status_valid && (msg->outpost_r_status < 1 || msg->outpost_r_status > 4)) ||
            (msg->outpost_b_status_valid && (msg->outpost_b_status < 1 || msg->outpost_b_status > 4))) return;
        std::lock_guard<std::mutex> lock(mtx_);
        if (have_outpost_status_)
        {
          const uint32_t delta = msg->sample_seq - outpost_status_.sample_seq;
          if (delta == 0 || delta >= 0x80000000U)
          {
            return;
          }
        }
        outpost_status_ = *msg;
        have_outpost_status_ = true;
        note_rx_locked("outpost_status");
      }));
  register_link("field_event", "/referee/field_event", "rm2027_interfaces/msg/FieldEvent", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::FieldEvent>(
      "/referee/field_event", 10, [this](rm2027_interfaces::msg::FieldEvent::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        field_event_ = *msg;
        note_rx_locked("field_event");
      }));
  register_link("ground_robot_position", "/referee/ground_robot_position", "rm2027_interfaces/msg/GroundRobotPosition", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::GroundRobotPosition>(
      "/referee/ground_robot_position", 10, [this](rm2027_interfaces::msg::GroundRobotPosition::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        ground_pos_ = *msg;
        note_rx_locked("ground_robot_position");
      }));
  register_link("projectile_allowance", "/referee/projectile_allowance", "rm2027_interfaces/msg/ProjectileAllowance", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::ProjectileAllowance>(
      "/referee/projectile_allowance", 10, [this](rm2027_interfaces::msg::ProjectileAllowance::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        allowance_ = *msg;
        note_rx_locked("projectile_allowance");
      }));
  register_link("rfid", "/referee/rfid", "rm2027_interfaces/msg/RfidStatus", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::RfidStatus>(
      "/referee/rfid", 10, [this](rm2027_interfaces::msg::RfidStatus::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        rfid_ = *msg;
        note_rx_locked("rfid");
      }));
  register_link("sentry_info", "/referee/sentry_info", "rm2027_interfaces/msg/SentryInfo", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::SentryInfo>(
      "/referee/sentry_info", 10, [this](rm2027_interfaces::msg::SentryInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        sentry_info_ = *msg;
        note_rx_locked("sentry_info");
      }));
  register_link("robot_status", "/referee/robot_status", "rm2027_interfaces/msg/RobotStatus", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::RobotStatus>(
      "/referee/robot_status", 10, [this](rm2027_interfaces::msg::RobotStatus::SharedPtr) {
        std::lock_guard<std::mutex> lock(mtx_);
        // 只统计接口数据流；敌我身份来自开局人工配置。
        note_rx_locked("robot_status");
      }));

  register_link("radar_telemetry", "/referee/radar_telemetry", "rm2027_interfaces/msg/RadarTelemetry", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::RadarTelemetry>(
      "/referee/radar_telemetry", rclcpp::QoS(1).reliable(),
      [this](rm2027_interfaces::msg::RadarTelemetry::SharedPtr m) {
        if (m->header.frame_id != cfg_.radar_frame_id) return;
        constexpr int roles[4] = {1,3,4,7};
        constexpr int slots[4] = {0,1,2,4};
        const int base = cfg_.own_faction == 1 ? 100 : 0;
        std::array<Observation::Enemy,5> enemies{};
        for (size_t i=0;i<4;++i) {
          const auto& src=m->robots[i];
          if (src.official_robot_id != base+roles[i] ||
              (src.position_known && (!std::isfinite(src.x_m) || !std::isfinite(src.y_m) ||
               src.x_m<0 || src.x_m>28 || src.y_m<0 || src.y_m>15)) ||
              (src.visible && !src.position_known) ||
              (src.major_status_known && src.major_status>3)) return;
          auto& dst=enemies[slots[i]];
          dst.id=src.official_robot_id; dst.type=roles[i];
          dst.known=src.position_known; dst.visible=src.visible;
          if (src.position_known) dst.rel={src.x_m,src.y_m};
          dst.hp=src.hp_known ? src.hp : -1;
          dst.allowance=src.ammo_known ? src.ammo : -1;
          dst.buff_known=src.buff_known;
          if (src.buff_known) {
            dst.healing_buff=src.healing_buff; dst.cooling_buff=src.cooling_buff;
            dst.defence_buff=src.defence_buff; dst.negative_defence_buff=src.negative_defence_buff;
            dst.attack_buff=src.attack_buff;
          }
          dst.major_status=src.major_status_known ? src.major_status : -1;
          dst.alive_known=src.major_status_known || src.hp_known;
          dst.alive=src.major_status_known ? src.major_status!=1 : (!src.hp_known || src.hp>0);
        }
        if (m->sentry_posture_known && (m->sentry_posture<1 || m->sentry_posture>6)) return;
        std::lock_guard<std::mutex> lock(mtx_);
        if (radar_typed_active_ && radar_epoch_==m->pipeline_epoch) {
          const uint32_t delta=m->sequence-static_cast<uint32_t>(radar_sequence_);
          if (delta==0 || delta>=0x80000000U) return;
        }
        radar_enemies_=enemies;
        radar_mates_={}; radar_outposts_={}; radar_team_={}; radar_kills_=-1;
        radar_team_.macro_known=m->macro_known;
        if (m->macro_known) {
          radar_team_.coins=m->enemy_remaining_coins;
          radar_team_.cumulative_coins=m->enemy_cumulative_coins;
          radar_team_.gain_word=m->enemy_gain_word;
          radar_team_.detection_control_word=m->enemy_detection_control_word;
        }
        radar_team_.sentry_posture=m->sentry_posture_known ? m->sentry_posture : -1;
        radar_team_.armor_known=m->armor_known;
        if (m->armor_known) {
          radar_team_.armor_x_mm=m->armor_x_mm; radar_team_.armor_y_mm=m->armor_y_mm;
          radar_team_.armor_radius_mm=m->armor_radius_mm;
        }
        radar_received_=std::chrono::steady_clock::now();
        radar_sequence_=m->sequence; radar_epoch_=m->pipeline_epoch;
        radar_received_valid_=true; radar_typed_active_=true;
        note_rx_locked("radar_telemetry");
      }));

  using RadarMsg = rm2026_vision_interface::msg::SentryRadarSnapshot;
  subscriptions_.push_back(node_->create_subscription<RadarMsg>(
      cfg_.radar_topic, rclcpp::QoS(1).reliable(),
      [this](RadarMsg::SharedPtr m) {
        if (m->header.frame_id != cfg_.radar_frame_id ||
            !std::isfinite(m->source_age_ms) || m->source_age_ms < 0.0f ||
            (m->faction != RadarMsg::FACTION_RED && m->faction != RadarMsg::FACTION_BLUE))
        {
          note_tx("radar", true);  // 坐标系/阵营/源年龄不合法，整帧丢弃
          return;
        }

        if (m->faction != cfg_.own_faction)
        {
          note_tx("radar", true);
          return;
        }
        const int roles[5] = {1, 3, 4, 6, 7};
        const int id_base = m->faction == RadarMsg::FACTION_RED ? 100 : 0;
        std::array<Observation::Enemy, 5> enemies{};
        std::array<Observation::Mate, 5> mates{};
        std::array<Observation::Outpost, 2> outposts{};
        for (size_t i = 0; i < enemies.size(); ++i)
        {
          const auto& src = m->enemies[i];
          if (roles[i] == 6 || !src.known || src.robot_id != id_base + roles[i] ||
              src.robot_type != roles[i] || !std::isfinite(src.x_m) ||
              !std::isfinite(src.y_m))
            continue;
          auto& dst = enemies[i];
          dst.id = src.robot_id;
          dst.type = src.robot_type;
          dst.rel = Vec2{src.x_m, src.y_m};
          dst.known = true;
          dst.visible = src.visible;
          dst.alive_known = src.alive_known;
          dst.alive = src.alive;
        }
        for (size_t i = 0; i < mates.size(); ++i)
        {
          const auto& src = m->mates[i];
          if (!src.known || !std::isfinite(src.x_m) || !std::isfinite(src.y_m) ||
              src.lane > 2)
            continue;
          auto& dst = mates[i];
          dst.known = true;
          dst.alive = src.alive;
          dst.rel = Vec2{src.x_m, src.y_m};
          dst.lane = src.lane;
        }
        for (size_t i = 0; i < outposts.size(); ++i)
        {
          const auto& src = m->outposts[i];
          if (!src.known || src.owner > 3 || src.hp < -1 || src.control > 100)
            continue;
          auto& dst = outposts[i];
          dst.known = true;
          dst.owner = src.owner;
          dst.hp = src.hp;
          dst.control = src.control;
          dst.alive = src.alive;
        }

        std::lock_guard<std::mutex> lock(mtx_);
        if (radar_typed_active_) return; // 新队内负载为本次部署唯一雷达来源
        note_rx_locked("radar");
        if (radar_received_valid_ && m->pipeline_epoch == radar_epoch_ &&
            m->sequence <= radar_sequence_)
          return;
        radar_enemies_ = enemies;
        radar_mates_ = mates;
        radar_outposts_ = outposts;
        radar_kills_ = m->kills >= 0 ? m->kills : -1;
        radar_source_age_ms_ = m->source_age_ms;
        radar_received_ = std::chrono::steady_clock::now();
        radar_epoch_ = m->pipeline_epoch;
        radar_sequence_ = m->sequence;
        radar_received_valid_ = true;
      }));

  // 启动日志：把导航目标/速度/里程计/折叠/裁判五个关键话题打出来，现场排查接线用
  RCLCPP_INFO(node_->get_logger(),
              "RosPorts: goal=%s cmd_vel=%s odom=%s fold=%s referee=%s radar=%s",
              cfg_.nav_goal_topic.c_str(), cfg_.cmd_vel_topic.c_str(),
              cfg_.odom_topic.c_str(), cfg_.fold_cmd_topic.c_str(),
              cfg_.referee_topic.c_str(), cfg_.radar_topic.c_str());
}

// ------------------------------------------------------------------ 导航

// 下发一个裁判坐标目标点；通过显式标定逆变换发送给导航。
// 参数：
//   x/y — referee_field 固定裁判坐标，单位 m
// 返回：true 表示消息已交给 ROS 发出；只代表「发出去了」，不代表导航接受或已到达，
//       到达与否要轮询 nav_state()
// 副作用：发布 PoseStamped 到 cfg_.nav_goal_topic；加锁把 nav_state_ 改为 kGoalRunning
bool RosPorts::nav_set_goal(double x, double y)  // x,y — referee_field 目标坐标，m
{
  FrameTransform transform;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!nav_to_field_.enabled) return false;
    transform = nav_to_field_;
  }
  const double a = deg2rad(transform.dyaw_deg);
  const double px = x - transform.dx, py = y - transform.dy;
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = node_->now();
  msg.header.frame_id = "map";
  msg.pose.position.x = std::cos(a)*px + std::sin(a)*py;
  msg.pose.position.y = -std::sin(a)*px + std::cos(a)*py;
  msg.pose.orientation.w = 1.0;
  goal_pub_->publish(msg);
  note_tx("nav_goal");
  {
    std::lock_guard<std::mutex> lock(mtx_);
    nav_state_ = kGoalRunning;
  }
  return true;
}

// 取消导航，由导航执行停车和取消。
void RosPorts::nav_cancel()
{
  cancel_pub_->publish(std_msgs::msg::Empty{});
  note_tx("nav_cancel");
  std::lock_guard<std::mutex> lock(mtx_);
  nav_state_ = kGoalIdle;
}

GoalState RosPorts::nav_state()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return nav_state_;
}

// BT 当前仅用该接口停车；实际导航速度由导航通过正式 ROS 接口发送。
void RosPorts::base_set_velocity(double vx, double vy, double w)
{
  geometry_msgs::msg::Twist msg;
  msg.linear.x = vx;
  msg.linear.y = vy;
  msg.angular.z = w;
  vel_pub_->publish(msg);
  note_tx("cmd_vel");
}

// 切换底盘运动模式。
// 参数：
//   mode — 模式枚举：0 RELAX 放松（可推）/ 1 INDEPENDENT 独立 / 2 ROTOR 小陀螺 / 3 FOLLOW 跟随；
//          配置里的 cfg_.mode_independent 就是 1 这个常量
// 返回：true 表示消息已发出（本层不校验底盘是否真的切成功）
// 副作用：发布 Int32 到 cfg_.chassis_mode_topic
bool RosPorts::base_set_mode(int mode)  // mode — 底盘模式枚举值
{
  std_msgs::msg::Int32 msg;
  msg.data = mode;
  mode_pub_->publish(msg);
  note_tx("move_mode");
  return true;
}

// 让小陀螺按给定角速度转。
// 参数：
//   w — 目标自转角速度，rad/s，符号约定与底盘一致（逆时针为正）
// 返回：无
// 副作用：发布 Float32 到 cfg_.spin_topic
void RosPorts::base_spin(double w)  // w — 自转角速度，rad/s
{
  std_msgs::msg::Float32 msg;
  msg.data = static_cast<float>(w);
  spin_pub_->publish(msg);
  note_tx("cmd_spin");
}

// 读底盘位姿（odom 回调刷进来的最新值）。
// 参数：无
// 返回：BasePose — x/y 单位 m（map 系）、yaw 单位 rad、valid 表示是否收到过 odom；
//       stamp_ms 本层未填（恒 0），要用时间戳请走 now_s()
// 副作用：无，只加锁读
BasePose RosPorts::base_pose()
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto result = pose_;
  result.valid &= input_age_locked("odom") <= cfg_.pose_stale_ms;
  return result;
}

// 读云台相对底盘的偏航角。
// 参数：无
// 返回：偏航角，rad；已减掉 cfg_.gimbal_zero_offset；没收到过云台角时为 0.0
// 副作用：无，只加锁读
double RosPorts::gimbal_relative()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return gimbal_rel_;
}

// ------------------------------------------------------------------ 云台
// 云台由自瞄进程控制，决策层不下发云台指令；这里只建了 gimbal_pub_，没有对外接口。
// ------------------------------------------------------------------ 买弹
// 契约：/sentry/buy_ammo (std_msgs/Int32, 发数)。真正下单由裁判/客户端实现，
// 远程兑换有延迟（~6 s），这里只发一次意图。

// 请求买弹（只发意图，不等结果）。
// 参数：
//   rounds — 买弹发数，正整数，单位「发」；一次调用发一次完整意图
// 返回：true 表示意图已发出；到账与否要之后再读 referee() 里的 coins / shots
// 副作用：发布 Int32 到 /sentry/buy_ammo（话题名写死，不走 cfg）
bool RosPorts::buy_ammo(int rounds)  // rounds — 买弹发数
{
  if (!request_purchase(true, rounds)) return false;
  std_msgs::msg::Int32 msg;
  msg.data = rounds;
  buy_ammo_pub_->publish(msg);
  note_tx("buy_ammo");
  return true;
}

// 请求买血（只发意图，不等结果）。
// 参数：
//   hp — 买血点数，正整数，单位「点」血量
// 返回：true 表示意图已发出；实际到账有 ~6 s 延迟，靠 referee() 的 hp 观察
// 副作用：发布 Int32 到 /sentry/buy_hp（话题名写死，不走 cfg）
bool RosPorts::buy_hp(int hp)  // hp — 买血点数
{
  if (!request_purchase(false, hp)) return false;
  std_msgs::msg::Int32 msg;
  msg.data = hp;
  buy_hp_pub_->publish(msg);
  note_tx("buy_hp");
  return true;
}

// ------------------------------------------------------------------ 折叠

// 下发云台折叠/展开指令（过洞五段流程里由行为树调用）。
// 参数：
//   fold — true 折叠（云台压低躲过横梁）/ false 展开（恢复常规高度）
// 返回：true 表示指令已发出；只是「发出去」，真实状态要轮询 fold_state()
// 副作用：发布 UInt8 到 cfg_.fold_cmd_topic（1 = 折叠，2 = 展开）；不改本地的 fold_state_
bool RosPorts::request_purchase(bool ammo, int amount)
{
  std::lock_guard<std::mutex> lock(mtx_);
  if ((ammo && amount != 100) || (!ammo && amount != 1)) return false;
  if (purchase_pending_ || now_s() < purchase_ready_s_ ||
      input_age_locked("sentry_info") > cfg_.ref_stale_ms ||
      input_age_locked("referee") + ref_.source_age_ms > cfg_.ref_stale_ms ||
      !ref_.valid || ref_.game_progress != 4 || ref_.hp <= 0 ||
      (guard_enabled_ && sim_source_seen_) || !sentry_info_.out_of_combat) return false;
  const int count = ammo ? sentry_info_.remote_allowance_exchange_times : sentry_info_.remote_hp_exchange_times;
  const int cost = ammo ? 150 : 50 + static_cast<int>(std::ceil(std::clamp(420.0 - ref_.stage_remain_s, 0.0, 420.0) / 3.0));
  if (count >= 15 || ref_.coins < cost ||
      (ammo && sentry_info_.team_allowance_exchangeable < 100)) return false;
  purchase_command_ = rm2027_interfaces::msg::SentryCommand{};
  purchase_command_.exchange_allowance_total = sentry_info_.exchanged_projectile_allowance;
  purchase_command_.remote_allowance_times = sentry_info_.remote_allowance_exchange_times + (ammo ? 1 : 0);
  purchase_command_.remote_hp_times = sentry_info_.remote_hp_exchange_times + (ammo ? 0 : 1);
  // posture=0 asks the bridge to preserve the authoritative current posture.
  purchase_pending_ = true;
  purchase_ammo_ = ammo;
  purchase_started_s_ = now_s();
  purchase_ready_s_ = purchase_started_s_ + 6.0;
  purchase_pub_->publish(purchase_command_);
  return true;
}

void RosPorts::service_purchase()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (!purchase_pending_) return;
  const bool fresh = ref_.valid && input_age_locked("referee") + ref_.source_age_ms <= cfg_.ref_stale_ms;
  if (fresh && ref_.game_progress != 4)
  {
    purchase_pending_ = false;
    purchase_ready_s_ = 0.0;
    return;
  }
  if (input_age_locked("sentry_info") <= cfg_.ref_stale_ms)
  {
    const bool confirmed = purchase_ammo_
        ? sentry_info_.remote_allowance_exchange_times >= purchase_command_.remote_allowance_times
        : sentry_info_.remote_hp_exchange_times >= purchase_command_.remote_hp_times;
    if (confirmed)
    {
      purchase_pending_ = false;
      // Count acknowledgment can precede the six-second effect delay.
      purchase_ready_s_ = now_s() + 6.0;
      return;
    }
  }
  if (fresh && ref_.game_progress == 4 && ref_.hp > 0 &&
      !(guard_enabled_ && sim_source_seen_) && now_s() - purchase_started_s_ <= 12.0)
    purchase_pub_->publish(purchase_command_);
  // On timeout keep the pending latch: never skip an unacknowledged counter.
}

bool RosPorts::fold_set(bool fold)  // fold — true 折叠 / false 展开
{
  std_msgs::msg::UInt8 msg;
  msg.data = fold ? 1 : 2;  // 0 保持 / 1 折叠 / 2 展开
  fold_pub_->publish(msg);
  note_tx("fold_cmd");
  return true;
}

// 读折叠机构的当前状态。
// 参数：无
// 返回：状态码，对应 FoldState：0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开；
//       没收到过状态话题时是 kFoldUnknown（0）
// 副作用：无，只加锁读
int RosPorts::fold_state()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return input_age_locked("fold_state") <= cfg_.fold_stale_ms ? fold_state_ : kFoldUnknown;
}

// ------------------------------------------------------------------ 裁判

// 读裁判摘要快照。
// 参数：无
// 返回：RefereeSnapshot — 血量、发弹数、金币、前哨状态、阶段剩余时间等；
//       valid 为 false 表示还没收到过裁判数据，各项数值不可信
// 副作用：无，只加锁读（返回的是整份拷贝）
RefereeSnapshot RosPorts::referee()
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto result = ref_;
  // BBT 规则保留最后收到的比赛/资源快照；关键购买操作另查新鲜度。
  result.valid &= !(guard_enabled_ && sim_source_seen_);
  if (!result.valid ||
      input_age_locked("referee") + ref_.source_age_ms > cfg_.ref_stale_ms)
  {
    result.own_outpost_hp = result.enemy_outpost_hp = -1;
    result.outpost_state_valid = false;
  }
  // After observing the actual HP source, its own validity governs these
  // fields. A live aggregate timer must not revive an expired HP message.
  if (have_robot_hp_)
  {
    const bool fresh_hp = !(guard_enabled_ && sim_source_seen_) &&
                          input_age_locked("robot_hp") <= cfg_.ref_stale_ms;
    const bool red = cfg_.own_faction == 1;
    result.own_outpost_hp =
        fresh_hp ? (red ? robot_hp_.outpost_r_hp : robot_hp_.outpost_b_hp) : -1;
    result.enemy_outpost_hp =
        fresh_hp ? (red ? robot_hp_.outpost_b_hp : robot_hp_.outpost_r_hp) : -1;
  }
  return result;
}

std::array<OutpostState, 2> RosPorts::outpost_status()
{
  std::lock_guard<std::mutex> lock(mtx_);
  std::array<OutpostState, 2> posts{};
  if (guard_enabled_ && sim_source_seen_)
  {
    return posts;
  }
  const auto& message = outpost_status_;
  const int red_index = cfg_.own_faction == 1 ? 0 : 1;
  const int blue_index = 1 - red_index;
  const double local_age = input_age_locked("outpost_status");
  const double units_age = local_age + message.source_age_ms;
  const double activation_age = local_age + message.activation_source_age_ms;
  if (units_age <= 2500.0)
  {
    posts[red_index].source_age_ms = posts[blue_index].source_age_ms = units_age;
    if (message.outpost_r_hp_valid)
    {
      posts[red_index].hp = message.outpost_r_hp;
    }
    if (message.outpost_b_hp_valid)
    {
      posts[blue_index].hp = message.outpost_b_hp;
    }
    if (message.outpost_r_status_valid)
    {
      posts[red_index].status = message.outpost_r_status;
    }
    if (message.outpost_b_status_valid)
    {
      posts[blue_index].status = message.outpost_b_status;
    }
  }
  if (activation_age <= 2500.0)
  {
    posts[red_index].activation_age_ms = posts[blue_index].activation_age_ms =
        activation_age;
    posts[red_index].activation_known = message.outpost_r_activation_known;
    posts[blue_index].activation_known = message.outpost_b_activation_known;
    if (message.outpost_r_activation_known)
    {
      posts[red_index].activation_time_s = message.outpost_r_activation_time_s;
    }
    if (message.outpost_b_activation_known)
    {
      posts[blue_index].activation_time_s = message.outpost_b_activation_time_s;
    }
  }
  return posts;
}

void RosPorts::configure_navigation_frame(const FrameTransform& transform)
{
  std::lock_guard<std::mutex> lock(mtx_);
  nav_to_field_ = navigation_to_referee(transform, cfg_.own_faction);
  pose_.valid = false;  // A cached pose cannot survive a calibration change.
  RCLCPP_INFO(node_->get_logger(),
              "NAV calibration: own_team=%s, red T=(%.3f, %.3f, %.3f deg), "
              "effective NAV->referee=(%.3f, %.3f, %.3f deg); goals use its inverse",
              cfg_.own_faction == 1 ? "red" : "blue",
              transform.dx, transform.dy, transform.dyaw_deg,
              nav_to_field_.dx, nav_to_field_.dy, nav_to_field_.dyaw_deg);
  if (!nav_to_field_.enabled)
  {
    RCLCPP_ERROR(node_->get_logger(),
                 "STOP: nav_to_field.enabled=false; pose is invalid and no navigation target will be published. "
                 "Calibrate the red-deployment navigation→referee_field transform before enabling the vehicle.");
  }
}

void RosPorts::configure_radar(double stale_ms, double lost_ms)
{
  std::lock_guard<std::mutex> lock(mtx_);
  cfg_.radar_stale_ms = stale_ms;
  cfg_.radar_lost_ms = lost_ms;
}

double RosPorts::input_age_locked(const char* name) const
{
  for (size_t i = 0; i < links_.size(); ++i)
    if (links_[i].name == name && link_last_s_[i] >= 0.0)
      return 1000.0 * (std::chrono::duration<double>(
          std::chrono::steady_clock::now().time_since_epoch()).count() - link_last_s_[i]);
  return 1e9;
}

double RosPorts::radar_age_locked() const
{
  if (!radar_received_valid_) return 1e9;
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - radar_received_).count();
  return std::max(0.0, elapsed_ms); // 有效新报文的本地到达年龄，不以测量年龄降档
}

int RosPorts::radar_state()
{
  std::lock_guard<std::mutex> lock(mtx_);
  const double age_ms = radar_age_locked();
  if (age_ms > cfg_.radar_lost_ms) return kRadarLost;
  return kRadarOk;
}

double RosPorts::radar_age_ms()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return radar_age_locked();
}

int RosPorts::kills()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return radar_age_locked() <= cfg_.radar_lost_ms ? radar_kills_ : -1;
}

std::array<Observation::Enemy, 5> RosPorts::radar_enemies()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return radar_age_locked() <= cfg_.radar_lost_ms
             ? radar_enemies_ : std::array<Observation::Enemy, 5>{};
}

RadarTeamState RosPorts::radar_team_state()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return radar_age_locked() <= cfg_.radar_lost_ms ? radar_team_ : RadarTeamState{};
}

std::array<Observation::Mate, 5> RosPorts::radar_mates()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return radar_age_locked() <= cfg_.radar_lost_ms
             ? radar_mates_ : std::array<Observation::Mate, 5>{};
}

std::array<Observation::Outpost, 2> RosPorts::radar_outposts()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return radar_age_locked() <= cfg_.radar_lost_ms
             ? radar_outposts_ : std::array<Observation::Outpost, 2>{};
}

// ------------------------------------------------------------------ 自瞄

// 下发自瞄指令：选目标 + 是否开火。
// 参数：
//   type — 目标类型（英雄/步兵/哨兵等，具体编码按自瞄侧协议）
//   id — 装甲板/机器人编号，与 aim_view() 里的 targets[i].id 对应
//   fire — 本次是否开火（1 = 打，0 = 只跟不打）
//   free_fire — 是否允许自瞄自由开火（1 = 允许，0 = 必须由决策/Guard 放行）
// 返回：无
// 副作用：发布 Int32MultiArray(4) 到 cfg_.aim_cmd_topic，顺序 [type, id, fire, free_fire]
void RosPorts::aim_set(uint8_t type, uint16_t id, bool fire, bool free_fire)  // 目标/开火参数
{
  std_msgs::msg::Int32MultiArray msg;
  // 布尔量按 1/0 转成 int，顺序必须和协议一致
  msg.data = {static_cast<int>(type), static_cast<int>(id), fire ? 1 : 0, free_fire ? 1 : 0};
  aim_pub_->publish(msg);
  note_tx("aim_cmd");
}

// 读自瞄跟踪视图（最近一包跟踪结果）。
// 参数：无
// 返回：AimView — count 为有效目标数（0–5），targets[0..count-1] 有效，
//       valid 表示是否收到过跟踪数据
// 副作用：无，只加锁读（返回整份拷贝，含 5 个目标坑位）
AimView RosPorts::aim_view()
{
  std::lock_guard<std::mutex> lock(mtx_);
  AimView filtered;
  if ((guard_enabled_ && sim_source_seen_) || !aim_.valid ||
      input_age_locked("aim_targets") > cfg_.aim_stale_ms) return filtered;
  for (int i = 0; i < std::clamp(aim_.count, 0, 5); ++i)
  {
    const auto& target = aim_.targets[i];
    if (!target.tracking || !is_attackable_enemy_robot(target.id, cfg_.own_faction)) continue;
    filtered.targets[filtered.count++] = target;
  }
  filtered.valid = filtered.count > 0;
  return filtered;
}

// 取单调时钟的当前秒数，行为树里算超时/节拍用。
// 参数：无
// 返回：自 steady_clock 起点以来的秒数，double，单位 s，单调递增（不受系统改时间影响）
// 副作用：无
TacticalState RosPorts::tactical_state()
{
  std::lock_guard<std::mutex> lock(mtx_);
  TacticalState t;
  t.faction = cfg_.own_faction;
  t.purchase_busy = purchase_pending_ || now_s() < purchase_ready_s_;
  if (guard_enabled_ && sim_source_seen_) return t;
  const auto fresh = [&](const char* name) { return input_age_locked(name) <= cfg_.ref_stale_ms; };
  const bool red = cfg_.own_faction == 1;
  const auto control_code = [](std::uint8_t value) {
    return value <= 2U ? static_cast<double>(value) : -1.0;
  };
  if (fresh("robot_hp"))
  {
    t.enemy_base_hp = robot_hp_.enemy_base_hp;
    t.enemy_control = robot_hp_.enemy_control_degree;
    t.damage_difference = robot_hp_.damage_difference;
    t.mate_hp = {double(robot_hp_.ally_1_robot_hp), double(robot_hp_.ally_3_robot_hp),
                 double(robot_hp_.ally_4_robot_hp)};
  }
  if (fresh("field_event"))
  {
    t.supply_active = field_event_.supply_zone_active;
    t.small_energy = field_event_.small_energy_state;
    t.big_energy = field_event_.big_energy_state;
    t.highland_gain = field_event_.own_highland_gain;
    t.own_outpost_control = control_code(red ? field_event_.outpost_r_control
                                             : field_event_.outpost_b_control);
    t.enemy_outpost_control = control_code(red ? field_event_.outpost_b_control
                                               : field_event_.outpost_r_control);
  }
  if (fresh("ground_robot_position") && ground_pos_.valid)
  {
    const geometry_msgs::msg::Point points[] = {
        ground_pos_.heavy_engineer, ground_pos_.standard_3, ground_pos_.standard_4};
    t.mates_known = true;
    for (size_t i = 0; i < 3; ++i)
    {
      t.mate_position_known[i] =
          std::isfinite(points[i].x) && std::isfinite(points[i].y) && points[i].x >= 0 &&
          points[i].x <= 28 && points[i].y >= 0 && points[i].y <= 15;
      t.mates_known &= t.mate_position_known[i];  // 旧v8线路维持原先的整体known语义
      if (t.mate_position_known[i])
      {
        t.mate_pos[i] = Vec2{points[i].x, points[i].y};
      }
    }
  }
  if (fresh("projectile_allowance")) t.fortress_allowance = allowance_.projectile_allowance_fortress;
  if (fresh("sentry_info"))
  {
    t.can_free_respawn = sentry_info_.can_free_respawn;
    t.can_buy_respawn = sentry_info_.can_buy_respawn;
    t.respawn_cost_coin = sentry_info_.respawn_cost_coin;
    t.posture_normal_remain_s = {double(sentry_info_.attack_pose_remain_s),
                                 double(sentry_info_.defence_pose_remain_s),
                                 double(sentry_info_.move_pose_remain_s)};
    t.posture_strengthened_remain_s = {double(sentry_info_.strengthened_attack_remain_s),
                                       double(sentry_info_.strengthened_defence_remain_s),
                                       double(sentry_info_.strengthened_move_remain_s)};
    t.posture = sentry_info_.posture;
    t.strengthened = sentry_info_.posture_strengthened;
    t.out_of_combat = sentry_info_.out_of_combat;
    t.exchangeable = sentry_info_.team_allowance_exchangeable;
    t.remote_ammo_times = sentry_info_.remote_allowance_exchange_times;
    t.remote_hp_times = sentry_info_.remote_hp_exchange_times;
    const bool strong = sentry_info_.posture_strengthened;
    if (t.posture == 1) t.posture_remain_s = strong ? sentry_info_.strengthened_attack_remain_s : sentry_info_.attack_pose_remain_s;
    if (t.posture == 2) t.posture_remain_s = strong ? sentry_info_.strengthened_defence_remain_s : sentry_info_.defence_pose_remain_s;
    if (t.posture == 3) t.posture_remain_s = strong ? sentry_info_.strengthened_move_remain_s : sentry_info_.move_pose_remain_s;
  }
  if (fresh("rfid"))
  {
    t.supply_rfid = rfid_.supply_zone_own;
    t.own_outpost_rfid = red ? rfid_.outpost_r : rfid_.outpost_b;
    t.enemy_outpost_rfid = red ? rfid_.outpost_b : rfid_.outpost_r;
    t.base_rfid = red ? rfid_.base_gain_r : rfid_.base_gain_b;
    t.fortress_rfid = red ? rfid_.fortress_r : rfid_.fortress_b;
  }
  return t;
}

double RosPorts::aim_age_ms()
{
  std::lock_guard<std::mutex> lock(mtx_);
  const double age = input_age_locked("aim_targets");
  return age >= 1e9 ? -1.0 : age;
}

double RosPorts::now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ------------------------------------------------------------------ 当前区域

// 读定位/导航侧判定的当前区域。
// 做什么：把 /current_region 缓存的区域码原样交出去。区域是"我在场地哪一片"的空间判断，
//         只有定位侧（或 RFID 增益点）知道真实答案，决策层不按坐标自己猜。
// 参数：无
// 返回：0 own_low / 1 own_high / 2 mid / 3 enemy_low / 4 enemy_high；-1 = 还没收到过，
//       或定位侧明确给了 -1。返回 -1 时决策层退回自己按过洞记账推的区域。
// 副作用：无，只加锁读
int RosPorts::current_region()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return region_;
}

// ------------------------------------------------------------------ 局面量

// 读己方基地血量。
// 做什么：取 /referee/summary 第 10 个元素（可选字段）。
// 参数：无
// 返回：血量点数；-1 = 发送方只给了 10 个元素、没带这个字段（未知），不是"基地满血"
// 副作用：无，只加锁读
double RosPorts::own_base_hp()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (guard_enabled_ && sim_source_seen_)
  {
    return -1;
  }
  if (have_robot_hp_)
  {
    return input_age_locked("robot_hp") <= cfg_.ref_stale_ms ? robot_hp_.ally_base_hp
                                                             : -1;
  }
  return input_age_locked("referee") + ref_.source_age_ms <= cfg_.ref_stale_ms &&
                 std::isfinite(base_hp_)
             ? base_hp_
             : -1.0;
}

// 读己方前哨的阵地控制度。
// 做什么：取 /referee/summary 第 11 个元素（可选字段）。
// 参数：无
// 返回：控制度（量纲以裁判协议 0x0101 的定义为准）；-1 = 未知
// 副作用：无，只加锁读
double RosPorts::own_control_deg()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (guard_enabled_ && sim_source_seen_)
  {
    return -1;
  }
  if (have_robot_hp_)
  {
    return input_age_locked("robot_hp") <= cfg_.ref_stale_ms
               ? robot_hp_.ally_control_degree
               : -1;
  }
  return input_age_locked("referee") + ref_.source_age_ms <= cfg_.ref_stale_ms &&
                 std::isfinite(control_deg_)
             ? control_deg_
             : -1.0;
}

// ------------------------------------------------------------------ 接口统计

// 登记一条接口链路。
// 参数：name — Ports 侧语义名（与 ports.hpp 的方法名对应）
//       topic — 实际话题名；msg_type — 消息类型字符串；outbound — true = 发布，false = 订阅
// 返回：无
// 副作用：links_ / link_last_s_ / link_win_ 各追加一项，三者下标永远一一对应
void RosPorts::register_link(const std::string& name, const std::string& topic,
                             const std::string& msg_type, bool outbound)
{
  LinkStat st;
  st.name = name;
  st.topic = topic;
  st.msg_type = msg_type;
  st.outbound = outbound;
  links_.push_back(st);
  link_last_s_.push_back(-1.0);  // -1 = 一帧都没收到过
  link_win_.push_back(0);
}

// 按语义名找链路。找不到返回 end()（调用方要自己判，别直接解引用）。
// 参数：name — register_link 时用的语义名；返回值：迭代器
// 副作用：无
std::vector<LinkStat>::iterator RosPorts::find_link_locked(const std::string& name)
{
  return std::find_if(links_.begin(), links_.end(),
                      [&name](const LinkStat& l) { return l.name == name; });
}

// 记一次"收到一帧"（调用方必须已持锁）。
// 参数：name — 语义名；返回值：无
// 副作用：count +1、当前窗口计数 +1、刷新最近到达时刻
void RosPorts::note_rx_locked(const std::string& name)
{
  auto it = find_link_locked(name);
  if (it == links_.end()) return;  // 名字写错时静默忽略，不让统计把主流程带挂
  const size_t i = static_cast<size_t>(it - links_.begin());
  ++it->count;
  ++link_win_[i];
  link_last_s_[i] = now_s();
}

// 记一次"发出去一帧"或"收到但内容非法被丢弃"。内部自己加锁，调用方不要再持锁。
// 参数：name — 语义名；dropped — true 表示这帧因内容非法被丢弃（只累加 dropped）
// 副作用：count（或 dropped）+1、刷新最近时刻
void RosPorts::note_tx(const std::string& name, bool dropped)
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto it = find_link_locked(name);
  if (it == links_.end()) return;
  if (dropped)
  {
    ++it->dropped;
    return;
  }
  const size_t i = static_cast<size_t>(it - links_.begin());
  ++it->count;
  ++link_win_[i];
  link_last_s_[i] = now_s();
}

// 取整张接口统计表，并把统计窗口往前推一格。
// 做什么：算每条链路的实测频率与数据年龄，然后把窗口计数清零、窗口起点挪到现在。
//         所以这个函数**本身就代表"一个统计窗口结束"**，固定 1 Hz 调一次就对了。
// 参数：无
// 返回：std::vector<LinkStat> — 按注册顺序排好的整张表
// 副作用：改写 links_[].rate_hz / last_age_s，清零 link_win_，推进 link_win_start_s_
std::vector<LinkStat> RosPorts::iface_report()
{
  std::lock_guard<std::mutex> lock(mtx_);
  const double now = now_s();
  const double span = now - link_win_start_s_;
  for (size_t i = 0; i < links_.size(); ++i)
  {
    // 频率 = 本窗口帧数 / 窗口时长；窗口太短（刚启动）就先报 0，别除出个天文数字
    links_[i].rate_hz = span > 1e-6 ? static_cast<double>(link_win_[i]) / span : 0.0;
    links_[i].last_age_s = link_last_s_[i] < 0.0 ? -1.0 : std::max(0.0, now - link_last_s_[i]);
    link_win_[i] = 0;
  }
  link_win_start_s_ = now;
  return links_;
}


// ------------------------------------------------------------------ 数据源守卫

// 开启实车模式守卫：订阅数据源声明，听到 "sim" 就作废裁判快照。
// 参数：无
// 返回：无
// 副作用：
//   - 创建一条 String 订阅（cfg_.data_source_topic）
//   - 收到 "sim" 后：sim_source_seen_ = true，并把 ref_.valid 压成 false
// 为什么这么做：节点参数 data_source=real 的语义是「这台上的是实车」。此时若还有
// 仿真节点在发数据，必须立刻停手，而不是继续按仿真数据跑车。作废 ref_.valid 后，
// 既有的 Guard 会按「裁判数据不可信」把 target_point 置 -1（停车），不需要新加刹车逻辑。
void RosPorts::enable_data_source_guard()
{
  std::lock_guard<std::mutex> lock(mtx_);
  guard_enabled_ = true;
  if (sim_source_seen_) ref_.valid = false;
}

// 查是否听到过自称仿真的发送方。
// 参数：无
// 返回：true = 至少收到过一次 "sim"
// 副作用：仅加锁读
bool RosPorts::sim_source_seen()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return sim_source_seen_;
}

}  // namespace sentry_decide
