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
//   odom — Odometry，B发布的/sentry_pose，己方decision坐标系，单位m
#include "sentry_decide/ports_adapter.hpp"
#include "sentry_decide/core.hpp"

// 多数端口仍用临时的标准消息；雷达端口改用带类型的快照消息。
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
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
//   - 在 node 上创建实际使用的 publisher、subscription 和 action 客户端；
//   - 数据到达时回调会整段加锁写：pose_ / nav_state_ / fold_state_ /
//     ref_ / aim_ / 雷达目标快照；
//   - 末尾打一条 INFO 日志，把四个关键话题名打印出来，方便现场核对接线。
RosPorts::RosPorts(rclcpp::Node* node, const RosPortsConfig& cfg) : node_(node), cfg_(cfg)
{
  if (cfg_.own_faction != 1 && cfg_.own_faction != 2)
    throw std::invalid_argument("RosPorts requires manually configured own_faction: 1 red / 2 blue");

  // ---------------- publisher 一览（队列深度统一 10） ----------------
  //   aim_client_    AimCommand 自瞄意图，独立C负责重传
  //
  // 先按顺序登记所有链路（出 → 入），这样 /sentry/iface_status 里的表格顺序是固定的，
  // 现场看表时不需要每次都重新找位置。
  register_link("nav_target", cfg_.nav_action_name, "rm2027_interfaces/action/NavigationTarget", true);
  register_link("aim_cmd", "/aim_executor/intent", "rm2027_interfaces/msg/AimCommand", true);
  register_link("aim_cue", cfg_.aim_cue_topic, "rm2027_interfaces/msg/AimCue", true);
  register_link("spin_omega", cfg_.spin_omega_topic, "std_msgs/msg/Float32", true);
  register_link("nav_phase", cfg_.nav_phase_topic, "std_msgs/msg/UInt8", false);
  register_link("odom", cfg_.odom_topic, "nav_msgs/msg/Odometry", false);
  register_link("fold_state", cfg_.fold_state_topic, "std_msgs/msg/UInt8", false);
  register_link("chassis_mode", cfg_.chassis_mode_topic, "std_msgs/msg/UInt8", false);
  register_link("aim_targets", cfg_.aim_targets_topic, "std_msgs/msg/Float64MultiArray", false);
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

  nav_client_ = rclcpp_action::create_client<NavigationTarget>(node_, cfg_.nav_action_name);
  referee_client_ = std::make_shared<RefereeClient>(*node_);
  aim_client_ = std::make_shared<AimClient>(*node_);
  aim_cue_pub_ = node_->create_publisher<rm2027_interfaces::msg::AimCue>(
      cfg_.aim_cue_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
  spin_omega_pub_ = node_->create_publisher<std_msgs::msg::Float32>(
      cfg_.spin_omega_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());

  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::UInt8>(
      cfg_.chassis_mode_topic, 10, [this](std_msgs::msg::UInt8::SharedPtr m) {
        if (m->data > 3U)
        {
          note_tx("chassis_mode", true);
          return;
        }
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("chassis_mode");
        chassis_mode_ = static_cast<int>(m->data);  // 无超时缓存最新底盘模式
      }));

  // 订阅 B 的执行阶段。取消目标后仍有效：洞中取消不会让决策误以为已出洞而开火。
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::UInt8>(
      cfg_.nav_phase_topic, 10, [this](std_msgs::msg::UInt8::SharedPtr m) {
        if (m->data > kNavPhaseOperator)
        {
          note_tx("nav_phase", true);
          return;
        }
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("nav_phase");
        nav_phase_ = m->data;
        if ((m->data == kNavPhaseOperator || m->data == kNavPhaseTunnel) &&
            nav_state_ == kGoalSuccess)
        {
          // 已到点的决策目标被操作手拉走后，清去重以允许释放后重新提交同一目标归位。
          nav_has_goal_ = false;
          nav_sent_ = false;
          nav_target_ = -1;
          nav_route_.clear();
          nav_state_ = kGoalIdle;
          ++nav_gen_;
        }
      }));

  // 订阅 B 的 /navigate_to_pose 服务端在线辅助标志（未收到时默认 true）。
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Bool>(
      cfg_.nav_ready_topic, 10, [this](std_msgs::msg::Bool::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mtx_);
        nav_ready_ = m->data;
      }));

  // 订阅里程计。m — Odometry 消息，只取 pose.pose 里的位置和姿态。
  // 副作用：加锁写 pose_.x / pose_.y（decision 系，m）、pose_.yaw（rad），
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
        const double rx_s = now_s();
        pose_.x = p.x;
        pose_.y = p.y;
        pose_.yaw = wrap_pi(yaw_from_quaternion(q.x, q.y, q.z, q.w));
        pose_.stamp_ms = static_cast<uint32_t>(static_cast<uint64_t>(rx_s * 1000.0));
        pose_.stamp_s = rx_s;
        pose_.valid = true;
      }));

  // 订阅折叠状态。m — UInt8：0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开。
  // 副作用：加锁写 fold_state_（原样存，不做校验）。
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::UInt8>(
      cfg_.fold_state_topic, 10, [this](std_msgs::msg::UInt8::SharedPtr m) {
        if (m->data > kFoldUnfolded)
        {
          note_tx("fold_state", true);
          return;
        }
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("fold_state");
        fold_state_ = m->data;
      }));

  // 裁判与雷达业务观测统一经 A 的 /referee/state。
  // 本回调从A的/referee/state读取裁判/雷达/前哨业务数据，把总话题字段灌进 ref_ 快照与各本地镜像
  // （镜像字段名沿用旧 typed 消息，下游读取零改动）。桥不做任何新鲜度/合法性判断，
  // referee_alive=false 时本层把 ref_.valid 压 false，由决策侧 Guard 降级。
  register_link("referee", cfg_.referee_state_topic, "rm2027_interfaces/msg/RefereeState", false);
  subscriptions_.push_back(node_->create_subscription<rm2027_interfaces::msg::RefereeState>(
      cfg_.referee_state_topic, rclcpp::QoS(1),
      [this](rm2027_interfaces::msg::RefereeState::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("referee");
        const double rx_s = now_s();
        latest_referee_state_ = m;
        latest_referee_state_rx_s_ = rx_s;
        ++referee_rx_seq_;
        const bool alive = m->referee_alive;
        ref_.referee_alive = alive;
        const bool red = cfg_.own_faction == 1;

        // ---- 裁判快照 ----
        ref_.game_progress = m->game_progress;
        ref_.hp = m->remain_hp;
        ref_.hp_max = m->max_hp;
        ref_.shots = (m->bullet_17_remain == 65535) ? -1 : static_cast<int>(m->bullet_17_remain);
        ref_.coins = m->remaining_gold_coin;
        ref_.own_outpost_hp = m->outpost_own_hp;  // A已转换为己方语义
        ref_.outpost_state = m->outpost_own_control;
        ref_.outpost_state_valid = alive;
        ref_.stage_remain_s = m->stage_remain_time;
        ref_.stamp_ms = static_cast<uint32_t>(static_cast<uint64_t>(rx_s * 1000.0));
        ref_.stamp_s = rx_s;
        ref_.source_stamp_ms = 0;
        ref_.source_age_ms = 0;
        base_hp_ = m->ally_base_hp;                 // 新版显式己方基地字段
        control_deg_ = m->ally_control_degree;
        ref_.enemy_outpost_hp = m->outpost_enemy_hp;
        ref_.valid = alive && !(guard_enabled_ && sim_source_seen_);

        // ---- 血量镜像 ----
        robot_hp_.ally_1_robot_hp = m->ally_1_hp;
        robot_hp_.ally_3_robot_hp = m->ally_3_hp;
        robot_hp_.ally_4_robot_hp = m->ally_4_hp;
        robot_hp_.damage_difference = m->damage_difference;
        robot_hp_.ally_base_hp = m->ally_base_hp;
        robot_hp_.enemy_base_hp = m->enemy_base_hp;
        robot_hp_.ally_control_degree = m->ally_control_degree;
        robot_hp_.enemy_control_degree = m->enemy_control_degree;
        have_robot_hp_ = alive;

        // ---- 场地事件镜像 ----
        field_event_.supply_zone_active = m->supply_zone_active;
        field_event_.small_energy_state = m->small_energy_state;
        field_event_.big_energy_state = m->big_energy_state;
        field_event_.own_highland_gain = m->own_highland_gain;
        field_event_.outpost_own_control = m->outpost_own_control;
        field_event_.outpost_enemy_control = m->outpost_enemy_control;

        // ---- 己方地面机器人位置镜像 ----

        ground_pos_.heavy_engineer = GroundPoint{m->heavy_x, m->heavy_y};
        ground_pos_.standard_3 = GroundPoint{m->standard_3_x, m->standard_3_y};
        ground_pos_.standard_4 = GroundPoint{m->standard_4_x, m->standard_4_y};
        ground_pos_.valid = alive;

        // ---- 哨兵信息镜像 ----
        sentry_info_.remote_allowance_exchange_times = m->exchanged_bullet_times;
        sentry_info_.remote_hp_exchange_times = m->exchanged_blood_times;
        sentry_info_.out_of_combat = m->out_of_combat;
        sentry_info_.team_allowance_exchangeable =
            (m->team_allowance_left == 65535) ? -1 : static_cast<int>(m->team_allowance_left);
        sentry_info_.posture = m->current_state;
        sentry_info_.posture_strengthened = m->posture_strengthened;
        sentry_info_.attack_pose_remain_s = m->attack_pose_remain_s;
        sentry_info_.defence_pose_remain_s = m->defence_pose_remain_s;
        sentry_info_.move_pose_remain_s = m->move_pose_remain_s;
        sentry_info_.strengthened_attack_remain_s = m->strengthened_attack_remain_s;
        sentry_info_.strengthened_defence_remain_s = m->strengthened_defence_remain_s;
        sentry_info_.strengthened_move_remain_s = m->strengthened_move_remain_s;
        sentry_info_.barrel_heat = m->self_17mm_barrel_heat;
        sentry_info_.barrel_heat_limit = m->self_shooter_barrel_heat_limit;
        sentry_info_.has_weapon_heat = alive && (m->self_shooter_barrel_heat_limit > 0);
        sentry_info_.injury_total_damage = m->injury_total_damage;
        sentry_info_.has_injury_damage = alive;

        // 前哨 HP 和专属机制计时；新版三态控制不能冒充旧四态状态。
        outpost_status_ = {};
        outpost_status_.outpost_own_hp_valid = alive && (m->outpost_own_hp != 65535);
        outpost_status_.outpost_enemy_hp_valid = alive && (m->outpost_enemy_hp != 65535);
        outpost_status_.outpost_own_hp = m->outpost_own_hp;
        outpost_status_.outpost_enemy_hp = m->outpost_enemy_hp;
        // 旧观察接口只在机制生效时暴露计时；源年龄已删除，只计本地接收年龄。
        outpost_status_.outpost_own_activation_known = alive && m->outpost_own_mechanism_active;
        outpost_status_.outpost_enemy_activation_known = alive && m->outpost_enemy_mechanism_active;
        outpost_status_.outpost_own_activation_time_s = m->outpost_own_mechanism_time;
        outpost_status_.outpost_enemy_activation_time_s = m->outpost_enemy_mechanism_time;

        // 敌方固定槽位：1/3/4/7。旧五槽观察中第3槽留空。
        constexpr int roles[4] = {1, 3, 4, 7};
        constexpr int slots[4] = {0, 1, 2, 4};
        const int base = red ? 100 : 0;
        std::array<Observation::Enemy, 5> enemies{};


        for (size_t i = 0; i < 4; ++i)
        {
          auto& dst = enemies[slots[i]];
          dst.id = base + roles[i];
          dst.type = roles[i];
          const double ex = m->enemy_x[i];
          const double ey = m->enemy_y[i];
          const bool coord_ok = std::isfinite(ex) && std::isfinite(ey) &&
                                ex >= -0.5 && ex <= 28.5 && ey >= -0.5 && ey <= 15.5;
          dst.known = alive && coord_ok;
          dst.visible = alive && coord_ok;
          dst.rel = coord_ok ? Vec2{ex, ey} : Vec2{kNaN, kNaN};
          dst.hp = m->enemy_hp[i] == 65535 ? -1 : m->enemy_hp[i];
          dst.allowance = m->enemy_bullet_17_remain[i] == 65535
                              ? -1 : m->enemy_bullet_17_remain[i];
          dst.buff_known = true;
          dst.healing_buff = m->enemy_healing_buff[i];
          dst.cooling_buff = m->enemy_cooling_buff[i];
          dst.defence_buff = m->enemy_defence_buff[i];
          dst.negative_defence_buff = m->enemy_neg_defence[i];
          dst.attack_buff = m->enemy_attack_buff[i];
          dst.major_status = m->enemy_major_status[i] == 255 ? -1 : m->enemy_major_status[i];
          dst.alive_known = dst.major_status >= 0 || dst.hp >= 0;
          dst.alive = dst.major_status >= 0 ? dst.major_status != 1 : dst.hp != 0;
        }
        radar_enemies_ = enemies;
        radar_team_ = {};
        radar_team_.macro_known = true;
        radar_team_.coins = m->enemy_coins_remaining;
        radar_team_.cumulative_coins = m->enemy_coins_cumulative;
        radar_team_.sentry_posture = m->enemy_sentry_posture == 255 ? -1 : m->enemy_sentry_posture;
        // 新版没有雷达序号。这里只表示 A 状态的本地到达时间，不声称源测量更新。
        radar_received_ = std::chrono::steady_clock::now();
        radar_received_valid_ = alive;
      }));

  // 自瞄跟踪列表（方案 A：由自瞄进程经 autoaim_bridge 序列化到 ROS）
  // m — Float64MultiArray：
  //   v2 格式：[count, (id, tracking, distance_m, bearing_gimbal, stamp_us)*count, gimbal_yaw]
  //   兼容旧格式：[count, (id, tracking, distance_m, bearing_gimbal, stamp_us)*count]
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      cfg_.aim_targets_topic, 10, [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {  // 跟踪表
        if (m->data.empty() || !std::isfinite(m->data[0]) || m->data[0] < 0 ||
            m->data[0] > 5 || m->data[0] != std::floor(m->data[0]))
        {
          note_tx("aim_targets", true);
          return;
        }
        const int n = static_cast<int>(m->data[0]);
        const size_t base_len = 1 + static_cast<size_t>(n) * 5;
        const bool has_gimbal_yaw = (m->data.size() == base_len + 1);
        if ((m->data.size() != base_len && !has_gimbal_yaw) ||
            !std::all_of(m->data.begin(), m->data.begin() + static_cast<std::ptrdiff_t>(base_len),
                         [](double v) { return std::isfinite(v); }))
        {
          note_tx("aim_targets", true);
          return;
        }
        for (int i = 0; i < n; ++i)
        {
          const size_t k = 1 + static_cast<size_t>(i) * 5;
          if (m->data[k] < 0 || m->data[k] > 65535 || m->data[k] != std::floor(m->data[k]) ||
              m->data[k + 2] < 0 || m->data[k + 4] < 0 || m->data[k + 4] >= 18446744073709551616.0)
          {
            note_tx("aim_targets", true);
            return;
          }
        }
        std::lock_guard<std::mutex> lock(mtx_);
        note_rx_locked("aim_targets");
        ++aim_rx_seq_;
        aim_ = AimView{};
        aim_.count = n;
        aim_.valid = n > 0;
        if (has_gimbal_yaw && std::isfinite(m->data.back()))
        {
          aim_.gimbal_yaw = wrap_pi(m->data.back());
          aim_.gimbal_yaw_valid = true;
        }
        for (int i = 0; i < n; ++i)
        {
          const size_t k = 1 + static_cast<size_t>(i) * 5;
          aim_.targets[i].id = static_cast<uint16_t>(m->data[k + 0]);
          aim_.targets[i].tracking = m->data[k + 1] != 0.0;
          aim_.targets[i].distance_m = m->data[k + 2];
          aim_.targets[i].bearing_body = m->data[k + 3];
          aim_.targets[i].stamp_us = static_cast<uint64_t>(m->data[k + 4]);
        }
      }));


  // 启动日志：把 B 的接口、里程计、折叠状态、雷达四个关键名字打出来，现场排查接线用
  RCLCPP_INFO(node_->get_logger(),
              "RosPorts: nav_action=%s nav_phase=%s odom=%s fold_state=%s referee_state=%s",
              cfg_.nav_action_name.c_str(), cfg_.nav_phase_topic.c_str(),
              cfg_.odom_topic.c_str(), cfg_.fold_state_topic.c_str(), cfg_.referee_state_topic.c_str());
}

// ------------------------------------------------------------------ 导航

// 向 B 提交目标点 ID。同一目标重复提交是空操作；换目标时先取消旧目标（按 goal handle），
// 再提交新目标。B 未就绪时本提交保持待发状态，下一次调用重试。
void RosPorts::nav_submit(int target_point_id, const std::vector<int>& route_point_ids)
{
  static constexpr auto kNavRetryBackoff = std::chrono::milliseconds(2000);
  static constexpr auto kNavHandshakeTimeout = std::chrono::milliseconds(3000);
  const auto now = std::chrono::steady_clock::now();
  std::shared_ptr<NavHandle> old;
  uint64_t gen = 0;
  bool need_send = false;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    const bool same = nav_has_goal_ && nav_target_ == target_point_id &&
                      nav_route_ == route_point_ids;
    if (!same)
    {
      old = nav_handle_;
      nav_handle_.reset();
      nav_has_goal_ = true;
      nav_sent_ = false;
      nav_target_ = target_point_id;
      nav_route_ = route_point_ids;
      nav_retry_target_ = -1;
      nav_retry_route_.clear();
      nav_retry_after_ = {};
      nav_state_ = kGoalRunning;
      ++nav_gen_;
    }
    else if (nav_has_goal_ && nav_sent_ && !nav_handle_ && nav_state_ == kGoalRunning &&
             (now - nav_send_tp_) >= kNavHandshakeTimeout)
    {
      // goal_response 长时间未返回：推进代数并清已发标记，允许退避后重发。
      ++nav_gen_;
      nav_sent_ = false;
      nav_retry_target_ = target_point_id;
      nav_retry_route_ = route_point_ids;
      nav_retry_after_ = now + kNavRetryBackoff;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                           "B 导航目标 %d 握手超时，退避后重发", target_point_id);
    }
    const bool in_backoff = (target_point_id == nav_retry_target_ &&
                             route_point_ids == nav_retry_route_ && now < nav_retry_after_);
    need_send = nav_has_goal_ && !nav_sent_ && !in_backoff;
    gen = nav_gen_;
  }
  if (old) nav_client_->async_cancel_goal(old);
  if (!need_send || !nav_client_->action_server_is_ready()) return;

  NavigationTarget::Goal goal;
  goal.target_point_id = target_point_id;
  goal.route_point_ids.assign(route_point_ids.begin(), route_point_ids.end());
  rclcpp_action::Client<NavigationTarget>::SendGoalOptions options;
  options.goal_response_callback =
      [this, gen, target_point_id, route_point_ids](std::shared_ptr<NavHandle> handle) {
        std::shared_ptr<NavHandle> stale;
        {
          std::lock_guard<std::mutex> lock(mtx_);
          if (gen != nav_gen_)
          {
            stale = handle;  // 已被换掉的旧提交迟到：取消它，不覆盖当前目标
          }
          else if (!handle)
          {
            // 被 B 拒绝（可能是重启期/瞬态异常）：清 nav_sent_ 并退避重发，防止永久卡死。
            nav_state_ = kGoalIdle;
            nav_sent_ = false;
            nav_retry_target_ = target_point_id;
            nav_retry_route_ = route_point_ids;
            nav_retry_after_ = std::chrono::steady_clock::now() + kNavRetryBackoff;
          }
          else
          {
            nav_handle_ = handle;
          }
        }
        if (stale) nav_client_->async_cancel_goal(stale);
        if (!handle)
          RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                                "B 拒绝了导航目标 %d，退避后重试", target_point_id);
      };
  options.result_callback =
      [this, gen, target_point_id, route_point_ids](const NavHandle::WrappedResult& result) {
        std::lock_guard<std::mutex> lock(mtx_);
        if (gen != nav_gen_) return;  // 旧提交的迟到结果
        nav_handle_.reset();
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
          nav_state_ = kGoalSuccess;
        else
        {
          nav_state_ = kGoalIdle;
          nav_sent_ = false;  // 非本方取消的终止：清已发标记并退避，防止 20 Hz 抖动重发
          nav_retry_target_ = target_point_id;
          nav_retry_route_ = route_point_ids;
          nav_retry_after_ = std::chrono::steady_clock::now() + kNavRetryBackoff;
        }
      };
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (gen != nav_gen_) return;
    nav_send_tp_ = now;
    nav_retry_target_ = -1;
    nav_retry_route_.clear();
    nav_retry_after_ = {};
    nav_sent_ = true;
  }
  nav_client_->async_send_goal(goal, options);
  note_tx("nav_target");
}

// 取消自己提交的目标。B 自己决定后续，不发停车。
void RosPorts::nav_clear()
{
  std::shared_ptr<NavHandle> old;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!nav_has_goal_) return;
    old = nav_handle_;
    nav_handle_.reset();
    nav_has_goal_ = false;
    nav_sent_ = false;
    nav_target_ = -1;
    nav_route_.clear();
    nav_retry_target_ = -1;
    nav_retry_route_.clear();
    nav_retry_after_ = {};
    nav_state_ = kGoalIdle;
    ++nav_gen_;  // 之后到达的旧回调一律丢弃
  }
  if (old) nav_client_->async_cancel_goal(old);
}

GoalState RosPorts::nav_state()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return nav_state_;
}

int RosPorts::nav_phase()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return nav_phase_;
}

bool RosPorts::nav_ready()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return nav_ready_;
}

double RosPorts::nav_phase_age_s()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return input_age_locked("nav_phase") / 1000.0;
}

double RosPorts::pose_age_s()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return input_age_locked("odom") / 1000.0;
}

// 读底盘位姿（odom 回调刷进来的最新值）。
// 参数：无
// 返回：BasePose — B提供的decision位姿，x/y单位m、yaw单位rad。
//       stamp_ms 为本地接收时刻，读取时沿用已有接收年龄规则。
// 副作用：无，只加锁读
BasePose RosPorts::base_pose()
{
  std::lock_guard<std::mutex> lock(mtx_);
  auto result = pose_;
  result.valid &= input_age_locked("odom") <= cfg_.pose_stale_ms;
  return result;
}

// ------------------------------------------------------------------ 采购
// 购买只排入应用持有的A客户端，实际发布由常驻A接口子树驱动。
bool RosPorts::buy_ammo(int rounds)
{
  const bool accepted = request_purchase(true, rounds);
  return accepted;
}

bool RosPorts::buy_hp(int hp)
{
  const bool accepted = request_purchase(false, hp);
  return accepted;
}

bool RosPorts::request_purchase(bool ammo, int amount)
{
  if ((ammo && amount != 100) || (!ammo && amount != 1)) return false;
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (guard_enabled_ && sim_source_seen_) return false;
  }
  RefereeClient::Intent intent;
  intent.operation = ammo ? RefereeClient::Intent::REMOTE_AMMO : RefereeClient::Intent::REMOTE_HP;
  return referee_client_->enqueue(intent).has_value();
}

// 折叠由 B 独占驱动；决策只读状态。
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
  if (guard_enabled_ && sim_source_seen_) result.referee_alive.reset();
  if (!result.valid ||
      input_age_locked("referee") + ref_.source_age_ms > cfg_.ref_stale_ms)
  {
    if (input_age_locked("referee") + ref_.source_age_ms > cfg_.ref_stale_ms)
    {
      result.valid = false;
      result.referee_alive.reset();
    }
    result.own_outpost_hp = result.enemy_outpost_hp = -1;
    result.outpost_state_valid = false;
  }
  // A已输出own/enemy前哨血量；这里不再根据阵营交换。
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
  const int own_index = 0;
  const int enemy_index = 1;
  const double local_age = input_age_locked("referee");
  const double units_age = local_age + message.source_age_ms;
  const double activation_age = local_age + message.activation_source_age_ms;
  if (units_age <= 2500.0)
  {
    posts[own_index].source_age_ms = posts[enemy_index].source_age_ms = units_age;
    if (message.outpost_own_hp_valid)
    {
      posts[own_index].hp = message.outpost_own_hp;
    }
    if (message.outpost_enemy_hp_valid)
    {
      posts[enemy_index].hp = message.outpost_enemy_hp;
    }
  }
  if (activation_age <= 2500.0)
  {
    posts[own_index].activation_age_ms = posts[enemy_index].activation_age_ms =
        activation_age;
    posts[own_index].activation_known = message.outpost_own_activation_known;
    posts[enemy_index].activation_known = message.outpost_enemy_activation_known;
    if (message.outpost_own_activation_known)
    {
      posts[own_index].activation_time_s = message.outpost_own_activation_time_s;
    }
    if (message.outpost_enemy_activation_known)
    {
      posts[enemy_index].activation_time_s = message.outpost_enemy_activation_time_s;
    }
  }
  return posts;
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
  if (age_ms > cfg_.radar_stale_ms) return kRadarStale;
  return kRadarOk;
}

double RosPorts::radar_age_ms()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return radar_age_locked();
}

std::array<Observation::Enemy, 5> RosPorts::radar_enemies()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (guard_enabled_ && sim_source_seen_) return {};
  return radar_age_locked() <= cfg_.radar_lost_ms
             ? radar_enemies_ : std::array<Observation::Enemy, 5>{};
}

RadarTeamState RosPorts::radar_team_state()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (guard_enabled_ && sim_source_seen_) return {};
  return radar_age_locked() <= cfg_.radar_lost_ms ? radar_team_ : RadarTeamState{};
}

// ------------------------------------------------------------------ 自瞄

// 下发自瞄指令：选目标 + 是否开火。
// 参数：
//   type — 目标类型（英雄/步兵/哨兵等，具体编码按自瞄侧协议）
//   id — 装甲板/机器人编号，与 aim_view() 里的 targets[i].id 对应
//   fire — 本次是否开火（1 = 打，0 = 只跟不打）
//   free_fire — 是否允许自瞄自由开火（1 = 允许，0 = 必须由决策/Guard 放行）
// 返回：无
// 副作用：内容变化时生成新编号并发布 /aim_executor/intent，不等待自瞄回执
void RosPorts::aim_set(uint8_t type, uint16_t id, bool fire, bool free_fire)  // 目标/开火参数
{
  aim_set_calls_.fetch_add(1, std::memory_order_relaxed);
  if (aim_client_->submit(type, id, fire, free_fire)) note_tx("aim_cmd");
}

void RosPorts::aim_republish_pending()
{
  if (aim_client_ && aim_client_->republish_pending()) note_tx("aim_cmd");
}

uint64_t RosPorts::aim_set_count() const
{
  return aim_set_calls_.load(std::memory_order_relaxed);
}

void RosPorts::aim_cue_set(uint64_t request_id, bool valid, double target_yaw)
{
  if (!aim_cue_pub_) return;
  rm2027_interfaces::msg::AimCue cue;
  cue.request_id = request_id;
  const bool yaw_ok = std::isfinite(target_yaw);
  cue.valid = valid && yaw_ok;
  cue.target_yaw = yaw_ok ? wrap_pi(target_yaw) : 0.0;
  aim_cue_pub_->publish(cue);
  note_tx("aim_cue");
}

uint64_t RosPorts::aim_request_id()
{
  return aim_client_ ? aim_client_->current_request_id() : 0ULL;
}

int RosPorts::chassis_mode()
{
  std::lock_guard<std::mutex> lock(mtx_);
  return chassis_mode_;
}

void RosPorts::spin_omega_set(float omega_rad_s)
{
  if (!spin_omega_pub_) return;
  std_msgs::msg::Float32 msg;
  msg.data = std::isfinite(omega_rad_s) ? omega_rad_s : 0.0f;
  spin_omega_pub_->publish(msg);
  note_tx("spin_omega");
}

std::pair<RefereeClient::State::ConstSharedPtr, double> RosPorts::latest_referee_state() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return {latest_referee_state_, latest_referee_state_rx_s_};
}

uint64_t RosPorts::referee_rx_seq() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return referee_rx_seq_;
}

uint64_t RosPorts::aim_rx_seq() const
{
  std::lock_guard<std::mutex> lock(mtx_);
  return aim_rx_seq_;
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
  if ((guard_enabled_ && sim_source_seen_) || input_age_locked("aim_targets") > cfg_.aim_stale_ms)
  {
    return filtered;
  }
  filtered.gimbal_yaw = aim_.gimbal_yaw;
  filtered.gimbal_yaw_valid = aim_.gimbal_yaw_valid;
  if (!aim_.valid) return filtered;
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
  t.purchase_busy = referee_client_->ammo_busy() || referee_client_->hp_busy();
  if (guard_enabled_ && sim_source_seen_) return t;
  const auto fresh = [&](const char* name) { return input_age_locked(name) <= cfg_.ref_stale_ms; };
  const auto control_code = [](std::uint8_t value) {
    return value <= 2U ? static_cast<double>(value) : -1.0;
  };
  if (fresh("referee"))
  {
    t.enemy_base_hp = robot_hp_.enemy_base_hp;
    t.enemy_control = robot_hp_.enemy_control_degree;
    t.damage_difference = robot_hp_.damage_difference;
    t.mate_hp = {double(robot_hp_.ally_1_robot_hp), double(robot_hp_.ally_3_robot_hp),
                 double(robot_hp_.ally_4_robot_hp)};
  }
  if (fresh("referee"))
  {
    t.supply_active = field_event_.supply_zone_active;
    t.small_energy = field_event_.small_energy_state;
    t.big_energy = field_event_.big_energy_state;
    t.highland_gain = field_event_.own_highland_gain;
    t.own_outpost_control = control_code(field_event_.outpost_own_control);
    t.enemy_outpost_control = control_code(field_event_.outpost_enemy_control);
  }
  if (fresh("referee") && ground_pos_.valid)
  {
    const GroundPoint points[] = {
        ground_pos_.heavy_engineer, ground_pos_.standard_3, ground_pos_.standard_4};
    t.mates_known = true;
    for (size_t i = 0; i < 3; ++i)
    {
      t.mate_position_known[i] =
          std::isfinite(points[i].x) && std::isfinite(points[i].y) && points[i].x >= -0.5 &&
          points[i].x <= 28.5 && points[i].y >= -0.5 && points[i].y <= 15.5;
      t.mates_known &= t.mate_position_known[i];  // 旧v8线路维持原先的整体known语义
      if (t.mate_position_known[i])
      {
        t.mate_pos[i] = Vec2{points[i].x, points[i].y};
      }
    }
  }
  if (fresh("referee"))
  {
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
    if (latest_referee_state_)
    {
      t.can_remote_ammo = latest_referee_state_->can_remote_ammo ? 1 : 0;
      t.can_remote_heal = latest_referee_state_->can_remote_heal ? 1 : 0;
    }
    const bool strong = sentry_info_.posture_strengthened;
    if (t.posture == 1) t.posture_remain_s = strong ? sentry_info_.strengthened_attack_remain_s : sentry_info_.attack_pose_remain_s;
    if (t.posture == 2) t.posture_remain_s = strong ? sentry_info_.strengthened_defence_remain_s : sentry_info_.defence_pose_remain_s;
    if (t.posture == 3) t.posture_remain_s = strong ? sentry_info_.strengthened_move_remain_s : sentry_info_.move_pose_remain_s;
    t.self_weapon_heat_known = sentry_info_.has_weapon_heat && sentry_info_.barrel_heat_limit > 0;
    t.self_17mm_heat_ratio = t.self_weapon_heat_known
                                 ? static_cast<double>(sentry_info_.barrel_heat) /
                                       static_cast<double>(sentry_info_.barrel_heat_limit)
                                 : 0.0;
    t.injury_total_damage = sentry_info_.injury_total_damage;
    t.has_injury_damage = sentry_info_.has_injury_damage;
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

// 按位姿与区域划分自算当前区域。
// 洞中（B 反馈 phase=2）沿用洞外最近一次判区：洞体内部几何判区会中途翻面。
// 返回：Region 0..4；-1 = 位姿无效或未配置区域划分，决策层退回开局记账。
int RosPorts::current_region()
{
  std::lock_guard<std::mutex> lock(mtx_);
  if (nav_phase_ == kNavPhaseTunnel && frozen_region_ >= 0) return frozen_region_;
  if (!region_map_ || !pose_.valid || input_age_locked("odom") > cfg_.pose_stale_ms) return -1;
  const int region = region_map_->classify(Vec2{pose_.x, pose_.y}, 1);
  if (nav_phase_ != kNavPhaseTunnel) frozen_region_ = region;
  return region;
}

void RosPorts::configure_regions(std::shared_ptr<const nav::RegionMap> map)
{
  std::lock_guard<std::mutex> lock(mtx_);
  region_map_ = std::move(map);
  frozen_region_ = -1;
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
    return input_age_locked("referee") <= cfg_.ref_stale_ms ? robot_hp_.ally_base_hp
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
// 返回：控制度（量纲以业务接口定义为准）；-1 = 未知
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
    return input_age_locked("referee") <= cfg_.ref_stale_ms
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
