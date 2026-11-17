// ros2_libxr 转接桥：libxr 串口话题 ↔ ROS2 话题的纯字段映射。
// 接口唯一事实源：docs/communication_design.md（v3.x）
//   下行: sentry_ref → /referee/summary ； fold_state → /fold_state
//   上行: /ref_tx   → sentry_buy_bullet_num / sentry_remote_buy_bullet_times /
//                     sentry_remote_buy_hp_times / sentry_state
//         /fold_cmd → fold_cmd；/chassis_mode_cmd → chassis_mode
//   电控模式反馈: chassis_mode → /chassis_mode
// 桥不做协议解析、不做裁判编码、不做策略、不管时间；收什么转发什么。

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "rm2027_interfaces/msg/referee_summary.hpp"
#include "rm2027_interfaces/msg/sentry_command.hpp"
#include "ros2_libxr/referee_pack.hpp"
#include "ros2_libxr/shared_topic.hpp"

namespace
{
std::uint64_t now_us()
{
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

int open_serial(const std::string & port, int baud)
{
  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0)
  {
    return -1;
  }
  struct termios tio{};
  if (::tcgetattr(fd, &tio) != 0)
  {
    ::close(fd);
    return -1;
  }
  ::cfmakeraw(&tio);
  speed_t sp = B115200;
  switch (baud)
  {
    case 921600: sp = B921600; break;
    case 460800: sp = B460800; break;
    case 230400: sp = B230400; break;
    default: sp = B115200; break;
  }
  ::cfsetispeed(&tio, sp);
  ::cfsetospeed(&tio, sp);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~CRTSCTS;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  if (::tcsetattr(fd, TCSANOW, &tio) != 0)
  {
    ::close(fd);
    return -1;
  }
  ::tcflush(fd, TCIOFLUSH);
  return fd;
}
}  // namespace

namespace ros2_libxr
{

using RefereeSummary = rm2027_interfaces::msg::RefereeSummary;
using SentryCommand = rm2027_interfaces::msg::SentryCommand;

class BridgeNode : public rclcpp::Node
{
public:
  BridgeNode() : rclcpp::Node("ros2_libxr_bridge")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud", 115200);

    summary_pub_ = create_publisher<RefereeSummary>("/referee/summary", rclcpp::QoS(1));
    fold_state_pub_ = create_publisher<std_msgs::msg::UInt8>("/fold_state", rclcpp::QoS(1));
    chassis_mode_pub_ = create_publisher<std_msgs::msg::UInt8>("/chassis_mode", rclcpp::QoS(1));

    // 收到一条 /ref_tx，把 4 个字段各自打包成一帧串口话题，无缓存无重发
    ref_tx_sub_ = create_subscription<SentryCommand>(
        "/ref_tx", 10, [this](const SentryCommand::SharedPtr msg) {
          const SentryBulletNumWire bullet = msg->buy_bullet_num;
          send_topic("sentry_buy_bullet_num", &bullet, sizeof(bullet));
          const SentryBulletTimesWire bullet_times = msg->remote_buy_bullet_times;
          send_topic("sentry_remote_buy_bullet_times", &bullet_times, sizeof(bullet_times));
          const SentryHpTimesWire hp_times = msg->remote_buy_hp_times;
          send_topic("sentry_remote_buy_hp_times", &hp_times, sizeof(hp_times));
          const SentryStateWire state = msg->state;
          send_topic("sentry_state", &state, sizeof(state));
        });

    fold_cmd_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/fold_cmd", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (msg->data > 2) return;  // 0 保持 / 1 折叠 / 2 展开
          const FoldCmdWire v = msg->data;
          send_topic("fold_cmd", &v, sizeof(v));
        });

    chassis_mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/chassis_mode_cmd", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (msg->data > 3) return;
          const std::uint8_t mode = msg->data;
          send_topic("chassis_mode", &mode, sizeof(mode));
        });

    serial_thread_ = std::thread([this]() { serial_loop(); });
  }

  ~BridgeNode() override
  {
    running_.store(false);
    if (serial_thread_.joinable())
    {
      serial_thread_.join();
    }
    std::lock_guard<std::mutex> lock(write_mtx_);
    if (fd_ >= 0)
    {
      ::close(fd_);
      fd_ = -1;
    }
  }

private:
  // ------------------------------------------------------------------ 串口接收
  void serial_loop()
  {
    SharedTopicParser parser(8192);
    parser.set_handler([this](const SharedTopicParser::Frame & f) { on_frame(f); });

    std::vector<std::uint8_t> buffer(4096);
    std::uint64_t bad_reported = 0;
    while (running_.load())
    {
      if (fd_ < 0)
      {
        const int fd = open_serial(port_, baud_);
        if (fd < 0)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                               "等待下位机串口 %s（%d）…", port_.c_str(), baud_);
          std::this_thread::sleep_for(std::chrono::milliseconds(300));
          continue;
        }
        {
          std::lock_guard<std::mutex> lock(write_mtx_);
          fd_ = fd;
        }
        RCLCPP_INFO(get_logger(), "下位机串口已连接：%s @ %d", port_.c_str(), baud_);
      }

      struct pollfd pfd{};
      pfd.fd = fd_;
      pfd.events = POLLIN;
      const int pr = ::poll(&pfd, 1, 50);
      if (pr < 0)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      if (pr == 0)
      {
        continue;
      }
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
      {
        RCLCPP_WARN(get_logger(), "下位机串口断开，重连中");
        std::lock_guard<std::mutex> lock(write_mtx_);
        ::close(fd_);
        fd_ = -1;
        continue;
      }
      const ssize_t n = ::read(fd_, buffer.data(), buffer.size());
      if (n > 0)
      {
        parser.push(buffer.data(), static_cast<std::size_t>(n));
        if (parser.frames_bad() > bad_reported + 100)
        {
          bad_reported = parser.frames_bad();
          RCLCPP_WARN(get_logger(), "SharedTopic 坏帧累计 %lu（丢字节 %lu）",
                      static_cast<unsigned long>(parser.frames_bad()),
                      static_cast<unsigned long>(parser.bytes_dropped()));
        }
      }
      else if (n == 0)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    }
  }

  void on_frame(const SharedTopicParser::Frame & f)
  {
    if (f.topic_crc32 == sentry_ref_crc_)
    {
      if (f.payload_len != sizeof(RefereePackWire)) return;
      RefereePackWire wire{};
      std::memcpy(&wire, f.payload, sizeof(wire));
      publish_summary(wire);
    }
    else if (f.topic_crc32 == chassis_mode_crc_)
    {
      if (f.payload_len != sizeof(std::uint8_t)) return;
      std_msgs::msg::UInt8 msg;
      msg.data = f.payload[0];
      if (msg.data > 3) return;
      chassis_mode_pub_->publish(msg);
    }
    else if (f.topic_crc32 == fold_state_crc_)
    {
      if (f.payload_len != sizeof(FoldStateWire)) return;
      FoldStateWire v{};
      std::memcpy(&v, f.payload, sizeof(v));
      std_msgs::msg::UInt8 msg;
      msg.data = v;
      fold_state_pub_->publish(msg);
    }
    // 其余话题不在接口内，整帧丢弃
  }

  // ------------------------------------------------------------------ 字段搬运
  void publish_summary(const RefereePackWire & w)
  {
    RefereeSummary m;
    m.header.stamp = now();

    m.referee_alive = w.referee_alive != 0;

    m.game_type = w.game_type;
    m.game_progress = w.game_progress;
    m.stage_remain_time = w.stage_remain_time;
    m.sync_time_stamp = w.sync_time_stamp;

    m.robot_id = w.robot_id;
    m.robot_level = w.robot_level;
    m.remain_hp = w.remain_hp;
    m.max_hp = w.max_hp;
    m.shooter_cooling_value = w.shooter_cooling_value;
    m.shooter_heat_limit = w.shooter_heat_limit;
    m.chassis_power_limit = w.chassis_power_limit;
    m.power_gimbal_output = w.power_gimbal_output != 0;
    m.power_chassis_output = w.power_chassis_output != 0;
    m.power_launcher_output = w.power_launcher_output != 0;

    m.exchanged_bullet_num = w.exchanged_bullet_num;
    m.exchanged_bullet_times = w.exchanged_bullet_times;
    m.exchanged_blood_times = w.exchanged_blood_times;
    m.could_risen_free = w.could_risen_free != 0;
    m.could_risen_exchanged = w.could_risen_exchanged != 0;
    m.risen_cost = w.risen_cost;
    m.current_state = w.current_state;
    m.own_mech_state = w.own_mech_state != 0;
    m.out_of_combat = w.out_of_combat != 0;
    m.team_allowance_left = w.team_allowance_left;
    m.posture_strengthened = w.posture_strengthened != 0;
    m.attack_pose_remain_s = w.attack_pose_remain_s;
    m.defence_pose_remain_s = w.defence_pose_remain_s;
    m.move_pose_remain_s = w.move_pose_remain_s;
    m.strengthened_attack_remain_s = w.strengthened_attack_remain_s;
    m.strengthened_defence_remain_s = w.strengthened_defence_remain_s;
    m.strengthened_move_remain_s = w.strengthened_move_remain_s;

    m.own_base = w.own_base != 0;
    m.own_highland_center = w.own_highland_center != 0;
    m.enemy_highland_center = w.enemy_highland_center != 0;
    m.own_trapezium = w.own_trapezium != 0;
    m.enemy_trapezium = w.enemy_trapezium != 0;
    m.own_slope_before_r1b1 = w.own_slope_before_r1b1 != 0;
    m.own_slope_after_r1b1 = w.own_slope_after_r1b1 != 0;
    m.enemy_slope_before_r4b4 = w.enemy_slope_before_r4b4 != 0;
    m.enemy_slope_after_r4b4 = w.enemy_slope_after_r4b4 != 0;
    m.own_terrain_crossing_up_r2b2 = w.own_terrain_crossing_up_r2b2 != 0;
    m.own_terrain_crossing_down_r2b2 = w.own_terrain_crossing_down_r2b2 != 0;
    m.enemy_terrain_corrssing_up_r2b2 = w.enemy_terrain_corrssing_up_r2b2 != 0;
    m.enemy_terrain_corrssing_down_r2b2 = w.enemy_terrain_corrssing_down_r2b2 != 0;
    m.own_terrain_crossing_up_r3b3 = w.own_terrain_crossing_up_r3b3 != 0;
    m.own_terrain_crossing_down_r3b3 = w.own_terrain_crossing_down_r3b3 != 0;
    m.enemy_terrain_corrssing_up_r3b5 = w.enemy_terrain_corrssing_up_r3b5 != 0;
    m.enemy_terrain_corrssing_down_r3b3 = w.enemy_terrain_corrssing_down_r3b3 != 0;
    m.own_fortress = w.own_fortress != 0;
    m.own_outpost = w.own_outpost != 0;
    m.own_blood_supply_unoverlapping = w.own_blood_supply_unoverlapping != 0;
    m.own_blood_supply_overlapping = w.own_blood_supply_overlapping != 0;
    m.own_assemble = w.own_assemble != 0;
    m.enemy_assemble = w.enemy_assemble != 0;
    m.center_resource_rmul = w.center_resource_rmul != 0;
    m.enemy_fortress = w.enemy_fortress != 0;
    m.enemy_outpost = w.enemy_outpost != 0;
    m.own_tunnel_cross_down = w.own_tunnel_cross_down != 0;
    m.own_tunnel_cross_up = w.own_tunnel_cross_up != 0;
    m.own_tunnel_zrapezium_down = w.own_tunnel_zrapezium_down != 0;
    m.own_tunnel_zrapezium_up = w.own_tunnel_zrapezium_up != 0;
    m.enemy_tunnel_cross_down = w.enemy_tunnel_cross_down != 0;
    m.enemy_tunnel_cross_up = w.enemy_tunnel_cross_up != 0;
    m.enemy_tunnel_zrapezium_down = w.enemy_tunnel_zrapezium_down != 0;
    m.enemy_tunnel_zrapezium_up = w.enemy_tunnel_zrapezium_up != 0;

    m.bullet_17_remain = w.bullet_17_remain;
    m.our_outpose = w.our_outpose;
    m.red_base = w.red_base;
    m.ally_1_hp = w.ally_1_hp;
    m.ally_3_hp = w.ally_3_hp;
    m.ally_4_hp = w.ally_4_hp;
    m.enemy_base = w.enemy_base;
    m.outpost_r_hp = w.outpost_r_hp;
    m.outpost_b_hp = w.outpost_b_hp;
    m.damage_difference = w.damage_difference;
    m.ally_control_degree = w.ally_control_degree;
    m.enemy_control_degree = w.enemy_control_degree;
    m.remaining_gold_coin = w.remaining_gold_coin;

    m.supply_zone_active = w.supply_zone_active;
    m.small_energy_state = w.small_energy_state;
    m.big_energy_state = w.big_energy_state;
    m.fortress_r_state = w.fortress_r_state;
    m.fortress_b_state = w.fortress_b_state;
    m.base_gain_r_state = w.base_gain_r_state;
    m.base_gain_b_state = w.base_gain_b_state;
    m.own_highland_gain = w.own_highland_gain != 0;
    m.central_highland_r_state = w.central_highland_r_state;
    m.central_highland_b_state = w.central_highland_b_state;
    m.outpost_gain_r_state = w.outpost_gain_r_state;
    m.outpost_gain_b_state = w.outpost_gain_b_state;
    m.outpost_r_control = w.outpost_r_control;
    m.outpost_b_control = w.outpost_b_control;
    m.base_r_control = w.base_r_control;
    m.base_b_control = w.base_b_control;
    m.enemy_dart_hit_time_s = w.enemy_dart_hit_time_s;
    m.enemy_dart_hit_target = w.enemy_dart_hit_target;
    m.rmul_r_highland_activate = w.rmul_r_highland_activate;
    m.rmul_r_highland_control = w.rmul_r_highland_control;
    m.rmul_b_highland_activate = w.rmul_b_highland_activate;
    m.rmul_b_highland_control = w.rmul_b_highland_control;
    m.rmul_center_activate = w.rmul_center_activate;
    m.rmul_center_control = w.rmul_center_control;

    m.heavy_x = w.heavy_x;
    m.heavy_y = w.heavy_y;
    m.standard_3_x = w.standard_3_x;
    m.standard_3_y = w.standard_3_y;
    m.standard_4_x = w.standard_4_x;
    m.standard_4_y = w.standard_4_y;
    m.x = w.x;
    m.y = w.y;
    m.angle = w.angle;

    m.radar_sequence = w.radar_sequence;
    for (std::size_t i = 0; i < 4; ++i)
    {
      m.radar_robot_id[i] = w.radar[i].robot_id;
      m.radar_position_known[i] = w.radar[i].position_known != 0;
      m.radar_visible[i] = w.radar[i].visible != 0;
      m.radar_x[i] = w.radar[i].x;
      m.radar_y[i] = w.radar[i].y;
      m.radar_hp_known[i] = w.radar[i].hp_known != 0;
      m.radar_hp[i] = w.radar[i].hp;
      m.radar_buff_known[i] = w.radar[i].buff_known != 0;
      m.radar_healing_buff[i] = w.radar[i].healing_buff;
      m.radar_cooling_buff[i] = w.radar[i].cooling_buff;
      m.radar_defence_buff[i] = w.radar[i].defence_buff;
      m.radar_neg_defence[i] = w.radar[i].neg_defence;
      m.radar_attack_buff[i] = w.radar[i].attack_buff;
      m.radar_major_known[i] = w.radar[i].major_known != 0;
      m.radar_major_status[i] = w.radar[i].major_status;
    }
    m.enemy_coins_remaining = w.enemy_coins_remaining;
    m.enemy_coins_cumulative = w.enemy_coins_cumulative;
    m.enemy_sentry_posture_known = w.enemy_sentry_posture_known != 0;
    m.enemy_sentry_posture = w.enemy_sentry_posture;
    m.armor_known = w.armor_known != 0;
    m.armor_x_mm = w.armor_x_mm;
    m.armor_y_mm = w.armor_y_mm;
    m.armor_radius_mm = w.armor_radius_mm;

    m.map_target_x = w.map_target_x;
    m.map_target_y = w.map_target_y;

    m.cc_version = w.cc_version;
    m.cc_message_type = w.cc_message_type;
    m.cc_sequence = w.cc_sequence;
    m.r_outpost_status = w.r_outpost_status;
    m.b_outpost_status = w.b_outpost_status;
    m.r_mechanism_time = w.r_mechanism_time;
    m.b_mechanism_time = w.b_mechanism_time;
    m.cc_valid_mask = w.cc_valid_mask;
    m.cc_age_ms = w.cc_age_ms;
    m.cc_event_id = w.cc_event_id;
    m.cc_event_param = w.cc_event_param;

    summary_pub_->publish(m);
  }

  // ------------------------------------------------------------------ 串口发送
  void send_topic(const std::string & name, const void * payload, std::size_t len)
  {
    const auto it = tx_crc_.find(name);
    if (it == tx_crc_.end())
    {
      return;
    }
    std::uint8_t packet[512];
    const std::size_t total =
        EncodeSharedTopic(it->second, payload, len, now_us(), packet, sizeof(packet));
    if (total == 0)
    {
      return;
    }
    std::lock_guard<std::mutex> lock(write_mtx_);
    if (fd_ < 0)
    {
      return;
    }
    std::size_t offset = 0;
    while (offset < total)
    {
      const ssize_t w = ::write(fd_, packet + offset, total - offset);
      if (w <= 0)
      {
        break;
      }
      offset += static_cast<std::size_t>(w);
    }
  }

  // ------------------------------------------------------------------ 状态
  std::string port_;
  int baud_{115200};
  std::atomic<bool> running_{true};
  std::atomic<int> fd_{-1};
  std::mutex write_mtx_;
  std::thread serial_thread_;

  rclcpp::Publisher<RefereeSummary>::SharedPtr summary_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr fold_state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr chassis_mode_pub_;
  rclcpp::Subscription<SentryCommand>::SharedPtr ref_tx_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr fold_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr chassis_mode_sub_;

  std::unordered_map<std::string, std::uint32_t> tx_crc_ = {
      {"sentry_buy_bullet_num", TopicNameCrc32("sentry_buy_bullet_num")},
      {"sentry_remote_buy_bullet_times", TopicNameCrc32("sentry_remote_buy_bullet_times")},
      {"sentry_remote_buy_hp_times", TopicNameCrc32("sentry_remote_buy_hp_times")},
      {"sentry_state", TopicNameCrc32("sentry_state")},
      {"fold_cmd", TopicNameCrc32("fold_cmd")},
      {"chassis_mode", TopicNameCrc32("chassis_mode")},
  };
  std::uint32_t sentry_ref_crc_{TopicNameCrc32("sentry_ref")};
  std::uint32_t fold_state_crc_{TopicNameCrc32("fold_state")};
  std::uint32_t chassis_mode_crc_{TopicNameCrc32("chassis_mode")};
};

}  // namespace ros2_libxr

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ros2_libxr::BridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
