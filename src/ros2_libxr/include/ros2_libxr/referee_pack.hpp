// sentry_ref 串口载荷线格式 —— 通信文档 communication_design.md §4 的机器可读版
//
// 布局原则：全部字段为整字节（小端、紧凑、无对齐填充），不使用 C 位段，
// 避免跨编译器位段 ABI 差异。历史位段信息以下列"原始字 + 位移"表示：
//   game_type_progress  低 4 位 game_type，高 4 位 game_progress
//   sentry_w1           exchanged_bullet_num:11 | exchanged_bullet_times:4 |
//                       exchanged_blood_times:4 | could_risen_free:1 |
//                       could_risen_exchanged:1 | risen_cost:10 | 保留:1
//   sentry_w2           current_state:2 | own_mech_state:1（其余保留）
//   rfid_bits[5]        34 个连续位（LSB 起），点位顺序同固件 RFID 声明序：
//                       own_base, own_highland_center, enemy_highland_center,
//                       own_trapezium, enemy_trapezium,
//                       own_slope_before_r1b1, own_slope_after_r1b1,
//                       enemy_slope_before_r4b4, enemy_slope_after_r4b4,
//                       own_terrain_crossing_up_r2b2, own_terrain_crossing_down_r2b2,
//                       enemy_terrain_corrssing_up_r2b2, enemy_terrain_corrssing_down_r2b2,
//                       own_terrain_crossing_up_r3b3, own_terrain_crossing_down_r3b3,
//                       enemy_terrain_corrssing_up_r3b5, enemy_terrain_corrssing_down_r3b3,
//                       own_fortress, own_outpost,
//                       own_blood_supply_unoverlapping, own_blood_supply_overlapping,
//                       own_assemble, enemy_assemble, center_resource_rmul,
//                       enemy_fortress, enemy_outpost,
//                       own_tunnel_cross_down, own_tunnel_cross_up,
//                       own_tunnel_zrapezium_down, own_tunnel_zrapezium_up,
//                       enemy_tunnel_cross_down, enemy_tunnel_cross_up,
//                       enemy_tunnel_zrapezium_down, enemy_tunnel_zrapezium_up
//   power_outputs       bit0 云台输出、bit1 底盘输出、bit2 发射机构输出
//
// 桥不做任何解析判断，只按此表搬运到 /referee/summary（RefereeSummary.msg）。
#pragma once

#include <cstdint>

namespace ros2_libxr
{

constexpr std::size_t kRfidBits = 34;

struct [[gnu::packed]] RadarRobotWire
{
  std::uint16_t robot_id;
  std::uint8_t position_known;  // 0/1
  std::uint8_t visible;         // 0/1
  float x;
  float y;
  std::uint8_t hp_known;
  std::uint16_t hp;  // 未知=65535
  std::uint8_t buff_known;
  std::uint8_t healing_buff;
  std::uint16_t cooling_buff;
  std::uint8_t defence_buff;
  std::uint8_t neg_defence;
  std::uint16_t attack_buff;
  std::uint8_t major_known;
  std::uint8_t major_status;  // 0 存活/1 阵亡/2 无敌/3 无敌且弱化
};

struct [[gnu::packed]] RefereePackWire
{
  // ---- 基础段（对应固件 RobotGameRefereePack 基础字段） ----
  std::uint8_t robot_id;
  std::uint8_t robot_level;
  std::uint16_t remain_hp;
  std::uint16_t max_hp;
  std::uint16_t shooter_cooling_value;
  std::uint16_t shooter_heat_limit;
  std::uint16_t chassis_power_limit;
  std::uint8_t power_outputs;
  std::uint8_t game_type_progress;
  std::uint16_t stage_remain_time;
  std::uint64_t sync_time_stamp;
  std::uint32_t sentry_w1;
  std::uint32_t sentry_w2;
  std::uint8_t rfid_bits[(kRfidBits + 7) / 8];
  std::uint16_t bullet_17_remain;
  std::uint16_t our_outpose;      // 基础段遗留；上位机以扩展段 outpost_r/b_hp（红蓝）为准
  std::uint16_t red_base;
  // 0x020B（2027 阵容：重装 + 3 步兵 + 4 步兵 + 4 保留位；2026 的英雄/工程已不存在）
  float heavy_x, heavy_y;         // 第 0 槽：己方重装
  float standard_3_x, standard_3_y;
  float standard_4_x, standard_4_y;
  float sentry_pos_res_1, sentry_pos_res_2, sentry_pos_res_3, sentry_pos_res_4;
  float x, y, angle;  // 本机位置与朝向（0x0203）

  // ---- 扩展段（通信文档 §4.2） ----
  std::uint8_t referee_alive;  // 0/1，下位机自判裁判链路死活
  std::uint16_t ally_1_hp;
  std::uint16_t ally_3_hp;
  std::uint16_t ally_4_hp;
  std::uint16_t enemy_base;
  std::uint16_t outpost_r_hp;   // R 前哨血量（R/B 视角，供按红蓝取用）
  std::uint16_t outpost_b_hp;   // B 前哨血量
  std::int16_t damage_difference;
  std::uint16_t ally_control_degree;
  std::uint16_t enemy_control_degree;
  std::uint16_t remaining_gold_coin;      // 0x0208 剩余金币
  std::uint8_t supply_zone_active;
  std::uint8_t small_energy_state;
  std::uint8_t big_energy_state;
  std::uint8_t fortress_r_state;
  std::uint8_t fortress_b_state;
  std::uint8_t base_gain_r_state;
  std::uint8_t base_gain_b_state;
  std::uint8_t own_highland_gain;
  std::uint8_t central_highland_r_state;
  std::uint8_t central_highland_b_state;
  std::uint8_t outpost_gain_r_state;
  std::uint8_t outpost_gain_b_state;
  std::uint8_t outpost_r_control;
  std::uint8_t outpost_b_control;
  std::uint8_t base_r_control;
  std::uint8_t base_b_control;
  std::uint16_t enemy_dart_hit_time_s;
  std::uint8_t enemy_dart_hit_target;
  std::uint8_t rmul_r_highland_activate;
  std::uint8_t rmul_r_highland_control;
  std::uint8_t rmul_b_highland_activate;
  std::uint8_t rmul_b_highland_control;
  std::uint8_t rmul_center_activate;
  std::uint8_t rmul_center_control;
  std::uint8_t out_of_combat;
  std::uint16_t team_allowance_left;
  std::uint8_t posture_strengthened;
  std::uint8_t attack_pose_remain_s;
  std::uint8_t defence_pose_remain_s;
  std::uint8_t move_pose_remain_s;
  std::uint8_t strengthened_attack_remain_s;
  std::uint8_t strengthened_defence_remain_s;
  std::uint8_t strengthened_move_remain_s;
  std::uint32_t radar_sequence;
  RadarRobotWire radar[4];  // 0 敌重装 / 1 敌 3 步兵 / 2 敌 4 步兵 / 3 敌哨兵
  std::uint16_t enemy_coins_remaining;
  std::uint16_t enemy_coins_cumulative;
  std::uint8_t enemy_sentry_posture_known;
  std::uint8_t enemy_sentry_posture;
  std::uint8_t armor_known;
  std::uint16_t armor_x_mm;
  std::uint16_t armor_y_mm;
  std::uint16_t armor_radius_mm;
  float map_target_x;
  float map_target_y;
  std::uint8_t map_target_robot_id;
  std::uint8_t map_cmd_keyboard;
  std::uint16_t map_cmd_source;
  std::uint8_t cc_version;
  std::uint8_t cc_message_type;
  std::uint16_t cc_sequence;
  std::uint8_t r_outpost_status;
  std::uint8_t b_outpost_status;
  std::int32_t r_mechanism_time;
  std::int32_t b_mechanism_time;
  std::uint8_t cc_valid_mask;
  std::uint16_t cc_age_ms;
  std::int16_t cc_event_id;
  std::int32_t cc_event_param;
};

// 上行哨兵指令：一话题一字段，字段原样打包
using SentryBulletNumWire = std::uint16_t;        // sentry_buy_bullet_num
using SentryBulletTimesWire = std::uint8_t;       // sentry_remote_buy_bullet_times
using SentryHpTimesWire = std::uint8_t;           // sentry_remote_buy_hp_times
using SentryStateWire = std::uint8_t;             // sentry_state
using FoldCmdWire = std::uint8_t;                 // fold_cmd 0/1/2
using FoldStateWire = std::uint8_t;               // fold_state 0..4

}  // namespace ros2_libxr
