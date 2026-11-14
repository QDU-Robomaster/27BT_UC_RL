// 电控与上位机约定的 LibXR 业务载荷；全部具名字段，小端、紧凑排列。
// 布尔字段以 uint8_t 的 0/1 表示。字段顺序见 docs/communication_design.md。
#pragma once

#include <cstdint>

namespace ros2_libxr
{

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
  // ---- 机器人、比赛、购买与 RFID 业务状态 ----
  std::uint8_t robot_id;
  std::uint8_t robot_level;
  std::uint16_t remain_hp;
  std::uint16_t max_hp;
  std::uint16_t shooter_cooling_value;
  std::uint16_t shooter_heat_limit;
  std::uint16_t chassis_power_limit;
  std::uint8_t power_gimbal_output;
  std::uint8_t power_chassis_output;
  std::uint8_t power_launcher_output;
  std::uint8_t game_type;
  std::uint8_t game_progress;
  std::uint16_t stage_remain_time;
  std::uint64_t sync_time_stamp;
  std::uint16_t exchanged_bullet_num;
  std::uint16_t exchanged_bullet_times;  // 本局累计确认兑换成功次数，含操作手；扣费确认即计入
  std::uint16_t exchanged_blood_times;   // 不等待实际回血；不是收到请求次数
  std::uint8_t could_risen_free;
  std::uint8_t could_risen_exchanged;
  std::uint16_t risen_cost;
  std::uint8_t current_state;  // 基础姿态 1/2/3
  std::uint8_t own_mech_state;
  std::uint8_t own_base;
  std::uint8_t own_highland_center;
  std::uint8_t enemy_highland_center;
  std::uint8_t own_trapezium;
  std::uint8_t enemy_trapezium;
  std::uint8_t own_slope_before_r1b1;
  std::uint8_t own_slope_after_r1b1;
  std::uint8_t enemy_slope_before_r4b4;
  std::uint8_t enemy_slope_after_r4b4;
  std::uint8_t own_terrain_crossing_up_r2b2;
  std::uint8_t own_terrain_crossing_down_r2b2;
  std::uint8_t enemy_terrain_corrssing_up_r2b2;
  std::uint8_t enemy_terrain_corrssing_down_r2b2;
  std::uint8_t own_terrain_crossing_up_r3b3;
  std::uint8_t own_terrain_crossing_down_r3b3;
  std::uint8_t enemy_terrain_corrssing_up_r3b5;
  std::uint8_t enemy_terrain_corrssing_down_r3b3;
  std::uint8_t own_fortress;
  std::uint8_t own_outpost;
  std::uint8_t own_blood_supply_unoverlapping;
  std::uint8_t own_blood_supply_overlapping;
  std::uint8_t own_assemble;
  std::uint8_t enemy_assemble;
  std::uint8_t center_resource_rmul;
  std::uint8_t enemy_fortress;
  std::uint8_t enemy_outpost;
  std::uint8_t own_tunnel_cross_down;
  std::uint8_t own_tunnel_cross_up;
  std::uint8_t own_tunnel_zrapezium_down;
  std::uint8_t own_tunnel_zrapezium_up;
  std::uint8_t enemy_tunnel_cross_down;
  std::uint8_t enemy_tunnel_cross_up;
  std::uint8_t enemy_tunnel_zrapezium_down;
  std::uint8_t enemy_tunnel_zrapezium_up;
  std::uint16_t bullet_17_remain;
  std::uint16_t our_outpose;      // 基础段遗留；上位机以扩展段 outpost_r/b_hp（红蓝）为准
  std::uint16_t red_base;
  // 己方重装、3/4 步兵位置及保留字段
  float heavy_x, heavy_y;         // 第 0 槽：己方重装
  float standard_3_x, standard_3_y;
  float standard_4_x, standard_4_y;
  float sentry_pos_res_1, sentry_pos_res_2, sentry_pos_res_3, sentry_pos_res_4;
  float x, y, angle;  // 本机位置与朝向

  // ---- 其他业务状态 ----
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
  std::uint16_t remaining_gold_coin;      // 剩余金币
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
  float map_target_x;            // 操作手指点坐标（只取坐标；机器人 ID/键值/来源不进接口）
  float map_target_y;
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

static_assert(sizeof(RadarRobotWire) == 25, "radar payload layout changed");
static_assert(sizeof(RefereePackWire) == 335, "sentry_ref payload layout changed");

// 上行哨兵指令：一话题一字段，字段原样打包
using SentryBulletNumWire = std::uint16_t;        // sentry_buy_bullet_num
using SentryBulletTimesWire = std::uint16_t;       // sentry_remote_buy_bullet_times
using SentryHpTimesWire = std::uint16_t;           // sentry_remote_buy_hp_times
using SentryStateWire = std::uint8_t;             // sentry_state
using FoldCmdWire = std::uint8_t;                 // fold_cmd 0/1/2
using FoldStateWire = std::uint8_t;               // fold_state 0..4

}  // namespace ros2_libxr
