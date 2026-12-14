#include "sentry_decide/referee_executor.hpp"
// ports 回归测试（新架构）：裁判唯一入口 /referee/summary（RefereeSummary）。
// 验证：阵营校验、NAV 标定、总话题灌入后的裁判快照/前哨/哨兵信息/队友位置、
//       新版敌方数组与接收年龄、视觉雷达被 typed 源压制、购买计数与守卫、折叠 UInt8、
//       referee_alive 失效降级、sim 源粘性守卫。
#include "sentry_decide/ports_adapter.hpp"
#include "sentry_decide/core.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rm2027_interfaces/action/navigation_target.hpp>
#include <rm2027_interfaces/msg/aim_cue.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace sentry_decide;
using namespace std::chrono_literals;
void check(bool v, const char* text) { if (!v) throw std::runtime_error(text); }

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("ports_regression_test");
    RosPortsConfig cfg;
    cfg.pose_stale_ms = 120; cfg.aim_stale_ms = 120; cfg.fold_stale_ms = 120;
    cfg.ref_stale_ms = 300;
    for (int invalid_faction : {0, -1, 3}) {
      cfg.own_faction = invalid_faction;
      bool rejected = false;
      try { RosPorts invalid(node.get(), cfg); } catch (const std::invalid_argument&) { rejected = true; }
      check(rejected, "manual team must be explicitly red or blue");
    }
    cfg.own_faction = 1;
    using NavigationTarget = rm2027_interfaces::action::NavigationTarget;
    int captured_nav_count = 0;
    int captured_target = -1;
    std::vector<int> captured_route;
    auto nav_server = rclcpp_action::create_server<NavigationTarget>(
        node, cfg.nav_action_name,
        [](const rclcpp_action::GoalUUID&, std::shared_ptr<const NavigationTarget::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigationTarget>>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [&](const std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigationTarget>> goal) {
          ++captured_nav_count;
          captured_target = goal->get_goal()->target_point_id;
          captured_route = goal->get_goal()->route_point_ids;
          goal->succeed(std::make_shared<NavigationTarget::Result>());
        });
    RosPorts ports(node.get(), cfg);
    check(!ports.referee().referee_alive.has_value(), "startup liveness is unknown, not dead");
    RosPortsConfig blue_cfg = cfg; blue_cfg.own_faction = 2;
    RosPorts blue_ports(node.get(), blue_cfg);
    auto executor_a = std::make_shared<RefereeExecutor>(rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("own_team", "red")}));
    rclcpp::executors::SingleThreadedExecutor ex; ex.add_node(node); ex.add_node(executor_a);
    auto spin = [&](int ms) {
      auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
      do { ex.spin_some(); std::this_thread::sleep_for(2ms); } while (std::chrono::steady_clock::now() < end);
    };
    auto refpub = node->create_publisher<rm2027_interfaces::msg::RefereeSummary>(
        "/referee/summary", rclcpp::QoS(1));
    auto odompub = node->create_publisher<nav_msgs::msg::Odometry>(cfg.odom_topic, 10);
    auto aimpub = node->create_publisher<std_msgs::msg::Float64MultiArray>(cfg.aim_targets_topic, 10);
    auto foldpub = node->create_publisher<std_msgs::msg::UInt8>(cfg.fold_state_topic, 10);
    auto modepub = node->create_publisher<std_msgs::msg::UInt8>(cfg.chassis_mode_topic, 10);
    auto sourcepub = node->create_publisher<std_msgs::msg::String>(cfg.data_source_topic, 10);
    rm2027_interfaces::msg::AimCue last_cue; int cue_rx = 0;
    auto cue_sub = node->create_subscription<rm2027_interfaces::msg::AimCue>(
        cfg.aim_cue_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
        [&](rm2027_interfaces::msg::AimCue::SharedPtr m) { last_cue = *m; ++cue_rx; });
    float last_spin = -999.0f; int spin_rx = 0;
    auto spin_sub = node->create_subscription<std_msgs::msg::Float32>(
        cfg.spin_omega_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
        [&](std_msgs::msg::Float32::SharedPtr m) { last_spin = m->data; ++spin_rx; });
    int purchases = 0; rm2027_interfaces::msg::RefereeIntent purchase;
    auto sub = node->create_subscription<rm2027_interfaces::msg::RefereeIntent>(
        "/referee/intent", 10,
        [&](rm2027_interfaces::msg::RefereeIntent::SharedPtr m) { ++purchases; purchase = *m; });
    auto resultpub = node->create_publisher<rm2027_interfaces::msg::RefereeResult>("/referee/result", 10);
    spin(150);

    // ---------------------------------------------------------------- 总话题基线
    rm2027_interfaces::msg::RefereeSummary s;
    s.referee_alive = true;
    s.game_progress = 4; s.stage_remain_time = 300;
    s.remain_hp = 100; s.max_hp = 400;
    s.bullet_17_remain = 20; s.remaining_gold_coin = 500;
    s.ally_base_hp = 10000;
    s.enemy_base_hp = 8000;
    s.outpost_r_hp = 321; s.outpost_b_hp = 263;
    s.outpost_r_control = 1; s.outpost_b_control = 2;
    s.outpost_gain_r_state = 1; s.outpost_gain_b_state = 2;
    s.fortress_r_state = 1; s.fortress_b_state = 1;
    s.heavy_x = 26; s.heavy_y = 12;
    s.exchanged_bullet_num = 100; s.exchanged_bullet_times = 0; s.exchanged_blood_times = 0;
    s.out_of_combat = true; s.current_state = 3;
    s.team_allowance_left = 1000; s.posture_strengthened = false;
    s.attack_pose_remain_s = 12; s.defence_pose_remain_s = 0; s.move_pose_remain_s = 34;
    s.strengthened_attack_remain_s = 0; s.strengthened_defence_remain_s = 56;
    s.strengthened_move_remain_s = 78;
    s.enemy_hp.fill(65535);
    s.enemy_bullet_17_remain.fill(65535);
    s.enemy_major_status.fill(255);
    s.enemy_hp[0] = 320; s.enemy_bullet_17_remain[0] = 120;
    s.enemy_healing_buff[0] = 5; s.enemy_cooling_buff[0] = 260;
    s.enemy_defence_buff[0] = 30; s.enemy_neg_defence[0] = 7; s.enemy_attack_buff[0] = 400;
    s.enemy_major_status[1] = 1;
    s.enemy_x.fill(std::nan("")); s.enemy_y.fill(std::nan(""));
    s.enemy_x[2] = 7; s.enemy_y[2] = 8;
    s.enemy_hp[3] = 0;
    s.enemy_coins_remaining = 123; s.enemy_coins_cumulative = 789;
    s.enemy_sentry_posture = 6;
    s.outpost_r_mechanism_active = true; s.outpost_b_mechanism_active = true;
    s.outpost_r_mechanism_time = -9; s.outpost_b_mechanism_time = 0;
    s.r_mechanism_time = 1234; s.b_mechanism_time = -5678;
    refpub->publish(s);
    nav_msgs::msg::Odometry odom;
    odom.pose.pose.position.x = 4; odom.pose.pose.orientation.w = 1;
    odompub->publish(odom);
    std_msgs::msg::UInt8 fold; fold.data = kFoldUnfolded; foldpub->publish(fold);
    spin(40);

    check(ports.referee().valid && ports.referee().game_progress == 4 &&
              ports.referee().hp == 100 && ports.referee().hp_max == 400 &&
              ports.referee().shots == 20 && ports.referee().coins == 500,
          "summary fills the referee snapshot");
    check(ports.referee().own_outpost_hp == 321 && ports.referee().enemy_outpost_hp == 263 &&
              blue_ports.referee().own_outpost_hp == 321,
          "own/enemy outpost HP derives from fixed R/B slots by manual side");
    check(ports.referee().outpost_state == 1 && blue_ports.referee().outpost_state == 1 &&
              ports.referee().outpost_state_valid,
          "outpost control follows the manual side selection");
    check(ports.own_base_hp() == 10000 && ports.fold_state() == kFoldUnfolded,
          "base HP and fold state arrive");
    check(ports.base_pose().x == 4 && ports.base_pose().y == 0 &&
              blue_ports.base_pose().x == 4 && blue_ports.base_pose().yaw == 0,
          "decision consumes B pose unchanged for either faction");
    ports.nav_submit(42, {7, 8}); spin(80);
    check(captured_nav_count == 1 && captured_target == 42 &&
              captured_route == std::vector<int>{7, 8} && ports.nav_state() == kGoalSuccess,
          "decision submits target and ordered route point IDs to B");
    ports.nav_submit(42, {7, 8}); spin(20);
    check(captured_nav_count == 1, "identical target and route are not resubmitted");

    // 操作手接管后即使原目标为 kGoalSuccess，释放后仍可重新提交同一点归位。
    std_msgs::msg::UInt8 op_phase;
    op_phase.data = kNavPhaseOperator;
    auto phasepub = node->create_publisher<std_msgs::msg::UInt8>(cfg.nav_phase_topic, 10);
    spin(20);
    phasepub->publish(op_phase);
    spin(20);
    op_phase.data = kNavPhaseNormal;
    phasepub->publish(op_phase);
    spin(20);
    ports.nav_submit(42, {7, 8}); spin(80);
    check(captured_nav_count == 2, "operator takeover clears completed goal dedup so same point resubmits");

    // 操作手地图目标由 B 直接从 RefereeSummary 消费；RosPorts 不再暴露旧坐标接口。

    // ---------------------------------------------------------------- 前哨状态
    auto red_posts = ports.outpost_status(); auto blue_posts = blue_ports.outpost_status();
    check(red_posts[0].hp == 321 && red_posts[0].status == 0 &&
              red_posts[1].hp == 263 && red_posts[1].status == 0 &&
              blue_posts[0].hp == 321 && blue_posts[1].hp == 263,
          "R/B HP remains available; absent old four-state ownership stays unknown");
    check(red_posts[0].activation_known && red_posts[0].activation_time_s == -9 &&
              red_posts[1].activation_known && red_posts[1].activation_time_s == 0,
          "outpost timers use outpost fields, never base mechanism times");
    s.outpost_r_mechanism_active = false; s.outpost_b_mechanism_active = false;
    refpub->publish(s); spin(20);
    check(!ports.outpost_status()[0].activation_known &&
              !ports.outpost_status()[1].activation_known && ports.outpost_status()[0].hp == 321,
          "inactive mechanisms no longer expose an active timer; HP stays available");
    s.outpost_r_mechanism_active = true; s.outpost_b_mechanism_active = true;
    refpub->publish(s); spin(20);

    // ---------------------------------------------------------------- 战术量
    auto tactical = ports.tactical_state();
    check(tactical.own_outpost_control == 1 && tactical.enemy_outpost_control == 2 &&
              blue_ports.tactical_state().own_outpost_control == 1,
          "manual side selects team-relative field controls");
    check(tactical.can_free_respawn == -1 && tactical.can_buy_respawn == -1 &&
              tactical.respawn_cost_coin == -1 &&
              tactical.posture_normal_remain_s == std::array<double, 3>{12, 0, 34} &&
              tactical.posture_strengthened_remain_s == std::array<double, 3>{0, 56, 78} &&
              tactical.posture_remain_s == 34,
          "removed respawn facts stay unknown; posture budgets still include real zeros");
    check(tactical.mates_known && tactical.mate_pos[0].x == 26 && tactical.mate_pos[0].y == 12,
          "teammate positions retain fixed global coordinates");
    s.heavy_x = 0; s.heavy_y = 0;
    s.standard_3_x = std::nan(""); s.standard_4_x = 29;
    refpub->publish(s); spin(20);
    const auto partial = ports.tactical_state();
    check(partial.mate_position_known == std::array<bool, 3>{true, false, false} &&
              partial.mate_pos[0].x == 0 && !partial.mates_known,
          "each teammate position has its own known flag, bad coordinates isolated");
    s.heavy_x = 26; s.heavy_y = 12; s.standard_3_x = 3; s.standard_4_x = 4;
    refpub->publish(s); spin(20);

    // ---------------------------------------------------------------- 雷达（总话题内嵌）
    auto typed = ports.radar_enemies();
    check(typed[0].id == 101 && !typed[0].known && std::isnan(typed[0].rel.x) && typed[0].hp == 320 &&
              typed[0].allowance == 120 && typed[0].alive_known && typed[0].alive &&
              typed[0].buff_known && typed[0].healing_buff == 5 &&
              typed[0].cooling_buff == 260 && typed[0].defence_buff == 30 &&
              typed[0].negative_defence_buff == 7 && typed[0].attack_buff == 400,
          "typed HP and all buff widths survive independently of NaN unknown position");
    check(typed[1].id == 103 && typed[1].hp == -1 &&
              typed[1].major_status == 1 && !typed[1].alive &&
              typed[2].id == 104 && typed[2].known && typed[2].visible && typed[2].rel.x == 7 &&
              typed[4].id == 107 && typed[4].hp == 0 && typed[4].allowance == -1 && !typed[4].alive,
          "typed robot roles map into slots 0,1,2,4 with NaN unblocking");
    const auto macro = ports.radar_team_state();
    check(macro.macro_known && macro.coins == 123 && macro.cumulative_coins == 789 &&
              macro.sentry_posture == 6 && !macro.armor_known,
          "macro and posture transfer; removed armor metadata stays unknown");
    check(blue_ports.radar_enemies()[2].id == 4 && blue_ports.radar_enemies()[2].rel.x == 7,
          "enemy identity follows fixed slots and manual team; coordinates are unchanged");
    s.enemy_hp[0] = 65535; s.enemy_major_status[0] = 255;
    s.enemy_bullet_17_remain[0] = 65535; s.enemy_sentry_posture = 255;
    refpub->publish(s); spin(20);
    check(ports.radar_enemies()[0].hp == -1 && ports.radar_enemies()[0].allowance == -1 &&
              !ports.radar_enemies()[0].alive_known && ports.radar_team_state().sentry_posture == -1,
          "new message sentinels clear prior facts without legacy known flags");
    s.enemy_hp[0] = 320;
    ports.configure_radar(20, 80); spin(35);
    check(ports.radar_state() == kRadarStale, "radar enters kRadarStale between stale_ms and lost_ms");
    spin(70);
    check(ports.radar_state() == kRadarLost, "state reception expires when no summary arrives");
    refpub->publish(s); spin(20);
    check(ports.radar_state() == kRadarOk && ports.radar_enemies()[0].hp == 320,
          "new summary reception renews local age without an invented sequence");
    refpub->publish(s); spin(20);
    check(ports.radar_state() == kRadarOk, "identical summaries are valid new receptions");

    // ---------------------------------------------------------------- 自瞄过滤 & gimbal_yaw & cue / spin / chassis_mode
    std_msgs::msg::Float64MultiArray aim;
    aim.data = {2, 101, 1, 3, 0.5, 1000, 103, 1, 4, 0.2, 1000, -1.1};
    aimpub->publish(aim); spin(20);
    check(ports.aim_view().count == 2 && ports.aim_view().targets[0].id == 101 &&
              ports.aim_view().gimbal_yaw_valid && std::abs(ports.aim_view().gimbal_yaw + 1.1) < 1e-6 &&
              !blue_ports.aim_view().valid,
          "manual side filters aim and retains gimbal_yaw");
    aim.data = {1, 101, 1, -3.0, 0.1, 1000};  // negative distance_m invalid -> dropped++
    aimpub->publish(aim); spin(20);
    bool aim_drop_counted = false;
    for (const auto& l : ports.iface_report())
      if (l.name == "aim_targets" && l.dropped >= 1) aim_drop_counted = true;
    check(aim_drop_counted, "invalid aim_targets field increments dropped counter");

    check(ports.chassis_mode() == -1, "chassis_mode starts unknown (-1)");
    std_msgs::msg::UInt8 cm; cm.data = 2; modepub->publish(cm); spin(20);
    check(ports.chassis_mode() == 2, "chassis_mode caches latest mode");
    ports.aim_cue_set(55, true, 0.75);
    ports.spin_omega_set(5.25f);
    spin(20);
    check(cue_rx >= 1 && last_cue.request_id == 55 && last_cue.valid && std::abs(last_cue.target_yaw - 0.75) < 1e-6,
          "aim_cue publishes request_id, valid, target_yaw");
    check(spin_rx >= 1 && std::abs(last_spin - 5.25f) < 1e-5f,
          "spin_omega publishes Float32 omega");

    // ---------------------------------------------------------------- 购买
    check(!ports.buy_ammo(37), "remote ammo only in 100-round units");
    check(ports.buy_ammo(100), "queue A remote ammo intent");
    check(!ports.buy_ammo(100), "same-slot pending request blocks duplicate");
    ports.referee_client()->submit_pending(); spin(30);
    check(purchases == 1 && purchase.operation == rm2027_interfaces::msg::RefereeIntent::REMOTE_AMMO &&
              purchase.request_id != 0, "business intent has ID, not bridge cumulative command");
    ports.referee_client()->submit_pending(); spin(30);
    check(purchases == 1, "submitted intent is not published again within 100ms");
    std::this_thread::sleep_for(110ms);
    ports.referee_client()->submit_pending(); spin(30);
    check(purchases == 2 && purchase.request_id != 0, "unacknowledged intent republishes after 100ms");
    rm2027_interfaces::msg::RefereeResult result;
    result.request_id = purchase.request_id;
    result.operation = purchase.operation;
    result.status = rm2027_interfaces::msg::RefereeResult::SUCCEEDED;
    resultpub->publish(result); spin(30);
    std::this_thread::sleep_for(110ms);
    ports.referee_client()->submit_pending(); spin(30);
    check(purchases == 2, "acknowledged intent stops republishing");
    check(ports.buy_hp(1), "A result releases slot immediately without six-second wait");

    // ---------------------------------------------------------------- referee_alive
    s.referee_alive = false;
    refpub->publish(s); spin(20);
    check(!ports.referee().valid, "dead referee link invalidates the snapshot");
    check(ports.referee().referee_alive == std::optional<bool>(false) &&
              ports.referee().game_progress == 4,
          "explicit dead status and retained match stage survive A and ROS adaptation");
    s.referee_alive = true;
    refpub->publish(s); spin(20);
    check(ports.referee().valid, "alive link restores validity");
    check(ports.referee().referee_alive == std::optional<bool>(true), "raw liveness recovers");

    // ---------------------------------------------------------------- 折叠超时
    spin(160);
    check(ports.fold_state() == kFoldUnknown, "fold state expires without updates");
    foldpub->publish(fold); spin(20);
    check(ports.fold_state() == kFoldUnfolded, "fresh fold state restores");

    // ---------------------------------------------------------------- sim 守卫 & 超时降级
    // 先验证 referee 超时 (> ref_stale_ms=300ms) 会同时置 valid=false 且清除 referee_alive
    spin(320);
    check(!ports.referee().valid && !ports.referee().referee_alive.has_value(),
          "stale referee summary invalidates snapshot and resets referee_alive");
    refpub->publish(s); spin(20);
    check(ports.referee().valid, "fresh summary restores snapshot");

    ports.enable_data_source_guard();
    std_msgs::msg::String sim; sim.data = "sim";
    sourcepub->publish(sim); spin(20);
    check(!ports.referee().valid, "sim source trips guard");
    s.referee_alive = false;
    refpub->publish(s); spin(20);
    check(!ports.referee().valid && !ports.outpost_status()[0].activation_known,
          "sticky simulation guard survives fresh summaries");
    check(!ports.referee().referee_alive.has_value(),
          "source guard suppresses even explicit false plus four delegation input");
    check(!ports.buy_hp(1) && !ports.buy_ammo(100), "guard blocks purchases on both occupied and idle slots");
    check(!ports.radar_enemies()[2].known && !ports.radar_team_state().macro_known,
          "guard suppresses radar_enemies and radar_team_state");

    std::cout << "PASS: summary-only ingestion, fixed enemy slots, outpost facts, "
                 "purchases, fold, liveness and sticky guard\n";
    ex.remove_node(node);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n'; rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
