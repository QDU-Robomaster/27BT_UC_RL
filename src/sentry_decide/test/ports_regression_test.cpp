#include "sentry_decide/ports_adapter.hpp"
#include "sentry_decide/core.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace sentry_decide;
using namespace std::chrono_literals;
void check(bool v,const char* text){if(!v)throw std::runtime_error(text);}
int main(int argc,char** argv){
 rclcpp::init(argc,argv);
 try {
  auto node=std::make_shared<rclcpp::Node>("ports_regression_test");
  RosPortsConfig cfg; cfg.pose_stale_ms=120; cfg.aim_stale_ms=120; cfg.fold_stale_ms=120;
  cfg.ref_stale_ms=300;
  for(int invalid_faction : {0, -1, 3}) {
    cfg.own_faction=invalid_faction;
    bool rejected=false;
    try {RosPorts invalid(node.get(),cfg);} catch(const std::invalid_argument&) {rejected=true;}
    check(rejected,"manual team must be explicitly red or blue");
  }
  cfg.own_faction=1;
  RosPorts ports(node.get(),cfg);
  RosPortsConfig blue_cfg=cfg;blue_cfg.own_faction=2;
  RosPorts blue_ports(node.get(),blue_cfg);
  FrameTransform nav_transform; nav_transform.enabled=true; nav_transform.dx=10; nav_transform.dy=2; nav_transform.dyaw_deg=90;
  ports.configure_navigation_frame(nav_transform);
  blue_ports.configure_navigation_frame(nav_transform);
  rclcpp::executors::SingleThreadedExecutor ex; ex.add_node(node);
  auto spin=[&](int ms){auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(ms);
    do {ex.spin_some();std::this_thread::sleep_for(2ms);} while(std::chrono::steady_clock::now()<end);};
  auto refpub=node->create_publisher<std_msgs::msg::Float64MultiArray>(cfg.referee_topic,10);
  auto odompub=node->create_publisher<nav_msgs::msg::Odometry>(cfg.odom_topic,10);
  auto aimpub=node->create_publisher<std_msgs::msg::Float64MultiArray>(cfg.aim_targets_topic,10);
  auto foldpub=node->create_publisher<std_msgs::msg::Int32>(cfg.fold_state_topic,10);
  auto sourcepub=node->create_publisher<std_msgs::msg::String>(cfg.data_source_topic,10);
  auto infopub=node->create_publisher<rm2027_interfaces::msg::SentryInfo>("/referee/sentry_info",10);
  auto statuspub=node->create_publisher<rm2027_interfaces::msg::RobotStatus>("/referee/robot_status",10);
  auto eventpub=node->create_publisher<rm2027_interfaces::msg::FieldEvent>("/referee/field_event",10);
  auto groundpub=node->create_publisher<rm2027_interfaces::msg::GroundRobotPosition>("/referee/ground_robot_position",10);
  auto hppub =
      node->create_publisher<rm2027_interfaces::msg::RobotHP>("/referee/robot_hp", 10);
  auto rfidpub=node->create_publisher<rm2027_interfaces::msg::RfidStatus>("/referee/rfid",10);
  auto outpostpub=node->create_publisher<rm2027_interfaces::msg::OutpostStatus>("/referee/outpost_status",10);
  auto telemetrypub=node->create_publisher<rm2027_interfaces::msg::RadarTelemetry>("/referee/radar_telemetry",rclcpp::QoS(1).reliable());
  geometry_msgs::msg::PoseStamped goal;
  bool got_goal=false;
  auto goal_sub=node->create_subscription<geometry_msgs::msg::PoseStamped>(cfg.nav_goal_topic,10,
    [&](geometry_msgs::msg::PoseStamped::SharedPtr m){goal=*m;got_goal=true;});
  auto radarpub=node->create_publisher<rm2026_vision_interface::msg::SentryRadarSnapshot>(cfg.radar_topic,rclcpp::QoS(1).reliable());
  int purchases=0; rm2027_interfaces::msg::SentryCommand purchase;
  auto sub=node->create_subscription<rm2027_interfaces::msg::SentryCommand>("/referee/sentry_command",10,
    [&](rm2027_interfaces::msg::SentryCommand::SharedPtr m){++purchases;purchase=*m;});
  spin(150);
  rm2027_interfaces::msg::RobotHP initial_hp;
  initial_hp.outpost_r_hp = 321;
  initial_hp.outpost_b_hp = 0;
  hppub->publish(initial_hp);
  spin(10);
  check(!ports.referee().valid && ports.referee().own_outpost_hp == 321 &&
            ports.referee().enemy_outpost_hp == 0 &&
            blue_ports.referee().own_outpost_hp == 0,
        "official HP is readable before any aggregate summary exists, without inventing "
        "match validity");
  std_msgs::msg::Float64MultiArray ref; ref.data={4,100,400,20,500,1000,0,1,300,123,10000,0,0,0};
  refpub->publish(ref);
  nav_msgs::msg::Odometry odom; odom.pose.pose.position.x=4; odom.pose.pose.orientation.w=1;
  odompub->publish(odom);
  std_msgs::msg::Float64MultiArray aim; aim.data={2,101,1,3,0.5,1000,103,1,4,0.2,1000};aimpub->publish(aim);spin(20);
  check(ports.aim_view().count==2 && ports.tactical_state().faction==1 &&
        !blue_ports.aim_view().valid && blue_ports.tactical_state().faction==2,
        "manual side filters aim before any referee identity arrives");
  rm2027_interfaces::msg::FieldEvent event;event.outpost_r_control=1;event.outpost_b_control=2;
  eventpub->publish(event);
  rm2027_interfaces::msg::RfidStatus rfid;rfid.outpost_r=true;rfid.fortress_b=true;
  rfid.base_gain_r=true;rfidpub->publish(rfid);
  rm2027_interfaces::msg::RobotStatus status;status.robot_id=7;statuspub->publish(status);
  std_msgs::msg::Int32 fold;fold.data=kFoldUnfolded;foldpub->publish(fold);spin(40);
  check(ports.referee().valid && ports.referee().enemy_outpost_hp==0,"extended summary");
  check(std::abs(ports.base_pose().x-10)<1e-6 && std::abs(ports.base_pose().y-6)<1e-6 &&
        std::abs(wrap_pi(ports.base_pose().yaw-deg2rad(90)))<1e-6,"red NAV pose uses measured calibration T");
  check(std::abs(blue_ports.base_pose().x-18)<1e-6 && std::abs(blue_ports.base_pose().y-9)<1e-6 &&
        std::abs(wrap_pi(blue_ports.base_pose().yaw-deg2rad(-90)))<1e-6,
        "blue pose composes S after T, including translation and yaw");
  check(ports.nav_set_goal(7,6),"navigation goal accepted");spin(20);
  check(got_goal && std::abs(goal.pose.position.x-4)<1e-6 && std::abs(goal.pose.position.y-3)<1e-6,"inverse referee goal to navigation transform");
  got_goal=false;
  check(blue_ports.nav_set_goal(21,9),"blue navigation goal accepted");spin(20);
  check(got_goal && std::abs(goal.pose.position.x-4)<1e-6 && std::abs(goal.pose.position.y-3)<1e-6,
        "mirrored referee goal returns the same spawn-relative NAV point using inverse T after S");
  got_goal=false;
  check(blue_ports.nav_set_goal(7,6),"same global blue goal accepted");spin(20);
  check(got_goal && std::abs(goal.pose.position.x-7)<1e-6 && std::abs(goal.pose.position.y+11)<1e-6,
        "one fixed global location has different NAV coordinates after changing sides");
  rm2027_interfaces::msg::GroundRobotPosition ground;
  ground.valid=true;
  ground.heavy_engineer.x=26;ground.heavy_engineer.y=12;
  ground.standard_3=ground.heavy_engineer;ground.standard_4=ground.heavy_engineer;
  groundpub->publish(ground);spin(20);
  check(ports.tactical_state().mate_pos[0].x==26 && ports.tactical_state().mate_pos[0].y==12 &&
        blue_ports.tactical_state().mate_pos[0].x==26 && blue_ports.tactical_state().mate_pos[0].y==12,
        "raw referee teammate positions retain the fixed global coordinates for either side");
  ground.heavy_engineer.x = 0;
  ground.heavy_engineer.y = 0;
  ground.standard_3.x = std::nan("");
  ground.standard_4.x = 29;
  groundpub->publish(ground);
  spin(10);
  const auto partial_mates = ports.tactical_state();
  check(partial_mates.mate_position_known == std::array<bool, 3>{true, false, false} &&
            partial_mates.mate_pos[0].x == 0 && partial_mates.mate_pos[0].y == 0 &&
            !partial_mates.mates_known,
        "each teammate position has its own known flag, with zero valid and bad "
        "coordinates isolated");
  odompub->publish(odom);aimpub->publish(aim);foldpub->publish(fold);spin(20);
  check(ports.base_pose().valid && ports.aim_view().count==2 && ports.fold_state()==kFoldUnfolded,"fresh sensors");
  aim.data={5,106,1,1,0,1000,101,1,3,0.5,1000,3,1,1,0,1000,103,1,4,0.2,1000,107,0,2,0,1000};
  aimpub->publish(aim);spin(20);
  auto filtered=ports.aim_view();
  check(filtered.count==2 && filtered.targets[0].id==101 && filtered.targets[1].id==103 &&
        !filtered.targets[2].tracking,"red aim filters aerial, friendly and untracked slots compactly");
  status.robot_id=107;statuspub->publish(status);aimpub->publish(aim);spin(20);
  check(ports.aim_view().count==2 && ports.aim_view().targets[0].id==101 &&
        ports.tactical_state().faction==1,"opposite referee identity cannot change manual red side");
  aim.data={5,6,1,1,0,1000,1,1,3,0.5,1000,103,1,1,0,1000,4,1,4,0.2,1000,7,0,2,0,1000};
  aimpub->publish(aim);spin(20);filtered=blue_ports.aim_view();
  check(filtered.count==2 && filtered.targets[0].id==1 && filtered.targets[1].id==4,
        "manual blue side filters ground enemy IDs and drops friendly and aerial slots");
  status.robot_id=7;statuspub->publish(status);aimpub->publish(aim);spin(20);
  check(blue_ports.aim_view().count==2 && blue_ports.tactical_state().faction==2,
        "opposite referee identity cannot change manual blue side");
  auto red_state=ports.tactical_state();auto blue_state=blue_ports.tactical_state();
  check(red_state.own_outpost_control==1 && red_state.enemy_outpost_control==2 &&
        blue_state.own_outpost_control==2 && blue_state.enemy_outpost_control==1 &&
        red_state.own_outpost_rfid==1 && red_state.enemy_outpost_rfid==0 && red_state.base_rfid==1 &&
        blue_state.own_outpost_rfid==0 && blue_state.enemy_outpost_rfid==1 && blue_state.fortress_rfid==1,
        "manual side selects team-relative field controls and RFID data");
  status.robot_id=0;statuspub->publish(status);spin(20);
  check(blue_ports.aim_view().count==2 && ports.tactical_state().faction==1 &&
        blue_ports.tactical_state().faction==2,"unknown referee identity cannot clear manual side");
  aim.data={1,101,1,3,0.5,1100};aimpub->publish(aim);spin(20);
  check(ports.aim_view().count==1 && !ports.aim_view().targets[1].tracking,"clear removed targets");
  spin(160);
  check(!ports.base_pose().valid && !ports.aim_view().valid && ports.fold_state()==kFoldUnknown,"sensor expiration");
  spin(160);aimpub->publish(aim);spin(20);
  check(ports.aim_view().count==1 && ports.tactical_state().faction==1 &&
        blue_ports.tactical_state().faction==2,"stale referee identity does not suppress fresh enemy tracking");
  check(ports.tactical_state().own_outpost_control==-1 && ports.tactical_state().own_outpost_rfid==-1,
        "manual identity does not bypass freshness of actual field telemetry");
  check(ports.referee().valid && ports.referee().own_outpost_hp == -1 &&
            ports.referee().enemy_outpost_hp == -1 &&
            !ports.referee().outpost_state_valid,
        "retained match state must not retain stale optional outpost facts");
  odom.pose.pose.orientation.w=0;odompub->publish(odom);spin(20);check(!ports.base_pose().valid,"reject zero quaternion");
  ref.data[12]=3000;refpub->publish(ref);spin(20);
  check(ports.referee().valid && ports.referee().source_age_ms==3000 && !ports.buy_hp(1),
        "slow referee retains last valid match state but cannot authorize a purchase");
  ref.data[12]=0;refpub->publish(ref);
  rm2027_interfaces::msg::SentryInfo info;info.out_of_combat=true;info.posture=3;info.team_allowance_exchangeable=1000;
  check(ports.tactical_state().can_free_respawn == -1 &&
            ports.tactical_state().respawn_cost_coin == -1,
        "unreceived official eligibility and price stay unknown");
  info.can_free_respawn = false;
  info.can_buy_respawn = true;
  info.respawn_cost_coin = 0;
  info.attack_pose_remain_s = 12;
  info.defence_pose_remain_s = 0;
  info.move_pose_remain_s = 34;
  info.strengthened_attack_remain_s = 0;
  info.strengthened_defence_remain_s = 56;
  info.strengthened_move_remain_s = 78;
  infopub->publish(info);spin(30);
  const auto official = ports.tactical_state();
  check(official.can_free_respawn == 0 && official.can_buy_respawn == 1 &&
            official.respawn_cost_coin == 0 &&
            official.posture_normal_remain_s == std::array<double, 3>{12, 0, 34} &&
            official.posture_strengthened_remain_s == std::array<double, 3>{0, 56, 78} &&
            official.posture_remain_s == 34,
        "official respawn and every posture budget reach typed policy input, preserving "
        "genuine zeros");
  check(!ports.buy_ammo(37),"remote ammo only in 100-round units");
  check(ports.buy_ammo(100),"submit remote purchase");spin(30);
  check(purchases>0 && purchase.remote_allowance_times==1 && purchase.remote_hp_times==0,"count plus one");
  check(!ports.buy_ammo(100) && !ports.buy_hp(1),"pending purchase blocks duplicates");
  info.remote_allowance_exchange_times=1;infopub->publish(info);spin(250);
  check(!ports.buy_hp(1),"effect delay after count acknowledgment");
  rm2026_vision_interface::msg::SentryRadarSnapshot radar;
  radar.header.frame_id="referee_field";radar.faction=1;radar.sequence=1;radar.pipeline_epoch=1;
  const int roles[5]={1,3,4,6,7};
  for(int i=0;i<5;++i){radar.enemies[i].robot_id=100+roles[i];radar.enemies[i].robot_type=roles[i];
    radar.enemies[i].known=true;radar.enemies[i].visible=true;radar.enemies[i].x_m=6;radar.enemies[i].y_m=7;}
  radarpub->publish(radar);spin(20);
  check(ports.radar_enemies()[1].id==103 && !ports.radar_enemies()[3].known && ports.radar_enemies()[0].rel.x==6,"2027 radar slots in referee frame");
  check(!blue_ports.radar_enemies()[0].known,"blue side rejects radar declared for red despite stale referee ID");
  radar.faction=2;radar.sequence=2;
  for(int i=0;i<5;++i){radar.enemies[i].robot_id=roles[i];radar.enemies[i].x_m=22;radar.enemies[i].y_m=8;}
  radar.mates[0].known=true;radar.mates[0].x_m=26;radar.mates[0].y_m=12;radar.mates[0].lane=2;
  radarpub->publish(radar);spin(20);
  check(blue_ports.radar_enemies()[0].id==1 && blue_ports.radar_enemies()[0].rel.x==22 &&
        blue_ports.radar_enemies()[0].rel.y==8 &&
        ports.radar_enemies()[0].id==101 && ports.radar_enemies()[0].rel.x==6,
        "raw blue radar uses global referee coordinates; IDs select enemies while absolute coordinates remain global");
  check(blue_ports.radar_mates()[0].rel.x==26 && blue_ports.radar_mates()[0].rel.y==12 &&
        blue_ports.radar_mates()[0].lane==2,"radar teammate position and lane remain in the global referee frame");
  ports.configure_radar(20,40);spin(50);
  radar.faction=1;radar.sequence=1;
  for(int i=0;i<5;++i)radar.enemies[i].robot_id=100+roles[i];
  radarpub->publish(radar);spin(10);
  check(!ports.radar_enemies()[0].known,"same sequence cannot revive stale radar");

  // Legacy measurement age is diagnostic. A genuinely new broadcast renews the
  // transport even when values repeat; retransmitting its sequence does not.
  radar.sequence=2;radar.source_age_ms=5000;
  radarpub->publish(radar);spin(10);
  check(ports.radar_state()==kRadarOk && ports.radar_enemies()[0].known,
        "new radar packet remains online despite an old measurement age");
  spin(50);check(ports.radar_state()==kRadarLost,"radar transport expires without a new packet");
  radar.sequence=3;radarpub->publish(radar);spin(10);
  check(ports.radar_state()==kRadarOk && ports.radar_enemies()[0].rel.x==22,
        "new sequence with identical radar values renews reception");

  rm2027_interfaces::msg::OutpostStatus terminal;
  terminal.sample_seq=1;terminal.outpost_r_hp=0;terminal.outpost_r_status=2;
  terminal.outpost_b_hp=500;terminal.outpost_b_status=4;
  terminal.outpost_r_hp_valid=terminal.outpost_r_status_valid=true;
  terminal.outpost_b_hp_valid=terminal.outpost_b_status_valid=true;
  outpostpub->publish(terminal);spin(10);
  auto red_posts=ports.outpost_status();auto blue_posts=blue_ports.outpost_status();
  check(red_posts[0].hp==0 && red_posts[0].status==2 && red_posts[1].hp==500 && red_posts[1].status==4 &&
        blue_posts[0].hp==500 && blue_posts[0].status==4 && blue_posts[1].hp==0 && blue_posts[1].status==2,
        "terminal maps fixed R/B locations to each team without converting status into HP or ownership");
  spin(30);
  const double terminal_age = ports.outpost_status()[0].source_age_ms;
  outpostpub->publish(terminal);
  spin(10);
  check(ports.outpost_status()[0].source_age_ms > terminal_age + 5,
        "replaying the same terminal sample cannot reset its source age at the ROS "
        "consumer");
  auto invalid_terminal=terminal;invalid_terminal.sample_seq=2;
  invalid_terminal.outpost_r_hp=999;invalid_terminal.outpost_r_status=5;
  outpostpub->publish(invalid_terminal);spin(10);
  check(ports.outpost_status()[0].hp==0 && ports.outpost_status()[0].status==2,
        "invalid known official status cannot replace the last valid terminal snapshot");
  terminal.sample_seq=2;terminal.outpost_r_hp_valid=false;terminal.outpost_r_status=3;
  terminal.outpost_b_hp=333;terminal.outpost_b_status_valid=false;
  outpostpub->publish(terminal);spin(10);
  red_posts=ports.outpost_status();blue_posts=blue_ports.outpost_status();
  check(red_posts[0].hp==-1 && red_posts[0].status==3 && red_posts[1].hp==333 && red_posts[1].status==0 &&
        blue_posts[0].hp==333 && blue_posts[0].status==0 && blue_posts[1].hp==-1 && blue_posts[1].status==3,
        "terminal HP and official control status keep independent validity flags");
  terminal.sample_seq=3;terminal.source_age_ms=2501;
  outpostpub->publish(terminal);spin(10);
  check(ports.outpost_status()[0].hp==-1 && ports.outpost_status()[0].status==0 &&
        blue_ports.outpost_status()[0].hp==-1 && blue_ports.outpost_status()[1].status==0,
        "terminal source age beyond 2500ms makes both posts unknown");
  terminal.sample_seq=4;terminal.source_age_ms=2499;
  outpostpub->publish(terminal);spin(20);
  check(ports.outpost_status()[0].status==0,
        "local receipt age is added to terminal source age");

  ports.configure_radar(20,200);blue_ports.configure_radar(20,200);
  rm2027_interfaces::msg::RadarTelemetry telemetry;
  telemetry.header.frame_id="referee_field";telemetry.pipeline_epoch=7;telemetry.sequence=1;
  const int typed_roles[4]={1,3,4,7};
  for(int i=0;i<4;++i)telemetry.robots[i].official_robot_id=100+typed_roles[i];
  telemetry.robots[0].hp_known=true;telemetry.robots[0].hp=320;
  telemetry.robots[0].buff_known=true;telemetry.robots[0].healing_buff=5;
  telemetry.robots[0].cooling_buff=260;telemetry.robots[0].defence_buff=30;
  telemetry.robots[0].negative_defence_buff=7;telemetry.robots[0].attack_buff=400;
  telemetry.robots[1].ammo_known=true;telemetry.robots[1].ammo=73;
  telemetry.robots[1].major_status_known=true;telemetry.robots[1].major_status=1;
  telemetry.robots[1].hp=65535; // Deliberately populated bytes with an unset known flag.
  telemetry.robots[2].position_known=true;telemetry.robots[2].visible=true;
  telemetry.robots[2].x_m=7;telemetry.robots[2].y_m=8;
  telemetry.robots[3].hp_known=true;telemetry.robots[3].hp=0;
  telemetry.robots[3].ammo_known=true;telemetry.robots[3].ammo=0;
  telemetry.macro_known=true;telemetry.enemy_remaining_coins=123;telemetry.enemy_cumulative_coins=789;
  telemetry.enemy_gain_word=0xA5A51234u;telemetry.enemy_detection_control_word=0x12345678u;
  telemetry.sentry_posture_known=true;telemetry.sentry_posture=6;
  telemetry.armor_known=true;telemetry.armor_x_mm=12;telemetry.armor_y_mm=34;telemetry.armor_radius_mm=56;
  telemetrypub->publish(telemetry);spin(10);
  auto typed=ports.radar_enemies();
  check(typed[0].id==101 && !typed[0].known && typed[0].hp==320 && typed[0].allowance==-1 &&
        typed[0].alive_known && typed[0].alive && typed[0].buff_known &&
        typed[0].healing_buff==5 && typed[0].cooling_buff==260 && typed[0].defence_buff==30 &&
        typed[0].negative_defence_buff==7 && typed[0].attack_buff==400,
        "typed HP and all buff widths survive independently of unknown position and ammunition");
  check(typed[1].id==103 && typed[1].hp==-1 && typed[1].allowance==73 &&
        typed[1].major_status==1 && typed[1].alive_known && !typed[1].alive &&
        typed[2].id==104 && typed[2].known && typed[2].visible && typed[2].rel.x==7 && typed[2].rel.y==8 &&
        typed[2].hp==-1 && !typed[2].alive_known && !typed[3].known && typed[3].id==0 &&
        typed[4].id==107 && typed[4].hp==0 && typed[4].allowance==0 && typed[4].alive_known && !typed[4].alive,
        "typed robot roles map into slots 0,1,2,4 with independent ammo, major status, position and genuine zero HP");
  const auto macro=ports.radar_team_state();
  check(macro.macro_known && macro.coins==123 && macro.cumulative_coins==789 &&
        macro.gain_word==0xA5A51234u && macro.detection_control_word==0x12345678u &&
        macro.sentry_posture==6 && macro.armor_known && macro.armor_x_mm==12 &&
        macro.armor_y_mm==34 && macro.armor_radius_mm==56,
        "typed macro words, posture and armor-local data remain available without field-frame conversion");
  auto blue_telemetry=telemetry;
  for(int i=0;i<4;++i)blue_telemetry.robots[i].official_robot_id=typed_roles[i];
  blue_telemetry.robots[2].x_m=21;blue_telemetry.robots[2].y_m=6;
  telemetrypub->publish(blue_telemetry);spin(10);
  check(blue_ports.radar_enemies()[2].id==4 && blue_ports.radar_enemies()[2].rel.x==21 &&
        blue_ports.radar_enemies()[2].rel.y==6 && ports.radar_enemies()[2].id==104 &&
        ports.radar_enemies()[2].rel.x==7,
        "typed radar validates enemy IDs for each side while retaining global referee coordinates");

  ports.configure_radar(20,40);spin(50);
  telemetrypub->publish(telemetry);spin(10);
  check(ports.radar_state()==kRadarLost && !ports.radar_team_state().macro_known,
        "duplicate typed epoch and sequence cannot renew expired robot or macro telemetry");
  telemetry.sequence=2;telemetrypub->publish(telemetry);spin(10);
  check(ports.radar_state()==kRadarOk && ports.radar_enemies()[0].hp==320,
        "typed new sequence renews identical values despite cached old legacy measurement age");
  ports.configure_radar(20,200);
  radar.sequence=1000;radar.enemies[0].x_m=26;radarpub->publish(radar);spin(10);
  check(!ports.radar_enemies()[0].known && ports.radar_enemies()[0].hp==320 &&
        ports.radar_enemies()[2].rel.x==7,
        "legacy snapshots cannot overwrite the activated typed radar source");
  telemetry.pipeline_epoch=8;telemetry.sequence=0;
  for(auto& robot:telemetry.robots){robot.position_known=false;robot.visible=false;robot.hp_known=false;
    robot.ammo_known=false;robot.buff_known=false;robot.major_status_known=false;}
  telemetry.macro_known=false;telemetry.sentry_posture_known=false;telemetry.armor_known=false;
  telemetrypub->publish(telemetry);spin(10);
  typed=ports.radar_enemies();const auto cleared_macro=ports.radar_team_state();
  check(ports.radar_state()==kRadarOk && !typed[0].known && typed[0].hp==-1 && typed[0].allowance==-1 &&
        !typed[0].alive_known && !typed[0].buff_known && typed[0].cooling_buff==0 && typed[1].major_status==-1 &&
        !cleared_macro.macro_known && cleared_macro.coins==-1 && cleared_macro.cumulative_coins==-1 &&
        cleared_macro.gain_word==0 && cleared_macro.detection_control_word==0 &&
        cleared_macro.sentry_posture==-1 && !cleared_macro.armor_known && cleared_macro.armor_radius_mm==0,
        "a new pipeline epoch accepts reset sequence and clears all unknown fields instead of inheriting prior values");
  terminal.sample_seq=5;terminal.source_age_ms=0;
  terminal.outpost_r_hp_valid=terminal.outpost_b_status_valid=true;
  terminal.outpost_r_status=2;terminal.outpost_b_status=4;
  outpostpub->publish(terminal);spin(10);
  check(ports.outpost_status()[0].status==2,"fresh terminal status restores before source-guard test");
  terminal.sample_seq = 6;
  terminal.outpost_r_activation_known = true;
  terminal.outpost_r_activation_time_s = -9;
  terminal.outpost_b_activation_known = true;
  terminal.outpost_b_activation_time_s = 0;
  outpostpub->publish(terminal);
  spin(10);
  PlanState input_plan;
  Config input_config;
  const auto inputs = read_rule_sense(ports, input_config, input_plan);
  const auto blue_inputs = read_rule_sense(blue_ports, input_config, input_plan);
  check(inputs.outposts[0].activation_known &&
            inputs.outposts[0].activation_time_s == -9 &&
            inputs.outposts[1].activation_known &&
            inputs.outposts[1].activation_time_s == 0 &&
            blue_inputs.outposts[0].activation_known &&
            blue_inputs.outposts[0].activation_time_s == 0 &&
            blue_inputs.outposts[1].activation_known &&
            blue_inputs.outposts[1].activation_time_s == -9,
        "signed official activation reaches the production rule input with known zero "
        "and unchanged team perspective");
  terminal.sample_seq = 7;
  terminal.source_age_ms = 2600;
  terminal.activation_source_age_ms = 0;
  outpostpub->publish(terminal);
  spin(10);
  check(ports.outpost_status()[0].hp == -1 && ports.outpost_status()[0].status == 0 &&
            ports.outpost_status()[0].activation_known,
        "stale unit status does not clear still-fresh signed activation facts");
  terminal.sample_seq = 8;
  terminal.source_age_ms = 0;
  terminal.activation_source_age_ms = 2600;
  outpostpub->publish(terminal);
  spin(10);
  check(ports.outpost_status()[0].hp >= 0 && !ports.outpost_status()[0].activation_known,
        "stale activation does not clear still-fresh HP and control");
  terminal.sample_seq = 9;
  terminal.activation_source_age_ms = 0;
  terminal.outpost_r_activation_known = terminal.outpost_b_activation_known = false;
  outpostpub->publish(terminal);
  spin(10);
  check(!ports.outpost_status()[0].activation_known &&
            !ports.outpost_status()[1].activation_known,
        "an explicitly unknown new sample clears previous activation instead of "
        "inheriting it");
  rm2027_interfaces::msg::RobotHP hp;
  hp.outpost_r_hp = 300;
  hp.outpost_b_hp = 400;
  hp.ally_base_hp = 900;
  hppub->publish(hp);
  spin(10);
  check(ports.referee().own_outpost_hp == 300 &&
            ports.referee().enemy_outpost_hp == 400 &&
            blue_ports.referee().own_outpost_hp == 400 &&
            blue_ports.referee().enemy_outpost_hp == 300,
        "fresh official HP stays available when the aggregate summary or terminal source "
        "is disconnected");
  hp.outpost_b_hp = 0;
  hppub->publish(hp);
  spin(10);
  check(ports.referee().enemy_outpost_hp == 0 && blue_ports.referee().own_outpost_hp == 0,
        "a new authoritative HP zero is input evidence, not inferred from control state");
  ground = rm2027_interfaces::msg::GroundRobotPosition{};
  ground.valid = true;
  groundpub->publish(ground);
  infopub->publish(info);
  eventpub->publish(event);
  spin(10);
  ports.configure_radar(20, 40);
  spin(50);
  check(ports.radar_state() == kRadarLost && ports.tactical_state().mates_known &&
            ports.tactical_state().can_buy_respawn == 1 && ports.own_base_hp() == 900,
        "radar outage does not clear separately received fresh teammate, sentry or HP "
        "facts");
  spin(310);
  refpub->publish(ref);
  eventpub->publish(event);
  spin(10);
  const auto expired_official = read_rule_sense(ports, input_config, input_plan);
  check(expired_official.tactical.can_free_respawn == -1 &&
            expired_official.tactical.respawn_cost_coin == -1 &&
            expired_official.tactical.posture_normal_remain_s ==
                std::array<double, 3>{-1, -1, -1} &&
            expired_official.tactical.posture_strengthened_remain_s ==
                std::array<double, 3>{-1, -1, -1} &&
            expired_official.tactical.mate_position_known ==
                std::array<bool, 3>{false, false, false} &&
            expired_official.tactical.own_outpost_control == 1 &&
            expired_official.referee.enemy_outpost_hp == -1 && ports.own_base_hp() == -1,
        "fresh field/summary messages do not renew expired HP, teammate positions, "
        "respawn or posture budgets");
  ports.enable_data_source_guard();std_msgs::msg::String sim;sim.data="sim";sourcepub->publish(sim);spin(20);
  check(!ports.referee().valid,"sim source trips guard");
  check(ports.outpost_status()[0].hp==-1 && ports.outpost_status()[0].status==0,
        "sticky simulation source guard also blocks terminal outpost facts");
  infopub->publish(info);
  spin(10);
  check(ports.tactical_state().can_buy_respawn == -1 &&
            !ports.outpost_status()[0].activation_known && ports.own_base_hp() == -1,
        "newly received official fields cannot bypass the sticky source guard");
  refpub->publish(ref);spin(20);check(!ports.referee().valid,"summary cannot clear sim guard");
  check(!ports.buy_hp(1),"guard blocks purchases");
  std::cout<<"PASS: ROS freshness, terminal control, typed radar fields/epochs, sticky source guard and purchases\n";
  ex.remove_node(node);
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
