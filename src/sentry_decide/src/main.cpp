// 决策层 ROS 节点（骨架）
// 作用：按 tick_hz（默认 20 Hz）跑行为树并发布观测与掩码，接收 RL 的决策。
// 注意：感知与执行都在 Ports 适配层，本文件只做接线与序列化。
//
// 术语速查（后面出现不再重复解释）：
//   RL         — Reinforcement Learning，强化学习策略网络，输出 13 个整数的高层决策
//   BT         — BehaviorTree，行为树（behaviortree_cpp），把决策拆成可执行的动作序列
//   Guard      — 安全过滤层，在仲裁之后再过一遍，挡掉撞人 / 违规开火 / 乱买
//   观测       — 149 维 double 向量（RL I/O v2），扁平化后发给 RL
//   掩码       — 变长整数数组，告诉 RL 这一帧哪些动作是合法的
#include <sstream>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "sentry_decide/application.hpp"
#include <std_srvs/srv/trigger.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <rm2027_interfaces/msg/decision_input.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <cmath>
#include <memory>
#include <string>

#include "sentry_decide/bt_nodes.hpp"
#include "sentry_decide/combat_spin.hpp"
#include "sentry_decide/config_loader.hpp"
#include "sentry_decide/fixed_opening.hpp"
#include "sentry_decide/gimbal_cue.hpp"
#include "sentry_decide/navigation_core.hpp"
#include "sentry_decide/observation_wire.hpp"
#include "sentry_decide/ports_adapter.hpp"
#include "sentry_decide/rl_action.hpp"
#include "sentry_decide/track_estimator.hpp"

// 本文件用到的 Config / Observation / Context 等类型都在这个命名空间里
using namespace sentry_decide;

// 匿名命名空间：下面的 DecideNode 只在本文件可见
namespace
{

// 做什么：整个决策层的 ROS 2 节点，持有上下文、端口、行为树和所有话题接线。
// 生命周期：构造时一次性把参数/配置/树/话题/定时器都建好，之后每 tick 只跑 tree_.tickOnce()
class DecideNode : public rclcpp::Node
{
public:
  // 做什么：节点构造函数。声明参数 → 建端口 → 载入配置 → 建行为树 → 开话题 → 起定时器。
  // 参数：无（所有可调项都走 ROS 2 参数，见下面的参数表）
  // 返回值：无
  // 副作用：
  //   - 创建 ctx_（全树共享上下文）、端口对象、发布器、订阅器、参数回调、tick 定时器
  //   - tree_file 为空时读 sentry_decide 包 share 目录下的 trees/main.xml
  //   - 立即发一帧 schema 哈希（transient_local，晚启动的 RL 侧也能收到）
  //   - decision_log 非空时以追加模式打开日志文件
  // 抛出：tick_hz 非有限或不在 [1,200] → std::invalid_argument；
  //       配置 yaml 加载失败 → std::runtime_error
  //
  // 参数表（名字 — 类型、默认值、含义）：
  //   tree_file              — string，""，行为树 xml 路径；空 = 用包内默认 main.xml
  //   tick_hz                — double，20.0，树 tick 频率（Hz），有限且 ∈ [1,200]
  //   config_file            — string，**必填**，配置 yaml 路径（点位/隧道/话题表都在里面）
  //   data_source            — string，"real"，数据源开关：sim = 接仿真/模拟数据，
  //                            real = 接实车真实数据。两者只是**话题表不同**，
  //                            数据一律经真实 ROS 话题进出，没有进程内注水通道。
  //   decision_log           — string，""，JSONL 决策日志路径；空 = 不记录
  //   own_team               — string，必填 red/blue，开局人工指定己方；不从裁判 ID 推断
  //   schema_hash            — string，"sentry-obs-v11-149"，观测 schema 标识，须与模型一致
  explicit DecideNode() : rclcpp::Node("sentry_decide")
  {
    // 树文件路径：没显式给就用包安装目录里的默认树
    std::string tree_file = declare_parameter<std::string>("tree_file", "");
    if (tree_file.empty())
    {
      tree_file = ament_index_cpp::get_package_share_directory("sentry_decide") +
                  "/trees/main.xml";
    }
    // tick_hz：树 tick 频率，单位 Hz，默认 20（约 50 ms 一帧）
    const double hz = declare_parameter<double>("tick_hz", 20.0);
    if (!std::isfinite(hz) || hz < 1.0 || hz > 200.0)  // 频率非法就不让节点起来
    {
      throw std::invalid_argument("tick_hz must be finite and in [1,200]");
    }

    observation_instance_ = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    ctx_ = std::make_shared<Context>();  // 全树共享的状态容器，节点只持有它的指针
    if (get_node_parameters_interface()->get_parameter_overrides().count("profile"))
      throw std::invalid_argument("profile has been removed; only full RL is supported");

    // 配置：**必填**。以前 config_file 为空会退到内置演示配置，那条路径已经删掉：
    // 演示配置会绕开真实话题，正是"所有数据必须从真实接口进来"要禁止的东西。
    const std::string config_file = declare_parameter<std::string>("config_file", "");
    if (config_file.empty())
    {
      throw std::invalid_argument(
          "config_file 必填：请显式给出 decision.yaml 路径（例如 "
          "$(ros2 pkg prefix sentry_decide)/share/sentry_decide/config/decision.yaml）");
    }
    Config loaded;                                    // 先装到临时对象，成功了再替换
    const LoadResult lr = load_config(config_file, loaded);  // 解析 yaml
    if (!lr.ok) throw std::runtime_error("配置加载失败: " + lr.error);
    for (const auto& w : lr.warnings)  // 告警不影响启动，逐条打出来给人看
    {
      RCLCPP_WARN(get_logger(), "配置告警: %s", w.c_str());
    }
    ctx_->max_rl_seq_lag = std::max(1, static_cast<int>(std::ceil(hz * loaded.rl_timeout_ms / 1000.0)));
    ctx_->cfg = loaded;  // 整体替换进上下文
    track_estimator_.configure(ctx_->cfg.track_estimator);
    spin_controller_.reset();
    RCLCPP_INFO(get_logger(),
                "配置已加载: %s（点位 %zu，隧道 %zu，strategy=%d，pure_rl）",
                config_file.c_str(), ctx_->cfg.points.size(), ctx_->cfg.tunnels.size(),
                ctx_->cfg.strategy);

    // ---- 数据源开关：sim = 仿真/模拟数据，real = 实车真实数据（默认 real，安全优先）
    // 开关只决定**用哪张话题表**（cfg.topics_sim / cfg.topics_real），不决定端口实现：
    // 两种模式下数据都从真实 ROS 话题进出，消息类型完全一致。
    const std::string data_source = declare_parameter<std::string>("data_source", "real");
    if (data_source != "sim" && data_source != "real")
    {
      throw std::invalid_argument("data_source 只能是 sim 或 real，收到: " + data_source);
    }
    rcl_interfaces::msg::ParameterDescriptor team_descriptor;
    team_descriptor.description = "开局人工指定己方 red/blue，不使用裁判机器人 ID 核实；换边需重启";
    team_descriptor.read_only = true;
    const std::string own_team = declare_parameter<std::string>("own_team", "", team_descriptor);
    if (own_team != "red" && own_team != "blue")
      throw std::invalid_argument("own_team 必填：开局指定 red 或 blue（不支持 auto）");
    // 点/洞固定为己方战略模板；A提供己方业务数据，B提供decision位姿。
    data_source_ = data_source;  // 存进成员，供 1 Hz 接口统计一起报出去
    const bool sim_mode = (data_source == "sim");
    const TopicMap& tm = sim_mode ? ctx_->cfg.topics_sim : ctx_->cfg.topics_real;
    {
      std::string bad;  // 第一个空字段名
      if (!tm.all_named(bad))
      {
        throw std::runtime_error("话题表 topics." + data_source + " 的字段 " + bad + " 为空");
      }
    }
    RosPortsConfig rcfg;  // 把选中的话题表灌进适配层配置
    rcfg.own_faction = own_team == "red" ? 1 : 2;
    rcfg.odom_topic = tm.odom;
    rcfg.fold_state_topic = tm.fold_state;
    // C固定使用 /aim_executor/*；旧话题表 aim_cmd 不再控制命令出口。
    rcfg.aim_targets_topic = tm.aim_targets;
    rcfg.aim_cue_topic = tm.aim_cue;
    rcfg.spin_omega_topic = tm.spin_omega;
    rcfg.chassis_mode_topic = tm.chassis_mode;
    rcfg.data_source_topic = tm.data_source;
    rcfg.ref_stale_ms = ctx_->cfg.ref_stale_ms;
    rcfg.pose_stale_ms = ctx_->cfg.pose_stale_ms;
    rcfg.aim_stale_ms = ctx_->cfg.aim_stale_ms;
    rcfg.fold_stale_ms = ctx_->cfg.fold_stale_ms;
    rcfg.radar_stale_ms = ctx_->cfg.radar_stale_ms;
    rcfg.radar_lost_ms = ctx_->cfg.radar_lost_ms;
    ros_ports_ = std::make_shared<RosPorts>(this, rcfg);
    ctx_->ports = ros_ports_;
    ros_ports_->aim_client()->set_min_hold_s(ctx_->cfg.aim_switch_min_hold_s);
    // 区域由决策侧按位姿自算（不再订阅 /current_region），划分文件与 B 共用同一份真源。
    if (ctx_->cfg.geometry_dir.empty())
    {
      RCLCPP_WARN(get_logger(), "未配置 geometry 目录：无法自算区域，退回开局记账");
    }
    else
    {
      auto regions = std::make_shared<nav::RegionMap>();
      std::string region_error;
      if (!regions->load(ctx_->cfg.geometry_dir + "/rmuc2027-region-partition.yaml", region_error))
        throw std::runtime_error("区域划分加载失败: " + region_error);
      ros_ports_->configure_regions(regions);
    }
    ros_ports_->configure_radar(ctx_->cfg.radar_stale_ms,
                                ctx_->cfg.radar_lost_ms);
    if (ctx_->cfg.field_to_map.enabled)
      throw std::invalid_argument("decision geometry must already use referee_field; configure nav_to_field only");
    if (ctx_->cfg.enemy_rel_frame != 1)
      throw std::invalid_argument("enemy_rel_frame must be 1: odom yaw is a fixed navigation reference, not chassis yaw");

    if (sim_mode)
    {
      // 仿真模式必须显眼：这台上如果其实是实车，看到这条日志就该立刻停下来查
      RCLCPP_WARN(get_logger(),
                  "==== 数据源 = sim（仿真/模拟）==== 本进程按仿真数据决策，"
                  "**不得用于实车**。上实车前请把 data_source 改回 real。");
    }
    else
    {
      // 实车模式：开硬保护。任何自称 "sim" 的数据源一出现，立刻作废裁判快照让 Guard 停车。
      ros_ports_->enable_data_source_guard();
      RCLCPP_INFO(get_logger(),
                  "==== 数据源 = real（实车）==== 已开启仿真数据守卫："
                  "一旦收到 %s 声明为 \"sim\"，立即作废裁判快照并停车。",
                  tm.data_source.c_str());
    }
    trace_pub_ = create_publisher<std_msgs::msg::String>("/sentry/decision_trace", 10);
    // 决策日志（纯RL复盘）：每 tick 一行 JSONL，含 obs/mask/原始RL/执行检查结果。
    // 空 = 关闭；日志用于逐帧核对原始RL与实际提交状态。
    decision_log_ = declare_parameter<std::string>("decision_log", "");  // 空 = 不记日志
    if (!decision_log_.empty())
    {
      log_ofs_.open(decision_log_, std::ios::out | std::ios::app);  // 追加写，别覆盖旧场次
      if (!log_ofs_) RCLCPP_ERROR(get_logger(), "打不开决策日志 %s", decision_log_.c_str());
      else RCLCPP_INFO(get_logger(), "决策日志写入 %s", decision_log_.c_str());
    }

    ctx_->plan.current_region = ctx_->cfg.start_region;
    schema_hash_ = declare_parameter<std::string>("schema_hash", kObservationSchema);
    if (schema_hash_ != kObservationSchema) throw std::invalid_argument("schema_hash must match compiled observation schema");
    ctx_->publish = [this](const Observation& o, const Mask& m) { publish_obs_mask(o, m); };
    ctx_->run_fixed_opening = [this](const Observation& obs) {
      if (!ctx_->cfg.fixed_opening_enabled || opening_destroyed_observed_) {
        if (opening_control_active_) ctx_->ports->aim_set(0, 0, false, false);
        opening_control_active_ = false;
        return false;
      }
      opening_control_active_ = true;
      if (opening_navigation_.generation != ctx_->match_generation) {
        opening_navigation_.reset(ctx_->match_generation);
        opening_recovery_.reset();
      }
      const bool was_recovering = opening_recovery_.active;
      if (!opening_recovery_.update(obs, ctx_->cfg)) {
        // 资源观测未知时必须显式撤火，不能沿用上一帧旧指令。
        ctx_->ports->aim_set(0, 0, false, false);
        return true;
      }
      if (was_recovering && !opening_recovery_.active && obs.region == kOwnLow)
        opening_navigation_.near_reached = false;
      if (opening_recovery_.active && opening_recovery_.target < 0) {
        submit_fixed_opening_aim(*ctx_->ports, ctx_->business_arrival, obs, ctx_->cfg, ctx_->plan);
        return true;
      }
      opening_navigation_.tick(*ctx_->ports, ctx_->business_arrival, ctx_->match_generation,
                               opening_recovery_.active ? opening_recovery_.target : -1);
      submit_fixed_opening_aim(*ctx_->ports, ctx_->business_arrival, obs, ctx_->cfg, ctx_->plan);
      return true;
    };
    const auto referee = ros_ports_->referee_client();
    ctx_->adapt_policy_observation = [this](Observation& obs) {
      const auto [state, state_rx_s] = ros_ports_->latest_referee_state();
      const uint64_t ref_rx_seq = ros_ports_->referee_rx_seq();
      const uint64_t aim_rx_seq = ros_ports_->aim_rx_seq();
      const auto ref = ctx_->ports->referee();
      const double now_s = ctx_->ports->now_s();
      if (policy_opening_generation_ != ctx_->match_generation) {
        policy_opening_generation_ = ctx_->match_generation;
        opening_destroyed_observed_ = false;
        opening_event_baseline_known_ = false;
        opening_enemy_outpost_seen_alive_ = false;
        last_track_ref_seq_ = 0;
        last_track_aim_seq_ = 0;
        track_estimator_.reset();
      }
      const double age_ms = state ? (now_s - state_rx_s) * 1000.0 : -1.0;
      const bool fresh = ref.valid && state && state->referee_alive && state->game_progress == 4 &&
          std::isfinite(age_ms) && age_ms >= 0.0 && age_ms <= ctx_->cfg.ref_stale_ms;
      obs.ref_age_ms = fresh ? age_ms : -1.0;
      obs.navigation_phase = ctx_->ports->nav_phase();
      obs.fold_state = ctx_->ports->fold_state();
      if (fresh) {
        // 所有A网络字段取同一份快照；不同订阅回调先后不能拼接不同A样本。
        obs.hp = state->remain_hp;
        obs.hp_max = std::max(1, static_cast<int>(state->max_hp));
        obs.shots = (state->bullet_17_remain == 65535) ? -1 : static_cast<int>(state->bullet_17_remain);
        obs.coins = state->remaining_gold_coin;
        obs.alive = state->remain_hp > 0;
        obs.phase_remain_s = state->stage_remain_time;
        obs.t_match_s = std::max(0.0, 420.0 - state->stage_remain_time);
        obs.base_hp = state->ally_base_hp;
        obs.control_deg = state->ally_control_degree;
        auto& t = obs.tactical;
        t.enemy_base_hp = state->enemy_base_hp;
        t.enemy_control = state->enemy_control_degree;
        t.posture = state->current_state;
        t.strengthened = state->posture_strengthened;
        t.out_of_combat = state->out_of_combat;
        t.exchangeable =
            (state->team_allowance_left == 65535) ? -1.0 : static_cast<double>(state->team_allowance_left);
        t.can_remote_ammo = state->can_remote_ammo ? 1 : 0;
        t.can_remote_heal = state->can_remote_heal ? 1 : 0;
        t.remote_ammo_times = state->exchanged_bullet_times;
        t.remote_hp_times = state->exchanged_blood_times;
        t.supply_active = state->supply_zone_active;
        t.small_energy = state->small_energy_state;
        t.big_energy = state->big_energy_state;
        t.highland_gain = state->own_highland_gain;
        t.mate_hp = {double(state->ally_1_hp), double(state->ally_3_hp), double(state->ally_4_hp)};
        t.posture_normal_remain_s = {double(state->attack_pose_remain_s),
                                     double(state->defence_pose_remain_s),
                                     double(state->move_pose_remain_s)};
        t.posture_strengthened_remain_s = {double(state->strengthened_attack_remain_s),
                                           double(state->strengthened_defence_remain_s),
                                           double(state->strengthened_move_remain_s)};
        t.posture_remain_s = state->current_state >= 1 && state->current_state <= 3
            ? (state->posture_strengthened ? t.posture_strengthened_remain_s : t.posture_normal_remain_s)[state->current_state - 1]
            : -1.0;
        t.own_outpost_control = state->outpost_own_control <= 2 ? state->outpost_own_control : -1;
        t.enemy_outpost_control = state->outpost_enemy_control <= 2 ? state->outpost_enemy_control : -1;
        const bool own_hp_ok = state->outpost_own_hp != 65535;
        const bool enemy_hp_ok = state->outpost_enemy_hp != 65535;
        obs.outposts[0].known = own_hp_ok;
        obs.outposts[1].known = enemy_hp_ok;
        obs.outposts[0].hp = own_hp_ok ? state->outpost_own_hp : 0;
        obs.outposts[1].hp = enemy_hp_ok ? state->outpost_enemy_hp : 0;
        obs.outposts[0].alive = own_hp_ok && state->outpost_own_hp > 0;
        obs.outposts[1].alive = enemy_hp_ok && state->outpost_enemy_hp > 0;
        obs.outposts[0].control = t.own_outpost_control;
        obs.outposts[1].control = t.enemy_outpost_control;

        // 队友 3 槽位（1/3/4）NaN 解封
        const double field_margin = ctx_->cfg.track_estimator.field_margin_m;
        const auto valid_coord = [&](double x, double y) {
          return std::isfinite(x) && std::isfinite(y) &&
                 x >= -field_margin && x <= ctx_->cfg.track_estimator.field_max_x + field_margin &&
                 y >= -field_margin && y <= ctx_->cfg.track_estimator.field_max_y + field_margin;
        };
        const double mx[3] = {state->heavy_x, state->standard_3_x, state->standard_4_x};
        const double my[3] = {state->heavy_y, state->standard_3_y, state->standard_4_y};
        t.mates_known = true;
        for (size_t i = 0; i < 3; ++i) {
          t.mate_position_known[i] = valid_coord(mx[i], my[i]);
          t.mates_known &= t.mate_position_known[i];
          t.mate_pos[i] = t.mate_position_known[i] ? Vec2{mx[i], my[i]} : Vec2{0.0, 0.0};
        }

        // 17mm 枪管热量直通解封（unclipped，允许 > 1）
        t.self_weapon_heat_known = state->self_shooter_barrel_heat_limit > 0;
        t.self_17mm_heat_ratio = t.self_weapon_heat_known
            ? static_cast<double>(state->self_17mm_barrel_heat) /
                  static_cast<double>(state->self_shooter_barrel_heat_limit)
            : 0.0;
        t.injury_total_damage = state->injury_total_damage;
        t.has_injury_damage = true;

        // 敌方 4 槽位属性（1/3/4/7 -> enemies[0,1,2,4]）
        constexpr int kRoles[4] = {1, 3, 4, 7};
        constexpr int kSlots[4] = {0, 1, 2, 4};
        const int enemy_base = (t.faction == 1) ? 100 : 0;
        for (size_t i = 0; i < 4; ++i) {
          auto& dst = obs.enemies[kSlots[i]];
          dst.id = enemy_base + kRoles[i];
          dst.type = kRoles[i];
          const double ex = state->enemy_x[i];
          const double ey = state->enemy_y[i];
          const bool coord_ok = valid_coord(ex, ey);
          dst.known = coord_ok;
          dst.visible = coord_ok;
          dst.rel = coord_ok ? Vec2{ex, ey} : Vec2{kNaN, kNaN};
          dst.hp = state->enemy_hp[i] == 65535 ? -1 : state->enemy_hp[i];
          dst.allowance = state->enemy_bullet_17_remain[i] == 65535 ? -1 : state->enemy_bullet_17_remain[i];
          dst.buff_known = true;
          dst.healing_buff = state->enemy_healing_buff[i];
          dst.cooling_buff = state->enemy_cooling_buff[i];
          dst.defence_buff = state->enemy_defence_buff[i];
          dst.negative_defence_buff = state->enemy_neg_defence[i];
          dst.attack_buff = state->enemy_attack_buff[i];
          dst.major_status = state->enemy_major_status[i] == 255 ? -1 : state->enemy_major_status[i];
          dst.alive_known = dst.major_status >= 0 || dst.hp >= 0;
          dst.alive = dst.major_status >= 0 ? dst.major_status != 1 : dst.hp != 0;
        }
        obs.radar_team.macro_known = true;
        obs.radar_team.coins = state->enemy_coins_remaining;
        obs.radar_team.cumulative_coins = state->enemy_coins_cumulative;
        obs.radar_team.sentry_posture = state->enemy_sentry_posture == 255 ? -1 : state->enemy_sentry_posture;

        // 首次敌方前哨摧毁判据：事件为主 + 防假零下降沿兜底
        const uint32_t event = (uint32_t(state->latest_event_id) << 16) |
            (uint32_t(state->latest_event_param_1) << 8) | state->latest_event_param_2;
        const int enemy_outpost_id = obs.tactical.faction == 1 ? 111 : 11;
        if (opening_event_baseline_known_ && event != opening_last_event_ &&
            state->latest_event_id == 2 && state->latest_event_param_1 == enemy_outpost_id)
          opening_destroyed_observed_ = true;
        opening_last_event_ = event;
        opening_event_baseline_known_ = true;
        if (state->outpost_enemy_hp != 65535) {
          if (state->outpost_enemy_hp > 0) {
            opening_enemy_outpost_seen_alive_ = true;
          } else if (opening_enemy_outpost_seen_alive_ && state->outpost_enemy_hp == 0) {
            opening_destroyed_observed_ = true;
          }
        }
      } else {
        obs.tactical.has_injury_damage = false;
        for (auto& enemy : obs.enemies) {
          enemy.known = false;
          enemy.visible = false;
          enemy.rel = Vec2{kNaN, kNaN};
        }
      }
      obs.phase = -1; // 旧手写战术阶段已删除，不伪装成裁判阶段。
      obs.tactical.total_damage_ally = fresh ? double(state->total_damage_ally) : -1.0;
      obs.tactical.total_damage_enemy = fresh ? double(state->total_damage_enemy) : -1.0;

      const double radar_age = obs.radar_age_ms;
      obs.radar_state = !std::isfinite(radar_age) || radar_age < 0.0 || radar_age > ctx_->cfg.radar_lost_ms
          ? kRadarLost
          : (radar_age > ctx_->cfg.radar_stale_ms ? kRadarStale : kRadarOk);
      const bool aim_fresh = std::isfinite(obs.aim_age_ms) && obs.aim_age_ms >= 0.0 &&
                             obs.aim_age_ms <= ctx_->cfg.aim_stale_ms;
      AimView aim_view;
      if (!aim_fresh) {
        obs.aim_count = 0;
        for (auto& aim : obs.aim) aim = {};
      } else {
        aim_view = ros_ports_->aim_view();
      }

      const bool ref_is_new = fresh && (ref_rx_seq != last_track_ref_seq_);
      if (ref_is_new) last_track_ref_seq_ = ref_rx_seq;
      const bool aim_is_new = aim_fresh && (aim_rx_seq != last_track_aim_seq_);
      if (aim_is_new) last_track_aim_seq_ = aim_rx_seq;

      // 全系统共用四态三段 2D CV-KF 轨迹估计器（雷达 + 自瞄融合，按接收序号去重防重复压零速度）
      track_estimator_.step(now_s, obs.tactical.faction, obs, aim_view, obs.enemies,
                            ref_is_new, aim_is_new, ctx_->cfg.radar_stale_ms / 1000.0);

      // 合并 FRESH/COASTING 估计轨迹与新鲜视觉目标重算最近敌人距离，并同步高地入侵/掉血/交战状态
      obs.dist_nearest_enemy = -1.0;
      for (const auto& e : obs.enemies) {
        const bool in_range = e.known && (e.track_state == kTrackFresh || e.track_state == kTrackCoasting);
        if (!obs.pose_valid || !in_range || e.type == 6) continue;
        if (!std::isfinite(e.rel.x) || !std::isfinite(e.rel.y)) continue;
        const double d = std::hypot(e.rel.x - obs.pos.x, e.rel.y - obs.pos.y);
        obs.dist_nearest_enemy = (obs.dist_nearest_enemy < 0.0 || d < obs.dist_nearest_enemy) ? d : obs.dist_nearest_enemy;
      }
      for (int i = 0; i < obs.aim_count && i < 5; ++i) {
        if (!obs.aim[i].tracking || obs.aim[i].id <= 0) continue;
        const double d = obs.aim[i].distance_m;
        if (obs.dist_nearest_enemy < 0.0 || d < obs.dist_nearest_enemy) obs.dist_nearest_enemy = d;
      }
      obs.enemy_on_high = any_enemy_on_high(obs, ctx_->cfg);
      if (fresh) {
        if (ctx_->plan.last_hp >= 0.0 && obs.hp < ctx_->plan.last_hp - 0.5) {
          ctx_->plan.last_hp_drop_s = obs.t_match_s;
        }
        ctx_->plan.last_hp = obs.hp;
      }
      obs.since_hp_drop_s = (ctx_->plan.last_hp_drop_s < 0.0)
                                ? 1e9
                                : std::max(0.0, obs.t_match_s - ctx_->plan.last_hp_drop_s);
      obs.in_combat = obs.tactical.out_of_combat >= 0
                          ? obs.tactical.out_of_combat == 0
                          : (obs.since_hp_drop_s < ctx_->cfg.combat_hp_drop_s) ||
                                (obs.dist_nearest_enemy >= 0.0 &&
                                 obs.dist_nearest_enemy < ctx_->cfg.combat_enemy_m);
    };
    ctx_->referee_permitted = [referee, this](const Decision& d) {
      if (!d.ammo_mode && !d.heal_mode && !d.posture_action) return true;
      const auto state = referee->state();
      if (!state || !state->referee_alive || state->game_progress != 4) return false;
      if (d.ammo_mode && referee->ammo_busy()) return false;
      if (d.heal_mode && referee->hp_busy()) return false;
      if (d.posture_action && referee->posture_busy()) return false;
      if (d.ammo_mode == 1 && !state->can_remote_ammo) return false;
      if (d.heal_mode && !state->can_remote_heal) return false;
      if (d.ammo_mode == 1 && state->exchanged_bullet_times == 65535) return false;
      if (d.heal_mode && state->exchanged_blood_times == 65535) return false;
      if (d.ammo_mode == 2) {
        const int point = ctx_->business_arrival.reached(ctx_->ports->nav_state(), ctx_->ports->nav_phase());
        if (!local_ammo_at_point(point, state->outpost_own_control, state->outpost_enemy_control)) return false;
        if (state->exchanged_bullet_num + 10*d.local_ammo_units > 65535) return false;
      }
      // 联合动作共享同一金币与队伍额度，不允许两头各自承诺同一余额。
      const int ammo = d.ammo_mode == 1 ? 100 : d.ammo_mode == 2 ? 10*d.local_ammo_units : 0;
      const int ammo_cost = d.ammo_mode == 1 ? 150 : ammo;
      const int hp_cost = d.heal_mode ? 50 + static_cast<int>(std::ceil(
          std::clamp(420.0-state->stage_remain_time, 0.0, 420.0)/60.0*20.0)) : 0;
      if ((ammo > 0 && (state->team_allowance_left == 65535 || ammo > state->team_allowance_left)) ||
          ammo_cost + hp_cost > state->remaining_gold_coin) return false;
      return true;
    };
    ctx_->submit_referee = [referee, this](const Decision& d) {
      const auto submit = [referee, this](RefereeClient::Intent intent) {
        if (!referee->enqueue(intent)) RCLCPP_WARN(get_logger(), "RL A intent rejected: operation=%u", intent.operation);
      };
      RefereeClient::Intent intent;
      if (d.ammo_mode) {
        intent.operation = d.ammo_mode == 1 ? intent.REMOTE_AMMO : intent.LOCAL_AMMO;
        intent.ammo_amount = d.ammo_mode == 2 ? 10*d.local_ammo_units : 0;
        submit(intent);
      }
      if (d.heal_mode) { intent = RefereeClient::Intent(); intent.operation = intent.REMOTE_HP; submit(intent); }
      if (d.posture_action) {
        intent = RefereeClient::Intent(); intent.operation = intent.POSTURE;
        intent.posture = (d.posture_action+1)/2;
        intent.strengthened = d.posture_action%2 == 0;
        submit(intent);
      }
    };

    register_nodes(factory_, ctx_);                    // 注册本包所有 BT 节点，共享同一 ctx_
    register_application_nodes(factory_, ctx_, ros_ports_->referee_client());
    factory_.registerBehaviorTreeFromFile(tree_file);  // 从 xml 载入树定义
    // 每帧数据只存于 BT 原生黑板；节点端口与日志读取同一份 obs/mask/decision。
    decision_host_ = std::make_shared<DecisionTreeHost>(factory_, ctx_, ros_ports_->referee_client());
    decision_host_->load("Decision");
    std::weak_ptr<DecisionTreeHost> weak_host = decision_host_;
    ctx_->tick_decision = [weak_host]() {
      auto host = weak_host.lock();
      if (!host) throw std::logic_error("decision host expired");
      return host->tick();
    };
    ctx_->halt_decision = [weak_host]() {
      if (auto host = weak_host.lock()) host->halt();
    };
    tree_ = factory_.createTree("Main", decision_host_->root_blackboard());
    reload_service_ = create_service<std_srvs::srv::Trigger>("/sentry/reload_decision_tree",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          try {
            decision_host_->load("Decision");
            response->success = true;
            response->message = "decision_epoch=" + std::to_string(decision_host_->epoch());
          } catch (const std::exception& e) {
            response->success = false;
            response->message = e.what();
          }
        });  // 树 ID 与 XML 保持一致

    // schema 哈希话题：transient_local + QoS 1，让晚加入的 RL 侧也能拿到最后一条
    hash_pub_ = create_publisher<std_msgs::msg::String>(
        "/sentry/rl/schema_hash", rclcpp::QoS(1).transient_local());
    {
      std_msgs::msg::String h;   // 一条"延时锁存"消息
      h.data = schema_hash_;     // 内容就是参数里的 schema 字符串
      hash_pub_->publish(h);     // 立即发一次，不等 RL 订阅
    }
    // 观测发布：149 维 double（RL I/O v2），队列 10 帧
    obs_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/sentry/rl/observation", 10);
    // 掩码发布：变长 int，队列 10 帧
    mask_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/rl/mask", 10);
    input_pub_ = create_publisher<rm2027_interfaces::msg::DecisionInput>("/sentry/rl/input", rclcpp::QoS(1));
    observation_packet_pub_ = create_publisher<std_msgs::msg::String>(
        "/sentry/rl/observation_packet", rclcpp::QoS(1));
    // 只接受完整RL v1动作；旧六头/13整数输出不再有入口。
    dec_sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        "/sentry/rl/decision", 10,
        [this](const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
          const auto decision = parse_rl_action(msg->data);
          std::lock_guard<std::mutex> lock(ctx_->rl_mtx);
          if (!decision) {
            ctx_->rl_valid = false;
            ctx_->rl_reason = "malformed_action";
            return;
          }
          // 未来序号不能污染单调缓存，否则后续真实动作会一直被当成重放。
          if (decision->obs_seq > ctx_->seq.load() || decision->obs_seq <= ctx_->rl_min_seq ||
              decision->obs_seq <= ctx_->rl.obs_seq) return;
          ctx_->rl = *decision;
          ctx_->rl_valid = true;
          ctx_->rl_rx_s = ctx_->ports->now_s();
        });

    // 接口数据流看板：1 Hz 把 RosPorts 的链路统计发成一行 JSON。
    // 这是"哨兵的各个接口我要能看到数据流"的落点：每条接口的帧数/频率/年龄/丢弃数
    // 都在这里，tools/iface_monitor.py 订阅它渲染成表。
    iface_pub_ = create_publisher<std_msgs::msg::String>(tm.iface_status, 10);
    iface_timer_ = create_wall_timer(std::chrono::milliseconds(1000), [this]() { publish_iface_status(); });

    start_ = std::chrono::steady_clock::now();  // 单调时钟零点，tick 里算相对时间
    // tick 定时器：按 1/hz 秒周期回调，duration_cast 到纳秒避免模板推导歧义
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / hz)),
        [this]() { tick(); });

    RCLCPP_INFO(get_logger(),
                "sentry_decide started: tree=%s hz=%.1f data_source=%s fold=%d pure_rl schema=%s",
                tree_file.c_str(), hz, data_source.c_str(),
                static_cast<int>(ctx_->cfg.caps.has_fold),
                schema_hash_.c_str());
    RCLCPP_INFO(get_logger(), "己方由开局人工设置：own_team=%s；裁判机器人 ID 不参与敌我判定",
                own_team.c_str());
    RCLCPP_INFO(get_logger(), "固定开局前哨门控：fixed_opening_enabled=%s",
                ctx_->cfg.fixed_opening_enabled ? "true" : "false");
  }

private:
  // 做什么：每个 tick 的回调。刷新时钟 → 跑一次行为树 → 写一条决策日志。
  // 参数：无（周期由构造函数里的 tick_hz 定时器决定）
  // 返回值：无
  // 副作用：
  //   - 驱动整棵树：导航目标、过洞折叠、开火/买弹等指令都由 BT 节点经 ctx_->ports 下发
  //   - 树里抛异常时取消定时器并打错误日志（节点不再 tick，但进程还活着）
  // 注意：这里**不再伪造任何输入**。时间、位姿、裁判、雷达全部来自真实话题；
  //       以前那套"假车往前挪一步 + 假裁判每帧刷新"的进程内注水已经删除。
  void tick()
  {
    try
    {
      const uint64_t aim_calls_before = ros_ports_->aim_set_count();
      // 目标切换防抖：每帧喂两个零延迟打破信号（当前目标 Q91 禁火 / <4m 更近贴脸威胁）。
      // 三级撤火/自动防御/keep_fire==false 由下方直接下发停火或 type==0 意图，天然不走防抖。
      {
        const Observation obs0 = decision_host_->decision_blackboard()->get<Observation>("obs");
        const auto cur0 = ros_ports_->aim_client()->current_command();
        bool q91 = false, closer = false;
        if (cur0 && cur0->target_type == 1)
        {
          double cur_dist = 1e9;
          for (const auto& e : obs0.enemies)
          {
            if (e.id != static_cast<int>(cur0->target_id) || e.type == 6) continue;
            q91 = is_target_q91_blocked(e, obs0, ctx_->cfg);
            // e.rel 的系由 enemy_rel_frame 决定（部署=1，雷达直接给世界系），
            // 必须先换算再减 obs0.pos 才是相对哨兵的距离，不能直接 hypot(rel)。
            if (e.known && obs0.pose_valid && std::isfinite(e.rel.x) && std::isfinite(e.rel.y))
            {
              const Vec2 w = enemy_world_pos(obs0, ctx_->cfg, e.rel);
              cur_dist = std::hypot(w.x - obs0.pos.x, w.y - obs0.pos.y);
            }
            break;
          }
          for (const auto& e : obs0.enemies)
          {
            if (!obs0.pose_valid) break;   // 定位无效时距离不可信，不触发贴脸破例
            if (!e.known || e.type == 6 || (e.alive_known && !e.alive)) continue;
            if (!std::isfinite(e.rel.x) || !std::isfinite(e.rel.y)) continue;
            const Vec2 w = enemy_world_pos(obs0, ctx_->cfg, e.rel);
            const double d = std::hypot(w.x - obs0.pos.x, w.y - obs0.pos.y);
            if (d < 4.0 && d < cur_dist && !is_target_q91_blocked(e, obs0, ctx_->cfg)) { closer = true; break; }
          }
        }
        ros_ports_->aim_client()->set_break_context(q91, closer);
      }
      tree_.tickOnce();                 // 驱动行为树跑一步
      const double now_s = ctx_->ports->now_s();
      const auto ref = ros_ports_->referee();
      const int nav_phase = ros_ports_->nav_phase();
      const int fold_state = ros_ports_->fold_state();
      const auto tier = evaluate_fire_safety(ref, nav_phase, fold_state, ctx_->cfg.caps.has_fold);
      const auto [state, state_rx_s] = ros_ports_->latest_referee_state();

      // 独立于静默 PausePolicy 的三级开火安全优先级与云台水平预瞄解算
      if (tier == kFireTierHardCease)
      {
        ros_ports_->aim_set(0, 0, false, false);
        ros_ports_->aim_cue_set(ros_ports_->aim_request_id(), false, 0.0);
      }
      else if (tier == kFireTierAutoDefense)
      {
        ros_ports_->aim_set(0, 0, true, true);
        auto_defense_req_id_ = ros_ports_->aim_request_id();
        ros_ports_->aim_cue_set(auto_defense_req_id_, false, 0.0);
      }
      else
      {
        const Observation obs = decision_host_->decision_blackboard()->get<Observation>("obs");
        auto cmd_check = ros_ports_->aim_client()->current_command();
        const bool tree_set_aim = ros_ports_->aim_set_count() != aim_calls_before;
        if (!tree_set_aim && last_fire_tier_ == kFireTierAutoDefense && cmd_check &&
            cmd_check->request_id == auto_defense_req_id_)
        {
          ros_ports_->aim_set(0, 0, false, false);
          cmd_check = ros_ports_->aim_client()->current_command();
        }
        if (cmd_check && cmd_check->fire)
        {
          bool keep_fire = obs.shots > 0;
          if (keep_fire && cmd_check->target_type == 1)
          {
            keep_fire = false;
            bool blocked = false;
            bool in_active_track = false;
            for (const auto& e : obs.enemies)
            {
              if (e.id != static_cast<int>(cmd_check->target_id) || e.type == 6) continue;
              blocked = (e.alive_known && !e.alive) || is_target_q91_blocked(e, obs, ctx_->cfg);
              in_active_track = e.known &&
                                (e.visible || e.track_state == kTrackFresh ||
                                 e.track_state == kTrackCoasting);
              break;
            }
            bool in_aim = false;
            for (int i = 0; i < obs.aim_count && i < 5; ++i)
            {
              if (obs.aim[i].tracking && obs.aim[i].id == static_cast<int>(cmd_check->target_id))
              {
                in_aim = true;
                break;
              }
            }
            keep_fire = !blocked && (in_active_track || in_aim);
          }
          else if (keep_fire && cmd_check->target_type == 2)
          {
            keep_fire = cmd_check->target_id < 2 &&
                        obs.outposts[cmd_check->target_id].known &&
                        obs.outposts[cmd_check->target_id].alive &&
                        obs.outposts[cmd_check->target_id].control == 2;
          }
          if (!keep_fire)
          {
            ros_ports_->aim_set(0, 0, false, false);
          }
        }
        const auto latest_cmd = ros_ports_->aim_client()->current_command();
        GimbalCue cue;
        if (latest_cmd)
        {
          cue = solve_gimbal_cue(
              latest_cmd->request_id,
              static_cast<uint8_t>(latest_cmd->target_type),
              static_cast<uint16_t>(latest_cmd->target_id),
              false,
              latest_cmd->free_fire,
              obs,
              ctx_->cfg);
        }
        else
        {
          cue.request_id = ros_ports_->aim_request_id();
        }
        ros_ports_->aim_cue_set(cue.request_id, cue.valid, cue.target_yaw);
      }
      last_fire_tier_ = tier;
      ros_ports_->aim_republish_pending();
      const auto current_cmd = ros_ports_->aim_client()->current_command();

      // 底盘交战自转控制（20 Hz 发布 /sentry/spin_omega）
      CombatSpinInput si;
      si.now_s = now_s;
      si.match_generation = ctx_->match_generation;
      si.ref_received = ref.valid || ref.referee_alive.has_value();
      si.referee_alive = ref.referee_alive.value_or(ref.valid);
      si.game_progress = ref.game_progress;
      si.hp = ref.hp;
      const double ref_age_ms = state ? (now_s - state_rx_s) * 1000.0 : 1e9;
      const bool state_fresh = state && state->referee_alive &&
                               std::isfinite(ref_age_ms) && ref_age_ms >= 0.0 &&
                               ref_age_ms <= ctx_->cfg.ref_stale_ms;
      si.has_injury_damage = state_fresh;
      si.injury_total_damage = state_fresh ? state->injury_total_damage : 0U;
      si.out_of_combat = state_fresh ? (state->out_of_combat ? 1 : 0) : -1;
      const GoalState nav_goal_state = ros_ports_->nav_state();
      si.nav_phase = nav_phase;
      si.nav_state = nav_goal_state;
      si.has_fold = ctx_->cfg.caps.has_fold;
      si.fold_state = fold_state;
      si.chassis_mode = ros_ports_->chassis_mode();
      const double aim_age = ros_ports_->aim_age_ms();
      const AimView av = ros_ports_->aim_view();
      si.visual_enemy_locked = std::isfinite(aim_age) && aim_age >= 0.0 &&
                               aim_age <= ctx_->cfg.aim_stale_ms && av.valid && av.count > 0;
      const bool arrived_153 = (ctx_->business_arrival.reached(nav_goal_state, nav_phase) == 153);
      si.opening_outpost_only = opening_control_active_ && arrived_153 &&
                                current_cmd && current_cmd->target_type == 2 &&
                                current_cmd->target_id == 1;
      const float omega = spin_controller_.update(si, ctx_->cfg.combat_spin);
      ros_ports_->spin_omega_set(omega);

      log_decision(now_s);  // 顺手把本帧决策落盘（未开日志则内部直接返回）
    }
    catch (const std::exception& e)
    {
      timer_->cancel();
      tree_.haltTree();
      decision_host_->halt();
      if (ros_ports_)
      {
        ros_ports_->aim_set(0, 0, false, false);
        ros_ports_->aim_cue_set(ros_ports_->aim_request_id(), false, 0.0);
        ros_ports_->spin_omega_set(0.0f);
      }
      RCLCPP_ERROR(get_logger(), "tree stopped: %s", e.what());
    }
  }

  // 做什么：把掩码序列化成一行 JSON 片段，给决策日志用。
  // 参数：
  //   m — 本帧动作掩码：4 个布尔开关 + 三类允许 id 列表（点 / 目标 / 洞）
  // 返回值：形如 {"free_fire":0,"fire":0,"buy_ammo":0,"buy_hp":0,"points":[...],
  //              "targets":[...],"tunnels":[...]} 的字符串
  // 副作用：无（只读 m；内部 lambda 只拼字符串）
  static std::string mask_json(const Mask& m)  // m — 本帧掩码，只读
  {
    // 先定义一个小工具：把 vector<int> 拼成 [1,2,3] 这种数组字面量
    const auto arr = [](const std::vector<int>& v) {
      std::string s = "[";
      for (size_t i = 0; i < v.size(); ++i)
      {
        if (i) s += ",";      // 除了第一个，前面都补逗号
        s += std::to_string(v[i]);
      }
      return s + "]";
    };
    char flags[96];  // 4 个布尔字段的格式化缓冲，96 字节够用还留了余量
    // 布尔转 0/1 再拼，避免 JSON 里出现 true/false 两种写法混用
    std::snprintf(flags, sizeof(flags), "{\"free_fire\":%d,\"fire\":%d,\"buy_ammo\":%d,\"buy_hp\":%d,",
                  m.allow_free_fire ? 1 : 0, m.allow_fire ? 1 : 0,
                  m.allow_buy_ammo ? 1 : 0, m.allow_buy_hp ? 1 : 0);
    return std::string(flags) + "\"points\":" + arr(m.allowed_points) +
           ",\"targets\":" + arr(m.allowed_targets) +
           ",\"tunnels\":" + arr(m.allowed_tunnels) + "}";
  }

  // 做什么：把全部接口链路的数据流统计发成一行 JSON（1 Hz）。
  // 参数：无（数据来自 ros_ports_->iface_report()）
  // 返回值：无
  // 副作用：发布 /sentry/iface_status（String，JSON）；同时推进适配层的统计窗口，
  //         所以只允许 1 Hz 调一次（构造函数里的 iface_timer_ 就是唯一调用点）。
  // JSON 结构：{"data_source":"sim","sim_source_seen":false,"guard_triggered":false,
  //             "links":[{"name":...},...]}
  void publish_iface_status()
  {
    if (!ros_ports_) return;  // 端口没建起来就什么都不发
    const auto links = ros_ports_->iface_report();  // 取快照（顺带结算本窗口频率）
    const bool sim_seen = ros_ports_->sim_source_seen();
    // guard_triggered 才是"危险"：只有**实车模式**下听到 sim，才说明仿真数据在驱动实车。
    // 仿真模式下听到 sim 是理所当然的，不能报警（sim_source_seen 只是原始事实）。
    const bool guard_triggered = (data_source_ == "real") && sim_seen;
    std::string js = "{\"data_source\":\"" + data_source_ + "\",\"sim_source_seen\":" +
                     (sim_seen ? "true" : "false") + ",\"guard_triggered\":" +
                     (guard_triggered ? "true" : "false") + ",\"links\":[";
    for (size_t i = 0; i < links.size(); ++i)
    {
      const auto& l = links[i];
      if (i) js += ",";
      char buf[512];  // 一条链路最长约 200 字节，512 够用
      std::snprintf(buf, sizeof(buf),
                    "{\"name\":\"%s\",\"topic\":\"%s\",\"type\":\"%s\","
                    "\"dir\":\"%s\",\"count\":%llu,\"rate_hz\":%.2f,"
                    "\"age_s\":%.3f,\"dropped\":%llu}",
                    l.name.c_str(), l.topic.c_str(), l.msg_type.c_str(),
                    l.outbound ? "out" : "in",
                    static_cast<unsigned long long>(l.count), l.rate_hz,
                    l.last_age_s, static_cast<unsigned long long>(l.dropped));
      js += buf;
    }
    js += "]}";
    std_msgs::msg::String msg;
    msg.data = js;
    iface_pub_->publish(msg);
  }

  // 每 tick 记录原始RL、合法性结果、暂停原因、观测与掩码。
  // 原始采样动作不会被执行过滤结果覆盖。
  // 参数：
  //   now_s — 当前时刻，单位 s，单调时钟（来自 ports->now_s()），用来判断 RL 决策是否过期
  // 返回值：无
  // 副作用：
  //   - 发布 decision_trace；日志已打开时同时向 log_ofs_ 追加一行
  //   - 在 tick 线程读取黑板快照，不改任何决策；发布同一行 decision_trace
  void log_decision(double now_s)  // now_s — 当前时刻，单位 s
  {
    if (!ctx_) return;
    const auto blackboard = decision_host_->decision_blackboard();
    const Observation observation = blackboard->get<Observation>("obs");
    const Mask mask = blackboard->get<Mask>("mask");
    const Decision raw = blackboard->get<Decision>("raw");
    const Decision safe = blackboard->get<Decision>("safe");
    // 小工具：把一条决策序列化成单行 JSON（只挑复盘要看的 8 个字段）
    const auto dec = [](const Decision& d) {
      char b[192];  // 一行决策的缓冲，最长情况约 150 字节
      std::snprintf(b, sizeof(b),
                    "{\"point\":%d,\"tunnel\":%d,\"type\":%d,\"id\":%d,"
                    "\"fire\":%d,\"free\":%d,\"buy_ammo\":%d,\"buy_hp\":%d,\"obs_seq\":%u}",
                    d.target_point, d.tunnel_id, d.target_type, d.target_id,
                    d.fire_allowed ? 1 : 0, d.free_fire ? 1 : 0,
                    d.buy_ammo ? 1 : 0, d.buy_hp ? 1 : 0, d.obs_seq);
      std::string result(b);
      result.pop_back();
      result += ",\"goal\":" + std::to_string(d.goal_id) +
                ",\"ammo_mode\":" + std::to_string(d.ammo_mode) +
                ",\"local_ammo_units\":" + std::to_string(d.local_ammo_units) +
                ",\"heal_mode\":" + std::to_string(d.heal_mode) +
                ",\"posture\":" + std::to_string(d.posture_action) +
                ",\"nav_mode\":" + std::to_string(d.nav_mode) + ",\"route\":[";
      for (size_t i = 0; i < d.route_point_ids.size(); ++i) {
        if (i) result += ",";
        result += std::to_string(d.route_point_ids[i]);
      }
      return result + "]}";
    };
    std::string rl_json = "null";  // 没收到过 RL 决策时写成 null，便于事后过滤
    std::string rl_reason;
    bool fresh = false;            // RL 决策是否新鲜（未过期且对得上观测序号）
    int64_t rl_obs_seq = -1;
    const uint32_t cur_seq = ctx_->seq.load();
    {
      std::lock_guard<std::mutex> lock(ctx_->rl_mtx);  // RL 由 ROS 线程写，读要加锁
      rl_reason = ctx_->rl_reason;
      const int64_t delta = static_cast<int64_t>(cur_seq) - static_cast<int64_t>(ctx_->rl.obs_seq);
      // 新鲜度同时受接收年龄、按时限推导的序号差及恢复状态约束。
      fresh = ctx_->rl_valid && (now_s - ctx_->rl_rx_s) * 1000.0 < ctx_->cfg.rl_timeout_ms &&
              delta >= 0 && delta <= ctx_->max_rl_seq_lag;
      fresh = fresh && safe.source == kSrcRl;
      if (ctx_->rl_valid) { rl_json = dec(ctx_->rl); rl_obs_seq = ctx_->rl.obs_seq; }
    }
    std::string obs_vals;
    obs_vals.reserve(1024);  // v6 的 103 个数字，先留够空间少几次扩容
    // 比赛尚未产生首帧观测时维持原日志语义：obs 为空数组。
    if (cur_seq != 0) for (const auto& v : observation_wire(observation))
    {
      char b[40];
      std::snprintf(b, sizeof(b), "%.17g,", v);
      obs_vals += b;
    }
    if (!obs_vals.empty()) obs_vals.pop_back();   // 去掉最后一个逗号，JSON 才合法
    // 一行记录时间、原始RL、合法性检查结果与观测掩码。
    std::ostringstream trace;
    trace.precision(17);
    trace << "{\"t\":" << now_s << ",\"seq\":" << cur_seq
             << ",\"source\":" << raw.source << ",\"rl_fresh\":" << (fresh ? 1 : 0)
             << ",\"rl_obs_seq\":" << rl_obs_seq
             << ",\"rl_reason\":\"" << rl_reason << "\""
             << ",\"rl\":" << rl_json
             << ",\"raw\":" << dec(raw)
             << ",\"safe\":" << dec(safe)
             << ",\"mask\":" << mask_json(mask)
             << ",\"obs\":[" << obs_vals << "]}\n";
    std_msgs::msg::String msg; msg.data = trace.str();
    trace_pub_->publish(msg);
    if (log_ofs_.is_open()) log_ofs_ << msg.data;
  }

  // 做什么：把一帧观测压成 105 维 double 数组发出去，再把掩码按变长格式发出去。
  // 参数：
  //   o — 本帧观测（自机 / 时间 / 前哨 / 队友 / 敌人 / 自瞄 / 击杀等字段）
  //   m — 本帧动作掩码（4 个开关 + 点 / 目标 / 洞三类允许列表）
  // 返回值：无
  // 副作用：
  //   - 发布 /sentry/rl/observation：Float64MultiArray，定长块 + 变长块按固定顺序拼接
  //   - 发布 /sentry/rl/mask：Int32MultiArray，4 个开关 + 三段"长度 + id 列表"
  //   - 与日志共用 observation_wire；原始观测由 BT 黑板持有
  void publish_obs_mask(const Observation& o, const Mask& m)  // m — 本帧掩码，只读
  {
    std_msgs::msg::Float64MultiArray obs;
    const auto values = observation_wire(o);
    obs.data.assign(values.begin(), values.end());
    obs_pub_->publish(obs);

    std_msgs::msg::Int32MultiArray mask;
    // 前 4 位是布尔开关，1/0 表示此刻允许与否
    mask.data.push_back(m.allow_free_fire ? 1 : 0);  // 允许自瞄自选目标
    mask.data.push_back(m.allow_fire ? 1 : 0);       // 现在可以扣扳机
    mask.data.push_back(m.allow_buy_ammo ? 1 : 0);   // 现在买弹合理
    mask.data.push_back(m.allow_buy_hp ? 1 : 0);     // 现在买血合理
    // 后面三段都是"长度 + id 列表"，RL 侧按长度切分
    mask.data.push_back(static_cast<int>(m.allowed_points.size()));  // 可选点个数
    for (int id : m.allowed_points) mask.data.push_back(id);         // 可选点 id 列表
    mask.data.push_back(static_cast<int>(m.allowed_targets.size()));  // 可选目标个数
    // 注意：allowed_targets 只装机器人 id（雷达 id）；前哨不进列表，用 target_type=2 选
    for (int id : m.allowed_targets) mask.data.push_back(id);         // 可选目标 id 列表
    mask.data.push_back(static_cast<int>(m.allowed_tunnels.size()));  // 可过洞个数
    for (int id : m.allowed_tunnels) mask.data.push_back(id);         // 可过洞下标列表
    mask_pub_->publish(mask);
    rm2027_interfaces::msg::DecisionInput input;
    input.header.stamp = now();
    input.sequence = o.seq;
    input.schema_hash = schema_hash_;
    input.observation = obs.data;
    input.mask = mask.data;
    input_pub_->publish(input);
    // 附属元数据与105槽原子装在同一包，不改任何执行器消息。
    const auto ref = ctx_->ports->referee();
    const auto pose = ctx_->ports->base_pose();
    const double now_s = ctx_->ports->now_s();
    const auto age_json = [](double age) {
      if (!std::isfinite(age) || age < 0 || age >= 1e9) return std::string("null");
      std::ostringstream value; value.precision(17); value << age; return value.str();
    };
    const uint32_t now_ms = static_cast<uint32_t>(static_cast<uint64_t>(now_s*1000));
    const double pose_age = !pose.valid ? -1.0
        : (pose.stamp_s >= 0.0 ? std::max(0.0, (now_s - pose.stamp_s) * 1000.0)
                               : double(uint32_t(now_ms - pose.stamp_ms)));
    const auto [state, state_rx_s] = ros_ports_->latest_referee_state();
    const double ref_local_age = state ? (now_s - state_rx_s) * 1000.0 : -1.0;
    const int nav_phase = ctx_->ports->nav_phase();
    const bool valid = ref.valid && state && state->referee_alive && state->game_progress == 4 &&
        o.pose_valid && pose_age >= 0.0 && pose_age <= ctx_->cfg.pose_stale_ms &&
        std::isfinite(o.ref_age_ms) && o.ref_age_ms >= 0.0 && o.ref_age_ms <= ctx_->cfg.ref_stale_ms;
    std::ostringstream packet; packet.precision(17);
    packet << "{\"schema_hash\":\"" << schema_hash_ << "\",\"source_profile\":\"decision-production-v11\""
           << ",\"producer_instance\":\"" << observation_instance_ << "\""
           << ",\"sequence\":" << o.seq << ",\"decision_epoch\":" << decision_host_->epoch()
           << ",\"match_generation\":" << ctx_->match_generation
           << ",\"frame_valid\":" << (valid ? "true" : "false")
           << ",\"navigation_phase\":" << nav_phase
           << ",\"sources\":{\"referee\":{\"local_age_ms\":" << age_json(ref_local_age)
           << ",\"source_age_ms\":null},\"pose\":{\"local_age_ms\":" << age_json(pose_age)
           << ",\"source_age_ms\":null},\"radar\":{\"local_age_ms\":" << age_json(o.radar_age_ms)
           << ",\"source_age_ms\":null},\"aim\":{\"local_age_ms\":" << age_json(o.aim_age_ms)
           << ",\"source_age_ms\":null}},\"observation\":[";
    for (size_t i = 0; i < values.size(); ++i) { if (i) packet << ','; packet << values[i]; }
    packet << "],\"mask\":[";
    for (size_t i = 0; i < mask.data.size(); ++i) { if (i) packet << ','; packet << mask.data[i]; }
    const int arrived_point = ctx_->business_arrival.reached(ctx_->ports->nav_state(), nav_phase);
    const bool local_available = valid && local_ammo_at_point(arrived_point,
        state->outpost_own_control, state->outpost_enemy_control);
    const bool free_decision = !ctx_->cfg.fixed_opening_enabled || opening_destroyed_observed_;
    packet << "],\"legality\":{\"version\":1,\"a_ready\":" << (valid ? "true" : "false")
           << ",\"local_ammo_eligibility_known\":" << (valid ? "true" : "false")
           << ",\"arrived_business_point\":" << arrived_point
           << ",\"local_ammo_available\":" << (local_available ? "true," : "false,")
           << "\"purchase_busy\":" << (o.tactical.purchase_busy ? "true" : "false")
           << ",\"can_remote_ammo\":" << (valid && state->can_remote_ammo ? "true" : "false")
           << ",\"can_remote_heal\":" << (valid && state->can_remote_heal ? "true" : "false")
           << ",\"remote_ammo_count\":" << (valid ? int(state->exchanged_bullet_times) : -1)
           << ",\"remote_hp_count\":" << (valid ? int(state->exchanged_blood_times) : -1)
           << ",\"local_ammo_total\":" << (valid ? int(state->exchanged_bullet_num) : -1)
           << ",\"posture_allowed\":[1,2,3,4,5,6]},\"opening\":{\"free_decision\":"
           << (free_decision ? "true" : "false")
           << ",\"fixed_route_verified\":false}}";
    std_msgs::msg::String message; message.data = packet.str();
    observation_packet_pub_->publish(message);
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr trace_pub_;
  rclcpp::Publisher<rm2027_interfaces::msg::DecisionInput>::SharedPtr input_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr observation_packet_pub_;
  uint64_t policy_opening_generation_ = 0;
  bool opening_destroyed_observed_ = false;
  FixedOpeningNavigation opening_navigation_;
  FixedOpeningRecovery opening_recovery_;
  bool opening_control_active_ = false;
  bool opening_event_baseline_known_ = false;
  bool opening_enemy_outpost_seen_alive_ = false;
  uint32_t opening_last_event_ = 0;
  uint64_t last_track_ref_seq_ = 0;
  uint64_t last_track_aim_seq_ = 0;
  FireSafetyTier last_fire_tier_ = kFireTierHardCease;
  uint64_t auto_defense_req_id_ = 0;
  RobotTrackEstimator track_estimator_;
  CombatSpinController spin_controller_;
  std::string observation_instance_;
  std::shared_ptr<Context> ctx_;         // 长期上下文：配置、接口、计划状态、RL 缓存
  std::shared_ptr<RosPorts> ros_ports_;  // 端口适配层：唯一的数据进出口（恒非空）
  BT::BehaviorTreeFactory factory_;      // BT 节点工厂：注册节点 + 从 xml 建树
  std::shared_ptr<DecisionTreeHost> decision_host_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_service_;
  BT::Tree tree_;                        // 主行为树，每 tick 调一次 tickOnce()
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr obs_pub_;   // 观测发布
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr mask_pub_;    // 掩码发布
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hash_pub_;   // schema 哈希发布
  std::string decision_log_;   // 决策日志路径，空 = 关闭
  std::ofstream log_ofs_;      // 决策日志文件流，追加写
  std::string schema_hash_;        // 观测 schema 标识，须与模型侧一致
  std::string data_source_;        // 数据源开关值："sim" / "real"（构造时定，之后不变）
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr iface_pub_;   // 接口统计发布
  rclcpp::TimerBase::SharedPtr iface_timer_;   // 1 Hz 接口统计定时器
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr dec_sub_;   // RL 决策订阅
  rclcpp::TimerBase::SharedPtr timer_;   // tick 定时器，周期 1/tick_hz 秒
  std::chrono::steady_clock::time_point start_;   // tick 计时零点（构造时刻）
};

}  // namespace

// 做什么：进程入口。初始化 ROS 2、起节点并 spin，退出前统一 shutdown。
// 参数：
//   argc — 命令行参数个数，原样交给 rclcpp::init 解析（支持 --ros-args ...）
//   argv — 命令行参数数组
// 返回值：0 = 正常退出；1 = 构造或运行期抛异常（异常文本已打进日志）
// 副作用：初始化并最终关停 ROS 2 上下文；节点构造期间会注册参数、话题和定时器
int main(int argc, char** argv)  // argv — 命令行参数
{
  rclcpp::init(argc, argv);
  int ret = 0;  // 退出码，异常时改成 1
  try
  {
    // D 独立进程：只托管决策节点。A/B/C 各自独立进程（referee_executor_node /
    // navigation_executor_node / aim_executor_node），D 经话题与它们交互，对齐 BBT 四进程架构。
    auto decision = std::make_shared<DecideNode>();
    rclcpp::spin(decision);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("sentry_decide"), "%s", e.what());
    ret = 1;  // 让上层脚本能看出启动失败
  }
  rclcpp::shutdown();
  return ret;
}
