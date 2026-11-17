// 决策层 ROS 节点（骨架）
// 作用：按 tick_hz（默认 20 Hz）跑行为树并发布观测与掩码，接收 RL 的决策。
// 注意：感知与执行都在 Ports 适配层，本文件只做接线与序列化。
//
// 术语速查（后面出现不再重复解释）：
//   RL         — Reinforcement Learning，强化学习策略网络，输出 13 个整数的高层决策
//   BT         — BehaviorTree，行为树（behaviortree_cpp），把决策拆成可执行的动作序列
//   Guard      — 安全过滤层，在仲裁之后再过一遍，挡掉撞人 / 违规开火 / 乱买
//   保底       — 不依赖 RL 的规则决策，RL 不可信或没新鲜决策时由它兜底
//   仲裁       — 在 RL 决策和保底决策之间挑一个用，选谁由档位 profile 决定
//   观测       — 103 维 double 向量，扁平化后发给 RL
//   掩码       — 变长整数数组，告诉 RL 这一帧哪些动作是合法的
#include <sstream>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "sentry_decide/application.hpp"
#include "sentry_decide/referee_executor.hpp"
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
#include "sentry_decide/navigation_core.hpp"
#include "sentry_decide/observation_wire.hpp"
#include "sentry_decide/config_loader.hpp"
#include "sentry_decide/ports_adapter.hpp"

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
  //   profile                — int，2，仲裁档位 0 shadow / 1 assist / 2 safe，越界会被 clamp
  //   schema_hash            — string，"sentry-obs-v8-103"，观测 schema 标识，须与模型一致
  explicit DecideNode(std::shared_ptr<AimExecutor> aim) : rclcpp::Node("sentry_decide")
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

    ctx_ = std::make_shared<Context>();  // 全树共享的状态容器，节点只持有它的指针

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
    RCLCPP_INFO(get_logger(),
                "配置已加载: %s（点位 %zu，隧道 %zu，strategy=%d，profile=%d）",
                config_file.c_str(), ctx_->cfg.points.size(), ctx_->cfg.tunnels.size(),
                ctx_->cfg.strategy, ctx_->cfg.profile);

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
    // YAML保存红方战术模板；运行期坐标始终是固定裁判坐标。
    // 蓝方只旋转战术几何；NAV标定另在RosPorts组合，雷达/裁判原始位置不旋转。
    if (own_team == "blue") rotate_tactical_geometry(ctx_->cfg);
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
    rcfg.gimbal_angle_topic = tm.gimbal_angle;
    rcfg.fold_state_topic = tm.fold_state;
    // C固定使用 /aim_executor/*；旧话题表 aim_cmd 不再控制命令出口。
    rcfg.aim_targets_topic = tm.aim_targets;
    rcfg.data_source_topic = tm.data_source;
    rcfg.ref_stale_ms = ctx_->cfg.ref_stale_ms;
    rcfg.pose_stale_ms = ctx_->cfg.pose_stale_ms;
    rcfg.aim_stale_ms = ctx_->cfg.aim_stale_ms;
    rcfg.fold_stale_ms = ctx_->cfg.fold_stale_ms;
    rcfg.radar_stale_ms = ctx_->cfg.radar_stale_ms;
    rcfg.radar_lost_ms = ctx_->cfg.radar_lost_ms;
    ros_ports_ = std::make_shared<RosPorts>(this, rcfg);
    ctx_->ports = ros_ports_;
    ros_ports_->configure_navigation_frame(ctx_->cfg.nav_to_field);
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
    // 仲裁档位：0 shadow（只听保底） / 1 assist（听 RL） / 2 safe（分歧听保底）
    trace_pub_ = create_publisher<std_msgs::msg::String>("/sentry/decision_trace", 10);
    // 决策日志（影子模式复盘用）：每 tick 一行 JSONL，含 obs/mask/RL/保底/最终决策。
    // 空 = 关闭。正式比赛第一场跑影子时打开它，回来就能逐帧复原 RL 到底想干什么。
    decision_log_ = declare_parameter<std::string>("decision_log", "");  // 空 = 不记日志
    if (!decision_log_.empty())
    {
      log_ofs_.open(decision_log_, std::ios::out | std::ios::app);  // 追加写，别覆盖旧场次
      if (!log_ofs_) RCLCPP_ERROR(get_logger(), "打不开决策日志 %s", decision_log_.c_str());
      else RCLCPP_INFO(get_logger(), "决策日志写入 %s", decision_log_.c_str());
    }

    const int profile = declare_parameter<int>("profile", ctx_->cfg.profile);  // 仲裁档位 0/1/2
    ctx_->cfg.profile = std::clamp(profile, 0, 2);             // 越界收敛到 0/1/2
    ctx_->plan.current_region = ctx_->cfg.start_region;        // 开局区域固定 own_low
    // 观测 schema 哈希：模型侧必须与之一致，否则拒绝出决策（BT 自动落保底）
    schema_hash_ = declare_parameter<std::string>("schema_hash", kObservationSchema);
    if (schema_hash_ != kObservationSchema) throw std::invalid_argument("schema_hash must match compiled observation schema");
    // 观测/掩码发布钩子：BT 里的发布节点调它，最终落到 publish_obs_mask
    ctx_->publish = [this](const Observation& o, const Mask& m) { publish_obs_mask(o, m); };
    // 仲裁观测：影子模式看"RL 与保底分歧多少"，assist/safe 看实际用了谁
    ctx_->rl_untrusted_hook = [this](double cooldown_s) {  // cooldown_s — 弃用时长，s
      RCLCPP_ERROR(get_logger(),
                   "RL 连续被安全层改写，自动弃用 %.0f 秒后重试", cooldown_s);
    };
    // 仲裁钩子：每个 tick 由仲裁节点回报一次，参数见下
    //   fresh    — RL 是否还在新鲜期内（未超时且 obs_seq 对得上）
    //   source   — 实际采用的决策来源（Source 枚举：0 保底 / 1 RL / 2 RL 降级）
    //   diverged — RL 与保底在六个关键字段上是否有分歧
    ctx_->arbitration_hook = [this](bool fresh, int source, bool diverged) {
      if (!fresh)
      {
        // 限流 5 s 一条，避免 RL 没接上时把日志刷爆
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                             "仲裁：RL 无新鲜决策，使用保底");
        return;
      }
      // 限流 2 s 一条，正常跑起来后就是主要的心跳日志
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "仲裁：source=%d 分歧=%d", source, diverged ? 1 : 0);
    };

    register_nodes(factory_, ctx_);                    // 注册本包所有 BT 节点，共享同一 ctx_
    register_application_nodes(factory_, ctx_, ros_ports_->referee_client(), std::move(aim));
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
    // 观测发布：103 维 double，队列 10 帧
    obs_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/sentry/rl/observation", 10);
    // 掩码发布：变长 int，队列 10 帧
    mask_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/rl/mask", 10);
    input_pub_ = create_publisher<rm2027_interfaces::msg::DecisionInput>("/sentry/rl/input", rclcpp::QoS(1));
    // RL 决策订阅：13 个整数，见下方回调里的逐位拆分
    //   下标 0 target_point / 1 tunnel_id / 2 target_type / 3 target_id
    //   下标 4 fire_allowed / 5 free_fire / 6 op.type / 7 op.param_a
    //   下标 8 op.param_b / 9 op.id / 10 obs_seq / 11 buy_ammo / 12 buy_hp
    dec_sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        "/sentry/rl/decision", 10,
        // 回调跑在 ROS 执行器线程，与 tick 线程并发：写 rl 状态必须持 rl_mtx
        [this](const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
          if (msg->data.size() != 13 || msg->data[0] < -1 || msg->data[1] < -1 ||
              msg->data[2] < 0 || msg->data[2] > 2 || msg->data[3] < 0 || msg->data[3] > 65535 ||
              msg->data[6] != 0 || msg->data[7] != 0 || msg->data[8] != 0 || msg->data[9] != 0 ||
              msg->data[10] < 0 ||
              static_cast<uint32_t>(msg->data[10]) <= ctx_->rl_min_seq) return;
          for (int i : {4, 5, 11, 12}) if (msg->data[i] < 0 || msg->data[i] > 1) return;  // 长度不够，整帧丢弃
          std::lock_guard<std::mutex> lock(ctx_->rl_mtx);  // 与 tick 线程互斥
          ctx_->rl.target_point = msg->data[0];           // 目标点 id，-1 = 原地保持
          ctx_->rl.tunnel_id = msg->data[1];              // 隧道下标，-1 = 不过洞
          ctx_->rl.target_type = static_cast<uint8_t>(msg->data[2]);  // 目标类型 0-3
          ctx_->rl.target_id = static_cast<uint16_t>(msg->data[3]);   // 目标 id
          ctx_->rl.fire_allowed = msg->data[4] != 0;      // 是否允许开火
          ctx_->rl.free_fire = msg->data[5] != 0;         // 是否交给自瞄自选目标
          ctx_->rl.op.type = static_cast<uint8_t>(msg->data[6]);  // 操作类型 0-6
          ctx_->rl.op.param_a = static_cast<uint16_t>(msg->data[7]);  // 操作参数 A
          ctx_->rl.op.param_b = msg->data[8] != 0;        // 操作参数 B（强化）
          ctx_->rl.op.id = static_cast<uint32_t>(msg->data[9]);  // 操作幂等号
          ctx_->rl.obs_seq = static_cast<uint32_t>(msg->data[10]);  // 对应的观测序号
          ctx_->rl.buy_ammo = msg->data[11] != 0;         // 是否请求买弹
          ctx_->rl.buy_hp = msg->data[12] != 0;           // 是否请求买血
          ctx_->rl_valid = true;                          // 至少收到过一帧
          ctx_->rl_rx_s = ctx_->ports->now_s();           // 记录接收时刻，判过期用
        });

    // 支持运行中切换仲裁档位（不用重启）：ros2 param set /sentry_decide profile 1
    // 回调只会拦下越界的 profile，其他参数一律放行
    param_cb_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;  // 默认放行
          for (const auto& p : params)
          {
            if (p.get_name() != "profile") continue;  // 只管 profile，其余不干涉
            const int v = p.as_int();                 // 新档位
            if (v < 0 || v > 2)                       // 只认 0/1/2
            {
              result.successful = false;
              result.reason = "profile 必须是 0/1/2";
              return result;                          // 拒绝整批设置
            }
            ctx_->cfg.profile = v;                    // 立刻生效，下一个 tick 就用新档位
            RCLCPP_WARN(get_logger(), "仲裁档位切换为 %d", v);
          }
          return result;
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
                "sentry_decide started: tree=%s hz=%.1f data_source=%s fold=%d profile=%d schema=%s",
                tree_file.c_str(), hz, data_source.c_str(),
                static_cast<int>(ctx_->cfg.caps.has_fold), ctx_->cfg.profile,
                schema_hash_.c_str());
    RCLCPP_INFO(get_logger(), "己方由开局人工设置：own_team=%s；裁判机器人 ID 不参与敌我判定",
                own_team.c_str());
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
      tree_.tickOnce();                 // 驱动行为树跑一步
      log_decision(ctx_->ports->now_s());  // 顺手把本帧决策落盘（未开日志则内部直接返回）
    }
    catch (const std::exception& e)
    {
      timer_->cancel();
      tree_.haltTree();
      decision_host_->halt();
      ctx_->ports->nav_clear();  // 取消自己提交的目标；不发停车，物理执行归 B
      ctx_->ports->aim_set(0, 0, false, false);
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

  // 每 tick 一行 JSONL：seq/source/分歧 + 保底 + RL(若新鲜) + 最终(safe) + obs + mask
  // 做什么：把本帧的决策全链路（保底 / RL / 仲裁后 / Guard 后）连同观测掩码写进日志文件。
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
    const Decision fallback = blackboard->get<Decision>("fallback");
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
      return std::string(b);
    };
    std::string rl_json = "null";  // 没收到过 RL 决策时写成 null，便于事后过滤
    bool fresh = false;            // RL 决策是否新鲜（未过期且对得上观测序号）
    int64_t rl_obs_seq = -1;
    {
      std::lock_guard<std::mutex> lock(ctx_->rl_mtx);  // RL 由 ROS 线程写，读要加锁
      const int delta = static_cast<int>(ctx_->seq) - static_cast<int>(ctx_->rl.obs_seq);
      // 新鲜度同时受接收年龄、按时限推导的序号差及恢复状态约束。
      fresh = ctx_->rl_valid && (now_s - ctx_->rl_rx_s) * 1000.0 < ctx_->cfg.rl_timeout_ms &&
              delta >= 0 && delta <= ctx_->max_rl_seq_lag;
      fresh = fresh && now_s >= ctx_->rl_trust_until && !ctx_->rl_recovering;
      if (ctx_->rl_valid) { rl_json = dec(ctx_->rl); rl_obs_seq = ctx_->rl.obs_seq; }
    }
    // "分歧"：来源不同且六个关键字段有差异（RL 想干的与保底想干的确实不一样）
    const bool diverged =
        fallback.source != raw.source && key_fields_differ(raw, fallback);

    std::string obs_vals;
    obs_vals.reserve(1024);  // v6 的 103 个数字，先留够空间少几次扩容
    // 比赛尚未产生首帧观测时维持原日志语义：obs 为空数组。
    if (ctx_->seq != 0) for (const auto& v : observation_wire(observation))
    {
      char b[24];  // 单个 double 的格式化缓冲，%.3f 足够
      std::snprintf(b, sizeof(b), "%.3f,", v);
      obs_vals += b;
    }
    if (!obs_vals.empty()) obs_vals.pop_back();   // 去掉最后一个逗号，JSON 才合法
    // 一行写完一整帧：t/seq/source/rl_fresh/diverged/rl/fb/safe/mask/obs
    std::ostringstream trace;
    trace.precision(17);
    trace << "{\"t\":" << now_s << ",\"seq\":" << ctx_->seq
             << ",\"source\":" << raw.source << ",\"rl_fresh\":" << (fresh ? 1 : 0)
             << ",\"rl_obs_seq\":" << rl_obs_seq
             << ",\"rl_reason\":\"" << ctx_->rl_reason << "\""
             << ",\"rl_reject_streak\":" << ctx_->rl_reject_streak
             << ",\"rl_recovery_samples\":" << ctx_->rl_good_samples
             << ",\"diverged\":" << (diverged ? 1 : 0)
             << ",\"rl\":" << rl_json
             << ",\"fb\":" << dec(fallback)
             << ",\"raw\":" << dec(raw)
             << ",\"safe\":" << dec(safe)
             << ",\"mask\":" << mask_json(mask)
             << ",\"obs\":[" << obs_vals << "]}\n";
    std_msgs::msg::String msg; msg.data = trace.str();
    trace_pub_->publish(msg);
    if (log_ofs_.is_open()) log_ofs_ << msg.data;
  }

  // 做什么：把一帧观测压成 103 维 double 数组发出去，再把掩码按变长格式发出去。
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
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr trace_pub_;
  rclcpp::Publisher<rm2027_interfaces::msg::DecisionInput>::SharedPtr input_pub_;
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
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;   // 参数回调句柄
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
    // spin 会一直阻塞到 Ctrl-C 或 rclcpp::shutdown；节点构造失败会抛到这里
    auto aim = std::make_shared<sentry_decide::AimExecutor>(
        rclcpp::NodeOptions().use_global_arguments(false));
    auto decision = std::make_shared<DecideNode>(aim);
    // 主程序的 __node 重命名不能把内部A也改成同名节点。
    auto referee = std::make_shared<sentry_decide::RefereeExecutor>(
        rclcpp::NodeOptions().use_global_arguments(false));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(decision);
    executor.add_node(referee);
    executor.add_node(aim);
    executor.spin();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("sentry_decide"), "%s", e.what());
    ret = 1;  // 让上层脚本能看出启动失败
  }
  rclcpp::shutdown();
  return ret;
}
