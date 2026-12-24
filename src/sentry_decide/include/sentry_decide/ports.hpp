// 抽象接口（Port）：行为树只依赖这些，不依赖任何具体话题名。
// 具体实现（ROS 桥、仿真、训练环境）在适配层完成。
// 术语约定：Port — 端口，即抽象接口；BT — BehaviorTree，行为树；RL — Reinforcement
// Learning，强化学习；Guard — 安全过滤层，最后一道把不合理动作挡回去的闸门。
// 层次关系：RL 输出高层决策，BT 负责执行，Port 是 BT 唯一能看到的外部世界。
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "sentry_decide/types.hpp"

namespace sentry_decide
{

// 导航目标状态：nav_state() 的返回值，用来判断一次导航任务走到了哪一步。
// 只在"是否有目标、是否还在跑"这个粒度上用，不关心导航内部怎么绕障。
enum GoalState : int
{
  kGoalIdle = 0,     // 空闲：没有目标，或自己的 action 目标已取消
  kGoalRunning = 1,  // 运行中：目标已下发，还没到（底盘正在走）
  kGoalSuccess = 2,  // 成功：已到达目标点，是否算到由导航侧容差判定
  kGoalFailure = 3   // 失败：不可达/超时/被障碍卡死，需要决策层换点或降级
};

// B 反馈的执行阶段（NavigationTarget.action 的 feedback.phase）。
// 决策据此禁火：kNavPhaseTunnel（洞中，含折叠、展开确认）不能开火。
enum NavPhase : int
{
  kNavPhaseIdle = 0,      // 空闲
  kNavPhaseNormal = 1,    // 普通导航
  kNavPhaseTunnel = 2,    // 过洞
  kNavPhaseOperator = 3   // 操作手占用
};

// 底盘位姿：**雷达/定位侧**给出的当前坐标（场地坐标系）。
// 位置来源是雷达定位（本层订阅 /odom 取到），导航只负责"从 A 怎么走到 B"，不提供位姿。
// 单位按"米 + 弧度"理解；场地 28×15，所以 |x| 大约不超过 14、|y| 不超过 7.5。
struct BasePose
{
  double x = 0.0;          // 场地坐标 x，单位 m（场地 28×15）；0 是默认值，不代表有效
  double y = 0.0;          // 场地坐标 y，单位 m；同样要配合 valid 才有意义
  // 导航提供的虚拟固定朝向，用户于 2026-10-31 确认。
  // 不是底盘/云台物理 yaw，不可用来旋转相机或底盘相对目标；v6 不将它送入 RL。
  double yaw = 0.0;
  uint32_t stamp_ms = 0;   // 该位姿的时间戳，单位 ms（单调时钟）；0 = 未填
  double stamp_s = -1.0;   // 单调秒接收时刻（优先使用，避免 uint32 溢出）；<0 回退 stamp_ms
  bool valid = false;      // 位姿是否可信；false 时别拿 x/y/yaw 算距离，退化为按 id 选点
};

// 裁判系统快照：一次读到的比赛基础数据。
// 单位约定：血量/发弹/金币都是"点"，时间是 s 或 ms；未知一律用 -1，而不是 0。
struct RefereeSnapshot
{
  int game_progress = 0;      // 0 未开始 / 4 进行中 / 5 结束
  int hp = 0;                 // 当前血量（点）；0 表示已阵亡，未知也是 0
  int hp_max = 1;             // 血量上限（点）；默认 1 只是防除零，不是真实上限
  int shots = 0;              // 剩余可发弹数（点）；0 = 打不出去
  int coins = -1;             // 金币/经济，用来买弹买血；-1 = 未知
  int enemy_outpost_hp = -1;  // 对方前哨血量，来自裁判 0x0003
  double source_age_ms = 0.0;  // 摘要发布时最旧必需字段的年龄
  int own_outpost_hp = -1;    // 己方前哨血量，-1 未知
  int outpost_state = 0;      // 己方前哨占领状态，编码待协议确认
  bool outpost_state_valid = false; // outpost_state 是否可信；false 时按"未知"处理
  double stage_remain_s = 0.0;  // 当前阶段剩余时间，单位 s；0 = 未填或已结束
  // 快照时间戳，单位 ms，**基准 = 本机单调时钟**（与 Ports::now_s() 同一基准）。
  // 适配层收到一帧就把本机到达时刻填进来，所以 now_s()*1000 - stamp_ms 就是数据年龄。
  // 为什么不用发送方的采样时刻：GEN-03 规定"每字段带 local_rx，跨源不比时间戳"，
  // 发送方（仿真/桥/裁判板）的时钟基准与本机无关，直接相减会算出天文数字的年龄。
  uint32_t stamp_ms = 0;
  double stamp_s = -1.0;      // 单调秒接收时刻（优先使用，避免 uint32 溢出）；<0 回退 stamp_ms
  // 发送方原始采样时刻，单位 ms，仅用于对账/排查延迟，**不参与新鲜度判定**。
  uint32_t source_stamp_ms = 0;
  bool valid = false;         // 整份快照是否有效；false 时上层应退化成保底（规则）决策
  // 下位机原始链路状态，与 valid 分开；未收到或被数据源守卫拦截时为 nullopt。
  std::optional<bool> referee_alive;
};

// 自瞄跟踪输出（对应 TrackSet 目标子集，统一相对云台光轴前向 0、左正右负）
struct AimTarget
{
  uint16_t id = 0;            // 装甲号（机器人 ID）
  bool tracking = false;      // 是否正被稳定跟踪；false 时下面几个字段可能是旧值
  double distance_m = 0.0;    // |position|
  double bearing_body = 0.0;  // 云台光轴系水平方位角 bearing_gimbal：atan2(-x, y) (rad)
  uint64_t stamp_us = 0;      // image_timestamp_us（曝光时刻）
};

// 自瞄视角：一帧里最多 5 个候选目标，顺序由自瞄侧给，不一定按距离排；另带云台当前绝对偏航角。
struct AimView
{
  AimTarget targets[5];  // 固定容量 5 的候选目标数组；只读前 count 个
  int count = 0;         // 有效目标个数，取值 0–5；读到 [count, 5) 是默认值
  bool valid = false;    // 整帧自瞄目标是否有效（至少 1 个目标）
  double gimbal_yaw = 0.0;     // 当前云台绝对偏航角（rad，[-pi, pi]，零点 +X 左正右负）
  bool gimbal_yaw_valid = false;
};

// 折叠状态
// "折叠"= 把云台压下去，过洞前必须做，否则会撞洞顶。
enum FoldState : int
{
  kFoldUnknown = 0,    // 未知：这台车没折叠能力，或还没收到状态
  kFoldFolding = 1,    // 正在折叠：动作进行中，别中途下发新动作
  kFoldFolded = 2,     // 已折叠完成：可以过洞
  kFoldUnfolding = 3,  // 正在展开：动作进行中
  kFoldUnfolded = 4    // 已展开完成：常规导航和自瞄都能正常用（默认目标状态）
};

// 端口集合：BT 看到的全部外部能力。
// 除了少数带默认实现的可选项，其余都是纯虚。适配层（ROS 桥 / 仿真 / 训练环境）
// 各写一份实现，行为树与决策逻辑一行都不用改。
class Ports
{
public:
  // 虚析构：保证通过 Ports* 删除具体实现时，派生类的析构能正常执行。
  // 参数：无
  // 返回值：无
  // 副作用：无
  virtual ~Ports() = default;

  // 导航：决策只向 B 提交点 ID，坐标、判区、过洞、折叠、速度都不归决策。
  // 提交目标：同一目标重复提交是空操作；换目标时取消旧目标再提交新目标。
  // route_point_ids 为有序途经点，先于 target_point_id 依次到达，可为空。
  virtual void nav_submit(int target_point_id, const std::vector<int>& route_point_ids) = 0;
  // 取消决策提交的目标（决策换目标或不再需要导航）。不发停车，B 自己决定后续。
  virtual void nav_clear() = 0;
  // 当前已提交目标的状态：Idle 没有目标 / Running 在途 / Success 已到达该目标。
  // B 只有成功和取消两种终态，不会产生 kGoalFailure。
  virtual GoalState nav_state() = 0;
  // B 反馈的执行阶段，取值见 NavPhase；未收到反馈时为 kNavPhaseIdle。
  virtual int nav_phase() = 0;
  // B 上报的 /navigate_to_pose 服务端在线提示（仅作辅助，不替代位姿停滞检测）。
  virtual bool nav_ready() { return true; }
  // /navigation_executor/phase 本地接收年龄（秒）。
  virtual double nav_phase_age_s() { return 0.0; }
  // /sentry_pose 本地接收年龄（秒）。
  virtual double pose_age_s() { return 0.0; }

  // 读当前底盘位姿。
  // 参数：无
  // 返回值：BasePose — x/y 单位 m，yaw 单位 rad；先看 valid 再用
  // 副作用：无（只读）
  virtual BasePose base_pose() = 0;

  // 云台归自瞄控制，决策层不下发云台指令

  // 买弹（裁判/客户端执行；远程兑换有延迟，默认不实现）
  // 买弹：花金币换发弹数。
  // 参数：rounds — 要买的发数，单位"发"，一般一次买一个弹夹的量
  // 返回值：true = 购买请求已发出；false = 不支持/没发出去（默认实现恒 false）
  // 副作用：远端扣金币、加发弹数，有延迟；本地状态不会立刻变
  virtual bool buy_ammo(int rounds) { (void)rounds; return false; }
  // 买血：花金币回血。
  // 参数：hp — 要买回的血量，单位"点"，得对齐裁判允许的档位
  // 返回值：true = 请求已发出；false = 不支持/没发出去
  // 副作用：远端扣金币、加血量，有延迟
  virtual bool buy_hp(int hp) { (void)hp; return false; }

  // 买弹（裁判/客户端执行；远程兑换有延迟，默认不实现）

  // 折叠由 B 独占驱动；决策只读折叠状态，不下发折叠指令。
  // 读当前折叠状态。
  // 参数：无
  // 返回值：int — 取值同 FoldState（0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开）
  // 副作用：无（只读）
  virtual int fold_state() = 0;

  // 裁判
  // 读裁判系统快照。
  // 参数：无
  // 返回值：RefereeSnapshot — 血量/发弹/金币/阶段时间等；先看 valid
  // 副作用：无（只读）
  virtual RefereeSnapshot referee() = 0;
  // 终端官方四态快照；固定顺序为己方地图侧、对方地图侧，HP 与 status 独立未知。
  virtual std::array<OutpostState, 2> outpost_status() { return {}; }

  // 雷达健康（可选覆盖；默认视作正常，便于未接线阶段运行）
  // 当前所在区域（0 own_low / 1 own_high / 2 mid / 3 enemy_low / 4 enemy_high）。
  // **区域由导航/定位侧判定**；返回 -1 表示导航没给，决策层才用自己的记账兜底。
  // 读当前所在区域。区域只用来判断"要不要过洞"，不是几何多边形。
  // 参数：无
  // 返回值：int — 0 own_low / 1 own_high / 2 mid / 3 enemy_low / 4 enemy_high；-1 = 不知道
  // 副作用：无（只读）
  virtual int current_region() { return -1; }
  // 读雷达链路健康状态。
  // 参数：无
  // 返回值：int — 0 kRadarOk 正常 / 1 kRadarStale 数据过期 / 2 kRadarLost 失联
  // 副作用：无（只读）；默认返回 kRadarOk，没接雷达时也能整棵树跑起来
  virtual int radar_state() { return kRadarOk; }
  // 读雷达数据的新鲜度（距上次更新多久）。
  // 参数：无
  // 返回值：double — 单位 ms；0 = 刚更新（默认实现未接线时恒 0）
  // 副作用：无（只读）
  virtual double radar_age_ms() { return 0.0; }
  // Optional truth/radar inputs. Missing values remain unknown; ingest before
  // computing combat distances and masks (same path in training and deployment).
  // 读雷达给出的敌方列表（固定 5 槽，下标就是槽位，不是排名）。
  // 参数：无
  // 返回值：std::array<Observation::Enemy, 5> — 含 visible/known/type/id/rel/alive；
  //         known=false 表示这一槽没数据，rel 无效
  // 副作用：无（只读）；训练与实车走同一条路，调用方统一从这里灌数据
  virtual std::array<Observation::Enemy, 5> radar_enemies() { return {}; }
  virtual RadarTeamState radar_team_state() { return {}; }
  // 读己方基地血量。
  // 参数：无
  // 返回值：double — 血量点数；-1 = 未知
  // 副作用：无（只读）
  virtual double own_base_hp() { return -1.0; }
  // 读己方前哨的占领控制度。
  // 参数：无
  // 返回值：double — 控制度（百分比编码，具体量纲以协议为准）；-1 = 未知
  // 副作用：无（只读）
  virtual double own_control_deg() { return -1.0; }


  // 自瞄
  // 下发自瞄目标与开火意图。
  // 参数：type — 目标类型/装甲类型编码，0 一般表示"不指定，让自瞄自己挑"
  // 参数：id — 目标机器人 ID（uint16，对应雷达/装甲号）
  // 参数：fire — true 请求开火；单发还是连发由自瞄侧决定
  // 参数：free_fire — true 允许自瞄自己决定开火时机（自由开火）
  // 返回值：无
  // 副作用：改写自瞄当前目标，云台会转过去甚至立刻打弹
  virtual void aim_set(uint8_t type, uint16_t id, bool fire, bool free_fire) = 0;
  // 下发水平粗指向预瞄（高频流，仅 target_yaw，无俯仰角）
  virtual void aim_cue_set(uint64_t request_id, bool valid, double target_yaw)
  {
    (void)request_id;
    (void)valid;
    (void)target_yaw;
  }
  virtual uint64_t aim_request_id() { return 0; }
  // 读自瞄当前看到的目标。
  // 参数：无
  // 返回值：AimView — 最多 5 个候选目标 + count + valid
  // 副作用：无（只读）
  virtual AimView aim_view() = 0;
  // 只读缓存底盘模式（0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW，未知 -1，无超时）
  virtual int chassis_mode() { return -1; }
  // 发布交战底盘自转期望角速度（rad/s，20 Hz 给导航合成 (vx, vy, omega)）
  virtual void spin_omega_set(float omega_rad_s) { (void)omega_rad_s; }
  virtual TacticalState tactical_state() { return {}; }
  virtual double aim_age_ms() { return -1.0; }

  // 时间（单调秒）
  // 读单调时钟，供决策层自己计时（保底/仲裁的超时判断都靠它）。
  // 参数：无
  // 返回值：double — 单位 s，单调递增，不受系统时间跳变影响
  // 副作用：无（只读）
  virtual double now_s() = 0;
};

// 安全默认实现：不产生任何动作，供未接线阶段与单元测试使用
// 所有方法都返回"没做成/默认值"，接到真车上不会误动作。
class StubPorts : public Ports
{
public:
  // 空导航：不提交、不取消，恒空闲、恒无阶段。
  void nav_submit(int, const std::vector<int>&) override {}
  void nav_clear() override {}
  GoalState nav_state() override { return kGoalIdle; }
  int nav_phase() override { return kNavPhaseIdle; }
  // 返回零位姿（valid=false 的默认值）。
  // 参数：无；返回值：BasePose{}；副作用：无
  BasePose base_pose() override { return BasePose{}; }

  // 不买弹：恒 false。
  // 参数：rounds（不使用）；返回值：false；副作用：无
  bool buy_ammo(int) override { return false; }
  // 不买血：恒 false。
  // 参数：hp（不使用）；返回值：false；副作用：无
  bool buy_hp(int) override { return false; }


  // 折叠状态恒为未知。
  // 参数：无；返回值：kFoldUnknown；副作用：无
  int fold_state() override { return kFoldUnknown; }

  // 返回全默认的裁判快照（valid=false）。
  // 参数：无；返回值：RefereeSnapshot{}；副作用：无
  RefereeSnapshot referee() override { return RefereeSnapshot{}; }

  // 空自瞄下发：不指定目标也不开火。
  // 参数：type/id/fire/free_fire 四个都未使用；返回值：无；副作用：无
  void aim_set(uint8_t, uint16_t, bool, bool) override {}
  // 返回空自瞄视角（count=0，valid=false）。
  // 参数：无；返回值：AimView{}；副作用：无
  AimView aim_view() override { return AimView{}; }

  // 时钟恒为 0：任何基于时间的判断在 stub 下都得自己当心。
  // 参数：无；返回值：0.0 s；副作用：无
  double now_s() override { return 0.0; }
};

// 调试用：可外部注入状态，便于无硬件跑通整棵树
// 用法：测试里直接改下面这些 public 成员，再调 BT，就能断言它下发了什么。
class DebugPorts : public StubPorts
{
public:
  RefereeSnapshot ref;         // 裁判快照，referee() 原样返回；测试里手动填
  BasePose pose;               // 底盘位姿，base_pose() 返回它；x/y 单位 m，yaw 单位 rad
  TacticalState tactical;
  AimView aim;                 // 自瞄视角，aim_view() 返回它；手动填 count/targets
  uint8_t last_aim_type = 0;   // 最近一次 aim_set 的 type 参数（回放/断言用）
  uint16_t last_aim_id = 0;    // 最近一次 aim_set 的 id 参数（目标机器人 ID）
  bool last_aim_fire = false;  // 最近一次 aim_set 的 fire（是否请求开火）
  bool last_aim_free = false;  // 最近一次 aim_set 的 free_fire（是否自由开火）
  double time_s = 0.0;         // 模拟时钟，单位 s；now_s() 返回它，测试里手动推进
  GoalState goal = kGoalIdle;  // 模拟导航状态，nav_state() 返回它；默认空闲
  double goal_set_s = 0.0;     // 最近一次下发导航目标的时刻，单位 s（auto_arrive_s 用）
  double auto_arrive_s = 0.0;  // >0 时表示"下发后这么多秒自动到达"；0 = 永远 running
  int fold = kFoldUnfolded;    // 折叠状态，取值同 FoldState；默认"已展开"
  int buy_count = 0;         // 买弹次数（调试用）
  int buy_rounds = 0;        // 累计买弹发数
  int buy_hp_count = 0;      // 买血次数
  int buy_hp_rounds = 0;     // 累计买血量
  int region = -1;           // 供调试注入"导航给的当前区域"
  int radar = kRadarOk;      // 供 golden/调试注入
  double radar_age = 0.0;    // 雷达数据新鲜度，单位 ms；radar_age_ms() 返回它
  bool submitted = false;    // 是否有未取消的提交
  int submitted_target = -1; // 最近一次提交的目标点 ID
  std::vector<int> submitted_route;  // 最近一次提交的有序途经点
  int goal_count = 0;        // nav_submit 实际生效（非重复）的累计次数
  int cancel_count = 0;      // nav_clear 被调用的累计次数
  int phase = kNavPhaseIdle; // nav_phase() 返回它；测试里手动设
  uint64_t cue_request_id = 0;
  bool cue_valid = false;
  double cue_target_yaw = 0.0;
  int cue_count = 0;
  int chassis_mode_val = 2;
  float last_spin_omega = 0.0f;
  int spin_count = 0;

  // 记录提交的目标并进入 running，等于"假装 B 收下了"。同一目标重复提交是空操作。
  void nav_submit(int target_point_id, const std::vector<int>& route_point_ids) override
  {
    if (submitted && submitted_target == target_point_id && submitted_route == route_point_ids)
      return;
    submitted = true;
    submitted_target = target_point_id;
    submitted_route = route_point_ids;
    ++goal_count;
    goal = kGoalRunning;
    goal_set_s = time_s;   // 记提交时刻，供 auto_arrive_s 判定"到点了"
  }
  // 取消提交：回到空闲。
  void nav_clear() override
  {
    submitted = false;
    submitted_target = -1;
    submitted_route.clear();
    goal = kGoalIdle;
    ++cancel_count;
  }
  // 返回被注入/被改写的导航状态；auto_arrive_s>0 时提交满这么多秒自动报到达。
  GoalState nav_state() override
  {
    if (auto_arrive_s > 0.0 && goal == kGoalRunning && time_s - goal_set_s >= auto_arrive_s)
      goal = kGoalSuccess;
    return goal;
  }
  int nav_phase() override { return phase; }
  // 返回注入的位姿。
  // 参数：无；返回值：pose；副作用：无（只读）
  BasePose base_pose() override { return pose; }

  // 假装买弹成功并记账。
  // 参数：rounds — 买的发数，单位"发"，可以是负数（测试里解约）
  // 返回值：恒 true
  // 副作用：buy_rounds 累加、buy_count 自增
  bool buy_ammo(int rounds) override
  {
    buy_rounds += rounds;
    ++buy_count;
    return true;
  }

  // 假装买血成功并记账。
  // 参数：hp — 买的血量，单位"点"
  // 返回值：恒 true
  // 副作用：buy_hp_rounds 累加、buy_hp_count 自增
  bool buy_hp(int hp) override
  {
    buy_hp_rounds += hp;
    ++buy_hp_count;
    return true;
  }

  // 返回注入的折叠状态。
  // 参数：无；返回值：fold（取值同 FoldState）；副作用：无（只读）
  int fold_state() override { return fold; }

  // 返回注入的区域，默认 -1（= 不知道）。
  // 参数：无；返回值：region；副作用：无（只读）
  int current_region() override { return region; }
  // 返回注入的雷达健康状态。
  // 参数：无；返回值：radar（kRadarOk/kRadarStale/kRadarLost）；副作用：无（只读）
  int radar_state() override { return radar; }
  // 返回注入的雷达数据年龄。
  // 参数：无；返回值：radar_age，单位 ms；副作用：无（只读）
  double radar_age_ms() override { return radar_age; }

  // 返回注入的裁判快照。
  // 参数：无；返回值：ref；副作用：无（只读）
  RefereeSnapshot referee() override { return ref; }

  // 记下最后一次自瞄指令，供测试断言。
  // 参数：type — 装甲/目标类型编码；id — 目标机器人 ID
  // 参数：fire — 是否请求开火；free_fire — 是否允许自由开火
  // 返回值：无
  // 副作用：写 last_aim_type / last_aim_id / last_aim_fire / last_aim_free
  void aim_set(uint8_t type, uint16_t id, bool fire, bool free_fire) override
  {
    last_aim_type = type;
    last_aim_id = id;
    last_aim_fire = fire;
    last_aim_free = free_fire;
  }
  void aim_cue_set(uint64_t request_id, bool valid, double target_yaw) override
  {
    cue_request_id = request_id;
    cue_valid = valid;
    cue_target_yaw = target_yaw;
    ++cue_count;
  }
  uint64_t aim_request_id() override { return cue_request_id; }
  // 返回注入的自瞄视角。
  // 参数：无；返回值：aim；副作用：无（只读）
  AimView aim_view() override { return aim; }
  int chassis_mode() override { return chassis_mode_val; }
  void spin_omega_set(float omega_rad_s) override
  {
    last_spin_omega = omega_rad_s;
    ++spin_count;
  }
  TacticalState tactical_state() override { return tactical; }

  // 返回可手动推进的模拟时钟。
  // 参数：无；返回值：time_s，单位 s；副作用：无（只读）
  double now_s() override { return time_s; }
};

}  // namespace sentry_decide
