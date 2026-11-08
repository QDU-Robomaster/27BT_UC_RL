// 过洞状态机离线验证：逐步确认入口、折叠反馈、配置中心、出口、展开与区域更新。
// 参数用的是真实近高地隧道（我方半场，我方在 x 大的一侧）：
// 折叠区 x 11.50–15.50 / y 13.08–13.84，洞中心 (12.63, 13.46)，
// align[0] = (15.50,13.46) 在我方一侧，align[1] = (11.50,13.46) 在中路一侧。
#include <behaviortree_cpp/bt_factory.h>

#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "sentry_decide/bt_nodes.hpp"

using namespace sentry_decide;

namespace
{

void check(bool ok, const char* why)
{
  if (!ok) throw std::runtime_error(why);
}

bool near(double a, double b, double tol = 1e-6) { return std::fabs(a - b) <= tol; }

// 记录导航目标点；可选把折叠做坏（模拟电控不回状态）
class TestPorts : public DebugPorts
{
public:
  double gx = 0.0, gy = 0.0, gyaw = 0.0;
  bool ghas = false;
  bool stuck_fold = false;  // true：发了折叠但状态一直不确认
  int goal_attempts = 0;
  int reject_goal_number = -1;
  std::vector<Vec2> goals;
  std::vector<bool> fold_requests;

  bool nav_set_goal(double x, double y) override
  {
    if (++goal_attempts == reject_goal_number) return false;
    gx = x;
    gy = y;
    gyaw = 0.0;
    ghas = false;       // 现在只发位置，永远不会带朝向
    ++goal_count;
    goals.push_back({x,y});
    goal = kGoalRunning;
    return true;
  }

  bool fold_set(bool fold) override
  {
    fold_requests.push_back(fold);
    if (stuck_fold) return true;  // 状态机不动
    return DebugPorts::fold_set(fold);
  }
};

struct Harness
{
  Config cfg;
  std::shared_ptr<TestPorts> ports;
  std::shared_ptr<Context> ctx;
  BT::Blackboard::Ptr bb = create_blackboard();
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;

  Harness(double start_x, double start_y, double start_yaw, int region = -1)
  {
    cfg.caps.has_fold = true;
    cfg.caps.nav_idle_guard = true;
    cfg.caps.nav_idle_s = 0.5;
    cfg.caps.yaw_from_gimbal_frame = false;  // 这条用例里 yaw 直接来自底盘
    cfg.strategy = 1;
    cfg.cross_speed_mps = 0.25;
    cfg.lateral_tol_m = 0.03;
    cfg.yaw_tol_deg = 2.0;
    cfg.gate_clear_m = 0.5;

    TunnelDef t;
    t.name = "own_near_tunnel";
    t.corners = {Vec2{11.50, 13.08}, Vec2{15.50, 13.08}, Vec2{15.50, 13.84},
                 Vec2{11.50, 13.84}};
    t.center = Vec2{12.63, 13.46};
    t.align[0] = Vec2{15.50, 13.46};
    t.align[1] = Vec2{11.50, 13.46};
    t.align_region[0] = kOwnHigh;
    t.align_region[1] = kMid;
    cfg.tunnels.push_back(t);

    ports = std::make_shared<TestPorts>();
    ports->ref.valid = true;
    ports->ref.game_progress = 4;
    ports->ref.hp = 400;
    ports->ref.shots = 300;
    ports->pose = BasePose{start_x, start_y, start_yaw, 0, true};
    ports->fold = kFoldUnfolded;

    ctx = std::make_shared<Context>();
    ctx->cfg = cfg;
    ctx->ports = ports;
    if (region < 0) region = (start_x > 15.5) ? kOwnHigh : kMid;
    auto obs = bb->get<Observation>("obs");
    obs.pos = Vec2{start_x, start_y};
    obs.chassis_yaw = start_yaw;
    obs.region = region;
    bb->set("obs", obs);
    ctx->plan.current_region = region;
    Decision safe;
    safe.tunnel_id = 0;
    bb->set("safe", safe);

    register_nodes(factory, ctx);
    tree = factory.createTreeFromText(R"(
<root BTCPP_format="4">
  <BehaviorTree ID="M">
    <ReactiveFallback>
      <TunnelAction/>
      <Standby/>
    </ReactiveFallback>
  </BehaviorTree>
</root>)", bb);
  }

  // 每 tick 把 DebugPorts 的状态灌进 obs（等价于 BuildObservation 的职责）
  BT::NodeStatus tick(double dt = 0.05)
  {
    ports->time_s += dt;
    auto obs = bb->get<Observation>("obs");
    obs.pos = Vec2{ports->pose.x, ports->pose.y};
    obs.chassis_yaw = ports->pose.yaw;
    obs.gimbal_relative = ports->gimbal_rel;
    obs.folded = ports->fold == kFoldFolded;
    obs.region = ctx->plan.current_region;
    bb->set("obs", obs);
    return tree.tickOnce();
  }

  // 跑到"到达入口"之后的状态
  void arrive()
  {
    ports->pose.x = ports->gx;
    ports->pose.y = ports->gy;
    ports->goal = kGoalSuccess;
  }

  void reach_center_goal()
  {
    tick();  // entry submission
    arrive();
    for (int i=0;i<4;++i) tick();  // entry ack, fold, fold ack, center submission
  }

  // 一直 tick 直到车开始执行穿越（有非零速度指令）或超时
  void run_until_crossing(double max_s = 10.0)
  {
    for (int i = 0; i < static_cast<int>(max_s / 0.05) + 10; ++i)
    {
      tick();
      if (std::fabs(ports->last_vx) + std::fabs(ports->last_vy) > 1e-9) return;
      if (bb->get<Decision>("safe").tunnel_id < 0) return;  // 提前中止
    }
  }

  // 沿指定速度把车推进到穿过出口，返回用掉的时间
  double drive_through(double dir_x, double dir_y, double speed)
  {
    const double t0 = ports->time_s;
    for (int i = 0; i < 2000; ++i)
    {
      tick();
      if (bb->get<Decision>("safe").tunnel_id < 0) break;
      ports->pose.x += dir_x * speed * 0.05;
      ports->pose.y += dir_y * speed * 0.05;
    }
    return ports->time_s - t0;
  }

  void run_for(double seconds)
  {
    const int n = static_cast<int>(seconds / 0.05);
    for (int i = 0; i < n; ++i) tick();
  }
};

}  // namespace

int main()
{
  int count = 0;
  try
  {
    // 0) 几何事实：洞中心在行进线上；从我方入口（东端）到洞中心 2.87 m
    {
      const Vec2 a{15.50, 13.46}, b{11.50, 13.46}, c{12.63, 13.46};
      const double ax = b.x - a.x, ay = b.y - a.y;
      const double len = std::hypot(ax, ay);
      const double off = std::fabs(ax * (c.y - a.y) - ay * (c.x - a.x)) / len;
      check(near(off, 0.0), "洞中心必须落在行进线上");
      check(near(len, 4.0), "行进线长度 = 折叠区长 4.00 m");
      check(near(std::hypot(c.x - a.x, c.y - a.y), 2.87, 1e-9), "我方入口到洞中心 2.87 m");
      ++count;
    }

    // 1) 完整流程：入口 → 折叠确认 → 配置中心 → 出口 → 展开
    {
      Harness h(17.5, 13.46, M_PI);
      h.tick();
      check(near(h.ports->gx, 15.50) && near(h.ports->gy, 13.46), "第一段导航 = 入口对正点");
      check(!h.ports->ghas, "只发位置，不发朝向（对正归导航）");
      check(h.ports->goal_count == 1, "只发一个入口目标");

      // 到达入口 → 折叠
      h.arrive();
      h.run_for(0.2);
      check(h.ports->fold == kFoldFolded, "到入口后折叠云台");
      check(near(h.ports->gx, 12.63) && near(h.ports->gy, 13.46), "第二段导航 = 配置洞中心");
      check(h.ports->goal_count == 2, "入口和中心各发一次");
      h.run_for(0.2);
      check(h.ports->goal_count==2 && h.ports->fold==kFoldFolded,
            "上一目标成功不会越过仍在运行的中心目标");

      h.arrive();
      h.run_for(0.1);
      check(h.ports->goal_count==3 && near(h.ports->gx,11.50) && h.ports->fold==kFoldFolded,
            "中心到达后第三段才去出口，保持折叠");
      h.run_for(0.2);
      check(h.ports->fold==kFoldFolded && h.ports->fold_requests==std::vector<bool>({true}),
            "出口仍在运行时不能沿用中心成功状态展开");

      // 到达出口 → 展开 → 更新区域 → 交回
      h.arrive();
      h.run_for(0.2);
      check(h.bb->get<Decision>("safe").tunnel_id < 0, "出洞后清掉隧道请求");
      check(h.ports->fold == kFoldUnfolded, "出洞后展开");
      check(h.ctx->plan.current_region == kMid, "区域改成出口对正点绑定的区域");
      check(h.ports->goals.size()==3 && near(h.ports->goals[0].x,15.5) &&
            near(h.ports->goals[1].x,12.63) && near(h.ports->goals[2].x,11.5) &&
            h.ports->fold_requests==std::vector<bool>({true,false}),
            "三目标顺序与折叠展开顺序固定");
      ++count;
    }

    // 2) 中路 → 我方：第一段导航取另一端对正点
    {
      Harness h(9.5, 13.46, 0.0);
      h.tick();
      check(near(h.ports->gx, 11.50), "中路进入时第一段 = align[1]");
      check(!h.ports->ghas, "只发位置（第二段同理）");
      h.arrive();
      for (int i=0;i<4;++i) h.tick();
      check(h.ports->goal_count==2 && near(h.ports->gx,12.63) && h.ports->fold==kFoldFolded,
            "反向过洞仍先访问同一个配置中心");
      h.arrive();h.tick();h.tick();
      check(h.ports->goal_count==3 && near(h.ports->gx,15.50), "反向中心后导航到另一侧出口");
      h.arrive();h.run_for(0.2);
      check(h.ports->fold==kFoldUnfolded && h.ctx->plan.current_region==kOwnHigh,
            "反向完整流程更新另一侧区域");
      ++count;
    }

    // 2b) 已在折叠区内但未折叠：不许动，直接拒绝
    {
      Harness h(13.0, 13.46, M_PI, kOwnHigh);
      h.tick();
      check(h.bb->get<Decision>("safe").tunnel_id < 0, "区内未折叠要中止");
      check(h.ports->goal_count == 0, "区内未折叠不下发导航");
      check(near(h.ports->last_vx, 0.0) && near(h.ports->last_vy, 0.0), "中止后零速");
      ++count;
    }

    // 2c) 区内已折叠恢复：仅在中心仍在前方时访问中心，不走回头路
    {
      Harness h(13.0, 13.46, M_PI, kOwnHigh);
      h.ports->fold = kFoldFolded;
      h.tick();
      check(near(h.ports->gx, 12.63), "区内恢复时中心在前方 → 先去中心");
      check(h.ports->goal_count == 1, "恢复不重复去入口");
      ++count;
    }

    // 2d) 区域对不上：拒绝过洞，不发导航
    {
      Harness h(9.0, 13.46, 0.0, kOwnLow);
      h.tick();
      check(h.bb->get<Decision>("safe").tunnel_id < 0, "region mismatch: refuse");
      check(h.ports->goal_count == 0, "region mismatch: no navigation");
      ++count;
    }

    // 区内恢复的中心点前后判定，两种穿越方向均不允许倒回中心。
    {
      struct Recovery { double x; int region; double next_x; };
      const Recovery cases[]={{12.0,kOwnHigh,11.5},{12.66,kOwnHigh,11.5},
                              {12.63,kOwnHigh,11.5},{12.0,kMid,12.63},
                              {13.0,kMid,15.5},{12.60,kMid,15.5}};
      for (const auto& c:cases)
      {
        Harness h(c.x,13.46,0.0,c.region);h.ports->fold=kFoldFolded;h.tick();
        check(h.ports->goal_count==1 && near(h.ports->gx,c.next_x),
              "区内恢复只能去前方中心或出口");
      }
      ++count;
    }

    // 中心失败、中心超时均中止，保持折叠；出口不获得第二份25秒预算。
    {
      Harness failed(17.5,13.46,M_PI);failed.reach_center_goal();
      failed.ports->goal=kGoalFailure;failed.tick();
      check(failed.bb->get<Decision>("safe").tunnel_id<0 && failed.ports->goal_count==2 &&
            failed.ports->fold==kFoldFolded && failed.ctx->plan.current_region==kOwnHigh,
            "中心目标失败不会继续出口或展开");
      Harness expired(17.5,13.46,M_PI);expired.reach_center_goal();expired.tick(25.1);
      check(expired.bb->get<Decision>("safe").tunnel_id<0 && expired.ports->goal_count==2,
            "中心等待消耗穿越预算，25秒后中止");
      Harness shared(17.5,13.46,M_PI);shared.reach_center_goal();shared.tick(24.0);
      shared.arrive();shared.tick();shared.tick();
      check(shared.ports->goal_count==3 && shared.bb->get<Decision>("safe").tunnel_id==0,
            "预算内可以开始出口段");
      shared.tick(1.1);
      check(shared.bb->get<Decision>("safe").tunnel_id<0 && shared.ports->fold==kFoldFolded &&
            shared.ctx->plan.current_region==kOwnHigh,
            "出口继续使用中心起始的25秒总预算，不重置");
      ++count;
    }

    // 两腿的提交和等待都必须继续收到折叠确认。
    {
      for (int stage=0;stage<4;++stage)
      {
        Harness h(17.5,13.46,M_PI);h.tick();h.arrive();
        for(int i=0;i<3;++i) h.tick();  // fold confirmation, center not submitted yet
        if(stage>=1) h.tick();         // center running
        if(stage>=2) {h.arrive();h.tick();} // center success, exit not submitted yet
        if(stage>=3) h.tick();         // exit running
        const int before=h.ports->goal_count;
        h.ports->fold=kFoldUnknown;h.tick();
        check(h.bb->get<Decision>("safe").tunnel_id<0 && h.ports->goal_count==before &&
              h.ctx->plan.current_region==kOwnHigh,
              "中心/出口提交或等待期间丢折叠确认都中止");
      }
      ++count;
    }

    // 导航拒绝任何一个目标时立即中止，不能拿旧成功状态继续过洞。
    {
      for(int rejected=1;rejected<=3;++rejected)
      {
        Harness h(17.5,13.46,M_PI);h.ports->reject_goal_number=rejected;
        h.tick();
        if(rejected>=2) {h.arrive();for(int i=0;i<4;++i)h.tick();}
        if(rejected==3) {h.arrive();h.tick();h.tick();}
        check(h.bb->get<Decision>("safe").tunnel_id<0 && h.ports->goal_attempts==rejected &&
              h.ports->goal_count==rejected-1 && h.ctx->plan.tunnel_lock_id<0,
              "入口/中心/出口目标拒绝后立即清请求并解锁");
      }
      ++count;
    }

    // 3) 折叠状态不确认：3 s 超时中止
    {
      Harness h(17.5, 13.46, M_PI);
      h.ports->stuck_fold = true;
      h.tick();          // 发入口导航
      h.arrive();        // 到入口
      h.run_for(4.0);    // 折叠一直不确认
      check(h.bb->get<Decision>("safe").tunnel_id < 0, "折叠未确认必须中止");
      check(near(h.ports->last_vx, 0.0), "中止后零速");
      ++count;
    }

    // 4) 入口段导航超时：中止
    {
      Harness h(17.5, 13.46, M_PI);
      h.tick();
      h.run_for(26.0);
      check(h.bb->get<Decision>("safe").tunnel_id < 0, "入口导航超时要中止");
      ++count;
    }

    // 5) 折叠能力缺失：立刻拒绝，不发导航
    {
      Harness h(17.5, 13.46, M_PI);
      h.ctx->cfg.caps.has_fold = false;
      h.tick();
      check(h.bb->get<Decision>("safe").tunnel_id < 0, "无折叠能力要直接拒绝");
      check(h.ports->goal_count == 0, "拒绝时不下发导航");
      ++count;
    }

    // 6) 失败后 5 s 冷却
    {
      Harness h(17.5, 13.46, M_PI);
      h.tick();
      h.run_for(26.0);                    // 入口超时 → 中止
      check(h.bb->get<Decision>("safe").tunnel_id < 0, "超时中止");
      const int goals_before = h.ports->goal_count;
      auto rearmed = h.bb->get<Decision>("safe");
      rearmed.tunnel_id = 0;
      h.bb->set("safe", rearmed);
      h.run_for(3.0);
      check(h.ports->goal_count == goals_before, "冷却期内不重发导航");
      h.run_for(3.0);
      rearmed = h.bb->get<Decision>("safe");
      rearmed.tunnel_id = 0;
      h.bb->set("safe", rearmed);
      h.tick();
      check(h.ports->goal_count > goals_before, "冷却结束后恢复");
      ++count;
    }

    // 7) NavAction：目标跨区且没有隧道 → 停车
    {
      auto ports = std::make_shared<TestPorts>();
      ports->ref.valid = true;
      ports->ref.game_progress = 4;
      auto ctx = std::make_shared<Context>();
      ctx->cfg.points.push_back(
          PointDef{50, Vec2{2.0, 2.0}, kMid, kZonePatrol, 0xFu, false});
      ctx->ports = ports;
      auto bb = create_blackboard();
      Observation obs;
      obs.pos = Vec2{20.0, 7.0};
      obs.region = kOwnHigh;
      bb->set("obs", obs);
      Decision safe;
      safe.target_point = 50;
      safe.tunnel_id = -1;
      bb->set("safe", safe);
      BT::BehaviorTreeFactory f;
      register_nodes(f, ctx);
      f.registerBehaviorTreeFromText(
          R"(<root BTCPP_format="4"><BehaviorTree ID="N"><NavAction/></BehaviorTree></root>)");
      auto tree = f.createTree("N", bb);
      tree.tickOnce();
      check(ports->goal_count == 0, "nav: cross-region goal blocked without tunnel");
      check(near(ports->last_vx, 0.0) && near(ports->last_vy, 0.0), "nav: hold position");
      ++count;
    }

    std::cout << "PASS: " << count << " tunnel cases\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "FAIL after " << count << " cases: " << e.what() << "\n";
    return 1;
  }
}
