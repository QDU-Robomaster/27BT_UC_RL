// B（NavigationExecutor）执行树的离线验证：目标选择、过洞流程、操作手占用。
// 树用真车同一份 trees/navigation_executor.xml，导航与折叠换成 NavIo 桩。
#include <behaviortree_cpp/bt_factory.h>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "sentry_decide/navigation_executor.hpp"

using namespace sentry_decide;
using namespace sentry_decide::nav;

namespace
{

void check(bool ok, const char* why)
{
  if (!ok) throw std::runtime_error(why);
}

bool near(double a, double b, double tol = 1e-6) { return std::fabs(a - b) <= tol; }

bool is(const Vec2& p, double x, double y) { return near(p.x, x) && near(p.y, y); }

// 记录 B 下发了什么，并让用例自己决定"导航什么时候算到点"。
class StubIo : public NavIo
{
 public:
  struct Call
  {
    bool through = false;  // false = 单点目标，true = 一次提交多个点
    std::vector<Vec2> poses;
  };

  std::vector<Call> calls;
  std::vector<bool> folds;
  std::vector<uint8_t> chassis_modes;   // 请求的底盘模式
  int cancels = 0;
  GoalState state = kGoalIdle;
  double t = 0.0;

  void submit_to_pose(const Vec2& field) override
  {
    Call c;
    c.through = false;
    c.poses = {field};
    calls.push_back(c);
    state = kGoalRunning;
  }
  void submit_through_poses(const std::vector<Vec2>& field) override
  {
    Call c;
    c.through = true;
    c.poses = field;
    calls.push_back(c);
    state = kGoalRunning;
  }
  void cancel_navigation() override
  {
    ++cancels;
    state = kGoalIdle;
  }
  GoalState nav_state() override { return state; }
  void fold_set(bool fold) override { folds.push_back(fold); }
  void chassis_mode_set(uint8_t mode) override { chassis_modes.push_back(mode); }
  double now_s() override { return t; }

  void arrive() { state = kGoalSuccess; }
  const Call& last() const { return calls.back(); }
};

struct Harness
{
  std::shared_ptr<NavContext> ctx = std::make_shared<NavContext>();
  std::shared_ptr<StubIo> io = std::make_shared<StubIo>();
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
  int finished = 0;
  bool acknowledge_modes = true;  // 普通用例模拟电控立即回传，闭环用例手动控制反馈。
  std::optional<Vec2> actual_pose;

  explicit Harness(int start_region)
  {
    ctx->io = io.get();
    ctx->current_region = start_region;
    ctx->own_faction = 1;

    ctx->cfg.caps.has_fold = true;
    ctx->cfg.strategy = 1;
    // 点表：每区一个点，坐标为场地系，与该点自己的 region 标签一致。
    ctx->cfg.points = {
        PointDef{1, {3.0, 3.0}, kOwnLow, kZonePatrol, 0xFu, false},
        PointDef{2, {12.0, 6.0}, kMid, kZonePatrol, 0xFu, false},
        PointDef{3, {20.0, 5.0}, kEnemyLow, kZonePatrol, 0xFu, false},
        PointDef{4, {8.0, 13.0}, kOwnHigh, kZonePatrol, 0xFu, false},
    };
    // 四个洞：每个洞两侧各绑一个区域，入口取"绑定当前区域"的那个对正点。
    add_tunnel("near_low", {4.0, 3.0}, {10.0, 5.0}, {7.0, 4.0}, kOwnLow, kMid);
    add_tunnel("far_low", {15.0, 5.0}, {19.0, 5.0}, {17.0, 5.0}, kMid, kEnemyLow);
    add_tunnel("near_high", {6.0, 11.0}, {11.0, 11.0}, {8.5, 11.0}, kOwnHigh, kMid);
    add_tunnel("far_high", {16.0, 11.0}, {21.0, 11.0}, {18.5, 11.0}, kMid, kEnemyHigh);

    std::string err;
    const std::string partition =
        std::string(SENTRY_CONFIG_DIR) + "/geometry/rmuc2027-region-partition.yaml";
    check(ctx->regions.load(partition, err), ("区域划分加载失败: " + err).c_str());
    ctx->in.fold = kFoldUnfolded;
    ctx->in.chassis_mode = kChassisRotor;
    ctx->in.match_running = true;
    ctx->in.pose_valid = true;
    ctx->finish_goal = [this]() { ++finished; };

    register_navigation_nodes(factory, ctx);
    factory.registerBehaviorTreeFromFile(std::string(SENTRY_TREE_DIR) + "/navigation_executor.xml");
    tree = factory.createTree("NavigationExecutor");
  }

  void add_tunnel(const char* name, const Vec2& a, const Vec2& b, const Vec2& mid, int r0, int r1)
  {
    TunnelDef t;
    t.name = name;
    t.align[0] = a;
    t.align[1] = b;
    t.center = mid;
    t.align_region[0] = r0;
    t.align_region[1] = r1;
    ctx->cfg.tunnels.push_back(t);
  }

  BT::NodeStatus tick(double dt = 0.05)
  {
    // 合成洞表不使用实场坐标；给距离选择提供有效定位，并保持用例的区域记账。
    switch (ctx->current_region) {
      case kOwnLow: ctx->in.pose_field = {2.61,1.52}; break;
      case kOwnHigh: ctx->in.pose_field = {6.24,11.78}; break;
      case kEnemyLow: ctx->in.pose_field = {17.24,2.37}; break;
      case kEnemyHigh: ctx->in.pose_field = {22.63,2.22}; break;
      default: ctx->in.pose_field = {14.73,3.61}; break;
    }
    if (actual_pose) ctx->in.pose_field = *actual_pose;
    io->t += dt;
    ctx->in.now_s = io->t;
    const auto before = io->chassis_modes.size();
    auto status = tree.tickOnce();
    if (acknowledge_modes && io->chassis_modes.size() > before)
    {
      ctx->in.chassis_mode = io->chassis_modes.back();
      status = tree.tickOnce();
    }
    return status;
  }

  void submit(int point, std::vector<int> route = {})
  {
    ctx->goal_point = point;
    ctx->goal_route = std::move(route);
    ctx->goal_pending = true;
  }

  void operator_point(double x, double y)
  {
    ctx->in.referee_alive = true;
    ctx->in.has_operator = true;
    ctx->in.operator_field = Vec2{x, y};
  }

  void arrive() { io->arrive(); }

  // 到点后按 50 ms 推进若干秒。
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
    // 1) 同区目标：只下发一次单点目标，到点后回调一次，全程不折叠。
    {
      Harness h(kOwnLow);
      h.submit(1);
      h.tick();
      check(h.io->calls.size() == 1 && !h.io->last().through, "同区只下发单点目标");
      check(is(h.io->last().poses[0], 3.0, 3.0), "同区直接去目标点坐标");
      check(h.io->folds.empty(), "不过洞不折叠");
      h.tick();
      check(h.io->calls.size() == 1, "在途不重发目标");
      h.arrive();
      h.tick();
      h.tick();
      check(h.finished == 1, "到达后回调一次");
      check(h.io->calls.size() == 1, "到达后不再下发");
      ++count;
    }

    // 2) 同一目标重复提交：不重发导航。
    {
      Harness h(kOwnLow);
      h.submit(1);
      h.tick();
      h.submit(1);
      h.tick();
      check(h.io->calls.size() == 1, "重复提交同一目标不重发");
      check(h.finished == 0, "在途不提前回调");
      ++count;
    }

    // 3) 跨两洞（我方低区 → 敌方低区）：入口 → 折叠 → 穿洞 → 展开 → 第二洞 → 目标点。
    {
      Harness h(kOwnLow);
      h.submit(3);
      h.tick();
      check(h.io->calls.size() == 1 && is(h.io->last().poses[0], 4.0, 3.0),
            "第一段去本侧洞入口对正点");
      h.arrive();
      h.tick();
      check(h.io->folds == std::vector<bool>{true}, "到入口后请求折叠");
      check(h.io->calls.size() == 1, "折叠未确认不穿洞");

      h.ctx->in.fold = kFoldFolded;
      h.tick();
      check(h.io->calls.size() == 2 && h.io->last().through, "折叠确认后一次提交途经点+对侧对正点");
      check(h.io->last().poses.size() == 2 && is(h.io->last().poses[0], 7.0, 4.0) &&
                is(h.io->last().poses[1], 10.0, 5.0),
            "穿洞顺序是洞中心途经点再到对侧对正点");

      h.arrive();
      h.tick();
      check(h.io->folds == std::vector<bool>({true, false}), "到对侧对正点后请求展开");
      h.ctx->in.fold = kFoldUnfolded;
      h.tick();
      check(h.ctx->current_region == kMid && !h.ctx->ex.tunnel.active,
            "展开确认后本次过洞结束，区域切到对侧");

      h.tick();
      check(h.io->calls.size() == 3 && is(h.io->last().poses[0], 15.0, 5.0),
            "第二洞取中区侧入口");
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldFolded;
      h.tick();
      check(h.io->calls.size() == 4 && h.io->last().through &&
                is(h.io->last().poses[0], 17.0, 5.0) && is(h.io->last().poses[1], 19.0, 5.0),
            "第二洞同样中心→对侧");
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldUnfolded;
      h.tick();
      check(h.ctx->current_region == kEnemyLow, "两洞走完后到了敌方低区");

      h.tick();
      check(h.io->calls.size() == 5 && is(h.io->last().poses[0], 20.0, 5.0),
            "出洞后才导航到真正的目标点");
      h.arrive();
      h.tick();
      h.tick();
      check(h.finished == 1, "跨区目标到达后回调一次");
      ++count;
    }

    // 4) 我方低区 → 我方高区：中间必须经中区中转，而不是一条自由边直达。
    {
      Harness h(kOwnLow);
      h.submit(4);
      h.tick();
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldFolded;
      h.tick();
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldUnfolded;
      h.tick();
      check(h.ctx->current_region == kMid, "第一洞出口在中区");
      h.tick();
      check(is(h.io->last().poses[0], 11.0, 11.0), "第二洞用中区侧对正点，即高地洞的对侧");
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldFolded;
      h.tick();
      check(h.io->last().through && is(h.io->last().poses[1], 6.0, 11.0),
            "第二洞出口是我方高区侧对正点");
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldUnfolded;
      h.tick();
      check(h.ctx->current_region == kOwnHigh, "两次过洞后到我方高区");
      h.tick();
      check(is(h.io->last().poses[0], 8.0, 13.0), "最后才去高区目标点");
      ++count;
    }

    // 5) 洞中收到的新目标只暂存：必须走完当前洞、展开确认后才换。
    {
      Harness h(kOwnLow);
      h.submit(3);
      h.tick();
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldFolded;
      h.tick();  // 开始穿洞
      check(h.ctx->ex.tunnel.crossing_started, "已经在洞内");
      h.submit(2);  // 洞中新目标
      h.tick();
      check(h.ctx->held && h.ctx->held_point == 2, "洞中新目标只暂存");
      check(h.ctx->ex.target_point == 3, "洞中不换当前目标");
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldUnfolded;
      h.tick();
      check(h.ctx->current_region == kMid, "当前洞走完并展开");
      h.tick();
      check(!h.ctx->held && is(h.io->last().poses[0], 12.0, 6.0), "出洞后才按暂存目标走");
      ++count;
    }

    // 6) 操作手点到即走；服务器按 1 Hz 重发同一坐标不算新指令。
    {
      Harness h(kOwnLow);
      h.operator_point(4.0, 4.0);
      h.tick();
      check(h.io->calls.size() == 1 && is(h.io->last().poses[0], 4.0, 4.0),
            "操作手坐标直接作为目的地");
      h.tick();
      h.tick();
      check(h.io->calls.size() == 1, "同一坐标重发不下发新目标");
      check(h.ctx->op.active, "操作手任务生效期间由操作手占用");
      h.operator_point(3.0, 3.5);
      h.tick();
      check(h.io->calls.size() == 2 && is(h.io->last().poses[0], 3.0, 3.5), "换点就跟新点");
      ++count;
    }

    // 7) 操作手点同样按同一套判区：跨区要走洞，不是直发坐标。
    {
      Harness h(kOwnLow);
      h.operator_point(12.0, 6.0);  // 中区
      h.tick();
      check(h.io->calls.size() == 1 && is(h.io->last().poses[0], 4.0, 3.0),
            "操作手跨区先去过洞入口");
      h.arrive();
      h.tick();
      check(h.io->folds == std::vector<bool>{true}, "操作手跨区同样折叠");
      h.ctx->in.fold = kFoldFolded;
      h.tick();
      check(h.io->last().through && is(h.io->last().poses[1], 10.0, 5.0), "操作手跨区穿洞");
      h.arrive();
      h.tick();
      h.ctx->in.fold = kFoldUnfolded;
      h.tick();
      h.tick();
      check(is(h.io->last().poses[0], 12.0, 6.0), "出洞后才去操作手点的坐标");
      ++count;
    }

    // 8) 到点后连续脱战满 10 秒交还决策；交还后立刻按决策的最新目标走。
    {
      Harness h(kOwnLow);
      h.operator_point(4.0, 4.0);
      h.tick();
      h.arrive();
      h.tick();  // 导航先记到达
      h.tick();  // 下一 tick 人工任务才记"已到点"
      check(h.ctx->op.arrived, "操作手任务到点");

      h.ctx->in.out_of_combat = true;
      h.run_for(5.0);
      check(h.ctx->op.active, "未满 10 秒不交还");
      h.submit(1);  // 决策在这期间提交了新目标
      h.tick();
      check(h.ctx->goal_pending, "操作手占用期间决策目标只挂起");
      check(h.io->calls.size() == 1, "占用期间不按决策走");
      h.run_for(6.0);
      check(!h.ctx->op.active, "连续脱战满 10 秒交还决策");
      check(!h.ctx->goal_pending && is(h.io->last().poses[0], 3.0, 3.0),
            "交还后立刻执行决策的最新目标");
      ++count;
    }

    // 9) 脱战中断就重新计时（交火一秒也要重头算）。
    {
      Harness h(kOwnLow);
      h.operator_point(4.0, 4.0);
      h.tick();
      h.arrive();
      h.tick();
      h.tick();
      h.ctx->in.out_of_combat = true;
      h.run_for(8.0);
      h.ctx->in.out_of_combat = false;
      h.run_for(1.0);
      h.ctx->in.out_of_combat = true;
      h.run_for(5.0);
      check(h.ctx->op.active, "中间交火会重置计时");
      h.run_for(6.0);
      check(!h.ctx->op.active, "重新累计满 10 秒才交还");
      ++count;
    }

    // 10) 非比赛：取消自己下发的导航并清空目标。
    {
      Harness h(kOwnLow);
      h.submit(1);
      h.tick();
      check(h.io->calls.size() == 1, "比赛进行中正常导航");
      h.ctx->in.match_running = false;
      h.tick();
      check(h.io->cancels >= 1 && !h.ctx->ex.have_target, "非比赛取消导航并清空目标");
      const std::size_t n = h.io->calls.size();
      h.tick();
      h.tick();
      check(h.io->calls.size() == n, "非比赛不会下发新目标");
      ++count;
    }

    // 11) 点表里没有的目标：不接受、不下发。
    {
      Harness h(kOwnLow);
      h.submit(99);
      h.tick();
      check(h.io->calls.empty(), "未知点 ID 不下发导航");
      check(!h.ctx->ex.have_target, "未知点 ID 不建立目标");
      ++count;
    }

    // 操作手接管前的决策仍有效，交还后继续，人工到点不报告决策成功。
    {
      Harness h(kOwnLow); h.submit(1); h.tick();
      h.operator_point(4,4); h.tick(); h.arrive(); h.tick();
      h.ctx->in.out_of_combat=true; h.run_for(10.2);
      check(!h.ctx->op.active && is(h.io->last().poses[0],3,3),"交还后恢复原有效决策");
      check(h.finished==0,"人工到点不替决策成功");
      h.arrive(); h.tick(); h.tick(); check(h.finished==1,"到决策目标才成功"); ++count;
    }
    // 两种控制来源过洞时，人工新点都必须在对侧展开后立即生效。
    for(bool prior_operator : {false,true})
    {
      Harness h(kOwnLow);
      if(prior_operator) h.operator_point(12,6); else h.submit(3);
      h.tick(); h.arrive(); h.tick(); h.ctx->in.fold=kFoldFolded; h.tick();
      const auto n=h.io->calls.size(); h.operator_point(12,7.5); h.tick();
      check(h.io->calls.size()==n && h.ctx->op.pending.has_value(),"洞内只记录人工新点");
      h.arrive(); h.tick(); h.ctx->in.fold=kFoldUnfolded; h.tick(); h.tick();
      check(h.ctx->op.active && !h.ctx->op.pending && is(h.io->last().poses[0],12,7.5),
            "展开后立即执行最新人工点"); ++count;
    }
    // 连续相同 ID 仍按有序段推进，不能沿用上一段成功提前结束。
    {
      Harness h(kOwnLow); h.submit(1,{1,1}); h.tick();
      h.arrive(); h.tick(); h.tick();
      check(h.finished==0 && h.io->calls.size()==2,"第二个相同途经点单独推进");
      h.arrive(); h.tick(); h.tick();
      check(h.finished==0 && h.io->calls.size()==3,"最终点不能被跳过");
      h.arrive(); h.tick(); h.tick(); check(h.finished==1,"所有段到达后成功"); ++count;
    }
    // 决策取消不打断洞内穿越，展开后不继续已取消目标。
    {
      Harness h(kOwnLow); h.submit(3); h.tick(); h.arrive(); h.tick();
      h.ctx->in.fold=kFoldFolded; h.tick(); const auto n=h.io->calls.size();
      h.ctx->decision_active=false; h.ctx->goal_pending=false; h.ctx->held=false; h.tick();
      check(h.io->calls.size()==n && h.ctx->ex.tunnel.active,"取消不打断当前洞");
      h.arrive(); h.tick(); h.ctx->in.fold=kFoldUnfolded; h.tick(); h.tick();
      check(!h.ctx->ex.have_target && h.io->calls.size()==n,"展开后结束已取消任务"); ++count;
    }

    // 折叠和展开始终不确认：超过旧超时长度仍持续发送并等待。
    {
      Harness h(kOwnLow); h.submit(2); h.tick(); h.arrive(); h.tick();
      h.tick(120.0);
      check(h.ctx->ex.tunnel.active && h.finished==0 && h.io->calls.size()==1 &&
            h.io->folds==std::vector<bool>({true,true}),"折叠不确认持续发送");
      h.ctx->in.fold=kFoldFolded; h.tick(); h.arrive(); h.tick(); h.tick(120.0);
      check(h.ctx->ex.tunnel.active && h.finished==0 && h.io->calls.size()==2 &&
            h.io->folds==std::vector<bool>({true,true,false,false}),"展开不确认持续发送"); ++count;
    }
    // 出洞后先前暂存的决策不能覆盖刚到的新决策。
    {
      Harness h(kOwnLow); h.submit(3); h.tick(); h.arrive(); h.tick();
      h.ctx->in.fold=kFoldFolded; h.tick(); h.submit(2); h.tick();
      h.arrive(); h.tick(); h.ctx->in.fold=kFoldUnfolded; h.tick();
      h.submit(4); h.tick();
      check(h.ctx->ex.target_point==4,"出洞时最新决策优先于旧暂存决策"); ++count;
    }

    // 两个洞逐阶段手动反馈，延迟确认、中间态和长时间等待都不能跳过确认。
    {
      Harness h(kOwnLow);
      h.acknowledge_modes = false;
      h.submit(3);
      h.tick();
      for (int tunnel = 0; tunnel < 2; ++tunnel)
      {
        const auto modes = h.io->chassis_modes.size();
        const auto folds = h.io->folds.size();
        const auto calls = h.io->calls.size();
        h.tick();
        check(h.io->chassis_modes.size() == modes, "到入口途中保持ROTOR");
        h.arrive();
        h.tick();
        h.tick(120.0);
        check(h.io->chassis_modes.size() == modes + 2 &&
              h.io->chassis_modes.back() == kChassisFollow, "未确认FOLLOW持续发送");
        check(h.io->folds.size() == folds, "FOLLOW未确认不折叠");
        h.ctx->in.chassis_mode = kChassisFollow;
        h.tick();
        h.ctx->in.fold = kFoldFolding;
        h.tick(120.0);
        check(h.io->chassis_modes.size() == modes + 2, "FOLLOW确认后停止发送");
        check(h.io->folds.size() == folds + 2 && h.io->calls.size() == calls,
              "折叠中持续发送且不穿洞");
        h.ctx->in.fold = kFoldFolded;
        h.tick();
        h.tick();
        check(h.io->folds.size() == folds + 2 && h.io->calls.size() == calls + 1,
              "折叠确认停止发送，穿洞只提交一次");
        h.arrive();
        h.tick();
        h.ctx->in.fold = kFoldUnfolding;
        h.tick(120.0);
        check(h.io->folds.size() == folds + 4 && !h.io->folds.back(), "展开中持续发送");
        check(h.io->chassis_modes.size() == modes + 2, "展开前保持FOLLOW");
        h.ctx->in.fold = kFoldUnfolded;
        h.tick();
        h.tick(120.0);
        check(h.io->folds.size() == folds + 4, "展开确认后停止发送");
        check(h.io->chassis_modes.size() == modes + 4 &&
              h.io->chassis_modes.back() == kChassisRotor && h.ctx->ex.tunnel.active,
              "ROTOR未确认持续发送且不完成洞");
        h.ctx->in.chassis_mode = kChassisRotor;
        h.tick();
        check(!h.ctx->ex.tunnel.active, "ROTOR确认后完成本洞");
        h.tick();
        check(h.io->chassis_modes.size() == modes + 4, "ROTOR确认后停止发送");
      }
      check(h.ctx->current_region == kEnemyLow && !h.io->last().through,
            "两洞完成后继续最终目标");
      check(is(h.io->last().poses[0], 20.0, 5.0), "两洞后目标坐标正确");
      h.arrive();
      h.tick();
      h.tick();
      check(h.finished == 1, "两洞后最终目标到达只完成一次");
      ++count;
    }

    // 首洞锁定；出洞后按新位置重新选择第二洞，而非起点距离。
    {
      Harness h(kOwnLow);
      h.ctx->regions = RegionMap{}; // 合成区域拓扑，区域由完成过洞更新。
      h.add_tunnel("alternative",{12,12},{20,12},{16,12},kMid,kEnemyLow);
      h.actual_pose = Vec2{3,3};
      h.submit(3);h.tick();
      check(h.ctx->ex.tunnel.tunnel==0,"第一洞已选定");
      h.actual_pose = Vec2{16,12};h.tick();
      check(h.ctx->ex.tunnel.tunnel==0,"同一次过洞不随位置变化换洞");
      h.arrive();h.tick();h.ctx->in.fold=kFoldFolded;h.tick();
      h.arrive();h.tick();h.ctx->in.fold=kFoldUnfolded;h.tick();
      check(!h.ctx->ex.tunnel.active && h.ctx->current_region==kMid,"第一洞完整结束");
      h.tick();
      check(h.ctx->ex.tunnel.tunnel==4 && is(h.io->last().poses[0],12,12),
            "第二洞按出洞后的新位置选择alternative");
      ++count;
    }

    // 跨区目标提交时 /odom 短暂无效：保留目标待命，定位恢复后自动进入过洞并完成。
    {
      Harness h(kOwnLow);
      h.ctx->in.pose_valid = false;
      h.submit(2);
      h.tick();
      check(h.ctx->ex.have_target && h.io->calls.empty(), "无定位时不吞目标也不乱发导航");
      h.ctx->in.pose_valid = true;
      h.tick();
      check(h.io->calls.size() == 1 && is(h.io->last().poses[0], 4.0, 3.0),
            "定位恢复后自动继续跨区过洞");
      h.arrive(); h.tick(); h.ctx->in.fold = kFoldFolded; h.tick();
      h.arrive(); h.tick(); h.ctx->in.fold = kFoldUnfolded; h.tick();
      h.tick();
      check(is(h.io->last().poses[0], 12.0, 6.0), "定位恢复后最终到达目标点");
      h.arrive(); h.tick(); h.tick();
      check(h.finished == 1, "定位恢复后的跨区目标正常完成");
      ++count;
    }

    // 操作手释放后且电控坐标归零 (0,0) 后，再次点击相同坐标可正常触发。
    {
      Harness h(kOwnLow);
      h.operator_point(4.0, 4.0);
      h.tick();
      h.arrive(); h.tick(); h.tick();
      h.ctx->in.out_of_combat = true;
      h.run_for(10.5);
      check(!h.ctx->op.active, "连续脱战 10 s 释放操作手任务");
      // 模拟电控将小地图坐标归零 (0,0)
      h.ctx->in.has_operator = false;
      h.tick();
      check(!h.ctx->op.has_last, "收到归零 (0,0) 后清去重记录");
      // 再次点击相同坐标 (4.0, 4.0) 应重新激活
      h.operator_point(4.0, 4.0);
      h.tick();
      check(h.ctx->op.active && is(h.io->last().poses[0], 4.0, 4.0),
            "归零后再次点击同坐标可重新触发");
      ++count;
    }

    std::cout << "PASS: " << count << " navigation-executor cases\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "FAIL after " << count << " cases: " << e.what() << "\n";
    return 1;
  }
}
