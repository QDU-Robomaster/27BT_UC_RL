// NavDegradeGuard 纯 C++ 离线单元测（与 BBT 同构）。
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "sentry_decide/nav_degrade_guard.hpp"

using namespace sentry_decide;

namespace
{
void check(bool ok, const char* msg)
{
  if (!ok) throw std::runtime_error(msg);
}

NavHealthInput base_input(double t)
{
  NavHealthInput in;
  in.now_sec = t;
  in.match_running = true;
  in.nav_phase = 1;
  in.has_active_goal = true;
  in.active_target_id = 10;
  in.active_target_reached = false;
  in.has_pose = true;
  in.pose_x = 1.0;
  in.pose_y = 1.0;
  in.pose_age_sec = 0.05;
  in.nav_ready = true;
  return in;
}
}  // namespace

int main()
{
  NavDegradeConfig cfg;  // 使用默认参数：stall=10s, progress=0.25m, stale=2s, alt=2, recover=0.35m

  // 1) 正常持续移动 -> 始终 Normal
  {
    NavDegradeGuard g;
    for (int i = 0; i < 40; ++i)
    {
      auto in = base_input(i * 1.0);
      in.pose_x = 1.0 + i * 0.3;
      auto out = g.update(in, cfg);
      check(out.mode == NavDegradeMode::Normal, "正常移动应保持 Normal");
      check(!out.request_alt_target && !out.freeze_target && !out.allow_emergency_remote_heal,
            "正常移动不应触发降级标志");
    }
  }

  // 2) 过洞 (phase==2)、操作手 (phase==3)、已到达停留 60s -> 不降级
  {
    NavDegradeGuard g;
    g.update(base_input(0.0), cfg);
    for (uint8_t phase : {uint8_t{2}, uint8_t{3}})
    {
      auto in = base_input(60.0);
      in.nav_phase = phase;
      auto out = g.update(in, cfg);
      check(out.mode == NavDegradeMode::Normal, "过洞或操作手阶段不应误进降级");
    }
    auto reached = base_input(60.0);
    reached.active_target_reached = true;
    check(g.update(reached, cfg).mode == NavDegradeMode::Normal, "已到达停留不应误进降级");
  }

  // 3) nav_ready==true 静止 -> 试换 2 次同区点 -> 第 3 个窗口进 DegradedTurret
  {
    NavDegradeGuard g;
    g.update(base_input(0.0), cfg);
    auto o1 = g.update(base_input(10.0), cfg);
    check(o1.mode == NavDegradeMode::StalledTryAlt && o1.request_alt_target && o1.alt_attempts_used == 1,
          "首次停滞满 10s 应触发第 1 次 alt 试换");
    auto o1b = g.update(base_input(15.0), cfg);
    check(o1b.mode == NavDegradeMode::StalledTryAlt && !o1b.request_alt_target,
          "窗口期内不应重复触发 request_alt_target");
    auto o2 = g.update(base_input(20.0), cfg);
    check(o2.mode == NavDegradeMode::StalledTryAlt && o2.request_alt_target && o2.alt_attempts_used == 2,
          "第 2 次停滞满 10s 应触发第 2 次 alt 试换");
    auto o3 = g.update(base_input(30.0), cfg);
    check(o3.mode == NavDegradeMode::DegradedTurret && o3.freeze_target &&
              o3.forbid_move_posture && o3.allow_emergency_remote_heal,
          "试满 2 次仍不动应进 DegradedTurret");
  }

  // 4) nav_ready==false 静止 10s -> 直接进 DegradedTurret
  {
    NavDegradeGuard g;
    auto in = base_input(0.0);
    in.nav_ready = false;
    g.update(in, cfg);
    in.now_sec = 10.0;
    auto out = g.update(in, cfg);
    check(out.mode == NavDegradeMode::DegradedTurret, "nav_ready==false 停滞后应直进 DegradedTurret");
  }

  // 5) 位姿停更持续 10s -> 直接进 DegradedTurret
  {
    NavDegradeGuard g;
    auto in = base_input(0.0);
    in.pose_age_sec = 3.0;
    g.update(in, cfg);
    in.now_sec = 10.0;
    auto out = g.update(in, cfg);
    check(out.mode == NavDegradeMode::DegradedTurret, "位姿停更满 10s 应直进 DegradedTurret");
  }

  // 6) DegradedTurret 下真实位移 >= 0.35m -> 自动恢复 Normal
  {
    NavDegradeGuard g;
    auto in = base_input(0.0);
    in.nav_ready = false;
    g.update(in, cfg);
    in.now_sec = 10.0;
    check(g.update(in, cfg).mode == NavDegradeMode::DegradedTurret, "进入降级");
    in.now_sec = 11.0;
    in.pose_x = 1.20;
    check(g.update(in, cfg).mode == NavDegradeMode::DegradedTurret, "小抖动不应恢复");
    in.now_sec = 12.0;
    in.pose_x = 1.40;
    auto rec = g.update(in, cfg);
    check(rec.mode == NavDegradeMode::Normal && !rec.freeze_target && !rec.allow_emergency_remote_heal,
          "真实位移达标应恢复 Normal");
  }

  // 7) 降级态下过洞冻结时禁止紧急远程买血
  {
    NavDegradeGuard g;
    auto in = base_input(0.0);
    in.nav_ready = false;
    g.update(in, cfg);
    in.now_sec = 10.0;
    check(g.update(in, cfg).mode == NavDegradeMode::DegradedTurret, "进入降级");
    in.nav_phase = 2;
    auto tun = g.update(in, cfg);
    check(!tun.allow_emergency_remote_heal, "过洞期间禁止触发紧急远程买血");
  }

  // 8) B 进程死在 phase==0（nav_status_stale==true）且仍有活动目标 -> 直进 DegradedTurret
  {
    NavDegradeGuard g;
    auto in = base_input(0.0);
    in.nav_phase = 0;
    in.nav_status_stale = true;
    g.update(in, cfg);
    in.now_sec = 10.0;
    check(g.update(in, cfg).mode == NavDegradeMode::DegradedTurret,
          "phase==0 且 nav_status_stale 停滞 10s 应直进 DegradedTurret");
  }

  // 9) notify_alt_unavailable() 立即切入 DegradedTurret（不再空等剩余窗口）
  {
    NavDegradeGuard g;
    g.update(base_input(0.0), cfg);
    auto o1 = g.update(base_input(10.0), cfg);
    check(o1.mode == NavDegradeMode::StalledTryAlt && o1.request_alt_target, "进入 alt 探测");
    g.notify_alt_unavailable();
    check(g.mode() == NavDegradeMode::DegradedTurret, "无备选点应立即切入 DegradedTurret");
  }

  // 9b) StalledTryAlt 下到达备选点或进入 phase==0 -> 必须复位回 Normal（防止永久锁目标）
  {
    NavDegradeGuard g;
    g.update(base_input(0.0), cfg);
    auto o1 = g.update(base_input(10.0), cfg);
    check(o1.mode == NavDegradeMode::StalledTryAlt && o1.request_alt_target, "进入 StalledTryAlt");
    auto reached = base_input(11.0);
    reached.active_target_reached = true;
    auto o2 = g.update(reached, cfg);
    check(o2.mode == NavDegradeMode::Normal && o2.alt_attempts_used == 0,
          "StalledTryAlt 到达备选点后必须复位 Normal");

    g.update(base_input(20.0), cfg);
    auto o3 = g.update(base_input(30.0), cfg);
    check(o3.mode == NavDegradeMode::StalledTryAlt, "再次进入 StalledTryAlt");
    auto idle = base_input(31.0);
    idle.nav_phase = 0;
    auto o4 = g.update(idle, cfg);
    check(o4.mode == NavDegradeMode::Normal && o4.alt_attempts_used == 0,
          "StalledTryAlt 回到 phase==0 后必须复位 Normal");
  }

  // 9c) DegradedTurret 下定位恢复且目标已到达（位移为 0）-> 必须恢复 Normal（防止永久锁死）
  {
    NavDegradeGuard g;
    auto in = base_input(0.0);
    in.pose_age_sec = 3.0;
    g.update(in, cfg);
    in.now_sec = 10.0;
    check(g.update(in, cfg).mode == NavDegradeMode::DegradedTurret, "位姿停更满 10s 进入 DegradedTurret");
    in.now_sec = 11.0;
    in.pose_age_sec = 0.05;
    in.active_target_reached = true;
    auto rec = g.update(in, cfg);
    check(rec.mode == NavDegradeMode::Normal && !rec.freeze_target && !rec.allow_emergency_remote_heal,
          "DegradedTurret 下定位恢复且目标已到达必须复位 Normal");
  }

  // 10) 远程回血价格公式与降级姿态禁止 MOVE
  check(remote_heal_cost_gold(420.0) == 50, "开局买血 50 金币");
  check(remote_heal_cost_gold(360.0) == 70, "60 秒后买血 70 金币");
  check(remote_heal_cost_gold(0.0) == 190, "比赛末买血 190 金币");
  check(degraded_posture_code(true, false, true) == 2, "低血应为 DEFENCE");
  check(degraded_posture_code(false, true, true) == 2, "受击应为 DEFENCE");
  check(degraded_posture_code(false, false, true) == 1, "交战且血健康应为 ATTACK");
  check(degraded_posture_code(false, false, false) == 2, "脱战应为 DEFENCE（禁 MOVE）");

  std::cout << "PASS: 27BT_UC NavDegradeGuard tests\n";
  return 0;
}
