// B 的纯逻辑回归：判区与点表一致、蓝方换名、洞对正点绑定、操作手任务规则。
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <algorithm>
#include <limits>

#include "sentry_decide/config_loader.hpp"
#include "sentry_decide/core.hpp"
#include "sentry_decide/navigation_core.hpp"

using namespace sentry_decide;
using namespace sentry_decide::nav;

namespace
{
int count = 0;
void check(bool ok, const std::string& what)
{
  if (!ok) throw std::runtime_error(what);
  ++count;
}
}  // namespace

int main()
{
  try
  {
    const std::string dir = SENTRY_CONFIG_DIR;
    Config cfg;
    const LoadResult lr = load_config(dir + "/decision.yaml", cfg);
    check(lr.ok, "decision.yaml 加载: " + lr.error);
    check(cfg.points.size() == 45, "点表应为 45 个，实际 " + std::to_string(cfg.points.size()));
    check(cfg.tunnels.size() == 6, "洞表应为 6 条");
    check(!cfg.geometry_dir.empty(), "geometry_dir 应被记录");

    RegionMap map;
    std::string err;
    check(map.load(cfg.geometry_dir + "/rmuc2027-region-partition.yaml", err), "区域划分加载: " + err);

    // 1) 45 个点位判区与点表 region 逐点一致（己方为红：真实坐标即模板坐标）。
    for (const auto& p : cfg.points)
      check(map.classify(p.pos, 1) == p.region, "点 " + std::to_string(p.id) + " 判区与点表不一致");

    // 2) 蓝方：点表坐标绕场心旋转后，名称语义不变。
    for (const auto& p : cfg.points)
    {
      const Vec2 rotated{28.0 - p.pos.x, 15.0 - p.pos.y};
      check(map.classify(rotated, 2) == p.region, "蓝方点 " + std::to_string(p.id) + " 名称语义改变");
    }

    // 3) 洞的对正点落在它绑定的区域里（红蓝都验）。
    for (const auto& t : cfg.tunnels)
      for (int k = 0; k < 2; ++k)
      {
        check(map.classify(t.align[k], 1) == t.align_region[k], "红方洞 " + t.name + " 对正点区域不符");
        const Vec2 r{28.0 - t.align[k].x, 15.0 - t.align[k].y};
        check(map.classify(r, 2) == t.align_region[k], "蓝方洞 " + t.name + " 对正点区域不符");
      }

    // 4) 洞中心判区会翻面：own_road 洞中心属于 mid，入口侧属于 own_low。
    //    这是 B 必须在穿越期冻结区域的原因。
    check(map.classify(Vec2{9.32, 2.15}, 1) == kMid, "own_road 洞中心应属 mid");
    check(map.classify(Vec2{9.32, 3.2}, 1) == kOwnLow, "own_road 入口侧应属 own_low");

    // 5) 区域路由：own_low→own_high 与 enemy_low→enemy_high 必经 mid，各两洞。
    {
      const auto a = route_tunnels(cfg, kOwnLow, kOwnHigh);
      check(a.size() == 2, "own_low→own_high 应经两洞");
      check(cfg.tunnels[a[0]].align_region[0] == kMid || cfg.tunnels[a[0]].align_region[1] == kMid,
            "第一洞应连到 mid");
      const auto b = route_tunnels(cfg, kEnemyLow, kEnemyHigh);
      check(b.size() == 2, "enemy_low→enemy_high 应经两洞");
      check(route_tunnels(cfg, kOwnLow, kMid).size() == 1, "own_low→mid 应一洞");
      check(route_tunnels(cfg, kMid, kMid).empty(), "同区无需过洞");
    }

    // 6) 操作手：有效性与去重。
    {
      auto name = [](const Config& config, int id) {
        return id < 0 ? std::string{} : config.tunnels.at(id).name;
      };
      check(name(cfg, select_next_tunnel(cfg, kOwnLow, kOwnHigh, {10.70,12.86})) ==
            "own_near_tunnel", "136点出发应走近洞");
      check(name(cfg, select_next_tunnel(cfg, kOwnLow, kOwnHigh, {9.32,3.5})) ==
            "own_road_tunnel", "公路洞附近应走公路洞");
      Config reversed = cfg;
      std::reverse(reversed.tunnels.begin(), reversed.tunnels.end());
      check(name(reversed, select_next_tunnel(reversed,kOwnLow,kOwnHigh,{10.70,12.86})) ==
            "own_near_tunnel", "非等距结果不依赖洞表顺序");
      check(select_next_tunnel(cfg,kMid,kMid,{0,0}) == -1, "同区不选洞");
      check(select_next_tunnel(cfg,kOwnLow,kOwnHigh,
            {std::numeric_limits<double>::quiet_NaN(),0}) == -1, "拒绝无效定位");
      // 从mid继续到enemy_low时，两洞均为一步；使用出第一洞后的新位置。
      check(name(cfg,select_next_tunnel(cfg,kMid,kEnemyLow,{15.5,13.46})) ==
            "enemy_road_tunnel", "第二洞使用当前位置选公路洞");
      check(name(cfg,select_next_tunnel(cfg,kMid,kEnemyLow,{12.5,1.54})) ==
            "enemy_near_tunnel", "第二洞随当前位置选择近洞");
      // 最近的own_near会退回own_low，不能代替唯一通向own_high的最短洞。
      check(name(cfg,select_next_tunnel(cfg,kMid,kOwnHigh,{12.63,13.46})) ==
            "own_far_tunnel", "排除不推进最少洞数路线的最近洞");
      Config centers = cfg;
      for (auto& t : centers.tunnels) {
        if (t.name == "own_near_tunnel") t.center = {0,0};
        if (t.name == "own_road_tunnel") t.center = {100,100};
      }
      check(name(centers,select_next_tunnel(centers,kOwnLow,kMid,{9.32,3.5})) ==
            "own_near_tunnel", "按中心而非入口距离选择");
    }

    {
      OperatorState st;
      check(!operator_is_new(st, false, 5.0, 5.0), "裁判不可用不算指令");
      check(!st.has_last, "无效输入不改写去重记录");
      check(operator_is_new(st, true, 5.0, 6.0), "首个有效坐标应为新指令");
      check(!operator_is_new(st, true, 5.0, 6.0), "相同坐标是 1 Hz 重发");
      check(operator_is_new(st, true, 7.0, 6.0), "不同坐标是新指令");
      check(operator_is_new(st, true, 0.0, 3.0), "只有一个分量为 0 仍有效");
      check(operator_is_new(st, true, 0.0, 0.0), "A确认存在的目标可位于决策原点");
    }

    // 7) 操作手：释放只清任务不清坐标，随后重发的同一点不会再建任务；10 秒脱战规则。
    {
      OperatorState st;
      check(operator_is_new(st, true, 5.0, 6.0), "新指令");
      operator_assign(st, Vec2{5.0, 6.0});
      operator_observe(st, true, 1.0);
      check(st.calm_since_s < 0.0, "未到点不计脱战");
      st.arrived = true;
      operator_observe(st, true, 2.0);
      check(!operator_clear_due(st, 11.9), "不足 10 秒不释放");
      operator_observe(st, true, 5.0);
      check(st.calm_since_s == 2.0, "连续脱战保持起点");
      operator_observe(st, false, 6.0);
      check(st.calm_since_s < 0.0, "中途交战清零");
      operator_observe(st, true, 7.0);
      check(!operator_clear_due(st, 16.9), "重新计时后不足 10 秒");
      check(operator_clear_due(st, 17.0), "连续脱战满 10 秒应释放");
      operator_release(st);
      check(!st.active, "释放后无人工任务");
      check(!operator_is_new(st, true, 5.0, 6.0), "释放后重发同一点不是新点击");
      check(operator_is_new(st, true, 8.0, 8.0), "不同坐标仍是新点击");
      operator_assign(st, Vec2{8.0, 8.0});
      st.arrived = true;
      st.calm_since_s = 3.0;
      operator_assign(st, Vec2{9.0, 9.0});
      check(!st.arrived && st.calm_since_s < 0.0, "新坐标清零到达与脱战计时");
    }

    std::cout << "PASS: " << count << " navigation core checks\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "FAIL after " << count << " checks: " << e.what() << "\n";
    return 1;
  }
}
