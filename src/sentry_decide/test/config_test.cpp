// 配置加载测试：正常加载、偏角超限、id 重复、闸线告警、洞中心/行进线几何
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "sentry_decide/config_loader.hpp"

using namespace sentry_decide;

namespace
{
// topics 段：两张表都写全，用来验证"接线表真的被读进去了"
const char* kTopics = R"YAML(
strategy: 1
start_region: own_low
points:
  - {id: 1, x: 1.0, y: 2.0, region: own_low, zone: home, phases: [outpost]}
topics:
  sim:
    nav_goal: /sim/goal
    referee: /sim/referee
    radar_frame_id: sim_frame
  real:
    nav_goal: /real/goal
    odom: /real/odom
    data_source: /real/source
)YAML";

// topics 段缺 real 子表 → 必须报错（静默忽略会让人以为改生效了）
const char* kTopicsMissingReal = R"YAML(
strategy: 1
start_region: own_low
points:
  - {id: 1, x: 1.0, y: 2.0, region: own_low, zone: home, phases: [outpost]}
topics:
  sim:
    nav_goal: /sim/goal
)YAML";

// topics.sim 里某个键是空串 → 必须报错
const char* kTopicsEmptyValue = R"YAML(
strategy: 1
start_region: own_low
points:
  - {id: 1, x: 1.0, y: 2.0, region: own_low, zone: home, phases: [outpost]}
topics:
  sim:
    nav_goal: ""
)YAML";

void check(bool ok, const char* why)
{
  if (!ok) throw std::runtime_error(why);
}

const char* kGood = R"(
strategy: 1
profile: 2
caps: {has_fold: false, nav_idle_guard: true}
safety: {depth_limit_m: 4.0, gate_clear_m: 0.5}
points:
  - {id: 10, x: 4.8, y: 12.3, region: enemy_high, zone: outpost, phases: [outpost]}
  - {id: 13, x: -1.0, y: 2.0, region: own_low, zone: home}
tunnels:
  - name: t
    corners: [[3.0, 8.6], [4.2, 8.6], [4.2, 9.4], [3.0, 9.4]]
    center: [3.6, 9.0]
    align: [[3.0, 9.0], [4.2, 9.0]]
    connects: [own_high, mid]
)";

// 偏角已废弃（对正交给导航）：30° 不再报错，只是被忽略
const char* kOffsetIgnored = R"(
strategy: 1
tunnels:
  - name: t
    corners: [[0, 0], [0.8, 0], [0.8, 2.0], [0, 2.0]]
    center: [0.4, 1.0]
    align: [[0.4, 0.0], [0.4, 2.0]]
    connects: [own_high, mid]
)";

const char* kDupId = R"(
points:
  - {id: 5, x: 0, y: 0, region: own_low, zone: home}
  - {id: 5, x: 1, y: 1, region: own_low, zone: patrol}
)";

const char* kTransform = R"(
field_to_map: {enabled: true, dx: 10.0, dy: 20.0, dyaw_deg: 90.0}
points:
  - {id: 1, x: 1.0, y: 2.0, region: own_low, zone: home}
)";

const char* kNearGate = R"(
points:
  - {id: 7, x: 3.6, y: 9.0, region: own_high, zone: patrol}
tunnels:
  - name: t
    corners: [[3.0, 8.6], [4.2, 8.6], [4.2, 9.4], [3.0, 9.4]]
    center: [3.6, 9.0]
    align: [[3.0, 9.0], [4.2, 9.0]]
    connects: [own_high, mid]
)";

// 洞中心偏离折叠区几何中点（不对称）是允许的：近高地隧道实况
const char* kAsymCenter = R"(
tunnels:
  - name: near
    corners: [[11.50, 13.08], [15.50, 13.08], [15.50, 13.84], [11.50, 13.84]]
    center: [12.63, 13.46]
    align: [[15.50, 13.46], [11.50, 13.46]]
    connects: [own_high, mid]
)";

// 洞中心偏离行进线 0.3 m：车会撞洞壁，必须报错
const char* kCenterOffLine = R"(
tunnels:
  - name: t
    corners: [[0, 0], [2, 0], [2, 1.0], [0, 1.0]]
    center: [1.0, 0.8]
    align: [[0, 0.5], [2, 0.5]]
    connects: [own_high, mid]
)";

// 洞中心跑到折叠区外
const char* kCenterOutside = R"(
tunnels:
  - name: t
    corners: [[0, 0], [2, 0], [2, 1.0], [0, 1.0]]
    center: [1.0, 2.0]
    align: [[0, 0.5], [2, 0.5]]
    connects: [own_high, mid]
)";

// 行进线与折叠区长轴夹角 45°
const char* kSkewAlign = R"(
tunnels:
  - name: t
    corners: [[0, 0], [2, 0], [2, 0.8], [0, 0.8]]
    center: [1.0, 0.4]
    align: [[0, 0.0], [2, 0.8]]
    connects: [own_high, mid]
)";

// 新写法：对正点自带 region
const char* kRegionForm = R"(
tunnels:
  - name: t
    corners: [[11.50, 13.08], [15.50, 13.08], [15.50, 13.84], [11.50, 13.84]]
    center: [12.63, 13.46]
    align:
      - {p: [15.50, 13.46], region: own_high}
      - {p: [11.50, 13.46], region: mid}
)";

// 同时写 align.region 和 connects → 报错
const char* kBothForms = R"(
tunnels:
  - name: t
    corners: [[11.50, 13.08], [15.50, 13.08], [15.50, 13.84], [11.50, 13.84]]
    center: [12.63, 13.46]
    align:
      - {p: [15.50, 13.46], region: own_high}
      - {p: [11.50, 13.46], region: mid}
    connects: [own_high, mid]
)";

// 制高点已删除：zone: high 必须报错
const char* kBadHigh = R"(
points:
  - {id: 1, x: 1.0, y: 2.0, region: own_low, zone: high}
)";

// 补给区并入 home：zone: supply 必须报错
const char* kBadSupply = R"(
points:
  - {id: 1, x: 1.0, y: 2.0, region: own_low, zone: supply}
)";

// 回防位可用
const char* kDefend = R"(
points:
  - {id: 3, x: 1.0, y: 2.0, region: own_low, zone: defend}
)";

// 骚扰位可用
const char* kHarass = R"(
points:
  - {id: 2, x: 1.0, y: 2.0, region: own_low, zone: harass}
)";

void write_file(const std::string& path, const char* content)
{
  std::ofstream ofs(path);
  ofs << content;
}
}  // namespace

int main()
{
  int count = 0;
  try
  {
    const std::string path = "/tmp/sentry_decide_cfg_test.yaml";

    {
      write_file(path, kGood);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok, "good config should load");
      check(cfg.points.size() == 2, "points count");
      check(cfg.tunnels.size() == 1, "tunnels count");
      check(cfg.points[0].region == kEnemyHigh, "region parsed");
      check(cfg.points[0].zone == kZoneOutpost, "zone parsed");
      check(cfg.tunnels[0].align_region[0] == kOwnHigh && cfg.tunnels[0].align_region[1] == kMid,
            "connects parsed");
      ++count;
    }

    {
      write_file(path, kOffsetIgnored);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok, "offset is deprecated and must not fail loading");
      ++count;
    }

    {
      write_file(path, kDupId);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(!r.ok, "duplicate id must fail");
      ++count;
    }

    {
      write_file(path, kNearGate);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok, "near-gate config still loads");
      check(!r.warnings.empty(), "near-gate should warn");
      ++count;
    }

    // 5) 场地系 → 地图系变换：点 (1,2) 旋转 90° → (-2,1)，再平移 (10,20) → (8,21)
    {
      write_file(path, kTransform);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok, "transform config loads");
      check(cfg.points.size() == 1, "transform points count");
      check(std::fabs(cfg.points[0].pos.x - 8.0) < 1e-6, "transform x");
      check(std::fabs(cfg.points[0].pos.y - 21.0) < 1e-6, "transform y");
      ++count;
    }

    // 6) 洞中心不对称（不在矩形正中）允许通过
    {
      write_file(path, kAsymCenter);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok, "asymmetric hole center must load");
      check(std::fabs(cfg.tunnels[0].center.x - 12.63) < 1e-9, "center x kept");
      ++count;
    }

    // 7) 洞中心偏离行进线 0.3 m → 报错
    {
      write_file(path, kCenterOffLine);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(!r.ok, "center off the travel line must fail");
      check(r.error.find("偏离行进线") != std::string::npos, "error mentions travel line");
      ++count;
    }

    // 8) 洞中心在折叠区外 → 报错
    {
      write_file(path, kCenterOutside);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(!r.ok, "center outside polygon must fail");
      ++count;
    }

    // 9) 行进线斜穿折叠区 45° → 报错
    {
      write_file(path, kSkewAlign);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(!r.ok, "skew align must fail");
      check(r.error.find("夹角") != std::string::npos, "error mentions angle");
      ++count;
    }

    // 11) 新写法（对正点自带 region）
    {
      write_file(path, kRegionForm);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok, "align.region form loads");
      check(cfg.tunnels[0].align_region[0] == kOwnHigh, "align_region[0]");
      check(cfg.tunnels[0].align_region[1] == kMid, "align_region[1]");
      ++count;
    }

    // 12) align.region 与 connects 同时出现 → 报错
    {
      write_file(path, kBothForms);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(!r.ok, "both forms must fail");
      ++count;
    }

    // 13) zone: high 已删除 → 报错；zone: harass 可用
    {
      write_file(path, kBadHigh);
      Config cfg;
      check(!load_config(path, cfg).ok, "zone high must fail");

      write_file(path, kBadSupply);
      Config cfg_s;
      check(!load_config(path, cfg_s).ok, "zone supply must fail (merged into home)");

      write_file(path, kDefend);
      Config cfg_d;
      const LoadResult rd = load_config(path, cfg_d);
      check(rd.ok, "zone defend loads");
      check(cfg_d.points[0].zone == kZoneDefend, "zone defend parsed");

      write_file(path, kHarass);
      Config cfg2;
      const LoadResult r = load_config(path, cfg2);
      check(r.ok, "zone harass loads");
      check(cfg2.points[0].zone == kZoneHarass, "zone harass parsed");
      ++count;
    }

    // 14) topics 接线表：写了的覆盖，没写的保持默认
    {
      write_file(path, kTopics);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok, "topics section loads");
      check(cfg.topics_sim.nav_goal == "/sim/goal", "sim.nav_goal overridden");
      check(cfg.topics_sim.referee == "/sim/referee", "sim.referee overridden");
      check(cfg.topics_sim.radar_frame_id == "sim_frame", "sim.radar_frame_id overridden");
      check(cfg.topics_sim.odom == default_topic_map().odom, "sim.odom keeps default");
      check(cfg.topics_real.nav_goal == "/real/goal", "real.nav_goal overridden");
      check(cfg.topics_real.odom == "/real/odom", "real.odom overridden");
      check(cfg.topics_real.data_source == "/real/source", "real.data_source overridden");
      check(cfg.topics_real.referee == default_topic_map().referee, "real.referee keeps default");
      // 两张表互不干扰：sim 改过的键不能影响 real
      check(cfg.topics_real.nav_goal != cfg.topics_sim.nav_goal, "sim/real are independent");
      ++count;
    }

    // 15) topics 段格式错误必须报错，不能被静默忽略
    {
      write_file(path, kTopicsMissingReal);
      Config cfg;
      check(!load_config(path, cfg).ok, "topics without real must fail");

      write_file(path, kTopicsEmptyValue);
      Config cfg2;
      check(!load_config(path, cfg2).ok, "empty topic name must fail");
      ++count;
    }

    std::remove(path.c_str());
    std::cout << "PASS: " << count << " config cases\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "FAIL after " << count << " cases: " << e.what() << "\n";
    return 1;
  }
}
