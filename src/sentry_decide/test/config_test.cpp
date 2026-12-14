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
    aim_cmd: /sim/attack
    aim_targets: /sim/aim_targets
  real:
    aim_cmd: /real/attack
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
    aim_cmd: /sim/attack
)YAML";

// topics.sim 里某个键是空串 → 必须报错
const char* kTopicsEmptyValue = R"YAML(
strategy: 1
start_region: own_low
points:
  - {id: 1, x: 1.0, y: 2.0, region: own_low, zone: home, phases: [outpost]}
topics:
  sim:
    aim_cmd: ""
)YAML";

void check(bool ok, const char* why)
{
  if (!ok) throw std::runtime_error(why);
}

const char* kGood = R"(
strategy: 1
profile: 2
caps: {has_fold: false}
safety: {gate_clear_m: 0.5}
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
      check(!cfg.fixed_opening_enabled, "fixed_opening_enabled defaults to false");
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
      check(cfg.topics_sim.aim_cmd == "/sim/attack", "sim.aim_cmd overridden");
      check(cfg.topics_sim.aim_targets == "/sim/aim_targets", "sim.aim_targets overridden");
      check(cfg.topics_sim.odom == default_topic_map().odom, "sim.odom keeps default");
      check(cfg.topics_real.aim_cmd == "/real/attack", "real.aim_cmd overridden");
      check(cfg.topics_real.odom == "/real/odom", "real.odom overridden");
      check(cfg.topics_real.data_source == "/real/source", "real.data_source overridden");
      check(cfg.topics_real.aim_targets == default_topic_map().aim_targets, "real.aim_targets keeps default");
      // 两张表互不干扰：sim 改过的键不能影响 real
      check(cfg.topics_real.aim_cmd != cfg.topics_sim.aim_cmd, "sim/real are independent");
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

    // 16) 新增 5 个 safety 阈值、combat_spin、scale > 0 与 default_topic_map().odom 校验
    {
      check(default_topic_map().odom == "/sentry_pose", "default odom topic unified to /sentry_pose");
      const char* kFullSafetySpin = R"YAML(
strategy: 1
start_region: own_low
fixed_opening_enabled: true
safety:
  rule_ammo_home_min: 45
  rule_ammo_resume_min: 180
  rl_reject_limit: 12
  rl_cooldown_s: 6.5
  rl_recover_samples: 4
combat_spin:
  enabled: true
  under_fire_hold_s: 2.5
  move_scale: 0.65
enemy_supply_zone: [24.0, 28.0, 12.0, 15.0]
)YAML";
      write_file(path, kFullSafetySpin);
      Config cfg;
      const LoadResult r = load_config(path, cfg);
      check(r.ok && cfg.fixed_opening_enabled, "fixed_opening_enabled true parsed");
      check(r.ok && cfg.rule_ammo_home_min == 45 && cfg.rule_ammo_resume_min == 180 &&
                cfg.rl_reject_limit == 12 && std::abs(cfg.rl_cooldown_s - 6.5) < 1e-9 &&
                cfg.rl_recover_samples == 4,
            "all 5 previously missing safety keys parsed");
      check(cfg.combat_spin.enabled && std::abs(cfg.combat_spin.under_fire_hold_s - 2.5) < 1e-9 &&
                std::abs(cfg.combat_spin.move_scale - 0.65) < 1e-9,
            "combat_spin parsed");
      check(std::abs(cfg.enemy_supply_zone.x_min - 24.0) < 1e-9, "enemy_supply_zone parsed");

      write_file(path, "fixed_opening_enabled: false\n");
      Config cfg_off;
      check(load_config(path, cfg_off).ok && !cfg_off.fixed_opening_enabled,
            "fixed_opening_enabled false parsed");

      write_file(path, "fixed_opening_enabled: maybe\n");
      Config bad_opening_flag;
      check(!load_config(path, bad_opening_flag).ok, "non-boolean fixed_opening_enabled rejected");

      write_file(path, "nav_to_field: {enabled: true, scale: 0.0}\n");
      Config bad_scale;
      check(!load_config(path, bad_scale).ok, "scale <= 0 rejected");

      write_file(path, "track_estimator: {coasting_max_s: 2.0, memory_max_s: 1.0}\n");
      Config bad_te;
      check(!load_config(path, bad_te).ok, "track_estimator memory_max_s < coasting_max_s rejected");

      write_file(path, "enemy_supply_zone: [28.0, 24.0, 12.0, 15.0]\n");
      Config bad_zone;
      check(!load_config(path, bad_zone).ok, "inverted enemy_supply_zone rejected");

      write_file(path, "combat_spin: {engaged_base_rad_s: 2.0, engaged_amp_rad_s: 3.0}\n");
      Config bad_spin;
      check(!load_config(path, bad_spin).ok, "combat_spin amp > base rejected");

      write_file(path, "track_estimator: {coasting_max_s: 2.0, memory_max_s: 20.0}\n");
      Config good_te;
      check(load_config(path, good_te).ok && std::abs(good_te.track_estimator.coasting_max_s - 2.0) < 1e-9,
            "valid track_estimator section parsed");
      ++count;
    }

    // 17) 隧道 name 不能为空或重复
    {
      const char* kEmptyTunnelName = R"YAML(
tunnels:
  - name: ""
    corners: [[3.0, 8.6], [4.2, 8.6], [4.2, 9.4], [3.0, 9.4]]
    center: [3.6, 9.0]
    align: [[3.0, 9.0], [4.2, 9.0]]
    connects: [own_high, mid]
)YAML";
      write_file(path, kEmptyTunnelName);
      Config bad_empty_name;
      check(!load_config(path, bad_empty_name).ok, "empty tunnel name rejected");

      const char* kDupTunnelName = R"YAML(
tunnels:
  - name: dup_tunnel
    corners: [[3.0, 8.6], [4.2, 8.6], [4.2, 9.4], [3.0, 9.4]]
    center: [3.6, 9.0]
    align: [[3.0, 9.0], [4.2, 9.0]]
    connects: [own_high, mid]
  - name: dup_tunnel
    corners: [[5.0, 8.6], [6.2, 8.6], [6.2, 9.4], [5.0, 9.4]]
    center: [5.6, 9.0]
    align: [[5.0, 9.0], [6.2, 9.0]]
    connects: [own_low, mid]
)YAML";
      write_file(path, kDupTunnelName);
      Config bad_dup_name;
      check(!load_config(path, bad_dup_name).ok, "duplicate tunnel name rejected");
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
