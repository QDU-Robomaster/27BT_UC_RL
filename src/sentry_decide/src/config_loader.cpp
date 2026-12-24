// 配置加载实现（yaml-cpp，不依赖 ROS）
// 在加载期做一遍配置校验、最后把场地系坐标变换到导航地图系。
// 全是纯逻辑：不发话题、不碰 ROS、不持有运行期状态。
#include "sentry_decide/config_loader.hpp"

// yaml-cpp：第三方 yaml 解析库，只在本文件用到。
#include <yaml-cpp/yaml.h>

// cmath：hypot / fabs / acos / min，用于距离与夹角计算。
#include <cmath>
// set：用来查点位 id 是否重复。
#include <set>
// sstream：拼"隧道 xxx 偏离行进线 0.23 m"这类带数字的报错文本。
#include <sstream>

// core.hpp：apply_frame_transform（坐标变换）、dist_to_polygon（点到四边形距离）、
// dist_to_segment（点到线段距离）等纯几何工具。
#include "sentry_decide/core.hpp"

#include <filesystem>

namespace sentry_decide
{
// 匿名命名空间：下面这些都是本文件内部用的 yaml 读取小工具，不对外导出。
namespace
{

// 读一个二维点：[x, y] → Vec2。
// 参数 n — yaml 节点，必须是长度正好 2 的 sequence（例：pos: [3.5, 12.0]），单位 m。
// 参数 out — 输出点，只有成功才写；x / y 单位 m（场地系还是地图系看调用时机）。
// 返回值 — true = 读到合法点；false = 节点空 / 不是 sequence / 长度不是 2。
// 副作用 — 成功时改写 out；失败时 out 内容不动。
bool read_vec2(const YAML::Node& n, Vec2& out)  // n: [x, y] 节点; out: 读出的点(m)
{
  if (!n || !n.IsSequence() || n.size() != 2) return false;  // 格式不对直接拒绝
  out.x = n[0].as<double>();
  out.y = n[1].as<double>();
  return true;
}

// 判断一个字符串是不是"还没填"的占位符。
// 参数 v — yaml 里读出来的原始字符串（一般来自 region 之类的字段）。
// 返回值 — true = 占位符（TO_FILL / UNSET / TBD / "-1" / 空串），调用方按"未指定"处理。
// 副作用 — 无。
bool is_unassigned(const std::string& v)  // v: 待判断的原始字符串
{
  return v == "TO_FILL" || v == "UNSET" || v == "TBD" || v == "-1" || v.empty();
}

// 读区域名：把 yaml 里的区域字符串解析成 Region 枚举下标（0..4）。
// 参数 n — yaml 节点，必须是标量字符串（如 own_high / mid）；
//          值是 TO_FILL / UNSET / TBD / -1 / 空串时按"未指定"处理，out 写 -1。
// 参数 out — 输出区域下标：0=own_low 1=own_high 2=mid 3=enemy_low 4=enemy_high，-1=未填。
// 返回值 — true = 解析成功（含"未指定"的情况）；false = 节点不是合法标量，或区域名不认识。
// 副作用 — 成功时改写 out。
//
// 允许 TO_FILL：表示"区域由我来定，还没填"，加载后该点/该隧道不进掩码
bool read_region(const YAML::Node& n, int& out)  // n: 标量节点; out: 输出 Region 下标
{
  if (!n) return false;
  if (!n.IsScalar()) return false;
  const std::string v = n.as<std::string>();
  if (is_unassigned(v))
  {
    out = -1;  // -1 = 未填，后面校验只会给 warning，不会拦加载
    return true;
  }
  return region_from_name(v, out);
}

// 读 zone 名：把 yaml 里的语义分类字符串解析成 Zone 枚举下标（0..6）。
// 参数 n — yaml 节点，必须是标量字符串（如 patrol / outpost / defend）。
// 参数 out — 输出 Zone 下标：0=home 1=patrol 2=outpost 3=hole 4=defend 5=harass 6=retake。
// 返回值 — true = 名字认识；false = 节点空 / 不是标量 / 名字不认识。
// 副作用 — 成功时改写 out。
bool read_zone(const YAML::Node& n, int& out)  // n: 标量节点; out: 输出 Zone 下标
{
  if (!n || !n.IsScalar()) return false;
  return zone_from_name(n.as<std::string>(), out);
}

// 读"适用阶段"集合：把 ["outpost", "late"] 这样的名字列表折成一个 bit 位掩码。
// 参数 n — yaml 节点，期望是阶段名 sequence；节点空或不是 sequence 时按"全部阶段"处理。
// 返回值 — 位掩码 bit(Phase)：bit0 保留不用，bit1=前哨阶段、bit2=前哨之后、bit3=终局。
//          一个阶段都没解析出来（或输入不合法）时返回 0xF，即"所有阶段都适用"。
// 副作用 — 无（只读节点，不改外部状态）。
uint32_t read_phases(const YAML::Node& n)  // n: 阶段名 sequence
{
  uint32_t mask = 0;
  if (!n || !n.IsSequence()) return 0xFu;  // 没写 phases = 全阶段可用
  for (const auto& item : n)
  {
    int p = 0;
    // 阶段名不认识就跳过，不报错；全都不认识时最后会退化成 0xF
    if (phase_from_name(item.as<std::string>(), p)) mask |= (1u << p);
  }
  return mask == 0 ? 0xFu : mask;
}

// 读能力开关（caps）：换队伍 / 换底层实现时，只需要改 yaml 的这一节。
// 参数 caps — yaml 的 caps 节点；为空则整段跳过，c 保持结构体默认值。
// 参数 c — 输出 Capabilities，逐 key 覆盖，缺省的 key 不动（保留默认值）。
// 返回值 — 无。
// 副作用 — 原地修改 c；一个 key 都没命中就等价于什么都没做。
void parse_caps(const YAML::Node& caps, Capabilities& c)  // caps: yaml 节点; c: 输出
{
  if (!caps) return;
  // key 存在才覆盖，不存在就保留默认值（避免漏写一个 key 就把能力关掉）
  auto getb = [&](const char* k, bool& v) {
    if (caps[k]) v = caps[k].as<bool>();
  };
  getb("has_fold", c.has_fold);                    // 折叠指令是否存在（过洞五段流程要用）
}

// 读安全 / 补给 / 时间相关的数值阈值（yaml 的 safety 节）。
// 参数 s — yaml 的 safety 节点；为空则整段跳过，c 保持默认值。
// 参数 c — 输出 Config，逐 key 覆盖，缺省的 key 不动（保留默认值）。
// 返回值 — 无。
// 副作用 — 原地修改 c 中对应的字段；这里只做读取，不做任何范围校验（校验在后面统一做）。
void parse_safety(const YAML::Node& s, Config& c)  // s: yaml 节点; c: 输出
{
  if (!s) return;
  // 同 parse_caps：key 存在才覆盖，避免漏写一个 key 把默认阈值清成 0
  auto getd = [&](const char* k, double& v) {
    if (s[k]) v = s[k].as<double>();
  };
  auto geti = [&](const char* k, int& v) {
    if (s[k]) v = s[k].as<int>();
  };
  getd("gate_clear_m", c.gate_clear_m);            // 打人位到闸线的最小距离（m，默认 0.5）
  getd("hp_home_ratio", c.hp_home_ratio);          // HP 低于此比例就回家补血（0~1，默认 0.30）
  geti("ammo_supply_min", c.ammo_supply_min);      // 弹丸低于此数去补给点免费领（发，默认 100）
  geti("ammo_buy_min_shots", c.ammo_buy_min_shots);  // 弹丸低于此数且有钱就直接买
  geti("ammo_buy_min_coins", c.ammo_buy_min_coins);  // 余额低于此数不买（金币）
  geti("ammo_buy_rounds", c.ammo_buy_rounds);      // 每次买多少发（默认 100）
  getd("supply_cooldown_s", c.supply_cooldown_s);  // 免费领弹周期（s，规则 60 s 一次）
  geti("supply_claim_delta", c.supply_claim_delta);  // 弹数一次跳增多少算"刚领过"
  getd("supply_lead_s", c.supply_lead_s);          // 提前多少秒去补给点（s，默认 15）
  getd("supply_wait_max_s", c.supply_wait_max_s);  // 站在补给点时最长原地等多久（s）
  getd("hp_home_max_dist_m", c.hp_home_max_dist_m);
  getd("hp_buy_ratio", c.hp_buy_ratio);
  geti("hp_buy_min_coins", c.hp_buy_min_coins);
  geti("hp_buy_amount", c.hp_buy_amount);
  getd("combat_hp_drop_s", c.combat_hp_drop_s);
  getd("combat_enemy_m", c.combat_enemy_m);
  getd("buy_need_peace_s", c.buy_need_peace_s);
  getd("disengage_min_enemy_m", c.disengage_min_enemy_m);
  getd("disengage_max_travel_m", c.disengage_max_travel_m);
  getd("hp_resume_ratio", c.hp_resume_ratio);
  geti("ammo_resume_min", c.ammo_resume_min);
  getd("patrol_dwell_s", c.patrol_dwell_s);
  getd("engage_dist_m", c.engage_dist_m);
  getd("lock_hold_s", c.lock_hold_s);
  geti("enemy_rel_frame", c.enemy_rel_frame);      // 雷达敌人相对坐标的系：0=车体系 1=世界系
  getd("high_ground_near_m", c.high_ground_near_m);  // "在高地"附加判据的距离阈值（m）
  getd("ref_stale_ms", c.ref_stale_ms);
  getd("pose_stale_ms", c.pose_stale_ms);
  getd("aim_stale_ms", c.aim_stale_ms);
  getd("fold_stale_ms", c.fold_stale_ms);
  getd("rl_timeout_ms", c.rl_timeout_ms);          // RL 决策超过多久算过期（ms）
  getd("radar_stale_ms", c.radar_stale_ms);        // 雷达数据多久不更新算"陈旧"（ms）
  getd("radar_lost_ms", c.radar_lost_ms);          // 雷达数据多久不更新算"丢失"（ms）
  getd("switch_dwell_s", c.switch_dwell_s);        // 换点最小驻留时间（s）
  geti("switch_confirm_frames", c.switch_confirm_frames);  // 换点需连续一致的帧数
  getd("aim_switch_min_hold_s", c.aim_switch_min_hold_s);  // 目标切换防抖最小保持（s）
  geti("rule_ammo_home_min", c.rule_ammo_home_min);
  geti("rule_ammo_resume_min", c.rule_ammo_resume_min);
  geti("rl_reject_limit", c.rl_reject_limit);
  getd("rl_cooldown_s", c.rl_cooldown_s);
  geti("rl_recover_samples", c.rl_recover_samples);
  getd("match_restart_confirm_s", c.match_restart_confirm_s);
}

void parse_nav_degrade(const YAML::Node& n, NavDegradeConfig& nd)
{
  if (!n) return;
  if (!n.IsMap()) throw std::runtime_error("nav_degrade 必须是 map");
  auto getb = [&](const char* k, bool& v) { if (n[k]) v = n[k].as<bool>(); };
  auto getd = [&](const char* k, double& v) { if (n[k]) v = n[k].as<double>(); };
  auto geti = [&](const char* k, int& v) { if (n[k]) v = n[k].as<int>(); };
  getb("enabled", nd.enabled);
  getd("stall_sec", nd.stall_sec);
  getd("progress_dist_m", nd.progress_dist_m);
  getd("pose_stale_sec", nd.pose_stale_sec);
  geti("max_alt_attempts", nd.max_alt_attempts);
  getd("recover_dist_m", nd.recover_dist_m);
  getd("retry_backoff_sec", nd.retry_backoff_sec);
}

void parse_combat_spin(const YAML::Node& n, CombatSpinConfig& cs)
{
  if (!n) return;
  if (!n.IsMap()) throw std::runtime_error("combat_spin 必须是 map");
  auto getb = [&](const char* k, bool& v) { if (n[k]) v = n[k].as<bool>(); };
  auto getd = [&](const char* k, double& v) { if (n[k]) v = n[k].as<double>(); };
  getb("enabled", cs.enabled);
  getd("under_fire_hold_s", cs.under_fire_hold_s);
  getd("engaged_hold_s", cs.engaged_hold_s);
  getd("dir_flip_cooldown_s", cs.dir_flip_cooldown_s);
  getd("move_scale", cs.move_scale);
  getd("under_fire_base_rad_s", cs.under_fire_base_rad_s);
  getd("under_fire_amp_rad_s", cs.under_fire_amp_rad_s);
  getd("under_fire_freq_hz", cs.under_fire_freq_hz);
  getd("engaged_base_rad_s", cs.engaged_base_rad_s);
  getd("engaged_amp_rad_s", cs.engaged_amp_rad_s);
  getd("engaged_freq_hz", cs.engaged_freq_hz);
  getd("max_omega_rad_s", cs.max_omega_rad_s);
}

void parse_track_estimator(const YAML::Node& n, TrackEstimatorConfig& te)
{
  if (!n) return;
  if (!n.IsMap()) throw std::runtime_error("track_estimator 必须是 map");
  auto getd = [&](const char* k, double& v) { if (n[k]) v = n[k].as<double>(); };
  getd("coasting_max_s", te.coasting_max_s);
  getd("memory_max_s", te.memory_max_s);
  getd("vel_damp_tau_s", te.vel_damp_tau_s);
  getd("field_max_x", te.field_max_x);
  getd("field_max_y", te.field_max_y);
  getd("field_margin_m", te.field_margin_m);
  getd("q_accel", te.q_accel);
  getd("r_radar", te.r_radar);
  getd("r_visual", te.r_visual);
  getd("max_speed_mps", te.max_speed_mps);
}

void parse_rect2d(const YAML::Node& n, const char* name, Rect2D& r)
{
  if (!n) return;
  if (!n.IsSequence() || n.size() != 4)
    throw std::runtime_error(std::string(name) + " 必须是 4 个数 [x_min, x_max, y_min, y_max]");
  r.x_min = n[0].as<double>();
  r.x_max = n[1].as<double>();
  r.y_min = n[2].as<double>();
  r.y_max = n[3].as<double>();
}

// 读一套"话题表"（抽象 Port → 具体话题名）。
// 做什么：把 yaml 里 topics.<sim|real> 下的每个键覆盖到 t 上；没写的键保留默认值，
//         所以只写想改的那几条就行（实车真名确认后，通常只改几条）。
// 参数：n — yaml 节点（topics.sim 或 topics.real），可以不存在（不存在就全用默认）；
//       what — 用于报错的表名（"sim" / "real"）；
//       t — 输入输出，初始应为一整套默认值。
// 返回：无（格式错误直接抛，由 load_config 统一 catch 成 LoadResult.error）
// 副作用：改写 t 的字段；遇到非标量或空串直接抛 runtime_error
void parse_topic_map(const YAML::Node& n, const std::string& what, TopicMap& t)
{
  if (!n) return;  // 没有这一段：整张表保持默认
  if (!n.IsMap()) throw std::runtime_error("topics." + what + " 必须是 map");
  // 小工具：读一个字符串键，存在且非空才覆盖
  const auto gets = [&n, &what](const char* key, std::string& dst) {
    if (!n[key]) return;
    if (!n[key].IsScalar())
      throw std::runtime_error("topics." + what + "." + key + " 必须是字符串");
    const std::string v = n[key].as<std::string>();
    if (v.empty()) throw std::runtime_error("topics." + what + "." + key + " 不能为空");
    dst = v;
  };
  gets("odom", t.odom);
  gets("fold_state", t.fold_state);
  gets("aim_cmd", t.aim_cmd);
  gets("aim_targets", t.aim_targets);
  gets("data_source", t.data_source);
  gets("iface_status", t.iface_status);
  gets("aim_cue", t.aim_cue);
  gets("spin_omega", t.spin_omega);
  gets("chassis_mode", t.chassis_mode);
}

void parse_points(const YAML::Node& node, Config& cfg)  // node: 序列节点; cfg: 追加到 cfg
{
  for (const auto& n : node)
  {
    PointDef p;                // 一个点位：id / 坐标 / 区域 / 语义分类 / 适用阶段 / 半场标记
    p.id = n["id"].as<int>();  // id 是决策输出 target_point 用的那个，不能重复
    // 坐标优先读 pos，其次读 xy（两种历史写法）；都没有再退回 x / y 两个标量
    if (!read_vec2(n["pos"] ? n["pos"] : n["xy"], p.pos))
    {
      p.pos.x = n["x"] ? n["x"].as<double>() : 0.0;
      p.pos.y = n["y"] ? n["y"].as<double>() : 0.0;
    }
    int region = -1;       // -1 = 未填（TO_FILL），该点不进动作掩码
    int zone = kZoneHome;  // 默认按"家/补给区"处理
    if (!read_region(n["region"], region)) throw std::runtime_error("点位 region 非法");
    if (!read_zone(n["zone"], zone)) throw std::runtime_error("点位 zone 非法");
    p.region = region;
    p.zone = zone;
    p.phases = read_phases(n["phases"]);  // 缺省 0xF = 所有阶段都可用
    // 是否属于对方半场：没显式写就按区域推断（enemy_low / enemy_high 算对方半场）
    p.enemy_half = n["enemy_half"] ? n["enemy_half"].as<bool>() : (region >= kEnemyLow);
    cfg.points.push_back(p);
  }
}

void parse_tunnels(const YAML::Node& node, Config& cfg)  // node: 序列节点; cfg: 追加到 cfg
{
  for (const auto& n : node)
  {
    TunnelDef t;
    t.name = n["name"] ? n["name"].as<std::string>() : "unnamed";  // 报错信息里用它定位
    const auto corners = n["corners"];  // 折叠区四边形，4 个顶点，单位 m
    if (!corners || !corners.IsSequence() || corners.size() != 4)
      throw std::runtime_error("隧道 " + t.name + " corners 必须是 4 个点");
    for (size_t i = 0; i < 4; ++i)
    {
      if (!read_vec2(corners[i], t.corners[i]))
        throw std::runtime_error("隧道 " + t.name + " corners 格式错误");
    }
    if (!read_vec2(n["center"], t.center))
      throw std::runtime_error("隧道 " + t.name + " center 格式错误");
    // align 支持两种写法：
    //   1) 带区域（推荐）：- {p: [x, y], region: own_high}
    //   2) 纯点 + connects：align: [[x,y],[x,y]] + connects: [own_high, mid]
    const auto align = n["align"];  // 两个对正点，不分前后
    if (!align || !align.IsSequence() || align.size() != 2)
      throw std::runtime_error("隧道 " + t.name + " align 必须是 2 项");
    bool has_region = false;  // 是否走了写法 1（在 align 里带 region）
    for (size_t i = 0; i < 2; ++i)
    {
      const auto& a = align[i];
      if (a.IsMap())  // 写法 1：{p: [x, y], region: xxx}
      {
        if (!read_vec2(a["p"] ? a["p"] : a["point"], t.align[i]))
          throw std::runtime_error("隧道 " + t.name + " align 点格式错误");
        if (!read_region(a["region"], t.align_region[i]))
          throw std::runtime_error("隧道 " + t.name + " align[" + std::to_string(i) +
                                   "] region 非法");
        has_region = true;
      }
      else if (!read_vec2(a, t.align[i]))  // 写法 2：直接 [x, y]
      {
        throw std::runtime_error("隧道 " + t.name + " align 格式错误");
      }
    }
    const auto connects = n["connects"];  // 写法 2 里"两点分别属于哪个区域"
    if (has_region)
    {
      // 两种写法互斥：同时写等于有两份区域定义，容易互相矛盾
      if (connects) throw std::runtime_error("隧道 " + t.name +
                                             " 不能同时写 align.region 和 connects");
    }
    else
    {
      if (!connects || !connects.IsSequence() || connects.size() != 2)
        throw std::runtime_error("隧道 " + t.name +
                                 " 要么在 align 里写 region，要么给 connects: [区域, 区域]");
      if (!region_from_name(connects[0].as<std::string>(), t.align_region[0]) ||
          !region_from_name(connects[1].as<std::string>(), t.align_region[1]))
        throw std::runtime_error("隧道 " + t.name + " connects 区域名非法");
    }
    cfg.tunnels.push_back(t);
  }
}

}  // namespace

// 区域名 → 区域下标（名字就是 yaml 里写的那套英文小写）。
// 参数 name — 区域名，只认五个：own_low / own_high / mid / enemy_low / enemy_high。
// 参数 out — 命中时写入 0..4（见 Region 枚举），未命中不动。
// 返回值 — true = 认识这个名字；false = 不认识（调用方据此报"区域非法"）。
// 副作用 — 命中时改写 out。
bool region_from_name(const std::string& name, int& out)  // name: 区域名; out: 输出下标
{
  // 名字 → Region：own_low=0 我方低处、own_high=1 我方高地侧、mid=2 中央、
  // enemy_low=3 对方低处、enemy_high=4 对方高地侧。区域只用来判断"要不要过洞"。
  static const std::pair<const char*, int> kMap[] = {
      {"own_low", kOwnLow},     {"own_high", kOwnHigh}, {"mid", kMid},
      {"enemy_low", kEnemyLow}, {"enemy_high", kEnemyHigh}};
  for (const auto& kv : kMap)
  {
    if (name == kv.first)
    {
      out = kv.second;
      return true;
    }
  }
  return false;
}

// zone 名 → Zone 下标（点位语义分类，只给决策层分类用，不参与过洞判断）。
// 参数 name — zone 名，只认七个：home / patrol / outpost / hole / defend / harass / retake。
// 参数 out — 命中时写入 0..6（见 Zone 枚举），未命中不动。
// 返回值 — true = 认识这个名字；false = 不认识。
// 副作用 — 命中时改写 out。
bool zone_from_name(const std::string& name, int& out)  // name: zone 名; out: 输出下标
{
  // 名字 → Zone：home=0 家/补给区、patrol=1 巡逻位、outpost=2 前哨位、hole=3 洞口位、
  // defend=4 回防位、harass=5 骚扰位、retake=6 夺回位。
  static const std::pair<const char*, int> kMap[] = {
      {"home", kZoneHome},     {"patrol", kZonePatrol}, {"outpost", kZoneOutpost},
      {"hole", kZoneHole},     {"defend", kZoneDefend}, {"harass", kZoneHarass},
      {"retake", kZoneRetake}};
  for (const auto& kv : kMap)
  {
    if (name == kv.first)
    {
      out = kv.second;
      return true;
    }
  }
  return false;
}

// 阶段名 → Phase 值（注意 Phase 的值直接当 bit 位用，所以 1/2/3 对应掩码的 bit1/bit2/bit3）。
// 参数 name — 阶段名，只认三个：outpost / post / late。
// 参数 out — 命中时写入 1..3（见 Phase 枚举），未命中不动。
// 返回值 — true = 认识这个名字；false = 不认识。
// 副作用 — 命中时改写 out。
bool phase_from_name(const std::string& name, int& out)  // name: 阶段名; out: 输出值
{
  // 名字 → Phase：outpost=1 前哨阶段、post=2 前哨之后、late=3 终局。
  static const std::pair<const char*, int> kMap[] = {
      {"outpost", kPhaseOutpost}, {"post", kPhasePost}, {"late", kPhaseLate}};
  for (const auto& kv : kMap)
  {
    if (name == kv.first)
    {
      out = kv.second;
      return true;
    }
  }
  return false;
}

// 校验配置：把"上场才会炸"的问题提前到加载期暴露出来。
// 参数 cfg — 待校验的配置（只读，不会被改；坐标应已经是地图系）。
// 返回值 — LoadResult：ok=false 表示有致命错误，error 里用 "; " 把所有错误拼在一起；
//          warnings 里是非致命提示（例如点位区域还没填），有 warning 仍然照常加载。
// 副作用 — 无，纯检查；不写磁盘、不发话题。
LoadResult validate_config(const Config& cfg)  // cfg: 待校验配置（只读）
{
  LoadResult r;
  r.ok = true;  // 先乐观置 true，后面发现一个问题再翻成 false
  // fail：记一条致命错误并置 ok=false；多条错误用 "; " 连起来，方便一次看全
  auto fail = [&](const std::string& msg) {
    r.ok = false;
    if (!r.error.empty()) r.error += "; ";
    r.error += msg;
  };
  // warn：记一条非致命提示，不影响 ok（照常加载，只是提醒你去填）
  auto warn = [&](const std::string& msg) { r.warnings.push_back(msg); };

  if (cfg.strategy != 0 && cfg.strategy != 1) fail("strategy 必须是 0 或 1");  // S1/S2
  if (cfg.side_choice != 0 && cfg.side_choice != 1) fail("side_choice 只能是 0（左）/ 1（右）");

  for (const auto& t : {cfg.field_to_map, cfg.nav_to_field})
  {
    if (!std::isfinite(t.dx) || !std::isfinite(t.dy) || !std::isfinite(t.dyaw_deg) ||
        !std::isfinite(t.scale) || t.scale <= 0.0)
      fail("坐标变换必须为有限数值且 scale > 0");
  }
  if (cfg.enemy_rel_frame != 0 && cfg.enemy_rel_frame != 1) fail("enemy_rel_frame 必须是 0/1");
  const auto& cs = cfg.combat_spin;
  for (double v : {cs.under_fire_hold_s, cs.engaged_hold_s, cs.dir_flip_cooldown_s,
                   cs.under_fire_base_rad_s, cs.under_fire_amp_rad_s, cs.under_fire_freq_hz,
                   cs.engaged_base_rad_s, cs.engaged_amp_rad_s, cs.engaged_freq_hz})
  {
    if (!std::isfinite(v) || v < 0.0) fail("combat_spin 参数必须为非负有限数值");
  }
  if (!std::isfinite(cs.move_scale) || cs.move_scale <= 0.0 || cs.move_scale > 1.0)
    fail("combat_spin.move_scale 必须在 (0, 1]");
  if (!std::isfinite(cs.max_omega_rad_s) || cs.max_omega_rad_s <= 0.0)
    fail("combat_spin.max_omega_rad_s 必须 > 0");
  if (cs.under_fire_amp_rad_s > cs.under_fire_base_rad_s ||
      cs.engaged_amp_rad_s > cs.engaged_base_rad_s)
    fail("combat_spin 调制幅值 amp 不能大于基值 base");

  const auto& nd = cfg.nav_degrade;
  if (!std::isfinite(nd.stall_sec) || nd.stall_sec <= 0.0 ||
      !std::isfinite(nd.progress_dist_m) || nd.progress_dist_m <= 0.0 ||
      !std::isfinite(nd.pose_stale_sec) || nd.pose_stale_sec <= 0.0 ||
      !std::isfinite(nd.recover_dist_m) || nd.recover_dist_m < nd.progress_dist_m ||
      !std::isfinite(nd.retry_backoff_sec) || nd.retry_backoff_sec < 0.0 ||
      nd.max_alt_attempts < 0)
  {
    fail("nav_degrade 参数超出合法范围");
  }

  const auto& te = cfg.track_estimator;
  for (double v : {te.coasting_max_s, te.memory_max_s, te.vel_damp_tau_s,
                   te.field_max_x, te.field_max_y, te.q_accel, te.r_radar,
                   te.r_visual, te.max_speed_mps})
  {
    if (!std::isfinite(v) || v <= 0.0) fail("track_estimator 参数必须为有限正数");
  }
  if (!std::isfinite(te.field_margin_m) || te.field_margin_m < 0.0)
    fail("track_estimator.field_margin_m 必须为非负有限数值");
  if (te.memory_max_s < te.coasting_max_s)
    fail("track_estimator.memory_max_s 必须 >= coasting_max_s");

  for (const auto& [zname, zr] :
       std::array<std::pair<const char*, const Rect2D*>, 2>{
           {{"enemy_supply_zone", &cfg.enemy_supply_zone},
            {"enemy_assembly_zone", &cfg.enemy_assembly_zone}}})
  {
    if (!std::isfinite(zr->x_min) || !std::isfinite(zr->x_max) ||
        !std::isfinite(zr->y_min) || !std::isfinite(zr->y_max) ||
        zr->x_min > zr->x_max || zr->y_min > zr->y_max)
    {
      fail(std::string(zname) + " 必须是合法矩形 [x_min<=x_max, y_min<=y_max]");
    }
  }

  if (cfg.ammo_buy_rounds != 100 || cfg.hp_buy_amount != 1)
    fail("远程购买单位必须为100发和1次回血");
  if (!std::isfinite(cfg.supply_cooldown_s) || cfg.supply_cooldown_s <= 0.0)
    fail("supply_cooldown_s必须为有限正数");
  if (cfg.gate_clear_m < 0.0) fail("gate_clear_m 不能为负");          // 闸线净距（m）

  for (double timeout : {cfg.ref_stale_ms, cfg.pose_stale_ms, cfg.aim_stale_ms,
                         cfg.fold_stale_ms,
                         cfg.radar_stale_ms, cfg.radar_lost_ms, cfg.rl_timeout_ms,
                         cfg.match_restart_confirm_s})
    if (!std::isfinite(timeout) || timeout <= 0.0) fail("超时参数必须为有限正数");
  if (cfg.radar_lost_ms < cfg.radar_stale_ms) fail("radar_lost_ms 必须 >= radar_stale_ms");

  // ---- 点位表：id 唯一、region / zone 在合法范围 ----
  std::set<int> ids;  // 已出现过的点位 id，用来查重
  for (const auto& p : cfg.points)
  {
    if (p.id < 0) fail("点位 id 不能为负");
    if (!ids.insert(p.id).second) fail("点位 id 重复: " + std::to_string(p.id));
    if (p.region < -1 || p.region >= kRegionCount) fail("点位 region 非法: " + std::to_string(p.id));
    if (p.region < 0)
    {
      // -1 = TO_FILL：不拦加载，只是这个点暂时不会出现在动作掩码里
      warn("点位 " + std::to_string(p.id) + " 的 region 还没填（TO_FILL），暂不参与决策");
    }
    if (p.zone < 0 || p.zone >= kZoneCount) fail("点位 zone 非法: " + std::to_string(p.id));
  }

  std::set<int> patrol_ids;
  for (int id : cfg.patrol_point_ids)
  {
    const auto* point = find_point(cfg, id);
    // 巡逻组是显式跨 zone 列表：30 兼顾前哨(retake)、3/153 压狗洞(hole)，只查存在与去重。
    if (!patrol_ids.insert(id).second || !point)
      fail("patrol_point_ids 必须是存在且不重复的点位: " + std::to_string(id));
  }

  // ---- 隧道表：过洞几何校验，任何一项不过都会撞洞边或斜穿 ----
  std::set<std::string> tunnel_names;
  for (const auto& t : cfg.tunnels)
  {
    if (t.name.empty()) fail("隧道 name 不能为空");
    else if (!tunnel_names.insert(t.name).second) fail("隧道 name 重复: " + t.name);
    // ar0 / ar1：两个对正点是否都填了区域（>=0 表示已填，-1 表示 TO_FILL）
    const bool ar0 = t.align_region[0] >= 0, ar1 = t.align_region[1] >= 0;
    if (ar0 != ar1)
      fail("隧道 " + t.name + " 两个对正点必须都填区域或都留空");
    if (ar0 && t.align_region[0] == t.align_region[1])
      fail("隧道 " + t.name + " 两个对正点绑定了同一个区域");
    for (int i = 0; i < 2; ++i)
    {
      if (t.align_region[i] < -1 || t.align_region[i] >= kRegionCount)
        fail("隧道 " + t.name + " align_region[" + std::to_string(i) + "] 非法");
    }
    if (!ar0)
    {
      // 区域没填 = 还不知道这个洞连哪两个区域，路由用不上它，但不拦加载
      warn("隧道 " + t.name + " 的对正点还没填区域（TO_FILL），暂不参与路由");
    }

    const double ax = t.align[1].x - t.align[0].x;  // 行进线方向向量 x（m）
    const double ay = t.align[1].y - t.align[0].y;  // 行进线方向向量 y（m）
    const double alen = std::hypot(ax, ay);         // 两对正点间距（m）
    if (alen < 0.1)
    {
      fail("隧道 " + t.name + " 两个对正点距离太近");
    }

    // 洞中心允许偏离折叠区几何中点（两边可以不对称），但必须落在行进线上：
    // 行进线 = align[0] -> align[1]，车就沿这条线穿洞，洞中心不在线上会撞洞边。
    const double off_line =
        std::fabs(ax * (t.center.y - t.align[0].y) - ay * (t.center.x - t.align[0].x)) / alen;
    if (off_line > 0.10)
    {
      std::ostringstream os;
      os << "隧道 " << t.name << " 洞中心 (" << t.center.x << ", " << t.center.y << ") 偏离行进线 "
         << off_line << " m（允许 ≤ 0.10 m）";
      fail(os.str());
    }

    // 洞中心与两个对正点都必须在折叠区内（压边算在内）
    if (dist_to_polygon(t.center, t.corners) > 0.02)
    {
      fail("隧道 " + t.name + " 洞中心不在折叠区 corners 内");
    }
    for (int i = 0; i < 2; ++i)
    {
      if (dist_to_polygon(t.align[i], t.corners) > 0.02)
      {
        std::ostringstream os;
        os << "隧道 " << t.name << " align[" << i << "] 不在折叠区 corners 内";
        fail(os.str());
      }
    }

    // 行进线必须大致平行折叠区长轴：否则车会斜着穿过矩形，
    // 洞中心即使在线上也可能擦到洞壁。容差 10°。
    {
      double best = 0.0;         // 目前找到的最长边长度（m）
      double dx = 1.0, dy = 0.0;  // 最长边的单位方向向量（长轴）
      for (int i = 0; i < 4; ++i)
      {
        const Vec2& a = t.corners[i];
        const Vec2& b = t.corners[(i + 1) % 4];  // 四边形逐边首尾相连
        const double ex = b.x - a.x;
        const double ey = b.y - a.y;
        const double el = std::hypot(ex, ey);  // 这条边的长度（m）
        if (el > best)
        {
          best = el;
          dx = ex / el;
          dy = ey / el;
        }
      }
      const double cosang = std::fabs((ax * dx + ay * dy) / alen);  // 行进线与长轴的夹角余弦
      const double ang = std::acos(std::min(1.0, cosang)) * 180.0 / 3.14159265358979323846;  // 角度
      if (ang > 10.0)
      {
        std::ostringstream os;
        os << "隧道 " << t.name << " 行进线与折叠区长轴夹角 " << ang << "°（要求 ≤ 10°）";
        fail(os.str());
      }
    }
  }

  // ---- 点位离闸线太近：只给提示不回绝（打人位贴闸线是常见配置，但要知情）----
  for (const auto& p : cfg.points)
  {
    for (const auto& t : cfg.tunnels)
    {
      const double d = dist_to_segment(p.pos, t.align[0], t.align[1]);  // 点到闸线距离（m）
      if (d < cfg.gate_clear_m)
      {
        std::ostringstream os;
        os << "点位 " << p.id << " 距隧道 " << t.name << " 闸线仅 " << d
           << " m（要求 ≥ " << cfg.gate_clear_m << " m）";
        warn(os.str());
      }
    }
  }
  return r;
}

// 读 yaml 并组装成 Config：先解析，再校验，最后做场地系 → 地图系变换。
// 参数 path — yaml 文件路径（绝对路径或相对当前工作目录），只读。
// 参数 out — 输出配置；只有全程成功才写入，任何失败都不动它（避免半成品被拿去用）。
// 返回值 — LoadResult：ok=false 时 error 会区分"读文件失败"和"解析配置失败（含具体键名）"；
//          ok=true 时 error 为空，warnings 里可能带"区域还没填"之类的提示。
// 副作用 — 成功时改写 out；不访问 ROS 话题、不写磁盘。
LoadResult load_config(const std::string& path, Config& out)  // path: yaml 路径; out: 输出
{
  LoadResult r;
  Config cfg;  // 先在本地攒完整，校验通过才拷给 out

  YAML::Node root;
  try
  {
    root = YAML::LoadFile(path);  // 读文件 + 解析；出错抛异常，走下面的 catch
  }
  catch (const std::exception& e)
  {
    r.ok = false;
    r.error = std::string("读取配置失败: ") + e.what();
    return r;
  }

  // 顶层兼容两种写法：带 sentry_decide: 根键，或者直接平铺所有键。
  YAML::Node doc = root["sentry_decide"] ? root["sentry_decide"] : root;

  try
  {
    // ---- B的map → 己方decision标定；文件配置优先于内联参数 ----
    if (const auto n = doc["nav_to_field"])
    {
      auto& transform = cfg.nav_to_field;
      transform.enabled = n["enabled"] && n["enabled"].as<bool>();
      transform.dx = n["dx"] ? n["dx"].as<double>() : 0.0;
      transform.dy = n["dy"] ? n["dy"].as<double>() : 0.0;
      transform.dyaw_deg = n["dyaw_deg"] ? n["dyaw_deg"].as<double>() : 0.0;
      transform.scale = n["scale"] ? n["scale"].as<double>() : 1.0;
    }
    if (const auto file = doc["map_calibration"])
    {
      auto calibration_path = std::filesystem::path(file.as<std::string>());
      if (calibration_path.is_relative())
        calibration_path = std::filesystem::path(path).parent_path() / calibration_path;
      const auto calibration = YAML::LoadFile(calibration_path.string());
      const auto n = calibration["transform"];
      cfg.nav_to_field = FrameTransform{true, n["translation"][0].as<double>(),
          n["translation"][1].as<double>(), n["rotation_deg"].as<double>(), n["scale"].as<double>()};
    }
    if (doc["field_to_map"])
    {
      const auto& n = doc["field_to_map"];
      cfg.field_to_map.enabled = n["enabled"] ? n["enabled"].as<bool>() : true;  // 默认开
      cfg.field_to_map.dx = n["dx"] ? n["dx"].as<double>() : 0.0;              // 平移 x(m)
      cfg.field_to_map.dy = n["dy"] ? n["dy"].as<double>() : 0.0;              // 平移 y(m)
      cfg.field_to_map.dyaw_deg = n["dyaw_deg"] ? n["dyaw_deg"].as<double>() : 0.0;  // 旋转(°)
    }

    // ---- 运行模式：只从根级读，没写就用结构体默认值 ----
    if (doc["strategy"]) cfg.strategy = doc["strategy"].as<int>();        // 0=S1 1=S2
    if (doc["side_choice"]) cfg.side_choice = doc["side_choice"].as<int>();  // 0=左 1=右
    if (doc["fixed_opening_enabled"])
      cfg.fixed_opening_enabled = doc["fixed_opening_enabled"].as<bool>();
    if (doc["start_region"])
    {
      // 开局区域必须明确写出：region 未填（-1）在这里算错误，不接受"回头再填"
      if (!read_region(doc["start_region"], cfg.start_region) || cfg.start_region < 0)
        throw std::runtime_error("start_region 非法");
    }
    parse_caps(doc["caps"], cfg.caps);      // 能力开关
    parse_safety(doc["safety"], cfg);       // 安全 / 补给 / 时间阈值
    parse_combat_spin(doc["combat_spin"], cfg.combat_spin);
    parse_nav_degrade(doc["nav_degrade"], cfg.nav_degrade);
    parse_track_estimator(doc["track_estimator"], cfg.track_estimator);
    parse_rect2d(doc["enemy_supply_zone"], "enemy_supply_zone", cfg.enemy_supply_zone);
    parse_rect2d(doc["enemy_assembly_zone"], "enemy_assembly_zone", cfg.enemy_assembly_zone);
    // ---- 接线表：抽象 Port → 具体话题名（sim / real 两张表） ----
    // 缺省时保持 TopicMap 的默认值，所以老 yaml 不写 topics 段也能跑。
    // 写了就必须是 sim / real 两个子表，否则报错——静默忽略会让人以为改生效了。
    if (doc["topics"])
    {
      const YAML::Node t = doc["topics"];
      // 必须两张表都给：只给一张时另一��会静默用默认值，改配置的人会以为生效了。
      if (!t["sim"] || !t["real"])
      {
        throw std::runtime_error("topics 段必须同时含 sim 与 real 两个子表");
      }
      parse_topic_map(t["sim"], "sim", cfg.topics_sim);    // 仿真/模拟数据源
      parse_topic_map(t["real"], "real", cfg.topics_real); // 实车真实数据源
    }
    // 下面两个键在规范 yaml 里放在 outposts / high_ground 旁边（根级），
    // 旧配置则塞在 safety 下；parse_safety 已兜了旧的嵌套写法，这里再读根级（优先）。
    // Canonical YAML places these next to outposts/high_ground. Keep the old
    // safety nesting as a fallback, but never ignore the documented root keys.
    if (doc["enemy_rel_frame"]) cfg.enemy_rel_frame = doc["enemy_rel_frame"].as<int>();
    if (doc["high_ground_near_m"]) cfg.high_ground_near_m = doc["high_ground_near_m"].as<double>();

    if (doc["patrol_point_ids"])
    {
      if (!doc["patrol_point_ids"].IsSequence())
        throw std::runtime_error("patrol_point_ids 必须是点 ID 列表");
      cfg.patrol_point_ids.clear();
      for (const auto& id : doc["patrol_point_ids"])
        cfg.patrol_point_ids.push_back(id.as<int>());
    }

    // ---- 点位表 ----
    // 几何真源：geometry 指向含 points.yaml / tunnels.yaml / 区域划分的目录（相对本 yaml）。
    // 与内联 points/tunnels 互斥，避免出现两份真源。
    if (doc["geometry"])
    {
      if (doc["points"] || doc["tunnels"])
        throw std::runtime_error("geometry 与内联 points/tunnels 不能同时存在");
      namespace fs = std::filesystem;
      fs::path dir = doc["geometry"].as<std::string>();
      if (dir.is_relative()) dir = fs::path(path).parent_path() / dir;
      dir = fs::weakly_canonical(dir);
      cfg.geometry_dir = dir.string();
      const YAML::Node pts = YAML::LoadFile((dir / "points.yaml").string());
      const YAML::Node tns = YAML::LoadFile((dir / "tunnels.yaml").string());
      if (!pts["points"]) throw std::runtime_error("points.yaml 缺少 points");
      if (!tns["tunnels"]) throw std::runtime_error("tunnels.yaml 缺少 tunnels");
      parse_points(pts["points"], cfg);
      parse_tunnels(tns["tunnels"], cfg);
    }
    if (doc["points"]) parse_points(doc["points"], cfg);

    // ---- 隧道表（每个洞 = 折叠区四边形 + 洞中心 + 两个对正点）----
    if (doc["tunnels"]) parse_tunnels(doc["tunnels"], cfg);

    // ---- 高地多边形：判定"上没上高地"用，空 = 未填 ----
    if (doc["high_ground"])
    {
      for (const auto& n : doc["high_ground"])
      {
        Vec2 p;
        if (!read_vec2(n, p)) throw std::runtime_error("high_ground 顶点必须是 [x, y]");
        cfg.high_ground.push_back(p);
      }
      if (cfg.high_ground.size() < 3)
        throw std::runtime_error("high_ground 至少 3 个顶点（未填请直接省略该键）");
    }

  // ---- 前哨位置：下标 0 = 己方前哨，1 = 对方前哨（判定高地附加条件用）----
  if (doc["outposts"])
  {
    for (const auto& n : doc["outposts"])
    {
      Vec2 p;
      if (!read_vec2(n, p)) throw std::runtime_error("outposts 每项必须是 [x, y]");
      cfg.outposts.push_back(p);
    }
    if (cfg.outposts.size() != 2)
      throw std::runtime_error("outposts 必须是 2 个点：[己方前哨, 对方前哨]");
  }
  }
  catch (const std::exception& e)
  {
    // 解析期任何异常都在这里收口：error 前面加"解析配置失败"，ok=false，out 保持原样
    r.ok = false;
    r.error = std::string("解析配置失败: ") + e.what();
    return r;
  }

  if (cfg.field_to_map.enabled)
  {
    const auto& t = cfg.field_to_map;
    // 所有几何量都要变换，漏一个就会有点位落在错误的位置上
    for (auto& p : cfg.points) p.pos = apply_frame_transform(p.pos, t);
    for (auto& tn : cfg.tunnels)
    {
      for (auto& c : tn.corners) c = apply_frame_transform(c, t);
      tn.center = apply_frame_transform(tn.center, t);
      tn.align[0] = apply_frame_transform(tn.align[0], t);
      tn.align[1] = apply_frame_transform(tn.align[1], t);
    }
    for (auto& g : cfg.high_ground) g = apply_frame_transform(g, t);
    for (auto& p : cfg.outposts) p = apply_frame_transform(p, t);
  }

  r = validate_config(cfg);
  if (!r.ok) return r;  // 校验不过就把错误原样返回，out 不被修改

  out = cfg;  // 到这里才算成功，一次性交给调用方
  return r;
}

}  // namespace sentry_decide
