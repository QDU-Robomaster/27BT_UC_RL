// 配置加载：把 yaml 读成 Config，并做配置期校验（比上场才发现好）。
// 背景：RL（Reinforcement Learning，强化学习）只输出高层决策，BT（BehaviorTree，行为树）
// 负责执行，Guard（安全过滤层）兜底；本文件不参与运行时决策，只管"把配置读进来 + 提前挡错配置"。
#pragma once

#include <string>
#include <vector>

#include "sentry_decide/types.hpp"

namespace sentry_decide
{

// 配置加载的结果：把「致命错误」和「非致命提示」分开，调用方只看 ok 就能决定要不要继续。
struct LoadResult
{
  bool ok = false;                    // 是否成功：false = 有致命错误，这份配置不能用
  std::string error;                  // 致命错误（不加载）
  std::vector<std::string> warnings;  // 非致命提示（照常加载）
};

// 读取 yaml 配置文件，解析成 Config，最后再跑一遍 validate_config。
// 参数 path — 配置文件路径（yaml 文件；顶层可以包一层 sentry_decide:，也可以直接平铺写）
// 参数 out — 输出参数，只有全部通过时才被整份覆盖；失败时保留调用方原来的内容不动
// 返回 LoadResult — ok=true 表示可用；ok=false 时 error 是致命原因（多项用 "; " 拼接），
//                   warnings 是"能跑但建议补"的提示
// 副作用 — 成功时改写 out：点位 / 隧道 / 高地的坐标会按 field_to_map 从场地系
//          变换到导航地图系（单位米）；不写文件、不碰 ROS、不发话题。
LoadResult load_config(const std::string& path, Config& out);  // 读文件 + 校验，成功才写 out

// 校验一份已经组装好的 Config：字段取值是否在范围内、点位 id 是否唯一、
// 隧道两个对正点是否成对绑定、动作掩码（Mask）能不能生成等。不读文件也能单独调用。
// 参数 cfg — 待校验的配置（只读引用，不会被修改）
// 返回 LoadResult — ok=true 表示通过；致命项汇总在 error（多个用 "; " 拼接），
//                   未填（TO_FILL）这类提示放进 warnings
// 副作用 — 无：不写 cfg、不发话题，纯检查（load_config 内部最后会调它一次）。
LoadResult validate_config(const Config& cfg);  // 纯检查，不改入参

// 名字 <-> 枚举 的翻译函数；目前只有"名字 → 枚举值"这一个方向。
// 「区域」Region 只有 5 个，只用来判断"要不要过洞"，不是几何多边形：
// own_low / own_high / mid / enemy_low / enemy_high（坐标单位米，场地 28×15）。

// 把 yaml 里写的区域名翻译成 Region 枚举值。
// 参数 name — 区域名，取值 own_low / own_high / mid / enemy_low / enemy_high（区分大小写）
// 参数 out — 输出参数，命中时写入 0..4（kOwnLow / kOwnHigh / kMid / kEnemyLow / kEnemyHigh）
// 返回 bool — true = 名字认识且已写入 out；false = 不认识，out 保持原值不动
// 副作用 — 仅在命中时改写 out，其余什么都不做。
bool region_from_name(const std::string& name, int& out);  // 区域名 → Region 枚举

// 把 yaml 里写的语义分类名翻译成 Zone 枚举值；Zone 只给决策层分类用，不参与过洞判断。
// 参数 name — 名字，取值 home / patrol / outpost / hole / defend / harass / retake
// 参数 out — 输出参数，命中时写入 0..6（kZoneHome..kZoneRetake）
// 返回 bool — true = 认识且已写入 out；false = 不认识，out 不动
// 副作用 — 仅在命中时改写 out。
bool zone_from_name(const std::string& name, int& out);  // 语义分类名 → Zone 枚举

// 把 yaml 里写的比赛阶段名翻译成 Phase 枚举值。
// 注意 Phase 没有 0：kPhaseOutpost=1 / kPhasePost=2 / kPhaseLate=3；配置里的
// "全部阶段"是 0xF（用 bit(p) 逐位或出来的掩码），它不是单个阶段名。
// 参数 name — 阶段名，取值 outpost / post / late
// 参数 out — 输出参数，命中时写入 1..3
// 返回 bool — true = 认识且已写入 out；false = 不认识，out 不动
// 副作用 — 仅在命中时改写 out。
bool phase_from_name(const std::string& name, int& out);  // 阶段名 → Phase 枚举

}  // namespace sentry_decide
