// B（NavigationExecutor）的纯逻辑部分：判区与操作手任务。不依赖 ROS，可直接单测。
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "sentry_decide/types.hpp"

namespace sentry_decide
{
namespace nav
{

// 最少洞数优先；同洞数候选按当前位置到洞中心距离选择。无可用洞返回-1。
// 每次完整出洞后重新调用，不预先固定后续洞。
int select_next_tunnel(const Config& cfg, int from, int to, const Vec2& position);

// 区域划分：以红方半场为模板，按 order 递增匹配，后匹配的层覆盖前面的；
// 每层同时匹配原多边形和镜像多边形（p -> (28-x, 15-y)），镜像命中取该层的 mirror_region。
// 划分全覆盖，任意场内点都能得到唯一区域。
class RegionMap
{
 public:
  // 读取 rmuc2027-region-partition.yaml；失败返回 false 并写 error。
  bool load(const std::string& partition_yaml, std::string& error);
  bool loaded() const { return !layers_.empty(); }
  // 真实裁判坐标下的区域（Region 枚举，己方视角）。own_faction：1 红 / 2 蓝。
  // 蓝方的 own_* 与 enemy_* 互换，所以点表里 own_low 的含义对两方一致。
  int classify(const Vec2& field, int own_faction) const;

 private:
  struct Layer
  {
    int order = 0;
    int region = -1;
    int mirror_region = -1;
    std::vector<std::vector<Vec2>> polygons;
  };
  std::vector<Layer> layers_;
};

// 操作手任务状态。「上一次坐标」与「当前人工任务」分开存：释放任务只清任务，
// 不清坐标记录，否则下一秒重发的同一点会被误判为新点击。
struct OperatorState
{
  bool has_last = false;
  Vec2 last{};                 // 去重记录
  bool active = false;         // 人工任务是否生效
  Vec2 target{};               // 人工任务目标坐标
  bool arrived = false;        // 已到点
  double calm_since_s = -1.0;  // 到点后连续脱战的起点；<0 = 未在计时
  std::optional<Vec2> pending; // 洞中收到的最新坐标，展开后才执行
};

// A先判定是否存在操作手目标；这里检查referee_alive与去重，决策坐标(0,0)可以是目标。
// 返回 true 时 st.last 已更新为该坐标；无效或重发返回 false 且不改动记录。
bool operator_is_new(OperatorState& st, bool referee_alive, double x, double y);

// 建立或替换人工任务：到达与脱战计时一并清零。
void operator_assign(OperatorState& st, const Vec2& target);

// 到点后观察脱战：连续为 true 才累计，中途变为 false 清零重计。
// 只更新时间戳，不触发任何导航动作。
void operator_observe(OperatorState& st, bool out_of_combat, double now_s);

// 已到点且连续脱战满 hold_s 秒。
bool operator_clear_due(const OperatorState& st, double now_s, double hold_s = 10.0);

// 释放人工任务（不清 last）。
void operator_release(OperatorState& st);

// 清理操作手坐标去重记录（收到归零 (0,0) 且无任务时调用）。
void operator_clear_last(OperatorState& st);

}  // namespace nav
}  // namespace sentry_decide
