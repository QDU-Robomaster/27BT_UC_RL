#pragma once
#include <vector>
#include "sentry_decide/ports.hpp"
#include "sentry_decide/types.hpp"

namespace sentry_decide {
// 共享几何/区域路由：执行器沿用原接口与实现。
Vec2 inverse_frame_transform(const Vec2& p, const FrameTransform& t);
Vec2 apply_frame_transform(const Vec2& p, const FrameTransform& t);
double wrap_pi(double a);
double deg2rad(double d);
bool in_high_ground(const Config& cfg, Vec2 map_pos);
Vec2 enemy_world_pos(const Observation& obs, const Config& cfg, Vec2 rel);
bool any_enemy_on_high(const Observation& obs, const Config& cfg);
bool point_in_polygon(const Vec2& p, const std::array<Vec2, 4>& poly);
double dist_to_polygon(const Vec2& p, const std::array<Vec2, 4>& poly);
bool polygon_inside(const Vec2& p, const std::array<Vec2, 4>& poly, double margin);
double side_of_line(const Vec2& p, const Vec2& a, const Vec2& b);
double dist_to_segment(const Vec2& p, const Vec2& a, const Vec2& b);
double project_on(const Vec2& p, const Vec2& a, const Vec2& b);
bool too_close_to_gate(const Config& cfg, const Vec2& point);
std::vector<int> route_tunnels(const Config& cfg, int from, int to);
std::vector<int> route_tunnels(const Config& cfg, int from, int to, const Vec2* from_pos, bool use_pos);
bool regions_reachable(const Config& cfg, int from, int to);
bool is_free_edge(int a, int b);
int find_tunnel(const Config& cfg, int a, int b);
const PointDef* find_point(const Config& cfg, int id);
double point_depth(const Observation& obs, const Config& cfg, const PointDef& p);
bool nearest_enemy_pos(const Observation& obs, const Config& cfg, Vec2& out);

// 决策只接受RL；非法联合动作返回 source=Paused，不生成替代意图。
Observation build_observation(Ports& ports, const Config& cfg, PlanState& plan,
                              uint32_t seq, double now_s);
Mask build_mask(const Observation& obs, const Config& cfg, const PlanState& plan);
Decision apply_guard(const Decision& in, const Observation& obs, const Config& cfg, PlanState& plan);
bool point_usable(const Observation& obs, const Config& cfg, const PlanState& plan, const PointDef& p);
bool buy_ammo_allowed(const Observation& obs, const Config& cfg);
bool buy_hp_allowed(const Observation& obs, const Config& cfg);
bool key_fields_differ(const Decision& a, const Decision& b);
bool buy_requested_but_blocked(const Decision& raw, const Decision& safe);
}
