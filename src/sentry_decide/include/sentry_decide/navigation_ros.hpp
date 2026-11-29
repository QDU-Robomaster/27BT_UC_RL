#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace sentry_decide
{
namespace nav
{
// 创建 B 节点。配置路径与阵营通过节点参数 config / own_team 传入。
std::shared_ptr<rclcpp::Node> make_navigation_executor(const rclcpp::NodeOptions& options);
}  // namespace nav
}  // namespace sentry_decide
