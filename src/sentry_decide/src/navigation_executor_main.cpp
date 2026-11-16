#include <rclcpp/rclcpp.hpp>

#include "sentry_decide/navigation_ros.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = sentry_decide::nav::make_navigation_executor(options);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
