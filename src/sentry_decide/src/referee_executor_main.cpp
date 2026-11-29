#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "sentry_decide/referee_executor.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_decide::RefereeExecutor>());
  rclcpp::shutdown();
  return 0;
}
