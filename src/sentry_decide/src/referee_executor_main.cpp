#include <exception>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "sentry_decide/referee_executor.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int ret = 0;
  try
  {
    rclcpp::spin(std::make_shared<sentry_decide::RefereeExecutor>());
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("referee_executor"), "%s", e.what());
    ret = 1;
  }
  rclcpp::shutdown();
  return ret;
}
