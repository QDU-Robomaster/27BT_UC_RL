#include "sentry_decide/aim_executor.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <exception>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int ret = 0;
  try
  {
    auto executor = std::make_shared<sentry_decide::AimExecutor>();
    BT::BehaviorTreeFactory factory;
    sentry_decide::register_aim_executor_nodes(factory, executor);
    factory.registerBehaviorTreeFromFile(
        ament_index_cpp::get_package_share_directory("sentry_decide") + "/trees/aim_executor.xml");
    auto tree = factory.createTree("AimExecutorSubTree");
    auto timer = executor->create_wall_timer(std::chrono::milliseconds(20), [&tree] { tree.tickOnce(); });
    rclcpp::spin(executor);
    timer->cancel();
    tree.haltTree();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("aim_executor"), "%s", e.what());
    ret = 1;
  }
  rclcpp::shutdown();
  return ret;
}
