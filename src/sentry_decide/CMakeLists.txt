cmake_minimum_required(VERSION 3.16)
project(sentry_decide)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rm2027_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# 纯逻辑库：不依赖 ROS，训练环境也可以直接链接
add_library(sentry_decide_core
  src/core.cpp
  src/observation_wire.cpp
  src/rl_action.cpp
  src/track_estimator.cpp
  src/gimbal_cue.cpp
  src/combat_spin.cpp)
target_include_directories(sentry_decide_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 配置加载（yaml-cpp，不依赖 ROS）
add_library(sentry_decide_config src/config_loader.cpp)
target_link_libraries(sentry_decide_config PUBLIC sentry_decide_core yaml-cpp)

# B 的纯逻辑（判区、操作手任务）：不依赖 ROS
add_library(sentry_navigation_core src/navigation_core.cpp)
target_link_libraries(sentry_navigation_core PUBLIC sentry_decide_config sentry_decide_core yaml-cpp)

# 行为树节点
add_library(sentry_aim_executor src/aim_executor.cpp src/aim_bt_nodes.cpp src/aim_client.cpp)
target_include_directories(sentry_aim_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(sentry_aim_executor PUBLIC behaviortree_cpp::behaviortree_cpp)
ament_target_dependencies(sentry_aim_executor PUBLIC rclcpp rm2027_interfaces)
add_executable(aim_executor_node src/aim_executor_main.cpp)
target_link_libraries(aim_executor_node sentry_aim_executor)
ament_target_dependencies(aim_executor_node ament_index_cpp)

add_library(sentry_referee_client src/referee_client.cpp)
target_include_directories(sentry_referee_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sentry_referee_client rclcpp rm2027_interfaces)
add_library(sentry_decide_bt src/bt_nodes.cpp src/application.cpp src/fixed_opening.cpp)
target_link_libraries(sentry_decide_bt PUBLIC
  sentry_aim_executor
  sentry_referee_client
  sentry_decide_core
  sentry_navigation_core
  behaviortree_cpp::behaviortree_cpp)

# ROS 适配层（占位接口，契约见 ports_adapter.hpp 顶部）
add_library(sentry_decide_ros src/ports_adapter.cpp)
target_link_libraries(sentry_decide_ros sentry_decide_core sentry_referee_client sentry_navigation_core sentry_aim_executor)
ament_target_dependencies(sentry_decide_ros rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs rm2027_interfaces)

# A 常驻执行器：独立进程 referee_executor_node。
add_library(sentry_referee_executor src/referee_executor.cpp src/referee_state.cpp)
target_include_directories(sentry_referee_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sentry_referee_executor rclcpp rm2027_interfaces)
add_executable(referee_executor_node src/referee_executor_main.cpp)
target_link_libraries(referee_executor_node sentry_referee_executor)
ament_target_dependencies(referee_executor_node rclcpp rm2027_interfaces)

# B：常驻导航执行器（判区 + Nav2 action + 折叠 + 操作手）
add_library(sentry_navigation_executor
  src/navigation_executor.cpp src/navigation_bt_nodes.cpp src/navigation_ros.cpp)
target_link_libraries(sentry_navigation_executor
  sentry_navigation_core sentry_decide_config sentry_decide_core
  behaviortree_cpp::behaviortree_cpp)
ament_target_dependencies(sentry_navigation_executor
  rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs nav2_msgs rm2027_interfaces ament_index_cpp)
add_executable(navigation_executor_node src/navigation_executor_main.cpp)
target_link_libraries(navigation_executor_node sentry_navigation_executor)
ament_target_dependencies(navigation_executor_node rclcpp)

# 可执行节点
add_executable(sentry_decide_node src/main.cpp)
target_link_libraries(sentry_decide_node
  sentry_decide_bt
  sentry_decide_core
  sentry_decide_config
  sentry_decide_ros
  behaviortree_cpp::behaviortree_cpp)
ament_target_dependencies(sentry_decide_node rclcpp std_msgs std_srvs ament_index_cpp rm2027_interfaces)

install(TARGETS sentry_decide_core sentry_decide_config sentry_navigation_core sentry_navigation_executor
  sentry_aim_executor
  sentry_decide_bt sentry_decide_ros
  sentry_referee_executor
  sentry_referee_client
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS sentry_decide_node referee_executor_node navigation_executor_node aim_executor_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY trees config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES NAVIGATION_EXECUTOR_PLAN.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY tools DESTINATION share/${PROJECT_NAME})

# 编辑器节点模型从真实端口声明生成，避免另维护一份容易过期的手写模型。
add_executable(sentry_decide_bt_models src/bt_models.cpp)
target_link_libraries(sentry_decide_bt_models PRIVATE
  sentry_decide_bt sentry_decide_core behaviortree_cpp::behaviortree_cpp)
add_custom_command(
  OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/nodes_model.xml
  COMMAND $<TARGET_FILE:sentry_decide_bt_models> ${CMAKE_CURRENT_BINARY_DIR}/nodes_model.xml
  DEPENDS sentry_decide_bt_models
  COMMENT "Exporting behavior-tree node port model"
  VERBATIM)
add_custom_target(sentry_decide_bt_model ALL
  DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/nodes_model.xml)
install(TARGETS sentry_decide_bt_models RUNTIME DESTINATION lib/${PROJECT_NAME})
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/nodes_model.xml DESTINATION share/${PROJECT_NAME}/trees)

ament_package()
