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
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rm2027_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# 纯逻辑库：不依赖 ROS，训练环境也可以直接链接
add_library(sentry_decide_core src/core.cpp src/rule_planner.cpp src/observation_wire.cpp)
target_include_directories(sentry_decide_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 配置加载（yaml-cpp，不依赖 ROS）
add_library(sentry_decide_config src/config_loader.cpp)
target_link_libraries(sentry_decide_config PUBLIC sentry_decide_core yaml-cpp)

# 行为树节点
add_library(sentry_referee_client src/referee_client.cpp)
target_include_directories(sentry_referee_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sentry_referee_client rclcpp rm2027_interfaces)
add_library(sentry_decide_bt src/bt_nodes.cpp src/application.cpp)
target_link_libraries(sentry_decide_bt PUBLIC
  sentry_referee_client
  sentry_decide_core
  behaviortree_cpp::behaviortree_cpp)

# ROS 适配层（占位接口，契约见 ports_adapter.hpp 顶部）
add_library(sentry_decide_ros src/ports_adapter.cpp)
target_link_libraries(sentry_decide_ros sentry_decide_core sentry_referee_client)
ament_target_dependencies(sentry_decide_ros rclcpp std_msgs geometry_msgs nav_msgs rm2027_interfaces)

# A 常驻执行器：由统一程序长期持有，另提供独立调试入口。
add_library(sentry_referee_executor src/referee_executor.cpp src/referee_state.cpp)
target_include_directories(sentry_referee_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sentry_referee_executor rclcpp rm2027_interfaces)
add_executable(referee_executor_node src/referee_executor_main.cpp)
target_link_libraries(referee_executor_node sentry_referee_executor)
ament_target_dependencies(referee_executor_node rclcpp rm2027_interfaces)

# 可执行节点
add_executable(sentry_decide_node src/main.cpp)
target_link_libraries(sentry_decide_node
  sentry_decide_bt
  sentry_decide_core
  sentry_decide_config
  sentry_decide_ros
  sentry_referee_executor
  behaviortree_cpp::behaviortree_cpp)
ament_target_dependencies(sentry_decide_node rclcpp std_msgs std_srvs ament_index_cpp rm2027_interfaces)

install(TARGETS sentry_decide_core sentry_decide_config sentry_decide_bt sentry_decide_ros
  sentry_referee_executor
  sentry_referee_client
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS sentry_decide_node referee_executor_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY trees config DESTINATION share/${PROJECT_NAME})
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

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(sentry_application_lifecycle_test test/application_lifecycle_test.cpp)
  target_link_libraries(sentry_application_lifecycle_test sentry_decide_bt sentry_referee_executor)
  target_compile_definitions(sentry_application_lifecycle_test PRIVATE
    SENTRY_MAIN_TREE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/trees/main.xml")
  add_test(NAME application_lifecycle_test COMMAND sentry_application_lifecycle_test)
  set_tests_properties(application_lifecycle_test PROPERTIES TIMEOUT 15
    ENVIRONMENT "ROS_DOMAIN_ID=196;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  add_test(NAME referee_executor_integration_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/referee_executor_integration_test.py
    $<TARGET_FILE:referee_executor_node>)
  set_tests_properties(referee_executor_integration_test PROPERTIES TIMEOUT 20
    ENVIRONMENT "ROS_DOMAIN_ID=198;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  add_test(NAME decision_node_integration_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/node_integration_test.py $<TARGET_FILE:sentry_decide_node>)
  set_tests_properties(decision_node_integration_test PROPERTIES TIMEOUT 20)
  add_test(NAME inference_contract_test COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/inference_contract_test.py)
  add_executable(sentry_decide_ports_tests test/ports_regression_test.cpp)
  target_link_libraries(sentry_decide_ports_tests sentry_decide_ros sentry_referee_executor)
  ament_target_dependencies(sentry_decide_ports_tests rclcpp std_msgs nav_msgs geometry_msgs rm2027_interfaces)
  add_test(NAME sentry_decide_ports_test COMMAND sentry_decide_ports_tests)
  set_tests_properties(sentry_decide_ports_test PROPERTIES TIMEOUT 15 ENVIRONMENT "ROS_DOMAIN_ID=197;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  add_executable(sentry_decide_blackboard_tests test/blackboard_test.cpp)
  target_link_libraries(sentry_decide_blackboard_tests sentry_decide_bt behaviortree_cpp::behaviortree_cpp)
  target_compile_definitions(sentry_decide_blackboard_tests PRIVATE
    SENTRY_MAIN_TREE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/trees/main.xml")
  add_test(NAME sentry_decide_blackboard_test COMMAND sentry_decide_blackboard_tests)

  add_executable(sentry_decide_regression_tests test/regression_test.cpp)
  target_link_libraries(sentry_decide_regression_tests sentry_decide_core sentry_decide_bt behaviortree_cpp::behaviortree_cpp)
  add_test(NAME sentry_decide_regression_test COMMAND sentry_decide_regression_tests)

  add_executable(sentry_decide_rule_tests test/rule_planner_test.cpp)
  target_link_libraries(sentry_decide_rule_tests sentry_decide_core)
  add_test(NAME sentry_decide_rule_test COMMAND sentry_decide_rule_tests)

  add_executable(sentry_decide_tests test/core_test.cpp)
  target_link_libraries(sentry_decide_tests sentry_decide_core sentry_decide_bt
    behaviortree_cpp::behaviortree_cpp)
  add_test(NAME sentry_decide_core_test COMMAND sentry_decide_tests)

  add_executable(sentry_decide_config_tests test/config_test.cpp)
  target_link_libraries(sentry_decide_config_tests sentry_decide_config)
  add_test(NAME sentry_decide_config_test COMMAND sentry_decide_config_tests)

  add_executable(sentry_decide_tunnel_tests test/tunnel_test.cpp)
  target_link_libraries(sentry_decide_tunnel_tests sentry_decide_core sentry_decide_bt
    behaviortree_cpp::behaviortree_cpp)
  add_test(NAME sentry_decide_tunnel_test COMMAND sentry_decide_tunnel_tests)
endif()

ament_package()
