# 27BT_UC 五进程启动（对齐 BBT 架构）：A/B/C/D 及 autoaim_bridge 各自独立进程，任一退出拉停整栈。
# D（sentry_decide）经话题与 A/B/C 交互，不再进程内托管 A/C。
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("sentry_decide")
    default_config = os.path.join(share, "config", "decision.yaml")

    own_team = LaunchConfiguration("own_team")
    config_file = LaunchConfiguration("config_file")
    nav_config = LaunchConfiguration("nav_config")
    data_source = LaunchConfiguration("data_source")

    def shutdown_on_exit(node):
        def stop_stack(event, context):
            return [Shutdown(reason=f"{node.node_executable} exited with code {event.returncode}")]
        return RegisterEventHandler(OnProcessExit(target_action=node, on_exit=stop_stack))

    referee = Node(
        package="sentry_decide",
        executable="referee_executor_node",
        name="referee_executor",
        output="screen",
        parameters=[{"own_team": own_team}],
    )
    navigation = Node(
        package="sentry_decide",
        executable="navigation_executor_node",
        name="navigation_executor",
        output="screen",
        parameters=[{"config": nav_config}],
    )
    aim = Node(
        package="sentry_decide",
        executable="aim_executor_node",
        name="aim_executor",
        output="screen",
    )
    autoaim_bridge_config = os.path.join(
        get_package_share_directory("ros2_libxr"), "config", "autoaim_bridge.yaml")
    autoaim_bridge = Node(
        package="ros2_libxr",
        executable="autoaim_bridge_node",
        name="autoaim_bridge",
        output="screen",
        parameters=[autoaim_bridge_config],
    )
    decision = Node(
        package="sentry_decide",
        executable="sentry_decide_node",
        name="sentry_decide",
        output="screen",
        parameters=[
            {"config_file": config_file},
            {"own_team": own_team},
            {"data_source": data_source},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("own_team", description="red or blue (required)"),
            DeclareLaunchArgument("config_file", default_value=default_config,
                                  description="D decision config yaml"),
            DeclareLaunchArgument("nav_config", default_value=config_file,
                                  description="B decision config yaml (defaults to config_file)"),
            DeclareLaunchArgument("data_source", default_value="real", description="sim | real"),
            referee,
            navigation,
            aim,
            autoaim_bridge,
            decision,
            shutdown_on_exit(referee),
            shutdown_on_exit(navigation),
            shutdown_on_exit(aim),
            shutdown_on_exit(autoaim_bridge),
            shutdown_on_exit(decision),
        ]
    )
