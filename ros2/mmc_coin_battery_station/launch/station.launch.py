from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("mmc_coin_battery_station")
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=share + "/config/ros_observe.json"),
            DeclareLaunchArgument("mode", default_value="hardware"),
            Node(
                package="mmc_coin_battery_station",
                executable="station-node",
                arguments=[
                    "--config",
                    LaunchConfiguration("config"),
                    "--discovery-mode",
                    LaunchConfiguration("mode"),
                ],
                output="screen",
            ),
        ]
    )
