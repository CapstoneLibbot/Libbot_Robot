import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("libot_bringup")
    mapping_launch = os.path.join(bringup_share, "launch", "mapping.launch.py")
    navigation_launch = os.path.join(bringup_share, "launch", "navigation.launch.py")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument("use_hardware", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mapping_launch),
            launch_arguments={
                "use_hardware": LaunchConfiguration("use_hardware"),
                "use_sim_time": use_sim_time,
            }.items(),
        ),
        # SLAM starts after its sensor delay; wait for its first map and TF
        # before activating Nav2's global costmap.
        TimerAction(
            period=15.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(navigation_launch),
                    launch_arguments={
                        "use_hardware": "false",
                        "use_sim_time": use_sim_time,
                        "use_slam": "true",
                        "use_rviz": "false",
                        "autostart_navigation": "true",
                        "controller_vx_max": "0.20",
                        "controller_vx_std": "0.10",
                        "controller_vy_max": "0.10",
                        "controller_vy_std": "0.05",
                    }.items(),
                )
            ],
        ),
        Node(
            package="libot_bringup",
            executable="frontier_explorer.py",
            name="frontier_explorer",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
    ])
