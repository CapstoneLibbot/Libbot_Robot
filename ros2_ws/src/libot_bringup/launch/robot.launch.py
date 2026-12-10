import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the physical robot interfaces required by localization/Nav2."""

    description_launch = os.path.join(
        get_package_share_directory("libot_description"),
        "launch",
        "description.launch.py",
    )
    collision_monitor_launch = os.path.join(
        get_package_share_directory("libot_bringup"),
        "launch",
        "collision_monitor.launch.py",
    )
    foxglove_bridge_launch = os.path.join(
        get_package_share_directory("libot_bringup"),
        "launch",
        "foxglove_bridge.launch.py",
    )

    bringup_share = get_package_share_directory("libot_bringup")
    stm32_params_file = os.path.join(bringup_share, "config", "stm32_bridge.yaml")
    ekf_params_file = os.path.join(bringup_share, "config", "ekf.yaml")
    twist_mux_params_file = os.path.join(bringup_share, "config", "twist_mux.yaml")

    lidar_port = LaunchConfiguration("lidar_port")
    stm32_port = LaunchConfiguration("stm32_port")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_ekf = LaunchConfiguration("use_ekf")
    start_workflow_app = LaunchConfiguration("start_workflow_app")
    robot_app_path = LaunchConfiguration("robot_app_path")
    start_foxglove_bridge = LaunchConfiguration("start_foxglove_bridge")
    foxglove_port = LaunchConfiguration("foxglove_port")
    return LaunchDescription([
        DeclareLaunchArgument(
            "lidar_port",
            default_value="/dev/rplidar",
            description="Serial device used by the RPLIDAR",
        ),
        DeclareLaunchArgument(
            "stm32_port",
            default_value="/dev/serial0",
            description="Serial device used by the STM32 bridge",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use the simulation clock",
        ),
        DeclareLaunchArgument(
            "use_ekf",
            default_value="true",
            description="Fuse /odom and /imu/data via robot_localization EKF",
        ),
        DeclareLaunchArgument(
            "start_workflow_app",
            default_value="true",
            description="Start the Python workflow app with MQTT for backend commands",
        ),
        DeclareLaunchArgument(
            "robot_app_path",
            default_value="/ros2_ws/robot_app/main.py",
            description="Absolute path to robot_app/main.py",
        ),
        DeclareLaunchArgument(
            "start_foxglove_bridge",
            default_value="true",
            description="Start the read-only Foxglove WebSocket bridge",
        ),
        DeclareLaunchArgument(
            "foxglove_port",
            default_value="8765",
            description="Network port used by Foxglove Studio on the robot network",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(description_launch),
        ),
        Node(
            package="sllidar_ros2",
            executable="sllidar_node",
            name="sllidar_node",
            output="screen",
            respawn=True,
            respawn_delay=3.0,
            parameters=[{
                "channel_type": "serial",
                "serial_port": lidar_port,
                "serial_baudrate": 115200,
                "frame_id": "laser",
                "inverted": False,
                "angle_compensate": True,
                "use_sim_time": use_sim_time,
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(collision_monitor_launch),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(foxglove_bridge_launch),
            launch_arguments={
                "port": foxglove_port,
                "use_sim_time": use_sim_time,
            }.items(),
            condition=IfCondition(start_foxglove_bridge),
        ),
        Node(
            package="twist_mux",
            executable="twist_mux",
            name="twist_mux",
            output="screen",
            respawn=True,
            respawn_delay=3.0,
            parameters=[
                twist_mux_params_file,
                {"use_sim_time": use_sim_time},
            ],
            remappings=[("cmd_vel_out", "/cmd_vel")],
        ),
        Node(
            package="libbot_stm32",
            executable="stm32_bridge",
            name="stm32_bridge",
            output="screen",
            respawn=True,
            respawn_delay=3.0,
            parameters=[
                stm32_params_file,
                {
                    "port": stm32_port,
                    "baudrate": 115200,
                    "cmd_vel_topic": "/cmd_vel_safe",
                    "publish_tf": ParameterValue(
                        PythonExpression([
                            "'false' if '", use_ekf, "'.lower() == 'true' else 'true'"
                        ]),
                        value_type=bool,
                    ),
                    "use_sim_time": use_sim_time,
                },
            ],
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            respawn=True,
            respawn_delay=3.0,
            parameters=[
                ekf_params_file,
                {"use_sim_time": use_sim_time},
            ],
            condition=IfCondition(use_ekf),
        ),
        ExecuteProcess(
            cmd=[sys.executable, robot_app_path],
            name="libot_workflow_app",
            output="screen",
            condition=IfCondition(start_workflow_app),
        ),
    ])
