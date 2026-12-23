from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    bringup_share = get_package_share_directory('libot_bringup')
    description_share = get_package_share_directory('libot_description')

    # =========================
    # SLAM Toolbox launch
    # =========================
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch',
        'online_async_launch.py'
    )

    description_launch = os.path.join(
        description_share,
        'launch',
        'description.launch.py'
    )

    collision_monitor_launch = os.path.join(
        bringup_share,
        'launch',
        'collision_monitor.launch.py'
    )

    slam_params_file = os.path.join(
        bringup_share,
        'config',
        'mapper_params_online_async.yaml'
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_hardware',
            default_value='true',
            description='Start robot sensors and base; set false when robot_control.launch.py owns hardware.',
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the ROS simulated clock when mapping in Gazebo.',
        ),

        DeclareLaunchArgument(
            'lidar_port',
            default_value='/dev/rplidar',
            description='Serial device used by the RPLIDAR'
        ),
        DeclareLaunchArgument(
            'stm32_port',
            default_value='/dev/serial0',
            description='Serial device used by the STM32 bridge'
        ),

        # Publish the fixed URDF chain exactly once:
        # base_footprint -> base_link -> laser.
        GroupAction(condition=IfCondition(LaunchConfiguration('use_hardware')), actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(description_launch)),
            Node(
                package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
                output='screen', respawn=True, respawn_delay=3.0,
                parameters=[{
                    'channel_type': 'serial', 'serial_port': LaunchConfiguration('lidar_port'),
                    'serial_baudrate': 115200, 'frame_id': 'laser', 'inverted': False,
                    'angle_compensate': True,
                }],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(collision_monitor_launch),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                }.items(),
            ),
            Node(
                package='libbot_stm32', executable='stm32_bridge', name='stm32_bridge',
                output='screen',
                parameters=[{
                    'port': LaunchConfiguration('stm32_port'),
                    'baudrate': 115200,
                    'cmd_vel_topic': '/cmd_vel_safe',
                    'use_sim_time': False,
                }],
            ),
        ]),

        # =========================
        # SLAM Toolbox (managed deterministically by nav2_lifecycle_manager so it
        # never gets stuck in inactive [2] if OnStateTransition misses an event)
        # =========================
        TimerAction(
            period=1.5,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(slam_launch),
                    launch_arguments={
                        'slam_params_file': slam_params_file,
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'use_lifecycle_manager': 'true',
                    }.items()
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_slam',
                    output='screen',
                    parameters=[{
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'autostart': True,
                        'bond_timeout': 0.0,
                        'node_names': ['slam_toolbox'],
                    }],
                ),
            ]
        ),
    ])
