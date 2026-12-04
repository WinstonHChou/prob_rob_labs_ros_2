import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    package_dir = get_package_share_directory('prob_rob_labs')
    default_map = os.path.join(
        package_dir, 'config', 'landmark_map.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='set to true for simulation'),
        DeclareLaunchArgument('map_path', default_value=default_map,
                              description='Path to the landmark map YAML file'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('prob_rob_labs'),
                    'launch', 
                    'turtlebot3_among_landmarks_launch.py'
                )
            ),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', '0', '--y', '0', '--z', '0', 
                        '--yaw', '0', '--pitch', '0', '--roll', '0', 
                        '--frame-id', 'world', '--child-frame-id', 'map']
        ),
        Node(
            package='prob_rob_labs',
            executable='ekf_localization',
            name='ekf_localization',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'map_path': LaunchConfiguration('map_path'),
            }],
        ),
        Node(
            package='prob_rob_labs',
            executable='ekf_error',
            name='ekf_error',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
        Node(
            package='prob_rob_labs',
            executable='map_odom_broadcaster',
            name='map_odom_broadcaster',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
