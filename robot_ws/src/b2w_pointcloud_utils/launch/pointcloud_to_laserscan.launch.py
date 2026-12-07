# b2w_custom_nav_ws/src/b2w_pointcloud_utils/launch/pointcloud_to_laserscan.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('b2w_pointcloud_utils'),
        'config',
        'pointcloud_to_laserscan.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/points'),
        DeclareLaunchArgument('output_topic', default_value='/scan'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('queue_size', default_value='50'),
        DeclareLaunchArgument('max_cloud_age_sec', default_value='0.0'),
        Node(
            package='b2w_pointcloud_utils',
            executable='reliable_pointcloud_to_laserscan',
            name='pointcloud_to_laserscan',
            output='screen',
            parameters=[config, {'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool),
                'queue_size': ParameterValue(LaunchConfiguration('queue_size'), value_type=int),
                'max_cloud_age_sec': ParameterValue(LaunchConfiguration('max_cloud_age_sec'), value_type=float)}],
            remappings=[
                ('cloud_in', LaunchConfiguration('input_topic')),
                ('scan', LaunchConfiguration('output_topic'))
            ]
        )
    ])
