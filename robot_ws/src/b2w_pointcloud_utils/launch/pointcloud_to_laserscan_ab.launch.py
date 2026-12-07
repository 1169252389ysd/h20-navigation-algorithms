"""Static, no-motion A/B of stock Humble and Reliable cloud readers.

Both readers get the same conversion parameters and /points input. Keep an
active BestEffort subscriber on each scan output: the stock node only starts
its pointcloud subscriber when its scan output has a subscriber.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('b2w_pointcloud_utils'),
        'config', 'pointcloud_to_laserscan.yaml')
    with open(config, encoding='utf-8') as stream:
        parameters = yaml.safe_load(stream)['pointcloud_to_laserscan']['ros__parameters']

    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/points'),
        DeclareLaunchArgument('official_scan_topic', default_value='/scan_official'),
        DeclareLaunchArgument('reliable_scan_topic', default_value='/scan_reliable'),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan_official',
            output='screen',
            parameters=[parameters],
            remappings=[
                ('cloud_in', LaunchConfiguration('input_topic')),
                ('scan', LaunchConfiguration('official_scan_topic')),
            ],
        ),
        Node(
            package='b2w_pointcloud_utils',
            executable='reliable_pointcloud_to_laserscan',
            name='pointcloud_to_laserscan_reliable',
            output='screen',
            parameters=[parameters],
            remappings=[
                ('cloud_in', LaunchConfiguration('input_topic')),
                ('scan', LaunchConfiguration('reliable_scan_topic')),
            ],
        ),
    ])
