"""Shared static-map localization for the B2W navigation entry.

The parent starts sport_state_to_odom and sport_odom_to_tf as the sole
odom->base_link owner. AMCL owns map->odom. Two scan projections separate
localization from ground-relative obstacle detection. No control publisher
is started by this localization launch itself.
"""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def validate_map_file(map_file):
    """Reject missing map inputs before starting any ROS nodes."""
    map_file = Path(map_file).expanduser()
    if not map_file.is_absolute():
        raise ValueError("map must be an absolute occupancy-grid YAML path")
    if not map_file.is_file():
        raise FileNotFoundError(f"occupancy-grid YAML not found: {map_file}")
    with map_file.open(encoding="utf-8") as stream:
        metadata = yaml.safe_load(stream)
    if not isinstance(metadata, dict) or not isinstance(metadata.get("image"), str):
        raise ValueError(f"occupancy-grid YAML has no image: {map_file}")
    image_file = Path(metadata["image"]).expanduser()
    if not image_file.is_absolute():
        image_file = map_file.parent / image_file
    if not image_file.is_file():
        raise FileNotFoundError(f"occupancy-grid image not found: {image_file}")
    resolution = metadata.get("resolution")
    if not isinstance(resolution, (int, float)) or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError(f"occupancy-grid resolution must be positive: {map_file}")
    origin = metadata.get("origin")
    if not isinstance(origin, list) or len(origin) != 3 or not all(
        isinstance(value, (int, float)) and math.isfinite(value) for value in origin
    ):
        raise ValueError(f"occupancy-grid origin must be [x, y, yaw]: {map_file}")
    return str(map_file.resolve())


def _validate_map(context):
    return [SetLaunchConfiguration(
        "validated_map", validate_map_file(LaunchConfiguration("map").perform(context))
    )]


def _robot_description():
    # The .xacro suffix is historical: this file contains plain URDF, and H20
    # does not have the xacro executable. Reject later xacro substitutions.
    path = Path(get_package_share_directory("b2w_description")) / "urdf" / "b2w.urdf.xacro"
    xml = path.read_text(encoding="utf-8")
    root = ET.fromstring(xml)
    xacro_namespace = "{http://www.ros.org/wiki/xacro}"
    if root.tag != "robot" or any(
        element.tag.startswith(xacro_namespace) or
        any(key.startswith(xacro_namespace) for key in element.attrib)
        for element in root.iter()
    ) or "${" in xml or "$(" in xml:
        raise ValueError(f"robot description must be plain URDF: {path}")
    return xml


def generate_launch_description():
    amcl_config = PathJoinSubstitution([
        FindPackageShare("b2w_localization"), "config", "amcl.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("map"),
        DeclareLaunchArgument("pointcloud_input_topic", default_value="/points"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("scan_queue_size", default_value="50"),
        DeclareLaunchArgument("scan_max_cloud_age_sec", default_value="0.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_validate_map),
        Node(
            package="nav2_map_server", executable="map_server", name="map_server",
            output="screen", parameters=[{
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                "yaml_filename": LaunchConfiguration("validated_map"),
            }],
        ),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            name="robot_state_publisher", output="screen",
            parameters=[{"robot_description": ParameterValue(
                _robot_description(), value_type=str
            ), "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution([
                FindPackageShare("b2w_pointcloud_utils"), "launch",
                "pointcloud_to_laserscan.launch.py",
            ])]),
            launch_arguments={
                "input_topic": LaunchConfiguration("pointcloud_input_topic"),
                "output_topic": LaunchConfiguration("scan_topic"),
                "queue_size": LaunchConfiguration("scan_queue_size"),
                "max_cloud_age_sec": LaunchConfiguration("scan_max_cloud_age_sec"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }.items(),
        ),
        Node(
            package="b2w_pointcloud_utils", executable="reliable_pointcloud_to_laserscan",
            name="localization_pointcloud_to_laserscan", output="screen",
            parameters=[{**yaml.safe_load(((Path(get_package_share_directory('b2w_pointcloud_utils')) / 'config/pointcloud_to_laserscan.yaml')).read_text())["pointcloud_to_laserscan"]["ros__parameters"],
                         "ground_relative_height": False, "queue_size": 1, "max_cloud_age_sec": 0.35}],
            remappings=[("cloud_in", LaunchConfiguration("pointcloud_input_topic")), ("scan", "/scan_localization")],
        ),
        Node(
            package="b2w_localization", executable="tf_body_odom_publisher.py",
            name="tf_body_odom_publisher", output="screen",
            parameters=[{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
        ),
        Node(
            package="nav2_amcl", executable="amcl", name="amcl",
            output="screen", remappings=[("scan", "/scan_localization")], parameters=[amcl_config, {
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
            }],
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_localization", output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                "autostart": True,
                "node_names": ["map_server", "amcl"],
            }],
        ),
    ])
