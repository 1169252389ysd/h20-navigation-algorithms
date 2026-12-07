#!/usr/bin/env python3
"""Offline installation checks. Does not contact or command a robot."""
import argparse
import importlib
import sys
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('role', choices=['operator', 'robot'])
    parser.add_argument('--map', type=Path, required=True)
    args = parser.parse_args()
    for name in ['rclpy', 'yaml', 'numpy', 'scipy', 'PIL', 'paramiko']:
        importlib.import_module(name)
    packages = ['nav2_controller', 'nav2_smac_planner', 'nav2_bt_navigator', 'rmw_cyclonedds_cpp']
    if args.role == 'operator':
        packages += ['rviz2', 'daohang_rviz_panel']
    else:
        packages += ['unitree_api', 'unitree_go', 'b2w_control_bridge', 'b2w_turn_bridge',
                     'b2w_safety', 'b2w_description', 'b2w_localization',
                     'b2w_pointcloud_utils', 'airy_lio_sam_adapter', 'b2w_terminal_dwb']
    for package in packages:
        prefix = get_package_prefix(package)
        print(f'{package}: {prefix}')
        if package.startswith('b2w_') or package in ['unitree_api', 'unitree_go', 'airy_lio_sam_adapter', 'daohang_rviz_panel']:
            expected = ROOT / ('rviz_plugin/install' if package == 'daohang_rviz_panel' else 'robot_ws/install')
            if not Path(prefix).is_relative_to(expected):
                raise RuntimeError(f'{package} is shadowed by another workspace; source this repository in a new terminal')
    plugins = Path(get_package_share_directory('nav2_controller'))/'plugins.xml'
    if 'nav2_controller::PoseProgressChecker' not in plugins.read_text():
        raise RuntimeError('Nav2 is too old: PoseProgressChecker is required; update ROS Humble packages')
    metadata = yaml.safe_load(args.map.read_text())
    image = args.map.parent/metadata['image']
    if not image.is_file():
        raise FileNotFoundError(image)
    if args.role == 'robot':
        for package, executable in [('b2w_control_bridge', 'sport_state_to_odom'),
                                    ('b2w_turn_bridge', 'cmd_vel_to_sport_mode'),
                                    ('b2w_safety', 'safety_monitor'),
                                    ('b2w_pointcloud_utils', 'reliable_pointcloud_to_laserscan'),
                                    ('airy_lio_sam_adapter', 'b2w_pointcloud_repack')]:
            path = Path(get_package_prefix(package))/'lib'/package/executable
            if not path.is_file(): raise FileNotFoundError(path)
    print('PASS: offline dependencies and map inputs present. Robot/network/physical readiness not tested.')

if __name__ == '__main__':
    main()
