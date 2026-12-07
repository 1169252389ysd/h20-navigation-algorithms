#!/usr/bin/env bash
set -euo pipefail
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 ]] || { echo 'Requires Ubuntu 22.04 and ROS 2 Humble.'; exit 2; }
[[ -f /opt/ros/humble/setup.bash ]] || { echo 'Install ROS 2 Humble from the official ROS repository first; see README.'; exit 2; }
sudo apt-get update
sudo apt-get install -y build-essential cmake git python3-colcon-common-extensions \
  python3-rosdep python3-pip python3-numpy python3-scipy python3-yaml python3-pil \
  python3-paramiko python3-pytest qtbase5-dev gnome-terminal \
  x11-utils gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  ros-humble-ros2bag ros-humble-rosbag2-storage-default-plugins ros-humble-rosbag2-compression-zstd \
  ros-humble-rosidl-default-generators ros-humble-ament-cmake \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-smac-planner \
  ros-humble-nav2-dwb-controller ros-humble-rviz2 ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rmw-fastrtps-cpp ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher ros-humble-tf2-geometry-msgs
ROOT=$(cd -- "$(dirname -- "$0")/.." && pwd)
mkdir -p "$ROOT/runtime"
dpkg-query -W -f='${Package}\t${Version}\n' 'ros-humble-*' > "$ROOT/runtime/ros-packages.tsv"
echo 'Dependencies installed. Next: ./deploy/build.sh operator|robot|all'
