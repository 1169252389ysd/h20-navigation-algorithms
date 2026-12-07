#!/usr/bin/env bash
# Compile only; never starts a ROS node or connects to a robot.
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "$0")/.." && pwd)
ROLE=${1:-all}
case "$ROLE" in operator|robot|all) ;; *) echo 'Usage: deploy/build.sh operator|robot|all'; exit 2;; esac
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
if [[ "$ROLE" == operator ]]; then
  (cd "$ROOT/robot_ws" && colcon build --packages-select unitree_api --executor sequential)
else
  (cd "$ROOT/robot_ws" && colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON)
fi
if [[ "$ROLE" != robot ]]; then
  (cd "$ROOT/rviz_plugin" && colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release)
fi
