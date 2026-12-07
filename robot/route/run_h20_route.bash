#!/bin/bash
set -eo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "$HERE/../.." && pwd)"
[[ $# -ge 2 && -f "$2" ]] || { echo 'Usage: run_h20_route.bash isolated|real /absolute/map.yaml [--real-motion-approved]'; exit 2; }
case "$1" in
 isolated) CONNECT=false;;
 real) [[ "${3:-}" == --real-motion-approved ]] || { echo 'Explicit real motion opt-in required'; exit 2; }; CONNECT=true;;
 *) exit 2;;
esac
source /opt/ros/humble/setup.bash
[[ -f "$ROOT/robot_ws/install/local_setup.bash" ]] || { echo 'Run ./deploy/build.sh robot first'; exit 3; }
source "$ROOT/robot_ws/install/local_setup.bash"
if [[ "$CONNECT" == true ]]; then
  export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="file://$ROOT/config/cyclonedds_robot.xml"
  unset ROS_LOCALHOST_ONLY
  [[ -f "$ROOT/config/cyclonedds_robot.xml" ]] || { echo 'Run deploy/configure_robot.py first'; exit 3; }
else
  export ROS_DOMAIN_ID=103 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset CYCLONEDDS_URI
fi
export ROS_LOG_DIR="$HERE/logs" ROS_HOME="$HERE/ros_home" PYTHONPYCACHEPREFIX="$HERE/pycache" TMPDIR="$HERE/tmp"
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME" "$PYTHONPYCACHEPREFIX" "$TMPDIR"
python3 - <<'PY'
from pathlib import Path
import os
if os.environ.get('ROS_DOMAIN_ID') == '0':
 assert int(Path('/proc/sys/net/core/rmem_max').read_text())>=8388608,'Configured receive buffer unavailable'
names={'amcl','map_server','planner_server','controller_server','sport_state_to_odom','cmd_vel_to_sport_mode','checked_planner.py','path_preview.py','rviz_goal_session.py','b2w_pointcloud_repack','speed_adapter_node.py','nav_command_gate.py'}
for p in Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try:args=[v.decode(errors='replace') for v in (p/'cmdline').read_bytes().split(bytes([0])) if v]
 except OSError:continue
 if any(Path(v).name in names for v in args[:2]):raise SystemExit('Existing navigation process; not stopping it: '+p.name)
PY
echo "Route navigation: connect_robot=$CONNECT. No auto initialpose or goal."
ros2 launch "$HERE/navigation.launch.py" map:="$2" connect_robot:="$CONNECT" enable_straight_escape:="${B2W_STRAIGHT_ESCAPE_ENABLED:-false}"
