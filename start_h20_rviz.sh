#!/usr/bin/env bash
# Operator entry: SSH start/reuse H20, wait for map, then local RViz. No auto goals.
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "$0")" && pwd)
MODE=${1:---preview}
UI_ONLY=${2:-}
case "$MODE" in --preview|--execute|--recover|--check|--status) ;; *) echo 'Usage: ./start_h20_rviz.sh [--preview|--execute|--recover|--check|--status] [--ui-only|--manual-localize]'; exit 2;; esac
[[ -z "$UI_ONLY" || "$UI_ONLY" == --ui-only || "$UI_ONLY" == --manual-localize ]] || { echo 'Unknown option'; exit 2; }
[[ "$MODE" != --recover || -z "$UI_ONLY" ]] || { echo '--recover does not accept a second option'; exit 2; }
if [[ "$MODE" == --status ]]; then exec python3 "$ROOT/scripts/h20_navigation_session.py" status; fi
source /opt/ros/humble/setup.bash
[[ -f "$ROOT/rviz_plugin/install/setup.bash" ]] || { echo 'Build rviz_plugin first.'; exit 2; }
source "$ROOT/rviz_plugin/install/setup.bash"
RUN="$ROOT/runtime/operator"
mkdir -p "$RUN"
if [[ "$MODE" == --check ]]; then
 python3 - "$ROOT" <<'PY'
import ast,sys,yaml
from pathlib import Path
p=Path(sys.argv[1]);ast.parse((p/'scripts/h20_mission_ui.py').read_text());c=yaml.safe_load((p/'rviz/h20_navigation.rviz').read_text())
assert c['Panels'][0]['H20Mode'] is True
v=c['Visualization Manager'];assert v['Global Options']['Fixed Frame']=='map'
assert {t.get('Topic',{}).get('Value') for t in v['Tools']} <= {None,'/b2w_ui/clicked_point','/b2w_ui/goal_pose','/initialpose'}
ast.parse((p/'scripts/h20_navigation_session.py').read_text())
ast.parse((p/'scripts/h20_auto_localize.py').read_text())
ast.parse((p/'scripts/h20_relocalize.py').read_text())
ast.parse((p/'scripts/h20_scan_match.py').read_text())
ast.parse((p/'scripts/h20_endpoint_audit.py').read_text())
print('H20 UI config valid; selection topics isolated from immediate motion topics.')
PY
 exit
fi
exec 9>"$RUN/ui.lock"
flock -n 9 || { echo 'H20 UI already running. Close that UI before starting another.'; exit 2; }
HOST=$(PYTHONPATH="$ROOT/scripts" python3 -c "from h20_navigation_session import HOST; print(HOST)")
IFACE=$(ip route get "$HOST" | awk '{for(i=1;i<=NF;i++) if($i=="dev") {print $(i+1);exit}}')
[[ -n "$IFACE" && "$IFACE" != lo ]] || { echo 'No network route to H20.'; exit 2; }
python3 - "$RUN/cyclonedds_viewer.xml" "$IFACE" "$HOST" <<'PY'
import sys,xml.etree.ElementTree as E
r=E.Element('CycloneDDS');d=E.SubElement(r,'Domain',Id='any');g=E.SubElement(d,'General');interfaces=E.SubElement(g,'Interfaces');E.SubElement(interfaces,'NetworkInterface',name=sys.argv[2]);E.SubElement(g,'AllowMulticast').text='true'
discovery=E.SubElement(d,'Discovery');E.SubElement(discovery,'ParticipantIndex').text='auto';E.SubElement(discovery,'MaxAutoParticipantIndex').text='64';peers=E.SubElement(discovery,'Peers');E.SubElement(peers,'Peer',Address=sys.argv[3]);E.ElementTree(r).write(sys.argv[1])
PY
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="file://$RUN/cyclonedds_viewer.xml"
unset ROS_LOCALHOST_ONLY
export ROS_LOG_DIR="$RUN/ros_logs"
# Bound Mesa software-renderer workers on laptops; does not alter H20.
export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
if [[ "$MODE" == --recover ]]; then
 echo '恢复导航：机器人必须已停稳、现场看护且遥控器可用。仅停止本入口记录的H20导航会话，再重新定位；不会自动执行旧航点。'
 python3 "$ROOT/scripts/h20_navigation_session.py" stop-owned
 MODE=--execute
fi
if [[ "$UI_ONLY" != --ui-only ]] && python3 "$ROOT/scripts/h20_queue_client.py"; then
 echo 'H20 正在执行机载队列，直接连接已有任务。'
elif [[ "$UI_ONLY" != --ui-only ]]; then
 echo '连接H20并检查导航服务；默认尝试一次可靠匹配初始化，不发送运动目标。'
 python3 "$ROOT/scripts/h20_navigation_session.py" ensure
 python3 "$ROOT/scripts/h20_navigation_session.py" wait-map
 if [[ "$UI_ONLY" != --manual-localize ]]; then
  AUTO_RUN="$RUN/localization_$(date +%Y%m%d_%H%M%S)_$$"
  python3 "$ROOT/scripts/h20_auto_localize.py" --output "$AUTO_RUN" || echo '自动定位未通过，保留手动定位入口；请勿开始行驶。'
 fi
fi
ARGS=(); [[ "$MODE" == --execute ]] && ARGS+=(--execute)
# Match the original panel's topic interface while separating robot goal topics.
REMAPS=()
for topic in command status waypoints waypoint_list paths full_path; do REMAPS+=(-r "/mission/$topic:=/b2w_ui/$topic"); done
python3 "$ROOT/scripts/h20_mission_ui.py" "${ARGS[@]}" > "$RUN/mission_ui.log" 2>&1 &
UI_PID=$!
python3 "$ROOT/scripts/render_rviz.py" "$ROOT/rviz/h20_navigation.rviz" "$RUN/h20_navigation.rviz"
rviz2 -d "$RUN/h20_navigation.rviz" --ros-args "${REMAPS[@]}" > "$RUN/rviz.log" 2>&1 &
RVIZ_PID=$!
(
 source "$ROOT/robot_ws/install/local_setup.bash"
 exec python3 "$ROOT/scripts/h20_front_camera.py"
) 9>&- > "$RUN/front_camera.log" 2>&1 &
CAMERA_PID=$!
RECORD_PID=
if [[ "$MODE" == --execute ]]; then
 (
   source "$ROOT/robot_ws/install/local_setup.bash"
   exec python3 "$ROOT/scripts/h20_record_navigation.py" "$RVIZ_PID"
 ) 9>&- &
 RECORD_PID=$!
fi
cleanup() {
 trap - EXIT INT TERM
 if [[ -n "$RECORD_PID" ]]; then kill -TERM "$RECORD_PID" 2>/dev/null || true; fi
 kill -TERM "$CAMERA_PID" 2>/dev/null || true
 kill -INT "$UI_PID" 2>/dev/null || true
 wait "$UI_PID" 2>/dev/null || true
 kill -TERM "$RVIZ_PID" 2>/dev/null || true
 for _ in {1..30}; do kill -0 "$RVIZ_PID" 2>/dev/null || break; sleep .1; done
 kill -KILL "$RVIZ_PID" 2>/dev/null || true
 wait "$RVIZ_PID" 2>/dev/null || true
 wait "$CAMERA_PID" 2>/dev/null || true
 if [[ -n "$RECORD_PID" ]]; then wait "$RECORD_PID" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
printf 'H20界面：%s\n1. 默认自动定位；失败时用2D Pose Estimate标当前位置和朝向。\n2. Publish Point添加航点；2D Goal Pose添加带朝向的航点。\n3. --execute模式下点击“执行当前航点”才开始运动；“停止”取消。\nH20 确认接收后，关闭界面或电脑断联仍继续；停止任务请点击“停止”。\n日志：%s\n' "$MODE" "$RUN"
wait -n "$UI_PID" "$RVIZ_PID"
