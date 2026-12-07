#!/usr/bin/env python3
"""Record the operator's RViz window and the navigation observation topics."""
import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo
import re
import signal
import subprocess
import time

from h20_record_archive import begin_recording, configured_root, finish_recording

ROOT = Path(__file__).resolve().parents[1]
TOPICS = """
/b2w_camera/front/image /b2w_camera/front/compressed /map /tf /tf_static
/amcl_pose /scan /scan_localization /b2w_nav/odom /b2w_nav/checked_plan
/b2w_nav/task_marker /b2w_nav/task_status /b2w_nav/navigation_valid
/b2w_nav/navigation_health /b2w_nav/path_status /b2w_nav/scan_gate_state
/b2w_nav/nav_gate_status /b2w_nav/adapter_status /b2w_nav/controller_hold
/b2w_nav/corridor_mode /b2w_nav/waypoint_queue/state
/b2w_ui/status /b2w_ui/waypoints /b2w_ui/waypoint_list /b2w_ui/paths /b2w_ui/full_path /b2w_ui/traveled_path
/local_plan /plan /local_costmap/costmap /local_costmap/costmap_updates
/local_costmap/published_footprint /robot_description /joint_states
""".split()


def observe_sport(filename):
    """Keep final commands out of the playable ROS bag. Time is local receipt time."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from unitree_api.msg import Request, Response

    rclpy.init(args=[])
    node = rclpy.create_node('h20_sport_observer')
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    with open(filename, 'x', buffering=1) as log:
        def receive(msg):
            identity = msg.header.identity
            if identity.api_id not in (1003, 1008):
                return
            record = dict(receipt_ns=time.time_ns(), id=identity.id, api=identity.api_id)
            if isinstance(msg, Request):
                record['request'] = msg.parameter
            else:
                record['response_code'] = msg.header.status.code
            print(json.dumps(record), file=log)

        node.create_subscription(Request, '/api/sport/request', receive, qos)
        node.create_subscription(Response, '/api/sport/response', receive, qos)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def rviz_window(pid):
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True, timeout=2)
    for xid in re.findall(r'^\s*(0x[0-9a-fA-F]+) ".*? - RViz\*?"', tree, re.MULTILINE):
        try:
            prop = subprocess.check_output(['xprop', '-id', xid, '_NET_WM_PID'], text=True, timeout=2)
            if prop.strip().endswith(f'= {pid}'):
                info = subprocess.check_output(['xwininfo', '-id', xid], text=True, timeout=2)
                if re.search(r'Map State:\s*IsViewable\b', info):
                    return str(int(xid, 16))
        except subprocess.CalledProcessError:
            continue  # Window disappeared between querying the tree and its properties.
    return None


class WindowVideo:
    def __init__(self, folder, log):
        self.folder = folder
        self.log = log
        self.child = None
        self.retry_at = 0.
        self.delay = 1.
        self.next_index = 0
        self.first_file = None
        self.started_at = 0.
        self.gap = False

    def event(self, message):
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='milliseconds')
        print(f'{stamp} {message}', file=self.log, flush=True)

    def retry(self, now, reason):
        if not self.gap:
            self.event(f'RViz 视频间断，等待恢复。{reason}')
            self.gap = True
        self.retry_at = now + self.delay
        self.delay = min(15., 2 * self.delay)

    def poll(self, pid, now):
        if self.child is not None:
            code = self.child.poll()
            if code is None:
                if self.first_file is not None:
                    try:
                        if self.first_file.stat().st_size:
                            self.event(f'RViz 视频已写入 {self.first_file.name}')
                            self.first_file = None
                            self.gap = False
                    except OSError:
                        pass  # splitmuxsink may not have opened the first file yet.
                if self.first_file is None and now - self.started_at >= 10.:
                    self.delay = 1.
                return
            self.child = None
            self.retry(now, f'视频采集进程退出，状态码 {code}')
            return
        if now < self.retry_at:
            return
        try:
            xid = rviz_window(pid)
            if xid is None:
                self.retry(now, '等待 RViz 窗口可见')
                return
            # One process can write many one-minute segments before an X11 error.
            for part in self.folder.glob('rviz_*.webm'):
                match = re.fullmatch(r'rviz_(\d+)\.webm', part.name)
                if match:
                    self.next_index = max(self.next_index, int(match[1]) + 1)
            index = self.next_index
            self.next_index += 1
            self.child = subprocess.Popen([
                'gst-launch-1.0', '-e', 'ximagesrc', f'xid={xid}', 'use-damage=false',
                '!', 'video/x-raw,framerate=10/1', '!', 'videoconvert', '!', 'videoscale',
                '!', 'video/x-raw,format=I420,width=1440,height=1080,pixel-aspect-ratio=1/1',
                '!', 'vp8enc', 'deadline=1', 'cpu-used=8', 'threads=3', 'target-bitrate=2800000',
                'keyframe-max-dist=20', '!', 'splitmuxsink', 'async-finalize=true', 'muxer-factory=webmmux',
                'max-size-time=60000000000', 'send-keyframe-requests=true', f'start-index={index}',
                f'location={self.folder}/rviz_%03d.webm'], stdin=subprocess.DEVNULL,
                stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
            self.first_file = self.folder / f'rviz_{index:03d}.webm'
            self.started_at = now
        except (OSError, subprocess.SubprocessError) as error:
            self.retry(now, str(error))


def record(pid, folder):
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    folder.mkdir(parents=True, exist_ok=False)
    print(f'H20 导航录像与 ROS 数据：{folder}', flush=True)
    children = []
    with (folder / 'recording.log').open('w', buffering=1) as log:
        archive = None
        try:
            root = configured_root()
            if root is not None:
                archive = begin_recording(folder, root)
        except (OSError, ValueError) as error:
            warning = f'归档入口不可用，本次录制目标为原目录 {folder}：{error}'
            print(warning, file=log)
            print(warning, file=sys.stderr, flush=True)
        bag = ['ros2', 'bag', 'record', '-o', str((archive or folder) / 'rosbag'), '-d', '300',
               '--storage-preset-profile', 'resilient',
               '--qos-profile-overrides-path', str(ROOT / 'config/h20_record_qos.yaml'),
               '--compression-mode', 'message', '--compression-format', 'zstd',
               '--compression-queue-size', '256', '--compression-threads', '2', *TOPICS]
        def start(command):
            children.append(subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                                             stderr=subprocess.STDOUT, start_new_session=True))
        video = WindowVideo(folder, log)
        try:
            start(bag)
            start([sys.executable, __file__, '--observe-sport', str(folder / 'sport.jsonl')])
            while not stopping and Path(f'/proc/{pid}').exists():
                for child in children:
                    if child.poll() is not None:
                        raise RuntimeError(f'{child.args[0]} exited with code {child.returncode}; see {log.name}')
                video.poll(pid, time.monotonic())
                time.sleep(.5)
        finally:
            if video.child is not None:
                children.append(video.child)
            for child in children:
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
            for child in children:
                child.wait()
            if archive and not finish_recording(archive, folder):
                print(f'录制归档需要核查，详见 {archive / "验证记录.md"}', file=sys.stderr)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--observe-sport':
        observe_sport(sys.argv[2])
        sys.exit(0)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('rviz_pid', type=int)
    args = parser.parse_args()
    parent = Path.home() / 'Videos' / 'H20导航'
    record(args.rviz_pid, parent / datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f'))
