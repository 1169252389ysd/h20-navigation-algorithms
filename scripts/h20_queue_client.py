"""RViz edits a local draft; an accepted route and its action clients live on H20."""
import json
import time
from pathlib import Path

from std_msgs.msg import String
from h20_mission_ui import H20MissionUI
from h20_queue_protocol import COMMAND, STATE, command_qos, identifier, message


class QueueClient(H20MissionUI):
    def __init__(self, directory, execute, map_name):
        self.map_name = map_name
        self.remote = None
        self.remote_at = float('-inf')
        self.pending = None
        self.cancel_on_accept = ''
        self.tracking = Path(directory) / '.onboard_task_id'
        self.tracked = self.tracking.read_text().strip() if self.tracking.exists() else ''
        super().__init__(directory, execute, dispatch_locally=False)
        self.commands = self.create_publisher(String, COMMAND, command_qos())
        self.create_subscription(String, STATE, self.observe, 10)

    def backend_status(self, msg):
        # The queue owner associates individual action events with the correct leg.
        pass

    def attach(self, snapshot):
        points = [tuple(p) for p in snapshot['points']]
        if self.waypoints != points:
            self.waypoints = points
            self.refresh()
        if self.queue != points or self.index != snapshot['index']:
            self.queue = list(points)
            self.index = snapshot['index']
            self.save_progress()
        if self.tracked != snapshot['id']:
            self.tracked = snapshot['id']
            if self.execute_allowed:
                tmp = self.tracking.with_suffix('.tmp')
                tmp.write_text(self.tracked)
                tmp.replace(self.tracking)

    def observe(self, msg):
        state = json.loads(msg.data)
        if state['map'] != self.map_name:
            return
        self.remote_at = time.monotonic()
        previous = self.remote
        self.remote = state
        rejected = state['rejected']
        accepted_start = False
        if self.pending:
            op, rid, token, sent = self.pending
            if state['id'] == rid or (op != 'start' and state['token'] != token):
                accepted_start = op == 'start' and state['id'] == rid
                self.pending = None
            elif rejected.get('request') == rid:
                self.pending = None
                self.nav_state = 'H20 拒绝请求：' + rejected['reason']
            elif time.monotonic() - sent > 2.5:
                self.pending = None
                self.nav_state = '机载状态已同步，上次请求未获确认'
        if self.cancel_on_accept and state['id'] == self.cancel_on_accept:
            self.cancel_on_accept = ''
            if state['busy']:
                self.request('stop')
        points = [tuple(p) for p in state['points']]
        finishing = previous and previous['busy'] and previous['id'] == state['id']
        rejoined = previous is None and points and (not self.waypoints or points == self.waypoints)
        progress_changed = (state['id'] == self.tracked and points == self.waypoints and
                            self.index != state['index'])
        if accepted_start or state['busy'] or finishing or rejoined or progress_changed:
            self.attach(state)
            self.nav_state = ('H20 已接收 · ' + state['status']) if state['busy'] else state['status']
        self.running = state['busy'] or self.pending is not None
        self.manual_paused = state['manual']
        self.publish_status()

    def request(self, op, **values):
        if not self.remote or time.monotonic() - self.remote_at > 1.5:
            self.nav_state = 'H20 队列状态未更新，操作未发送'
            return
        rid = identifier()
        self.pending = (op, rid, self.remote['token'], time.monotonic())
        self.running = True
        self.commands.publish(message(op=op, request=rid, token=self.remote['token'],
                                      id=self.remote['id'], map=self.map_name, **values))
        self.nav_state = '等待 H20 确认'
        self.publish_status()

    def start_mission(self, name):
        if not self.execute_allowed or self.pending:
            return
        if self.running:
            if self.manual_paused and not name:
                self.request('resume')
            return
        if name and not self.load_mission(name):
            return
        if self.waypoints:
            self.request('start', points=self.waypoints)

    def stop_mission(self):
        if self.relocalize_process is not None:
            (self.relocalize_folder / 'cancel').touch()
        if self.execute_allowed and self.remote and self.remote['busy']:
            self.request('stop')
        elif self.pending and self.pending[0] == 'start':
            self.nav_state = '正在确认接单，停止请求等待机载任务编号'
            self.cancel_on_accept = self.pending[1]

    def tick(self):
        super().tick()
        if self.remote and time.monotonic() - self.remote_at > 1.5:
            self.nav_state = '与 H20 的连接中断，等待机载任务状态'

    def begin_relocalize(self):
        if self.running or self.pending or not self.remote or time.monotonic()-self.remote_at > 1.5:
            self.nav_state = '请先连接 H20 并确认机载任务已停止，再重定位'
            return
        super().begin_relocalize()


def active_onboard_task(map_name):
    """Read current robot state before a reconnecting viewer considers reseeding AMCL."""
    import rclpy
    rclpy.init()
    node = rclpy.create_node('h20_queue_attach_probe')
    snapshots = []

    def observe(msg):
        state = json.loads(msg.data)
        if state['map'] == map_name:
            snapshots.append(state)

    node.create_subscription(String, STATE, observe, 10)
    try:
        end = time.monotonic() + 2
        while not snapshots and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        return bool(snapshots and snapshots[-1]['busy'])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    from h20_navigation_session import MAP
    raise SystemExit(0 if active_onboard_task(MAP) else 1)
