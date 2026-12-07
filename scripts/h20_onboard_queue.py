#!/usr/bin/env python3
"""Own the complete accepted route and its NavigateToPose clients on H20."""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
from uuid import UUID

import rclpy
from std_msgs.msg import String

from h20_mission_ui import H20MissionUI
from h20_queue_protocol import COMMAND, STATE, command_qos, identifier, message
from waypoint_transition import goal_for_waypoint


class OnboardQueue(H20MissionUI):
    def __init__(self, directory, map_name):
        self.map_name = map_name
        directory = Path(directory) / hashlib.sha256(map_name.encode()).hexdigest()[:16]
        directory.mkdir(parents=True, exist_ok=True)
        self.owner = (directory / 'owner.lock').open('a')
        fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.journal = directory / 'queue.json'
        super().__init__(str(directory), True, headless=True)
        self.task_id = ''
        self.token = identifier()
        self.reject = {}
        if self.journal.exists():
            saved = json.loads(self.journal.read_text())
            self.task_id = saved['id']
            self.queue = self.waypoints = self.validate(saved['points'])
            self.index = saved['index']
            if not 0 <= self.index <= len(self.queue):
                raise ValueError('invalid persisted waypoint index')
            self.nav_state = ('所有选点已到达' if self.index == len(self.queue)
                              else '机载进度已恢复，等待人工执行')
        else:
            self.nav_state = '等待提交整条路线'
        self.states = self.create_publisher(String, STATE, 10)
        self.create_subscription(String, COMMAND, self.on_request, command_qos())
        self.create_timer(.25, self.publish_status)

    @staticmethod
    def validate(points):
        if not isinstance(points, list) or not 1 <= len(points) <= 100:
            raise ValueError('航点数量须为 1 至 100')
        for p in points:
            if (not isinstance(p, list) or len(p) != 3 or
                    not all(type(x) in (float, int) and math.isfinite(x) for x in p)):
                raise ValueError('航点必须包含有效的地图坐标和朝向')
        for i in range(len(points)):
            goal_for_waypoint(points, i)
        return [tuple(p) for p in points]

    def busy(self):
        return self.running or self.mission_pending or self.follow_goal_handle is not None

    def save_progress(self):
        payload = dict(id=self.task_id, index=self.index, points=self.queue)
        tmp = self.journal.with_suffix('.tmp')
        with tmp.open('w') as stream:
            json.dump(payload, stream, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, self.journal)
        fd = os.open(self.journal.parent, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def publish_status(self):
        self.states.publish(message(map=self.map_name, token=self.token, id=self.task_id,
                                    points=self.queue, index=self.index, busy=self.busy(),
                                    manual=self.manual_paused, status=self.nav_state,
                                    rejected=self.reject))

    def on_request(self, msg):
        request_id = ''
        try:
            req = json.loads(msg.data)
            request_id = UUID(hex=req['request']).hex
            if req['map'] != self.map_name:
                raise ValueError('任务地图不一致')
            if req['op'] == 'start' and request_id == self.task_id:
                self.publish_status()
                return
            if req['token'] != self.token:
                raise ValueError('机载任务已经变化，请核对后重试')
            if req['op'] == 'start':
                if self.busy():
                    raise ValueError('已有任务在执行')
                points = self.validate(req['points'])
                # Continue only the confirmed prefix of an unfinished route.
                index = self.index if (self.index < len(self.queue) and
                        len(points) > self.index and points[:self.index] == self.queue[:self.index]) else 0
                self.waypoints = points
                reason = self.start_block_reason()
                if reason:
                    self.waypoints = self.queue
                    raise ValueError(reason)
                self.queue = points
                self.index = index
                self.task_id = request_id
                self.save_progress()  # Durable acceptance before the first goal is sent.
                self.token = identifier()
                self.stop_requested = False
                self.running = True
                self.send_next()
            elif req['id'] != self.task_id or not self.busy():
                raise ValueError('请求与执行中的任务不符')
            elif req['op'] == 'stop':
                self.token = identifier()
                self.stop_mission()
            elif req['op'] == 'resume' and self.manual_paused:
                self.token = identifier()
                self.resume_paused()
            else:
                raise ValueError('当前任务不能执行此操作')
            self.reject = {}
        except (TypeError, AttributeError, KeyError, ValueError) as error:
            self.reject = dict(request=request_id, reason=str(error))
        self.publish_status()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', required=True)
    parser.add_argument('--directory', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = OnboardQueue(args.directory, args.map)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
