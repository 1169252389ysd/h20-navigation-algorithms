#!/usr/bin/env python3
from pathlib import Path as RepositoryPath
# -*- coding: utf-8 -*-
"""
mission_manager.py —— 任务/航点管理 + 完整路径计算 + 实际轨迹记录。

解决三个问题
------------
1. **完整全局路径**：Nav2 的 waypoint_follower 是逐点串行调 navigate_to_pose，
   所以 /plan 只显示当前一段。本节点改用 planner_server 的
   ComputePathThroughPoses action，一次算出穿过所有航点的整条路径，
   发布到 /mission/full_path 供 RViz 用单独颜色显示。
2. **实际行驶轨迹**：Nav2 无内置轨迹记录。本节点订阅 /odom 累积位姿，
   发布到 /traveled_path，与规划路径用不同颜色区分。
3. **任务管理**：航点增删、存成路径 1/2/3、选择执行哪条。

接口
----
订阅：
  /clicked_point        (geometry_msgs/PointStamped)  RViz「Publish Point」加点
  /odom                 (nav_msgs/Odometry)           累积实际轨迹
  /mission/command      (std_msgs/String)             命令（见下）

发布：
  /mission/waypoints    (visualization_msgs/MarkerArray)  航点球 + 连线 + 序号
  /mission/full_path    (nav_msgs/Path)               穿过所有航点的完整路径
  /traveled_path        (nav_msgs/Path)               实际走过的轨迹
  /mission/status       (std_msgs/String)             状态文本（含当前坐标）

命令（ros2 topic pub /mission/command std_msgs/String "{data: '...'}"）：
  add <x> <y> [yaw]     添加航点
  delete <i>            删除第 i 个（从 0 起，支持负数）
  clear                 清空当前航点
  list                  列出已保存的路径
  save <name>           把当前航点存为路径 <name>
  load <name>           载入路径 <name> 到当前航点
  delete_path <name>    删除已保存的路径
  start [name]          开始执行（不填 name 用当前航点）
  stop                  停止
  record on|off|clear   实际轨迹记录开关/清空
  replan                重新计算完整路径

用法：
  python3 scripts/mission_manager.py
  python3 scripts/mission_manager.py --missions-dir ./missions
"""

import argparse
import math
import os
import threading

import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Quaternion
from nav2_msgs.action import ComputePathThroughPoses, FollowWaypoints
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quat(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionManager(Node):

    def __init__(self, missions_dir, trail_min_dist, trail_max_points, home):
        super().__init__('mission_manager')
        self.missions_dir = missions_dir
        os.makedirs(self.missions_dir, exist_ok=True)
        self.trail_min_dist = trail_min_dist
        self.trail_max_points = trail_max_points
        self.home = home  # (x, y, yaw) 重置位置用

        # ---- 状态 ----
        self.waypoints = []            # [(x, y, yaw), ...]
        self.mission_name = ''         # 当前载入/保存的路径名
        self.trail = []                # [(x, y), ...] 实际轨迹
        self.trail_on = True
        self.last_trail_xy = None
        self.robot_pose = None         # (x, y, yaw)
        self.last_goal = None          # 最近一次航点，用于自动朝向
        self.nav_state = 'idle'
        self.follow_goal_handle = None
        self.mission_pending = False
        self.stop_requested = False
        self.replan_seq = 0

        # ---- 发布 ----
        # 完整路径和航点标记都只在变化时发一次，用 transient_local (latch)
        # 让晚启动的 RViz 也能收到最后一次结果
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission/waypoints', latched)
        self.full_path_pub = self.create_publisher(Path, '/mission/full_path', latched)
        self.trail_pub = self.create_publisher(Path, '/traveled_path', latched)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        # 供 RViz 面板读取的列表（面板无法直接问话题，用 latch 广播）
        self.wp_list_pub = self.create_publisher(String, '/mission/waypoint_list', latched)
        self.paths_pub = self.create_publisher(String, '/mission/paths', latched)
        # 重置机器人位置（发给 fake_robot）
        self.reset_pub = self.create_publisher(PoseStamped, '/robot/reset', 10)
        # ---- 订阅 ----
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/mission/command', self.on_command, 10)

        # ---- action 客户端 ----
        self.path_client = ActionClient(self, ComputePathThroughPoses,
                                        '/compute_path_through_poses')
        self.follow_client = ActionClient(self, FollowWaypoints,
                                          '/follow_waypoints')

        self.create_timer(0.5, self.publish_status)
        self.create_timer(1.0, self.publish_trail)

        self.get_logger().info(
            '任务管理器就绪。RViz「Publish Point」加点；'
            '命令发到 /mission/command（help 看用法）')
        self.refresh()

    # ================= 面板用的状态广播 =================

    def refresh(self):
        """航点变化后统一刷新：标记 + 面板用的航点列表。"""
        self.publish_markers()
        lines = [f'{x:.2f}, {y:.2f}' for (x, y, _) in self.waypoints]
        self.wp_list_pub.publish(String(data='\n'.join(lines)))

    def publish_paths(self):
        """已保存路径列表，供面板下拉框使用。"""
        self.paths_pub.publish(String(data='\n'.join(self.list_missions())))

    # ================= 航点 =================

    def on_click(self, msg):
        """RViz Publish Point → 追加航点。朝向自动对准上一个航点（或 0）。"""
        x, y = msg.point.x, msg.point.y
        yaw = 0.0
        if self.waypoints:
            px, py, _ = self.waypoints[-1]
            if abs(x - px) > 1e-6 or abs(y - py) > 1e-6:
                yaw = math.atan2(y - py, x - px)
        self.waypoints.append((x, y, yaw))
        self.get_logger().info(
            f'已添加航点 {len(self.waypoints)}: ({x:.2f}, {y:.2f})')
        self.refresh()
        self.replan()

    def publish_markers(self):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()

        # 清掉旧标记（多给几个 id 防止残留）
        for i in range(0, 200):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'mission'
            m.id = i
            m.action = Marker.DELETE
            arr.markers.append(m)

        if self.waypoints:
            n = len(self.waypoints)
            # 球
            ball = Marker()
            ball.header.frame_id = 'map'
            ball.header.stamp = now
            ball.ns = 'mission'
            ball.id = 1
            ball.type = Marker.SPHERE_LIST
            ball.action = Marker.ADD
            ball.scale.x = ball.scale.y = ball.scale.z = 0.6
            ball.color = ColorRGBA(r=0.15, g=1.0, b=0.4, a=1.0)
            for (x, y, _) in self.waypoints:
                ball.points.append(Point(x=x, y=y, z=0.4))
            arr.markers.append(ball)

            # 连线
            line = Marker()
            line.header.frame_id = 'map'
            line.header.stamp = now
            line.ns = 'mission'
            line.id = 2
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.12
            line.color = ColorRGBA(r=0.15, g=1.0, b=0.4, a=0.7)
            for (x, y, _) in self.waypoints:
                line.points.append(Point(x=x, y=y, z=0.4))
            arr.markers.append(line)

            # 序号
            for i, (x, y, _) in enumerate(self.waypoints):
                t = Marker()
                t.header.frame_id = 'map'
                t.header.stamp = now
                t.ns = 'mission'
                t.id = 10 + i
                t.type = Marker.TEXT_VIEW_FACING
                t.action = Marker.ADD
                t.pose.position = Point(x=x, y=y, z=1.4)
                t.pose.orientation = Quaternion(w=1.0)
                t.scale.z = 0.8
                t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
                t.text = str(i + 1)
                arr.markers.append(t)

        self.marker_pub.publish(arr)

    # ================= 完整路径 =================

    def replan(self):
        """用 ComputePathThroughPoses 一次算出穿过所有航点的完整路径。"""
        self.replan_seq += 1
        seq = self.replan_seq
        if not self.waypoints:
            self.full_path_pub.publish(Path())  # 空路径 = 清掉显示
            return
        if not self.path_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('compute_path_through_poses 不可用，跳过完整路径计算')
            return

        goal = ComputePathThroughPoses.Goal()
        if self.robot_pose is None:
            self.get_logger().warn('尚未收到 /odom，跳过完整路径计算')
            return
        goal.use_start = True
        goal.start.header.frame_id = 'map'  # 当前 map->odom 为恒等变换
        goal.start.header.stamp = self.get_clock().now().to_msg()
        sx, sy, syaw = self.robot_pose
        goal.start.pose.position = Point(x=sx, y=sy, z=0.0)
        goal.start.pose.orientation = yaw_to_quat(syaw)
        goal.planner_id = 'GridBased'
        for (x, y, yaw) in self.waypoints:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position = Point(x=x, y=y, z=0.0)
            ps.pose.orientation = yaw_to_quat(yaw)
            goal.goals.append(ps)

        fut = self.path_client.send_goal_async(goal)
        fut.add_done_callback(lambda done: self.on_replan_done(done, seq))

    def on_replan_done(self, future, seq):
        gh = future.result()
        if seq != self.replan_seq:
            return
        if not gh.accepted:
            self.get_logger().warn('完整路径请求被拒绝')
            return
        gh.get_result_async().add_done_callback(
            lambda done: self.on_path_result(done, seq))

    def on_path_result(self, future, seq):
        if seq != self.replan_seq:
            return
        path = future.result().result.path
        self.full_path_pub.publish(path)
        if path.poses:
            self.get_logger().info(f'完整路径已生成: {len(path.poses)} 个点')
        else:
            self.get_logger().warn('完整路径计算返回空路径，请检查规划器日志或重试')

    # ================= 实际轨迹 =================

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.robot_pose = (p.x, p.y, quat_to_yaw(msg.pose.pose.orientation))
        if not self.trail_on:
            return
        if self.last_trail_xy is not None:
            dx = p.x - self.last_trail_xy[0]
            dy = p.y - self.last_trail_xy[1]
            if dx * dx + dy * dy < self.trail_min_dist ** 2:
                return
        self.trail.append((p.x, p.y))
        self.last_trail_xy = (p.x, p.y)
        if len(self.trail) > self.trail_max_points:
            self.trail = self.trail[-self.trail_max_points:]

    def publish_trail(self):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for (x, y) in self.trail:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position = Point(x=x, y=y, z=0.05)
            ps.pose.orientation = Quaternion(w=1.0)
            path.poses.append(ps)
        self.trail_pub.publish(path)

    # ================= 任务执行 =================

    def start_mission(self, name):
        if self.mission_pending or self.follow_goal_handle is not None:
            self.get_logger().warn('已有任务正在执行，忽略重复的开始命令')
            return
        if name:
            if not self.load_mission(name, quiet=True):
                return
        if not self.waypoints:
            self.get_logger().warn('没有航点，无法开始任务')
            return
        if not self.follow_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('/follow_waypoints 不可用')
            return

        goal = FollowWaypoints.Goal()
        for (x, y, yaw) in self.waypoints:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position = Point(x=x, y=y, z=0.0)
            ps.pose.orientation = yaw_to_quat(yaw)
            goal.poses.append(ps)

        self.nav_state = 'running'
        self.mission_pending = True
        self.stop_requested = False
        fut = self.follow_client.send_goal_async(
            goal, feedback_callback=self.on_follow_feedback)
        fut.add_done_callback(self.on_follow_accepted)
        self.get_logger().info(
            f'已提交任务{"「" + self.mission_name + "」" if self.mission_name else ""}：'
            f'{len(goal.poses)} 个航点，等待服务器接受')

    def on_follow_accepted(self, future):
        self.mission_pending = False
        gh = future.result()
        if not gh.accepted:
            self.nav_state = 'idle'
            self.stop_requested = False
            self.get_logger().warn('任务被拒绝')
            return
        self.follow_goal_handle = gh
        self.get_logger().info('任务已被接受，开始导航')
        gh.get_result_async().add_done_callback(self.on_follow_result)
        if self.stop_requested:
            gh.cancel_goal_async()

    def on_follow_feedback(self, msg):
        if not self.stop_requested:
            self.nav_state = f'前往第 {msg.feedback.current_waypoint + 1} 个航点'

    def on_follow_result(self, future):
        response = future.result()
        missed = list(response.result.missed_waypoints)
        self.nav_state = 'idle'
        self.follow_goal_handle = None
        self.stop_requested = False
        if response.status == GoalStatus.STATUS_SUCCEEDED and not missed:
            self.get_logger().info('任务完成 ✅')
        elif response.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info('任务已取消')
        else:
            self.get_logger().warn(
                f'任务未完成（状态 {response.status}，未到达航点 {len(missed)} 个: {missed}）')

    def stop_mission(self):
        if self.follow_goal_handle is not None:
            self.stop_requested = True
            self.nav_state = 'stopping'
            self.follow_goal_handle.cancel_goal_async()
            self.get_logger().info('已发送任务取消请求')
        elif self.mission_pending:
            self.stop_requested = True
            self.nav_state = 'stopping'
            self.get_logger().info('任务尚未被接受，接受后将立即取消')
        else:
            self.get_logger().info('当前没有已接受的任务可取消')

    # ================= 任务存取 =================

    def _path_file(self, name):
        safe = ''.join(c for c in name if c.isalnum() or c in '-_')
        return os.path.join(self.missions_dir, f'{safe}.yaml')

    def list_missions(self):
        return sorted(os.path.splitext(f)[0]
                      for f in os.listdir(self.missions_dir)
                      if f.endswith('.yaml'))

    def save_mission(self, name):
        if not self.waypoints:
            self.get_logger().warn('没有航点可保存')
            return False
        data = {'name': name,
                'waypoints': [[round(x, 4), round(y, 4), round(yaw, 4)]
                              for (x, y, yaw) in self.waypoints]}
        with open(self._path_file(name), 'w') as f:
            yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
        self.mission_name = name
        self.get_logger().info(
            f'已保存路径「{name}」（{len(self.waypoints)} 个航点）→ {self._path_file(name)}')
        return True

    def load_mission(self, name, quiet=False):
        fp = self._path_file(name)
        if not os.path.exists(fp):
            self.get_logger().warn(f'路径「{name}」不存在')
            return False
        with open(fp) as f:
            data = yaml.safe_load(f)
        self.waypoints = [tuple(w) for w in data.get('waypoints', [])]
        self.mission_name = name
        self.refresh()
        self.replan()
        if not quiet:
            self.get_logger().info(
                f'已载入路径「{name}」（{len(self.waypoints)} 个航点）')
        return True

    def delete_mission(self, name):
        fp = self._path_file(name)
        if os.path.exists(fp):
            os.remove(fp)
            self.get_logger().info(f'已删除路径「{name}」')
        else:
            self.get_logger().warn(f'路径「{name}」不存在')

    # ================= 命令分发 =================

    def on_command(self, msg):
        parts = msg.data.strip().split()
        if not parts:
            return
        cmd, args = parts[0].lower(), parts[1:]

        try:
            if cmd == 'add' and len(args) >= 2:
                x, y = float(args[0]), float(args[1])
                yaw = float(args[2]) if len(args) > 2 else 0.0
                self.waypoints.append((x, y, yaw))
                self.refresh()
                self.replan()

            elif cmd == 'delete' and args:
                i = int(args[0])
                if -len(self.waypoints) <= i < len(self.waypoints):
                    gone = self.waypoints.pop(i)
                    self.get_logger().info(f'已删除航点 ({gone[0]:.2f}, {gone[1]:.2f})')
                    self.refresh()
                    self.replan()
                else:
                    self.get_logger().warn(f'序号 {i} 越界')

            elif cmd == 'clear':
                if self.mission_pending or self.follow_goal_handle is not None:
                    self.stop_mission()
                self.waypoints = []
                self.mission_name = ''
                self.refresh()
                self.replan()
                self.get_logger().info('已清空航点')

            elif cmd == 'list':
                names = self.list_missions()
                self.publish_paths()
                self.get_logger().info(
                    f'已保存的路径({len(names)}): {", ".join(names) if names else "无"}')

            elif cmd == 'save' and args:
                if self.save_mission(args[0]):
                    self.publish_paths()

            elif cmd == 'load' and args:
                self.load_mission(args[0])

            elif cmd == 'delete_path' and args:
                self.delete_mission(args[0])
                self.publish_paths()

            elif cmd == 'start':
                self.start_mission(args[0] if args else '')

            elif cmd == 'stop':
                self.stop_mission()

            elif cmd == 'record' and args:
                a = args[0].lower()
                if a == 'on':
                    self.trail_on = True
                elif a == 'off':
                    self.trail_on = False
                elif a == 'clear':
                    self.trail = []
                    self.last_trail_xy = None
                self.get_logger().info(f'轨迹记录: {a}（当前 {len(self.trail)} 点）')

            elif cmd == 'replan':
                self.replan()

            elif cmd == 'clear_path':
                self.full_path_pub.publish(Path())  # 空路径 → RViz 里清掉绿线
                self.get_logger().info('已清除规划路径显示')

            elif cmd == 'reset':
                x, y, yaw = self.home
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.header.stamp = self.get_clock().now().to_msg()
                ps.pose.position = Point(x=x, y=y, z=0.0)
                ps.pose.orientation = yaw_to_quat(yaw)
                self.reset_pub.publish(ps)
                self.stop_mission()
                self.trail = []
                self.last_trail_xy = None
                self.get_logger().info(
                    f'已发送机器人重置请求 ({x:.2f}, {y:.2f})，本地轨迹已清空')

            elif cmd in ('help', '?'):
                self.get_logger().info(
                    '命令: add x y [yaw] | delete i | clear | list | save name | '
                    'load name | delete_path name | start [name] | stop | '
                    'record on|off|clear | replan | clear_path | reset')

            else:
                self.get_logger().warn(f'未知命令: {msg.data}（help 看用法）')

        except (ValueError, IndexError) as e:
            self.get_logger().warn(f'命令参数错误: {msg.data} ({e})')

    # ================= 状态 =================

    def publish_status(self):
        if self.robot_pose:
            x, y, yaw = self.robot_pose
            pose_s = f'({x:7.2f}, {y:7.2f}) 朝向 {math.degrees(yaw):6.1f}°'
        else:
            pose_s = '(未知)'
        s = (f'坐标 {pose_s} | 航点 {len(self.waypoints)} | '
             f'任务 {self.nav_state} | 轨迹 {len(self.trail)} 点'
             + (f' | 路径「{self.mission_name}」' if self.mission_name else ''))
        self.status_pub.publish(String(data=s))


def main():
    p = argparse.ArgumentParser(description='任务/航点管理 + 完整路径 + 轨迹记录')
    p.add_argument('--missions-dir', default=str(RepositoryPath(__file__).resolve().parents[1]/'missions'))
    p.add_argument('--trail-min-dist', type=float, default=0.1,
                   help='轨迹采样最小间距（米），小于此距离的点不记录')
    p.add_argument('--trail-max-points', type=int, default=50000)
    p.add_argument('--home-x', type=float, default=0.0, help='重置位置的目标 x')
    p.add_argument('--home-y', type=float, default=0.0, help='重置位置的目标 y')
    p.add_argument('--home-yaw', type=float, default=0.0, help='重置位置的目标朝向')
    args = p.parse_args()

    rclpy.init()
    node = MissionManager(args.missions_dir, args.trail_min_dist,
                          args.trail_max_points,
                          (args.home_x, args.home_y, args.home_yaw))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
