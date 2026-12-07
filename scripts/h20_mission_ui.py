#!/usr/bin/env python3
"""RViz waypoint UI for H20's checked NavigateToPose action. No velocity publisher."""
import argparse
import json
import math
import signal
import time
import subprocess
import sys
import shutil
from pathlib import Path as FilePath

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from waypoint_transition import TOKEN, goal_for_waypoint
from mission_manager import MissionManager, yaw_to_quat, quat_to_yaw

UI_TOPICS = ['command', 'status', 'waypoints', 'waypoint_list', 'paths', 'full_path']

def remaps():
    pairs = [(f'/mission/{k}', f'/b2w_ui/{k}') for k in UI_TOPICS]
    pairs += [('/clicked_point', '/b2w_ui/clicked_point'),
              ('/traveled_path', '/b2w_ui/traveled_path'), ('/odom', '/b2w_ui/unused_odom')]
    return [x for a,b in pairs for x in ('-r', a+':='+b)]

def next_navigation_leg(points, goal, mode):
    """Split long Smac paths by arc length, keeping the real endpoint and its heading."""
    if not points or math.dist(points[-1],goal[:2]) > .15:
        raise ValueError('规划路径未到达指定航点')
    covered = 0.
    intermediate = None
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        if not math.isfinite(length):
            raise ValueError('规划路径坐标无效')
        if intermediate is None and covered + length >= 22.:
            fraction = (22. - covered) / length
            intermediate = (a[0] + fraction*(b[0]-a[0]), a[1] + fraction*(b[1]-a[1]),
                            math.atan2(b[1]-a[1], b[0]-a[0]))
        covered += length
    if covered > 30.:
        if math.dist(intermediate[:2], points[0]) < .1:
            raise ValueError('分段终点离起点过近，请检查规划路径')
        return intermediate, TOKEN, False
    return goal, mode, True


class H20MissionUI(MissionManager):
    def __init__(self, missions_dir, execute=False, *, headless=False, dispatch_locally=True):
        self.manual_paused=False;self.resume_pending=False
        self.relocalize_process=None;self.relocalize_folder=None
        self.relocalize_status = ''
        self.relocalize_saw_invalid = False
        self.execute_allowed = execute
        if headless:
            # The robot dispatcher has no subscriptions to RViz edits or panel commands.
            from rclpy.node import Node
            Node.__init__(self, 'h20_waypoint_queue')
            self.waypoints = []
            self.robot_pose = self.follow_goal_handle = None
            self.stop_requested = self.mission_pending = self.trail_on = False
        else:
            super().__init__(missions_dir, .05, 20000, (0.,0.,0.))
        self.buf = Buffer(); self.listener = TransformListener(self.buf, self)
        self.dispatch_locally = dispatch_locally
        if dispatch_locally:
            self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.resume_client=self.create_client(Trigger,'/b2w_nav/operator_resume')
        self.preview = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.cancel_pub = self.create_publisher(Empty, '/b2w_nav/cancel', 10)
        self.health = {}; self.queue = []; self.index = 0; self.running = False
        self.ready_at = None; self.plan_pending = False; self.plan_dirty = False
        self.request_sent_at = float("-inf"); self.rejection_reason = ""
        self.last_preview_edit = 0.; self.pose_time = float('-inf')
        self.tf_stamp = None; self.tf_advanced_at = float('-inf')
        if not headless:self.create_subscription(PoseStamped, '/b2w_ui/goal_pose', self.on_pose_goal, 10)
        self.create_subscription(Bool, '/b2w_nav/navigation_valid', self.on_navigation_valid, 10)
        self.create_subscription(Bool, '/b2w_nav/control_armed',
            lambda m:self.health.update({'control_armed':(m.data,time.monotonic())}), 10)
        self.create_subscription(String, '/b2w_nav/task_status', self.backend_status, 10)
        self.create_subscription(String, '/b2w_nav/scan_gate_state',
            lambda m:self.health.update({'scan_gate_state':(m.data,time.monotonic())}),10)
        self.create_timer(.1, self.tick)
        self.nav_state = '选点预览（未允许执行）' if not execute else '选点后点击开始任务'
        self.leg_planning = False
        self.leg_request = 0
        self.final_leg = True
        if headless:return
        self.progress_file = FilePath(missions_dir) / '.h20_progress.json'
        if execute and self.progress_file.is_file():
            try:
                saved = json.loads(self.progress_file.read_text())
                points = [tuple(p) for p in saved['waypoints']]
                index = saved['next_index']
                if (type(index) is not int or not 0 <= index <= len(points) or
                        any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in points)):
                    raise ValueError('无效航点进度')
                self.queue = list(points)
                self.waypoints = points
                self.index = index
                self.refresh()
                if index < len(points):
                    self.replan()
                    self.nav_state = f'待执行第{index+1}/{len(points)}点'
                elif points:
                    self.nav_state = '所有选点已到达'
            except (ValueError, OSError, KeyError, TypeError) as error:
                self.nav_state = f'读取上次航点进度失败：{error}'
        self.publish_paths()

    def save_progress(self):
        if self.execute_allowed:
            tmp = self.progress_file.with_suffix('.tmp')
            tmp.write_text(json.dumps({'waypoints': self.waypoints, 'next_index': self.index}))
            tmp.replace(self.progress_file)

    def publish_status(self):
        now=time.monotonic()
        fresh_pose=now-self.pose_time<.5
        if self.robot_pose and fresh_pose:
            x,y,yaw=self.robot_pose
            pose=f'({x:.2f}, {y:.2f}) 朝向 {math.degrees(yaw):.1f}°'
        else:pose='未知/未更新，请用2D Pose Estimate初始化或检查定位'
        valid,at=self.health.get('navigation_valid',(False,-1))
        scan,sat=self.health.get('scan_gate_state',('等待扫描',-1))
        health='定位有效' if valid and now-at<.5 else '定位未就绪'
        scan=scan if now-sat<1 else '扫描状态未更新'
        relocation = f' | 重定位进展 {self.relocalize_status}' if self.relocalize_status else ''
        text=f'坐标 {pose} | {health}；{scan}{relocation} | 航点 {len(self.waypoints)} | 任务 {self.nav_state}'
        self.status_pub.publish(String(data=text))

    def on_navigation_valid(self, msg):
        self.health['navigation_valid'] = (msg.data, time.monotonic())
        if self.relocalize_status and not msg.data:
            self.relocalize_saw_invalid = True

    def backend_status(self, msg):
        if self.relocalize_process is not None:return
        try:
            v=json.loads(msg.data)
            if self.running and v.get('state')=='auto_paused':
                self.manual_paused=False
                self.nav_state='已暂停，状态恢复后自动继续；剩余自动重试 '+str(v.get('automatic_retries_remaining',0))+' 次'
                self.publish_status()
                return
            if self.running and v.get('state')=='waiting_operator':
                self.manual_paused=True
                self.nav_state='已暂停：'+str(v.get('reason',''))+'；按执行继续当前航点'
                self.publish_status()
                return
            if v.get('state') in ('resuming','replanning','running'):self.manual_paused=False
            if v.get('state')=='rejected' and time.monotonic()-self.request_sent_at<5:
                self.rejection_reason=str(v.get('reason','未知原因'))
                if self.rejection_reason=='sport mode unavailable or not walking':
                    self.rejection_reason='本体尚未进入可行走模式，或运动状态反馈已过期；请用遥控器切到可行走模式并停稳，再按执行'
                self.nav_state='目标被拒绝：'+self.rejection_reason
                self.get_logger().warning(self.nav_state)
                self.publish_status()
            elif self.running:
                self.nav_state=f'第{self.index+1}/{len(self.queue)}点：{v.get("state", "")} {v.get("reason", "")}'
        except (ValueError,TypeError):pass

    def on_odom(self, msg):
        # The simulator treated odom as map. On H20 AMCL provides map->odom.
        pass

    def tick(self):
        if self.relocalize_process is not None:
            self.poll_relocalize()
            return
        try:
            tf=self.buf.lookup_transform('map','base_link',rclpy.time.Time())
            # H20 and the viewer may have different wall clocks. Require advancing
            # source timestamps, and measure loss of updates with local monotonic time.
            stamp=tf.header.stamp.sec*1000000000+tf.header.stamp.nanosec
            now=time.monotonic()
            if self.tf_stamp is None or stamp<self.tf_stamp:
                self.tf_stamp=stamp;self.tf_advanced_at=float('-inf')
            elif stamp>self.tf_stamp:
                self.tf_stamp=stamp;self.tf_advanced_at=now
            if now-self.tf_advanced_at>.5:raise ValueError('map pose not updating')
            v=tf.transform; self.robot_pose=(v.translation.x,v.translation.y,quat_to_yaw(v.rotation));self.pose_time=self.tf_advanced_at
            if self.trail_on and (self.last_trail_xy is None or math.dist(self.robot_pose[:2],self.last_trail_xy)>=self.trail_min_dist):
                self.trail.append(self.robot_pose[:2]);self.last_trail_xy=self.robot_pose[:2];self.trail=self.trail[-self.trail_max_points:]
        except Exception:pass
        # An already-healthy backend may keep publishing during a failed SSH attempt.
        # Dismiss the error on a fresh recovery, or when the operator starts a new task.
        if self.relocalize_status and self.relocalize_saw_invalid and self.backend_ready():
            self.relocalize_status = ''
        if self.plan_dirty and not self.plan_pending and time.monotonic()-self.last_preview_edit>.3:
            self.begin_preview()
        if self.dispatch_locally and self.running and self.ready_at is not None:
            if self.backend_ready():self.ready_at=None;self.send_next()
            elif time.monotonic()-self.ready_at>5:
                self.running=False;self.ready_at=None;self.nav_state='已停止：下一点未就绪'

    def backend_ready(self):
        now=time.monotonic()
        return (now-self.pose_time<.5 and all(self.health.get(k,(None,-1))[0] == val and
            now-self.health.get(k,(None,-1))[1]<.5 for k,val in [('navigation_valid',True),('control_armed',False)]))

    def on_click(self, msg):
        if msg.header.frame_id!='map' or not all(math.isfinite(v) for v in (msg.point.x,msg.point.y)):
            self.nav_state='选点无效：需要map坐标';return
        if self.running:self.nav_state='任务进行中，请先停止再编辑';return
        prev=self.waypoints[-1] if self.waypoints else self.robot_pose
        a=math.atan2(msg.point.y-prev[1],msg.point.x-prev[0]) if prev else 0.
        self.waypoints.append((msg.point.x,msg.point.y,a));self.refresh();self.replan()

    def on_pose_goal(self, msg):
        q=msg.pose.orientation
        if msg.header.frame_id!='map' or not all(math.isfinite(v) for v in (msg.pose.position.x,msg.pose.position.y,q.x,q.y,q.z,q.w)) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01:
            self.nav_state='目标位姿无效';return
        if self.running:self.nav_state='任务进行中，请先停止再编辑';return
        self.waypoints.append((msg.pose.position.x,msg.pose.position.y,quat_to_yaw(q)));self.refresh();self.replan()

    def pose_msg(self, xyz):
        p=PoseStamped();p.header.frame_id='map';p.header.stamp=self.get_clock().now().to_msg()
        p.pose.position.x=float(xyz[0]);p.pose.position.y=float(xyz[1]);p.pose.orientation=yaw_to_quat(xyz[2]);return p

    def replan(self):
        if self.waypoints != self.queue:
            if self.waypoints[:self.index] != self.queue[:self.index]:
                self.index = 0
            self.queue = list(self.waypoints)
            self.save_progress()
        self.replan_seq+=1;self.plan_dirty=True;self.last_preview_edit=time.monotonic()
        path=Path();path.header.frame_id='map';self.full_path_pub.publish(path)

    def begin_preview(self):
        self.plan_dirty=False
        if self.index >= len(self.waypoints):return
        if time.monotonic()-self.pose_time>.5 or not self.preview.server_is_ready():
            self.nav_state='已收集选点；等待定位和规划服务';self.plan_dirty=True;self.last_preview_edit=time.monotonic()+.7;return
        self.plan_pending=True;seq=self.replan_seq;points=list(self.waypoints);out=[]
        def segment(i, start):
            if seq!=self.replan_seq:self.plan_pending=False;return
            g=ComputePathToPose.Goal();g.use_start=True;g.start=self.pose_msg(start);g.goal=self.pose_msg(goal_for_waypoint(points,i)[0]);g.planner_id='GridBased'
            def accepted(f):
                try:
                    h=f.result()
                    if not h.accepted:raise ValueError('预览规划被拒绝')
                    def result(f):
                        try:
                            r=f.result()
                            if r.status!=4 or not r.result.path.poses:raise ValueError('预览无可行路径')
                            if seq!=self.replan_seq:self.plan_pending=False;return
                            out.extend(r.result.path.poses)
                            if i+1<len(points):segment(i+1,points[i])
                            else:
                                p=Path();p.header.frame_id='map';p.header.stamp=self.get_clock().now().to_msg();p.poses=out
                                self.full_path_pub.publish(p);self.plan_pending=False
                                if not self.running:
                                    self.nav_state=(f'路线已预览；执行将从第{self.index+1}/{len(points)}点继续'
                                                    if self.execute_allowed else '路线已预览（未允许执行）')
                        except Exception as e:self.plan_pending=False;self.nav_state=str(e)
                    h.get_result_async().add_done_callback(result)
                except Exception as e:self.plan_pending=False;self.nav_state=str(e)
            self.preview.send_goal_async(g).add_done_callback(accepted)
        segment(self.index,self.robot_pose)

    def resume_paused(self):
        if not self.execute_allowed or self.resume_pending:return
        reason=self.start_block_reason()
        if reason:self.nav_state='暂不能继续：'+reason;self.publish_status();return
        if not self.resume_client.service_is_ready():self.nav_state='暂停恢复服务未连接';return
        self.resume_pending=True;self.nav_state='请求继续当前航点'
        def done(future):
            self.resume_pending=False
            try:
                r=future.result()
                if r.success:self.manual_paused=False;self.nav_state='恢复已接受，等待重新规划'
                else:self.nav_state='暂不能继续：'+r.message
            except Exception as e:self.nav_state='恢复请求失败：'+str(e)
            self.publish_status()
        self.resume_client.call_async(Trigger.Request()).add_done_callback(done)

    def start_mission(self, name):
        if self.running and self.manual_paused:
            if name:self.nav_state='请先停止当前任务再载入其他任务';return
            self.resume_paused();return
        if self.running or self.mission_pending or self.follow_goal_handle is not None:return
        if not self.execute_allowed:self.nav_state='仅预览：未启用真实目标发送';return
        if name and not self.load_mission(name):return
        reason = self.start_block_reason()
        if reason:
            self.nav_state='未开始：'+reason
            self.get_logger().warning(self.nav_state)
            self.publish_status()
            return
        try:
            for i in range(len(self.waypoints)):goal_for_waypoint(self.waypoints,i)
        except ValueError as e:
            self.nav_state='无法开始：'+str(e);return
        if self.queue != self.waypoints or self.index >= len(self.waypoints):
            self.index=0
        self.queue=list(self.waypoints)
        self.save_progress()
        self.relocalize_status = ''
        self.stop_requested=False;self.running=True;self.send_next()

    def start_block_reason(self):
        if self.relocalize_process is not None:return "正在重定位，请等待完成"
        if not self.waypoints:return '尚未添加航点'
        now=time.monotonic()
        scan,at=self.health.get('scan_gate_state',('',float('-inf')))
        if now-at<1 and scan.startswith('latched:'):
            return 'H20故障锁定（'+scan+'）；需处理故障后恢复，重复点击不会启动'
        if now-self.pose_time>=.5:return '机器人位置未更新，请检查定位/TF'
        for key,label,expected in [('navigation_valid','定位',True),('control_armed','控制使能',False)]:
            value,at=self.health.get(key,(None,float('-inf')))
            if now-at>=.5:return label+'状态未更新'
            if value!=expected:return '定位未就绪' if key=='navigation_valid' else '控制尚未失能，不能启动新任务'
        if not self.nav.server_is_ready():return 'H20导航服务未连接'
        return ''

    def send_next(self):
        if not self.running or self.stop_requested:return
        goal,mode=goal_for_waypoint(self.queue,self.index)
        if not self.preview.server_is_ready():
            self.running=False;self.nav_state='分段规划服务未连接；已保留航点进度';return
        self.leg_request += 1
        self.mission_pending=True
        self.leg_planning=True
        request_id = self.leg_request
        self.nav_state=f'规划第{self.index+1}/{len(self.queue)}点'
        request=ComputePathToPose.Goal()
        request.use_start=True;request.start=self.pose_msg(self.robot_pose)
        request.goal=self.pose_msg(goal);request.planner_id='GridBased'
        def current():
            return self.running and not self.stop_requested and self.leg_request == request_id
        def failed(error):
            if current():
                self.mission_pending=False;self.leg_planning=False
                self.running=False;self.nav_state=f'分段规划失败：{error}；已保留当前航点'
        def planned(future):
            if not current():return
            try:
                response=future.result()
                if response.status!=4 or response.result.path.header.frame_id!='map':
                    raise ValueError('未取得有效地图路径')
                xy=[(p.pose.position.x,p.pose.position.y) for p in response.result.path.poses]
                target,behavior,self.final_leg=next_navigation_leg(xy,goal,mode)
                reason=self.start_block_reason()
                if reason:raise ValueError(reason)
                self.leg_planning=False
                self.submit_leg(target,behavior)
            except Exception as error:failed(error)
        def accepted(future):
            if not current():return
            try:
                handle=future.result()
                if not handle.accepted:raise ValueError('规划请求被拒绝')
                handle.get_result_async().add_done_callback(planned)
            except Exception as error:failed(error)
        self.preview.send_goal_async(request).add_done_callback(accepted)

    def submit_leg(self, goal, mode):
        g=NavigateToPose.Goal();g.pose=self.pose_msg(goal);g.behavior_tree=mode;self.mission_pending=True
        self.request_sent_at=time.monotonic();self.rejection_reason=''
        self.nav_state=f'提交第{self.index+1}/{len(self.queue)}点'
        self.nav.send_goal_async(g).add_done_callback(self.nav_accepted)

    def nav_accepted(self, future):
        self.mission_pending=False
        try:
            h=future.result()
            if not h.accepted:
                self.running=False;self.nav_state='目标被拒绝：'+(self.rejection_reason or '等待H20拒绝原因；后续点未发送');return
            self.follow_goal_handle=h
            h.get_result_async().add_done_callback(self.nav_result)
            if self.stop_requested:h.cancel_goal_async()
        except Exception as e:self.running=False;self.nav_state='发送失败：'+str(e)

    def nav_result(self, future):
        self.follow_goal_handle=None
        self.manual_paused=False;self.resume_pending=False
        try:
            result=future.result()
            if result.status==4 and self.final_leg and self.queue==self.waypoints:
                self.index+=1
                self.save_progress()
            if self.stop_requested or result.status!=4:
                self.running=False;self.ready_at=None;self.nav_state=f'任务停止（状态{result.status}）；后续点未发送';return
            if self.index==len(self.queue):self.running=False;self.nav_state='所有选点已到达';return
            self.ready_at=time.monotonic();self.nav_state='等待停稳后继续第%d点'%(self.index+1)
        except Exception as e:self.running=False;self.ready_at=None;self.nav_state='结果异常：'+str(e)

    def stop_mission(self):
        if self.relocalize_process is not None:
            (self.relocalize_folder/"cancel").touch()
            self.nav_state="已取消重定位；等待当前步骤退出"
        if not (self.running or self.mission_pending or self.follow_goal_handle):return
        self.manual_paused=False;self.resume_pending=False
        self.leg_request+=1
        if self.leg_planning:
            self.leg_planning=False;self.mission_pending=False
        self.stop_requested=True;self.running=False;self.ready_at=None;self.nav_state='已请求停止，保留未完成航点'
        if self.execute_allowed:self.cancel_pub.publish(Empty())
        if self.follow_goal_handle:self.follow_goal_handle.cancel_goal_async()

    def on_command(self,msg):
        parts=msg.data.split()
        if not parts:return
        if parts[0]=="relocalize":self.begin_relocalize();return
        if self.relocalize_process is not None and parts[0] not in ("stop","list","help"):
            self.nav_state="重定位进行中，请等待完成";return
        if parts[0]=='add' and len(parts)>2:
            try:
                if not all(math.isfinite(float(x)) for x in parts[1:4]):raise ValueError()
            except ValueError:self.nav_state='航点数值无效';return
        if parts[0]=='reset':self.nav_state='真机界面不支持仿真位置重置';return
        if self.running and parts[0] not in ('stop','record','list','help') and not (self.manual_paused and parts[0]=='start'):
            self.nav_state='任务进行中，请先停止再编辑';return
        super().on_command(msg)

    def begin_relocalize(self):
        if self.relocalize_process is not None:
            return
        self.relocalize_saw_invalid = False
        if not self.execute_allowed:
            self.relocalize_status='预览模式不允许重启H20；请先以 --execute 打开界面';return
        terminal=shutil.which('gnome-terminal')
        if not terminal:
            self.relocalize_status='未找到gnome-terminal，无法打开H20密码输入窗口';return
        self.stop_mission()
        self.cancel_pub.publish(Empty())
        self.stop_requested=True;self.ready_at=None
        root=FilePath(__file__).resolve().parents[1]
        folder=root/'runtime/operator'/('relocalize_'+str(time.time_ns()))
        try:
            folder.mkdir(parents=True)
            self.relocalize_folder=folder
            self.relocalize_process=subprocess.Popen([terminal,'--wait','--title=H20 重定位',
                '--',sys.executable,str(root/'scripts/h20_relocalize.py'),'--output',str(folder)])
            self.relocalize_status='正在连接 H20，请保持停稳；若终端提示密码，请在终端输入'
        except OSError as e:
            self.relocalize_process=None;self.relocalize_status='无法启动重定位：'+str(e)

    def poll_relocalize(self):
        finished = self.relocalize_process.poll() is not None
        try:status=json.loads((self.relocalize_folder/'status.json').read_text())
        except (OSError,ValueError):status={}
        if not finished:
            if status.get('message'):
                self.relocalize_status = status['message']
            return
        self.relocalize_process=None
        # Keep waypoints, never replay the cancelled queue automatically.
        self.running=False;self.ready_at=None;self.manual_paused=False;self.resume_pending=False
        self.mission_pending=False;self.follow_goal_handle=None
        self.health.clear();self.pose_time=float('-inf');self.tf_stamp=None
        self.plan_dirty = True
        if status.get('done') and status.get('message'):
            self.relocalize_status = status['message']
        else:
            stage = status.get('message', '')
            self.relocalize_status = '重定位窗口已关闭，操作未完成' + ('；' + stage if stage else '')

    def load_mission(self,name,quiet=False):
        import yaml
        try:
            data=yaml.safe_load(FilePath(self._path_file(name)).read_text());values=data['waypoints']
            if not values or len(values)>100 or any(len(v)!=3 or not all(math.isfinite(float(x)) for x in v) for v in values):raise ValueError('invalid waypoints')
        except Exception as e:self.nav_state='路径文件无效：'+str(e);return False
        return super().load_mission(name,quiet)

def main():
    p=argparse.ArgumentParser();p.add_argument('--execute',action='store_true',help='Allow Start to send checked navigation goals')
    from h20_navigation_session import CONFIG, ROOT
    p.add_argument('--missions-dir',default=CONFIG.get('missions_dir',str(ROOT/'missions_h20')))
    args,ros=p.parse_known_args()
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=['--ros-args',*remaps(),*ros],signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,signal.default_int_handler)
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    from h20_queue_client import QueueClient
    node=QueueClient(args.missions_dir,args.execute,CONFIG['map'])
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        # The onboard queue owns accepted work across viewer disconnects.
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
