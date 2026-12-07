#!/usr/bin/env python3
"""At startup, seed AMCL once from a confident stationary scan match; never move."""
import argparse,json,math,time
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool,String
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener
from h20_scan_match import Matcher,scan_points,confident,stable_pose

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

class AutoLocalizer:
    def __init__(self,out):
        self.out=out;self.out.mkdir(parents=True,exist_ok=True)
        self.report={'initialpose_count':0,'motion_goals':0};self.n=rclpy.create_node('h20_startup_auto_localize')
        self.buf=Buffer();self.listener=TransformListener(self.buf,self.n);self.data={};self.scans=[];self.subs=[]
        for key,topic,typ,qos in [('map','/map',OccupancyGrid,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),('odom','/b2w_nav/odom',Odometry,10),('scan','/scan_localization',LaserScan,qos_profile_sensor_data),('armed','/b2w_nav/control_armed',Bool,10),('valid','/b2w_nav/navigation_valid',Bool,10),('scan_gate','/b2w_nav/scan_gate_state',String,10),('gate','/b2w_nav/nav_gate_status',String,10),('adapter','/b2w_nav/adapter_status',String,10)]:
            self.subs.append(self.n.create_subscription(typ,topic,lambda m,k=key:self.receive(k,m),qos))
        self.pub=self.n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    def watch_manual_pose(self):
        self.manual_seed_seen = False
        def observe(_msg):
            if self.report['initialpose_count'] == 0:
                self.manual_seed_seen = True
        self.subs.append(self.n.create_subscription(PoseWithCovarianceStamped, '/initialpose', observe, 10))
    def receive(self,key,msg):
        self.data[key]=(msg,time.monotonic())
        if key=='scan':self.scans=(self.scans+[msg])[-3:]
    def spin(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if hasattr(self, 'abort_check'):
                self.abort_check()
            rclpy.spin_once(self.n,timeout_sec=.03)
    def get(self,key,age=.5):
        if key not in self.data or time.monotonic()-self.data[key][1]>age:raise ValueError(key+'数据未就绪/已过期')
        return self.data[key][0]
    def existing(self):
        return bool(self.get('valid').data and self.buf.can_transform('map','base_link',rclpy.time.Time()))
    def wait_for_inputs(self, timeout=45.):
        """Allow independently started ROS publishers and TF to become ready together."""
        deadline = time.monotonic() + timeout
        saw_localization = False
        while True:
            if hasattr(self, 'abort_check'):
                self.abort_check()
            now = time.monotonic()
            live = {key: msg for key, (msg, received) in self.data.items()
                    if now - received <= (60. if key == 'map' else .5)}
            pending = [key for key in ('map', 'odom', 'scan', 'valid', 'armed',
                                       'scan_gate', 'gate', 'adapter') if key not in live]
            if 'armed' in live and live['armed'].data:
                raise ValueError('控制已使能，不允许重新定位')
            if 'gate' in live and json.loads(live['gate'].data).get('mode') != 'idle':
                raise ValueError('任务门控不是空闲状态，不重新定位')
            if 'adapter' in live and json.loads(live['adapter'].data).get('stop'):
                raise ValueError('速度适配器保护锁定，不自动复位')
            if 'scan_gate' in live:
                gate = live['scan_gate'].data
                if gate.startswith('latched:'):
                    raise ValueError('避障扫描保护锁定：' + gate)
                if gate != 'ready:ok':
                    pending.append('scan_gate=' + gate)
            if 'scan' in live:
                frame = live['scan'].header.frame_id
                if not frame or not self.buf.can_transform('base_link', frame, rclpy.time.Time()):
                    pending.append('雷达到 base_link 的 TF')
            map_pose = self.buf.can_transform('map', 'base_link', rclpy.time.Time())
            valid = 'valid' in live and live['valid'].data
            saw_localization = saw_localization or map_pose or valid or getattr(self, 'manual_seed_seen', False)
            if saw_localization:
                # An operator may seed AMCL while the remaining nodes start.
                # Once a map pose is observed, never fall through to reseeding.
                if not map_pose:
                    pending.append('map 到 base_link 的 TF')
                if not valid:
                    pending.append('已有地图位姿，等待定位健康检查通过')
            if not pending:
                return bool(valid and map_pose)
            if now >= deadline:
                raise ValueError('等待启动数据超时：' + '、'.join(pending))
            self.spin(.05)

    def reused_pose(self):
        self.report['result'] = 'reused_existing'
        print('已有有效定位，已保留当前位置。', flush=True)

    def retain_external_pose(self):
        if getattr(self, 'manual_seed_seen', False) or self.buf.can_transform('map', 'base_link', rclpy.time.Time()):
            if self.wait_for_inputs():
                self.reused_pose()
                return True
            raise ValueError('检测到其他来源已设置定位，等待人工复核')
        return False

    def stationary(self):
        if hasattr(self,'abort_check'):self.abort_check()
        if self.get('armed').data:raise ValueError('控制已使能，不允许重新定位')
        if self.get('scan_gate').data!='ready:ok':raise ValueError('避障扫描未就绪')
        if json.loads(self.get('gate').data).get('mode')!='idle':raise ValueError('任务门控不是空闲状态，不重新定位')
        if json.loads(self.get('adapter').data).get('stop'):raise ValueError('存在保护锁存，不自动复位')
        o=self.get('odom');v=o.twist.twist
        if math.hypot(v.linear.x,v.linear.y)>.015 or abs(v.angular.z)>.03:raise ValueError('机器人尚未停稳')
        p=o.pose.pose;return (p.position.x,p.position.y,yaw(p.orientation))
    def points(self,s):
        tf=self.buf.lookup_transform('base_link',s.header.frame_id,rclpy.time.Time());t=tf.transform
        return scan_points(s.ranges,s.angle_min,s.angle_increment,(t.translation.x,t.translation.y,yaw(t.rotation)))
    def save(self):self.out.joinpath('result.json').write_text(json.dumps(self.report,ensure_ascii=False,indent=2))
    def run(self):
        if self.wait_for_inputs():
            self.reused_pose()
            return
        origin=self.stationary();s=self.get('scan');m=self.get('map',60);self.spin(.6)
        if not stable_pose(origin,self.stationary()):raise ValueError('等待期间发生移动')
        grid=np.array(m.data).reshape(m.info.height,m.info.width);matcher=Matcher(grid,m.info.resolution,(m.info.origin.position.x,m.info.origin.position.y,yaw(m.info.origin.orientation)))
        pts=self.points(s);print('正在用实时扫描搜索地图位置，机器人保持静止……',flush=True)
        with ThreadPoolExecutor(max_workers=1) as ex:
            cancelled=Event()
            future=ex.submit(matcher.search,pts,cancelled);deadline=time.monotonic()+40
            try:
                while not future.done():
                    self.spin(.05)
                    if getattr(self,'manual_seed_seen',False) or self.buf.can_transform('map','base_link',rclpy.time.Time()):
                        cancelled.set()
                        if self.retain_external_pose():
                            return
                        raise ValueError('检测到外部定位，请核对位姿')
                    if time.monotonic()>deadline:raise ValueError('匹配超时，改用手动定位')
                    if not stable_pose(origin,self.stationary()):raise ValueError('匹配期间机器人发生移动')
                result=future.result()
            finally:
                cancelled.set()
        self.report['match']=result
        if self.retain_external_pose():
            return
        ok,why=confident(result)
        if not ok:raise ValueError(why)
        b=result['best']
        if hasattr(self, 'authorize_seed'):
            self.authorize_seed(origin)
        self.spin(.35)
        if self.retain_external_pose():
            return
        if len(self.scans)<3:raise ValueError('缺少连续扫描')
        stamps=[v.header.stamp.sec*1000000000+v.header.stamp.nanosec for v in self.scans]
        if not all(c>a for a,c in zip(stamps,stamps[1:])):raise ValueError('扫描时间没有连续推进')
        checks=[]
        for scan in self.scans:
            p=self.points(scan);values,d=matcher.score(p,np.array([[b['x'],b['y']]]),b['yaw'])
            checks.append({'score':float(values[0]),'hit_fraction':float(np.mean(d[0]<.3))})
        self.get('scan')  # Require a live scan, not just three cached historical frames.
        self.report['recent_scan_checks']=checks
        if any(v['score']>.18 or v['hit_fraction']<.85 for v in checks):raise ValueError('最新扫描不再支持匹配位置')
        if not stable_pose(origin,self.stationary()):raise ValueError('初始化前发生移动')
        if self.retain_external_pose():
            return
        receivers=sorted((e.node_namespace,e.node_name) for e in self.n.get_subscriptions_info_by_topic('/initialpose'))
        expected=[('/','amcl'),('/','localization_health')]
        if hasattr(self, 'manual_seed_seen'):
            expected.append((self.n.get_namespace(), self.n.get_name()))
        if receivers!=sorted(expected):raise ValueError('定位接收节点与当前部署不一致')
        msg=PoseWithCovarianceStamped();msg.header.frame_id='map';msg.header.stamp=self.get('odom').header.stamp
        msg.pose.pose.position.x=b['x'];msg.pose.pose.position.y=b['y'];msg.pose.pose.orientation.z=math.sin(b['yaw']/2);msg.pose.pose.orientation.w=math.cos(b['yaw']/2)
        msg.pose.covariance[0]=.25;msg.pose.covariance[7]=.25;msg.pose.covariance[35]=math.radians(15)**2
        # Exactly one publication; failure after this line never triggers an automatic retry.
        if hasattr(self, 'consume_seed_permit'):
            self.consume_seed_permit()
        self.report.update(initialpose_count=1,result='initialpose_sent',published_unix=time.time());self.save();self.pub.publish(msg)
        print(f"已发布一次自动定位初值：({b['x']:.2f}, {b['y']:.2f})，朝向{math.degrees(b['yaw']):.1f}°。",flush=True)
        stable=None;deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            self.spin(.05)
            try:valid=self.existing() and not self.get('armed').data and self.get('scan_gate').data=='ready:ok'
            except ValueError:valid=False
            if valid:
                if stable is None:stable=time.monotonic()
                if time.monotonic()-stable>=2:
                    self.report['result']='localized';print('定位健康检查通过。可以在图上检查机器人位置并选点；尚未发送运动目标。',flush=True);return
            else:stable=None
        raise ValueError('一次初始化后健康检查尚未通过，不自动重试')

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);args=p.parse_args();rclpy.init();node=AutoLocalizer(Path(args.output))
    try:node.run()
    except Exception as e:
        node.report.update(result='manual_required',reason=str(e));print('自动定位未完成：'+str(e)+'。请用2D Pose Estimate手动标位置。',flush=True);return 2
    finally:node.save();node.n.destroy_node();rclpy.shutdown()
    return 0
if __name__=='__main__':raise SystemExit(main())
