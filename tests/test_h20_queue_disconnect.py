"""Disconnected operator ROS participant, real queue nodes, simulated Nav2 actions."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_h20_ui import Backend
from h20_queue_protocol import COMMAND, STATE, command_qos, message, identifier
from std_msgs.msg import String
from std_msgs.msg import Bool
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import MultiThreadedExecutor

MAP = '/offline/example/map.yaml'


class MovingBackend(Backend):
    def __init__(self):
        self.x = 2.
        super().__init__()

    def publish(self):
        self.valid.publish(Bool(data=True))
        self.armed.publish(Bool(data=False))
        tf = TransformStamped()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'base_link'
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.transform.translation.x = self.x
        tf.transform.translation.y = 3.
        tf.transform.rotation.w = 1.
        self.tf.sendTransform(tf)

    def execute(self, handle):
        goal = handle.request.pose.pose.position.x
        self.goals.append(goal)
        time.sleep(.85)
        if handle.is_cancel_requested:
            handle.canceled()
        elif self.mode == 'abort':
            handle.abort()
        else:
            self.x = goal
            handle.succeed()
        return NavigateToPose.Result()


class TestOnboardQueue(unittest.TestCase):
    def test_disconnect_reconnect(self):
        isolation = patch.dict(os.environ, {'ROS_LOCALHOST_ONLY':'1', 'ROS_DOMAIN_ID':os.getenv('H20_QUEUE_TEST_DOMAIN', '178'),
                                            'RMW_IMPLEMENTATION':'rmw_fastrtps_cpp'})
        isolation.start()
        self.addCleanup(isolation.stop)
        os.environ.pop('CYCLONEDDS_URI', None)
        os.environ.pop('ROS_DISCOVERY_SERVER', None)
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        d = Path(temp.name)
        config = d / 'config.json'
        config.write_text(json.dumps(dict(host='localhost', user='offline', repo='/offline', map=MAP)))
        env = {**os.environ, 'B2W_OPERATOR_CONFIG':str(config), 'PYTHONUNBUFFERED':'1'}
        backend = MovingBackend()
        self.addCleanup(backend.destroy_node)
        executor = MultiThreadedExecutor(num_threads=5)
        executor.add_node(backend)
        thread = threading.Thread(target=executor.spin)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(executor.shutdown)
        state = {}
        statuses = []
        requests = []
        mirror = backend.create_publisher(String, '/offline/queue_downlink', 10)
        downlink = True
        def route_state(msg):
            state.update(json.loads(msg.data))
            if downlink:
                mirror.publish(msg)
        backend.create_subscription(String, STATE, route_state, 10)
        backend.create_subscription(String, COMMAND, lambda m:requests.append(json.loads(m.data)), command_qos())
        backend.create_subscription(String, '/b2w_ui/status', lambda m:statuses.append(m.data), 10)
        panel = backend.create_publisher(String,'/b2w_ui/command',10)
        rpc = backend.create_publisher(String,COMMAND,command_qos())

        def spawn(label, script, *args):
            log = (d/(label+'.log')).open('a')
            child = subprocess.Popen([sys.executable,str(ROOT/'scripts'/script),*args],
                                     stdout=log, stderr=subprocess.STDOUT, env=env)
            log.close()
            def stop():
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:child.wait(timeout=3)
                    except subprocess.TimeoutExpired:child.kill();child.wait()
            self.addCleanup(stop)
            return child

        def until(pred, limit=12):
            end=time.monotonic()+limit
            while time.monotonic()<end:
                if pred():return
                time.sleep(.025)
            logs='\n'.join(p.read_text()[-1600:] for p in d.glob('*.log'))
            self.fail(f'timeout. goals={backend.goals} state={state} status={statuses[-1:]}\n{logs}')

        def open_ui(label):
            statuses.clear()
            ui=spawn(label,'h20_mission_ui.py','--execute','--missions-dir',str(d/'operator'),'-r',STATE+':=/offline/queue_downlink')
            until(lambda: statuses and '定位有效' in statuses[-1] and panel.get_subscription_count())
            return ui

        def kill_ui(ui):
            ui.kill()
            ui.wait(timeout=4)
            self.assertIsNotNone(ui.returncode)

        owner=spawn('owner','h20_onboard_queue.py','--map',MAP,'--directory',str(d/'robot'))
        until(lambda:state.get('token'))
        ui=open_ui('first')
        for x in (40,42,45,48,50):
            panel.publish(String(data=f'add {x} 3 0'))
        until(lambda:any('航点 5' in s for s in statuses))
        panel.publish(String(data='start'))
        until(lambda:backend.goals==[24.] and requests)
        task=state['id']
        self.assertTrue(task)
        original=dict(next(x for x in requests if x['op']=='start'))
        kill_ui(ui)
        until(lambda:state['index']>=2 and state['busy'])
        print('OFFLINE progress', state['index'], 'goals', list(backend.goals),flush=True)
        ui=open_ui('second')
        until(lambda:any('H20 已接收' in s for s in statuses))
        self.assertEqual(state['id'],task)
        rpc.publish(message(**original))  # Lost receipt and duplicate delivery.
        ui.send_signal(signal.SIGINT)  # Normal RViz cleanup also detaches without cancelling.
        self.assertEqual(ui.wait(timeout=4),0)
        until(lambda:state['index']==5 and not state['busy'])
        ui=open_ui('third')
        until(lambda:any('所有选点已到达' in s for s in statuses))
        self.assertEqual(backend.goals,[24.,40.,42.,45.,48.,50.])
        self.assertEqual(state['id'],task)
        rpc.publish(message(**original))
        stale={**original,'request':identifier()}
        rpc.publish(message(**stale))
        until(lambda:state['rejected'].get('request')==stale['request'])
        self.assertEqual(len(backend.goals),6)
        print('RECONNECTED completed id',task,'goals',backend.goals,flush=True)

        # Suppress the receipt and every subsequent queue snapshot on the client leg.
        # The backend and recorder still observe the real queue on its normal topic.
        before=len(backend.goals)
        downlink=False
        panel.publish(String(data='start'))
        until(lambda:state['id']!=task and state['busy'])
        task=state['id']
        until(lambda:state['index']==5 and not state['busy'])
        until(lambda:any('连接中断' in s for s in statuses))
        statuses.clear()
        downlink=True
        until(lambda:any('所有选点已到达' in s for s in statuses))
        self.assertEqual(backend.goals[before:],[40.,42.,45.,48.,50.])
        self.assertEqual(json.loads((d/'operator/.h20_progress.json').read_text())['next_index'],5)
        print('LOST RECEIPT reattached after completion',task,'goals',backend.goals[before:],flush=True)

        # An explicit next run can be stopped, then resumed at the unfinished waypoint.
        panel.publish(String(data='start'))
        until(lambda:state['id']!=task and state['index']==1 and state['busy'])
        panel.publish(String(data='stop'))
        until(lambda:not state['busy'])
        index=state['index']
        self.assertLess(index,5)
        owner.send_signal(signal.SIGINT); owner.wait(timeout=5)
        before=len(backend.goals)
        token=state['token']
        owner=spawn('owner-restarted','h20_onboard_queue.py','--map',MAP,'--directory',str(d/'robot'))
        until(lambda:state['token']!=token)
        self.assertFalse(state['busy'])
        self.assertEqual(index,state['index'])
        self.assertEqual(before,len(backend.goals))
        panel.publish(String(data='start'))
        until(lambda:state['index']==5 and not state['busy'])
        self.assertEqual(backend.goals[before:],[40.,42.,45.,48.,50.][index:])
        print('RESTART explicit resume index',index,'goals',backend.goals[before:],flush=True)


if __name__=='__main__':
    unittest.main()
