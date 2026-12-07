import os,sys,time,threading,tempfile,unittest
import json
from unittest.mock import Mock, patch
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PointStamped,TransformStamped
from std_msgs.msg import Bool,String
from nav_msgs.msg import Path as NavPath
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from tf2_ros import TransformBroadcaster
from h20_mission_ui import H20MissionUI,remaps
class Backend(Node):
 def __init__(self):
  super().__init__('ui_fake_backend');self.goals=[];self.modes=[];self.headings=[];self.starts=[];self.mode='success';self.delay=0.;self.clock_offset=0.;self.freeze_tf=False;self.group=ReentrantCallbackGroup()
  self.nav=ActionServer(self,NavigateToPose,'/navigate_to_pose',self.execute,goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self.group)
  self.plan=ActionServer(self,ComputePathToPose,'/compute_path_to_pose',self.plan_execute,callback_group=self.group)
  self.points=self.create_publisher(PointStamped,'/b2w_ui/clicked_point',10)
  self.valid=self.create_publisher(Bool,'/b2w_nav/navigation_valid',10);self.armed=self.create_publisher(Bool,'/b2w_nav/control_armed',10);self.tf=TransformBroadcaster(self)
  self.pose_valid = True
  self.create_timer(.03,self.publish)
 def publish(self):
  self.valid.publish(Bool(data=self.pose_valid));self.armed.publish(Bool(data=False))
  if self.freeze_tf:return
  t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_link';t.header.stamp=(self.get_clock().now()+rclpy.duration.Duration(seconds=self.clock_offset)).to_msg();t.transform.translation.x=2.;t.transform.translation.y=3.;t.transform.rotation.w=1.;self.tf.sendTransform(t)
 def accept(self,_):time.sleep(self.delay);return GoalResponse.ACCEPT
 def execute(self,h):
  self.modes.append(h.request.behavior_tree);q=h.request.pose.pose.orientation;self.headings.append(2*__import__("math").atan2(q.z,q.w))
  self.goals.append((h.request.pose.pose.position.x,h.request.pose.pose.position.y));end=time.monotonic()+(.2 if self.mode!='wait' else 4)
  while time.monotonic()<end:
   if h.is_cancel_requested:h.canceled();return NavigateToPose.Result()
   time.sleep(.01)
  if self.mode=='abort':h.abort()
  else:h.succeed()
  return NavigateToPose.Result()
 def plan_execute(self,h):
  self.starts.append((h.request.start.pose.position.x,h.request.start.pose.position.y));r=ComputePathToPose.Result();r.path.header.frame_id='map';r.path.poses=[h.request.start,h.request.goal];h.succeed();return r
class TestUI(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  # The fake backend serves the same navigation actions as the real H20.
  localhost=patch.dict(os.environ, {'ROS_LOCALHOST_ONLY': '1'})
  localhost.start();cls.addClassCleanup(localhost.stop)
  rclpy.init(args=['--ros-args',*remaps()],domain_id=int(os.getenv('H20_UI_TEST_DOMAIN', '103')))
 @classmethod
 def tearDownClass(cls):rclpy.shutdown()
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.backend=Backend();self.ui=H20MissionUI(self.tmp.name,True);self.ex=MultiThreadedExecutor(num_threads=4);self.ex.add_node(self.backend);self.ex.add_node(self.ui);self.thread=threading.Thread(target=self.ex.spin);self.thread.start();self.wait(lambda:self.ui.backend_ready())
 def tearDown(self):
  self.ui.stop_mission();time.sleep(.35);self.ex.shutdown();self.thread.join();self.ui.destroy_node();self.backend.destroy_node();self.tmp.cleanup()
 def wait(self,fn,seconds=4):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   if fn():return
   time.sleep(.02)
  self.fail('timeout: '+self.ui.nav_state)
 def click(self,x,y):
  m=PointStamped();m.header.frame_id='map';m.point.x=float(x);m.point.y=float(y);self.ui.on_click(m)
 def test_collect_preview_then_start_two(self):
  self.click(3,3);self.click(4,3);self.wait(lambda:len(self.backend.starts)==2);self.assertEqual(self.backend.goals,[]);self.assertEqual(self.backend.starts[0],(2.,3.))
  self.ui.start_mission('');self.wait(lambda:self.ui.nav_state=='所有选点已到达');self.assertEqual(self.backend.goals,[(3.,3.),(4.,3.)])
 def test_stop_after_success_resumes_pending_point(self):
  self.click(3,3);self.click(4,3)
  self.ui.start_mission('')
  self.wait(lambda:self.ui.index==1)
  self.ui.stop_mission()
  self.wait(lambda:not self.ui.mission_pending and self.ui.follow_goal_handle is None)
  before=len(self.backend.goals)
  self.assertEqual(__import__('json').loads(self.ui.progress_file.read_text())['next_index'],1)
  self.ui.start_mission('');self.wait(lambda:self.ui.nav_state=='所有选点已到达')
  self.assertEqual(self.backend.goals[before:],[(4.,3.)])
 def test_distant_goal_uses_path_length_and_retains_original_index(self):
  from h20_mission_ui import next_navigation_leg
  target,mode,final=next_navigation_leg([(0,0),(0,15),(20,15)],(20,15,1.1),'')
  self.assertEqual(target,(7.,15.,0.));self.assertTrue(mode);self.assertFalse(final)
  self.backend.mode='wait';self.click(62,3);self.ui.start_mission('')
  self.wait(lambda:len(self.backend.goals)==1)
  self.assertEqual(self.backend.goals,[(24.,3.)]);self.assertEqual(self.ui.index,0)
 def test_intermediate_position_only_and_last_yaw(self):
  import math
  self.click(3,3);self.click(3,4);self.ui.start_mission('');self.wait(lambda:self.ui.nav_state=='所有选点已到达')
  self.assertEqual(self.backend.modes,['b2w:waypoint-position:v2','']);self.assertAlmostEqual(self.backend.headings[0],0.);self.assertAlmostEqual(self.backend.headings[1],math.pi/2)
 def test_private_click_topic_only_collects(self):
  m=PointStamped();m.header.frame_id='map';m.point.x=3.;m.point.y=3.;self.backend.points.publish(m)
  self.wait(lambda:len(self.ui.waypoints)==1);self.assertEqual(self.backend.goals,[])
 def test_preview_never_sends(self):
  self.ui.execute_allowed=False;self.click(3,3);self.ui.start_mission('');time.sleep(.3);self.assertEqual(self.backend.goals,[])
 def finish_relocalization(self, status):
  folder = Path(self.tmp.name) / 'relocalization'
  folder.mkdir(exist_ok=True)
  (folder / 'status.json').write_text(json.dumps(status))
  self.ui.relocalize_folder = folder
  self.ui.relocalize_process = Mock(poll=Mock(return_value=2))
  self.wait(lambda: self.ui.relocalize_process is None)

 def test_relocalize_error_survives_preview_until_explicit_start(self):
  shown = []
  self.backend.create_subscription(String, '/b2w_ui/status', lambda msg: shown.append(msg.data), 10)
  self.click(3,3)
  self.click(4,3)
  self.ui.index = 1
  self.ui.save_progress()
  error = '重定位未完成：H20 SSH 连接超时'
  self.finish_relocalization({'done': True, 'success': False, 'message': error})
  self.wait(lambda: any(error in msg and '执行将从第2/2点继续' in msg for msg in shown))
  self.assertEqual(json.loads(self.ui.progress_file.read_text())['next_index'], 1)
  self.assertEqual(self.backend.goals, [])
  self.ui.start_mission('')
  self.wait(lambda: self.ui.nav_state == '所有选点已到达')
  self.assertEqual(self.backend.goals, [(4.,3.)])
  self.assertEqual(self.ui.relocalize_status, '')

 def test_relocalize_interrupted_stage_then_new_request_and_fresh_pose(self):
  self.finish_relocalization({'done': False, 'message': '正在连接 H20'})
  self.assertIn('未完成', self.ui.relocalize_status)
  self.assertIn('正在连接 H20', self.ui.relocalize_status)
  with patch('h20_mission_ui.shutil.which', return_value=None):
   self.ui.begin_relocalize()
  self.assertIn('无法打开', self.ui.relocalize_status)
  self.assertNotIn('正在连接 H20', self.ui.relocalize_status)
  self.backend.pose_valid = False
  self.wait(lambda: self.ui.relocalize_saw_invalid)
  self.assertTrue(self.ui.relocalize_status)
  self.backend.pose_valid = True
  self.wait(lambda: not self.ui.relocalize_status)
  self.assertEqual(self.backend.goals, [])
 def test_abort_stops_queue(self):
  self.backend.mode='abort';self.click(3,3);self.click(4,3);self.ui.start_mission('');self.wait(lambda:len(self.backend.goals)==1 and not self.ui.running);self.assertEqual(len(self.backend.goals),1)
 def test_cancel_before_acceptance(self):
  self.backend.delay=.3;self.backend.mode='wait';self.click(3,3);self.click(4,3);self.ui.start_mission('');self.assertTrue(self.ui.mission_pending);self.ui.stop_mission();self.wait(lambda:not self.ui.mission_pending and self.ui.follow_goal_handle is None);self.assertLessEqual(len(self.backend.goals),1)
 def test_invalid_and_stale_pose(self):
  self.click(float('nan'),2);self.assertEqual(self.ui.waypoints,[]);self.click(3,3);self.ui.pose_time=-1e9;self.ui.start_mission('');self.assertEqual(self.backend.goals,[])
 def test_remote_clock_offset_and_stopped_tf(self):
  self.backend.clock_offset=2.0;time.sleep(.7);self.assertTrue(self.ui.backend_ready())
  self.backend.freeze_tf=True;time.sleep(1.2);self.assertFalse(self.ui.backend_ready())
 def test_fault_refusal_is_explicit_and_sends_nothing(self):
  self.click(3,3)
  self.ui.health['scan_gate_state']=('latched:safety_fault',time.monotonic())
  self.ui.start_mission('')
  self.assertIn('故障锁定',self.ui.nav_state)
  self.assertEqual(self.backend.goals,[])
 def test_backend_rejection_reason_survives_result(self):
  from types import SimpleNamespace
  self.ui.running=True;self.ui.request_sent_at=time.monotonic()
  self.ui.backend_status(String(data='{"state":"rejected","reason":"real API DDS baseline changed"}'))
  self.ui.nav_accepted(SimpleNamespace(result=lambda:SimpleNamespace(accepted=False)))
  self.assertIn('DDS',self.ui.nav_state)
  self.ui.backend_status(String(data='{"state":"rejected","reason":"real API DDS baseline changed"}'))
  self.assertIn('DDS',self.ui.nav_state)
 def test_saved_path_explicit_load(self):
  self.click(3,3);self.ui.save_mission('test');self.ui.waypoints=[];self.assertTrue(self.ui.load_mission('test'));self.assertEqual(self.ui.waypoints,[(3.,3.,0.)]);self.assertEqual(self.backend.goals,[])
if __name__=='__main__':unittest.main(verbosity=2)
