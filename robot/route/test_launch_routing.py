import importlib.util,unittest
from pathlib import Path
from launch import LaunchContext
from launch.utilities import perform_substitutions
p=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('entry',p/'navigation.launch.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Tests(unittest.TestCase):
 def actions(self,value):
  c=LaunchContext();c.launch_configurations['connect_robot']=value;c.launch_configurations['enable_straight_escape']='false'
  return c,m.bridge(c)
 def test_private_by_explicit_false(self):
  c,a=self.actions('false');pairs=[(perform_substitutions(c,x),perform_substitutions(c,y)) for x,y in a[0]._Node__remappings]
  self.assertIn(('/api/sport/request','/b2w_dry_run/sport/request'),pairs)
  self.assertIn(('/api/sport/response','/b2w_dry_run/sport/response'),pairs)
 def test_real_true_routing(self):
  c,a=self.actions('true');pairs=[(perform_substitutions(c,x),perform_substitutions(c,y)) for x,y in a[0]._Node__remappings]
  self.assertIn(('/api/sport/request','/api/sport/request'),pairs)
 def test_malformed_rejected(self):
  with self.assertRaises(ValueError):self.actions('tru')
 def test_rotation_progress_plugin_installed(self):
  self.assertIn('nav2_controller::PoseProgressChecker',Path('/opt/ros/humble/share/nav2_controller/plugins.xml').read_text())
 def test_launch_construction(self):self.assertGreater(len(m.generate_launch_description().entities),10)
if __name__=='__main__':unittest.main()
