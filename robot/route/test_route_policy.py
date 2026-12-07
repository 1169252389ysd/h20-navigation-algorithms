import math,unittest
from route_policy import RouteGuard,validate_goal,path_budget
class Tests(unittest.TestCase):
 def test_long_goal_and_reverse_heading(self):validate_goal((0,0,0),(16,0,math.pi),35)
 def test_far_and_nonfinite(self):
  for p in [(36,0,0),(math.nan,0,0)]:
   with self.assertRaises(ValueError):validate_goal((0,0,0),p,35)
 def test_budget(self):
  length,seconds=path_budget([(0,0,0),(0,2,0),(2,2,0)],35,900)
  self.assertEqual(length,4);self.assertGreater(seconds,80);self.assertLessEqual(seconds,900)
 def test_uturn_budget_includes_rotation(self):
  _,straight=path_budget([(0,0,0),(.4,0,0)],35,900)
  _,turn=path_budget([(0,0,0),(0,0,math.pi),(-.4,0,math.pi)],35,900)
  self.assertGreater(turn,straight+20);self.assertLessEqual(turn,900)
 def test_detour_rejected_over_cap(self):
  with self.assertRaises(ValueError):path_budget([(0,0,0),(20,0,0),(0,1,0)],35,900)
 def test_corner_and_rotation_allowed(self):
  g=RouteGuard([(0,0,0),(0,2,0),(2,2,0)],8)
  self.assertEqual(g.observe((0,0,0),(0,0,0),0),'ok')
  self.assertEqual(g.observe((0,0,math.pi),(0,0,math.pi),1),'ok')
  self.assertEqual(g.observe((0,1,math.pi/2),(0,1,math.pi/2),2),'ok')
  self.assertEqual(g.observe((1,2,0),(1,2,0),3),'ok')
 def test_local_detour_allowed(self):
  g=RouteGuard([(0,0,0),(3,0,0)],8)
  self.assertEqual(g.observe((1,.8,0),(1,.8,0),0),'ok')
  self.assertEqual(g.observe((1,.8,0),(1,.8,0),1),'ok')
 def test_cross_track_sustained(self):
  g=RouteGuard([(0,0,0),(3,0,0)],8)
  self.assertEqual(g.observe((1,1.1,0),(1,1.1,0),0),'ok')
  self.assertEqual(g.observe((1,1.1,0),(1,1.1,0),.5),'route_deviation')
 def test_path_updates_do_not_renew_distance_budget(self):
  g=RouteGuard([(0,0,0),(3,0,0)],1)
  g.observe((0,0,0),(0,0,0),0);g.set_path([(0,0,0),(4,0,0)])
  self.assertEqual(g.observe((1.1,0,0),(1.1,0,0),1),'travel_budget')
 def test_no_empty_path(self):
  with self.assertRaises(ValueError):RouteGuard([],8)
if __name__=='__main__':unittest.main()
