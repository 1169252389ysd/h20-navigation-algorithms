import unittest,math
from waypoint_transition import goal_for_waypoint,TOKEN,heading_tolerance
class Transition(unittest.TestCase):
 def test_waypoint_has_no_requested_heading(self):
  pts=[(0,0,1),(1,1,2),(1,-1,-2)]
  self.assertEqual(goal_for_waypoint(pts,0),((0,0,0),TOKEN))
  self.assertEqual(goal_for_waypoint(pts,1),((1,1,0),TOKEN))
 def test_last_heading_kept(self):self.assertEqual(goal_for_waypoint([(0,0,2)],0),((0,0,2),''))
 def test_coincident_rejected(self):
  with self.assertRaises(ValueError):goal_for_waypoint([(0,0,0),(.001,0,0)],0)
 def test_invalid_rejected(self):
  with self.assertRaises(ValueError):goal_for_waypoint([(0,0,0),(float('nan'),0,0)],0)
  with self.assertRaises(ValueError):heading_tolerance('/untrusted/tree.xml')
 def test_modes(self):self.assertIsNone(heading_tolerance(TOKEN));self.assertIsNone(heading_tolerance('b2w:waypoint-transition:v1'));self.assertEqual(heading_tolerance(''),.1)
if __name__=='__main__':unittest.main()

class TransitionGeometry(unittest.TestCase):
 def grid(self):
  import numpy as np
  from route_geometry import Grid
  data=np.full((100,160),100);data[41:59,:]=0
  return Grid(data,.05,(-2,-2.5))
 def test_waypoint_path_ends_at_arrival_tangent(self):
  from route_geometry import condition_path
  g=self.grid();raw=[(0,0,0),(1,0,0)];goal=(1,0,math.pi/2)
  with self.assertRaises(ValueError):condition_path(raw,(0,0,0),goal,g)
  r=condition_path(raw,(0,0,0),goal,g,transition=True)
  self.assertEqual(r['poses'][-1],[1,0,0])
  self.assertTrue(g.sweep(r['poses']))
 def test_arrival_collision_still_blocks(self):
  from route_geometry import condition_path
  g=self.grid();g.data[:,60]=100
  with self.assertRaises(ValueError):condition_path([(0,0,0),(1,0,0)],(0,0,0),(1,0,math.pi/2),g,transition=True)
