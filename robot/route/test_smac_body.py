import unittest, math
import numpy as np
from route_geometry import Grid, condition_path
class BodyTests(unittest.TestCase):
 def grid(self): return Grid(np.zeros((100,100),dtype=int),.1,(-5.,-5.))
 def test_grid_anchor_offset_not_false_turn(self):
  g=np.ones((100,100),int)*100;g[30:37,5:70]=0
  grid=Grid(g,.15,(-5,-5))
  raw=[[-2.075+i*.15,.025] for i in range(27)]
  result=condition_path(raw,(-2,0,0),(1.9,0,0),grid)
  self.assertTrue(grid.sweep(result['poses']))
 def test_side_body_collision(self):
  g=self.grid();g.data[53,55]=100
  with self.assertRaisesRegex(ValueError,'smac footprint sweep blocked'):
   condition_path([[0,0],[1,0]],(0,0,0),(1,0,0),g)
 def test_turn_sweep(self):
  g=self.grid();g.data[54,54]=100
  with self.assertRaisesRegex(ValueError,'smac footprint sweep blocked'):
   condition_path([[0,0],[0,0]],(0,0,0),(0,0,math.pi/2),g)
 def test_soft_cost_not_obstacle(self):
  g=self.grid();g.data[:]=99
  p=condition_path([[0,0],[1,0]],(0,0,0),(1,0,0),g)
  self.assertEqual(p['collision_authority'],'global_and_local_footprint')
 def test_no_intermediate_rotation_primitive(self):
  p=condition_path([[0,0],[1,0],[1,1]],(0,0,0),(1,1,math.pi/2),self.grid())['poses']
  for a,b in zip(p[1:-2],p[2:-1]): self.assertGreater(math.dist(a[:2],b[:2]),0)
if __name__=='__main__':unittest.main()
