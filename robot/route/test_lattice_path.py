import unittest,math
import numpy as np
from route_geometry import Grid,condition_lattice_path
class Tests(unittest.TestCase):
 def grid(self):return Grid(np.zeros((100,100),dtype=int),.1,(-5.,-5.))
 def test_preserves_in_place_and_heading(self):
  raw=[[0,0,0],[0,0,math.pi/2],[0,1,math.pi/2]]
  r=condition_lattice_path(raw,raw[0],raw[-1],self.grid());p=r['poses']
  self.assertEqual(r['kind'],'lattice_se2');self.assertTrue(any(math.dist(a[:2],b[:2])<1e-8 and abs(a[2]-b[2])>.001 for a,b in zip(p,p[1:])))
  self.assertEqual(p[-1],raw[-1])
 def test_center_free_but_rectangular_body_collision_rejected(self):
  g=self.grid();g.data[50,56]=100
  with self.assertRaisesRegex(ValueError,'lattice footprint sweep blocked'):condition_lattice_path([[0,0,0],[0,1,0]],(0,0,0),(0,1,0),g)
 def test_rotation_sweep_checks_between_endpoints(self):
  g=self.grid();g.data[54,54]=100
  with self.assertRaisesRegex(ValueError,'lattice footprint sweep blocked'):condition_lattice_path([[0,0,0],[0,0,math.pi/2]],(0,0,0),(0,0,math.pi/2),g)
 def test_wrong_heading_missing_is_not_silently_rebuilt(self):
  with self.assertRaises(ValueError):condition_lattice_path([[0,0],[1,0]],(0,0,0),(1,0,0),self.grid())
if __name__=='__main__':unittest.main()
