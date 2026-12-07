import unittest,math
from nav_gate_core import NavigationGate
class Tests(unittest.TestCase):
 def gate(self):
  g=NavigationGate(allow_yaw=True)
  for k in ('armed','scan','localization'):g.gate(k,True,0.)
  g.start(0.);return g
 def test_recorded_large_curvature_turns_before_forward(self):
  g=self.gate();g.command(.05,0.,.30467603473,.1)
  self.assertEqual(g.tick(.1)[0],0.);self.assertAlmostEqual(g.desired_yaw,.3);self.assertEqual(g.mode,'running')
 def test_negative_turn_cap(self):
  g=self.gate();g.command(0.,0.,-.5,.1);self.assertEqual(g.tick(.1)[0],0.);self.assertEqual(g.desired_yaw,-.3)
 def test_small_correction_preserved(self):
  g=self.gate();g.command(.05,0.,.04,.1);self.assertEqual(g.tick(.1)[0],.05);self.assertEqual(g.desired_yaw,.04)
 def test_invalid_never_clamped_to_motion(self):
  for vx,vy,w in [(.31,0,0),(.05,.1,0),(.05,0,math.nan)]:
   g=self.gate();g.command(vx,vy,w,.1);self.assertEqual(g.tick(.1)[0],0.);self.assertEqual(g.mode,'closed')
 def test_new_session_deadline_not_renewed(self):
  g=self.gate();g.start(899.)
  for k in ('armed','scan','localization'):g.gate(k,True,900.)
  g.command(.05,0,0,900.);self.assertEqual(g.tick(900.)[1],'deadline')
 def test_successful_stop_can_reset_but_running_cannot(self):
  g=self.gate();self.assertFalse(g.reset_after_stop(.1));g.cancel();g.gate('armed',False,.1)
  self.assertTrue(g.reset_after_stop(.1));self.assertEqual(g.mode,'idle')
 def test_fault_cannot_reset(self):
  g=self.gate();g.stop('scan_stale');g.gate('armed',False,.1)
  self.assertFalse(g.reset_after_stop(.1));self.assertEqual(g.mode,'closed')
if __name__=='__main__':unittest.main()
