import unittest
from steering_core import SteeringAdapter

def step(a,t,v,target,yaw=0):
 for k in ('armed','scan','localization'):a.gate(k,True,t)
 a.feedback(v,0.,0.,100+t,100+t,t);a.command(target,0.,yaw,t)
 return a.tick(t,100+t)
class Tests(unittest.TestCase):
 def fresh(self):
  a=SteeringAdapter();step(a,0,0,0);return a
 def test_start_no_step(self):
  a=self.fresh();r=step(a,.05,0,.1)
  self.assertGreater(r.actuator_input,0);self.assertLessEqual(r.actuator_input,.00400001)
 def test_ramp_and_tracking(self):
  a=self.fresh();last=0
  for i in range(1,61):
   r=step(a,i*.05,.08,.1);self.assertFalse(r.stop);self.assertLessEqual(r.actuator_input-last,.00400001);last=r.actuator_input
  self.assertGreater(last,.20);self.assertLessEqual(last,.3)
 def test_feedback_overshoot_releases_push(self):
  a=self.fresh()
  for i in range(1,61):r=step(a,i*.05,.08,.1)
  prior=r.actuator_input
  for i in range(61,65):r=step(a,i*.05,.145,.1)
  self.assertLess(r.actuator_input,prior-.05);self.assertLessEqual(r.actuator_input,.14);self.assertLessEqual(a.integral,0)
 def test_zero_immediate_restart_small(self):
  a=self.fresh()
  for i in range(1,61):step(a,i*.05,.08,.1)
  self.assertEqual(step(a,3.05,0,0).actuator_input,0)
  self.assertLessEqual(step(a,3.1,0,.1).actuator_input,.00400001)
 def test_scan_pause_immediate(self):
  a=self.fresh()
  for i in range(1,61):step(a,i*.05,.08,.1)
  a.gate('scan',False,3.05);self.assertEqual(a.tick(3.05,103.05).actuator_input,0)
 def test_overspeed_latches(self):
  a=self.fresh()
  for i in range(1,7):r=step(a,i*.05,.46,.1)
  self.assertTrue(r.stop);self.assertEqual(r.state,'raw_overspeed');self.assertEqual(r.actuator_input,0)
 def test_stale_stops(self):
  a=self.fresh();step(a,.05,0,.1);r=a.tick(.5,100.5);self.assertTrue(r.stop);self.assertEqual(r.actuator_input,0)
 def test_turn_only_still_works(self):
  a=self.fresh();r=step(a,.05,0,0,-.1);self.assertEqual(r.actuator_input,0);self.assertLess(r.angular_input,0)
if __name__=='__main__':unittest.main(verbosity=2)
