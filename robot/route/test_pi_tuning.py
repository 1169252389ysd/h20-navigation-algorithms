import unittest
from steering_core import SteeringAdapter

def step(a,t,v,target=.1):
 for k in ('armed','scan','localization'):a.gate(k,True,t)
 a.feedback(v,0.,0.,100+t,100+t,t)
 a.command(target,0.,0.,t)
 return a.tick(t,100+t)
class Tests(unittest.TestCase):
 def fresh(self):
  a=SteeringAdapter();step(a,0,0,0);return a
 def test_sustained_above_target_can_remove_all_forward_push(self):
  a=self.fresh()
  for i in range(1,401):r=step(a,i*.05,.149)
  self.assertFalse(r.stop);self.assertLessEqual(r.actuator_input,1e-8)
 def test_can_hold_low_input_at_target(self):
  a=self.fresh()
  for i in range(1,121):step(a,i*.05,.14)
  r=step(a,6.05,.1)
  self.assertLess(r.actuator_input,.14);self.assertLess(a.integral,-.10)
 def test_negative_correction_faster_but_bounded(self):
  a=self.fresh();step(a,.05,.14)
  old=a.integral;step(a,.10,.14)
  self.assertGreater(old-a.integral,.006*.05)
  self.assertLessEqual(old-a.integral,.03*.05+1e-9)
 def test_positive_learning_keeps_old_rate_and_ramp(self):
  a=self.fresh();last=0.
  for i in range(1,81):
   before=a.integral;r=step(a,i*.05,.05)
   self.assertLessEqual(a.integral-before,.006*.05+1e-9)
   self.assertLessEqual(r.actuator_input-last,.08*.05+1e-9);last=r.actuator_input
 def test_zero_fault_and_stale_still_stop(self):
  a=self.fresh()
  for i in range(1,51):step(a,i*.05,.08)
  self.assertEqual(step(a,2.55,.08,0).actuator_input,0)
  for i in range(52,59):r=step(a,i*.05,SteeringAdapter.OVERSPEED+.01)
  self.assertEqual(r.state,'raw_overspeed');self.assertEqual(r.actuator_input,0)
 def test_target_reduction_and_integral_do_not_command_reverse(self):
  a=self.fresh()
  for i in range(1,121):step(a,i*.05,.14)
  for i in range(121,141):
   r=step(a,i*.05,.10,.05);self.assertGreaterEqual(r.actuator_input,0);self.assertLessEqual(r.actuator_input,.30)
if __name__=='__main__':unittest.main(verbosity=2)
