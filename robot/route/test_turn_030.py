import unittest,json
from nav_gate_core import NavigationGate
from steering_core import SteeringAdapter
from route_policy import RequestAudit
class Turn030(unittest.TestCase):
 def gate(self):
  g=NavigationGate(allow_yaw=True)
  for k in ('armed','scan','localization'):g.gate(k,True,0)
  g.start(0);return g
 def test_combined_point_three_is_not_forced_to_stop(self):
  for sign in (-1,1):
   g=self.gate();g.command(.15,0,sign*.3,.05)
   self.assertEqual(g.tick(.05)[0],.15);self.assertAlmostEqual(g.desired_yaw,sign*.3)
 def test_excess_turn_still_caps_and_stops_translation(self):
  g=self.gate();g.command(.3,0,.31,.05)
  self.assertEqual(g.tick(.05)[0],0);self.assertEqual(g.desired_yaw,.3)
 def step(self,a,t,wz,target=.3,v=.15):
  for k in ('armed','scan','localization'):a.gate(k,True,t)
  a.feedback(v,0,wz,100+t,100+t,t);a.command(v,0,target,t)
  return a.tick(t,100+t)
 def test_adapter_and_audit_agree_mixed_input_both_directions(self):
  for sign in (-1,1):
   a=SteeringAdapter();self.step(a,0,0,0,0)
   audit=RequestAudit();audit.observe(1008,0,json.dumps({'x':0,'y':0,'z':0}),True)
   for i in range(1,31):
    r=self.step(a,i*.05,sign*.2,sign*.3)
    self.assertFalse(r.stop);self.assertLessEqual(abs(r.angular_input),.55)
    audit.observe(1008,i,json.dumps({'x':r.actuator_input,'y':0,'z':r.angular_input}),True)
   self.assertGreater(abs(r.angular_input),.32)
   with self.assertRaises(ValueError):audit.observe(1008,31,json.dumps({'x':.15,'y':0,'z':sign*.551}),True)
 def test_zero_and_overspeed_remain_effective(self):
  a=SteeringAdapter();self.step(a,0,0,0,0)
  for i in range(1,15):r=self.step(a,i*.05,.2)
  r=self.step(a,.75,.2,0,0);self.assertEqual(r.angular_input,0);self.assertEqual(r.actuator_input,0)
  for i in range(16,23):r=self.step(a,i*.05,.51)
  self.assertTrue(r.stop);self.assertEqual(r.angular_input,0)
 def test_above_requested_body_cap_rejected(self):
  a=SteeringAdapter();self.step(a,0,0,0,0)
  self.assertTrue(self.step(a,.05,0,.301).stop)
if __name__=='__main__':unittest.main()
