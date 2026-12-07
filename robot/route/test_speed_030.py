import unittest,json,math
from motion_limits import CRUISE_MAX_MPS,API_FORWARD_MAX,FEEDBACK_OVERSPEED_MPS
from speed_adapter_core import SpeedAdapter
from nav_gate_core import NavigationGate
from route_policy import RequestAudit

def step(a,t,v,target=.3):
 for k in ('armed','scan','localization'):a.gate(k,True,t)
 a.feedback(v,0,0,100+t,100+t,t);a.command(target,0,0,t)
 return a.tick(t,100+t)
def fresh():
 a=SpeedAdapter();step(a,0,0,0);return a
class Speed030(unittest.TestCase):
 def test_forward_stall_boundary(self):
  for feedback in (-.006, 0., .0049, .005, .008):
   with self.subTest(feedback=feedback):
    a=fresh()
    for i in range(1,33):
     r=step(a,i*.1,feedback,.03)
     if i<=30:self.assertFalse(r.stop)
    if feedback<.005:
     self.assertEqual(r.state,'no_progress')
     self.assertEqual(r.actuator_input,0.)
    else:
     self.assertFalse(r.stop)
     self.assertEqual(r.integral,0.)
 def test_target_and_api_distinct(self):
  self.assertEqual(CRUISE_MAX_MPS,.3);self.assertEqual(API_FORWARD_MAX,.6);self.assertEqual(FEEDBACK_OVERSPEED_MPS,.45)
  ff=.15+(.3-.0315)*.05/(.06885-.0315)
  self.assertLess(ff+.03+SpeedAdapter.I_MAX,API_FORWARD_MAX)
 def test_cruise_and_gate_accept_030(self):
  a=fresh();g=NavigationGate(allow_yaw=True)
  for k in ('armed','scan','localization'):g.gate(k,True,0)
  g.start(0);g.command(.3,0,.04,.05);self.assertEqual(g.tick(.05)[0],.3)
  for i in range(1,181):r=step(a,.05*i,.3)
  self.assertFalse(r.stop);self.assertGreater(r.actuator_input,.45);self.assertLessEqual(r.actuator_input,.6)
 def test_overspeed_still_stops(self):
  a=fresh()
  for i in range(1,7):r=step(a,i*.05,.46)
  self.assertTrue(r.stop);self.assertEqual(r.state,'raw_overspeed');self.assertEqual(r.actuator_input,0)
 def test_reject_over_target(self):
  a=fresh();r=step(a,.05,.3,.301);self.assertTrue(r.stop)
 def test_zero_and_scan_pause_still_immediate(self):
  for pause in (False,True):
   a=fresh()
   for i in range(1,181):step(a,.05*i,.3)
   if pause:a.gate('scan',False,9.05);r=a.tick(9.05,109.05)
   else:r=step(a,9.05,.3,0)
   self.assertEqual(r.actuator_input,0)
 def test_request_audit_matches_api_limit(self):
  a=RequestAudit();a.observe(1008,0,json.dumps({'x':0,'y':0,'z':0}),True)
  a.observe(1008,1,json.dumps({'x':.6,'y':0,'z':0}),True)
  with self.assertRaises(ValueError):a.observe(1008,2,json.dumps({'x':.601,'y':0,'z':0}),True)
 def test_latency_and_braking_inside_lookahead(self):
  # Design bound only: .6s reaction, .5m/s^2 braking, at overspeed envelope.
  stop=FEEDBACK_OVERSPEED_MPS*.6+FEEDBACK_OVERSPEED_MPS**2/(2*.5)
  self.assertLess(stop,1.)
if __name__=='__main__':unittest.main()
