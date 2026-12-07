import unittest
from steering_core import SteeringAdapter
from nav_gate_core import NavigationGate

def feed(a,t,v=0.,w=0.,armed=False):
 for k,val in [('armed',armed),('scan',True),('localization',True)]:a.gate(k,val,t)
 a.feedback(v,0.,w,100+t,100+t,t)
class Tests(unittest.TestCase):
 def paused(self):
  a=SteeringAdapter();feed(a,0,armed=True);a.fail('raw_overspeed');feed(a,.05,armed=False);return a
 def test_no_automatic_clear(self):
  a=self.paused()
  for i in range(2,21):feed(a,i*.05)
  self.assertEqual(a.fault,'raw_overspeed');self.assertEqual(a.tick(1,101).actuator_input,0)
 def test_explicit_reset_stopped_then_neutral_required(self):
  a=self.paused()
  for i in range(2,16):feed(a,i*.05)
  self.assertTrue(a.acknowledge_pause(.75,100.75));self.assertFalse(a.fault);self.assertTrue(a.needs_neutral)
  feed(a,.8,armed=True);a.command(.1,0,0,.8);self.assertIsNone(a.cmd)
 def test_reject_armed_motion_stale_and_short_hold(self):
  for mode in ['armed','moving','stale','short']:
   a=self.paused()
   for i in range(2,16):feed(a,i*.05,v=.02 if mode=='moving' else 0,armed=mode=='armed')
   if mode=='short':feed(a,.76,.05);feed(a,.8)
   t=2. if mode=='stale' else (.8 if mode=='short' else .75)
   self.assertFalse(a.acknowledge_pause(t,100+t))
 def test_external_stop_escalates_and_cannot_ack(self):
  a=self.paused();a.fail('external_estop')
  for i in range(2,16):feed(a,i*.05)
  self.assertEqual(a.fault,'external_estop');self.assertFalse(a.acknowledge_pause(.75,100.75))
 def test_reset_needs_scan_and_localization(self):
  for key in ['scan','localization']:
   a=self.paused()
   for i in range(2,16):feed(a,i*.05)
   a.gate(key,False,.75);self.assertFalse(a.acknowledge_pause(.75,100.75))
 def test_disarm_gate_reset_only_without_other_fault(self):
  a=NavigationGate(True)
  for k in ['armed','scan','localization']:a.gate(k,True,0)
  a.start(0);a.gate('armed',False,.1);self.assertTrue(a.reset_after_stop(.1))
  a.stop('unsupported_velocity');self.assertFalse(a.reset_after_stop(.1))
if __name__=='__main__':unittest.main(verbosity=2)
