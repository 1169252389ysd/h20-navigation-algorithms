import unittest
from auto_resume_policy import AutoResumeBudget
class Tests(unittest.TestCase):
 def test_stable_delay_and_budget(self):
  a=AutoResumeBudget();reason='adapter paused: raw_overspeed'
  for j in range(3):
   self.assertFalse(a.ready(10*j,10*j,reason,True,True));self.assertFalse(a.ready(10*j+1,10*j,reason,True,True))
   self.assertTrue(a.ready(10*j+5,10*j,reason,True,True));a.consume()
  self.assertFalse(a.ready(40,30,reason,True,True))
 def test_unhealthy_motion_reset_hold(self):
  a=AutoResumeBudget();r='Local trajectory blocked';a.ready(0,0,r,True,True)
  self.assertFalse(a.ready(4,0,r,False,True));self.assertFalse(a.ready(5,0,r,True,True));self.assertFalse(a.ready(6,0,r,True,False));self.assertFalse(a.ready(7,0,r,True,True));self.assertTrue(a.ready(9,0,r,True,True))
 def test_hard_and_unknown_faults_never_auto(self):
  for r in ['adapter paused: external_estop','adapter paused: pause_stop_unconfirmed','control conflict','navigator stopped; operator review required']:
   a=AutoResumeBudget();self.assertFalse(a.eligible(r))
if __name__=='__main__':unittest.main()
