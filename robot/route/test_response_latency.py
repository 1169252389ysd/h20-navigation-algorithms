import unittest
from types import SimpleNamespace
from unittest.mock import patch

from auto_resume_policy import AutoResumeBudget
from goal_policy import confirm_goal_stop


class ResponseLatency(unittest.TestCase):
 def test_only_first_geometry_retry_skips_fixed_cooldown(self):
  for reason in ('Local trajectory blocked','smac footprint sweep blocked'):
   budget=AutoResumeBudget()
   self.assertFalse(budget.ready(.5,0,reason,True,True))
   self.assertFalse(budget.ready(2.49,0,reason,True,True))
   self.assertTrue(budget.ready(2.5,0,reason,True,True))
   budget.consume();budget.since=None
   self.assertFalse(budget.ready(10.5,10,reason,True,True))
   self.assertFalse(budget.ready(12.5,10,reason,True,True))
   self.assertTrue(budget.ready(15,10,reason,True,True))
  for reason in ('adapter paused: raw_overspeed','raw planner failed','route_deviation'):
   budget=AutoResumeBudget();self.assertFalse(budget.ready(.5,0,reason,True,True))
   self.assertFalse(budget.ready(2.5,0,reason,True,True))

 def test_goal_handoff_requires_fresh_continuous_standstill(self):
  for scenario in ('stationary','moving','interrupted','stale','disarm_delayed','armed','no_yaw','commanded','adapter_fault'):
   with self.subTest(scenario=scenario):
    now=10.
    obj=SimpleNamespace(gates={})
    def feedback():
     stamp=9.9 if scenario=='stale' else now
     armed=scenario=='armed' or (scenario=='disarm_delayed' and now<11.)
     obj.gates['armed']=(armed,stamp)
     moving=scenario=='moving' or (scenario=='interrupted' and 10.3<now<10.7)
     v=SimpleNamespace(x=.12 if moving else 0.,y=0.)
     obj.odom=(SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(linear=v))),stamp)
     state=dict(stop=(scenario=='adapter_fault'), actuator_input=.1 if scenario=='commanded' else 0.,
                angular_input=0.)
     if scenario!='no_yaw':state['measured_yaw_rate']=0.
     obj.adapter=(state,stamp)
    def tick(dt):
     nonlocal now
     now+=dt;feedback()
    feedback()
    with patch('goal_policy.time.monotonic',lambda:now),patch('goal_policy.time.sleep',tick):
     result=confirm_goal_stop(10.,lambda:(obj.gates['armed'],obj.odom,obj.adapter))
    expected={'stationary':.5,'interrupted':1.2,'disarm_delayed':1.5}
    self.assertEqual(result,scenario in expected)
    self.assertAlmostEqual(now-10.,expected.get(scenario,2.),delta=.06)


if __name__=='__main__':
 unittest.main()
