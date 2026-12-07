import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from localization_health import LocalizationHealth, ScanAlignment


def healthy():
    g=LocalizationHealth()
    for i in range(5):
        t=10+i*.4
        g.odom(t, True)
        g.transform(t, t+.1, (0.,0.,0.))
        g.pose(t, t-.1, (.01,0.,.01,.01))
        g.updates.pose(t-.1, (0.,0.,0.))
        g.aligned_scan_time=t
        g.evaluate(t)
    assert g.evaluate(11.61)==(True,"ok")
    return g


def test_startup_requires_pose_and_tf():
    g=LocalizationHealth();g.odom(10,True)
    assert not g.evaluate(10)[0]


def test_static_pose_need_not_publish_every_second():
    g=healthy()
    for i in range(100):
        t=11.7+i*.1;g.odom(t,True);g.transform(t,t+.1,(0.,0.,0.))
        g.aligned_scan_time=t
        g.updates.scan(t,t,(.08 * (-1)**i,.08,0.))
        assert g.evaluate(t)==(True,"ok")


def test_amcl_tf_stops_or_repeats():
    for repeat in (False, True):
        g=healthy();g.odom(12.2,True)
        if repeat:g.transform(12.2,11.7,(0.,0.,0.))
        assert g.evaluate(12.2)[0] is False


def test_bad_covariance_latches_after_ready():
    for cov in ((1.,0.,.01,.01),(.01,0.,.01,1.),(float('nan'),0.,.01,.01),(-1.,0.,.01,.01),(.01,.5,.01,.01)):
        g=healthy();g.pose(11.7,11.6,cov)
        g.odom(11.7,True);g.transform(11.7,11.8,(0.,0.,0.))
        assert not g.evaluate(11.7)[0]
        g.pose(11.8,11.7,(.01,0.,.01,.01))
        assert not g.evaluate(11.8)[0]


def test_map_correction_jump_latches():
    for pose in ((.7,0.,0.),(0.,0.,.5)):
        g=healthy();g.transform(11.7,11.8,pose)
        assert not g.evaluate(11.7)[0]


def test_odom_failure_latches_and_startup_can_recover():
    g=healthy();g.odom(11.7,False);assert not g.evaluate(11.7)[0]
    g.odom(11.8,True);assert not g.evaluate(11.8)[0]


def test_moving_without_filter_updates_stops():
    g=healthy()
    for i in range(20):
        t=11.7+i*.1;g.odom(t,True);g.transform(t,t+.1,(0.,0.,0.));g.motion(t, (.03*i,0.,0.))
        g.aligned_scan_time=t
        g.updates.scan(t,t,(.03*i,0.,0.))
        valid,reason=g.evaluate(t)
    assert not valid and reason == 'pose_not_updating_while_moving'


def test_new_initialpose_after_ready_latches():
    g=healthy();g.reinitialize();assert not g.evaluate(11.7)[0]


def test_clock_rollback_and_old_pose_rejected():
    g=healthy();assert not g.evaluate(10.)[0]
    g=healthy();g.pose(12.,5.,(.01,0.,.01,.01));assert not g.evaluate(12.)[0]



def test_correction_jump_is_measured_at_robot():
    arm=34.
    turn=math.radians(1.)
    # Rotation about the current body position; the distant odom origin shifts 0.59 m.
    about_robot=(arm*(1.-math.cos(turn)),-arm*math.sin(turn),turn)
    for body_shift,expected in ((.01,None),(.55,'map_correction_jump')):
        g=healthy()
        g.motion(11.69,(arm,0.,0.))
        g.transform(11.7,11.8,(about_robot[0]+body_shift,about_robot[1],turn))
        assert g.fault==expected
    g=healthy();g.motion(11.,(arm,0.,0.))
    g.transform(11.7,11.8,about_robot)
    assert g.fault=='map_correction_jump'
    g=healthy();g.motion(11.69,(arm,0.,0.))
    g.transform(11.7,11.8,(0.,0.,turn))
    assert g.fault=='map_correction_jump'

def test_alignment_waits_for_tf_and_interpolates_heading():
    gate = LocalizationHealth()
    alignment = ScanAlignment()
    alignment.transform(1000000000, (0., 0., math.pi-.06), 10.)
    alignment.submit('pose', 1000000000, 10.01)
    alignment.submit('scan', 1050000000, 10.06)
    alignment.drain(gate, 10.07)
    assert gate.aligned_scan_time is None
    alignment.transform(1100000000, (.24, .02, -math.pi+.06), 10.11)
    alignment.drain(gate, 10.11)
    assert gate.updates.crossing == (10.11, 1050000000, 'xy')
    assert gate.updates.max_excursion[3] < 4.

def test_missing_aligned_inputs_cannot_keep_navigation_healthy():
    gate = healthy()
    for i in range(8):
        t = 11.7 + i*.1
        gate.odom(t, True)
        gate.transform(t, t+.1, (0.,0.,0.))
        gate.evaluate(t)
    assert gate.fault == 'localization_scan_or_odom_tf_stale'
    gate = healthy()
    alignment = ScanAlignment()
    alignment.submit('pose', 12000000000, 12.)
    alignment.drain(gate, 12.36)
    assert gate.fault == 'pose_odom_tf_missing'
