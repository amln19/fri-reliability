from dataclasses import replace
import math
import unittest
from pass_gate import LoopRoute, GateConfig, PassDetector


BASE = 1_800_000_000_000_000_000


class PassTests(unittest.TestCase):
    def setUp(self):
        self.route = LoopRoute([(0,0),(4,0),(4,4),(0,4)])
        self.config = GateConfig(1.,1.5,.3)
        self.detector = PassDetector(self.route,self.config,True)
        self.seq = 0
        self.t = 0.

    def sample(self,x,y=0.,yaw=0.,speed=.2,session='one',dt=.1):
        self.t += dt
        self.seq += 1
        stamp = BASE+round(self.t*1e9)
        m = dict(vehicle_id='utav14',map_id='roundabout',route_id='roundabout_lap',
                 session_id=session,sequence=self.seq,generated_at_ns=stamp,
                 pose_at_ns=stamp,velocity_at_ns=stamp,x=x,y=y,yaw=yaw,speed_mps=speed)
        return self.detector.observe(m,self.t,stamp)

    def pass_car(self):
        for value in range(80,161,2):
            result = self.sample(value/100)
        return result

    def test_observed_pass_opens_brief_window_and_expires(self):
        self.assertEqual(self.pass_car()['decision'],'GO')
        for _ in range(12):
            result = self.sample(1.62)
        self.assertEqual(result['decision'],'WAIT')
        self.assertIn('expired',result['reason'])

    def test_starting_after_clearance_does_not_authorize(self):
        for i in range(20):
            self.assertEqual(self.sample(1.8+i*.01)['decision'],'WAIT')

    def test_missed_inside_zone_does_not_authorize(self):
        self.detector = PassDetector(self.route,replace(self.config,jump_allowance_m=1.),True)
        self.sample(.98)
        self.assertEqual(self.sample(1.52)['phase'],'WAIT_APPROACH')

    def test_outage_breaks_partial_pass_and_revokes_go(self):
        self.sample(.98)
        self.sample(1.1)
        self.assertEqual(self.sample(1.55,dt=.7)['decision'],'WAIT')
        self.setUp()
        self.assertEqual(self.pass_car()['decision'],'GO')
        result = self.detector.decision(self.t+.4,BASE+round((self.t+.4)*1e9))
        self.assertEqual(result['decision'],'WAIT')

    def test_reverse_off_lane_fast_and_jump_reset(self):
        for kwargs in (dict(yaw=math.pi),dict(speed=-.1),dict(y=.8),dict(speed=.8)):
            self.setUp()
            self.sample(.98)
            self.assertEqual(self.sample(1.1,**kwargs)['phase'],'WAIT_APPROACH')
        self.setUp()
        self.sample(.98)
        self.sample(1.1)
        self.assertEqual(self.sample(2.3)['phase'],'WAIT_APPROACH')

    def test_restart_does_not_complete_old_pass(self):
        self.sample(.98)
        self.sample(1.1)
        self.assertEqual(self.sample(1.52,session='restarted')['decision'],'WAIT')

    def test_waypoint_pause_waits_then_allows_observed_resumption(self):
        for value in range(80,121,2):
            self.sample(value/100)
        for _ in range(20):
            self.assertEqual(self.sample(1.2,speed=0)['decision'],'WAIT')
        for value in range(122,161,2):
            result=self.sample(value/100)
        self.assertEqual(result['decision'],'GO')

    def test_unknown_clock_or_wrong_route_never_go(self):
        self.detector = PassDetector(self.route,self.config,False)
        self.assertEqual(self.pass_car()['decision'],'WAIT')
        self.setUp()
        self.detector = PassDetector(self.route,replace(self.config,route_id='other'),True)
        self.assertEqual(self.pass_car()['decision'],'WAIT')

    def test_gate_can_cross_lap_boundary(self):
        self.detector = PassDetector(self.route,GateConfig(15.8,.2,.3),True)
        for i in range(41):
            s=(15.6+i*.02)%16
            if s>=12:
                result=self.sample(0,16-s,yaw=-math.pi/2)
            else:
                result=self.sample(s,0,yaw=0)
        self.assertEqual(result['decision'],'GO')

    def test_invalid_geometry_rejected(self):
        with self.assertRaises(ValueError):
            PassDetector(self.route,replace(self.config,clear_s=10.),True)
        with self.assertRaises(ValueError):
            LoopRoute([(0,0),(0,0),(1,1)])


if __name__=='__main__':
    unittest.main()
