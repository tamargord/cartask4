import unittest
from unittest.mock import Mock
import numpy as np
from autonomy import Lane, Pilot, Settings, bend_demand, camera_model
from rc_race import motor_bytes


def road(slope):
    z = np.linspace(.89, 1.9, 20)
    mid = np.column_stack((slope*(z-z[0]), z))
    return Lane(mid-[.32,0], mid+[.32,0], mid, 1., .205, 0., False)


class ApproachTests(unittest.TestCase):
    def test_needs_both_edges(self):
        lane = road(.4)
        self.assertEqual(bend_demand(lane), 1.)
        lane.right[:,0] = .32
        self.assertEqual(bend_demand(lane), 0.)
        lane = road(-.4)
        self.assertEqual(bend_demand(lane), -1.)
        lane.inferred = True
        self.assertEqual(bend_demand(lane), 0.)

    def test_trim_and_corner_throttle(self):
        cfg = Settings(trim=-16, near=1.25, far=1.75, throttle_min=15,
                       throttle_max=17, bend_approach=True)
        for slope in (0., -.4, .4):
            pilot = Pilot(cfg, camera_model(True))
            lane = road(slope)
            pilot.detector.detect = Mock(return_value=lane)
            for i in range(30):
                cmd = pilot.update(None, i*.04)
            steer, power = motor_bytes(cmd,cfg)
            self.assertEqual(power, 143 if slope else 145)
            if slope:
                self.assertGreater((steer-108)*slope, 0)
            else:
                self.assertAlmostEqual(cmd.wheel, 34.)
            lane.clearance = 0.
            self.assertEqual(motor_bytes(pilot.update(None,1.2),cfg), (128,128))
            pilot.detector.detect.return_value = None
            self.assertEqual(motor_bytes(pilot.update(None,1.24),cfg), (128,128))
