import unittest
from types import SimpleNamespace
import numpy as np
from autonomy import drift_lead

class DriftTest(unittest.TestCase):
    def test_tightening_left(self):
        from autonomy import tightening_left
        t=np.linspace(0,1,17)
        center=np.column_stack((-.35*t*t,t))
        lane=SimpleNamespace(center=center,left=center-[.32,0],right=center+[.32,0],
                             error=0.,clearance=.20,confidence=.95,inferred=False)
        self.assertEqual(tightening_left(lane,-.3),-4.)
        self.assertEqual(tightening_left(lane,.3),0.)
        lane.inferred=True
        self.assertEqual(tightening_left(lane,-.3),0.)
        lane.inferred=False
        center[:,0]=-.35*t
        self.assertEqual(tightening_left(lane,-.3),0.)

    def test_straight_boost(self):
        from rc_race import settings, motor_bytes, Command
        cfg=settings(True,overrides=dict(straight_boost_only=True,throttle_min=17,throttle_max=18))
        lane=SimpleNamespace(error=0,center=np.zeros((23,2)),inferred=False,
                             confidence=1.,clearance=.2)
        cmd=Command(lane=lane,wheel=50+cfg.trim,speed=cfg.top)
        self.assertEqual(motor_bytes(cmd,cfg)[1],146)
        lane.center[-1,0]=.15
        self.assertEqual(motor_bytes(cmd,cfg)[1],145)
        lane.center[-1,0]=0
        lane.inferred=True
        self.assertEqual(motor_bytes(cmd,cfg)[1],145)
        cmd.speed=0
        self.assertEqual(motor_bytes(cmd,cfg),(128,128))

    def test_bounds_and_gates(self):
        lane=SimpleNamespace(error=.05,center=np.column_stack([np.ones(23),np.arange(23)]),
                             inferred=False,confidence=.95,clearance=.15)
        w=np.array([1.,0,0,0,0,0,0])
        self.assertEqual(drift_lead(lane,1,w),2)
        self.assertEqual(drift_lead(lane,-1,w),0)
        self.assertEqual(drift_lead(lane,1,-w),0)
        lane.error=-.05
        self.assertEqual(drift_lead(lane,-1,w),-2)
        for field,value in [('inferred',True),('confidence',.8),('clearance',.03)]:
            with self.subTest(field=field):
                other=SimpleNamespace(**{**vars(lane),field:value})
                self.assertEqual(drift_lead(other,-1,w),0)
