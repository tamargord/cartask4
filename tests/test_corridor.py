import unittest
import numpy as np
from autonomy import Settings, Command, Lane
from corridor_mpc import plan

class TestCorridor(unittest.TestCase):
    def setUp(self):
        self.cfg=Settings(algorithm='mpc')
        z=np.linspace(.27,.60,20)
        mid=np.column_stack((.38*z*z,z))
        self.lane=Lane(mid-[.32,0],mid+[.32,0],mid.copy(),.95,.17,0.,False)

    def pick(self):
        return plan(self.lane,self.cfg,Command(),.04)

    def test_guide_can_be_wrong(self):
        result=self.pick()
        self.assertGreater(result[0],50)
        self.lane.center[:,0] -= .25
        self.assertEqual(result,self.pick())

    def test_preview_requires_matching_borders(self):
        from autonomy import extend_observed_lane
        wide=self.lane
        near=Lane(wide.left[:9],wide.right[:9],wide.center[:9],.9,.15,0.,False)
        joined=extend_observed_lane(near,wide)
        self.assertEqual(len(joined.left),20)
        self.assertEqual(joined.clearance,near.clearance)
        wide.right=wide.right+[.1,0]
        self.assertIs(extend_observed_lane(near,wide),near)
        wide.right=wide.right-[.1,0]
        wide.inferred=True
        self.assertIs(extend_observed_lane(near,wide),near)

    def test_mirror(self):
        wheel=self.pick()[0]
        self.lane.left,self.lane.right=self.lane.right*[-1,1],self.lane.left*[-1,1]
        self.assertAlmostEqual(wheel+self.pick()[0],100)

    def test_blocked_or_missing(self):
        self.lane.inferred=True
        self.assertIsNone(self.pick())
        self.lane.inferred=False
        self.lane.right[8:11,0]=self.lane.left[8:11,0]+.15
        self.assertIsNone(self.pick())

    def test_both_edges_shift_out_of_reach(self):
        self.lane.left[:,0]+=1
        self.lane.right[:,0]+=1
        self.assertIsNone(self.pick())
