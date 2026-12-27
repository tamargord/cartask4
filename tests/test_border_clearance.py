import unittest
import numpy as np
from autonomy import Lane, Settings, arc_margins, protect_turn


class BorderClearance(unittest.TestCase):
    def test_turns_respect_both_sides(self):
        cfg = Settings(trim=-16,lock=10.3,wheelbase=.317)
        z = np.linspace(.89,1.65,16)
        for sign,request in [(1,100),(-1,0)]:
            mid = np.column_stack((sign*.045*z*z,z))
            lane = Lane(mid-[.34,0],mid+[.34,0],mid.copy(),1.,.2,0.,False)
            wheel = protect_turn(lane,request,cfg)
            before,after = arc_margins(lane,[request,wheel],cfg)
            self.assertGreater(after,before)
            self.assertGreater(after,0.)
            self.assertGreaterEqual(sign*(wheel-34),0.)
            lane.center[:,0] += .2
            self.assertEqual(wheel,protect_turn(lane,request,cfg))
            lane.inferred=True
            self.assertEqual(request,protect_turn(lane,request,cfg))
        self.assertEqual(protect_turn(lane,34,cfg),34)
