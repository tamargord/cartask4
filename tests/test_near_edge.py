import unittest
import numpy as np
from autonomy import Lane, Pilot, Settings, camera_model


class NearEdgeTests(unittest.TestCase):
    def test_clipped_outer_border_keeps_near_measurement(self):
        for sign in (-1,1):
            for shift in (0.,-.04):
                d=Pilot(Settings(algorithm='mpc',extend_borders=True),
                        dict(camera_model(True),paper_edges=True)).detector
                d.width=.768
                d.previous=sign*np.linspace(-.234+shift,-.74+shift,23)
                d.last=0.
                rows=[[.15],[.13],[.105],[-.77,.0825],[-.80,.06],
                      [-.83,.04],[-.86,.01],[-.89,-.01]]
                d.ground.stripes=lambda f: iter([sorted(sign*(v+shift) for v in row)
                                                for row in rows]+[[] for _ in range(15)])
                lane=d.detect(None,.04)
                self.assertIsNotNone(lane)
                self.assertAlmostEqual(lane.clearance,.035+shift,places=4)

    def test_recenter_before_opposite_bend(self):
        for side in (-1, 1):
            pilot = Pilot(Settings(), dict(camera_model(True), paper_edges=True))
            z = np.linspace(.89, 1.55, 14)
            x = side * np.linspace(.23, -.22, len(z))
            lane = Lane(np.c_[x-.4,z], np.c_[x+.4,z], np.c_[x,z],
                        .85, .05, x[0], False)
            pilot.detector.detect = lambda frame, now: lane
            cmd = pilot.update(None, 0.)
            self.assertGreater(side*cmd.target[0], 0)
            self.assertLessEqual(cmd.target[1], z[3]+1e-6)
            lane.clearance = 0.
            self.assertEqual(pilot.update(None, .04).speed, 0.)

    def test_dash_replacing_nearest_boundary(self):
        for sign in (-1, 1):
            pilot = Pilot(Settings(), dict(camera_model(True), paper_edges=True))
            detector = pilot.detector
            detector.width = .768
            rows = [[-.505,.05],[-.5225,.395],[-.5475,.0075,.3875]]
            rows.extend([[-.55,.38] for _ in detector.ground.z[3:]])
            stripes = [sorted(sign*x for x in row) for row in rows]
            detector.ground.stripes = lambda frame: iter(stripes)
            detector.previous = np.full(len(rows), -.06*sign)
            detector.last = 0.
            lane = detector.detect(None, .04)
            self.assertIsNotNone(lane)
            self.assertGreater(lane.clearance, .2)


    def test_boundary_enters_after_two_partial_rows(self):
        pilot = Pilot(Settings(), dict(camera_model(True), paper_edges=True, grid_half=290))
        rows = [[-.29,.41],[-.24,.43],[-.18,.71],[-.14,.48,.74],[-.10,.50,.78]]
        rows.extend([[-.08,.80] for _ in pilot.detector.ground.z[5:]])
        pilot.detector.ground.stripes = lambda frame: iter(rows)
        lane = pilot.detector.detect(None, 0.)
        self.assertIsNotNone(lane)
        self.assertGreater(lane.right[0,0], .65)
        self.assertGreater(lane.error, .2)


    def test_no_launch_from_half_lane(self):
        pilot = Pilot(Settings(), dict(camera_model(True), paper_edges=True))
        rows = [[.18],[-.34,.16],[-.36,.13],[.10],[-.42,.08],[-.44,.04],
                [-.90,-.49,.01],[-.95,-.03],[-.99,-.58,-.07]]
        rows.extend([[] for _ in pilot.detector.ground.z[len(rows):]])
        pilot.detector.ground.stripes = lambda frame: iter(rows)
        self.assertEqual(pilot.update(None, 0.).speed, 0.)


    def test_dash_and_single_edge_before_full_sections(self):
        pilot = Pilot(Settings(), dict(camera_model(True), paper_edges=True))
        detector = pilot.detector
        detector.width = .768
        rows = [[-.435,.125],[-.4525],[-.4725,.0875,.475],[-.495,.07,.47]]
        rows.extend([[-.5175,.465] for _ in detector.ground.z[4:]])
        detector.ground.stripes = lambda frame: iter(rows)
        detector.previous = np.zeros(len(rows))
        detector.last = 0.
        lane = detector.detect(None, .04)
        self.assertIsNotNone(lane)
        self.assertGreater(lane.clearance, .25)


    def test_start_inside_widening_turn(self):
        pilot = Pilot(Settings(), dict(camera_model(True), paper_edges=True))
        rows = [[-.50,.07,.54],[-.48,.16,.60],[-.47,.26,.66],
                [-.45,.35,.72],[-.42,.44,.78],[-.39,.52,.85]]
        rows.extend([[] for _ in pilot.detector.ground.z[6:]])
        pilot.detector.ground.stripes = lambda frame: iter(rows)
        cmd = pilot.update(None,0.)
        self.assertIsNotNone(cmd.lane)
        self.assertGreater(cmd.lane.clearance,.3)
        self.assertGreater(cmd.wheel,50)


    def test_left_bend_lead_requires_consistent_paired_edges(self):
        cfg = Settings(near=1.25,far=1.75)
        p = Pilot(cfg,dict(camera_model(True),paper_edges=True))
        z = np.linspace(.89,1.97,23)
        x = -.47*(z-z[0])
        lane = Lane(np.c_[x-.4,z],np.c_[x+.4,z],np.c_[x,z],.99,.26,0.,False)
        p.detector.ground.stripes = lambda frame: iter([])
        p.detector.detect = lambda frame,now: lane
        control = Pilot(cfg,dict(camera_model(True),paper_edges=True))
        control.detector.detect = p.detector.detect
        for i in range(10):
            control.bend_frames = 0
            baseline = control.update(None,i*.04)
            actual = p.update(None,i*.04)
            if i<3:
                self.assertEqual(actual.wheel,baseline.wheel)
        self.assertLess(actual.wheel,baseline.wheel)
        lane.inferred = True
        p.update(None,.4)
        self.assertEqual(p.bend_frames,0)
        lane.clearance = 0.
        self.assertEqual(p.update(None,.44).speed,0.)


    def test_split_guide_on_wide_turn(self):
        pilot = Pilot(Settings(near=1.25, far=1.75, trim=-16, wheelbase=.317,
                               lock=10.3, gain=1.45, right_gain=1.95),
                      dict(camera_model(True), paper_edges=True))
        rows = [[-.5425,.1075,.535],[-.525,.1375,.5925],[-.51,.23,.29,.6525],
                [-.49,.335,.715],[-.4625,.42,.7775],[-.43,.50,.84]]
        rows.extend([[] for _ in pilot.detector.ground.z[6:]])
        pilot.detector.ground.stripes = lambda frame: iter(rows)
        cmd = pilot.update(None,0.)
        self.assertGreater(cmd.lane.clearance,.3)
        self.assertGreater(cmd.wheel,50)

    def test_clipped_lane_requires_both_dashes_and_continuous_edge(self):
        from edge_recovery import left_path
        z = np.linspace(.89,1.48,13)
        rows = [[.09],[-.29,.07],[-.31,.04],[-.34,.02],[-.81,0],[-.83,-.4,-.03],
                [-.86,-.42,-.05],[-.89,-.08],[-.91,-.48,-.1],[-.94,-.51,-.12],
                [-.97,-.15],[-.99,-.55,-.17],[-1.02,-.2]]
        self.assertLess(left_path(rows,z)[2][0],-.2)
        self.assertIsNone(left_path([[r[0],r[-1]] for r in rows],z))
        rows[5] = []
        self.assertIsNone(left_path(rows,z))


    def test_lead_fades_gradually_as_offset_grows(self):
        cfg = Settings(near=1.25,far=1.75)
        def settled_wheel(fraction):
            pilot = Pilot(cfg,dict(camera_model(True),paper_edges=True))
            z = np.linspace(.89,1.97,23)
            x = fraction*cfg.width-.47*(z-z[0])
            lane = Lane(np.c_[x-.4,z],np.c_[x+.4,z],np.c_[x,z],.99,.20,x[0],False)
            pilot.detector.detect = lambda frame,now: lane
            for i in range(15):
                cmd = pilot.update(None,i*.04)
            return cmd.wheel
        self.assertLess(abs(settled_wheel(.0999)-settled_wheel(.1001)),.1)
        self.assertLess(settled_wheel(.10),settled_wheel(.125))
        self.assertLess(settled_wheel(.125),settled_wheel(.15))


    def test_recovery_before_opposite_curve(self):
        from edge_recovery import left_path
        z = np.linspace(.89,1.48,13)
        rows = [[-.25,.09],[.08],[-.71,.07],[-.72,-.26,.07],[-.73,-.26,.07],
                [-.74,.08],[-.75,-.27,.09],[-.75,-.26,.10],[-.75,.13],
                [-.75,-.25,.18],[-.75,-.24,.24],[-.75,.31],[-.74,-.16,.38]]
        left,right,mid,samples = left_path(rows,z)
        self.assertEqual(len(samples),8)
        self.assertTrue(np.all(mid<0))
        rows[3] = [-.72,.07]
        rows[4] = [-.73,.07]
        self.assertIsNone(left_path(rows,z))


    def test_short_arc_lead_requires_two_left_curving_edges(self):
        cfg = Settings(near=1.25,far=1.75)
        z = np.linspace(.89,1.38,11)
        x = -.5*(z-z[0])
        def steer(right, inferred=False):
            pilot = Pilot(cfg,dict(camera_model(True),paper_edges=True))
            lane = Lane(np.c_[x-.4,z],np.c_[right,z],np.c_[x,z],.95,.25,0.,inferred)
            pilot.detector.detect = lambda frame,now: lane
            for i in range(10):
                result = pilot.update(None,i*.04)
            return result.wheel
        paired = steer(x+.4)
        self.assertLess(paired,steer(x+.4,True))
        self.assertLess(paired,steer(np.full_like(x,.4)))


    def test_mask_ignores_extra_borders_and_preserves_dash_gaps(self):
        pilot = Pilot(Settings(),dict(camera_model(True),paper_edges=True))
        g = pilot.detector.ground
        ink = np.zeros((89,361),np.uint8)
        for j in (78,116,244,280):
            ink[:,j:j+4] = 1
        ink[::2,179:183] = 1
        g._ink = lambda frame: (ink,(1-ink)*200)
        z = g.z
        lane = Lane(np.c_[z*0-.31,z],np.c_[z*0+.33,z],np.c_[z*0,z],1,.2,0,False)
        mask = g.lane_mask(None,lane)
        ink[:,78:82] = ink[:,280:284] = 0
        np.testing.assert_array_equal(mask,ink)
        self.assertFalse(g.lane_mask(None,None).any())


    def test_missing_near_border_followed_by_two_matching_dashes(self):
        detector = Pilot(Settings(),dict(camera_model(True),paper_edges=True)).detector
        detector.width = .768
        detector.previous = np.full(len(detector.ground.z),.10)
        detector.last = 0.
        rows = [[-.425,.16],[-.4375,.15,.635],[-.45,.1325,.625]]
        rows.extend([[-.46,.61] for _ in detector.ground.z[3:]])
        detector.ground.stripes = lambda frame: iter(rows)
        lane = detector.detect(None,.04)
        self.assertIsNotNone(lane)
        self.assertGreater(lane.clearance,.25)
        self.assertGreater(lane.right[0,0],.55)


    def test_right_recovery_requires_dashes_and_continuous_left(self):
        from edge_recovery import right_guide
        z = np.linspace(.89,1.48,13)
        rows = [[-.38,.42],[-.35,.46],[-.32,.54],[-.29],[-.26,.65],[-.22],
                [-.19,.77],[-.15,.82],[-.10],[-.05,.93],[.01],[.10,1.03],[.21,1.07]]
        self.assertGreater(right_guide(rows,z)[0],.6)
        self.assertIsNone(right_guide([[r[0],r[0]+.8] for r in rows],z))
        rows[4] = []
        self.assertIsNone(right_guide(rows,z))

    def test_returning_right_border_is_not_a_dash(self):
        from edge_recovery import right_guide
        z = np.linspace(.89,1.48,13)
        rows = [[-.35,.41],[-.29,.45],[-.21,.47],[-.15,.76],[-.10,.53,.80],
                [-.06,.56,.83],[-.01,.58,.86],[.03,.89],[.06,.92],
                [.09,.65,.94],[.13,.67,.98],[.16,1.01],[.19,.73,1.05]]
        self.assertAlmostEqual(right_guide(rows,z)[0],.56)


    def test_isolated_fourth_mark_at_curve_entry(self):
        detector = Pilot(Settings(),dict(camera_model(True),paper_edges=True)).detector
        detector.width = .768
        detector.previous = np.full(len(detector.ground.z),.04)
        detector.last = 0.
        rows = [[-.4625,-.2625,.0875,.54],[-.475,.075,.535],[-.495,.53]]
        rows.extend([[-.51,.525] for _ in detector.ground.z[3:]])
        detector.ground.stripes = lambda frame: iter(rows)
        lane = detector.detect(None,.04)
        self.assertIsNotNone(lane)
        self.assertLess(lane.left[0,0],-.44)
        self.assertGreater(lane.right[0,0],.5)


    def test_stray_mark_in_dash_gap(self):
        d = Pilot(Settings(),dict(camera_model(True),paper_edges=True)).detector
        d.width = .768
        d.previous = np.full(len(d.ground.z),.06)
        d.last = 0.
        rows = [[-.4375,-.2675,.5675],[-.4525,.085,.545],[-.47,.07,.5175]]
        rows.extend([[-.49,.5] for _ in d.ground.z[3:]])
        d.ground.stripes = lambda frame: iter(rows)
        lane = d.detect(None,.04)
        self.assertGreater(lane.clearance,.28)
        self.assertLess(lane.left[0,0],-.4)

    def test_fifth_pair_switches_to_guide(self):
        d = Pilot(Settings(),dict(camera_model(True),paper_edges=True)).detector
        d.width = .768
        d.previous = np.array([.09,.12,.15,.17,.16,.16,.19,.21])
        d.last = 0.
        rows = [[-.435,.19,.5875],[-.42,.275,.6425],[-.3975,.365,.7025],
                [-.37,.445,.7625],[-.34,.49],[-.3075,.57]]
        rows.extend([[] for _ in d.ground.z[6:]])
        d.ground.stripes = lambda frame: iter(rows)
        lane = d.detect(None,.04)
        self.assertEqual(len(lane.center),4)
        self.assertGreater(lane.right[-1,0],.73)
