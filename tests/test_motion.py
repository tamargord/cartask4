import unittest
from dataclasses import asdict
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from autonomy import Command, Settings, camera_model
from dash_sim import simulate
from motion_model import Motion
from race_log import DriveReview
from src.web.__main__ import Race
from turn_memory import TurnMemory


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.motion = Motion(100,100,62.73,125.46,80,36,68,0)
        self.cfg = Settings(algorithm='dashes',top=34,corner=17)

    def test_profile_validation_and_lock(self):
        for field,value in [('trim',30),('body_mm',0),('fast_mm_s',1),('left_mm',float('nan'))]:
            with self.assertRaises(ValueError):
                Motion.parse({**asdict(self.motion),field:value})
        race = Race(False)
        race.physical = True
        with patch.object(Motion,'save') as save:
            with self.assertRaises(ValueError):
                race.tools('/motion',asdict(self.motion))
            race.tools('/test',{})
            with patch('rc_race.model_for',return_value={'units_per_mm':1/205}):
                race.tools('/motion',asdict(self.motion))
            save.assert_called_once()
            self.assertTrue(race.testing)

    def test_steering_slew_and_stop(self):
        for direction in (-1,1):
            wheel,speed,gap = self.motion.plan(self.cfg,Command(),.04,direction,
                                               direction,17,1/205,.2)
            self.assertGreater((wheel-50)*direction,0)
            self.assertLessEqual(abs(wheel-50),self.cfg.rate*.04)
            self.assertLessEqual(speed,17)
            self.assertGreater(gap,0)
        _,speed,_ = self.motion.plan(self.cfg,Command(),.04,2,2,17,1/100,.01)
        self.assertEqual(speed,0)

    def test_board_with_synthetic_measurements(self):
        model = camera_model()
        model.update(units_per_mm=1/205,motion=asdict(self.motion))
        for reverse in (False,True):
            status,_,gap,*_ = simulate(100,reverse,model)
            self.assertEqual(status,'lap')
            self.assertGreater(gap,0)

    def test_memory_never_accelerates_or_steers(self):
        memory = TurnMemory()
        rng = np.random.default_rng(2)
        frames = rng.integers(0,255,(60,28,32,3),dtype=np.uint8)
        lane = SimpleNamespace(confidence=1.,inferred=False)
        for lap in (0,1):
            for i,frame in enumerate(frames):
                cmd = Command(lane=lane,wheel=47,speed=32,curvature=1.6 if 12<=i<25 else 0.)
                memory.observe(frame,cmd,lap*6+i*.1,lap,self.cfg)
                self.assertEqual(cmd.wheel,47)
                self.assertLessEqual(cmd.speed,32)
                if not lap:
                    self.assertEqual(cmd.speed,32)
        self.assertGreater(memory.hints,0)
        cmd = Command()
        memory.observe(frames[10],cmd,14.,2,self.cfg)
        self.assertEqual(cmd.speed,0)

    def test_review_flags_freeze(self):
        review = DriveReview()
        review.observe(Command(guidance='Frozen camera'),3,.16)
        self.assertIn('video',review.report()['advice'])
