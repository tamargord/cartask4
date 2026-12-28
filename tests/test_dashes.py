import unittest
import numpy as np
from autonomy import Pilot, Settings, camera_model
from benchmark import world, simulation_model, simulate


class DashTests(unittest.TestCase):
    def test_dash_fails_closed(self):
        cfg = Settings(algorithm='dashes')
        pilot = Pilot(cfg,simulation_model(cfg))
        _,car,camera = world('compact')
        frame = camera.render(car)
        assert pilot.update(frame,0).speed > 0
        assert pilot.update(np.full_like(frame,165),.04).speed == 0
        assert pilot.update(frame,.08,age=.3).speed == 0


    def test_dash_missing_lines(self):
        pilot = Pilot(Settings(algorithm='dashes'),camera_model(True))
        assert not pilot.update(np.zeros((360,640,3),np.uint8),0).speed


    def test_dash_board_both_directions(self):
        from dash_sim import simulate
        for reverse in (False,True):
            status,_,gap,*_ = simulate(100,reverse)
            assert status == 'lap' and gap > 0

    def test_simulated_hairpins_in_both_directions(self):
        for reverse in (False, True):
            with self.subTest(reverse=reverse):
                result = simulate(Settings(algorithm='dashes'), 'hairpin', 10, reverse=reverse)
                self.assertGreaterEqual(result['laps'], 1)
                self.assertEqual(result['status'], 'Time limit reached')
                self.assertGreater(result['clearance_m'], .10)
                self.assertLess(result['max_error_m'], .10)
                self.assertLess(result['steering_rms_delta'], 1.3)

    def test_practice_camera_centering_at_three_seconds(self):
        frames = []
        def observe(image, cmd, pilot, t, *args):
            if abs(t-3)<.001:
                frames.append(cmd)
        simulate(Settings(algorithm='dashes'), 'practice', 3.1, publish=observe)
        self.assertEqual(len(frames), 1)
        self.assertLess(frames[0].center_distance_cm, 1.)
        self.assertIsNotNone(frames[0].steering_curvature)
