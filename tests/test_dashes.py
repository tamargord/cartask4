import unittest
import numpy as np
from autonomy import Pilot, Settings, camera_model
from benchmark import world, simulation_model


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
