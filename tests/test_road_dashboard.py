"""Dashboard tests with no radio, sockets, or live camera."""
from unittest import TestCase
from unittest.mock import Mock, patch
from types import SimpleNamespace
from time import perf_counter
import json
import numpy as np
from src.web.__main__ import Race


class RoadDashboard(TestCase):
    def test_camera_preview_and_continuous_start(self):
        race = Race(False)
        race.physical = True
        frame = np.full((360,640,3),185,np.uint8)
        for y in range(214,360):
            for x in (320-int(1.17*(y-213)),320,320+int(1.17*(y-213))):
                if x!=320 or y%34<17:
                    frame[y,x-3:x+4] = 15
        frames = race.frames = SimpleNamespace(error=None,stop=Mock(),latest=(perf_counter(),frame))
        frames.stop.wait.side_effect = [False,True]
        race.preview()
        self.assertTrue(race.data['scanReady'])
        json.dumps(race.data)
        options = dict(algorithm='dashes')
        with patch.object(race,'hardware',return_value='Stopped') as hardware:
            state = race.action('/start','owner',None,options)
            self.assertTrue(state['active'])
            race.worker.join(2)
            hardware.assert_called_once_with(None)
            self.assertFalse(race.run)
            with self.assertRaises(ValueError):
                race.action('/start','owner',None,options)
            race.data['scanReady'] = True
            frames.latest = (perf_counter()-1,frame)
            with self.assertRaises(ValueError):
                race.action('/start','owner',None,options)
            hardware.assert_called_once()
