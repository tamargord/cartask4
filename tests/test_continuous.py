import unittest, tempfile
from unittest.mock import patch
from types import SimpleNamespace
import rc_race as r
from benchmark import simulate

class Continuous(unittest.TestCase):
    def test_rotation(self):
        with tempfile.TemporaryDirectory() as folder:
            rec=r.Recording({'limit':None},root=folder)
            rec.segment_frames=4
            result=simulate(r.Settings(),seconds=.8,publish=rec)
            rec.finish(result)
            self.assertGreater(rec.count,12)
            self.assertEqual(len(list(rec.folder.glob('slot-*/fpv.mp4'))),3)
            self.assertEqual(len(list(rec.folder.glob('slot-*/commands.csv'))),3)

    def test_past_minute_and_gate(self):
        t=[0.]
        def tick():
            t[0]+=.04
            return t[0]
        class Source:
            error=None
            fps=25.
            @property
            def latest(self):
                return t[0],None
        lane=SimpleNamespace(inferred=False,right=r.np.ones((1,2)),left=r.np.zeros((1,2)),
                             error=0.,clearance=.2,confidence=1.)
        with patch.object(r,'Motor') as motor, patch.object(r,'Pilot') as pilot, patch.object(r,'Gate') as gate, patch.object(r,'perf_counter',side_effect=tick):
            pilot.return_value.update.return_value=r.Command(lane=lane,speed=22,wheel=50)
            gate.return_value.update.return_value=2
            gate.return_value.times=[25,25]
            result=r.physical_race(Source(),None,r.Settings(),{},lambda *a:None,lambda:t[0]>65)
            self.assertGreater(result['seconds'],60)
            self.assertEqual(result['status'],'Stopped')
            motor.return_value.__exit__.assert_called_once()

