from time import perf_counter
from types import SimpleNamespace
from unittest.mock import patch
import cv2
import numpy as np
import pytest
from src.web.__main__ import Race
from autonomy import Command, Lane, Settings
from rc_race import alignment_check


def test_snapshot_is_raw_and_not_available_during_race():
    race = Race(False)
    race.physical = True
    frame = np.full((16,20,3), 173, np.uint8)
    race.frames = SimpleNamespace(error=None,latest=(perf_counter(),frame))
    with patch('src.web.__main__.socket.socket') as motor:
        raw = race.raw_frame()
        assert np.array_equal(cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR),frame)
        race.run = 'driver'
        with pytest.raises(ValueError):
            race.raw_frame()
        race.run = None
        race.frames.latest = (perf_counter()-1,frame)
        with pytest.raises(ValueError):
            race.raw_frame()
        motor.assert_not_called()


def test_preflight_checks_do_not_allow_inferred_or_unclear_lane():
    cfg=Settings()
    z=np.array([.5,.6])
    c=np.column_stack((np.zeros(2),z))
    lane=Lane(c-[.32,0],c+[.32,0],c,.95,.2,0.,False)
    cmd=Command(lane=lane,speed=10)
    assert alignment_check(cmd,cfg)==(True,'aligned')
    lane.inferred=True
    assert alignment_check(cmd,cfg)==(False,'inferred_lane')
    lane.inferred=False
    lane.clearance=0
    assert alignment_check(cmd,cfg)==(False,'no_clearance')
    assert alignment_check(Command(),cfg)==(False,'no_lane')
