import numpy as np
import pytest
from src.core import ApexConfig, DriveCommand
from src.simulation.board import BoardSimBackend, BOARDS
from src.pipeline import DrivingPipeline


@pytest.mark.parametrize("direction", ["cw", "ccw"])
def test_board_is_deterministic_and_has_no_hardware_dependency(direction):
    opts=dict(track_name="pink_70x100", direction=direction, randomize=True, seed=4, duration_s=1)
    with BoardSimBackend(**opts) as a, BoardSimBackend(**opts) as b:
        assert np.array_equal(a.read_frame().image,b.read_frame().image)
        assert a.metadata().frame_count==25
        a.emergency_stop()
        assert a.read_frame() is None


def test_motion_and_departure_are_measured_by_plant():
    with BoardSimBackend(duration_s=20) as backend:
        for _ in range(500):
            if backend.read_frame() is None:
                break
            backend.send_command(DriveCommand(wheel=50,speed=100))
        assert backend.report()["off_track_events"]==1
        assert backend.report()["min_clearance_cm"]<0


def test_procedural_closed_loop_smoke():
    cfg=ApexConfig.from_json("configs/apex_v2_real_car.json")
    with BoardSimBackend(duration_s=3,car_model=cfg.car_model) as b:
        m=DrivingPipeline(cfg).run(b)
        assert m.total_frames==75
        assert m.tracking_pct>80
        assert b.report()["off_track_events"]==0
