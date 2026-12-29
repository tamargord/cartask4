import json
from urllib.request import Request, urlopen
from urllib.error import HTTPError

import cv2
import numpy as np
import pytest

from src.core import DriveCommand, LaneObservation, TrackingState
from src.recording.session_logger import SessionLogger
from src.recording.timing import export
from src.web.precision import Dashboard


def test_timed_export_preserves_frames_and_gaps(tmp_path):
    lane = LaneObservation(TrackingState.TRACKING)
    times = [0.0, .04, .084, .20, .24, .31]
    run, target = tmp_path / "run", tmp_path / "synced"
    with SessionLogger(run, 160, 90, 30) as log:
        for i, t in enumerate(times):
            img = np.full((90, 160, 3), 30*i, np.uint8)
            log.write(30+t, i*2, img, 255-img, lane, DriveCommand.stop())
    report = export(run, target)
    assert report["skipped_indices"] == 5
    assert (target/"commands.csv").read_bytes() == (run/"commands.csv").read_bytes()
    for video in ["original.mp4", "overlay.mp4"]:
        old, new = [cv2.VideoCapture(str(root/video), cv2.CAP_FFMPEG) for root in (run, target)]
        for t in times:
            ok, frame = new.read()
            assert ok and np.array_equal(frame, old.read()[1])
            assert abs(new.get(cv2.CAP_PROP_POS_MSEC) - 1000*t) < 1
        assert not new.read()[0]
        old.release()
        new.release()
    with pytest.raises(FileExistsError):
        export(run, target)


def test_phone_dashboard_is_keyed_and_stop_only():
    with Dashboard("simulation", "127.0.0.1", 0) as panel:
        url = f"http://127.0.0.1:{panel.server.server_port}"
        def post(route, key):
            request = Request(url+route, headers={"X-Key": key}, method="POST")
            with urlopen(request, timeout=3) as response:
                return json.load(response)
        with urlopen(url, timeout=3) as page:
            assert panel.key.encode() not in page.read()
        for route, key, status in [("/stop", "bad", 403), ("/start", panel.key, 404)]:
            with pytest.raises(HTTPError) as exc:
                post(route, key)
            assert exc.value.code == status
            exc.value.close()
        assert not panel.stop.is_set()
        panel.publish(np.zeros((90,160,3), np.uint8), LaneObservation(TrackingState.TRACKING,
                      dash_count=4), DriveCommand(56, 32), 1.25)
        state = post("/state", panel.key)
        assert state["image"] and state["wheel"] == 56 and state["dashes"] == 4
        assert post("/stop", panel.key)["stopping"] and panel.stop.is_set()
