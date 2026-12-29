from autonomy import Pilot, Settings, camera_model


def test_recovery_after_frame_gap():
    pilot = Pilot(Settings(), camera_model(True))
    processed = []

    def detect(frame, now):
        processed.append(now)
        return None

    pilot.detector.detect = detect

    pilot.update(None, 1.0)
    assert processed == [1.0]

    stopped = pilot.update(None, 1.30)
    assert stopped.speed == 0
    assert processed == [1.0]

    recovered = pilot.update(None, 1.34)
    assert processed == [1.0, 1.34]
    assert pilot.last == 1.34
    assert recovered.speed == 0
