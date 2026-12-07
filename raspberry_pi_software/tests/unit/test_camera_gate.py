"""The camera records only when SODS is active and the rate is not OFF
(IMPLEMENTATION_PLAN_2.md section 5.2)."""

import threading
import time

from stard.camera.camera_control import (
    CameraControl, FRAME_DURATION_IDLE_US, FRAME_DURATION_NE_US,
    FRAME_LIMIT_IDLE, FRAME_LIMIT_NE,
)
from stard.links import protocol

from fakes import FakePicam, FakeWriter

OFF, SLOW, HIGH = (protocol.CameraRate.OFF, protocol.CameraRate.SLOW,
                   protocol.CameraRate.HIGH)


def make_camera(picam: FakePicam) -> CameraControl:
    return CameraControl(lambda: 0, lambda: protocol.TimeRef.TIME_MISSION,
                         picamera_factory=lambda: picam)


def wait_until(cond, timeout=2.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_records_only_with_sods_and_a_rate():
    cam = make_camera(FakePicam())
    cam.start()
    assert not cam.is_capturing()                 # OFF until told

    for rate, sods, expected in [
        (OFF, False, False), (OFF, True, False),
        (SLOW, False, False), (HIGH, False, False),
        (SLOW, True, True), (HIGH, True, True),
    ]:
        cam.set_rate(rate, sods)
        assert cam.is_capturing() is expected, (rate, sods)


def test_set_rate_is_idempotent_and_cheap():
    picam = FakePicam()
    cam = make_camera(picam)
    cam.set_rate(SLOW, True)
    n = len(picam.controls)
    for _ in range(100):
        cam.set_rate(SLOW, True)
    assert len(picam.controls) == n


def test_rates_keep_their_frame_durations():
    picam = FakePicam()
    cam = make_camera(picam)
    cam.set_rate(HIGH, True)
    assert picam.controls[-1]["FrameDurationLimits"] == (FRAME_DURATION_NE_US,) * 2
    assert cam._rotation_limit == FRAME_LIMIT_NE
    cam.set_rate(SLOW, True)
    assert picam.controls[-1]["FrameDurationLimits"] == (FRAME_DURATION_IDLE_US,) * 2
    assert cam._rotation_limit == FRAME_LIMIT_IDLE
    cam.set_rate(HIGH, True)
    cam.set_rate(OFF, True)                       # idle sensor: back to 4 fps
    assert picam.controls[-1]["FrameDurationLimits"] == (FRAME_DURATION_IDLE_US,) * 2


def test_capture_loop_writes_nothing_while_gated_off():
    picam = FakePicam()
    cam = make_camera(picam)
    writer = FakeWriter()
    stop = threading.Event()
    cam.start()
    t = threading.Thread(target=cam.run_capture_loop, args=(writer, stop))
    t.start()
    try:
        time.sleep(0.3)
        assert writer.frames == []
        # Health frames keep the status truthful while idle: one was taken
        # straight away, and the camera is not reported unknown.
        assert picam.requests >= 1
        assert cam.status() == protocol.CameraStatus.CAM_OK

        cam.set_rate(SLOW, True)                  # SODS on
        assert wait_until(lambda: len(writer.frames) >= 5)

        cam.set_rate(SLOW, False)                 # SODS off again
        time.sleep(0.05)
        n = len(writer.frames)
        time.sleep(0.3)
        assert len(writer.frames) == n
        assert cam.is_running()                   # still started: no re-init
    finally:
        stop.set()
        t.join(timeout=2)
