"""Test doubles shared by the camera and gating tests."""

import time

from stard.camera.camera_control import SENSOR_SIZE


class FakeRequest:
    def __init__(self, ts: int) -> None:
        self._ts = ts

    def make_buffer(self, name: str) -> bytes:
        return b"\x00" * 16

    def get_metadata(self) -> dict:
        return {"SensorTimestamp": self._ts}

    def release(self) -> None:
        pass


class FakePicam:
    """Enough of Picamera2 for CameraControl. Frames arrive every
    `interval_s`, each with an advancing sensor timestamp."""

    def __init__(self, interval_s: float = 0.005) -> None:
        self.interval_s = interval_s
        self.controls: list[dict] = []
        self.started = False
        self.requests = 0

    def create_video_configuration(self, main, controls, buffer_count):
        return {"main": dict(main), "controls": controls}

    def configure(self, config) -> None:
        pass

    def camera_configuration(self) -> dict:
        return {"main": {"size": SENSOR_SIZE, "format": "YUV420", "stride": 1664}}

    def set_controls(self, controls: dict) -> None:
        self.controls.append(controls)

    def start(self) -> None:
        self.started = True

    def stop(self) -> None:
        self.started = False

    def capture_request(self) -> FakeRequest:
        time.sleep(self.interval_s)
        self.requests += 1
        return FakeRequest(self.requests * 1000)


class FakeWriter:
    def __init__(self) -> None:
        self.frames = []

    def submit(self, frame) -> bool:
        self.frames.append(frame)
        return True
