"""The row stride reaches the video sidecar (plan 5.4).

Raw YUV420 rows are padded past the 1640-pixel width. A file whose
sidecar gives only the width cannot be decoded without guessing.
"""

from stard.camera.camera_control import (
    CameraControl, Frame, SENSOR_SIZE, STRIDE_Y_FALLBACK,
)
from stard.camera.video_writer import VideoWriter
from stard.links import protocol


class FakePicam:
    def __init__(self, reported_stride=None):
        self._reported = reported_stride

    def create_video_configuration(self, main, controls, buffer_count):
        return {"main": dict(main), "controls": controls}

    def configure(self, config):
        pass

    def camera_configuration(self):
        main = {"size": SENSOR_SIZE, "format": "YUV420"}
        if self._reported is not None:
            main["stride"] = self._reported
        return {"main": main}


def make_camera(reported_stride=None) -> CameraControl:
    return CameraControl(lambda: 0, lambda: protocol.TimeRef.TIME_MISSION,
                         picamera_factory=lambda: FakePicam(reported_stride))


def test_stride_comes_from_picamera2():
    assert make_camera(1728).stride() == 1728


def test_stride_falls_back_to_the_measured_value():
    assert make_camera(None).stride() == STRIDE_Y_FALLBACK == 1664


def test_implausible_stride_is_not_trusted():
    """A stride narrower than the image cannot be right."""
    assert make_camera(640).stride() == STRIDE_Y_FALLBACK


def test_sidecar_records_stride_and_frame_size(tmp_path):
    stride = 1664
    nbytes = stride * SENSOR_SIZE[1] * 3 // 2
    frame = Frame(buffer=bytes(nbytes), mission_time_ms=12_000,
                  time_ref=protocol.TimeRef.TIME_MISSION,
                  sensor_timestamp_ns=0, frame_count=0,
                  rotation_limit=10, stride=stride)

    writer = VideoWriter(str(tmp_path))
    writer.start()
    assert writer.submit(frame)
    writer.stop()
    assert writer.frames_written() == 1

    (sidecar,) = tmp_path.glob("*.txt")
    fields = dict(line.split("=", 1)
                  for line in sidecar.read_text().splitlines())
    assert fields["width"] == "1640"
    assert fields["stride_y"] == "1664"
    assert fields["stride_uv"] == "832"
    assert fields["frame_bytes"] == str(nbytes)
