"""Camera control for imaging

Raw YUV420 capture, no encoding possible"""

import threading
import time
from dataclasses import dataclass
from typing import Optional
from typing import Callable

try:
    from picamera2 import Picamera2
except ImportError:
    Picamera2 = None

from stard.links import protocol

SENSOR_SIZE = (1640, 1232)  # allows the full sensor size. Frame rate is 41.85fps
PIXEL_FORMAT = "YUV420"

# Bytes per row in the buffer, which is NOT the width: libcamera pads
# each row for DMA alignment. Measured on the flight Pi at 1640 wide:
# Y rows are 1664 bytes, U and V rows 832. Used only if picamera2 does
# not report the stride itself. A decoder that assumes stride == width
# shears every frame, so the value goes into each video sidecar.
STRIDE_Y_FALLBACK = 1664

# FrameDurationLimits is microseconds per frame. Setting min == max pins
# the rate rather than letting the ISP vary it with exposure.
FRAME_DURATION_NE_US = 23895      # 41.85 fps
FRAME_DURATION_IDLE_US = 250000    # 4 fps

# Buffers in the pool. Each 1640x1232 YUV420 frame is ~3 MB, so this is
# ~18 MB of DMA memory. Too few and a slow write stalls capture; too many
# wastes memory and hides the stall rather than surfacing it.
BUFFER_COUNT = 6

# Frames without SensorTimestamp advancing before the camera is declared
# stalled. At 41.85 fps this is ~0.5 s.
STALL_THRESHOLD_FRAMES = 20

# Video file rotation, in seconds. Short segments during NE bound the loss
# from a corrupted write; long segments during countdown keep the file
# count manageable through a multi-hour hold.
ROTATION_S_NE = 30
ROTATION_S_IDLE = 300

FRAME_LIMIT_NE = round(ROTATION_S_NE * 41.85)      # 1256 (frame limit)
FRAME_LIMIT_IDLE = ROTATION_S_IDLE * 4             # 1200

# While recording is gated off the camera stays started, and the capture
# thread takes one frame this often and throws it away. Nothing reaches
# the writer. Without it status() would sit at CAM_UNKNOWN for the hours
# on the pad before SODS, and the ESP turns anything but CAM_OK into
# ERR_BIT_CAM_STATUS -- a permanent false alarm that would also hide a
# real camera fault. With it, a stalled sensor is still noticed while idle
# (STALL_THRESHOLD_FRAMES health frames, ~20 s).
HEALTH_FRAME_INTERVAL_S = 1.0


@dataclass
class Frame:
    """One capture frame handed to the writer thread"""
    buffer: bytes
    mission_time_ms: int            # timed at capture because write might take time afterwards
    time_ref: protocol.TimeRef
    sensor_timestamp_ns: int
    frame_count: int               # counter since start()
    rotation_limit: int
    stride: int = STRIDE_Y_FALLBACK  # Y bytes per row; U/V rows are half


class CameraControl:
    """Owns the camera. Configures at construction, captures on demand."""

    def __init__(
        self,
        time_source: Callable[[], int],                     # takes no argument and returns an int
        time_ref_source: Callable[[], protocol.TimeRef],
        picamera_factory=None,
    ) -> None:
        # Recording gate. OFF until the link says otherwise: the Pi never
        # records before it is told to (spi_link defaults to OFF too).
        self._rate = protocol.CameraRate.OFF
        self._sods_active = False
        self._capturing = False
        self._rotation_limit = FRAME_LIMIT_IDLE
        self._time_source = time_source
        self._time_ref_source = time_ref_source

        factory = picamera_factory or Picamera2
        if factory is None:
            raise RuntimeError("no picamera2 available and no picamera_factory given")
        self._picam = factory()             # accesses the Pi camera constructor
        self._config = self._picam.create_video_configuration(
            main={"size": SENSOR_SIZE, "format": PIXEL_FORMAT},
            controls={"FrameDurationLimits": (FRAME_DURATION_IDLE_US,
                                              FRAME_DURATION_IDLE_US)},
            buffer_count=BUFFER_COUNT,
        )
        self._picam.configure(self._config)     # applies the settings written above; configure the cam based on the defined constants
        self._stride = self._read_stride()

        self._running = False                   # initialize the variables
        self._frame_number = 0
        self._last_sensor_timestamp_ns = 0
        self._frames_without_advance = 0
        self._capture_errors = 0


    def _read_stride(self) -> int:
        """Y row pitch as configured, from picamera2 if it says.

        configure() fills in the aligned stride; the live configuration
        is the authority, the dict passed in is the second choice.
        """
        candidates = []
        try:
            candidates.append(self._picam.camera_configuration()["main"])
        except Exception:
            pass
        try:
            candidates.append(self._config["main"])
        except Exception:
            pass
        for main in candidates:
            try:
                stride = int(main["stride"])
            except Exception:
                continue
            if stride >= SENSOR_SIZE[0]:
                return stride
        return STRIDE_Y_FALLBACK

    def stride(self) -> int:
        """Bytes per Y row in every captured buffer."""
        return self._stride


    def start(self) -> None:
        """Begin capturing. Idempotent."""      # means that calling it twice does nothing more than the first time
        if self._running:
            return
        self._picam.start()
        self._running = True

    def stop(self) -> None:
        """Stop capturing. Idempotent, and safe during shutdown."""
        if not self._running:
            return
        self._picam.stop()
        self._running = False


    def set_frame_rate(self, duration_us: int) -> None:
        """Change the frame interval. Safe to call while running."""
        self._picam.set_controls({"FrameDurationLimits": (duration_us,
                                                          duration_us)})


    def capture(self) -> Optional[Frame]:
        if self._running == False:
            return None
        request = self._picam.capture_request()         # blocks until a frame is available. Can take up to 250ms, hence the separate camera thread. This takes one buffer count frome the constant
        try:
            buf = request.make_buffer("main")           # pixel bytes
            metadata = request.get_metadata()
            sensor_ts = metadata.get("SensorTimestamp", 0)
            if (sensor_ts == self._last_sensor_timestamp_ns):
                self._frames_without_advance += 1               # increments if frames stalling
            else:
                self._frames_without_advance = 0
            self._last_sensor_timestamp_ns = sensor_ts
            self._frame_number += 1
            return Frame(buffer=buf, mission_time_ms=self._time_source(), time_ref=self._time_ref_source(), sensor_timestamp_ns=sensor_ts, frame_count=self._frame_number, rotation_limit=self._rotation_limit, stride=self._stride)   # returns a constructed frame
        finally:
            request.release()   # releases the buffer count block


    def status(self) -> protocol.CameraStatus:
        if (self._frame_number == 0 or self._running == False):
            return protocol.CameraStatus.CAM_UNKNOWN
        elif (self._frames_without_advance >= STALL_THRESHOLD_FRAMES):
            return protocol.CameraStatus.CAM_STALL
        else:
            return protocol.CameraStatus.CAM_OK


    def is_running(self) -> bool:
            """True once start() has been called"""
            return self._running


    def set_rate(self, rate: protocol.CameraRate, sods_active: bool) -> None:
        """Recording gate and cadence, straight from the ESP's POLL.

        Frames reach the writer only when SODS is active AND the rate is
        not OFF. Otherwise the camera stays started and the thread keeps
        running -- turning recording back on is then immediate, with no
        libcamera re-init to fail mid-flight -- but nothing is written.

        HIGH is the experiment cadence (41.85 fps, short files); SLOW is
        the ground/standby cadence (4 fps). Called every loop iteration:
        an unchanged value costs one comparison and touches nothing.
        """
        if rate == self._rate and sods_active == self._sods_active:
            return
        old_rate = self._rate
        self._rate = rate
        self._sods_active = sods_active

        if rate != old_rate:
            if rate == protocol.CameraRate.HIGH:
                self.set_frame_rate(FRAME_DURATION_NE_US)
                self._rotation_limit = FRAME_LIMIT_NE
            else:
                # SLOW, and OFF too: an idle sensor has no reason to keep
                # streaming at the experiment rate.
                self.set_frame_rate(FRAME_DURATION_IDLE_US)
                self._rotation_limit = FRAME_LIMIT_IDLE

        self._capturing = sods_active and rate != protocol.CameraRate.OFF


    def is_capturing(self) -> bool:
        """True while frames are being recorded -- what the microscope
        LEDs follow. Health frames taken while gated off do not count."""
        return self._running and self._capturing


    def run_capture_loop(self, writer, stop_event: threading.Event) -> None:
        """Capture frames continuously and hand them to the writer.

        Runs on its own thread: capture() blocks for up to one frame
        interval (250 ms at 4 fps), which would stall the UART link if it
        ran in the main loop.

        While recording: no sleep or pacing here -- capture() blocks until
        the sensor produces a frame, so the loop runs at exactly the
        configured frame rate, and every frame goes to the writer.

        While gated off (set_rate): one health frame every
        HEALTH_FRAME_INTERVAL_S, discarded, and nothing submitted.
        """
        next_health = 0.0
        while not stop_event.is_set():
            recording = self._capturing
            if not recording:
                now = time.monotonic()
                if now < next_health:
                    time.sleep(min(0.05, next_health - now))
                    continue
                next_health = now + HEALTH_FRAME_INTERVAL_S

            try:
                frame = self.capture()
            except Exception:
                self._capture_errors += 1
                continue

            if frame is None:       # not running yet
                time.sleep(0.05)
                continue

            # Re-read the gate: it may have closed while capture() blocked.
            if recording and self._capturing:
                writer.submit(frame)