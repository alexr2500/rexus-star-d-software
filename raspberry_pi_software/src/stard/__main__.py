"""STAR-D Raspberry Pi flight software entry point.

Constructs the subsystems, wires them together, and services them.
All behaviour lives in the modules; this file is wiring.
"""

import signal
import sys
import threading
import time
import os

from stard.camera import camera_control
from stard.camera.camera_control import CameraControl
from stard.camera.led_control import LedControl
from stard.camera.video_writer import VideoWriter
from stard.datalog import csv_manager
from stard.links import messages, protocol
from stard.links.spi_link import SpiDevice, SpiLink
from stard.storage.storage_manager import StorageManager, LOW_SSD_FOR_FLIGHT_GB

# (bus, chip-select) -> /dev/spidev1.0 on the CM5 MINIMA (protocol.py
# says why bus 1). SpiLink opens spidev only when it is given this tuple;
# anything else is taken to be an already-open device.
SPI_BUS = (protocol.SPI_BUS, protocol.SPI_DEVICE)
DATA_ROOT = "/mnt/data"
LOOP_PERIOD_S = 0.01          # 100 Hz


class SoftwarePiComputer:
    def __init__(self, spi: tuple[int, int] | SpiDevice = SPI_BUS,
                 data_root=DATA_ROOT, picamera_factory=None,
                 mount_check=os.path.ismount, led_factory=LedControl) -> None:
        """mount_check and led_factory are seams for tests and the
        simulator; in flight they are os.path.ismount and LedControl.
        led_factory=None runs without LEDs."""
        self._pi_init_complete = False
        self._stop_event = threading.Event()
        self._storage = StorageManager(data_root, mount_check=mount_check)
        self._logging_on = False        # CSV gate as of the last loop

        if not protocol.SLF3S_SCALE_FACTOR_VERIFIED:
            print(f"POST: SLF3S_SCALE_FACTOR={protocol.SLF3S_SCALE_FACTOR} is "
                  "the SLF3S-1300F value; the fitted part is the 0600F -- ALL "
                  "FLOW READINGS ARE WRONG until protocol.h/.py are corrected "
                  "from the 0600F datasheet s4.5.1", file=sys.stderr, flush=True)
        self._link = SpiLink(spi, self.make_status, self.log_sensors, self.handle_command)
        self._camera_fault = False
        self._camera: CameraControl | None = None

        # A missing camera must not take the Pi down: without the link the
        # ground has no way to learn what failed. It does fail the POST
        # (_pi_init_complete below) and reports CAM_UNKNOWN, which the ESP
        # turns into ERR_BIT_CAM_STATUS on the downlink -- but neither says
        # WHY, so the cause goes to stderr (the systemd journal) here.
        if picamera_factory is None and camera_control.Picamera2 is None:
            print("POST: picamera2 is not importable -- NO VIDEO WILL BE "
                  "RECORDED. Install it with: sudo apt install -y "
                  "python3-picamera2", file=sys.stderr, flush=True)

        try:
            self._camera = CameraControl(self._link.mission_time_ms,
                                         self._link.time_ref,
                                         picamera_factory)
        except Exception as exc:
            self._camera_fault = True
            print(f"POST: camera failed to initialise: {exc!r}",
                  file=sys.stderr, flush=True)

        # A missing LED channel is reported, not fatal, for the same reason
        # as the camera. The microscope then runs dark, which the video
        # shows; the journal says why.
        self._leds: LedControl | None = None
        if led_factory is not None:
            try:
                self._leds = led_factory()
            except Exception as exc:
                print(f"POST: LEDs failed to initialise -- NO ILLUMINATION: "
                      f"{exc}", file=sys.stderr, flush=True)

        self._writer = VideoWriter(os.path.join(data_root, "video"),
                                   storage_ok=self._storage.storage_ok)

        csv_dir = os.path.join(data_root, "csv")
        t, tr = self._link.mission_time_ms, self._link.time_ref
        self._sensor_log = csv_manager.SensorCsvLogger(csv_dir, t, tr)
        self._state_log = csv_manager.SystemStateCsvLogger(csv_dir, t, tr)
        self._telemetry_log = csv_manager.TelemetryCsvLogger(csv_dir, t, tr)
        self._command_log = csv_manager.UplinkCommandCsvLogger(csv_dir, t, tr)

        self._capture_thread: threading.Thread | None = None

        # Cadence counters for the periodic CSV writes.
        self._loop_count = 0
        self._last_sensor: messages.Sensor | None = None    # exists because sensors and mode do not arrive at same cadence, and telemetry log needs both

        # SU is only complete if startup actually succeeded.
        self._pi_init_complete = (self._storage.self_test() and not self._camera_fault)

    # --- callbacks the link calls into ---
    def make_status(self) -> messages.Status:
        """Answer a POLL. Runs inside the 50 ms reply window: no blocking
        calls, no filesystem access. Everything read here is cached.

        command_seq_echo and command_result are overwritten by SpiLink
        from its own command tracking, so void values are given
        """
        cam = self._camera_status()

        return messages.Status(
            camera_status=cam,
            ssd_free_gb=self._storage.free_gb(),
            command_seq_echo=0,
            command_result=protocol.CommandResult.RESULT_NONE,
        )

    def log_sensors(self, sensor: messages.Sensor) -> None:
        """Receive one SENSOR_DATA message. Called from the link at 10 Hz.
        Written only while the ESP asks for logging and the SSD is the one
        mounted at /mnt/data; kept either way for the telemetry mirror."""
        if self._logging_enabled():
            self._sensor_log.write_row(sensor)
        self._last_sensor = sensor


    def handle_command(self, cmd: messages.Command) -> protocol.CommandResult:
        """Execute a telecommand forwarded by the ESP32.

        The sequence-number check has already happened in SpiLink, so a
        call here always means a new command."""
        started = time.monotonic()

        if cmd.command_flag == protocol.Command.CMD_WIPE:
            self._storage.wipe()
            ok = self._storage.free_gb() >= LOW_SSD_FOR_FLIGHT_GB
            result = (protocol.CommandResult.RESULT_OK if ok
                      else protocol.CommandResult.RESULT_FAILED)
        elif cmd.command_flag == protocol.Command.CMD_TEST:
            result = self.self_test()
        else:
            result = protocol.CommandResult.RESULT_FAILED

        duration_ms = round((time.monotonic() - started) * 1000)
        if self._storage.storage_ok():
            self._command_log.write_row(csv_manager.CommandRecord(
                command=cmd, result=result, duration_ms=duration_ms))
        return result
            


    # gates
    def _logging_enabled(self) -> bool:
        """sensors_* and telemetry_mirror_*: only when the ESP asks for
        logging (SODS on the ground; always in flight -- the ESP decides)
        and /mnt/data is the mounted SSD."""
        return (self._link.log_rate() != protocol.LogRate.OFF
                and self._storage.storage_ok())

    def _apply_gates(self) -> None:
        """Camera, LEDs and CSV gating, from the ESP's last POLL and the
        storage check. Cheap and idempotent: runs every loop iteration."""
        storage_ok = self._storage.storage_ok()

        if self._camera is not None:
            # No SSD, no video: an OFF rate keeps the camera idle (health
            # frames only), the same path as SODS inactive.
            rate = self._link.camera_rate() if storage_ok else protocol.CameraRate.OFF
            self._camera.set_rate(rate, self._link.sods_active())

        if self._leds is not None:
            capturing = self._camera is not None and self._camera.is_capturing()
            try:
                self._leds.set_for_capture(capturing)
            except Exception as exc:
                print(f"LEDS: write failed: {exc!r}", file=sys.stderr, flush=True)

        # Close the gated logs when logging stops, so their last rows are
        # fsynced now rather than sitting in a half-written file. The next
        # row after logging resumes opens a fresh file.
        logging_on = self._logging_enabled()
        if self._logging_on and not logging_on:
            for log in (self._sensor_log, self._telemetry_log):
                self._close_quietly(log)
        if not storage_ok:
            for log in (self._state_log, self._command_log):
                self._close_quietly(log)
        self._logging_on = logging_on

    @staticmethod
    def _close_quietly(log) -> None:
        try:
            log.close()
        except OSError:
            pass        # the SSD may already be gone; nothing to save

    # lifecycle
    def effective_mode(self) -> protocol.SoftwareMode:
        if not self._pi_init_complete:
            return protocol.SoftwareMode.MODE_SU
        return self._link.mode()


    def start(self) -> None:
        """Start the writer, the camera, and the capture thread.

        The writer starts first so the queue has a consumer before
        anything begins filling it. Shutdown reverses this order.
        """
        self._writer.start()

        if self._camera is None:
            return

        self._camera.start()
        self._capture_thread = threading.Thread(
            target=self._camera.run_capture_loop,
            args=(self._writer, self._stop_event),
            name="capture",
        )
        self._capture_thread.start()


    def run(self, until: float | None = None) -> None:
        """Main loop. Services the link and drives the periodic logging.

        Link first: CSV rows written later in the same iteration then
        carry values from this cycle rather than the previous one.

        When `until` is given, the loop returns after that many seconds
        have elapsed; when it is None the loop runs forever, as before.
        """
        start = time.monotonic()
        next_tick = start

        while until is None or (time.monotonic() - start) < until:
            self._link.service()
            self._apply_gates()

            # 10 Hz: system state. Not gated on logging: it is the Pi's own
            # housekeeping and was the only evidence of what the Pi was
            # doing during the SPI bring-up. Gated on storage only -- it
            # must not land on the eMMC either.
            if self._loop_count % 10 == 0 and self._storage.storage_ok():
                self._state_log.write_row(self._system_state())

            # 1 Hz: re-check the mount and refresh free space, mirror the
            # downlink packet
            if self._loop_count % 100 == 0:
                self._storage.refresh()
                if self._last_sensor is not None and self._logging_enabled():
                    self._telemetry_log.write_row(
                        (self._system_state(), self._last_sensor))

            self._loop_count += 1

            next_tick += LOOP_PERIOD_S
            time.sleep(max(0.0, next_tick - time.monotonic()))


    
    def shutdown(self) -> None:
        """Stop everything in reverse order of startup.

        Producers before consumers: capture must stop before the writer,
        or frames continue arriving at a queue nobody is draining.
        The LEDs go off first of all, and whatever else fails.
        """
        if self._leds is not None:
            try:
                self._leds.close()
            except Exception as exc:
                print(f"LEDS: could not switch off at shutdown: {exc!r}",
                      file=sys.stderr, flush=True)
        self._stop_event.set()
        if self._capture_thread is not None:
            self._capture_thread.join(timeout=5.0)
            self._capture_thread = None

        if self._camera is not None:
            self._camera.stop()

        self._writer.stop()

        for log in (self._sensor_log, self._state_log,
                    self._telemetry_log, self._command_log):
            log.close()


    def _system_state(self) -> csv_manager.SystemState:
        """Snapshot of the current picture, for the 10 Hz state log."""
        return csv_manager.SystemState(
            mode=self.effective_mode(),
            degraded=self._link.degraded(),
            camera_status=self._camera_status(),
            ssd_free_gb=self._storage.free_gb(),
            status_error_flag=0,          # TODO: merge ESP32 and Pi-side bits
            link_stale=self._link.link_stale(),
            ms_since_last_poll=self._link.ms_since_last_poll(),
        )


    def _camera_status(self) -> protocol.CameraStatus:
        """Ordered by severity: no camera, then write failure, then the
        camera's own view of itself."""
        if self._camera is None:
            return protocol.CameraStatus.CAM_UNKNOWN
        if self._writer.write_failed():
            return protocol.CameraStatus.CAM_WRITE_FAIL
        return self._camera.status()


    def self_test(self) -> protocol.CommandResult:
        """Exercise each subsystem briefly. Called at startup and by CMD_TEST.

        Deliberately touches the real code paths rather than inspecting
        state: a flag can be stale, a write cannot.
        """
        # Storage: mounted, writable, enough room for the experiment.
        if not self._storage.self_test():
            return protocol.CommandResult.RESULT_FAILED

        # Camera: present, and actually producing frames. Frames are
        # discarded, not submitted, so a test does not write video files.
        if self._camera is None:
            return protocol.CommandResult.RESULT_FAILED
        was_running = self._camera.is_running()
        if not was_running:
            self._camera.start()
        try:
            for _ in range(3):
                if self._camera.capture() is None:
                    return protocol.CommandResult.RESULT_FAILED
        except Exception:
            return protocol.CommandResult.RESULT_FAILED
        finally:
            if not was_running:
                self._camera.stop()

        # Logging: a row must reach disk and the file must grow.
        try:
            self._state_log.write_row(self._system_state())
        except Exception:
            return protocol.CommandResult.RESULT_FAILED

        return protocol.CommandResult.RESULT_OK


def _exit_on_sigterm(signum, frame) -> None:
    """systemd stops the service with SIGTERM. Python's default handler
    for it kills the process without unwinding, so shutdown() -- LEDs off,
    files fsynced -- would never run. Raising SystemExit does unwind."""
    raise SystemExit(0)


def main() -> None:
    signal.signal(signal.SIGTERM, _exit_on_sigterm)
    computer = SoftwarePiComputer()
    computer.start()
    try:
        computer.run()
    except KeyboardInterrupt:
        pass
    finally:
        computer.shutdown()


if __name__ == "__main__":
    main()