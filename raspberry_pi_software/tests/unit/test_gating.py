"""What the Pi writes, end to end (IMPLEMENTATION_PLAN_2.md 5.5 and 6.2).

A whole SoftwarePiComputer runs against a fake SPI bus, a fake camera and
a switchable mount check, for a fraction of a second each, and the test
looks at what landed on disk -- the plan's acceptance in miniature:

  * SODS off            -> only system_state_*; no video, no sensors CSV
  * SODS on, logging on -> sensors_* appears and the camera records
  * /mnt/data unmounted -> NOTHING is written, and STATUS reports 0 GB
"""

from stard.__main__ import SoftwarePiComputer
from stard.links import messages, protocol
from stard.links.framing import build_frame

from fakes import FakePicam
from test_spi_link import FakeSpi, a_sensor, decode_status_tx, poll_frame


def sensor_frame() -> bytes:
    return build_frame(protocol.MessageId.MSG_SENSOR_DATA,
                       messages.encode_sensor(a_sensor()))


def run_computer(tmp_path, mounted: bool, **poll) -> tuple[SoftwarePiComputer, FakeSpi]:
    spi = FakeSpi()
    spi.push(poll_frame(**poll))
    for _ in range(4):
        spi.push(sensor_frame())
    computer = SoftwarePiComputer(spi=spi, data_root=str(tmp_path),
                                  picamera_factory=FakePicam,
                                  mount_check=lambda p: mounted,
                                  led_factory=None)
    computer._camera.start()          # started, but no capture thread
    computer.run(until=0.45)
    computer.shutdown()
    return computer, spi


def files(tmp_path) -> list[str]:
    return sorted(p.name for p in tmp_path.rglob("*") if p.is_file())


def test_sods_off_writes_only_system_state(tmp_path):
    computer, _ = run_computer(
        tmp_path, mounted=True, sods_active=False,
        camera_rate=protocol.CameraRate.OFF, log_rate=protocol.LogRate.OFF)
    names = files(tmp_path)
    assert names, "system_state must still be written"
    assert all(n.startswith("system_state_") for n in names), names
    assert not computer._camera.is_capturing()


def test_sods_on_starts_sensor_log_and_video(tmp_path):
    computer, _ = run_computer(
        tmp_path, mounted=True, sods_active=True,
        camera_rate=protocol.CameraRate.SLOW, log_rate=protocol.LogRate.NOMINAL)
    names = files(tmp_path)
    assert any(n.startswith("sensors_") for n in names), names
    assert any(n.startswith("system_state_") for n in names), names
    # The camera is gated on; the shutdown above stopped it again.
    assert computer._camera._capturing


def test_unmounted_writes_nothing_and_reports_zero(tmp_path):
    computer, spi = run_computer(
        tmp_path, mounted=False, sods_active=True,
        camera_rate=protocol.CameraRate.HIGH, log_rate=protocol.LogRate.HIGH)
    assert files(tmp_path) == []
    assert list(tmp_path.iterdir()) == []          # not even a directory
    assert not computer._camera._capturing
    statuses = [decode_status_tx(tx) for tx in spi.sent]
    assert statuses and all(s.ssd_free_gb == 0 for s in statuses)
