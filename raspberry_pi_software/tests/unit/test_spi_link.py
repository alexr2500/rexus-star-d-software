"""Unit tests for SpiLink, the Pi (master) side of the ESP32 SPI link.

A fake spidev stands in for the bus: each test queues the frames the
ESP32 would shift out, and every transaction the link clocks is
captured. Properties of the SPI link that these tests pin down:

  * every transaction is exactly SPI_FRAME_LEN bytes, full duplex;
  * one transaction carries at most one frame, starting at byte 0;
  * the Pi sends STATUS in every transaction, so a command's result
    shows up in the NEXT transaction's STATUS (the current one was
    already on the wire when the command arrived);
  * nothing the ESP32 sends can make the loop raise or block.
"""

import struct
import threading
import time

from stard.links import messages, protocol
from stard.links.framing import build_frame
from stard.links.spi_link import SpiLink

FRAME_LEN = protocol.SPI_FRAME_LEN


class FakeSpi:
    """Substitute for spidev.SpiDev: rx frames are queued, tx captured."""

    def __init__(self) -> None:
        self.queue: list[bytes] = []
        self.sent: list[bytes] = []
        self.fail = False
        self.closed = False

    def push(self, frame: bytes) -> None:
        assert len(frame) <= FRAME_LEN, "test frame longer than a transaction"
        self.queue.append(frame)

    def xfer2(self, data: list[int]) -> list[int]:
        if self.fail:
            raise OSError("SPI bus gone")
        # Full duplex: the master always clocks the full length.
        assert len(data) == FRAME_LEN
        self.sent.append(bytes(data))
        rx = self.queue.pop(0) if self.queue else b""
        # An ESP32 with nothing armed shifts out zeros.
        return list(rx.ljust(FRAME_LEN, b"\x00"))

    def close(self) -> None:
        self.closed = True


def make_poll(**overrides) -> messages.Poll:
    fields = dict(
        mode=protocol.SoftwareMode.MODE_NG,
        camera_rate=protocol.CameraRate.SLOW,
        log_rate=protocol.LogRate.NOMINAL,
        mission_time_ms=1000,
        time_ref=protocol.TimeRef.TIME_MISSION,
        sods_active=False,
        soe_active=False,
        lo_active=False,
        flight_confirmed=False,
        degraded=False,
    )
    fields.update(overrides)
    return messages.Poll(**fields)


def poll_frame(**overrides) -> bytes:
    return build_frame(protocol.MessageId.MSG_POLL,
                       messages.encode_poll(make_poll(**overrides)))


def command_frame(flag: protocol.Command, seq: int) -> bytes:
    return build_frame(protocol.MessageId.MSG_COMMAND,
                       messages.encode_command(
                           messages.Command(command_flag=flag, seq_number=seq)))


def a_sensor(**overrides) -> messages.Sensor:
    fields = dict(
        ext_bme_temp_raw=-4000, ext_bme_pressure_raw=50650,
        ext_bme_humidity_raw=4500, int_bme_temp_raw=2345,
        int_bme_pressure_raw=50662, int_bme_humidity_raw=5000,
        abp_pressure_raw=12000, slf3s_flow_raw=-500, pt100_temp_raw=8500,
        imu_accel_x=-32768, imu_accel_y=0, imu_accel_z=32767,
        imu_gyro_x=-1000, imu_gyro_y=0, imu_gyro_z=1000,
        status_error_flag=0xDEADBEEF,
        slf3s_flags=protocol.SLF3S_FLAG_AIR_IN_LINE,
    )
    fields.update(overrides)
    return messages.Sensor(**fields)


def make_link(handler=None, handshake=None):
    spi = FakeSpi()
    sensors: list[messages.Sensor] = []
    commands: list[messages.Command] = []

    def status_source() -> messages.Status:
        return messages.Status(
            camera_status=protocol.CameraStatus.CAM_OK,
            ssd_free_gb=97,
            command_seq_echo=0,
            command_result=protocol.CommandResult.RESULT_NONE,
        )

    def record(cmd: messages.Command) -> protocol.CommandResult:
        commands.append(cmd)
        return protocol.CommandResult.RESULT_OK

    link = SpiLink(spi, status_source, sensors.append,
                   handler or record, handshake=handshake)
    return link, spi, sensors, commands


def step(link: SpiLink) -> None:
    """One transaction now, whatever the 10 Hz pacing says.

    service() refuses to clock again within SPI_TRANSACTION_PERIOD_MS;
    tests that want back-to-back transactions clear that deadline
    rather than sleeping. test_service_paces_itself checks the pacing.
    """
    link._next_xfer_at = 0.0
    link.service()


def decode_status_tx(tx: bytes) -> messages.Status:
    """The STATUS frame the Pi shifted out in one transaction."""
    assert len(tx) == FRAME_LEN
    assert tx[0] == protocol.PROTO_SYNC0 and tx[1] == protocol.PROTO_SYNC1
    assert tx[2] == protocol.MessageId.MSG_STATUS
    length = tx[3]
    assert length == protocol.LEN_STATUS
    assert all(b == 0 for b in tx[6 + length:]), "padding must be zeros"
    return messages.decode_status(tx[4:4 + length])


# --- Transactions ---------------------------------------------------------

def test_every_transaction_sends_status_full_length():
    link, spi, _, _ = make_link()
    for _ in range(3):
        step(link)                      # nothing queued: ESP32 sends zeros

    assert len(spi.sent) == 3
    for tx in spi.sent:
        s = decode_status_tx(tx)
        assert s.camera_status == protocol.CameraStatus.CAM_OK
        assert s.ssd_free_gb == 97


def test_service_paces_itself():
    """The Pi is the clock: two calls in a row must not clock twice."""
    link, spi, _, _ = make_link()
    link.service()
    link.service()
    assert len(spi.sent) == 1


def test_zeros_from_an_unarmed_slave_are_not_errors():
    link, spi, _, _ = make_link()
    step(link)
    assert link.decode_errors == 0
    assert link.link_stale() is True    # but it is not a frame either


def test_bus_failure_does_not_raise():
    """A dead bus must not stop the Pi recording."""
    link, spi, _, _ = make_link()
    spi.fail = True
    step(link)
    assert link.port_errors == 1


def test_handshake_timeout_skips_the_slot():
    link, spi, _, _ = make_link(handshake=lambda: False)
    t0 = time.monotonic()
    step(link)
    assert time.monotonic() - t0 < 0.2  # bounded wait, never a block
    assert spi.sent == []
    assert link.handshake_timeouts == 1


def test_close_closes_the_device():
    link, spi, _, _ = make_link()
    link.close()
    assert spi.closed


# --- POLL -----------------------------------------------------------------

def test_poll_adopts_the_broadcast_state():
    link, spi, _, _ = make_link()
    spi.push(poll_frame(mode=protocol.SoftwareMode.MODE_NE, degraded=True,
                        camera_rate=protocol.CameraRate.HIGH,
                        log_rate=protocol.LogRate.HIGH,
                        sods_active=True, flight_confirmed=True))
    step(link)

    assert link.mode() == protocol.SoftwareMode.MODE_NE
    assert link.degraded() is True
    assert link.camera_rate() == protocol.CameraRate.HIGH
    assert link.log_rate() == protocol.LogRate.HIGH
    assert link.sods_active() is True
    assert link.flight_confirmed() is True
    assert link.link_stale() is False


def test_recording_is_off_until_told():
    link, _, _, _ = make_link()
    assert link.camera_rate() == protocol.CameraRate.OFF
    assert link.log_rate() == protocol.LogRate.OFF
    assert link.time_ref() == protocol.TimeRef.TIME_UNSYNCED
    assert link.ms_since_last_poll() is None


def test_mission_time_tracks_the_anchor():
    link, spi, _, _ = make_link()
    spi.push(poll_frame(mission_time_ms=142_300))
    step(link)
    assert abs(link.mission_time_ms() - 142_300) < 50
    assert link.time_ref() == protocol.TimeRef.TIME_MISSION


def test_mission_time_survives_link_loss():
    link, spi, _, _ = make_link()
    spi.push(poll_frame(mission_time_ms=50_000))
    step(link)
    for _ in range(10):
        step(link)                      # ESP32 gone: zeros only
    assert abs(link.mission_time_ms() - 50_000) < 100


def test_liftoff_reanchors_from_countdown():
    link, spi, _, _ = make_link()
    spi.push(poll_frame(mission_time_ms=-30_000,
                        time_ref=protocol.TimeRef.TIME_COUNTDOWN))
    step(link)
    assert link.mission_time_ms() < 0

    spi.push(poll_frame(mission_time_ms=0,
                        time_ref=protocol.TimeRef.TIME_MISSION))
    step(link)
    assert abs(link.mission_time_ms()) < 50
    assert link.time_ref() == protocol.TimeRef.TIME_MISSION


# --- COMMAND --------------------------------------------------------------

def test_command_result_is_echoed_in_the_next_status():
    link, spi, _, commands = make_link()
    spi.push(command_frame(protocol.Command.CMD_TEST, 42))
    step(link)
    step(link)

    assert [c.seq_number for c in commands] == [42]
    # The first STATUS was already on the wire when the command arrived.
    assert decode_status_tx(spi.sent[0]).command_seq_echo == 0
    s = decode_status_tx(spi.sent[1])
    assert s.command_seq_echo == 42
    assert s.command_result == protocol.CommandResult.RESULT_OK


def test_retransmitted_command_executes_once():
    """The ESP32 repeats a COMMAND until it sees the echo: seq is why."""
    link, spi, _, commands = make_link()
    for _ in range(3):
        spi.push(command_frame(protocol.Command.CMD_TEST, 7))
    for _ in range(3):
        step(link)
    assert len(commands) == 1


def test_new_sequence_number_executes_again():
    link, spi, _, commands = make_link()
    spi.push(command_frame(protocol.Command.CMD_TEST, 7))
    spi.push(command_frame(protocol.Command.CMD_TEST, 8))
    step(link)
    step(link)
    assert [c.seq_number for c in commands] == [7, 8]


def test_failing_command_reports_failure():
    def boom(cmd):
        raise RuntimeError("disk error")

    link, spi, _, _ = make_link(handler=boom)
    spi.push(command_frame(protocol.Command.CMD_TEST, 1))
    step(link)
    step(link)
    assert (decode_status_tx(spi.sent[1]).command_result
            == protocol.CommandResult.RESULT_FAILED)


def test_wipe_runs_off_the_clock_path():
    """WIPE takes seconds: the link must keep clocking, reporting
    PENDING, and only then the outcome."""
    release = threading.Event()
    done = threading.Event()

    def slow_wipe(cmd):
        release.wait(5)
        done.set()
        return protocol.CommandResult.RESULT_OK

    link, spi, _, _ = make_link(handler=slow_wipe)
    spi.push(command_frame(protocol.Command.CMD_WIPE, 9))
    t0 = time.monotonic()
    step(link)
    step(link)
    assert time.monotonic() - t0 < 0.5   # did not wait for the wipe
    s = decode_status_tx(spi.sent[1])
    assert s.command_seq_echo == 9
    assert s.command_result == protocol.CommandResult.RESULT_PENDING

    release.set()
    assert done.wait(5)
    time.sleep(0.01)                     # let the worker store the result
    step(link)
    assert (decode_status_tx(spi.sent[2]).command_result
            == protocol.CommandResult.RESULT_OK)


# --- SENSOR_DATA and IDLE -------------------------------------------------

def test_sensor_data_reaches_the_sink_with_flags():
    link, spi, sensors, _ = make_link()
    s = a_sensor()
    spi.push(build_frame(protocol.MessageId.MSG_SENSOR_DATA,
                         messages.encode_sensor(s)))
    step(link)
    assert sensors == [s]
    assert sensors[0].slf3s_flags & protocol.SLF3S_FLAG_AIR_IN_LINE


def test_sensor_data_fits_one_transaction():
    frame = build_frame(protocol.MessageId.MSG_SENSOR_DATA,
                        messages.encode_sensor(a_sensor()))
    assert len(frame) <= FRAME_LEN


def test_idle_is_counted_and_marks_the_link_alive():
    link, spi, _, _ = make_link()
    spi.push(build_frame(protocol.MessageId.MSG_IDLE, b""))
    step(link)
    assert link.idle_frames == 1
    assert link.link_stale() is False


# --- Robustness -----------------------------------------------------------

def test_frame_not_at_byte_zero_is_dropped():
    """One transaction, one frame at offset 0: there is no resync."""
    link, spi, _, _ = make_link()
    spi.push(b"\x11\x22" + poll_frame(mode=protocol.SoftwareMode.MODE_NE))
    step(link)
    assert link.mode() == protocol.SoftwareMode.MODE_SU
    assert link.link_stale() is True


def test_corrupted_crc_is_counted_and_ignored():
    link, spi, _, _ = make_link()
    frame = bytearray(poll_frame(mode=protocol.SoftwareMode.MODE_NE))
    frame[5] ^= 0xFF
    spi.push(bytes(frame))
    step(link)
    assert link.decode_errors == 1
    assert link.mode() == protocol.SoftwareMode.MODE_SU


def test_length_beyond_the_transaction_is_rejected():
    link, spi, _, _ = make_link()
    frame = bytearray(poll_frame())
    frame[3] = 0xFF                      # claims 255 bytes in a 48-byte slot
    spi.push(bytes(frame))
    step(link)
    assert link.decode_errors == 1


def test_malformed_payload_does_not_stop_the_loop():
    """Right CRC, wrong length for the message: drop it, keep going."""
    link, spi, _, _ = make_link()
    spi.push(build_frame(protocol.MessageId.MSG_POLL, b"\x00\x00"))
    spi.push(poll_frame(mode=protocol.SoftwareMode.MODE_NF))
    step(link)
    step(link)
    assert link.decode_errors == 1
    assert link.mode() == protocol.SoftwareMode.MODE_NF


def test_invalid_enum_value_is_rejected():
    link, spi, _, _ = make_link()
    bad = struct.pack(messages.POLL_FORMAT, 99, 0, 0, 0, 0)
    spi.push(build_frame(protocol.MessageId.MSG_POLL, bad))
    step(link)
    assert link.decode_errors == 1
    assert link.mode() == protocol.SoftwareMode.MODE_SU


def test_status_from_the_esp32_is_unexpected():
    """STATUS is Pi -> ESP32 only; receiving one means a loopback."""
    link, spi, _, _ = make_link()
    status = messages.Status(
        camera_status=protocol.CameraStatus.CAM_OK, ssd_free_gb=10,
        command_seq_echo=0, command_result=protocol.CommandResult.RESULT_NONE)
    spi.push(build_frame(protocol.MessageId.MSG_STATUS,
                         messages.encode_status(status)))
    step(link)
    assert link.unexpected_messages == 1


def test_unknown_message_id_is_unexpected():
    link, spi, _, _ = make_link()
    spi.push(build_frame(0x7E, b"\x01"))
    step(link)
    assert link.unexpected_messages == 1
