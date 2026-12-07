import pytest
import csv
from stard.datalog.csv_manager import(
    SensorCsvLogger,
    SystemState,
    CommandRecord,
    RollingCsvLogger,
    SystemStateCsvLogger,
    TelemetryCsvLogger,
    UplinkCommandCsvLogger,
    ROWS_10HZ,
    ROWS_1HZ,
    OFFSET_SYSTEM
)
from stard.links import messages, protocol

class FakeClock:
    """Callable stand-in for the mission clock, advanceable from a test."""

    def __init__(self, start_ms: int = 0) -> None:
        self.t = start_ms

    def __call__(self) -> int:
        return self.t


def a_sensor() -> messages.Sensor:
    return messages.Sensor(*([1] * 17))


def test_rollover_creates_a_new_file_at_max_rows(tmp_path):
    clock = FakeClock()
    logger = SensorCsvLogger(str(tmp_path), clock,
                             lambda: protocol.TimeRef.TIME_MISSION)

    # Exactly the limit: one full file, not yet rolled.
    for i in range(ROWS_10HZ):
        clock.t = i * 100
        logger.write_row(a_sensor())
    assert len(list(tmp_path.iterdir())) == 1

    # The next row finds the file full and opens a second one.
    clock.t = ROWS_10HZ * 100
    logger.write_row(a_sensor())
    logger.close()

    files = sorted(p.name for p in tmp_path.iterdir())
    assert len(files) == 2
    assert files[0].startswith("sensors_TPLUS_")


def test_first_file_is_shortened_by_the_phase_offset(tmp_path):
    """System state is offset so it never rolls on the same tick as sensors."""
    clock = FakeClock()
    logger = SystemStateCsvLogger(str(tmp_path), clock,
                                  lambda: protocol.TimeRef.TIME_MISSION)

    state = SystemState(
        mode=protocol.SoftwareMode.MODE_NE, degraded=False,
        camera_status=protocol.CameraStatus.CAM_OK, ssd_free_gb=97,
        status_error_flag=0, link_stale=False, ms_since_last_poll=120)

    for i in range(ROWS_10HZ - OFFSET_SYSTEM):
        clock.t = i * 100
        logger.write_row(state)
    logger.close()

    files = list(tmp_path.iterdir())
    assert len(files) == 1

    with open(files[0], newline="") as f:
        rows = list(csv.reader(f))
    assert len(rows) - 1 == ROWS_10HZ - OFFSET_SYSTEM     # minus the header


def test_sensor_csv_expands_the_slf3s_flags(tmp_path):
    """Raw flags kept in hex, and the bubble flag given its own column so
    a post-flight look at flow does not need a decoder."""
    logger = SensorCsvLogger(str(tmp_path), FakeClock(),
                             lambda: protocol.TimeRef.TIME_MISSION)
    s = a_sensor()
    s.slf3s_flags = protocol.SLF3S_FLAG_AIR_IN_LINE | protocol.SLF3S_FLAG_SMOOTHING
    logger.write_row(s)
    s = a_sensor()
    s.slf3s_flags = protocol.SLF3S_FLAG_HIGH_FLOW
    logger.write_row(s)
    logger.close()

    (path,) = tmp_path.iterdir()
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    assert rows[0]["slf3s_flags"] == "0x0021"
    assert rows[0]["slf3s_air_in_line"] == "1"
    assert rows[0]["slf3s_high_flow"] == "0"
    assert rows[1]["slf3s_air_in_line"] == "0"
    assert rows[1]["slf3s_high_flow"] == "1"


def test_sensor_csv_has_pot_and_no_abp(tmp_path):
    """Section 2: pot_raw is the last column; section 1: no ABP column."""
    logger = SensorCsvLogger(str(tmp_path), FakeClock(),
                             lambda: protocol.TimeRef.TIME_MISSION)
    s = a_sensor()
    s.pot_raw = 3210
    logger.write_row(s)
    logger.close()

    (path,) = tmp_path.iterdir()
    with open(path, newline="") as f:
        header, row = list(csv.reader(f))
    assert header[-1] == "pot_raw" and row[-1] == "3210"
    assert not any("abp" in h for h in header)


def test_flow_column_names_its_scale_factor(tmp_path):
    """The flow column says which scale its raw counts were recorded
    under, from the single protocol.SLF3S_SCALE_FACTOR."""
    name = f"slf3s_flow_raw_div{protocol.SLF3S_SCALE_FACTOR}_ml_min"
    assert name in SensorCsvLogger(str(tmp_path), FakeClock(), lambda: 0)._header()
    assert name in TelemetryCsvLogger(str(tmp_path), FakeClock(), lambda: 0)._header()


def test_error_bit_columns_keep_their_numbers():
    """Bit 4 is reserved, not deleted: every column after it keeps its bit,
    and the list matches protocol.py's ERR_BIT_* one for one."""
    bits = dict(SystemStateCsvLogger.ERROR_BITS)
    assert [b for _, b in SystemStateCsvLogger.ERROR_BITS] == list(range(21))
    assert bits["err_reserved_4"] == protocol.ERR_BIT_ABP == 4
    assert bits["err_lsm6dsm"] == protocol.ERR_BIT_LSM6DSM
    assert bits["err_config_load"] == protocol.ERR_BIT_CONFIG_LOAD
    assert bits["err_video_shutdown_incomplete"] == protocol.ERR_BIT_VIDEO_SHUTDOWN_INCOMPLETE


def test_no_directory_until_a_row_is_written(tmp_path):
    """Constructing a logger must not create its directory: on an
    unmounted /mnt/data that directory would be on the eMMC."""
    target = tmp_path / "csv"
    logger = SensorCsvLogger(str(target), FakeClock(), lambda: protocol.TimeRef.TIME_MISSION)
    assert not target.exists()
    logger.write_row(a_sensor())
    logger.close()
    assert target.is_dir()
