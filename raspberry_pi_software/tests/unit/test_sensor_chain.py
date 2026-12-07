"""Pi end of the sensor scale chain (CALIBRATION_AND_BENCH_PLAN.md 2.2 / 6.6).

Decodes the golden SENSOR_DATA payload that the ESP's host test
(esp32_flight_software/test/host/test_sensors.c) produces from known
physical values with the real drivers, and checks that messages.py plus the
protocol.py scales give those physical values back. The two tests share
common/protocol/test_vectors/sensor_data_golden.txt, so a scale or layout
change on either side, alone, fails one of them.
"""
from pathlib import Path

import pytest

from stard.links import protocol
from stard.links.messages import decode_sensor

GOLDEN = (Path(__file__).resolve().parents[3]
          / "common" / "protocol" / "test_vectors" / "sensor_data_golden.txt")


def _load():
    payload, expect, raw = None, {}, {}
    for line in GOLDEN.read_text().splitlines():
        parts = line.split()
        if not parts or parts[0].startswith("#"):
            continue
        if parts[0] == "payload":
            payload = bytes.fromhex(parts[2])
        elif parts[0] == "expect":
            expect[parts[1]] = (float(parts[2]), float(parts[3]))
        elif parts[0] == "raw":
            raw[parts[1]] = int(parts[2])
    return payload, expect, raw


PAYLOAD, EXPECT, RAW = _load()


def _physical(s):
    return {
        "ext_bme_temp_c":      s.ext_bme_temp_raw * protocol.BME_TEMP_SCALE_C,
        "ext_bme_pressure_pa": s.ext_bme_pressure_raw * protocol.BME_PRESSURE_SCALE_PA,
        "ext_bme_humidity_rh": s.ext_bme_humidity_raw * protocol.BME_HUMIDITY_SCALE_RH,
        "int_bme_temp_c":      s.int_bme_temp_raw * protocol.BME_TEMP_SCALE_C,
        "int_bme_pressure_pa": s.int_bme_pressure_raw * protocol.BME_PRESSURE_SCALE_PA,
        "int_bme_humidity_rh": s.int_bme_humidity_raw * protocol.BME_HUMIDITY_SCALE_RH,
        "pt100_temp_c":        s.pt100_temp_raw * protocol.PT100_TEMP_SCALE_C,
        "imu_accel_z_mg":      s.imu_accel_z * protocol.IMU_ACCEL_SCALE_MG,
        "imu_gyro_x_mdps":     s.imu_gyro_x * protocol.IMU_GYRO_SCALE_MDPS,
    }


def test_golden_payload_is_one_sensor_frame():
    assert PAYLOAD is not None and len(PAYLOAD) == protocol.LEN_SENSOR_DATA


@pytest.mark.parametrize("field", sorted(EXPECT))
def test_decoded_value_is_the_physical_truth(field):
    value, tol = EXPECT[field]
    assert _physical(decode_sensor(PAYLOAD))[field] == pytest.approx(value, abs=tol)


@pytest.mark.parametrize("field", sorted(RAW))
def test_raw_fields_pass_through(field):
    assert getattr(decode_sensor(PAYLOAD), field) == RAW[field]


def test_pressure_is_not_saturated():
    # Until Dec 2026 the ESP held pressure in an int16 and every ground-level
    # reading arrived as 32767 counts (65534 Pa).
    s = decode_sensor(PAYLOAD)
    assert s.ext_bme_pressure_raw > 32767 and s.int_bme_pressure_raw > 32767
