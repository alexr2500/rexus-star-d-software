# ESP32 ↔ Raspberry Pi CM5 link (SPI)

> The file name is historical. The link was UART until the SED v3 redesign and has been SPI ever since. The source of truth is `common/protocol/protocol.h` and its twin, `raspberry_pi_software/src/stard/links/protocol.py`. If this page disagrees with them, they win.

## Physical link

| Parameter | Value | Notes |
|---|---|---|
| Transport | SPI, mode 0 (CPOL 0, CPHA 0), 1 MHz | `SPI_MODE`, `SPI_CLOCK_HZ` |
| Roles | Pi = SPI master, ESP32 = SPI slave | Linux spidev can only be master |
| Pi device | `/dev/spidev1.0`, **SPI1**, not SPI0 | The CM5 MINIMA carrier routes its SPI connector to GPIO18 CE0, GPIO19 MISO, GPIO20 MOSI, GPIO21 SCLK. Needs `dtoverlay=spi1-1cs`, and audio must be off. See [pi_hardware.md](pi_hardware.md). |
| ESP32 pins | J5: CS GPIO34, CLK GPIO35, MOSI GPIO36, MISO GPIO37 | `board_pins.h` |
| Transaction | Exactly `SPI_FRAME_LEN` = 48 bytes each way, full duplex | Short frames are zero-padded |
| Rate | 10 Hz (`SPI_TRANSACTION_PERIOD_MS` = 100), clocked by the Pi | |
| Handshake line | None: J5 has four wires | The ESP loads a frame and the Pi reads it on the *next* transaction, so the link runs one cycle behind |

There is no baud rate on this link. The 38400 baud figure belongs to the RS-422 TCU downlink (`TCU_BAUD_RATE` in `protocol.h`, used by `uart_tcu.c`), which is a different link.

## Timing model

The Pi turns the crank; the ESP32 decides what is said. Every transaction, the Pi shifts out a `STATUS` frame while the ESP shifts out whatever it loaded last cycle:

- `POLL` once a second, in one slot out of ten;
- `SENSOR_DATA` in the other nine;
- `COMMAND` when an uplinked WIPE or TEST must be forwarded;
- `IDLE` when there is nothing to say. `IDLE` still carries a valid frame, so a quiet cycle is distinguishable from a dead link.

The ESP broadcasts **state**, not edge commands. Mode, SODS, camera rate and log rate are all in every `POLL`, so a lost frame is corrected a second later, and the Pi applies them idempotently.

## Frame format

| Offset | Field | Size | Notes |
|---|---|---|---|
| 0 | Sync | 2 B | `0xAA 0x55` |
| 2 | Message ID | 1 B | Table below |
| 3 | Payload length | 1 B | Fixed per message ID; a mismatch is rejected |
| 4 | Payload | 0–42 B | `PROTO_MAX_PAYLOAD` |
| 4+N | CRC-16 | 2 B | CCITT-FALSE over ID + length + payload, little-endian |

Multi-byte integers are **little-endian** throughout.

| ID | Name | Direction | Payload |
|---|---|---|---|
| 0x01 | `POLL` | ESP → Pi | 8 B |
| 0x02 | `COMMAND` | ESP → Pi | 2 B |
| 0x03 | `STATUS` | Pi → ESP | 4 B |
| 0x04 | `SENSOR_DATA` | ESP → Pi | 36 B |
| 0x05 | `IDLE` | ESP → Pi | 0 B |

### 0x01: POLL (ESP32 → Pi), 8 bytes

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0 | Mode | uint8 | `software_mode_t`: SU 0, T 1, NG 2, NF 3, NE 4 |
| 1 | Flags | uint8 | bit 0 SODS, bit 1 SOE, bit 2 LO, bit 3 FLIGHT (LO or IMU launch), bit 4 DEGRADED (the ESP's view of the link), bits 6–7 time reference (`time_ref_t`) |
| 2 | Camera rate | uint8 | `camera_rate_t`: OFF 0, SLOW 1, HIGH 2 |
| 3 | Log rate | uint8 | `log_rate_t`: OFF 0, NOMINAL 1, HIGH 2 |
| 4 | Mission time | int32 | ms; negative during the countdown |

LO is **latched** on the ESP since Dec 2026: once asserted, the LO flag stays set for the rest of the boot. SOE and SODS are live levels.

The Pi records video only while SODS is set **and** the camera rate is not OFF. It writes `sensors_*` and `telemetry_mirror_*` only while the log rate is not OFF. Neither happens unless `/mnt/data` is the mounted SSD.

### 0x02: COMMAND (ESP32 → Pi), 2 bytes

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0 | Command | uint8 | `command_t`: 1 = WIPE, 2 = TEST |
| 1 | Sequence number | uint8 | A repeat of the last one is not executed again |

### 0x03: STATUS (Pi → ESP32), 4 bytes

| Offset | Field | Type | Notes |
|---|---|---|---|
| 0 | Camera status | uint8 | `camera_status_t`; anything but CAM_OK raises bit 7 |
| 1 | SSD free | uint8 | Whole GB, capped at 254; 0xFF is the ESP's own "unknown". **0 when `/mnt/data` is not mounted**, which raises bits 8 and 9 |
| 2 | Command seq echo | uint8 | |
| 3 | Command result | uint8 | `command_result_t` |

### 0x04: SENSOR_DATA (ESP32 → Pi), 36 bytes

Python: `SENSOR_DATA_FORMAT = "<hHHhHHhhhhhhhhIHH"` (`messages.py`). C: `send_sensor_frame()` in `mode_executor.c`.

| Offset | Field | Type | Scale | Notes |
|---|---|---|---|---|
| 0 | `ext_bme_temp` | int16 | 0.01 °C | |
| 2 | `ext_bme_pressure` | uint16 | 2 Pa | Below sensor range above ~9 km. **Before Dec 2026 both pressures arrived saturated at 32767 (65534 Pa)**: the ESP held them in an int16. Data logged before then has no usable pressure |
| 4 | `ext_bme_humidity` | uint16 | 0.01 %RH | |
| 6 | `int_bme_temp` | int16 | 0.01 °C | |
| 8 | `int_bme_pressure` | uint16 | 2 Pa | A decline indicates a pressure-vessel leak |
| 10 | `int_bme_humidity` | uint16 | 0.01 %RH | |
| 12 | `slf3s_flow` | int16 | 1/`SLF3S_SCALE_FACTOR` ml/min | **`SLF3S_SCALE_FACTOR` is still the SLF3S-1300F value (500). The fitted part is the SLF3S-0600F, so flow values are wrong until it is corrected from the 0600F datasheet §4.5.1.** |
| 14 | `pt100_temp` | int16 | 0.01 °C | MFC control temperature |
| 16 | `imu_accel_x` | int16 | 0.488 mg | ±16 g full scale |
| 18 | `imu_accel_y` | int16 | 0.488 mg | |
| 20 | `imu_accel_z` | int16 | 0.488 mg | |
| 22 | `imu_gyro_x` | int16 | 70 mdps | ±2000 dps full scale |
| 24 | `imu_gyro_y` | int16 | 70 mdps | |
| 26 | `imu_gyro_z` | int16 | 70 mdps | |
| 28 | `status_error_flag` | uint32 | – | See the [error flag catalogue](../../esp32_flight_software/main/telemetry_flags.md) |
| 32 | `slf3s_flags` | uint16 | – | Raw SLF3S flags: bit 0 air-in-line, bit 1 high flow, bit 5 smoothing. 0 when the read failed (`SLF3S_ERROR`) |
| 34 | `pot_raw` | uint16 | raw ADC | Syringe potentiometer, 12-bit counts (0–4095), mean of 16. 0 when the ADC read failed |

**Changed Dec 2026.** The ABP pressure sensor was removed. Its field (was offset 12) is gone, every field after it moved up two bytes, and `pot_raw` took the freed two bytes at the end. The length is still 36.

### 0x05: IDLE (ESP32 → Pi), 0 bytes

Alive, nothing to say this cycle.

## Link health

Defined in **time**, with the counts derived from the 10 Hz period:

| Parameter | Value | Constant |
|---|---|---|
| Silence before `PI_DEGRADED` is set | 3 s (30 transactions) | `PI_DEGRADED_SET_MS` |
| Good traffic before it clears | 5 s (50 transactions) | `PI_DEGRADED_CLEAR_MS` |
| A transaction counts as missing after | 300 ms | `PI_LINK_TIMEOUT_MS` |

SED v3-1 table 4.13 still quotes "3 frames / 5 frames". It must be updated to quote the times.

## CRC algorithm

CRC-16/CCITT-FALSE
Polynomial:      0x1021
Initial value:   0xFFFF
Input reflected: no
Output reflected: no
Final XOR:       none
Check value:     "123456789" → 0x29B1
