# Telemetry Packet Contents

This catalogue shows what data is sent through telemetry downlink to the ground station.

**Main characteristics :**
- Initial value `0xFFFF`
- CRC Polynomial `0x1021`
- Expected packet length : 32 bytes

| Data | Size | Section | Description |
| --- | --- | --- | --- |
| `SYNC1` | 1B | Header | First packet sync identifier |
| `SYNC2` | 1B | | Second packet sync identifier |
| `MSG_ID` | 1B | | Telemetry message type (only 1 exists) |
| `SEQ_COUNT` | 2B | | Packet counter, wraps at 65536 |
| `PAYLOAD_LENGTH` | 1B | | Length of packet contents, header and CRC aside |
| 
| `TIMESTAMP_MS` | 4B | Payload | ms since onboard clock start |
| `MODE` | 1B | | `software_mode_t`: 0 SU, 1 T, 2 NG, 3 NF, 4 NE |
| `PT100_TEMP` | 2B | | int16, raw; MFC fluid temperature |
| `INT_BME_TEMP` | 2B | | int16, raw; internal BME280 |
| `EXT_BME_TEMP` | 2B | | int16, raw; external BME280 |
| `SLF3S_FLOW` | 2B | | int16, raw sensor word. ml/min = raw / `SLF3S_SCALE_FACTOR` (`protocol.h`). That constant is still the SLF3S-1300F value (500); the fitted part is the 0600F, so this value is **wrong until corrected** |
| `SLF3S_FLAGS` | 2B | | uint16, SLF3S signalling bits: `0x0001` air in line, `0x0002` high flow. 0 when the read failed (`SLF3S_ERROR`). **Was `ABP_PRESSURE`** (int16) until the ABP was removed in Dec 2026; same offset and size, so only the ground decoder's field name and signedness change |
| `POT_RAW` | 2B | | uint16, syringe potentiometer (position feedback, J13), raw 12-bit ADC counts (mean of 16). 0 when the read failed. Replaces `VOLTAGE_MV`, which had no source and was always 0; same offset |
| `INJECTION_STATE` | 1B | | 0 not triggered, 1 in progress, 2 complete, 3 aborted. Latched once per boot on the SOE rising edge in NE. 3 also means SOE was already high when NE was entered (e.g. after a reset), so this boot will not inject. Replaces `STEPPER_MOTOR_ACTIVATION`, which nothing set |
| `SSD_FREE_GB` | 1B | | GB free on the Pi SSD; `0xFF` unknown |
| `CAMERA_STATUS` | 1B | | `camera_status_t` |
| `STATUS_ERROR_FLAG` | 4B | | Bitfield; see [error flag catalogue](../../esp32_flight_software/main/telemetry_flags.md) |
| `CRC` | 2B | Trailer | CRC-16/CCITT-FALSE over every byte before it |

Layout source of truth: `TelemetryPacket` in `esp32_flight_software/main/telemetry.h` (packed, little-endian; size pinned to 32 bytes by a `_Static_assert` in `telemetry.c`).
