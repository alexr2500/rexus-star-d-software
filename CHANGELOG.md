# Changelog

## [SED v2-1] — 2026-07-15
### Changed
- Inter-processor link changed from SPI to UART
### Removed
- Fallback (FB) mode, replaced by degraded-operation flag

## [SED v3-0] — 2026-08-24
### *Upcoming*
### Added
- UART protocol definition (docs/interfaces/uart_esp32_pi.md)
- Shared protocol constants in C and Python
- Frame layer: CRC-16/CCITT, frame builder, stream parser (Python)

## [Implementation plan 2] — 2026-12-05
After the SPI link bring-up. The protocol changes on the ESP, the Pi and the ground station together, in one change.
### Changed
- SPI link moved to **SPI1** (`/dev/spidev1.0`): the CM5 MINIMA routes its SPI connector there. Boot configuration committed as `raspberry_pi_software/boot/config.txt.additions` (SPI1 overlay, audio off, LED PWM channels).
- `SENSOR_DATA` (still 36 bytes): ABP field removed, everything after it moved up two bytes, and `pot_raw` (the syringe potentiometer) appended. New format `<hHHhHHhhhhhhhhIHH`. The Pi logs `pot_raw` as the last column of `sensors_*.csv`.
- Downlink `TelemetryPacket` (still 32 bytes): `int16 abp_pressure` repurposed as `uint16 slf3s_flags` (air-in-line, high flow). **The ground decoder must rename the field.**
- LO is latched on the ESP for the rest of the boot; SOE and SODS stay live levels.
- The Pi records video only while SODS is set and the camera rate is not OFF, and writes `sensors_*` / `telemetry_mirror_*` only while the log rate is not OFF. `system_state_*` stays unconditional. While gated off, the camera stays started and takes one discarded health frame per second, so its status stays truthful.
- The Pi writes nothing (video or CSV) unless `/mnt/data` is a mount point. This is re-checked every second; meanwhile it reports 0 GB free (raising error bits 8 and 9), refuses WIPE, and keeps the link running.
- ESP console: logs off by default (`v` toggles them), arrow keys jog the focus, and `p0` returns the syringe to its loaded position in pot-checked bursts. `p0` refuses until its pot calibration is filled in.
- The SLF3S part name is corrected to the fitted **SLF3S-0600F**. The flow scale is now one constant, `SLF3S_SCALE_FACTOR`, in protocol.h/.py. It still holds the 1300F value, and both sides warn at start-up until it is corrected.
### Added
- Microscope LED control on the Pi (`camera/led_control.py`). The LEDs are lit only while recording. Off until the DC/BL mapping and flight brightness are confirmed.
- systemd unit (`raspberry_pi_software/deploy/`), SSD setup procedure, live-preview and LED bench tools, `docs/interfaces/pi_hardware.md`.
- Host tests for the LO latch and the `p0` syringe return; Pi tests for the storage, camera and LED gates, end to end.
### Removed
- ABP pressure sensor: driver, pin, snapshot field and CSV column. The fitted part is I2C on SPI pins and never worked. Error bit 4 is kept as reserved; no bits were renumbered.
- LED control on the ESP: all four MOSFET channels are heaters. The `b`/`l` console commands are gone.

## [Calibration and bench] — 2026-12-05
### Fixed
- **BME pressure was saturated on the wire.** The ESP snapshot held both pressures in an `int16` (max 32767 counts = 65534 Pa, below sea level), so every ground-level reading arrived as 32767. The snapshot is now `uint16` like the wire field. No wire-format change. Pressure logged before this fix is unusable.
### Added
- `main/calibration.h`: per-board constants with provenance flags (PT100 RREF, RTD wiring and lead resistance, internal-BME self-heating, IMU zero-rate and zero-g offsets, syringe pot endpoints). All still NOMINAL; the POST and the bench print which.
- BME280 POST: chip ID (a BMP280 is named and refused), trimming sanity, Bosch plausibility limits as a warning. One POST line per sensor.
- Compile-time asserts tying the LSM6DSM full-scale register bits to `IMU_ACCEL_SCALE_MG` / `IMU_GYRO_SCALE_MDPS` and the launch threshold.
- Bench console rebuilt: main menu, motors screen (arrow-key jog, `0`/`s` with confirmation, `g`, `p`, `x`), sensors screen (live 1 Hz table with RTD resistance and ADC code, temperature spread, |a|; `z` gyro zero-rate, `a` six-position accel), all printing values ready for `calibration.h`.
- End-to-end scale-chain test: golden SENSOR_DATA vector in `common/protocol/test_vectors/`, produced by the real ESP drivers (host test) and decoded by the Pi's test.
