# Telemetry downlink status/error flags catalogue

This catalogue shows what each bit of the `status_error_flag` *(uint32)* variable represents for real-time ground station flight systems analysis.

//TODO: fill in X/Y fluidic values

**Latching:** a latched bit stays set once triggered and clears only on power cycle or reset. A non-latched bit reflects the current condition and clears when it resolves.

**Pi-sourced bits:** bits 7, 8, 9 and 18 originate on the Raspberry Pi and cross the SPI link. They are meaningless while bit 6 (Pi degraded) is set — the ESP32 reports last-known values, which may be stale.

| Bit | Field | Macro/Protocol variable name | Latched | Description |
| --- | --- | --- | --- | --- |
| 0 | PT100_ERROR | ERR_BIT_PT100 | Yes | I²C/SPI read failed, or value outside −40…+85 °C. *Serious enough to set for ground station to analyze* |
| 1 | INT_BME_ERROR | ERR_BIT_INT_BME | Yes | I²C read failed, or value outside 300–1100 hPa / −40…+85 °C |
| 2 | EXT_BME_ERROR | ERR_BIT_EXT_BME | Yes | I²C read failed, or value outside sensor range. *Expect out-of-range pressure above ~9 km; do not flag on altitude alone* |
| 3 | SLF3S_ERROR | ERR_BIT_SLF3S | Yes | I²C read failed or CRC mismatch on the sensor word |
| 4 | *Reserved* (was ABP_ERROR) | ERR_BIT_ABP | — | Reserved, transmitted as zero. Was the ABP pressure sensor, removed Dec 2026: the fitted ABPMANV015PG2A3 is an I2C part wired to SPI pins and could never be read. The bit is not reused, and bits 5–20 keep their numbers |
| 5 | LSM6DSM_ERROR | ERR_BIT_LSM6DSM | Yes | WHO_AM_I mismatch at init, or reads returning static values |
| 6 | PI_DEGRADED | ERR_BIT_PI_DEGRADED | No | Pi unresponsive. Set after 3 consecutive missed replies, cleared after 5 consecutive successes |
| 7 | CAM_STATUS | ERR_BIT_CAM_STATUS | No | Camera recording status is not OK *(different from the enum of various statuses)* |
| 8 | LOW_SSD | ERR_BIT_LOW_SSD | No | Flagged if SSD storage is below 20 GB. *Not latched since **WIPE** clears this*. Also raised when `/mnt/data` is not a mount point: the Pi then reports 0 GB free and writes nothing (`storage_manager.py`). `ssd_free_gb` = 0 in the downlink tells the two cases apart |
| 9 | LOW_SSD_FOR_FLIGHT | ERR_BIT_LOW_SSD_FOR_FLIGHT | No | Flagged if SSD storage is below 100 GB (before LO only) |
| 10 | THERMAL_FAULT | ERR_BIT_THERMAL_FAULT | No | Sample temperature is outside of safe boundaries |
| 11 | HEATER_FAULT | ERR_BIT_HEATER_FAULT | Yes | Heater is unresponsive to PID/commands: commanded ≥ X% duty for ≥ Y s with no measurable dT/dt |
| 12 | FLUIDIC_FAULT | ERR_BIT_FLUIDIC_FAULT | Yes | Pump commanded on, SLF3S reads below X ml/min for ≥ Y s. Also set when the injection step train fails to start at the SOE edge (`injection_state` = 3 in the downlink); there is no retry |
| 13 | TCU_UART_LINK_FAULT | ERR_BIT_TCU_UART_LINK | No | UART write failure or transmit buffer overrun on the TCU downlink. *One-way link: cannot detect loss of reception at the TCU* |
| 14 | RXSM_LINK_FAULT | ERR_BIT_RXSM_LINK | Yes | Mission signals not received over RS-422 |
| 15 | UNEXPECTED_SIGNAL_ORDER | ERR_BIT_UNEXPECTED_SIGNAL | Yes | *Example: SOE received before LO*. Indicates wiring fault or noise |
| 16 | MODE_TRANSITION_FAULT | ERR_BIT_MODE_TRANSITION | Yes | A transition not permitted by the state machine was requested and rejected |
| 17 | WATCHDOG_RESET | ERR_BIT_WATCHDOG_RESET | Yes | Last reset was watchdog-initiated; set at boot |
| 18 | CSV_WRITE_FAULT | ERR_BIT_CSV_WRITE | Yes | Pi reported a metadata write failure |
| 19 | CONFIG_LOAD_FAULT | ERR_BIT_CONFIG_LOAD | Yes | Configuration could not be read at startup; running on compiled defaults. Currently raised for one thing: the focus position stored in NVS (namespace `focus`) is missing or out of range, either at POST or when the in-flight focus return comes due. The stage then stays parked rather than moving to a guess |
| 20 | VIDEO_SHUTDOWN_INCOMPLETE | ERR_BIT_VIDEO_SHUTDOWN_INCOMPLETE | No | Video recording did not have time to shutdown during join period |
| 21–31 | *Reserved* | — | Available for future use; transmitted as zero |
## Downlink packet change, Dec 2026

The `int16 abp_pressure` field of `TelemetryPacket` (payload offset 19) is now `uint16 slf3s_flags`. It has the same size and offset, and the packet is still 32 bytes. The ground decoder keeps its unpack string; only the field's name and signedness change (`h` becomes `H`). Decode it as:

- `slf3s_flags & 0x0001`: air in line (a bubble at the flow sensor; the flow value is invalid)
- `slf3s_flags & 0x0002`: high flow (beyond the calibrated range; it also fires at a bubble's edges)

It is 0 when the SLF3S read failed, in which case `SLF3S_ERROR` (bit 3) is set.
