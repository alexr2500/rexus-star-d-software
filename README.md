# STAR-D — REXUS 38 Flight Software

This repository contains the source code that runs on the STAR-D experiment. It handles sensor acquisition, imaging, metadata logging and telemetry downlink output. The code is split in two subsections, one for the ESP32 that runs on C, and the other for the RaspberryPi CM5 that runs on Python.

## Repository layout
| Folder | Contents |
|---|---|
| `esp32_flight_software/` | ESP32-S3 firmware (C, ESP-IDF) |
| `raspberry_pi_software/` | Pi CM5 imaging and storage (Python) |
| `common/` | Shared protocol definitions |
| `docs/` | CONOPS, interfaces, architecture |

## Characteristics

The software functions using a state machine corresponding to flight mission phases. States are activated by specific signals sent by the RXSM.

## Setting up the Raspberry Pi

A freshly imaged Pi needs three things done by hand before the flight software will work. None of them is applied by the software itself.

1. **Boot configuration.** Add the lines in [`raspberry_pi_software/boot/config.txt.additions`](raspberry_pi_software/boot/config.txt.additions) to `/boot/firmware/config.txt`: SPI1 for the ESP32 link, audio **off** (it steals the SPI1 pins), and the two pwm-pio LED channels. The CM5 MINIMA carrier has no 40-pin header, so standard Pi pinouts do not apply; see [`docs/interfaces/pi_hardware.md`](docs/interfaces/pi_hardware.md).
2. **Data SSD.** Partition, format and mount the NVMe at `/mnt/data` by label: [`raspberry_pi_software/docs/ssd_setup.md`](raspberry_pi_software/docs/ssd_setup.md). Without it the software runs but writes nothing, and reports 0 GB free.
3. **Autostart.** Install the systemd unit: [`raspberry_pi_software/deploy/`](raspberry_pi_software/deploy/README.md). The service starts on power-up, restarts on a crash, and starts again after a power cut.

Bench tools (live preview, LED channel check): [`raspberry_pi_software/tools/`](raspberry_pi_software/tools/README.md).

## Tests

```bash
# ESP32 host tests (needs a host gcc, e.g. msys2 ucrt64 on Windows)
cd esp32_flight_software && sh test/host/run.sh

# Pi unit tests
cd raspberry_pi_software && python -m pytest
```
