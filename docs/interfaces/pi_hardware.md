# Raspberry Pi CM5 on the MINIMA carrier: hardware facts

These facts took two days of bring-up (Dec 2026) to establish. All were verified on the flight hardware unless marked otherwise.

## The carrier is not a Raspberry Pi board

- The **CM5 MINIMA** carrier is 61 × 61 mm. It has **no 40-pin header**: it has a dedicated SPI connector, a dedicated I2C connector and three bare GPIO pins. Standard Raspberry Pi header pinouts do not apply to this board.

## SPI link to the ESP32

- The SPI connector is **SPI1**: GPIO18 CE0, GPIO19 MISO, GPIO20 MOSI, GPIO21 SCLK. The device is `/dev/spidev1.0`.
- `/dev/spidev0.0` (SPI0) drives GPIO8/9/10/11, which are not wired to anything on this carrier. The code originally opened it, and the link appeared dead for that reason.
- It needs `dtoverlay=spi1-1cs` in `/boot/firmware/config.txt`.
- **`dtparam=audio=on` must stay off.** GPIO18–21 are also the I2S pins (PCM_CLK/FS/DIN/DOUT). With audio enabled, the I2S block claims all four and SPI1 fails silently: transfers "complete", but no bits move.

## Microscope LEDs

- The LEDs are driven by the **Pi**, not the ESP: fluorescence on the Pi's **DC** line, brightfield on its **BL** (backlight) line. The ESP's four MOSFET channels are all heaters.
- The two lines are RP1 PIO PWM channels on **GPIO24** and **GPIO25**: `dtoverlay=pwm-pio,gpio=24` and `dtoverlay=pwm-pio,gpio=25`. Each creates its own one-channel pwmchip in `/sys/class/pwm`, and the chip numbers move between boots. `led_control.py` finds the chips by GPIO.
- **Not yet confirmed:** which of GPIO24/25 is DC and which is BL, the LED polarity, the PWM period, and the flight brightness. See `raspberry_pi_software/tools/led_test.py`. Until these are confirmed, the flight software keeps both LEDs off.

## Data storage

- `/mnt/data` must be the **465.8 GB NVMe SSD, mounted by label** (`LABEL=STARDDATA`), with `noatime,nofail`. The procedure is in `raspberry_pi_software/docs/ssd_setup.md`.
- If `/mnt/data` is only a directory on the eMMC, raw video (12.3 MB/s, about 44 GB per hour at 4 fps) fills the root filesystem in about an hour. The flight software therefore checks the mount every second and writes nothing while `/mnt/data` is not mounted.

## Where the configuration lives

| What | File |
|---|---|
| `config.txt` lines, with reasons | `raspberry_pi_software/boot/config.txt.additions` |
| SSD partition, format, fstab | `raspberry_pi_software/docs/ssd_setup.md` |
| Autostart (systemd) | `raspberry_pi_software/deploy/` |
| SPI bus number | `SPI_BUS` in `raspberry_pi_software/src/stard/links/protocol.py` |

## Not the ESP side

- The ABP pressure sensor (`ABPMANV015PG2A3`) is an **I2C** part (the `2` in position 8; address 0x28) wired to J3's **SPI** lines on the ESP board. It could never be read as built, and it was removed from the software in Dec 2026. J3.5 / GPIO9 is now unused.
