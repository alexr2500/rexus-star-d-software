# Boot configuration

`config.txt.additions` lists the lines `/boot/firmware/config.txt` must contain for the flight software to work on the CM5 MINIMA carrier, and the reason for each line.

**This file is a reference.** The software does not apply it and never edits `config.txt`. A freshly imaged Pi needs these lines added by hand before the flight software will work:

1. Open `/boot/firmware/config.txt` with `sudo`.
2. Find the line `dtparam=audio=on`, which Raspberry Pi OS enables by default. Comment it out: `#dtparam=audio=on`. If it stays on, the audio block claims GPIO18–21 and SPI1 fails without any error.
3. Under the final `[all]` section, append the `dtoverlay=` lines from `config.txt.additions`.
4. Reboot, then check:

```bash
ls /dev/spidev*          # /dev/spidev1.0 present
pinctrl get 18-21        # all four in an alt function, none 'output'
python3 ~/pi_spi_probe.py --bus 1 --cs 0   # valid frames, no CRC failures
ls /sys/class/pwm/       # two pwmchipN entries for the LED channels
```

## What happens if a line is missing

| Missing | Symptom |
|---|---|
| `dtoverlay=spi1-1cs` | No `/dev/spidev1.0`. The flight software cannot open the link, and the ESP reports `PI_DEGRADED`. |
| audio not commented out | `/dev/spidev1.0` exists and transfers "succeed", but no bits move. The ESP reports `PI_DEGRADED`. |
| `dtoverlay=pwm-pio,...` | The journal shows `POST: LEDs failed to initialise`, listing the PWM chips that were found. The microscope runs dark. |

See also `docs/interfaces/pi_hardware.md` at the repository root.
