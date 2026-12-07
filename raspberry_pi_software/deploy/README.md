# Running the flight software as a service

The experiment is powered by the RXSM, and nobody is logged in. `stard.service` starts the Pi software on power-up, restarts it if it crashes, and starts it again after an unexpected power cut.

## Prerequisites

1. `boot/config.txt.additions` has been applied (SPI1, audio off, the two pwm-pio channels).
2. The data SSD is set up and mounted at `/mnt/data` (`docs/ssd_setup.md`).
3. The repository is at `/home/star-d-pi/rexus-star-d-software`, owned by user `star-d-pi`. If it is somewhere else, edit `WorkingDirectory` and `PYTHONPATH` in the unit file.
4. The system Python has the libraries. `picamera2` is not reliably pip-installable:

   ```bash
   sudo apt install -y python3-picamera2 python3-spidev
   ```

5. `star-d-pi` can use the PWM sysfs files: it is in group `gpio` (`groups star-d-pi`). Raspberry Pi OS gives `/sys/class/pwm` to that group through udev. If the journal shows `Permission denied` under `/sys/class/pwm`, that is the cause.

## Install

```bash
sudo cp deploy/stard.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable stard.service
sudo systemctl start stard.service

# Watch it
systemctl status stard.service
journalctl -u stard.service -f
```

`PYTHONUNBUFFERED=1` is not cosmetic. Without it, Python buffers stdout when it writes to a pipe, and the journal shows nothing until the buffer flushes. If the process dies first, the buffer never flushes.

## Acceptance

1. Pull the power with no keyboard or screen attached. On restore, the service must come up on its own and begin servicing the SPI link. `journalctl -u stard.service -b` shows a clean start, and the start comes after `mnt-data.mount`.
2. `sudo systemctl kill -s SIGKILL stard.service`: the service restarts within a few seconds (`RestartSec=2`).

## Differences from the plan's unit file

- **`Wants=` + `After=mnt-data.mount` instead of `RequiresMountsFor=/mnt/data`.** The service is still ordered after the mount, so it does not race it. But with `RequiresMountsFor`, a missing SSD would stop the service from starting at all. Nothing would then service the SPI link, and the ground would see only `PI_DEGRADED`. The software's own mount check already refuses to write to the eMMC, so starting without the SSD is safe, and the ground then sees why: 0 GB free.
- **`PYTHONPATH`.** The `stard` package is in `src/`, and `python3 -m stard` cannot find it from `raspberry_pi_software/` unless the package is pip-installed.
- **`TimeoutStopSec=15`.** This gives the SIGTERM shutdown time to switch the LEDs off and fsync open files before systemd falls back to SIGKILL.

## Live preview

The camera cannot be opened twice, so the preview stops this service while it runs: see `tools/preview.sh`.
