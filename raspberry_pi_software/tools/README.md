# Bench tools

Run these on the Pi. They are not part of the flight software, and the flight software never calls them.

## `preview.sh`: live microscope view

```bash
./tools/preview.sh
```

This shows live video on a screen attached to the Pi.

**The camera cannot be opened twice.** While `python3 -m stard` runs, it holds the camera. So the script stops `stard.service` (if it is running), runs `rpicam-hello`, and restarts the service on exit. The restart sits in a `trap ... EXIT`, so it also happens on Ctrl+C or an error. Without the trap, Ctrl+C would leave the flight software stopped, and that is easy not to notice.

The preview is deliberately not served by the flight software: that would put bench convenience on the flight path.

**Acceptance:** live video on the attached screen. After Ctrl+C, `systemctl is-active stard.service` reports `active` again (if it was active before).

**Not done yet:** switching the brightfield LED on around `rpicam-hello` so the sample is lit. That waits until the DC/BL mapping is confirmed. Then the script should use `stard.camera.led_control`, as `led_test.py` does.

The script must be executable on the Pi. Git on Windows does not set the execute bit, so either run `chmod +x tools/preview.sh` on the Pi once, or record the bit in git with `git update-index --chmod=+x raspberry_pi_software/tools/preview.sh`.

## `led_test.py`: LED channels at 0 / 50 / 100 %

```bash
sudo systemctl stop stard.service
PYTHONPATH=src python3 tools/led_test.py
```

The script steps each pwm-pio channel (GPIO24, GPIO25) through 0, 50 and 100 %, with the other channel off, and waits for Enter between steps. It is how to settle the open questions in `src/stard/camera/led_control.py`:

- **Which GPIO is DC (fluorescence) and which is BL (brightfield).** Record the answer as `FLUORESCENCE_GPIO` / `BRIGHTFIELD_GPIO`, with the date and who observed it. Until then the flight software keeps both LEDs off.
- **Polarity.** At 0 % the lamp must be off. If it is fully on, set `LED_ACTIVE_HIGH = False`.
- **PWM period.** 1 kHz is provisional. Record a test video and check it for banding.

Both LEDs are switched off when the script exits.
