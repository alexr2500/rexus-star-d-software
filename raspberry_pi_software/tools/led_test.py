#!/usr/bin/env python3
"""Bench check of the two microscope LED channels (plan sections 8.2/8.4).

Drives each pwm-pio channel in turn at 0, 50 and 100 %, with the other
held at 0, and waits for Enter between steps so you can look. Use it to:

  * find which GPIO lights which lamp (DC = fluorescence, BL =
    brightfield), then record it in src/stard/camera/led_control.py as
    FLUORESCENCE_GPIO / BRIGHTFIELD_GPIO, with the date and who looked;
  * check the polarity: at "0 %" the lamp must be OFF. If it is fully on,
    the drive inverts and LED_ACTIVE_HIGH must become False;
  * see the brightness change with duty, at the PWM period in use.

Run with the flight service stopped (it owns the channels):

    sudo systemctl stop stard.service
    cd ~/rexus-star-d-software/raspberry_pi_software
    PYTHONPATH=src python3 tools/led_test.py

Both LEDs are off when it exits, including on Ctrl+C.
"""

import sys

from stard.camera import led_control
from stard.camera.led_control import LedControl, LedError


def main() -> int:
    try:
        leds = LedControl()
    except LedError as exc:
        print(exc, file=sys.stderr)
        return 1

    try:
        print(f"PWM period {led_control.LED_PWM_PERIOD_NS} ns, "
              f"active-high={led_control.LED_ACTIVE_HIGH}")
        for gpio in led_control.LED_PWM_GPIOS:
            for pct in (0, 50, 100):
                leds.all_off()
                leds.set_gpio_brightness(gpio, pct)
                input(f"GPIO{gpio} at {pct:3d} % (other off) -- which lamp, "
                      "how bright? Enter for next...")
        print("Done. Record the GPIO -> lamp mapping in led_control.py.")
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        leds.close()
        print("Both LEDs off.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
