"""Microscope LEDs, driven by the Pi through two RP1 PIO PWM channels.

Confirmed on hardware (Dec 2026): the LEDs are on the Pi, not the ESP --
fluorescence on the Pi's DC line, brightfield on its BL (backlight) line.
The two lines are the pwm-pio channels on GPIO24 and GPIO25, created by

    dtoverlay=pwm-pio,gpio=24
    dtoverlay=pwm-pio,gpio=25

in /boot/firmware/config.txt (raspberry_pi_software/boot/). Each overlay
creates its own one-channel pwmchip in /sys/class/pwm; the chip NUMBERS
depend on probe order and move between kernels and boots, so they are
discovered here by GPIO, never hardcoded.

Not yet confirmed, and deliberately not guessed (IMPLEMENTATION_PLAN_2.md
section 8):

  - WHICH of GPIO24/25 is DC and which is BL. FLUORESCENCE_GPIO and
    BRIGHTFIELD_GPIO stay None until someone drives one channel at 100 %
    with the other at 0 and looks (tools/led_test.py). While either is
    None, the named-LED calls refuse and the flight path keeps both off.
  - the flight brightness of each LED (biology and imaging people).
    CAPTURE_BRIGHTNESS_PCT values stay None until then; None means the LED
    stays OFF during capture, it does not mean some default.
  - the PWM period (LED_PWM_PERIOD_NS), and whether the LED drive is
    active-high (LED_ACTIVE_HIGH). See their comments.

Both LEDs are off at construction and off on close(), including on the
exception path: an LED left at full brightness is heat in a sealed
pressure vessel and a bleached sample.
"""

import os
import struct
import sys
import time
from enum import Enum
from typing import Optional

PWM_SYSFS = "/sys/class/pwm"

# The two pwm-pio channels from config.txt. These are facts (section 0.2);
# which LED each one drives is not -- see below.
LED_PWM_GPIOS = (24, 25)


class Led(Enum):
    FLUORESCENCE = "fluorescence"   # the Pi's DC line
    BRIGHTFIELD = "brightfield"     # the Pi's BL (backlight) line


# CONFIRM by observation, then record here: "verified by observation on
# <date> by <who>: GPIO<n> lights the <lamp>". Not inferred from names.
FLUORESCENCE_GPIO: Optional[int] = None
BRIGHTFIELD_GPIO: Optional[int] = None

# CONFIRM with the biology and imaging people. Percent, 0-100. None = the
# LED stays off during capture.
CAPTURE_BRIGHTNESS_PCT: dict[Led, Optional[float]] = {
    Led.FLUORESCENCE: None,
    Led.BRIGHTFIELD: None,
}

# PROVISIONAL: 1 kHz, the plan's starting point. The period must be short
# against the camera exposure, or the PWM beats with it as banding. NOT yet
# checked in a test recording -- when it is, record the value kept and why.
LED_PWM_PERIOD_NS = 1_000_000

# PROVISIONAL: assumes a higher duty cycle means a brighter LED. If the
# drive stage inverts, 0 % would be FULL ON -- the first run of
# tools/led_test.py shows which, and this must be fixed before flight.
LED_ACTIVE_HIGH = True


class LedError(RuntimeError):
    pass


def _of_gpio(chip_dir: str) -> Optional[int]:
    """The GPIO a pwm-pio chip drives, from its device-tree node.

    The overlay sets `gpios = <&gpio N 0>`: three big-endian 32-bit cells,
    phandle, line, flags. The line is the GPIO number on the RP1 bank.
    """
    try:
        with open(os.path.join(chip_dir, "device", "of_node", "gpios"), "rb") as f:
            raw = f.read()
    except OSError:
        return None
    if len(raw) < 8:
        return None
    return struct.unpack(">I", raw[4:8])[0]


def _describe(chip_dir: str) -> str:
    """One line per chip for the failure message: enough to fix the
    matching by hand if the kernel lays sysfs out differently."""
    try:
        dev = os.path.basename(os.path.realpath(os.path.join(chip_dir, "device")))
    except OSError:
        dev = "?"
    try:
        with open(os.path.join(chip_dir, "device", "of_node", "compatible"), "rb") as f:
            compat = f.read().split(b"\0")[0].decode(errors="replace")
    except OSError:
        compat = "?"
    return (f"{os.path.basename(chip_dir)}: device={dev} compatible={compat} "
            f"gpio={_of_gpio(chip_dir)}")


def discover_channels(sysfs: str = PWM_SYSFS,
                      gpios: tuple[int, ...] = LED_PWM_GPIOS) -> dict[int, str]:
    """Map each wanted GPIO to its pwmchip directory. Raises LedError,
    listing every chip found, if any wanted GPIO has no chip -- which
    almost certainly means the pwm-pio lines are missing from config.txt."""
    try:
        chips = sorted(n for n in os.listdir(sysfs) if n.startswith("pwmchip"))
    except OSError:
        chips = []
    found: dict[int, str] = {}
    for name in chips:
        chip_dir = os.path.join(sysfs, name)
        g = _of_gpio(chip_dir)
        if g is not None and g in gpios:
            found[g] = chip_dir
    missing = [g for g in gpios if g not in found]
    if missing:
        listing = "\n  ".join(_describe(os.path.join(sysfs, n)) for n in chips) or "(none)"
        raise LedError(
            f"no pwm-pio channel for GPIO {missing} in {sysfs}. Found:\n  {listing}\n"
            "Are the dtoverlay=pwm-pio lines in /boot/firmware/config.txt? "
            "See raspberry_pi_software/boot/config.txt.additions.")
    return found


class _Channel:
    """Channel 0 of one pwm-pio chip, through sysfs."""

    def __init__(self, chip_dir: str) -> None:
        self._chip = chip_dir
        self._pwm = os.path.join(chip_dir, "pwm0")
        if not os.path.isdir(self._pwm):
            self._write(os.path.join(chip_dir, "export"), "0")
            for _ in range(50):          # udev applies permissions after export
                if os.access(os.path.join(self._pwm, "enable"), os.W_OK):
                    break
                time.sleep(0.02)
        # Off before anything else: a raw duty of 0 ns (valid under any
        # period), then the period, then the "off" duty for this polarity,
        # then enable -- the kernel rejects duty > period.
        self._put("duty_cycle", 0)
        self._put("period", LED_PWM_PERIOD_NS)
        self._put("duty_cycle", self._duty_ns(0.0))
        self._put("enable", 1)

    @staticmethod
    def _write(path: str, value: str) -> None:
        with open(path, "w") as f:
            f.write(value)

    def _put(self, attr: str, value: int) -> None:
        self._write(os.path.join(self._pwm, attr), str(int(value)))

    @staticmethod
    def _duty_ns(percent: float) -> int:
        frac = percent / 100.0
        if not LED_ACTIVE_HIGH:
            frac = 1.0 - frac
        return round(frac * LED_PWM_PERIOD_NS)

    def set(self, percent: float) -> None:
        self._put("duty_cycle", self._duty_ns(percent))


def _clamp(percent: float) -> float:
    try:
        p = float(percent)
    except (TypeError, ValueError):
        return 0.0
    if p != p:                           # NaN
        return 0.0
    return max(0.0, min(100.0, p))


class LedControl:
    """Owns both LED channels. Both are off when this returns."""

    def __init__(self, sysfs: str = PWM_SYSFS) -> None:
        chips = discover_channels(sysfs)
        self._channels = {g: _Channel(chips[g]) for g in LED_PWM_GPIOS}
        self._levels = {g: 0.0 for g in LED_PWM_GPIOS}
        self._lit_for_capture = False
        self._warned = False

    # --- by GPIO: bench work, before the DC/BL mapping is known -----------

    def set_gpio_brightness(self, gpio: int, percent: float) -> None:
        if gpio not in self._channels:
            raise LedError(f"GPIO {gpio} is not an LED channel {LED_PWM_GPIOS}")
        p = _clamp(percent)
        self._channels[gpio].set(p)
        self._levels[gpio] = p

    # --- by name: needs the confirmed mapping --------------------------------

    @staticmethod
    def gpio_for(led: Led) -> Optional[int]:
        return FLUORESCENCE_GPIO if led is Led.FLUORESCENCE else BRIGHTFIELD_GPIO

    @staticmethod
    def mapping_confirmed() -> bool:
        return (FLUORESCENCE_GPIO in LED_PWM_GPIOS and BRIGHTFIELD_GPIO in LED_PWM_GPIOS
                and FLUORESCENCE_GPIO != BRIGHTFIELD_GPIO)

    def set_brightness(self, led: Led, percent: float) -> None:
        """0 = fully off, 100 = fully on; out-of-range input is clamped.
        Raises LedError until the DC/BL mapping has been confirmed."""
        if not self.mapping_confirmed():
            raise LedError("LED mapping not confirmed: set FLUORESCENCE_GPIO and "
                           "BRIGHTFIELD_GPIO in led_control.py (tools/led_test.py)")
        self.set_gpio_brightness(self.gpio_for(led), percent)

    def brightness(self, gpio: int) -> float:
        return self._levels.get(gpio, 0.0)

    # --- flight -----------------------------------------------------------

    def set_for_capture(self, capturing: bool) -> None:
        """Lights on only while the camera is recording. Called every loop
        iteration: an unchanged value does nothing. An LED whose mapping or
        flight brightness is not confirmed stays OFF -- said once on
        stderr, not every cycle."""
        if capturing == self._lit_for_capture:
            return
        self._lit_for_capture = capturing
        if not capturing:
            self.all_off()
            return

        unset = []
        for led in Led:
            pct = CAPTURE_BRIGHTNESS_PCT.get(led)
            if pct is None or not self.mapping_confirmed():
                unset.append(led.value)
                continue
            self.set_brightness(led, pct)
        if unset and not self._warned:
            self._warned = True
            print(f"LEDS: {', '.join(unset)} left OFF during capture -- DC/BL "
                  "mapping or flight brightness not confirmed in led_control.py",
                  file=sys.stderr, flush=True)

    def all_off(self) -> None:
        """Best effort on every channel: one failing write must not leave
        the other LED on."""
        first_error: Optional[BaseException] = None
        for g, ch in self._channels.items():
            try:
                ch.set(0.0)
                self._levels[g] = 0.0
            except OSError as exc:
                first_error = first_error or exc
        if first_error is not None:
            raise first_error

    def close(self) -> None:
        """Both off. Safe to call twice. The channels stay exported and
        enabled at 0 %, so nothing flashes between this and the next
        start; the next LedControl sets them off again anyway."""
        self._lit_for_capture = False
        self.all_off()
