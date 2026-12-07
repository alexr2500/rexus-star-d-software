"""LedControl against a fake /sys/class/pwm (IMPLEMENTATION_PLAN_2.md 8.2).

The fake tree has the layout the pwm-pio overlay produces: one pwmchip
per channel, its device-tree node carrying `gpios = <&gpio N 0>`. The
chip numbers are deliberately not 0 and 1, and a third unrelated chip is
present, so the tests show discovery goes by GPIO, never by number.
"""

import struct

import pytest

from stard.camera import led_control
from stard.camera.led_control import Led, LedControl, LedError, discover_channels


def make_chip(root, name: str, gpio: int) -> None:
    chip = root / name
    of = chip / "device" / "of_node"
    of.mkdir(parents=True)
    (of / "gpios").write_bytes(struct.pack(">III", 0x7B, gpio, 0))
    (of / "compatible").write_bytes(b"raspberrypi,pwm-pio-rp1\0")
    (chip / "export").write_text("")
    pwm = chip / "pwm0"                 # export cannot create it in a fake
    pwm.mkdir()
    for attr in ("period", "duty_cycle", "enable"):
        (pwm / attr).write_text("0")


def read(root, chip: str, attr: str) -> int:
    return int((root / chip / "pwm0" / attr).read_text())


@pytest.fixture
def sysfs(tmp_path):
    make_chip(tmp_path, "pwmchip2", 25)
    make_chip(tmp_path, "pwmchip5", 24)
    make_chip(tmp_path, "pwmchip0", 12)          # not ours
    return tmp_path


def test_discovery_matches_on_gpio_not_chip_number(sysfs):
    found = discover_channels(str(sysfs))
    assert found[24].endswith("pwmchip5")
    assert found[25].endswith("pwmchip2")


def test_missing_channel_fails_loudly_with_the_list(tmp_path):
    make_chip(tmp_path, "pwmchip0", 24)
    with pytest.raises(LedError) as e:
        discover_channels(str(tmp_path))
    msg = str(e.value)
    assert "25" in msg and "pwmchip0" in msg and "config.txt" in msg


def test_both_off_and_enabled_at_construction(sysfs):
    (sysfs / "pwmchip5" / "pwm0" / "duty_cycle").write_text("999")   # left on
    LedControl(str(sysfs))
    for chip in ("pwmchip5", "pwmchip2"):
        assert read(sysfs, chip, "duty_cycle") == 0
        assert read(sysfs, chip, "period") == led_control.LED_PWM_PERIOD_NS
        assert read(sysfs, chip, "enable") == 1


def test_brightness_is_clamped_not_rejected(sysfs):
    leds = LedControl(str(sysfs))
    period = led_control.LED_PWM_PERIOD_NS
    leds.set_gpio_brightness(24, 150)
    assert read(sysfs, "pwmchip5", "duty_cycle") == period
    leds.set_gpio_brightness(24, -5)
    assert read(sysfs, "pwmchip5", "duty_cycle") == 0
    leds.set_gpio_brightness(25, 50)
    assert read(sysfs, "pwmchip2", "duty_cycle") == period // 2


def test_named_leds_refuse_until_the_mapping_is_confirmed(sysfs):
    assert led_control.FLUORESCENCE_GPIO is None      # not guessed
    assert led_control.BRIGHTFIELD_GPIO is None
    leds = LedControl(str(sysfs))
    with pytest.raises(LedError):
        leds.set_brightness(Led.BRIGHTFIELD, 50)


def test_capture_keeps_unconfirmed_leds_off_and_says_so_once(sysfs, capsys):
    leds = LedControl(str(sysfs))
    for _ in range(3):
        leds.set_for_capture(True)
        leds.set_for_capture(False)
    assert read(sysfs, "pwmchip5", "duty_cycle") == 0
    assert read(sysfs, "pwmchip2", "duty_cycle") == 0
    assert capsys.readouterr().err.count("left OFF during capture") == 1


def test_capture_lights_confirmed_leds_and_turns_them_off(sysfs, monkeypatch):
    monkeypatch.setattr(led_control, "FLUORESCENCE_GPIO", 24)
    monkeypatch.setattr(led_control, "BRIGHTFIELD_GPIO", 25)
    monkeypatch.setattr(led_control, "CAPTURE_BRIGHTNESS_PCT",
                        {Led.FLUORESCENCE: 40.0, Led.BRIGHTFIELD: None})
    leds = LedControl(str(sysfs))
    period = led_control.LED_PWM_PERIOD_NS

    leds.set_for_capture(True)
    assert read(sysfs, "pwmchip5", "duty_cycle") == round(0.4 * period)
    assert read(sysfs, "pwmchip2", "duty_cycle") == 0     # no brightness set

    leds.set_for_capture(False)
    assert read(sysfs, "pwmchip5", "duty_cycle") == 0

    leds.set_for_capture(True)
    leds.close()
    assert read(sysfs, "pwmchip5", "duty_cycle") == 0
    leds.close()                                          # twice is fine
