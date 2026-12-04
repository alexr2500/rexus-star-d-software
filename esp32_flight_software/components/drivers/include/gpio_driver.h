#ifndef GPIO_DRIVER_H
#define GPIO_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* Drives everything on the board that is a plain output: the four MOSFET
   channels (heaters and microscope LEDs) and the two stepper motors.
   Holds no policy — temperature_control.c decides when heat is wanted,
   this decides which pins move. */

void gpio_driver_init(void);

/* ---- heaters: every MOSFET channel that is not an LED, one zone ------ *
 * Four channels on this board. Two of them are LEDs once
 * LED_*_CHANNEL is set in board_pins.h; until then all four are heaters. */
void gpio_driver_heaters_set(bool on);
bool gpio_driver_heaters_get(void);

/* Number of channels currently driven as heaters (4, or 2 once both LED
   channels are identified). */
uint8_t gpio_driver_heater_count(void);

/* ---- microscope LEDs, LEDC PWM at 5 kHz, 10-bit ---------------------- */
typedef enum {
    LED_BRIGHTFIELD  = 0,
    LED_FLUORESCENCE = 1,
} led_id_t;

/* False while board_pins.h still has that LED's channel at 0. */
bool gpio_driver_led_assigned(led_id_t led);

/* Duty in percent, 0-100; larger values are clamped to 100.
   ESP_ERR_NOT_SUPPORTED if the LED's channel is not identified yet. */
esp_err_t gpio_driver_led_set(led_id_t led, uint8_t duty_pct);

/* Last duty set, in percent. 0 for an unassigned LED. */
uint8_t gpio_driver_led_get(led_id_t led);

/* ---- syringe pump, TMC2209 ------------------------------------------- */
void gpio_driver_pump_enable(bool enable);
void gpio_driver_pump_direction(bool forward);
/* One STEP pulse. Blocks for PUMP_PULSE_WIDTH_US only (~2 us), never for
   the step interval: the caller spaces the pulses, so a long move cannot
   stall the control loop. */
void gpio_driver_pump_pulse(void);

/* ---- hardware pulse train, for the NE injection --------------------- *
 * A software loop cannot emit a fast injection: 2 mL in 3 s is 44,000
 * steps per second, and bit-banging that would consume the whole
 * control cycle. These run the STEP pin from the LEDC peripheral
 * instead, so the pulses are generated in hardware with no CPU cost and
 * no jitter, and a one-shot timer stops the train after exactly the
 * requested number.
 *
 * gpio_driver_pump_run() returns immediately. Poll gpio_driver_pump_busy()
 * to know when the dispense is finished. */
esp_err_t gpio_driver_pump_run(uint32_t pulses, uint32_t pulses_per_s);

/* True while a train is still running. */
bool gpio_driver_pump_busy(void);

/* Stops the train now. Safe to call when idle. */
void gpio_driver_pump_abort(void);

/* Pulses emitted by the train that is running or has just finished.
   Derived from elapsed time, so it is accurate to about one pulse. */
uint32_t gpio_driver_pump_pulses_done(void);

/* ---- focus Z-axis, 28BYJ-48 on the ULN2003 --------------------------- *
 * Half-step sequence, 8 states. dir = +1 or -1; any other value is
 * ignored. Advances one half-step per call and returns immediately.
 * Not thread-safe: call from one context only (focus.c's step timer). */
void gpio_driver_stage_step(int8_t dir);

/* De-energise all four coils. Call this whenever the stage is not moving:
   a ULN2003 has no enable pin, so a coil left high burns current and heat
   for as long as it stays high. */
void gpio_driver_stage_release(void);

/* Where the sequence currently sits (0-7). Position is tracked in
   focus.c, not here — the stage has no encoder and no limit switch. */
uint8_t gpio_driver_stage_phase(void);

#endif /* GPIO_DRIVER_H */
