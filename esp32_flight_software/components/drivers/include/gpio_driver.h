#ifndef GPIO_DRIVER_H
#define GPIO_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* Drives everything on the board that is a plain output: the four MOSFET
   heater channels and the two stepper motors. (The microscope LEDs are on
   the Raspberry Pi -- see board_pins.h.)
   Holds no policy — temperature_control.c decides when heat is wanted,
   this decides which pins move. */

void gpio_driver_init(void);

/* ---- heaters: all four MOSFET channels, one zone --------------------- */
void gpio_driver_heaters_set(bool on);
bool gpio_driver_heaters_get(void);

/* Number of channels driven as heaters: always 4 on this board. */
uint8_t gpio_driver_heater_count(void);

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
