#ifndef FOCUS_H
#define FOCUS_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* Microscope focus Z-axis: 28BYJ-48 on the ULN2003 (J12, +5V rail).
 * SED T-10: "Z-actuator (28BYJ-48 + ULN2003) driven by the ESP32".
 *
 * Open loop: no encoder, no limit switch. Position is counted in
 * half-steps and kept in NVS, so it survives power cycles as long as
 * nothing moves the stage while it is unpowered.
 *
 * Coordinate system, from the SED operational sequence ("microscope focus
 * part set to its lowest position", "maximum travel length of the focus
 * axis"):
 *     0         the lowest position = maximum travel = launch position,
 *               where the moving frame rests on its support
 *     > 0       towards the sample
 * The zero is declared by the operator (ground console "f0") with the
 * stage visibly resting on the support. Nothing else defines it.
 *
 * Motion is stepped from an esp_timer periodic callback, NOT a vTaskDelay
 * loop: FreeRTOS ticks at 100 Hz here, so pdMS_TO_TICKS(3) is zero and a
 * delay loop free-runs at tens of kHz -- the motor buzzes and does not
 * turn. Coils are released whenever the stage is idle (~1 W otherwise).
 *
 * Who calls what:
 *   ground_console  jogs, stores (fs), parks (fz), zeroes (f0) -- ground only
 *   mode_executor   the one in-flight return to the stored position
 *   main loop       focus_service(), to persist the position after a move
 */

#define FOCUS_STEP_PERIOD_US    3000    /* 333 half-steps/s */
#define FOCUS_FINE_STEPS        8       /* console f+ / f- */
#define FOCUS_COARSE_STEPS      128     /* console F+ / F- */

/* Sanity bound on any position. A stored or tracked value outside it is
   treated as corrupt. TODO: measure the real travel on the flight
   mechanism; 8192 half-steps is two output-shaft turns of a 28BYJ-48.
   mode_executor asserts that a full-travel move still ends before SOE. */
#define FOCUS_TRAVEL_MAX_STEPS  8192

/* Which way the half-step sequence moves the stage. +1: increasing
   sequence index moves away from the lowest position. TODO: confirm on
   the bench -- if "f+" moves the stage DOWN, flip this. */
#define FOCUS_DIR_SIGN          (+1)

/* Worst-case duration of one move, for timing budgets. */
#define FOCUS_FULL_TRAVEL_MS \
    ((FOCUS_TRAVEL_MAX_STEPS * FOCUS_STEP_PERIOD_US) / 1000)

/* Creates the step timer and loads the stored focus position and the
 * tracked current position from NVS. nvs_flash_init() must have run.
 * Returns ESP_OK only if BOTH loaded and are in range. Anything else is
 * logged loudly; the caller raises ERR_BIT_CONFIG_LOAD. Never moves the
 * motor. */
esp_err_t focus_init(void);

/* ---- persistence (NVS namespace "focus") ----------------------------- */

/* Writes NVS "focus_pos". Refused while the syringe pump is running: a
   flash write stalls the esp_timer task that ends the injection train. */
esp_err_t focus_store_position(int32_t steps);

/* Reads NVS "focus_pos". ESP_ERR_NVS_NOT_FOUND if never stored,
   ESP_ERR_INVALID_SIZE if the stored value is out of range. */
esp_err_t focus_load_position(int32_t *steps);

/* The stored focus position as loaded or last written, and whether it is
   usable. A false here is what the flight return checks before moving. */
bool    focus_stored_valid(void);
int32_t focus_stored(void);

/* ---- position ---------------------------------------------------------- */

int32_t focus_position(void);

/* False until a position has been loaded from NVS or declared with
   focus_set_zero(). While false, nothing may be stored and the flight
   return will not run. */
bool focus_position_known(void);

/* Declares the current position to be 0 (the lowest position) and saves
   it. Refused while moving. */
esp_err_t focus_set_zero(void);

/* ---- motion -------------------------------------------------------------- */

/* Starts a move and returns immediately. ESP_ERR_INVALID_STATE if a move
   is already running, ESP_ERR_INVALID_ARG if the target is outside
   +-FOCUS_TRAVEL_MAX_STEPS. */
esp_err_t focus_move_to(int32_t target);
esp_err_t focus_move_by(int32_t delta);

/* Stops at the current half-step and releases the coils. Safe when idle. */
void focus_stop(void);

bool focus_busy(void);

/* Call once per control cycle from the main loop. Saves the position to
   NVS after a move has finished -- never from the step timer, and never
   while the pump runs. */
void focus_service(void);

#endif /* FOCUS_H */
