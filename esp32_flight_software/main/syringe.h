#ifndef SYRINGE_H
#define SYRINGE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "calibration.h"   /* SYRINGE_POT_LOADED / _INJECTED, SYRINGE_CALIBRATED */

/* Syringe return to its loaded position -- the ground console's 'p' on the
 * motors screen. Ground only: the console runs it in SU/NG before flight,
 * and aborts it on lockout.
 *
 * The syringe (TMC2209 IC4, J14, bipolar NEMA 8) has potentiometer
 * feedback on J13 and no other position sensor, so the pot is the only
 * position truth. The return therefore never makes one long blind move:
 * it runs the pump in short bursts and reads the pot between them, and
 * stops -- driver disabled -- the moment the pot says something is wrong.
 *
 * The pot readings at the two ends of the stroke (CONFIRM, from the pot
 * bench run) live in calibration.h with the other per-board values. While
 * either is unset, the console refuses to start a return.
 */

/* ---- motion tuning: PROVISIONAL ------------------------------------------
 * Not hardware facts -- starting values to tune during the same bench run.
 * The rule that makes the loop safe: ONE BURST MUST MOVE THE POT BY MORE
 * THAN SYRINGE_STALL_COUNTS AND BY LESS THAN SYRINGE_POT_TOLERANCE. Too
 * small a burst reads as a stall; too large overshoots the target, which
 * aborts. The console shows the movement of every burst, so the right burst size
 * is visible from the first try.
 *
 * 800 pulses = 12 uL at 15 nL/pulse (mode_executor.c PUMP_NL_PER_PULSE),
 * a quarter turn at 3200 ustep/rev. 1600 Hz = 30 rpm: slow and gentle,
 * 0.5 s per burst. A full 2.5 mL stroke is ~210 bursts, a couple of
 * minutes, which is fine for ground use. */
#define SYRINGE_BURST_PULSES    800
#define SYRINGE_BURST_RATE_HZ   1600
#define SYRINGE_POT_TOLERANCE   15     /* "arrived" within this many counts  */
#define SYRINGE_STALL_COUNTS    4      /* a burst moving less is a stall; the
                                          pot is a mean of 16 reads (~3
                                          counts of noise) */
#define SYRINGE_MAX_BURSTS      300    /* hard cap: ~1.4 full strokes        */
#define SYRINGE_SETTLE_CYCLES   2      /* cycles after a burst before the pot
                                          is trusted (fresh snapshot) */

_Static_assert(SYRINGE_STALL_COUNTS < SYRINGE_POT_TOLERANCE,
               "a burst cannot both clear the stall threshold and land "
               "inside the tolerance: the return could never finish");
#if SYRINGE_CALIBRATED
_Static_assert(SYRINGE_POT_LOADED <= 4095 && SYRINGE_POT_INJECTED <= 4095,
               "pot calibration outside the 12-bit ADC range");
_Static_assert(SYRINGE_POT_LOADED - SYRINGE_POT_INJECTED > 2 * SYRINGE_POT_TOLERANCE
               || SYRINGE_POT_INJECTED - SYRINGE_POT_LOADED > 2 * SYRINGE_POT_TOLERANCE,
               "loaded and injected pot readings are too close together to "
               "tell the ends of the stroke apart");
#endif

typedef enum {
    SYRINGE_IDLE    = 0,
    SYRINGE_MOVING  = 1,
    SYRINGE_DONE    = 2,
    SYRINGE_ABORTED = 3,
} syringe_state_t;

/* Starts a return to pot_loaded. Returns immediately.
 *   ESP_ERR_INVALID_ARG    the two calibration values are unusable
 *   ESP_ERR_INVALID_STATE  a return or another pump train is running
 *   ESP_ERR_NOT_FOUND      the pot is not readable right now
 * ESP_OK with the state already DONE when the pot is within tolerance. */
esp_err_t syringe_return_start(int32_t pot_loaded, int32_t pot_injected);

/* Call once per control cycle. Returns true when there is something new to
   show (a burst was measured, or the return ended). */
bool syringe_return_step(void);

/* Stops now: pump train aborted, driver disabled. Safe when idle. */
void syringe_return_abort(const char *why);

syringe_state_t syringe_state(void);
bool            syringe_busy(void);              /* state == MOVING */
int32_t         syringe_target(void);
int32_t         syringe_last_pot(void);
int32_t         syringe_last_delta(void);        /* pot change of the last burst */
uint16_t        syringe_bursts(void);
const char     *syringe_reason(void);            /* why it ended, "" while running */

#endif /* SYRINGE_H */
