#include "syringe.h"
#include "sensors.h"
#include "gpio_driver.h"
#include <stdlib.h>

/* See syringe.h. One return at a time, stepped from the main loop by the
 * ground console; nothing here blocks. */

static syringe_state_t state = SYRINGE_IDLE;
static int32_t     target;
static int32_t     range_lo, range_hi;    /* calibrated range, incl. tolerance */
static bool        forward_increases;     /* dispensing raises the pot */
static int32_t     pot_before;            /* pot when the current burst began */
static int32_t     last_pot;
static int32_t     last_delta;
static uint16_t    bursts;
static uint8_t     settle;
static const char *reason = "";

static bool pot_read(int32_t *out)
{
    sensor_snapshot_t s;
    sensors_get(&s);
    if (!(s.valid & SENSOR_VALID_POT)) return false;
    *out = (int32_t)s.pot_raw;
    return true;
}

static void finish(syringe_state_t end, const char *why)
{
    gpio_driver_pump_abort();             /* no-op if the train has ended */
    gpio_driver_pump_enable(false);       /* never left energised */
    state  = end;
    reason = why;
}

/* One burst toward the target, from where the pot is now. */
static esp_err_t burst(int32_t pot_now)
{
    const bool want_increase = (target > pot_now);
    gpio_driver_pump_direction(want_increase == forward_increases);
    pot_before = pot_now;
    bursts++;
    settle = 0;
    return gpio_driver_pump_run(SYRINGE_BURST_PULSES, SYRINGE_BURST_RATE_HZ);
}

esp_err_t syringe_return_start(int32_t pot_loaded, int32_t pot_injected)
{
    if (pot_loaded < 0 || pot_injected < 0 || pot_loaded > 4095 || pot_injected > 4095
        || abs(pot_loaded - pot_injected) <= 2 * SYRINGE_POT_TOLERANCE) {
        return ESP_ERR_INVALID_ARG;
    }
    if (state == SYRINGE_MOVING || gpio_driver_pump_busy()) return ESP_ERR_INVALID_STATE;

    int32_t pot;
    if (!pot_read(&pot)) return ESP_ERR_NOT_FOUND;

    target            = pot_loaded;
    forward_increases = (pot_injected > pot_loaded);
    range_lo = (pot_loaded < pot_injected ? pot_loaded : pot_injected) - SYRINGE_POT_TOLERANCE;
    range_hi = (pot_loaded > pot_injected ? pot_loaded : pot_injected) + SYRINGE_POT_TOLERANCE;
    last_pot   = pot;
    last_delta = 0;
    bursts     = 0;
    reason     = "";

    if (abs(pot - target) <= SYRINGE_POT_TOLERANCE) {
        state  = SYRINGE_DONE;
        reason = "already at the loaded position";
        return ESP_OK;
    }

    /* Starting outside the calibrated range is allowed only because every
       burst moves TOWARD the target, which is inside it. */
    gpio_driver_pump_enable(true);
    state = SYRINGE_MOVING;
    const esp_err_t err = burst(pot);
    if (err != ESP_OK) {
        finish(SYRINGE_ABORTED, "pump train failed to start");
        return err;
    }
    return ESP_OK;
}

bool syringe_return_step(void)
{
    if (state != SYRINGE_MOVING) return false;

    if (gpio_driver_pump_busy()) return false;              /* burst still running */
    if (++settle < SYRINGE_SETTLE_CYCLES) return false;     /* let a fresh snapshot land */

    int32_t pot;
    if (!pot_read(&pot)) {
        finish(SYRINGE_ABORTED, "pot not readable");
        return true;
    }

    last_delta = pot - pot_before;
    last_pot   = pot;

    const int32_t wanted = target - pot_before;              /* direction asked for */
    if (abs(last_delta) < SYRINGE_STALL_COUNTS) {
        finish(SYRINGE_ABORTED, "pot did not change: motor stalled or pot disconnected");
        return true;
    }
    if ((last_delta > 0) != (wanted > 0)) {
        finish(SYRINGE_ABORTED, "pot moved the wrong way: check DIR wiring and the calibration");
        return true;
    }
    if (pot < range_lo || pot > range_hi) {
        finish(SYRINGE_ABORTED, "pot outside the calibrated range");
        return true;
    }
    if (abs(pot - target) <= SYRINGE_POT_TOLERANCE) {
        finish(SYRINGE_DONE, "at the loaded position");
        return true;
    }
    if ((target - pot > 0) != (wanted > 0)) {
        finish(SYRINGE_ABORTED, "overshot the target: reduce SYRINGE_BURST_PULSES");
        return true;
    }
    if (bursts >= SYRINGE_MAX_BURSTS) {
        finish(SYRINGE_ABORTED, "too many bursts without arriving");
        return true;
    }

    if (burst(pot) != ESP_OK) {
        finish(SYRINGE_ABORTED, "pump train failed to start");
    }
    return true;
}

void syringe_return_abort(const char *why)
{
    if (state != SYRINGE_MOVING) return;
    finish(SYRINGE_ABORTED, why);
}

syringe_state_t syringe_state(void)      { return state; }
bool            syringe_busy(void)       { return state == SYRINGE_MOVING; }
int32_t         syringe_target(void)     { return target; }
int32_t         syringe_last_pot(void)   { return last_pot; }
int32_t         syringe_last_delta(void) { return last_delta; }
uint16_t        syringe_bursts(void)     { return bursts; }
const char     *syringe_reason(void)     { return reason; }
