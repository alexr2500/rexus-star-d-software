/* Host tests for main/syringe.c: the ground console's "p0" return
 * (IMPLEMENTATION_PLAN_2.md section 10.2).
 *
 * Compiles the REAL syringe.c against a fake pump and a fake pot. The
 * fake is a tiny plant: each burst moves the pot by gain * pulses, in the
 * direction the DIR pin selects, when the burst ends. Run from
 * esp32_flight_software/:   sh test/host/run.sh
 */
#include <stdio.h>
#include <string.h>

#include "syringe.h"
#include "sensors.h"
#include "gpio_driver.h"

/* ======================================================================
 * fakes
 * ====================================================================== */

static double   pot;              /* the plant's true pot reading        */
static double   counts_per_pulse; /* + : dispensing (forward) raises pot */
static bool     pot_valid;
static bool     dir_forward;
static bool     enabled;
static bool     busy;
static uint32_t pending_pulses;
static int      run_calls;
static int      abort_calls;

void gpio_driver_pump_direction(bool forward) { dir_forward = forward; }
void gpio_driver_pump_enable(bool en)         { enabled = en; }
bool gpio_driver_pump_busy(void)              { return busy; }
void gpio_driver_pump_abort(void)             { abort_calls++; busy = false; pending_pulses = 0; }
esp_err_t gpio_driver_pump_run(uint32_t pulses, uint32_t hz)
{
    (void)hz;
    run_calls++;
    busy = true;
    pending_pulses = pulses;
    return ESP_OK;
}

void sensors_get(sensor_snapshot_t *out)
{
    memset(out, 0, sizeof *out);
    if (pot_valid) {
        out->valid   = SENSOR_VALID_POT;
        out->pot_raw = (uint16_t)(pot < 0 ? 0 : pot > 4095 ? 4095 : pot);
    }
}

/* One control cycle: a running burst finishes, then p0 steps. */
static void cycle(void)
{
    if (busy) {
        pot += (dir_forward ? 1.0 : -1.0) * counts_per_pulse * (double)pending_pulses;
        busy = false;
        pending_pulses = 0;
    }
    (void)syringe_return_step();
}

static void run_until_idle(int max_cycles)
{
    for (int i = 0; i < max_cycles && syringe_busy(); i++) cycle();
}

/* ======================================================================
 * harness
 * ====================================================================== */

static int failures;
static int checks;

#define CHECK(cond) do {                                                   \
        checks++;                                                          \
        if (!(cond)) {                                                     \
            failures++;                                                    \
            printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                  \
    } while (0)

/* Bench-like calibration for the tests only: loaded low, injected high,
   so dispensing (forward) raises the pot. */
#define LOADED    1000
#define INJECTED  3000

/* 800 pulses * 0.0125 = 10 counts per burst: between the stall threshold
   and the tolerance, as syringe.h requires. */
#define GOOD_GAIN 0.0125

static void reset_plant(double start_pot, double gain)
{
    syringe_return_abort("test reset");
    pot              = start_pot;
    counts_per_pulse = gain;
    pot_valid        = true;
    dir_forward      = false;
    enabled          = false;
    busy             = false;
    pending_pulses   = 0;
    run_calls        = 0;
    abort_calls      = 0;
}

/* ====================================================================== */

static void test_bad_calibration_refused(void)
{
    printf("  uncalibrated or degenerate calibration -> refused, nothing moves\n");
    reset_plant(2000, GOOD_GAIN);
    CHECK(syringe_return_start(-1, INJECTED) == ESP_ERR_INVALID_ARG);
    CHECK(syringe_return_start(LOADED, -1) == ESP_ERR_INVALID_ARG);
    CHECK(syringe_return_start(LOADED, LOADED + 5) == ESP_ERR_INVALID_ARG);
    CHECK(run_calls == 0 && !enabled);
}

static void test_returns_and_stops(void)
{
    printf("  returns to the loaded position, in bursts, and disables the driver\n");
    reset_plant(2000, GOOD_GAIN);
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_OK);
    CHECK(syringe_busy());
    CHECK(enabled);
    CHECK(!dir_forward);                 /* pot must fall: reverse */
    run_until_idle(10000);
    CHECK(syringe_state() == SYRINGE_DONE);
    CHECK(pot >= LOADED - SYRINGE_POT_TOLERANCE && pot <= LOADED + SYRINGE_POT_TOLERANCE);
    CHECK(run_calls > 10);               /* many short bursts, not one move */
    CHECK(!enabled);
}

static void test_direction_follows_calibration(void)
{
    printf("  calibration reversed (loaded high) -> drives the other way\n");
    reset_plant(2000, -GOOD_GAIN);       /* forward now LOWERS the pot */
    CHECK(syringe_return_start(3000, 1000) == ESP_OK);
    CHECK(!dir_forward);                 /* back toward loaded = reverse */
    run_until_idle(10000);
    CHECK(syringe_state() == SYRINGE_DONE);
    CHECK(pot >= 3000 - SYRINGE_POT_TOLERANCE && pot <= 3000 + SYRINGE_POT_TOLERANCE);
}

static void test_already_there(void)
{
    printf("  already within tolerance -> done, nothing moves\n");
    reset_plant(LOADED + 3, GOOD_GAIN);
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_OK);
    CHECK(syringe_state() == SYRINGE_DONE);
    CHECK(run_calls == 0 && !enabled);
}

static void test_stall_aborts(void)
{
    printf("  pot does not change after a burst -> abort, driver off\n");
    reset_plant(2000, 0.0);
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_OK);
    run_until_idle(100);
    CHECK(syringe_state() == SYRINGE_ABORTED);
    CHECK(run_calls == 1);               /* no second blind burst */
    CHECK(!enabled);
}

static void test_wrong_way_aborts(void)
{
    printf("  pot moves the wrong way -> abort after one burst\n");
    reset_plant(2000, -GOOD_GAIN);       /* calibration says the opposite */
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_OK);
    run_until_idle(100);
    CHECK(syringe_state() == SYRINGE_ABORTED);
    CHECK(run_calls == 1);
    CHECK(!enabled);
}

static void test_overshoot_aborts(void)
{
    printf("  a burst far too large overshoots -> abort, not oscillate\n");
    reset_plant(1100, 0.5);              /* 400 counts per burst */
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_OK);
    run_until_idle(100);
    CHECK(syringe_state() == SYRINGE_ABORTED);
    CHECK(run_calls == 1);
    CHECK(!enabled);
}

static void test_pot_lost_aborts(void)
{
    printf("  pot unreadable mid-return -> abort\n");
    reset_plant(2000, GOOD_GAIN);
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_OK);
    cycle(); cycle(); cycle();
    pot_valid = false;
    run_until_idle(100);
    CHECK(syringe_state() == SYRINGE_ABORTED);
    CHECK(!enabled);

    reset_plant(2000, GOOD_GAIN);
    pot_valid = false;
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_ERR_NOT_FOUND);
    CHECK(run_calls == 0);
}

static void test_external_abort(void)
{
    printf("  abort mid-return (lockout, 'off') -> train stopped, driver off\n");
    reset_plant(2000, GOOD_GAIN);
    CHECK(syringe_return_start(LOADED, INJECTED) == ESP_OK);
    CHECK(busy);
    syringe_return_abort("test");
    CHECK(syringe_state() == SYRINGE_ABORTED);
    CHECK(abort_calls >= 1 && !busy);
    CHECK(!enabled);
    CHECK(syringe_return_step() == false);    /* nothing more happens */
}

static void test_runaway_capped(void)
{
    printf("  never arrives -> stops at SYRINGE_MAX_BURSTS\n");
    /* Moves just enough to pass the stall check each burst, but starts so
       far out of range that it cannot arrive within the cap. */
    reset_plant(4095, (SYRINGE_STALL_COUNTS + 0.5) / SYRINGE_BURST_PULSES);
    CHECK(syringe_return_start(0 + 31, 4095) == ESP_OK);
    run_until_idle(100000);
    CHECK(syringe_state() == SYRINGE_ABORTED);
    CHECK(syringe_bursts() == SYRINGE_MAX_BURSTS);
    CHECK(!enabled);
}

int main(void)
{
    printf("syringe (p0) host tests\n");
    test_bad_calibration_refused();
    test_returns_and_stops();
    test_direction_follows_calibration();
    test_already_there();
    test_stall_aborts();
    test_wrong_way_aborts();
    test_overshoot_aborts();
    test_pot_lost_aborts();
    test_external_abort();
    test_runaway_capped();
    printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
