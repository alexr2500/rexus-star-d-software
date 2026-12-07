/* Host tests for main/mode_executor.c: the SOE-edge injection (plan
 * section 1.4 acceptance) and the in-flight focus return (section 4).
 *
 * Compiles the REAL mode_executor.c against fakes of everything it
 * touches, and drives it cycle by cycle the way main.c does. Run from
 * esp32_flight_software/ with any host gcc (e.g. msys2 ucrt64):
 *
 *   sh test/host/run.sh
 *
 * Each test reboots the module (mode_executor_init) and the fakes.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mode_executor.h"
#include "protocol.h"
#include "sensors.h"
#include "error_manager.h"
#include "gpio_driver.h"
#include "focus.h"
#include "spi_pi_link.h"
#include "rs422_interface.h"
#include "crc16.h"
#include "esp_timer.h"

/* ======================================================================
 * fakes
 * ====================================================================== */

int64_t fake_now_us;

/* pump */
static int       pump_run_calls;
static uint32_t  pump_run_pulses;
static esp_err_t pump_run_result;
static bool      pump_busy;
static bool      pump_enabled;
static int       pump_abort_calls;

void gpio_driver_pump_direction(bool forward) { (void)forward; }
void gpio_driver_pump_enable(bool enable)     { pump_enabled = enable; }
esp_err_t gpio_driver_pump_run(uint32_t pulses, uint32_t hz)
{
    (void)hz;
    pump_run_calls++;
    pump_run_pulses = pulses;
    if (pump_run_result == ESP_OK) pump_busy = true;
    return pump_run_result;
}
bool     gpio_driver_pump_busy(void)         { return pump_busy; }
void     gpio_driver_pump_abort(void)        { pump_abort_calls++; pump_busy = false; }
uint32_t gpio_driver_pump_pulses_done(void)  { return 0; }

/* focus */
static bool    f_stored_valid;
static bool    f_position_known;
static int32_t f_stored;
static int32_t f_position;
static bool    f_busy;
static int     f_move_calls;
static int32_t f_move_target;

bool      focus_stored_valid(void)   { return f_stored_valid; }
bool      focus_position_known(void) { return f_position_known; }
int32_t   focus_stored(void)         { return f_stored; }
int32_t   focus_position(void)       { return f_position; }
bool      focus_busy(void)           { return f_busy; }
esp_err_t focus_move_to(int32_t t)
{
    f_move_calls++;
    f_move_target = t;
    if (t != f_position) f_busy = true;
    return ESP_OK;
}

/* sensors */
static sensor_snapshot_t snap;
void sensors_get(sensor_snapshot_t *out) { *out = snap; }

/* errors */
static uint32_t err_word;
void     error_raise(uint8_t bit)  { err_word |= (1u << bit); }
bool     error_is_set(uint8_t bit) { return (err_word >> bit) & 1u; }
uint32_t error_flags_get(void)     { return err_word; }

/* Pi link */
static uint8_t last_id;
static uint8_t last_payload[64];
static uint8_t last_len;
esp_err_t spi_pi_link_load(uint8_t id, const uint8_t *payload, uint8_t len)
{
    last_id  = id;
    last_len = len;
    memcpy(last_payload, payload, len);
    return ESP_OK;
}
bool spi_pi_link_is_degraded(void) { return false; }

bool rs422_LO_get(void)     { return false; }
bool crc16_self_test(void)  { return true; }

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

static void reboot(void)
{
    fake_now_us      = 1000000;     /* 1 s of uptime */
    pump_run_calls   = 0;
    pump_run_pulses  = 0;
    pump_run_result  = ESP_OK;
    pump_busy        = false;
    pump_enabled     = false;
    pump_abort_calls = 0;
    f_stored_valid   = true;
    f_position_known = true;
    f_stored         = 1500;
    f_position       = 0;
    f_busy           = false;
    f_move_calls     = 0;
    f_move_target    = 0;
    err_word         = 0;
    memset(&snap, 0, sizeof snap);
    snap.valid   = SENSOR_VALID_POT | SENSOR_VALID_SLF3S;
    snap.pot_raw = 2000;
    mode_executor_init();
}

/* One control cycle: 100 ms, then the executor, as main.c calls it. */
static void cycle(software_mode_t mode, bool soe, bool flight)
{
    fake_now_us += 100000;
    mode_executor_run(mode, /*sods*/ true, soe, flight);
}

static void cycles(int n, software_mode_t mode, bool soe, bool flight)
{
    while (n-- > 0) cycle(mode, soe, flight);
}

/* The nominal path to the start of the experiment: pad, LO, coast. */
static void fly_to_nf(void)
{
    cycles(10, MODE_NG, false, false);
    cycles(10, MODE_NF, false, true);
}

/* ======================================================================
 * section 1.4 -- injection
 * ====================================================================== */

static void test_soe_low_never_moves(void)
{
    printf("  SOE held low -> no motion, ever\n");
    reboot();
    fly_to_nf();
    cycles(50, MODE_NE, false, true);   /* NE without SOE (not reachable
                                           through mode_next, but must
                                           still be safe) */
    CHECK(pump_run_calls == 0);
    CHECK(mode_executor_injection_state() == INJECTION_NOT_TRIGGERED);
}

static void test_single_edge_one_dispense(void)
{
    printf("  single SOE rising edge in NE -> exactly one dispense\n");
    reboot();
    fly_to_nf();
    /* mode_next goes NF -> NE on the same cycle SOE is first seen high */
    cycle(MODE_NE, true, true);
    CHECK(pump_run_calls == 1);
    CHECK(pump_run_pulses > 0);
    CHECK(pump_enabled);
    CHECK(mode_executor_injection_state() == INJECTION_IN_PROGRESS);

    cycles(20, MODE_NE, true, true);
    CHECK(mode_executor_injection_state() == INJECTION_IN_PROGRESS);

    pump_busy = false;                  /* the train ends */
    cycle(MODE_NE, true, true);
    CHECK(mode_executor_injection_state() == INJECTION_COMPLETE);
    CHECK(!pump_enabled);               /* driver current dropped */
    CHECK(pump_run_calls == 1);
}

static void test_toggling_soe_still_one(void)
{
    printf("  SOE toggled repeatedly -> still exactly one dispense\n");
    reboot();
    fly_to_nf();
    cycle(MODE_NE, true, true);
    for (int i = 0; i < 25; i++) {
        cycle(MODE_NE, false, true);
        cycle(MODE_NE, true, true);
        if (i == 5) pump_busy = false;  /* finishes part-way through */
    }
    CHECK(pump_run_calls == 1);
    CHECK(mode_executor_injection_state() == INJECTION_COMPLETE);
}

static void test_edge_in_ng_no_motion(void)
{
    printf("  SOE edge while in NG -> no motion (wrong mode)\n");
    reboot();
    cycles(5, MODE_NG, false, false);
    cycles(5, MODE_NG, true, false);    /* SOE before flight */
    CHECK(pump_run_calls == 0);
    /* Flight is confirmed later with SOE still high: there is no edge in
       NE, so this boot will not inject -- and says so. */
    cycle(MODE_NF, true, true);
    cycles(5, MODE_NE, true, true);
    CHECK(pump_run_calls == 0);
    CHECK(mode_executor_injection_state() == INJECTION_ABORTED);
}

static void test_reboot_after_soe_does_not_reinject(void)
{
    printf("  reboot with SOE high -> no second injection\n");
    reboot();                           /* watchdog reset at T+70 s, say */
    /* the rebooted board walks SU -> NG -> NF -> NE with SOE already up */
    cycle(MODE_NG, true, true);
    cycle(MODE_NF, true, true);
    cycles(30, MODE_NE, true, true);
    CHECK(pump_run_calls == 0);
    CHECK(mode_executor_injection_state() == INJECTION_ABORTED);
}

static void test_failed_start_is_not_retried(void)
{
    printf("  pump train fails to start -> ABORTED, fault, no retry\n");
    reboot();
    pump_run_result = ESP_FAIL;
    fly_to_nf();
    cycle(MODE_NE, true, true);
    CHECK(pump_run_calls == 1);
    CHECK(mode_executor_injection_state() == INJECTION_ABORTED);
    CHECK(error_is_set(ERR_BIT_FLUIDIC_FAULT));
    CHECK(!pump_enabled);
    pump_run_result = ESP_OK;
    cycle(MODE_NE, false, true);
    cycle(MODE_NE, true, true);         /* a later edge */
    CHECK(pump_run_calls == 1);
}

static void test_leaving_ne_mid_train_aborts(void)
{
    printf("  leaving NE mid-train -> pump stopped, ABORTED\n");
    reboot();
    fly_to_nf();
    cycle(MODE_NE, true, true);
    cycle(MODE_NG, true, true);         /* illegal, but must be safe */
    CHECK(pump_abort_calls == 1);
    CHECK(!pump_enabled);
    CHECK(mode_executor_injection_state() == INJECTION_ABORTED);
}

/* ======================================================================
 * section 2.2 -- SENSOR_DATA carries the SLF3S flags
 * ====================================================================== */

static void test_sensor_frame_has_flags(void)
{
    printf("  SENSOR_DATA is 36 bytes: flow at 12, error word at 28, "
           "slf3s_flags at 32, pot_raw at 34\n");
    reboot();
    snap.slf3s_flow  = -2;              /* 0xFFFE */
    snap.slf3s_flags = 0x0021u;         /* air-in-line + smoothing */
    snap.pot_raw     = 0x0ABCu;
    err_word         = 0x11223344u;
    cycle(MODE_NG, false, false);       /* first cycle is the POLL */
    cycle(MODE_NG, false, false);
    CHECK(last_id == MSG_SENSOR_DATA);
    CHECK(last_len == 36);
    /* The ABP's slot at 12 is gone: flow moved up into it. */
    CHECK(last_payload[12] == 0xFE && last_payload[13] == 0xFF);
    CHECK(last_payload[28] == 0x44 && last_payload[29] == 0x33
          && last_payload[30] == 0x22 && last_payload[31] == 0x11);
    CHECK(last_payload[32] == 0x21 && last_payload[33] == 0x00);
    CHECK(last_payload[34] == 0xBC && last_payload[35] == 0x0A);

    snap.valid &= ~(SENSOR_VALID_SLF3S | SENSOR_VALID_POT);  /* reads failed */
    cycle(MODE_NG, false, false);
    CHECK(last_payload[32] == 0 && last_payload[33] == 0);
    CHECK(last_payload[34] == 0 && last_payload[35] == 0);
}

/* ======================================================================
 * section 4 -- focus return
 * ====================================================================== */

static void test_focus_return_timing_and_latch(void)
{
    printf("  focus return: not before T+30 s, exactly once, then done\n");
    reboot();
    cycles(50, MODE_NG, false, false);
    CHECK(f_move_calls == 0);           /* never on the ground */

    /* Flight latches on the first NF cycle (T+0), so cycle n is T+(n-1)/10 s */
    cycles(300, MODE_NF, false, true);  /* T+29.9 s */
    CHECK(f_move_calls == 0);
    cycle(MODE_NF, false, true);        /* T+30.0 s */
    CHECK(f_move_calls == 1);
    CHECK(f_move_target == 1500);
    CHECK(mode_executor_focus_return_state() == FOCUS_RETURN_MOVING);

    cycles(20, MODE_NF, false, true);
    CHECK(mode_executor_focus_return_state() == FOCUS_RETURN_MOVING);
    f_busy = false;
    f_position = 1500;
    cycle(MODE_NF, false, true);
    CHECK(mode_executor_focus_return_state() == FOCUS_RETURN_DONE);

    cycles(400, MODE_NF, false, true);
    cycle(MODE_NE, true, true);
    cycles(100, MODE_NE, true, true);
    CHECK(f_move_calls == 1);           /* latched */
}

static void test_focus_return_needs_stored_position(void)
{
    printf("  focus return with no stored position -> skipped, loud\n");
    reboot();
    f_stored_valid = false;
    fly_to_nf();
    cycles(400, MODE_NF, false, true);
    CHECK(f_move_calls == 0);
    CHECK(mode_executor_focus_return_state() == FOCUS_RETURN_SKIPPED);
    CHECK(error_is_set(ERR_BIT_CONFIG_LOAD));
}

static void test_focus_return_needs_known_position(void)
{
    printf("  focus return with the stage position unknown -> skipped\n");
    reboot();
    f_position_known = false;
    fly_to_nf();
    cycles(400, MODE_NF, false, true);
    CHECK(f_move_calls == 0);
    CHECK(mode_executor_focus_return_state() == FOCUS_RETURN_SKIPPED);
}

int main(void)
{
    printf("mode_executor host tests\n");
    test_soe_low_never_moves();
    test_single_edge_one_dispense();
    test_toggling_soe_still_one();
    test_edge_in_ng_no_motion();
    test_reboot_after_soe_does_not_reinject();
    test_failed_start_is_not_retried();
    test_leaving_ne_mid_train_aborts();
    test_sensor_frame_has_flags();
    test_focus_return_timing_and_latch();
    test_focus_return_needs_stored_position();
    test_focus_return_needs_known_position();

    printf("%d checks, %d failed\n", checks, failures);
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
