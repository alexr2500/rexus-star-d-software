/* Host tests for components/links/rs422_interface.c: LO latches, SOE and
 * SODS do not (IMPLEMENTATION_PLAN_2.md section 4.3).
 *
 * Compiles the REAL rs422_interface.c against a fake GPIO layer and
 * samples it cycle by cycle, as mode_inputs_collect() does. Run from
 * esp32_flight_software/ with any host gcc (e.g. msys2 ucrt64):
 *
 *   sh test/host/run.sh
 */
#include <stdio.h>
#include <string.h>

#include "rs422_interface.h"
#include "board_pins.h"
#include "driver/gpio.h"

/* ======================================================================
 * fake GPIO: one electrical level per pin. The flags are active LOW
 * (REXUS_FLAG_ACTIVE_LEVEL), so "released" is a high pin.
 * ====================================================================== */

static int level[GPIO_NUM_MAX];

esp_err_t gpio_config(const gpio_config_t *cfg) { (void)cfg; return ESP_OK; }
int gpio_get_level(gpio_num_t pin) { return level[pin]; }

static void set_asserted(gpio_num_t pin, int asserted)
{
    level[pin] = asserted ? REXUS_FLAG_ACTIVE_LEVEL : !REXUS_FLAG_ACTIVE_LEVEL;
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

/* Comfortably longer than the debounce filter, so a held level is
   accepted; the tests do not depend on its exact length. */
#define HOLD_CYCLES 20

static void reboot_all_released(void)
{
    set_asserted(PIN_LO_IN,   0);
    set_asserted(PIN_SOE_IN,  0);
    set_asserted(PIN_SODS_IN, 0);
    rs422_init();
}

static void run(int cycles)
{
    for (int i = 0; i < cycles; i++) rs422_sample();
}

/* ====================================================================== */

static void test_lo_pulse_latches(void)
{
    printf("  LO pulsed and released -> rs422_LO_get() stays true\n");
    reboot_all_released();
    CHECK(!rs422_LO_get());

    set_asserted(PIN_LO_IN, 1);
    run(HOLD_CYCLES);
    CHECK(rs422_LO_get());

    set_asserted(PIN_LO_IN, 0);           /* the wire drops: a glitch */
    run(HOLD_CYCLES * 10);
    CHECK(rs422_LO_get());
}

static void test_lo_glitch_still_filtered(void)
{
    printf("  a one-cycle LO spike does not latch (debounce still applies)\n");
    reboot_all_released();
    set_asserted(PIN_LO_IN, 1);
    run(1);
    set_asserted(PIN_LO_IN, 0);
    run(HOLD_CYCLES);
    CHECK(!rs422_LO_get());
}

static void test_soe_and_sods_follow_their_inputs(void)
{
    printf("  SOE and SODS follow their inputs up and down, LO latched or not\n");
    reboot_all_released();

    /* Latch LO first, so the test also shows the latch does not leak. */
    set_asserted(PIN_LO_IN, 1);
    run(HOLD_CYCLES);
    set_asserted(PIN_LO_IN, 0);

    for (int round = 0; round < 3; round++) {
        set_asserted(PIN_SOE_IN, 1);
        set_asserted(PIN_SODS_IN, 1);
        run(HOLD_CYCLES);
        CHECK(rs422_SOE_get());
        CHECK(rs422_SODS_get());

        set_asserted(PIN_SOE_IN, 0);
        set_asserted(PIN_SODS_IN, 0);
        run(HOLD_CYCLES);
        CHECK(!rs422_SOE_get());
        CHECK(!rs422_SODS_get());
    }
    CHECK(rs422_LO_get());
}

static void test_reboot_clears_the_latch(void)
{
    printf("  reboot with LO released -> latch cleared\n");
    reboot_all_released();
    set_asserted(PIN_LO_IN, 1);
    run(HOLD_CYCLES);
    set_asserted(PIN_LO_IN, 0);
    run(HOLD_CYCLES);
    CHECK(rs422_LO_get());

    rs422_init();                          /* pins all released */
    CHECK(!rs422_LO_get());
}

static void test_reboot_in_flight_comes_back_latched(void)
{
    printf("  reboot with LO held (in flight) -> latched immediately\n");
    set_asserted(PIN_LO_IN,   1);
    set_asserted(PIN_SOE_IN,  0);
    set_asserted(PIN_SODS_IN, 1);
    rs422_init();
    CHECK(rs422_LO_get());
    set_asserted(PIN_LO_IN, 0);
    run(HOLD_CYCLES);
    CHECK(rs422_LO_get());
}

int main(void)
{
    printf("rs422_interface host tests\n");
    test_lo_pulse_latches();
    test_lo_glitch_still_filtered();
    test_soe_and_sods_follow_their_inputs();
    test_reboot_clears_the_latch();
    test_reboot_in_flight_comes_back_latched();
    printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
