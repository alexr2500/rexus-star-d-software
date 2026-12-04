#include "gpio_driver.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"       /* esp_rom_delay_us */
#include "esp_timer.h"
#include "driver/ledc.h"
#include <stddef.h>

#define PUMP_PULSE_WIDTH_US 3   /* TMC2209 needs >=100 ns; 3 us is generous
                                   and still far below any step interval. */

/* ---- MOSFET channels -------------------------------------------------- *
 * Index 0..3 is channel 1..4 in board_pins.h. Which of them are LEDs is
 * decided once, at compile time, by LED_*_CHANNEL; the rest are heaters. */
#define MOSFET_CHANNELS 4

static const gpio_num_t MOSFET_PIN[MOSFET_CHANNELS] = {
    PIN_MOSFET_CH1, PIN_MOSFET_CH2, PIN_MOSFET_CH3, PIN_MOSFET_CH4,
};

static gpio_num_t heater_pin[MOSFET_CHANNELS];
static uint8_t    heater_count;

static bool channel_is_led(int ch /* 1-based */)
{
    return ch == LED_BRIGHTFIELD_CHANNEL || ch == LED_FLUORESCENCE_CHANNEL;
}

/* LEDs on their own LEDC timer: the pump owns timer 0 / channel 0 and
   retunes its frequency for every train. 5 kHz and 10-bit, as on
   esp32_pwm_bench, so duties found on the bench carry over unchanged. */
#define LED_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LED_LEDC_TIMER      LEDC_TIMER_1
#define LED_LEDC_FREQ_HZ    5000u
#define LED_LEDC_RES        LEDC_TIMER_10_BIT
#define LED_LEDC_DUTY_MAX   1023u

static const int LED_CHANNEL_NUM[2] = {
    [LED_BRIGHTFIELD]  = LED_BRIGHTFIELD_CHANNEL,
    [LED_FLUORESCENCE] = LED_FLUORESCENCE_CHANNEL,
};
static const ledc_channel_t LED_LEDC_CH[2] = {
    [LED_BRIGHTFIELD]  = LEDC_CHANNEL_1,
    [LED_FLUORESCENCE] = LEDC_CHANNEL_2,
};
static uint8_t led_duty_pct[2];

static bool    heaters_on = false;
static uint8_t stage_phase = 0;

/* Half-step sequence. One bit per coil, LSB = coil A.
   Single coils and pairs alternate, which is what makes it "half": the
   rotor settles between two full-step positions on the even entries. */
static const uint8_t STAGE_SEQ[8] = {
    0x1,  /* A        */
    0x3,  /* A + B    */
    0x2,  /*     B    */
    0x6,  /*     B + C*/
    0x4,  /*         C*/
    0xC,  /*         C + D */
    0x8,  /*             D */
    0x9,  /* A +         D */
};

static void stage_write(uint8_t mask)
{
    gpio_set_level(PIN_FOCUS_COIL_A, (mask >> 0) & 1u);
    gpio_set_level(PIN_FOCUS_COIL_B, (mask >> 1) & 1u);
    gpio_set_level(PIN_FOCUS_COIL_C, (mask >> 2) & 1u);
    gpio_set_level(PIN_FOCUS_COIL_D, (mask >> 3) & 1u);
}

static void leds_init(void)
{
    if (LED_BRIGHTFIELD_CHANNEL == 0 && LED_FLUORESCENCE_CHANNEL == 0) return;

    const ledc_timer_config_t tcfg = {
        .speed_mode      = LED_LEDC_MODE,
        .duty_resolution = LED_LEDC_RES,
        .timer_num       = LED_LEDC_TIMER,
        .freq_hz         = LED_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    (void)ledc_timer_config(&tcfg);

    for (int led = 0; led < 2; led++) {
        const int ch = LED_CHANNEL_NUM[led];
        if (ch == 0) continue;
        /* Duty 0 from the first edge: the LED never flashes at boot. */
        const ledc_channel_config_t ccfg = {
            .gpio_num   = MOSFET_PIN[ch - 1],
            .speed_mode = LED_LEDC_MODE,
            .channel    = LED_LEDC_CH[led],
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = LED_LEDC_TIMER,
            .duty       = 0,
            .hpoint     = 0,
        };
        (void)ledc_channel_config(&ccfg);
        led_duty_pct[led] = 0;
    }
}

void gpio_driver_init(void)
{
    /* Split the four MOSFET channels into heaters and LEDs. */
    heater_count = 0;
    uint64_t out_mask = 0;
    for (int ch = 1; ch <= MOSFET_CHANNELS; ch++) {
        if (channel_is_led(ch)) continue;
        heater_pin[heater_count++] = MOSFET_PIN[ch - 1];
        out_mask |= 1ULL << MOSFET_PIN[ch - 1];
    }

    out_mask |= (1ULL << PIN_STEP_M1)      | (1ULL << PIN_DIR_M1)
              | (1ULL << PIN_EN_STEPPERS)
              | (1ULL << PIN_FOCUS_COIL_A) | (1ULL << PIN_FOCUS_COIL_B)
              | (1ULL << PIN_FOCUS_COIL_C) | (1ULL << PIN_FOCUS_COIL_D);

    gpio_config_t cfg = {
        .pin_bit_mask = out_mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);

    /* Safe state first, before anything else can run. Order matters: the
       heaters go off before the motors get power, not after. */
    gpio_driver_heaters_set(false);
    leds_init();
    gpio_driver_stage_release();
    gpio_set_level(PIN_STEP_M1, 0);
    gpio_set_level(PIN_DIR_M1,  0);
    gpio_driver_pump_enable(false);
}

/* ---------------------------------------------------------------- heaters */

void gpio_driver_heaters_set(bool on)
{
    const uint32_t level = on ? HEATER_ACTIVE_LEVEL : !HEATER_ACTIVE_LEVEL;
    for (uint8_t i = 0; i < heater_count; i++) {
        gpio_set_level(heater_pin[i], level);
    }
    heaters_on = on;
}

bool gpio_driver_heaters_get(void) { return heaters_on; }

uint8_t gpio_driver_heater_count(void) { return heater_count; }

/* ------------------------------------------------------------------- LEDs */

bool gpio_driver_led_assigned(led_id_t led)
{
    return (unsigned)led < 2u && LED_CHANNEL_NUM[led] != 0;
}

esp_err_t gpio_driver_led_set(led_id_t led, uint8_t duty_pct)
{
    if (!gpio_driver_led_assigned(led)) return ESP_ERR_NOT_SUPPORTED;
    if (duty_pct > 100u) duty_pct = 100u;

    const uint32_t duty = ((uint32_t)duty_pct * LED_LEDC_DUTY_MAX + 50u) / 100u;
    esp_err_t err = ledc_set_duty(LED_LEDC_MODE, LED_LEDC_CH[led], duty);
    if (err == ESP_OK) err = ledc_update_duty(LED_LEDC_MODE, LED_LEDC_CH[led]);
    if (err == ESP_OK) led_duty_pct[led] = duty_pct;
    return err;
}

uint8_t gpio_driver_led_get(led_id_t led)
{
    return gpio_driver_led_assigned(led) ? led_duty_pct[led] : 0u;
}

/* ------------------------------------------------------------ syringe pump */

void gpio_driver_pump_enable(bool enable)
{
    gpio_set_level(PIN_EN_STEPPERS, enable ? STEPPER_ENABLE_LEVEL
                                           : !STEPPER_ENABLE_LEVEL);
}

void gpio_driver_pump_direction(bool forward)
{
    gpio_set_level(PIN_DIR_M1, forward ? 1 : 0);
}

void gpio_driver_pump_pulse(void)
{
    gpio_set_level(PIN_STEP_M1, 1);
    esp_rom_delay_us(PUMP_PULSE_WIDTH_US);
    gpio_set_level(PIN_STEP_M1, 0);
}

/* ---------------------------------------------- pump hardware pulse train */

/* LEDC generates a square wave on the STEP pin. Duty is fixed at 50%,
   which gives the TMC2209 a far wider pulse than its 100 ns minimum at
   any rate we use. 4-bit resolution is plenty for a 50% duty and keeps
   the maximum achievable frequency high. */
#define PUMP_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define PUMP_LEDC_TIMER      LEDC_TIMER_0
#define PUMP_LEDC_CHANNEL    LEDC_CHANNEL_0
#define PUMP_LEDC_RES_BITS   LEDC_TIMER_4_BIT
#define PUMP_LEDC_DUTY_HALF  8u            /* 8/16 = 50% at 4-bit */

static esp_timer_handle_t pump_stop_timer;
static volatile bool      pump_running;
static uint32_t           pump_target_pulses;
static uint32_t           pump_rate_hz;
static int64_t            pump_started_us;

static void pump_stop_now(void)
{
    /* Idle level 0: STEP rests low between trains, which is what the
       driver expects. */
    (void)ledc_stop(PUMP_LEDC_MODE, PUMP_LEDC_CHANNEL, 0);
    pump_running = false;
}

static void pump_timer_cb(void *arg)
{
    (void)arg;
    pump_stop_now();
}

esp_err_t gpio_driver_pump_run(uint32_t pulses, uint32_t pulses_per_s)
{
    if (pulses == 0u || pulses_per_s == 0u) return ESP_ERR_INVALID_ARG;
    if (pump_running)                       return ESP_ERR_INVALID_STATE;

    ledc_timer_config_t tcfg = {
        .speed_mode      = PUMP_LEDC_MODE,
        .duty_resolution = PUMP_LEDC_RES_BITS,
        .timer_num       = PUMP_LEDC_TIMER,
        .freq_hz         = pulses_per_s,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&tcfg);
    if (err != ESP_OK) return err;

    ledc_channel_config_t ccfg = {
        .gpio_num   = PIN_STEP_M1,
        .speed_mode = PUMP_LEDC_MODE,
        .channel    = PUMP_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = PUMP_LEDC_TIMER,
        .duty       = PUMP_LEDC_DUTY_HALF,
        .hpoint     = 0,
    };
    err = ledc_channel_config(&ccfg);
    if (err != ESP_OK) return err;

    if (pump_stop_timer == NULL) {
        const esp_timer_create_args_t targs = {
            .callback = pump_timer_cb,
            .arg      = NULL,
            .name     = "pump_stop",
        };
        err = esp_timer_create(&targs, &pump_stop_timer);
        if (err != ESP_OK) { pump_stop_now(); return err; }
    }

    /* Duration for exactly `pulses` cycles. Rounded up by half a period
       so the last pulse completes rather than being cut in half. */
    const uint64_t us = ((uint64_t)pulses * 1000000ULL) / pulses_per_s
                      + (500000ULL / pulses_per_s);

    pump_target_pulses = pulses;
    pump_rate_hz       = pulses_per_s;
    pump_started_us    = esp_timer_get_time();
    pump_running       = true;

    err = esp_timer_start_once(pump_stop_timer, us);
    if (err != ESP_OK) { pump_stop_now(); return err; }

    return ESP_OK;
}

bool gpio_driver_pump_busy(void) { return pump_running; }

void gpio_driver_pump_abort(void)
{
    if (pump_stop_timer != NULL) (void)esp_timer_stop(pump_stop_timer);
    pump_stop_now();
}

uint32_t gpio_driver_pump_pulses_done(void)
{
    if (pump_rate_hz == 0u) return 0u;

    const int64_t elapsed_us = esp_timer_get_time() - pump_started_us;
    if (elapsed_us <= 0) return 0u;

    const uint64_t done = ((uint64_t)elapsed_us * pump_rate_hz) / 1000000ULL;
    return (done > pump_target_pulses) ? pump_target_pulses : (uint32_t)done;
}

/* ---------------------------------------------------------- focus Z-axis */

void gpio_driver_stage_step(int8_t dir)
{
    if (dir > 0)      stage_phase = (uint8_t)((stage_phase + 1u) & 7u);
    else if (dir < 0) stage_phase = (uint8_t)((stage_phase + 7u) & 7u);
    else              return;                  /* dir == 0: do nothing */

    stage_write(STAGE_SEQ[stage_phase]);
}

void gpio_driver_stage_release(void)
{
    stage_write(0x0);
    /* stage_phase is kept: the next step continues the sequence from
       where it stopped, which avoids a jolt on restart. */
}

uint8_t gpio_driver_stage_phase(void) { return stage_phase; }