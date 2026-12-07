#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "protocol.h"
#include "error_manager.h"
#include "mode_manager.h"
#include "state_machine.h"
#include "sensors.h"
#include "calibration.h"
#include "health_monitor.h"
#include "temperature_control.h"
#include "telemetry.h"
#include "watchdog.h"
#include "mode_executor.h"
#include "focus.h"
#include "ground_console.h"

#include "nvs_flash.h"
#include "crc16.h"
#include "spi_interface.h"
#include "spi_pi_link.h"
#include "rs422_interface.h"
#include "uart_tcu.h"
#include "gpio_driver.h"

static const char *TAG = "stard";

/* Control-loop period. Everything else is derived from it:
     rs422 debounce  = 5 cycles  = 50 ms
     sensor read     = every cycle (10 Hz, matches the Pi link)
     telemetry       = self-limited to 1 Hz inside telemetry_task()  */
#define LOOP_PERIOD_MS  (SPI_TRANSACTION_PERIOD_MS)

_Static_assert(LOOP_PERIOD_MS <= SPI_TRANSACTION_PERIOD_MS,
               "the control loop must run at least as fast as the Pi "
               "clocks, or armed frames go stale before they are read");

static bool post_passed;    /* power-on self test result */

/* Power-on self test. Runs before anything is allowed to move.
   Returns false only for faults that make the firmware itself
   untrustworthy; a dead sensor is reported, not fatal. */
static bool power_on_self_test(void)
{
    bool ok = true;

    /* If this fails, every frame and every telemetry packet is
       mis-checksummed, so nothing downstream can be believed. */
    if (!crc16_self_test()) {
        ESP_LOGE(TAG, "CRC self test FAILED");
        ok = false;
    }

    /* Sensors are reported, not fatal: flying with one dead sensor is
       better than not flying. The first sensors_read() latches the error
       bit of any sensor that does not answer. */
    if (!sensors_init()) {
        ESP_LOGW(TAG, "one or more sensors did not initialise");
    }

    /* One real measurement before judging them: the BME280s need ~47 ms
       for their first sample (bme_driver.c), so wait twice that. Then one
       line per sensor -- a BMP280 fitted in place of a BME280 is named as
       such and refused, and an implausible BME reading is a warning. */
    vTaskDelay(pdMS_TO_TICKS(100));
    sensors_read();
    if (!sensors_post_report()) {
        ESP_LOGW(TAG, "POST: one or more sensors FAILED -- see above");
    }

    /* Per-board calibration: which constants are measured and which are
       still nominal. An uncalibrated board says so at every boot. */
    calibration_report();

    /* The stored focus position is set during integration, possibly days
       before flight. Missing or corrupt, the in-flight return has nowhere
       to go and every image is out of focus -- so it is LOUD (latched
       error bit on the downlink, error on the console), but not fatal:
       blocking the mode machine would also cost the injection.
       focus_init() never moves the motor. */
    if (focus_init() != ESP_OK) {
        error_raise(ERR_BIT_CONFIG_LOAD);
        ESP_LOGE(TAG, "POST: focus position NOT AVAILABLE -- see above");
    }

    return ok;
}

/* NVS holds the stored focus position. The partition survives a normal
   reflash (idf.py flash); idf.py erase-flash destroys it. */
static void nvs_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* Unreadable as it stands. Erasing loses the focus position,
           which the POST then reports; not erasing would lose it too. */
        ESP_LOGE(TAG, "NVS unusable (%s): ERASING -- the stored focus "
                      "position is lost", esp_err_to_name(err));
        (void)nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
    }
}

void app_main(void)
{
    /* ---- order matters from here down ------------------------------- */

    /* 1. Error manager first: it reads the reset reason, which must be
          read before anything else can obscure why we rebooted. */
    error_manager_init();

    /* 2. Outputs to a safe state before any bus is touched. Heaters off,
          motors disabled. If the firmware dies after this line, it dies
          with the hardware safe. */
    gpio_driver_init();

    /* 3. Watchdog early, so a hang during the remaining init is caught
          rather than leaving the experiment wedged on the pad. */
    watchdog_init();
    watchdog_register_task();

    /* 4. Buses before the devices that sit on them. */
    if (spi_interface_init() != ESP_OK) {
        ESP_LOGE(TAG, "sensor SPI bus failed to initialise");
    }
    rs422_init();
    if (uart_tcu_init() != ESP_OK) {
        ESP_LOGE(TAG, "RS-422 link failed to initialise");
    }
    if (spi_pi_link_init() != ESP_OK) {
        ESP_LOGE(TAG, "Pi SPI link failed to initialise");
    }

    /* 5. Devices and the modules that judge them. NVS before the POST:
          the focus position is part of what it checks. */
    nvs_init();
    post_passed = power_on_self_test();
    health_monitor_init();
    temperature_control_init();
    mode_executor_init();
    telemetry_init();

    /* Ground-only, and inert once flight is confirmed. Started after the
       focus module it drives. */
    ground_console_init();

    /* 6. Only now is a mode meaningful. */
    software_mode_set(MODE_SU);

    ESP_LOGI(TAG, "init complete, POST %s", post_passed ? "passed" : "FAILED");

    mode_inputs_t inputs = {0};
    inputs.startup_complete = post_passed;
    inputs.tests_passed     = false;

    for (;;) {
        /* --- inputs --------------------------------------------------- */
        sensors_read();
        uart_tcu_poll();
        spi_pi_link_service();

        /* mode_inputs_collect samples the discretes and leaves
           startup_complete and tests_passed as we set them. */
        mode_inputs_collect(&inputs);

        /* MODE_T latches its verdict in mode_executor; state_machine
           needs it to leave MODE_T and go back to NG. */
        inputs.tests_passed = mode_executor_tests_complete()
                           && mode_executor_tests_passed();

        /* --- decide --------------------------------------------------- */
        const software_mode_t current = software_mode_get();
        const software_mode_t next    = mode_next(current, &inputs);
        if (next != current) {
            software_mode_set(next);
            ESP_LOGI(TAG, "mode %d -> %d", (int)current, (int)next);
        }

        /* --- act ------------------------------------------------------ */
        sensor_snapshot_t snap;
        sensors_get(&snap);

        health_monitor_update(&snap, inputs.flight_confirmed);

        temperature_control_update(snap.pt100_temp,
                                   (snap.valid & SENSOR_VALID_PT100) != 0u);

        /* Ground HEAT override, if one arrived this cycle. */
        bool heat_on = false;
        uint32_t heat_secs = 0;
        if (uart_tcu_take_heat_request(&heat_on, &heat_secs)) {
            (void)temperature_control_override(heat_on, heat_secs);
        }

        /* What the mode actually DOES. SODS is read here rather than
           through mode_inputs_t: it gates data storage and video, and
           never changes the mode. */
        mode_executor_run(next,
                          rs422_SODS_get(),
                          inputs.soe,
                          inputs.flight_confirmed);

        /* Ground console: executes at most one typed command, and only
           in SU/NG before flight. Latches itself off at flight. */
        ground_console_service(next, inputs.flight_confirmed);

        /* Saves the focus position after a move, outside the step timer
           and never while the pump runs. */
        focus_service();

        /* --- outputs -------------------------------------------------- */
        camera_status_t  cam  = CAM_UNKNOWN;
        uint8_t          ssd  = SSD_VALUE_UNKNOWN;
        bool             prelo = false;
        command_result_t res  = RESULT_NONE;
        if (spi_pi_link_take_status(&cam, &ssd, &prelo, &res)) {
            error_update_pi_status(cam, ssd, prelo);
            telemetry_set_camera_status(cam);
            telemetry_set_ssd_free_gb(ssd);
        }
        telemetry_set_injection_state((uint8_t)mode_executor_injection_state());
        telemetry_task();

        /* --- housekeeping --------------------------------------------- */
        watchdog_feed();
        vTaskDelay(pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}