#include "ground_console.h"
#include "focus.h"
#include "gpio_driver.h"
#include "sensors.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

static const char *TAG = "console";

#define LINE_MAX_LEN     32
#define QUEUE_DEPTH      4
#define READ_TIMEOUT_MS  50
#define TASK_STACK       3072
#define TASK_PRIO        1

typedef struct { char text[LINE_MAX_LEN]; } line_t;

static QueueHandle_t  lines;
static volatile bool  locked;          /* set once, by the main loop */
static bool           report_pending;  /* print state when the move ends */
static uint8_t        report_settle;
static bool           leds_touched;    /* the console set an LED duty */

/* ---- the gate -------------------------------------------------------------- */

static bool console_permitted(software_mode_t mode, bool flight_confirmed)
{
    if (flight_confirmed)                       return false;  /* never after LO */
    if (mode != MODE_SU && mode != MODE_NG)     return false;  /* ground modes only */
    if (!usb_serial_jtag_is_connected())        return false;  /* no PC attached */
    return true;
}

/* ---- the reader task --------------------------------------------------------- *
 * Touches nothing but the USB driver and the queue. Exits for good once
 * the lockout is latched, so in flight none of this runs at all. */

static void reader_task(void *arg)
{
    (void)arg;
    line_t  line;
    size_t  len = 0;

    while (!locked) {
        uint8_t c;
        if (usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(READ_TIMEOUT_MS)) != 1) {
            continue;
        }

        if (c == '\r' || c == '\n') {
            if (len > 0) {
                line.text[len] = '\0';
                printf("\n");
                (void)xQueueSend(lines, &line, 0);   /* full: dropped */
                len = 0;
            }
        } else if (c == 0x08 || c == 0x7F) {          /* backspace */
            if (len > 0) {
                len--;
                printf("\b \b");
                fflush(stdout);
            }
        } else if (isprint(c) && len < LINE_MAX_LEN - 1) {
            line.text[len++] = (char)c;
            putchar(c);                               /* the monitor has no local echo */
            fflush(stdout);
        }
    }

    vTaskDelete(NULL);
}

/* ---- output -------------------------------------------------------------------- */

static const char *mode_name(software_mode_t m)
{
    switch (m) {
    case MODE_SU: return "SU";
    case MODE_T:  return "T";
    case MODE_NG: return "NG";
    case MODE_NF: return "NF";
    case MODE_NE: return "NE";
    default:      return "?";
    }
}

static void print_led(const char *name, led_id_t led)
{
    if (gpio_driver_led_assigned(led)) {
        printf("%s %u%%", name, (unsigned)gpio_driver_led_get(led));
    } else {
        printf("%s n/a", name);
    }
}

static void print_state(software_mode_t mode)
{
    sensor_snapshot_t s;
    sensors_get(&s);

    printf("focus %ld%s", (long)focus_position(),
           focus_position_known() ? "" : " (ZERO UNKNOWN: f0)");
    if (focus_stored_valid()) {
        printf(" | stored %ld (%+ld)", (long)focus_stored(),
               (long)(focus_position() - focus_stored()));
    } else {
        printf(" | stored NONE (fs)");
    }
    printf("%s | pot ", focus_busy() ? " | MOVING" : "");
    if (s.valid & SENSOR_VALID_POT) printf("%u", (unsigned)s.pot_raw);
    else                            printf("n/a");
    printf(" | ");
    print_led("BF", LED_BRIGHTFIELD);
    printf(" ");
    print_led("FL", LED_FLUORESCENCE);
    printf(" | mode %s, console %s\n", mode_name(mode),
           locked ? "LOCKED" : "enabled");
}

static void print_help(void)
{
    printf("?  help  f+ f- (%d)  F+ F- (%d)  f0 zero  fs store  fg go stored  "
           "fz go lowest  b <0-100>  l <0-100>  off\n",
           FOCUS_FINE_STEPS, FOCUS_COARSE_STEPS);
}

/* ---- commands ------------------------------------------------------------------- */

/* Parses "<0-100>" after a one-letter command. */
static bool parse_pct(const char *arg, uint8_t *out)
{
    while (*arg == ' ') arg++;
    if (*arg == '\0') return false;
    char *end = NULL;
    const long v = strtol(arg, &end, 10);
    while (end && *end == ' ') end++;
    if (end == NULL || *end != '\0' || v < 0 || v > 100) return false;
    *out = (uint8_t)v;
    return true;
}

static void report_move(esp_err_t err)
{
    if (err == ESP_OK) {
        report_pending = true;      /* the state line comes when it stops */
        report_settle  = 0;
    } else {
        printf("refused: %s\n", esp_err_to_name(err));
    }
}

static void set_led(led_id_t led, const char *arg)
{
    uint8_t pct = 0;
    if (!parse_pct(arg, &pct)) {
        printf("usage: %c <0-100>\n", led == LED_BRIGHTFIELD ? 'b' : 'l');
        return;
    }
    const esp_err_t err = gpio_driver_led_set(led, pct);
    if (err == ESP_ERR_NOT_SUPPORTED) {
        printf("LED channel not identified: set LED_*_CHANNEL in board_pins.h "
               "(IMPLEMENTATION_PLAN.md 3.4)\n");
        return;
    }
    if (err != ESP_OK) {
        printf("refused: %s\n", esp_err_to_name(err));
        return;
    }
    leds_touched = true;
}

static void execute(const char *cmd, software_mode_t mode)
{
    bool show_state = true;

    if (strcmp(cmd, "?") == 0) {
        /* state only */
    } else if (strcmp(cmd, "help") == 0) {
        print_help();
        show_state = false;
    } else if (strcmp(cmd, "f+") == 0) {
        report_move(focus_move_by(+FOCUS_FINE_STEPS));
    } else if (strcmp(cmd, "f-") == 0) {
        report_move(focus_move_by(-FOCUS_FINE_STEPS));
    } else if (strcmp(cmd, "F+") == 0) {
        report_move(focus_move_by(+FOCUS_COARSE_STEPS));
    } else if (strcmp(cmd, "F-") == 0) {
        report_move(focus_move_by(-FOCUS_COARSE_STEPS));
    } else if (strcmp(cmd, "f0") == 0) {
        const esp_err_t err = focus_set_zero();
        if (err != ESP_OK) printf("refused: %s\n", esp_err_to_name(err));
        else if (focus_stored_valid())
            printf("zeroed. The stored focus position is unchanged and is "
                   "now measured from this zero: re-store it if needed.\n");
    } else if (strcmp(cmd, "fs") == 0) {
        if (!focus_position_known()) {
            printf("refused: stage position unknown, zero it first with f0\n");
        } else if (focus_busy()) {
            printf("refused: still moving\n");
        } else {
            const esp_err_t err = focus_store_position(focus_position());
            if (err != ESP_OK) printf("STORE FAILED: %s\n", esp_err_to_name(err));
        }
    } else if (strcmp(cmd, "fg") == 0) {
        if (!focus_stored_valid()) printf("refused: nothing stored (fs)\n");
        else report_move(focus_move_to(focus_stored()));
    } else if (strcmp(cmd, "fz") == 0) {
        if (!focus_position_known()) printf("refused: stage position unknown (f0)\n");
        else report_move(focus_move_to(0));
    } else if (cmd[0] == 'b' && (cmd[1] == ' ' || cmd[1] == '\0')) {
        set_led(LED_BRIGHTFIELD, &cmd[1]);
    } else if (cmd[0] == 'l' && (cmd[1] == ' ' || cmd[1] == '\0')) {
        set_led(LED_FLUORESCENCE, &cmd[1]);
    } else if (strcmp(cmd, "off") == 0) {
        (void)gpio_driver_led_set(LED_BRIGHTFIELD, 0);
        (void)gpio_driver_led_set(LED_FLUORESCENCE, 0);
        focus_stop();
    } else {
        printf("unknown command '%s'\n", cmd);
        print_help();
        show_state = false;
    }

    /* A move answers when it has finished, so the pot reading reflects
       where the mechanism ended up, not where it started. */
    if (show_state && !report_pending) print_state(mode);
}

/* ---- lockout -------------------------------------------------------------------- */

static void lockout(void)
{
    locked = true;              /* the reader task exits within 50 ms */
    focus_stop();               /* a ground jog must not run into launch */
    if (leds_touched) {
        (void)gpio_driver_led_set(LED_BRIGHTFIELD, 0);
        (void)gpio_driver_led_set(LED_FLUORESCENCE, 0);
    }
    report_pending = false;
    if (lines) xQueueReset(lines);
    ESP_LOGW(TAG, "flight confirmed: ground console locked until reboot");
}

/* ---- public ---------------------------------------------------------------------- */

void ground_console_init(void)
{
    /* With the driver installed, console output goes through a ring
       buffer and is dropped while no host is reading (IDF 5.5
       usb_serial_jtag_vfs.c checks usb_serial_jtag_is_connected() on
       every write), so logging cannot stall the control loop in flight. */
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB Serial/JTAG driver: %s -- console disabled",
                 esp_err_to_name(err));
        return;
    }
    usb_serial_jtag_vfs_use_driver();

    lines = xQueueCreate(QUEUE_DEPTH, sizeof(line_t));
    if (lines == NULL ||
        xTaskCreate(reader_task, "gconsole", TASK_STACK, NULL, TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no memory for the console task -- console disabled");
        return;
    }
    ESP_LOGI(TAG, "ground console ready: type 'help'");
}

void ground_console_service(software_mode_t mode, bool flight_confirmed)
{
    if (locked) return;
    if (flight_confirmed) {
        lockout();
        return;
    }
    if (lines == NULL) return;

    line_t line;
    if (xQueueReceive(lines, &line, 0) == pdTRUE) {
        if (console_permitted(mode, flight_confirmed)) {
            execute(line.text, mode);
        } else {
            printf("console refused in mode %s\n", mode_name(mode));
        }
    }

    /* Wait two cycles after the move ends so the snapshot's pot reading
       was taken with the stage at rest. */
    if (report_pending && !focus_busy() && ++report_settle >= 2) {
        report_pending = false;
        print_state(mode);
    }
}
