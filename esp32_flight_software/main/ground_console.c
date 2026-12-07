#include "ground_console.h"
#include "focus.h"
#include "syringe.h"
#include "sensors.h"
#include "calibration.h"
#include "pt100_driver.h"
#include "bme_driver.h"
#include "imu_driver.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

/* See ground_console.h for what the bench is and the keys it takes. */

static const char *TAG = "console";

#define LINE_MAX_LEN       32
#define MSG_LEN            100
#define QUEUE_DEPTH        32
#define READ_TIMEOUT_MS    50
#define TASK_STACK         3072
#define TASK_PRIO          1
#define TX_BUFFER_BYTES    2048       /* one whole sensors screen: a redraw
                                         never waits on the USB link */
#define CONFIRM_WINDOW_US  (3LL * 1000 * 1000)
#define SENSOR_REFRESH_US  (1000LL * 1000)
#define GYRO_MEAS_US       (60LL * 1000 * 1000)   /* plan 3.2: 60 s still */
#define ACCEL_MEAS_US      (10LL * 1000 * 1000)   /* plan 3.2: 10 s per face */

/* Bench judgements. Display only: nothing in the firmware acts on them. */
#define TEMP_SPREAD_OK_C   1.0f    /* plan 5.4: the three channels agree within
                                      ~1 C at rest (each BME is +-0.5 C) */
#define ACCEL_MAG_TOL_G    0.10f   /* |a| at rest. Coarse on purpose: it is
                                      there to catch a wrong full scale (|a|
                                      would read 0.25 g, 0.125 g, 2 g ...),
                                      and must not flag an uncalibrated
                                      zero-g offset */
#define FACE_MIN_G         0.80f   /* 'a': resting on a face means one axis */
#define FACE_MAX_OTHER_G   0.30f   /*      reads >= 0.8 g, the others <= 0.3 g */
#define SCALE_ERR_FLAG     0.02f   /* plan 3.2: a scale trim is worth adding
                                      only above 2 % */

static const char RULE[] =
    "-----------------------------------------------------------------------";

/* ======================================================================
 * State. Everything below is touched by the main loop only, except the
 * queue and `locked`.
 * ====================================================================== */

typedef enum { SCREEN_MAIN, SCREEN_MOTORS, SCREEN_SENSORS } screen_t;
typedef enum { DRAW_APPEND, DRAW_CLEAR, DRAW_IN_PLACE } draw_t;

typedef enum { EV_CHAR = 0, EV_UP, EV_DOWN, EV_RIGHT, EV_LEFT,
               EV_ENTER, EV_BACKSPACE } ev_kind_t;
typedef struct { uint8_t kind; char c; } event_t;

static QueueHandle_t   events;
static volatile bool   locked;            /* set once, by the main loop */

static screen_t        screen = SCREEN_MAIN;
static software_mode_t cur_mode = MODE_SU;
static bool            logs_on;
static bool            show_help;
static bool            redraw_due;
static bool            clear_next;
static char            message[MSG_LEN];
static char            input[LINE_MAX_LEN];  /* typed command, motors screen */
static size_t          input_len;
static char            confirm_key;          /* '0' or 's' awaiting its second press */
static int64_t         confirm_deadline_us;
static bool            motion_pending;       /* a focus move to report when done */
static uint8_t         motion_settle;
static uint8_t         tick;
static int64_t         next_refresh_us;
static bool            paused;               /* sensors: frozen to copy results */

/* ---- IMU measurements (sensors screen) ---------------------------------- */

typedef enum { MEAS_NONE, MEAS_GYRO, MEAS_ACCEL } meas_kind_t;

static struct {
    meas_kind_t kind;
    int64_t     start_us, end_us;
    uint32_t    n;
    int64_t     sum[3];
    int32_t     min[3], max[3];
    uint32_t    last_ts;
} meas;

static meas_kind_t result_view;        /* which result block the screen shows */
static uint32_t    gyro_n;
static float       gyro_mean[3];       /* raw counts */
static int32_t     gyro_pp[3];         /* peak-to-peak, raw counts */
static bool        face_done[3][2];    /* [axis][0: reads +1 g, 1: reads -1 g] */
static float       face_mean[3][2];    /* that axis' reading, raw counts */

static const char AXIS[3] = { 'X', 'Y', 'Z' };

/* ======================================================================
 * The gate
 * ====================================================================== */

static bool console_permitted(software_mode_t mode, bool flight_confirmed)
{
    if (flight_confirmed)                       return false;  /* never after LO */
    if (mode != MODE_SU && mode != MODE_NG)     return false;  /* ground modes only */
    if (!usb_serial_jtag_is_connected())        return false;  /* no PC attached */
    return true;
}

/* ======================================================================
 * The reader task: bytes -> key events. Touches nothing but the USB
 * driver and the queue, and exits for good once the lockout is latched.
 *
 * Arrow keys arrive as three bytes, ESC '[' 'A'..'D' (or ESC 'O' 'A'..'D'
 * in application-cursor mode). A line reader would drop the ESC and take
 * "[A" for a command, so escape sequences are parsed here. Sequences with
 * parameters (ESC [ 1 ; 5 A for ctrl+up, ESC [ 3 ~ for Delete, ...) are
 * consumed whole and ignored rather than leaking their bytes as keys.
 * ====================================================================== */

typedef enum { ESC_NONE, ESC_GOT_ESC, ESC_IN_SEQ } esc_state_t;

static void reader_task(void *arg)
{
    (void)arg;
    esc_state_t esc = ESC_NONE;
    bool        params = false;

    while (!locked) {
        uint8_t c;
        if (usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(READ_TIMEOUT_MS)) != 1) {
            continue;
        }

        event_t ev = { .kind = EV_CHAR, .c = 0 };

        if (esc == ESC_GOT_ESC) {
            if (c == '[' || c == 'O') { esc = ESC_IN_SEQ; params = false; }
            else                      { esc = ESC_NONE; }   /* lone ESC: dropped */
            continue;
        }
        if (esc == ESC_IN_SEQ) {
            if (c >= 0x20 && c <= 0x3F) { params = true; continue; }  /* 0-9 ; etc. */
            esc = ESC_NONE;
            if (params) continue;               /* modified keys: ignored */
            switch (c) {
            case 'A': ev.kind = EV_UP;    break;
            case 'B': ev.kind = EV_DOWN;  break;
            case 'C': ev.kind = EV_RIGHT; break;
            case 'D': ev.kind = EV_LEFT;  break;
            default:  continue;                 /* Home, End, F1...: ignored */
            }
        } else if (c == 0x1B) {
            esc = ESC_GOT_ESC;
            continue;
        } else if (c == '\r' || c == '\n') {
            ev.kind = EV_ENTER;
        } else if (c == 0x08 || c == 0x7F) {
            ev.kind = EV_BACKSPACE;
        } else if (c < 0x80 && isprint((int)c)) {
            ev.c = (char)c;
        } else {
            continue;
        }

        (void)xQueueSend(events, &ev, 0);       /* full (key held down): dropped */
    }

    vTaskDelete(NULL);
}

/* ======================================================================
 * Output helpers
 * ====================================================================== */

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

static void set_message(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(message, sizeof message, fmt, ap);
    va_end(ap);
}

/* One screen line: cleared to the end, so a shorter line fully replaces a
   longer one when redrawn in place. */
static void ln(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    fputs("\033[K\n", stdout);
}

static void rule(void) { ln(" %s", RULE); }

static const char *err_text(esp_err_t err)
{
    switch (err) {
    case ESP_ERR_INVALID_STATE: return "busy (a move is running, or the syringe pump)";
    case ESP_ERR_INVALID_ARG:   return "outside the focus travel limit";
    default:                    return esp_err_to_name(err);
    }
}

static void header(const char *title)
{
    const uint32_t t = (uint32_t)(esp_timer_get_time() / 1000000);
    const bool moving = focus_busy() || syringe_busy();
    ln(" STAR-D bench > %-8s  mode %-2s  logs %-3s  t = %02lu:%02lu:%02lu%s",
       title, mode_name(cur_mode), logs_on ? "on" : "off",
       (unsigned long)(t / 3600u), (unsigned long)((t / 60u) % 60u),
       (unsigned long)(t % 60u), moving ? "  MOVING (x stops)" : "");
}

/* ======================================================================
 * Screen 0: main menu
 * ====================================================================== */

static void draw_main(void)
{
    header("main");
    rule();
    ln("   1  motors    focus jog, zero, store, go to; syringe return");
    ln("   2  sensors   live table, gyro zero-rate, accel six-position");
    rule();

    const unsigned n = calibration_nominal_count();
    if (n == 0) ln(" calibration (main/calibration.h): complete");
    else        ln(" calibration (main/calibration.h): %u of %u items NOT measured",
                   n, (unsigned)CALIBRATION_ITEMS);
    char buf[96];
    for (unsigned i = 0; i < CALIBRATION_ITEMS; i++) {
        const bool done = calibration_describe(i, buf, sizeof buf);
        ln("   %c %s", done ? ' ' : '!', buf);
    }
    rule();
    ln(" q main menu   ? help   v logs (off by default)   x stop every move");
    if (show_help) {
        ln(" Driver logs are off so the screens stay readable. v shows them (they");
        ln(" scroll the screen while on) and v again hides them; the log calls are");
        ln(" all still in the code. x stops a focus move or a syringe return from");
        ln(" any screen. The POST report printed at boot is above the first menu.");
    }
    ln(" %s", message);
}

/* ======================================================================
 * Screen 1: motors
 * ====================================================================== */

static void draw_motors(void)
{
    sensor_snapshot_t s;
    sensors_get(&s);

    header("motors");
    rule();
    ln(" FOCUS    28BYJ-48 on J12, positions in half-steps");
    ln("   up / down      fine step   %+4d / %+4d          typed: f+  f-",
       FOCUS_FINE_STEPS, -FOCUS_FINE_STEPS);
    ln("   right / left   coarse step %+4d / %+4d          typed: F+  F-",
       FOCUS_COARSE_STEPS, -FOCUS_COARSE_STEPS);
    ln("   0  declare this position zero   (press twice)  typed: f0");
    ln("   s  store as the focus position  (press twice)  typed: fs");
    ln("   g  go to the stored focus position             typed: fg");
    ln("      go to zero, the launch position             typed: fz");
    ln(" SYRINGE  TMC2209 on J14, potentiometer on J13");
    ln("   p  return to the loaded position, pot-checked bursts%s",
       SYRINGE_CALIBRATED ? "" : "  [pot NOT calibrated]");
    ln("   x  stop every move, focus and syringe          typed: off");
    rule();
    ln(" q main menu   ? help   v logs");
    rule();

    char pot[8], stored[32];
    if (s.valid & SENSOR_VALID_POT) snprintf(pot, sizeof pot, "%u", (unsigned)s.pot_raw);
    else                            snprintf(pot, sizeof pot, "n/a");
    if (focus_stored_valid()) {
        snprintf(stored, sizeof stored, "%ld (%+ld)", (long)focus_stored(),
                 (long)(focus_position() - focus_stored()));
    } else {
        snprintf(stored, sizeof stored, "NONE");
    }
    ln(" focus %ld | zero %s | stored %s | pot %s | %s",
       (long)focus_position(), focus_position_known() ? "known" : "UNKNOWN",
       stored, pot,
       focus_busy() ? "FOCUS MOVING" : syringe_busy() ? "SYRINGE MOVING" : "idle");
    ln(" > %s", input);

    if (show_help) {
        ln(" Arrow keys need a terminal that sends escape sequences; if yours does");
        ln(" not, type the command and Enter. Any key that is not a shortcut starts");
        ln(" a typed command. Focus moves refuse while the syringe pump runs.");
        ln(" 0 redefines the coordinate zero; the stored position keeps its number,");
        ln(" so store it again after re-zeroing. s overwrites the in-flight return");
        ln(" target. p refuses until the pot is calibrated (main/calibration.h).");
    }
    ln(" %s", message);
}

/* ---- motor actions: the existing focus and syringe functions, so the NVS
 *      zero, the travel limit and the pump interlock all apply unchanged ---- */

static void focus_jog(int32_t delta, bool from_arrow)
{
    /* A key held down sends jogs faster than the stage moves. Those are
       dropped silently rather than answered with a screenful of refusals. */
    if (focus_busy()) {
        if (!from_arrow) set_message("refused: still moving");
        return;
    }
    const esp_err_t err = focus_move_by(delta);
    if (err == ESP_OK) {
        motion_pending = true;
        motion_settle  = 0;
        set_message("jog %+ld", (long)delta);
    } else {
        set_message("refused: %s", err_text(err));
    }
}

static void focus_zero(void)
{
    const esp_err_t err = focus_set_zero();
    if (err != ESP_OK)          set_message("refused: %s", err_text(err));
    else if (focus_stored_valid())
        set_message("zeroed. The stored position is unchanged and now measured from "
                    "this zero: store it again if needed");
    else                        set_message("zeroed: this position is 0");
}

static void focus_store(void)
{
    if (!focus_position_known()) { set_message("refused: position unknown, zero it first (0)"); return; }
    if (focus_busy())            { set_message("refused: still moving"); return; }
    const esp_err_t err = focus_store_position(focus_position());
    if (err != ESP_OK) set_message("STORE FAILED: %s", err_text(err));
    else               set_message("stored %ld as the focus position (NVS)", (long)focus_position());
}

static void focus_go(int32_t target, const char *what)
{
    const esp_err_t err = focus_move_to(target);
    if (err == ESP_OK) {
        motion_pending = true;
        motion_settle  = 0;
        set_message("going to %s (%ld)", what, (long)target);
    } else {
        set_message("refused: %s", err_text(err));
    }
}

static void focus_go_stored(void)
{
    if (!focus_stored_valid()) { set_message("refused: nothing stored (s)"); return; }
    focus_go(focus_stored(), "the stored position");
}

static void focus_go_zero(void)
{
    if (!focus_position_known()) { set_message("refused: position unknown, zero it first (0)"); return; }
    focus_go(0, "zero");
}

static void syringe_message(void)
{
    const syringe_state_t st = syringe_state();
    if (st == SYRINGE_MOVING) {
        set_message("syringe: pot %ld -> target %ld | burst %u moved %+ld",
                    (long)syringe_last_pot(), (long)syringe_target(),
                    (unsigned)syringe_bursts(), (long)syringe_last_delta());
    } else {
        set_message("syringe %s: %s (pot %ld, target %ld)",
                    st == SYRINGE_DONE ? "DONE" : "ABORTED", syringe_reason(),
                    (long)syringe_last_pot(), (long)syringe_target());
    }
}

static void syringe_start(void)
{
#if SYRINGE_CALIBRATED
    const esp_err_t err = syringe_return_start(SYRINGE_POT_LOADED, SYRINGE_POT_INJECTED);
    if (err == ESP_OK)                 syringe_message();
    else if (err == ESP_ERR_NOT_FOUND) set_message("refused: pot not readable");
    else                               set_message("refused: %s", err_text(err));
#else
    set_message("refused: syringe pot not calibrated -- set SYRINGE_POT_LOADED and "
                "_INJECTED in main/calibration.h");
#endif
}

static void stop_all(void)
{
    const bool was_moving = focus_busy() || syringe_busy();
    focus_stop();
    syringe_return_abort("stopped by x");
    motion_pending = false;
    set_message(was_moving ? "STOPPED: focus and syringe" : "nothing was moving");
}

static void execute_typed(const char *cmd)
{
    if      (strcmp(cmd, "f+")   == 0) focus_jog(+FOCUS_FINE_STEPS,   false);
    else if (strcmp(cmd, "f-")   == 0) focus_jog(-FOCUS_FINE_STEPS,   false);
    else if (strcmp(cmd, "F+")   == 0) focus_jog(+FOCUS_COARSE_STEPS, false);
    else if (strcmp(cmd, "F-")   == 0) focus_jog(-FOCUS_COARSE_STEPS, false);
    else if (strcmp(cmd, "f0")   == 0) focus_zero();
    else if (strcmp(cmd, "fs")   == 0) focus_store();
    else if (strcmp(cmd, "fg")   == 0) focus_go_stored();
    else if (strcmp(cmd, "fz")   == 0) focus_go_zero();
    else if (strcmp(cmd, "off")  == 0) stop_all();
    else if (strcmp(cmd, "help") == 0) show_help = true;
    else set_message("unknown command '%s' -- ? for help", cmd);
}

/* Keys that write NVS take a second press within CONFIRM_WINDOW_US. */
static bool confirmed(char key, const char *what)
{
    const int64_t now = esp_timer_get_time();
    if (confirm_key == key && now <= confirm_deadline_us) {
        confirm_key = 0;
        return true;
    }
    confirm_key         = key;
    confirm_deadline_us = now + CONFIRM_WINDOW_US;
    set_message("press %c again within 3 s to %s", key, what);
    return false;
}

static void motors_key(const event_t *ev)
{
    switch (ev->kind) {
    case EV_UP:    focus_jog(+FOCUS_FINE_STEPS,   true); return;
    case EV_DOWN:  focus_jog(-FOCUS_FINE_STEPS,   true); return;
    case EV_RIGHT: focus_jog(+FOCUS_COARSE_STEPS, true); return;
    case EV_LEFT:  focus_jog(-FOCUS_COARSE_STEPS, true); return;
    default: break;
    }

    /* A typed command in progress takes every key until Enter. */
    if (input_len > 0) {
        if (ev->kind == EV_ENTER) {
            input[input_len] = '\0';
            execute_typed(input);
            input_len = 0;
            input[0]  = '\0';
        } else if (ev->kind == EV_BACKSPACE) {
            input[--input_len] = '\0';
        } else if (ev->kind == EV_CHAR && input_len < LINE_MAX_LEN - 1) {
            input[input_len++] = ev->c;
            input[input_len]   = '\0';
        }
        return;
    }
    if (ev->kind != EV_CHAR) return;

    switch (ev->c) {
    case '0': if (confirmed('0', "declare THIS position zero")) focus_zero();  break;
    case 's': if (confirmed('s', "store it as the focus position")) focus_store(); break;
    case 'g': focus_go_stored(); break;
    case 'p': syringe_start();   break;
    default:
        /* Not a shortcut: the start of a typed command. */
        input[0]  = ev->c;
        input[1]  = '\0';
        input_len = 1;
        break;
    }
}

/* ======================================================================
 * Screen 2: sensors
 * ====================================================================== */

static float counts_per_g(void) { return 1000.0f / IMU_ACCEL_SCALE_MG; }

static void bme_line(const char *name, bme_id_t id, bool valid,
                     int16_t t, uint16_t p, int16_t h)
{
    if (valid) {
        ln(" %-13s %7.2f C    %8.2f hPa    %5.1f %%RH", name,
           (double)t / 100.0, (double)p * (double)BME_PRESSURE_SCALE_PA / 100.0,
           (double)h / 100.0);
        return;
    }
    const uint8_t chip = bme_driver_chip_id(id);
    switch (bme_driver_post(id)) {
    case BME_POST_WRONG_CHIP:
        ln(" %-13s    ---    not used: chip ID 0x%02X = %s", name, chip,
           bme_driver_chip_name(chip));
        break;
    case BME_POST_BAD_TRIMMING:
        ln(" %-13s    ---    not used: trimming read as all-0 / all-1", name);
        break;
    case BME_POST_OK:
        ln(" %-13s    ---    no reading this cycle", name);
        break;
    default:
        ln(" %-13s    ---    no answer on the SPI bus", name);
        break;
    }
}

static void draw_sensors(void)
{
    sensor_snapshot_t s;
    sensors_get(&s);

    header("sensors");
    rule();

    /* Intermediate values on screen, not just degrees: a wrong RREF gives a
       plausible temperature from a correct resistance and code, and it can
       only be seen with all three side by side. */
    const float r = pt100_ohms_from_adc(s.pt100_adc, PT100_RREF_OHMS, PT100_LEAD_OHMS);
    if (s.valid & SENSOR_VALID_PT100) {
        ln(" %-13s %7.2f C    R = %7.2f ohm   adc = %5u", "PT100",
           (double)s.pt100_temp / 100.0, (double)r, (unsigned)s.pt100_adc);
    } else if (s.pt100_adc != 0u) {
        ln(" %-13s    ---    R = %7.2f ohm   adc = %5u  outside the plausible band",
           "PT100", (double)r, (unsigned)s.pt100_adc);
    } else {
        ln(" %-13s    ---    MAX31865 fault 0x%02X", "PT100",
           (unsigned)pt100_driver_last_fault());
    }
    bme_line("BME internal", BME_INTERNAL, (s.valid & SENSOR_VALID_INT_BME) != 0u,
             s.int_bme_temp, s.int_bme_press, s.int_bme_hum);
    bme_line("BME external", BME_EXTERNAL, (s.valid & SENSOR_VALID_EXT_BME) != 0u,
             s.ext_bme_temp, s.ext_bme_press, s.ext_bme_hum);

    /* Spread of whichever temperature channels are valid. */
    float tmin = 0.0f, tmax = 0.0f;
    unsigned nt = 0;
    const struct { uint16_t bit; int16_t v; } tch[3] = {
        { SENSOR_VALID_PT100,   s.pt100_temp   },
        { SENSOR_VALID_INT_BME, s.int_bme_temp },
        { SENSOR_VALID_EXT_BME, s.ext_bme_temp },
    };
    for (unsigned i = 0; i < 3; i++) {
        if (!(s.valid & tch[i].bit)) continue;
        const float v = (float)tch[i].v / 100.0f;
        if (nt == 0 || v < tmin) tmin = v;
        if (nt == 0 || v > tmax) tmax = v;
        nt++;
    }
    if (nt >= 2) {
        const float spread = tmax - tmin;
        ln(" spread (max-min, %u ch) %6.2f C                   [ %s ]", nt,
           (double)spread, spread < TEMP_SPREAD_OK_C ? "OK" : "CHECK");
    } else {
        ln(" spread (max-min)            ---   needs two valid channels");
    }
    rule();

    if (s.valid & SENSOR_VALID_IMU) {
        const float k = IMU_ACCEL_SCALE_MG / 1000.0f;          /* g per count */
        const float ax = (float)s.ax * k, ay = (float)s.ay * k, az = (float)s.az * k;
        const float d  = IMU_GYRO_SCALE_MDPS / 1000.0f;        /* dps per count */
        const float mag = sqrtf(ax * ax + ay * ay + az * az);
        ln(" IMU accel   x %+7.3f   y %+7.3f   z %+7.3f   g",
           (double)ax, (double)ay, (double)az);
        ln(" IMU gyro    x %+7.2f   y %+7.2f   z %+7.2f   dps",
           (double)((float)s.gx * d), (double)((float)s.gy * d), (double)((float)s.gz * d));
        ln(" magnitude     %7.3f g                         [ %s ]", (double)mag,
           fabsf(mag - 1.0f) <= ACCEL_MAG_TOL_G ? "OK" : "CHECK");
    } else {
        ln(" IMU accel     ---   WHO_AM_I 0x%02X (expected 0x6A)",
           (unsigned)imu_driver_whoami());
        ln(" IMU gyro      ---");
        ln(" magnitude     ---");
    }
    rule();

    char pot[8], flow[64];
    if (s.valid & SENSOR_VALID_POT) snprintf(pot, sizeof pot, "%u", (unsigned)s.pot_raw);
    else                            snprintf(pot, sizeof pot, "---");
    if (s.valid & SENSOR_VALID_SLF3S) {
        snprintf(flow, sizeof flow, "%+.3f ml/min (raw %d)",
                 (double)((float)s.slf3s_flow * SLF3S_FLOW_SCALE), (int)s.slf3s_flow);
    } else {
        snprintf(flow, sizeof flow, "---");
    }
    ln(" pot %-5s  flow %s%s", pot, flow,
       SLF3S_SCALE_FACTOR_VERIFIED ? "" : "  SLF3S scale UNVERIFIED");

    /* Unverified calibration, named on the screen that depends on it. */
    if (!PT100_RREF_MEASURED || !BME_INT_SELF_HEAT_MEASURED
        || !IMU_GYRO_ZERO_RATE_MEASURED || !IMU_ACCEL_ZERO_G_MEASURED) {
        ln(" NOMINAL:%s%s%s%s  (main/calibration.h)",
           PT100_RREF_MEASURED ? "" : " RREF",
           BME_INT_SELF_HEAT_MEASURED ? "" : " self-heat",
           IMU_GYRO_ZERO_RATE_MEASURED ? "" : " gyro-zero",
           IMU_ACCEL_ZERO_G_MEASURED ? "" : " accel-zero");
    }
    rule();
    ln(" q back   v logs   z gyro zero-rate (60 s)   a accel face (10 s)   ? help");

    if (show_help) {
        ln(" z  board still on a solid surface, steady temperature: 60 s average of");
        ln("    each gyro axis, printed ready for main/calibration.h (raw counts).");
        ln(" a  rest the board on one face and press a; repeat on all six faces.");
        ln("    Per axis, offset = (up + down) / 2; the scale error is reported only.");
        ln(" spread CHECK above 1 C: each BME is +-0.5 C, and the internal one reads");
        ln("    high by its self-heating until that is measured.");
        ln(" |a| CHECK outside 1 +- 0.1 g at rest: suspect the accelerometer scale.");
    } else if (meas.kind != MEAS_NONE) {
        const int64_t now = esp_timer_get_time();
        ln(" measuring %s: %lld / %lld s, %lu samples -- keep the board still",
           meas.kind == MEAS_GYRO ? "gyro zero-rate" : "accel on this face",
           (long long)((now - meas.start_us) / 1000000),
           (long long)((meas.end_us - meas.start_us) / 1000000),
           (unsigned long)meas.n);
    } else if (result_view == MEAS_GYRO) {
        ln(" gyro zero-rate, %lu samples, raw counts:  x %+.1f (p-p %ld)  y %+.1f "
           "(p-p %ld)  z %+.1f (p-p %ld)", (unsigned long)gyro_n,
           (double)gyro_mean[0], (long)gyro_pp[0], (double)gyro_mean[1],
           (long)gyro_pp[1], (double)gyro_mean[2], (long)gyro_pp[2]);
        ln(" paste into main/calibration.h, with date, instrument and who,");
        ln(" and set IMU_GYRO_ZERO_RATE_MEASURED to 1:");
        for (unsigned i = 0; i < 3; i++) {
            ln(" #define IMU_GYRO_ZERO_RATE_%c_RAW    %ld", AXIS[i],
               lroundf(gyro_mean[i]));
        }
    } else if (result_view == MEAS_ACCEL) {
        ln(" six-position, raw counts   +1 g face   -1 g face    offset  scale err");
        bool all = true;
        for (unsigned i = 0; i < 3; i++) {
            char up[12] = "  ---", dn[12] = "  ---", off[12] = "", se[20] = "";
            if (face_done[i][0]) snprintf(up, sizeof up, "%+8.1f", (double)face_mean[i][0]);
            if (face_done[i][1]) snprintf(dn, sizeof dn, "%+8.1f", (double)face_mean[i][1]);
            if (face_done[i][0] && face_done[i][1]) {
                const float o  = (face_mean[i][0] + face_mean[i][1]) / 2.0f;
                const float er = (face_mean[i][0] - face_mean[i][1]) / 2.0f / counts_per_g() - 1.0f;
                snprintf(off, sizeof off, "%+7.1f", (double)o);
                snprintf(se, sizeof se, "%+6.2f %%%s", (double)(er * 100.0f),
                         fabsf(er) > SCALE_ERR_FLAG ? " > 2 %!" : "");
            } else {
                all = false;
            }
            ln("   %c                        %9s   %9s   %7s  %s", AXIS[i], up, dn, off, se);
        }
        if (all) {
            ln(" paste into main/calibration.h (date, instrument, who; set "
               "IMU_ACCEL_ZERO_G_MEASURED 1):");
            for (unsigned i = 0; i < 3; i++) {
                ln(" #define IMU_ACCEL_ZERO_G_%c_RAW      %ld", AXIS[i],
                   lroundf((face_mean[i][0] + face_mean[i][1]) / 2.0f));
            }
        }
    }
    ln(" %s", message);
}

/* ---- the two IMU measurements -------------------------------------------- */

static void meas_start(meas_kind_t kind)
{
    memset(&meas, 0, sizeof meas);
    meas.kind     = kind;
    meas.start_us = esp_timer_get_time();
    meas.end_us   = meas.start_us + (kind == MEAS_GYRO ? GYRO_MEAS_US : ACCEL_MEAS_US);
    for (unsigned i = 0; i < 3; i++) { meas.min[i] = INT32_MAX; meas.max[i] = INT32_MIN; }
    set_message("%s started", kind == MEAS_GYRO ? "gyro zero-rate" : "accel average");
}

static void meas_finish(void)
{
    const meas_kind_t kind = meas.kind;
    meas.kind = MEAS_NONE;
    if (meas.n == 0) {
        set_message("no IMU samples: measurement void");
        return;
    }

    float mean[3];
    for (unsigned i = 0; i < 3; i++) mean[i] = (float)meas.sum[i] / (float)meas.n;

    if (kind == MEAS_GYRO) {
        gyro_n = meas.n;
        for (unsigned i = 0; i < 3; i++) {
            gyro_mean[i] = mean[i];
            gyro_pp[i]   = meas.max[i] - meas.min[i];
        }
        result_view = MEAS_GYRO;
        set_message("done: live view paused so the numbers can be copied -- any key resumes");
    } else {
        /* Which face is the board resting on? */
        const float cpg = counts_per_g();
        unsigned dom = 0;
        for (unsigned i = 1; i < 3; i++) if (fabsf(mean[i]) > fabsf(mean[dom])) dom = i;
        bool on_face = fabsf(mean[dom]) / cpg >= FACE_MIN_G;
        for (unsigned i = 0; i < 3; i++) {
            if (i != dom && fabsf(mean[i]) / cpg > FACE_MAX_OTHER_G) on_face = false;
        }
        result_view = MEAS_ACCEL;
        if (!on_face) {
            set_message("NOT recorded: not resting on a face (%+.2f %+.2f %+.2f g)",
                        (double)(mean[0] / cpg), (double)(mean[1] / cpg),
                        (double)(mean[2] / cpg));
            return;
        }
        const unsigned side = (mean[dom] > 0.0f) ? 0u : 1u;
        face_done[dom][side] = true;
        face_mean[dom][side] = mean[dom];
        set_message("recorded %c%c face (%lu samples): x %+.1f y %+.1f z %+.1f counts. "
                    "Paused -- any key resumes", side == 0 ? '+' : '-', AXIS[dom],
                    (unsigned long)meas.n, (double)mean[0], (double)mean[1],
                    (double)mean[2]);
    }
    paused = true;
}

static void meas_step(void)
{
    sensor_snapshot_t s;
    sensors_get(&s);

    if ((s.valid & SENSOR_VALID_IMU) && s.timestamp_ms != meas.last_ts) {
        meas.last_ts = s.timestamp_ms;
        /* Raw counts: the snapshot has the calibration.h offsets already
           subtracted, so they are added back. The result is then the new
           offset itself, not a residual. */
        int32_t v[3];
        if (meas.kind == MEAS_GYRO) {
            v[0] = (int32_t)s.gx + IMU_GYRO_ZERO_RATE_X_RAW;
            v[1] = (int32_t)s.gy + IMU_GYRO_ZERO_RATE_Y_RAW;
            v[2] = (int32_t)s.gz + IMU_GYRO_ZERO_RATE_Z_RAW;
        } else {
            v[0] = (int32_t)s.ax + IMU_ACCEL_ZERO_G_X_RAW;
            v[1] = (int32_t)s.ay + IMU_ACCEL_ZERO_G_Y_RAW;
            v[2] = (int32_t)s.az + IMU_ACCEL_ZERO_G_Z_RAW;
        }
        for (unsigned i = 0; i < 3; i++) {
            meas.sum[i] += v[i];
            if (v[i] < meas.min[i]) meas.min[i] = v[i];
            if (v[i] > meas.max[i]) meas.max[i] = v[i];
        }
        meas.n++;
    }
    if (esp_timer_get_time() >= meas.end_us) meas_finish();
}

static void sensors_key(const event_t *ev)
{
    if (ev->kind != EV_CHAR) return;
    switch (ev->c) {
    case 'z': meas_start(MEAS_GYRO);  break;
    case 'a': meas_start(MEAS_ACCEL); break;
    case ' ': break;                                  /* resume, nothing else */
    default:
        set_message("keys: q back, z gyro zero-rate, a accel face, v logs, ? help");
        break;
    }
}

/* ======================================================================
 * Dispatch
 * ====================================================================== */

static void go(screen_t to)
{
    if (screen == SCREEN_SENSORS && to != SCREEN_SENSORS && meas.kind != MEAS_NONE) {
        meas.kind = MEAS_NONE;                         /* abandoned, not finished */
    }
    screen     = to;
    clear_next = true;
    show_help  = false;
    paused     = false;
    input_len  = 0;
    input[0]   = '\0';
    message[0] = '\0';
    next_refresh_us = 0;
}

static void on_event(const event_t *ev)
{
    paused = false;                                    /* any key resumes */

    /* A pending "press again" is cancelled by any other key. */
    if (confirm_key && !(ev->kind == EV_CHAR && ev->c == confirm_key && input_len == 0)) {
        confirm_key = 0;
    }

    /* The motors screen's typed command line owns the keyboard until Enter. */
    if (screen == SCREEN_MOTORS && input_len > 0) {
        motors_key(ev);
        return;
    }

    if (ev->kind == EV_CHAR) {
        switch (ev->c) {
        case '?':
            show_help = !show_help;
            return;
        case 'v':
            logs_on = !logs_on;
            esp_log_level_set("*", logs_on ? ESP_LOG_INFO : ESP_LOG_NONE);
            set_message("driver logs %s", logs_on ? "ON (v hides them)" : "OFF (v shows them)");
            return;
        case 'x':
            stop_all();
            return;
        case 'q':
            if (screen == SCREEN_MAIN) {
                /* Nowhere to go back to, and no way to leave: an operator
                   who could exit the console would need a reset to return. */
                set_message("this is the main menu: 1 motors, 2 sensors, v logs, ? help");
            } else {
                go(SCREEN_MAIN);
            }
            return;
        default:
            break;
        }
    }
    show_help = false;

    switch (screen) {
    case SCREEN_MAIN:
        if (ev->kind == EV_CHAR && ev->c == '1')      go(SCREEN_MOTORS);
        else if (ev->kind == EV_CHAR && ev->c == '2') go(SCREEN_SENSORS);
        else if (ev->kind != EV_ENTER)
            set_message("keys: 1 motors, 2 sensors, v logs, x stop, ? help");
        break;
    case SCREEN_MOTORS:
        motors_key(ev);
        break;
    case SCREEN_SENSORS:
        sensors_key(ev);
        break;
    }
}

static void draw(draw_t how)
{
    if (how == DRAW_CLEAR)    fputs("\033[2J\033[H", stdout);
    if (how == DRAW_IN_PLACE) fputs("\033[H", stdout);
    switch (screen) {
    case SCREEN_MAIN:    draw_main();    break;
    case SCREEN_MOTORS:  draw_motors();  break;
    case SCREEN_SENSORS: draw_sensors(); break;
    }
    if (how != DRAW_APPEND) fputs("\033[J", stdout);   /* drop leftovers below */
    fflush(stdout);
}

/* ======================================================================
 * Lockout
 * ====================================================================== */

static void lockout(void)
{
    locked = true;              /* the reader task exits within 50 ms */
    focus_stop();               /* a ground jog must not run into launch */
    syringe_return_abort("flight confirmed: console locked");
    meas.kind = MEAS_NONE;
    motion_pending = false;
    if (events) xQueueReset(events);
    ESP_LOGW(TAG, "flight confirmed: ground console locked until reboot");
}

/* ======================================================================
 * Public
 * ====================================================================== */

void ground_console_init(void)
{
    /* With the driver installed, console output goes through a ring
       buffer and is dropped while no host is reading (IDF 5.5
       usb_serial_jtag_vfs.c checks usb_serial_jtag_is_connected() on
       every write, and waits at most 50 ms once when the buffer is full),
       so the console cannot stall the control loop in flight. */
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.tx_buffer_size = TX_BUFFER_BYTES;
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB Serial/JTAG driver: %s -- console disabled",
                 esp_err_to_name(err));
        return;          /* logs stay on: they are all there is */
    }
    usb_serial_jtag_vfs_use_driver();

    events = xQueueCreate(QUEUE_DEPTH, sizeof(event_t));
    if (events == NULL ||
        xTaskCreate(reader_task, "gconsole", TASK_STACK, NULL, TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "no memory for the console task -- console disabled");
        return;
    }

    /* The monitor shows the bench and nothing else by default. The log
       calls all stay in the code -- they are needed the moment something
       goes wrong -- and 'v' brings them back. Everything logged before
       this point (boot, POST, calibration status) has already been
       printed, and stays visible above the first menu. */
    logs_on = false;
    esp_log_level_set("*", ESP_LOG_NONE);
    screen = SCREEN_MAIN;
    set_message("logs are OFF (v shows them). 1 motors, 2 sensors, ? help");
    printf("\n");
    draw(DRAW_APPEND);
}

void ground_console_service(software_mode_t mode, bool flight_confirmed)
{
    if (locked) return;
    if (flight_confirmed) {
        lockout();
        return;
    }
    if (events == NULL) return;

    cur_mode = mode;
    const bool permitted = console_permitted(mode, flight_confirmed);

    bool    refused = false;
    event_t ev;
    while (xQueueReceive(events, &ev, 0) == pdTRUE) {
        if (permitted) {
            on_event(&ev);
            redraw_due = true;
        } else {
            refused = true;
        }
    }

    if (!permitted) {
        /* Nobody may be watching a motion nobody can stop: a mode change
           (a TEST uplink, LO) or the PC unplugged ends the syringe return.
           No redraw while refused -- one plain line instead. */
        if (syringe_busy()) {
            syringe_return_abort("console no longer permitted (mode or USB)");
            printf("\nsyringe return ABORTED: console no longer permitted (mode %s)\n",
                   mode_name(mode));
        }
        meas.kind = MEAS_NONE;
        if (refused) printf("\nconsole refused in mode %s\n", mode_name(mode));
        clear_next = true;               /* full redraw once permitted again */
        return;
    }

    const int64_t now = esp_timer_get_time();

    if (confirm_key && now > confirm_deadline_us) {
        confirm_key = 0;
        set_message("not confirmed: nothing changed");
        redraw_due = true;
    }

    /* The syringe return is stepped every cycle, whatever the screen. */
    if (syringe_busy() && syringe_return_step()) {
        syringe_message();
        redraw_due = true;
    }

    /* A focus move: live position every other cycle while it runs, then a
       final line two cycles after it stops, so the pot reading in it was
       taken with the stage at rest. */
    tick++;
    if (motion_pending) {
        if (focus_busy()) {
            motion_settle = 0;
            if ((tick & 1u) == 0u) redraw_due = true;
        } else if (++motion_settle >= 2) {
            motion_pending = false;
            redraw_due = true;
        }
    }

    if (meas.kind != MEAS_NONE) {
        meas_step();
        if (meas.kind == MEAS_NONE) redraw_due = true;   /* just finished */
    }

    if (screen == SCREEN_SENSORS && !paused && now >= next_refresh_us) {
        next_refresh_us = now + SENSOR_REFRESH_US;
        redraw_due = true;
    }

    if (redraw_due || clear_next) {
        draw(clear_next ? DRAW_CLEAR : DRAW_IN_PLACE);
        redraw_due = false;
        clear_next = false;
    }
}
