#include "focus.h"
#include "gpio_driver.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "focus";

#define NVS_NS       "focus"
#define KEY_STORED   "focus_pos"   /* the operator's stored focus position */
#define KEY_CURRENT  "focus_cur"   /* where the stage was last left        */

/* Everything the step timer touches is guarded by this lock. The timer
   runs in the esp_timer task; everything else in the main loop. */
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static esp_timer_handle_t step_timer;
static int32_t position;          /* half-steps, 0 = lowest position */
static int32_t target;
static bool    moving;
static bool    persist_pending;   /* a move ended; save the position */
static bool    position_known;

static int32_t stored;
static bool    stored_valid;

static bool in_range(int32_t v)
{
    return v >= -FOCUS_TRAVEL_MAX_STEPS && v <= FOCUS_TRAVEL_MAX_STEPS;
}

/* ---- NVS ----------------------------------------------------------------- */

static esp_err_t nvs_write_i32(const char *key, int32_t v)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_i32(h, key, v);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static esp_err_t nvs_read_i32(const char *key, int32_t *v)
{
    nvs_handle_t h;
    /* A namespace that has never been written does not exist yet:
       nvs_open then fails with ESP_ERR_NVS_NOT_FOUND, which is the same
       answer as a missing key, and that is what the caller wants. */
    esp_err_t err = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    err = nvs_get_i32(h, key, v);
    nvs_close(h);
    return err;
}

/* ---- the step timer ------------------------------------------------------ */

static void step_cb(void *arg)
{
    (void)arg;

    /* The whole step happens under the lock, so focus_stop() and
       focus_move_to() always see a position that matches the coils. */
    portENTER_CRITICAL(&lock);
    if (position == target) {
        moving          = false;
        persist_pending = true;
        (void)esp_timer_stop(step_timer);
        gpio_driver_stage_release();
    } else {
        const int32_t dir = (target > position) ? 1 : -1;
        gpio_driver_stage_step((int8_t)(dir * FOCUS_DIR_SIGN));
        position += dir;
    }
    portEXIT_CRITICAL(&lock);
}

/* ---- init ---------------------------------------------------------------- */

esp_err_t focus_init(void)
{
    if (step_timer == NULL) {
        const esp_timer_create_args_t args = {
            .callback = step_cb,
            .arg      = NULL,
            .name     = "focus_step",
        };
        esp_err_t err = esp_timer_create(&args, &step_timer);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "step timer: %s", esp_err_to_name(err));
            return err;
        }
    }

    int32_t cur = 0;
    const esp_err_t e_cur = nvs_read_i32(KEY_CURRENT, &cur);
    position_known = (e_cur == ESP_OK) && in_range(cur);
    position = target = position_known ? cur : 0;

    const esp_err_t e_pos = focus_load_position(&stored);
    stored_valid = (e_pos == ESP_OK);

    /* Loud, deliberately. Flying with no stored position means the
       return move has nowhere to go and every image is out of focus. */
    if (!stored_valid) {
        ESP_LOGE(TAG, "NO VALID STORED FOCUS POSITION (%s). The in-flight "
                      "return will NOT run. Focus with the ground console "
                      "and store it with 'fs'.", esp_err_to_name(e_pos));
    }
    if (!position_known) {
        ESP_LOGE(TAG, "STAGE POSITION UNKNOWN (%s). Rest the stage on its "
                      "support and declare it with 'f0'.",
                 e_cur == ESP_OK ? "out of range" : esp_err_to_name(e_cur));
    }
    if (stored_valid && position_known) {
        ESP_LOGI(TAG, "stage at %ld, stored focus %ld",
                 (long)position, (long)stored);
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}

/* ---- persistence ----------------------------------------------------------- */

esp_err_t focus_load_position(int32_t *steps)
{
    if (steps == NULL) return ESP_ERR_INVALID_ARG;
    int32_t v = 0;
    const esp_err_t err = nvs_read_i32(KEY_STORED, &v);
    if (err != ESP_OK) return err;
    if (!in_range(v))  return ESP_ERR_INVALID_SIZE;
    *steps = v;
    return ESP_OK;
}

esp_err_t focus_store_position(int32_t steps)
{
    if (!in_range(steps))         return ESP_ERR_INVALID_ARG;
    if (gpio_driver_pump_busy())  return ESP_ERR_INVALID_STATE;

    const esp_err_t err = nvs_write_i32(KEY_STORED, steps);
    if (err == ESP_OK) {
        stored       = steps;
        stored_valid = true;
    }
    return err;
}

bool    focus_stored_valid(void) { return stored_valid; }
int32_t focus_stored(void)       { return stored; }

/* ---- position ---------------------------------------------------------------- */

int32_t focus_position(void)
{
    portENTER_CRITICAL(&lock);
    const int32_t p = position;
    portEXIT_CRITICAL(&lock);
    return p;
}

bool focus_position_known(void) { return position_known; }

esp_err_t focus_set_zero(void)
{
    if (gpio_driver_pump_busy()) return ESP_ERR_INVALID_STATE;

    portENTER_CRITICAL(&lock);
    const bool busy = moving;
    if (!busy) {
        position = target = 0;
        persist_pending = false;
    }
    portEXIT_CRITICAL(&lock);
    if (busy) return ESP_ERR_INVALID_STATE;

    const esp_err_t err = nvs_write_i32(KEY_CURRENT, 0);
    if (err == ESP_OK) position_known = true;
    return err;
}

/* ---- motion ---------------------------------------------------------------- */

esp_err_t focus_move_to(int32_t tgt)
{
    if (step_timer == NULL) return ESP_ERR_INVALID_STATE;
    if (!in_range(tgt))     return ESP_ERR_INVALID_ARG;

    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&lock);
    if (moving) {
        err = ESP_ERR_INVALID_STATE;
    } else if (tgt != position) {
        target = tgt;
        moving = true;
        err = esp_timer_start_periodic(step_timer, FOCUS_STEP_PERIOD_US);
        if (err != ESP_OK) {
            moving = false;
            target = position;
        }
    }
    portEXIT_CRITICAL(&lock);
    return err;
}

esp_err_t focus_move_by(int32_t delta)
{
    return focus_move_to(focus_position() + delta);
}

void focus_stop(void)
{
    portENTER_CRITICAL(&lock);
    /* The next tick sees position == target, stops the timer and
       releases the coils. When idle they are already released. */
    target = position;
    if (!moving) gpio_driver_stage_release();
    portEXIT_CRITICAL(&lock);
}

bool focus_busy(void)
{
    portENTER_CRITICAL(&lock);
    const bool m = moving;
    portEXIT_CRITICAL(&lock);
    return m;
}

void focus_service(void)
{
    portENTER_CRITICAL(&lock);
    const bool    due = persist_pending && !moving;
    const int32_t pos = position;
    portEXIT_CRITICAL(&lock);

    /* A flash write freezes the cache for milliseconds and with it the
       esp_timer task -- including the one-shot that ends the injection.
       The position waits until the pump is idle. */
    if (!due || gpio_driver_pump_busy()) return;

    if (nvs_write_i32(KEY_CURRENT, pos) == ESP_OK) {
        portENTER_CRITICAL(&lock);
        if (position == pos) persist_pending = false;
        portEXIT_CRITICAL(&lock);
    }
}
