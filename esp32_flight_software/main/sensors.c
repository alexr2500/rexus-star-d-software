#include "sensors.h"
#include "protocol.h"
#include "error_manager.h"
#include "bme_driver.h"
#include "imu_driver.h"
#include "pt100_driver.h"
#include "adc_driver.h"
#include "i2c_interface.h"
#include "calibration.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include <string.h>

static const char *TAG = "post";

/* ---- calibration, applied here and nowhere else -------------------------
 * The constants are per-board (calibration.h). They are applied before the
 * snapshot is published, so every consumer -- health monitor, launch
 * detection, telemetry, the Pi -- sees the corrected value, and none of
 * them applies it twice. */

/* Degrees C -> hundredths, rounded, as a constant expression. */
#define CENTI_C(x)  ((int32_t)((x) * 100.0f + ((x) >= 0.0f ? 0.5f : -0.5f)))

static const int32_t BME_INT_SELF_HEAT_CENTI = CENTI_C(BME_INT_SELF_HEAT_C);

/* Pa -> BME_PRESSURE_SCALE_PA counts. The float scale in protocol.h is the
   one the Pi decodes with; this integer must be the same number. */
#define BME_PA_PER_COUNT  2u
_Static_assert((int)(BME_PRESSURE_SCALE_PA + 0.5f) == (int)BME_PA_PER_COUNT,
               "sensors.c packs pressure at BME_PA_PER_COUNT Pa per count, "
               "but protocol.h BME_PRESSURE_SCALE_PA says otherwise");

/* The published snapshot, and the lock that keeps it whole.
 *
 * sensors_read() spends milliseconds talking to five devices; a reader
 * that walked the struct during that time could take the temperature
 * from one cycle and the pressure from the next. So the readings are
 * assembled into a local, and only the final copy is done inside the
 * critical section -- a few hundred nanoseconds with interrupts off,
 * rather than milliseconds. */
static sensor_snapshot_t published;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

/* Clamps a wider reading into the int16 the wire carries. Casting a
   value outside int16 range is undefined behaviour in C, not a wrap,
   so the clamp is not optional. */
static int16_t clamp_i16(int32_t v)
{
    if (v > INT16_MAX) return INT16_MAX;
    if (v < INT16_MIN + 1) return (int16_t)(INT16_MIN + 1);  /* leave
                                 SENSOR_RAW_INVALID free as a sentinel */
    return (int16_t)v;
}

/* Pa -> counts in the uint16 the wire carries. The BME280 clamps at
   110000 Pa (55000 counts), so the clamp at 65535 never bites today; it is
   there so that no later change can wrap the value silently. */
static uint16_t press_counts(uint32_t pa)
{
    const uint32_t c = pa / BME_PA_PER_COUNT;
    return (c > UINT16_MAX) ? (uint16_t)UINT16_MAX : (uint16_t)c;
}

bool sensors_init(void)
{
    bool all_ok = true;

    if (pt100_driver_init(PT100_RREF_OHMS, PT100_LEAD_OHMS) != ESP_OK) all_ok = false;
    if (bme_driver_init()    != ESP_OK) all_ok = false;
    if (imu_driver_init()    != ESP_OK) all_ok = false;
    if (i2c_interface_init() != ESP_OK) all_ok = false;
    if (adc_driver_init()    != ESP_OK) all_ok = false;

    memset(&published, 0, sizeof published);
    published.valid = 0u;
    return all_ok;
}

void sensors_read(void)
{
    sensor_snapshot_t s;
    memset(&s, 0, sizeof s);
    s.timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000);

    /* Start every field invalid. A driver that fails leaves its field at
       the sentinel rather than at a stale value from last cycle, so a
       frozen sensor cannot masquerade as a working one. */
    s.pt100_temp   = SENSOR_RAW_INVALID;
    s.int_bme_temp = SENSOR_RAW_INVALID;
    s.ext_bme_temp = SENSOR_RAW_INVALID;
    s.int_bme_press = 0u;                 /* unsigned: 0 is the sentinel */
    s.ext_bme_press = 0u;
    s.int_bme_hum  = SENSOR_RAW_INVALID;
    s.ext_bme_hum  = SENSOR_RAW_INVALID;
    s.slf3s_flow   = SENSOR_RAW_INVALID;
    s.slf3s_temp   = SENSOR_RAW_INVALID;
    s.ax = s.ay = s.az = SENSOR_RAW_INVALID;
    s.gx = s.gy = s.gz = SENSOR_RAW_INVALID;

    /* ---- PT100, via MAX31865 ---------------------------------------- */
    int16_t t = 0;
    if (pt100_driver_read(&t) == ESP_OK) {
        s.pt100_temp = t;
        s.valid |= SENSOR_VALID_PT100;
    } else {
        error_raise(ERR_BIT_PT100);
    }
    s.pt100_adc = pt100_driver_last_adc();

    /* ---- the two BME280s -------------------------------------------- */
    bme_sample_t b;
    if (bme_driver_read(BME_INTERNAL, &b) == ESP_OK) {
        s.int_bme_temp  = clamp_i16(b.temperature_centi_c - BME_INT_SELF_HEAT_CENTI);
        s.int_bme_press = press_counts(b.pressure_pa);
        s.int_bme_hum   = clamp_i16((int32_t)b.humidity_centi_pct);
        s.valid |= SENSOR_VALID_INT_BME;
    } else {
        error_raise(ERR_BIT_INT_BME);
    }

    if (bme_driver_read(BME_EXTERNAL, &b) == ESP_OK) {
        s.ext_bme_temp  = clamp_i16(b.temperature_centi_c);
        s.ext_bme_press = press_counts(b.pressure_pa);
        s.ext_bme_hum   = clamp_i16((int32_t)b.humidity_centi_pct);
        s.valid |= SENSOR_VALID_EXT_BME;
    } else {
        error_raise(ERR_BIT_EXT_BME);
    }

    /* ---- IMU --------------------------------------------------------- */
    imu_sample_t imu;
    if (imu_driver_read(&imu) == ESP_OK) {
        s.ax = clamp_i16((int32_t)imu.ax - IMU_ACCEL_ZERO_G_X_RAW);
        s.ay = clamp_i16((int32_t)imu.ay - IMU_ACCEL_ZERO_G_Y_RAW);
        s.az = clamp_i16((int32_t)imu.az - IMU_ACCEL_ZERO_G_Z_RAW);
        s.gx = clamp_i16((int32_t)imu.gx - IMU_GYRO_ZERO_RATE_X_RAW);
        s.gy = clamp_i16((int32_t)imu.gy - IMU_GYRO_ZERO_RATE_Y_RAW);
        s.gz = clamp_i16((int32_t)imu.gz - IMU_GYRO_ZERO_RATE_Z_RAW);
        s.valid |= SENSOR_VALID_IMU;
    } else {
        error_raise(ERR_BIT_LSM6DSM);
    }

    /* ---- SLF3S flow sensor, the only I2C device ---------------------- */
    int16_t flow = 0, ftemp = 0;
    uint16_t fflags = 0;
    if (i2c_interface_read_flow(&flow, &ftemp, &fflags) == ESP_OK) {
        s.slf3s_flow  = flow;
        s.slf3s_temp  = ftemp;
        s.slf3s_flags = fflags;
        s.valid |= SENSOR_VALID_SLF3S;
    } else {
        error_raise(ERR_BIT_SLF3S);
    }

    /* ---- potentiometer, J13 -------------------------------------------- */
    /* No error bit of its own: the error word has no spare bit that the Pi
       and the ground both decode, and a dead ADC shows on the downlink as
       a pot reading stuck at 0. */
    uint16_t pot = 0;
    if (adc_driver_read_pot(&pot) == ESP_OK) {
        s.pot_raw = pot;
        s.valid |= SENSOR_VALID_POT;
    }

    portENTER_CRITICAL(&lock);
    published = s;
    portEXIT_CRITICAL(&lock);
}

void sensors_get(sensor_snapshot_t *out)
{
    if (out == NULL) return;
    portENTER_CRITICAL(&lock);
    *out = published;
    portEXIT_CRITICAL(&lock);
}

/* ---- POST report --------------------------------------------------------- */

static bool post_bme(bme_id_t id, const char *name, bool valid,
                     int16_t t_centi, uint16_t p_counts, int16_t h_centi)
{
    const uint8_t chip = bme_driver_chip_id(id);

    switch (bme_driver_post(id)) {
    case BME_POST_OK:
        break;
    case BME_POST_WRONG_CHIP:
        ESP_LOGE(TAG, "%s FAILED: chip ID 0x%02X is a %s, not a BME280 (0x60). "
                      "Not used.", name, chip, bme_driver_chip_name(chip));
        return false;
    case BME_POST_BAD_TRIMMING:
        ESP_LOGE(TAG, "%s FAILED: trimming parameters read as all-zero or "
                      "all-ones -- the SPI read failed. Not used.", name);
        return false;
    case BME_POST_BUS_ERROR:
    case BME_POST_NOT_RUN:
    default:
        ESP_LOGE(TAG, "%s FAILED: no answer on the SPI bus. Not used.", name);
        return false;
    }

    if (!valid) {
        ESP_LOGE(TAG, "%s FAILED: initialised (chip 0x60), but no measurement", name);
        return false;
    }

    const uint32_t pa = (uint32_t)p_counts * BME_PA_PER_COUNT;
    if (!bme_driver_plausible(t_centi, pa)) {
        /* A warning, not a failure: the Bosch self-test limits assume a lab.
           Still worth reading -- a scale error looks exactly like this. */
        ESP_LOGW(TAG, "%s WARNING: %.2f C, %.2f hPa is outside the Bosch "
                      "self-test plausibility limits (0...40 C, 900...1100 hPa)",
                 name, (double)t_centi / 100.0, (double)pa / 100.0);
    } else {
        ESP_LOGI(TAG, "%s OK: %.2f C, %.2f hPa, %.1f %%RH", name,
                 (double)t_centi / 100.0, (double)pa / 100.0, (double)h_centi / 100.0);
    }
    return true;
}

bool sensors_post_report(void)
{
    sensor_snapshot_t s;
    sensors_get(&s);
    bool ok = true;

    if (s.valid & SENSOR_VALID_PT100) {
        ESP_LOGI(TAG, "PT100 OK: %.2f C (adc %u)", (double)s.pt100_temp / 100.0,
                 (unsigned)s.pt100_adc);
    } else {
        ESP_LOGE(TAG, "PT100 FAILED: MAX31865 fault 0x%02X, adc %u",
                 (unsigned)pt100_driver_last_fault(), (unsigned)s.pt100_adc);
        ok = false;
    }

    ok &= post_bme(BME_INTERNAL, "BME internal", (s.valid & SENSOR_VALID_INT_BME) != 0u,
                   s.int_bme_temp, s.int_bme_press, s.int_bme_hum);
    ok &= post_bme(BME_EXTERNAL, "BME external", (s.valid & SENSOR_VALID_EXT_BME) != 0u,
                   s.ext_bme_temp, s.ext_bme_press, s.ext_bme_hum);

    if (s.valid & SENSOR_VALID_IMU) {
        ESP_LOGI(TAG, "IMU OK: WHO_AM_I 0x%02X", (unsigned)imu_driver_whoami());
    } else {
        ESP_LOGE(TAG, "IMU FAILED: WHO_AM_I 0x%02X (expected 0x6A)",
                 (unsigned)imu_driver_whoami());
        ok = false;
    }

    if (s.valid & SENSOR_VALID_SLF3S) {
        ESP_LOGI(TAG, "SLF3S OK%s", SLF3S_SCALE_FACTOR_VERIFIED
                 ? "" : " (flow scale factor UNVERIFIED: 1300F value)");
    } else {
        ESP_LOGE(TAG, "SLF3S FAILED: no answer on I2C");
        ok = false;
    }

    if (s.valid & SENSOR_VALID_POT) {
        ESP_LOGI(TAG, "pot OK: %u", (unsigned)s.pot_raw);
    } else {
        ESP_LOGE(TAG, "pot FAILED: ADC read failed");
        ok = false;
    }

    return ok;
}