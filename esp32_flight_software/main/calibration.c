#include "calibration.h"
#include "esp_log.h"
#include <stdio.h>

/* See calibration.h. This file only describes the constants; nothing here
   changes a reading. */

static const char *TAG = "cal";

bool calibration_describe(unsigned i, char *buf, size_t len)
{
    switch (i) {
    case 0:
        snprintf(buf, len, "PT100 RREF       %.2f ohm  %s", (double)PT100_RREF_OHMS,
                 PT100_RREF_MEASURED ? "measured" : "NOMINAL (BOM value, not measured)");
        return PT100_RREF_MEASURED;
    case 1:
        if (PT100_WIRING == 0) {
            snprintf(buf, len, "PT100 wiring     UNCONFIRMED (2/3/4-wire: from the schematic)");
            return false;
        }
        snprintf(buf, len, "PT100 wiring     %d-wire, confirmed", PT100_WIRING);
        return true;
    case 2:
        snprintf(buf, len, "PT100 leads      %.3f ohm  %s", (double)PT100_LEAD_OHMS,
                 PT100_LEAD_MEASURED ? "measured"
                 : (PT100_WIRING == 4 ? "n/a (4-wire)" : "NOMINAL (not measured)"));
        return PT100_LEAD_MEASURED || PT100_WIRING == 4;
    case 3:
        snprintf(buf, len, "BME int self-heat %.2f C  %s", (double)BME_INT_SELF_HEAT_C,
                 BME_INT_SELF_HEAT_MEASURED ? "measured" : "NOMINAL (30-min soak not done)");
        return BME_INT_SELF_HEAT_MEASURED;
    case 4:
        snprintf(buf, len, "gyro zero-rate   %d %d %d counts  %s",
                 IMU_GYRO_ZERO_RATE_X_RAW, IMU_GYRO_ZERO_RATE_Y_RAW, IMU_GYRO_ZERO_RATE_Z_RAW,
                 IMU_GYRO_ZERO_RATE_MEASURED ? "measured" : "NOMINAL (bench 'z' not done)");
        return IMU_GYRO_ZERO_RATE_MEASURED;
    case 5:
        snprintf(buf, len, "accel zero-g     %d %d %d counts  %s",
                 IMU_ACCEL_ZERO_G_X_RAW, IMU_ACCEL_ZERO_G_Y_RAW, IMU_ACCEL_ZERO_G_Z_RAW,
                 IMU_ACCEL_ZERO_G_MEASURED ? "measured" : "NOMINAL (six-position not done)");
        return IMU_ACCEL_ZERO_G_MEASURED;
    case 6:
        if (!SYRINGE_CALIBRATED) {
            snprintf(buf, len, "syringe pot      UNSET (loaded/injected): syringe return refuses");
            return false;
        }
        snprintf(buf, len, "syringe pot      loaded %d, injected %d",
                 SYRINGE_POT_LOADED, SYRINGE_POT_INJECTED);
        return true;
    default:
        if (len > 0) buf[0] = '\0';
        return true;
    }
}

unsigned calibration_nominal_count(void)
{
    char line[96];
    unsigned n = 0;
    for (unsigned i = 0; i < CALIBRATION_ITEMS; i++) {
        if (!calibration_describe(i, line, sizeof line)) n++;
    }
    return n;
}

void calibration_report(void)
{
    char line[96];
    const unsigned nominal = calibration_nominal_count();

    for (unsigned i = 0; i < CALIBRATION_ITEMS; i++) {
        if (calibration_describe(i, line, sizeof line)) ESP_LOGI(TAG, "%s", line);
        else                                             ESP_LOGW(TAG, "%s", line);
    }
    if (nominal == 0) {
        ESP_LOGI(TAG, "board calibration complete (main/calibration.h)");
    } else {
        ESP_LOGW(TAG, "%u of %u calibration items are NOT measured: readings use "
                      "nominal values (main/calibration.h)", nominal, (unsigned)CALIBRATION_ITEMS);
    }
}
