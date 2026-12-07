#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>
#include <stdbool.h>

/* One consistent set of readings from every sensor on the board.
 *
 * Two questions get confused if they share a variable, so they do not:
 *   - is this reading usable RIGHT NOW?   -> the `valid` bitmask here
 *   - has this sensor EVER failed?        -> the latched error word in
 *                                            error_manager
 * A sensor that drops out for one cycle and recovers clears its valid
 * bit and then sets it again; its error bit stays latched, because the
 * ground needs to know it happened.
 */

/* Raw counts, scaled by protocol.h's *_SCALE_* factors. Fixed point
   rather than float: the wire cost halves and no sensor here has the
   accuracy to justify a float. */
#define SENSOR_RAW_INVALID  INT16_MIN

#define SENSOR_VALID_PT100    0x0001u
#define SENSOR_VALID_INT_BME  0x0002u
#define SENSOR_VALID_EXT_BME  0x0004u
#define SENSOR_VALID_SLF3S    0x0008u
/* 0x0010 was SENSOR_VALID_ABP; the ABP was removed Dec 2026. */
#define SENSOR_VALID_IMU      0x0020u
#define SENSOR_VALID_POT      0x0040u

typedef struct {
    uint32_t timestamp_ms;      /* when this set was taken */

    int16_t  pt100_temp;        /* 0.01 C  */
    int16_t  int_bme_temp;      /* 0.01 C, self-heating offset removed
                                   (calibration.h BME_INT_SELF_HEAT_C) */
    int16_t  ext_bme_temp;      /* 0.01 C  */

    /* BME_PRESSURE_SCALE_PA, 2 Pa per count, UNSIGNED like the wire field.
       Sea level is 50662 counts. These were int16 until Dec 2026, which
       capped them at 32767 = 65534 Pa: every reading at ground level sat
       saturated. 0 when invalid (no real reading is 0: the BME280 clamps at
       30000 Pa). */
    uint16_t int_bme_press;
    uint16_t ext_bme_press;

    int16_t  int_bme_hum;       /* 0.01 %RH */
    int16_t  ext_bme_hum;       /* 0.01 %RH */
    int16_t  slf3s_flow;        /* SLF3S_FLOW_SCALE */
    int16_t  slf3s_temp;        /* 0.005 C, SLF3S internal */

    /* IMU_ACCEL_SCALE_MG / IMU_GYRO_SCALE_MDPS, with the zero-g and
       zero-rate offsets of calibration.h already subtracted. Raw = these
       plus the offsets. */
    int16_t  ax, ay, az;
    int16_t  gx, gy, gz;

    uint16_t pt100_adc;         /* MAX31865 15-bit ADC code behind pt100_temp
                                   (pt100_driver_last_adc), for the bench:
                                   R_RTD = adc / 2^15 * RREF. Set even when
                                   the code converts to an implausible
                                   temperature; 0 after a fault. */

    uint16_t pot_raw;           /* potentiometer on J13, raw 12-bit ADC
                                   counts (0..4095), mean of 16. The only
                                   reading that shows a mechanism actually
                                   moved, rather than what was commanded.
                                   0 when SENSOR_VALID_POT is clear. */

    uint16_t slf3s_flags;       /* SLF3S_FLAG_* straight from the sensor */
    uint16_t valid;             /* SENSOR_VALID_* bitmask */
} sensor_snapshot_t;

/* Brings up every sensor driver. Returns false if any failed; the
   per-sensor outcome is visible through the valid bits after the first
   sensors_read(). Never aborts: one dead sensor must not stop the
   experiment. */
bool sensors_init(void);

/* Power-on self-test report, one line per sensor, through the log. Call
   once from the POST, after sensors_init() and at least one BME280
   measurement time (~47 ms) later, followed by one sensors_read().
   Checks, per the calibration plan section 2.1:
     - BME280 chip ID 0x60 (a BMP280 is named as such and refused) and sane
       trimming parameters: a FAILED line for that device;
     - BME280 plausibility, 0...40 C and 900...1100 hPa: a WARNING only.
   Returns false if any sensor failed. Never fatal: one dead sensor must not
   stop the experiment, and the error word already carries it. */
bool sensors_post_report(void);

/* Performs the actual bus traffic and publishes a new snapshot.
   Call from one task only, at the sensor rate. Slow: it talks to five
   devices. */
void sensors_read(void);

/* Returns the most recent complete snapshot. Cheap, safe from any task,
   and never returns a half-updated set. */
void sensors_get(sensor_snapshot_t *out);

#endif /* SENSORS_H */