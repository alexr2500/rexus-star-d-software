#ifndef CALIBRATION_H
#define CALIBRATION_H

/* Per-board calibration constants for the STAR-D ESP32 board.
 *
 * Every value here is a property of ONE assembled board: a resistor as
 * fitted, a sensor as soldered and mounted. None can come from a datasheet.
 * They are compile-time constants on purpose (CALIBRATION_AND_BENCH_PLAN.md
 * section 4). A value in this header shows up in a diff and cannot be lost,
 * and the board that is tested is provably the board that flies. NVS holds
 * the focus position only, because that changes in the field.
 *
 * RULES
 *   - Each value has a *_MEASURED flag. It stays 0 while the value is a
 *     nominal placeholder, and becomes 1 only together with a comment that
 *     records the measured figure, the date, the instrument and who measured
 *     it. Example of the format:
 *
 *         Measured 2026-12-05 by <name> with <meter>, 4-wire.
 *         Nominal 430 R; measured 429.6 R.
 *
 *     (Those two lines are an illustration of the format, not a
 *     measurement of this board.)
 *   - Never put a guessed value here. A plausible-looking wrong number
 *     is worse than a known placeholder, because it hides the error. While
 *     a value is unmeasured, it is the neutral one (0 offset, nominal
 *     resistor) and its flag says so.
 *   - The POST prints this list at boot (calibration_report(), see
 *     calibration.c), and the bench console's main menu shows it, so an
 *     uncalibrated board announces itself.
 *
 * STATUS (update this banner whenever a value is measured)
 *   PT100_RREF_OHMS              NOMINAL   430.0 R, BOM value, not measured
 *   PT100_WIRING                 UNCONFIRMED  2-, 3- or 4-wire: from the schematic
 *   PT100_LEAD_OHMS              NOMINAL   0.0, not measured (matters for 2-wire only)
 *   BME_INT_SELF_HEAT_C          NOMINAL   0.0, 30-minute soak not done
 *   IMU_GYRO_ZERO_RATE_*_RAW     NOMINAL   0, 60 s still measurement not done
 *   IMU_ACCEL_ZERO_G_*_RAW       NOMINAL   0, six-position measurement not done
 *   SYRINGE_POT_LOADED/INJECTED  UNSET     -1, the console's 'p' refuses to run
 *
 * The bench (ground console, screen 2) produces the IMU numbers: 'z' for the
 * gyro zero-rate, 'a' on each of the six faces for the accelerometer. It
 * prints them ready to paste here.
 */

/* ======================================================================
 * PT100 / MAX31865 (IC1)
 * ====================================================================== */

/* Reference resistor across REFIN+ / REFIN-. The RTD resistance is
 * (ADC code / 2^15) * RREF, so every PT100 reading scales linearly with this
 * number. A 1 % error here is about 2.8 C at 25 C, far more than the
 * sensor's own accuracy.
 *
 * To measure it: board powered down, meter across REFIN+ / REFIN-, 4-wire if
 * available. Record the figure, the date, the meter, who measured it, and the
 * resistor's tolerance if the BOM gives it (a 0.1 % part bounds the residual
 * error, and that bound belongs in the SED).
 *
 * NOMINAL: 430.0 R is what the code has always assumed. Not measured. */
#define PT100_RREF_OHMS             430.0f
#define PT100_RREF_MEASURED         0

/* RTD wiring: 2, 3 or 4 wires. 0 = NOT CONFIRMED.
 * CONFIRM from the board schematic. Do not infer it from the firmware: the
 * MAX31865 is configured for 2- or 4-wire (config bit 4, 3WIRE, = 0), but
 * that configuration was itself never checked against the board. */
#define PT100_WIRING                0

/* Resistance of the lead pair, subtracted from the measured RTD resistance.
 * Only a 2-wire RTD needs it: the leads then add directly, at about
 * 0.26 C per 0.1 R. Measure it with the RTD shorted out at its end.
 * In a 4-wire configuration the leads cancel and this must stay 0.0.
 * NOMINAL: 0.0, not measured. */
#define PT100_LEAD_OHMS             0.0f
#define PT100_LEAD_MEASURED         0

#if PT100_WIRING == 3
#error "3-wire RTD: the MAX31865 needs its 3WIRE bit (config bit 4) set in pt100_driver.c, and the 3-wire connection made on the board. Neither exists yet."
#endif
#if PT100_WIRING == 4 && PT100_LEAD_MEASURED
#error "4-wire RTD: the lead resistance cancels. PT100_LEAD_OHMS must stay 0.0 and PT100_LEAD_MEASURED 0."
#endif
#if PT100_WIRING != 0 && PT100_WIRING != 2 && PT100_WIRING != 3 && PT100_WIRING != 4
#error "PT100_WIRING is 0 (unconfirmed), 2, 3 or 4"
#endif

/* ======================================================================
 * BME280, internal (U4, inside the pressure vessel)
 * ====================================================================== */

/* Self-heating offset of the INTERNAL BME280, in degrees C, subtracted from
 * its temperature (sensors.c). The datasheet says the reading "depends on the
 * PCB temperature, sensor element self-heating and ambient temperature and
 * is typically above ambient", so this is positive once measured.
 *
 * To measure it: board in flight configuration, powered, 30 minutes. Record
 * the internal BME, the external BME and the PT100 together with a reference
 * thermometer in the same air. The steady-state difference (internal BME
 * minus reference) is this value.
 * NOMINAL: 0.0, not measured. An invented offset would be worse than a
 * known zero. */
#define BME_INT_SELF_HEAT_C         0.0f
#define BME_INT_SELF_HEAT_MEASURED  0

/* ======================================================================
 * LSM6DSM (U5): zero-rate and zero-g offsets, in RAW COUNTS
 * ======================================================================
 * Subtracted from the raw IMU counts in sensors.c, before anything else sees
 * them. That includes launch detection (state_machine.c), whose threshold
 * on the Z axis an uncorrected zero-g offset would shift.
 * The sensitivities are factory-trimmed and correct as configured
 * (protocol.h IMU_*_SCALE_*); only these offsets are per unit.
 */

/* Gyroscope zero-rate level, counts at 70 mdps/count. Measure with the
 * board stationary on a solid surface at a steady temperature for 60 s: the
 * bench console's 'z' does exactly that and prints these three lines.
 * NOMINAL: 0, not measured. */
#define IMU_GYRO_ZERO_RATE_X_RAW    0
#define IMU_GYRO_ZERO_RATE_Y_RAW    0
#define IMU_GYRO_ZERO_RATE_Z_RAW    0
#define IMU_GYRO_ZERO_RATE_MEASURED 0

/* Accelerometer zero-g level, counts at 0.488 mg/count. Six-position method:
 * rest the board on each face in turn, 10 s each ('a' on the bench console's
 * sensor screen). Per axis, offset = (up + down) / 2. The bench computes it
 * once both faces of an axis are recorded.
 * At +-16 g, 1 g is only ~2049 counts. Do not "correct" an offset that is
 * within the noise: 3.0 mg RMS at +-16 g, ~6 counts (the figure the
 * calibration plan quotes from the datasheet; the LSM6DSM datasheet is not
 * in "Datasheet procedures" to check it against).
 * The scale error, (up - down) / 2g - 1, is REPORTED by the bench but not
 * applied: only if it exceeded 2 % would a trim be worth adding.
 * NOMINAL: 0, not measured. */
#define IMU_ACCEL_ZERO_G_X_RAW      0
#define IMU_ACCEL_ZERO_G_Y_RAW      0
#define IMU_ACCEL_ZERO_G_Z_RAW      0
#define IMU_ACCEL_ZERO_G_MEASURED   0

/* ======================================================================
 * Syringe potentiometer (J13): the two ends of the stroke
 * ======================================================================
 * Raw 12-bit ADC counts, as in sensor_snapshot_t.pot_raw, from the
 * potentiometer bench run. They are NOT known yet. While either is -1,
 * the ground console's syringe return ('p') refuses to run.
 * Together they also give the calibrated range: the return never drives
 * the pot outside [min, max] of the two (plus SYRINGE_POT_TOLERANCE), and
 * which one is larger tells it which pump direction moves the pot which
 * way. Record the provenance as above when setting them. */
#define SYRINGE_POT_LOADED          (-1)   /* CONFIRM: plunger retracted, syringe full */
#define SYRINGE_POT_INJECTED        (-1)   /* CONFIRM: after a complete injection      */

#define SYRINGE_CALIBRATED  (SYRINGE_POT_LOADED >= 0 && SYRINGE_POT_INJECTED >= 0)

/* ---------------------------------------------------------------------- */

#include <stdbool.h>
#include <stddef.h>

/* The items above, one line each, for the POST and the bench console. */
#define CALIBRATION_ITEMS  7

/* Writes a one-line description of item i (0 .. CALIBRATION_ITEMS-1) into
   buf. Returns true if the item is measured / confirmed, false while it is
   nominal, unconfirmed or unset. */
bool calibration_describe(unsigned i, char *buf, size_t len);

/* Prints every item at boot, measured ones as info and the rest as
   warnings. Called by the POST. */
void calibration_report(void);

/* How many items are still nominal, unconfirmed or unset. 0 on a fully
   calibrated board. */
unsigned calibration_nominal_count(void);

#endif /* CALIBRATION_H */
