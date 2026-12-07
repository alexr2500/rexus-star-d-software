#ifndef PT100_DRIVER_H
#define PT100_DRIVER_H

#include <stdint.h>
#include "esp_err.h"

/* MAX31865 (IC1) + PT100, on the shared sensor SPI bus.
 *
 * The board-specific numbers (reference resistor, lead resistance) are not
 * in this driver. They are per-board calibration constants in
 * main/calibration.h, passed in at init, so this file stays the same for
 * every board and the host tests can drive it with any value. */

/* rref_ohms: the reference resistor as fitted (calibration.h PT100_RREF_OHMS).
   lead_ohms: lead-pair resistance subtracted from the RTD resistance; 0 for a
              4-wire RTD (calibration.h PT100_LEAD_OHMS). */
esp_err_t pt100_driver_init(float rref_ohms, float lead_ohms);

/* Temperature in hundredths of a degree C (2150 == 21.50 C), matching the
   raw units used in telemetry and temperature_control.c.
   Returns ESP_OK only when the MAX31865 reports no fault AND the result
   is inside the sensor's valid range. On any error *out is untouched. */
esp_err_t pt100_driver_read(int16_t *out_centi_c);

/* Last fault byte read from register 0x07. Zero when healthy. For
   telemetry and ground diagnosis only; pt100_driver_read already acts
   on it. */
uint8_t pt100_driver_last_fault(void);

/* The 15-bit ADC code of the last read whose fault bit was clear, whether
   or not it then converted to a plausible temperature. 0 after a fault or a
   bus error. For the bench: a wrong RREF gives a plausible temperature from
   a correct code, and it can only be seen with both on screen. */
uint16_t pt100_driver_last_adc(void);

/* ---- the conversion, pure functions (no bus), host-tested ---------------- */

/* R_RTD = (ADC code / 2^15) * RREF  (MAX31865), minus the lead resistance. */
float pt100_ohms_from_adc(uint16_t adc15, float rref_ohms, float lead_ohms);

/* Inverse Callendar-Van Dusen, T >= 0 C branch (exact quadratic root).
   ESP_FAIL outside the plausibility band; *out untouched then. */
esp_err_t pt100_centi_c_from_ohms(float ohms, int16_t *out_centi_c);

#endif /* PT100_DRIVER_H */
