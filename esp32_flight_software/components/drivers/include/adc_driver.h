#ifndef ADC_DRIVER_H
#define ADC_DRIVER_H

#include <stdint.h>
#include "esp_err.h"

/* The potentiometer on J13 (SED fig. 38): GPIO4 = ADC1 channel 3, behind
   a 1k series resistor and 100n to GND.

   RAW COUNTS, deliberately: 12-bit, 0..4095, 12 dB attenuation (full
   scale ~3.1 V). No calibration to millivolts -- the reading is a
   position, the ground converts it, and sensor calibration is out of
   scope (IMPLEMENTATION_PLAN.md). */

esp_err_t adc_driver_init(void);

/* Mean of ADC_POT_SAMPLES conversions. A single read jitters by about
   10 counts. Call from one task only: the oneshot driver is not shared. */
esp_err_t adc_driver_read_pot(uint16_t *raw_out);

#define ADC_POT_SAMPLES   16

#endif /* ADC_DRIVER_H */
