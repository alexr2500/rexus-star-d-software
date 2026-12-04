#ifndef I2C_INTERFACE_H
#define I2C_INTERFACE_H

#include <stdint.h>
#include "esp_err.h"

/* I2C bus and the one device on it: the Sensirion SLF3S-1300F liquid flow
   sensor, off-board on J10 (SDA on J10.2, SCL on J10.5).
   It is the only I2C device on this board; everything else is SPI. */

/* Brings up the bus and puts the sensor into continuous measurement. */
esp_err_t i2c_interface_init(void);

/* One measurement. Raw counts, scaled by the caller:
     flow_raw  / SLF3S_SCALE_FLOW_WATER  -> ml/min
     temp_raw  / SLF3S_SCALE_TEMP        -> degrees C
   flags carries the sensor's own status bits (air-in-line, high flow).
   Any of the three pointers may be NULL if that value is not wanted. */
esp_err_t i2c_interface_read_flow(int16_t *flow_raw,
                                  int16_t *temp_raw,
                                  uint16_t *flags);

#define SLF3S_SCALE_FLOW_WATER  500   /* counts per ml/min, water calibration */
#define SLF3S_SCALE_TEMP        200   /* counts per degree C */

/* Flag bits inside the third word, SLF3S-1300F datasheet v1.1 sections
   3.3.1 and 3.3.2. Both failure flags latch in the sensor until read, so
   a 10 Hz poll sees any event in the last 100 ms. The Pi decodes the same
   bits: raspberry_pi_software/src/stard/links/protocol.py SLF3S_FLAG_*. */
#define SLF3S_FLAG_AIR_IN_LINE  0x0001u   /* bit 0 */
#define SLF3S_FLAG_HIGH_FLOW    0x0002u   /* bit 1 -- also fires at the
                                             leading and trailing edge of
                                             a bubble */
#define SLF3S_FLAG_SMOOTHING    0x0020u   /* bit 5, exponential smoothing */

#endif /* I2C_INTERFACE_H */