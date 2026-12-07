#ifndef I2C_INTERFACE_H
#define I2C_INTERFACE_H

#include <stdint.h>
#include "esp_err.h"
#include "protocol.h"   /* SLF3S_SCALE_FACTOR: the one flow scale */

/* I2C bus and the one device on it: the Sensirion SLF3S-0600F liquid flow
   sensor, off-board on J10 (SDA on J10.2, SCL on J10.5).
   It is the only I2C device on this board; everything else is SPI.

   This driver was written against the SLF3S-1300F datasheet v1.1 (the
   only SLF3S datasheet in "Datasheet procedures"). The command codes,
   the temperature scale and the flag bits below come from it and have
   NOT been checked against the 0600F datasheet. The flow scale has
   already been shown to differ -- see SLF3S_SCALE_FACTOR in protocol.h. */

/* Brings up the bus and puts the sensor into continuous measurement.
   Logs a warning while protocol.h's SLF3S_SCALE_FACTOR_VERIFIED is 0. */
esp_err_t i2c_interface_init(void);

/* One measurement. Raw counts, scaled by the caller:
     flow_raw  / SLF3S_SCALE_FACTOR  -> ml/min   (protocol.h; 1300F value!)
     temp_raw  / SLF3S_SCALE_TEMP    -> degrees C
   flags carries the sensor's own status bits (air-in-line, high flow).
   Any of the three pointers may be NULL if that value is not wanted. */
esp_err_t i2c_interface_read_flow(int16_t *flow_raw,
                                  int16_t *temp_raw,
                                  uint16_t *flags);

#define SLF3S_SCALE_TEMP        200   /* counts per degree C (1300F datasheet) */

/* Flag bits inside the third word, SLF3S-1300F datasheet v1.1 sections
   3.3.1 and 3.3.2 (bit 0 air-in-line, bit 1 high flow, as the plan's
   SLF3x reading also has it). Both failure flags latch in the sensor until read, so
   a 10 Hz poll sees any event in the last 100 ms. The Pi decodes the same
   bits: raspberry_pi_software/src/stard/links/protocol.py SLF3S_FLAG_*. */
#define SLF3S_FLAG_AIR_IN_LINE  0x0001u   /* bit 0 */
#define SLF3S_FLAG_HIGH_FLOW    0x0002u   /* bit 1 -- also fires at the
                                             leading and trailing edge of
                                             a bubble */
#define SLF3S_FLAG_SMOOTHING    0x0020u   /* bit 5, exponential smoothing */

#endif /* I2C_INTERFACE_H */