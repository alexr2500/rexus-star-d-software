#ifndef BME_DRIVER_H
#define BME_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* BME280, two of them on the shared sensor SPI bus:
     internal  U2    CS GPIO10   (inside the pressure vessel)
     external  J7.6  CS GPIO11   (outside, ambient)

   Both are driven through one set of functions with an instance id, so
   there is one copy of the compensation code rather than two. */

typedef enum {
    BME_INTERNAL = 0,
    BME_EXTERNAL = 1,
    BME_COUNT
} bme_id_t;

typedef struct {
    int32_t  temperature_centi_c;  /* 0.01 C   : 2150   == 21.50 C  */
    uint32_t pressure_pa;          /* Pa       : 101325 == 1 atm    */
    uint32_t humidity_centi_pct;   /* 0.01 %RH : 4523   == 45.23 %  */
} bme_sample_t;

/* Outcome of init for one device, for the POST and the bench. */
typedef enum {
    BME_POST_NOT_RUN = 0,     /* bme_driver_init() not called */
    BME_POST_OK,
    BME_POST_BUS_ERROR,       /* an SPI transaction failed */
    BME_POST_WRONG_CHIP,      /* chip_id is not 0x60: see bme_driver_chip_id() */
    BME_POST_BAD_TRIMMING,    /* dig_T1 or dig_P1 is 0x0000 or 0xFFFF: the
                                 trimming read failed */
} bme_post_t;

/* Brings up both devices. Returns the first error encountered; use
   bme_driver_present() / bme_driver_post() to find out which one answered.
   A device is accepted only if its chip ID is 0x60 AND its trimming
   parameters are sane; otherwise it is never read. */
esp_err_t bme_driver_init(void);

/* True if that device passed init: right chip ID, sane trimming. */
bool bme_driver_present(bme_id_t id);

bme_post_t  bme_driver_post(bme_id_t id);
uint8_t     bme_driver_chip_id(bme_id_t id);         /* as read at init */
const char *bme_driver_chip_name(uint8_t chip_id);   /* "BME280", "BMP280 ...", ... */

/* Plausibility limits of the Bosch self-test (datasheet section 10.2/10.3
   defaults: 0...40 C, 900...1100 hPa). Used as a POST WARNING, not a
   failure: a board on a cold pad is not a broken board. */
#define BME_PLAUSIBLE_T_MIN_CENTI_C   0
#define BME_PLAUSIBLE_T_MAX_CENTI_C   4000
#define BME_PLAUSIBLE_P_MIN_PA        90000u
#define BME_PLAUSIBLE_P_MAX_PA        110000u

bool bme_driver_plausible(int32_t temperature_centi_c, uint32_t pressure_pa);

/* Reads and compensates one device. *out is untouched on error. */
esp_err_t bme_driver_read(bme_id_t id, bme_sample_t *out);

#endif /* BME_DRIVER_H */