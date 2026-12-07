#include "pt100_driver.h"
#include "board_pins.h"
#include "spi_interface.h"
#include <math.h>
#include <stddef.h>

/* ---- MAX31865 register map ------------------------------------------- */
#define MAX_REG_CONFIG        0x00
#define MAX_REG_RTD_MSB       0x01
#define MAX_REG_FAULT_STATUS  0x07
#define MAX_WRITE_BIT         0x80   /* set on the address byte to write */

/* Config: VBIAS on, auto conversion, 2/4-wire, clear faults, 50 Hz filter.
   bit7 VBIAS=1, bit6 AUTO=1, bit5 1-shot=0, bit4 3WIRE=0,
   bit3:2 fault detect=00, bit1 fault clear=1, bit0 filter=1 (50 Hz).
   3WIRE=0 means a 2- or 4-wire RTD. Whether the board's RTD really is 2-
   or 4-wire is NOT CONFIRMED (calibration.h PT100_WIRING): a 2-wire RTD
   reads high by its lead resistance, about 0.26 C per 0.1 R, which is what
   PT100_LEAD_OHMS is for. A 3-wire RTD would need bit 4 set here, and
   calibration.h refuses to build with PT100_WIRING 3 until it is. */
#define MAX_CONFIG_VALUE      0xC3

/* The reference resistor is NOT here: it is a per-board calibration
   constant (main/calibration.h PT100_RREF_OHMS), passed in at init. The
   whole temperature scale is proportional to it. */
#define PT100_R0_OHMS         100.0f

/* Callendar-Van Dusen coefficients, IEC 60751. */
#define CVD_A                 3.9083e-3f
#define CVD_B                -5.775e-7f

/* Plausibility band. Anything outside is a wiring or sensor fault, not a
   temperature: the experiment lives at 18-25 C and ground ops at worst
   a few degrees either side of room temperature. */
#define PT100_MIN_CENTI_C    (-4000)   /* -40.00 C */
#define PT100_MAX_CENTI_C    ( 8500)   /*  85.00 C */

#define PT100_SPI_CLOCK_HZ    1000000  /* MAX31865 max is 5 MHz */
#define PT100_SPI_MODE        1        /* CPOL=0, CPHA=1 */

static spi_device_handle_t dev;
static uint8_t  last_fault;
static uint16_t last_adc;
static float    rref = 0.0f;       /* set by init; 0 = not initialised */
static float    lead = 0.0f;

static esp_err_t reg_write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { (uint8_t)(reg | MAX_WRITE_BIT), value };
    spi_transaction_t t = { .length = 16, .tx_buffer = tx };
    return spi_device_polling_transmit(dev, &t);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *buf, size_t n)
{
    uint8_t tx[1 + 4] = { (uint8_t)(reg & 0x7Fu) };
    uint8_t rx[1 + 4] = { 0 };
    if (n > 4) return ESP_ERR_INVALID_ARG;

    spi_transaction_t t = {
        .length    = 8u * (n + 1u),
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    esp_err_t err = spi_device_polling_transmit(dev, &t);
    if (err != ESP_OK) return err;

    for (size_t i = 0; i < n; i++) buf[i] = rx[i + 1];   /* skip the address echo */
    return ESP_OK;
}

esp_err_t pt100_driver_init(float rref_ohms, float lead_ohms)
{
    /* The MAX31865 takes an RREF from 350 R to 10 k (as the calibration
       plan quotes its datasheet). Outside that, the number is a typo, not a
       resistor. Likewise a 10 R lead resistance would be a 26 C error. */
    if (!(rref_ohms >= 350.0f && rref_ohms <= 10000.0f)) return ESP_ERR_INVALID_ARG;
    if (!(lead_ohms >= 0.0f && lead_ohms < 10.0f))       return ESP_ERR_INVALID_ARG;
    rref = rref_ohms;
    lead = lead_ohms;

    esp_err_t err = spi_interface_add_device(PIN_CS_MAX31865,
                                             PT100_SPI_CLOCK_HZ,
                                             PT100_SPI_MODE, &dev);
    if (err != ESP_OK) return err;

    return reg_write(MAX_REG_CONFIG, MAX_CONFIG_VALUE);
}

uint8_t  pt100_driver_last_fault(void) { return last_fault; }
uint16_t pt100_driver_last_adc(void)   { return last_adc; }

float pt100_ohms_from_adc(uint16_t adc15, float rref_ohms, float lead_ohms)
{
    /* MAX31865: R_RTD = (ADC code x R_REF) / 2^15. */
    return ((float)adc15 / 32768.0f) * rref_ohms - lead_ohms;
}

esp_err_t pt100_centi_c_from_ohms(float r, int16_t *out_centi_c)
{
    if (out_centi_c == NULL) return ESP_ERR_INVALID_ARG;

    /* Callendar-Van Dusen, R(T) = R0 (1 + A T + B T^2 + C (T - 100) T^3),
       with C = 0 for T >= 0 C. Above 0 C it is a quadratic, and this is its
       exact positive root -- not a linear approximation:
         T = ( -A + sqrt(A^2 - 4 B (1 - R/R0)) ) / (2 B)
       Checked against the forward equation at 0, 25 and 40 C, within
       0.05 C, by test/host/test_sensors.c.
       Below 0 C (where C != 0) it drifts slightly. The sub-zero cubic
       branch is deliberately not implemented: the experiment never goes
       there, and an untested branch is a liability. */
    const float disc = (CVD_A * CVD_A)
                     - 4.0f * CVD_B * (1.0f - r / PT100_R0_OHMS);
    if (disc < 0.0f) return ESP_FAIL;

    const float t_c = (-CVD_A + sqrtf(disc)) / (2.0f * CVD_B);

    /* Clamp BEFORE the cast. Casting a float outside int16 range is
       undefined behaviour, not a wrapped number. */
    const float centi = t_c * 100.0f;
    if (!(centi >= (float)PT100_MIN_CENTI_C)) return ESP_FAIL;   /* also NaN */
    if (centi > (float)PT100_MAX_CENTI_C)     return ESP_FAIL;

    *out_centi_c = (int16_t)centi;
    return ESP_OK;
}

esp_err_t pt100_driver_read(int16_t *out_centi_c)
{
    if (out_centi_c == NULL) return ESP_ERR_INVALID_ARG;
    if (rref == 0.0f)        return ESP_ERR_INVALID_STATE;   /* init not run */

    uint8_t rtd[2];
    esp_err_t err = reg_read(MAX_REG_RTD_MSB, rtd, 2);
    if (err != ESP_OK) {
        last_adc = 0;
        return err;
    }

    const uint16_t raw = (uint16_t)((uint16_t)rtd[0] << 8) | rtd[1];

    /* Bit 0 of the RTD register is the fault flag, NOT data. Check it
       before using the number, or a broken sensor reads as a plausible
       temperature. */
    if (raw & 0x0001u) {
        uint8_t f = 0;
        (void)reg_read(MAX_REG_FAULT_STATUS, &f, 1);
        last_fault = f;
        last_adc   = 0;
        (void)reg_write(MAX_REG_CONFIG, MAX_CONFIG_VALUE);  /* clears faults */
        return ESP_FAIL;
    }
    last_fault = 0;

    const uint16_t adc = (uint16_t)(raw >> 1);              /* 15-bit result */
    last_adc = adc;

    return pt100_centi_c_from_ohms(pt100_ohms_from_adc(adc, rref, lead), out_centi_c);
}