/* Host tests for the sensor chain (CALIBRATION_AND_BENCH_PLAN.md 1.2, 2.1,
 * 2.2, 6.6). Compiles the REAL bme_driver.c, pt100_driver.c, imu_driver.c,
 * sensors.c and sensor_frame.c against a fake SPI bus whose devices are set
 * up from known physical values. Then:
 *   - PT100: the inverse CVD round-trips 0 / 25 / 40 C within 0.05 C;
 *   - BME280: a BMP280 (chip ID 0x58) and all-0 / all-1 trimming are refused;
 *   - chain: one known value per channel goes driver -> sensors.c -> packed
 *     SENSOR_DATA, is decoded back with protocol.h's scales and compared with
 *     the physical truth, and the packed bytes must equal the golden vector
 *     that the Pi's test decodes (common/protocol/test_vectors/).
 * Run from esp32_flight_software/:   sh test/host/run.sh
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_pins.h"
#include "spi_interface.h"
#include "bme_driver.h"
#include "pt100_driver.h"
#include "imu_driver.h"
#include "sensors.h"
#include "sensor_frame.h"
#include "error_manager.h"
#include "i2c_interface.h"
#include "adc_driver.h"
#include "protocol.h"

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

int64_t fake_now_us;

/* ======================================================================
 * Fake SPI bus: one 256-byte register file per chip select
 * ====================================================================== */

struct fake_spi_dev { int cs; uint8_t regs[256]; };
static struct fake_spi_dev devs[64];

esp_err_t spi_interface_add_device(gpio_num_t cs, int hz, uint8_t mode,
                                   spi_device_handle_t *out)
{
    (void)hz; (void)mode;
    devs[cs].cs = (int)cs;
    *out = &devs[cs];
    return ESP_OK;
}

esp_err_t spi_device_polling_transmit(spi_device_handle_t d, spi_transaction_t *t)
{
    const uint8_t *tx = t->tx_buffer;
    uint8_t       *rx = t->rx_buffer;
    const size_t   n  = t->length / 8u;
    bool    read;
    uint8_t reg;

    if (d->cs == PIN_CS_MAX31865) {            /* bit 7 set = WRITE */
        read = !(tx[0] & 0x80u); reg = tx[0] & 0x7Fu;
    } else if (d->cs == PIN_CS_LSM6DSM) {      /* bit 7 set = read */
        read = (tx[0] & 0x80u) != 0; reg = tx[0] & 0x7Fu;
    } else {                                   /* BME280: bit 7 = RW, regs >= 0x80 */
        read = (tx[0] & 0x80u) != 0; reg = tx[0] | 0x80u;
    }
    for (size_t i = 1; i < n; i++) {
        if (read) rx[i] = d->regs[(uint8_t)(reg + i - 1)];
        else      d->regs[(uint8_t)(reg + i - 1)] = tx[i];
    }
    if (read) rx[0] = 0;
    return ESP_OK;
}

/* ---- the rest of what sensors.c touches -------------------------------- */
static uint32_t raised;
void      error_raise(uint8_t bit)   { raised |= 1u << bit; }
uint32_t  error_flags_get(void)      { return raised; }
esp_err_t i2c_interface_init(void)   { return ESP_OK; }
esp_err_t adc_driver_init(void)      { return ESP_OK; }
esp_err_t i2c_interface_read_flow(int16_t *f, int16_t *t, uint16_t *fl)
{ *f = 250; *t = 5000; *fl = 0x0020u; return ESP_OK; }
esp_err_t adc_driver_read_pot(uint16_t *raw) { *raw = 2047; return ESP_OK; }

/* ======================================================================
 * Physical truth, computed independently of the code under test
 * ====================================================================== */

/* Test trimming: plausible values for a BME280, not any board's. */
static const uint16_t T1 = 28485; static const int16_t T2 = 26735, T3 = 50;
static const uint16_t P1 = 39064;
static const int16_t  PX[9] = { 0, -10330, 3024, 7210, -120, -7, 15500, -14600, 6000 };
static const uint8_t  H1 = 75, H3 = 0; static const int16_t H2 = 362, H4 = 313, H5 = 50;
static const int8_t   H6 = 30;

/* BME280 datasheet section 8.1, double precision, transcribed. */
static double bme_truth(int32_t aT, int32_t aP, int32_t aH, double *p, double *h)
{
    double v1 = ((double)aT / 16384.0 - T1 / 1024.0) * T2;
    double v2 = ((double)aT / 131072.0 - T1 / 8192.0) * ((double)aT / 131072.0 - T1 / 8192.0) * T3;
    const double tf = (double)(int32_t)(v1 + v2), t = (v1 + v2) / 5120.0;

    v1 = tf / 2.0 - 64000.0;
    v2 = v1 * v1 * PX[6-1] / 32768.0;
    v2 = v2 + v1 * PX[5-1] * 2.0;
    v2 = v2 / 4.0 + PX[4-1] * 65536.0;
    v1 = (PX[3-1] * v1 * v1 / 524288.0 + PX[2-1] * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * P1;
    double pp = 1048576.0 - aP;
    pp = (pp - v2 / 4096.0) * 6250.0 / v1;
    v1 = PX[9-1] * pp * pp / 2147483648.0;
    v2 = pp * PX[8-1] / 32768.0;
    *p = pp + (v1 + v2 + PX[7-1]) / 16.0;

    double hh = tf - 76800.0;
    hh = (aH - (H4 * 64.0 + H5 / 16384.0 * hh))
       * (H2 / 65536.0 * (1.0 + H6 / 67108864.0 * hh * (1.0 + H3 / 67108864.0 * hh)));
    *h = hh * (1.0 - H1 * hh / 524288.0);
    return t;
}

static void put_le16(uint8_t *r, uint16_t v) { r[0] = (uint8_t)v; r[1] = (uint8_t)(v >> 8); }

static void fill_bme(uint8_t *r, uint8_t chip, uint16_t t1, uint16_t p1,
                     int32_t aT, int32_t aP, int32_t aH)
{
    memset(r, 0, 256);
    r[0xD0] = chip;
    put_le16(&r[0x88], t1); put_le16(&r[0x8A], (uint16_t)T2); put_le16(&r[0x8C], (uint16_t)T3);
    put_le16(&r[0x8E], p1);
    for (int i = 2; i <= 9; i++) put_le16(&r[0x8E + 2 * (i - 1)], (uint16_t)PX[i - 1]);
    r[0xA1] = H1;
    put_le16(&r[0xE1], (uint16_t)H2); r[0xE3] = H3;
    r[0xE4] = (uint8_t)(H4 >> 4);
    r[0xE5] = (uint8_t)(((H5 & 0x0F) << 4) | (H4 & 0x0F));
    r[0xE6] = (uint8_t)(H5 >> 4);
    r[0xE7] = (uint8_t)H6;
    r[0xF7] = (uint8_t)(aP >> 12); r[0xF8] = (uint8_t)(aP >> 4); r[0xF9] = (uint8_t)(aP << 4);
    r[0xFA] = (uint8_t)(aT >> 12); r[0xFB] = (uint8_t)(aT >> 4); r[0xFC] = (uint8_t)(aT << 4);
    r[0xFD] = (uint8_t)(aH >> 8);  r[0xFE] = (uint8_t)aH;
}

/* Inputs (from the datasheet formulas, scratch solve): internal ~24 C,
   100500 Pa, 35 %RH; external ~18 C, 101325 Pa, 50 %RH. Different on
   purpose, so swapped fields cannot pass. */
#define INT_T 531054
#define INT_P 303650
#define INT_H 26412
#define EXT_T 512233
#define EXT_P 292383
#define EXT_H 29134

static void setup_board(void)
{
    memset(devs, 0, sizeof devs);
    raised = 0;
    fill_bme(devs[PIN_CS_BME_ONCHIP].regs,  0x60, T1, P1, INT_T, INT_P, INT_H);
    fill_bme(devs[PIN_CS_BME_OFFCHIP].regs, 0x60, T1, P1, EXT_T, EXT_P, EXT_H);

    /* PT100 at 25.00 C: R = 109.7347 ohm, code round(R / 430 * 2^15) = 8362,
       in the RTD register shifted left one (bit 0 = fault, clear). */
    devs[PIN_CS_MAX31865].regs[0x01] = (uint8_t)((8362u << 1) >> 8);
    devs[PIN_CS_MAX31865].regs[0x02] = (uint8_t)((8362u << 1) & 0xFFu);

    /* IMU: gyro x/y/z then accel x/y/z, little-endian, from 0x22. */
    uint8_t *m = devs[PIN_CS_LSM6DSM].regs;
    m[0x0F] = 0x6A;
    const int16_t raw[6] = { 143, -71, 0, -41, 25, 2049 };   /* 10 dps; 1 g on z */
    for (int i = 0; i < 6; i++) put_le16(&m[0x22 + 2 * i], (uint16_t)raw[i]);
}

/* ======================================================================
 * Tests
 * ====================================================================== */

static void test_pt100_round_trip(void)
{
    printf("  PT100: inverse CVD round-trips 0 / 25 / 40 C within 0.05 C\n");
    const double T[3] = { 0.0, 25.0, 40.0 }, R[3] = { 100.000, 109.735, 115.541 };
    for (int i = 0; i < 3; i++) {
        /* the table really is the forward equation */
        NEAR(100.0 * (1 + 3.9083e-3 * T[i] - 5.775e-7 * T[i] * T[i]), R[i], 0.001);
        int16_t c = 0;
        CHECK(pt100_centi_c_from_ohms((float)R[i], &c) == ESP_OK);
        NEAR(c / 100.0, T[i], 0.05);
        /* and through the ADC code, nominal RREF */
        const uint16_t adc = (uint16_t)lround(R[i] / 430.0 * 32768.0);
        CHECK(pt100_centi_c_from_ohms(pt100_ohms_from_adc(adc, 430.0f, 0.0f), &c) == ESP_OK);
        NEAR(c / 100.0, T[i], 0.05);
    }
    NEAR(pt100_ohms_from_adc(8362, 430.0f, 0.5f), 8362.0 / 32768.0 * 430.0 - 0.5, 1e-3);
    int16_t c = 0;
    CHECK(pt100_centi_c_from_ohms(140.0f, &c) == ESP_FAIL);          /* ~103 C */
    CHECK(pt100_driver_init(0.0f, 0.0f) == ESP_ERR_INVALID_ARG);
}

static void test_bme_post(void)
{
    printf("  BME280 POST: BMP280 and bad trimming refused, settings written\n");
    setup_board();
    devs[PIN_CS_BME_ONCHIP].regs[0xD0] = 0x58;                       /* a BMP280 */
    CHECK(bme_driver_init() == ESP_ERR_NOT_FOUND);
    CHECK(bme_driver_post(BME_INTERNAL) == BME_POST_WRONG_CHIP);
    CHECK(bme_driver_chip_id(BME_INTERNAL) == 0x58);
    CHECK(strstr(bme_driver_chip_name(0x58), "BMP280") != NULL);
    CHECK(!bme_driver_present(BME_INTERNAL));
    CHECK(bme_driver_post(BME_EXTERNAL) == BME_POST_OK);
    bme_sample_t s;
    CHECK(bme_driver_read(BME_INTERNAL, &s) == ESP_ERR_INVALID_STATE);

    setup_board();
    fill_bme(devs[PIN_CS_BME_ONCHIP].regs, 0x60, 0x0000, P1, INT_T, INT_P, INT_H);
    fill_bme(devs[PIN_CS_BME_OFFCHIP].regs, 0x60, T1, 0xFFFF, EXT_T, EXT_P, EXT_H);
    CHECK(bme_driver_init() == ESP_ERR_INVALID_RESPONSE);
    CHECK(bme_driver_post(BME_INTERNAL) == BME_POST_BAD_TRIMMING);
    CHECK(bme_driver_post(BME_EXTERNAL) == BME_POST_BAD_TRIMMING);

    setup_board();
    CHECK(bme_driver_init() == ESP_OK);
    const uint8_t *r = devs[PIN_CS_BME_ONCHIP].regs;
    CHECK(r[0xF2] == 0x01 && r[0xF5] == 0x10 && r[0xF4] == 0x57);
    CHECK((r[0xF4] & 0x03u) == 0x03u);                               /* normal mode */
    CHECK(bme_driver_plausible(2500, 101325));
    CHECK(!bme_driver_plausible(4500, 101325));
    CHECK(!bme_driver_plausible(2500, 85000));
}

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static void test_chain(const char *golden_path)
{
    printf("  chain: driver -> sensors.c -> SENSOR_DATA -> decode == truth, "
           "bytes == golden vector\n");
    setup_board();
    CHECK(sensors_init());
    sensors_read();
    sensor_snapshot_t s;
    sensors_get(&s);
    CHECK(raised == 0u);
    CHECK(s.valid == (SENSOR_VALID_PT100 | SENSOR_VALID_INT_BME | SENSOR_VALID_EXT_BME
                      | SENSOR_VALID_IMU | SENSOR_VALID_SLF3S | SENSOR_VALID_POT));

    uint8_t p[LEN_SENSOR_DATA];
    sensor_frame_pack(&s, 0x00000100u, p);

    /* Decode the way the Pi does (messages.py layout, protocol.h scales). */
    double ip, ih, ep, eh;
    const double it = bme_truth(INT_T, INT_P, INT_H, &ip, &ih);
    const double et = bme_truth(EXT_T, EXT_P, EXT_H, &ep, &eh);

    NEAR((int16_t)le16(&p[0]) * BME_TEMP_SCALE_C,  et, 0.011);      /* ext temp  */
    NEAR(le16(&p[2])  * BME_PRESSURE_SCALE_PA,     ep, 3.0);        /* ext Pa    */
    NEAR(le16(&p[4])  * BME_HUMIDITY_SCALE_RH,     eh, 0.1);        /* ext %RH   */
    NEAR((int16_t)le16(&p[6]) * BME_TEMP_SCALE_C,  it, 0.011);      /* int temp  */
    NEAR(le16(&p[8])  * BME_PRESSURE_SCALE_PA,     ip, 3.0);        /* int Pa    */
    NEAR(le16(&p[10]) * BME_HUMIDITY_SCALE_RH,     ih, 0.1);        /* int %RH   */
    CHECK(le16(&p[8]) > 32767u);           /* the old int16 snapshot capped it here */
    CHECK((int16_t)le16(&p[12]) == 250);                            /* flow raw  */
    NEAR((int16_t)le16(&p[14]) * PT100_TEMP_SCALE_C, 25.0, 0.05);   /* PT100     */
    NEAR((int16_t)le16(&p[16]) * IMU_ACCEL_SCALE_MG, -41 * 0.488, 1e-3);
    NEAR((int16_t)le16(&p[20]) * IMU_ACCEL_SCALE_MG, 1000.0, 0.25); /* 1 g, mg   */
    NEAR((int16_t)le16(&p[22]) * IMU_GYRO_SCALE_MDPS, 10000.0, 35.0); /* 10 dps  */
    CHECK(((uint32_t)le16(&p[28]) | ((uint32_t)le16(&p[30]) << 16)) == 0x100u);
    CHECK(le16(&p[32]) == 0x0020u && le16(&p[34]) == 2047u);

    /* The golden vector: the Pi's test decodes these exact bytes. */
    char hex[2 * LEN_SENSOR_DATA + 1];
    for (int i = 0; i < LEN_SENSOR_DATA; i++) sprintf(&hex[2 * i], "%02x", p[i]);
    FILE *f = fopen(golden_path, "r");
    CHECK(f != NULL);
    char line[256], golden[128] = "";
    while (f && fgets(line, sizeof line, f)) {
        if (sscanf(line, "payload = %127s", golden) == 1) break;
    }
    if (f) fclose(f);
    CHECK(strcmp(hex, golden) == 0);
    if (strcmp(hex, golden) != 0) printf("    packed:  %s\n    golden:  %s\n", hex, golden);
}

int main(int argc, char **argv)
{
    printf("sensor chain host tests\n");
    test_pt100_round_trip();
    test_bme_post();
    test_chain(argc > 1 ? argv[1] : "../common/protocol/test_vectors/sensor_data_golden.txt");
    printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
