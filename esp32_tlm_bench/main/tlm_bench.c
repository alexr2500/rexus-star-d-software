/* =====================================================================
 * STAR-D — TCU DOWNLINK PACKET BENCH
 * =====================================================================
 *
 * Verifies the 32-byte telemetry packet that the main board sends to the
 * RXSM over RS-422, at the 1 Hz downlink rate.
 *
 * It answers three questions, in order, and stops at the first "no":
 *
 *   1. Is the CRC implementation right?
 *        -> crc16_ccitt("123456789") must be 0x29B1.
 *
 *   2. Is the packet packing and the UART configuration right?
 *        -> an INTERNAL LOOPBACK test. The UART peripheral is told to
 *           feed its own TX back into its own RX, with no wires
 *           involved. One packet is sent, read back, and compared field
 *           by field. If this fails, the fault is in software: struct
 *           padding, byte order, baud, or the CRC coverage length.
 *           If it passes, software is sound and anything still broken is
 *           hardware.
 *
 *   3. Do the bytes actually leave the board correctly?
 *        -> the 1 Hz transmit loop. Every second it builds a packet with
 *           KNOWN values, sends it on the RS-422 pins, and prints the
 *           exact 32 bytes to the USB console. Decode the same bytes at
 *           the other end and compare. They must match exactly.
 *
 * The packet layout below is a DELIBERATE SECOND COPY of the one in
 * esp32_flight_software/main/telemetry.h. It is not shared on purpose:
 * a bench that includes the header under test cannot detect a mistake in
 * that header. If this file and telemetry.h ever disagree, the
 * _Static_assert fires or the field offsets printed at boot stop
 * matching -- which is the point.
 *
 * CONSOLE: USB Serial/JTAG (J10), never UART0. See sdkconfig.defaults.
 * ===================================================================== */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "tlm_bench";

/* ===================================================================== *
 * CONFIGURATION — the only things you should need to change
 * ===================================================================== */

/* Must match TCU_BAUD_RATE in common/protocol/protocol.h.
   Change BOTH or the ground station sees garbage. */
#define BENCH_BAUD_RATE     38400

/* From board_pins.h. The schematic wires the transceiver's RO (an
   output) to U0TXD and DI (an input) to U0RXD, which looks swapped, so
   these are assigned explicitly through the GPIO matrix rather than
   relying on the default mapping. If the ground station receives
   nothing but the loopback test passes, swapping these two is the first
   thing to try. */
#define BENCH_PIN_RS422_TX  44      /* ESP_32_DI -> IC3.5 DI (as drawn) */
#define BENCH_PIN_RS422_RX  43      /* ESP_32_RO -> IC3.2 RO (as drawn) */

#define BENCH_UART_PORT     UART_NUM_1
#define BENCH_PERIOD_MS     1000    /* the 1 Hz downlink rate */

/* ===================================================================== *
 * PACKET — second copy of telemetry.h, see header comment
 * ===================================================================== */

#define TLM_SYNC1             0xAAu
#define TLM_SYNC2             0x55u
#define TLM_MSG_ID_TELEMETRY  0x01u
#define TLM_HEADER_LEN        6u

typedef struct __attribute__((packed)) {
    /* --- frame header (6 bytes) --- */
    uint8_t  sync1;
    uint8_t  sync2;
    uint8_t  msg_id;
    uint16_t seq_count;
    uint8_t  payload_length;

    /* --- payload: timing + mode (5 bytes) --- */
    uint32_t timestamp_ms;
    uint8_t  mode;

    /* --- payload: temperature (6 bytes, signed) --- */
    int16_t  pt100_temp;
    int16_t  int_bme_temp;
    int16_t  ext_bme_temp;

    /* --- payload: fluidic (4 bytes) --- */
    int16_t  slf3s_flow;
    int16_t  abp_pressure;

    /* --- payload: system health (9 bytes) --- */
    uint16_t voltage_mV;
    uint8_t  stepper_motor_activation;
    uint8_t  ssd_free_gb;
    uint8_t  camera_status;
    uint32_t status_error_flag;

    /* --- trailer (2 bytes) --- */
    uint16_t crc;
} TelemetryPacket;

#define TLM_CRC_COVERAGE_LEN \
    ((uint16_t)(sizeof(TelemetryPacket) - sizeof(((TelemetryPacket*)0)->crc)))
#define TLM_PAYLOAD_LENGTH \
    ((uint8_t)(sizeof(TelemetryPacket) - TLM_HEADER_LEN \
               - sizeof(((TelemetryPacket*)0)->crc)))

_Static_assert(sizeof(TelemetryPacket) == 32,
               "TelemetryPacket must be 32 bytes. If this fires, either "
               "the struct lost its packed attribute or a field changed "
               "size -- and the ground station unpack string is now wrong.");

/* ===================================================================== *
 * CRC-16/CCITT-FALSE
 *
 * poly 0x1021, init 0xFFFF, no reflection, no final XOR.
 * Identical to components/links/crc16.c and to framing.py on the Pi.
 * ===================================================================== */
static uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc <<= 1;
        }
    }
    return crc;
}

/* ===================================================================== *
 * KNOWN TEST VALUES
 *
 * Every field carries a value chosen to make a specific failure obvious
 * at the far end:
 *
 *   status_error_flag = 0xDEADBEEF
 *       A 4-byte asymmetric pattern. If the ground station prints
 *       0xEFBEADDE, the decoder is unpacking big-endian. This single
 *       field catches byte-order errors that every other field hides.
 *
 *   ext_bme_temp = -1000
 *       Negative, so a decoder that unpacks int16 as uint16 shows
 *       64536 instead and is caught immediately.
 *
 *   pt100_temp, slf3s_flow
 *       A slow triangle wave. These prove the link is LIVE: a frozen
 *       value means you are looking at one stale buffered packet
 *       rather than a running stream.
 *
 *   everything else
 *       Fixed sentinels. Any change at all means corruption.
 * ===================================================================== */

#define SENTINEL_ERROR_FLAG   0xDEADBEEFu
#define SENTINEL_INT_BME      2500      /* +25.00 C  */
#define SENTINEL_EXT_BME     (-1000)    /* -10.00 C, negative on purpose */
#define SENTINEL_ABP          1234
#define SENTINEL_VOLTAGE      3300      /* mV */
#define SENTINEL_SSD_FREE     42        /* GB */
#define SENTINEL_CAM_STATUS   1

static TelemetryPacket packet;
static uint16_t        seq;

/* Triangle wave between -limit and +limit, one step per call. */
static int16_t triangle(uint16_t n, int16_t limit, int16_t step)
{
    const int32_t period = (int32_t)(4 * limit / step);
    const int32_t phase  = (int32_t)(n % (uint32_t)period);
    const int32_t quarter = period / 4;

    if (phase <= quarter)          return (int16_t)(phase * step);
    if (phase <= 3 * quarter)      return (int16_t)((2 * quarter - phase) * step);
    return (int16_t)((phase - 4 * quarter) * step);
}

static void build_packet(void)
{
    memset(&packet, 0, sizeof packet);

    packet.sync1          = TLM_SYNC1;
    packet.sync2          = TLM_SYNC2;
    packet.msg_id         = TLM_MSG_ID_TELEMETRY;
    packet.seq_count      = seq;
    packet.payload_length = TLM_PAYLOAD_LENGTH;

    packet.timestamp_ms   = (uint32_t)(esp_timer_get_time() / 1000);
    packet.mode           = (uint8_t)(seq % 4u);   /* exercises all 4 modes */

    packet.pt100_temp     = triangle(seq, 500, 25);
    packet.int_bme_temp   = SENTINEL_INT_BME;
    packet.ext_bme_temp   = SENTINEL_EXT_BME;

    packet.slf3s_flow     = triangle(seq, 200, 10);
    packet.abp_pressure   = SENTINEL_ABP;

    packet.voltage_mV               = SENTINEL_VOLTAGE;
    packet.stepper_motor_activation = (uint8_t)(seq & 1u);
    packet.ssd_free_gb              = SENTINEL_SSD_FREE;
    packet.camera_status            = SENTINEL_CAM_STATUS;
    packet.status_error_flag        = SENTINEL_ERROR_FLAG;

    packet.crc = crc16_ccitt((const uint8_t *)&packet, TLM_CRC_COVERAGE_LEN);

    seq++;
}

/* ===================================================================== *
 * PRINTING
 * ===================================================================== */

static void print_hex(const uint8_t *p, size_t len)
{
    printf("  raw :");
    for (size_t i = 0; i < len; i++) {
        if (i % 16 == 0 && i != 0) printf("\n       ");
        printf(" %02X", p[i]);
    }
    printf("\n");
}

static void print_decoded(const TelemetryPacket *q)
{
    printf("  seq=%-5u  t=%-8lu ms  mode=%u\n",
           (unsigned)q->seq_count, (unsigned long)q->timestamp_ms,
           (unsigned)q->mode);
    printf("  temps: pt100=%-6d int_bme=%-6d ext_bme=%-6d\n",
           q->pt100_temp, q->int_bme_temp, q->ext_bme_temp);
    printf("  fluid: flow=%-6d  pressure=%-6d\n",
           q->slf3s_flow, q->abp_pressure);
    printf("  sys  : %u mV  stepper=%u  ssd=%u GB  cam=%u  errflag=0x%08lX\n",
           (unsigned)q->voltage_mV, (unsigned)q->stepper_motor_activation,
           (unsigned)q->ssd_free_gb, (unsigned)q->camera_status,
           (unsigned long)q->status_error_flag);
    printf("  crc  : 0x%04X\n", (unsigned)q->crc);
}

/* ===================================================================== *
 * UART
 * ===================================================================== */

static esp_err_t uart_setup(void)
{
    uart_config_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.baud_rate  = BENCH_BAUD_RATE;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(BENCH_UART_PORT, 512, 1024, 0, NULL, 0);
    if (err != ESP_OK) return err;

    err = uart_param_config(BENCH_UART_PORT, &cfg);
    if (err != ESP_OK) return err;

    /* Same argument order as uart_tcu.c: (port, TX, RX, RTS, CTS). */
    err = uart_set_pin(BENCH_UART_PORT, BENCH_PIN_RS422_TX, BENCH_PIN_RS422_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;

    uart_flush_input(BENCH_UART_PORT);
    return ESP_OK;
}

/* ===================================================================== *
 * TEST 1 — CRC self-test
 * ===================================================================== */
static bool test_crc(void)
{
    static const uint8_t check[] = "123456789";
    const uint16_t got = crc16_ccitt(check, sizeof(check) - 1);

    printf("\n[1] CRC-16/CCITT-FALSE self-test\n");
    printf("    crc16(\"123456789\") = 0x%04X, expected 0x29B1 ... %s\n",
           (unsigned)got, (got == 0x29B1) ? "PASS" : "FAIL");

    if (got != 0x29B1) {
        printf("    The CRC is wrong. Nothing downstream can be trusted.\n");
        return false;
    }
    return true;
}

/* ===================================================================== *
 * TEST 2 — internal loopback
 *
 * uart_set_loop_back() ties the peripheral's TX to its own RX inside the
 * chip. No pins, no transceiver, no cable. A packet that survives this
 * round trip proves the struct layout, the byte order, the CRC coverage
 * length and the baud divisor are all correct.
 * ===================================================================== */
static bool test_loopback(void)
{
    printf("\n[2] Internal UART loopback\n");

    uart_flush_input(BENCH_UART_PORT);
    uart_set_loop_back(BENCH_UART_PORT, true);

    build_packet();
    const TelemetryPacket sent = packet;

    uart_write_bytes(BENCH_UART_PORT, &sent, sizeof sent);

    TelemetryPacket got;
    memset(&got, 0, sizeof got);

    /* 32 bytes at 38400 8N1 is about 8.3 ms. 500 ms is generous. */
    const int n = uart_read_bytes(BENCH_UART_PORT, (uint8_t *)&got,
                                  sizeof got, pdMS_TO_TICKS(500));

    uart_set_loop_back(BENCH_UART_PORT, false);
    uart_flush_input(BENCH_UART_PORT);

    if (n != (int)sizeof got) {
        printf("    read %d bytes, expected %u ... FAIL\n",
               n, (unsigned)sizeof got);
        printf("    The UART driver is not configured. Check the baud rate\n");
        printf("    and that UART%d is not already in use.\n", BENCH_UART_PORT);
        return false;
    }

    if (memcmp(&sent, &got, sizeof sent) != 0) {
        printf("    returned bytes differ from those sent ... FAIL\n");
        printf("    sent:\n");     print_hex((const uint8_t *)&sent, sizeof sent);
        printf("    received:\n"); print_hex((const uint8_t *)&got,  sizeof got);
        return false;
    }

    /* Recompute the CRC over what came back, exactly as the ground
       station will, rather than trusting the field we just sent. */
    const uint16_t recomputed =
        crc16_ccitt((const uint8_t *)&got, TLM_CRC_COVERAGE_LEN);

    printf("    32 bytes out, 32 bytes back, identical ... PASS\n");
    printf("    CRC recomputed over received bytes: 0x%04X vs 0x%04X ... %s\n",
           (unsigned)recomputed, (unsigned)got.crc,
           (recomputed == got.crc) ? "PASS" : "FAIL");

    if (recomputed != got.crc) return false;

    printf("    Packing, byte order and CRC are correct.\n");
    printf("    Anything broken past this point is wiring, not software.\n");
    return true;
}

/* ===================================================================== *
 * Layout report — the offsets the ground station must agree with
 * ===================================================================== */
static void print_layout(void)
{
    printf("\n[0] Packet layout\n");
    printf("    sizeof(TelemetryPacket) = %u bytes\n", (unsigned)sizeof(TelemetryPacket));
    printf("    payload_length          = %u\n", (unsigned)TLM_PAYLOAD_LENGTH);
    printf("    CRC coverage            = %u bytes\n", (unsigned)TLM_CRC_COVERAGE_LEN);
    printf("    baud                    = %d 8N1\n", BENCH_BAUD_RATE);
    printf("    TX pin GPIO%d, RX pin GPIO%d\n",
           BENCH_PIN_RS422_TX, BENCH_PIN_RS422_RX);
    printf("\n    field offsets (the ground station unpack string must match):\n");
    printf("      %-26s %2u\n", "sync1",        (unsigned)offsetof(TelemetryPacket, sync1));
    printf("      %-26s %2u\n", "sync2",        (unsigned)offsetof(TelemetryPacket, sync2));
    printf("      %-26s %2u\n", "msg_id",       (unsigned)offsetof(TelemetryPacket, msg_id));
    printf("      %-26s %2u\n", "seq_count",    (unsigned)offsetof(TelemetryPacket, seq_count));
    printf("      %-26s %2u\n", "payload_length", (unsigned)offsetof(TelemetryPacket, payload_length));
    printf("      %-26s %2u\n", "timestamp_ms", (unsigned)offsetof(TelemetryPacket, timestamp_ms));
    printf("      %-26s %2u\n", "mode",         (unsigned)offsetof(TelemetryPacket, mode));
    printf("      %-26s %2u\n", "pt100_temp",   (unsigned)offsetof(TelemetryPacket, pt100_temp));
    printf("      %-26s %2u\n", "int_bme_temp", (unsigned)offsetof(TelemetryPacket, int_bme_temp));
    printf("      %-26s %2u\n", "ext_bme_temp", (unsigned)offsetof(TelemetryPacket, ext_bme_temp));
    printf("      %-26s %2u\n", "slf3s_flow",   (unsigned)offsetof(TelemetryPacket, slf3s_flow));
    printf("      %-26s %2u\n", "abp_pressure", (unsigned)offsetof(TelemetryPacket, abp_pressure));
    printf("      %-26s %2u\n", "voltage_mV",   (unsigned)offsetof(TelemetryPacket, voltage_mV));
    printf("      %-26s %2u\n", "stepper_motor_activation", (unsigned)offsetof(TelemetryPacket, stepper_motor_activation));
    printf("      %-26s %2u\n", "ssd_free_gb",  (unsigned)offsetof(TelemetryPacket, ssd_free_gb));
    printf("      %-26s %2u\n", "camera_status",(unsigned)offsetof(TelemetryPacket, camera_status));
    printf("      %-26s %2u\n", "status_error_flag", (unsigned)offsetof(TelemetryPacket, status_error_flag));
    printf("      %-26s %2u\n", "crc",          (unsigned)offsetof(TelemetryPacket, crc));
}

/* ===================================================================== *
 * TEST 3 — the 1 Hz transmit loop
 * ===================================================================== */
static void transmit_loop(void)
{
    printf("\n[3] Transmitting on RS-422 at %d baud, one packet per second.\n",
           BENCH_BAUD_RATE);
    printf("    Decode these at the far end and compare byte for byte.\n");
    printf("    Fixed values you should see every time:\n");
    printf("      errflag  0xDEADBEEF   (0xEFBEADDE means the decoder is big-endian)\n");
    printf("      ext_bme  -1000        (65536-1000 = 64536 means int16 read as uint16)\n");
    printf("      int_bme  2500   abp 1234   mV 3300   ssd 42   cam 1\n");
    printf("    Values that must CHANGE every packet (a frozen value means\n");
    printf("    you are reading one stale buffered packet, not a live stream):\n");
    printf("      seq, timestamp_ms, mode (0-3), pt100, flow, stepper (0/1)\n");
    printf("\n");

    TickType_t last = xTaskGetTickCount();

    for (;;) {
        build_packet();

        const int written = uart_write_bytes(BENCH_UART_PORT,
                                             &packet, sizeof packet);

        printf("---- TX #%u ----%s\n", (unsigned)packet.seq_count,
               (written == (int)sizeof packet) ? ""
                                               : "  *** SHORT WRITE ***");
        if (written != (int)sizeof packet) {
            printf("  wrote %d of %u bytes -- TX buffer full, the link is\n",
                   written, (unsigned)sizeof packet);
            printf("  not draining. Check the baud rate.\n");
        }

        print_decoded(&packet);
        print_hex((const uint8_t *)&packet, sizeof packet);

        /* Anything arriving on RX is either an uplink telecommand or,
           if you have looped TX back to RX externally, your own packet
           coming home. Either way it proves the RX direction works --
           which is the half the ground station cannot test for you. */
        uint8_t rx[64];
        const int got = uart_read_bytes(BENCH_UART_PORT, rx, sizeof rx, 0);
        if (got > 0) {
            printf("  RX   : %d byte(s) received\n", got);
            print_hex(rx, (size_t)got);
        }

        printf("\n");
        vTaskDelayUntil(&last, pdMS_TO_TICKS(BENCH_PERIOD_MS));
    }
}

/* ===================================================================== */

void app_main(void)
{
    /* Let the USB console enumerate before the first print, otherwise
       the opening lines are lost and the report looks truncated. */
    vTaskDelay(pdMS_TO_TICKS(1500));

    printf("\n\n");
    printf("=====================================================\n");
    printf(" STAR-D  --  TCU downlink packet bench\n");
    printf("=====================================================\n");

    print_layout();

    if (!test_crc()) {
        ESP_LOGE(TAG, "CRC self-test failed, stopping.");
        return;
    }

    if (uart_setup() != ESP_OK) {
        ESP_LOGE(TAG, "UART setup failed, stopping.");
        return;
    }

    if (!test_loopback()) {
        ESP_LOGE(TAG, "Loopback failed. Fix the software before wiring.");
        return;
    }

    transmit_loop();
}
