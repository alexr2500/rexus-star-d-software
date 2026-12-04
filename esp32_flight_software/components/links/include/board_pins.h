/* board_pins.h — STAR-D main PCB, REXUS 38
 *
 * Source: "MAIN PCB/STAR-D-main.kicad_pcb" (KiCad 10), U3 pad -> net, read
 * 2026-12-04. Net names are the board's own. This revision supersedes the
 * VFINAL_PCB_Rexus map of 2026-11-03: three pins moved (GPIO18, 37, 46),
 * the heaters became four independent channels, the IMU interrupt was
 * dropped, and the RS-422 RO/DI swap was fixed.
 *
 * VERIFY ON HARDWARE before trusting this file: flash esp32_pinwalk_bench
 * and confirm with a meter that GPIO37 reaches J5.4 and GPIO46 reaches
 * J_HEATER3 (IMPLEMENTATION_PLAN.md section 0.4).
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "driver/gpio.h"

/* ===== REXUS flags — J4, via optocouplers on the power board ========== *
 * Power board (star-d_power, U1-U3 VO615A-4): VIN -> 1k -> LED -> REXUS
 * line; phototransistor emitter to GND, collector to the *_Opt net with a
 * 3k3 pull-up to +3.3V. A flag that is asserted lights the LED and pulls
 * the line LOW. The main board has no pull resistor of its own, so the
 * internal pull-up stays enabled for when the power board is absent.
 */
#define PIN_LO_IN              GPIO_NUM_1    /* J4.5 */
#define PIN_SOE_IN             GPIO_NUM_2    /* J4.6 */
#define PIN_SODS_IN            GPIO_NUM_14   /* J4.7 */
#define REXUS_FLAG_ACTIVE_LEVEL   0

/* ===== RS-422 to the RXSM — IC2 ISL83491, J4.1-4 ====================== *
 * Fixed on this revision: IC2.5 DI is on U0TXD, IC2.2 RO on U0RXD. (The
 * nets are named TO_RASP / FROM_RASP on the schematic; they go to IC2, not
 * to the Pi.) ~RE is tied low and DE high: always receiving, always
 * driving, no transmit-enable for software to control.
 * NOTE: the ROM prints its boot banner on U0TXD at every reset, so the
 * ground decoder will see a burst of non-frame bytes after each reboot.
 * The sync bytes and CRC already reject it.
 */
#define PIN_RS422_TX           GPIO_NUM_43   /* U0TXD -> IC2.5 DI */
#define PIN_RS422_RX           GPIO_NUM_44   /* U0RXD <- IC2.2 RO */

/* ===== sensor SPI bus — ESP32 is MASTER =============================== */
#define PIN_SPI_CLK            GPIO_NUM_13
#define PIN_SPI_MOSI           GPIO_NUM_17
#define PIN_SPI_MISO           GPIO_NUM_45   /* REVIEW: GPIO45 is the VDD_SPI
                                              * strap. It relies on its internal
                                              * pull-down at reset, with every
                                              * CS idle. */
#define PIN_CS_ABP             GPIO_NUM_9    /* J3.5 */
#define PIN_CS_BME_ONCHIP      GPIO_NUM_10   /* U4   */
#define PIN_CS_BME_OFFCHIP     GPIO_NUM_11   /* J2.6 */
#define PIN_CS_LSM6DSM         GPIO_NUM_12   /* U5   */
#define PIN_CS_MAX31865        GPIO_NUM_21   /* IC1  */
/* U5 INT1/INT2 are unconnected on this board: the IMU is polled. */

/* ===== I2C — SLF3S flow sensor, J10, the only I2C device ============== */
#define PIN_I2C_SCL            GPIO_NUM_3    /* J10.5, 4k7 pull-up R11 */
#define PIN_I2C_SDA            GPIO_NUM_7    /* J10.2, 4k7 pull-up R13 */

/* ===== Pi SPI link — J5, ESP32 is SLAVE. NOTE GPIO37, NOT GPIO46. ===== */
#define PIN_RASP_CS            GPIO_NUM_34   /* J5.1 */
#define PIN_RASP_CLK           GPIO_NUM_35   /* J5.2 */
#define PIN_RASP_MOSI          GPIO_NUM_36   /* J5.3 */
#define PIN_RASP_MISO          GPIO_NUM_37   /* J5.4 */
#define PIN_RASP_HANDSHAKE     (-1)          /* J5 has 4 pins. None spare.
                                              * It has no ground pin either:
                                              * the return path runs through
                                              * another cable. */

/* ===== pump / syringe — TMC2209 IC4, J14, bipolar NEMA 8, +7V rail ==== */
#define PIN_STEP_M1            GPIO_NUM_5    /* IC4.16 STEP */
#define PIN_DIR_M1             GPIO_NUM_6    /* IC4.19 DIR  */
#define PIN_EN_STEPPERS        GPIO_NUM_8    /* IC4.2  ENN  */
#define STEPPER_ENABLE_LEVEL   0             /* ENN is ACTIVE LOW */

/* ===== focus Z-axis — ULN2003 IC3, J12, 28BYJ-48 unipolar, +5V rail === *
 * No enable pin: a coil stays energised while its input is high.
 * GPIO39-42 are the JTAG pins, so hardware JTAG is unavailable; debug
 * over USB Serial/JTAG. */
#define PIN_FOCUS_COIL_A       GPIO_NUM_42   /* MTMS -> IC3.1 -> J12.1 */
#define PIN_FOCUS_COIL_B       GPIO_NUM_41   /* MTDI -> IC3.2 -> J12.2 */
#define PIN_FOCUS_COIL_C       GPIO_NUM_40   /* MTDO -> IC3.3 -> J12.3 */
#define PIN_FOCUS_COIL_D       GPIO_NUM_39   /* MTCK -> IC3.4 -> J12.4 */

/* ===== four independent MOSFET channels ================================ *
 * Qn = IRLML6344, 100R series gate resistor R_Gn, 100k pull-down R_PDn,
 * so every channel is OFF while the pin is high-impedance at reset.
 * Load is between +5V and the drain, on J_HEATERn.
 */
#define PIN_MOSFET_CH1         GPIO_NUM_18   /* Q1 -> J_HEATER1 */
#define PIN_MOSFET_CH2         GPIO_NUM_33   /* Q2 -> J_HEATER2 */
#define PIN_MOSFET_CH3         GPIO_NUM_46   /* Q3 -> J_HEATER3 (GPIO46 is a
                                              * strap; R_PD3 holds it low) */
#define PIN_MOSFET_CH4         GPIO_NUM_38   /* Q4 -> J_HEATER4 */
#define HEATER_ACTIVE_LEVEL    1             /* N-MOSFET: high = conducting */

/* Two of the four channels drive the microscope LEDs, not heaters. The
 * schematic labels all four HEATER_n, so which two is NOT KNOWN yet.
 *
 * Set these to the channel number (1-4) once esp32_pwm_bench has shown
 * which channel lights which LED (IMPLEMENTATION_PLAN.md section 3.4).
 * 0 means "not identified": the channel is then driven as a heater, and
 * the ground console's b/l commands refuse to run.
 *
 * WARNING: until this is done, all four channels switch on together
 * whenever the thermal loop heats -- LEDs included. Do not leave a
 * fluorescent sample under that for long.
 */
#define LED_BRIGHTFIELD_CHANNEL    0
#define LED_FLUORESCENCE_CHANNEL   0

_Static_assert(LED_BRIGHTFIELD_CHANNEL >= 0 && LED_BRIGHTFIELD_CHANNEL <= 4,
               "LED_BRIGHTFIELD_CHANNEL must be 0 (unassigned) or 1-4");
_Static_assert(LED_FLUORESCENCE_CHANNEL >= 0 && LED_FLUORESCENCE_CHANNEL <= 4,
               "LED_FLUORESCENCE_CHANNEL must be 0 (unassigned) or 1-4");
_Static_assert(LED_BRIGHTFIELD_CHANNEL == 0
               || LED_BRIGHTFIELD_CHANNEL != LED_FLUORESCENCE_CHANNEL,
               "the two LEDs cannot share one MOSFET channel");

/* ===== potentiometer — J13, 1k series R14, 100n C26 to GND ============ */
#define PIN_POT_ADC            GPIO_NUM_4
#define POT_ADC_UNIT           ADC_UNIT_1
#define POT_ADC_CHANNEL        ADC_CHANNEL_3  /* GPIO4 = ADC1_CH3 on the S3 */

/* No status LEDs on this revision. */

#endif /* BOARD_PINS_H */
