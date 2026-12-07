#ifndef GROUND_CONSOLE_H
#define GROUND_CONSOLE_H

#include <stdbool.h>
#include "protocol.h"

/* Ground console = the integration bench: what an operator sees with the
 * ESP plugged into a PC (idf.py monitor on the USB Serial/JTAG port). It is
 * the last thing touched before the board goes into the vessel.
 * Compiled into the flight firmware: there is no separate bench project and
 * no reflash between integration and flight, so the bench exercises the
 * real drivers and the real motion code, not a copy.
 *
 * Completely inert in flight. Two independent conditions, both required:
 *   - mode is SU or NG                         (ground modes only)
 *   - flight has never been confirmed this boot (never after LO)
 * plus a PC actually attached (usb_serial_jtag_is_connected()).
 * The first cycle that sees flight confirmed latches a lockout: any ground
 * focus move or syringe return is stopped and the reader task deletes
 * itself. Nothing reopens it but a reboot.
 *
 * The reader task only turns bytes into key events. Every key is ACTED ON
 * in the main loop, by ground_console_service(), which owns the mode and the
 * flight flag -- so nothing can slip in between the gate check and the
 * lockout.
 *
 * SCREENS (CALIBRATION_AND_BENCH_PLAN.md section 5). It starts at the main
 * menu. Redrawn in place, never scrolled: needs a terminal >= 80 x 24.
 *
 *   MAIN      1 motors   2 sensors   + the calibration status (calibration.h)
 *   MOTORS    focus (28BYJ-48, J12) and syringe (TMC2209, J14)
 *               up/down     fine step   = f+ / f-   (FOCUS_FINE_STEPS)
 *               right/left  coarse step = F+ / F-   (FOCUS_COARSE_STEPS)
 *               0           this position is zero = f0   (press twice)
 *               s           store as the focus position = fs (press twice)
 *               g           go to the stored position = fg
 *               p           syringe back to its loaded position, in short
 *                           bursts checked against the pot (syringe.h)
 *             typed lines still work, for terminals that send no escape
 *             sequences: f+ f- F+ F- f0 fs fg fz off help
 *   SENSORS   live table at 1 Hz: PT100 (with R and ADC code), both BMEs,
 *             their spread, IMU in g / dps and |a|, pot, flow
 *               z           gyro zero-rate, 60 s still -> calibration.h lines
 *               a           accel average, 10 s, one face of the six-position
 *                           method; the zero-g lines once all six are done
 *
 *   Every screen:  q back to the main menu (on the main menu: a reminder,
 *                  never an exit -- there is no way back without a reset)
 *                  ? help    v ESP logs on/off (OFF by default)
 *                  x stop every move (focus and syringe)
 *
 * The 0 and s keys write NVS (the coordinate zero, the in-flight return
 * target), so they take a second press within 3 s. The typed f0 / fs are
 * deliberate enough and act at once, as before.
 *
 * Integration sequence (SED operational sequence):
 *   0 0 (once, stage on its support) -> focus with the arrows -> s s -> fz
 */

/* Installs the USB Serial/JTAG driver, routes the console through it,
   starts the reader task, turns the ESP logs off and shows the main menu.
   Call once, after focus_init() and the POST (whose report stays on screen
   above the menu). */
void ground_console_init(void);

/* Call once per control cycle from the main loop. Acts on the keys typed
   since the last cycle, steps a running syringe return or measurement,
   redraws, and latches the lockout the first time flight_confirmed is
   true. */
void ground_console_service(software_mode_t mode, bool flight_confirmed);

#endif /* GROUND_CONSOLE_H */
