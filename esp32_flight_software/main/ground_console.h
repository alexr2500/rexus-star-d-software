#ifndef GROUND_CONSOLE_H
#define GROUND_CONSOLE_H

#include <stdbool.h>
#include "protocol.h"

/* Ground console: focus and lights, typed into the USB Serial/JTAG
 * console (idf.py monitor). Compiled into the flight firmware -- there is
 * no separate binary and no reflash between integration and flight.
 *
 * Completely inert in flight. Two independent conditions, both required:
 *   - mode is SU or NG                         (ground modes only)
 *   - flight has never been confirmed this boot (never after LO)
 * plus a PC actually attached (usb_serial_jtag_is_connected()).
 * The first cycle that sees flight confirmed latches a lockout: any
 * ground focus move is stopped, LEDs the console turned on go off, and
 * the reader task deletes itself. Nothing reopens it but a reboot.
 *
 * The reader task only collects text. Every command is EXECUTED in the
 * main loop, by ground_console_service(), which owns the mode and the
 * flight flag -- so a command cannot slip in between the gate check and
 * the lockout.
 *
 * Commands (one per line):
 *   ?            state: focus position, stored position, LEDs, gate
 *   help         this list
 *   f+ / f-      focus, fine step    (FOCUS_FINE_STEPS half-steps)
 *   F+ / F-      focus, coarse step  (FOCUS_COARSE_STEPS)
 *   f0           the stage is resting at its lowest position: call it 0
 *   fs           store the current position as the focus position (NVS)
 *   fg           go to the stored focus position
 *   fz           go to the lowest position (0): the launch position
 *   b <0-100>    brightfield LED duty, %
 *   l <0-100>    fluorescence LED duty, %
 *   off          both LEDs to 0, focus stopped, coils released
 * Every command answers with the resulting state, including the
 * potentiometer reading once any focus move has finished.
 *
 * Integration sequence (SED operational sequence):
 *   f0 (once, stage on its support) -> focus with f+/f-/F+/F- -> fs -> fz
 */

/* Installs the USB Serial/JTAG driver, routes the console through it, and
   starts the reader task. Call once, after focus_init(). */
void ground_console_init(void);

/* Call once per control cycle from the main loop. Runs at most one
   queued command, and latches the lockout the first time
   flight_confirmed is true. */
void ground_console_service(software_mode_t mode, bool flight_confirmed);

#endif /* GROUND_CONSOLE_H */
