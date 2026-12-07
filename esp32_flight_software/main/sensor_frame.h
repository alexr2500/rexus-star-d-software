#ifndef SENSOR_FRAME_H
#define SENSOR_FRAME_H

#include <stdint.h>
#include "protocol.h"
#include "sensors.h"

/* Packs one SENSOR_DATA payload (LEN_SENSOR_DATA = 36 bytes) for the Pi.
 *
 * The layout is fixed by SENSOR_DATA_FORMAT "<hHHhHHhhhhhhhhIHH" in
 * raspberry_pi_software/src/stard/links/messages.py and by LEN_SENSOR_DATA in
 * protocol.h AND protocol.py; docs/interfaces/uart_esp32_pi.md has the table.
 * All of them change together or every row the Pi logs is nonsense.
 *
 * A pure function, separate from mode_executor.c (which sends the frame) so
 * that test/host/test_sensors.c can run the real packer at the end of the
 * real sensor chain, and pin the result against the vector the Pi's tests
 * decode: common/protocol/test_vectors/sensor_data_golden.txt. */
void sensor_frame_pack(const sensor_snapshot_t *s, uint32_t error_flags,
                       uint8_t out[LEN_SENSOR_DATA]);

#endif /* SENSOR_FRAME_H */
