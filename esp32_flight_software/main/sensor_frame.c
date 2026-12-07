#include "sensor_frame.h"

/* See sensor_frame.h. */

/* Little-endian writers. Done by hand rather than memcpy of a struct so
   the wire layout is visible here and cannot be changed by a compiler
   padding decision. */
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void put_i16(uint8_t *p, int16_t v) { put_u16(p, (uint16_t)v); }

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Fields the Pi unpacks as unsigned cannot carry SENSOR_RAW_INVALID:
   INT16_MIN would arrive as 32768, a perfectly plausible reading. Zero is
   used instead, which no real reading produces. (The pressures are already
   unsigned in the snapshot, with 0 as their sentinel.) Per-sample validity
   is NOT in this frame -- the Pi uses status_error_flag. That is an ICD
   limitation worth recording, not a bug here. */
static uint16_t as_u16(int16_t v)
{
    return (v == SENSOR_RAW_INVALID) ? 0u : (uint16_t)v;
}

void sensor_frame_pack(const sensor_snapshot_t *s, uint32_t error_flags,
                       uint8_t p[LEN_SENSOR_DATA])
{
    /* The ABP's two bytes (offset 12) went with the sensor in Dec 2026;
       everything after it moved up two, and pot_raw took the freed bytes
       at the end, so the length is still 36. */
    put_i16(&p[0],  s->ext_bme_temp);
    put_u16(&p[2],  s->ext_bme_press);           /* uint16, 2 Pa/count */
    put_u16(&p[4],  as_u16(s->ext_bme_hum));
    put_i16(&p[6],  s->int_bme_temp);
    put_u16(&p[8],  s->int_bme_press);           /* uint16, 2 Pa/count */
    put_u16(&p[10], as_u16(s->int_bme_hum));
    put_i16(&p[12], s->slf3s_flow);
    put_i16(&p[14], s->pt100_temp);
    put_i16(&p[16], s->ax);
    put_i16(&p[18], s->ay);
    put_i16(&p[20], s->az);
    put_i16(&p[22], s->gx);
    put_i16(&p[24], s->gy);
    put_i16(&p[26], s->gz);
    put_u32(&p[28], error_flags);
    /* SLF3S_FLAG_* as the sensor reported them. Zero when the sensor read
       failed, which is also "no flags" -- the Pi tells the two apart from
       ERR_BIT_SLF3S in the error word above. */
    put_u16(&p[32], (s->valid & SENSOR_VALID_SLF3S) ? s->slf3s_flags : 0u);
    /* Syringe position feedback, raw 12-bit ADC counts. The pot is the
       only record of what the syringe actually did, rather than what it
       was commanded to do. Zero when the ADC read failed -- the same
       convention as the downlink packet (sensors.h). A wiper genuinely at
       0 V reads the same; the error word has no pot bit to tell them
       apart. */
    put_u16(&p[34], (s->valid & SENSOR_VALID_POT) ? s->pot_raw : 0u);

    _Static_assert(LEN_SENSOR_DATA == 36,
                   "sensor_frame_pack writes 36 bytes: update it with LEN_SENSOR_DATA");
}
