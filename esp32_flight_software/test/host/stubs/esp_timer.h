/* Host-test stand-in for esp_timer.h: time is whatever the test says. */
#ifndef ESP_TIMER_H
#define ESP_TIMER_H

#include <stdint.h>

extern int64_t fake_now_us;

static inline int64_t esp_timer_get_time(void) { return fake_now_us; }

#endif
