/* Host-test stand-in for esp_log.h. Silent unless HOST_TEST_VERBOSE. */
#ifndef ESP_LOG_H
#define ESP_LOG_H

#include <stdio.h>

#ifdef HOST_TEST_VERBOSE
#define HOST_LOG_(lvl, tag, fmt, ...) printf("  [" lvl " %s] " fmt "\n", tag, ##__VA_ARGS__)
#else
/* Never prints, but still references every argument (no unused-variable
   warnings) and lets gcc check the format string against them. */
#define HOST_LOG_(lvl, tag, fmt, ...) \
    do { (void)(tag); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#endif

#define ESP_LOGE(tag, fmt, ...) HOST_LOG_("E", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) HOST_LOG_("W", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) HOST_LOG_("I", tag, fmt, ##__VA_ARGS__)

#endif
