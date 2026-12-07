/* Host-test stand-in for FreeRTOS.h: the critical section sensors.c takes
   around its snapshot. Single-threaded on the host, so it does nothing. */
#ifndef FREERTOS_H
#define FREERTOS_H

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED  0
#define portENTER_CRITICAL(m)         ((void)(m))
#define portEXIT_CRITICAL(m)          ((void)(m))

#endif
