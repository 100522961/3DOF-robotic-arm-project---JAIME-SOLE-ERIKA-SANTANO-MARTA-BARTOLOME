/*
 * timebase.h - 1 ms time base using Timer0
 */
#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>

void     timebase_init(void);       // starts Timer0 (call before sei())
uint32_t millis(void);              // milliseconds since power-up

#endif /* TIMEBASE_H */
