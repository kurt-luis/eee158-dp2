#ifndef SYS_TICK_H
#define SYS_TICK_H

#include <stdint.h>

extern volatile uint32_t sys_ticks;

void sys_tick_init(void);

#endif