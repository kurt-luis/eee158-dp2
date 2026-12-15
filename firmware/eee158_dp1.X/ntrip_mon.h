#ifndef NTRIP_MON_H
#define NTRIP_MON_H

#include <stdint.h>

#define TEST_NTRIP_LOOPBACK   1

#define NTRIP_THIGH_MIN_TICKS 678U
#define NTRIP_THIGH_MAX_TICKS 749U
#define NTRIP_TLOW_MIN_TICKS  339U
#define NTRIP_TLOW_MAX_TICKS  375U
#define NTRIP_TIMEOUT_MS      10U
#define NTRIP_VALID_CYCLES    3U
#define NTRIP_FAULT_CYCLES    3U

void ntrip_mon_init(void);
uint8_t ntrip_is_tripped(void);

#endif
