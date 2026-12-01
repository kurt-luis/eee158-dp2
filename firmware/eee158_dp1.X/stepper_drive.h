#ifndef STEPPER_DRIVE_H
#define STEPPER_DRIVE_H

#include <stdint.h>

void stepper_init(void);
void stepper_set_speed(uint32_t freq_hz);
void stepper_set_dir(uint8_t is_cw);

#endif