#ifndef ADC_CTRL_H
#define ADC_CTRL_H

#include <stdint.h>

void adc_init(void);
uint16_t adc_read(void);

#endif