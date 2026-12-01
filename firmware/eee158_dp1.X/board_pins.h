#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <xc.h>

// Port A
#define PIN_LOCAL_CCW    (1UL << 0)  // PA00 (SW1) - IN, Act-LOW, Pull-up
#define PIN_LOCAL_CW     (1UL << 1)  // PA01 (SW3) - IN, Act-LOW, Pull-up
#define PIN_STAT_LED_R   (1UL << 3)  // PA03 - OUT, Act-HIGH
#define PIN_STAT_LED_G   (1UL << 6)  // PA06 - OUT, Act-HIGH
#define PIN_DRV_DIR      (1UL << 14) // PA14 - OUT
#define PIN_LED_CNANO    (1UL << 15) // PA15 - OUT, Act-LOW
#define PIN_DRV_STEP     (1UL << 20) // PA20 - OUT
#define PIN_PB_CNANO     (1UL << 23) // PA23 - IN, Act-LOW, onboard pull-up exists

// Port B
#define PIN_LOCAL_SET    (1UL << 2)  // PB02 (ADC) - IN
#define PIN_STAT_LED_B   (1UL << 3)  // PB03 - OUT, Act-HIGH
#define PIN_DRV_nTRIP    (1UL << 22) // PB22 - IN, Act-LOW
#define PIN_DRV_EN       (1UL << 23) // PB23 - OUT, Act-HIGH

void board_gpio_init(void);

#endif