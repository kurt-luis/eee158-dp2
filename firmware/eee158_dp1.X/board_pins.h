#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <xc.h>

#define PIN_ENCFB_PA     (1UL << 0)
#define PIN_ENCFB_PB     (1UL << 1)
#define PIN_STAT_LED_R   (1UL << 3)
#define PIN_STAT_LED_G   (1UL << 6)
#define PIN_LOCAL_CCW    (1UL << 12)
#define PIN_LOCAL_CW     (1UL << 13)
#define PIN_DRV_DIR      (1UL << 14)
#define PIN_LED_CNANO    (1UL << 15)
#define PIN_DRV_STEP     (1UL << 20)
#define PIN_PB_CNANO     (1UL << 23)

#define PIN_LOCAL_SET    (1UL << 2)
#define PIN_STAT_LED_B   (1UL << 3)
#define PIN_CDC_TX       (1UL << 8)
#define PIN_CDC_RX       (1UL << 9)
#define PIN_DRV_nTRIP    (1UL << 22)
#define PIN_DRV_EN       (1UL << 23)

void board_gpio_init(void);

#endif
