#ifndef I2C_CTRL_H
#define I2C_CTRL_H

#include <stdint.h>

#define I2C_MCP23008_ADDR       0x24U

#define I2C_BTN_JOY_UP          (1U << 0)
#define I2C_BTN_JOY_LEFT        (1U << 1)
#define I2C_BTN_JOY_DOWN        (1U << 2)
#define I2C_BTN_JOY_RIGHT       (1U << 3)
#define I2C_BTN_JOY_PUSH        (1U << 4)
#define I2C_BTN_SW3             (1U << 5)
#define I2C_BTN_SW2             (1U << 6)
#define I2C_BTN_SW1             (1U << 7)

#define I2C_POLL_INTERVAL_MS    5UL
#define I2C_TX_TIMEOUT_MS       20UL
#define I2C_RETRY_DELAY_MS      50UL
#define I2C_DEBOUNCE_SAMPLES    6U

void i2c_ctrl_init(void);
void i2c_ctrl_service(uint32_t currentTick);
uint8_t i2c_ctrl_get_inputs(void);
uint8_t i2c_ctrl_is_pressed(uint8_t btnMask);
uint8_t i2c_ctrl_is_only_pressed(uint8_t btnMask);
uint8_t i2c_ctrl_is_ready(void);

#endif
