#include <xc.h>
#include <stdint.h>
#include "board_pins.h"
#include "sys_tick.h"
#include "stepper_drive.h"
#include "adc_ctrl.h"
#include "ntrip_mon.h"
#include "usart_ui.h"
#include "i2c_ctrl.h"

typedef enum {
    MODE_TRIPPED,
    MODE_LOCAL,
    MODE_REMOTE
} system_mode_t;

typedef enum {
    LOCAL_OFF,
    LOCAL_CW,
    LOCAL_CCW
} local_state_t;

typedef enum {
    LED_RGB_OFF = 0U,
    LED_RGB_GREEN = 1U,
    LED_RGB_RED = 2U,
    LED_RGB_ZERO_SPEED = 3U,
    LED_RGB_REMOTE_ABSENT = 4U,
    LED_RGB_REMOTE_PRESENT = 5U
} led_rgb_mode_t;

static void set_rgb_channels(uint8_t rOn, uint8_t gOn, uint8_t bOn) {
    if (rOn != 0U) {
        PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_STAT_LED_R;
    } else {
        PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_STAT_LED_R;
    }
    if (gOn != 0U) {
        PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_STAT_LED_G;
    } else {
        PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_STAT_LED_G;
    }
    if (bOn != 0U) {
        PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PIN_STAT_LED_B;
    } else {
        PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_STAT_LED_B;
    }
}

static void update_rgb_led(led_rgb_mode_t mode, uint32_t currentTicks, led_rgb_mode_t *lastMode, uint32_t *phaseStart) {
    uint8_t halfPhase = (uint8_t)(currentTicks & 1UL);

    if (mode != *lastMode) {
        *lastMode = mode;
        *phaseStart = currentTicks;
    }

    if (mode == LED_RGB_OFF) {
        set_rgb_channels(0U, 0U, 0U);
    } else if (mode == LED_RGB_GREEN) {
        set_rgb_channels(0U, 1U, 0U);
    } else if (mode == LED_RGB_RED) {
        set_rgb_channels(1U, 0U, 0U);
    } else if (mode == LED_RGB_ZERO_SPEED) {
        if ((uint32_t)(currentTicks - *phaseStart) >= 1000UL) {
            *phaseStart = currentTicks;
        }
        if ((uint32_t)(currentTicks - *phaseStart) < 750UL) {
            set_rgb_channels(1U, 0U, 0U);
        } else {
            set_rgb_channels((halfPhase == 0U) ? 1U : 0U, (halfPhase != 0U) ? 1U : 0U, 0U);
        }
    } else if (mode == LED_RGB_REMOTE_ABSENT) {
        if ((uint32_t)(currentTicks - *phaseStart) >= 1000UL) {
            *phaseStart = currentTicks;
        }
        if ((uint32_t)(currentTicks - *phaseStart) < 500UL) {
            set_rgb_channels(0U, 0U, 1U);
        } else {
            set_rgb_channels(0U, 0U, 0U);
        }
    } else if (mode == LED_RGB_REMOTE_PRESENT) {
        set_rgb_channels(0U, (halfPhase == 0U) ? 1U : 0U, (halfPhase != 0U) ? 1U : 0U);
    }
}

uint32_t calculate_target_speed(uint16_t adc_val) {
    if (adc_val < 128) return 0;
    if (adc_val > 895) return 1000;
    return 20 + ((1000UL - 20) * (adc_val - 128)) / (895 - 128);
}

void board_gpio_init(void) {
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO;

    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_STAT_LED_R | PIN_STAT_LED_G;
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_STAT_LED_B;
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_DRV_STEP | PIN_DRV_DIR;

    PORT_SEC_REGS->GROUP[0].PORT_DIRSET = PIN_STAT_LED_R | PIN_STAT_LED_G | PIN_DRV_DIR | PIN_LED_CNANO | PIN_DRV_STEP;
    PORT_SEC_REGS->GROUP[1].PORT_DIRSET = PIN_STAT_LED_B | PIN_DRV_EN;

    PORT_SEC_REGS->GROUP[0].PORT_DIRCLR = PIN_ENCFB_PA | PIN_ENCFB_PB | PIN_PB_CNANO;
    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = PIN_LOCAL_SET | PIN_DRV_nTRIP;

    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[0] = PORT_PINCFG_INEN(1);
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[1] = PORT_PINCFG_INEN(1);

    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[23] = PORT_PINCFG_INEN(1);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[22] = PORT_PINCFG_INEN(1) | PORT_PINCFG_PULLEN(1);
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_nTRIP;
}

int main(void) {
    board_gpio_init();
    sys_tick_init();
    stepper_init();
    adc_init();
    ntrip_mon_init();
    usart_ui_init();
    i2c_ctrl_init();
    __enable_irq();

    system_mode_t current_mode = MODE_TRIPPED;
    local_state_t local_state = LOCAL_OFF;

    uint32_t last_blink_tick = 0;
    uint32_t last_ramp_tick = 0;
    uint32_t rgb_phase_start = 0UL;
    led_rgb_mode_t last_rgb_mode = LED_RGB_OFF;

    uint8_t sw2_last = 1U;
    uint8_t joy_push_last = 1U;
    uint16_t stable_adc_val = 0;

    int32_t current_freq_hz = 0;
    int32_t target_freq_hz = 0;

    uint32_t init_start = sys_ticks;
    while ((uint32_t)(sys_ticks - init_start) < 5U) {
        if (!ntrip_is_tripped()) {
            current_mode = MODE_LOCAL;
            break;
        }
    }

    while (1) {
        __disable_irq();
        uint32_t current_ticks = sys_ticks;
        __enable_irq();

        uint8_t is_tripped = ntrip_is_tripped();

        uint16_t raw_adc = adc_read();
        uint16_t adc_diff = (raw_adc > stable_adc_val) ? (raw_adc - stable_adc_val) : (stable_adc_val - raw_adc);
        if (adc_diff >= 5U) {
            stable_adc_val = raw_adc;
        }

        i2c_ctrl_service(current_ticks);

        uint8_t sw2_curr = i2c_ctrl_is_pressed(I2C_BTN_SW2);
        uint8_t joy_left_curr = i2c_ctrl_is_pressed(I2C_BTN_JOY_LEFT);
        uint8_t joy_right_curr = i2c_ctrl_is_pressed(I2C_BTN_JOY_RIGHT);
        uint8_t joy_push_curr = i2c_ctrl_is_pressed(I2C_BTN_JOY_PUSH);

        if (is_tripped) {
            current_mode = MODE_TRIPPED;
        } else if ((current_mode != MODE_TRIPPED) &&
                   (local_state == LOCAL_OFF) &&
                   (current_freq_hz == 0) &&
                   ((PORT_SEC_REGS->GROUP[1].PORT_OUT & PIN_DRV_EN) == 0U) &&
                   joy_push_curr && !joy_push_last &&
                   i2c_ctrl_is_only_pressed(I2C_BTN_JOY_PUSH)) {
            if (current_mode == MODE_LOCAL) {
                current_mode = MODE_REMOTE;
            } else {
                current_mode = MODE_LOCAL;
            }
        }

        if (current_mode == MODE_TRIPPED) {
            local_state = LOCAL_OFF;
            current_freq_hz = 0;
            target_freq_hz = 0;
            stepper_set_speed(0);

            PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;

            if (current_ticks - last_blink_tick >= 250) {
                PORT_SEC_REGS->GROUP[0].PORT_OUTTGL = PIN_LED_CNANO;
                last_blink_tick = current_ticks;
            }

            if (sw2_curr && !sw2_last && !is_tripped) {
                current_mode = MODE_LOCAL;
                PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO;
            }

        } else if (current_mode == MODE_LOCAL) {
            PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO;

            if (sw2_curr) {
                local_state = LOCAL_OFF;
            } else if (joy_left_curr && !joy_right_curr) {
                local_state = LOCAL_CCW;
            } else if (joy_right_curr && !joy_left_curr) {
                local_state = LOCAL_CW;
            }

            uint8_t current_dir = (PORT_SEC_REGS->GROUP[0].PORT_OUT & PIN_DRV_DIR) ? 1 : 0;
            uint8_t desired_dir = (local_state == LOCAL_CCW) ? 1 : 0;

            if (local_state == LOCAL_OFF) {
                target_freq_hz = 0;
            } else {
                if (current_dir != desired_dir) {
                    target_freq_hz = 0;

                    if (current_freq_hz == 0) {
                        if (desired_dir) PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_DRV_DIR;
                        else             PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_DRV_DIR;
                    }
                } else {
                    target_freq_hz = calculate_target_speed(stable_adc_val);
                }
            }

            if (current_ticks - last_ramp_tick >= 20) {
                if (current_freq_hz < target_freq_hz) {
                    current_freq_hz += 10;
                    if (current_freq_hz > target_freq_hz) current_freq_hz = target_freq_hz;
                } else if (current_freq_hz > target_freq_hz) {
                    current_freq_hz -= 10;
                    if (current_freq_hz < target_freq_hz) current_freq_hz = target_freq_hz;
                }

                stepper_set_speed((current_freq_hz > 0 && current_freq_hz < 20) ? 0 : current_freq_hz);
                last_ramp_tick = current_ticks;
            }

            if (local_state == LOCAL_OFF && current_freq_hz == 0) {
                PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;
            } else {
                PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PIN_DRV_EN;
            }
        } else if (current_mode == MODE_REMOTE) {
            PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO;
            local_state = LOCAL_OFF;
            current_freq_hz = 0;
            target_freq_hz = 0;
            stepper_set_speed(0);
            PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;
        }

        usart_telemetry_t telemetry;
        uint32_t user_freq_hz = calculate_target_speed(stable_adc_val);
        int32_t effective_freq_hz = (current_freq_hz > 0 && current_freq_hz < 20) ? 0 : current_freq_hz;
        int8_t ramped_mag = (int8_t)((effective_freq_hz + 5L) / 10L);
        uint8_t dir_is_ccw = (PORT_SEC_REGS->GROUP[0].PORT_OUT & PIN_DRV_DIR) ? 1U : 0U;
        uint8_t drv_enabled = (PORT_SEC_REGS->GROUP[1].PORT_OUT & PIN_DRV_EN) ? 1U : 0U;

        led_rgb_mode_t rgb_mode = LED_RGB_OFF;
        if (current_mode == MODE_TRIPPED) {
            rgb_mode = LED_RGB_OFF;
        } else if (drv_enabled != 0U) {
            rgb_mode = (effective_freq_hz == 0) ? LED_RGB_ZERO_SPEED : LED_RGB_RED;
        } else if (current_mode == MODE_REMOTE) {
            rgb_mode = (usart_ui_is_present() != 0U) ? LED_RGB_REMOTE_PRESENT : LED_RGB_REMOTE_ABSENT;
        } else {
            rgb_mode = LED_RGB_GREEN;
        }
        update_rgb_led(rgb_mode, current_ticks, &last_rgb_mode, &rgb_phase_start);

        if (current_mode == MODE_TRIPPED) {
            telemetry.controlMode = USART_CTRL_TRIPPED;
        } else if (current_mode == MODE_REMOTE) {
            telemetry.controlMode = USART_CTRL_REMOTE;
        } else {
            telemetry.controlMode = USART_CTRL_LOCAL;
        }

        if (local_state == LOCAL_CW) {
            telemetry.dirSetpoint = USART_DIR_CW;
        } else if (local_state == LOCAL_CCW) {
            telemetry.dirSetpoint = USART_DIR_CCW;
        } else {
            telemetry.dirSetpoint = USART_DIR_OFF;
        }

        telemetry.tripReason = (current_mode == MODE_TRIPPED) ? USART_TRIP_EXTERNAL : USART_TRIP_NONE;
        telemetry.speedSetpointPct = (uint8_t)((user_freq_hz + 5UL) / 10UL);

        if ((current_mode == MODE_TRIPPED) || (effective_freq_hz == 0)) {
            telemetry.rampedSpeedPct = 0;
        } else {
            telemetry.rampedSpeedPct = dir_is_ccw ? ramped_mag : (int8_t)(-ramped_mag);
        }

        if ((current_mode == MODE_TRIPPED) || (drv_enabled == 0U)) {
            telemetry.actualDir = USART_DIR_OFF;
        } else if (effective_freq_hz == 0) {
            telemetry.actualDir = USART_DIR_ZERO_SPEED;
        } else {
            telemetry.actualDir = dir_is_ccw ? USART_DIR_CCW : USART_DIR_CW;
        }

        telemetry.feedbackValid = 0U;
        telemetry.speedFeedbackPct = 0;

        usart_ui_update_telemetry(&telemetry);
        usart_ui_service(current_ticks);
        sw2_last = sw2_curr;
        joy_push_last = joy_push_curr;
    }
    return 0;
}
