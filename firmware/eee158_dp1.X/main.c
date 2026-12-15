#include <xc.h>
#include <stdint.h>
#include "board_pins.h"
#include "sys_tick.h"
#include "stepper_drive.h"
#include "adc_ctrl.h"
#include "ntrip_mon.h"
#include "usart_ui.h"
#include "i2c_ctrl.h"

#define REMOTE_DEFAULT_SPEED_PCT    50U
#define REMOTE_SPEED_MIN_PCT        0U
#define REMOTE_SPEED_MAX_PCT        100U
#define REMOTE_SPEED_STEP_PCT       10U
#define REMOTE_ESC_TIMEOUT_MS       50UL
#define REMOTE_ASCII_ESC            0x1BU
#define REMOTE_ASCII_SPACE          0x20U

typedef enum {
    MODE_TRIPPED,
    MODE_LOCAL,
    MODE_REMOTE
} system_mode_t;

typedef enum {
    MOTOR_OFF,
    MOTOR_CW,
    MOTOR_CCW
} motor_cmd_t;

typedef enum {
    LED_RGB_OFF = 0U,
    LED_RGB_GREEN = 1U,
    LED_RGB_RED = 2U,
    LED_RGB_ZERO_SPEED = 3U,
    LED_RGB_REMOTE_ABSENT = 4U,
    LED_RGB_REMOTE_PRESENT = 5U
} led_rgb_mode_t;

typedef enum {
    REMOTE_ESC_IDLE = 0U,
    REMOTE_ESC_PREFIX = 1U,
    REMOTE_ESC_FINAL = 2U,
    REMOTE_ESC_CSI_SKIP = 3U
} remote_esc_state_t;

typedef enum {
    REMOTE_KEY_NONE = 0U,
    REMOTE_KEY_LEFT = 1U,
    REMOTE_KEY_RIGHT = 2U,
    REMOTE_KEY_SPACE = 3U,
    REMOTE_KEY_UP = 4U,
    REMOTE_KEY_DOWN = 5U
} remote_key_t;

typedef struct {
    remote_esc_state_t state;
    uint32_t lastByteTick;
} remote_parser_t;

static void remote_parser_reset(remote_parser_t *parser) {
    parser->state = REMOTE_ESC_IDLE;
    parser->lastByteTick = 0UL;
}

static void remote_parser_service_timeout(remote_parser_t *parser, uint32_t currentTicks) {
    if ((parser->state != REMOTE_ESC_IDLE) &&
        ((uint32_t)(currentTicks - parser->lastByteTick) >= REMOTE_ESC_TIMEOUT_MS)) {
        parser->state = REMOTE_ESC_IDLE;
    }
}

static remote_key_t remote_parser_feed(remote_parser_t *parser, uint8_t keyByte, uint32_t currentTicks) {
    if (parser->state == REMOTE_ESC_IDLE) {
        if (keyByte == REMOTE_ASCII_ESC) {
            parser->state = REMOTE_ESC_PREFIX;
            parser->lastByteTick = currentTicks;
        } else if (keyByte == REMOTE_ASCII_SPACE) {
            return REMOTE_KEY_SPACE;
        }
        return REMOTE_KEY_NONE;
    }

    if (parser->state == REMOTE_ESC_PREFIX) {
        if ((keyByte == (uint8_t)'[') || (keyByte == (uint8_t)'O')) {
            parser->state = REMOTE_ESC_FINAL;
            parser->lastByteTick = currentTicks;
            return REMOTE_KEY_NONE;
        }
        if (keyByte == REMOTE_ASCII_ESC) {
            parser->lastByteTick = currentTicks;
            return REMOTE_KEY_NONE;
        }
        parser->state = REMOTE_ESC_IDLE;
        if (keyByte == REMOTE_ASCII_SPACE) {
            return REMOTE_KEY_SPACE;
        }
        return REMOTE_KEY_NONE;
    }

    if (parser->state == REMOTE_ESC_FINAL) {
        if (keyByte == (uint8_t)'D') {
            parser->state = REMOTE_ESC_IDLE;
            return REMOTE_KEY_LEFT;
        }
        if (keyByte == (uint8_t)'C') {
            parser->state = REMOTE_ESC_IDLE;
            return REMOTE_KEY_RIGHT;
        }
        if (keyByte == (uint8_t)'A') {
            parser->state = REMOTE_ESC_IDLE;
            return REMOTE_KEY_UP;
        }
        if (keyByte == (uint8_t)'B') {
            parser->state = REMOTE_ESC_IDLE;
            return REMOTE_KEY_DOWN;
        }
        if (keyByte == REMOTE_ASCII_ESC) {
            parser->state = REMOTE_ESC_PREFIX;
            parser->lastByteTick = currentTicks;
            return REMOTE_KEY_NONE;
        }
        if ((keyByte >= 0x21U) && (keyByte <= 0x3FU)) {
            parser->state = REMOTE_ESC_CSI_SKIP;
            parser->lastByteTick = currentTicks;
            return REMOTE_KEY_NONE;
        }
        parser->state = REMOTE_ESC_IDLE;
        if (keyByte == REMOTE_ASCII_SPACE) {
            return REMOTE_KEY_SPACE;
        }
        return REMOTE_KEY_NONE;
    }

    if (parser->state == REMOTE_ESC_CSI_SKIP) {
        if ((keyByte >= 0x21U) && (keyByte <= 0x3FU)) {
            parser->lastByteTick = currentTicks;
            return REMOTE_KEY_NONE;
        }
        if (keyByte == REMOTE_ASCII_ESC) {
            parser->state = REMOTE_ESC_PREFIX;
            parser->lastByteTick = currentTicks;
            return REMOTE_KEY_NONE;
        }
        parser->state = REMOTE_ESC_IDLE;
        if (keyByte == REMOTE_ASCII_SPACE) {
            return REMOTE_KEY_SPACE;
        }
        return REMOTE_KEY_NONE;
    }

    parser->state = REMOTE_ESC_IDLE;
    return REMOTE_KEY_NONE;
}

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

uint32_t calculate_target_speed(uint16_t adcVal) {
    if (adcVal < 128U) return 0UL;
    if (adcVal > 895U) return 1000UL;
    return 20UL + ((1000UL - 20UL) * (uint32_t)(adcVal - 128U)) / (895UL - 128UL);
}

static uint32_t calculate_remote_speed_hz(uint8_t speedPct) {
    if (speedPct == 0U) {
        return 0UL;
    }
    if (speedPct >= 100U) {
        return 1000UL;
    }
    return (uint32_t)speedPct * 10UL;
}

static void update_motor_drive(motor_cmd_t motorCmd,
                               uint32_t desiredSpeedHz,
                               uint32_t currentTicks,
                               int32_t *currentFreqHz,
                               int32_t *targetFreqHz,
                               uint32_t *lastRampTick) {
    uint8_t currentDir = (PORT_SEC_REGS->GROUP[0].PORT_OUT & PIN_DRV_DIR) ? 1U : 0U;
    uint8_t desiredDir = (motorCmd == MOTOR_CCW) ? 1U : 0U;

    if (motorCmd == MOTOR_OFF) {
        *targetFreqHz = 0;
    } else {
        if (currentDir != desiredDir) {
            *targetFreqHz = 0;

            if (*currentFreqHz == 0) {
                if (desiredDir != 0U) {
                    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_DRV_DIR;
                } else {
                    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_DRV_DIR;
                }
            }
        } else {
            *targetFreqHz = (int32_t)desiredSpeedHz;
        }
    }

    if ((uint32_t)(currentTicks - *lastRampTick) >= 20UL) {
        if (*currentFreqHz < *targetFreqHz) {
            *currentFreqHz += 10;
            if (*currentFreqHz > *targetFreqHz) {
                *currentFreqHz = *targetFreqHz;
            }
        } else if (*currentFreqHz > *targetFreqHz) {
            *currentFreqHz -= 10;
            if (*currentFreqHz < *targetFreqHz) {
                *currentFreqHz = *targetFreqHz;
            }
        }

        stepper_set_speed((*currentFreqHz > 0 && *currentFreqHz < 20) ? 0 : *currentFreqHz);
        *lastRampTick = currentTicks;
    }

    if ((motorCmd == MOTOR_OFF) && (*currentFreqHz == 0)) {
        PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;
    } else {
        PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PIN_DRV_EN;
    }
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

    system_mode_t currentMode = MODE_TRIPPED;
    motor_cmd_t motorCmd = MOTOR_OFF;

    uint32_t lastBlinkTick = 0UL;
    uint32_t lastRampTick = 0UL;
    uint32_t rgbPhaseStart = 0UL;
    led_rgb_mode_t lastRgbMode = LED_RGB_OFF;

    uint8_t sw2Last = 1U;
    uint8_t joyPushLast = 1U;
    uint16_t stableAdcVal = 0U;
    uint8_t remoteSpeedPct = REMOTE_DEFAULT_SPEED_PCT;
    remote_parser_t remoteParser;
    remote_parser_reset(&remoteParser);

    int32_t currentFreqHz = 0;
    int32_t targetFreqHz = 0;

    uint32_t initStart = sys_ticks;
    while ((uint32_t)(sys_ticks - initStart) < 5U) {
        if (!ntrip_is_tripped()) {
            currentMode = MODE_LOCAL;
            break;
        }
    }

    while (1) {
        __disable_irq();
        uint32_t currentTicks = sys_ticks;
        __enable_irq();

        uint8_t isTripped = ntrip_is_tripped();

        i2c_ctrl_service(currentTicks);

        uint8_t sw2Curr = i2c_ctrl_is_pressed(I2C_BTN_SW2);
        uint8_t joyLeftCurr = i2c_ctrl_is_pressed(I2C_BTN_JOY_LEFT);
        uint8_t joyRightCurr = i2c_ctrl_is_pressed(I2C_BTN_JOY_RIGHT);
        uint8_t joyPushCurr = i2c_ctrl_is_pressed(I2C_BTN_JOY_PUSH);

        if (isTripped) {
            currentMode = MODE_TRIPPED;
        } else if ((currentMode != MODE_TRIPPED) &&
                   (motorCmd == MOTOR_OFF) &&
                   (currentFreqHz == 0) &&
                   ((PORT_SEC_REGS->GROUP[1].PORT_OUT & PIN_DRV_EN) == 0U) &&
                   joyPushCurr && !joyPushLast &&
                   i2c_ctrl_is_only_pressed(I2C_BTN_JOY_PUSH)) {
            if (currentMode == MODE_LOCAL) {
                currentMode = MODE_REMOTE;
                remoteSpeedPct = REMOTE_DEFAULT_SPEED_PCT;
                motorCmd = MOTOR_OFF;
                remote_parser_reset(&remoteParser);
            } else {
                currentMode = MODE_LOCAL;
                motorCmd = MOTOR_OFF;
                remote_parser_reset(&remoteParser);
            }
        }

        if (currentMode != MODE_REMOTE) {
            uint16_t rawAdc = adc_read();
            uint16_t adcDiff = (rawAdc > stableAdcVal) ? (rawAdc - stableAdcVal) : (stableAdcVal - rawAdc);
            if (adcDiff >= 5U) {
                stableAdcVal = rawAdc;
            }
        }

        usart_ui_set_remote_mode((currentMode == MODE_REMOTE) ? 1U : 0U);

        if (currentMode == MODE_TRIPPED) {
            motorCmd = MOTOR_OFF;
            currentFreqHz = 0;
            targetFreqHz = 0;
            remoteSpeedPct = REMOTE_DEFAULT_SPEED_PCT;
            remote_parser_reset(&remoteParser);
            stepper_set_speed(0);

            PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;

            if ((uint32_t)(currentTicks - lastBlinkTick) >= 250UL) {
                PORT_SEC_REGS->GROUP[0].PORT_OUTTGL = PIN_LED_CNANO;
                lastBlinkTick = currentTicks;
            }

            if (sw2Curr && !sw2Last && !isTripped) {
                currentMode = MODE_LOCAL;
                PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO;
                usart_ui_set_remote_mode(0U);
            }

        } else if (currentMode == MODE_LOCAL) {
            PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO;
            remote_parser_reset(&remoteParser);

            if (sw2Curr) {
                motorCmd = MOTOR_OFF;
            } else if (joyLeftCurr && !joyRightCurr) {
                motorCmd = MOTOR_CCW;
            } else if (joyRightCurr && !joyLeftCurr) {
                motorCmd = MOTOR_CW;
            }

            update_motor_drive(motorCmd,
                               calculate_target_speed(stableAdcVal),
                               currentTicks,
                               &currentFreqHz,
                               &targetFreqHz,
                               &lastRampTick);

        } else if (currentMode == MODE_REMOTE) {
            PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO;

            if (usart_ui_is_remote_input_allowed() != 0U) {
                remote_parser_service_timeout(&remoteParser, currentTicks);
                uint8_t remoteByte = 0U;
                while (usart_ui_pop_remote_byte(&remoteByte)) {
                    remote_key_t parsedKey = remote_parser_feed(&remoteParser, remoteByte, currentTicks);
                    if (parsedKey == REMOTE_KEY_SPACE) {
                        motorCmd = MOTOR_OFF;
                    } else if (parsedKey == REMOTE_KEY_LEFT) {
                        motorCmd = MOTOR_CCW;
                    } else if (parsedKey == REMOTE_KEY_RIGHT) {
                        motorCmd = MOTOR_CW;
                    } else if (parsedKey == REMOTE_KEY_UP) {
                        if (remoteSpeedPct <= (REMOTE_SPEED_MAX_PCT - REMOTE_SPEED_STEP_PCT)) {
                            remoteSpeedPct = (uint8_t)(remoteSpeedPct + REMOTE_SPEED_STEP_PCT);
                        } else {
                            remoteSpeedPct = REMOTE_SPEED_MAX_PCT;
                        }
                    } else if (parsedKey == REMOTE_KEY_DOWN) {
                        if (remoteSpeedPct >= (REMOTE_SPEED_MIN_PCT + REMOTE_SPEED_STEP_PCT)) {
                            remoteSpeedPct = (uint8_t)(remoteSpeedPct - REMOTE_SPEED_STEP_PCT);
                        } else {
                            remoteSpeedPct = REMOTE_SPEED_MIN_PCT;
                        }
                    }
                }
            } else {
                remote_parser_reset(&remoteParser);
            }

            update_motor_drive(motorCmd,
                               calculate_remote_speed_hz(remoteSpeedPct),
                               currentTicks,
                               &currentFreqHz,
                               &targetFreqHz,
                               &lastRampTick);
        }

        usart_telemetry_t telemetry;
        uint32_t userFreqHz = (currentMode == MODE_REMOTE)
                                  ? calculate_remote_speed_hz(remoteSpeedPct)
                                  : calculate_target_speed(stableAdcVal);
        int32_t effectiveFreqHz = (currentFreqHz > 0 && currentFreqHz < 20) ? 0 : currentFreqHz;
        int8_t rampedMag = (int8_t)((effectiveFreqHz + 5L) / 10L);
        uint8_t dirIsCcw = (PORT_SEC_REGS->GROUP[0].PORT_OUT & PIN_DRV_DIR) ? 1U : 0U;
        uint8_t drvEnabled = (PORT_SEC_REGS->GROUP[1].PORT_OUT & PIN_DRV_EN) ? 1U : 0U;

        led_rgb_mode_t rgbMode = LED_RGB_OFF;
        if (currentMode == MODE_TRIPPED) {
            rgbMode = LED_RGB_OFF;
        } else if (drvEnabled != 0U) {
            rgbMode = (effectiveFreqHz == 0) ? LED_RGB_ZERO_SPEED : LED_RGB_RED;
        } else if (currentMode == MODE_REMOTE) {
            rgbMode = (usart_ui_is_present() != 0U) ? LED_RGB_REMOTE_PRESENT : LED_RGB_REMOTE_ABSENT;
        } else {
            rgbMode = LED_RGB_GREEN;
        }
        update_rgb_led(rgbMode, currentTicks, &lastRgbMode, &rgbPhaseStart);

        if (currentMode == MODE_TRIPPED) {
            telemetry.controlMode = USART_CTRL_TRIPPED;
        } else if (currentMode == MODE_REMOTE) {
            telemetry.controlMode = USART_CTRL_REMOTE;
        } else {
            telemetry.controlMode = USART_CTRL_LOCAL;
        }

        if (motorCmd == MOTOR_CW) {
            telemetry.dirSetpoint = USART_DIR_CW;
        } else if (motorCmd == MOTOR_CCW) {
            telemetry.dirSetpoint = USART_DIR_CCW;
        } else {
            telemetry.dirSetpoint = USART_DIR_OFF;
        }

        telemetry.tripReason = (currentMode == MODE_TRIPPED) ? USART_TRIP_EXTERNAL : USART_TRIP_NONE;
        telemetry.speedSetpointPct = (currentMode == MODE_REMOTE)
                                         ? remoteSpeedPct
                                         : (uint8_t)((userFreqHz + 5UL) / 10UL);

        if ((currentMode == MODE_TRIPPED) || (effectiveFreqHz == 0)) {
            telemetry.rampedSpeedPct = 0;
        } else {
            telemetry.rampedSpeedPct = dirIsCcw ? rampedMag : (int8_t)(-rampedMag);
        }

        if ((currentMode == MODE_TRIPPED) || (drvEnabled == 0U)) {
            telemetry.actualDir = USART_DIR_OFF;
        } else if (effectiveFreqHz == 0) {
            telemetry.actualDir = USART_DIR_ZERO_SPEED;
        } else {
            telemetry.actualDir = dirIsCcw ? USART_DIR_CCW : USART_DIR_CW;
        }

        telemetry.feedbackValid = 0U;
        telemetry.speedFeedbackPct = 0;

        usart_ui_update_telemetry(&telemetry);
        usart_ui_service(currentTicks);
        sw2Last = sw2Curr;
        joyPushLast = joyPushCurr;
    }
    return 0;
}
