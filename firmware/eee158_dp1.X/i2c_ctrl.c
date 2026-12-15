#include <xc.h>
#include <stdint.h>
#include "i2c_ctrl.h"
#include "board_pins.h"

#define I2C_BAUD_100KHZ_4MHZ    16U
#define I2C_MAX_BUF_LEN         4U
#define I2C_MAX_ERROR_COUNT     5U

#define MCP23008_REG_IODIR      0x00U
#define MCP23008_REG_IOCON      0x05U
#define MCP23008_REG_GPPU       0x06U
#define MCP23008_REG_GPIO       0x09U

#define MCP23008_IODIR_ALL_IN   0xFFU
#define MCP23008_GPPU_ALL_EN    0xFFU
#define MCP23008_IOCON_SEQOP    0x20U

typedef enum {
    I2C_BUS_IDLE = 0U,
    I2C_BUS_WRITE = 1U,
    I2C_BUS_READ = 2U,
    I2C_BUS_DONE = 3U,
    I2C_BUS_ERROR = 4U
} i2c_bus_state_t;

typedef enum {
    I2C_EXP_INIT_IODIR = 0U,
    I2C_EXP_INIT_GPPU = 1U,
    I2C_EXP_INIT_IOCON = 2U,
    I2C_EXP_INIT_PTR = 3U,
    I2C_EXP_POLL_WAIT = 4U,
    I2C_EXP_POLL_READ = 5U,
    I2C_EXP_REC_DISABLE = 6U,
    I2C_EXP_REC_ENABLE = 7U,
    I2C_EXP_REC_IDLE = 8U,
    I2C_EXP_REC_BACKOFF = 9U
} i2c_exp_step_t;

static volatile i2c_bus_state_t i2c_busState = I2C_BUS_IDLE;
static volatile uint8_t i2c_txBuf[I2C_MAX_BUF_LEN];
static volatile uint8_t i2c_rxBuf[I2C_MAX_BUF_LEN];
static volatile uint8_t i2c_txLen = 0U;
static volatile uint8_t i2c_txIdx = 0U;
static volatile uint8_t i2c_rxLen = 0U;
static volatile uint8_t i2c_rxIdx = 0U;

static i2c_exp_step_t i2c_expStep = I2C_EXP_INIT_IODIR;
static uint8_t i2c_stepIssued = 0U;
static uint32_t i2c_txStartTick = 0U;
static uint32_t i2c_lastPollTick = 0U;
static uint32_t i2c_recoveryTick = 0U;
static uint8_t i2c_errorCount = 0U;
static uint8_t i2c_ready = 0U;

static uint8_t i2c_debouncedMask = 0U;
static uint8_t i2c_debounceCnt[8];

static uint8_t i2c_start_write(uint8_t devAddr, const uint8_t *data, uint8_t len, uint32_t currentTick) {
    uint8_t idx = 0U;

    if ((len == 0U) || (len > I2C_MAX_BUF_LEN)) {
        return 0U;
    }
    if (SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY != 0U) {
        return 0U;
    }
    if ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_BUSSTATE_Msk) != SERCOM_I2CM_STATUS_BUSSTATE(1UL)) {
        return 0U;
    }

    for (idx = 0U; idx < len; idx++) {
        i2c_txBuf[idx] = data[idx];
    }
    i2c_txLen = len;
    i2c_txIdx = 0U;
    i2c_busState = I2C_BUS_WRITE;
    i2c_txStartTick = currentTick;

    SERCOM2_REGS->I2CM.SERCOM_INTFLAG =
        SERCOM_I2CM_INTFLAG_MB_Msk | SERCOM_I2CM_INTFLAG_SB_Msk | SERCOM_I2CM_INTFLAG_ERROR_Msk;
    SERCOM2_REGS->I2CM.SERCOM_INTENSET =
        SERCOM_I2CM_INTENSET_MB_Msk | SERCOM_I2CM_INTENSET_SB_Msk | SERCOM_I2CM_INTENSET_ERROR_Msk;
    SERCOM2_REGS->I2CM.SERCOM_ADDR = (uint32_t)((uint32_t)devAddr << 1U);
    return 1U;
}

static uint8_t i2c_start_read(uint8_t devAddr, uint8_t len, uint32_t currentTick) {
    if ((len == 0U) || (len > I2C_MAX_BUF_LEN)) {
        return 0U;
    }
    if (SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY != 0U) {
        return 0U;
    }
    if ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_BUSSTATE_Msk) != SERCOM_I2CM_STATUS_BUSSTATE(1UL)) {
        return 0U;
    }

    i2c_rxLen = len;
    i2c_rxIdx = 0U;
    i2c_busState = I2C_BUS_READ;
    i2c_txStartTick = currentTick;

    SERCOM2_REGS->I2CM.SERCOM_CTRLB &= ~SERCOM_I2CM_CTRLB_ACKACT_Msk;
    SERCOM2_REGS->I2CM.SERCOM_INTFLAG =
        SERCOM_I2CM_INTFLAG_MB_Msk | SERCOM_I2CM_INTFLAG_SB_Msk | SERCOM_I2CM_INTFLAG_ERROR_Msk;
    SERCOM2_REGS->I2CM.SERCOM_INTENSET =
        SERCOM_I2CM_INTENSET_MB_Msk | SERCOM_I2CM_INTENSET_SB_Msk | SERCOM_I2CM_INTENSET_ERROR_Msk;
    SERCOM2_REGS->I2CM.SERCOM_ADDR = (uint32_t)(((uint32_t)devAddr << 1U) | 1UL);
    return 1U;
}

static void i2c_begin_recovery(uint32_t currentTick) {
    uint8_t bitIdx = 0U;

    __disable_irq();
    SERCOM2_REGS->I2CM.SERCOM_INTENCLR =
        SERCOM_I2CM_INTENCLR_MB_Msk | SERCOM_I2CM_INTENCLR_SB_Msk | SERCOM_I2CM_INTENCLR_ERROR_Msk;
    SERCOM2_REGS->I2CM.SERCOM_INTFLAG =
        SERCOM_I2CM_INTFLAG_MB_Msk | SERCOM_I2CM_INTFLAG_SB_Msk | SERCOM_I2CM_INTFLAG_ERROR_Msk;
    NVIC_ClearPendingIRQ(SERCOM2_0_IRQn);
    NVIC_ClearPendingIRQ(SERCOM2_1_IRQn);
    NVIC_ClearPendingIRQ(SERCOM2_OTHER_IRQn);
    i2c_busState = I2C_BUS_IDLE;
    __enable_irq();

    i2c_stepIssued = 0U;
    i2c_ready = 0U;
    i2c_recoveryTick = currentTick;

    if (i2c_errorCount < I2C_MAX_ERROR_COUNT) {
        i2c_errorCount++;
    }
    if (i2c_errorCount >= I2C_MAX_ERROR_COUNT) {
        i2c_debouncedMask = 0U;
        for (bitIdx = 0U; bitIdx < 8U; bitIdx++) {
            i2c_debounceCnt[bitIdx] = 0U;
        }
    }

    i2c_expStep = I2C_EXP_REC_DISABLE;
}

static void i2c_update_debounce(uint8_t rawActive) {
    uint8_t bitIdx = 0U;

    for (bitIdx = 0U; bitIdx < 8U; bitIdx++) {
        uint8_t bitMask = (uint8_t)(1U << bitIdx);
        uint8_t rawBit = (uint8_t)(rawActive & bitMask);
        uint8_t debBit = (uint8_t)(i2c_debouncedMask & bitMask);

        if (rawBit == debBit) {
            i2c_debounceCnt[bitIdx] = 0U;
        } else {
            i2c_debounceCnt[bitIdx]++;
            if (i2c_debounceCnt[bitIdx] >= I2C_DEBOUNCE_SAMPLES) {
                if (rawBit != 0U) {
                    i2c_debouncedMask |= bitMask;
                } else {
                    i2c_debouncedMask &= (uint8_t)(~bitMask);
                }
                i2c_debounceCnt[bitIdx] = 0U;
            }
        }
    }
}

void i2c_ctrl_init(void) {
    uint8_t bitIdx = 0U;

    i2c_busState = I2C_BUS_IDLE;
    i2c_txLen = 0U;
    i2c_txIdx = 0U;
    i2c_rxLen = 0U;
    i2c_rxIdx = 0U;
    i2c_expStep = I2C_EXP_INIT_IODIR;
    i2c_stepIssued = 0U;
    i2c_txStartTick = 0U;
    i2c_lastPollTick = 0U;
    i2c_recoveryTick = 0U;
    i2c_errorCount = 0U;
    i2c_ready = 0U;
    i2c_debouncedMask = 0U;

    for (bitIdx = 0U; bitIdx < 8U; bitIdx++) {
        i2c_debounceCnt[bitIdx] = 0U;
    }

    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_SERCOM2_Msk;

    GCLK_REGS->GCLK_PCHCTRL[SERCOM2_GCLK_ID_CORE] =
        GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN_Msk;
    while ((GCLK_REGS->GCLK_PCHCTRL[SERCOM2_GCLK_ID_CORE] & GCLK_PCHCTRL_CHEN_Msk) == 0U);

    SERCOM2_REGS->I2CM.SERCOM_CTRLA = SERCOM_I2CM_CTRLA_SWRST_Msk;
    while ((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY & SERCOM_I2CM_SYNCBUSY_SWRST_Msk) != 0U);

    SERCOM2_REGS->I2CM.SERCOM_CTRLB = 0UL;
    while (SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY != 0U);

    SERCOM2_REGS->I2CM.SERCOM_BAUD = I2C_BAUD_100KHZ_4MHZ;

    PORT_SEC_REGS->GROUP[0].PORT_PMUX[6] = PORT_PMUX_PMUXE(2U) | PORT_PMUX_PMUXO(2U);
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[12] = PORT_PINCFG_INEN_Msk | PORT_PINCFG_PMUXEN_Msk;
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[13] = PORT_PINCFG_INEN_Msk | PORT_PINCFG_PMUXEN_Msk;

    SERCOM2_REGS->I2CM.SERCOM_CTRLA =
        SERCOM_I2CM_CTRLA_INACTOUT(0x2UL) |
        SERCOM_I2CM_CTRLA_MODE_I2C_MASTER |
        SERCOM_I2CM_CTRLA_SDAHOLD_75NS |
        SERCOM_I2CM_CTRLA_SPEED_SM |
        SERCOM_I2CM_CTRLA_SCLSM(0UL) |
        SERCOM_I2CM_CTRLA_ENABLE_Msk;
    while (SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY != 0U);

    SERCOM2_REGS->I2CM.SERCOM_STATUS = (uint16_t)SERCOM_I2CM_STATUS_BUSSTATE(0x01UL);
    while (SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY != 0U);

    NVIC_SetPriority(SERCOM2_0_IRQn, 3U);
    NVIC_SetPriority(SERCOM2_1_IRQn, 3U);
    NVIC_SetPriority(SERCOM2_OTHER_IRQn, 3U);
    NVIC_EnableIRQ(SERCOM2_0_IRQn);
    NVIC_EnableIRQ(SERCOM2_1_IRQn);
    NVIC_EnableIRQ(SERCOM2_OTHER_IRQn);
}

void i2c_ctrl_service(uint32_t currentTick) {
    uint8_t packet[2];
    i2c_bus_state_t busState = i2c_busState;

    if (i2c_expStep == I2C_EXP_REC_DISABLE) {
        if ((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY &
             (SERCOM_I2CM_SYNCBUSY_ENABLE_Msk | SERCOM_I2CM_SYNCBUSY_SYSOP_Msk)) != 0U) {
            return;
        }
        if ((SERCOM2_REGS->I2CM.SERCOM_CTRLA & SERCOM_I2CM_CTRLA_ENABLE_Msk) != 0U) {
            SERCOM2_REGS->I2CM.SERCOM_CTRLA &= ~SERCOM_I2CM_CTRLA_ENABLE_Msk;
            return;
        }
        SERCOM2_REGS->I2CM.SERCOM_CTRLA |= SERCOM_I2CM_CTRLA_ENABLE_Msk;
        i2c_expStep = I2C_EXP_REC_ENABLE;
        return;
    }

    if (i2c_expStep == I2C_EXP_REC_ENABLE) {
        if ((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY & SERCOM_I2CM_SYNCBUSY_ENABLE_Msk) == 0U) {
            SERCOM2_REGS->I2CM.SERCOM_STATUS = (uint16_t)SERCOM_I2CM_STATUS_BUSSTATE(0x01UL);
            i2c_expStep = I2C_EXP_REC_IDLE;
        }
        return;
    }

    if (i2c_expStep == I2C_EXP_REC_IDLE) {
        if ((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY & SERCOM_I2CM_SYNCBUSY_SYSOP_Msk) == 0U) {
            i2c_recoveryTick = currentTick;
            i2c_expStep = I2C_EXP_REC_BACKOFF;
        }
        return;
    }

    if (i2c_expStep == I2C_EXP_REC_BACKOFF) {
        if ((uint32_t)(currentTick - i2c_recoveryTick) >= I2C_RETRY_DELAY_MS) {
            i2c_busState = I2C_BUS_IDLE;
            i2c_expStep = I2C_EXP_INIT_IODIR;
            i2c_stepIssued = 0U;
            i2c_txStartTick = currentTick;
        }
        return;
    }

    if ((busState == I2C_BUS_WRITE) || (busState == I2C_BUS_READ)) {
        if ((uint32_t)(currentTick - i2c_txStartTick) >= I2C_TX_TIMEOUT_MS) {
            i2c_begin_recovery(currentTick);
        }
        return;
    }

    if (busState == I2C_BUS_ERROR) {
        i2c_begin_recovery(currentTick);
        return;
    }

    if (busState == I2C_BUS_DONE) {
        i2c_busState = I2C_BUS_IDLE;
        i2c_stepIssued = 0U;
        i2c_errorCount = 0U;
        i2c_txStartTick = currentTick;

        if (i2c_expStep == I2C_EXP_INIT_IODIR) {
            i2c_expStep = I2C_EXP_INIT_GPPU;
        } else if (i2c_expStep == I2C_EXP_INIT_GPPU) {
            i2c_expStep = I2C_EXP_INIT_IOCON;
        } else if (i2c_expStep == I2C_EXP_INIT_IOCON) {
            i2c_expStep = I2C_EXP_INIT_PTR;
        } else if (i2c_expStep == I2C_EXP_INIT_PTR) {
            i2c_ready = 1U;
            i2c_lastPollTick = currentTick;
            i2c_expStep = I2C_EXP_POLL_READ;
        } else if (i2c_expStep == I2C_EXP_POLL_READ) {
            uint8_t rawActive = (uint8_t)(~i2c_rxBuf[0]);
            i2c_update_debounce(rawActive);
            i2c_lastPollTick = currentTick;
            i2c_expStep = I2C_EXP_POLL_WAIT;
        }
    }

    if (i2c_stepIssued != 0U) {
        return;
    }

    if (i2c_expStep == I2C_EXP_POLL_WAIT) {
        if ((uint32_t)(currentTick - i2c_lastPollTick) >= I2C_POLL_INTERVAL_MS) {
            i2c_expStep = I2C_EXP_POLL_READ;
            i2c_txStartTick = currentTick;
        } else {
            return;
        }
    }

    if (i2c_expStep == I2C_EXP_INIT_IODIR) {
        packet[0] = MCP23008_REG_IODIR;
        packet[1] = MCP23008_IODIR_ALL_IN;
        if (i2c_start_write(I2C_MCP23008_ADDR, packet, 2U, currentTick) != 0U) {
            i2c_stepIssued = 1U;
        } else if ((uint32_t)(currentTick - i2c_txStartTick) >= I2C_TX_TIMEOUT_MS) {
            i2c_begin_recovery(currentTick);
        }
    } else if (i2c_expStep == I2C_EXP_INIT_GPPU) {
        packet[0] = MCP23008_REG_GPPU;
        packet[1] = MCP23008_GPPU_ALL_EN;
        if (i2c_start_write(I2C_MCP23008_ADDR, packet, 2U, currentTick) != 0U) {
            i2c_stepIssued = 1U;
        } else if ((uint32_t)(currentTick - i2c_txStartTick) >= I2C_TX_TIMEOUT_MS) {
            i2c_begin_recovery(currentTick);
        }
    } else if (i2c_expStep == I2C_EXP_INIT_IOCON) {
        packet[0] = MCP23008_REG_IOCON;
        packet[1] = MCP23008_IOCON_SEQOP;
        if (i2c_start_write(I2C_MCP23008_ADDR, packet, 2U, currentTick) != 0U) {
            i2c_stepIssued = 1U;
        } else if ((uint32_t)(currentTick - i2c_txStartTick) >= I2C_TX_TIMEOUT_MS) {
            i2c_begin_recovery(currentTick);
        }
    } else if (i2c_expStep == I2C_EXP_INIT_PTR) {
        packet[0] = MCP23008_REG_GPIO;
        if (i2c_start_write(I2C_MCP23008_ADDR, packet, 1U, currentTick) != 0U) {
            i2c_stepIssued = 1U;
        } else if ((uint32_t)(currentTick - i2c_txStartTick) >= I2C_TX_TIMEOUT_MS) {
            i2c_begin_recovery(currentTick);
        }
    } else if (i2c_expStep == I2C_EXP_POLL_READ) {
        if (i2c_start_read(I2C_MCP23008_ADDR, 1U, currentTick) != 0U) {
            i2c_stepIssued = 1U;
        } else if ((uint32_t)(currentTick - i2c_txStartTick) >= I2C_TX_TIMEOUT_MS) {
            i2c_begin_recovery(currentTick);
        }
    }
}

uint8_t i2c_ctrl_get_inputs(void) {
    return i2c_debouncedMask;
}

uint8_t i2c_ctrl_is_pressed(uint8_t btnMask) {
    return ((i2c_debouncedMask & btnMask) != 0U) ? 1U : 0U;
}

uint8_t i2c_ctrl_is_only_pressed(uint8_t btnMask) {
    return ((btnMask != 0U) && (i2c_debouncedMask == btnMask)) ? 1U : 0U;
}

uint8_t i2c_ctrl_is_ready(void) {
    return i2c_ready;
}

void SERCOM2_0_Handler(void) {
    uint16_t status = SERCOM2_REGS->I2CM.SERCOM_STATUS;

    if (i2c_busState != I2C_BUS_WRITE) {
        if ((status & (SERCOM_I2CM_STATUS_ARBLOST_Msk | SERCOM_I2CM_STATUS_BUSERR_Msk)) == 0U) {
            SERCOM2_REGS->I2CM.SERCOM_CTRLB =
                (SERCOM2_REGS->I2CM.SERCOM_CTRLB & ~SERCOM_I2CM_CTRLB_ACKACT_Msk) |
                SERCOM_I2CM_CTRLB_CMD(3UL);
        } else {
            SERCOM2_REGS->I2CM.SERCOM_INTFLAG = SERCOM_I2CM_INTFLAG_MB_Msk;
        }
        SERCOM2_REGS->I2CM.SERCOM_INTENCLR =
            SERCOM_I2CM_INTENCLR_MB_Msk | SERCOM_I2CM_INTENCLR_SB_Msk | SERCOM_I2CM_INTENCLR_ERROR_Msk;
        i2c_busState = I2C_BUS_ERROR;
        return;
    }

    if ((status & (SERCOM_I2CM_STATUS_ARBLOST_Msk |
                   SERCOM_I2CM_STATUS_BUSERR_Msk |
                   SERCOM_I2CM_STATUS_RXNACK_Msk)) != 0U) {
        if ((status & (SERCOM_I2CM_STATUS_ARBLOST_Msk | SERCOM_I2CM_STATUS_BUSERR_Msk)) == 0U) {
            SERCOM2_REGS->I2CM.SERCOM_CTRLB =
                (SERCOM2_REGS->I2CM.SERCOM_CTRLB & ~SERCOM_I2CM_CTRLB_ACKACT_Msk) |
                SERCOM_I2CM_CTRLB_CMD(3UL);
        } else {
            SERCOM2_REGS->I2CM.SERCOM_INTFLAG = SERCOM_I2CM_INTFLAG_MB_Msk;
        }
        SERCOM2_REGS->I2CM.SERCOM_INTENCLR =
            SERCOM_I2CM_INTENCLR_MB_Msk | SERCOM_I2CM_INTENCLR_SB_Msk | SERCOM_I2CM_INTENCLR_ERROR_Msk;
        i2c_busState = I2C_BUS_ERROR;
        return;
    }

    if (i2c_txIdx < i2c_txLen) {
        SERCOM2_REGS->I2CM.SERCOM_DATA = i2c_txBuf[i2c_txIdx++];
    } else {
        SERCOM2_REGS->I2CM.SERCOM_CTRLB =
            (SERCOM2_REGS->I2CM.SERCOM_CTRLB & ~SERCOM_I2CM_CTRLB_ACKACT_Msk) |
            SERCOM_I2CM_CTRLB_CMD(3UL);
        SERCOM2_REGS->I2CM.SERCOM_INTENCLR =
            SERCOM_I2CM_INTENCLR_MB_Msk | SERCOM_I2CM_INTENCLR_SB_Msk | SERCOM_I2CM_INTENCLR_ERROR_Msk;
        i2c_busState = I2C_BUS_DONE;
    }
}

void SERCOM2_1_Handler(void) {
    uint16_t status = SERCOM2_REGS->I2CM.SERCOM_STATUS;

    if ((i2c_busState != I2C_BUS_READ) ||
        ((status & (SERCOM_I2CM_STATUS_ARBLOST_Msk | SERCOM_I2CM_STATUS_BUSERR_Msk)) != 0U)) {
        SERCOM2_REGS->I2CM.SERCOM_INTFLAG = SERCOM_I2CM_INTFLAG_SB_Msk;
        SERCOM2_REGS->I2CM.SERCOM_INTENCLR =
            SERCOM_I2CM_INTENCLR_MB_Msk | SERCOM_I2CM_INTENCLR_SB_Msk | SERCOM_I2CM_INTENCLR_ERROR_Msk;
        i2c_busState = I2C_BUS_ERROR;
        return;
    }

    i2c_rxBuf[i2c_rxIdx++] = (uint8_t)(SERCOM2_REGS->I2CM.SERCOM_DATA & 0xFFU);

    if (i2c_rxIdx >= i2c_rxLen) {
        SERCOM2_REGS->I2CM.SERCOM_CTRLB =
            SERCOM_I2CM_CTRLB_ACKACT_Msk | SERCOM_I2CM_CTRLB_CMD(3UL);
        SERCOM2_REGS->I2CM.SERCOM_INTENCLR =
            SERCOM_I2CM_INTENCLR_MB_Msk | SERCOM_I2CM_INTENCLR_SB_Msk | SERCOM_I2CM_INTENCLR_ERROR_Msk;
        i2c_busState = I2C_BUS_DONE;
    } else {
        SERCOM2_REGS->I2CM.SERCOM_CTRLB = SERCOM_I2CM_CTRLB_CMD(2UL);
    }
}

void SERCOM2_OTHER_Handler(void) {
    SERCOM2_REGS->I2CM.SERCOM_STATUS =
        (uint16_t)(SERCOM_I2CM_STATUS_BUSERR_Msk |
                   SERCOM_I2CM_STATUS_ARBLOST_Msk |
                   SERCOM_I2CM_STATUS_LOWTOUT_Msk |
                   SERCOM_I2CM_STATUS_MEXTTOUT_Msk |
                   SERCOM_I2CM_STATUS_SEXTTOUT_Msk |
                   SERCOM_I2CM_STATUS_LENERR_Msk);
    SERCOM2_REGS->I2CM.SERCOM_INTFLAG = SERCOM_I2CM_INTFLAG_ERROR_Msk;
    SERCOM2_REGS->I2CM.SERCOM_INTENCLR =
        SERCOM_I2CM_INTENCLR_MB_Msk | SERCOM_I2CM_INTENCLR_SB_Msk | SERCOM_I2CM_INTENCLR_ERROR_Msk;
    i2c_busState = I2C_BUS_ERROR;
}
