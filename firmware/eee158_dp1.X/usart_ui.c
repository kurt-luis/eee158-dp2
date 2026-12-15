#include <xc.h>
#include <stdint.h>
#include "usart_ui.h"
#include "board_pins.h"

#define USART_BAUD_115200_4MHZ      35337U
#define USART_TX_BUF_SIZE           2048U
#define USART_TX_BUF_MASK           (USART_TX_BUF_SIZE - 1U)
#define USART_RX_BUF_SIZE           32U
#define USART_RX_BUF_MASK           (USART_RX_BUF_SIZE - 1U)
#define USART_REMOTE_BUF_SIZE       32U
#define USART_REMOTE_BUF_MASK       (USART_REMOTE_BUF_SIZE - 1U)
#define USART_VAL_WIDTH             17U

#define ANSI_CLEAR_HOME             "\033[0m\033[2J\033[1;1H"
#define ANSI_POS_CTRL_MODE          "\033[4;24H"
#define ANSI_POS_DIR_SETPOINT       "\033[5;24H"
#define ANSI_POS_TRIP_REASON        "\033[6;24H"
#define ANSI_POS_SPEED_SETPOINT     "\033[7;24H"
#define ANSI_POS_RAMPED_SPEED       "\033[8;24H"
#define ANSI_POS_ACTUAL_DIR         "\033[9;24H"
#define ANSI_POS_SPEED_FEEDBACK     "\033[10;24H"
#define ANSI_POS_CURSOR_PARK        "\033[12;1H"

#define BOX_TL                      "\xE2\x95\x94"
#define BOX_TR                      "\xE2\x95\x97"
#define BOX_BL                      "\xE2\x95\x9A"
#define BOX_BR                      "\xE2\x95\x9D"
#define BOX_ML                      "\xE2\x95\xA0"
#define BOX_MR                      "\xE2\x95\xA3"
#define BOX_V                       "\xE2\x95\x91"
#define BOX_H8                      "\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90"
#define BOX_H40                     BOX_H8 BOX_H8 BOX_H8 BOX_H8 BOX_H8

static const char usart_banner[] =
    ANSI_CLEAR_HOME
    BOX_TL BOX_H40 BOX_TR "\r\n"
    BOX_V "    EEE 158 1s2627: Design Project 2    " BOX_V "\r\n"
    BOX_ML BOX_H40 BOX_MR "\r\n"
    BOX_V " Control Mode       :                   " BOX_V "\r\n"
    BOX_V " Direction Setpoint :                   " BOX_V "\r\n"
    BOX_V " Trip Reason        :                   " BOX_V "\r\n"
    BOX_V " Speed Setpoint (x) :                   " BOX_V "\r\n"
    BOX_V " Ramped Speed (y1)  :                   " BOX_V "\r\n"
    BOX_V " Actual Direction   :                   " BOX_V "\r\n"
    BOX_V " Speed Feedback (y2):                   " BOX_V "\r\n"
    BOX_BL BOX_H40 BOX_BR "\r\n";

static volatile uint8_t usart_txBuf[USART_TX_BUF_SIZE];
static volatile uint16_t usart_txHead = 0U;
static volatile uint16_t usart_txTail = 0U;

static volatile uint8_t usart_rxBuf[USART_RX_BUF_SIZE];
static volatile uint8_t usart_rxHead = 0U;
static volatile uint8_t usart_rxTail = 0U;

static uint8_t usart_refreshPending = 0U;
static uint8_t usart_terminalPresent = 0U;
static uint8_t usart_remoteModeActive = 0U;
static uint32_t usart_lastRxTick = 0U;

static uint8_t usart_remoteBuf[USART_REMOTE_BUF_SIZE];
static uint8_t usart_remoteHead = 0U;
static uint8_t usart_remoteTail = 0U;

static usart_telemetry_t usart_currTelemetry;
static usart_telemetry_t usart_lastSentTelemetry;
static uint8_t usart_telemetrySent = 0U;
static uint32_t usart_lastTelemetryTick = 0U;

static void usart_tx_enqueue_str(const char *str) {
    if (usart_terminalPresent == 0U) {
        return;
    }
    while (*str != '\0') {
        uint16_t nextHead = (uint16_t)((usart_txHead + 1U) & USART_TX_BUF_MASK);
        if (nextHead == usart_txTail) {
            break;
        }
        usart_txBuf[usart_txHead] = (uint8_t)(*str++);
        usart_txHead = nextHead;
    }
    SERCOM3_REGS->USART_INT.SERCOM_INTENSET = SERCOM_USART_INT_INTENSET_DRE_Msk;
}

static void usart_tx_enqueue_field(const char *posSeq, const char *valStr) {
    char padded[USART_VAL_WIDTH + 1U];
    uint8_t idx = 0U;

    while ((idx < USART_VAL_WIDTH) && (valStr[idx] != '\0')) {
        padded[idx] = valStr[idx];
        idx++;
    }
    while (idx < USART_VAL_WIDTH) {
        padded[idx] = ' ';
        idx++;
    }
    padded[USART_VAL_WIDTH] = '\0';

    usart_tx_enqueue_str(posSeq);
    usart_tx_enqueue_str(padded);
}

static const char *usart_ctrl_mode_str(usart_ctrl_mode_t mode) {
    if (mode == USART_CTRL_LOCAL) {
        return "Local";
    }
    if (mode == USART_CTRL_REMOTE) {
        return "Remote";
    }
    return "Tripped";
}

static const char *usart_dir_str(usart_dir_t dir) {
    if (dir == USART_DIR_CW) {
        return "CW";
    }
    if (dir == USART_DIR_CCW) {
        return "CCW";
    }
    if (dir == USART_DIR_ZERO_SPEED) {
        return "Zero-speed";
    }
    return "OFF";
}

static const char *usart_trip_reason_str(usart_trip_reason_t reason) {
    if (reason == USART_TRIP_EXTERNAL) {
        return "External / Driver";
    }
    return "None";
}

static void usart_format_unsigned_pct(uint8_t pct, char *outBuf) {
    uint8_t pos = 0U;
    uint8_t val = (pct > 100U) ? 100U : pct;

    if (val >= 100U) {
        outBuf[pos++] = '1';
        outBuf[pos++] = '0';
        outBuf[pos++] = '0';
    } else if (val >= 10U) {
        outBuf[pos++] = (char)('0' + (val / 10U));
        outBuf[pos++] = (char)('0' + (val % 10U));
    } else {
        outBuf[pos++] = (char)('0' + val);
    }
    outBuf[pos++] = '%';
    outBuf[pos] = '\0';
}

static void usart_format_signed_pct(int8_t pct, char *outBuf) {
    uint8_t pos = 0U;
    uint8_t mag = 0U;

    if (pct > 0) {
        outBuf[pos++] = '+';
        mag = (uint8_t)((pct > 100) ? 100 : pct);
    } else if (pct < 0) {
        outBuf[pos++] = '-';
        mag = (uint8_t)((pct < -100) ? 100 : -pct);
    } else {
        outBuf[pos++] = '0';
        outBuf[pos++] = '%';
        outBuf[pos] = '\0';
        return;
    }

    if (mag >= 100U) {
        outBuf[pos++] = '1';
        outBuf[pos++] = '0';
        outBuf[pos++] = '0';
    } else if (mag >= 10U) {
        outBuf[pos++] = (char)('0' + (mag / 10U));
        outBuf[pos++] = (char)('0' + (mag % 10U));
    } else {
        outBuf[pos++] = (char)('0' + mag);
    }
    outBuf[pos++] = '%';
    outBuf[pos] = '\0';
}

static uint8_t usart_telemetry_changed(void) {
    if ((usart_currTelemetry.controlMode != usart_lastSentTelemetry.controlMode) ||
        (usart_currTelemetry.dirSetpoint != usart_lastSentTelemetry.dirSetpoint) ||
        (usart_currTelemetry.tripReason != usart_lastSentTelemetry.tripReason) ||
        (usart_currTelemetry.speedSetpointPct != usart_lastSentTelemetry.speedSetpointPct) ||
        (usart_currTelemetry.rampedSpeedPct != usart_lastSentTelemetry.rampedSpeedPct) ||
        (usart_currTelemetry.actualDir != usart_lastSentTelemetry.actualDir) ||
        (usart_currTelemetry.feedbackValid != usart_lastSentTelemetry.feedbackValid) ||
        ((usart_currTelemetry.feedbackValid != 0U) &&
         (usart_currTelemetry.speedFeedbackPct != usart_lastSentTelemetry.speedFeedbackPct))) {
        return 1U;
    }
    return 0U;
}

static void usart_send_telemetry_fields(uint8_t forceAll) {
    char numBuf[8];
    uint8_t anySent = 0U;

    if ((forceAll != 0U) || (usart_currTelemetry.controlMode != usart_lastSentTelemetry.controlMode)) {
        usart_tx_enqueue_field(ANSI_POS_CTRL_MODE, usart_ctrl_mode_str(usart_currTelemetry.controlMode));
        anySent = 1U;
    }
    if ((forceAll != 0U) || (usart_currTelemetry.dirSetpoint != usart_lastSentTelemetry.dirSetpoint)) {
        usart_tx_enqueue_field(ANSI_POS_DIR_SETPOINT, usart_dir_str(usart_currTelemetry.dirSetpoint));
        anySent = 1U;
    }
    if ((forceAll != 0U) || (usart_currTelemetry.tripReason != usart_lastSentTelemetry.tripReason)) {
        usart_tx_enqueue_field(ANSI_POS_TRIP_REASON, usart_trip_reason_str(usart_currTelemetry.tripReason));
        anySent = 1U;
    }
    if ((forceAll != 0U) || (usart_currTelemetry.speedSetpointPct != usart_lastSentTelemetry.speedSetpointPct)) {
        usart_format_unsigned_pct(usart_currTelemetry.speedSetpointPct, numBuf);
        usart_tx_enqueue_field(ANSI_POS_SPEED_SETPOINT, numBuf);
        anySent = 1U;
    }
    if ((forceAll != 0U) || (usart_currTelemetry.rampedSpeedPct != usart_lastSentTelemetry.rampedSpeedPct)) {
        usart_format_signed_pct(usart_currTelemetry.rampedSpeedPct, numBuf);
        usart_tx_enqueue_field(ANSI_POS_RAMPED_SPEED, numBuf);
        anySent = 1U;
    }
    if ((forceAll != 0U) || (usart_currTelemetry.actualDir != usart_lastSentTelemetry.actualDir)) {
        usart_tx_enqueue_field(ANSI_POS_ACTUAL_DIR, usart_dir_str(usart_currTelemetry.actualDir));
        anySent = 1U;
    }
    if ((forceAll != 0U) ||
        (usart_currTelemetry.feedbackValid != usart_lastSentTelemetry.feedbackValid) ||
        ((usart_currTelemetry.feedbackValid != 0U) &&
         (usart_currTelemetry.speedFeedbackPct != usart_lastSentTelemetry.speedFeedbackPct))) {
        if (usart_currTelemetry.feedbackValid != 0U) {
            usart_format_signed_pct(usart_currTelemetry.speedFeedbackPct, numBuf);
            usart_tx_enqueue_field(ANSI_POS_SPEED_FEEDBACK, numBuf);
        } else {
            usart_tx_enqueue_field(ANSI_POS_SPEED_FEEDBACK, "---");
        }
        anySent = 1U;
    }

    if (anySent != 0U) {
        usart_tx_enqueue_str(ANSI_POS_CURSOR_PARK);
    }
}

static uint8_t usart_rx_pop(uint8_t *outByte) {
    if (usart_rxTail == usart_rxHead) {
        return 0U;
    }
    *outByte = usart_rxBuf[usart_rxTail];
    usart_rxTail = (uint8_t)((usart_rxTail + 1U) & USART_RX_BUF_MASK);
    return 1U;
}

static void usart_remote_clear(void) {
    usart_remoteHead = 0U;
    usart_remoteTail = 0U;
}

static void usart_remote_push(uint8_t keyByte) {
    uint8_t nextHead = (uint8_t)((usart_remoteHead + 1U) & USART_REMOTE_BUF_MASK);
    if (nextHead != usart_remoteTail) {
        usart_remoteBuf[usart_remoteHead] = keyByte;
        usart_remoteHead = nextHead;
    }
}

void usart_ui_init(void) {
    usart_txHead = 0U;
    usart_txTail = 0U;
    usart_rxHead = 0U;
    usart_rxTail = 0U;
    usart_refreshPending = 0U;
    usart_terminalPresent = 0U;
    usart_remoteModeActive = 0U;
    usart_lastRxTick = 0U;
    usart_telemetrySent = 0U;
    usart_lastTelemetryTick = 0U;
    usart_remote_clear();

    usart_currTelemetry.controlMode = USART_CTRL_TRIPPED;
    usart_currTelemetry.dirSetpoint = USART_DIR_OFF;
    usart_currTelemetry.tripReason = USART_TRIP_EXTERNAL;
    usart_currTelemetry.speedSetpointPct = 0U;
    usart_currTelemetry.rampedSpeedPct = 0;
    usart_currTelemetry.actualDir = USART_DIR_OFF;
    usart_currTelemetry.feedbackValid = 0U;
    usart_currTelemetry.speedFeedbackPct = 0;
    usart_lastSentTelemetry = usart_currTelemetry;

    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_SERCOM3_Msk;

    GCLK_REGS->GCLK_PCHCTRL[SERCOM3_GCLK_ID_CORE] =
        GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN_Msk;
    while ((GCLK_REGS->GCLK_PCHCTRL[SERCOM3_GCLK_ID_CORE] & GCLK_PCHCTRL_CHEN_Msk) == 0U);

    SERCOM3_REGS->USART_INT.SERCOM_CTRLA = SERCOM_USART_INT_CTRLA_SWRST_Msk;
    while ((SERCOM3_REGS->USART_INT.SERCOM_SYNCBUSY & SERCOM_USART_INT_SYNCBUSY_SWRST_Msk) != 0U);

    SERCOM3_REGS->USART_INT.SERCOM_CTRLA =
        SERCOM_USART_INT_CTRLA_MODE_USART_INT_CLK |
        SERCOM_USART_INT_CTRLA_CMODE_ASYNC |
        SERCOM_USART_INT_CTRLA_DORD_LSB |
        SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_WITH_PARITY |
        SERCOM_USART_INT_CTRLA_SAMPR_16X_ARITHMETIC |
        SERCOM_USART_INT_CTRLA_TXPO_PAD0 |
        SERCOM_USART_INT_CTRLA_RXPO_PAD1;

    SERCOM3_REGS->USART_INT.SERCOM_CTRLC = SERCOM_USART_INT_CTRLC_FIFOEN_Msk;
    SERCOM3_REGS->USART_INT.SERCOM_BAUD = USART_BAUD_115200_4MHZ;

    SERCOM3_REGS->USART_INT.SERCOM_CTRLB =
        SERCOM_USART_INT_CTRLB_CHSIZE_8_BIT |
        SERCOM_USART_INT_CTRLB_SBMODE_2_BIT |
        SERCOM_USART_INT_CTRLB_PMODE_ODD |
        SERCOM_USART_INT_CTRLB_TXEN_Msk |
        SERCOM_USART_INT_CTRLB_RXEN_Msk |
        SERCOM_USART_INT_CTRLB_FIFOCLR_BOTH;
    while ((SERCOM3_REGS->USART_INT.SERCOM_SYNCBUSY & SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk) != 0U);

    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_CDC_RX;
    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = PIN_CDC_RX;
    PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PIN_CDC_TX;
    PORT_SEC_REGS->GROUP[1].PORT_DIRSET = PIN_CDC_TX;
    PORT_SEC_REGS->GROUP[1].PORT_PMUX[4] = PORT_PMUX_PMUXE(3U) | PORT_PMUX_PMUXO(3U);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[8] = PORT_PINCFG_DRVSTR_Msk | PORT_PINCFG_PMUXEN_Msk;
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[9] = PORT_PINCFG_INEN_Msk | PORT_PINCFG_PMUXEN_Msk;

    SERCOM3_REGS->USART_INT.SERCOM_CTRLA |= SERCOM_USART_INT_CTRLA_ENABLE_Msk;
    while ((SERCOM3_REGS->USART_INT.SERCOM_SYNCBUSY &
           (SERCOM_USART_INT_SYNCBUSY_ENABLE_Msk | SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk)) != 0U);

    SERCOM3_REGS->USART_INT.SERCOM_INTENSET = SERCOM_USART_INT_INTENSET_RXC_Msk;

    NVIC_SetPriority(SERCOM3_0_IRQn, 3U);
    NVIC_SetPriority(SERCOM3_2_IRQn, 3U);
    NVIC_EnableIRQ(SERCOM3_0_IRQn);
    NVIC_EnableIRQ(SERCOM3_2_IRQn);
}

void usart_ui_update_telemetry(const usart_telemetry_t *telemetry) {
    if (telemetry != 0) {
        usart_currTelemetry = *telemetry;
    }
}

void usart_ui_set_remote_mode(uint8_t isRemote) {
    uint8_t active = (isRemote != 0U) ? 1U : 0U;
    if ((active != usart_remoteModeActive) || (active == 0U)) {
        usart_remoteModeActive = active;
        usart_remote_clear();
    }
}

void usart_ui_request_banner(void) {
    if (usart_terminalPresent != 0U) {
        usart_refreshPending = 1U;
    }
}

uint8_t usart_ui_tx_busy(void) {
    return (usart_txHead != usart_txTail) ? 1U : 0U;
}

uint8_t usart_ui_is_present(void) {
    return usart_terminalPresent;
}

uint8_t usart_ui_is_remote_input_allowed(void) {
    return ((usart_terminalPresent != 0U) && (usart_remoteModeActive != 0U)) ? 1U : 0U;
}

uint8_t usart_ui_pop_remote_byte(uint8_t *outByte) {
    if ((outByte == 0) || (usart_terminalPresent == 0U) || (usart_remoteModeActive == 0U)) {
        usart_remote_clear();
        return 0U;
    }
    if (usart_remoteTail == usart_remoteHead) {
        return 0U;
    }
    *outByte = usart_remoteBuf[usart_remoteTail];
    usart_remoteTail = (uint8_t)((usart_remoteTail + 1U) & USART_REMOTE_BUF_MASK);
    return 1U;
}

void usart_ui_service(uint32_t currentTick) {
    uint8_t rxByte = 0U;

    if ((usart_terminalPresent != 0U) &&
        ((uint32_t)(currentTick - usart_lastRxTick) >= USART_ABSENCE_TIMEOUT_MS)) {
        usart_terminalPresent = 0U;
        usart_refreshPending = 0U;
        usart_telemetrySent = 0U;
        usart_remote_clear();
        SERCOM3_REGS->USART_INT.SERCOM_INTENCLR = SERCOM_USART_INT_INTENCLR_DRE_Msk;
        __disable_irq();
        usart_txTail = usart_txHead;
        __enable_irq();
    }

    while (usart_rx_pop(&rxByte)) {
        if (rxByte == USART_KEY_CTRL_E) {
            usart_terminalPresent = 1U;
            usart_lastRxTick = currentTick;
            usart_refreshPending = 1U;
        } else if (usart_terminalPresent != 0U) {
            usart_lastRxTick = currentTick;
            if (usart_remoteModeActive != 0U) {
                usart_remote_push(rxByte);
            }
        }
    }

    if (usart_terminalPresent == 0U) {
        return;
    }

    if (usart_refreshPending != 0U) {
        if (!usart_ui_tx_busy()) {
            usart_refreshPending = 0U;
            usart_tx_enqueue_str(usart_banner);
            usart_send_telemetry_fields(1U);
            usart_lastSentTelemetry = usart_currTelemetry;
            usart_telemetrySent = 1U;
            usart_lastTelemetryTick = currentTick;
        }
        return;
    }

    uint32_t elapsedTelemetry = (uint32_t)(currentTick - usart_lastTelemetryTick);
    uint8_t hasChanges = usart_telemetry_changed();

    if (elapsedTelemetry >= USART_TELEMETRY_PERIOD_MS) {
        if (!usart_ui_tx_busy()) {
            usart_send_telemetry_fields(1U);
            usart_lastSentTelemetry = usart_currTelemetry;
            usart_telemetrySent = 1U;
            usart_lastTelemetryTick = currentTick;
        }
    } else if (((usart_telemetrySent == 0U) || (hasChanges != 0U)) &&
               (elapsedTelemetry >= USART_TELEMETRY_MIN_INTERVAL_MS)) {
        if (!usart_ui_tx_busy()) {
            usart_send_telemetry_fields((usart_telemetrySent == 0U) ? 1U : 0U);
            usart_lastSentTelemetry = usart_currTelemetry;
            usart_telemetrySent = 1U;
            usart_lastTelemetryTick = currentTick;
        }
    }
}

void SERCOM3_0_Handler(void) {
    while ((SERCOM3_REGS->USART_INT.SERCOM_INTFLAG & SERCOM_USART_INT_INTFLAG_DRE_Msk) != 0U) {
        if (usart_txTail == usart_txHead) {
            SERCOM3_REGS->USART_INT.SERCOM_INTENCLR = SERCOM_USART_INT_INTENCLR_DRE_Msk;
            return;
        }
        SERCOM3_REGS->USART_INT.SERCOM_DATA = usart_txBuf[usart_txTail];
        usart_txTail = (uint16_t)((usart_txTail + 1U) & USART_TX_BUF_MASK);
    }
}

void SERCOM3_2_Handler(void) {
    while ((SERCOM3_REGS->USART_INT.SERCOM_INTFLAG & SERCOM_USART_INT_INTFLAG_RXC_Msk) != 0U) {
        uint16_t status = SERCOM3_REGS->USART_INT.SERCOM_STATUS;
        uint32_t data = SERCOM3_REGS->USART_INT.SERCOM_DATA;

        if ((status & (SERCOM_USART_INT_STATUS_PERR_Msk |
                       SERCOM_USART_INT_STATUS_FERR_Msk |
                       SERCOM_USART_INT_STATUS_BUFOVF_Msk)) != 0U) {
            SERCOM3_REGS->USART_INT.SERCOM_STATUS = (uint16_t)(status &
                (SERCOM_USART_INT_STATUS_PERR_Msk |
                 SERCOM_USART_INT_STATUS_FERR_Msk |
                 SERCOM_USART_INT_STATUS_BUFOVF_Msk));
            if ((status & (SERCOM_USART_INT_STATUS_PERR_Msk |
                           SERCOM_USART_INT_STATUS_FERR_Msk)) != 0U) {
                continue;
            }
        }

        uint8_t nextHead = (uint8_t)((usart_rxHead + 1U) & USART_RX_BUF_MASK);
        if (nextHead != usart_rxTail) {
            usart_rxBuf[usart_rxHead] = (uint8_t)(data & 0xFFU);
            usart_rxHead = nextHead;
        }
    }
}
