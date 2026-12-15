#include <xc.h>
#include <stdint.h>
#include "usart_ui.h"
#include "board_pins.h"

#define USART_BAUD_115200_4MHZ      35337U
#define USART_TX_BUF_SIZE           2048U
#define USART_TX_BUF_MASK           (USART_TX_BUF_SIZE - 1U)
#define USART_RX_BUF_SIZE           32U
#define USART_RX_BUF_MASK           (USART_RX_BUF_SIZE - 1U)

#define ANSI_CLEAR_HOME             "\033[0m\033[2J\033[1;1H"
#define BOX_TL                      "\xE2\x95\x94"
#define BOX_TR                      "\xE2\x95\x97"
#define BOX_BL                      "\xE2\x95\x9A"
#define BOX_BR                      "\xE2\x95\x9D"
#define BOX_V                       "\xE2\x95\x91"
#define BOX_H2                      "\xE2\x95\x90\xE2\x95\x90"
#define BOX_H8                      "\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90\xE2\x95\x90"
#define BOX_H34                     BOX_H8 BOX_H8 BOX_H8 BOX_H8 BOX_H2

static const char usart_banner[] =
    ANSI_CLEAR_HOME
    BOX_TL BOX_H34 BOX_TR "\r\n"
    BOX_V " EEE 158 1s2627: Design Project 2 " BOX_V "\r\n"
    BOX_BL BOX_H34 BOX_BR "\r\n";

static volatile uint8_t usart_txBuf[USART_TX_BUF_SIZE];
static volatile uint16_t usart_txHead = 0U;
static volatile uint16_t usart_txTail = 0U;

static volatile uint8_t usart_rxBuf[USART_RX_BUF_SIZE];
static volatile uint8_t usart_rxHead = 0U;
static volatile uint8_t usart_rxTail = 0U;

static uint8_t usart_refreshPending = 0U;
static uint8_t usart_terminalPresent = 0U;
static uint32_t usart_lastRxTick = 0U;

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

static uint8_t usart_rx_pop(uint8_t *outByte) {
    if (usart_rxTail == usart_rxHead) {
        return 0U;
    }
    *outByte = usart_rxBuf[usart_rxTail];
    usart_rxTail = (uint8_t)((usart_rxTail + 1U) & USART_RX_BUF_MASK);
    return 1U;
}

void usart_ui_init(void) {
    usart_txHead = 0U;
    usart_txTail = 0U;
    usart_rxHead = 0U;
    usart_rxTail = 0U;
    usart_refreshPending = 0U;
    usart_terminalPresent = 0U;
    usart_lastRxTick = 0U;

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

void usart_ui_service(uint32_t currentTick) {
    uint8_t rxByte = 0U;

    if ((usart_terminalPresent != 0U) &&
        ((uint32_t)(currentTick - usart_lastRxTick) >= USART_ABSENCE_TIMEOUT_MS)) {
        usart_terminalPresent = 0U;
        usart_refreshPending = 0U;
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
        }
    }

    if ((usart_terminalPresent != 0U) && (usart_refreshPending != 0U) && !usart_ui_tx_busy()) {
        usart_refreshPending = 0U;
        usart_tx_enqueue_str(usart_banner);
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
