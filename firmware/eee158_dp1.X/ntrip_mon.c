#include <xc.h>
#include <stdint.h>
#include "ntrip_mon.h"
#include "board_pins.h"
#include "sys_tick.h"

static volatile uint8_t ntrip_healthy = 0;
static volatile uint8_t has_valid_tick = 0;
static volatile uint8_t good_count = 0;
static volatile uint8_t bad_count = 0;
static volatile uint32_t last_valid_tick = 0;

#if TEST_NTRIP_LOOPBACK
static void ntrip_test_pwm_init(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TCC0_Msk;
    GCLK_REGS->GCLK_PCHCTRL[TCC0_GCLK_ID] = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN_Msk;

    PORT_SEC_REGS->GROUP[0].PORT_DIRSET = (1UL << 4);
    PORT_SEC_REGS->GROUP[0].PORT_PMUX[2] =
        (PORT_SEC_REGS->GROUP[0].PORT_PMUX[2] & ~PORT_PMUX_PMUXE_Msk) | PORT_PMUX_PMUXE(4);
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[4] = PORT_PINCFG_PMUXEN_Msk;

    TCC0_REGS->TCC_CTRLA = TCC_CTRLA_SWRST_Msk;
    while (TCC0_REGS->TCC_SYNCBUSY & TCC_SYNCBUSY_SWRST_Msk);

    TCC0_REGS->TCC_CTRLA = TCC_CTRLA_PRESCALER_DIV1;
    TCC0_REGS->TCC_WAVE = TCC_WAVE_WAVEGEN_NPWM;
    while (TCC0_REGS->TCC_SYNCBUSY & TCC_SYNCBUSY_WAVE_Msk);

    TCC0_REGS->TCC_PER = 1070U;
    while (TCC0_REGS->TCC_SYNCBUSY & TCC_SYNCBUSY_PER_Msk);

    TCC0_REGS->TCC_CC[0] = 714U;
    while (TCC0_REGS->TCC_SYNCBUSY & TCC_SYNCBUSY_CC0_Msk);

    TCC0_REGS->TCC_CTRLA |= TCC_CTRLA_ENABLE_Msk;
    while (TCC0_REGS->TCC_SYNCBUSY & TCC_SYNCBUSY_ENABLE_Msk);
}
#endif

void ntrip_mon_init(void) {
    ntrip_healthy = 0;
    has_valid_tick = 0;
    good_count = 0;
    bad_count = 0;
    last_valid_tick = 0;

    MCLK_REGS->MCLK_APBAMASK |= MCLK_APBAMASK_EIC_Msk;
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_EVSYS_Msk | MCLK_APBCMASK_TC2_Msk;

    GCLK_REGS->GCLK_PCHCTRL[EIC_GCLK_ID] = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN_Msk;
    GCLK_REGS->GCLK_PCHCTRL[TC2_GCLK_ID] = GCLK_PCHCTRL_GEN_GCLK0 | GCLK_PCHCTRL_CHEN_Msk;

    PORT_SEC_REGS->GROUP[1].PORT_PMUX[11] =
        (PORT_SEC_REGS->GROUP[1].PORT_PMUX[11] & ~PORT_PMUX_PMUXE_Msk) | PORT_PMUX_PMUXE(0);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[22] |= PORT_PINCFG_PMUXEN_Msk;

    EIC_SEC_REGS->EIC_CTRLA &= ~EIC_CTRLA_ENABLE_Msk;
    while (EIC_SEC_REGS->EIC_SYNCBUSY & EIC_SYNCBUSY_ENABLE_Msk);

    EIC_SEC_REGS->EIC_CONFIG0 =
        (EIC_SEC_REGS->EIC_CONFIG0 & ~(EIC_CONFIG0_SENSE6_Msk | EIC_CONFIG0_FILTEN6_Msk)) |
        EIC_CONFIG0_SENSE6_HIGH;
    EIC_SEC_REGS->EIC_EVCTRL |= EIC_EVCTRL_EXTINTEO6_Msk;

    EIC_SEC_REGS->EIC_CTRLA |= EIC_CTRLA_ENABLE_Msk;
    while (EIC_SEC_REGS->EIC_SYNCBUSY & EIC_SYNCBUSY_ENABLE_Msk);

    EVSYS_SEC_REGS->EVSYS_USER[EVENT_ID_USER_TC2_EVU] = EVSYS_USER_CHANNEL(1);
    EVSYS_SEC_REGS->CHANNEL[0].EVSYS_CHANNEL =
        EVSYS_CHANNEL_EVGEN(EVENT_ID_GEN_EIC_EXTINT_6) |
        EVSYS_CHANNEL_PATH_ASYNCHRONOUS |
        EVSYS_CHANNEL_EDGSEL_NO_EVT_OUTPUT;

    TC2_REGS->COUNT16.TC_CTRLA = TC_CTRLA_SWRST_Msk;
    while (TC2_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_SWRST_Msk);

    TC2_REGS->COUNT16.TC_CTRLA =
        TC_CTRLA_MODE_COUNT16 |
        TC_CTRLA_PRESCALER_DIV1 |
        TC_CTRLA_CAPTEN0_Msk |
        TC_CTRLA_CAPTEN1_Msk;

    TC2_REGS->COUNT16.TC_EVCTRL = TC_EVCTRL_TCEI_Msk | TC_EVCTRL_EVACT_PPW;
    TC2_REGS->COUNT16.TC_INTFLAG =
        TC_INTFLAG_OVF_Msk | TC_INTFLAG_ERR_Msk | TC_INTFLAG_MC0_Msk | TC_INTFLAG_MC1_Msk;
    TC2_REGS->COUNT16.TC_INTENSET =
        TC_INTENSET_MC0_Msk | TC_INTENSET_OVF_Msk | TC_INTENSET_ERR_Msk;

    TC2_REGS->COUNT16.TC_CTRLA |= TC_CTRLA_ENABLE_Msk;
    while (TC2_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);

    NVIC_EnableIRQ(TC2_IRQn);

#if TEST_NTRIP_LOOPBACK
    ntrip_test_pwm_init();
#endif
}

uint8_t ntrip_is_tripped(void) {
    uint8_t healthy;
    uint8_t has_tick;
    uint32_t last_tick;
    uint32_t now;

    __disable_irq();
    healthy = ntrip_healthy;
    has_tick = has_valid_tick;
    last_tick = last_valid_tick;
    now = sys_ticks;
    __enable_irq();

    if (!healthy || !has_tick) {
        return 1U;
    }

    if ((uint32_t)(now - last_tick) >= NTRIP_TIMEOUT_MS) {
        return 1U;
    }

    return 0U;
}

void TC2_Handler(void) {
    uint8_t flags = TC2_REGS->COUNT16.TC_INTFLAG;

    if (flags & TC_INTFLAG_OVF_Msk) {
        TC2_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_OVF_Msk;
        ntrip_healthy = 0;
        has_valid_tick = 0;
        good_count = 0;
        bad_count = 0;
    }

    if (flags & TC_INTFLAG_ERR_Msk) {
        TC2_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_ERR_Msk;
        (void)TC2_REGS->COUNT16.TC_CC[0];
        (void)TC2_REGS->COUNT16.TC_CC[1];
        return;
    }

    if (flags & TC_INTFLAG_MC0_Msk) {
        uint16_t period = TC2_REGS->COUNT16.TC_CC[0];

        if (flags & TC_INTFLAG_MC1_Msk) {
            uint16_t t_high = TC2_REGS->COUNT16.TC_CC[1];
            uint16_t t_low = (period > t_high) ? (uint16_t)(period - t_high) : 0U;

            if (t_high >= NTRIP_THIGH_MIN_TICKS && t_high <= NTRIP_THIGH_MAX_TICKS &&
                t_low >= NTRIP_TLOW_MIN_TICKS && t_low <= NTRIP_TLOW_MAX_TICKS) {
                bad_count = 0;
                if (good_count < NTRIP_VALID_CYCLES) {
                    good_count++;
                }
                if (good_count >= NTRIP_VALID_CYCLES) {
                    ntrip_healthy = 1;
                    last_valid_tick = sys_ticks;
                    has_valid_tick = 1;
                }
            } else {
                good_count = 0;
                if (bad_count < NTRIP_FAULT_CYCLES) {
                    bad_count++;
                }
                if (bad_count >= NTRIP_FAULT_CYCLES) {
                    ntrip_healthy = 0;
                    has_valid_tick = 0;
                }
            }
        }
    }
}
