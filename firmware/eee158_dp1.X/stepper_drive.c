#include <xc.h>
#include "stepper_drive.h"
#include "board_pins.h"

void stepper_init(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TC1_Msk;

    TC1_REGS->COUNT16.TC_CTRLA &= ~TC_CTRLA_ENABLE_Msk;
    while(TC1_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);

    TC1_REGS->COUNT16.TC_CTRLA = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_PRESCALER_DIV16;
    TC1_REGS->COUNT16.TC_WAVE = TC_WAVE_WAVEGEN_MFRQ;

    PORT_SEC_REGS->GROUP[0].PORT_PMUX[10] = 
        (PORT_SEC_REGS->GROUP[0].PORT_PMUX[10] & ~PORT_PMUX_PMUXE_Msk) | PORT_PMUX_PMUXE(4);
}

void stepper_set_speed(uint32_t freq_hz) {
    /*
     * FIXED here: the step output stutters at random moments.
     * DIAGNOSIS: wrap-around race condition
     * CHANGES: write to the double-buffer register CCBUF
     * 
     * When the 20 ms ramp accelerates the motor, freq increases, cc_val decreases.
     * If TC_COUNT = 245 and the ramp drops TC_CC from 249 to 244, timer will miss.
     * Result: Count all the way to 65,535, wrap to 0, count to 244.
     * CCBUF tells the hardware to wait until the current timer cycle finishes
     * before updating TC_CC ceiling.
     */
    if (freq_hz == 0) {
        TC1_REGS->COUNT16.TC_CTRLA &= ~TC_CTRLA_ENABLE_Msk;
        while(TC1_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);
        PORT_SEC_REGS->GROUP[0].PORT_PINCFG[20] &= ~PORT_PINCFG_PMUXEN_Msk;
        PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_DRV_STEP;
        
    } else {
        uint32_t cc_val = (125000 / freq_hz) - 1;
        
        if (TC1_REGS->COUNT16.TC_CTRLA & TC_CTRLA_ENABLE_Msk) {
            // Timer is already running. Write to the double-buffer register 
            // to prevent the wrap-around race condition.
            TC1_REGS->COUNT16.TC_CCBUF[0] = cc_val;
        } else {
            // Timer is off. Write directly to CC and enable.
            TC1_REGS->COUNT16.TC_CC[0] = cc_val;
            while(TC1_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_CC0_Msk);
            
            PORT_SEC_REGS->GROUP[0].PORT_PINCFG[20] |= PORT_PINCFG_PMUXEN_Msk;
            TC1_REGS->COUNT16.TC_CTRLA |= TC_CTRLA_ENABLE_Msk;
            while(TC1_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);
        }
    }
}

void stepper_set_dir(uint8_t is_cw) {
    if (is_cw) {
        PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_DRV_DIR;
    } else {
        PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_DRV_DIR;
    }
}