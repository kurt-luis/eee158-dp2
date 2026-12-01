#include <xc.h>
#include "adc_ctrl.h"

void adc_init(void) {
    GCLK_REGS->GCLK_PCHCTRL[28] = (0 << 0) | (1 << 6); 

    MCLK_REGS->MCLK_APBCMASK |= (1 << 14); 

    PORT_SEC_REGS->GROUP[1].PORT_PMUX[1] = 
        (PORT_SEC_REGS->GROUP[1].PORT_PMUX[1] & ~(0xF << 0)) | (0x1 << 0);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[2] |= (1 << 0);

    ADC_REGS->ADC_CTRLA &= ~(1 << 1);
    while(ADC_REGS->ADC_SYNCBUSY & (1 << 1));

    uint32_t nvm_calib = *((volatile uint32_t *)0x00806020);
    uint16_t biasrefbuf = (nvm_calib & 0x07);           
    uint16_t biascomp   = ((nvm_calib >> 3) & 0x07);    
    ADC_REGS->ADC_CALIB = (biasrefbuf << 8) | (biascomp << 0);

    ADC_REGS->ADC_REFCTRL = 0x5; 

    ADC_REGS->ADC_CTRLB = 0x1; 
    
    ADC_REGS->ADC_SAMPCTRL = 0x3F;

    ADC_REGS->ADC_CTRLC = (0x2 << 4);
    while(ADC_REGS->ADC_SYNCBUSY & (1 << 3));

    ADC_REGS->ADC_INPUTCTRL = (0x18 << 8) | (0x0A << 0);
    while(ADC_REGS->ADC_SYNCBUSY & (1 << 2));

    ADC_REGS->ADC_CTRLA |= (1 << 1);
    while(ADC_REGS->ADC_SYNCBUSY & (1 << 1));
}

uint16_t adc_read(void) {
    ADC_REGS->ADC_SWTRIG |= (1 << 1);

    while(!(ADC_REGS->ADC_INTFLAG & (1 << 0)));
    ADC_REGS->ADC_INTFLAG = (1 << 0);
    return ADC_REGS->ADC_RESULT;
}