#include <xc.h>
#include <stdint.h>
#include "board_pins.h"
#include "sys_tick.h"
#include "stepper_drive.h"

typedef enum {
    MODE_TRIPPED,
    MODE_LOCAL
} system_mode_t;

typedef enum {
    LOCAL_OFF,
    LOCAL_CW,
    LOCAL_CCW
} local_state_t;

uint32_t calculate_target_speed(uint16_t adc_val) {
    if (adc_val < 128) return 0; // 0% to 12.5% 
    if (adc_val > 895) return 1000; // 87.5% to 100% 
    
    // interpolate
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

    PORT_SEC_REGS->GROUP[0].PORT_DIRCLR = PIN_LOCAL_CCW | PIN_LOCAL_CW | PIN_PB_CNANO;
    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = PIN_LOCAL_SET | PIN_DRV_nTRIP;

    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[0] = PORT_PINCFG_INEN(1) | PORT_PINCFG_PULLEN(1);
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[1] = PORT_PINCFG_INEN(1) | PORT_PINCFG_PULLEN(1);
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LOCAL_CCW | PIN_LOCAL_CW; 

    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[23] = PORT_PINCFG_INEN(1);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[22] = PORT_PINCFG_INEN(1) | PORT_PINCFG_PULLEN(1); 
    PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PIN_DRV_nTRIP; 
}

int main(void) {
    board_gpio_init();
    sys_tick_init();
    stepper_init();
    adc_init();
    __enable_irq();

    system_mode_t current_mode = MODE_TRIPPED;
    local_state_t local_state = LOCAL_OFF;
    
    uint32_t last_blink_tick = 0;
    uint32_t last_ramp_tick = 0;
    uint32_t pb_cnano_debounce = 0;
    
    uint8_t pb_cnano_last = 1;
    uint16_t stable_adc_val = 0;
    
    int32_t current_freq_hz = 0;
    int32_t target_freq_hz = 0;

    // A1: Default to tripped mode. Local Mode only if PIN_DRV_nTRIP = 1.
    if ((PORT_SEC_REGS->GROUP[1].PORT_IN & PIN_DRV_nTRIP) != 0) {
        current_mode = MODE_LOCAL;
    }

    while (1) {
        __disable_irq();
        uint32_t current_ticks = sys_ticks;
        __enable_irq();
        
        // A2: Repeated evaluation of is_tripped 
        uint8_t is_tripped = ((PORT_SEC_REGS->GROUP[1].PORT_IN & PIN_DRV_nTRIP) == 0);
        
        uint8_t pb_cnano_curr = ((PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_PB_CNANO) == 0);
        uint8_t sw1_curr = ((PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_LOCAL_CCW) == 0);
        uint8_t sw3_curr = ((PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_LOCAL_CW) == 0);

        if (is_tripped) {
            current_mode = MODE_TRIPPED;
        }

        if (current_mode == MODE_TRIPPED) {
            local_state = LOCAL_OFF; 
            current_freq_hz = 0;
            target_freq_hz = 0;
            stepper_set_speed(0);
            
            // A3: DRV.EN = 0 (motor off)
            // RGB LED = off
            PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;
            PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_STAT_LED_R | PIN_STAT_LED_G;
            
            // 2 Hz 50% DC blink when tripped
            if (current_ticks - last_blink_tick >= 250) {
                PORT_SEC_REGS->GROUP[0].PORT_OUTTGL = PIN_LED_CNANO;
                last_blink_tick = current_ticks;
            }
            
            if (pb_cnano_curr && !pb_cnano_last && !is_tripped) {
                if (current_ticks - pb_cnano_debounce > 50) {
                    current_mode = MODE_LOCAL;
                    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO; 
                    pb_cnano_debounce = current_ticks;
                }
            }
            
        } else if (current_mode == MODE_LOCAL) {
            // I assume simply setting would be 100% brightness?
            PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_LED_CNANO; 
            
            // B4
            if (pb_cnano_curr) {
                local_state = LOCAL_OFF; 
            } else if (sw1_curr && !sw3_curr) {
                local_state = LOCAL_CCW;
            } else if (sw3_curr && !sw1_curr) {
                local_state = LOCAL_CW;
            }

            // direction
            uint8_t current_dir = (PORT_SEC_REGS->GROUP[0].PORT_OUT & PIN_DRV_DIR) ? 1 : 0;
            uint8_t desired_dir = (local_state == LOCAL_CW) ? 1 : 0;

            // adc and reverse direction
            if (local_state == LOCAL_OFF) {
                target_freq_hz = 0; 
            } else {
                uint16_t raw_adc = adc_read();
                
                uint16_t diff = (raw_adc > stable_adc_val) ? (raw_adc - stable_adc_val) : (stable_adc_val - raw_adc);
                
                // 16mV (5 step) Hysteresis Filter
                if (diff >= 5) {
                    stable_adc_val = raw_adc;
                }
                
                if (current_dir != desired_dir) {
                    // B4: direction change -> decelerate to 0 Hz
                    target_freq_hz = 0;
                    
                    if (current_freq_hz == 0) {
                        // if stopped, flip direction
                        if (desired_dir) PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_DRV_DIR;
                        else             PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_DRV_DIR;
                    }
                } else {
                    target_freq_hz = calculate_target_speed(stable_adc_val);
                }
            }

            // 20 ms Ramp Tick (10 Hz / 20 ms)
            if (current_ticks - last_ramp_tick >= 20) {
                if (current_freq_hz < target_freq_hz) { // ramp up
                    current_freq_hz += 10;
                    if (current_freq_hz > target_freq_hz) current_freq_hz = target_freq_hz;
                } else if (current_freq_hz > target_freq_hz) { // ramp down
                    current_freq_hz -= 10;
                    if (current_freq_hz < target_freq_hz) current_freq_hz = target_freq_hz;
                }
                
                // if below 3 RPM or 20 Hz, standstill (speed = 0)
                stepper_set_speed((current_freq_hz > 0 && current_freq_hz < 20) ? 0 : current_freq_hz);
                last_ramp_tick = current_ticks;
            }

            // Output Logic (Driver : ON if latched OR decelerating)
            if (local_state == LOCAL_OFF && current_freq_hz == 0) {
                // stopped and off
                PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PIN_DRV_EN;
                PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_STAT_LED_R;
                PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_STAT_LED_G; 
            } else {
                // running / decel
                PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PIN_DRV_EN;
                PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PIN_STAT_LED_G;
                PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_STAT_LED_R;
            }
        }
        
        pb_cnano_last = pb_cnano_curr;
    }
    return 0;
}