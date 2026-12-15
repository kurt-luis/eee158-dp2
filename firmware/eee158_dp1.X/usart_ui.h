#ifndef USART_UI_H
#define USART_UI_H

#include <stdint.h>

#define USART_KEY_CTRL_E            0x05U
#define USART_ABSENCE_TIMEOUT_MS    15000UL

void usart_ui_init(void);
void usart_ui_service(uint32_t currentTick);
void usart_ui_request_banner(void);
uint8_t usart_ui_tx_busy(void);
uint8_t usart_ui_is_present(void);

#endif
