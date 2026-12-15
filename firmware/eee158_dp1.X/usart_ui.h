#ifndef USART_UI_H
#define USART_UI_H

#include <stdint.h>

#define USART_KEY_CTRL_E            0x05U

void usart_ui_init(void);
void usart_ui_service(void);
void usart_ui_request_banner(void);
uint8_t usart_ui_tx_busy(void);

#endif
