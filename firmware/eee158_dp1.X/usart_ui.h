#ifndef USART_UI_H
#define USART_UI_H

#include <stdint.h>

#define USART_KEY_CTRL_E                0x05U
#define USART_ABSENCE_TIMEOUT_MS        15000UL
#define USART_TELEMETRY_PERIOD_MS       3000UL
#define USART_TELEMETRY_MIN_INTERVAL_MS 100UL

typedef enum {
    USART_CTRL_TRIPPED = 0U,
    USART_CTRL_LOCAL = 1U,
    USART_CTRL_REMOTE = 2U
} usart_ctrl_mode_t;

typedef enum {
    USART_DIR_OFF = 0U,
    USART_DIR_CW = 1U,
    USART_DIR_CCW = 2U,
    USART_DIR_ZERO_SPEED = 3U
} usart_dir_t;

typedef enum {
    USART_TRIP_NONE = 0U,
    USART_TRIP_EXTERNAL = 1U
} usart_trip_reason_t;

typedef struct {
    usart_ctrl_mode_t controlMode;
    usart_dir_t dirSetpoint;
    usart_trip_reason_t tripReason;
    uint8_t speedSetpointPct;
    int8_t rampedSpeedPct;
    usart_dir_t actualDir;
    uint8_t feedbackValid;
    int8_t speedFeedbackPct;
} usart_telemetry_t;

void usart_ui_init(void);
void usart_ui_update_telemetry(const usart_telemetry_t *telemetry);
void usart_ui_set_remote_mode(uint8_t isRemote);
void usart_ui_service(uint32_t currentTick);
void usart_ui_request_banner(void);
uint8_t usart_ui_tx_busy(void);
uint8_t usart_ui_is_present(void);
uint8_t usart_ui_is_remote_input_allowed(void);
uint8_t usart_ui_pop_remote_byte(uint8_t *outByte);

#endif
