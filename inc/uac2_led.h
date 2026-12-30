/*
 * Status LED State Machine (replicated states from esp32s31_a2dp_ble_rx)
 */
#ifndef __UAC2_LED_H__
#define __UAC2_LED_H__

#include <stdbool.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    UAC2_LED_UNMOUNTED = 0, /* Warm amber breathing */
    UAC2_LED_BT_IDLE,       /* Blue breathing: USB mounted, BT not connected */
    UAC2_LED_BT_SCANNING,   /* Cyan fast pulse: Inquiry scanning */
    UAC2_LED_BT_CONNECTING, /* Cyan-white pulse: Connecting A2DP */
    UAC2_LED_BT_LDAC,       /* Emerald green breathing: Hi-Res / BLE LC3 connected/streaming */
    UAC2_LED_BT_AAC,        /* Violet breathing: AAC connected/streaming */
    UAC2_LED_BT_SBC,        /* Yellow-green breathing: SBC connected/streaming */
    UAC2_LED_ERROR_DROP,    /* Red double blink */
    UAC2_LED_REBOOTING,     /* Soft violet solid */
} uac2_led_state_t;

app_err_t        uac2_led_init(void);
void             uac2_led_set_state(uac2_led_state_t state);
uac2_led_state_t uac2_led_get_state(void);
const char      *uac2_led_state_str(uac2_led_state_t state);
void             uac2_led_notify_usb_bus(bool mounted, bool suspended);

#ifdef __cplusplus
}
#endif

#endif /* __UAC2_LED_H__ */
