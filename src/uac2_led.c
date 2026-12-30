/*
 * Status LED State Tracker for SF32LB52
 * Note: SF32LB52-LCD_N16R8 board does not wire an SK6812 RGB LED on GPIO3 like ESP32-S31;
 * state transitions are tracked and logged here for future board LED/LCD UI binding.
 */

#include "uac2_led.h"
#include <rtthread.h>

#define DBG_TAG "uac2_led"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

static volatile uac2_led_state_t s_state      = UAC2_LED_UNMOUNTED;
static volatile bool             s_usb_mounted = false;
static volatile bool             s_usb_susp    = false;

const char *uac2_led_state_str(uac2_led_state_t state)
{
    switch (state) {
    case UAC2_LED_UNMOUNTED:     return "UNMOUNTED";
    case UAC2_LED_BT_IDLE:       return "BT_IDLE";
    case UAC2_LED_BT_SCANNING:   return "BT_SCANNING";
    case UAC2_LED_BT_CONNECTING: return "BT_CONNECTING";
    case UAC2_LED_BT_LDAC:       return "BT_HIRES_BLE";
    case UAC2_LED_BT_AAC:        return "BT_AAC";
    case UAC2_LED_BT_SBC:        return "BT_SBC";
    case UAC2_LED_ERROR_DROP:    return "ERROR_DROP";
    case UAC2_LED_REBOOTING:     return "REBOOTING";
    default:                     return "UNKNOWN";
    }
}

app_err_t uac2_led_init(void)
{
    s_state = UAC2_LED_UNMOUNTED;
    return APP_OK;
}

void uac2_led_set_state(uac2_led_state_t state)
{
    if (s_state != state) {
        s_state = state;
        LOG_D("LED -> %s (usb_mnt=%d susp=%d)",
              uac2_led_state_str(state), s_usb_mounted ? 1 : 0, s_usb_susp ? 1 : 0);
    }
}

uac2_led_state_t uac2_led_get_state(void)
{
    return s_state;
}

void uac2_led_notify_usb_bus(bool mounted, bool suspended)
{
    s_usb_mounted = mounted;
    s_usb_susp    = suspended;
}
