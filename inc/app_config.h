#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APP_FW_NAME              "sf32lb52_a2dp_ble_rx"
#define APP_FW_VERSION           "2.0.0-hires-i2s"
#define APP_TARGET_BRD           "sf32lb52-nano_n16r16"

/* Unified Bluetooth Dual-Mode Device Name (Classic BR/EDR + BLE Audio) */
#define APP_BT_LOCAL_NAME        "SF32LB52 HiRes RX"

/* Classic BT CoD: 0x2C4404 (Audio | Capturing | Rendering | Bit14 LE Audio) */
#define APP_BT_COD_LE_AUDIO      0x2C4404u

/* SF32LB52-DEVKIT-NANO I2S1 Master TX Output -> ADAU1466 ASRC -> CH32V305 */
#define APP_I2S_DEVICE_NAME      "i2s2"
#define APP_I2S_CHANNELS         2u
#define APP_I2S_DEFAULT_RATE     48000u
#define APP_I2S_BIT_DEPTH        24u
#define APP_I2S_SUBSLOT_BYTES    4u   /* 32-bit DMA words carrying 24-bit I2S audio */

/* Unified error codes */
typedef int app_err_t;
#define APP_OK                   0
#define APP_FAIL                (-1)
#define APP_ERR_NO_MEM          (-2)
#define APP_ERR_INVALID_ARG     (-3)
#define APP_ERR_INVALID_STATE   (-4)
#define APP_ERR_NOT_FOUND       (-5)
#define APP_ERR_NOT_SUPPORTED   (-6)

static inline const char *app_err_to_str(app_err_t err)
{
    switch (err) {
    case APP_OK:                return "OK";
    case APP_FAIL:              return "FAIL";
    case APP_ERR_NO_MEM:        return "NO_MEM";
    case APP_ERR_INVALID_ARG:   return "INVALID_ARG";
    case APP_ERR_INVALID_STATE: return "INVALID_STATE";
    case APP_ERR_NOT_FOUND:     return "NOT_FOUND";
    case APP_ERR_NOT_SUPPORTED: return "NOT_SUPPORTED";
    default:                    return "ERR";
    }
}

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONFIG_H__ */
