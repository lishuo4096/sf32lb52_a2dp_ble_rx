/*
 * SF32LB52-DEVKIT-NANO Dual-Mode Hi-Res Bluetooth Audio RX -> I2S Master TX
 * Classic A2DP 7-Codec (LDAC / LHDC-V5 / aptX-HD / aptX / aptX-LL / AAC / SBC)
 * + BLE Audio BAP Unicast Server (LC3 / LC3plus-HR 48/96 kHz 24-bit)
 * -> I2S1 Master TX (PA02..PA06) -> ADAU1466 ASRC -> CH32V305 Loopback
 */

#include <rtthread.h>
#include "bf0_hal.h"
#include "drv_io.h"
#include <zephyr/bluetooth/bluetooth.h>

#include "app_config.h"
#include "audio_backend.h"
#include "audio_decoder_pipeline.h"
#include "audio_dsp.h"
#include "bt_a2dp_sink_app.h"
#include "bt_le_audio_rx.h"
#include "dwt_timer.h"
#include "i2s_tx_output.h"
#include "rx_console.h"
#include "uac2_led.h"

#define DBG_TAG "app_main"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

void HAL_MspInit(void)
{
    BSP_IO_Init();
}

int main(void)
{
    rt_kprintf("\n====================================================================\n");
    rt_kprintf(" %s (%s) on %s\n", APP_FW_NAME, APP_FW_VERSION, APP_TARGET_BRD);
    rt_kprintf(" Classic 7-Codec (LDAC/LHDC-V5/aptX-HD/aptX/aptX-LL/AAC/SBC)\n");
    rt_kprintf(" + BLE Audio (LC3 / LC3plus-HR) -> I2S1 Master TX (J1: PA24/PA25/PA29/PA30)\n");
    rt_kprintf("====================================================================\n");

    dwt_timer_init();

    (void)uac2_led_init();
    uac2_led_set_state(UAC2_LED_BT_IDLE);

    RT_ASSERT(audio_dsp_init() == APP_OK);
    audio_backend_register(audio_backend_stub_get_ops());
    RT_ASSERT(audio_backend_init() == APP_OK);
    RT_ASSERT(audio_decoder_pipeline_init() == APP_OK);
    RT_ASSERT(rx_console_init() == APP_OK);

    if (i2s_tx_output_init() != APP_OK) {
        LOG_E("I2S Master TX init failed!");
    }

    /* Bring up shared Dual-Mode BT controller (registers BTS2 callback -> bt_enable -> stack ready) */
    if (bt_a2dp_sink_app_init() != APP_OK) {
        LOG_W("Classic BT A2DP Sink init failed");
    }

    if (bt_le_audio_rx_init() != APP_OK) {
        LOG_W("BLE Audio RX init failed; continuing in Classic A2DP Sink mode");
    }

    LOG_I("SF32LB52 Hi-Res Dual-Mode RX ready (type 'rx help' on UART1 MSH)");

    while (1) {
        rt_thread_mdelay(10000);
    }
    return 0;
}
