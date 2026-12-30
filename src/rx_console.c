/*
 * Interactive Diagnostics Console & Event Ring (UART1 RT-Thread FinSH/MSH: `rx <cmd>`)
 * Replicated from esp32s31_a2dp_ble_rx/main/rx_console.c for SF32LB52-DEVKIT-NANO (I2S TX mode)
 */

#include "rx_console.h"
#include "audio_backend_a2dp_rx.h"
#include "audio_decoder_pipeline.h"
#include "audio_dsp.h"
#include "bt_a2dp_sink_app.h"
#include "bt_ctkd_bridge.h"
#include "bt_le_audio_rx.h"
#include "i2s_tx_output.h"
#include "uac2_led.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <rtthread.h>
#include <rthw.h>
#include "bf0_hal.h"

#define RX_EVT_RING_CAP 32u
#define RX_EVT_LINE_LEN 96u

static char       s_evt_ring[RX_EVT_RING_CAP][RX_EVT_LINE_LEN];
static uint32_t   s_evt_head = 0u;
static uint32_t   s_evt_cnt  = 0u;
static rt_mutex_t s_cli_mtx  = RT_NULL;

static int ci_cmp(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        int ca = tolower((unsigned char)*a++);
        int cb = tolower((unsigned char)*b++);
        if (ca != cb) return ca - cb;
    }
    return tolower((unsigned char)*a) - tolower((unsigned char)*b);
}

static void cli_printf(const char *fmt, ...)
{
    char buf[384];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }

    if (s_cli_mtx != RT_NULL) {
        rt_mutex_take(s_cli_mtx, RT_WAITING_FOREVER);
    }
    rt_kprintf("%s", buf);
    if (s_cli_mtx != RT_NULL) {
        rt_mutex_release(s_cli_mtx);
    }
}

void rx_console_record_event(const char *fmt, ...)
{
    char msg[80];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    const uint32_t ms = (uint32_t)((uint64_t)rt_tick_get() * 1000ULL / RT_TICK_PER_SECOND);
    char line[RX_EVT_LINE_LEN];
    snprintf(line, sizeof(line), "[%lu.%03lus] %s",
             (unsigned long)(ms / 1000u), (unsigned long)(ms % 1000u), msg);

    rt_base_t lvl = rt_hw_interrupt_disable();
    const uint32_t slot = (s_evt_head + s_evt_cnt) % RX_EVT_RING_CAP;
    memcpy(s_evt_ring[slot], line, sizeof(line));
    if (s_evt_cnt < RX_EVT_RING_CAP) {
        s_evt_cnt++;
    } else {
        s_evt_head = (s_evt_head + 1u) % RX_EVT_RING_CAP;
    }
    rt_hw_interrupt_enable(lvl);
}

static void print_help(void)
{
    cli_printf("\r\n=== SF32LB52-NANO Hi-Res Dual-Mode RX (9-Codec -> I2S Master TX) ===\r\n");
    cli_printf("  rx help                      - Show commands\r\n");
    cli_printf("  rx info                      - Device, I2S TX & Dual-Mode BT summary\r\n");
    cli_printf("  rx stats                     - 7-Codec A2DP, BLE LC3/LC3plus-HR & I2S counters\r\n");
    cli_printf("  rx events [clear]            - Show or clear recent BT/BLE switch events\r\n");
    cli_printf("  rx i2s [rate <Hz>|tone <on|off>|native96 <on|off>] - I2S TX control\r\n");
    cli_printf("  rx volmode [bypass|dsp]      - Toggle 0 dB bypass vs AVRCP/VCS digital PCM volume\r\n");
    cli_printf("  rx dsp [on|off|reset]        - Lightweight DSP status & control\r\n");
    cli_printf("  rx disc <on|off>             - Set Classic BT discoverable mode\r\n");
    cli_printf("  rx reconnect                 - Reconnect to last remembered A2DP peer\r\n");
    cli_printf("  rx autoconnect <on|off>      - Enable/disable boot auto-reconnect\r\n");
    cli_printf("  rx disconnect                - Disconnect current Classic A2DP peer\r\n");
    cli_printf("  rx vol <0..127>              - Update local AVRCP volume & notify peer\r\n");
    cli_printf("  rx btn <play|pause|next|prev|stop|volup|voldown|mute> - Send AVRCP key\r\n");
    cli_printf("  rx ble <status|adv on|adv off|disconnect> - BLE Audio BAP Unicast Server\r\n");
    cli_printf("  rx ctkd                      - Show BR/EDR->BLE CTKD bridge diagnostics\r\n");
    cli_printf("  rx clearbond                 - Clear Classic BT + BLE bond records\r\n");
    cli_printf("  rx reboot                    - Soft restart\r\n\r\n");
}

static void print_info(void)
{
    i2s_tx_status_t i2s;
    bt_a2dp_sink_status_t st;
    ble_audio_rx_status_t bs;
    a2dp_rx_backend_info_t rxb;

    i2s_tx_output_get_status(&i2s);
    bt_a2dp_sink_app_get_status(&st);
    bt_le_audio_rx_get_status(&bs);
    audio_backend_a2dp_rx_get_info(&rxb);

    cli_printf("\r\n=== Device Info ===\r\n");
    cli_printf("App       : %s (%s) | Board: %s | VolMode: %s\r\n",
               APP_FW_NAME, APP_FW_VERSION, APP_TARGET_BRD,
               audio_backend_a2dp_rx_get_vol_dsp_mode() ? "DSP" : "BYPASS(0dB)");
    cli_printf("I2S TX    : run=%u active=%lu Hz (tgt=%lu Hz) native96=%u tone=%u ch=%u 32b/24b\r\n",
               (unsigned)i2s.running, (unsigned long)i2s.active_rate_hz,
               (unsigned long)i2s.target_rate_hz, (unsigned)i2s.native_96k_enabled,
               (unsigned)i2s.test_tone_enabled, (unsigned)i2s.channels);
    cli_printf("Classic   : init=%u disc=%u conn=%u stream=%u codec=%s rate=%lu Hz avrc_vol=%u/127\r\n",
               (unsigned)st.initialized, (unsigned)st.discoverable, (unsigned)st.connected,
               (unsigned)st.streaming, rx_codec_kind_str(st.active_codec),
               (unsigned long)st.sample_rate_hz, (unsigned)st.avrc_vol);
    cli_printf("BLE Audio : init=%u adv_en=%u adv_act=%u conn=%u stream=%u codec=%s rate=%lu Hz (%u CIS)\r\n",
               (unsigned)bs.initialized, (unsigned)bs.adv_enabled, (unsigned)bs.adv_active,
               (unsigned)bs.connected, (unsigned)bs.streaming,
               bt_le_audio_rx_codec_str(bs.active_codec),
               (unsigned long)bs.sample_rate_hz, (unsigned)bs.active_cis_cnt);
    cli_printf("APLL DPLL : ring=%lu/32768 B | src=%lu Hz -> i2s=%lu Hz | trim=%ld ppm (SDIN=%lu, bit-perfect)\r\n\r\n",
               (unsigned long)rxb.ring_used_bytes,
               (unsigned long)rxb.a2dp_rate_hz, (unsigned long)rxb.cap_rate_hz,
               (long)i2s.apll_trim_ppm, (unsigned long)i2s.apll_sdin);
}

static void print_stats(void)
{
    i2s_tx_status_t i2s;
    bt_a2dp_sink_status_t st;
    ble_audio_rx_status_t bs;
    rx_dec_stats_t dec;
    a2dp_rx_backend_info_t rxb;

    i2s_tx_output_get_status(&i2s);
    bt_a2dp_sink_app_get_status(&st);
    bt_le_audio_rx_get_status(&bs);
    audio_decoder_pipeline_get_stats(&dec);
    audio_backend_a2dp_rx_get_info(&rxb);

    cli_printf("\r\n=== Runtime Counters ===\r\n");
    cli_printf("Classic   : %s pkts=%lu bytes=%llu dec=%lu err=%lu drops=%lu (%lu/%lu us, bud=%lu us)\r\n",
               rx_codec_kind_str(dec.active_codec),
               (unsigned long)st.rx_packets, (unsigned long long)st.rx_bytes,
               (unsigned long)dec.dec_frames, (unsigned long)dec.dec_errors,
               (unsigned long)dec.pkt_drops, (unsigned long)dec.dec_avg_us,
               (unsigned long)dec.dec_max_us, (unsigned long)dec.frame_budget_us);
    cli_printf("BLE Audio : %s sdus=%llu dec=%llu plc=%lu err=%lu drops=%lu (%lu/%lu us)\r\n",
               bt_le_audio_rx_codec_str(bs.active_codec),
               (unsigned long long)bs.rx_sdus, (unsigned long long)bs.dec_frames,
               (unsigned long)bs.plc_frames, (unsigned long)bs.dec_errors,
               (unsigned long)bs.rx_drops, (unsigned long)bs.dec_avg_us, (unsigned long)bs.dec_max_us);
    cli_printf("Backend   : rx_frm=%llu i2s_pull=%llu ovr=%lu und=%lu ring=%lu B\r\n",
               (unsigned long long)rxb.rx_frames, (unsigned long long)rxb.cap_frames,
               (unsigned long)rxb.rx_overruns, (unsigned long)rxb.cap_underruns,
               (unsigned long)rxb.ring_used_bytes);
    cli_printf("I2S DMA   : chunks=%lu tx_frm=%llu switches=%lu err=%lu\r\n\r\n",
               (unsigned long)i2s.dma_chunks, (unsigned long long)i2s.tx_frames,
               (unsigned long)i2s.rate_switches, (unsigned long)i2s.write_errors);
}

void rx_console_handle_command(const char *cmd)
{
    if (cmd == NULL) return;
    while (*cmd == ' ' || *cmd == '\t') cmd++;
    if (*cmd == '\0') return;

    if (strcmp(cmd, "help") == 0) {
        print_help();
    } else if (strcmp(cmd, "info") == 0) {
        print_info();
    } else if (strcmp(cmd, "stats") == 0) {
        print_stats();
    } else if (strcmp(cmd, "events") == 0) {
        cli_printf("\r\n=== Recent Dual-Mode Events ===\r\n");
        for (uint32_t i = 0; i < s_evt_cnt; i++) {
            const uint32_t idx = (s_evt_head + i) % RX_EVT_RING_CAP;
            cli_printf("  %s\r\n", s_evt_ring[idx]);
        }
        cli_printf("\r\n");
    } else if (strcmp(cmd, "events clear") == 0) {
        rt_base_t lvl = rt_hw_interrupt_disable();
        s_evt_head = 0u;
        s_evt_cnt  = 0u;
        rt_hw_interrupt_enable(lvl);
        cli_printf("Events cleared.\r\n");
    } else if (strcmp(cmd, "i2s") == 0 || strcmp(cmd, "i2s status") == 0) {
        i2s_tx_status_t i2s;
        i2s_tx_output_get_status(&i2s);
        cli_printf("I2S TX: init=%u run=%u active=%lu Hz tgt=%lu Hz native96=%u tone=%u chunks=%lu err=%lu\r\n",
                   (unsigned)i2s.initialized, (unsigned)i2s.running,
                   (unsigned long)i2s.active_rate_hz, (unsigned long)i2s.target_rate_hz,
                   (unsigned)i2s.native_96k_enabled, (unsigned)i2s.test_tone_enabled,
                   (unsigned long)i2s.dma_chunks, (unsigned long)i2s.write_errors);
    } else if (strncmp(cmd, "i2s ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        if (strncmp(arg, "rate ", 5) == 0) {
            uint32_t hz = (uint32_t)strtoul(arg + 5, NULL, 10);
            i2s_tx_output_request_rate(hz);
            cli_printf("I2S TX rate requested: %lu Hz\r\n", (unsigned long)hz);
        } else if (strncmp(arg, "tone ", 5) == 0) {
            const bool en = (ci_cmp(arg + 5, "on") == 0 || strcmp(arg + 5, "1") == 0);
            i2s_tx_output_set_test_tone(en);
            cli_printf("I2S 440 Hz test tone: %s\r\n", en ? "ON" : "OFF");
        } else if (strncmp(arg, "native96 ", 9) == 0) {
            const bool en = (ci_cmp(arg + 9, "on") == 0 || strcmp(arg + 9, "1") == 0);
            i2s_tx_output_set_native_96k(en);
            cli_printf("I2S native 88.2/96 kHz clock: %s\r\n", en ? "ON" : "OFF (ASRC->44.1/48k)");
        } else if (strcmp(arg, "probe") == 0) {
            i2s_tx_output_run_probe();
        } else if (strncmp(arg, "shift ", 6) == 0) {
            const bool en = (ci_cmp(arg + 6, "on") == 0 || strcmp(arg + 6, "1") == 0);
            i2s_tx_output_set_rshift8(en);
            cli_printf("I2S 24-bit right-shift-8: %s\r\n", en ? "ON (low 24b)" : "OFF (high 24b)");
        } else {
            cli_printf("Usage: rx i2s <status|probe|shift <on|off>|rate <44100|48000|88200|96000>|tone <on|off>|native96 <on|off>>\r\n");
        }
    } else if (strcmp(cmd, "volmode") == 0) {
        cli_printf("VolMode: %s\r\n", audio_backend_a2dp_rx_get_vol_dsp_mode() ? "dsp" : "bypass");
    } else if (strncmp(cmd, "volmode ", 8) == 0) {
        const char *arg = cmd + 8;
        while (*arg == ' ') arg++;
        if (ci_cmp(arg, "dsp") == 0) {
            audio_backend_a2dp_rx_set_vol_dsp_mode(true);
            cli_printf("VolMode -> dsp\r\n");
        } else if (ci_cmp(arg, "bypass") == 0) {
            audio_backend_a2dp_rx_set_vol_dsp_mode(false);
            cli_printf("VolMode -> bypass (0 dB bit-perfect)\r\n");
        } else {
            cli_printf("Usage: rx volmode <bypass|dsp>\r\n");
        }
    } else if (strcmp(cmd, "dsp") == 0) {
        audio_dsp_telemetry_t dt;
        audio_dsp_get_telemetry(&dt);
        cli_printf("DSP: master=%u rate=%lu Hz preamp=%.1f dB blocks=%llu\r\n",
                   (unsigned)dt.master_enable, (unsigned long)dt.active_rate_hz,
                   (double)dt.preamp_db, (unsigned long long)dt.blocks_processed);
    } else if (strncmp(cmd, "dsp ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        if (ci_cmp(arg, "on") == 0) {
            audio_dsp_set_master(true);
            cli_printf("DSP enabled\r\n");
        } else if (ci_cmp(arg, "off") == 0) {
            audio_dsp_set_master(false);
            cli_printf("DSP bypassed\r\n");
        } else if (ci_cmp(arg, "reset") == 0) {
            audio_dsp_reset_defaults();
            cli_printf("DSP reset to defaults\r\n");
        } else {
            cli_printf("Usage: rx dsp <on|off|reset>\r\n");
        }
    } else if (strncmp(cmd, "disc ", 5) == 0) {
        const char *arg = cmd + 5;
        while (*arg == ' ') arg++;
        const bool en = (ci_cmp(arg, "on") == 0 || strcmp(arg, "1") == 0);
        cli_printf("Classic discoverable %s: %s\r\n", en ? "ON" : "OFF",
                   app_err_to_str(bt_a2dp_sink_app_set_discoverable(en)));
    } else if (strcmp(cmd, "reconnect") == 0) {
        cli_printf("Classic reconnect last: %s\r\n", app_err_to_str(bt_a2dp_sink_app_reconnect_last()));
    } else if (strncmp(cmd, "autoconnect ", 12) == 0) {
        const char *arg = cmd + 12;
        while (*arg == ' ') arg++;
        const bool en = (ci_cmp(arg, "on") == 0 || strcmp(arg, "1") == 0);
        cli_printf("Auto-reconnect %s: %s\r\n", en ? "ON" : "OFF",
                   app_err_to_str(bt_a2dp_sink_app_set_auto_reconnect(en)));
    } else if (strcmp(cmd, "disconnect") == 0) {
        cli_printf("Classic disconnect: %s\r\n", app_err_to_str(bt_a2dp_sink_app_disconnect()));
    } else if (strncmp(cmd, "vol ", 4) == 0) {
        uint32_t v = (uint32_t)strtoul(cmd + 4, NULL, 10);
        if (v > 127u) v = 127u;
        cli_printf("AVRCP set volume %lu/127: %s\r\n", (unsigned long)v,
                   app_err_to_str(bt_a2dp_sink_app_set_volume((uint8_t)v)));
    } else if (strncmp(cmd, "btn ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        uint8_t pt = 0;
        if (ci_cmp(arg, "play") == 0) pt = APP_AVRC_KEY_PLAY;
        else if (ci_cmp(arg, "pause") == 0) pt = APP_AVRC_KEY_PAUSE;
        else if (ci_cmp(arg, "next") == 0) pt = APP_AVRC_KEY_FORWARD;
        else if (ci_cmp(arg, "prev") == 0) pt = APP_AVRC_KEY_BACKWARD;
        else if (ci_cmp(arg, "stop") == 0) pt = APP_AVRC_KEY_STOP;
        else if (ci_cmp(arg, "volup") == 0) pt = APP_AVRC_KEY_VOL_UP;
        else if (ci_cmp(arg, "voldown") == 0) pt = APP_AVRC_KEY_VOL_DOWN;
        else if (ci_cmp(arg, "mute") == 0) pt = APP_AVRC_KEY_MUTE;
        else {
            cli_printf("Usage: rx btn <play|pause|next|prev|stop|volup|voldown|mute>\r\n");
            return;
        }
        cli_printf("AVRCP key '%s': %s\r\n", arg, app_err_to_str(bt_a2dp_sink_app_send_key(pt)));
    } else if (strcmp(cmd, "ble") == 0 || strcmp(cmd, "ble status") == 0) {
        ble_audio_rx_status_t bs;
        bt_le_audio_rx_get_status(&bs);
        cli_printf("\r\n=== BLE Audio (BAP Unicast Server: LC3 + LC3plus-HR) ===\r\n");
        cli_printf("Init/Adv : init=%u adv_en=%u adv_act=%u | conn=%u (idx=%u) stream=%u\r\n",
                   (unsigned)bs.initialized, (unsigned)bs.adv_enabled, (unsigned)bs.adv_active,
                   (unsigned)bs.connected, (unsigned)bs.conn_handle, (unsigned)bs.streaming);
        if (bs.connected) {
            cli_printf("Peer     : %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                       bs.peer_addr_msb[0], bs.peer_addr_msb[1], bs.peer_addr_msb[2],
                       bs.peer_addr_msb[3], bs.peer_addr_msb[4], bs.peer_addr_msb[5]);
        }
        if (bs.streaming) {
            cli_printf("Active   : %s @ %lu Hz, %lu us, %u B/ch, %u CIS (%u ch)\r\n",
                       bt_le_audio_rx_codec_str(bs.active_codec), (unsigned long)bs.sample_rate_hz,
                       (unsigned long)bs.frame_us, (unsigned)bs.frame_bytes,
                       (unsigned)bs.active_cis_cnt, (unsigned)bs.channels);
        }
        cli_printf("RX Stats : sdus=%llu dec=%llu plc=%lu drops=%lu err=%lu (%lu/%lu us)\r\n\r\n",
                   (unsigned long long)bs.rx_sdus, (unsigned long long)bs.dec_frames,
                   (unsigned long)bs.plc_frames, (unsigned long)bs.rx_drops,
                   (unsigned long)bs.dec_errors, (unsigned long)bs.dec_avg_us, (unsigned long)bs.dec_max_us);
    } else if (strncmp(cmd, "ble ", 4) == 0) {
        const char *arg = cmd + 4;
        while (*arg == ' ') arg++;
        if (ci_cmp(arg, "adv on") == 0) {
            cli_printf("BLE Audio advertising ON: %s\r\n", app_err_to_str(bt_le_audio_rx_set_adv(true)));
        } else if (ci_cmp(arg, "adv off") == 0) {
            cli_printf("BLE Audio advertising OFF: %s\r\n", app_err_to_str(bt_le_audio_rx_set_adv(false)));
        } else if (ci_cmp(arg, "disconnect") == 0) {
            cli_printf("BLE Audio disconnect: %s\r\n", app_err_to_str(bt_le_audio_rx_disconnect()));
        } else {
            cli_printf("Usage: rx ble <status|adv on|adv off|disconnect>\r\n");
        }
    } else if (strcmp(cmd, "ctkd") == 0) {
        bt_ctkd_diag_t d;
        bt_ctkd_get_diag(&d);
        cli_printf("\r\n=== BR/EDR -> BLE CTKD Diagnostics ===\r\n");
        cli_printf("Page1Feat : 0x%02X (SSP=%u LE=%u Simul=%u SC=%u)\r\n",
                   (unsigned)d.page1_feat,
                   (unsigned)((d.page1_feat >> 0) & 1u),
                   (unsigned)((d.page1_feat >> 1) & 1u),
                   (unsigned)((d.page1_feat >> 2) & 1u),
                   (unsigned)((d.page1_feat >> 3) & 1u));
        cli_printf("BR Link   : enc_mode=%u (2=SC-P256) | lk_type=0x%02X | lk_cache=%u\r\n",
                   (unsigned)d.last_enc_mode, (unsigned)d.last_lk_type, (unsigned)d.lk_cache_cnt);
        cli_printf("L2CAP/SMP : info02_patch=%u | info03_rsp=%u | smp_rx=%u | ltk_ok=%u | irk_rx=%u\r\n\r\n",
                   (unsigned)d.info02_patched, (unsigned)d.info03_replied,
                   (unsigned)d.smp_rx_cnt, (unsigned)d.ltk_derived_cnt, (unsigned)d.irk_rx_cnt);
    } else if (strcmp(cmd, "clearbond") == 0) {
        bt_a2dp_sink_app_clear_bonds();
        bt_le_audio_rx_clear_bonds();
        cli_printf("Cleared Classic BT + BLE bond records.\r\n");
    } else if (strcmp(cmd, "reboot") == 0) {
        cli_printf("Rebooting...\r\n");
        uac2_led_set_state(UAC2_LED_REBOOTING);
        rt_thread_mdelay(50);
        HAL_PMU_Reboot();
    } else {
        cli_printf("Unknown command '%s'. Type 'rx help'.\r\n", cmd);
    }
}

void rx_console_feed_cdc_rx(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
}

app_err_t rx_console_init(void)
{
    if (s_cli_mtx == RT_NULL) {
        s_cli_mtx = rt_mutex_create("rx_cli", RT_IPC_FLAG_PRIO);
    }
    return APP_OK;
}

static void rx_msh_cmd(int argc, char **argv)
{
    if (argc < 2) {
        rx_console_handle_command("help");
        return;
    }
    char buf[160];
    size_t pos = 0;
    for (int i = 1; i < argc && pos + 2u < sizeof(buf); i++) {
        if (i > 1) buf[pos++] = ' ';
        size_t alen = strlen(argv[i]);
        if (pos + alen >= sizeof(buf)) alen = sizeof(buf) - pos - 1u;
        memcpy(buf + pos, argv[i], alen);
        pos += alen;
    }
    buf[pos] = '\0';
    rx_console_handle_command(buf);
}
MSH_CMD_EXPORT_ALIAS(rx_msh_cmd, rx, Dual-mode Hi-Res BT Audio RX console);
