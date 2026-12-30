/*
 * Classic BT A2DP Sink + AVRCP Manager (SF32LB52 / SiFli BTS2)
 *
 * Directly replicates the dual-mode switching & arbitration logic from
 * esp32s31_a2dp_ble_rx/main/bt_a2dp_sink_app.c:
 *   - Unified dual-mode local name & CoD 0x2C4404 (Bit14 LE Audio flag)
 *   - On Classic A2DP Connected: disable BR/EDR scan, remember last peer BDA
 *   - On Classic A2DP Disconnected: if BLE Audio is NOT streaming, stop backend
 *     streaming, restore BR/EDR connectable+discoverable, and re-enable BLE Adv
 *   - On Classic A2DP Start/Suspend: guard audio_backend rate & streaming against
 *     active BLE Audio stream (!bt_le_audio_rx_is_streaming())
 *   - Boot auto-reconnect thread (1.8 s settle + 3 attempts x 6 s)
 *   - AVRCP CT/TG absolute volume -> shared audio_backend_a2dp_rx_set_bt_volume()
 */

#include "bt_a2dp_sink_app.h"
#include "bt_ctkd_bridge.h"
#include "bt_a2dp_vendor_ext.h"
#include "audio_backend_a2dp_rx.h"
#include "audio_decoder_pipeline.h"
#include "bt_le_audio_rx.h"
#include "rx_console.h"
#include "uac2_led.h"

#include <stdio.h>
#include <string.h>
#include <rtthread.h>
#include <rthw.h>
#include "bf0_sibles.h"
#include "bts2_app_inc.h"
#include "bt_connection_manager.h"
#include <zephyr/bluetooth/bluetooth.h>
#if defined(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif
#include "gap_api.h"

#define DBG_TAG "a2dp_sink_app"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define BT_STACK_READY_MSG  1u

static bt_a2dp_sink_status_t s_st = {
    .auto_reconnect = true,
    .active_codec   = RX_CODEC_SBC,
    .sample_rate_hz = 44100u,
    .avrc_vol       = 100u,
};

static volatile bool s_connecting       = false;
static volatile bool s_stop_auto_reconn = false;
static rt_mailbox_t  s_ready_mb         = RT_NULL;

extern bts2_app_stru *bts2g_app_p;

static bool is_bda_nonzero(const uint8_t bda[6])
{
    for (int i = 0; i < 6; i++) {
        if (bda[i] != 0u) return true;
    }
    return false;
}

static void update_led(void)
{
    if (bt_le_audio_rx_is_streaming()) {
        uac2_led_set_state(UAC2_LED_BT_LDAC);
        return;
    }
    if (s_st.connected) {
        if (s_st.active_codec == RX_CODEC_LDAC || s_st.active_codec == RX_CODEC_LHDCV5) {
            uac2_led_set_state(UAC2_LED_BT_LDAC);
        } else if (s_st.active_codec == RX_CODEC_AAC ||
                   s_st.active_codec == RX_CODEC_APTX_HD ||
                   s_st.active_codec == RX_CODEC_APTX ||
                   s_st.active_codec == RX_CODEC_APTX_LL) {
            uac2_led_set_state(UAC2_LED_BT_AAC);
        } else {
            uac2_led_set_state(UAC2_LED_BT_SBC);
        }
    } else if (s_st.discoverable) {
        uac2_led_set_state(UAC2_LED_BT_SCANNING);
    } else {
        uac2_led_set_state(UAC2_LED_BT_IDLE);
    }
}

static void save_last_bda(const uint8_t bda[6])
{
    if (!is_bda_nonzero(bda)) {
        return;
    }
    rt_base_t lvl = rt_hw_interrupt_disable();
    memcpy(s_st.last_peer_bda, bda, 6u);
    s_st.has_last_peer = true;
    rt_hw_interrupt_enable(lvl);
}

static void sync_active_a2dp_codec_from_stack(uint8_t shdl)
{
    rx_codec_kind_t codec = RX_CODEC_SBC;
    uint32_t        hz    = 44100u;
    uint8_t         ch    = 2u;
    uint8_t         bd    = 16u;

    bt_a2dp_vendor_cfg_t vcfg;
    if (bt_a2dp_vendor_get_negotiated_cfg(&vcfg)) {
        hz = vcfg.sample_rate_hz ? vcfg.sample_rate_hz : 48000u;
        ch = vcfg.channels ? vcfg.channels : 2u;
        bd = vcfg.bit_depth ? vcfg.bit_depth : 24u;
        switch (vcfg.vendor_id) {
        case BT_VENDOR_LDAC:    codec = RX_CODEC_LDAC;    break;
        case BT_VENDOR_LHDCV5:  codec = RX_CODEC_LHDCV5;  break;
        case BT_VENDOR_APTX_HD: codec = RX_CODEC_APTX_HD; break;
        case BT_VENDOR_APTX:    codec = RX_CODEC_APTX;    break;
        case BT_VENDOR_APTX_LL: codec = RX_CODEC_APTX_LL; break;
        default:                codec = RX_CODEC_SBC;     break;
        }
        LOG_I("Vendor A2DP negotiated: %s @ %lu Hz, %u ch, %u-bit",
              rx_codec_kind_str(codec), (unsigned long)hz, (unsigned)ch, (unsigned)bd);
    } else {
        bts2s_av_inst_data *inst = bt_av_get_inst_data();
        if (inst != NULL) {
            U8 con_idx = bt_av_get_idx_from_shdl(inst, shdl);
            if (con_idx >= MAX_CONNS) {
                con_idx = inst->con_idx;
            }
            if (con_idx < MAX_CONNS) {
                if (inst->con[con_idx].snk_data.codec == AV_MPEG24_AAC) {
                    codec = RX_CODEC_AAC;
                    bd    = 16u;
#ifdef CFG_AV_AAC
                    if (inst->con[con_idx].act_aac_cfg.sample_freq >= 8000u) {
                        hz = inst->con[con_idx].act_aac_cfg.sample_freq;
                    } else {
                        hz = 48000u;
                    }
                    ch = (inst->con[con_idx].act_aac_cfg.chnls == 1u) ? 1u : 2u;
#else
                    hz = 48000u;
#endif
                } else {
                    codec = RX_CODEC_SBC;
                    bd    = 16u;
                    if (inst->con[con_idx].act_cfg.sample_freq >= 8000u) {
                        hz = inst->con[con_idx].act_cfg.sample_freq;
                    }
                    ch = (inst->con[con_idx].act_cfg.chnl_mode == SBC_MONO) ? 1u : 2u;
                }
            }
        }
    }

    rt_base_t lvl = rt_hw_interrupt_disable();
    s_st.active_codec   = codec;
    s_st.sample_rate_hz = hz;
    rt_hw_interrupt_enable(lvl);

    /* Dual-Mode Arbitration: only update shared backend rate if BLE Audio is NOT streaming */
    if (!bt_le_audio_rx_is_streaming()) {
        audio_backend_a2dp_rx_set_rate(hz);
    }
    (void)audio_decoder_pipeline_configure(codec, hz, ch, bd);
    update_led();
}

static void rx_auto_reconn_thread(void *arg)
{
    (void)arg;
    /* Give peer host/phone 1.8 s to initiate connection first and let SEPs settle */
    rt_thread_mdelay(1800);

    for (int attempt = 1; attempt <= 3 && !s_stop_auto_reconn; attempt++) {
        bool do_conn = false;
        uint8_t target[6] = { 0 };

        rt_base_t lvl = rt_hw_interrupt_disable();
        if (s_st.auto_reconnect && s_st.has_last_peer && !s_st.connected && !s_connecting) {
            memcpy(target, s_st.last_peer_bda, 6u);
            do_conn = true;
        }
        rt_hw_interrupt_enable(lvl);

        if (!do_conn) {
            break;
        }

        LOG_I("Auto-reconnect attempt %d/3 -> %02X:%02X:%02X:%02X:%02X:%02X",
              attempt, target[0], target[1], target[2], target[3], target[4], target[5]);
        s_connecting = true;
        bt_err_t err = bt_interface_conn_ext((unsigned char *)target, BT_PROFILE_A2DP);
        if (err != BT_EOK) {
            s_connecting = false;
            LOG_W("Auto-reconnect call failed: %d", (int)err);
        }

        /* Wait up to 6 s for connection result before next retry */
        for (int t = 0; t < 60 && !s_stop_auto_reconn; t++) {
            rt_thread_mdelay(100);
            if (s_st.connected) {
                return;
            }
            if (!s_connecting && t >= 25) {
                break;
            }
        }
    }
}

static int bt_app_interface_event_cb(uint16_t type, uint16_t event_id, uint8_t *data, uint16_t data_len)
{
    (void)data_len;

    if (type == BT_NOTIFY_COMMON) {
        switch (event_id) {
        case BT_NOTIFY_COMMON_BT_STACK_READY:
            if (s_ready_mb != RT_NULL) {
                rt_mb_send(s_ready_mb, BT_STACK_READY_MSG);
            }
            break;

        case BT_NOTIFY_COMMON_ACL_CONNECTED:
            rx_console_record_event("BR ACL CONN");
            break;

        case BT_NOTIFY_COMMON_ACL_DISCONNECTED:
            rx_console_record_event("BR ACL DISC");
            break;

        case BT_NOTIFY_COMMON_USER_CONFIRM_IND:
            if (data != NULL) {
                bt_notify_pair_confirm_t *cfm = (bt_notify_pair_confirm_t *)data;
                LOG_I("SSP confirm num=%06lu -> auto-accept", (unsigned long)cfm->num_val);
                (void)bt_interface_user_confirm_res(cfm->mac.addr, 1u);
            }
            break;

        default:
            break;
        }
    } else if (type == BT_NOTIFY_A2DP) {
        switch (event_id) {
        case BT_NOTIFY_A2DP_PROFILE_CONNECTED: {
            bt_notify_profile_state_info_t *info = (bt_notify_profile_state_info_t *)data;
            if (info != NULL && info->res == BTS2_SUCC) {
                const uint8_t *bda = info->mac.addr;
                s_connecting = false;
                rt_base_t lvl = rt_hw_interrupt_disable();
                s_st.connected    = true;
                s_st.discoverable = false;
                memcpy(s_st.peer_bda, bda, 6u);
                rt_hw_interrupt_enable(lvl);

                save_last_bda(bda);
                /* Exact esp32s31 logic: disable Classic scan once A2DP connects */
                (void)bt_interface_set_scan_mode(0u, 0u);
                rx_console_record_event("A2DP CONN %02X:%02X:%02X:%02X:%02X:%02X",
                                        bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
                LOG_I("A2DP connected [%02X:%02X:%02X:%02X:%02X:%02X]",
                      bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
                update_led();
            }
            break;
        }

        case BT_NOTIFY_A2DP_PROFILE_DISCONNECTED: {
            bt_notify_profile_state_info_t *info = (bt_notify_profile_state_info_t *)data;
            const uint8_t *bda = info ? info->mac.addr : s_st.peer_bda;
            const int rsn      = info ? (int)info->res : 0;
            s_connecting = false;

            rt_base_t lvl = rt_hw_interrupt_disable();
            s_st.connected    = false;
            s_st.streaming    = false;
            s_st.discoverable = true;
            memset(s_st.peer_bda, 0, sizeof(s_st.peer_bda));
            s_st.peer_name[0] = '\0';
            rt_hw_interrupt_enable(lvl);

            rx_console_record_event("A2DP DISC %02X:%02X:%02X:%02X:%02X:%02X rsn=%d",
                                    bda[0], bda[1], bda[2], bda[3], bda[4], bda[5], rsn);
            LOG_I("A2DP disconnected rsn=%d", rsn);

            /* Exact esp32s31 Dual-Mode Arbitration:
             * Only touch backend streaming / BR scan / BLE adv if BLE Audio is NOT streaming */
            if (!bt_le_audio_rx_is_streaming()) {
                audio_backend_a2dp_rx_set_streaming(false);
                /* Ensure Controller Page 1 Host Features advertise LE=1, Simultaneous=1, SC=1 for BR->LE CTKD */
        bt_ctkd_enable_controller_flags();

        (void)bt_interface_set_scan_mode(1u, 1u);
                (void)bt_le_audio_rx_set_adv(true);
            }
            update_led();
            break;
        }

        case BT_NOTIFY_A2DP_START_IND:
        case BT_NOTIFY_A2DP_START_CFM: {
            const uint8_t shdl = (data != NULL) ? data[0] : 0u;
            sync_active_a2dp_codec_from_stack(shdl);

            rt_base_t lvl = rt_hw_interrupt_disable();
            s_st.streaming = true;
            const uint32_t cur_hz = s_st.sample_rate_hz;
            rt_hw_interrupt_enable(lvl);

            LOG_I("A2DP audio state: Started (%s @ %lu Hz)",
                  rx_codec_kind_str(s_st.active_codec), (unsigned long)cur_hz);
            if (!bt_le_audio_rx_is_streaming()) {
                if (cur_hz >= 8000u) {
                    audio_backend_a2dp_rx_set_rate(cur_hz);
                }
                audio_backend_a2dp_rx_set_streaming(true);
            }
            break;
        }

        case BT_NOTIFY_A2DP_SUSPEND_IND:
        case BT_NOTIFY_A2DP_SUSPEND_CFM: {
            rt_base_t lvl = rt_hw_interrupt_disable();
            s_st.streaming = false;
            rt_hw_interrupt_enable(lvl);

            LOG_I("A2DP audio state: Suspended");
            if (!bt_le_audio_rx_is_streaming()) {
                audio_backend_a2dp_rx_set_streaming(false);
            }
            audio_decoder_pipeline_reset();
            break;
        }

        case BT_NOTIFY_A2DP_DATA_IND: {
            bt_notify_a2dp_data_t *pkt = (bt_notify_a2dp_data_t *)data;
            if (pkt != NULL && pkt->data != NULL && pkt->data_length > 0u) {
                s_st.rx_packets++;
                s_st.rx_bytes += pkt->data_length;
                audio_decoder_pipeline_enqueue_raw(pkt->data, pkt->data_length);
            }
            break;
        }

        default:
            break;
        }
    } else if (type == BT_NOTIFY_AVRCP) {
        switch (event_id) {
        case BT_NOTIFY_AVRCP_PROFILE_CONNECTED: {
            bt_notify_profile_state_info_t *info = (bt_notify_profile_state_info_t *)data;
            rt_base_t lvl = rt_hw_interrupt_disable();
            s_st.avrc_ct_connected = true;
            s_st.avrc_tg_connected = true;
            rt_hw_interrupt_enable(lvl);
            if (info != NULL) {
                bt_interface_set_avrcp_role_ext(&info->mac, AVRCP_CT);
            }
            LOG_I("AVRCP connected");
            break;
        }

        case BT_NOTIFY_AVRCP_PROFILE_DISCONNECTED: {
            rt_base_t lvl = rt_hw_interrupt_disable();
            s_st.avrc_ct_connected       = false;
            s_st.avrc_tg_connected       = false;
            s_st.avrc_vol_ntf_registered = false;
            rt_hw_interrupt_enable(lvl);
            LOG_I("AVRCP disconnected");
            break;
        }

        case BT_NOTIFY_AVRCP_VOLUME_CHANGED_REGISTER: {
            rt_base_t lvl = rt_hw_interrupt_disable();
            s_st.avrc_vol_ntf_registered = true;
            rt_hw_interrupt_enable(lvl);
            LOG_I("AVRCP volume change notification registered");
            break;
        }

        case BT_NOTIFY_AVRCP_ABSOLUTE_VOLUME: {
            if (data != NULL) {
                const uint8_t v = data[0] & 0x7Fu;
                rt_base_t lvl = rt_hw_interrupt_disable();
                s_st.avrc_vol = v;
                s_st.avrc_vol_rx_count++;
                rt_hw_interrupt_enable(lvl);
                audio_backend_a2dp_rx_set_bt_volume((uint8_t)(((uint32_t)v * 255u + 63u) / 127u), v == 0u);
                LOG_I("AVRCP SetAbsoluteVolume <- %u/127", (unsigned)v);
            }
            break;
        }

        default:
            break;
        }
    }

    return 0;
}

app_err_t bt_a2dp_sink_app_init(void)
{
    if (s_st.initialized) {
        return APP_OK;
    }

    s_ready_mb = rt_mb_create("bt_rdy", 4, RT_IPC_FLAG_FIFO);
    if (s_ready_mb == RT_NULL) {
        return APP_ERR_NO_MEM;
    }

    bt_interface_register_bt_event_notify_callback(bt_app_interface_event_cb);

    /* Bring up shared Dual-Mode controller (LCPU + ZBT + BTS2) AFTER registering BTS2 callback */
    int bt_err = bt_enable(NULL);
    if (bt_err != 0) {
        LOG_E("bt_enable() failed: %d", bt_err);
        return APP_FAIL;
    }

#if defined(CONFIG_SETTINGS)
    /* Required when CONFIG_BT_SETTINGS=y: triggers bt_finalize_init() -> bts2_main()
     * and unlocks dynamic GATT registration (TMAS / ASCS / VCS / PACS). */
    int serr = settings_load();
    if (serr != 0) {
        LOG_W("settings_load() returned %d", serr);
    } else {
        LOG_I("settings_load() OK (BTS2 + ZBT finalized)");
    }
#endif

    rt_uint32_t val = 0;
    if (rt_mb_recv(s_ready_mb, &val, rt_tick_from_millisecond(8000)) == RT_EOK && val == BT_STACK_READY_MSG) {
        LOG_I("Classic BT stack ready; configuring Dual-Mode A2DP Sink '%s'", APP_BT_LOCAL_NAME);
        bt_interface_set_local_name((int)strlen(APP_BT_LOCAL_NAME), (void *)APP_BT_LOCAL_NAME);

        /* Set Classic BT CoD = 0x2C4404 (Audio | Capturing | Rendering | Bit 14 LE Audio) */
        if (bts2g_app_p != NULL) {
            gap_wr_dev_cls_req(bts2g_app_p->phdl, (U24)APP_BT_COD_LE_AUDIO);
            LOG_I("Requested Classic BT CoD=0x%06X (LE Audio bit14)", (unsigned)APP_BT_COD_LE_AUDIO);
        }

        /* Ensure Controller Page 1 Host Features advertise LE=1, Simultaneous=1, SC=1 for BR->LE CTKD */
        bt_ctkd_enable_controller_flags();

        (void)bt_interface_set_scan_mode(1u, 1u);
    } else {
        LOG_W("Timed out waiting for BT_NOTIFY_COMMON_BT_STACK_READY (continuing)");
    }

    rt_base_t lvl = rt_hw_interrupt_disable();
    s_st.initialized  = true;
    s_st.discoverable = true;
    rt_hw_interrupt_enable(lvl);
    update_led();

    if (s_st.auto_reconnect && s_st.has_last_peer) {
        s_stop_auto_reconn = false;
        rt_thread_t tid = rt_thread_create("rx_reconn", rx_auto_reconn_thread, RT_NULL, 2048, 18, 10);
        if (tid != RT_NULL) {
            rt_thread_startup(tid);
        }
    }

    return APP_OK;
}

app_err_t bt_a2dp_sink_app_set_scan_mode(bool connectable, bool discoverable)
{
    if (!s_st.initialized) {
        return APP_ERR_INVALID_STATE;
    }
    (void)bt_interface_set_scan_mode(discoverable ? 1u : 0u, connectable ? 1u : 0u);
    rt_base_t lvl = rt_hw_interrupt_disable();
    s_st.discoverable = discoverable;
    rt_hw_interrupt_enable(lvl);
    update_led();
    return APP_OK;
}

app_err_t bt_a2dp_sink_app_set_discoverable(bool enable)
{
    return bt_a2dp_sink_app_set_scan_mode(true, enable);
}

app_err_t bt_a2dp_sink_app_set_auto_reconnect(bool enable)
{
    rt_base_t lvl = rt_hw_interrupt_disable();
    s_st.auto_reconnect = enable;
    rt_hw_interrupt_enable(lvl);
    if (!enable) {
        s_stop_auto_reconn = true;
    }
    return APP_OK;
}

app_err_t bt_a2dp_sink_app_reconnect_last(void)
{
    if (!s_st.initialized) {
        return APP_ERR_INVALID_STATE;
    }
    uint8_t target[6] = { 0 };
    rt_base_t lvl = rt_hw_interrupt_disable();
    const bool ok = s_st.has_last_peer && !s_st.connected;
    if (ok) memcpy(target, s_st.last_peer_bda, 6u);
    rt_hw_interrupt_enable(lvl);
    if (!ok) {
        return s_st.connected ? APP_ERR_INVALID_STATE : APP_ERR_NOT_FOUND;
    }
    s_connecting = true;
    bt_err_t err = bt_interface_conn_ext((unsigned char *)target, BT_PROFILE_A2DP);
    if (err != BT_EOK) {
        s_connecting = false;
        return APP_FAIL;
    }
    return APP_OK;
}

app_err_t bt_a2dp_sink_app_disconnect(void)
{
    if (!s_st.initialized || !s_st.connected) {
        return APP_ERR_INVALID_STATE;
    }
    s_stop_auto_reconn = true;
    uint8_t peer[6] = { 0 };
    rt_base_t lvl = rt_hw_interrupt_disable();
    memcpy(peer, s_st.peer_bda, 6u);
    rt_hw_interrupt_enable(lvl);
    return (bt_interface_disc_ext((unsigned char *)peer, BT_PROFILE_A2DP) == BT_EOK) ? APP_OK : APP_FAIL;
}

app_err_t bt_a2dp_sink_app_set_volume(uint8_t vol_0_127)
{
    if (vol_0_127 > 127u) vol_0_127 = 127u;
    rt_base_t lvl = rt_hw_interrupt_disable();
    s_st.avrc_vol = vol_0_127;
    const bool conn = s_st.avrc_tg_connected;
    rt_hw_interrupt_enable(lvl);
    if (!conn) {
        return APP_ERR_INVALID_STATE;
    }
    return (bt_interface_avrcp_set_absolute_volume_as_ct_role(vol_0_127) == BT_EOK) ? APP_OK : APP_FAIL;
}

app_err_t bt_a2dp_sink_app_send_key(uint8_t pt_cmd)
{
    if (!s_st.avrc_ct_connected) {
        return APP_ERR_INVALID_STATE;
    }
    bt_notify_device_mac_t mac;
    rt_base_t lvl = rt_hw_interrupt_disable();
    memcpy(mac.addr, s_st.peer_bda, 6u);
    rt_hw_interrupt_enable(lvl);

    switch (pt_cmd) {
    case APP_AVRC_KEY_PLAY:     bt_interface_avrcp_play_ext(&mac);     return APP_OK;
    case APP_AVRC_KEY_PAUSE:    bt_interface_avrcp_pause_ext(&mac);    return APP_OK;
    case APP_AVRC_KEY_STOP:     bt_interface_avrcp_stop_ext(&mac);     return APP_OK;
    case APP_AVRC_KEY_FORWARD:  bt_interface_avrcp_next_ext(&mac);     return APP_OK;
    case APP_AVRC_KEY_BACKWARD: bt_interface_avrcp_previous_ext(&mac); return APP_OK;
    case APP_AVRC_KEY_VOL_UP: {
        uint8_t nv = (s_st.avrc_vol <= 119u) ? (uint8_t)(s_st.avrc_vol + 8u) : 127u;
        return bt_a2dp_sink_app_set_volume(nv);
    }
    case APP_AVRC_KEY_VOL_DOWN: {
        uint8_t nv = (s_st.avrc_vol >= 8u) ? (uint8_t)(s_st.avrc_vol - 8u) : 0u;
        return bt_a2dp_sink_app_set_volume(nv);
    }
    case APP_AVRC_KEY_MUTE:
        return bt_a2dp_sink_app_set_volume(0u);
    default:
        return APP_ERR_INVALID_ARG;
    }
}

void bt_a2dp_sink_app_get_status(bt_a2dp_sink_status_t *out)
{
    if (out == NULL) return;
    rt_base_t lvl = rt_hw_interrupt_disable();
    *out = s_st;
    rt_hw_interrupt_enable(lvl);
}

void bt_a2dp_sink_app_clear_bonds(void)
{
#ifdef BSP_BT_CONNECTION_MANAGER
    bt_cm_delete_bonded_devs();
#endif
    rt_base_t lvl = rt_hw_interrupt_disable();
    s_st.has_last_peer = false;
    memset(s_st.last_peer_bda, 0, sizeof(s_st.last_peer_bda));
    rt_hw_interrupt_enable(lvl);
}
