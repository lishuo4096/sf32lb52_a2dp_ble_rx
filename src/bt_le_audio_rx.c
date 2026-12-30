/*
 * BLE Audio (BAP Unicast Server) RX Manager — Standard LC3 & Optional LC3plus HR
 *
 * Directly replicates the dual-mode switching & arbitration logic from
 * esp32s31_a2dp_ble_rx/main/bt_le_audio_rx.c on SiFli-SDK v2.5.2 Zephyr BT (ZBT):
 *   - Dual-Mode Extended Advertising (BT_LE_AD_GENERAL WITHOUT BT_LE_AD_NO_BREDR)
 *     carrying Appearance (0x0942), ASCS/CAS/TMAS/PACS/VCS UUIDs, TMAS Role,
 *     CAS General Announcement, ASCS Audio Announcement, and Unified Local Name
 *   - 2 Sink ASEs, PACS Sink Location (FL|FR), Supported/Available Contexts,
 *     TMAP (UMR|CT), VCP Volume Renderer -> shared audio_backend_a2dp_rx_set_bt_volume()
 *   - Real-time RT-Thread LC3 decoder with single stereo CIS, mono CIS, and
 *     dual mono CIS CIG-timestamp pairing + PLC -> S24->Q31 stereo PCM
 *   - Exact Dual-Mode Preemption & Classic A2DP Seamless Handback (OPEN-015):
 *       * BLE stream start: silence Classic BR/EDR scan, take audio backend ownership
 *       * BLE stream stop : free LC3 decoder SRAM, restore Classic scan if unconnected,
 *                           restore Classic sample rate if A2DP is still streaming
 */

#include "bt_le_audio_rx.h"
#include "audio_backend_a2dp_rx.h"
#include "bt_a2dp_sink_app.h"
#include "dwt_timer.h"
#include "rx_console.h"
#include "uac2_led.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <rtthread.h>

#include <zephyr/autoconf.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/audio/audio.h>
#include <zephyr/bluetooth/audio/bap.h>
#include <zephyr/bluetooth/audio/lc3.h>
#include <zephyr/bluetooth/audio/pacs.h>
#include <zephyr/bluetooth/audio/tmap.h>
#include <zephyr/bluetooth/audio/vcp.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/byteorder.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/iso.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/util.h>
#include "lc3.h"
#ifndef LC3_HR_MAX_FRAME_BYTES
#error "HR liblc3 header (src/codecs/liblc3/include/lc3.h) must precede zephyr_bt/include/liblc3"
#endif

#define DBG_TAG "ble_rx"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define MAX_SNK_STREAMS         2u
#define BLE_RX_POOL_SLOTS       24u
#define BLE_RX_MAX_SDU_BYTES    640u
#define BLE_DEC_TASK_STACK      (12u * 1024u)
#define BLE_DEC_TASK_PRIO       13u

#define SINK_LOCATION           (BT_AUDIO_LOCATION_FRONT_LEFT | BT_AUDIO_LOCATION_FRONT_RIGHT)
#define SINK_CONTEXT            (BT_AUDIO_CONTEXT_TYPE_UNSPECIFIED | \
                                 BT_AUDIO_CONTEXT_TYPE_CONVERSATIONAL | \
                                 BT_AUDIO_CONTEXT_TYPE_MEDIA | \
                                 BT_AUDIO_CONTEXT_TYPE_GAME | \
                                 BT_AUDIO_CONTEXT_TYPE_INSTRUCTIONAL | \
                                 BT_AUDIO_CONTEXT_TYPE_VOICE_ASSISTANTS | \
                                 BT_AUDIO_CONTEXT_TYPE_LIVE | \
                                 BT_AUDIO_CONTEXT_TYPE_SOUND_EFFECTS | \
                                 BT_AUDIO_CONTEXT_TYPE_NOTIFICATIONS | \
                                 BT_AUDIO_CONTEXT_TYPE_RINGTONE | \
                                 BT_AUDIO_CONTEXT_TYPE_ALERTS)

/* Standard LC3 PACS Sink Capability (8..48 kHz, 7.5/10 ms, 1-2 ch, 30..155 B/frame, max 2 frames/SDU) */
static const struct bt_audio_codec_cap s_lc3_codec_cap = BT_AUDIO_CODEC_CAP_LC3(
    BT_AUDIO_CODEC_CAP_FREQ_8KHZ |
    BT_AUDIO_CODEC_CAP_FREQ_16KHZ |
    BT_AUDIO_CODEC_CAP_FREQ_24KHZ |
    BT_AUDIO_CODEC_CAP_FREQ_32KHZ |
    BT_AUDIO_CODEC_CAP_FREQ_44KHZ |
    BT_AUDIO_CODEC_CAP_FREQ_48KHZ,
    BT_AUDIO_CODEC_CAP_DURATION_7_5 | BT_AUDIO_CODEC_CAP_DURATION_10,
    BT_AUDIO_CODEC_CAP_CHAN_COUNT_SUPPORT(1, 2),
    30u,
    155u,
    2u,
    SINK_CONTEXT);

static struct bt_pacs_cap s_pacs_cap_lc3 = {
    .codec_cap = &s_lc3_codec_cap,
};

#ifdef LC3_HR_MAX_FRAME_BYTES
/* Optional Vendor LC3plus HR PACS capability when HR-capable liblc3 is active */
static const struct bt_audio_codec_cap s_lc3plus_codec_cap = {
    .path_id = BT_ISO_DATA_PATH_HCI,
    .id      = 0xFFu,
    .cid     = BLE_AUDIO_LC3PLUS_CID,
    .vid     = BLE_AUDIO_LC3PLUS_VID,
    .data_len = 22u,
    .data = {
        0x03u, BT_AUDIO_CODEC_CAP_TYPE_FREQ, 0x80u, 0x02u,
        0x02u, BT_AUDIO_CODEC_CAP_TYPE_DURATION, 0x06u,
        0x02u, BT_AUDIO_CODEC_CAP_TYPE_CHAN_COUNT, 0x03u,
        0x05u, BT_AUDIO_CODEC_CAP_TYPE_FRAME_LEN, 0x5Du, 0x00u, 0x71u, 0x02u,
        0x02u, BT_AUDIO_CODEC_CAP_TYPE_FRAME_COUNT, 0x02u,
        0x03u, BLE_AUDIO_LC3PLUS_LTV_HR, 0x01u, 24u,
    },
    .meta_len = 4u,
    .meta = {
        0x03u, BT_AUDIO_METADATA_TYPE_PREF_CONTEXT,
        (uint8_t)(SINK_CONTEXT & 0xFFu), (uint8_t)((SINK_CONTEXT >> 8) & 0xFFu),
    },
};

static struct bt_pacs_cap s_pacs_cap_lc3plus = {
    .codec_cap = &s_lc3plus_codec_cap,
};
#endif

static const struct bt_bap_qos_cfg_pref s_qos_pref_10ms =
    BT_BAP_QOS_CFG_PREF(true, BT_GAP_LE_PHY_2M, 4u, 30u, 20000u, 40000u, 20000u, 40000u);

static const struct bt_bap_qos_cfg_pref s_qos_pref_5ms =
    BT_BAP_QOS_CFG_PREF(true, BT_GAP_LE_PHY_2M, 3u, 20u, 10000u, 40000u, 10000u, 20000u);

typedef struct {
    bool     hrmode;
    uint32_t sr_hz;
    uint32_t dur_us;
    uint32_t chan_alloc;
    uint16_t frame_bytes;
    uint8_t  blocks_per_sdu;
    uint8_t  ch_count;
} parsed_codec_t;

typedef struct {
    struct bt_bap_stream stream;
    parsed_codec_t       cfg;
    bool                 configured;
    bool                 started;
} rx_sink_stream_t;

static rx_sink_stream_t      s_sinks[MAX_SNK_STREAMS];
static ble_audio_rx_status_t s_st;
static struct bt_conn       *s_conn = NULL;
static struct bt_le_ext_adv *s_adv  = NULL;

/* Zero-malloc SDU pool -> RT-Thread LC3 decoder thread */
typedef struct {
    uint8_t  stream_idx;
    uint8_t  flags;
    uint16_t len;
    uint32_t ts;
    uint8_t  data[BLE_RX_MAX_SDU_BYTES];
} ble_rx_pkt_t;

static ble_rx_pkt_t *s_pkt_pool = NULL;
static rt_mailbox_t  s_free_mb  = RT_NULL;
static rt_mailbox_t  s_rx_mb    = RT_NULL;
static rt_mutex_t    s_dec_mtx  = RT_NULL;
static rt_thread_t   s_dec_thr  = RT_NULL;

/* Decoder instances (protected by s_dec_mtx) */
static void         *s_lc3_mem[2]       = { NULL, NULL };
static lc3_decoder_t s_lc3_dec[2]       = { NULL, NULL };
static bool          s_dec_ready        = false;
static bool          s_dec_hrmode       = false;
static uint32_t      s_dec_sr_hz        = 0;
static uint32_t      s_dec_dur_us       = 0;
static int           s_dec_frame_samples = 0;
static int32_t      *s_ch_pcm[2]        = { NULL, NULL };
static int32_t      *s_stereo_s32       = NULL;
static bool          s_have_ch[2]       = { false, false };
static uint32_t      s_ch_ts[2]         = { 0, 0 };
static uint64_t      s_dec_acc_us       = 0;
static uint32_t      s_dec_cnt          = 0;

/* ---------------- Helpers ---------------- */

static inline uint32_t now_us(void)
{
    return (uint32_t)((uint64_t)rt_tick_get() * (1000000ULL / RT_TICK_PER_SECOND));
}

static inline uint32_t now_cyc(void)
{
    return dwt_cycles_now();
}

static inline uint32_t elapsed_us(uint32_t t0_cyc)
{
    return dwt_elapsed_us(t0_cyc);
}

static inline void addr_rev6(uint8_t dst[6], const uint8_t src[6])
{
    for (int i = 0; i < 6; i++) {
        dst[i] = src[5 - i];
    }
}

static inline uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

const char *bt_le_audio_rx_codec_str(ble_rx_codec_t c)
{
    switch (c) {
    case BLE_RX_CODEC_LC3:     return "LC3";
    case BLE_RX_CODEC_LC3PLUS: return "LC3plus-HR";
    default:                   return "NONE";
    }
}

static int find_sink_idx(const struct bt_bap_stream *stream)
{
    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        if (&s_sinks[i].stream == stream) {
            return i;
        }
    }
    return -1;
}

static uint32_t bap_freq_code_to_hz(uint8_t code)
{
    switch (code) {
    case BT_AUDIO_CODEC_CFG_FREQ_8KHZ:  return 8000u;
    case BT_AUDIO_CODEC_CFG_FREQ_16KHZ: return 16000u;
    case BT_AUDIO_CODEC_CFG_FREQ_24KHZ: return 24000u;
    case BT_AUDIO_CODEC_CFG_FREQ_32KHZ: return 32000u;
    case BT_AUDIO_CODEC_CFG_FREQ_44KHZ: return 44100u;
    case BT_AUDIO_CODEC_CFG_FREQ_48KHZ: return 48000u;
    case BT_AUDIO_CODEC_CFG_FREQ_96KHZ: return 96000u;
    default:                            return 0u;
    }
}

static bool codec_ltv_cb(struct bt_data *d, void *user_data)
{
    parsed_codec_t *p = (parsed_codec_t *)user_data;
    switch (d->type) {
    case BT_AUDIO_CODEC_CFG_FREQ:
        if (d->data_len >= 1u) p->sr_hz = bap_freq_code_to_hz(d->data[0]);
        break;
    case BT_AUDIO_CODEC_CFG_DURATION:
        if (d->data_len >= 1u) {
            if (d->data[0] == BT_AUDIO_CODEC_CFG_DURATION_7_5) p->dur_us = 7500u;
            else if (d->data[0] == BT_AUDIO_CODEC_CFG_DURATION_10) p->dur_us = 10000u;
            else if (d->data[0] == BLE_AUDIO_DUR_CODE_5MS) p->dur_us = 5000u;
        }
        break;
    case BT_AUDIO_CODEC_CFG_CHAN_ALLOC:
        if (d->data_len >= 4u) {
            p->chan_alloc = get_le32(d->data);
            uint8_t c = bt_audio_get_chan_count((enum bt_audio_location)p->chan_alloc);
            p->ch_count = (c == 0u) ? 1u : c;
        }
        break;
    case BT_AUDIO_CODEC_CFG_FRAME_LEN:
        if (d->data_len >= 2u) p->frame_bytes = get_le16(d->data);
        break;
    case BT_AUDIO_CODEC_CFG_FRAME_BLKS_PER_SDU:
        if (d->data_len >= 1u) p->blocks_per_sdu = d->data[0];
        break;
    case BLE_AUDIO_LC3PLUS_LTV_HR:
        if (d->data_len >= 1u && d->data[0] != 0u) p->hrmode = true;
        break;
    default:
        break;
    }
    return true;
}

static bool parse_codec_cfg(const struct bt_audio_codec_cfg *cc, parsed_codec_t *out)
{
    if (cc == NULL || out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->blocks_per_sdu = 1u;
    out->ch_count       = 1u;

    if (cc->id == BT_HCI_CODING_FORMAT_LC3) {
        out->hrmode = false;
    }
#ifdef LC3_HR_MAX_FRAME_BYTES
    else if (cc->id == 0xFFu && cc->cid == BLE_AUDIO_LC3PLUS_CID && cc->vid == BLE_AUDIO_LC3PLUS_VID) {
        out->hrmode = true;
    }
#endif
    else {
        return false;
    }

    if (cc->data_len > 0u) {
        (void)bt_audio_data_parse(cc->data, cc->data_len, codec_ltv_cb, out);
    }
    if (out->sr_hz == 0u || out->dur_us == 0u || out->frame_bytes == 0u) {
        return false;
    }
#ifdef LC3_HR_MAX_FRAME_BYTES
    if (lc3_hr_frame_samples(out->hrmode, (int)out->dur_us, (int)out->sr_hz) <= 0) {
        return false;
    }
#else
    if (out->hrmode || lc3_frame_samples((int)out->dur_us, (int)out->sr_hz) <= 0) {
        return false;
    }
#endif
    return true;
}

/* ---------------- Real-Time LC3 Decoder Thread ---------------- */

static void cleanup_decoders_locked(void)
{
    s_dec_ready  = false;
    s_have_ch[0] = false;
    s_have_ch[1] = false;
    for (int ch = 0; ch < 2; ch++) {
        if (s_lc3_mem[ch] != NULL) {
            rt_free(s_lc3_mem[ch]);
            s_lc3_mem[ch] = NULL;
            s_lc3_dec[ch] = NULL;
        }
    }
}

static void setup_decoders_locked(const parsed_codec_t *cfg)
{
    if (s_dec_ready && s_dec_hrmode == cfg->hrmode &&
        s_dec_sr_hz == cfg->sr_hz && s_dec_dur_us == cfg->dur_us) {
        return;
    }
    cleanup_decoders_locked();

#ifdef LC3_HR_MAX_FRAME_BYTES
    const int smp      = lc3_hr_frame_samples(cfg->hrmode, (int)cfg->dur_us, (int)cfg->sr_hz);
    const unsigned dsz = lc3_hr_decoder_size(cfg->hrmode, (int)cfg->dur_us, (int)cfg->sr_hz);
#else
    const int smp      = lc3_frame_samples((int)cfg->dur_us, (int)cfg->sr_hz);
    const unsigned dsz = lc3_decoder_size((int)cfg->dur_us, (int)cfg->sr_hz);
#endif
    if (smp <= 0 || smp > 960 || dsz == 0u) {
        LOG_E("Invalid LC3 decoder params: hr=%d sr=%lu dur=%lu",
              cfg->hrmode ? 1 : 0, (unsigned long)cfg->sr_hz, (unsigned long)cfg->dur_us);
        return;
    }

    for (int ch = 0; ch < 2; ch++) {
        s_lc3_mem[ch] = rt_calloc(1, dsz);
        if (s_lc3_mem[ch] != NULL) {
#ifdef LC3_HR_MAX_FRAME_BYTES
            s_lc3_dec[ch] = lc3_hr_setup_decoder(cfg->hrmode, (int)cfg->dur_us, (int)cfg->sr_hz, 0, s_lc3_mem[ch]);
#else
            s_lc3_dec[ch] = lc3_setup_decoder((int)cfg->dur_us, (int)cfg->sr_hz, 0, s_lc3_mem[ch]);
#endif
        }
    }

    if (!s_lc3_dec[0] || !s_lc3_dec[1]) {
        LOG_E("LC3 decoder alloc failed (sz=%u)", dsz);
        cleanup_decoders_locked();
        return;
    }

    s_dec_hrmode        = cfg->hrmode;
    s_dec_sr_hz         = cfg->sr_hz;
    s_dec_dur_us        = cfg->dur_us;
    s_dec_frame_samples = smp;
    s_dec_ready         = true;
    s_dec_acc_us        = 0;
    s_dec_cnt           = 0;
    s_st.rx_sdus        = 0;
    s_st.rx_drops       = 0;
    s_st.dec_frames     = 0;
    s_st.plc_frames     = 0;
    s_st.dec_errors     = 0;
    s_st.dec_avg_us     = 0;
    s_st.dec_max_us     = 0;

    LOG_I("BLE %s decoder ready: %lu Hz, %lu us (%d smp), %u B/ch",
          cfg->hrmode ? "LC3plus-HR" : "LC3",
          (unsigned long)cfg->sr_hz, (unsigned long)cfg->dur_us, smp, (unsigned)cfg->frame_bytes);
}

static void push_stereo_s24_to_uac2(const int32_t *l_s24, const int32_t *r_s24, int samples)
{
    if (s_stereo_s32 == NULL || samples <= 0 || samples > 960) {
        return;
    }
    for (int i = 0; i < samples; i++) {
        s_stereo_s32[2 * i]     = l_s24[i] << 8;
        s_stereo_s32[2 * i + 1] = r_s24[i] << 8;
    }
    audio_backend_a2dp_rx_push_pcm((const uint8_t *)s_stereo_s32, (size_t)samples * 2u * sizeof(int32_t));
}

static void record_dec_us(uint32_t dt_us)
{
    s_st.dec_frames++;
    s_dec_acc_us += dt_us;
    s_dec_cnt++;
    if (dt_us > s_st.dec_max_us) {
        s_st.dec_max_us = dt_us;
    }
    s_st.dec_avg_us = (uint32_t)(s_dec_acc_us / s_dec_cnt);
}

static void ble_dec_thread_entry(void *arg)
{
    (void)arg;
    rt_uint32_t val = 0;

    while (1) {
        if (rt_mb_recv(s_rx_mb, &val, RT_WAITING_FOREVER) != RT_EOK || val == 0u) {
            continue;
        }
        ble_rx_pkt_t *pkt = (ble_rx_pkt_t *)val;

        rt_mutex_take(s_dec_mtx, RT_WAITING_FOREVER);
        if (s_dec_ready && pkt->stream_idx < MAX_SNK_STREAMS && s_sinks[pkt->stream_idx].started) {
            const parsed_codec_t *cfg = &s_sinks[pkt->stream_idx].cfg;
            const bool valid = ((pkt->flags & BT_ISO_FLAGS_VALID) != 0u) && (pkt->len > 0u);
            const int  smp   = s_dec_frame_samples;

            if (s_st.active_cis_cnt == 1u && cfg->ch_count == 2u) {
                /* Single stereo CIS: [L frame][R frame] in one SDU */
                const uint16_t fbytes = valid ? (uint16_t)(pkt->len / 2u) : 0u;
                const uint8_t *in_l   = (valid && fbytes > 0u) ? pkt->data : NULL;
                const uint8_t *in_r   = (valid && fbytes > 0u) ? (pkt->data + fbytes) : NULL;

                const uint32_t t0 = now_cyc();
                int r0 = lc3_decode(s_lc3_dec[0], in_l, fbytes, LC3_PCM_FORMAT_S24, s_ch_pcm[0], 1);
                int r1 = lc3_decode(s_lc3_dec[1], in_r, fbytes, LC3_PCM_FORMAT_S24, s_ch_pcm[1], 1);
                const uint32_t dt = elapsed_us(t0);

                if (r0 < 0 || r1 < 0) {
                    s_st.dec_errors++;
                } else {
                    if (r0 == 1 || r1 == 1) s_st.plc_frames++;
                    push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                    record_dec_us(dt);
                }
            } else if (s_st.active_cis_cnt == 1u) {
                /* Single mono CIS: duplicate to L+R */
                const uint32_t t0 = now_cyc();
                int r0 = lc3_decode(s_lc3_dec[0], valid ? pkt->data : NULL, valid ? pkt->len : 0,
                                    LC3_PCM_FORMAT_S24, s_ch_pcm[0], 1);
                const uint32_t dt = elapsed_us(t0);
                if (r0 < 0) {
                    s_st.dec_errors++;
                } else {
                    if (r0 == 1) s_st.plc_frames++;
                    push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[0], smp);
                    record_dec_us(dt);
                }
            } else {
                /* Dual mono CIS: pair L & R strictly by CIG synchronization timestamp */
                int ch = (cfg->chan_alloc == BT_AUDIO_LOCATION_FRONT_RIGHT) ? 1 :
                         ((cfg->chan_alloc == BT_AUDIO_LOCATION_FRONT_LEFT) ? 0 : (int)pkt->stream_idx);
                if (ch < 0 || ch > 1) ch = 0;
                const int other = 1 - ch;
                const int32_t half_dur = (int32_t)((s_dec_dur_us ? s_dec_dur_us : 10000u) / 2u);

                if (s_have_ch[other] && !s_have_ch[ch]) {
                    const int32_t dt_ts = (int32_t)(pkt->ts - s_ch_ts[other]);
                    if (dt_ts < -half_dur) {
                        goto done_pkt;
                    }
                    if (dt_ts > half_dur) {
                        (void)lc3_decode(s_lc3_dec[ch], NULL, 0, LC3_PCM_FORMAT_S24, s_ch_pcm[ch], 1);
                        s_st.plc_frames++;
                        push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                        s_have_ch[other] = false;
                    }
                } else if (s_have_ch[ch] && !s_have_ch[other]) {
                    (void)lc3_decode(s_lc3_dec[other], NULL, 0, LC3_PCM_FORMAT_S24, s_ch_pcm[other], 1);
                    s_st.plc_frames++;
                    push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                    s_have_ch[ch] = false;
                }

                const uint32_t t0 = now_cyc();
                int rc = lc3_decode(s_lc3_dec[ch], valid ? pkt->data : NULL, valid ? pkt->len : 0,
                                    LC3_PCM_FORMAT_S24, s_ch_pcm[ch], 1);
                const uint32_t dt = elapsed_us(t0);
                if (rc < 0) {
                    s_st.dec_errors++;
                } else {
                    if (rc == 1) s_st.plc_frames++;
                    s_have_ch[ch] = true;
                    s_ch_ts[ch]   = pkt->ts;
                    if (s_have_ch[0] && s_have_ch[1]) {
                        push_stereo_s24_to_uac2(s_ch_pcm[0], s_ch_pcm[1], smp);
                        s_have_ch[0] = false;
                        s_have_ch[1] = false;
                        record_dec_us(dt * 2u);
                    }
                }
            }
        }
    done_pkt:
        rt_mutex_release(s_dec_mtx);

        (void)rt_mb_send(s_free_mb, (rt_ubase_t)pkt);
    }
}

/* ---------------- VCP Volume Renderer Callback ---------------- */

#if defined(CONFIG_BT_VCP_VOL_REND)
static void vcp_state_cb(struct bt_conn *conn, int err, uint8_t volume, uint8_t mute)
{
    (void)conn;
    if (err == 0) {
        LOG_I("VCS volume=%u/255 mute=%u", (unsigned)volume, (unsigned)mute);
        audio_backend_a2dp_rx_set_bt_volume(volume, mute != 0u);
    }
}

static struct bt_vcp_vol_rend_cb s_vcp_cb = {
    .state = vcp_state_cb,
};
#endif

/* ---------------- BAP Unicast Server Callbacks ---------------- */

static struct bt_bap_stream *alloc_sink_stream(int *out_idx)
{
    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        if (s_sinks[i].stream.conn == NULL) {
            if (out_idx) *out_idx = i;
            return &s_sinks[i].stream;
        }
    }
    return NULL;
}

static int us_config_cb(struct bt_conn *conn,
                        const struct bt_bap_ep *ep,
                        enum bt_audio_dir dir,
                        const struct bt_audio_codec_cfg *codec_cfg,
                        struct bt_bap_stream **stream,
                        struct bt_bap_qos_cfg_pref *const pref,
                        struct bt_bap_ascs_rsp *rsp)
{
    (void)conn;
    (void)ep;
    if (dir != BT_AUDIO_DIR_SINK) {
        *rsp = BT_BAP_ASCS_RSP(BT_BAP_ASCS_RSP_CODE_INVALID_DIR, BT_BAP_ASCS_REASON_NONE);
        return -ENOTSUP;
    }

    parsed_codec_t parsed;
    if (!parse_codec_cfg(codec_cfg, &parsed)) {
        LOG_W("Unsupported BLE codec cfg: id=0x%02x cid=0x%04x vid=0x%04x",
              (unsigned)codec_cfg->id, (unsigned)codec_cfg->cid, (unsigned)codec_cfg->vid);
        *rsp = BT_BAP_ASCS_RSP(BT_BAP_ASCS_RSP_CODE_CONF_UNSUPPORTED, BT_BAP_ASCS_REASON_CODEC_DATA);
        return -EINVAL;
    }

    int idx = -1;
    *stream = alloc_sink_stream(&idx);
    if (*stream == NULL || idx < 0) {
        *rsp = BT_BAP_ASCS_RSP(BT_BAP_ASCS_RSP_CODE_NO_MEM, BT_BAP_ASCS_REASON_NONE);
        return -ENOMEM;
    }

    s_sinks[idx].cfg        = parsed;
    s_sinks[idx].configured = true;
    *pref = (parsed.dur_us <= 5000u) ? s_qos_pref_5ms : s_qos_pref_10ms;

    LOG_I("[SNK #%d] Configured %s: %lu Hz, %lu us, %u B/frm, loc=0x%lx",
          idx, parsed.hrmode ? "LC3plus-HR" : "LC3",
          (unsigned long)parsed.sr_hz, (unsigned long)parsed.dur_us,
          (unsigned)parsed.frame_bytes, (unsigned long)parsed.chan_alloc);
    return 0;
}

static int us_reconfig_cb(struct bt_bap_stream *stream,
                          enum bt_audio_dir dir,
                          const struct bt_audio_codec_cfg *codec_cfg,
                          struct bt_bap_qos_cfg_pref *const pref,
                          struct bt_bap_ascs_rsp *rsp)
{
    const int idx = find_sink_idx(stream);
    parsed_codec_t parsed;
    if (dir != BT_AUDIO_DIR_SINK || idx < 0 || !parse_codec_cfg(codec_cfg, &parsed)) {
        *rsp = BT_BAP_ASCS_RSP(BT_BAP_ASCS_RSP_CODE_CONF_UNSUPPORTED, BT_BAP_ASCS_REASON_CODEC_DATA);
        return -EINVAL;
    }
    s_sinks[idx].cfg = parsed;
    *pref = (parsed.dur_us <= 5000u) ? s_qos_pref_5ms : s_qos_pref_10ms;
    return 0;
}

static int us_qos_cb(struct bt_bap_stream *stream,
                     const struct bt_bap_qos_cfg *qos,
                     struct bt_bap_ascs_rsp *rsp)
{
    (void)rsp;
    LOG_I("[SNK #%d] QoS: itvl=%lu us sdu=%u rtn=%u lat=%u ms",
          find_sink_idx(stream), (unsigned long)qos->interval,
          (unsigned)qos->sdu, (unsigned)qos->rtn, (unsigned)qos->latency);
    return 0;
}

static int us_enable_cb(struct bt_bap_stream *stream,
                        const uint8_t meta[], size_t meta_len,
                        struct bt_bap_ascs_rsp *rsp)
{
    (void)meta;
    (void)meta_len;
    const int idx = find_sink_idx(stream);
    if (idx < 0 || !s_sinks[idx].configured) {
        *rsp = BT_BAP_ASCS_RSP(BT_BAP_ASCS_RSP_CODE_CONF_INVALID, BT_BAP_ASCS_REASON_CODEC_DATA);
        return -EINVAL;
    }
    LOG_I("[SNK #%d] Enable accepted (%s %lu Hz %lu us)",
          idx, s_sinks[idx].cfg.hrmode ? "LC3plus-HR" : "LC3",
          (unsigned long)s_sinks[idx].cfg.sr_hz, (unsigned long)s_sinks[idx].cfg.dur_us);
    *rsp = BT_BAP_ASCS_RSP(BT_BAP_ASCS_RSP_CODE_SUCCESS, BT_BAP_ASCS_REASON_NONE);
    return 0;
}

static int us_start_cb(struct bt_bap_stream *stream, struct bt_bap_ascs_rsp *rsp)
{
    (void)stream;
    (void)rsp;
    return 0;
}

static int us_metadata_cb(struct bt_bap_stream *stream,
                          const uint8_t meta[], size_t meta_len,
                          struct bt_bap_ascs_rsp *rsp)
{
    (void)stream;
    (void)meta;
    (void)meta_len;
    (void)rsp;
    return 0;
}

static int us_disable_cb(struct bt_bap_stream *stream, struct bt_bap_ascs_rsp *rsp)
{
    (void)rsp;
    LOG_I("[SNK #%d] Disable", find_sink_idx(stream));
    return 0;
}

static int us_stop_cb(struct bt_bap_stream *stream, struct bt_bap_ascs_rsp *rsp)
{
    (void)rsp;
    LOG_I("[SNK #%d] Stop", find_sink_idx(stream));
    return 0;
}

static int us_release_cb(struct bt_bap_stream *stream, struct bt_bap_ascs_rsp *rsp)
{
    (void)rsp;
    const int idx = find_sink_idx(stream);
    LOG_I("[SNK #%d] Release", idx);
    if (idx >= 0) {
        s_sinks[idx].configured = false;
        s_sinks[idx].started    = false;
    }
    return 0;
}

static const struct bt_bap_unicast_server_cb s_us_cb = {
    .config   = us_config_cb,
    .reconfig = us_reconfig_cb,
    .qos      = us_qos_cb,
    .enable   = us_enable_cb,
    .start    = us_start_cb,
    .metadata = us_metadata_cb,
    .disable  = us_disable_cb,
    .stop     = us_stop_cb,
    .release  = us_release_cb,
};

/* ---------------- Dual-Mode Stream Arbitration (Exact esp32s31 Port) ---------------- */

static void refresh_active_stream_state(void)
{
    uint8_t started = 0;
    const parsed_codec_t *first_cfg = NULL;
    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        if (s_sinks[i].started) {
            started++;
            if (first_cfg == NULL) first_cfg = &s_sinks[i].cfg;
        }
    }

    s_st.active_cis_cnt = started;
    if (started > 0u && first_cfg != NULL) {
        s_st.streaming      = true;
        s_st.active_codec   = first_cfg->hrmode ? BLE_RX_CODEC_LC3PLUS : BLE_RX_CODEC_LC3;
        s_st.sample_rate_hz = first_cfg->sr_hz;
        s_st.frame_us       = first_cfg->dur_us;
        s_st.frame_bytes    = first_cfg->frame_bytes;
        s_st.channels       = (started >= 2u || first_cfg->ch_count >= 2u) ? 2u : 1u;

        rt_mutex_take(s_dec_mtx, RT_WAITING_FOREVER);
        setup_decoders_locked(first_cfg);
        s_have_ch[0] = false;
        s_have_ch[1] = false;
        rt_mutex_release(s_dec_mtx);

        /* Silence BR/EDR Inquiry+Page Scan while BLE ISO streams */
        (void)bt_a2dp_sink_app_set_scan_mode(false, false);
        audio_backend_a2dp_rx_set_rate(first_cfg->sr_hz);
        audio_backend_a2dp_rx_set_streaming(true);
        uac2_led_set_state(UAC2_LED_BT_LDAC);
        rx_console_record_event("BLE STREAM %s %lu Hz (%u CIS)",
                                first_cfg->hrmode ? "LC3plus" : "LC3",
                                (unsigned long)first_cfg->sr_hz, (unsigned)started);
    } else {
        const bool was_streaming = s_st.streaming;
        s_st.streaming    = false;
        s_st.active_codec = BLE_RX_CODEC_NONE;

        /* Reclaim LC3 decoder SRAM when BLE stops */
        rt_mutex_take(s_dec_mtx, RT_WAITING_FOREVER);
        cleanup_decoders_locked();
        rt_mutex_release(s_dec_mtx);

        /* Restore Classic BT discoverability & UAC2 capture rate/state when BLE stops */
        bt_a2dp_sink_status_t a2dp;
        bt_a2dp_sink_app_get_status(&a2dp);
        if (!a2dp.connected) {
            (void)bt_a2dp_sink_app_set_scan_mode(true, true);
        }
        if (!a2dp.streaming) {
            audio_backend_a2dp_rx_set_streaming(false);
        } else if (a2dp.sample_rate_hz >= 8000u) {
            /* Seamless handback: restore Classic A2DP sample rate overwritten during BLE stream (OPEN-015) */
            audio_backend_a2dp_rx_set_rate(a2dp.sample_rate_hz);
        }
        if (was_streaming) {
            rx_console_record_event("BLE STOP (A2DP stream=%u rate=%lu)",
                                    (unsigned)a2dp.streaming, (unsigned long)a2dp.sample_rate_hz);
        }
    }
}

static void stream_enabled_cb(struct bt_bap_stream *stream)
{
    const int idx = find_sink_idx(stream);
    LOG_I("[SNK #%d] Enabled -> starting Sink ASE", idx);
    int err = bt_bap_stream_start(stream);
    if (err != 0) {
        LOG_E("[SNK #%d] bt_bap_stream_start failed: %d", idx, err);
    }
}

static void stream_started_cb(struct bt_bap_stream *stream)
{
    const int idx = find_sink_idx(stream);
    LOG_I("[SNK #%d] Started", idx);
    if (idx >= 0) {
        s_sinks[idx].started = true;
    }
    refresh_active_stream_state();
}

static void stream_stopped_cb(struct bt_bap_stream *stream, uint8_t reason)
{
    const int idx = find_sink_idx(stream);
    LOG_I("[SNK #%d] Stopped (reason=0x%02x)", idx, (unsigned)reason);
    if (idx >= 0) {
        s_sinks[idx].started = false;
    }
    refresh_active_stream_state();
}

static void stream_recv_cb(struct bt_bap_stream *stream,
                           const struct bt_iso_recv_info *info,
                           struct net_buf *buf)
{
    const int idx = find_sink_idx(stream);
    if (idx < 0 || s_free_mb == RT_NULL || s_rx_mb == RT_NULL) {
        return;
    }
    s_st.rx_sdus++;

    rt_uint32_t val = 0;
    if (rt_mb_recv(s_free_mb, &val, RT_WAITING_NO) != RT_EOK || val == 0u) {
        s_st.rx_drops++;
        return;
    }

    ble_rx_pkt_t *pkt = (ble_rx_pkt_t *)val;
    pkt->stream_idx = (uint8_t)idx;
    pkt->flags      = info ? info->flags : 0u;
    pkt->ts         = (info && (info->flags & BT_ISO_FLAGS_TS)) ? info->ts : now_us();
    const uint16_t dlen = (buf != NULL) ? buf->len : 0u;
    pkt->len        = (dlen <= BLE_RX_MAX_SDU_BYTES) ? dlen : BLE_RX_MAX_SDU_BYTES;
    if (buf != NULL && pkt->len > 0u) {
        memcpy(pkt->data, buf->data, pkt->len);
    }

    if (rt_mb_send(s_rx_mb, (rt_ubase_t)pkt) != RT_EOK) {
        s_st.rx_drops++;
        (void)rt_mb_send(s_free_mb, (rt_ubase_t)pkt);
    }
}

static struct bt_bap_stream_ops s_stream_ops = {
    .enabled = stream_enabled_cb,
    .started = stream_started_cb,
    .stopped = stream_stopped_cb,
    .recv    = stream_recv_cb,
};

/* ---------------- Dual-Mode Extended Advertising ---------------- */

static const uint8_t s_tmas_svc_data[] = {
    BT_UUID_16_ENCODE(BT_UUID_TMAS_VAL),
    BT_BYTES_LIST_LE16(BT_TMAP_ROLE_UMR | BT_TMAP_ROLE_CT),
};

static const uint8_t s_cas_svc_data[] = {
    BT_UUID_16_ENCODE(BT_UUID_CAS_VAL),
    BT_AUDIO_UNICAST_ANNOUNCEMENT_GENERAL,
};

static const uint8_t s_ascs_svc_data[] = {
    BT_UUID_16_ENCODE(BT_UUID_ASCS_VAL),
    BT_AUDIO_UNICAST_ANNOUNCEMENT_GENERAL,
    BT_BYTES_LIST_LE16(SINK_CONTEXT),
    BT_BYTES_LIST_LE16(0x0000u),
    0x00u, /* Metadata len */
};

/* Dual-Mode AD: General Discoverable WITHOUT BT_LE_AD_NO_BREDR! */
static const struct bt_data s_ext_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL),
    BT_DATA_BYTES(BT_DATA_GAP_APPEARANCE, 0x42u, 0x09u), /* 0x0942 Headphones */
    BT_DATA_BYTES(BT_DATA_UUID16_SOME,
                  BT_UUID_16_ENCODE(BT_UUID_ASCS_VAL),
                  BT_UUID_16_ENCODE(BT_UUID_CAS_VAL),
                  BT_UUID_16_ENCODE(BT_UUID_TMAS_VAL),
                  BT_UUID_16_ENCODE(BT_UUID_PACS_VAL),
                  BT_UUID_16_ENCODE(BT_UUID_VCS_VAL)),
    BT_DATA(BT_DATA_SVC_DATA16, s_tmas_svc_data, sizeof(s_tmas_svc_data)),
    BT_DATA(BT_DATA_SVC_DATA16, s_cas_svc_data, sizeof(s_cas_svc_data)),
    BT_DATA(BT_DATA_SVC_DATA16, s_ascs_svc_data, sizeof(s_ascs_svc_data)),
    BT_DATA(BT_DATA_NAME_COMPLETE, APP_BT_LOCAL_NAME, sizeof(APP_BT_LOCAL_NAME) - 1u),
};

static int start_ext_adv_now(void)
{
    if (!s_st.adv_enabled || s_st.connected || s_adv == NULL) {
        return 0;
    }
    int err = bt_le_ext_adv_start(s_adv, BT_LE_EXT_ADV_START_DEFAULT);
    if (err == 0 || err == -EALREADY) {
        s_st.adv_active = true;
        LOG_I("BLE Audio Extended Advertising active ('%s')", APP_BT_LOCAL_NAME);
        return 0;
    }
    LOG_E("bt_le_ext_adv_start failed: %d", err);
    return err;
}

/* ---------------- BLE Connection Callbacks ---------------- */

static void ble_connected_cb(struct bt_conn *conn, uint8_t err)
{
    if (err != 0u) {
        LOG_E("BLE ACL connect err=0x%02x", (unsigned)err);
        return;
    }
    if (s_conn != NULL) {
        bt_conn_unref(s_conn);
    }
    s_conn          = bt_conn_ref(conn);
    s_st.connected  = true;
    s_st.adv_active = false;
    s_st.conn_handle = bt_conn_index(conn);

    const bt_addr_le_t *dst = bt_conn_get_dst(conn);
    if (dst != NULL) {
        addr_rev6(s_st.peer_addr_msb, dst->a.val);
    }
    LOG_I("BLE Audio client connected: idx=%u peer=%02X:%02X:%02X:%02X:%02X:%02X",
          (unsigned)s_st.conn_handle,
          s_st.peer_addr_msb[0], s_st.peer_addr_msb[1], s_st.peer_addr_msb[2],
          s_st.peer_addr_msb[3], s_st.peer_addr_msb[4], s_st.peer_addr_msb[5]);
    rx_console_record_event("BLE CONN %02X:%02X:%02X:%02X:%02X:%02X",
                            s_st.peer_addr_msb[0], s_st.peer_addr_msb[1], s_st.peer_addr_msb[2],
                            s_st.peer_addr_msb[3], s_st.peer_addr_msb[4], s_st.peer_addr_msb[5]);
}

static void ble_disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
    if (conn != s_conn) {
        return;
    }
    LOG_I("BLE Audio client disconnected: reason=0x%02x", (unsigned)reason);
    rx_console_record_event("BLE DISC reason=0x%02x", (unsigned)reason);

    bt_conn_unref(s_conn);
    s_conn           = NULL;
    s_st.connected   = false;
    s_st.conn_handle = 0xFFFFu;

    for (int i = 0; i < (int)MAX_SNK_STREAMS; i++) {
        s_sinks[i].configured = false;
        s_sinks[i].started    = false;
    }
    refresh_active_stream_state();

    if (s_st.adv_enabled) {
        (void)start_ext_adv_now();
    }
}

static void ble_security_changed_cb(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
    (void)conn;
    LOG_I("BLE security: level=%u err=%d", (unsigned)level, (int)err);
    rx_console_record_event("BLE SEC lvl=%u err=%d", (unsigned)level, (int)err);
}

static void ble_pairing_complete_cb(struct bt_conn *conn, bool bonded)
{
    char addr_s[BT_ADDR_LE_STR_LEN] = { 0 };
    bt_addr_le_to_str(bt_conn_get_dst(conn), addr_s, sizeof(addr_s));
    LOG_I("BLE pairing complete: peer=%s bonded=%u", addr_s, (unsigned)bonded);
    rx_console_record_event("BLE PAIR OK bonded=%u", (unsigned)bonded);
}

static void ble_pairing_failed_cb(struct bt_conn *conn, enum bt_security_err reason)
{
    char addr_s[BT_ADDR_LE_STR_LEN] = { 0 };
    bt_addr_le_to_str(bt_conn_get_dst(conn), addr_s, sizeof(addr_s));
    LOG_W("BLE pairing FAILED: peer=%s reason=%d", addr_s, (int)reason);
    rx_console_record_event("BLE PAIR FAIL rsn=%d", (int)reason);
}

static struct bt_conn_auth_info_cb s_ble_auth_info_cb = {
    .pairing_complete = ble_pairing_complete_cb,
    .pairing_failed   = ble_pairing_failed_cb,
};

BT_CONN_CB_DEFINE(s_ble_rx_conn_cb) = {
    .connected        = ble_connected_cb,
    .disconnected     = ble_disconnected_cb,
    .security_changed = ble_security_changed_cb,
};

/* ---------------- Public API ---------------- */

app_err_t bt_le_audio_rx_init(void)
{
    if (s_st.initialized) {
        return APP_OK;
    }

    memset(&s_st, 0, sizeof(s_st));
    s_st.conn_handle = 0xFFFFu;
    s_st.adv_enabled = true;

    s_dec_mtx    = rt_mutex_create("ble_dec", RT_IPC_FLAG_PRIO);
    s_free_mb    = rt_mb_create("ble_free", BLE_RX_POOL_SLOTS, RT_IPC_FLAG_FIFO);
    s_rx_mb      = rt_mb_create("ble_rxq", BLE_RX_POOL_SLOTS, RT_IPC_FLAG_FIFO);
    s_pkt_pool   = (ble_rx_pkt_t *)rt_calloc(BLE_RX_POOL_SLOTS, sizeof(ble_rx_pkt_t));
    s_ch_pcm[0]  = (int32_t *)rt_malloc(960u * sizeof(int32_t));
    s_ch_pcm[1]  = (int32_t *)rt_malloc(960u * sizeof(int32_t));
    s_stereo_s32 = (int32_t *)rt_malloc(960u * 2u * sizeof(int32_t));

    if (!s_dec_mtx || !s_free_mb || !s_rx_mb || !s_pkt_pool ||
        !s_ch_pcm[0] || !s_ch_pcm[1] || !s_stereo_s32) {
        LOG_E("Failed to allocate BLE RX decoder buffers");
        return APP_ERR_NO_MEM;
    }

    for (size_t i = 0; i < BLE_RX_POOL_SLOTS; i++) {
        (void)rt_mb_send(s_free_mb, (rt_ubase_t)&s_pkt_pool[i]);
    }

    s_dec_thr = rt_thread_create("ble_lc3_rx", ble_dec_thread_entry, RT_NULL,
                                 BLE_DEC_TASK_STACK, BLE_DEC_TASK_PRIO, 10);
    if (s_dec_thr == RT_NULL) {
        return APP_FAIL;
    }
    rt_thread_startup(s_dec_thr);

#if defined(CONFIG_BT_TMAP)
    {
        int terr = bt_tmap_register((enum bt_tmap_role)(BT_TMAP_ROLE_UMR | BT_TMAP_ROLE_CT));
        LOG_I("TMAP (TMAS 0x1855, UMR|CT) register: %d", terr);
    }
#endif

    const struct bt_bap_unicast_server_register_param us_param = {
        .snk_cnt = MAX_SNK_STREAMS,
        .src_cnt = 0u,
    };
    int err = bt_bap_unicast_server_register(&us_param);
    if (err != 0) {
        LOG_E("bt_bap_unicast_server_register failed: %d", err);
        return APP_FAIL;
    }

    err = bt_bap_unicast_server_register_cb(&s_us_cb);
    if (err != 0) {
        LOG_E("bt_bap_unicast_server_register_cb failed: %d", err);
        return APP_FAIL;
    }

#if defined(CONFIG_BT_VCP_VOL_REND)
    {
        struct bt_vcp_vol_rend_register_param vcp_param;
        memset(&vcp_param, 0, sizeof(vcp_param));
        vcp_param.step   = 16u;
        vcp_param.mute   = BT_VCP_STATE_UNMUTED;
        vcp_param.volume = 128u;
        vcp_param.cb     = &s_vcp_cb;
        int verr = bt_vcp_vol_rend_register(&vcp_param);
        LOG_I("VCP Volume Renderer (VCS 0x1844) register: %d", verr);
    }
#endif

    err = bt_pacs_cap_register(BT_AUDIO_DIR_SINK, &s_pacs_cap_lc3);
    if (err != 0) {
        LOG_E("bt_pacs_cap_register(LC3) failed: %d", err);
        return APP_FAIL;
    }
#ifdef LC3_HR_MAX_FRAME_BYTES
    err = bt_pacs_cap_register(BT_AUDIO_DIR_SINK, &s_pacs_cap_lc3plus);
    if (err != 0) {
        LOG_W("bt_pacs_cap_register(LC3plus-HR) failed: %d", err);
    }
#endif

    for (size_t i = 0; i < MAX_SNK_STREAMS; i++) {
        bt_bap_stream_cb_register(&s_sinks[i].stream, &s_stream_ops);
    }

    (void)bt_pacs_set_location(BT_AUDIO_DIR_SINK, (enum bt_audio_location)SINK_LOCATION);
    (void)bt_pacs_set_supported_contexts(BT_AUDIO_DIR_SINK, (enum bt_audio_context)SINK_CONTEXT);
    (void)bt_pacs_set_available_contexts(BT_AUDIO_DIR_SINK, (enum bt_audio_context)SINK_CONTEXT);

    (void)bt_conn_auth_info_cb_register(&s_ble_auth_info_cb);
    {
        bt_addr_le_t ids[1];
        size_t id_cnt = 1u;
        bt_id_get(ids, &id_cnt);
        if (id_cnt > 0u) {
            char id_str[BT_ADDR_LE_STR_LEN] = { 0 };
            bt_addr_le_to_str(&ids[0], id_str, sizeof(id_str));
            LOG_I("BLE Identity[0]: %s (MITM_ENFORCE=%u)", id_str,
                  (unsigned)IS_ENABLED(CONFIG_BT_SMP_ENFORCE_MITM));
        }
    }

    (void)bt_set_name(APP_BT_LOCAL_NAME);

    struct bt_le_adv_param adv_param = BT_LE_ADV_PARAM_INIT(
        BT_LE_ADV_OPT_EXT_ADV | BT_LE_ADV_OPT_CONNECTABLE | BT_LE_ADV_OPT_USE_IDENTITY,
        BT_GAP_ADV_FAST_INT_MIN_1,
        BT_GAP_ADV_FAST_INT_MAX_1,
        NULL);
    err = bt_le_ext_adv_create(&adv_param, NULL, &s_adv);
    if (err != 0) {
        LOG_E("bt_le_ext_adv_create failed: %d", err);
        return APP_FAIL;
    }

    err = bt_le_ext_adv_set_data(s_adv, s_ext_ad, ARRAY_SIZE(s_ext_ad), NULL, 0);
    if (err != 0) {
        LOG_E("bt_le_ext_adv_set_data failed: %d", err);
        return APP_FAIL;
    }

    (void)start_ext_adv_now();

    s_st.initialized = true;
    LOG_I("BLE Audio BAP Unicast Server ready (LC3%s, 2 Sink ASEs)",
#ifdef LC3_HR_MAX_FRAME_BYTES
          " + LC3plus-HR"
#else
          ""
#endif
    );
    return APP_OK;
}

app_err_t bt_le_audio_rx_set_adv(bool enable)
{
    if (!s_st.initialized || s_adv == NULL) {
        return APP_ERR_INVALID_STATE;
    }
    s_st.adv_enabled = enable;
    if (enable) {
        if (!s_st.connected && !s_st.adv_active) {
            return (start_ext_adv_now() == 0) ? APP_OK : APP_FAIL;
        }
        return APP_OK;
    }
    if (s_st.adv_active) {
        int err = bt_le_ext_adv_stop(s_adv);
        if (err == 0 || err == -EALREADY) {
            s_st.adv_active = false;
            return APP_OK;
        }
        return APP_FAIL;
    }
    return APP_OK;
}

app_err_t bt_le_audio_rx_disconnect(void)
{
    if (!s_st.initialized || !s_st.connected || s_conn == NULL) {
        return APP_OK;
    }
    return (bt_conn_disconnect(s_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN) == 0) ? APP_OK : APP_FAIL;
}

void bt_le_audio_rx_clear_bonds(void)
{
    (void)bt_unpair(BT_ID_DEFAULT, BT_ADDR_LE_ANY);
}

void bt_le_audio_rx_get_status(ble_audio_rx_status_t *out)
{
    if (out != NULL) {
        *out = s_st;
    }
}

bool bt_le_audio_rx_is_streaming(void)
{
    return s_st.streaming;
}
