/*
 * Real-Time 7-Codec Classic A2DP Sink Decoder Pipeline (SF32LB52-DEVKIT-NANO / RT-Thread)
 *
 * Supports ALL 7 Classic A2DP codecs alongside BLE Audio LC3 / LC3plus-HR:
 *   - Sony LDAC       (44.1 / 48 / 88.2 / 96 kHz, 24-bit -> S32)
 *   - Savitech LHDC-V5(44.1 / 48 / 96 kHz, 16/24-bit, 5 ms + fragmentation -> S32)
 *   - Qualcomm aptX-HD(44.1 / 48 kHz, 24-bit -> S32)
 *   - Qualcomm aptX   (44.1 / 48 kHz, NO RTP header -> S32)
 *   - Qualcomm aptX-LL(44.1 / 48 kHz, NO RTP header -> S32)
 *   - AAC-LC          (FAAD2, 44.1 / 48 kHz -> S32)
 *   - SBC             (SiFli BTS2 SBC, 44.1 / 48 kHz -> S32)
 *
 * Dual-Mode Arbitration: silently drops Classic A2DP packets whenever BLE Audio is streaming.
 */

#include "audio_decoder_pipeline.h"
#include "audio_backend_a2dp_rx.h"
#include "bt_le_audio_rx.h"
#include "dwt_timer.h"
#include "rx_console.h"

#include <stdlib.h>
#include <string.h>
#include <rtthread.h>
#include "bf0_hal.h"
#include "bts2_app_inc.h"
#include "av_sbc_api.h"

#ifdef PKG_USING_AAC_DECODER_LIBFAAD
#include <neaacdec.h>
#include "mem_map.h"

/* SDK FAAD2 (MAX_CHANNELS=64) needs ~69 KB contiguous for NeAACDecStruct plus ~24 KB working
 * buffers, exceeding free internal SRAM heap (~61 KB after BTS2+ZBT). Back faad_malloc() with
 * a 512 KB RT-Thread memheap in cached external PSRAM (PSRAM_DATA_START_ADDR = 0x60200000). */
static struct rt_memheap s_faad_psram_heap;
static bool              s_faad_heap_ready = false;

static void faad_ensure_psram_heap(void)
{
    if (!s_faad_heap_ready) {
        if (rt_memheap_init(&s_faad_psram_heap, "faad_psram",
                            (void *)PSRAM_DATA_START_ADDR, 512u * 1024u) == RT_EOK) {
            s_faad_heap_ready = true;
        }
    }
}

void *faad_malloc(size_t size)
{
    faad_ensure_psram_heap();
    if (s_faad_heap_ready) {
        return rt_memheap_alloc(&s_faad_psram_heap, size);
    }
    return rt_malloc(size);
}

void faad_free(void *b)
{
    if (b == NULL) {
        return;
    }
    if (s_faad_heap_ready) {
        rt_memheap_free(b);
        return;
    }
    rt_free(b);
}
#endif

#include "ldacdec.h"
#include "openaptx.h"
#include "lhdc_dec.h"
#include "lhdc_imdct.h"
#include "lhdc_entropy_dec.h"

#define DBG_TAG "dec_pipe"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define DEC_POOL_SLOTS       20u
#define DEC_MAX_PKT_BYTES    1024u
#define DEC_TASK_STACK       (24u * 1024u) /* FAAD2 CPE allocates ~16 KB stack arrays */
#define DEC_TASK_PRIO        14u
#define DEC_PCM_MAX_SAMPLES  2048u

typedef struct {
    uint16_t len;
    uint8_t  data[DEC_MAX_PKT_BYTES];
} a2dp_rx_pkt_t;

static a2dp_rx_pkt_t *s_pkt_pool  = NULL;
static rt_mailbox_t   s_free_mb   = RT_NULL;
static rt_mailbox_t   s_rx_mb     = RT_NULL;
static rt_mutex_t     s_dec_mtx   = RT_NULL;
static rt_thread_t    s_dec_thr   = RT_NULL;

static rx_codec_kind_t s_codec     = RX_CODEC_SBC;
static uint32_t        s_rate_hz   = 44100u;
static uint8_t         s_channels  = 2u;
static uint8_t         s_bit_depth = 24u;

static int16_t             *s_pcm_buf       = NULL;
static int32_t             *s_pcm32_buf     = NULL;
static bool                 s_sbc_ready     = false;

static ldacdec_t           *s_ldac          = NULL;
static void                *s_lhdc_ws       = NULL;
static lhdc_decoder_t      *s_lhdc          = NULL;
static uint8_t             *s_lhdc_frag     = NULL;
static size_t               s_lhdc_frag_len = 0u;
static uint8_t              s_lhdc_frag_rem = 0u;
static struct aptx_context *s_aptx          = NULL;
static uint8_t             *s_aptx_pcm24    = NULL;

#ifdef PKG_USING_AAC_DECODER_LIBFAAD
static NeAACDecHandle       s_aac_hdl       = NULL;
static bool                 s_aac_inited    = false;
#endif

static rx_dec_stats_t s_stats = {
    .active_codec   = RX_CODEC_SBC,
    .sample_rate_hz = 44100u,
    .channels       = 2u,
    .bit_depth      = 16u,
};
static uint64_t s_dec_acc_us = 0;
static uint32_t s_dec_cnt    = 0;

static inline uint32_t now_cyc(void)
{
    return dwt_cycles_now();
}

static inline uint32_t elapsed_us(uint32_t t0_cyc)
{
    return dwt_elapsed_us(t0_cyc);
}

const char *rx_codec_kind_str(rx_codec_kind_t codec)
{
    switch (codec) {
    case RX_CODEC_LDAC:    return "LDAC";
    case RX_CODEC_LHDCV5:  return "LHDC-V5";
    case RX_CODEC_APTX_HD: return "aptX-HD";
    case RX_CODEC_APTX:    return "aptX";
    case RX_CODEC_APTX_LL: return "aptX-LL";
    case RX_CODEC_AAC:     return "AAC";
    case RX_CODEC_SBC:     return "SBC";
    default:               return "?";
    }
}

static void flush_queue_locked(void)
{
    if (s_rx_mb == RT_NULL || s_free_mb == RT_NULL) {
        return;
    }
    rt_uint32_t val = 0;
    while (rt_mb_recv(s_rx_mb, &val, RT_WAITING_NO) == RT_EOK) {
        if (val != 0u) {
            (void)rt_mb_send(s_free_mb, val);
        }
    }
}

static void cleanup_decoders_locked(void)
{
    if (s_sbc_ready) {
        bts2_sbc_decode_completed();
        s_sbc_ready = false;
    }
#ifdef PKG_USING_AAC_DECODER_LIBFAAD
    if (s_aac_hdl != NULL) {
        NeAACDecClose(s_aac_hdl);
        s_aac_hdl = NULL;
    }
    s_aac_inited = false;
#endif
    if (s_ldac != NULL) {
        rt_free(s_ldac);
        s_ldac = NULL;
    }
    if (s_lhdc != NULL) {
        lhdc_dec_deinit(s_lhdc);
        s_lhdc = NULL;
    }
    if (s_lhdc_ws != NULL) {
        rt_free(s_lhdc_ws);
        s_lhdc_ws = NULL;
        lhdc_imdct_free_960();
        lhdc_imdct_free_480();
        lhdc_imdct_free_1920();
        lhdc_imdct_free_cos();
        lhdc_dec_free_window();
        lhdc_dec_free_slot_scratch();
        lhdc_entropy_free();
    }
    if (s_lhdc_frag != NULL) {
        rt_free(s_lhdc_frag);
        s_lhdc_frag = NULL;
    }
    s_lhdc_frag_len = 0u;
    s_lhdc_frag_rem = 0u;

    if (s_aptx != NULL) {
        aptx_finish(s_aptx);
        s_aptx = NULL;
    }
    if (s_aptx_pcm24 != NULL) {
        rt_free(s_aptx_pcm24);
        s_aptx_pcm24 = NULL;
    }
}

static app_err_t init_active_decoder_locked(rx_codec_kind_t codec, uint32_t rate_hz,
                                            uint8_t channels, uint8_t bit_depth)
{
    cleanup_decoders_locked();

    s_codec     = codec;
    s_rate_hz   = rate_hz ? rate_hz : 44100u;
    s_channels  = (channels == 1u) ? 1u : 2u;
    s_bit_depth = (bit_depth == 16u) ? 16u : 24u;

    s_stats.active_codec    = s_codec;
    s_stats.sample_rate_hz  = s_rate_hz;
    s_stats.channels        = s_channels;
    s_stats.bit_depth       = s_bit_depth;
    s_stats.frame_budget_us = 0u;

    if (codec == RX_CODEC_SBC) {
        s_sbc_ready = true;
        return APP_OK;
    }

    if (codec == RX_CODEC_LDAC) {
        s_ldac = (ldacdec_t *)rt_calloc(1, sizeof(ldacdec_t));
        if (s_ldac == NULL) {
            return APP_ERR_NO_MEM;
        }
        ldacdecInit(s_ldac);
        return APP_OK;
    }

    if (codec == RX_CODEC_LHDCV5) {
        const size_t ws_sz = lhdc_dec_get_workspace_size(s_rate_hz, LHDC_DEC_FRAME_5MS);
        s_lhdc_ws   = rt_calloc(1, ws_sz);
        s_lhdc_frag = (uint8_t *)rt_malloc(3072u);
        if (!s_lhdc_ws || !s_lhdc_frag) {
            cleanup_decoders_locked();
            return APP_ERR_NO_MEM;
        }
        lhdc_dec_config_t lcfg = {
            .sample_rate     = (s_rate_hz == 96000u) ? LHDC_DEC_SR_96000 :
                               ((s_rate_hz == 44100u) ? LHDC_DEC_SR_44100 : LHDC_DEC_SR_48000),
            .bit_depth       = (s_bit_depth == 16u) ? LHDC_DEC_BITDEPTH_16 : LHDC_DEC_BITDEPTH_24,
            .frame_duration  = LHDC_DEC_FRAME_5MS,
            .channels        = 2,
            .max_frame_bytes = 3072u,
            .lossless_enable = 0,
        };
        s_lhdc = lhdc_dec_init(s_lhdc_ws, &lcfg);
        if (s_lhdc == NULL) {
            LOG_E("lhdc_dec_init failed (sr=%lu bd=%u)", (unsigned long)s_rate_hz, (unsigned)s_bit_depth);
            cleanup_decoders_locked();
            return APP_FAIL;
        }
        s_stats.frame_budget_us = 5000u;
        return APP_OK;
    }

    if (codec == RX_CODEC_APTX_HD || codec == RX_CODEC_APTX || codec == RX_CODEC_APTX_LL) {
        s_aptx       = aptx_init((codec == RX_CODEC_APTX_HD) ? 1 : 0);
        s_aptx_pcm24 = (uint8_t *)rt_malloc(DEC_PCM_MAX_SAMPLES * 6u + 32u);
        if (!s_aptx || !s_aptx_pcm24) {
            cleanup_decoders_locked();
            return APP_ERR_NO_MEM;
        }
        return APP_OK;
    }

    if (codec == RX_CODEC_AAC) {
#ifdef PKG_USING_AAC_DECODER_LIBFAAD
        s_aac_hdl = NeAACDecOpen();
        if (s_aac_hdl == NULL) {
            LOG_E("NeAACDecOpen failed");
            return APP_FAIL;
        }
        NeAACDecConfigurationPtr cfg = NeAACDecGetCurrentConfiguration(s_aac_hdl);
        if (cfg != NULL) {
            cfg->outputFormat  = FAAD_FMT_16BIT;
            cfg->defSampleRate = s_rate_hz;
            NeAACDecSetConfiguration(s_aac_hdl, cfg);
        }
        s_aac_inited = false;
        return APP_OK;
#else
        return APP_ERR_NOT_SUPPORTED;
#endif
    }

    return APP_ERR_NOT_SUPPORTED;
}

static void record_dec_timing(uint32_t dt_us)
{
    s_stats.dec_frames++;
    s_dec_acc_us += dt_us;
    s_dec_cnt++;
    if (dt_us > s_stats.dec_max_us) {
        s_stats.dec_max_us = dt_us;
    }
    s_stats.dec_avg_us = (uint32_t)(s_dec_acc_us / s_dec_cnt);
}

static void push_pcm_s16_adapted(const int16_t *pcm, uint32_t samples, uint8_t src_ch)
{
    if (samples == 0u || samples > DEC_PCM_MAX_SAMPLES || s_pcm32_buf == NULL) {
        return;
    }
    if (src_ch == 1u) {
        for (uint32_t i = 0; i < samples; i++) {
            const int32_t m = ((int32_t)pcm[i]) << 16;
            s_pcm32_buf[2u * i]      = m;
            s_pcm32_buf[2u * i + 1u] = m;
        }
    } else {
        for (uint32_t i = 0; i < samples * 2u; i++) {
            s_pcm32_buf[i] = ((int32_t)pcm[i]) << 16;
        }
    }
    audio_backend_a2dp_rx_push_pcm((const uint8_t *)s_pcm32_buf, samples * 2u * sizeof(int32_t));
}

static void push_pcm_s32_adapted(int32_t *pcm32, uint32_t samples, uint8_t src_ch)
{
    if (samples == 0u || samples > DEC_PCM_MAX_SAMPLES) {
        return;
    }
    if (src_ch == 1u) {
        for (int32_t i = (int32_t)samples - 1; i >= 0; i--) {
            const int32_t m = pcm32[i];
            pcm32[2 * i]     = m;
            pcm32[2 * i + 1] = m;
        }
    }
    audio_backend_a2dp_rx_push_pcm((const uint8_t *)pcm32, samples * 2u * sizeof(int32_t));
}

/* ---------------- Codec Packet Decoders ---------------- */

static void decode_sbc_packet(const uint8_t *data, uint16_t len)
{
    /* 12-byte RTP header + 1-byte SBC payload header */
    if (len <= (AV_FIXED_MEDIA_PKT_HDR_SIZE + 1u) || s_pcm_buf == NULL) {
        return;
    }
    const uint8_t *frm_ptr = data + AV_FIXED_MEDIA_PKT_HDR_SIZE + 1u;
    const uint16_t frm_len = (uint16_t)(len - AV_FIXED_MEDIA_PKT_HDR_SIZE - 1u);
    if (frm_len < 4u || frm_ptr[0] != 0x9Cu) {
        s_stats.dec_errors++;
        return;
    }

    BTS2S_SBC_STREAM bss;
    memset(&bss, 0, sizeof(bss));
    bss.psrc    = (U8 *)frm_ptr;
    bss.src_len = frm_len;
    bss.pdst    = (U8 *)s_pcm_buf;
    bss.dst_len = (U16)(DEC_PCM_MAX_SAMPLES * 2u * sizeof(int16_t));

    const uint32_t t0 = now_cyc();
    bts2_sbc_decode(&bss);
    const uint32_t dt = elapsed_us(t0);

    if (bss.dst_len_used == 0u) {
        s_stats.dec_errors++;
        return;
    }

    const uint32_t ch = (s_channels == 1u) ? 1u : 2u;
    const uint32_t samples = bss.dst_len_used / (ch * sizeof(int16_t));
    if (samples > 0u && samples <= DEC_PCM_MAX_SAMPLES) {
        push_pcm_s16_adapted(s_pcm_buf, samples, (uint8_t)ch);
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)samples * 1000000ULL) / (s_rate_hz ? s_rate_hz : 44100u));
        record_dec_timing(dt);
    }
}

static void decode_ldac_packet(const uint8_t *raw, uint16_t raw_len)
{
    /* 12-byte RTP header + 1-byte LDAC media payload header (frame count), then 0xAA sync frames */
    if (s_ldac == NULL || raw_len <= (AV_FIXED_MEDIA_PKT_HDR_SIZE + 1u)) {
        return;
    }
    const uint8_t *data = raw + AV_FIXED_MEDIA_PKT_HDR_SIZE + 1u;
    const uint16_t len  = (uint16_t)(raw_len - AV_FIXED_MEDIA_PKT_HDR_SIZE - 1u);

    uint32_t off = 0u;
    while (off + 4u <= len) {
        if (data[off] != 0xAAu) {
            if ((off + 1u) < len && data[off + 1u] == 0xAAu) {
                off++;
            } else {
                s_stats.dec_errors++;
                break;
            }
        }
        int used = 0;
        const uint32_t t0 = now_cyc();
        const int rc = ldacDecodeS32(s_ldac, (uint8_t *)(data + off), s_pcm32_buf, &used);
        const uint32_t dt = elapsed_us(t0);
        if (rc != 0 || used <= 0 || s_ldac->frame.frameSamples <= 0) {
            s_stats.dec_errors++;
            break;
        }
        const uint32_t smp = (uint32_t)s_ldac->frame.frameSamples;
        const uint8_t  ch  = (uint8_t)ldacdecGetChannelCount(s_ldac);
        push_pcm_s32_adapted(s_pcm32_buf, smp, ch);
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)smp * 1000000ULL) / (s_rate_hz ? s_rate_hz : 96000u));
        record_dec_timing(dt);
        off += (uint32_t)used;
    }
}

static bool lhdcv5_frames_fit_exact(const uint8_t *buf, size_t len)
{
    size_t pos = 0;
    uint32_t cnt = 0;
    while (pos + 2u <= len && cnt < 16u) {
        const uint16_t fhdr = (uint16_t)buf[pos] | ((uint16_t)buf[pos + 1u] << 8);
        const size_t pay = (size_t)(fhdr & 0x3FFu) * 2u;
        if (pay == 0u || pos + 2u + pay > len) {
            return false;
        }
        pos += 2u + pay;
        cnt++;
    }
    return (cnt > 0u && pos == len);
}

static void decode_lhdcv5_packet(const uint8_t *raw, uint16_t raw_len)
{
    /* 12-byte RTP header + 2-byte Savitech LHDC-V5 media header */
    if (s_lhdc == NULL || s_lhdc_frag == NULL || raw_len <= (AV_FIXED_MEDIA_PKT_HDR_SIZE + 4u)) {
        return;
    }
    const uint8_t *data = raw + AV_FIXED_MEDIA_PKT_HDR_SIZE;
    const uint16_t len  = (uint16_t)(raw_len - AV_FIXED_MEDIA_PKT_HDR_SIZE);

    const uint8_t  hdr0    = data[0];
    const uint8_t *src     = data + 2;
    size_t         src_len = (size_t)len - 2u;

    if ((hdr0 & 0x80u) != 0u) {
        const bool    is_first = (hdr0 & 0x40u) != 0u;
        const bool    is_last  = (hdr0 & 0x20u) != 0u;
        const uint8_t fcnt     = hdr0 & 0x0Fu;
        if (is_first) {
            s_lhdc_frag_len = 0u;
        } else if (s_lhdc_frag_rem == 0u || (fcnt + 1u) != s_lhdc_frag_rem) {
            s_lhdc_frag_len = 0u;
            s_lhdc_frag_rem = 0u;
            s_stats.dec_errors++;
            return;
        }
        s_lhdc_frag_rem = fcnt;
        if (s_lhdc_frag_len + src_len > 3072u) {
            s_lhdc_frag_len = 0u;
            s_lhdc_frag_rem = 0u;
            s_stats.dec_errors++;
            return;
        }
        memcpy(s_lhdc_frag + s_lhdc_frag_len, src, src_len);
        s_lhdc_frag_len += src_len;
        if (!is_last && fcnt > 1u) {
            return;
        }
        src             = s_lhdc_frag;
        src_len         = s_lhdc_frag_len;
        s_lhdc_frag_len = 0u;
        s_lhdc_frag_rem = 0u;
    } else {
        s_lhdc_frag_len = 0u;
        s_lhdc_frag_rem = 0u;
        if (!lhdcv5_frames_fit_exact(src, src_len) && lhdcv5_frames_fit_exact(data + 1, (size_t)len - 1u)) {
            src     = data + 1;
            src_len = (size_t)len - 1u;
        }
    }

    size_t off = 0u;
    while (off + 2u <= src_len) {
        size_t consumed = 0;
        uint32_t generated = 0;
        lhdc_dec_frame_info_t info;
        memset(&info, 0, sizeof(info));

        const uint32_t t0 = now_cyc();
        lhdc_dec_ret_t ret = lhdc_dec_decode_frame(s_lhdc, src + off, src_len - off,
                                                   s_pcm32_buf, DEC_PCM_MAX_SAMPLES,
                                                   &consumed, &generated, &info);
        const uint32_t dt = elapsed_us(t0);
        if (ret != LHDC_DEC_OK || consumed == 0u || generated == 0u) {
            s_stats.dec_errors++;
            break;
        }
        if (info.bit_depth == 16u) {
            push_pcm_s16_adapted((const int16_t *)s_pcm32_buf, generated, info.channels ? info.channels : 2u);
        } else {
            push_pcm_s32_adapted(s_pcm32_buf, generated, info.channels ? info.channels : 2u);
        }
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)generated * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
        record_dec_timing(dt);
        off += consumed;
    }
}

static void decode_aptx_packet(const uint8_t *raw, uint16_t raw_len, bool has_rtp)
{
    if (s_aptx == NULL || s_aptx_pcm24 == NULL) {
        return;
    }
    const uint16_t hdr = has_rtp ? AV_FIXED_MEDIA_PKT_HDR_SIZE : 0u;
    if (raw_len <= hdr) {
        return;
    }
    const uint8_t *data = raw + hdr;
    const size_t   len  = (size_t)(raw_len - hdr);
    const size_t   max_out = DEC_PCM_MAX_SAMPLES * 6u + 24u;
    size_t written = 0, dropped = 0;
    int synced = 0;

    const uint32_t t0 = now_cyc();
    (void)aptx_decode_sync(s_aptx, data, len, s_aptx_pcm24, max_out, &written, &synced, &dropped);
    const uint32_t dt = elapsed_us(t0);

    if (dropped > 0u) {
        s_stats.dec_errors++;
    }
    const uint32_t samples = (uint32_t)(written / 6u);
    if (samples > 0u && samples <= DEC_PCM_MAX_SAMPLES) {
        const uint8_t *src = s_aptx_pcm24;
        for (uint32_t i = 0; i < samples * 2u; i++) {
            s_pcm32_buf[i] = (int32_t)(((uint32_t)src[0] << 8) | ((uint32_t)src[1] << 16) | ((uint32_t)src[2] << 24));
            src += 3;
        }
        push_pcm_s32_adapted(s_pcm32_buf, samples, 2u);
        s_stats.frame_budget_us = (uint32_t)(((uint64_t)samples * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
        record_dec_timing(dt);
    }
}

#ifdef PKG_USING_AAC_DECODER_LIBFAAD
/* Minimal RFC 3016 LATM AudioMuxElement unpacker for A2DP MPEG-2/4 AAC-LC */
typedef struct {
    const uint8_t *buf;
    uint32_t       bit_pos;
    uint32_t       bit_len;
} aac_br_t;

static inline uint32_t aac_br_read(aac_br_t *br, uint32_t n)
{
    uint32_t v = 0u;
    while (n > 0u) {
        if (br->bit_pos >= br->bit_len) {
            return 0u;
        }
        const uint32_t byte_idx = br->bit_pos >> 3;
        const uint32_t bit_off  = br->bit_pos & 7u;
        const uint32_t take     = (n < (8u - bit_off)) ? n : (8u - bit_off);
        const uint32_t mask     = (1u << take) - 1u;
        v = (v << take) | ((br->buf[byte_idx] >> (8u - bit_off - take)) & mask);
        br->bit_pos += take;
        n -= take;
    }
    return v;
}

static bool aac_unpack_latm_frame(const uint8_t *in, uint16_t in_len,
                                  uint8_t asc_out[2], bool *has_asc,
                                  uint8_t *raw_out, uint16_t raw_cap, uint16_t *raw_len)
{
    *has_asc = false;
    *raw_len = 0u;
    if (in == NULL || in_len < 4u) {
        return false;
    }

    aac_br_t br = { .buf = in, .bit_pos = 0u, .bit_len = (uint32_t)in_len * 8u };
    const uint32_t use_same_mux = aac_br_read(&br, 1u);
    if (use_same_mux == 0u) {
        const uint32_t mux_ver = aac_br_read(&br, 1u);
        uint32_t mux_ver_a = 0u;
        if (mux_ver == 1u) {
            mux_ver_a = aac_br_read(&br, 1u);
        }
        if (mux_ver_a != 0u) {
            return false;
        }
        if (mux_ver == 1u) {
            const uint32_t lb = aac_br_read(&br, 2u);
            (void)aac_br_read(&br, (lb + 1u) * 8u); /* taraBufferFullness */
        }
        (void)aac_br_read(&br, 1u); /* allStreamsSameTimeFraming */
        (void)aac_br_read(&br, 6u); /* numSubFrames */
        (void)aac_br_read(&br, 4u); /* numProgram */
        (void)aac_br_read(&br, 3u); /* numLayer */

        /* AudioSpecificConfig (16 bits for standard AAC-LC: 5b AOT + 4b srIdx + 4b ch + 3b GASpecificConfig) */
        if (mux_ver == 0u) {
            const uint32_t asc16 = aac_br_read(&br, 16u);
            asc_out[0] = (uint8_t)((asc16 >> 8) & 0xFFu);
            asc_out[1] = (uint8_t)(asc16 & 0xFFu);
            *has_asc = true;
        } else {
            const uint32_t lb = aac_br_read(&br, 2u);
            const uint32_t asc_bits = aac_br_read(&br, (lb + 1u) * 8u);
            if (asc_bits >= 16u) {
                const uint32_t asc16 = aac_br_read(&br, 16u);
                asc_out[0] = (uint8_t)((asc16 >> 8) & 0xFFu);
                asc_out[1] = (uint8_t)(asc16 & 0xFFu);
                *has_asc = true;
                if (asc_bits > 16u) {
                    (void)aac_br_read(&br, asc_bits - 16u);
                }
            }
        }

        const uint32_t fl_type = aac_br_read(&br, 3u);
        if (fl_type == 0u) {
            (void)aac_br_read(&br, 8u); /* latmBufferFullness */
        } else {
            return false;
        }
        const uint32_t other_data = aac_br_read(&br, 1u);
        if (other_data != 0u) {
            if (mux_ver == 1u) {
                const uint32_t lb = aac_br_read(&br, 2u);
                (void)aac_br_read(&br, (lb + 1u) * 8u);
            } else {
                uint32_t esc;
                do {
                    esc = aac_br_read(&br, 1u);
                    (void)aac_br_read(&br, 8u);
                } while (esc != 0u && br.bit_pos < br.bit_len);
            }
        }
        const uint32_t crc_present = aac_br_read(&br, 1u);
        if (crc_present != 0u) {
            (void)aac_br_read(&br, 8u);
        }
    }

    /* PayloadLengthInfo (frameLengthType == 0): sum of 8-bit chunks until chunk < 255 */
    uint32_t pay_bytes = 0u;
    uint32_t tmp;
    do {
        tmp = aac_br_read(&br, 8u);
        pay_bytes += tmp;
    } while (tmp == 255u && br.bit_pos < br.bit_len);

    if (pay_bytes == 0u || pay_bytes > raw_cap || (br.bit_pos + pay_bytes * 8u) > br.bit_len) {
        return false;
    }

    for (uint32_t i = 0u; i < pay_bytes; i++) {
        raw_out[i] = (uint8_t)aac_br_read(&br, 8u);
    }
    *raw_len = (uint16_t)pay_bytes;
    return true;
}

static uint8_t s_aac_raw_buf[1024];
#endif

static void decode_aac_packet(const uint8_t *data, uint16_t len)
{
#ifdef PKG_USING_AAC_DECODER_LIBFAAD
    if (s_aac_hdl == NULL || len <= AV_FIXED_MEDIA_PKT_HDR_SIZE) {
        return;
    }
    const uint8_t *payload = data + AV_FIXED_MEDIA_PKT_HDR_SIZE;
    const uint16_t pay_len = (uint16_t)(len - AV_FIXED_MEDIA_PKT_HDR_SIZE);

    unsigned char *fin = (unsigned char *)payload;
    unsigned long  fl  = (unsigned long)pay_len;
    uint8_t asc[2]     = { 0x11u, 0x90u }; /* Default AAC-LC 48 kHz Stereo */
    bool has_asc       = false;
    uint16_t raw_len   = 0u;

    /* Check if ADTS syncword (0xFFFx) vs standard A2DP RFC 3016 LATM AudioMuxElement */
    const bool is_adts = (pay_len >= 7u && payload[0] == 0xFFu && (payload[1] & 0xF0u) == 0xF0u);
    if (!is_adts) {
        if (!aac_unpack_latm_frame(payload, pay_len, asc, &has_asc, s_aac_raw_buf, sizeof(s_aac_raw_buf), &raw_len)) {
            if (s_stats.dec_errors < 3u) {
                LOG_W("AAC LATM unpack fail len=%u h=[%02X %02X %02X %02X %02X %02X]",
                      (unsigned)pay_len, payload[0], payload[1], payload[2], payload[3],
                      (pay_len > 4u) ? payload[4] : 0u, (pay_len > 5u) ? payload[5] : 0u);
            }
            s_stats.dec_errors++;
            return;
        }
        fin = s_aac_raw_buf;
        fl  = raw_len;
    }

    if (!s_aac_inited) {
        unsigned long sr = 0;
        unsigned char ch = 0;
        int rc;
        if (is_adts) {
            rc = (int)NeAACDecInit(s_aac_hdl, fin, fl, &sr, &ch);
        } else {
            if (!has_asc) {
                /* Synthesize 2-byte ASC from negotiated s_rate_hz (44.1k->idx 4, 48k->idx 3) */
                const uint8_t sr_idx = (s_rate_hz == 44100u) ? 4u : 3u;
                asc[0] = (uint8_t)((2u << 3) | (sr_idx >> 1));
                asc[1] = (uint8_t)(((sr_idx & 1u) << 7) | (2u << 3));
            }
            rc = (int)NeAACDecInit2(s_aac_hdl, asc, 2u, &sr, &ch);
        }
        if (rc < 0) {
            if (s_stats.dec_errors < 3u) {
                LOG_W("AAC Init fail rc=%d adts=%u asc=[%02X %02X] fl=%lu",
                      rc, (unsigned)is_adts, asc[0], asc[1], fl);
            }
            s_stats.dec_errors++;
            return;
        }
        if (sr >= 8000u && sr <= 96000u) s_rate_hz = (uint32_t)sr;
        if (ch == 1u || ch == 2u) s_channels = ch;
        s_aac_inited = true;
        LOG_I("AAC FAAD2 initialized: %lu Hz, %u ch (asc=%02X %02X, raw=%lu B)",
              (unsigned long)s_rate_hz, (unsigned)s_channels, asc[0], asc[1], fl);
    }

    NeAACDecFrameInfo info;
    memset(&info, 0, sizeof(info));
    const uint32_t t0 = now_cyc();
    void *out = NeAACDecDecode(s_aac_hdl, &info, fin, fl);
    const uint32_t dt = elapsed_us(t0);

    if (info.error != 0 || out == NULL || info.samples == 0) {
        if (s_stats.dec_errors < 3u) {
            LOG_W("AAC Decode fail err=%u (%s) fl=%lu",
                  (unsigned)info.error, NeAACDecGetErrorMessage(info.error), fl);
        }
        s_stats.dec_errors++;
        return;
    }
    const uint8_t  ch     = (info.channels == 1u) ? 1u : 2u;
    const uint32_t frames = (uint32_t)(info.samples / ch);
    push_pcm_s16_adapted((const int16_t *)out, frames, ch);
    s_stats.frame_budget_us = (uint32_t)(((uint64_t)frames * 1000000ULL) / (s_rate_hz ? s_rate_hz : 48000u));
    record_dec_timing(dt);
#else
    (void)data;
    (void)len;
    s_stats.dec_errors++;
#endif
}

static void decoder_thread_entry(void *arg)
{
    (void)arg;
    rt_uint32_t val = 0;

    while (1) {
        if (rt_mb_recv(s_rx_mb, &val, RT_WAITING_FOREVER) != RT_EOK || val == 0u) {
            continue;
        }
        a2dp_rx_pkt_t *pkt = (a2dp_rx_pkt_t *)val;

        rt_mutex_take(s_dec_mtx, RT_WAITING_FOREVER);
        if (!bt_le_audio_rx_is_streaming() && pkt->len > 0u) {
            switch (s_codec) {
            case RX_CODEC_LDAC:
                decode_ldac_packet(pkt->data, pkt->len);
                break;
            case RX_CODEC_LHDCV5:
                decode_lhdcv5_packet(pkt->data, pkt->len);
                break;
            case RX_CODEC_APTX_HD:
                decode_aptx_packet(pkt->data, pkt->len, true);
                break;
            case RX_CODEC_APTX:
            case RX_CODEC_APTX_LL:
                decode_aptx_packet(pkt->data, pkt->len, false);
                break;
            case RX_CODEC_AAC:
                decode_aac_packet(pkt->data, pkt->len);
                break;
            case RX_CODEC_SBC:
            default:
                decode_sbc_packet(pkt->data, pkt->len);
                break;
            }
        }
        rt_mutex_release(s_dec_mtx);

        (void)rt_mb_send(s_free_mb, (rt_ubase_t)pkt);
    }
}

app_err_t audio_decoder_pipeline_init(void)
{
    if (s_dec_mtx == RT_NULL) s_dec_mtx = rt_mutex_create("dec_mtx", RT_IPC_FLAG_PRIO);
    if (s_free_mb == RT_NULL) s_free_mb = rt_mb_create("dec_free", DEC_POOL_SLOTS, RT_IPC_FLAG_FIFO);
    if (s_rx_mb   == RT_NULL) s_rx_mb   = rt_mb_create("dec_rx", DEC_POOL_SLOTS, RT_IPC_FLAG_FIFO);
    if (s_pkt_pool  == NULL) s_pkt_pool  = (a2dp_rx_pkt_t *)rt_calloc(DEC_POOL_SLOTS, sizeof(a2dp_rx_pkt_t));
    if (s_pcm_buf   == NULL) s_pcm_buf   = (int16_t *)rt_malloc(DEC_PCM_MAX_SAMPLES * 2u * sizeof(int16_t));
    if (s_pcm32_buf == NULL) s_pcm32_buf = (int32_t *)rt_malloc(DEC_PCM_MAX_SAMPLES * 2u * sizeof(int32_t));

    if (!s_dec_mtx || !s_free_mb || !s_rx_mb || !s_pkt_pool || !s_pcm_buf || !s_pcm32_buf) {
        LOG_E("Decoder pipeline alloc failed");
        return APP_ERR_NO_MEM;
    }

    for (uint32_t i = 0; i < DEC_POOL_SLOTS; i++) {
        (void)rt_mb_send(s_free_mb, (rt_ubase_t)&s_pkt_pool[i]);
    }

    rt_mutex_take(s_dec_mtx, RT_WAITING_FOREVER);
    (void)init_active_decoder_locked(RX_CODEC_SBC, 44100u, 2u, 16u);
    rt_mutex_release(s_dec_mtx);

    if (s_dec_thr == RT_NULL) {
        s_dec_thr = rt_thread_create("a2dp_dec", decoder_thread_entry, RT_NULL,
                                     DEC_TASK_STACK, DEC_TASK_PRIO, 10);
        if (s_dec_thr == RT_NULL) {
            return APP_FAIL;
        }
        rt_thread_startup(s_dec_thr);
    }

    LOG_I("7-Codec Classic A2DP decoder pipeline ready (LDAC/LHDC-V5/aptX-HD/aptX/aptX-LL/AAC/SBC)");
    return APP_OK;
}

app_err_t audio_decoder_pipeline_configure(rx_codec_kind_t codec, uint32_t sample_rate_hz,
                                           uint8_t channels, uint8_t bit_depth)
{
    if (s_dec_mtx == RT_NULL) {
        return APP_ERR_INVALID_STATE;
    }
    rt_mutex_take(s_dec_mtx, RT_WAITING_FOREVER);
    flush_queue_locked();
    s_dec_acc_us       = 0;
    s_dec_cnt          = 0;
    s_stats.dec_frames = 0;
    s_stats.dec_errors = 0;
    s_stats.dec_avg_us = 0;
    s_stats.dec_max_us = 0;
    app_err_t err = init_active_decoder_locked(codec, sample_rate_hz, channels, bit_depth);
    rt_mutex_release(s_dec_mtx);

    LOG_I("Configured Classic RX decoder: %s @ %lu Hz, %u ch, %u-bit (%s)",
          rx_codec_kind_str(codec), (unsigned long)sample_rate_hz,
          (unsigned)channels, (unsigned)bit_depth, app_err_to_str(err));
    return err;
}

void audio_decoder_pipeline_reset(void)
{
    if (s_dec_mtx == RT_NULL) {
        return;
    }
    rt_mutex_take(s_dec_mtx, RT_WAITING_FOREVER);
    flush_queue_locked();
#ifdef PKG_USING_AAC_DECODER_LIBFAAD
    s_aac_inited = false;
#endif
    if (s_aptx != NULL) {
        aptx_reset(s_aptx);
    }
    if (s_codec == RX_CODEC_LHDCV5) {
        s_lhdc_frag_len = 0u;
        s_lhdc_frag_rem = 0u;
    }
    rt_mutex_release(s_dec_mtx);
}

void audio_decoder_pipeline_enqueue_raw(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0u) {
        return;
    }
    /* Dual-Mode Arbitration Rule: BLE Audio owns output while streaming */
    if (bt_le_audio_rx_is_streaming()) {
        return;
    }
    if (s_free_mb == RT_NULL || s_rx_mb == RT_NULL) {
        return;
    }

    rt_uint32_t val = 0;
    if (rt_mb_recv(s_free_mb, &val, RT_WAITING_NO) != RT_EOK || val == 0u) {
        s_stats.pkt_drops++;
        return;
    }

    a2dp_rx_pkt_t *pkt = (a2dp_rx_pkt_t *)val;
    pkt->len = (len <= DEC_MAX_PKT_BYTES) ? len : DEC_MAX_PKT_BYTES;
    memcpy(pkt->data, data, pkt->len);

    if (rt_mb_send(s_rx_mb, (rt_ubase_t)pkt) != RT_EOK) {
        s_stats.pkt_drops++;
        (void)rt_mb_send(s_free_mb, (rt_ubase_t)pkt);
    }
}

void audio_decoder_pipeline_get_stats(rx_dec_stats_t *out_stats)
{
    if (out_stats != NULL) {
        *out_stats = s_stats;
    }
}
