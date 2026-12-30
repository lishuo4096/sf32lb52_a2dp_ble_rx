/*
 * Dual-Mode BT (Classic A2DP + BLE Audio) Decoded PCM -> Bit-Perfect I2S Master TX Backend
 *
 * Zero-Software-ASRC Architecture (for SF32LB52 -> ADAU1466 Hardware ASRC):
 *   - 64 KB power-of-two SPSC ring buffer (32 ms prefill target)
 *   - 100% Bit-Perfect 1:1 PCM pass-through (zero interpolation, zero CPU overhead)
 *   - Native I2S1 clock switching (44.1 / 48 / 88.2 / 96 kHz) matching BT decoded rate
 *   - Critically-damped PI watermark servo (+/-1000 ppm) driving SF32LB52's hardware
 *     20-bit Fractional-N Sigma-Delta Audio PLL (AUDCODEC_LP->PLL_CFG3.SDIN, 0.116 ppm/LSB)
 *   - Optional AVRCP/VCS digital PCM volume & modular DSP hook
 */

#include "audio_backend_a2dp_rx.h"
#include "audio_dsp.h"
#include "audio_ring.h"
#include "i2s_tx_output.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <rtthread.h>

#define DBG_TAG "a2dp_rx_be"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define RX_RING_BYTES       (32768u) /* Power of two (42 ms @ 96k, 85 ms @ 48k; leaves +32 KB SRAM for FAAD2) */
#define RX_SRC_FRAME_BYTES  (8u)     /* 32-bit (24-bit left-aligned) stereo interleaved */
#define RX_PREFILL_MS       (32u)

static audio_ring_t s_ring;
static uint8_t     *s_ring_mem = NULL;

static audio_format_t       s_play_fmt = { .sample_rate = 48000u, .bit_depth = 24u, .channels = 2u, .subslot_bytes = 3u };
static audio_format_t       s_cap_fmt  = { .sample_rate = 48000u, .bit_depth = 24u, .channels = 2u, .subslot_bytes = 3u };
static audio_volume_state_t s_cap_vol  = { .mute = false, .volume_q8_8_db = 0 };

static volatile bool     s_cap_active     = false;
static volatile bool     s_a2dp_streaming = false;
static volatile uint32_t s_a2dp_rate_hz   = 44100u;

/* Optional digital BT volume gain (default bypass = 0 dB bit-perfect) */
static volatile bool    s_vol_dsp_en  = false;
static volatile int32_t s_bt_gain_q15 = 32768; /* 1.0 in Q15 */
static volatile uint8_t s_bt_vol_255  = 255u;
static volatile bool    s_bt_mute     = false;

static int32_t bt_vol255_to_q15(uint8_t vol, bool mute)
{
    if (mute || vol == 0u) return 0;
    if (vol >= 255u) return 32768;
    const double frac = (double)vol / 255.0;
    const double db   = -50.0 * (1.0 - frac);
    int32_t q15 = (int32_t)(pow(10.0, db / 20.0) * 32768.0 + 0.5);
    if (q15 > 32768) q15 = 32768;
    if (q15 < 0) q15 = 0;
    return q15;
}

static bool              s_prefilled    = false;
static int64_t           s_err_int      = 0;
static volatile int32_t  s_asrc_trim_ppm = 0;
static uint32_t          s_consec_under = 0;
static uint32_t          s_pi_frame_acc = 0;
static volatile bool     s_reset_req    = false;

static volatile uint64_t s_play_frames   = 0;
static volatile uint64_t s_cap_frames    = 0;
static volatile uint64_t s_rx_frames     = 0;
static volatile uint32_t s_rx_overruns   = 0;
static volatile uint32_t s_cap_underruns = 0;
static volatile uint32_t s_cap_peak_abs  = 0;

static inline uint32_t abs_i32(int32_t v)
{
    if (v == (-2147483647 - 1)) return 0x80000000u;
    return (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
}

static inline void store_sample_s32(uint8_t *dst, int32_t s32, uint8_t subslot_bytes, uint8_t bit_depth)
{
    if (subslot_bytes == 2u) {
        int32_t rounded = (s32 <= 0x7FFF7FFF) ? (s32 + 0x8000) : 0x7FFFFFFF;
        int16_t s16 = (int16_t)(rounded >> 16);
        dst[0] = (uint8_t)(s16 & 0xFF);
        dst[1] = (uint8_t)((s16 >> 8) & 0xFF);
    } else if (subslot_bytes == 3u) {
        int32_t rounded = (s32 <= 0x7FFFFF7F) ? (s32 + 0x80) : 0x7FFFFFFF;
        int32_t s24 = rounded >> 8;
        dst[0] = (uint8_t)(s24 & 0xFF);
        dst[1] = (uint8_t)((s24 >> 8) & 0xFF);
        dst[2] = (uint8_t)((s24 >> 16) & 0xFF);
    } else {
        int32_t out = (bit_depth == 24u) ? (s32 >> 8) : s32;
        dst[0] = (uint8_t)(out & 0xFF);
        dst[1] = (uint8_t)((out >> 8) & 0xFF);
        dst[2] = (uint8_t)((out >> 16) & 0xFF);
        dst[3] = (uint8_t)((out >> 24) & 0xFF);
    }
}

static void reset_dpll_state(void)
{
    s_prefilled     = false;
    s_err_int       = 0;
    s_asrc_trim_ppm = 0;
    s_consec_under  = 0;
    s_pi_frame_acc  = 0;
    i2s_tx_output_set_pll_trim_ppm(0);
}

static app_err_t be_init(void)
{
    if (s_ring_mem == NULL) {
        s_ring_mem = (uint8_t *)rt_malloc(RX_RING_BYTES);
        if (s_ring_mem == NULL) {
            return APP_ERR_NO_MEM;
        }
    }
    audio_ring_init(&s_ring, s_ring_mem, RX_RING_BYTES);
    reset_dpll_state();
    LOG_I("Dual-mode RX -> Bit-Perfect I2S backend ready (%u B ring, HW APLL DPLL, volmode=%s)",
          (unsigned)RX_RING_BYTES, s_vol_dsp_en ? "dsp" : "bypass");
    return APP_OK;
}

static void be_deinit(void)
{
    if (s_ring_mem != NULL) {
        rt_free(s_ring_mem);
        s_ring_mem = NULL;
    }
}

static app_err_t be_set_play_format(const audio_format_t *fmt)
{
    if (fmt != NULL) s_play_fmt = *fmt;
    return APP_OK;
}

static app_err_t be_set_cap_format(const audio_format_t *fmt)
{
    if (fmt != NULL) s_cap_fmt = *fmt;
    return APP_OK;
}

static void be_set_play_active(bool active)
{
    (void)active;
}

static void be_set_cap_active(bool active)
{
    s_cap_active = active;
    s_reset_req = true;
    if (!active) {
        reset_dpll_state();
    }
}

static void be_set_play_volume(const audio_volume_state_t *vol)
{
    (void)vol;
}

static void be_set_cap_volume(const audio_volume_state_t *vol)
{
    if (vol != NULL) s_cap_vol = *vol;
}

static size_t be_play_consume_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt)
{
    (void)data;
    const uint32_t bpf = (fmt && fmt->channels && fmt->subslot_bytes)
                             ? ((uint32_t)fmt->channels * fmt->subslot_bytes)
                             : ((uint32_t)s_play_fmt.channels * s_play_fmt.subslot_bytes);
    if (bpf > 0u) {
        s_play_frames += bytes / bpf;
    }
    return bytes;
}

static bool pop_src_frame(int32_t *out_l, int32_t *out_r)
{
    int32_t lr[2];
    if (audio_ring_used(&s_ring) < RX_SRC_FRAME_BYTES) {
        return false;
    }
    if (audio_ring_read(&s_ring, (uint8_t *)lr, RX_SRC_FRAME_BYTES) != RX_SRC_FRAME_BYTES) {
        return false;
    }
    *out_l = lr[0];
    *out_r = lr[1];
    return true;
}

static void update_apll_dpll(uint32_t n_frames, uint32_t src_rate, uint32_t dst_rate,
                             uint32_t used, uint32_t target_bytes)
{
    /* Update hardware AUDPLL SDM every ~50 ms for smooth, low-jitter tracking */
    uint32_t pi_period = dst_rate / 20u;
    if (pi_period < 256u) pi_period = 256u;
    s_pi_frame_acc += n_frames;
    if (s_pi_frame_acc >= pi_period) {
        s_pi_frame_acc -= pi_period;
        const int64_t bytes_per_ms = (int64_t)((src_rate * RX_SRC_FRAME_BYTES) / 1000u);
        const int64_t safe_bpms    = (bytes_per_ms > 0) ? bytes_per_ms : 384;
        const int64_t err_bytes    = (int64_t)used - (int64_t)target_bytes;
        /* err_ms > 0 means ring filling faster than I2S drains -> pull APLL faster (+ppm) */
        s_err_int += err_bytes;
        const int64_t int_lim = safe_bpms * 16000LL;
        if (s_err_int > int_lim) s_err_int = int_lim;
        if (s_err_int < -int_lim) s_err_int = -int_lim;

        int32_t target_ppm = (int32_t)((err_bytes * 12LL) / safe_bpms + (s_err_int / (safe_bpms * 20LL)));
        if (target_ppm > 1000) target_ppm = 1000;
        if (target_ppm < -1000) target_ppm = -1000;

        /* Slew-limit to <= 40 ppm per 50 ms step so ADAU1466 hardware ASRC tracks cleanly */
        int32_t cur = s_asrc_trim_ppm;
        int32_t diff = target_ppm - cur;
        if (diff > 40) diff = 40;
        if (diff < -40) diff = -40;
        cur += diff;

        s_asrc_trim_ppm = cur;
        i2s_tx_output_set_pll_trim_ppm(cur);
    }
}

static size_t be_cap_produce_pcm(uint8_t *dst, size_t max_bytes, const audio_format_t *fmt)
{
    const audio_format_t *f = fmt ? fmt : &s_cap_fmt;
    const uint8_t sub       = (f->subslot_bytes >= 2u && f->subslot_bytes <= 4u) ? f->subslot_bytes : 2u;
    const uint8_t ch        = (f->channels >= 1u) ? f->channels : 2u;
    const uint32_t out_bpf  = (uint32_t)ch * sub;
    const size_t n_frames   = max_bytes / out_bpf;
    const size_t out_bytes  = n_frames * out_bpf;
    if (out_bytes == 0u || s_ring_mem == NULL) {
        return 0u;
    }

    if (s_reset_req) {
        s_reset_req = false;
        const uint32_t stale = audio_ring_used(&s_ring);
        if (stale > 0u) {
            audio_ring_drop(&s_ring, stale);
        }
        reset_dpll_state();
    }

    const uint32_t src_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 44100u;
    const uint32_t dst_rate = f->sample_rate ? f->sample_rate : 48000u;
    const uint32_t used     = audio_ring_used(&s_ring);
    uint32_t target_bytes   = ((src_rate * RX_PREFILL_MS) / 1000u) * RX_SRC_FRAME_BYTES;
    if (target_bytes > (RX_RING_BYTES / 2u)) {
        target_bytes = RX_RING_BYTES / 2u;
    }

    if (!s_a2dp_streaming && used < RX_SRC_FRAME_BYTES) {
        reset_dpll_state();
        memset(dst, 0, out_bytes);
        s_cap_frames += n_frames;
        return out_bytes;
    }

    if (!s_prefilled) {
        if (used < target_bytes) {
            memset(dst, 0, out_bytes);
            s_cap_frames += n_frames;
            return out_bytes;
        }
        s_prefilled     = true;
        s_err_int       = 0;
        s_asrc_trim_ppm = 0;
        s_consec_under  = 0;
        s_pi_frame_acc  = 0;
        i2s_tx_output_set_pll_trim_ppm(0);
    }

    update_apll_dpll((uint32_t)n_frames, src_rate, dst_rate, used, target_bytes);

    const bool mute = s_cap_vol.mute;
    uint32_t peak   = s_cap_peak_abs;
    uint8_t *p      = dst;

    /* 100% Bit-Perfect 1:1 PCM pass-through; clock rate locked by hardware AUDPLL SDM */
    for (size_t i = 0; i < n_frames; i++) {
        int32_t out_l = 0, out_r = 0;
        if (!pop_src_frame(&out_l, &out_r)) {
            if (s_a2dp_streaming) {
                s_cap_underruns++;
                s_consec_under++;
                const uint32_t under_thresh = (dst_rate / 100u) ? (dst_rate / 100u) : 480u;
                if (s_consec_under >= under_thresh) {
                    reset_dpll_state();
                    if (i < n_frames) {
                        memset(p, 0, (n_frames - i) * out_bpf);
                    }
                    s_cap_frames += n_frames;
                    return out_bytes;
                }
            }
            out_l = 0;
            out_r = 0;
        } else {
            s_consec_under = 0;
        }

        if (mute) {
            out_l = 0;
            out_r = 0;
        } else {
            const uint32_t pl = abs_i32(out_l) >> 16;
            const uint32_t pr = abs_i32(out_r) >> 16;
            if (pl > peak) peak = pl;
            if (pr > peak) peak = pr;
        }

        store_sample_s32(p, out_l, sub, f->bit_depth);
        if (ch >= 2u) {
            store_sample_s32(p + sub, out_r, sub, f->bit_depth);
        }
        p += out_bpf;
    }

    s_cap_peak_abs = peak;
    s_cap_frames += n_frames;
    return out_bytes;
}

static void be_get_stats(audio_backend_stats_t *out_stats)
{
    if (out_stats == NULL) return;
    out_stats->play_frames        = s_play_frames;
    out_stats->cap_frames         = s_cap_frames;
    out_stats->play_overruns      = s_rx_overruns;
    out_stats->cap_underruns      = s_cap_underruns;
    out_stats->loopback_ring_used = s_ring_mem ? audio_ring_used(&s_ring) : 0u;
    out_stats->play_peak_abs      = 0u;
    out_stats->cap_peak_abs       = s_cap_peak_abs;
}

static const audio_backend_ops_t s_rx_ops = {
    .init             = be_init,
    .deinit           = be_deinit,
    .set_play_format  = be_set_play_format,
    .set_cap_format   = be_set_cap_format,
    .set_play_active  = be_set_play_active,
    .set_cap_active   = be_set_cap_active,
    .set_play_volume  = be_set_play_volume,
    .set_cap_volume   = be_set_cap_volume,
    .play_consume_pcm = be_play_consume_pcm,
    .cap_produce_pcm  = be_cap_produce_pcm,
    .get_stats        = be_get_stats,
};

const audio_backend_ops_t *audio_backend_stub_get_ops(void)
{
    return &s_rx_ops;
}

static const audio_backend_ops_t *s_ops = NULL;

void audio_backend_register(const audio_backend_ops_t *ops) { s_ops = ops; }
app_err_t audio_backend_init(void) { return (s_ops && s_ops->init) ? s_ops->init() : APP_ERR_INVALID_STATE; }
void audio_backend_deinit(void) { if (s_ops && s_ops->deinit) s_ops->deinit(); }
app_err_t audio_backend_set_play_format(const audio_format_t *fmt) { return (s_ops && s_ops->set_play_format) ? s_ops->set_play_format(fmt) : APP_OK; }
app_err_t audio_backend_set_cap_format(const audio_format_t *fmt) { return (s_ops && s_ops->set_cap_format) ? s_ops->set_cap_format(fmt) : APP_OK; }
void audio_backend_set_play_active(bool active) { if (s_ops && s_ops->set_play_active) s_ops->set_play_active(active); }
void audio_backend_set_cap_active(bool active) { if (s_ops && s_ops->set_cap_active) s_ops->set_cap_active(active); }
void audio_backend_set_play_volume(const audio_volume_state_t *vol) { if (s_ops && s_ops->set_play_volume) s_ops->set_play_volume(vol); }
void audio_backend_set_cap_volume(const audio_volume_state_t *vol) { if (s_ops && s_ops->set_cap_volume) s_ops->set_cap_volume(vol); }
size_t audio_backend_play_consume_pcm(const uint8_t *data, size_t bytes, const audio_format_t *fmt) { return (s_ops && s_ops->play_consume_pcm) ? s_ops->play_consume_pcm(data, bytes, fmt) : bytes; }
size_t audio_backend_cap_produce_pcm(uint8_t *dst, size_t max_bytes, const audio_format_t *fmt)
{
    if (s_ops && s_ops->cap_produce_pcm) {
        return s_ops->cap_produce_pcm(dst, max_bytes, fmt);
    }
    memset(dst, 0, max_bytes);
    return max_bytes;
}
void audio_backend_get_stats(audio_backend_stats_t *out_stats)
{
    if (out_stats == NULL) return;
    if (s_ops && s_ops->get_stats) s_ops->get_stats(out_stats);
    else memset(out_stats, 0, sizeof(*out_stats));
}

void audio_backend_a2dp_rx_set_rate(uint32_t sample_rate_hz)
{
    if (sample_rate_hz >= 8000u && sample_rate_hz <= 96000u) {
        if (s_a2dp_rate_hz != sample_rate_hz) {
            s_a2dp_rate_hz = sample_rate_hz;
            s_reset_req = true;
        }
        /* Auto-follow BT decoded sample rate on I2S Master TX (44.1/48/88.2/96 kHz -> ADAU1466 ASRC) */
        i2s_tx_output_request_rate(sample_rate_hz);
    }
}

void audio_backend_a2dp_rx_set_vol_dsp_mode(bool enable_dsp)
{
    s_vol_dsp_en = enable_dsp;
}

bool audio_backend_a2dp_rx_get_vol_dsp_mode(void)
{
    return s_vol_dsp_en;
}

void audio_backend_a2dp_rx_set_bt_volume(uint8_t vol_0_255, bool mute)
{
    s_bt_vol_255  = vol_0_255;
    s_bt_mute     = mute;
    s_bt_gain_q15 = bt_vol255_to_q15(vol_0_255, mute);
    const float vol_db = (mute || vol_0_255 == 0u)
                             ? -60.0f
                             : (-50.0f * (1.0f - ((float)vol_0_255 / 255.0f)));
    audio_dsp_set_playback_volume_db(vol_db);
}

void audio_backend_a2dp_rx_set_streaming(bool streaming)
{
    s_a2dp_streaming = streaming;
    if (!streaming && s_ring_mem != NULL) {
        s_reset_req = true;
    }
}

void audio_backend_a2dp_rx_push_pcm(const uint8_t *data, size_t bytes)
{
    if (data == NULL || bytes == 0u || s_ring_mem == NULL || !s_cap_active) {
        return;
    }
    const size_t aligned = bytes & ~(size_t)(RX_SRC_FRAME_BYTES - 1u);
    if (aligned == 0u) {
        return;
    }

    const int32_t  gain     = s_vol_dsp_en ? s_bt_gain_q15 : 32768;
    const bool     dsp_on   = audio_dsp_is_enabled();
    const uint32_t dsp_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 48000u;
    const uint8_t *src_ptr  = data;
    size_t         remaining = aligned;
    int32_t        work_buf[256]; /* 128 stereo frames = 1024 B */

    while (remaining > 0u) {
        const bool   need_work = (gain != 32768) || dsp_on;
        const size_t chunk     = (need_work && remaining > sizeof(work_buf)) ? sizeof(work_buf) : remaining;
        const uint8_t *write_ptr = src_ptr;
        if (need_work) {
            const int32_t *in32 = (const int32_t *)src_ptr;
            const size_t   n_smp = chunk / sizeof(int32_t);
            if (gain != 32768) {
                for (size_t i = 0; i < n_smp; i++) {
                    work_buf[i] = (int32_t)(((int64_t)in32[i] * gain) >> 15);
                }
            } else {
                memcpy(work_buf, src_ptr, chunk);
            }
            if (dsp_on) {
                audio_dsp_process_s32(work_buf, (uint32_t)(chunk / RX_SRC_FRAME_BYTES), dsp_rate);
            }
            write_ptr = (const uint8_t *)work_buf;
        }
        const uint32_t free_b = audio_ring_free(&s_ring);
        if (free_b < chunk) {
            s_rx_overruns++;
            const uint32_t writable = free_b & ~(uint32_t)(RX_SRC_FRAME_BYTES - 1u);
            if (writable > 0u) {
                audio_ring_write(&s_ring, write_ptr, writable);
                s_rx_frames += writable / RX_SRC_FRAME_BYTES;
            }
            return;
        }
        audio_ring_write(&s_ring, write_ptr, (uint32_t)chunk);
        s_rx_frames += chunk / RX_SRC_FRAME_BYTES;
        src_ptr   += chunk;
        remaining -= chunk;
    }
}

int32_t audio_backend_a2dp_rx_get_async_trim_ppm(uint32_t cap_rate_hz)
{
    if (!s_a2dp_streaming || !s_prefilled) {
        return 0;
    }
    const uint32_t src_rate = s_a2dp_rate_hz ? s_a2dp_rate_hz : 44100u;
    if (src_rate != cap_rate_hz) {
        return 0;
    }
    return s_asrc_trim_ppm;
}

void audio_backend_a2dp_rx_get_info(a2dp_rx_backend_info_t *out)
{
    if (out == NULL) return;
    out->rx_frames       = s_rx_frames;
    out->cap_frames      = s_cap_frames;
    out->rx_overruns     = s_rx_overruns;
    out->cap_underruns   = s_cap_underruns;
    out->ring_used_bytes = s_ring_mem ? audio_ring_used(&s_ring) : 0u;
    out->a2dp_rate_hz    = s_a2dp_rate_hz;
    out->cap_rate_hz     = s_cap_fmt.sample_rate;
    out->cap_bits        = s_cap_fmt.bit_depth;
    out->asrc_trim_ppm   = s_asrc_trim_ppm;
    out->a2dp_streaming  = s_a2dp_streaming;
    out->cap_active      = s_cap_active;
}
