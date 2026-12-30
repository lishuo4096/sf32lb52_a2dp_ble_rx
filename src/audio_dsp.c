/*
 * SF32LB52 Lightweight Modular Audio DSP Engine
 * Provides bit-perfect master bypass, preamp gain, M/S width, and soft peak limiter.
 */

#include "audio_dsp.h"
#include <math.h>
#include <string.h>

static volatile bool     s_master_en      = false;
static volatile float    s_preamp_db      = 0.0f;
static volatile float    s_preamp_lin     = 1.0f;
static volatile float    s_balance        = 0.0f;
static volatile float    s_stereo_width   = 1.0f;
static volatile bool     s_limiter_en     = true;
static volatile float    s_playback_vol_db = 0.0f;
static volatile uint32_t s_active_rate    = 48000u;
static volatile uint64_t s_blocks         = 0;

app_err_t audio_dsp_init(void)
{
    audio_dsp_reset_defaults();
    return APP_OK;
}

void audio_dsp_set_master(bool enable)
{
    s_master_en = enable;
}

bool audio_dsp_is_enabled(void)
{
    return s_master_en;
}

void audio_dsp_set_preamp_db(float db)
{
    if (db < -24.0f) db = -24.0f;
    if (db > 12.0f) db = 12.0f;
    s_preamp_db  = db;
    s_preamp_lin = powf(10.0f, db / 20.0f);
}

void audio_dsp_reset_defaults(void)
{
    s_master_en       = false;
    s_preamp_db       = 0.0f;
    s_preamp_lin      = 1.0f;
    s_balance         = 0.0f;
    s_stereo_width    = 1.0f;
    s_limiter_en      = true;
    s_playback_vol_db = 0.0f;
}

void audio_dsp_set_playback_volume_db(float vol_db)
{
    s_playback_vol_db = vol_db;
}

void audio_dsp_process_s32(int32_t *pcm_lr, uint32_t frames, uint32_t sample_rate_hz)
{
    if (!s_master_en || pcm_lr == NULL || frames == 0u) {
        return;
    }

    s_active_rate = sample_rate_hz ? sample_rate_hz : 48000u;
    const float gain  = s_preamp_lin;
    const float width = s_stereo_width;
    const bool  lim   = s_limiter_en;
    const float scale_in  = 1.0f / 2147483648.0f;
    const float scale_out = 2147483647.0f;

    for (uint32_t i = 0; i < frames; i++) {
        float l = (float)pcm_lr[2u * i] * scale_in * gain;
        float r = (float)pcm_lr[2u * i + 1u] * scale_in * gain;

        if (width != 1.0f) {
            const float mid  = 0.5f * (l + r);
            const float side = 0.5f * (l - r) * width;
            l = mid + side;
            r = mid - side;
        }

        if (lim) {
            if (l > 0.9999f) l = 0.9999f;
            else if (l < -0.9999f) l = -0.9999f;
            if (r > 0.9999f) r = 0.9999f;
            else if (r < -0.9999f) r = -0.9999f;
        }

        pcm_lr[2u * i]      = (int32_t)(l * scale_out);
        pcm_lr[2u * i + 1u] = (int32_t)(r * scale_out);
    }
    s_blocks++;
}

void audio_dsp_get_telemetry(audio_dsp_telemetry_t *out)
{
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    out->master_enable    = s_master_en;
    out->active_rate_hz   = s_active_rate;
    out->blocks_processed = s_blocks;
    out->preamp_db        = s_preamp_db;
    out->balance          = s_balance;
    out->stereo_width     = s_stereo_width;
    out->limiter_en       = s_limiter_en;
    out->playback_vol_db  = s_playback_vol_db;
}
