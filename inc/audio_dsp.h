/*
 * SF32LB52 Lightweight Modular Audio DSP Engine
 * Master Bypass = 0 guarantees bit-perfect passthrough.
 */
#ifndef __AUDIO_DSP_H__
#define __AUDIO_DSP_H__

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     master_enable;
    uint32_t active_rate_hz;
    uint32_t avg_us;
    uint32_t max_us;
    uint64_t blocks_processed;
    float    preamp_db;
    float    balance;       /* -1.0 .. +1.0 */
    float    stereo_width;  /* 0.0 .. 2.0 */
    bool     limiter_en;
    float    playback_vol_db;
} audio_dsp_telemetry_t;

app_err_t audio_dsp_init(void);
void      audio_dsp_set_master(bool enable);
bool      audio_dsp_is_enabled(void);
void      audio_dsp_set_preamp_db(float db);
void      audio_dsp_reset_defaults(void);
void      audio_dsp_set_playback_volume_db(float vol_db);
void      audio_dsp_process_s32(int32_t *pcm_lr, uint32_t frames, uint32_t sample_rate_hz);
void      audio_dsp_get_telemetry(audio_dsp_telemetry_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __AUDIO_DSP_H__ */
