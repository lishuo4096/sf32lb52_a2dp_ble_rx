/*
 * Real-Time Multi-Codec Classic A2DP Sink Decoder Pipeline (SF32LB52 / RT-Thread)
 *
 * Native SiFli BTS2 A2DP Sink negotiates SBC and AAC-LC (FAAD2).
 * Vendor codec slots (LDAC / LHDC-V5 / aptX / aptX-HD / aptX-LL) are preserved in
 * the codec enum & dispatch pipeline for parity with esp32s31_a2dp_ble_rx.
 */
#ifndef __AUDIO_DECODER_PIPELINE_H__
#define __AUDIO_DECODER_PIPELINE_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RX_CODEC_SBC = 0,
    RX_CODEC_AAC,
    RX_CODEC_LDAC,
    RX_CODEC_LHDCV5,
    RX_CODEC_APTX_HD,
    RX_CODEC_APTX,
    RX_CODEC_APTX_LL,
} rx_codec_kind_t;

typedef struct {
    rx_codec_kind_t active_codec;
    uint32_t        sample_rate_hz;
    uint8_t         channels;
    uint8_t         bit_depth;
    uint32_t        dec_frames;
    uint32_t        dec_errors;
    uint32_t        pkt_drops;
    uint32_t        dec_avg_us;
    uint32_t        dec_max_us;
    uint32_t        frame_budget_us;
} rx_dec_stats_t;

const char *rx_codec_kind_str(rx_codec_kind_t codec);

app_err_t audio_decoder_pipeline_init(void);
app_err_t audio_decoder_pipeline_configure(rx_codec_kind_t codec, uint32_t sample_rate_hz,
                                           uint8_t channels, uint8_t bit_depth);
void      audio_decoder_pipeline_reset(void);
void      audio_decoder_pipeline_enqueue_raw(const uint8_t *data, uint16_t len);
void      audio_decoder_pipeline_get_stats(rx_dec_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* __AUDIO_DECODER_PIPELINE_H__ */
