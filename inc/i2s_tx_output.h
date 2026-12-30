/*
 * SF32LB52-DEVKIT-NANO I2S Master TX Output Backend (to ADAU1466 ASRC)
 *
 * Pinout on SF32LB52-DEVKIT-NANO J1 2.54 mm header (AF3):
 *   - J1-15 PA24 : I2S1_MCLK (optional)
 *   - J1-12 PA25 : I2S1_SDO  (Serial Audio Data Out -> ADAU1466 SDATA_IN)
 *   - J1-11 PA28 : I2S1_SDI  (unused, pulled down)
 *   - J1-10 PA29 : I2S1_BCK  (Bit Clock -> ADAU1466 BCLK)
 *   - J1-06 PA30 : I2S1_LRCK (Word Select -> ADAU1466 LRCLK)
 *
 * Supports 44.1 / 48 / 88.2 / 96 kHz, 24-bit in 32-bit stereo slots.
 */
#ifndef __I2S_TX_OUTPUT_H__
#define __I2S_TX_OUTPUT_H__

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     initialized;
    bool     running;
    bool     native_96k_enabled;
    bool     test_tone_enabled;
    uint32_t target_rate_hz;
    uint32_t active_rate_hz;
    uint8_t  bit_depth;
    uint8_t  channels;
    uint32_t dma_chunks;
    uint64_t tx_frames;
    uint32_t rate_switches;
    uint32_t write_errors;
    int32_t  apll_trim_ppm;
    uint32_t apll_sdin;
} i2s_tx_status_t;

app_err_t i2s_tx_output_init(void);
void      i2s_tx_output_request_rate(uint32_t sample_rate_hz);
void      i2s_tx_output_set_pll_trim_ppm(int32_t trim_ppm);
void      i2s_tx_output_set_native_96k(bool enable);
void      i2s_tx_output_set_test_tone(bool enable);
void      i2s_tx_output_set_rshift8(bool enable);
bool      i2s_tx_output_get_rshift8(void);
void      i2s_tx_output_run_probe(void);
void      i2s_tx_output_get_status(i2s_tx_status_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __I2S_TX_OUTPUT_H__ */
