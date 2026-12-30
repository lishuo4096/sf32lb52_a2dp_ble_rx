/*
 * SF32LB52-DEVKIT-NANO I2S Master TX Output Backend (Bit-Perfect -> ADAU1466 Hardware ASRC)
 *
 * Drives RT-Thread "i2s2" (hardware hwp_i2s1 on J1 header: PA30/PA29/PA25/PA24) in Master TX mode:
 *   - 32-bit DMA slots carrying 24-bit stereo audio (40 stereo frames = 320 B per half-DMA IRQ)
 *   - 44.1 / 48 kHz configured natively via drv_i2s_audio (45.1584 / 49.152 MHz Audio PLL)
 *   - 88.2 / 96 kHz achieved zero-SDK-patch via DEBUG_LOOP.SP_CLK_DIV (8 -> 4)
 *   - Hardware 20-bit Fractional-N Sigma-Delta Audio PLL (AUDCODEC_LP->PLL_CFG3.SDIN)
 *     fine clock pulling (0.116 ppm/LSB, 0% CPU, 100% bit-perfect PCM) to track BT source rate
 */

#include "i2s_tx_output.h"
#include "audio_backend.h"
#include "audio_backend_a2dp_rx.h"

#include <math.h>
#include <string.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/audio.h>
#include "bf0_hal.h"
#include "drv_i2s_audio.h"

#define DBG_TAG "i2s_tx"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define I2S_HALF_DMA_BYTES   (AUDIO_DATA_SIZE / 2u) /* 320 B = 40 stereo 32-bit frames */
#define I2S_TX_THREAD_STACK  2048u
#define I2S_TX_THREAD_PRIO   10u

#define EVT_I2S_TX_HALF_DONE (1u << 0)
#define EVT_I2S_RECONFIG     (1u << 1)

static rt_device_t      s_i2s_dev     = RT_NULL;
static rt_event_t       s_i2s_evt     = RT_NULL;
static rt_thread_t      s_i2s_thr     = RT_NULL;

static uint8_t          s_tx_chunk[I2S_HALF_DMA_BYTES] __attribute__((aligned(4)));
static i2s_tx_status_t  s_st = {
    .native_96k_enabled = true,
    .target_rate_hz     = APP_I2S_DEFAULT_RATE,
    .active_rate_hz     = APP_I2S_DEFAULT_RATE,
    .bit_depth          = APP_I2S_BIT_DEPTH,
    .channels           = APP_I2S_CHANNELS,
};

static double           s_tone_phase     = 0.0;
static volatile bool    s_rshift8        = true; /* SF32LB52 DW=24 uses fifo_data[23:0] (verified via probe) */
static volatile bool    s_probe_active   = false;
static volatile uint32_t s_probe_word_l  = 0u;
static volatile uint32_t s_probe_word_r  = 0u;

/* Hardware 20-bit Fractional-N Sigma-Delta Audio PLL constants (from bf0_hal_audcodec.c):
 *   f_pll = ((FCW + 3) + SDIN / 2^20) * 6 MHz
 *   48k/96k family (49.152 MHz):  FCW=5, SDIN_base=201327 -> 8.589935 LSB/ppm (0.1164 ppm/LSB)
 *   44.1k/88.2k    (45.1584 MHz): FCW=4, SDIN_base=551970 -> 7.891976 LSB/ppm (0.1267 ppm/LSB) */
#define APLL_48K_FCW            5u
#define APLL_48K_SDIN_BASE      201327
#define APLL_48K_LSB_PER_PPM_Q10 8796   /* round(8.589935 * 1024) */

#define APLL_44K_FCW            4u
#define APLL_44K_SDIN_BASE      551970
#define APLL_44K_LSB_PER_PPM_Q10 8081   /* round(7.891976 * 1024) */

#define APLL_TRIM_MAX_PPM       1000

static void apply_apll_sdin_trim(uint32_t rate_hz, int32_t trim_ppm)
{
    if (trim_ppm > APLL_TRIM_MAX_PPM) trim_ppm = APLL_TRIM_MAX_PPM;
    if (trim_ppm < -APLL_TRIM_MAX_PPM) trim_ppm = -APLL_TRIM_MAX_PPM;

    const bool is_44k = (rate_hz == 44100u || rate_hz == 88200u);
    const int32_t base_sdin = is_44k ? APLL_44K_SDIN_BASE : APLL_48K_SDIN_BASE;
    const int32_t scale_q10 = is_44k ? APLL_44K_LSB_PER_PPM_Q10 : APLL_48K_LSB_PER_PPM_Q10;
    const uint32_t fcw      = is_44k ? APLL_44K_FCW : APLL_48K_FCW;

    int32_t new_sdin = base_sdin + (int32_t)(((int64_t)trim_ppm * (int64_t)scale_q10) >> 10);
    if (new_sdin < 1024) new_sdin = 1024;
    if (new_sdin > 1047551) new_sdin = 1047551;

    if ((uint32_t)new_sdin == s_st.apll_sdin && trim_ppm == s_st.apll_trim_ppm) {
        return;
    }

    /* Glitch-free live SDM update (preserve FCW & SDM enable bits; strobe SDM_UPDATE without RSTB) */
    uint32_t cfg3 = hwp_audcodec->PLL_CFG3;
    cfg3 &= ~(AUDCODEC_PLL_CFG3_SDIN_Msk |
              AUDCODEC_PLL_CFG3_FCW_Msk |
              AUDCODEC_PLL_CFG3_SDM_UPDATE_Msk |
              AUDCODEC_PLL_CFG3_SDMIN_BYPASS_Msk);
    cfg3 |= (((uint32_t)new_sdin << AUDCODEC_PLL_CFG3_SDIN_Pos) & AUDCODEC_PLL_CFG3_SDIN_Msk) |
            ((fcw << AUDCODEC_PLL_CFG3_FCW_Pos) & AUDCODEC_PLL_CFG3_FCW_Msk) |
            AUDCODEC_PLL_CFG3_EN_SDM;
    hwp_audcodec->PLL_CFG3 = cfg3;
    hwp_audcodec->PLL_CFG3 = cfg3 | AUDCODEC_PLL_CFG3_SDM_UPDATE;

    s_st.apll_trim_ppm = trim_ppm;
    s_st.apll_sdin     = (uint32_t)new_sdin;
}

static rt_err_t i2s_tx_complete_cb(rt_device_t dev, void *buffer)
{
    (void)dev;
    (void)buffer;
    if (s_i2s_evt != RT_NULL) {
        rt_event_send(s_i2s_evt, EVT_I2S_TX_HALF_DONE);
    }
    return RT_EOK;
}

static uint32_t normalize_i2s_rate(uint32_t req_hz, bool native_96k)
{
    if (req_hz >= 92000u) return native_96k ? 96000u : 48000u;
    if (req_hz >= 80000u) return native_96k ? 88200u : 44100u;
    if (req_hz >= 46000u) return 48000u;
    if (req_hz >= 40000u) return 44100u;
    return 48000u;
}

static void apply_hires_2x_clock_divider(uint32_t target_hz)
{
    /* drv_i2s_audio locks exact 45.1584 MHz (44.1k) or 49.152 MHz (48k) audio PLL
     * with SP_CLK_DIV=8 -> i2s_gclk = 5.6448 / 6.144 MHz, LRCK_DIV=64/64, BCLK_DIV=2,
     * TX_PCM_SAMPLE_CLK=128.
     * Changing SP_CLK_DIV from 8 to 4 (same divider used by SDK's I2S_USE_DOUBLE_MCLK)
     * doubles i2s_gclk to 11.2896 / 12.288 MHz -> exact 88.200 / 96.000 kHz LRCK and
     * 5.6448 / 6.144 MHz BCLK (64*Fs, 50% duty cycle) with zero change to BCLK/LRCK ratios! */
    const uint32_t sp_div = (target_hz == 88200u || target_hz == 96000u) ? 4u : 8u;
    hwp_i2s1->DEBUG_LOOP &= (~I2S_DEBUG_LOOP_SP_CLK_DIV);
    hwp_i2s1->DEBUG_LOOP |= (sp_div << I2S_DEBUG_LOOP_SP_CLK_DIV_Pos);
    hwp_i2s1->DEBUG_LOOP |= ((sp_div << I2S_DEBUG_LOOP_SP_CLK_DIV_Pos) |
                             I2S_DEBUG_LOOP_SP_CLK_DIV_UPDATE);
}

static void i2s_configure_and_start(uint32_t rate_hz)
{
    if (s_i2s_dev == RT_NULL) {
        return;
    }

    int stream_i2s = AUDIO_STREAM_REPLAY;
    if (s_st.running) {
        rt_device_control(s_i2s_dev, AUDIO_CTL_STOP, &stream_i2s);
        s_st.running = false;
    }

    const uint32_t base_pll_hz = (rate_hz == 88200u) ? 44100u :
                                 ((rate_hz == 96000u) ? 48000u : rate_hz);

    struct rt_audio_caps caps;
    memset(&caps, 0, sizeof(caps));
    caps.main_type               = AUDIO_TYPE_INPUT; /* For SF32LB52 i2s2, INPUT configures RX+TX */
    caps.sub_type                = AUDIO_DSP_PARAM;
    caps.udata.config.channels   = APP_I2S_CHANNELS;
    /* CRITICAL (SF32LB52x.svd): TX_PCM_FORMAT.DW is a 5-bit field (0..31, valid 8..24).
     * Passing 32 overflows (32 & 0x1F) == 0 in bf0_hal_i2s.c, silencing I2S1_SDO!
     * Use 24 here: stereo 24-bit reads 2 x 32-bit DMA words per L/R stereo frame. */
    caps.udata.config.samplefmt  = 24u;
    caps.udata.config.samplerate = base_pll_hz;
    rt_device_control(s_i2s_dev, AUDIO_CTL_CONFIGURE, &caps);

    /* DMA interface (0: DMA, 1: AUDPRC) */
    rt_device_control(s_i2s_dev, AUDIO_CTL_SETOUTPUT, (void *)I2S_TRANS_INTF_DMA);

    /* Master mode (0: master, 1: slave) */
    memset(&caps, 0, sizeof(caps));
    caps.main_type   = AUDIO_TYPE_INPUT;
    caps.sub_type    = AUDIO_DSP_MODE;
    caps.udata.value = I2S_WORK_MASTER;
    rt_device_control(s_i2s_dev, AUDIO_CTL_CONFIGURE, &caps);

    /* 0 dB hardware TX gain */
    memset(&caps, 0, sizeof(caps));
    caps.main_type   = AUDIO_TYPE_OUTPUT;
    caps.sub_type    = AUDIO_DSP_VOL;
    caps.udata.value = I2S_VOL_P_0DB;
    rt_device_control(s_i2s_dev, AUDIO_CTL_CONFIGURE, &caps);

    rt_device_set_tx_complete(s_i2s_dev, i2s_tx_complete_cb);

    stream_i2s = AUDIO_STREAM_REPLAY;
    rt_device_control(s_i2s_dev, AUDIO_CTL_START, &stream_i2s);

    /* Zero-SDK-patch fix: drv_i2s_audio.c hardcodes tx_cfg.pcm_dw=16 and never updates
     * AUDIO_TX_FORMAT.PCM_DATA_WIDTH. Explicitly latch DW=24 (stereo) & PCM_DATA_WIDTH=24
     * while TX_EN is briefly gated so hardware serializes full 24-bit frames cleanly. */
    hwp_i2s1->AUDIO_TX_FUNC_EN &= ~I2S_AUDIO_TX_FUNC_EN_TX_EN;
    hwp_i2s1->TX_PCM_FORMAT     = (24u << I2S_TX_PCM_FORMAT_DW_Pos); /* TRACK_FLAG=0 stereo */
    hwp_i2s1->AUDIO_TX_FORMAT   = (24u << I2S_AUDIO_TX_FORMAT_PCM_DATA_WIDTH_Pos);
    hwp_i2s1->AUDIO_TX_FUNC_EN |= I2S_AUDIO_TX_FUNC_EN_TX_EN;

    /* Apply 2x divider for native 88.2 / 96 kHz after PLL start and reset APLL trim to 0 ppm */
    apply_hires_2x_clock_divider(rate_hz);
    s_st.apll_sdin     = 0u;
    s_st.apll_trim_ppm = 0;
    apply_apll_sdin_trim(rate_hz, 0);

    s_st.active_rate_hz = rate_hz;
    s_st.running        = true;
    s_st.rate_switches++;

    const audio_format_t fmt = {
        .sample_rate   = rate_hz,
        .bit_depth     = 32u,
        .channels      = APP_I2S_CHANNELS,
        .subslot_bytes = 4u,
    };
    (void)audio_backend_set_cap_format(&fmt);
    audio_backend_set_cap_active(true);

    LOG_I("I2S Master TX started: %lu Hz (PLL base %lu Hz), 32-bit slot / 24-bit stereo",
          (unsigned long)rate_hz, (unsigned long)base_pll_hz);
}

static void fill_test_tone_s32(int32_t *dst_lr, uint32_t frames, uint32_t sr_hz)
{
    const double step = 2.0 * 3.14159265358979323846 * 440.0 / (double)(sr_hz ? sr_hz : 48000u);
    /* -6 dBFS 24-bit left-aligned in 32-bit slot */
    const double amp  = 0.5 * 2147483647.0;
    for (uint32_t i = 0; i < frames; i++) {
        int32_t s = (int32_t)(sin(s_tone_phase) * amp) & (int32_t)0xFFFFFF00u;
        dst_lr[2u * i]      = s;
        dst_lr[2u * i + 1u] = s;
        s_tone_phase += step;
        if (s_tone_phase >= 6.28318530717958647692) {
            s_tone_phase -= 6.28318530717958647692;
        }
    }
}

static void i2s_tx_thread_entry(void *arg)
{
    (void)arg;
    rt_uint32_t recved = 0;

    i2s_configure_and_start(normalize_i2s_rate(s_st.target_rate_hz, s_st.native_96k_enabled));

    while (1) {
        if (rt_event_recv(s_i2s_evt, EVT_I2S_TX_HALF_DONE | EVT_I2S_RECONFIG,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          rt_tick_from_millisecond(50), &recved) != RT_EOK) {
            continue;
        }

        if (recved & EVT_I2S_RECONFIG) {
            const uint32_t want = normalize_i2s_rate(s_st.target_rate_hz, s_st.native_96k_enabled);
            if (want != s_st.active_rate_hz) {
                i2s_configure_and_start(want);
            }
        }

        if ((recved & EVT_I2S_TX_HALF_DONE) && s_st.running) {
            const uint32_t frames = I2S_HALF_DMA_BYTES / (APP_I2S_CHANNELS * 4u);
            if (s_probe_active) {
                uint32_t *w = (uint32_t *)s_tx_chunk;
                const uint32_t wl = s_probe_word_l;
                const uint32_t wr_val = s_probe_word_r;
                for (uint32_t i = 0; i < frames; i++) {
                    w[2u * i]      = wl;
                    w[2u * i + 1u] = wr_val;
                }
            } else {
                if (s_st.test_tone_enabled) {
                    fill_test_tone_s32((int32_t *)s_tx_chunk, frames, s_st.active_rate_hz);
                } else {
                    const audio_format_t fmt = {
                        .sample_rate   = s_st.active_rate_hz,
                        .bit_depth     = 32u,
                        .channels      = APP_I2S_CHANNELS,
                        .subslot_bytes = 4u,
                    };
                    size_t got = audio_backend_cap_produce_pcm(s_tx_chunk, I2S_HALF_DMA_BYTES, &fmt);
                    if (got < I2S_HALF_DMA_BYTES) {
                        memset(s_tx_chunk + got, 0, I2S_HALF_DMA_BYTES - got);
                    }
                }
                if (s_rshift8) {
                    int32_t *pcm = (int32_t *)s_tx_chunk;
                    const uint32_t n_words = frames * APP_I2S_CHANNELS;
                    for (uint32_t i = 0; i < n_words; i++) {
                        pcm[i] = (pcm[i] >> 8);
                    }
                }
            }

            rt_size_t wr = rt_device_write(s_i2s_dev, 0, s_tx_chunk, I2S_HALF_DMA_BYTES);
            if (wr != I2S_HALF_DMA_BYTES) {
                s_st.write_errors++;
            } else {
                s_st.dma_chunks++;
                s_st.tx_frames += frames;
            }
        }
    }
}

app_err_t i2s_tx_output_init(void)
{
    if (s_st.initialized) {
        return APP_OK;
    }

    /* SF32LB52-DEVKIT-NANO I2S1 pinmux on J1 2.54 mm header (AF3):
     *   J1-06 PA30 = I2S1_LRCK
     *   J1-10 PA29 = I2S1_BCK
     *   J1-11 PA28 = I2S1_SDI  (unused, pulled down)
     *   J1-12 PA25 = I2S1_SDO
     *   J1-15 PA24 = I2S1_MCLK (optional) */
    HAL_PIN_Set(PAD_PA30, I2S1_LRCK, PIN_NOPULL,   1);
    HAL_PIN_Set(PAD_PA29, I2S1_BCK,  PIN_NOPULL,   1);
    HAL_PIN_Set(PAD_PA28, I2S1_SDI,  PIN_PULLDOWN, 1);
    HAL_PIN_Set(PAD_PA25, I2S1_SDO,  PIN_NOPULL,   1);
    HAL_PIN_Set(PAD_PA24, I2S1_MCLK, PIN_NOPULL,   1);

    s_i2s_dev = rt_device_find(APP_I2S_DEVICE_NAME);
    if (s_i2s_dev == RT_NULL) {
        LOG_E("I2S device '%s' not found (check CONFIG_BSP_ENABLE_I2S_CODEC)", APP_I2S_DEVICE_NAME);
        return APP_ERR_NOT_FOUND;
    }

    if (rt_device_open(s_i2s_dev, RT_DEVICE_FLAG_RDWR) != RT_EOK) {
        LOG_E("Failed to open I2S device '%s'", APP_I2S_DEVICE_NAME);
        return APP_FAIL;
    }

    s_i2s_evt = rt_event_create("i2s_tx_ev", RT_IPC_FLAG_FIFO);
    if (s_i2s_evt == RT_NULL) {
        return APP_ERR_NO_MEM;
    }

    s_i2s_thr = rt_thread_create("i2s_tx", i2s_tx_thread_entry, RT_NULL,
                                 I2S_TX_THREAD_STACK, I2S_TX_THREAD_PRIO, 10);
    if (s_i2s_thr == RT_NULL) {
        return APP_FAIL;
    }

    s_st.initialized = true;
    rt_thread_startup(s_i2s_thr);

    LOG_I("I2S Master TX initialized on J1 header: PA24(MCLK)/PA25(SDO)/PA29(BCK)/PA30(LRCK)");
    return APP_OK;
}

void i2s_tx_output_request_rate(uint32_t sample_rate_hz)
{
    if (sample_rate_hz < 8000u || sample_rate_hz > 96000u) {
        return;
    }
    s_st.target_rate_hz = sample_rate_hz;
    if (s_i2s_evt != RT_NULL) {
        rt_event_send(s_i2s_evt, EVT_I2S_RECONFIG);
    }
}

void i2s_tx_output_set_pll_trim_ppm(int32_t trim_ppm)
{
    if (!s_st.running) {
        return;
    }
    apply_apll_sdin_trim(s_st.active_rate_hz, trim_ppm);
}

void i2s_tx_output_set_native_96k(bool enable)
{
    s_st.native_96k_enabled = enable;
    if (s_i2s_evt != RT_NULL) {
        rt_event_send(s_i2s_evt, EVT_I2S_RECONFIG);
    }
}

void i2s_tx_output_set_test_tone(bool enable)
{
    s_st.test_tone_enabled = enable;
    s_tone_phase = 0.0;
}

void i2s_tx_output_set_rshift8(bool enable)
{
    s_rshift8 = enable;
}

bool i2s_tx_output_get_rshift8(void)
{
    return s_rshift8;
}

void i2s_tx_output_run_probe(void)
{
    rt_kprintf("\r\n=== I2S1 Hardware Register Dump ===\r\n");
    rt_kprintf("  TX_PCM_FORMAT     = 0x%08lx (DW=%lu, TRACK=%lu)\r\n",
               (unsigned long)hwp_i2s1->TX_PCM_FORMAT,
               (unsigned long)(hwp_i2s1->TX_PCM_FORMAT & I2S_TX_PCM_FORMAT_DW_Msk),
               (unsigned long)((hwp_i2s1->TX_PCM_FORMAT & I2S_TX_PCM_FORMAT_TRACK_FLAG_Msk) >> I2S_TX_PCM_FORMAT_TRACK_FLAG_Pos));
    rt_kprintf("  AUDIO_TX_FORMAT   = 0x%08lx (PCM_DATA_WIDTH=%lu)\r\n",
               (unsigned long)hwp_i2s1->AUDIO_TX_FORMAT,
               (unsigned long)(hwp_i2s1->AUDIO_TX_FORMAT & I2S_AUDIO_TX_FORMAT_PCM_DATA_WIDTH_Msk));
    rt_kprintf("  AUDIO_SERIAL_TIM  = 0x%08lx | TX_FUNC_EN=0x%08lx | TX_PAUSE=0x%08lx\r\n",
               (unsigned long)hwp_i2s1->AUDIO_SERIAL_TIMING,
               (unsigned long)hwp_i2s1->AUDIO_TX_FUNC_EN,
               (unsigned long)hwp_i2s1->AUDIO_TX_PAUSE);
    rt_kprintf("  TX_VOL_CTRL       = 0x%08lx | DMA_MASK=0x%08lx | FIFO_STATUS=0x%08lx\r\n",
               (unsigned long)hwp_i2s1->TX_VOL_CTRL,
               (unsigned long)hwp_i2s1->DMA_MASK,
               (unsigned long)hwp_i2s1->FIFO_STATUS);
    rt_kprintf("  DEBUG_LOOP        = 0x%08lx | rshift8=%u\r\n",
               (unsigned long)hwp_i2s1->DEBUG_LOOP, (unsigned)s_rshift8);

    /* Internal TX->RX digital loopback (DA2AD_LOOP_BACK) to verify 24-bit alignment on silicon:
     * RX captures top 16 bits of each I2S channel as {R[15:0], L[15:0]} in 32-bit word. */
    const uint32_t saved_dbg = hwp_i2s1->DEBUG_LOOP;
    hwp_i2s1->AUDIO_RX_FUNC_EN &= ~I2S_AUDIO_RX_FUNC_EN_RX_EN;
    hwp_i2s1->DMA_MASK |= I2S_DMA_MASK_RX_DMA_MASK;
    hwp_i2s1->AUDIO_RX_SERIAL_TIMING = (1u << I2S_AUDIO_RX_SERIAL_TIMING_SLAVE_EN_Pos); /* I2S slave */
    hwp_i2s1->AUDIO_RX_PCM_DW = (16u << I2S_AUDIO_RX_PCM_DW_PCM_DATA_WIDTH_Pos);
    hwp_i2s1->RECORD_FORMAT   = (1u << I2S_RECORD_FORMAT_DW_Pos); /* 16-bit stereo */
    hwp_i2s1->RX_CH_SEL       = 0u;
    hwp_i2s1->AUDIO_RX_PAUSE  = 0u;
    hwp_i2s1->DEBUG_LOOP      = saved_dbg | I2S_DEBUG_LOOP_DA2AD_LOOP_BACK;
    hwp_i2s1->AUDIO_RX_FUNC_EN = I2S_AUDIO_RX_FUNC_EN_RX_EN;

    /* Test A: LSB-aligned 24-bit (valid in [23:0], upper byte 0x00) */
    s_probe_word_l = 0x007A5B3Cu;
    s_probe_word_r = 0x00123456u;
    s_probe_active = true;
    rt_thread_mdelay(15);
    for (int i = 0; i < 64 && !(hwp_i2s1->FIFO_STATUS & I2S_FIFO_RX_EMPTY); i++) {
        (void)hwp_i2s1->RX_DMA_ENTRY;
    }
    rt_thread_mdelay(5);
    uint32_t rx_a[4] = {0};
    for (int i = 0; i < 4; i++) {
        for (int t = 0; t < 1000 && (hwp_i2s1->FIFO_STATUS & I2S_FIFO_RX_EMPTY); t++) {}
        rx_a[i] = hwp_i2s1->RX_DMA_ENTRY;
    }

    /* Test B: MSB-aligned 24-bit (valid in [31:8], lower byte 0x00) */
    s_probe_word_l = 0x7A5B3C00u;
    s_probe_word_r = 0x12345600u;
    rt_thread_mdelay(15);
    for (int i = 0; i < 64 && !(hwp_i2s1->FIFO_STATUS & I2S_FIFO_RX_EMPTY); i++) {
        (void)hwp_i2s1->RX_DMA_ENTRY;
    }
    rt_thread_mdelay(5);
    uint32_t rx_b[4] = {0};
    for (int i = 0; i < 4; i++) {
        for (int t = 0; t < 1000 && (hwp_i2s1->FIFO_STATUS & I2S_FIFO_RX_EMPTY); t++) {}
        rx_b[i] = hwp_i2s1->RX_DMA_ENTRY;
    }

    s_probe_active = false;
    hwp_i2s1->AUDIO_RX_FUNC_EN &= ~I2S_AUDIO_RX_FUNC_EN_RX_EN;
    hwp_i2s1->DEBUG_LOOP = saved_dbg;

    rt_kprintf("  Loopback A (TX L=0x007A5B3C R=0x00123456) -> RX: %08lx %08lx %08lx %08lx\r\n",
               (unsigned long)rx_a[0], (unsigned long)rx_a[1], (unsigned long)rx_a[2], (unsigned long)rx_a[3]);
    rt_kprintf("  Loopback B (TX L=0x7A5B3C00 R=0x12345600) -> RX: %08lx %08lx %08lx %08lx\r\n\r\n",
               (unsigned long)rx_b[0], (unsigned long)rx_b[1], (unsigned long)rx_b[2], (unsigned long)rx_b[3]);
}

void i2s_tx_output_get_status(i2s_tx_status_t *out)
{
    if (out != NULL) {
        *out = s_st;
    }
}
