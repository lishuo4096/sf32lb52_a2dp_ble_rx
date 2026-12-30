/*
 * BLE Audio (BAP Unicast Server) RX Manager — LC3 & Optional LC3plus HR
 *
 * Dual-mode compatible with Classic BT A2DP Sink on SF32LB52 (BTS2 + ZBT):
 *   - Advertises connectable Extended Advertising WITHOUT BT_LE_AD_NO_BREDR
 *     with ASCS (0x184E), CAS (0x1853), TMAS (0x1855), PACS (0x1850), VCS (0x1844)
 *   - Registers PACS Sink capabilities (Standard LC3 8..48 kHz + optional LC3plus HR)
 *   - Decodes received ISO SDUs via liblc3 (with PLC & dual-CIS CIG timestamp pairing)
 *     and pushes 24-bit S32 PCM into audio_backend_a2dp_rx_push_pcm() -> UAC2 Capture!
 *   - Implements exact dual-mode stream preemption & seamless Classic A2DP handback.
 */
#ifndef __BT_LE_AUDIO_RX_H__
#define __BT_LE_AUDIO_RX_H__

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_AUDIO_LC3PLUS_CID           0x08A9u
#define BLE_AUDIO_LC3PLUS_VID           0x0001u
#define BLE_AUDIO_LC3PLUS_LTV_HR        0xF0u
#define BLE_AUDIO_DUR_CODE_5MS          0x02u

typedef enum {
    BLE_RX_CODEC_NONE = 0,
    BLE_RX_CODEC_LC3,
    BLE_RX_CODEC_LC3PLUS,
} ble_rx_codec_t;

typedef struct {
    bool           initialized;
    bool           adv_enabled;
    bool           adv_active;
    bool           connected;
    bool           streaming;
    uint16_t       conn_handle;
    uint8_t        peer_addr_msb[6];

    ble_rx_codec_t active_codec;
    uint32_t       sample_rate_hz;
    uint32_t       frame_us;
    uint16_t       frame_bytes;
    uint8_t        active_cis_cnt;
    uint8_t        channels;

    uint64_t       rx_sdus;
    uint64_t       dec_frames;
    uint32_t       plc_frames;
    uint32_t       rx_drops;
    uint32_t       dec_errors;
    uint32_t       dec_avg_us;
    uint32_t       dec_max_us;
} ble_audio_rx_status_t;

app_err_t   bt_le_audio_rx_init(void);
app_err_t   bt_le_audio_rx_set_adv(bool enable);
app_err_t   bt_le_audio_rx_disconnect(void);
void        bt_le_audio_rx_clear_bonds(void);
void        bt_le_audio_rx_get_status(ble_audio_rx_status_t *out);
bool        bt_le_audio_rx_is_streaming(void);
const char *bt_le_audio_rx_codec_str(ble_rx_codec_t c);

#ifdef __cplusplus
}
#endif

#endif /* __BT_LE_AUDIO_RX_H__ */
