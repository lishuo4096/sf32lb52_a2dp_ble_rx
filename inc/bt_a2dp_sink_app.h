/*
 * Classic BT A2DP Sink + AVRCP Manager (SF32LB52 / SiFli BTS2)
 * Replicates the exact dual-mode coexistence & switching logic from esp32s31_a2dp_ble_rx.
 */
#ifndef __BT_A2DP_SINK_APP_H__
#define __BT_A2DP_SINK_APP_H__

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"
#include "audio_decoder_pipeline.h"

#ifdef __cplusplus
extern "C" {
#endif

/* AVRCP Passthrough key commands (mirroring ESP_AVRC_PT_CMD_* values) */
#define APP_AVRC_KEY_PLAY      0x44u
#define APP_AVRC_KEY_STOP      0x45u
#define APP_AVRC_KEY_PAUSE     0x46u
#define APP_AVRC_KEY_FORWARD   0x4Bu
#define APP_AVRC_KEY_BACKWARD  0x4Cu
#define APP_AVRC_KEY_VOL_UP    0x41u
#define APP_AVRC_KEY_VOL_DOWN  0x42u
#define APP_AVRC_KEY_MUTE      0x43u

typedef struct {
    bool            initialized;
    bool            discoverable;
    bool            connected;
    bool            streaming;
    bool            auto_reconnect;
    bool            has_last_peer;
    rx_codec_kind_t active_codec;
    uint8_t         peer_bda[6];
    uint8_t         last_peer_bda[6];
    char            peer_name[64];
    uint32_t        sample_rate_hz;
    uint32_t        rx_packets;
    uint64_t        rx_bytes;
    bool            avrc_tg_connected;
    bool            avrc_ct_connected;
    bool            avrc_vol_ntf_registered;
    uint8_t         avrc_vol; /* 0..127 */
    uint32_t        avrc_vol_rx_count;
} bt_a2dp_sink_status_t;

app_err_t bt_a2dp_sink_app_init(void);
app_err_t bt_a2dp_sink_app_set_discoverable(bool enable);
app_err_t bt_a2dp_sink_app_set_scan_mode(bool connectable, bool discoverable);
app_err_t bt_a2dp_sink_app_set_auto_reconnect(bool enable);
app_err_t bt_a2dp_sink_app_reconnect_last(void);
app_err_t bt_a2dp_sink_app_disconnect(void);
app_err_t bt_a2dp_sink_app_set_volume(uint8_t vol_0_127);
app_err_t bt_a2dp_sink_app_send_key(uint8_t pt_cmd);
void      bt_a2dp_sink_app_get_status(bt_a2dp_sink_status_t *out);
void      bt_a2dp_sink_app_clear_bonds(void);

#ifdef __cplusplus
}
#endif

#endif /* __BT_A2DP_SINK_APP_H__ */
