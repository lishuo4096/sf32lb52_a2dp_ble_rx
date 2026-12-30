/*
 * SF32LB52 BTS2 A2DP Multi-Vendor Hi-Res Codec Extension
 * Supports 5 Non-A2DP (0xFF) Sink SEPs alongside native SBC + AAC-LC:
 *   - SEID 5: Sony LDAC (VID 0x0000012D, CID 0x00AA) 44.1/48/88.2/96 kHz
 *   - SEID 6: Savitech LHDC-V5 (VID 0x0000053A, CID 0x4C35) 44.1/48/96 kHz 16/24-bit
 *   - SEID 7: Qualcomm aptX-HD (VID 0x000000D7, CID 0x0024) 44.1/48 kHz 24-bit
 *   - SEID 8: Qualcomm aptX (VID 0x0000004F, CID 0x0001) 44.1/48 kHz (NO RTP header)
 *   - SEID 9: Qualcomm aptX-LL (VID 0x0000000A, CID 0x0002) 44.1/48 kHz (NO RTP header)
 */
#ifndef __BT_A2DP_VENDOR_EXT_H__
#define __BT_A2DP_VENDOR_EXT_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_VENDOR_SEID_BASE     5u
#define BT_VENDOR_SEID_COUNT    5u

#define BT_VENDOR_SEID_LDAC     5u
#define BT_VENDOR_SEID_LHDCV5   6u
#define BT_VENDOR_SEID_APTX_HD  7u
#define BT_VENDOR_SEID_APTX     8u
#define BT_VENDOR_SEID_APTX_LL  9u

typedef enum {
    BT_VENDOR_NONE = 0,
    BT_VENDOR_LDAC,
    BT_VENDOR_LHDCV5,
    BT_VENDOR_APTX_HD,
    BT_VENDOR_APTX,
    BT_VENDOR_APTX_LL,
} bt_a2dp_vendor_id_t;

typedef struct {
    bool                valid;
    bt_a2dp_vendor_id_t vendor_id;
    uint8_t             acp_seid;
    uint8_t             shdl;
    uint8_t             channels;
    uint8_t             bit_depth;
    uint32_t            sample_rate_hz;
    bool                no_rtp;
    uint8_t             raw_codec_ie[24];
    uint8_t             raw_codec_ie_len;
} bt_a2dp_vendor_cfg_t;

void                bt_a2dp_vendor_reset_all(void);
bool                bt_a2dp_vendor_is_vendor_seid(uint8_t acp_seid);
bool                bt_a2dp_vendor_seid_in_use(uint8_t acp_seid);
void                bt_a2dp_vendor_set_seid_in_use(uint8_t acp_seid, bool in_use);

/**
 * @brief Build full AVDTP Service Capabilities TLV (Media Transport + Media Codec 0xFF)
 *        for GET_CAPABILITIES / GET_ALL_CAPABILITIES response.
 * @return Total byte length written to out_buf, or 0 if acp_seid is not a vendor SEID.
 */
uint16_t            bt_a2dp_vendor_build_get_cap_rsp(uint8_t acp_seid, uint8_t *out_buf, uint16_t max_len);

/**
 * @brief Parse AVDTP SET_CONFIGURATION serv_cap_data for a vendor SEID.
 * @return true if valid and accepted (active config updated), false to reject.
 */
bool                bt_a2dp_vendor_parse_set_cfg(uint8_t acp_seid, uint8_t shdl,
                                                 const uint8_t *serv_cap_data, uint16_t serv_cap_len);

bool                bt_a2dp_vendor_is_shdl_vendor(uint8_t shdl);
void                bt_a2dp_vendor_clear_shdl(uint8_t shdl);
bool                bt_a2dp_vendor_get_negotiated_cfg(bt_a2dp_vendor_cfg_t *out_cfg);
const char         *bt_a2dp_vendor_name(bt_a2dp_vendor_id_t vid);

#ifdef __cplusplus
}
#endif

#endif /* __BT_A2DP_VENDOR_EXT_H__ */
