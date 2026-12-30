/*
 * SF32LB52 BTS2 A2DP Multi-Vendor Hi-Res Codec Extension
 * Builds AVDTP Service Capability TLVs and parses SET_CONFIGURATION for:
 *   LDAC, LHDC-V5, aptX-HD, aptX, aptX-LL
 */

#include "bt_a2dp_vendor_ext.h"
#include <string.h>
#include <rtthread.h>

#define DBG_TAG "a2dp_vnd"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define AVDT_SC_MEDIA_TRS    0x01u
#define AVDT_SC_MEDIA_CODEC  0x07u
#define AVDT_MEDIA_AUDIO     0x00u
#define AVDT_CODEC_NON_A2DP  0xFFu

/* Raw Media Codec IE payloads (starting at [media_type<<4, codec_type=0xFF, VID(4), CID(2), ...]) */
static const uint8_t s_ie_ldac[] = {
    AVDT_MEDIA_AUDIO, AVDT_CODEC_NON_A2DP,
    0x2Du, 0x01u, 0x00u, 0x00u, /* Sony VID 0x0000012D */
    0xAAu, 0x00u,               /* LDAC CID 0x00AA */
    0x3Cu,                      /* 44.1 | 48 | 88.2 | 96 kHz (0x20|0x10|0x08|0x04) */
    0x07u,                      /* Mono | Dual | Stereo (0x04|0x02|0x01) */
};

static const uint8_t s_ie_lhdcv5[] = {
    AVDT_MEDIA_AUDIO, AVDT_CODEC_NON_A2DP,
    0x3Au, 0x05u, 0x00u, 0x00u, /* Savitech VID 0x0000053A */
    0x35u, 0x4Cu,               /* LHDC-V5 CID 0x4C35 */
    0x34u,                      /* 44.1 | 48 | 96 kHz (0x20|0x10|0x04) */
    0x06u,                      /* 16-bit | 24-bit (0x04|0x02), max_br=1000k (0x00), min_br=64k */
    0x11u,                      /* frame=5ms (0x10) | ver=1 (0x01) */
    0x40u,                      /* LL feature bit */
    0x00u,                      /* reserved */
};

static const uint8_t s_ie_aptx_hd[] = {
    AVDT_MEDIA_AUDIO, AVDT_CODEC_NON_A2DP,
    0xD7u, 0x00u, 0x00u, 0x00u, /* Qualcomm VID 0x000000D7 */
    0x24u, 0x00u,               /* aptX-HD CID 0x0024 */
    0x32u,                      /* 44.1 | 48 kHz (0x30) | Stereo (0x02) */
    0x00u, 0x00u, 0x00u, 0x00u, /* 4 reserved bytes */
};

static const uint8_t s_ie_aptx[] = {
    AVDT_MEDIA_AUDIO, AVDT_CODEC_NON_A2DP,
    0x4Fu, 0x00u, 0x00u, 0x00u, /* CSR/Qualcomm VID 0x0000004F */
    0x01u, 0x00u,               /* aptX CID 0x0001 */
    0x32u,                      /* 44.1 | 48 kHz (0x30) | Stereo (0x02) */
};

static const uint8_t s_ie_aptx_ll[] = {
    AVDT_MEDIA_AUDIO, AVDT_CODEC_NON_A2DP,
    0x0Au, 0x00u, 0x00u, 0x00u, /* CSR VID 0x0000000A */
    0x02u, 0x00u,               /* aptX-LL CID 0x0002 */
    0x32u,                      /* 44.1 | 48 kHz | Stereo */
    0x01u,                      /* Bidir=0, NewCaps=1 */
    0x00u,                      /* Reserved */
    0x30u, 0x00u,               /* Target codec level */
    0x10u, 0x00u,               /* Initial codec level */
    0x0Au,                      /* SRA max rate */
    0x02u,                      /* SRA avg time */
    0x02u, 0x00u,               /* Good working level */
};

static bool                 s_seid_in_use[BT_VENDOR_SEID_COUNT];
static bt_a2dp_vendor_cfg_t s_active_cfg;

const char *bt_a2dp_vendor_name(bt_a2dp_vendor_id_t vid)
{
    switch (vid) {
    case BT_VENDOR_LDAC:    return "LDAC";
    case BT_VENDOR_LHDCV5:  return "LHDC-V5";
    case BT_VENDOR_APTX_HD: return "aptX-HD";
    case BT_VENDOR_APTX:    return "aptX";
    case BT_VENDOR_APTX_LL: return "aptX-LL";
    default:                return "NONE";
    }
}

void bt_a2dp_vendor_reset_all(void)
{
    memset(s_seid_in_use, 0, sizeof(s_seid_in_use));
    memset(&s_active_cfg, 0, sizeof(s_active_cfg));
}

bool bt_a2dp_vendor_is_vendor_seid(uint8_t acp_seid)
{
    return (acp_seid >= BT_VENDOR_SEID_BASE) &&
           (acp_seid < (BT_VENDOR_SEID_BASE + BT_VENDOR_SEID_COUNT));
}

bool bt_a2dp_vendor_seid_in_use(uint8_t acp_seid)
{
    if (!bt_a2dp_vendor_is_vendor_seid(acp_seid)) return false;
    return s_seid_in_use[acp_seid - BT_VENDOR_SEID_BASE];
}

void bt_a2dp_vendor_set_seid_in_use(uint8_t acp_seid, bool in_use)
{
    if (!bt_a2dp_vendor_is_vendor_seid(acp_seid)) return;
    s_seid_in_use[acp_seid - BT_VENDOR_SEID_BASE] = in_use;
    if (!in_use && s_active_cfg.valid && s_active_cfg.acp_seid == acp_seid) {
        memset(&s_active_cfg, 0, sizeof(s_active_cfg));
    }
}

uint16_t bt_a2dp_vendor_build_get_cap_rsp(uint8_t acp_seid, uint8_t *out_buf, uint16_t max_len)
{
    if (out_buf == NULL || !bt_a2dp_vendor_is_vendor_seid(acp_seid)) {
        return 0u;
    }

    const uint8_t *ie = NULL;
    uint16_t ie_len   = 0u;
    switch (acp_seid) {
    case BT_VENDOR_SEID_LDAC:    ie = s_ie_ldac;    ie_len = sizeof(s_ie_ldac);    break;
    case BT_VENDOR_SEID_LHDCV5:  ie = s_ie_lhdcv5;  ie_len = sizeof(s_ie_lhdcv5);  break;
    case BT_VENDOR_SEID_APTX_HD: ie = s_ie_aptx_hd; ie_len = sizeof(s_ie_aptx_hd); break;
    case BT_VENDOR_SEID_APTX:    ie = s_ie_aptx;    ie_len = sizeof(s_ie_aptx);    break;
    case BT_VENDOR_SEID_APTX_LL: ie = s_ie_aptx_ll; ie_len = sizeof(s_ie_aptx_ll); break;
    default: return 0u;
    }

    const uint16_t total = (uint16_t)(2u + 2u + ie_len);
    if (total > max_len) {
        return 0u;
    }

    /* AVDTP Service Capability #1: Media Transport (cat=0x01, len=0x00) */
    out_buf[0] = AVDT_SC_MEDIA_TRS;
    out_buf[1] = 0x00u;
    /* AVDTP Service Capability #2: Media Codec (cat=0x07, len=ie_len, payload=ie) */
    out_buf[2] = AVDT_SC_MEDIA_CODEC;
    out_buf[3] = (uint8_t)ie_len;
    memcpy(out_buf + 4, ie, ie_len);
    return total;
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

bool bt_a2dp_vendor_parse_set_cfg(uint8_t acp_seid, uint8_t shdl,
                                  const uint8_t *serv_cap_data, uint16_t serv_cap_len)
{
    if (!bt_a2dp_vendor_is_vendor_seid(acp_seid) || serv_cap_data == NULL || serv_cap_len < 4u) {
        return false;
    }

    /* Scan AVDTP capability TLV list for Media Codec (0x07) */
    uint16_t pos = 0u;
    const uint8_t *mc = NULL;
    uint8_t mc_len = 0u;
    while (pos + 2u <= serv_cap_len) {
        const uint8_t cat = serv_cap_data[pos];
        const uint8_t len = serv_cap_data[pos + 1u];
        if (pos + 2u + len > serv_cap_len) {
            break;
        }
        if (cat == AVDT_SC_MEDIA_CODEC) {
            mc = serv_cap_data + pos + 2u;
            mc_len = len;
            break;
        }
        pos = (uint16_t)(pos + 2u + len);
    }

    if (mc == NULL || mc_len < 9u || mc[1] != AVDT_CODEC_NON_A2DP) {
        return false;
    }

    const uint32_t vid = get_le32(mc + 2);
    const uint16_t cid = get_le16(mc + 6);

    bt_a2dp_vendor_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.valid    = true;
    cfg.acp_seid = acp_seid;
    cfg.shdl     = shdl;
    cfg.channels = 2u;
    cfg.bit_depth = 24u;
    cfg.raw_codec_ie_len = (mc_len <= sizeof(cfg.raw_codec_ie)) ? mc_len : (uint8_t)sizeof(cfg.raw_codec_ie);
    memcpy(cfg.raw_codec_ie, mc, cfg.raw_codec_ie_len);

    if (vid == 0x0000012Du && cid == 0x00AAu && mc_len >= 10u) {
        /* Sony LDAC */
        cfg.vendor_id = BT_VENDOR_LDAC;
        const uint8_t sf = mc[8];
        const uint8_t cm = mc[9];
        if (sf & 0x04u)      cfg.sample_rate_hz = 96000u;
        else if (sf & 0x08u) cfg.sample_rate_hz = 88200u;
        else if (sf & 0x10u) cfg.sample_rate_hz = 48000u;
        else                 cfg.sample_rate_hz = 44100u;
        cfg.channels = (cm == 0x04u) ? 1u : 2u;
        cfg.bit_depth = 24u;
        cfg.no_rtp = false;
    } else if (vid == 0x0000053Au && cid == 0x4C35u && mc_len >= 10u) {
        /* Savitech LHDC-V5 */
        cfg.vendor_id = BT_VENDOR_LHDCV5;
        const uint8_t sf = mc[8];
        const uint8_t bd = mc[9] & 0x07u;
        if (sf & 0x04u)      cfg.sample_rate_hz = 96000u;
        else if (sf & 0x10u) cfg.sample_rate_hz = 48000u;
        else                 cfg.sample_rate_hz = 44100u;
        cfg.bit_depth = (bd & 0x04u) ? 16u : 24u;
        cfg.channels  = 2u;
        cfg.no_rtp    = false;
    } else if (vid == 0x000000D7u && cid == 0x0024u && mc_len >= 9u) {
        /* Qualcomm aptX-HD */
        cfg.vendor_id = BT_VENDOR_APTX_HD;
        cfg.sample_rate_hz = (mc[8] & 0x10u) ? 48000u : 44100u;
        cfg.bit_depth = 24u;
        cfg.channels  = 2u;
        cfg.no_rtp    = false;
    } else if (vid == 0x0000004Fu && cid == 0x0001u && mc_len >= 9u) {
        /* Qualcomm aptX Classic (NO RTP header!) */
        cfg.vendor_id = BT_VENDOR_APTX;
        cfg.sample_rate_hz = (mc[8] & 0x10u) ? 48000u : 44100u;
        cfg.bit_depth = 16u;
        cfg.channels  = 2u;
        cfg.no_rtp    = true;
    } else if (vid == 0x0000000Au && cid == 0x0002u && mc_len >= 9u) {
        /* Qualcomm aptX-LL (NO RTP header!) */
        cfg.vendor_id = BT_VENDOR_APTX_LL;
        cfg.sample_rate_hz = (mc[8] & 0x10u) ? 48000u : 44100u;
        cfg.bit_depth = 16u;
        cfg.channels  = 2u;
        cfg.no_rtp    = true;
    } else {
        LOG_W("Unknown vendor codec in SET_CFG: vid=0x%08lx cid=0x%04x len=%u",
              (unsigned long)vid, (unsigned)cid, (unsigned)mc_len);
        return false;
    }

    s_active_cfg = cfg;
    bt_a2dp_vendor_set_seid_in_use(acp_seid, true);

    LOG_I("Vendor A2DP SET_CFG accepted: %s (SEID=%u shdl=%u) %lu Hz, %u ch, %u-bit, no_rtp=%u",
          bt_a2dp_vendor_name(cfg.vendor_id), (unsigned)acp_seid, (unsigned)shdl,
          (unsigned long)cfg.sample_rate_hz, (unsigned)cfg.channels,
          (unsigned)cfg.bit_depth, (unsigned)cfg.no_rtp);
    return true;
}

bool bt_a2dp_vendor_is_shdl_vendor(uint8_t shdl)
{
    return s_active_cfg.valid && (s_active_cfg.shdl == shdl);
}

void bt_a2dp_vendor_clear_shdl(uint8_t shdl)
{
    if (s_active_cfg.valid && s_active_cfg.shdl == shdl) {
        bt_a2dp_vendor_set_seid_in_use(s_active_cfg.acp_seid, false);
    }
}

bool bt_a2dp_vendor_get_negotiated_cfg(bt_a2dp_vendor_cfg_t *out_cfg)
{
    if (out_cfg == NULL || !s_active_cfg.valid) {
        return false;
    }
    *out_cfg = s_active_cfg;
    return true;
}
