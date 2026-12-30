/*
 * Zero-SDK-Patch BR/EDR (BTS2) -> BLE (ZBT) CTKD Bridge
 *
 * Implements Bluetooth Core Spec Vol 3 Part H Section 2.4.2.5 (CTKD over BR/EDR
 * L2CAP Fixed Channel 0x0007) so Android phones pairing over Classic BR/EDR
 * automatically derive the BLE LTK, exchange IRK/Identity Address, connect to
 * ZBT BLE Audio, and display the native "LE Audio" toggle.
 */

#include "bt_ctkd_bridge.h"
#include "rx_console.h"

#include <string.h>
#include <rtthread.h>
#include <rthw.h>

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/sys/byteorder.h>
#include "host/keys.h"

#define DBG_TAG "ctkd"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

/* Extern Zephyr crypto & ID primitives (already linked in main.elf) */
extern int bt_crypto_h6(const uint8_t key[16], const uint8_t key_id[4], uint8_t res[16]);
extern int bt_crypto_h7(const uint8_t salt[16], const uint8_t w[16], uint8_t res[16]);
extern void bt_id_add(struct bt_keys *keys);

/* Extern HCI TX path to controller (defined in src/zbt_hci_sf.c) */
typedef void (*ctkd_hci_done_cb)(void);
extern void hci_send_pk_2_controller(uint8_t type, uint16_t length, uint8_t *p_buf, ctkd_hci_done_cb cb_done);

/* HCI & L2CAP / SMP constants */
#define CTKD_H4_CMD                 0x01u
#define CTKD_H4_ACL                 0x02u
#define CTKD_H4_EVT                 0x04u

#define CTKD_EVT_CONN_COMPLETE      0x03u
#define CTKD_EVT_DISCONN_COMPLETE   0x05u
#define CTKD_EVT_ENCRYPT_CHANGE     0x08u
#define CTKD_EVT_LINK_KEY_NOTIFY    0x18u

#define CTKD_L2CAP_CID_SIG          0x0001u
#define CTKD_L2CAP_CID_BR_SMP       0x0007u
#define CTKD_L2CAP_SIG_INFO_REQ     0x0Au
#define CTKD_L2CAP_SIG_INFO_RSP     0x0Bu
#define CTKD_L2CAP_INFO_EXT_FEAT    0x0002u
#define CTKD_L2CAP_INFO_FIXED_CH    0x0003u

#define CTKD_JOB_BR_SMP             0u
#define CTKD_JOB_INFO_RSP_0003      1u

#define CTKD_SMP_PAIRING_REQ        0x01u
#define CTKD_SMP_PAIRING_RSP        0x02u
#define CTKD_SMP_PAIRING_FAILED     0x05u
#define CTKD_SMP_IDENT_INFO         0x08u
#define CTKD_SMP_IDENT_ADDR_INFO    0x09u
#define CTKD_SMP_SIGNING_INFO       0x0Au

#define CTKD_SMP_AUTH_CT2           0x20u
#define CTKD_SMP_DIST_ENC_KEY       0x01u
#define CTKD_SMP_DIST_ID_KEY        0x02u
#define CTKD_SMP_ERR_CTKD_NOT_ALLOW 0x0Eu

#define CTKD_MAX_BR_CONNS           4u
#define CTKD_MAX_LK_CACHE           6u
#define CTKD_SMP_QUEUE_DEPTH        6u
#define CTKD_SMP_MAX_PDU            32u

typedef struct {
    bool     in_use;
    uint16_t conhdl;
    uint8_t  bd_addr[6];   /* LSB-first (matches bt_addr_t.val) */
    uint8_t  enc_mode;     /* 0=off, 1=E0/AES-P192, 2=AES-CCM P-256 SC */
    bool     use_h7;
    uint8_t  enc_size;
    uint8_t  remote_dist;
} ctkd_br_conn_t;

typedef struct {
    bool     valid;
    uint8_t  bd_addr[6];   /* LSB-first */
    uint8_t  link_key[16]; /* LSB-first */
    uint8_t  key_type;     /* 0x07=Unauth P256, 0x08=Auth P256 */
} ctkd_lk_entry_t;

typedef struct {
    bool     used;
    uint8_t  kind;
    uint8_t  sig_id;
    uint16_t conhdl;
    uint16_t len;
    uint8_t  pdu[CTKD_SMP_MAX_PDU];
} ctkd_smp_job_t;

static ctkd_br_conn_t  s_conns[CTKD_MAX_BR_CONNS];
static ctkd_lk_entry_t s_lk_cache[CTKD_MAX_LK_CACHE];
static uint8_t         s_lk_next_idx = 0u;
static bt_ctkd_diag_t  s_diag;

static ctkd_smp_job_t  s_jobs[CTKD_SMP_QUEUE_DEPTH];
static uint8_t         s_job_head = 0u;
static uint8_t         s_job_tail = 0u;

static void ctkd_work_handler(struct k_work *work);
static K_WORK_DEFINE(s_ctkd_work, ctkd_work_handler);

static ctkd_br_conn_t *find_conn(uint16_t conhdl)
{
    for (size_t i = 0; i < CTKD_MAX_BR_CONNS; i++) {
        if (s_conns[i].in_use && s_conns[i].conhdl == conhdl) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static ctkd_br_conn_t *alloc_conn(uint16_t conhdl)
{
    ctkd_br_conn_t *c = find_conn(conhdl);
    if (c != NULL) {
        return c;
    }
    for (size_t i = 0; i < CTKD_MAX_BR_CONNS; i++) {
        if (!s_conns[i].in_use) {
            memset(&s_conns[i], 0, sizeof(s_conns[i]));
            s_conns[i].in_use = true;
            s_conns[i].conhdl = conhdl;
            return &s_conns[i];
        }
    }
    return NULL;
}

static ctkd_lk_entry_t *find_lk(const uint8_t bd_addr[6])
{
    for (size_t i = 0; i < CTKD_MAX_LK_CACHE; i++) {
        if (s_lk_cache[i].valid && memcmp(s_lk_cache[i].bd_addr, bd_addr, 6u) == 0) {
            return &s_lk_cache[i];
        }
    }
    return NULL;
}

static void cache_lk(const uint8_t bd_addr[6], const uint8_t lk[16], uint8_t key_type)
{
    ctkd_lk_entry_t *e = find_lk(bd_addr);
    if (e == NULL) {
        e = &s_lk_cache[s_lk_next_idx % CTKD_MAX_LK_CACHE];
        s_lk_next_idx++;
    }
    e->valid    = true;
    e->key_type = key_type;
    memcpy(e->bd_addr, bd_addr, 6u);
    memcpy(e->link_key, lk, 16u);
}

static void send_l2cap_info_rsp_fixed_ch(uint16_t conhdl, uint8_t sig_id)
{
    /* L2CAP Signaling Information Response (code 0x0B) for InfoType 0x0003 (Fixed Channels):
     *   Result = 0x0000 (Success)
     *   Mask   = 0x0000000000000082 -> Bit 1 (CID 0x0001 Signaling) | Bit 7 (CID 0x0007 BR/EDR SMP) */
    uint8_t frame[24];
    const uint16_t hdr = (uint16_t)(conhdl & 0x0FFFu);
    sys_put_le16(hdr, &frame[0]);
    sys_put_le16(20u, &frame[2]);          /* HCI ACL payload length = 4 + 16 */
    sys_put_le16(16u, &frame[4]);          /* L2CAP payload length = 4 + 12 */
    sys_put_le16(CTKD_L2CAP_CID_SIG, &frame[6]);
    frame[8]  = CTKD_L2CAP_SIG_INFO_RSP;
    frame[9]  = sig_id;
    sys_put_le16(12u, &frame[10]);         /* Sig param length = 2 + 2 + 8 */
    sys_put_le16(CTKD_L2CAP_INFO_FIXED_CH, &frame[12]);
    sys_put_le16(0x0000u, &frame[14]);     /* Success */
    memset(&frame[16], 0, 8u);
    frame[16] = 0x82u;                     /* CID 0x0001 + CID 0x0007 */

    hci_send_pk_2_controller(CTKD_H4_ACL, (uint16_t)sizeof(frame), frame, NULL);
    s_diag.info03_replied++;
    LOG_I("CTKD synthesized L2CAP_INFO_RSP(FixedCh=0x82) hdl=0x%04x id=%u",
          (unsigned)conhdl, (unsigned)sig_id);
    rx_console_record_event("CTKD INFO03 RSP (CID7)");
}

static void send_br_smp_pdu(uint16_t conhdl, const uint8_t *pdu, uint16_t pdu_len)
{
    if (pdu == NULL || pdu_len == 0u || pdu_len > CTKD_SMP_MAX_PDU) {
        return;
    }
    uint8_t frame[8u + CTKD_SMP_MAX_PDU];
    /* HCI ACL Header: Handle + PB=0x0 (First Non-Automatically-Flushable) + BC=0x0 */
    const uint16_t hdr = (uint16_t)(conhdl & 0x0FFFu);
    const uint16_t acl_len = (uint16_t)(pdu_len + 4u);
    sys_put_le16(hdr, &frame[0]);
    sys_put_le16(acl_len, &frame[2]);
    /* L2CAP Header: Length + CID 0x0007 (BR/EDR SMP) */
    sys_put_le16(pdu_len, &frame[4]);
    sys_put_le16(CTKD_L2CAP_CID_BR_SMP, &frame[6]);
    memcpy(&frame[8], pdu, pdu_len);

    hci_send_pk_2_controller(CTKD_H4_ACL, (uint16_t)(8u + pdu_len), frame, NULL);
}

static void send_pairing_failed(uint16_t conhdl, uint8_t reason)
{
    uint8_t fail[2] = { CTKD_SMP_PAIRING_FAILED, reason };
    send_br_smp_pdu(conhdl, fail, sizeof(fail));
}

static bool derive_and_store_ltk(const ctkd_br_conn_t *conn, const ctkd_lk_entry_t *lk_ent)
{
    /* Core Spec Vol 3 Part H 2.4.2.5:
     *   ILK = h7("tmp2", LK) if CT2 else h6(LK, "tmp2")
     *   LTK = h6(ILK, "brle")
     * Byte strings are LSB-first in Zephyr bt_crypto_h6/h7 (matches smp.c:1056). */
    static const uint8_t brle[4] = { 0x65, 0x6c, 0x72, 0x62 };
    static const uint8_t tmp2[4] = { 0x32, 0x70, 0x6d, 0x74 };
    static const uint8_t salt[16] = {
        0x32, 0x70, 0x6d, 0x74, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    };

    uint8_t ilk[16];
    uint8_t ltk[16];
    int err;

    if (conn->use_h7) {
        err = bt_crypto_h7(salt, lk_ent->link_key, ilk);
    } else {
        err = bt_crypto_h6(lk_ent->link_key, tmp2, ilk);
    }
    if (err != 0) {
        LOG_E("CTKD ILK derivation failed (use_h7=%u err=%d)", (unsigned)conn->use_h7, err);
        return false;
    }

    err = bt_crypto_h6(ilk, brle, ltk);
    if (err != 0) {
        LOG_E("CTKD LTK derivation failed (err=%d)", err);
        return false;
    }

    bt_addr_le_t peer_le;
    peer_le.type = BT_ADDR_LE_PUBLIC;
    memcpy(peer_le.a.val, conn->bd_addr, 6u);

    struct bt_keys *keys = bt_keys_get_type(BT_KEYS_LTK_P256, BT_ID_DEFAULT, &peer_le);
    if (keys == NULL) {
        LOG_E("CTKD bt_keys_get_type(LTK_P256) failed");
        return false;
    }

    memcpy(keys->ltk.val, ltk, 16u);
    memset(keys->ltk.ediv, 0, sizeof(keys->ltk.ediv));
    memset(keys->ltk.rand, 0, sizeof(keys->ltk.rand));
    keys->enc_size = conn->enc_size;
    keys->flags |= BT_KEYS_SC;
    if (lk_ent->key_type == 0x08u || lk_ent->key_type == 0x05u) {
        keys->flags |= BT_KEYS_AUTHENTICATED;
    } else {
        keys->flags &= (uint8_t)(~BT_KEYS_AUTHENTICATED);
    }

    int serr = bt_keys_store(keys);
    s_diag.ltk_derived_cnt++;
    LOG_I("CTKD BR->LE LTK derived & injected for %02X:%02X:%02X:%02X:%02X:%02X (H7=%u, kt=0x%02x, store=%d)",
          conn->bd_addr[5], conn->bd_addr[4], conn->bd_addr[3],
          conn->bd_addr[2], conn->bd_addr[1], conn->bd_addr[0],
          (unsigned)conn->use_h7, (unsigned)lk_ent->key_type, serr);
    rx_console_record_event("CTKD LTK OK (H7=%u kt=%u)", (unsigned)conn->use_h7, (unsigned)lk_ent->key_type);
    return true;
}

static void handle_br_smp_pdu(uint16_t conhdl, const uint8_t *pdu, uint16_t len)
{
    if (len < 1u) {
        return;
    }

    ctkd_br_conn_t *conn = find_conn(conhdl);
    if (conn == NULL) {
        LOG_W("CTKD SMP cmd 0x%02x on unknown BR conhdl 0x%04x", (unsigned)pdu[0], (unsigned)conhdl);
        return;
    }

    const uint8_t op = pdu[0];
    switch (op) {
    case CTKD_SMP_PAIRING_REQ: {
        if (len < 7u) {
            send_pairing_failed(conhdl, CTKD_SMP_ERR_CTKD_NOT_ALLOW);
            return;
        }
        const uint8_t auth_req  = pdu[3];
        const uint8_t max_ksz   = pdu[4];
        const uint8_t init_dist = pdu[5];
        const uint8_t resp_dist = pdu[6];

        LOG_I("CTKD RX PairingReq hdl=0x%04x auth=0x%02x ksz=%u init=0x%02x resp=0x%02x enc=%u",
              (unsigned)conhdl, (unsigned)auth_req, (unsigned)max_ksz,
              (unsigned)init_dist, (unsigned)resp_dist, (unsigned)conn->enc_mode);

        ctkd_lk_entry_t *lk = find_lk(conn->bd_addr);
        if (lk == NULL) {
            LOG_W("CTKD no cached BR/EDR Link Key for peer; rejecting");
            send_pairing_failed(conhdl, CTKD_SMP_ERR_CTKD_NOT_ALLOW);
            return;
        }

        conn->enc_size    = (max_ksz >= 7u && max_ksz <= 16u) ? max_ksz : 16u;
        conn->use_h7      = ((auth_req & CTKD_SMP_AUTH_CT2) != 0u);
        conn->remote_dist = (uint8_t)(init_dist & (CTKD_SMP_DIST_ENC_KEY | CTKD_SMP_DIST_ID_KEY));

        /* Core Spec Vol 3 Part H 2.4.2.5: over BR/EDR io_cap & oob_flag are 0, auth_req sets CT2.
         * We use a Public Identity Address (CONFIG_BT_PRIVACY=n), so resp_dist only advertises ENC. */
        uint8_t rsp[7];
        rsp[0] = CTKD_SMP_PAIRING_RSP;
        rsp[1] = 0x00u;
        rsp[2] = 0x00u;
        rsp[3] = CTKD_SMP_AUTH_CT2;
        rsp[4] = conn->enc_size;
        rsp[5] = conn->remote_dist;
        rsp[6] = (uint8_t)(resp_dist & CTKD_SMP_DIST_ENC_KEY);

        send_br_smp_pdu(conhdl, rsp, sizeof(rsp));
        LOG_I("CTKD TX PairingRsp auth=0x%02x ksz=%u init=0x%02x resp=0x%02x",
              (unsigned)rsp[3], (unsigned)rsp[4], (unsigned)rsp[5], (unsigned)rsp[6]);

        if ((rsp[5] & CTKD_SMP_DIST_ENC_KEY) && (rsp[6] & CTKD_SMP_DIST_ENC_KEY)) {
            (void)derive_and_store_ltk(conn, lk);
        }
        break;
    }

    case CTKD_SMP_IDENT_INFO: {
        if (len < 17u) {
            return;
        }
        bt_addr_le_t peer_le;
        peer_le.type = BT_ADDR_LE_PUBLIC;
        memcpy(peer_le.a.val, conn->bd_addr, 6u);

        struct bt_keys *keys = bt_keys_get_type(BT_KEYS_IRK, BT_ID_DEFAULT, &peer_le);
        if (keys != NULL) {
            memcpy(keys->irk.val, &pdu[1], 16u);
            bt_id_add(keys);
            (void)bt_keys_store(keys);
            s_diag.irk_rx_cnt++;
            LOG_I("CTKD RX Peer IRK stored & RL updated for %02X:%02X:%02X:%02X:%02X:%02X",
                  conn->bd_addr[5], conn->bd_addr[4], conn->bd_addr[3],
                  conn->bd_addr[2], conn->bd_addr[1], conn->bd_addr[0]);
        }
        break;
    }

    case CTKD_SMP_IDENT_ADDR_INFO: {
        if (len < 8u) {
            return;
        }
        const uint8_t addr_type = pdu[1];
        const uint8_t *ia = &pdu[2];
        LOG_I("CTKD RX Peer Identity Addr: %02X:%02X:%02X:%02X:%02X:%02X (type=%u)",
              ia[5], ia[4], ia[3], ia[2], ia[1], ia[0], (unsigned)addr_type);

        /* Ensure final keys (LTK + IRK) are persisted in FlashDB */
        bt_addr_le_t peer_le;
        peer_le.type = (addr_type == BT_ADDR_LE_RANDOM) ? BT_ADDR_LE_RANDOM : BT_ADDR_LE_PUBLIC;
        memcpy(peer_le.a.val, ia, 6u);
        struct bt_keys *keys = bt_keys_find_addr(BT_ID_DEFAULT, &peer_le);
        if (keys != NULL) {
            (void)bt_keys_store(keys);
        }
        rx_console_record_event("CTKD BR->LE COMPLETE");
        break;
    }

    case CTKD_SMP_PAIRING_FAILED: {
        const uint8_t rsn = (len >= 2u) ? pdu[1] : 0u;
        LOG_W("CTKD RX PairingFailed reason=0x%02x", (unsigned)rsn);
        rx_console_record_event("CTKD FAIL rsn=0x%02x", (unsigned)rsn);
        break;
    }

    case CTKD_SMP_SIGNING_INFO:
        LOG_I("CTKD RX SigningInfo (ignored)");
        break;

    default:
        LOG_W("CTKD unhandled BR SMP opcode 0x%02x (len=%u)", (unsigned)op, (unsigned)len);
        break;
    }
}

static void ctkd_work_handler(struct k_work *work)
{
    (void)work;
    while (1) {
        ctkd_smp_job_t job;
        bool has_job = false;

        rt_base_t lvl = rt_hw_interrupt_disable();
        if (s_job_tail != s_job_head) {
            job = s_jobs[s_job_tail];
            s_jobs[s_job_tail].used = false;
            s_job_tail = (uint8_t)((s_job_tail + 1u) % CTKD_SMP_QUEUE_DEPTH);
            has_job = true;
        }
        rt_hw_interrupt_enable(lvl);

        if (!has_job) {
            break;
        }
        if (job.kind == CTKD_JOB_INFO_RSP_0003) {
            send_l2cap_info_rsp_fixed_ch(job.conhdl, job.sig_id);
        } else {
            s_diag.smp_rx_cnt++;
            handle_br_smp_pdu(job.conhdl, job.pdu, job.len);
        }
    }
}

void bt_ctkd_enable_controller_flags(void)
{
    struct net_buf *buf = NULL;
    struct net_buf *rsp = NULL;
    int err;

    /* 1. HCI_Write_LE_Host_Support (0x0C6D): LE=1, Simultaneous_LE_Host=1 */
    buf = bt_hci_cmd_create(BT_HCI_OP_LE_WRITE_LE_HOST_SUPP, sizeof(struct bt_hci_cp_write_le_host_supp));
    if (buf != NULL) {
        struct bt_hci_cp_write_le_host_supp *cp = net_buf_add(buf, sizeof(*cp));
        cp->le    = 0x01u;
        cp->simul = 0x01u;
        err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_WRITE_LE_HOST_SUPP, buf, NULL);
        LOG_I("CTKD HCI_Write_LE_Host_Support(1,1) -> %d", err);
    }

    /* 2. HCI_Write_Secure_Connections_Host_Support (0x0C7A): Enable=1 */
    buf = bt_hci_cmd_create(BT_HCI_OP_WRITE_SC_HOST_SUPP, sizeof(struct bt_hci_cp_write_sc_host_supp));
    if (buf != NULL) {
        struct bt_hci_cp_write_sc_host_supp *sc = net_buf_add(buf, sizeof(*sc));
        sc->sc_support = 0x01u;
        err = bt_hci_cmd_send_sync(BT_HCI_OP_WRITE_SC_HOST_SUPP, buf, NULL);
        LOG_I("CTKD HCI_Write_SC_Host_Support(1) -> %d", err);
    }

    /* 3. Read back Local Extended Features Page 1 (0x1004) to verify SSP|LE|Simul|SC bits */
    buf = bt_hci_cmd_create(BT_HCI_OP_READ_LOCAL_EXT_FEATURES, sizeof(struct bt_hci_cp_read_local_ext_features));
    if (buf != NULL) {
        struct bt_hci_cp_read_local_ext_features *rf = net_buf_add(buf, sizeof(*rf));
        rf->page = 1u;
        err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_LOCAL_EXT_FEATURES, buf, &rsp);
        if (err == 0 && rsp != NULL && rsp->len >= sizeof(struct bt_hci_rp_read_local_ext_features)) {
            struct bt_hci_rp_read_local_ext_features *rp = (void *)rsp->data;
            s_diag.page1_feat = rp->ext_features[0];
            LOG_I("CTKD Local Ext Features Page1=0x%02x (SSP=%u LE=%u Simul=%u SC=%u)",
                  (unsigned)s_diag.page1_feat,
                  (unsigned)((s_diag.page1_feat >> 0) & 1u),
                  (unsigned)((s_diag.page1_feat >> 1) & 1u),
                  (unsigned)((s_diag.page1_feat >> 2) & 1u),
                  (unsigned)((s_diag.page1_feat >> 3) & 1u));
            rx_console_record_event("CTKD PAGE1=0x%02X", (unsigned)s_diag.page1_feat);
        } else {
            LOG_W("CTKD Read_Local_Ext_Features(page=1) err=%d", err);
        }
        if (rsp != NULL) {
            net_buf_unref(rsp);
        }
    }
}

void bt_ctkd_get_diag(bt_ctkd_diag_t *out)
{
    if (out == NULL) {
        return;
    }
    uint8_t lk_cnt = 0u;
    for (size_t i = 0; i < CTKD_MAX_LK_CACHE; i++) {
        if (s_lk_cache[i].valid) {
            lk_cnt++;
        }
    }
    *out = s_diag;
    out->lk_cache_cnt = lk_cnt;
}

bool bt_ctkd_on_hci_rx(uint8_t h4_type, const uint8_t *data, uint16_t len)
{
    if (data == NULL || len < 2u) {
        return false;
    }

    if (h4_type == CTKD_H4_EVT) {
        const uint8_t evt = data[0];
        if (evt == CTKD_EVT_CONN_COMPLETE && len >= 13u) {
            const uint8_t status    = data[2];
            const uint16_t conhdl   = (uint16_t)(sys_get_le16(&data[3]) & 0x0FFFu);
            const uint8_t link_type = data[11];
            if (status == 0u && link_type == 0x01u) { /* ACL */
                ctkd_br_conn_t *c = alloc_conn(conhdl);
                if (c != NULL) {
                    memcpy(c->bd_addr, &data[5], 6u);
                    c->enc_mode = 0u;
                }
            }
        } else if (evt == CTKD_EVT_DISCONN_COMPLETE && len >= 6u) {
            const uint16_t conhdl = (uint16_t)(sys_get_le16(&data[3]) & 0x0FFFu);
            ctkd_br_conn_t *c = find_conn(conhdl);
            if (c != NULL) {
                c->in_use = false;
            }
        } else if (evt == CTKD_EVT_ENCRYPT_CHANGE && len >= 6u) {
            const uint8_t status  = data[2];
            const uint16_t conhdl = (uint16_t)(sys_get_le16(&data[3]) & 0x0FFFu);
            if (status == 0u) {
                ctkd_br_conn_t *c = find_conn(conhdl);
                if (c != NULL) {
                    c->enc_mode = data[5];
                    s_diag.last_enc_mode = data[5];
                    rx_console_record_event("BR ENC mode=%u", (unsigned)data[5]);
                }
            }
        } else if (evt == CTKD_EVT_LINK_KEY_NOTIFY && len >= 25u) {
            const uint8_t *bd_addr = &data[2];
            const uint8_t *lk      = &data[8];
            const uint8_t key_type = data[24];
            cache_lk(bd_addr, lk, key_type);
            s_diag.last_lk_type = key_type;
            rx_console_record_event("BR LK NOTIFY kt=0x%02x", (unsigned)key_type);
            LOG_I("CTKD cached BR/EDR Link Key for %02X:%02X:%02X:%02X:%02X:%02X (type=0x%02x)",
                  bd_addr[5], bd_addr[4], bd_addr[3], bd_addr[2], bd_addr[1], bd_addr[0],
                  (unsigned)key_type);
        }
        return false;
    }

    if (h4_type == CTKD_H4_ACL && len >= 8u) {
        const uint16_t hdr_flags = sys_get_le16(&data[0]);
        const uint16_t conhdl    = (uint16_t)(hdr_flags & 0x0FFFu);
        const uint8_t  pb        = (uint8_t)((hdr_flags >> 12) & 0x03u);

        if (pb == 0x02u && find_conn(conhdl) != NULL) {
            const uint16_t l2cap_len = sys_get_le16(&data[4]);
            const uint16_t l2cap_cid = sys_get_le16(&data[6]);

            /* Intercept incoming L2CAP_INFO_REQ(0x0003 Fixed Channels) and answer directly
             * with result=0x0000 and mask=0x82 (CID 0x0001 + CID 0x0007 BR/EDR SMP). */
            if (l2cap_cid == CTKD_L2CAP_CID_SIG && len >= 14u &&
                data[8] == CTKD_L2CAP_SIG_INFO_REQ &&
                sys_get_le16(&data[12]) == CTKD_L2CAP_INFO_FIXED_CH) {
                const uint8_t sig_id = data[9];
                rt_base_t lvl = rt_hw_interrupt_disable();
                const uint8_t next = (uint8_t)((s_job_head + 1u) % CTKD_SMP_QUEUE_DEPTH);
                if (next != s_job_tail) {
                    s_jobs[s_job_head].used   = true;
                    s_jobs[s_job_head].kind   = CTKD_JOB_INFO_RSP_0003;
                    s_jobs[s_job_head].sig_id = sig_id;
                    s_jobs[s_job_head].conhdl = conhdl;
                    s_jobs[s_job_head].len    = 0u;
                    s_job_head = next;
                }
                rt_hw_interrupt_enable(lvl);
                (void)k_work_submit(&s_ctkd_work);
                return true;
            }

            if (l2cap_cid == CTKD_L2CAP_CID_BR_SMP) {
                uint16_t pdu_len = l2cap_len;
                if (pdu_len > (uint16_t)(len - 8u)) {
                    pdu_len = (uint16_t)(len - 8u);
                }
                if (pdu_len > CTKD_SMP_MAX_PDU) {
                    pdu_len = CTKD_SMP_MAX_PDU;
                }

                rt_base_t lvl = rt_hw_interrupt_disable();
                const uint8_t next = (uint8_t)((s_job_head + 1u) % CTKD_SMP_QUEUE_DEPTH);
                if (next != s_job_tail) {
                    s_jobs[s_job_head].used   = true;
                    s_jobs[s_job_head].kind   = CTKD_JOB_BR_SMP;
                    s_jobs[s_job_head].sig_id = 0u;
                    s_jobs[s_job_head].conhdl = conhdl;
                    s_jobs[s_job_head].len    = pdu_len;
                    memcpy(s_jobs[s_job_head].pdu, &data[8], pdu_len);
                    s_job_head = next;
                }
                rt_hw_interrupt_enable(lvl);

                (void)k_work_submit(&s_ctkd_work);
                return true; /* Consumed by CTKD bridge; do NOT pass to BTS2 or ZBT */
            }
        }
    }

    return false;
}

void bt_ctkd_on_bt_tx(uint8_t h4_type, uint8_t *data, uint16_t len)
{
    if (data == NULL) {
        return;
    }

    /* Snoop HCI commands from BTS2:
     *   - 0x040B (Link Key Request Reply): populate LK cache on reconnections
     *   - 0x0C6D (Write LE Host Support): ensure LE=1, Simultaneous=1 is preserved */
    if (h4_type == CTKD_H4_CMD && len >= 3u) {
        const uint16_t opcode = sys_get_le16(&data[0]);
        if (opcode == 0x040Bu && len >= 25u && data[2] >= 22u) {
            cache_lk(&data[3], &data[9], 0x08u);
        } else if (opcode == 0x0C6Du && len >= 5u && data[2] >= 2u) {
            data[3] = 0x01u;
            data[4] = 0x01u;
        }
        return;
    }

    if (h4_type != CTKD_H4_ACL || len < 16u) {
        return;
    }

    const uint16_t hdr_flags = sys_get_le16(&data[0]);
    const uint8_t  pb        = (uint8_t)((hdr_flags >> 12) & 0x03u);
    if (pb != 0x00u && pb != 0x02u) {
        return;
    }

    const uint16_t l2cap_cid = sys_get_le16(&data[6]);
    if (l2cap_cid != CTKD_L2CAP_CID_SIG) {
        return;
    }

    const uint8_t  sig_code  = data[8];
    if (sig_code != CTKD_L2CAP_SIG_INFO_RSP) {
        return;
    }

    const uint16_t info_type = sys_get_le16(&data[12]);
    const uint16_t result    = sys_get_le16(&data[14]);
    LOG_I("CTKD TX L2CAP_INFO_RSP type=0x%04x res=0x%04x len=%u m0=0x%02x",
          (unsigned)info_type, (unsigned)result, (unsigned)len,
          (unsigned)((len > 16u) ? data[16] : 0u));
    if (result != 0x0000u) {
        return;
    }

    if (info_type == CTKD_L2CAP_INFO_EXT_FEAT && len >= 20u) {
        /* Bit 7 (0x80): Fixed Channels Supported */
        if ((data[16] & 0x80u) == 0u) {
            data[16] |= 0x80u;
            s_diag.info02_patched++;
            LOG_I("CTKD enabled Fixed Channels bit in L2CAP_INFO_RSP(ExtFeat)");
            rx_console_record_event("CTKD INFO02 PATCHED");
        }
    } else if (info_type == CTKD_L2CAP_INFO_FIXED_CH && len >= 24u) {
        /* Bit 7 (0x80): Fixed Channel 0x0007 (Security Manager over BR/EDR) */
        if ((data[16] & 0x80u) == 0u) {
            data[16] |= 0x80u;
            s_diag.info03_replied++;
            LOG_I("CTKD enabled CID 0x0007 (SMP over BR/EDR) in L2CAP_INFO_RSP(FixedCh)");
        }
    }
}
