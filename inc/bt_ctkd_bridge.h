/*
 * Zero-SDK-Patch BR/EDR (BTS2) -> BLE (ZBT) CTKD Bridge
 *
 * Bridges Cross-Transport Key Derivation (Bluetooth Core Spec Vol 3 Part H 2.4.2.5)
 * across SF32LB52's dual-host architecture (BTS2 Classic + Zephyr ZBT BLE Audio):
 *   1. Snoop HCI Conn Complete / Link Key Notify / Encrypt Change in zbt_hci_sf.c
 *   2. Enable L2CAP Fixed Channel 0x0007 (SMP over BR/EDR) in BTS2's L2CAP_INFO_RSP
 *   3. Handle incoming L2CAP CID 0x0007 SMP Pairing Req / Identity Info / Identity Addr
 *      on sys_work, derive the 16-byte BLE LTK via bt_crypto_h7/h6, and inject
 *      BT_KEYS_LTK_P256 + BT_KEYS_IRK into ZBT's key store (bt_keys_store).
 */

#ifndef BT_CTKD_BRIDGE_H
#define BT_CTKD_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Called from ble_stack_filter() (Controller -> Host).
 * Returns true if the packet was consumed by CTKD (L2CAP CID 0x0007 or InfoReq 0x0003)
 * and must NOT be forwarded to BTS2 or ZBT. Returns false for all normal HCI traffic. */
bool bt_ctkd_on_hci_rx(uint8_t h4_type, const uint8_t *data, uint16_t len);

/* Called from hci_send_pk_2_controller() (BTS2 -> Controller).
 * In-place enables Fixed Channels in L2CAP_INFO_RSP(0x0002) and preserves LE+Simul Host flags. */
void bt_ctkd_on_bt_tx(uint8_t h4_type, uint8_t *data, uint16_t len);

/* Called once after BTS2 + ZBT are both ready: ensures controller Page 1 Host Features
 * have LE=1, Simultaneous=1, and Secure Connections Host Support=1, and reads back Page 1. */
void bt_ctkd_enable_controller_flags(void);

typedef struct {
    uint8_t  page1_feat;       /* Bit0=SSP, Bit1=LE, Bit2=Simul, Bit3=SC */
    uint8_t  last_enc_mode;    /* 0=off, 1=P192/E0, 2=AES-CCM P-256 SC */
    uint8_t  last_lk_type;     /* 0x07=Unauth P256, 0x08=Auth P256 */
    uint8_t  lk_cache_cnt;
    uint16_t info02_patched;
    uint16_t info03_replied;
    uint16_t smp_rx_cnt;
    uint16_t ltk_derived_cnt;
    uint16_t irk_rx_cnt;
} bt_ctkd_diag_t;

void bt_ctkd_get_diag(bt_ctkd_diag_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BT_CTKD_BRIDGE_H */
