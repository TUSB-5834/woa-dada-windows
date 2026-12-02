/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_NFC_CORE_H
#define DADA_NFC_CORE_H

#include <stddef.h>
#include <stdint.h>
#include "abi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DN_I2C_ADDR            0x08u
#define DN_NCI_HDR_BYTES       3u
#define DN_ST54L_RAW_MAX       258u
#define DN_ST54L_SYNC_BYTE     0x7eu
#define DN_ST54L_MAX_IDLE_SYNC 64u
#define DN_ST54L_PROP_OID      0x02u
#define DN_ST54L_MIFARE_PROTO  0x90u
#define DN_ST54L_PLL_ERROR     0xe6u
#define DN_MAX_UNSUP_PARAMS    16u
#define DN_NCI_STATUS_INVALID_PARAM 0x09u

#define DN_NCI_MT_DATA         0u
#define DN_NCI_MT_CMD          1u
#define DN_NCI_MT_RSP          2u
#define DN_NCI_MT_NTF          3u

#define DN_NCI_RF_INTF_FRAME   0x01u
#define DN_NCI_RF_INTF_ISODEP  0x02u
#define DN_NCI_RF_INTF_NFCDEP  0x03u
#define DN_NCI_RF_INTF_MIFARE  0x80u
#define DN_NCI_RF_PROTO_T2T    0x02u
#define DN_NCI_RF_PROTO_ISODEP 0x04u
#define DN_NCI_RF_PROTO_NFCDEP 0x05u
#define DN_NCI_RF_PROTO_MIFARE 0x80u

#define DN_MFC_REQ_XCHG_DATA   0x10u
#define DN_MFC_REQ_RAW_XCHG    0x31u
#define DN_MFC_REQ_INC_DEC     0x32u
#define DN_MFC_REQ_TRANSFER    0x33u
#define DN_MFC_REQ_AUTH        0x40u

#define DN_SYNTH_RX_CAP        4u
#define DN_SYNTH_RX_MAX_BYTES  16u

/* Core / I2C callback return codes */
#define DN_OK           0
#define DN_ERR_INVALID -1
#define DN_ERR_NACK    -2 /* Address NACK (no bytes consumed, safe to retry) */
#define DN_ERR_IO      -3 /* Bus / short transfer error (never retry mid-frame) */
#define DN_ERR_PROTO   -4 /* Malformed NCI header or excessive 0x7e sync bytes */
#define DN_ERR_TIMEOUT -5
#define DN_ERR_NODEV   -6
#define DN_ERR_STATE   -7
#define DN_ERR_SKIP    -8 /* Internal/diagnostic notification consumed, do not forward */

typedef struct {
    void *cookie;
    int  (*i2c_write)(void *cookie, const uint8_t *data, size_t len);
    int  (*i2c_read)(void *cookie, uint8_t *data, size_t len);
    void (*set_reset)(void *cookie, int high);
    int  (*get_irq)(void *cookie);
    void (*sleep_ms)(void *cookie, unsigned ms);
    uint64_t (*now_ms)(void *cookie);
} DN_IO;

typedef struct {
    DN_IO io;
    uint8_t running;
    uint8_t identified;
    uint8_t rf_mode_armed;
    uint8_t classic_active;
    uint8_t classic_last_req;
    uint8_t classic_write_pending;
    uint8_t classic_write_step2;
    uint8_t classic_write_block;
    uint8_t classic_uid[4];
    uint8_t synth_rx_head;
    uint8_t synth_rx_count;
    uint8_t synth_rx_lens[DN_SYNTH_RX_CAP];
    uint8_t synth_rx_bufs[DN_SYNTH_RX_CAP][DN_SYNTH_RX_MAX_BYTES];
    uint8_t nci_version;
    uint8_t hw_rev;
    uint32_t fw_version;
    int32_t last_error;

    /* 256-bit bitmap of discovered RF Discovery IDs using ST MIFARE Classic (0x90) */
    uint32_t mifare_targets[8];

    /* Diagnostic counters */
    uint32_t tx_frames;
    uint32_t rx_frames;
    uint32_t boot_frames;
    uint32_t prop_ntf_dropped;
    uint32_t sync_7e_stripped;
    uint32_t rf_discover_ntfs;
    uint32_t rf_activated_ntfs;
    uint32_t mifare_classic_tags;
    uint32_t i2c_nack_retries;
    uint32_t pll_error_count;
    uint32_t error_count;
    uint32_t last_tx_hdr;
    uint32_t last_rx_hdr;
    uint32_t open_count;
    uint32_t close_count;
    uint32_t selftest_count;

    /*
     * NCI config parameters the ST54L rejects (STATUS_INVALID_PARAM, e.g. NCI 1.x
     * CON_DISCOVERY_PARAM 0x54). They are stripped from CORE_GET/SET_CONFIG and
     * answered from a local cache so NfcCx does not retry forever.
     */
    uint8_t unsup_ids[DN_MAX_UNSUP_PARAMS];
    uint8_t unsup_vals[DN_MAX_UNSUP_PARAMS];
    uint8_t unsup_count;
    uint8_t pending_kind;    /* 0 none, 2 = SET_CONFIG, 3 = GET_CONFIG in flight */
    uint8_t pending_ids[DN_MAX_UNSUP_PARAMS];
    uint8_t pending_count;
    uint32_t config_params_filtered;

    /* Host Card Emulation (NFC Forum Type-4A Tag NDEF responder) */
    DADA_NFC_CE_CONFIG ce_cfg;
    uint8_t disc_active;
    uint8_t last_disc_cmd[64];
    uint8_t last_disc_cmd_len;
    uint8_t ce_uid_applied;
    uint8_t ce_active;
    uint8_t ce_listen_sleep;
    uint8_t ce_app_selected;
    uint8_t ce_file_selected;
    uint32_t ce_rf_field_ntfs;
    uint32_t ce_listen_activations;
    uint32_t ce_apdu_count;
    uint32_t ce_select_aid_count;
    uint32_t ce_ndef_reads;
    uint32_t ce_last_apdu_hdr;

    DADA_NFC_TRACE trace;
} DN_CORE;

void dn_core_init(DN_CORE *c, const DN_IO *io);

/* Copies the NCI frame trace (head + tail ring) for diagnostics. */
void dn_get_trace(const DN_CORE *c, DADA_NFC_TRACE *out);

/* Runs ST54L reset pulse on GPIO34 and drains boot notifications, capturing HW/FW rev. */
int dn_open(DN_CORE *c);

/* Pre-arms ST54L RF mode (2F 02 02 02 01) before NfcCx starts its NCI init timeout timer. */
int dn_arm_rf_mode(DN_CORE *c);

/* Marks session closed while keeping RESET high (ST54L shares package with eSE). */
void dn_close(DN_CORE *c);

/* Sends one NCI packet from host/NfcCx; transparently arms ST54L RF mode on first CORE_INIT. */
int dn_send_nci(DN_CORE *c, const uint8_t *frame, size_t len);

/* Non-zero when synthetic NCI frames (e.g. Step-1 MIFARE Classic WRITE ACK) are ready to read. */
int dn_has_pending_rx(const DN_CORE *c);

/* Reads one NCI frame when IRQ or synthetic RX is ready; returns DN_ERR_SKIP for filtered ST prop NTFs. */
int dn_receive_nci(DN_CORE *c, uint8_t out_frame[DADA_NFC_MAX_FRAME_BYTES], size_t *out_len);

/* Standalone hardware self-test: open -> CORE_RESET -> CORE_INIT + ST54L_PROP_CONFIG -> CORE_INIT. */
int dn_selftest(DN_CORE *c, DADA_NFC_SELFTEST_RESULT *out);

void dn_fill_snapshot(const DN_CORE *c, DADA_NFC_SNAPSHOT *out);

/* Configures or disables built-in NFC Forum Type-4A NDEF Host Card Emulation. */
int dn_set_ce_config(DN_CORE *c, const DADA_NFC_CE_CONFIG *cfg);

/* Returns current Type-4A NDEF Host Card Emulation status and counters. */
void dn_get_ce_status(const DN_CORE *c, DADA_NFC_CE_STATUS *out);

#ifdef __cplusplus
}
#endif

#endif
