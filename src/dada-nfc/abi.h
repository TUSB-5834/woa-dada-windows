/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_NFC_ABI_H
#define DADA_NFC_ABI_H

#include <stdint.h>

#ifndef CTL_CODE
#define FILE_DEVICE_UNKNOWN 0x00000022u
#define METHOD_BUFFERED     0u
#define FILE_ANY_ACCESS     0u
#define FILE_READ_ACCESS    0x0001u
#define FILE_WRITE_ACCESS   0x0002u
#define CTL_CODE(DeviceType, Function, Method, Access) \
    (((uint32_t)(DeviceType) << 16) | ((uint32_t)(Access) << 14) | ((uint32_t)(Function) << 2) | (uint32_t)(Method))
#endif

#define DADA_NFC_MAX_FRAME_BYTES 259u /* 258-byte max NCI frame + 1-byte MIFARE status room */
#define DADA_NFC_SNAPSHOT_VERSION 1u

/* Kernel <-> UMDF NfcCx & diagnostic IOCTLs on \Device\DadaNfcHw (\\.\DadaNfcHw) */
#define DADA_NFC_SNAPSHOT_IOCTL      CTL_CODE(FILE_DEVICE_UNKNOWN, 0x860, METHOD_BUFFERED, FILE_READ_ACCESS)
#define DADA_NFC_SESSION_START_IOCTL CTL_CODE(FILE_DEVICE_UNKNOWN, 0x861, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_NFC_SESSION_STOP_IOCTL  CTL_CODE(FILE_DEVICE_UNKNOWN, 0x862, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_NFC_WRITE_FRAME_IOCTL   CTL_CODE(FILE_DEVICE_UNKNOWN, 0x863, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_NFC_READ_FRAME_IOCTL    CTL_CODE(FILE_DEVICE_UNKNOWN, 0x864, METHOD_BUFFERED, FILE_READ_ACCESS)
#define DADA_NFC_SELFTEST_IOCTL      CTL_CODE(FILE_DEVICE_UNKNOWN, 0x865, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_NFC_TRACE_IOCTL         CTL_CODE(FILE_DEVICE_UNKNOWN, 0x866, METHOD_BUFFERED, FILE_READ_ACCESS)
#define DADA_NFC_CE_CONFIG_IOCTL     CTL_CODE(FILE_DEVICE_UNKNOWN, 0x867, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_NFC_CE_STATUS_IOCTL     CTL_CODE(FILE_DEVICE_UNKNOWN, 0x868, METHOD_BUFFERED, FILE_READ_ACCESS)

#define DADA_NFC_CE_MAX_NDEF_BYTES   240u

/* NCI frame trace: first DADA_NFC_TRACE_HEAD frames after open + ring of last DADA_NFC_TRACE_TAIL */
#define DADA_NFC_TRACE_HEAD  160u
#define DADA_NFC_TRACE_TAIL  96u
#define DADA_NFC_TRACE_BYTES 26u

typedef struct {
    uint32_t seq;   /* global frame sequence number since open */
    uint8_t  dir;   /* 1 = host->ST54L TX, 2 = ST54L->host RX */
    uint8_t  len;   /* full frame length (clamped to 255) */
    uint8_t  data[DADA_NFC_TRACE_BYTES];
} DADA_NFC_TRACE_ENTRY;

typedef struct {
    uint32_t size;
    uint32_t total;      /* total frames recorded since open */
    uint32_t head_count; /* valid entries in head[] */
    uint32_t tail_next;  /* next write index in tail[] */
    DADA_NFC_TRACE_ENTRY head[DADA_NFC_TRACE_HEAD];
    DADA_NFC_TRACE_ENTRY tail[DADA_NFC_TRACE_TAIL];
} DADA_NFC_TRACE;

typedef struct {
    uint32_t size;
    uint32_t status;
    uint32_t identified;
    uint32_t rf_mode_armed;
    uint32_t nci_version;
    uint32_t hw_rev;
    uint32_t fw_version;
    uint32_t boot_frames;
    uint32_t init_rsp_len;
    uint32_t pll_error_count;
    uint8_t  init_rsp[24];
} DADA_NFC_SELFTEST_RESULT;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t status;
    uint32_t hw_mapped;
    uint32_t session_open;
    uint32_t identified;
    uint32_t rf_mode_armed;
    uint32_t transport_mode;     /* 1 = GENI SE0 I2C, 2 = GPIO32/33 open-drain fallback */
    uint32_t geni_proto;         /* expected 3 (GENI_PROTO_I2C) */
    uint32_t geni_fifo_depth;
    uint32_t pdc_version;
    uint32_t clkreq_wakeup_en;   /* 1 when TLMM GPIO35 WAKEUP_ENABLE + PDC pin 68 armed */
    uint32_t gpio_reset_val;
    uint32_t gpio_clkreq_val;
    uint32_t gpio_irq_val;
    uint32_t nci_version;        /* expected 0x20 (NCI 2.0) */
    uint32_t st54l_hw_rev;       /* from boot CORE_RESET_NTF byte 9 */
    uint32_t st54l_fw_version;   /* big-endian 4-byte FW build from bytes 10..13 */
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
    uint32_t last_i2c_irq;
    uint32_t last_tx_hdr;        /* packed first 4 bytes of last TX NCI packet */
    uint32_t last_rx_hdr;        /* packed first 4 bytes of last RX NCI packet */
    uint32_t open_count;
    uint32_t close_count;
    uint32_t selftest_count;
    uint32_t pending_read_count;
    uint32_t gcc_vote_saved;
    uint32_t tlmm_gpio35_intr_cfg;
    uint32_t pdc_pin68_cfg;
    uint32_t reserved;
} DADA_NFC_SNAPSHOT;

typedef struct {
    uint32_t size;           /* sizeof(DADA_NFC_CE_CONFIG) == 272 */
    uint32_t enabled;        /* 1 = enable Type-4A NDEF HCE card emulation, 0 = disable */
    uint32_t prefer_isodep;  /* 1 = advertise LA_SEL_INFO=0x20 so phones read T4T NDEF instead of empty P2P */
    uint32_t uid_len;        /* 0 = controller NFCID1, 4 or 7 = request LA_NFCID1 (0x33) */
    uint8_t  uid[10];        /* e.g. 44 D7 3A F8 */
    uint16_t ndef_len;       /* 1..240 bytes of raw NDEF message */
    uint8_t  ndef[DADA_NFC_CE_MAX_NDEF_BYTES];
    uint32_t reserved;
} DADA_NFC_CE_CONFIG;

typedef struct {
    uint32_t size;               /* sizeof(DADA_NFC_CE_STATUS) == 48 */
    uint32_t enabled;
    uint32_t prefer_isodep;
    uint32_t uid_applied;        /* 1 if ST54L accepted custom LA_NFCID1 (0x33) */
    uint32_t listen_active;      /* 1 while external reader is in active ISO-DEP session */
    uint32_t rf_field_ntfs;      /* 61 07 external RF field notifications seen */
    uint32_t listen_activations; /* 61 05 Listen ISO-DEP activations */
    uint32_t apdu_count;         /* C-APDUs processed */
    uint32_t select_aid_count;   /* NDEF Tag Application (D2760000850101) selections */
    uint32_t ndef_reads;         /* E104 NDEF payload READ BINARY completions */
    uint32_t last_apdu_hdr;      /* big-endian CLA|INS|P1|P2 of most recent C-APDU */
    uint32_t ndef_len;
} DADA_NFC_CE_STATUS;

#ifdef __cplusplus
static_assert(sizeof(DADA_NFC_SELFTEST_RESULT) == 64, "DADA_NFC_SELFTEST_RESULT size mismatch");
static_assert(sizeof(DADA_NFC_SNAPSHOT) == 160, "DADA_NFC_SNAPSHOT size mismatch");
static_assert(sizeof(DADA_NFC_CE_CONFIG) == 272, "DADA_NFC_CE_CONFIG size mismatch");
static_assert(sizeof(DADA_NFC_CE_STATUS) == 48, "DADA_NFC_CE_STATUS size mismatch");
#else
_Static_assert(sizeof(DADA_NFC_SELFTEST_RESULT) == 64, "DADA_NFC_SELFTEST_RESULT size mismatch");
_Static_assert(sizeof(DADA_NFC_SNAPSHOT) == 160, "DADA_NFC_SNAPSHOT size mismatch");
_Static_assert(sizeof(DADA_NFC_TRACE_ENTRY) == 32, "DADA_NFC_TRACE_ENTRY size mismatch");
_Static_assert(sizeof(DADA_NFC_CE_CONFIG) == 272, "DADA_NFC_CE_CONFIG size mismatch");
_Static_assert(sizeof(DADA_NFC_CE_STATUS) == 48, "DADA_NFC_CE_STATUS size mismatch");
#endif

#endif
