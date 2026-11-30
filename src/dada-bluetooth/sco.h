#pragma once

#define DADA_BT_SCO_VERSION 1u
#define DADA_BT_SCO_RING_SIZE 16384u
#define DADA_BT_SCO_TX_SLOTS 32u
#define DADA_BT_SCO_MAX_PAYLOAD 255u

#define DADA_BT_SCO_FLAG_PATCH_ENHANCED 0x1u
#define DADA_BT_SCO_FLAG_UPGRADE_LEGACY 0x2u

#define DADA_BT_SCO_DEVICE_NAME L"\\Device\\DadaBtSco"
#define DADA_BT_SCO_SYMLINK_NAME L"\\DosDevices\\DadaBtSco"

#ifdef CTL_CODE
#define IOCTL_DADA_BT_SCO_GET_STATUS CTL_CODE(FILE_DEVICE_BLUETOOTH, 0x900, METHOD_BUFFERED, FILE_ANY_ACCESS)
#define IOCTL_DADA_BT_SCO_READ_RX CTL_CODE(FILE_DEVICE_BLUETOOTH, 0x901, METHOD_BUFFERED, FILE_ANY_ACCESS)
#define IOCTL_DADA_BT_SCO_WRITE_TX CTL_CODE(FILE_DEVICE_BLUETOOTH, 0x902, METHOD_BUFFERED, FILE_ANY_ACCESS)
#define IOCTL_DADA_BT_SCO_SET_CONFIG CTL_CODE(FILE_DEVICE_BLUETOOTH, 0x903, METHOD_BUFFERED, FILE_ANY_ACCESS)
#define IOCTL_DADA_BT_SCO_PROBE_HFP CTL_CODE(FILE_DEVICE_BLUETOOTH, 0x904, METHOD_BUFFERED, FILE_ANY_ACCESS)
#endif

typedef struct _DADA_BT_SCO_STATUS {
    unsigned int Version;
    unsigned int Online;
    unsigned int Active;
    unsigned short Handle;
    unsigned char LinkType;
    unsigned char AirMode;
    unsigned short RxPacketLen;
    unsigned short TxPacketLen;
    unsigned int ConfigFlags;
    unsigned int RxPackets;
    unsigned int RxGoodPackets;
    unsigned int RxBadPackets;
    unsigned int RxBytes;
    unsigned int RxDroppedBytes;
    unsigned int RxRingBuffered;
    unsigned int TxPackets;
    unsigned int TxBytes;
    unsigned int TxDroppedPackets;
    unsigned int TxQueued;
    unsigned int TxCompleted;
    unsigned int LastCmdOpcode;
    unsigned int LastCmdLen;
    unsigned char LastCmdBytes[64];
    unsigned int PatchedCmdCount;
    unsigned int ScoCompleteEvents;
    unsigned int ScoDisconnectEvents;
    unsigned char LastScoEvent[20];
} DADA_BT_SCO_STATUS;

typedef struct _DADA_BT_SCO_CONFIG {
    unsigned int ConfigFlags;
} DADA_BT_SCO_CONFIG;

typedef struct _DADA_BT_SCO_HFP_PROBE_REQ {
    unsigned int Action; /* 1=desc+status, 2=stream_open, 3=stream_close */
    unsigned int Supports16kHz;
    unsigned short SymLinkChars;
    unsigned short Reserved;
    unsigned short SymLink[256]; /* NUL-terminated UTF-16LE device interface symlink */
} DADA_BT_SCO_HFP_PROBE_REQ;

typedef struct _DADA_BT_SCO_HFP_PROBE_RESP {
    int OpenStatus;
    int CapsStatus;
    int DescStatus;
    int ConnStatusIoctl;
    int CodecStatus;
    int ActionStatus;
    unsigned int Connected;
    unsigned int CodecId;
    unsigned int SupportsVolume;
    unsigned int SupportsNrec;
    unsigned int FriendlyNameChars;
    unsigned short FriendlyName[64];
} DADA_BT_SCO_HFP_PROBE_RESP;

/*
 * Pure C helper: inspect and optionally patch an outgoing HCI command buffer
 * (starting at [opcode_lo, opcode_hi, param_len, params...], without H4 0x01)
 * so WCN7861 routes SCO audio over H4 UART (Data_Path = 0x00) instead of PCM/SLIMbus.
 * Returns 1 if patched in place, 2 if upgraded from 0x0428 -> 0x043D, 0 if unchanged.
 */
static inline int QbtScoPatchCommand(unsigned char *cmd, unsigned int len, unsigned int max_len,
                                     unsigned int flags, unsigned int *out_len) {
    if (out_len)
        *out_len = len;
    if (!cmd || len < 3)
        return 0;
    unsigned int opcode = (unsigned int)cmd[0] | ((unsigned int)cmd[1] << 8);
    unsigned int plen = cmd[2];
    if (plen + 3u != len)
        return 0;

    if ((opcode == 0x043du && plen == 59u) || (opcode == 0x043eu && plen == 63u)) {
        if (!(flags & DADA_BT_SCO_FLAG_PATCH_ENHANCED))
            return 0;
        unsigned int off = (opcode == 0x043du) ? 5u : 9u; /* offset of Tx_Bandwidth */
        /* Relative to Tx_Bandwidth:
         * +0: TxBW(4), +4: RxBW(4), +8: TxCoding(5), +13: RxCoding(5),
         * +18: TxFrame(2), +20: RxFrame(2), +22: InBW(4), +26: OutBW(4),
         * +30: InCoding(5), +35: OutCoding(5), +40: InBits(2), +42: OutBits(2),
         * +44: InPcmFmt(1), +45: OutPcmFmt(1), +46: InMsb(1), +47: OutMsb(1),
         * +48: InDataPath(1), +49: OutDataPath(1), +50: InUnit(1), +51: OutUnit(1)
         */
        unsigned char air_fmt = cmd[off + 8u];
        cmd[off + 48u] = 0x00; /* Input_Data_Path = HCI */
        cmd[off + 49u] = 0x00; /* Output_Data_Path = HCI */
        cmd[off + 50u] = 0x00; /* Input_Transport_Unit_Size = 0 (HCI) */
        cmd[off + 51u] = 0x00; /* Output_Transport_Unit_Size = 0 (HCI) */
        if (air_fmt == 0x02u) {
            /* CVSD over air <-> 8 kHz 16-bit signed linear PCM over HCI */
            cmd[off + 22u] = 0x80; cmd[off + 23u] = 0x3e; cmd[off + 24u] = 0x00; cmd[off + 25u] = 0x00; /* 16000 */
            cmd[off + 26u] = 0x80; cmd[off + 27u] = 0x3e; cmd[off + 28u] = 0x00; cmd[off + 29u] = 0x00; /* 16000 */
            cmd[off + 30u] = 0x04; cmd[off + 31u] = 0; cmd[off + 32u] = 0; cmd[off + 33u] = 0; cmd[off + 34u] = 0;
            cmd[off + 35u] = 0x04; cmd[off + 36u] = 0; cmd[off + 37u] = 0; cmd[off + 38u] = 0; cmd[off + 39u] = 0;
            cmd[off + 40u] = 16; cmd[off + 41u] = 0;
            cmd[off + 42u] = 16; cmd[off + 43u] = 0;
            cmd[off + 44u] = 0x02; /* 2's complement */
            cmd[off + 45u] = 0x02;
            cmd[off + 46u] = 0x00;
            cmd[off + 47u] = 0x00;
        }
        return 1;
    }

    if (opcode == 0x0428u && plen == 17u) {
        if (!(flags & DADA_BT_SCO_FLAG_UPGRADE_LEGACY) || max_len < 62u)
            return 0;
        unsigned char orig[20];
        for (unsigned int i = 0; i < 20u; i++)
            orig[i] = cmd[i];
        unsigned int voice = (unsigned int)orig[15] | ((unsigned int)orig[16] << 8);
        int transparent = ((voice & 0x0003u) == 0x0003u);

        for (unsigned int i = 0; i < 62u; i++)
            cmd[i] = 0;
        cmd[0] = 0x3d; /* HCI_Enhanced_Setup_Synchronous_Connection */
        cmd[1] = 0x04;
        cmd[2] = 59u;
        /* Connection_Handle, TxBW, RxBW */
        for (unsigned int i = 0; i < 10u; i++)
            cmd[3u + i] = orig[3u + i];
        /* Transmit/Receive_Coding_Format */
        cmd[13] = transparent ? 0x03u : 0x02u;
        cmd[18] = transparent ? 0x03u : 0x02u;
        /* Transmit/Receive_Codec_Frame_Size = 60 */
        cmd[23] = 60u;
        cmd[25] = 60u;
        if (transparent) {
            /* Transparent (mSBC): 8000 B/s */
            cmd[27] = 0x40; cmd[28] = 0x1f;
            cmd[31] = 0x40; cmd[32] = 0x1f;
            cmd[35] = 0x03;
            cmd[40] = 0x03;
            cmd[45] = 8u;
            cmd[47] = 8u;
        } else {
            /* CVSD <-> Linear PCM 16-bit 2's complement 8 kHz = 16000 B/s */
            cmd[27] = 0x80; cmd[28] = 0x3e;
            cmd[31] = 0x80; cmd[32] = 0x3e;
            cmd[35] = 0x04;
            cmd[40] = 0x04;
            cmd[45] = 16u;
            cmd[47] = 16u;
            cmd[49] = 0x02;
            cmd[50] = 0x02;
        }
        /* Input/Output_Data_Path = 0x00 (HCI), Transport_Unit_Size = 0x00 */
        /* Max_Latency, Packet_Type, Retransmission_Effort */
        cmd[57] = orig[13]; cmd[58] = orig[14]; /* Max_Latency */
        cmd[59] = orig[18]; cmd[60] = orig[19]; /* Packet_Type */
        cmd[61] = orig[17];                     /* Retransmission_Effort */
        if (out_len)
            *out_len = 62u;
        return 2;
    }

    return 0;
}

/*
 * Filter a SCO handle out of HCI_Number_Of_Completed_Packets (event 0x13).
 * Buffer starts at [0x13, param_len, num_handles, ...].
 * Returns 1 if the event should still be forwarded to BthPort (with *io_len updated),
 * or 0 if all handles in the event belonged to sco_handle and the event should be suppressed.
 */
static inline int QbtScoFilterCompletedPackets(unsigned char *evt, unsigned int *io_len,
                                               unsigned short sco_handle, unsigned int *out_completed) {
    if (out_completed)
        *out_completed = 0;
    if (!evt || !io_len || *io_len < 3u || evt[0] != 0x13u)
        return 1;
    unsigned int num = evt[2];
    if (*io_len != 3u + num * 4u)
        return 1;
    unsigned int keep = 0;
    unsigned int completed = 0;
    for (unsigned int i = 0; i < num; i++) {
        unsigned int off = 3u + i * 4u;
        unsigned short h = (unsigned short)(((unsigned int)evt[off] | ((unsigned int)evt[off + 1u] << 8)) & 0x0fffu);
        unsigned short cnt = (unsigned short)((unsigned int)evt[off + 2u] | ((unsigned int)evt[off + 3u] << 8));
        if (h == sco_handle) {
            completed += cnt;
        } else {
            if (keep != i) {
                unsigned int dst = 3u + keep * 4u;
                evt[dst] = evt[off];
                evt[dst + 1u] = evt[off + 1u];
                evt[dst + 2u] = evt[off + 2u];
                evt[dst + 3u] = evt[off + 3u];
            }
            keep++;
        }
    }
    if (out_completed)
        *out_completed = completed;
    if (keep == 0u)
        return 0;
    evt[1] = (unsigned char)(1u + keep * 4u);
    evt[2] = (unsigned char)keep;
    *io_len = 3u + keep * 4u;
    return 1;
}

/*
 * Choose a fixed, uniform HCI SCO TX payload length (never odd/tiny fragments)
 * that fits both the negotiated per-interval byte budget (e.g. 120 B for 16-bit
 * linear PCM CVSD @ 7.5 ms) and the controller's HC_Synchronous_Data_Packet_Length.
 */
static inline unsigned int QbtScoChooseTxChunk(unsigned int rx_payload_len,
                                               unsigned int hc_sco_pkt_len,
                                               unsigned int air_tx_len) {
    unsigned int budget = rx_payload_len;
    if (budget == 0u)
        budget = air_tx_len ? air_tx_len : 60u;
    if (budget > DADA_BT_SCO_MAX_PAYLOAD)
        budget = DADA_BT_SCO_MAX_PAYLOAD;
    if (hc_sco_pkt_len == 0u || hc_sco_pkt_len >= budget)
        return budget;
    if ((budget % hc_sco_pkt_len) == 0u)
        return hc_sco_pkt_len;
    if (hc_sco_pkt_len >= 60u && (budget % 60u) == 0u)
        return 60u;
    unsigned int aligned = hc_sco_pkt_len & ~1u;
    return aligned >= 2u ? aligned : budget;
}
