/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * User-mode MBBCx (\\.\DadaWwan) <-> QRTR QMI (\\.\DadaModem) bridge.
 * Freestanding Win32 (no CRT).
 */
#include "mbim_bridge.h"
#include "proto.h"
#include "../dada-wwan/wwan_abi.h"

void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int v, size_t n);
int memcmp(const void *a, const void *b, size_t n);

typedef struct {
    char Buf[384];
    dm_u32 Len;
} MBLOG;

static void ml_str(MBLOG *b, const char *s) {
    if (!s) return;
    while (*s && b->Len + 1u < sizeof(b->Buf)) b->Buf[b->Len++] = *s++;
    b->Buf[b->Len] = '\0';
}

static void ml_u32(MBLOG *b, dm_u32 v) {
    char tmp[16];
    int n = 0;
    if (v == 0u) tmp[n++] = '0';
    else while (v > 0u) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n-- > 0 && b->Len + 1u < sizeof(b->Buf)) b->Buf[b->Len++] = tmp[n];
    b->Buf[b->Len] = '\0';
}

static void ml_ipv4(MBLOG *b, dm_u32 ip) {
    ml_u32(b, (ip >> 24) & 0xFFu); ml_str(b, ".");
    ml_u32(b, (ip >> 16) & 0xFFu); ml_str(b, ".");
    ml_u32(b, (ip >> 8) & 0xFFu); ml_str(b, ".");
    ml_u32(b, ip & 0xFFu);
}

static void ml_hex(MBLOG *b, const dm_u8 *p, dm_u32 len) {
    static const char kHex[] = "0123456789abcdef";
    for (dm_u32 i = 0; i < len && b->Len + 2u < sizeof(b->Buf); i++) {
        b->Buf[b->Len++] = kHex[(p[i] >> 4) & 0xFu];
        b->Buf[b->Len++] = kHex[p[i] & 0xFu];
    }
    b->Buf[b->Len] = '\0';
}

static void mb_log(DADA_MBIM_BRIDGE *b, const char *s) {
    if (b && b->LogFn && s) b->LogFn(s);
}

static void mb_strcpy(char *dst, dm_u32 cap, const char *src) {
    dm_u32 i = 0;
    if (!dst || cap == 0u) return;
    if (src) {
        while (src[i] && i + 1u < cap) { dst[i] = src[i]; i++; }
    }
    dst[i] = '\0';
}

static void format_plmn(dm_u16 mcc, dm_u16 mnc, char *out, dm_u32 cap) {
    if (cap < 8u) return;
    out[0] = (char)('0' + (mcc / 100u) % 10u);
    out[1] = (char)('0' + (mcc / 10u) % 10u);
    out[2] = (char)('0' + (mcc % 10u));
    if (mnc >= 100u) {
        out[3] = (char)('0' + (mnc / 100u) % 10u);
        out[4] = (char)('0' + (mnc / 10u) % 10u);
        out[5] = (char)('0' + (mnc % 10u));
        out[6] = '\0';
    } else {
        out[3] = (char)('0' + (mnc / 10u) % 10u);
        out[4] = (char)('0' + (mnc % 10u));
        out[5] = '\0';
    }
}

void DadaMbimBridgeDeliverQrtr(DADA_MBIM_BRIDGE *b, dm_u32 src_node, dm_u32 src_port, const dm_u8 *data, dm_u32 len) {
    if (!b || !b->Started || !data || len == 0u || len > 2048u) return;
    EnterCriticalSection(&b->QrtrLock);
    dm_u32 next = (b->QrtrHead + 1u) % DADA_MBIM_QRTR_Q_SLOTS;
    if (next != b->QrtrTail) {
        DADA_MBIM_QRTR_SLOT *slot = &b->QrtrQ[b->QrtrHead];
        slot->SrcNode = src_node;
        slot->SrcPort = src_port;
        slot->Len = len;
        memcpy(slot->Data, data, len);
        b->QrtrHead = next;
        SetEvent(b->QrtrRxEvent);
    }
    LeaveCriticalSection(&b->QrtrLock);
}

static int find_qmi_server(DADA_MBIM_BRIDGE *b, dm_u32 svc, dm_u32 *node_out, dm_u32 *port_out) {
    static DADA_MODEM_SNAPSHOT snap;
    HANDLE h = (b->ModemTxDev != INVALID_HANDLE_VALUE) ? b->ModemTxDev : b->ModemDev;
    DWORD ret = 0;
    memset(&snap, 0, sizeof(snap));
    if (!DeviceIoControl(h, DADA_MODEM_SNAPSHOT_IOCTL, NULL, 0, &snap, sizeof(snap), &ret, NULL)) {
        return 0;
    }
    dm_u32 cap = (dm_u32)(sizeof(snap.Servers) / sizeof(snap.Servers[0]));
    for (dm_u32 i = 0; i < snap.ServerCount && i < cap; i++) {
        if (snap.Servers[i].Service == svc && snap.Servers[i].Node != DADA_QRTR_LOCAL_NODE) {
            *node_out = snap.Servers[i].Node;
            *port_out = snap.Servers[i].Port;
            return 1;
        }
    }
    return 0;
}

static int mbim_qmi_transact_to(DADA_MBIM_BRIDGE *b, dm_u32 svc, dm_u16 msg_id,
                                const dm_u8 *req_qmi, dm_u32 req_len, dm_u16 txn_id,
                                dm_u8 *resp_out, dm_u32 resp_cap, dm_u32 *resp_len_out,
                                DWORD timeout_ms) {
    dm_u32 node = 0, port = 0;
    if (!find_qmi_server(b, svc, &node, &port)) return 0;

    dm_u8 qrtr[1024];
    dm_u32 qlen = DadaQrtrPackV1(qrtr, sizeof(qrtr), DADA_QRTR_TYPE_DATA,
                                 DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_MBIM_CLI,
                                 node, port, req_qmi, req_len);
    if (!qlen) return 0;

    HANDLE h = (b->ModemTxDev != INVALID_HANDLE_VALUE) ? b->ModemTxDev : b->ModemDev;
    DWORD tx_ret = 0;
    if (!DeviceIoControl(h, DADA_MODEM_QRTR_TX_IOCTL, qrtr, qlen, NULL, 0, &tx_ret, NULL)) {
        return 0;
    }

    DWORD deadline = GetTickCount() + timeout_ms;
    while (WaitForSingleObject(b->StopEvent, 0) != WAIT_OBJECT_0) {
        DADA_MBIM_QRTR_SLOT item;
        int got = 0;
        EnterCriticalSection(&b->QrtrLock);
        if (b->QrtrTail != b->QrtrHead) {
            item = b->QrtrQ[b->QrtrTail];
            b->QrtrTail = (b->QrtrTail + 1u) % DADA_MBIM_QRTR_Q_SLOTS;
            got = 1;
        }
        LeaveCriticalSection(&b->QrtrLock);

        if (got) {
            DADA_QMI_MSG q;
            if (DadaQmiDecode(item.Data, item.Len, &q) &&
                q.Flags == DADA_QMI_RESPONSE && q.TxnId == txn_id && q.MsgId == msg_id) {
                dm_u32 n = item.Len <= resp_cap ? item.Len : resp_cap;
                memcpy(resp_out, item.Data, n);
                if (resp_len_out) *resp_len_out = n;
                return 1;
            }
            continue;
        }

        DWORD now = GetTickCount();
        if ((int)(deadline - now) <= 0) break;
        DWORD rem = deadline - now;
        if (rem > 100u) rem = 100u;
        WaitForSingleObject(b->QrtrRxEvent, rem);
    }
    return 0;
}

static int mbim_qmi_transact(DADA_MBIM_BRIDGE *b, dm_u32 svc, dm_u16 msg_id,
                             const dm_u8 *req_qmi, dm_u32 req_len, dm_u16 txn_id,
                             dm_u8 *resp_out, dm_u32 resp_cap, dm_u32 *resp_len_out) {
    return mbim_qmi_transact_to(b, svc, msg_id, req_qmi, req_len, txn_id, resp_out, resp_cap, resp_len_out, 1200u);
}

static int wwan_send_mbim(DADA_MBIM_BRIDGE *b, const dm_u8 *data, dm_u32 len) {
    if (b->WwanDev == INVALID_HANDLE_VALUE || !data || len == 0u || len > DADA_WWAN_MBIM_MAX_FRAG) return 0;
    static DADA_WWAN_MBIM_MSG msg;
    msg.Length = len;
    msg.Flags = 0u;
    memcpy(msg.Data, data, len);
    DWORD ret = 0;
    return DeviceIoControl(b->WwanDev, DADA_WWAN_MBIM_TX_IOCTL,
                           &msg, (DWORD)(offsetof(DADA_WWAN_MBIM_MSG, Data) + len),
                           NULL, 0, &ret, NULL) ? 1 : 0;
}

/* ==================== QMI Cold-Boot Auto-Provision & State Refresh ==================== */

static void ensure_sim_provisioned(DADA_MBIM_BRIDGE *b, const dm_u8 *card_resp, dm_u32 card_rlen) {
    if (b->SimProvisioned) return;
    DADA_QMI_MSG q;
    if (!DadaQmiDecode(card_resp, card_rlen, &q)) return;

    dm_u16 gw_pri = 0xFFFFu;
    dm_u8 aid[32];
    dm_u8 aid_len = 0;
    dm_u32 cur = 0;
    DADA_QMI_TLV tlv;
    while (DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv)) {
        if (tlv.Type == 0x10u && tlv.Len >= 22u) {
            gw_pri = (dm_u16)((dm_u16)tlv.Val[0] | ((dm_u16)tlv.Val[1] << 8));
            const dm_u8 *p = tlv.Val + 9u; /* skip 4x u16 + num_slot */
            const dm_u8 *end = tlv.Val + tlv.Len;
            if (p + 6u <= end && p[5] >= 1u) {
                p += 6u; /* slot 0 header -> app 0 */
                if (p + 7u <= end) {
                    dm_u8 al = p[6];
                    if (al > 0u && al <= sizeof(aid) && p + 7u + al <= end) {
                        aid_len = al;
                        memcpy(aid, p + 7u, al);
                    }
                }
            }
        }
    }

    if (gw_pri != 0xFFFFu) {
        b->SimProvisioned = 1;
        return;
    }
    if (aid_len == 0u) return;

    dm_u8 req[128], resp[256];
    dm_u32 rlen = 0;
    dm_u16 txn = ++b->NextQmiTxn;
    dm_u8 sess_tlv[2] = { 0u /* PRIMARY_GW */, 1u /* ACTIVATE */ };
    dm_u8 app_tlv[2 + 32];
    app_tlv[0] = (dm_u8)((b->State.ActiveSlot < 2u ? b->State.ActiveSlot : 0u) + 1u);
    app_tlv[1] = aid_len;
    memcpy(app_tlv + 2u, aid, aid_len);

    dm_u32 pos = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, txn, 0x0038u);
    pos = DadaQmiAddTlv(req, sizeof(req), pos, 0x01u, sess_tlv, 2u);
    pos = DadaQmiAddTlv(req, sizeof(req), pos, 0x10u, app_tlv, (dm_u16)(2u + aid_len));
    DadaQmiFinish(req, pos);

    int ok = mbim_qmi_transact(b, DADA_QMI_SVC_UIM, 0x0038u, req, pos, txn, resp, sizeof(resp), &rlen);
    MBLOG lb = { { 0 }, 0 };
    ml_str(&lb, "MBIM_AUTO_PROVISION_SIM slot="); ml_u32(&lb, app_tlv[0]);
    ml_str(&lb, " aidLen="); ml_u32(&lb, aid_len);
    ml_str(&lb, " ok="); ml_u32(&lb, (dm_u32)ok);
    mb_log(b, lb.Buf);
    if (ok) b->SimProvisioned = 1;
}

static void refresh_modem_identity(DADA_MBIM_BRIDGE *b) {
    dm_u8 req[128], resp[1024];
    dm_u32 rlen = 0;
    dm_u16 txn;

    /* 1. DMS GET_REV */
    txn = ++b->NextQmiTxn;
    dm_u32 n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_DMS_GET_REV);
    if (mbim_qmi_transact(b, DADA_QMI_SVC_DMS, DADA_DMS_GET_REV, req, n, txn, resp, sizeof(resp), &rlen)) {
        DADA_DMS_INFO dms;
        if (DadaDmsDecodeStringResp(resp, rlen, DADA_DMS_GET_REV, &dms) && dms.Text[0]) {
            mb_strcpy(b->State.FirmwareInfo, sizeof(b->State.FirmwareInfo), dms.Text);
        }
    }

    /* 2. DMS GET_IDS -> IMEI */
    txn = ++b->NextQmiTxn;
    n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_DMS_GET_IDS);
    if (mbim_qmi_transact(b, DADA_QMI_SVC_DMS, DADA_DMS_GET_IDS, req, n, txn, resp, sizeof(resp), &rlen)) {
        char imei[32];
        if (DadaDmsDecodeImei(resp, rlen, imei, sizeof(imei)) && imei[0]) {
            mb_strcpy(b->State.DeviceId, sizeof(b->State.DeviceId), imei);
        }
    }

    /* 3. UIM READ_TRANSPARENT EF_ICCID (0x3F00 / 0x2FE2) */
    if (!b->State.SimIccId[0]) {
        static const dm_u8 kPathMf[2] = { 0x00u, 0x3Fu };
        txn = ++b->NextQmiTxn;
        n = DadaUimBuildReadTransparent(req, sizeof(req), txn, 0u /* Primary GW */, 0x2FE2u, kPathMf, 2u);
        if (mbim_qmi_transact(b, DADA_QMI_SVC_UIM, DADA_UIM_READ_TRANSPARENT, req, n, txn, resp, sizeof(resp), &rlen)) {
            dm_u8 ef[32];
            dm_u32 eflen = 0;
            if (DadaUimDecodeReadTransparent(resp, rlen, ef, sizeof(ef), &eflen) && eflen >= 8u) {
                DadaUimDecodeIccidBcd(ef, eflen, b->State.SimIccId, sizeof(b->State.SimIccId));
            }
        }
    }

    /* 4. UIM READ_TRANSPARENT EF_IMSI (0x3F00 0x7FFF / 0x6F07) */
    if (!b->State.SubscriberId[0]) {
        static const dm_u8 kPathAdf[4] = { 0x00u, 0x3Fu, 0xFFu, 0x7Fu };
        txn = ++b->NextQmiTxn;
        n = DadaUimBuildReadTransparent(req, sizeof(req), txn, 0u /* Primary GW */, 0x6F07u, kPathAdf, 4u);
        if (mbim_qmi_transact(b, DADA_QMI_SVC_UIM, DADA_UIM_READ_TRANSPARENT, req, n, txn, resp, sizeof(resp), &rlen)) {
            dm_u8 ef[32];
            dm_u32 eflen = 0;
            if (DadaUimDecodeReadTransparent(resp, rlen, ef, sizeof(ef), &eflen) && eflen >= 8u) {
                DadaUimDecodeImsiBcd(ef, eflen, b->State.SubscriberId, sizeof(b->State.SubscriberId));
            }
        }
    }
}

static void refresh_dynamic_state(DADA_MBIM_BRIDGE *b, int push_ind) {
    dm_u8 req[128], resp[1024], ind[512];
    dm_u32 rlen = 0;
    dm_u16 txn;

    dm_u32 old_ready = b->State.ReadyState;
    int old_had_id = (b->State.SimIccId[0] != '\0' && b->State.SubscriberId[0] != '\0') ? 1 : 0;
    dm_u32 old_sw = b->State.SwRadioState;
    dm_u32 old_reg = b->State.RegisterState;
    dm_u32 old_dc = b->State.DataClass;
    dm_u32 old_ps = b->State.PacketState;
    dm_u32 old_rssi = b->State.Rssi;
    dm_u32 old_s0 = b->State.SlotStates[0];
    dm_u32 old_s1 = b->State.SlotStates[1];

    /* 1. DMS Operating Mode (auto-online on cold boot unless user explicitly turned radio off) */
    txn = ++b->NextQmiTxn;
    dm_u32 n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_DMS_GET_OP_MODE);
    if (mbim_qmi_transact(b, DADA_QMI_SVC_DMS, DADA_DMS_GET_OP_MODE, req, n, txn, resp, sizeof(resp), &rlen)) {
        DADA_DMS_INFO dms;
        if (DadaDmsDecodeOpModeResp(resp, rlen, &dms) && dms.HasOperatingMode) {
            if (dms.OperatingMode != 0u && !b->UserRadioOff) {
                dm_u16 otxn = ++b->NextQmiTxn;
                dm_u32 on_n = DadaDmsBuildSetOpMode(req, sizeof(req), otxn, 0u);
                if (mbim_qmi_transact(b, DADA_QMI_SVC_DMS, DADA_DMS_SET_OP_MODE, req, on_n, otxn, resp, sizeof(resp), &rlen)) {
                    dms.OperatingMode = 0u;
                    mb_log(b, "MBIM_AUTO_ONLINE ok=1");
                }
            }
            b->State.SwRadioState = (dms.OperatingMode == 0u) ? 1u : 0u;
        }
    }

    /* 2. UIM Card Status + auto-provision primary USIM session on cold boot */
    txn = ++b->NextQmiTxn;
    n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_UIM_GET_CARD_STATUS);
    if (mbim_qmi_transact(b, DADA_QMI_SVC_UIM, DADA_UIM_GET_CARD_STATUS, req, n, txn, resp, sizeof(resp), &rlen)) {
        ensure_sim_provisioned(b, resp, rlen);
        DADA_UIM_CARD_STATUS uim;
        if (DadaUimDecodeCardStatus(resp, rlen, &uim)) {
            b->State.SlotCount = (uim.SlotCount >= 1u && uim.SlotCount <= 2u) ? uim.SlotCount : 2u;
            for (dm_u32 i = 0; i < 2u; i++) {
                if (i < uim.SlotCount && uim.CardState[i] == 1u) {
                    b->State.SlotStates[i] = (uim.AppCount[i] > 0u) ? DADA_MBIM_SLOT_ACTIVE : DADA_MBIM_SLOT_NOT_READY;
                } else {
                    b->State.SlotStates[i] = DADA_MBIM_SLOT_OFF_EMPTY;
                }
            }
            dm_u32 act = b->State.ActiveSlot < 2u ? b->State.ActiveSlot : 0u;
            if (b->State.SlotStates[act] == DADA_MBIM_SLOT_ACTIVE) {
                if (!b->State.SimIccId[0] || !b->State.SubscriberId[0]) {
                    refresh_modem_identity(b);
                }
                b->State.ReadyState = DADA_MBIM_READY_INITIALIZED;
            } else if (b->State.SlotStates[act] == DADA_MBIM_SLOT_NOT_READY) {
                b->State.ReadyState = DADA_MBIM_READY_OFF;
            } else {
                b->State.ReadyState = DADA_MBIM_READY_SIM_NOT_INS;
            }
        }
    }

    /* 3. NAS Serving System */
    txn = ++b->NextQmiTxn;
    n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_NAS_GET_SERVING_SYSTEM);
    if (mbim_qmi_transact(b, DADA_QMI_SVC_NAS, DADA_NAS_GET_SERVING_SYSTEM, req, n, txn, resp, sizeof(resp), &rlen)) {
        DADA_NAS_SERVING_SYSTEM ss;
        if (DadaNasDecodeServingSystem(resp, rlen, &ss)) {
            if (ss.RegState == 1u) {
                b->State.RegisterState = DADA_MBIM_REG_HOME;
            } else if (ss.RegState == 2u) {
                b->State.RegisterState = DADA_MBIM_REG_SEARCHING;
            } else if (ss.RegState == 3u) {
                b->State.RegisterState = DADA_MBIM_REG_DENIED;
            } else {
                b->State.RegisterState = DADA_MBIM_REG_DEREGISTERED;
            }
            b->State.PacketState = (ss.PsAttach == 1u) ? DADA_MBIM_PS_ATTACHED : DADA_MBIM_PS_DETACHED;
            dm_u32 dc = DADA_MBIM_DC_NONE;
            for (dm_u32 i = 0; i < ss.RadioIfCount && i < 8u; i++) {
                if (ss.RadioIf[i] == 12u) dc = DADA_MBIM_DC_5G_SA;
                else if (ss.RadioIf[i] == 8u && dc != DADA_MBIM_DC_5G_SA) dc = DADA_MBIM_DC_LTE;
            }
            b->State.DataClass = dc;
            b->State.FrequencyRange = (dc == DADA_MBIM_DC_5G_SA || dc == DADA_MBIM_DC_5G_NSA) ? 1u : 0u;
            if (ss.HasPlmn && ss.Mcc > 0u) {
                format_plmn(ss.Mcc, ss.Mnc, b->State.ProviderId, sizeof(b->State.ProviderId));
                mb_strcpy(b->State.ProviderName, sizeof(b->State.ProviderName),
                          DadaMbimProviderNameForPlmn(b->State.ProviderId));
                if (!b->State.Apn[0]) {
                    mb_strcpy(b->State.Apn, sizeof(b->State.Apn),
                              DadaMbimDefaultApnForPlmn(b->State.ProviderId));
                }
            }
        }
    }

    /* 4. NAS Signal Info */
    txn = ++b->NextQmiTxn;
    n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_NAS_GET_SIGNAL_INFO);
    if (mbim_qmi_transact(b, DADA_QMI_SVC_NAS, DADA_NAS_GET_SIGNAL_INFO, req, n, txn, resp, sizeof(resp), &rlen)) {
        DADA_NAS_SIGNAL_INFO sig;
        if (DadaNasDecodeSignalInfo(resp, rlen, &sig)) {
            if (sig.HasNr5g) {
                b->State.RsrpDbm = sig.Nr5gRsrp;
                b->State.SnrTenthDb = sig.Nr5gSnr;
                b->State.Rssi = DadaMbimRsrpToRssi(sig.Nr5gRsrp);
            } else if (sig.HasLte) {
                b->State.RsrpDbm = sig.LteRsrp;
                b->State.SnrTenthDb = 0;
                b->State.Rssi = DadaMbimRsrpToRssi(sig.LteRsrp);
            }
        }
    }

    if (!push_ind) return;

    dm_u32 ilen;
    if (b->State.SwRadioState != old_sw) {
        ilen = DadaMbimBuildIndRadioState(&b->State, ind, sizeof(ind));
        if (ilen) wwan_send_mbim(b, ind, ilen);
    }
    if (b->State.SlotStates[0] != old_s0) {
        ilen = DadaMbimBuildIndSlotStatus(&b->State, 0u, ind, sizeof(ind));
        if (ilen) wwan_send_mbim(b, ind, ilen);
    }
    if (b->State.SlotStates[1] != old_s1) {
        ilen = DadaMbimBuildIndSlotStatus(&b->State, 1u, ind, sizeof(ind));
        if (ilen) wwan_send_mbim(b, ind, ilen);
    }
    int now_has_id = (b->State.SimIccId[0] != '\0' && b->State.SubscriberId[0] != '\0') ? 1 : 0;
    if (b->State.ReadyState != old_ready || (now_has_id && !old_had_id)) {
        ilen = DadaMbimBuildIndSubscriberReady(&b->State, ind, sizeof(ind));
        if (ilen) wwan_send_mbim(b, ind, ilen);
    }
    if (b->State.RegisterState != old_reg || b->State.DataClass != old_dc) {
        ilen = DadaMbimBuildIndRegisterState(&b->State, ind, sizeof(ind));
        if (ilen) wwan_send_mbim(b, ind, ilen);
    }
    if (b->State.PacketState != old_ps || b->State.DataClass != old_dc) {
        ilen = DadaMbimBuildIndPacketService(&b->State, ind, sizeof(ind));
        if (ilen) wwan_send_mbim(b, ind, ilen);
    }
    if (b->State.Rssi != old_rssi) {
        ilen = DadaMbimBuildIndSignalState(&b->State, ind, sizeof(ind));
        if (ilen) wwan_send_mbim(b, ind, ilen);
    }
}

/* ==================== MBIM Action Callbacks ==================== */

static int mbim_op_set_radio(void *ctx, dm_u32 radio_on, DADA_MBIM_STATE *st) {
    DADA_MBIM_BRIDGE *b = (DADA_MBIM_BRIDGE *)ctx;
    b->UserRadioOff = radio_on ? 0 : 1;
    dm_u8 req[64], resp[256];
    dm_u32 rlen = 0;
    dm_u16 txn = ++b->NextQmiTxn;
    dm_u8 mode = radio_on ? 0u /* Online */ : 1u /* LPM */;
    dm_u32 n = DadaDmsBuildSetOpMode(req, sizeof(req), txn, mode);
    int ok = mbim_qmi_transact(b, DADA_QMI_SVC_DMS, DADA_DMS_SET_OP_MODE, req, n, txn, resp, sizeof(resp), &rlen);
    st->SwRadioState = radio_on ? 1u : 0u;
    MBLOG lb = { { 0 }, 0 };
    ml_str(&lb, "MBIM_SET_RADIO on="); ml_u32(&lb, radio_on);
    ml_str(&lb, " ok="); ml_u32(&lb, (dm_u32)ok);
    mb_log(b, lb.Buf);
    return ok;
}

static int mbim_op_connect(void *ctx, dm_u32 session_id, dm_u32 activate, const char *apn, dm_u32 ip_type, DADA_MBIM_STATE *st) {
    DADA_MBIM_BRIDGE *b = (DADA_MBIM_BRIDGE *)ctx;
    if (session_id != 0u) return 0;

    dm_u8 req[256], resp[1024];
    dm_u32 rlen = 0;
    dm_u16 txn;

    if (!activate) {
        DADA_WWAN_LINK_CFG lcfg;
        memset(&lcfg, 0, sizeof(lcfg));
        lcfg.Size = sizeof(lcfg);
        lcfg.LinkUp = 0u;
        DWORD ret = 0;
        DeviceIoControl(b->WwanDev, DADA_WWAN_SET_LINK_IOCTL, &lcfg, sizeof(lcfg), NULL, 0, &ret, NULL);
        if (b->ActivePdh) {
            txn = ++b->NextQmiTxn;
            dm_u32 n = DadaWdsBuildStopNet(req, sizeof(req), txn, b->ActivePdh);
            (void)mbim_qmi_transact(b, DADA_QMI_SVC_WDS, DADA_WDS_STOP_NET, req, n, txn, resp, sizeof(resp), &rlen);
            b->ActivePdh = 0u;
        }
        st->ActivationState = DADA_MBIM_ACT_DEACTIVATED;
        st->Ipv4HostOrder = 0u;
        mb_log(b, "MBIM_CONNECT deactivate ok");
        return 1;
    }

    const char *use_apn = (apn && apn[0]) ? apn : DadaMbimDefaultApnForPlmn(st->ProviderId);
    mb_strcpy(st->Apn, sizeof(st->Apn), use_apn);
    st->IpType = ip_type ? ip_type : 1u;

    /* 1. DPM OPEN_PORT (idempotent) + WDA SET_DATA_FORMAT (QMAP v5) */
    if (!b->WdaConfigured) {
        txn = ++b->NextQmiTxn;
        dm_u32 n = DadaDpmBuildOpenPort(req, sizeof(req), txn, DADA_WDA_EP_TYPE_EMBEDDED, 1u, 2u, 24u);
        (void)mbim_qmi_transact(b, DADA_QMI_SVC_DPM, DADA_DPM_OPEN_PORT, req, n, txn, resp, sizeof(resp), &rlen);

        txn = ++b->NextQmiTxn;
        n = DadaWdaBuildSetDataFormat(req, sizeof(req), txn, DADA_WDA_AGGR_QMAPV5, 7168u, 1u);
        if (mbim_qmi_transact(b, DADA_QMI_SVC_WDA, DADA_WDA_SET_DATA_FORMAT, req, n, txn, resp, sizeof(resp), &rlen)) {
            b->WdaConfigured = 1;
        }
    }

    /* 2. WDS BIND_MUX_DATA_PORT + SET_IP_FAMILY(4) + START_NETWORK_INTERFACE */
    txn = ++b->NextQmiTxn;
    dm_u32 n = DadaWdsBuildBindMux(req, sizeof(req), txn, 1u, 1u);
    (void)mbim_qmi_transact(b, DADA_QMI_SVC_WDS, DADA_WDS_BIND_MUX_DATA_PORT, req, n, txn, resp, sizeof(resp), &rlen);

    txn = ++b->NextQmiTxn;
    n = DadaWdsBuildSetIpFamily(req, sizeof(req), txn, 4u);
    (void)mbim_qmi_transact(b, DADA_QMI_SVC_WDS, DADA_WDS_SET_IP_FAMILY, req, n, txn, resp, sizeof(resp), &rlen);

    txn = ++b->NextQmiTxn;
    n = DadaWdsBuildStartNet(req, sizeof(req), txn, use_apn, 4u);
    DADA_WDS_START_RESP sr;
    memset(&sr, 0, sizeof(sr));
    int start_ok = 0;
    if (mbim_qmi_transact_to(b, DADA_QMI_SVC_WDS, DADA_WDS_START_NET, req, n, txn, resp, sizeof(resp), &rlen, 5000u) &&
        DadaWdsDecodeStartNet(resp, rlen, &sr)) {
        if (sr.QmiResult == 0u || sr.QmiError == 0x001Au /* NO_EFFECT = already connected */) {
            if (sr.PacketDataHandle) b->ActivePdh = sr.PacketDataHandle;
            start_ok = 1;
        }
    }

    /* 3. WDS GET_CURRENT_SETTINGS */
    DADA_WDS_SETTINGS ws;
    memset(&ws, 0, sizeof(ws));
    txn = ++b->NextQmiTxn;
    n = DadaWdsBuildGetSettings(req, sizeof(req), txn);
    int gs_tx = mbim_qmi_transact_to(b, DADA_QMI_SVC_WDS, DADA_WDS_GET_SETTINGS, req, n, txn, resp, sizeof(resp), &rlen, 2500u);
    int gs_dec = gs_tx ? DadaWdsDecodeSettings(resp, rlen, &ws) : 0;
    int got_ip = (gs_dec && ws.HasIpv4 && ws.Ipv4Addr != 0u) ? 1 : 0;

    if (!got_ip) {
        MBLOG lb = { { 0 }, 0 };
        ml_str(&lb, "MBIM_CONNECT FAILED apn="); ml_str(&lb, use_apn);
        ml_str(&lb, " startOk="); ml_u32(&lb, (dm_u32)start_ok);
        ml_str(&lb, " qmiRes="); ml_u32(&lb, sr.QmiResult);
        ml_str(&lb, " qmiErr="); ml_u32(&lb, sr.QmiError);
        ml_str(&lb, " gsTx="); ml_u32(&lb, (dm_u32)gs_tx);
        ml_str(&lb, " gsDec="); ml_u32(&lb, (dm_u32)gs_dec);
        ml_str(&lb, " gsLen="); ml_u32(&lb, rlen);
        mb_log(b, lb.Buf);
        st->ActivationState = DADA_MBIM_ACT_DEACTIVATED;
        return 0;
    }

    dm_u32 mask = 0, synth_gw = 0;
    dm_u8 pref = 30u;
    DadaWwanComputeSubnet(ws.Ipv4Addr, &mask, &synth_gw, &pref);
    st->ActivationState = DADA_MBIM_ACT_ACTIVATED;
    st->Ipv4HostOrder = ws.Ipv4Addr;
    st->Ipv4PrefixLen = pref;
    st->Ipv4GwHostOrder = (ws.Gateway && ws.Gateway != ws.Ipv4Addr) ? ws.Gateway : synth_gw;
    st->Ipv4Dns1HostOrder = ws.Dns1 ? ws.Dns1 : 0xDF050505u; /* 223.5.5.5 fallback */
    st->Ipv4Dns2HostOrder = ws.Dns2;
    st->Mtu = (ws.Mtu >= 576u && ws.Mtu <= 1500u) ? ws.Mtu : 1500u;

    /* 4. Bring up Raw IP QMAP link in dada_wwan.sys */
    DADA_WWAN_LINK_CFG lcfg;
    memset(&lcfg, 0, sizeof(lcfg));
    lcfg.Size = sizeof(lcfg);
    lcfg.LinkUp = 1u;
    lcfg.Ipv4HostOrder = st->Ipv4HostOrder;
    lcfg.GwHostOrder = st->Ipv4GwHostOrder;
    lcfg.Mtu = st->Mtu;
    lcfg.MuxId = 1u;
    lcfg.AggrProto = DADA_WDA_AGGR_QMAPV5;
    lcfg.SessionId = 0u;
    DWORD lret = 0;
    DeviceIoControl(b->WwanDev, DADA_WWAN_SET_LINK_IOCTL, &lcfg, sizeof(lcfg), NULL, 0, &lret, NULL);

    MBLOG lb = { { 0 }, 0 };
    ml_str(&lb, "MBIM_CONNECT OK apn="); ml_str(&lb, use_apn);
    ml_str(&lb, " ip="); ml_ipv4(&lb, st->Ipv4HostOrder);
    ml_str(&lb, "/"); ml_u32(&lb, st->Ipv4PrefixLen);
    ml_str(&lb, " gw="); ml_ipv4(&lb, st->Ipv4GwHostOrder);
    ml_str(&lb, " dns="); ml_ipv4(&lb, st->Ipv4Dns1HostOrder);
    ml_str(&lb, " mtu="); ml_u32(&lb, st->Mtu);
    mb_log(b, lb.Buf);
    return 1;
}

static int mbim_op_switch_slot(void *ctx, dm_u32 slot_index, DADA_MBIM_STATE *st) {
    DADA_MBIM_BRIDGE *b = (DADA_MBIM_BRIDGE *)ctx;
    dm_u8 req[64], resp[256];
    dm_u32 rlen = 0;
    dm_u16 txn = ++b->NextQmiTxn;
    dm_u32 n = DadaUimBuildSwitchSlot(req, sizeof(req), txn, 1u /* logical slot 1 */, slot_index + 1u);
    int ok = mbim_qmi_transact(b, DADA_QMI_SVC_UIM, DADA_UIM_SWITCH_SLOT, req, n, txn, resp, sizeof(resp), &rlen);
    if (ok) {
        st->ActiveSlot = slot_index;
        st->SimIccId[0] = '\0';
        st->SubscriberId[0] = '\0';
    }
    MBLOG lb = { { 0 }, 0 };
    ml_str(&lb, "MBIM_SWITCH_SLOT slot="); ml_u32(&lb, slot_index);
    ml_str(&lb, " ok="); ml_u32(&lb, (dm_u32)ok);
    mb_log(b, lb.Buf);
    return ok;
}

static void mbim_op_refresh_stats(void *ctx, DADA_MBIM_STATE *st) {
    DADA_MBIM_BRIDGE *b = (DADA_MBIM_BRIDGE *)ctx;
    if (b->WwanDev == INVALID_HANDLE_VALUE) return;
    DADA_WWAN_STATS ws;
    DWORD ret = 0;
    memset(&ws, 0, sizeof(ws));
    if (DeviceIoControl(b->WwanDev, DADA_WWAN_GET_STATS_IOCTL, NULL, 0, &ws, sizeof(ws), &ret, NULL)) {
        st->OutPackets = ws.TxIpv4Sent;
        st->OutOctets = ws.TxIpv4Sent * 512ULL;
        st->InPackets = ws.RxIpv4Delivered;
        st->InOctets = ws.RxIpv4Delivered * 512ULL;
        st->OutDiscards = (dm_u32)ws.TxDropped;
        st->InDiscards = (dm_u32)ws.RxDropped;
    }
}

static DWORD WINAPI wwansvc_refresh_thread(LPVOID param) {
    DADA_MBIM_BRIDGE *b = (DADA_MBIM_BRIDGE *)param;
    SC_HANDLE scm = OpenSCManagerW(NULL, NULL, SC_MANAGER_CONNECT);
    if (!scm) return 0;
    SC_HANDLE svc = OpenServiceW(scm, L"WwanSvc", SERVICE_STOP | SERVICE_START | SERVICE_QUERY_STATUS);
    if (svc) {
        SERVICE_STATUS ss;
        memset(&ss, 0, sizeof(ss));
        if (ControlService(svc, SERVICE_CONTROL_STOP, &ss)) {
            for (int i = 0; i < 40; i++) {
                if (WaitForSingleObject(b->StopEvent, 100) == WAIT_OBJECT_0) {
                    CloseServiceHandle(svc);
                    CloseServiceHandle(scm);
                    return 0;
                }
                if (QueryServiceStatus(svc, &ss) && ss.dwCurrentState == SERVICE_STOPPED) break;
            }
            BOOL ok = StartServiceW(svc, 0, NULL);
            if (b->Started) {
                MBLOG lb = { { 0 }, 0 };
                ml_str(&lb, "MBIM_WWANSVC_REFRESH startOk="); ml_u32(&lb, (dm_u32)ok);
                mb_log(b, lb.Buf);
            }
        }
        CloseServiceHandle(svc);
    }
    CloseServiceHandle(scm);
    return 0;
}

static void maybe_refresh_wwansvc_after_fallback(DADA_MBIM_BRIDGE *b) {
    if (b->WwanRefreshed || b->WwanDev == INVALID_HANDLE_VALUE || !b->State.DeviceId[0]) return;
    DADA_WWAN_STATS ws;
    DWORD ret = 0;
    memset(&ws, 0, sizeof(ws));
    if (DeviceIoControl(b->WwanDev, DADA_WWAN_GET_STATS_IOCTL, NULL, 0, &ws, sizeof(ws), &ret, NULL) &&
        ws.MbimFallback > 0u) {
        b->WwanRefreshed = 1;
        HANDLE th = CreateThread(NULL, 0, wwansvc_refresh_thread, b, 0, NULL);
        if (th) CloseHandle(th);
    }
}

/* ==================== Worker Thread ==================== */

static DWORD WINAPI mbim_thread_fn(LPVOID param) {
    DADA_MBIM_BRIDGE *b = (DADA_MBIM_BRIDGE *)param;
    static const DADA_MBIM_OPS kOps = {
        mbim_op_set_radio,
        mbim_op_connect,
        mbim_op_switch_slot,
        mbim_op_refresh_stats
    };
    static DADA_WWAN_MBIM_MSG rx_msg;
    static dm_u8 rsp_buf[DADA_WWAN_MBIM_MAX_FRAG];

    mb_log(b, "MBIM_BRIDGE thread started");

    while (WaitForSingleObject(b->StopEvent, 0) != WAIT_OBJECT_0) {
        if (b->WwanDev == INVALID_HANDLE_VALUE) {
            b->WwanDev = CreateFileW(DADA_WWAN_USER_PATH_W, GENERIC_READ | GENERIC_WRITE,
                                     FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
            if (b->WwanDev == INVALID_HANDLE_VALUE) {
                Sleep(500);
                continue;
            }
            DADA_WWAN_MBIM_ATTACH_REQ att = { 1u, 0u };
            DWORD aret = 0;
            BOOL aok = DeviceIoControl(b->WwanDev, DADA_WWAN_MBIM_ATTACH_IOCTL,
                                       &att, sizeof(att), NULL, 0, &aret, NULL);
            MBLOG lb = { { 0 }, 0 };
            ml_str(&lb, "MBIM_BRIDGE attached \\\\.\\DadaWwan ok="); ml_u32(&lb, (dm_u32)aok);
            mb_log(b, lb.Buf);

            /* Initial QMI pull & push full state snapshot to Windows WwanSvc */
            refresh_modem_identity(b);
            refresh_dynamic_state(b, 0);
            b->StateInitialized = 1;
            maybe_refresh_wwansvc_after_fallback(b);
            dm_u32 ilen;
            if ((ilen = DadaMbimBuildIndRadioState(&b->State, rsp_buf, sizeof(rsp_buf))) > 0u) wwan_send_mbim(b, rsp_buf, ilen);
            if ((ilen = DadaMbimBuildIndSlotStatus(&b->State, 0u, rsp_buf, sizeof(rsp_buf))) > 0u) wwan_send_mbim(b, rsp_buf, ilen);
            if ((ilen = DadaMbimBuildIndSlotStatus(&b->State, 1u, rsp_buf, sizeof(rsp_buf))) > 0u) wwan_send_mbim(b, rsp_buf, ilen);
            if ((ilen = DadaMbimBuildIndSubscriberReady(&b->State, rsp_buf, sizeof(rsp_buf))) > 0u) wwan_send_mbim(b, rsp_buf, ilen);
            if ((ilen = DadaMbimBuildIndRegisterState(&b->State, rsp_buf, sizeof(rsp_buf))) > 0u) wwan_send_mbim(b, rsp_buf, ilen);
            if ((ilen = DadaMbimBuildIndPacketService(&b->State, rsp_buf, sizeof(rsp_buf))) > 0u) wwan_send_mbim(b, rsp_buf, ilen);
            if ((ilen = DadaMbimBuildIndSignalState(&b->State, rsp_buf, sizeof(rsp_buf))) > 0u) wwan_send_mbim(b, rsp_buf, ilen);
        }

        DWORD last_poll = GetTickCount();
        while (WaitForSingleObject(b->StopEvent, 0) != WAIT_OBJECT_0 && b->WwanDev != INVALID_HANDLE_VALUE) {
            DADA_WWAN_MBIM_WAIT_REQ wreq = { 200u, 0u };
            DWORD got = 0;
            BOOL ok = DeviceIoControl(b->WwanDev, DADA_WWAN_MBIM_RX_IOCTL,
                                      &wreq, sizeof(wreq), &rx_msg, sizeof(rx_msg), &got, NULL);
            if (ok && rx_msg.Length >= 12u) {
                DWORD t0 = GetTickCount();
                dm_u32 mtype = (dm_u32)rx_msg.Data[0] | ((dm_u32)rx_msg.Data[1] << 8) |
                               ((dm_u32)rx_msg.Data[2] << 16) | ((dm_u32)rx_msg.Data[3] << 24);
                dm_u32 cid = (rx_msg.Length >= 40u)
                    ? ((dm_u32)rx_msg.Data[36] | ((dm_u32)rx_msg.Data[37] << 8) |
                       ((dm_u32)rx_msg.Data[38] << 16) | ((dm_u32)rx_msg.Data[39] << 24))
                    : 0u;
                dm_u32 ctype = (rx_msg.Length >= 44u)
                    ? ((dm_u32)rx_msg.Data[40] | ((dm_u32)rx_msg.Data[41] << 8) |
                       ((dm_u32)rx_msg.Data[42] << 16) | ((dm_u32)rx_msg.Data[43] << 24))
                    : 0u;

                /* Never block MBIM queries on slow QMI polls; reply instantly from cache.
                   Only fetch once if initial identity/state hasn't been populated yet. */
                if (!b->StateInitialized) {
                    refresh_modem_identity(b);
                    refresh_dynamic_state(b, 0);
                    b->StateInitialized = 1;
                }

                dm_u32 rlen = DadaMbimHandleMessage(&b->State, &kOps, b,
                                                    rx_msg.Data, rx_msg.Length,
                                                    rsp_buf, sizeof(rsp_buf));
                if (rlen > 0u) {
                    wwan_send_mbim(b, rsp_buf, rlen);
                }

                DWORD dt = GetTickCount() - t0;
                const char *sname = "OTH";
                int is_oth = 1;
                if (rx_msg.Length >= 36u) {
                    if (memcmp(rx_msg.Data + 20u, DADA_MBIM_UUID_BASIC_CONNECT, 16u) == 0) { sname = "BC"; is_oth = 0; }
                    else if (memcmp(rx_msg.Data + 20u, DADA_MBIM_UUID_SMS, 16u) == 0) { sname = "SMS"; is_oth = 0; }
                    else if (memcmp(rx_msg.Data + 20u, DADA_MBIM_UUID_MS_BC_EXT, 16u) == 0) { sname = "EXT"; is_oth = 0; }
                }
                dm_u32 rst = (rlen >= 44u && mtype == DADA_MBIM_COMMAND_MSG)
                    ? ((dm_u32)rsp_buf[40] | ((dm_u32)rsp_buf[41] << 8) | ((dm_u32)rsp_buf[42] << 16) | ((dm_u32)rsp_buf[43] << 24))
                    : 0u;
                MBLOG lb = { { 0 }, 0 };
                ml_str(&lb, "MBIM_CMD svc="); ml_str(&lb, sname);
                ml_str(&lb, " type="); ml_u32(&lb, mtype);
                ml_str(&lb, " cid="); ml_u32(&lb, cid);
                ml_str(&lb, " set="); ml_u32(&lb, ctype);
                ml_str(&lb, " st="); ml_u32(&lb, rst);
                ml_str(&lb, " rlen="); ml_u32(&lb, rlen);
                ml_str(&lb, " dt="); ml_u32(&lb, (dm_u32)dt);
                if (is_oth && rx_msg.Length >= 36u) {
                    ml_str(&lb, " uuid="); ml_hex(&lb, rx_msg.Data + 20u, 16u);
                }
                mb_log(b, lb.Buf);
            } else if (!ok) {
                DWORD err = GetLastError();
                if (err != ERROR_SEM_TIMEOUT && err != WAIT_TIMEOUT && err != ERROR_IO_PENDING) {
                    CloseHandle(b->WwanDev);
                    b->WwanDev = INVALID_HANDLE_VALUE;
                    break;
                }
            }

            DWORD now = GetTickCount();
            if ((now - last_poll) >= 5000u) {
                last_poll = now;
                if (!b->State.DeviceId[0] || !b->State.SimIccId[0] || !b->State.SubscriberId[0]) {
                    refresh_modem_identity(b);
                }
                refresh_dynamic_state(b, 1);
                maybe_refresh_wwansvc_after_fallback(b);
            }
        }
    }

    if (b->WwanDev != INVALID_HANDLE_VALUE) {
        DADA_WWAN_MBIM_ATTACH_REQ det = { 0u, 0u };
        DWORD dret = 0;
        DeviceIoControl(b->WwanDev, DADA_WWAN_MBIM_ATTACH_IOCTL, &det, sizeof(det), NULL, 0, &dret, NULL);
        CloseHandle(b->WwanDev);
        b->WwanDev = INVALID_HANDLE_VALUE;
    }
    if (b->OwnsModemTxDev && b->ModemTxDev != INVALID_HANDLE_VALUE) {
        CloseHandle(b->ModemTxDev);
        b->ModemTxDev = INVALID_HANDLE_VALUE;
        b->OwnsModemTxDev = 0;
    }
    mb_log(b, "MBIM_BRIDGE thread exiting");
    return 0;
}

int DadaMbimBridgeStart(DADA_MBIM_BRIDGE *b, HANDLE modem_dev, HANDLE stop_event, DADA_MBIM_LOG_FN log_fn) {
    if (!b || modem_dev == INVALID_HANDLE_VALUE) return 0;
    memset(b, 0, sizeof(*b));
    b->ModemDev = modem_dev;
    /* Open a dedicated handle to \\.\DadaModem so TX/SNAPSHOT IOCTLs never serialize
       behind the main thread's synchronous 100ms QRTR_RX_IOCTL FileObject lock. */
    b->ModemTxDev = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                                FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    b->OwnsModemTxDev = (b->ModemTxDev != INVALID_HANDLE_VALUE) ? 1 : 0;
    b->WwanDev = INVALID_HANDLE_VALUE;
    b->StopEvent = stop_event;
    b->LogFn = log_fn;
    b->NextQmiTxn = 500u;
    DadaMbimStateInit(&b->State);
    InitializeCriticalSection(&b->QrtrLock);
    b->QrtrRxEvent = CreateEventW(NULL, FALSE, FALSE, NULL);
    b->Started = 1;
    b->Thread = CreateThread(NULL, 0, mbim_thread_fn, b, 0, NULL);
    return b->Thread != NULL ? 1 : 0;
}

void DadaMbimBridgeStop(DADA_MBIM_BRIDGE *b) {
    if (!b || !b->Started) return;
    b->Started = 0;
    if (b->QrtrRxEvent) SetEvent(b->QrtrRxEvent);
    if (b->Thread) {
        WaitForSingleObject(b->Thread, 2500u);
        CloseHandle(b->Thread);
        b->Thread = NULL;
    }
    if (b->QrtrRxEvent) {
        CloseHandle(b->QrtrRxEvent);
        b->QrtrRxEvent = NULL;
    }
    DeleteCriticalSection(&b->QrtrLock);
}
