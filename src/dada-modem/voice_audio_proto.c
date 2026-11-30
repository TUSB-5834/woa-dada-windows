/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "voice_audio_proto.h"
#include <string.h>

static dm_u32 rd_u32(const dm_u8 *p) {
    return (dm_u32)p[0] | ((dm_u32)p[1] << 8) | ((dm_u32)p[2] << 16) | ((dm_u32)p[3] << 24);
}

static int sg_exists(const da_u32 *sgs, dm_u32 count, da_u32 sg) {
    for (dm_u32 i = 0; i < count; i++) {
        if (sgs[i] == sg) return 1;
    }
    return 0;
}

static int parse_spf_blob(
    const dm_u8 *data,
    dm_u32 len,
    int extract_tx_vol,
    da_u32 *sgs,
    dm_u32 *sg_count,
    da_u32 *tx_vols,
    dm_u32 *tx_vol_count
) {
    if (!data || len == 0u) return 0;
    dm_u32 off = 0u;
    while (off < len) {
        if (len - off < 16u) return 0;
        dm_u32 iid = rd_u32(data + off + 0u);
        dm_u32 pid = rd_u32(data + off + 4u);
        dm_u32 psz = rd_u32(data + off + 8u);
        dm_u32 aligned = (psz + 7u) & ~7u;
        if (aligned < psz || len - off - 16u < aligned) return 0;
        const dm_u8 *body = data + off + 16u;

        if (iid == 1u && pid == 0x08001001u) {
            /* APM_PARAM_ID_SUB_GRAPH_CONFIG: u32 count + [u32 sg_id, u32 num_props, props...] */
            if (psz < 4u) return 0;
            dm_u32 cnt = rd_u32(body);
            dm_u32 p = 4u;
            for (dm_u32 i = 0; i < cnt; i++) {
                if (psz - p < 8u) return 0;
                dm_u32 sg = rd_u32(body + p);
                dm_u32 props = rd_u32(body + p + 4u);
                p += 8u;
                if (sg < 0xB0000000u || sg > 0xBFFFFFFFu) return 0;
                if (sg_exists(sgs, *sg_count, sg)) return 0;
                if (*sg_count >= DADA_VOICE_MAX_SUBGRAPHS) return 0;
                sgs[(*sg_count)++] = sg;
                for (dm_u32 k = 0; k < props; k++) {
                    if (psz - p < 8u) return 0;
                    dm_u32 prop_sz = rd_u32(body + p + 4u);
                    p += 8u;
                    if (psz - p < prop_sz) return 0;
                    p += prop_sz;
                }
            }
            if (p != psz) return 0;
        } else if (extract_tx_vol && iid == 1u && pid == 0x08001002u) {
            /* APM_PARAM_ID_MODULES_LIST: u32 count + [u32 sg, u32 container, u32 nmods, [u32 mid, u32 iid]...] */
            if (psz < 4u) return 0;
            dm_u32 cnt = rd_u32(body);
            dm_u32 p = 4u;
            for (dm_u32 i = 0; i < cnt; i++) {
                if (psz - p < 12u) return 0;
                dm_u32 nmods = rd_u32(body + p + 8u);
                p += 12u;
                if (nmods > (psz - p) / 8u) return 0;
                for (dm_u32 m = 0; m < nmods; m++) {
                    dm_u32 mid = rd_u32(body + p);
                    dm_u32 miid = rd_u32(body + p + 4u);
                    p += 8u;
                    if (mid == 0x0700101Bu) { /* MODULE_ID_VOL_CTRL */
                        if (*tx_vol_count >= DADA_VOICE_MAX_TX_VOL_IIDS) return 0;
                        tx_vols[(*tx_vol_count)++] = miid;
                    }
                }
            }
            if (p != psz) return 0;
        }
        off += 16u + aligned;
    }
    return 1;
}

static int validate_param_stream(const dm_u8 *data, dm_u32 len) {
    dm_u32 off = 0u;
    while (off < len) {
        if (len - off < 16u) return 0;
        dm_u32 psz = rd_u32(data + off + 8u);
        dm_u32 aligned = (psz + 7u) & ~7u;
        if (aligned < psz || len - off - 16u < aligned) return 0;
        off += 16u + aligned;
    }
    return off == len ? 1 : 0;
}

static int append_persist_blob(
    const dm_u8 *blob,
    dm_u32 blob_len,
    const da_u32 *valid_sgs,
    dm_u32 valid_sg_count,
    DADA_AUDIO_VOICE_START_REQ *req,
    dm_u8 *dst,
    dm_u32 dst_cap,
    dm_u32 *dst_off,
    dm_u32 *aligned_used
) {
    dm_u32 off = 0u;
    while (off < blob_len) {
        if (blob_len - off < 8u) return 0;
        dm_u32 sg = rd_u32(blob + off);
        dm_u32 bsz = rd_u32(blob + off + 4u);
        off += 8u;
        if (bsz == 0u || bsz > blob_len - off) return 0;
        if (!sg_exists(valid_sgs, valid_sg_count, sg)) return 0;
        if (!validate_param_stream(blob + off, bsz)) return 0;
        if (req->PersistBlockCount >= DADA_VOICE_MAX_PERSIST_BLOCKS) return 0;
        dm_u32 ab = (bsz + 7u) & ~7u;
        if (ab < bsz || ab > DADA_AUDIO_VOICE_PERSIST_MAX - *aligned_used) return 0;
        if (bsz > dst_cap - *dst_off) return 0;
        memcpy(dst + *dst_off, blob + off, bsz);
        *dst_off += bsz;
        *aligned_used += ab;
        req->PersistBlockSizes[req->PersistBlockCount++] = bsz;
        req->PersistTotalBytes += bsz;
        off += bsz;
    }
    return off == blob_len ? 1 : 0;
}

dm_u32 DadaVoiceAudioPackStartReq(
    const DADA_VOICE_GRAPH_FILES *files,
    dm_u32 vsid,
    dm_u32 flags,
    dm_u32 route,
    dm_u32 mic_muted,
    dm_u32 rx_muted,
    dm_u32 volume_index,
    dm_u8 *out_buf,
    dm_u32 out_cap
) {
    if (!files || !out_buf || out_cap < sizeof(DADA_AUDIO_VOICE_START_REQ)) return 0u;
    if (!files->RxSpf || !files->RxSpfLen || !files->TxSpf || !files->TxSpfLen) return 0u;
    if (!files->RxConn || !files->RxConnLen || !files->TxConn || !files->TxConnLen) return 0u;

    DADA_AUDIO_VOICE_START_REQ req;
    memset(&req, 0, sizeof(req));
    req.Size = sizeof(req);
    req.Version = DADA_AUDIO_VOICE_ABI_VERSION;
    req.Vsid = vsid;
    req.Flags = flags;
    req.Route = (route == DADA_VOICE_ROUTE_HOST_DUPLEX) ? DADA_VOICE_ROUTE_HOST_DUPLEX
              : (route == DADA_VOICE_ROUTE_HOST_PCM)    ? DADA_VOICE_ROUTE_HOST_PCM
              : (route == DADA_VOICE_ROUTE_SPEAKER)     ? DADA_VOICE_ROUTE_SPEAKER
                                                        : DADA_VOICE_ROUTE_EARPIECE;
    req.MicMuted = mic_muted ? 1u : 0u;
    req.RxMuted = rx_muted ? 1u : 0u;
    req.VolumeIndex = volume_index ? volume_index : DADA_VOICE_DEFAULT_VOLUME_INDEX;

    dm_u32 sg_cnt = 0u, tx_vol_cnt = 0u;
    if (!parse_spf_blob(files->RxSpf, files->RxSpfLen, 0, req.Subgraphs, &sg_cnt, req.TxVolIids, &tx_vol_cnt)) {
        return 0u;
    }
    if (!parse_spf_blob(files->TxSpf, files->TxSpfLen, 1, req.Subgraphs, &sg_cnt, req.TxVolIids, &tx_vol_cnt)) {
        return 0u;
    }
    if (sg_cnt == 0u) return 0u;
    req.SubgraphCount = sg_cnt;
    req.TxVolCount = tx_vol_cnt;

    if (!validate_param_stream(files->RxConn, files->RxConnLen) ||
        !validate_param_stream(files->TxConn, files->TxConnLen)) {
        return 0u;
    }

    dm_u32 open_bytes = files->RxSpfLen + files->TxSpfLen + files->RxConnLen + files->TxConnLen;
    if (open_bytes > DADA_AUDIO_VOICE_OOB_MAX) return 0u;
    req.OpenBytes = open_bytes;

    dm_u32 cal_bytes = files->RxCalLen + files->TxCalLen;
    if (cal_bytes > DADA_AUDIO_VOICE_OOB_MAX) return 0u;
    if (files->RxCalLen && (!files->RxCal || !validate_param_stream(files->RxCal, files->RxCalLen))) return 0u;
    if (files->TxCalLen && (!files->TxCal || !validate_param_stream(files->TxCal, files->TxCalLen))) return 0u;
    req.CalBytes = cal_bytes;

    dm_u32 off = (dm_u32)sizeof(req);
    if (open_bytes > out_cap - off) return 0u;
    memcpy(out_buf + off, files->RxSpf, files->RxSpfLen);   off += files->RxSpfLen;
    memcpy(out_buf + off, files->TxSpf, files->TxSpfLen);   off += files->TxSpfLen;
    memcpy(out_buf + off, files->RxConn, files->RxConnLen); off += files->RxConnLen;
    memcpy(out_buf + off, files->TxConn, files->TxConnLen); off += files->TxConnLen;

    if (cal_bytes > out_cap - off) return 0u;
    if (files->RxCalLen) { memcpy(out_buf + off, files->RxCal, files->RxCalLen); off += files->RxCalLen; }
    if (files->TxCalLen) { memcpy(out_buf + off, files->TxCal, files->TxCalLen); off += files->TxCalLen; }

    dm_u32 aligned_used = 0u;
    if (files->RxPersistLen) {
        if (!files->RxPersist ||
            !append_persist_blob(files->RxPersist, files->RxPersistLen, req.Subgraphs, req.SubgraphCount,
                                 &req, out_buf, out_cap, &off, &aligned_used)) {
            return 0u;
        }
    }
    if (files->TxPersistLen) {
        if (!files->TxPersist ||
            !append_persist_blob(files->TxPersist, files->TxPersistLen, req.Subgraphs, req.SubgraphCount,
                                 &req, out_buf, out_cap, &off, &aligned_used)) {
            return 0u;
        }
    }

    memcpy(out_buf, &req, sizeof(req));
    return off;
}

DADA_VOICE_AUDIO_ACTION DadaVoiceAudioSelectAction(
    const DADA_VOICE_ALL_CALLS *calls,
    dm_u32 active_slot,
    int current_active,
    dm_u8 current_call_id,
    dm_u32 *vsid_out,
    dm_u8 *call_id_out
) {
    dm_u8 active_cid = 0u;
    if (calls) {
        for (dm_u32 i = 0; i < calls->Count && i < DADA_VOICE_MAX_CALLS; i++) {
            const DADA_VOICE_CALL_INFO *c = &calls->Calls[i];
            if (c->State == DADA_VOICE_STATE_CONVERSATION && c->CallId != 0u) {
                active_cid = c->CallId;
                break;
            }
        }
    }
    if (vsid_out) {
        *vsid_out = (active_slot == 1u) ? DADA_VOICE_VSID_SIM2 : DADA_VOICE_VSID_SIM1;
    }
    if (call_id_out) {
        *call_id_out = active_cid;
    }

    if (active_cid != 0u) {
        if (!current_active || current_call_id != active_cid) {
            return DADA_VOICE_AUDIO_ACT_START;
        }
        return DADA_VOICE_AUDIO_ACT_NONE;
    }
    return current_active ? DADA_VOICE_AUDIO_ACT_STOP : DADA_VOICE_AUDIO_ACT_NONE;
}
