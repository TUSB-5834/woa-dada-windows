/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "dada_audio_hw.h"

#ifdef _KERNEL_MODE
#define da_zero(p, n) RtlZeroMemory((p), (n))
#define da_copy(d, s, n) RtlCopyMemory((d), (s), (n))
#else
#include <string.h>
#define da_zero(p, n) memset((p), 0, (n))
#define da_copy(d, s, n) memcpy((d), (s), (n))
#endif

static void wr_u16(da_u8 *p, da_u16 v) {
    p[0] = (da_u8)(v & 0xFFu);
    p[1] = (da_u8)((v >> 8) & 0xFFu);
}

static void wr_u32(da_u8 *p, da_u32 v) {
    p[0] = (da_u8)(v & 0xFFu);
    p[1] = (da_u8)((v >> 8) & 0xFFu);
    p[2] = (da_u8)((v >> 16) & 0xFFu);
    p[3] = (da_u8)((v >> 24) & 0xFFu);
}

static da_u32 bswap32_val(da_u32 v) {
    return ((v & 0x000000FFu) << 24) |
           ((v & 0x0000FF00u) << 8)  |
           ((v & 0x00FF0000u) >> 8)  |
           ((v & 0xFF000000u) >> 24);
}

/* On Qualcomm SM8750 TLMM (pinctrl-msm.c:232-241, pinctrl-sm8750.c:41-42):
 *   BIT(11) = egpio_present, BIT(12) = egpio_enable.
 *   Setting BIT(12) claims APPS TLMM ownership of an eGPIO-capable pin (e.g. gpio107/108);
 *   clearing BIT(12) delegates the pin to LPI eGPIO. */
da_u32 DadaTlmmClaimOutputCtl(da_u32 orig_ctl, da_u32 drive_ma) {
    da_u32 drv = drive_ma >= 2u ? ((drive_ma / 2u) - 1u) & 7u : 0u;
    da_u32 ctl = (orig_ctl & ~(DADA_TLMM_EGPIO_ENABLE | 0x3FFu)) | DADA_TLMM_OE | (drv << 6);
    if ((orig_ctl & DADA_TLMM_EGPIO_PRESENT) != 0u) {
        ctl |= DADA_TLMM_EGPIO_ENABLE;
    }
    return ctl;
}

da_u32 DadaTlmmMuxCtl(da_u32 orig_ctl, da_u32 func, da_u32 drive_ma, da_u32 pull) {
    da_u32 drv = drive_ma >= 2u ? ((drive_ma / 2u) - 1u) & 7u : 0u;
    da_u32 ctl = (orig_ctl & ~(DADA_TLMM_EGPIO_ENABLE | 0x3FFu)) |
                 ((func & 0xFu) << 2) |
                 (drv << 6) |
                 (pull & 3u);
    if ((orig_ctl & DADA_TLMM_EGPIO_PRESENT) != 0u) {
        ctl |= DADA_TLMM_EGPIO_ENABLE;
    }
    return ctl;
}

int DadaCs35l43IsValidDevId(da_u32 devid) {
    da_u32 lo = devid & DADA_CS35L43_DEVID_MASK;
    da_u32 hi = (devid >> 4) & DADA_CS35L43_DEVID_MASK;
    return (lo == DADA_CS35L42_DEVID_EXPECTED || lo == DADA_CS35L43_DEVID_EXPECTED ||
            hi == DADA_CS35L42_DEVID_EXPECTED || hi == DADA_CS35L43_DEVID_EXPECTED) ? 1 : 0;
}

/* CS35L43 AMP_CTRL PCM volume uses 11-bit two's-complement 0.25 dB steps:
 *   0x000 = 0.0 dB, 0x7FC = -1.0 dB, 0x400 = mute (-102 dB floor at 0x4CF).
 * Never allow > 0 dB (+boost) without Halo speaker-protection firmware. */
da_u32 DadaCs35l43EncodeDigVolRaw(da_i32 quarter_db) {
    if (quarter_db > 0) quarter_db = 0;
    if (quarter_db < -408) return 0x400u; /* hardware mute code */
    return (da_u32)quarter_db & 0x7FFu;
}

da_u32 DadaCs35l43EncodeAmpCtrl(da_u32 orig_val, da_i32 quarter_db) {
    da_u32 raw = DadaCs35l43EncodeDigVolRaw(quarter_db);
    return (orig_val & ~0x00003FF8u) | (raw << 3);
}

da_u32 DadaCs35l43EncodeAmpGain(da_u32 orig_val, da_u32 gain_db) {
    if (gain_db > DADA_CS35L43_MAX_SAFE_GAIN_DB) {
        gain_db = DADA_CS35L43_MAX_SAFE_GAIN_DB;
    }
    return (orig_val & ~0x000003E0u) | ((gain_db & 0x1Fu) << 5);
}

void DadaCs35l43PackBeWrite(da_u32 reg, da_u32 val, da_u32 words_out[2]) {
    words_out[0] = bswap32_val(reg);
    words_out[1] = bswap32_val(val);
}

da_i32 DadaAudioDbToGainQ30(da_i32 db_q16) {
    if (db_q16 >= 0) return DADA_GAIN_UNITY;
    if (db_q16 <= DADA_VOLUME_MIN) return 0;
    da_i64 gain = DADA_GAIN_UNITY;
    da_i32 steps = (-db_q16) / DADA_VOLUME_STEP;
    for (da_i32 i = 0; i < steps; i++) {
        /* 10^(-0.5 / 20) * 2^31 = 2027355295 */
        gain = (gain * 2027355295LL + 1073741824LL) >> 31;
    }
    return (da_i32)gain;
}

void DadaAudioScalePcm16WithPeaks(
    da_u8 *pcm_le,
    da_u32 bytes,
    const da_i32 gains_q30[2],
    da_u32 *raw_peak_out,
    da_u32 *scaled_peak_out
) {
    da_u32 raw_pk = 0u, scl_pk = 0u;
    for (da_u32 i = 0; i + 4u <= bytes; i += 4u) {
        for (da_u32 ch = 0; ch < 2u; ch++) {
            da_u32 off = i + ch * 2u;
            da_i32 sample = (da_i32)(da_i16)((da_u16)pcm_le[off] | ((da_u16)pcm_le[off + 1u] << 8));
            da_u32 raw_abs = (da_u32)(sample < 0 ? -sample : sample);
            if (raw_abs > raw_pk) raw_pk = raw_abs;

            da_i64 prod = (da_i64)sample * (da_i64)gains_q30[ch];
            da_i64 scaled = (prod >= 0LL)
                ? (da_i64)((da_u64)prod >> 30)
                : -(da_i64)((da_u64)(-prod) >> 30);
            if (scaled > 32767LL) scaled = 32767LL;
            if (scaled < -32768LL) scaled = -32768LL;
            da_i32 out_s = (da_i32)scaled;
            da_u32 scl_abs = (da_u32)(out_s < 0 ? -out_s : out_s);
            if (scl_abs > scl_pk) scl_pk = scl_abs;
            wr_u16(pcm_le + off, (da_u16)(da_i16)out_s);
        }
    }
    if (raw_peak_out) *raw_peak_out = raw_pk;
    if (scaled_peak_out) *scaled_peak_out = scl_pk;
}

void DadaAudioScalePcm16(da_u8 *pcm_le, da_u32 bytes, const da_i32 gains_q30[2]) {
    DadaAudioScalePcm16WithPeaks(pcm_le, bytes, gains_q30, (da_u32 *)0, (da_u32 *)0);
}

void DadaArBuildGprHeader(
    da_u8 *pkt,
    da_u32 pkt_size,
    da_u32 src_port,
    da_u32 dst_port,
    da_u32 token,
    da_u32 opcode
) {
    /* Word 0: version=0 (bits 3:0), hdr_size=6 dwords (bits 7:4), pkt_size (bits 31:8) */
    wr_u32(pkt + 0, (pkt_size << 8) | 0x60u);
    /* Word 1: dest_domain (bits 7:0), src_domain (bits 15:8), reserved=0 */
    wr_u32(pkt + 4, DADA_GPR_DOMAIN_ADSP | (DADA_GPR_DOMAIN_APPS << 8));
    wr_u32(pkt + 8, src_port);
    wr_u32(pkt + 12, dst_port);
    wr_u32(pkt + 16, token);
    wr_u32(pkt + 20, opcode);
}

static void build_inline_apm_cmd(
    da_u8 *pkt,
    da_u32 payload_size,
    da_u32 src_port,
    da_u32 dst_port,
    da_u32 token,
    da_u32 opcode
) {
    da_u32 total = DADA_GPR_HDR_BYTES + DADA_APM_CMD_HDR_BYTES + payload_size;
    da_zero(pkt, total);
    DadaArBuildGprHeader(pkt, total, src_port, dst_port, token, opcode);
    wr_u32(pkt + 24, 0u);
    wr_u32(pkt + 28, 0u);
    wr_u32(pkt + 32, 0u);
    wr_u32(pkt + 36, payload_size);
}

da_u32 DadaArBuildOobCmdPacket(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 dst_port,
    da_u32 token,
    da_u32 opcode,
    da_u64 payload_dsp_addr,
    da_u32 mem_map_handle,
    da_u32 payload_size
) {
    const da_u32 total = DADA_GPR_HDR_BYTES + DADA_APM_CMD_HDR_BYTES;
    da_zero(pkt, total);
    DadaArBuildGprHeader(pkt, total, src_port, dst_port, token, opcode);
    wr_u32(pkt + 24, (da_u32)payload_dsp_addr);
    wr_u32(pkt + 28, (da_u32)(payload_dsp_addr >> 32));
    wr_u32(pkt + 32, mem_map_handle);
    wr_u32(pkt + 36, payload_size);
    return total;
}

da_u32 DadaArBuildGetSpfState(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token
) {
    da_zero(pkt, DADA_GPR_HDR_BYTES);
    DadaArBuildGprHeader(pkt, DADA_GPR_HDR_BYTES, src_port, DADA_GPR_PORT_APM, token, DADA_APM_CMD_GET_SPF_STATE);
    return DADA_GPR_HDR_BYTES;
}

da_u32 DadaArBuildMapRegions(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    da_u64 dsp_addr,
    da_u32 byte_size
) {
    const da_u32 total = DADA_GPR_HDR_BYTES + 20u;
    da_zero(pkt, total);
    DadaArBuildGprHeader(pkt, total, src_port, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SHARED_MEM_MAP_REGIONS);
    wr_u16(pkt + 24, 3u); /* APM_MEMORY_MAP_SHMEM8_4K_POOL */
    wr_u16(pkt + 26, 1u); /* num_regions = 1 */
    wr_u32(pkt + 28, 0u); /* property_flag = physical/IOVA */
    wr_u32(pkt + 32, (da_u32)dsp_addr);
    wr_u32(pkt + 36, (da_u32)(dsp_addr >> 32));
    wr_u32(pkt + 40, (byte_size + 4095u) & ~4095u);
    return total;
}

da_u32 DadaArBuildUnmapRegions(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    da_u32 mem_map_handle
) {
    const da_u32 total = DADA_GPR_HDR_BYTES + 4u;
    da_zero(pkt, total);
    DadaArBuildGprHeader(pkt, total, src_port, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SHARED_MEM_UNMAP_REGIONS);
    wr_u32(pkt + 24, mem_map_handle);
    return total;
}

da_u32 DadaArBuildPrmClk(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    int enable,
    da_u32 clock_id,
    da_u32 freq_hz,
    da_u32 attri
) {
    da_u32 payload_size = enable ? 36u : 24u;
    build_inline_apm_cmd(
        pkt, payload_size, src_port, DADA_GPR_PORT_PRM, token,
        enable ? DADA_PRM_CMD_REQUEST_HW_RSC : DADA_PRM_CMD_RELEASE_HW_RSC
    );
    da_u8 *p = pkt + 40;
    wr_u32(p + 0, DADA_GPR_PORT_PRM); /* module_instance_id = PRM (2) */
    wr_u32(p + 4, 0x0800102Cu);       /* PARAM_ID_RSC_AUDIO_HW_CLK */
    wr_u32(p + 8, payload_size - 16u);
    wr_u32(p + 12, 0u);
    wr_u32(p + 16, 1u);               /* num_clock_id = 1 */
    wr_u32(p + 20, clock_id);
    if (enable) {
        wr_u32(p + 24, freq_hz);
        wr_u32(p + 28, attri);
        wr_u32(p + 32, 0u);           /* clock_root = 0 */
    }
    return 40u + payload_size;
}

da_u32 DadaArBuildPrmHwCore(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    int enable,
    da_u32 param_id,
    da_u32 core_id
) {
    const da_u32 payload_size = 20u;
    build_inline_apm_cmd(
        pkt, payload_size, src_port, DADA_GPR_PORT_PRM, token,
        enable ? DADA_PRM_CMD_REQUEST_HW_RSC : DADA_PRM_CMD_RELEASE_HW_RSC
    );
    da_u8 *p = pkt + 40;
    wr_u32(p + 0, DADA_GPR_PORT_PRM);
    wr_u32(p + 4, param_id);
    wr_u32(p + 8, 4u);
    wr_u32(p + 12, 0u);
    wr_u32(p + 16, core_id);
    return 40u + payload_size;
}

da_u32 DadaArBuildGraphMgmt(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    da_u32 opcode,
    const da_u32 *subgraphs,
    da_u32 num_subgraphs
) {
    da_u32 raw = 16u + 4u + 4u * num_subgraphs;
    da_u32 payload_size = (raw + 7u) & ~7u;
    build_inline_apm_cmd(pkt, payload_size, src_port, DADA_GPR_PORT_APM, token, opcode);
    da_u8 *p = pkt + 40;
    wr_u32(p + 0, DADA_GPR_PORT_APM);
    wr_u32(p + 4, 0x08001005u); /* APM_PARAM_ID_SUB_GRAPH_LIST */
    wr_u32(p + 8, payload_size - 16u);
    wr_u32(p + 12, 0u);
    wr_u32(p + 16, num_subgraphs);
    for (da_u32 i = 0; i < num_subgraphs; i++) {
        wr_u32(p + 20u + i * 4u, subgraphs[i]);
    }
    return 40u + payload_size;
}

typedef struct {
    da_u32 sg_id, perf, dir, sid;
    da_u32 cont_id, cap_id, pos, stack, domain;
} AR_SG_CONT_SPEC;

typedef struct {
    da_u32 sg_idx;
    da_u32 module_id;
    da_u32 instance_id;
    da_u32 max_ip;
    da_u32 max_op;
} AR_MOD_SPEC;

typedef struct {
    da_u32 src_iid, src_port, dst_iid, dst_port;
} AR_CONN_SPEC;

static da_u32 build_graph_open_payload(
    da_u8 *buf,
    da_u32 cap,
    const AR_SG_CONT_SPEC *sgs,
    da_u32 num_sgs,
    const AR_MOD_SPEC *mods,
    da_u32 num_mods,
    const AR_CONN_SPEC *conns,
    da_u32 num_conns
) {
    da_u32 sg_sz = (20u + num_sgs * 44u + 7u) & ~7u;
    da_u32 cont_sz = (20u + num_sgs * 60u + 7u) & ~7u;
    da_u32 ml_raw = 20u + num_sgs * 12u + num_mods * 8u;
    da_u32 ml_sz = (ml_raw + 7u) & ~7u;
    da_u32 mp_sz = (20u + num_mods * 24u + 7u) & ~7u;
    da_u32 mc_sz = (20u + num_conns * 16u + 7u) & ~7u;
    da_u32 total = sg_sz + cont_sz + ml_sz + mp_sz + mc_sz;
    if (!buf || cap < total) return 0u;

    da_zero(buf, total);
    da_u8 *p = buf;

    /* 1. APM_PARAM_ID_SUB_GRAPH_CONFIG (0x08001001) */
    wr_u32(p + 0, DADA_GPR_PORT_APM);
    wr_u32(p + 4, 0x08001001u);
    wr_u32(p + 8, sg_sz - 16u);
    wr_u32(p + 16, num_sgs);
    for (da_u32 i = 0; i < num_sgs; i++) {
        da_u8 *s = p + 20u + i * 44u;
        wr_u32(s + 0, sgs[i].sg_id);
        wr_u32(s + 4, 3u);
        wr_u32(s + 8, 0x0800100Eu); wr_u32(s + 12, 4u); wr_u32(s + 16, sgs[i].perf);
        wr_u32(s + 20, 0x0800100Fu); wr_u32(s + 24, 4u); wr_u32(s + 28, sgs[i].dir);
        wr_u32(s + 32, 0x08001010u); wr_u32(s + 36, 4u); wr_u32(s + 40, sgs[i].sid);
    }
    p += sg_sz;

    /* 2. APM_PARAM_ID_CONTAINER_CONFIG (0x08001000): struct apm_container_obj is 15 u32s = 60 bytes */
    wr_u32(p + 0, DADA_GPR_PORT_APM);
    wr_u32(p + 4, 0x08001000u);
    wr_u32(p + 8, cont_sz - 16u);
    wr_u32(p + 16, num_sgs);
    for (da_u32 i = 0; i < num_sgs; i++) {
        da_u8 *c = p + 20u + i * 60u;
        wr_u32(c + 0, sgs[i].cont_id);
        wr_u32(c + 4, 4u);
        wr_u32(c + 8, 0x08001011u);  wr_u32(c + 12, 8u); wr_u32(c + 16, 1u); wr_u32(c + 20, sgs[i].cap_id);
        wr_u32(c + 24, 0x08001012u); wr_u32(c + 28, 4u); wr_u32(c + 32, sgs[i].pos);
        wr_u32(c + 36, 0x08001013u); wr_u32(c + 40, 4u); wr_u32(c + 44, sgs[i].stack);
        wr_u32(c + 48, 0x08001014u); wr_u32(c + 52, 4u); wr_u32(c + 56, sgs[i].domain);
    }
    p += cont_sz;

    /* 3. APM_PARAM_ID_MODULE_LIST (0x08001002) */
    wr_u32(p + 0, DADA_GPR_PORT_APM);
    wr_u32(p + 4, 0x08001002u);
    wr_u32(p + 8, ml_sz - 16u);
    wr_u32(p + 16, num_sgs);
    da_u32 cur = 20u;
    for (da_u32 i = 0; i < num_sgs; i++) {
        da_u32 cnt = 0u;
        for (da_u32 m = 0; m < num_mods; m++) {
            if (mods[m].sg_idx == i) cnt++;
        }
        wr_u32(p + cur + 0, sgs[i].sg_id);
        wr_u32(p + cur + 4, sgs[i].cont_id);
        wr_u32(p + cur + 8, cnt);
        cur += 12u;
        for (da_u32 m = 0; m < num_mods; m++) {
            if (mods[m].sg_idx != i) continue;
            wr_u32(p + cur + 0, mods[m].module_id);
            wr_u32(p + cur + 4, mods[m].instance_id);
            cur += 8u;
        }
    }
    p += ml_sz;

    /* 4. APM_PARAM_ID_MODULE_PROP (0x08001003) */
    wr_u32(p + 0, DADA_GPR_PORT_APM);
    wr_u32(p + 4, 0x08001003u);
    wr_u32(p + 8, mp_sz - 16u);
    wr_u32(p + 16, num_mods);
    for (da_u32 m = 0; m < num_mods; m++) {
        da_u8 *mp = p + 20u + m * 24u;
        wr_u32(mp + 0, mods[m].instance_id);
        wr_u32(mp + 4, 1u);
        wr_u32(mp + 8, 0x08001015u); /* APM_MODULE_PROP_ID_PORT_INFO */
        wr_u32(mp + 12, 8u);
        wr_u32(mp + 16, mods[m].max_ip);
        wr_u32(mp + 20, mods[m].max_op);
    }
    p += mp_sz;

    /* 5. APM_PARAM_ID_MODULE_CONN (0x08001004) */
    wr_u32(p + 0, DADA_GPR_PORT_APM);
    wr_u32(p + 4, 0x08001004u);
    wr_u32(p + 8, mc_sz - 16u);
    wr_u32(p + 16, num_conns);
    for (da_u32 k = 0; k < num_conns; k++) {
        da_u8 *mc = p + 20u + k * 16u;
        wr_u32(mc + 0, conns[k].src_iid);
        wr_u32(mc + 4, conns[k].src_port);
        wr_u32(mc + 8, conns[k].dst_iid);
        wr_u32(mc + 12, conns[k].dst_port);
    }

    return total;
}

/* Exact playback graph from Xiaomi-dada-tplg.bin: stream0 (0x4001) -> Secondary MI2S SD1 device18 (0x4002) */
da_u32 DadaArBuildGraphOpenPlaybackPayload(da_u8 *oob_buf, da_u32 cap) {
    static const AR_SG_CONT_SPEC kSgs[2] = {
        { DADA_SG_PLAY_STREAM, 2u, 2u, 1u, DADA_SG_PLAY_STREAM, 0x0B001001u, 1u, 0x2000u, 2u },
        { DADA_SG_PLAY_DEVICE, 2u, 1u, 1u, DADA_SG_PLAY_DEVICE, 0x0B001001u, 1u, 0x2000u, 2u }
    };
    static const AR_MOD_SPEC kMods[8] = {
        { 0u, 0x07001000u, DADA_IID_PLAY_WR_EP,    0u, 1u }, /* WR_SHARED_MEM_EP */
        { 0u, 0x07001005u, DADA_IID_PLAY_PCM_DEC,  1u, 1u }, /* PCM_DEC */
        { 0u, 0x07001003u, DADA_IID_PLAY_PCM_CNV,  1u, 1u }, /* PCM_CNV */
        { 0u, 0x0700101Bu, DADA_IID_PLAY_VOL_CTRL, 1u, 1u }, /* VOL_CTRL */
        { 0u, 0x07001015u, DADA_IID_PLAY_MFC,      1u, 1u }, /* MFC */
        { 0u, 0x0700101Au, DADA_IID_PLAY_LOG_FE,   1u, 1u }, /* DATA_LOGGING FE */
        { 1u, 0x0700101Au, DADA_IID_PLAY_LOG_BE,   1u, 1u }, /* DATA_LOGGING BE */
        { 1u, 0x0700100Au, DADA_IID_PLAY_I2S_SINK, 1u, 0u }  /* I2S_SINK (Secondary MI2S SD1) */
    };
    static const AR_CONN_SPEC kConns[7] = {
        { DADA_IID_PLAY_LOG_FE,   1u, DADA_IID_PLAY_LOG_BE,   2u },
        { DADA_IID_PLAY_WR_EP,    1u, DADA_IID_PLAY_PCM_DEC,  2u },
        { DADA_IID_PLAY_PCM_DEC,  1u, DADA_IID_PLAY_PCM_CNV,  2u },
        { DADA_IID_PLAY_PCM_CNV,  1u, DADA_IID_PLAY_VOL_CTRL, 2u },
        { DADA_IID_PLAY_VOL_CTRL, 1u, DADA_IID_PLAY_MFC,      2u },
        { DADA_IID_PLAY_MFC,      1u, DADA_IID_PLAY_LOG_FE,   2u },
        { DADA_IID_PLAY_LOG_BE,   1u, DADA_IID_PLAY_I2S_SINK, 2u }
    };
    return build_graph_open_payload(oob_buf, cap, kSgs, 2u, kMods, 8u, kConns, 7u);
}

/* Exact capture graph from Xiaomi-dada-tplg.bin: TX_CODEC_DMA_TX_3 device120 (0x4009) -> stream1 (0x4003) */
da_u32 DadaArBuildGraphOpenCapturePayload(da_u8 *oob_buf, da_u32 cap) {
    static const AR_SG_CONT_SPEC kSgs[2] = {
        { DADA_SG_CAP_DEVICE, 2u, 1u, 2u, DADA_SG_CAP_DEVICE, 0x0B001001u, 4u, 0x2000u, 2u },
        { DADA_SG_CAP_STREAM, 2u, 1u, 2u, DADA_SG_CAP_STREAM, 0x0B001001u, 4u, 0x2000u, 2u }
    };
    static const AR_MOD_SPEC kMods[7] = {
        { 0u, 0x07001024u, DADA_IID_CAP_CDMA_SRC, 0u, 1u }, /* CODEC_DMA_SOURCE */
        { 0u, 0x0700101Au, DADA_IID_CAP_LOG_BE,   1u, 1u }, /* DATA_LOGGING BE */
        { 1u, 0x0700101Au, DADA_IID_CAP_LOG_FE,   1u, 1u }, /* DATA_LOGGING FE */
        { 1u, 0x07001015u, DADA_IID_CAP_MFC,      1u, 1u }, /* MFC */
        { 1u, 0x07001003u, DADA_IID_CAP_PCM_CNV,  1u, 1u }, /* PCM_CNV */
        { 1u, 0x07001004u, DADA_IID_CAP_PCM_ENC,  1u, 1u }, /* PCM_ENC */
        { 1u, 0x07001001u, DADA_IID_CAP_RD_EP,    1u, 0u }  /* RD_SHARED_MEM_EP */
    };
    static const AR_CONN_SPEC kConns[6] = {
        { DADA_IID_CAP_LOG_BE,   1u, DADA_IID_CAP_LOG_FE,  2u },
        { DADA_IID_CAP_CDMA_SRC, 1u, DADA_IID_CAP_LOG_BE,  2u },
        { DADA_IID_CAP_LOG_FE,   1u, DADA_IID_CAP_MFC,     2u },
        { DADA_IID_CAP_MFC,      1u, DADA_IID_CAP_PCM_CNV, 2u },
        { DADA_IID_CAP_PCM_CNV,  1u, DADA_IID_CAP_PCM_ENC, 2u },
        { DADA_IID_CAP_PCM_ENC,  1u, DADA_IID_CAP_RD_EP,   2u }
    };
    return build_graph_open_payload(oob_buf, cap, kSgs, 2u, kMods, 7u, kConns, 6u);
}

/* Inline APM_CMD_GRAPH_OPEN matching dada_linux audioreach.c:536 (mem_map_handle=0, payload_address=0). */
da_u32 DadaArBuildGraphOpenPlayback(da_u8 *pkt, da_u32 cap, da_u32 token) {
    if (!pkt || cap < 800u) return 0u;
    da_u32 payload_size = DadaArBuildGraphOpenPlaybackPayload(pkt + 40u, cap - 40u);
    if (payload_size == 0u) return 0u;
    da_zero(pkt, 40u);
    DadaArBuildGprHeader(pkt, 40u + payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_GRAPH_OPEN);
    wr_u32(pkt + 36u, payload_size);
    return 40u + payload_size;
}

da_u32 DadaArBuildGraphOpenCapture(da_u8 *pkt, da_u32 cap, da_u32 token) {
    if (!pkt || cap < 768u) return 0u;
    da_u32 payload_size = DadaArBuildGraphOpenCapturePayload(pkt + 40u, cap - 40u);
    if (payload_size == 0u) return 0u;
    da_zero(pkt, 40u);
    DadaArBuildGprHeader(pkt, 40u + payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_GRAPH_OPEN);
    wr_u32(pkt + 36u, payload_size);
    return 40u + payload_size;
}

/* Backend-only subgraphs for voice-call mode (no media FE 0x4001/0x4003 attached):
 *   - Play backend 0x4002: 0x6010 (DATA_LOGGING BE) -> 0x6011 (I2S_SINK Secondary MI2S SD1)
 *     Receives voice-rx connection 0x4615:1 -> 0x6010:2.
 *   - Capture backend 0x4009: 0x60C0 (CODEC_DMA_SOURCE TX3) -> 0x6091 (DATA_LOGGING BE)
 *     Feeds voice-tx connection 0x6091:1 -> 0x43af:2. */
da_u32 DadaArBuildGraphOpenPlayBackendPayload(da_u8 *oob_buf, da_u32 cap) {
    static const AR_SG_CONT_SPEC kSgs[1] = {
        { DADA_SG_PLAY_DEVICE, 2u, 1u, 1u, DADA_SG_PLAY_DEVICE, 0x0B001001u, 1u, 0x2000u, 2u }
    };
    static const AR_MOD_SPEC kMods[2] = {
        { 0u, 0x0700101Au, DADA_IID_PLAY_LOG_BE,   1u, 1u },
        { 0u, 0x0700100Au, DADA_IID_PLAY_I2S_SINK, 1u, 0u }
    };
    static const AR_CONN_SPEC kConns[1] = {
        { DADA_IID_PLAY_LOG_BE, 1u, DADA_IID_PLAY_I2S_SINK, 2u }
    };
    return build_graph_open_payload(oob_buf, cap, kSgs, 1u, kMods, 2u, kConns, 1u);
}

da_u32 DadaArBuildGraphOpenCapBackendPayload(da_u8 *oob_buf, da_u32 cap) {
    static const AR_SG_CONT_SPEC kSgs[1] = {
        { DADA_SG_CAP_DEVICE, 2u, 1u, 2u, DADA_SG_CAP_DEVICE, 0x0B001001u, 4u, 0x2000u, 2u }
    };
    static const AR_MOD_SPEC kMods[2] = {
        { 0u, 0x07001024u, DADA_IID_CAP_CDMA_SRC, 0u, 1u },
        { 0u, 0x0700101Au, DADA_IID_CAP_LOG_BE,   1u, 1u }
    };
    static const AR_CONN_SPEC kConns[1] = {
        { DADA_IID_CAP_CDMA_SRC, 1u, DADA_IID_CAP_LOG_BE, 2u }
    };
    return build_graph_open_payload(oob_buf, cap, kSgs, 1u, kMods, 2u, kConns, 1u);
}

da_u32 DadaArBuildGraphOpenPlayBackend(da_u8 *pkt, da_u32 cap, da_u32 token) {
    if (!pkt || cap < 384u) return 0u;
    da_u32 payload_size = DadaArBuildGraphOpenPlayBackendPayload(pkt + 40u, cap - 40u);
    if (payload_size == 0u) return 0u;
    da_zero(pkt, 40u);
    DadaArBuildGprHeader(pkt, 40u + payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_GRAPH_OPEN);
    wr_u32(pkt + 36u, payload_size);
    return 40u + payload_size;
}

/* Voice Play Backend (0x4002) with SPLITTER (0x6012) tapping 48 kHz stereo voice-rx to
 * SG 0x4003 (RD_SH_MEM_EP 0x6024) while keeping I2S_SINK (0x6011) alive as VFR/CTRL timing master. */
da_u32 DadaArBuildGraphOpenPlayBackendWithTapPayload(da_u8 *oob_buf, da_u32 cap) {
    static const AR_SG_CONT_SPEC kSgs[2] = {
        { DADA_SG_PLAY_DEVICE, 2u, 1u, 1u, DADA_SG_PLAY_DEVICE, 0x0B001001u, 1u, 0x2000u, 2u },
        { DADA_SG_CAP_STREAM,  2u, 1u, 2u, DADA_SG_CAP_STREAM,  0x0B001001u, 4u, 0x2000u, 2u }
    };
    static const AR_MOD_SPEC kMods[8] = {
        { 0u, 0x0700101Au, DADA_IID_PLAY_LOG_BE,   1u, 1u }, /* DATA_LOGGING BE (0x6010) */
        { 0u, 0x07001011u, DADA_IID_PLAY_SPLITTER, 1u, 2u }, /* SPLITTER (0x6012): in=2, out1=1, out2=3 */
        { 0u, 0x0700100Au, DADA_IID_PLAY_I2S_SINK, 1u, 0u }, /* I2S_SINK (0x6011) */
        { 1u, 0x0700101Au, DADA_IID_CAP_LOG_FE,    1u, 1u }, /* DATA_LOGGING FE (0x6020) */
        { 1u, 0x07001015u, DADA_IID_CAP_MFC,       1u, 1u }, /* MFC (0x6021) */
        { 1u, 0x07001003u, DADA_IID_CAP_PCM_CNV,   1u, 1u }, /* PCM_CNV (0x6022) */
        { 1u, 0x07001004u, DADA_IID_CAP_PCM_ENC,   1u, 1u }, /* PCM_ENC (0x6023) */
        { 1u, 0x07001001u, DADA_IID_CAP_RD_EP,     1u, 0u }  /* RD_SHARED_MEM_EP (0x6024) */
    };
    static const AR_CONN_SPEC kConns[7] = {
        { DADA_IID_PLAY_LOG_BE,   1u, DADA_IID_PLAY_SPLITTER, 2u },
        { DADA_IID_PLAY_SPLITTER, 1u, DADA_IID_PLAY_I2S_SINK, 2u },
        { DADA_IID_PLAY_SPLITTER, 3u, DADA_IID_CAP_LOG_FE,    2u },
        { DADA_IID_CAP_LOG_FE,    1u, DADA_IID_CAP_MFC,       2u },
        { DADA_IID_CAP_MFC,       1u, DADA_IID_CAP_PCM_CNV,   2u },
        { DADA_IID_CAP_PCM_CNV,   1u, DADA_IID_CAP_PCM_ENC,   2u },
        { DADA_IID_CAP_PCM_ENC,   1u, DADA_IID_CAP_RD_EP,     2u }
    };
    return build_graph_open_payload(oob_buf, cap, kSgs, 2u, kMods, 8u, kConns, 7u);
}

da_u32 DadaArBuildGraphOpenPlayBackendWithTap(da_u8 *pkt, da_u32 cap, da_u32 token) {
    if (!pkt || cap < 800u) return 0u;
    da_u32 payload_size = DadaArBuildGraphOpenPlayBackendWithTapPayload(pkt + 40u, cap - 40u);
    if (payload_size == 0u) return 0u;
    da_zero(pkt, 40u);
    DadaArBuildGprHeader(pkt, 40u + payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_GRAPH_OPEN);
    wr_u32(pkt + 36u, payload_size);
    return 40u + payload_size;
}

da_u32 DadaArBuildGraphOpenCapBackend(da_u8 *pkt, da_u32 cap, da_u32 token) {
    if (!pkt || cap < 384u) return 0u;
    da_u32 payload_size = DadaArBuildGraphOpenCapBackendPayload(pkt + 40u, cap - 40u);
    if (payload_size == 0u) return 0u;
    da_zero(pkt, 40u);
    DadaArBuildGprHeader(pkt, 40u + payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_GRAPH_OPEN);
    wr_u32(pkt + 36u, payload_size);
    return 40u + payload_size;
}

/* Voice Capture Backend (0x4009) with SAL mixer (0x6092) mixing phone mic (0x60C0, keeps VFR/CTRL
 * links alive) and Host-TX stream SG 0x4001 (WR_SH_MEM_EP 0x6001..0x6006) into 0x6091 -> voice-tx. */
da_u32 DadaArBuildGraphOpenCapBackendWithHostTxPayload(da_u8 *oob_buf, da_u32 cap) {
    static const AR_SG_CONT_SPEC kSgs[2] = {
        { DADA_SG_CAP_DEVICE,  2u, 1u, 2u, DADA_SG_CAP_DEVICE,  0x0B001001u, 4u, 0x2000u, 2u },
        { DADA_SG_PLAY_STREAM, 2u, 2u, 1u, DADA_SG_PLAY_STREAM, 0x0B001001u, 1u, 0x2000u, 2u }
    };
    static const AR_MOD_SPEC kMods[9] = {
        { 0u, 0x07001024u, DADA_IID_CAP_CDMA_SRC,  0u, 1u }, /* CODEC_DMA_SOURCE (0x60C0) */
        { 0u, 0x07001010u, DADA_IID_CAP_SAL,       2u, 1u }, /* MODULE_ID_SAL (0x6092): in=2,4 out=1 */
        { 0u, 0x0700101Au, DADA_IID_CAP_LOG_BE,    1u, 1u }, /* DATA_LOGGING BE (0x6091) */
        { 1u, 0x07001000u, DADA_IID_PLAY_WR_EP,    0u, 1u }, /* WR_SHARED_MEM_EP (0x6001) */
        { 1u, 0x07001005u, DADA_IID_PLAY_PCM_DEC,  1u, 1u }, /* PCM_DEC (0x6002) */
        { 1u, 0x07001003u, DADA_IID_PLAY_PCM_CNV,  1u, 1u }, /* PCM_CNV (0x6003) */
        { 1u, 0x0700101Bu, DADA_IID_PLAY_VOL_CTRL, 1u, 1u }, /* VOL_CTRL (0x6004) */
        { 1u, 0x07001015u, DADA_IID_PLAY_MFC,      1u, 1u }, /* MFC (0x6005) */
        { 1u, 0x0700101Au, DADA_IID_PLAY_LOG_FE,   1u, 1u }  /* DATA_LOGGING FE (0x6006) */
    };
    static const AR_CONN_SPEC kConns[8] = {
        { DADA_IID_CAP_CDMA_SRC,  1u, DADA_IID_CAP_SAL,       2u },
        { DADA_IID_PLAY_LOG_FE,   1u, DADA_IID_CAP_SAL,       4u },
        { DADA_IID_CAP_SAL,       1u, DADA_IID_CAP_LOG_BE,    2u },
        { DADA_IID_PLAY_WR_EP,    1u, DADA_IID_PLAY_PCM_DEC,  2u },
        { DADA_IID_PLAY_PCM_DEC,  1u, DADA_IID_PLAY_PCM_CNV,  2u },
        { DADA_IID_PLAY_PCM_CNV,  1u, DADA_IID_PLAY_VOL_CTRL, 2u },
        { DADA_IID_PLAY_VOL_CTRL, 1u, DADA_IID_PLAY_MFC,      2u },
        { DADA_IID_PLAY_MFC,      1u, DADA_IID_PLAY_LOG_FE,   2u }
    };
    return build_graph_open_payload(oob_buf, cap, kSgs, 2u, kMods, 9u, kConns, 8u);
}

da_u32 DadaArBuildGraphOpenCapBackendWithHostTx(da_u8 *pkt, da_u32 cap, da_u32 token) {
    if (!pkt || cap < 960u) return 0u;
    da_u32 payload_size = DadaArBuildGraphOpenCapBackendWithHostTxPayload(pkt + 40u, cap - 40u);
    if (payload_size == 0u) return 0u;
    da_zero(pkt, 40u);
    DadaArBuildGprHeader(pkt, 40u + payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_GRAPH_OPEN);
    wr_u32(pkt + 36u, payload_size);
    return 40u + payload_size;
}

da_u32 DadaArBuildSalSetCfg(da_u32 step, da_u32 token, da_u8 *pkt, da_u32 cap) {
    if (!pkt || cap < 64u) return 0u;
    const da_u32 payload_size = 20u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    da_u8 *p = pkt + 40u;
    wr_u32(p + 0u, DADA_IID_CAP_SAL);
    if (step == 0u) {
        wr_u32(p + 4u, 0x08001016u); /* PARAM_ID_SAL_OUTPUT_CFG */
        wr_u32(p + 8u, 4u);
        wr_u32(p + 16u, DADA_AUDIO_BITS);
        return 40u + payload_size;
    } else if (step == 1u) {
        wr_u32(p + 4u, 0x0800101Eu); /* PARAM_ID_SAL_LIMITER_ENABLE */
        wr_u32(p + 8u, 4u);
        wr_u32(p + 16u, 1u);
        return 40u + payload_size;
    }
    return 0u;
}

static da_u32 build_module_enable_cfg(da_u8 *pkt, da_u32 token, da_u32 iid) {
    /* Exact match to audioreach_send_u32_param(PARAM_ID_MODULE_ENABLE, 1) in audioreach.c:778-803 */
    const da_u32 payload_size = 20u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    da_u8 *p = pkt + 40;
    wr_u32(p + 0, iid);
    wr_u32(p + 4, 0x08001026u); /* PARAM_ID_MODULE_ENABLE */
    wr_u32(p + 8, 4u);
    wr_u32(p + 16, 1u);
    return 40u + payload_size;
}

static da_u32 build_logging_fmt_cfg(da_u8 *pkt, da_u32 token, da_u32 iid, da_u32 log_code) {
    /* Exact match to audioreach_logging_set_media_format() in audioreach.c:1144-1171 */
    const da_u32 payload_size = 28u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    da_u8 *p = pkt + 40;
    wr_u32(p + 0, iid);
    wr_u32(p + 4, 0x08001031u); /* PARAM_ID_DATA_LOGGING_CONFIG */
    wr_u32(p + 8, 12u);
    wr_u32(p + 16, log_code);
    wr_u32(p + 20, 1u);         /* log_tap_point_id = 1 */
    wr_u32(p + 24, 0u);         /* mode = 0 */
    return 40u + payload_size;
}

static da_u32 build_pcm_fmt_cfg(da_u8 *pkt, da_u32 token, da_u32 iid, da_u16 interleaved) {
    /* APM_PCM_MODULE_FMT_CMD_PSIZE(2) = ALIGN(16 + 12 + 16 + 2, 8) = 48 */
    const da_u32 payload_size = 48u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    da_u8 *p = pkt + 40;
    wr_u32(p + 0, iid);
    wr_u32(p + 4, 0x08001008u);  /* PARAM_ID_PCM_OUTPUT_FORMAT_CFG */
    wr_u32(p + 8, payload_size - 16u);
    wr_u32(p + 16, 1u);          /* DATA_FORMAT_FIXED_POINT */
    wr_u32(p + 20, 0x09001000u); /* MEDIA_FMT_ID_PCM */
    wr_u32(p + 24, 20u);         /* ALIGN(16 + 2, 4) = 20 */
    wr_u16(p + 28, 16u);         /* bit_width */
    wr_u16(p + 30, 1u);          /* alignment = LSB */
    wr_u16(p + 32, 16u);         /* bits_per_sample */
    wr_u16(p + 34, 15u);         /* q_factor */
    wr_u16(p + 36, 1u);          /* endianness = LE */
    wr_u16(p + 38, interleaved);
    wr_u16(p + 40, 0u);          /* reserved */
    wr_u16(p + 42, 2u);          /* num_channels = 2 */
    p[44] = 1u;                  /* PCM_CHANNEL_FL */
    p[45] = 2u;                  /* PCM_CHANNEL_FR */
    return 40u + payload_size;
}

static da_u32 build_mfc_cfg(da_u8 *pkt, da_u32 token, da_u32 iid) {
    /* APM_MFC_CFG_PSIZE(2) + 16 = ALIGN(8 + 2*2, 4) + 16 = 12 + 16 = 28 (aligned to 32 for clean 8B boundary) */
    const da_u32 payload_size = 28u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    da_u8 *p = pkt + 40;
    wr_u32(p + 0, iid);
    wr_u32(p + 4, 0x08001024u);  /* PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT */
    wr_u32(p + 8, 12u);
    wr_u32(p + 16, DADA_AUDIO_SAMPLE_RATE);
    wr_u16(p + 20, DADA_AUDIO_BITS);
    wr_u16(p + 22, DADA_AUDIO_CHANNELS);
    wr_u16(p + 24, 1u);          /* uint16_t channel_mapping[0] = FL */
    wr_u16(p + 26, 2u);          /* uint16_t channel_mapping[1] = FR */
    return 40u + payload_size;
}

da_u32 DadaArBuildPlaybackSetCfg(da_u32 step, da_u32 token, da_u8 *pkt, da_u32 cap) {
    if (!pkt || cap < 160u) return 0u;
    switch (step) {
    case 0:
        return build_module_enable_cfg(pkt, token, DADA_IID_PLAY_LOG_BE);
    case 1:
        return build_logging_fmt_cfg(pkt, token, DADA_IID_PLAY_LOG_BE, 0x19ABu);
    case 2: {
        /* I2S_SINK (0x6011): PARAM_ID_I2S_INTF_CFG (32B) + HW_EP_MF_CFG (32B) + FRAME_SIZE_FACTOR (24B) = 88B */
        const da_u32 payload_size = 88u;
        build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
        da_u8 *p = pkt + 40;
        wr_u32(p + 0, DADA_IID_PLAY_I2S_SINK);
        wr_u32(p + 4, 0x08001019u); /* PARAM_ID_I2S_INTF_CFG */
        wr_u32(p + 8, 16u);
        wr_u32(p + 16, 0u);         /* lpaif_type = LPAIF (0) */
        wr_u32(p + 20, 1u);         /* intf_idx = I2S_INTF_TYPE_SECONDARY (1) */
        wr_u16(p + 24, 2u);         /* sd_line_idx = I2S_SD1 (2) */
        wr_u16(p + 26, 1u);         /* ws_src = CONFIG_I2S_WS_SRC_INTERNAL (1) */
        p += 32;
        wr_u32(p + 0, DADA_IID_PLAY_I2S_SINK);
        wr_u32(p + 4, 0x08001017u); /* PARAM_ID_HW_EP_MF_CFG */
        wr_u32(p + 8, 16u);
        wr_u32(p + 16, DADA_AUDIO_SAMPLE_RATE);
        wr_u16(p + 20, DADA_AUDIO_BITS);
        wr_u16(p + 22, DADA_AUDIO_CHANNELS);
        wr_u32(p + 24, 1u);         /* DATA_FORMAT_FIXED_POINT */
        p += 32;
        wr_u32(p + 0, DADA_IID_PLAY_I2S_SINK);
        wr_u32(p + 4, 0x08001018u); /* PARAM_ID_HW_EP_FRAME_SIZE_FACTOR */
        wr_u32(p + 8, 8u);
        wr_u32(p + 16, 1u);
        return 40u + payload_size;
    }
    case 3:
        return build_pcm_fmt_cfg(pkt, token, DADA_IID_PLAY_PCM_DEC, 1u); /* INTERLEAVED */
    case 4:
        return build_pcm_fmt_cfg(pkt, token, DADA_IID_PLAY_PCM_CNV, 3u); /* DEINTERLEAVED_UNPACKED */
    case 5: {
        /* VOL_CTRL (0x6004): unity master gain 0x2000 */
        const da_u32 payload_size = 20u;
        build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
        da_u8 *p = pkt + 40;
        wr_u32(p + 0, DADA_IID_PLAY_VOL_CTRL);
        wr_u32(p + 4, 0x08001035u); /* PARAM_ID_VOL_CTRL_MASTER_GAIN */
        wr_u32(p + 8, 4u);
        wr_u16(p + 16, 0x2000u);
        wr_u16(p + 18, 0u);
        return 40u + payload_size;
    }
    case 6:
        return build_mfc_cfg(pkt, token, DADA_IID_PLAY_MFC);
    case 7:
        return build_module_enable_cfg(pkt, token, DADA_IID_PLAY_LOG_FE);
    case 8:
        return build_logging_fmt_cfg(pkt, token, DADA_IID_PLAY_LOG_FE, 0x19AFu);
    case 9: {
        /* WR_SHARED_MEM_EP (0x6001): sent directly to dest_port = 0x6001 from DADA_GPR_PORT_PLAY_STREAM!
         * APM_SHMEM_FMT_CFG_PSIZE(2) + 16 = ALIGN(12 + 16 + 2, 8) + 16 = 32 + 16 = 48 */
        const da_u32 payload_size = 48u;
        build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PLAY_STREAM, DADA_IID_PLAY_WR_EP, token, DADA_APM_CMD_SET_CFG);
        da_u8 *p = pkt + 40;
        wr_u32(p + 0, DADA_IID_PLAY_WR_EP);
        wr_u32(p + 4, 0x0800100Cu);  /* PARAM_ID_MEDIA_FORMAT */
        wr_u32(p + 8, payload_size - 16u);
        wr_u32(p + 16, 1u);          /* DATA_FORMAT_FIXED_POINT */
        wr_u32(p + 20, 0x09001000u); /* MEDIA_FMT_ID_PCM */
        wr_u32(p + 24, 20u);         /* ALIGN(sizeof(payload_media_fmt_pcm) + 2, 4) = 20 */
        wr_u32(p + 28, DADA_AUDIO_SAMPLE_RATE);
        wr_u16(p + 32, DADA_AUDIO_BITS);
        wr_u16(p + 34, 1u);          /* LSB aligned */
        wr_u16(p + 36, DADA_AUDIO_BITS);
        wr_u16(p + 38, 15u);         /* q_factor */
        wr_u16(p + 40, 1u);          /* LE */
        wr_u16(p + 42, DADA_AUDIO_CHANNELS);
        p[44] = 1u;
        p[45] = 2u;
        return 40u + payload_size;
    }
    default:
        return 0u;
    }
}

da_u32 DadaArBuildCaptureSetCfg(da_u32 step, da_u32 token, da_u8 *pkt, da_u32 cap) {
    if (!pkt || cap < 160u) return 0u;
    switch (step) {
    case 0: {
        /* CODEC_DMA_SOURCE (0x60C0): HW_EP_MF_CFG (32B) + FRAME_SIZE_FACTOR (24B) + CODEC_DMA_INTF_CFG (32B) + POWER_MODE (24B) = 112B */
        const da_u32 payload_size = 112u;
        build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
        da_u8 *p = pkt + 40;
        wr_u32(p + 0, DADA_IID_CAP_CDMA_SRC);
        wr_u32(p + 4, 0x08001017u); /* PARAM_ID_HW_EP_MF_CFG */
        wr_u32(p + 8, 16u);
        wr_u32(p + 16, DADA_AUDIO_SAMPLE_RATE);
        wr_u16(p + 20, DADA_AUDIO_BITS);
        wr_u16(p + 22, DADA_AUDIO_CHANNELS);
        wr_u32(p + 24, 1u);         /* DATA_FORMAT_FIXED_POINT */
        p += 32;
        wr_u32(p + 0, DADA_IID_CAP_CDMA_SRC);
        wr_u32(p + 4, 0x08001018u); /* PARAM_ID_HW_EP_FRAME_SIZE_FACTOR */
        wr_u32(p + 8, 8u);
        wr_u32(p + 16, 1u);
        p += 24;
        wr_u32(p + 0, DADA_IID_CAP_CDMA_SRC);
        wr_u32(p + 4, 0x08001063u); /* PARAM_ID_CODEC_DMA_INTF_CFG */
        wr_u32(p + 8, 16u);
        wr_u32(p + 16, 1u);         /* lpaif_type = RXTX (1) */
        wr_u32(p + 20, 4u);         /* intf_index = TX3 (4, device120 in Xiaomi-dada-tplg.bin) */
        wr_u32(p + 24, 0x03u);      /* active_channels_mask = DEC0 | DEC1 */
        p += 32;
        wr_u32(p + 0, DADA_IID_CAP_CDMA_SRC);
        wr_u32(p + 4, 0x08001176u); /* PARAM_ID_HW_EP_POWER_MODE_CFG */
        wr_u32(p + 8, 8u);
        wr_u32(p + 16, 0u);
        return 40u + payload_size;
    }
    case 1:
        return build_module_enable_cfg(pkt, token, DADA_IID_CAP_LOG_BE);
    case 2:
        return build_logging_fmt_cfg(pkt, token, DADA_IID_CAP_LOG_BE, 0x19ACu);
    case 3:
        return build_module_enable_cfg(pkt, token, DADA_IID_CAP_LOG_FE);
    case 4:
        return build_logging_fmt_cfg(pkt, token, DADA_IID_CAP_LOG_FE, 0x19AFu);
    case 5:
        return build_mfc_cfg(pkt, token, DADA_IID_CAP_MFC);
    case 6:
        return build_pcm_fmt_cfg(pkt, token, DADA_IID_CAP_PCM_CNV, 1u);
    case 7:
        return build_pcm_fmt_cfg(pkt, token, DADA_IID_CAP_PCM_ENC, 1u);
    default:
        return 0u;
    }
}

/* Voice-call VCPM & TX VOL_CTRL inline SET_CFG helpers (exact 8-byte aligned parameter blocks matching
 * verified Xiaomi 15 voice-graph.py / voice-controls.py). */
da_u32 DadaArBuildVoiceVsidCfg(da_u8 *pkt, da_u32 cap, da_u32 token, da_u32 vsid) {
    const da_u32 payload_size = 24u; /* 16B param hdr + 4B vsid + 4B pad */
    if (!pkt || cap < 40u + payload_size) return 0u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    da_u8 *p = pkt + 40u;
    wr_u32(p + 0u, 4u);           /* VCPM instance ID */
    wr_u32(p + 4u, 0x080011BCu);  /* VCPM_PARAM_ID_VSID */
    wr_u32(p + 8u, 4u);
    wr_u32(p + 12u, 0u);
    wr_u32(p + 16u, vsid);
    return 40u + payload_size;
}

da_u32 DadaArBuildVoiceVcpmRuntimeCfg(da_u8 *pkt, da_u32 cap, da_u32 token, da_u32 vsid, da_u32 volume_index) {
    /* Param 1: VCPM TX PP channel info (16 + 8 = 24B)
     * Param 2: VCPM cal keys (16 + 32 = 48B) -> total payload = 72B */
    const da_u32 payload_size = 72u;
    if (!pkt || cap < 40u + payload_size) return 0u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    da_u8 *p = pkt + 40u;
    wr_u32(p + 0u, 4u);
    wr_u32(p + 4u, 0x08001310u);  /* VCPM TX PP channel info */
    wr_u32(p + 8u, 8u);
    wr_u32(p + 12u, 0u);
    wr_u32(p + 16u, vsid);
    wr_u32(p + 20u, 1u);

    p += 24u;
    wr_u32(p + 0u, 4u);
    wr_u32(p + 4u, 0x0800116Bu);  /* VCPM_PARAM_ID_CAL_KEYS */
    wr_u32(p + 8u, 32u);
    wr_u32(p + 12u, 0u);
    wr_u32(p + 16u, vsid);
    wr_u32(p + 20u, 3u);          /* num_keys = 3 */
    wr_u32(p + 24u, 0x08001166u); /* VOLUME_INDEX */
    wr_u32(p + 28u, volume_index);
    wr_u32(p + 32u, 0x080011B6u);
    wr_u32(p + 36u, 0u);
    wr_u32(p + 40u, 0x08001167u);
    wr_u32(p + 44u, 0u);
    return 40u + payload_size;
}

da_u32 DadaArBuildVoiceMicMuteCfg(
    da_u8 *pkt,
    da_u32 cap,
    da_u32 token,
    const da_u32 *tx_vol_iids,
    da_u32 count,
    da_u32 muted
) {
    if (!pkt || !tx_vol_iids || count == 0u || count > DADA_VOICE_MAX_TX_VOL_IIDS) return 0u;
    da_u32 payload_size = count * 24u;
    if (cap < 40u + payload_size) return 0u;
    build_inline_apm_cmd(pkt, payload_size, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, token, DADA_APM_CMD_SET_CFG);
    for (da_u32 i = 0; i < count; i++) {
        da_u8 *p = pkt + 40u + i * 24u;
        wr_u32(p + 0u, tx_vol_iids[i]);
        wr_u32(p + 4u, 0x08001036u); /* PARAM_ID_VOL_CTRL_MASTER_MUTE */
        wr_u32(p + 8u, 4u);
        wr_u32(p + 12u, 0u);
        wr_u32(p + 16u, muted ? 1u : 0u);
    }
    return 40u + payload_size;
}

da_u32 DadaArBuildWriteBufferV2(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 dst_ep_iid,
    da_u32 token,
    da_u64 buf_dsp_addr,
    da_u32 mem_map_handle,
    da_u32 bytes
) {
    const da_u32 total = DADA_GPR_HDR_BYTES + 44u;
    da_zero(pkt, total);
    DadaArBuildGprHeader(pkt, total, src_port, dst_ep_iid, token, DADA_DATA_CMD_WR_SH_MEM_EP_DATA_BUF_V2);
    wr_u32(pkt + 24, (da_u32)buf_dsp_addr);
    wr_u32(pkt + 28, (da_u32)(buf_dsp_addr >> 32));
    wr_u32(pkt + 32, mem_map_handle);
    wr_u32(pkt + 36, bytes);
    return total;
}

da_u32 DadaArBuildReadBufferV2(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 dst_ep_iid,
    da_u32 token,
    da_u64 buf_dsp_addr,
    da_u32 mem_map_handle,
    da_u32 bytes
) {
    const da_u32 total = DADA_GPR_HDR_BYTES + 32u;
    da_zero(pkt, total);
    DadaArBuildGprHeader(pkt, total, src_port, dst_ep_iid, token, DADA_DATA_CMD_RD_SH_MEM_EP_DATA_BUF_V2);
    wr_u32(pkt + 24, (da_u32)buf_dsp_addr);
    wr_u32(pkt + 28, (da_u32)(buf_dsp_addr >> 32));
    wr_u32(pkt + 32, mem_map_handle);
    wr_u32(pkt + 36, bytes);
    return total;
}

/* Xiaomi 15 (dada) WCD9395 AMIC4 -> ADC2 -> DEC0/DEC1 capture sequence:
 *   - ADC1 (0x300e) is strictly NEVER enabled (known hardware oscillation on dada).
 *   - Bottom primary mic (IN4 / AMIC4, biased by MICB2 0x3023) -> ADC2 (0x3127 = 0x20, 0x300f = +18 dB 0x92).
 *   - Top secondary mic  (IN3 / AMIC3, biased by MICB4 0x3026) -> ADC4 (0x3128 = 0x10, 0x3011 = +18 dB 0x92).
 *   - Both TX Macro DEC0 (0x0100) and DEC1 (0x0108) select clean ADC2 (0x05 on Master Port 3 / Slave Port 1 bit 1)
 *     so stereo capture is loud, clean, phase-coherent, and immune to ADC1 oscillation. */
static const DADA_MIC_REG_OP kDadaMicBias[] = {
    { 0x3029, 2, 0xA5 },
    { 0x306B, 2, 0xFA }, { 0x306C, 2, 0x01 },
    { 0x306E, 2, 0xFA }, { 0x306F, 2, 0x01 },
    { 0x3071, 2, 0xFA }, { 0x3072, 2, 0x81 },
    { 0x3074, 2, 0xFA }, { 0x3075, 2, 0x81 },
    { 0x31DF, 2, 0x08 }, { 0x31E1, 2, 0x14 },
    { 0x3417, 2, 0x1F }, { 0x3457, 2, 0x02 }, { 0x345B, 2, 0x06 },
    { 0x3022, 2, 0x22 }, { 0x3023, 2, 0x22 }, { 0x3025, 2, 0x22 }, { 0x3026, 2, 0x22 },
    { 0x346B, 2, 0xFF }, { 0x346C, 2, 0xFF }, { 0x346D, 2, 0xFF }
};

static const DADA_MIC_REG_OP kDadaMicStart[] = {
    { 0x0104, 0, 0x01 }, /* TX DEC0 MUX = SWR_MIC */
    { 0x0100, 0, 0x02 }, /* TX SMIC MUX0 = SWR_MIC1 (TX SWR_INPUT1 = SWR2 Port 2 ch1 = ADC2 / AMIC4) */
    { 0x010C, 0, 0x01 }, /* TX DEC1 MUX = SWR_MIC */
    { 0x0108, 0, 0x02 }, /* TX SMIC MUX1 = SWR_MIC1 (ADC2 / AMIC4 stereo duplicate) */
    { 0x0000, 1, 0x01 },
    { 0x0004, 1, 0x03 },
    { 0x0004, 1, 0x01 },
    { 0x0080, 1, 0x02 },
    { 0x0008, 1, 0x01 },
    { 0x300E, 2, 0x00 }, /* Explicitly keep WCD939X_ANA_TX_CH1 (ADC1) DISABLED on Xiaomi 15 */
    { 0x345A, 2, 0x0F }, /* WCD939X_DIGITAL_CDC_AMIC_CTL: select analog mic mode on IN1..IN4 */
    { 0x3127, 2, 0x20 }, /* WCD939X_TX_NEW_CH12_MUX: ADC2 = CH2_AMIC4 (4 << 3), ADC1 = DISABLE (0) */
    { 0x3128, 2, 0x00 }, /* WCD939X_TX_NEW_CH34_MUX: ADC3/ADC4 disabled */
    { 0x300F, 2, 0x12 }, /* WCD939X_ANA_TX_CH2 gain = +18 dB */
    { 0x0000, 3, 0x10 }, /* 16 ms settle */
    { 0x0090, 0, 0x01 }, /* CDC_TX_TOP_CSR_FREQ_MCLK = 9.6 MHz */
    { 0x0000, 0, 0x01 }, /* CDC_TX_CLK_RST_CTRL_MCLK_CONTROL = EN */
    { 0x0004, 0, 0x01 }, /* CDC_TX_CLK_RST_CTRL_FS_CNT_CONTROL = EN */
    { 0x0008, 0, 0x01 }, /* CDC_TX_CLK_RST_CTRL_SWR_CONTROL = CLK_EN */
    { 0x3409, 2, 0xE0 }, /* WCD939X_DIGITAL_CDC_DIG_CLK_CTL: TXD3|TXD2|TXD1_CLK_EN for MICB4+ADC2 (TXD0 off) */
    { 0x3408, 2, 0x18 }, /* WCD939X_DIGITAL_CDC_ANA_CLK_CTL: ANA_TX_DIV2_CLK_EN | ANA_TX_CLK_EN */
    { 0x3023, 2, 0x62 }, /* Enable MICB2 (~2.70V) */
    { 0x3026, 2, 0x62 }, /* Enable MICB4 (~2.70V) for Xiaomi 15 bottom primary mic AMIC4 */
    { 0x3022, 2, 0x62 }, /* Enable MICB1 (~2.70V) */
    { 0x3025, 2, 0x62 }, /* Enable MICB3 (~2.70V) */
    { 0x0000, 3, 0x05 },
    { 0x0400, 0, 0x14 }, /* DEC0 48kHz + mute */
    { 0x0480, 0, 0x14 }, /* DEC1 48kHz + mute */
    { 0x0400, 0, 0x34 }, /* DEC0 CLK_EN + mute */
    { 0x0404, 0, 0x50 }, /* DEC0 HPF cut freq init */
    { 0x0418, 0, 0x02 },
    { 0x0418, 0, 0x01 },
    { 0x0000, 3, 0x06 },
    { 0x040C, 0, 0x04 }, /* DEC0 digital volume = +4 dB */
    { 0x0480, 0, 0x34 }, /* DEC1 CLK_EN + mute */
    { 0x0484, 0, 0x50 },
    { 0x0498, 0, 0x02 },
    { 0x0498, 0, 0x01 },
    { 0x0000, 3, 0x06 },
    { 0x048C, 0, 0x04 }, /* DEC1 digital volume = +4 dB */
    { 0x300F, 2, 0x32 }, /* ADC2 HPF2_INIT = 1 (BIT 5) | +18 dB */
    { 0x3410, 2, 0x30 }, /* TXD1_MODE = ADC_MODE_VAL_NORMAL (3 << 4, 9.6 MHz), TXD0_MODE = 0 (disabled) */
    { 0x300F, 2, 0x12 }, /* Clear HPF2_INIT, keep +18 dB gain (matches wcd939x_adc_enable_req) */
    { 0x3405, 2, 0x00 }, /* WCD939X_DIGITAL_SWR_TX_CLK_RATE = 9.6 MHz (0) on both Bank 0 and Bank 1 */
    { 0x0000, 3, 0x14 }, /* 20 ms analog + decimator settle before unmute */
    { 0x0400, 0, 0x24 }, /* Unmute DEC0 */
    { 0x0480, 0, 0x24 }  /* Unmute DEC1 */
};

static const DADA_MIC_REG_OP kDadaMicSettled[] = {
    { 0x0484, 0, 0x10 },
    { 0x0498, 0, 0x02 },
    { 0x0404, 0, 0x10 },
    { 0x0418, 0, 0x02 },
    { 0x0498, 0, 0x01 },
    { 0x0418, 0, 0x01 }
};

const DADA_MIC_REG_OP *DadaMicGetStartSequence(da_u32 *count_out) {
    if (count_out) *count_out = (da_u32)(sizeof(kDadaMicStart) / sizeof(kDadaMicStart[0]));
    return kDadaMicStart;
}

const DADA_MIC_REG_OP *DadaMicGetBiasSequence(da_u32 *count_out) {
    if (count_out) *count_out = (da_u32)(sizeof(kDadaMicBias) / sizeof(kDadaMicBias[0]));
    return kDadaMicBias;
}

const DADA_MIC_REG_OP *DadaMicGetSettledSequence(da_u32 *count_out) {
    if (count_out) *count_out = (da_u32)(sizeof(kDadaMicSettled) / sizeof(kDadaMicSettled[0]));
    return kDadaMicSettled;
}
