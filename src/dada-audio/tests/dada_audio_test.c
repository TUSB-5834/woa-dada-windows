/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../dada_audio_hw.h"

static da_u32 rd_u32(const da_u8 *p) {
    return (da_u32)p[0] | ((da_u32)p[1] << 8) | ((da_u32)p[2] << 16) | ((da_u32)p[3] << 24);
}

static da_u16 rd_u16(const da_u8 *p) {
    return (da_u16)p[0] | ((da_u16)p[1] << 8);
}

static void test_tlmm_egpio_and_cs35l43(void) {
    /* 1. gpio107/gpio108 on SM8750 have egpio_present=BIT(11) and egpio_enable=BIT(12).
     *    Per pinctrl-msm.c:232-241, setting BIT(12) when BIT(11) is present claims APPS TLMM ownership
     *    from LPI eGPIO, whereas non-eGPIO pins (BIT(11)==0) keep BIT(12)==0. */
    da_u32 boot_egpio_lpi_owned = (1u << 11) | 0x2Cu; /* BIT(11)=1 (egpio_present), BIT(12)=0 (owned by LPI) */
    da_u32 claimed = DadaTlmmClaimOutputCtl(boot_egpio_lpi_owned, 2u);
    assert((claimed & DADA_TLMM_EGPIO_ENABLE) != 0u);
    assert((claimed & DADA_TLMM_EGPIO_PRESENT) != 0u);
    assert((claimed & DADA_TLMM_OE) != 0u);

    /* Secondary MI2S SD1 mux on non-eGPIO pin (gpio121/123/124, BIT(11)==0): func=1, 8 mA => drv=3 at [8:6]. */
    da_u32 mi2s_ctl = DadaTlmmMuxCtl(0x1000u, 1u, 8u, 0u);
    assert((mi2s_ctl & DADA_TLMM_EGPIO_ENABLE) == 0u);
    assert(((mi2s_ctl >> 2) & 0xFu) == 1u);
    assert(((mi2s_ctl >> 6) & 0x7u) == 3u);

    /* 2. CS35L42/CS35L43 DEVID check (Xiaomi 15 dada silicon reports 0x00035A42 Rev A1) & big-endian packing. */
    assert(DadaCs35l43IsValidDevId(0x00035A42u) == 1);
    assert(DadaCs35l43IsValidDevId(0x00035A43u) == 1);
    assert(DadaCs35l43IsValidDevId(0x0035A430u) == 1);
    assert(DadaCs35l43IsValidDevId(0x00000000u) == 0);
    da_u32 words[2] = { 0, 0 };
    DadaCs35l43PackBeWrite(0x00007404u, 0x11330000u, words);
    const da_u8 *b = (const da_u8 *)words;
    assert(b[0] == 0x00 && b[1] == 0x00 && b[2] == 0x74 && b[3] == 0x04);
    assert(b[4] == 0x11 && b[5] == 0x33 && b[6] == 0x00 && b[7] == 0x00);

    /* 3. Conservative safe CS35L43 gain guard (never exceed 14 dB analog or 0 dB digital without Halo DSP). */
    assert(DADA_CS35L43_SAFE_AMP_GAIN_DB == 10u);
    assert(((DadaCs35l43EncodeAmpGain(0u, 10u) >> 5) & 0x1Fu) == 10u);
    assert(((DadaCs35l43EncodeAmpGain(0u, 20u) >> 5) & 0x1Fu) == DADA_CS35L43_MAX_SAFE_GAIN_DB);
    assert(DadaCs35l43EncodeDigVolRaw(0) == 0x000u);
    assert(DadaCs35l43EncodeDigVolRaw(24) == 0x000u);   /* +6 dB clamped to 0 dB */
    assert(DadaCs35l43EncodeDigVolRaw(-4) == 0x7FCu);   /* -1.0 dB */
    assert(DadaCs35l43EncodeDigVolRaw(-500) == 0x400u); /* mute floor */
}

static void test_audioreach_packets(void) {
    da_u8 pkt[256];
    da_u8 oob[2048];

    /* 1. Shared memory map / unmap packets (cb@1 SID=1 -> 0x180000000ULL). */
    da_u64 dsp_addr = 0x80000000ULL | (DADA_AUDIO_LPASS_SID << 32);
    da_u32 map_len = DadaArBuildMapRegions(pkt, DADA_GPR_PORT_PRIV_APM, 0x11u, dsp_addr, DADA_AUDIO_SHM_SIZE);
    assert(map_len == 44u);
    assert((rd_u32(pkt) >> 8) == 44u && (pkt[0] & 0xFFu) == 0x60u);
    assert(rd_u32(pkt + 20) == DADA_APM_CMD_SHARED_MEM_MAP_REGIONS);
    assert(rd_u16(pkt + 24) == 3u && rd_u16(pkt + 26) == 1u);
    assert(rd_u32(pkt + 32) == 0x80000000u && rd_u32(pkt + 36) == 1u);
    assert(rd_u32(pkt + 40) == DADA_AUDIO_SHM_SIZE);

    da_u32 unmap_len = DadaArBuildUnmapRegions(pkt, DADA_GPR_PORT_PRIV_APM, 0x12u, 0xABCD0001u);
    assert(unmap_len == 28u && rd_u32(pkt + 24) == 0xABCD0001u);

    /* 2. SPF readiness probe, LPASS core vote, and PRM Secondary MI2S SD1 1.536 MHz clock request/release. */
    da_u32 spf_len = DadaArBuildGetSpfState(pkt, DADA_GPR_PORT_PRIV_APM, 0x10u);
    assert(spf_len == 24u && (rd_u32(pkt) >> 8) == 24u && rd_u32(pkt + 20) == DADA_APM_CMD_GET_SPF_STATE);

    da_u32 lpass_on = DadaArBuildPrmHwCore(pkt, DADA_GPR_PORT_PRIV_APM, 0x15u, 1, 0x08001032u, DADA_Q6PRM_HW_CORE_LPASS);
    assert(lpass_on == 60u && rd_u32(pkt + 44) == 0x08001032u && rd_u32(pkt + 56) == 1u);

    da_u32 clk_on = DadaArBuildPrmClk(pkt, DADA_GPR_PORT_PRIV_APM, 0x13u, 1, 0x102u, DADA_AUDIO_MI2S_BCLK_HZ, 1u);
    assert(clk_on == 76u);
    assert(rd_u32(pkt + 12) == DADA_GPR_PORT_PRM);
    assert(rd_u32(pkt + 20) == DADA_PRM_CMD_REQUEST_HW_RSC);
    assert(rd_u32(pkt + 60) == 0x102u && rd_u32(pkt + 64) == 1536000u);

    da_u32 clk_off = DadaArBuildPrmClk(pkt, DADA_GPR_PORT_PRIV_APM, 0x14u, 0, 0x102u, 0u, 1u);
    assert(clk_off == 64u && rd_u32(pkt + 20) == DADA_PRM_CMD_RELEASE_HW_RSC);

    /* 3. Playback & Capture inline APM_CMD_GRAPH_OPEN packets match Xiaomi-dada-tplg.bin & dada_linux audioreach.c:38-56,536. */
    da_u32 play_oob = DadaArBuildGraphOpenPlaybackPayload(oob, sizeof(oob));
    assert(play_oob == 720u); /* 112 + 144 + 112 + 216 + 136 = 720 bytes, 8-byte aligned */
    assert(rd_u32(oob + 4) == 0x08001001u && rd_u32(oob + 16) == 2u);
    assert(rd_u32(oob + 20) == DADA_SG_PLAY_STREAM && rd_u32(oob + 64) == DADA_SG_PLAY_DEVICE);
    /* Verify 60-byte struct apm_container_obj layout (no prop_size overwrite at +52, proc_domain at +56) */
    const da_u8 *cont = oob + 112u;
    assert(rd_u32(cont + 4) == 0x08001000u && rd_u32(cont + 8) == 128u && rd_u32(cont + 16) == 2u);
    const da_u8 *c0 = cont + 20u;
    const da_u8 *c1 = cont + 80u;
    assert(rd_u32(c0 + 0) == DADA_SG_PLAY_STREAM && rd_u32(c0 + 48) == 0x08001014u && rd_u32(c0 + 52) == 4u && rd_u32(c0 + 56) == 2u);
    assert(rd_u32(c1 + 0) == DADA_SG_PLAY_DEVICE && rd_u32(c1 + 48) == 0x08001014u && rd_u32(c1 + 52) == 4u && rd_u32(c1 + 56) == 2u);

    da_u32 play_inline = DadaArBuildGraphOpenPlayback(oob, sizeof(oob), 0x21u);
    assert(play_inline == 760u && (rd_u32(oob) >> 8) == 760u);
    assert(rd_u32(oob + 20) == DADA_APM_CMD_GRAPH_OPEN);
    assert(rd_u32(oob + 24) == 0u && rd_u32(oob + 28) == 0u && rd_u32(oob + 32) == 0u && rd_u32(oob + 36) == 720u);

    da_u32 cap_oob = DadaArBuildGraphOpenCapturePayload(oob, sizeof(oob));
    assert(cap_oob == 672u); /* 112 + 144 + 104 + 192 + 120 = 672 bytes, 8-byte aligned */
    assert(rd_u32(oob + 20) == DADA_SG_CAP_DEVICE && rd_u32(oob + 64) == DADA_SG_CAP_STREAM);
    assert(rd_u32(oob + 112u + 20u + 52u) == 4u && rd_u32(oob + 112u + 20u + 56u) == 2u);
    assert(rd_u32(oob + 112u + 80u + 0u) == DADA_SG_CAP_STREAM && rd_u32(oob + 112u + 80u + 52u) == 4u && rd_u32(oob + 112u + 80u + 56u) == 2u);

    da_u32 cap_inline = DadaArBuildGraphOpenCapture(oob, sizeof(oob), 0x22u);
    assert(cap_inline == 712u && (rd_u32(oob) >> 8) == 712u && rd_u32(oob + 32) == 0u && rd_u32(oob + 36) == 672u);

    da_u32 oob_cmd = DadaArBuildOobCmdPacket(
        pkt, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, 0x20u,
        DADA_APM_CMD_GRAPH_OPEN, dsp_addr + DADA_AUDIO_PLAY_OOB_OFF, 0x55u, play_oob
    );
    assert(oob_cmd == 40u && rd_u32(pkt + 32) == 0x55u && rd_u32(pkt + 36) == play_oob);

    /* 4. Verify all 10 Playback SET_CFG packets & 8 Capture SET_CFG packets fit <= 152 bytes inline. */
    for (da_u32 s = 0; s < DADA_PLAY_SET_CFG_COUNT; s++) {
        da_u32 n = DadaArBuildPlaybackSetCfg(s, 0x30u + s, pkt, sizeof(pkt));
        assert(n >= 60u && n <= 152u);
        assert((rd_u32(pkt) >> 8) == n);
        if (s == 2u) {
            /* Secondary MI2S (intf=1) SD1 (sd_line=2) internal WS (ws_src=1) */
            assert(rd_u32(pkt + 40 + 20) == 1u);
            assert(rd_u16(pkt + 40 + 24) == 2u && rd_u16(pkt + 40 + 26) == 1u);
        } else if (s == 6u) {
            /* MFC uses 16-bit channel_mapping[] = {1, 2} */
            assert(rd_u16(pkt + 40 + 24) == 1u && rd_u16(pkt + 40 + 26) == 2u);
        } else if (s == 9u) {
            /* WR_SHARED_MEM_EP addressed directly at 0x6001 with 20B PCM media format sub-payload */
            assert(rd_u32(pkt + 12) == DADA_IID_PLAY_WR_EP);
            assert(rd_u32(pkt + 40 + 8) == 32u && rd_u32(pkt + 40 + 24) == 20u);
        }
    }
    for (da_u32 s = 0; s < DADA_CAP_SET_CFG_COUNT; s++) {
        da_u32 n = DadaArBuildCaptureSetCfg(s, 0x40u + s, pkt, sizeof(pkt));
        assert(n >= 60u && n <= 152u);
        assert((rd_u32(pkt) >> 8) == n);
        if (s == 0u) {
            /* CODEC_DMA_SOURCE: RXTX (1), TX3 (4), active_channels_mask = 0x03 (DEC0 | DEC1) */
            assert(rd_u32(pkt + 40 + 56 + 16) == 1u);
            assert(rd_u32(pkt + 40 + 56 + 20) == 4u);
            assert(rd_u32(pkt + 40 + 56 + 24) == 0x03u);
        }
    }

    /* 5. Streaming V2 data packets and DMA pool / WaveRT ring buffer invariants. */
    assert(DADA_AUDIO_PCM_BUFFERS == 4u);
    assert(DADA_AUDIO_PERIOD_BYTES <= DADA_AUDIO_PCM_STRIDE);
    assert(DADA_AUDIO_PCM_BUFFERS * DADA_AUDIO_PCM_STRIDE <= DADA_AUDIO_PLAY_OOB_OFF);
    assert(DADA_AUDIO_CAP_BUF_OFF + DADA_AUDIO_PCM_BUFFERS * DADA_AUDIO_PCM_STRIDE <= DADA_AUDIO_CAP_OOB_OFF);
    {
        da_u32 unit = DADA_AUDIO_PERIOD_BYTES * 2u;
        da_u32 min_sz = (DADA_AUDIO_PCM_BUFFERS + 1u) * unit;
        da_u32 fifo = DADA_AUDIO_PCM_BUFFERS * DADA_AUDIO_PERIOD_BYTES;
        assert((min_sz / 2u) % DADA_AUDIO_PERIOD_BYTES == 0u);
        assert(min_sz - fifo >= (min_sz / 2u) + DADA_AUDIO_PERIOD_BYTES);
    }
    assert(DadaArBuildWriteBufferV2(pkt, DADA_GPR_PORT_PLAY_STREAM, DADA_IID_PLAY_WR_EP, 0u, dsp_addr, 7u, 3840u) == 68u);
    assert(DadaArBuildReadBufferV2(pkt, DADA_GPR_PORT_CAP_STREAM, DADA_IID_CAP_RD_EP, 1u, dsp_addr + 0x13000u, 7u, 3840u) == 56u);
}

static void test_wcd9395_adc1_oscillation_guard_and_volume(void) {
    /* Verify Xiaomi 15 WCD9395 sequence NEVER enables ADC1 (0x300E) or TXD0, and routes AMIC4 (0x20) to ADC2. */
    da_u32 n = 0;
    const DADA_MIC_REG_OP *seq = DadaMicGetStartSequence(&n);
    assert(n > 20u);
    int saw_ch1_zero = 0, saw_amic4 = 0, saw_adc2_hpf_init = 0, saw_smic0 = 0, saw_smic1 = 0;
    for (da_u32 i = 0; i < n; i++) {
        if (seq[i].Space == 0u && seq[i].Reg == 0x0100u) {
            assert(seq[i].Value == 0x02u); /* SWR_MIC1 = SWR2 Port 2 ch1 = ADC2 (dada qcom,tx-port-mapping=<2 2 3 4>) */
            saw_smic0 = 1;
        }
        if (seq[i].Space == 0u && seq[i].Reg == 0x0108u) {
            assert(seq[i].Value == 0x02u); /* SWR_MIC1 = ADC2 */
            saw_smic1 = 1;
        }
        if (seq[i].Space == 2u && seq[i].Reg == 0x300Eu) {
            assert(seq[i].Value == 0x00u);
            saw_ch1_zero = 1;
        }
        if (seq[i].Space == 2u && seq[i].Reg == 0x3410u) {
            assert((seq[i].Value & 0x0Fu) == 0x00u); /* TXD0_MODE strictly disabled */
            assert((seq[i].Value & 0xF0u) == 0x30u); /* TXD1_MODE = ADC_MODE_VAL_NORMAL (9.6 MHz) */
        }
        if (seq[i].Space == 2u && seq[i].Reg == 0x3409u) {
            assert((seq[i].Value & 0x10u) == 0x00u); /* TXD0_CLK_EN strictly disabled */
            assert((seq[i].Value & 0xA0u) == 0xA0u); /* TXD3_CLK_EN (MICB4) + TXD1_CLK_EN (ADC2) enabled */
        }
        if (seq[i].Space == 2u && seq[i].Reg == 0x3127u && seq[i].Value == 0x20u) {
            saw_amic4 = 1;
        }
        if (seq[i].Space == 2u && seq[i].Reg == 0x300Fu) {
            assert((seq[i].Value & 0x80u) == 0x00u); /* WCD939x never sets BIT(7) override on ANA_TX_CH2 */
            if ((seq[i].Value & 0x20u) != 0u) saw_adc2_hpf_init = 1;
        }
    }
    assert(saw_smic0 && saw_smic1 && saw_ch1_zero && saw_amic4 && saw_adc2_hpf_init);

    /* Software 16-bit PCM volume scaling (-6 dB ~ 0.501x, mute = 0) + single-pass peak detection. */
    da_u8 pcm[8] = { 0x00, 0x40, 0x00, 0xC0, 0xFF, 0x7F, 0x00, 0x80 }; /* +16384, -16384, +32767, -32768 */
    const da_i32 gains[2] = { DadaAudioDbToGainQ30(-6 * 65536), 0 };
    da_u32 raw_pk = 0u, scl_pk = 0u;
    DadaAudioScalePcm16WithPeaks(pcm, sizeof(pcm), gains, &raw_pk, &scl_pk);
    int16_t ch0 = (int16_t)rd_u16(pcm + 0);
    int16_t ch1 = (int16_t)rd_u16(pcm + 2);
    int16_t ch0_max = (int16_t)rd_u16(pcm + 4);
    assert(ch0 > 8150 && ch0 < 8250);
    assert(ch1 == 0);
    assert(ch0_max > 16300 && ch0_max < 16500);
    assert(raw_pk == 32768u);
    assert(scl_pk == (da_u32)ch0_max);

    /* Verify negative sample truncation symmetry under shift scaling. */
    da_u8 neg_pcm[4] = { 0x00, 0xC0, 0x00, 0x80 }; /* -16384, -32768 */
    const da_i32 half_gains[2] = { DADA_GAIN_UNITY / 2, DADA_GAIN_UNITY };
    DadaAudioScalePcm16(neg_pcm, sizeof(neg_pcm), half_gains);
    assert((int16_t)rd_u16(neg_pcm + 0) == -8192);
    assert((int16_t)rd_u16(neg_pcm + 2) == -32768);
}

static void test_voice_graph_packets_and_abi(void) {
    /* 1. Shared DMA layout invariants: media region [0..0x20000), voice OOB [0x20000..0x24000), persist [0x24000..0x40000) */
    assert(DADA_AUDIO_SHM_SIZE == 0x40000u);
    assert(DADA_AUDIO_VOICE_OOB_OFF == 0x20000u);
    assert(DADA_AUDIO_VOICE_OOB_OFF + DADA_AUDIO_VOICE_OOB_MAX == DADA_AUDIO_VOICE_PERSIST_OFF);
    assert(DADA_AUDIO_VOICE_PERSIST_OFF + DADA_AUDIO_VOICE_PERSIST_MAX == DADA_AUDIO_SHM_SIZE);
    assert(DADA_AUDIO_VOICE_PERSIST_MAX >= 104360u + 64u);

    /* 2. Distinct IOCTL codes */
    const da_u32 ioctls[] = {
        DADA_AUDIO_SNAPSHOT_IOCTL,
        DADA_AUDIO_VOICE_START_IOCTL,
        DADA_AUDIO_VOICE_CONTROL_IOCTL,
        DADA_AUDIO_VOICE_STOP_IOCTL,
        DADA_AUDIO_VOICE_STATUS_IOCTL,
        DADA_AUDIO_VOICE_RX_READ_IOCTL,
        DADA_AUDIO_BTH_HFP_PROBE_IOCTL,
        DADA_AUDIO_VOICE_TX_WRITE_IOCTL
    };
    for (unsigned i = 0; i < sizeof(ioctls) / sizeof(ioctls[0]); i++) {
        for (unsigned j = i + 1u; j < sizeof(ioctls) / sizeof(ioctls[0]); j++) {
            assert(ioctls[i] != ioctls[j]);
        }
    }

    /* 3. Backend-only GRAPH_OPEN packets (no media FE 0x4001/0x4003) */
    da_u8 pkt[400];
    da_u32 len = DadaArBuildGraphOpenPlayBackend(pkt, sizeof(pkt), 0x101u);
    assert(len > 40u && len <= sizeof(pkt));
    assert(rd_u32(pkt + 20) == DADA_APM_CMD_GRAPH_OPEN);
    assert(rd_u32(pkt + 36) == len - 40u);
    /* First parameter is SG_CFG (0x08001001) with num_sub_graphs = 1, sg_id = 0x4002 */
    assert(rd_u32(pkt + 40) == 1u);
    assert(rd_u32(pkt + 44) == 0x08001001u);
    assert(rd_u32(pkt + 56) == 1u);
    assert(rd_u32(pkt + 60) == DADA_SG_PLAY_DEVICE);

    len = DadaArBuildGraphOpenCapBackend(pkt, sizeof(pkt), 0x102u);
    assert(len > 40u && len <= sizeof(pkt));
    assert(rd_u32(pkt + 20) == DADA_APM_CMD_GRAPH_OPEN);
    assert(rd_u32(pkt + 56) == 1u);
    assert(rd_u32(pkt + 60) == DADA_SG_CAP_DEVICE);

    da_u8 big_pkt[1024];
    len = DadaArBuildGraphOpenCapBackendWithHostTx(big_pkt, sizeof(big_pkt), 0x109u);
    assert(len > 40u && len <= sizeof(big_pkt));
    assert(rd_u32(big_pkt + 20) == DADA_APM_CMD_GRAPH_OPEN);
    assert(rd_u32(big_pkt + 56) == 2u);
    assert(rd_u32(big_pkt + 60) == DADA_SG_CAP_DEVICE);
    len = DadaArBuildSalSetCfg(0u, 0x10Au, pkt, sizeof(pkt));
    assert(len == 60u && rd_u32(pkt + 40) == DADA_IID_CAP_SAL && rd_u32(pkt + 44) == 0x08001016u && rd_u32(pkt + 56) == 16u);
    len = DadaArBuildSalSetCfg(1u, 0x10Bu, pkt, sizeof(pkt));
    assert(len == 60u && rd_u32(pkt + 40) == DADA_IID_CAP_SAL && rd_u32(pkt + 44) == 0x0800101Eu && rd_u32(pkt + 56) == 1u);

    /* 4. VSID inline SET_CFG exact byte match to voice-graph.py parameter(4, 0x080011bc, pack('<I', vsid)) */
    len = DadaArBuildVoiceVsidCfg(pkt, sizeof(pkt), 0x103u, DADA_VOICE_VSID_SIM1);
    assert(len == 64u);
    assert(rd_u32(pkt + 20) == DADA_APM_CMD_SET_CFG);
    assert(rd_u32(pkt + 36) == 24u);
    assert(rd_u32(pkt + 40) == 4u);
    assert(rd_u32(pkt + 44) == 0x080011BCu);
    assert(rd_u32(pkt + 48) == 4u);
    assert(rd_u32(pkt + 56) == DADA_VOICE_VSID_SIM1);
    assert(rd_u32(pkt + 60) == 0u);

    /* 5. VCPM runtime SET_CFG exact byte match to voice-graph.py vcpm_runtime(0x11c05000, 3) */
    len = DadaArBuildVoiceVcpmRuntimeCfg(pkt, sizeof(pkt), 0x104u, DADA_VOICE_VSID_SIM1, 3u);
    assert(len == 112u);
    assert(rd_u32(pkt + 36) == 72u);
    assert(rd_u32(pkt + 40) == 4u && rd_u32(pkt + 44) == 0x08001310u && rd_u32(pkt + 48) == 8u);
    assert(rd_u32(pkt + 56) == DADA_VOICE_VSID_SIM1 && rd_u32(pkt + 60) == 1u);
    assert(rd_u32(pkt + 64) == 4u && rd_u32(pkt + 68) == 0x0800116Bu && rd_u32(pkt + 72) == 32u);
    assert(rd_u32(pkt + 80) == DADA_VOICE_VSID_SIM1 && rd_u32(pkt + 84) == 3u);
    assert(rd_u32(pkt + 88) == 0x08001166u && rd_u32(pkt + 92) == 3u);
    assert(rd_u32(pkt + 96) == 0x080011B6u && rd_u32(pkt + 100) == 0u);
    assert(rd_u32(pkt + 104) == 0x08001167u && rd_u32(pkt + 108) == 0u);

    /* 6. TX VOL_CTRL MASTER_MUTE (3 instances: 0x41aa, 0x455e, 0x41a7) */
    const da_u32 tx_vols[3] = { 0x41AAu, 0x455Eu, 0x41A7u };
    len = DadaArBuildVoiceMicMuteCfg(pkt, sizeof(pkt), 0x105u, tx_vols, 3u, 1u);
    assert(len == 40u + 72u);
    assert(rd_u32(pkt + 36) == 72u);
    for (da_u32 i = 0; i < 3u; i++) {
        da_u32 off = 40u + i * 24u;
        assert(rd_u32(pkt + off + 0u) == tx_vols[i]);
        assert(rd_u32(pkt + off + 4u) == 0x08001036u);
        assert(rd_u32(pkt + off + 8u) == 4u);
        assert(rd_u32(pkt + off + 16u) == 1u);
        assert(rd_u32(pkt + off + 20u) == 0u);
    }

    /* 7. OOB REGISTER_SHARED_CFG / DEREGISTER_SHARED_CFG packet layout */
    len = DadaArBuildOobCmdPacket(
        pkt, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, 0x106u,
        DADA_APM_CMD_REGISTER_SHARED_CFG, 0x180024000ULL, 0x20000001u, 85976u
    );
    assert(len == 40u);
    assert(rd_u32(pkt + 20) == DADA_APM_CMD_REGISTER_SHARED_CFG);
    assert(rd_u32(pkt + 24) == 0x80024000u);
    assert(rd_u32(pkt + 28) == 0x00000001u);
    assert(rd_u32(pkt + 32) == 0x20000001u);
    assert(rd_u32(pkt + 36) == 85976u);

    /* 8. PlayBackendWithTap (SPLITTER 0x6012 -> I2S_SINK 0x6011 + SG 0x4003 RD_EP 0x6024) */
    da_u8 tap_pkt[800];
    len = DadaArBuildGraphOpenPlayBackendWithTap(tap_pkt, sizeof(tap_pkt), 0x107u);
    assert(len > 40u && len <= sizeof(tap_pkt) && (len % 8u) == 0u);
    assert(rd_u32(tap_pkt + 20) == DADA_APM_CMD_GRAPH_OPEN);
    assert(rd_u32(tap_pkt + 36) == len - 40u);
    assert(DADA_AUDIO_VOICE_RX_READ_IOCTL == 0x00222414u);
}

int main(void) {
    test_tlmm_egpio_and_cs35l43();
    test_audioreach_packets();
    test_wcd9395_adc1_oscillation_guard_and_volume();
    test_voice_graph_packets_and_abi();
    puts("Dada audio host unit tests passed: eGPIO/CS35L43 safe gain, AudioReach packets, WCD9395 ADC1 guard, PCM16 scaling, and Voice graph ABI");
    return 0;
}
