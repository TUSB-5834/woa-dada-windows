/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_AUDIO_HW_H
#define DADA_AUDIO_HW_H

#ifdef _KERNEL_MODE
#include <ntddk.h>
typedef UCHAR da_u8;
typedef USHORT da_u16;
typedef SHORT da_i16;
typedef ULONG da_u32;
typedef LONG da_i32;
typedef ULONGLONG da_u64;
typedef LONGLONG da_i64;
#else
#include <stdint.h>
#include <stddef.h>
typedef uint8_t da_u8;
typedef uint16_t da_u16;
typedef int16_t da_i16;
typedef uint32_t da_u32;
typedef int32_t da_i32;
typedef uint64_t da_u64;
typedef int64_t da_i64;
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Unified 48 kHz, stereo, 16-bit little-endian PCM format matching Xiaomi-dada-tplg.bin */
#define DADA_AUDIO_SAMPLE_RATE          48000u
#define DADA_AUDIO_CHANNELS             2u
#define DADA_AUDIO_BITS                 16u
#define DADA_AUDIO_FRAME_BYTES          4u       /* 2ch * 16-bit */
#define DADA_AUDIO_PERIOD_FRAMES        960u     /* 20 ms @ 48 kHz (2 * 480-frame DSP step) */
#define DADA_AUDIO_PERIOD_BYTES         3840u    /* 960 * 4 bytes */
#define DADA_AUDIO_MI2S_BCLK_HZ         1536000u /* 48000 * 2 * 16 */

/* Shared AudioION DMA pool (cb@1 SID=1 -> IOVA = Phys | (1ULL << 32)) */
#define DADA_AUDIO_LPASS_SID            1ULL
#define DADA_AUDIO_SHM_SIZE             0x40000u
#define DADA_AUDIO_PCM_BUFFERS          4u
#define DADA_AUDIO_PCM_STRIDE           0x2000u
#define DADA_AUDIO_PLAY_BUF_OFF         0x00000u
#define DADA_AUDIO_PLAY_OOB_OFF         0x08000u
#define DADA_AUDIO_CAP_BUF_OFF          0x10000u
#define DADA_AUDIO_CAP_OOB_OFF          0x18000u
#define DADA_AUDIO_OOB_MAX              0x02000u
#define DADA_AUDIO_VOICE_OOB_OFF        0x20000u
#define DADA_AUDIO_VOICE_OOB_MAX        0x04000u
#define DADA_AUDIO_VOICE_PERSIST_OFF    0x24000u
#define DADA_AUDIO_VOICE_PERSIST_MAX    0x1C000u

/* Xiaomi 15 (dada / SM8750-AB) physical MMIO layout */
#define DADA_GCC_PHYS                   0x00100000ULL
#define DADA_GCC_SIZE                   0x00060000u
#define DADA_GCC_HALT_S0                0x00017004u
#define DADA_GCC_S0_RCG                 0x00017008u
#define DADA_GCC_HALT_S_AHB             0x00023000u
#define DADA_GCC_HALT_CORE              0x00023004u
#define DADA_GCC_APCS_CLK_BR_ENA_VOTE   0x00052008u
#define DADA_GCC_VOTE_I2CHUB_S_AHB      (1u << 7)
#define DADA_GCC_VOTE_I2CHUB_CORE       (1u << 8)
#define DADA_GCC_VOTE_I2CHUB_S0         (1u << 10)
#define DADA_GCC_VOTE_I2CHUB0_MASK      (DADA_GCC_VOTE_I2CHUB_S_AHB | DADA_GCC_VOTE_I2CHUB_CORE | DADA_GCC_VOTE_I2CHUB_S0)

#define DADA_RPMH_RSC_PHYS              0x16520000ULL
#define DADA_RPMH_RSC_SIZE              0x00002000u
#define DADA_CMD_DB_PHYS                0x81C60000ULL
#define DADA_CMD_DB_SIZE                0x00020000u

#define DADA_I2CHUB0_SE0_PHYS           0x00980000ULL
#define DADA_I2CHUB0_SE0_SIZE           0x00004000u

#define DADA_TLMM_PHYS                  0x0F100000ULL
#define DADA_TLMM_SIZE                  0x00200000u
#define DADA_TLMM_STRIDE                0x00001000u
#define DADA_TLMM_EGPIO_PRESENT         (1u << 11)
#define DADA_TLMM_EGPIO_ENABLE          (1u << 12)
#define DADA_TLMM_OE                    (1u << 9)
#define DADA_TLMM_OUT_HIGH              (1u << 1)

/* Xiaomi 15 speaker & I2S GPIO pins */
#define DADA_GPIO_I2C_SDA               64u
#define DADA_GPIO_I2C_SCL               65u
#define DADA_GPIO_SPK_TOP_IRQ           66u
#define DADA_GPIO_SPK_BOT_IRQ           84u
#define DADA_GPIO_WCD_RESET             101u
#define DADA_GPIO_SPK_BOT_RST           107u /* Active-high reset for 0x40 (Bottom / Left), eGPIO capable */
#define DADA_GPIO_SPK_TOP_RST           108u /* Active-high reset for 0x42 (Top / Right), eGPIO capable */
#define DADA_GPIO_MI2S1_SCK             121u
#define DADA_GPIO_MI2S1_WS              123u
#define DADA_GPIO_MI2S1_DATA1           124u /* Secondary MI2S SD1 (do NOT touch gpio122) */

/* Dual Cirrus Logic CS35L42/CS35L43 I2C addresses & registers (dada silicon reports DEVID=0x00035A42 Rev A1) */
#define DADA_CS35L43_ADDR_BOT           0x40u /* Bottom speaker -> Left (ASPRX1) */
#define DADA_CS35L43_ADDR_TOP           0x42u /* Top speaker    -> Right (ASPRX2) */
#define DADA_CS35L42_DEVID_EXPECTED     0x00035A42u
#define DADA_CS35L43_DEVID_EXPECTED     0x00035A43u
#define DADA_CS35L43_DEVID_MASK         0x00FFFFFFu

#define CS35L43_REG_DEVID               0x00000000u
#define CS35L43_REG_REVID               0x00000004u
#define CS35L43_REG_SFT_RESET           0x00000020u
#define CS35L43_REG_GLOBAL_ENABLES      0x00002014u
#define CS35L43_REG_BLOCK_ENABLES       0x00002018u
#define CS35L43_REG_GLOBAL_STATUS       0x00002028u
#define CS35L43_REG_ERROR_RELEASE       0x00002034u
#define CS35L43_REG_GPIO_PAD_CONTROL    0x0000242Cu
#define CS35L43_REG_PWRMGT_CTL          0x00002900u
#define CS35L43_REG_REFCLK_INPUT        0x00002C04u
#define CS35L43_REG_GLOBAL_SAMPLE_RATE  0x00002C0Cu
#define CS35L43_REG_FS_MON_0            0x00002D10u
#define CS35L43_REG_VBST_CTL_1          0x00003800u
#define CS35L43_REG_VBST_CTL_2          0x00003804u
#define CS35L43_REG_ASP_ENABLES1        0x00004800u
#define CS35L43_REG_ASP_CONTROL2        0x00004808u
#define CS35L43_REG_ASP_CONTROL3        0x0000480Cu
#define CS35L43_REG_ASP_DATA_CONTROL5   0x00004840u
#define CS35L43_REG_DACPCM1_INPUT       0x00004C00u
#define CS35L43_REG_DSP1RX1_INPUT       0x00004C40u
#define CS35L43_REG_AMP_CTRL            0x00006000u
#define CS35L43_REG_AMP_GAIN            0x00006C04u
#define CS35L43_REG_ERRATA_7404         0x00007404u
#define CS35L43_REG_ALIVE_DCIN_WD       0x00007424u
#define CS35L43_REG_IRQ1_EINT_1         0x00010010u
#define CS35L43_REG_IRQ1_STS_1          0x00010090u
#define CS35L43_REG_IRQ1_STS_2          0x00010094u
#define CS35L43_REG_IRQ1_MASK_1         0x00010110u
#define CS35L43_REG_GPIO2_CTRL1         0x0001100Cu

/* Conservative safe hardware gain without Halo DSP speaker protection:
 * Analog Amp Gain = 10 dB (range 0..20 dB; dada_ctl_defaults uses 10),
 * Digital PCM Volume = 0.0 dB on Bottom (0x40) and -1.0 dB on Top (0x42) for balanced stereo. */
#define DADA_CS35L43_SAFE_AMP_GAIN_DB   10u
#define DADA_CS35L43_MAX_SAFE_GAIN_DB   14u
#define DADA_CS35L43_PLL_CFG_1536KHZ    0x1Bu
#define DADA_CS35L43_FS_MON_1536KHZ     (71u | (115u << 12))

/* Software volume curve (-96 dB .. 0 dB in 0.5 dB steps, Q30 unity = 1073741824) */
#define DADA_VOLUME_MIN                 (-96 * 65536)
#define DADA_VOLUME_STEP                32768
#define DADA_GAIN_UNITY                 1073741824

/* AudioReach GPR / APM / PRM constants verified from Xiaomi-dada-tplg.bin & dada_linux */
#define DADA_GPR_HDR_BYTES              24u
#define DADA_APM_CMD_HDR_BYTES          16u
#define DADA_GPR_DOMAIN_ADSP            2u
#define DADA_GPR_DOMAIN_APPS            3u
#define DADA_GPR_PORT_APM               1u
#define DADA_GPR_PORT_PRM               2u
#define DADA_GPR_PORT_PRIV_APM          0x2000u
#define DADA_GPR_PORT_PLAY_STREAM       0x2001u
#define DADA_GPR_PORT_CAP_STREAM        0x2002u

#define DADA_GPR_IBASIC_RSP_RESULT              0x02001005u
#define DADA_APM_CMD_GRAPH_OPEN                 0x01001000u
#define DADA_APM_CMD_GRAPH_PREPARE              0x01001001u
#define DADA_APM_CMD_GRAPH_START                0x01001002u
#define DADA_APM_CMD_GRAPH_STOP                 0x01001003u
#define DADA_APM_CMD_GRAPH_CLOSE                0x01001004u
#define DADA_APM_CMD_SET_CFG                    0x01001006u
#define DADA_APM_CMD_REGISTER_SHARED_CFG        0x01001008u
#define DADA_APM_CMD_DEREGISTER_SHARED_CFG      0x01001009u
#define DADA_APM_CMD_SHARED_MEM_MAP_REGIONS     0x0100100Cu
#define DADA_APM_CMD_SHARED_MEM_UNMAP_REGIONS   0x0100100Du
#define DADA_APM_CMD_GET_SPF_STATE              0x01001021u
#define DADA_APM_CMD_RSP_SHARED_MEM_MAP_REGIONS 0x02001001u
#define DADA_APM_CMD_RSP_GET_SPF_STATE          0x02001007u

/* VoNR/VoLTE voice graph constants (verified on Xiaomi 15 SM8750-AB) */
#define DADA_VOICE_VSID_SIM1                    0x11C05000u
#define DADA_VOICE_VSID_SIM2                    0x11DC5000u
#define DADA_VOICE_MAX_SUBGRAPHS                16u
#define DADA_VOICE_MAX_PERSIST_BLOCKS           8u
#define DADA_VOICE_MAX_TX_VOL_IIDS              8u
#define DADA_VOICE_DEFAULT_VOLUME_INDEX         3u
#define DADA_VOICE_ROUTE_EARPIECE               0u
#define DADA_VOICE_ROUTE_SPEAKER                1u
#define DADA_VOICE_ROUTE_HOST_PCM               2u /* Bluetooth A2DP / USB render via Host-RX tap */
#define DADA_VOICE_ROUTE_HOST_DUPLEX            3u /* Bluetooth HFP full-duplex (Host-RX + Host-TX via SAL) */
#define DADA_VOICE_FLAG_PROBE_ONLY              0x00000001u
#define DADA_VOICE_FLAG_PROBE_WITH_BE           0x00000002u
#define DADA_VOICE_FLAG_HOST_RX                 0x00000004u /* Tap voice-rx via SPLITTER (0x6012) -> RD_SH_MEM_EP (0x6024) */
#define DADA_VOICE_FLAG_HOST_TX                 0x00000008u /* Mix Host-TX WR_SH_MEM_EP (0x6001..0x6006) into voice-tx via SAL (0x6092) */

#define DADA_PRM_CMD_REQUEST_HW_RSC             0x0100100Fu
#define DADA_PRM_CMD_RELEASE_HW_RSC             0x01001010u
#define DADA_PRM_CMD_RSP_REQUEST_HW_RSC         0x02001002u
#define DADA_PRM_CMD_RSP_RELEASE_HW_RSC         0x02001003u
#define DADA_Q6PRM_HW_CORE_LPASS                1u
#define DADA_Q6PRM_HW_CORE_DCODEC               2u

#define DADA_DATA_CMD_WR_SH_MEM_EP_DATA_BUF_V2      0x0400100Au
#define DADA_DATA_CMD_RD_SH_MEM_EP_DATA_BUF_V2      0x0400100Bu
#define DADA_DATA_CMD_RSP_WR_SH_MEM_EP_DONE_V2      0x05001004u
#define DADA_DATA_CMD_RSP_RD_SH_MEM_EP_DONE_V2      0x05001005u

/* Xiaomi-dada-tplg.bin Playback Subgraphs (stream0 0x4001 + Secondary MI2S SD1 device18 0x4002) */
#define DADA_SG_PLAY_STREAM             0x4001u
#define DADA_SG_PLAY_DEVICE             0x4002u
#define DADA_IID_PLAY_WR_EP             0x6001u
#define DADA_IID_PLAY_PCM_DEC           0x6002u
#define DADA_IID_PLAY_PCM_CNV           0x6003u
#define DADA_IID_PLAY_VOL_CTRL          0x6004u
#define DADA_IID_PLAY_MFC               0x6005u
#define DADA_IID_PLAY_LOG_FE            0x6006u
#define DADA_IID_PLAY_LOG_BE            0x6010u
#define DADA_IID_PLAY_I2S_SINK          0x6011u
#define DADA_IID_PLAY_SPLITTER          0x6012u /* MODULE_ID_SPLITTER (0x07001011) for voice Host-RX tap */

/* Xiaomi-dada-tplg.bin Capture Subgraphs (TX_CODEC_DMA_TX_3 device120 0x4009 + stream1 0x4003) */
#define DADA_SG_CAP_DEVICE              0x4009u
#define DADA_SG_CAP_STREAM              0x4003u
#define DADA_IID_CAP_CDMA_SRC           0x60C0u
#define DADA_IID_CAP_SAL                0x6092u
#define DADA_IID_CAP_LOG_BE             0x6091u
#define DADA_IID_CAP_LOG_FE             0x6020u
#define DADA_IID_CAP_MFC                0x6021u
#define DADA_IID_CAP_PCM_CNV            0x6022u
#define DADA_IID_CAP_PCM_ENC            0x6023u
#define DADA_IID_CAP_RD_EP              0x6024u

#define DADA_PLAY_SET_CFG_COUNT         10u
#define DADA_CAP_SET_CFG_COUNT          8u

/* Diagnostic & voice-call IOCTLs on \\.\DadaAudioDiag (\Device\DadaAudioDiag) */
#define DADA_AUDIO_SNAPSHOT_IOCTL       0x00222400u
#define DADA_AUDIO_SNAPSHOT_VERSION     4u
#define DADA_AUDIO_VOICE_START_IOCTL    0x00222404u
#define DADA_AUDIO_VOICE_CONTROL_IOCTL  0x00222408u
#define DADA_AUDIO_VOICE_STOP_IOCTL     0x0022240Cu
#define DADA_AUDIO_VOICE_STATUS_IOCTL   0x00222410u
#define DADA_AUDIO_VOICE_RX_READ_IOCTL  0x00222414u
#define DADA_AUDIO_BTH_HFP_PROBE_IOCTL  0x00222418u
#define DADA_AUDIO_VOICE_TX_WRITE_IOCTL 0x0022241Cu
#define DADA_AUDIO_VOICE_ABI_VERSION    1u

typedef struct {
    da_u32 TimeoutMs;
    da_u32 Reserved;
} DADA_AUDIO_VOICE_RX_READ_REQ;

typedef struct {
    da_u32 Size;
    da_u32 Version;
    da_u32 Vsid;
    da_u32 Flags;
    da_u32 Route;
    da_u32 MicMuted;
    da_u32 RxMuted;
    da_u32 VolumeIndex;
    da_u32 SubgraphCount;
    da_u32 Subgraphs[DADA_VOICE_MAX_SUBGRAPHS];
    da_u32 TxVolCount;
    da_u32 TxVolIids[DADA_VOICE_MAX_TX_VOL_IIDS];
    da_u32 OpenBytes;
    da_u32 CalBytes;
    da_u32 PersistBlockCount;
    da_u32 PersistBlockSizes[DADA_VOICE_MAX_PERSIST_BLOCKS];
    da_u32 PersistTotalBytes;
    da_u32 Reserved;
    /* Variable-length payload immediately follows:
     *   OpenBlob[OpenBytes] + CalBlob[CalBytes] + PersistBlock[0..PersistBlockCount-1] */
} DADA_AUDIO_VOICE_START_REQ;

typedef struct {
    da_u32 Size;
    da_u32 Version;
    da_u32 Route;
    da_u32 MicMuted;
    da_u32 RxMuted;
    da_u32 Reserved;
} DADA_AUDIO_VOICE_CONTROL_REQ;

typedef struct {
    da_u32 Size;
    da_u32 Version;
    da_i32 Status;
    da_u32 VoiceActive;
    da_u32 FailStep;
    da_u32 LastGprOpcode;
    da_u32 LastGprStatus;
    da_u32 Route;
    da_u32 MicMuted;
    da_u32 RxMuted;
    da_u32 PersistRegistered;
    da_u32 SpfState;
} DADA_AUDIO_VOICE_REPLY;

typedef struct {
    da_u32 Size;
    da_u32 Version;
    da_i32 HardwareStatus;
    da_i32 RpmhStatus;
    da_i32 SmmuStatus;
    da_u32 SmmuRouteReason;
    da_u32 SmmuSlot0;
    da_u32 SmmuSlot1;
    da_i32 GlinkStatus;
    da_u32 GlinkAcked;
    da_u32 GlinkRemoteIntents;
    da_u32 I2cProto;
    da_u32 LastI2cIrq;
    da_u32 GpioRstCtl[2];
    da_i32 AmpProbeStatus;
    da_u32 AmpDevId[2];
    da_u32 AmpRevId[2];
    da_u32 AmpStatus1[2];
    da_u32 AmpStatus2[2];
    da_u32 AmpEint1[2];
    da_u32 AmpGlobalSts[2];
    da_u32 AmpDacIn[2];
    da_u32 AmpBootRegs[4];
    da_u32 AmpsActive;
    da_u32 ShmMapHandle;
    da_u64 DspBaseAddress;
    da_i32 PlayStatus;
    da_i32 CaptureStatus;
    da_u32 PlayRunning;
    da_u32 CaptureRunning;
    da_u32 PlayGraphOpen;
    da_u32 CaptureGraphOpen;
    da_u32 PlayRawPeak;
    da_u32 PlayScaledPeak;
    da_u64 PlayBytesSubmitted;
    da_u64 PlayBytesCompleted;
    da_u64 CaptureBytesCompleted;
    da_u32 LastGprOpcode;
    da_u32 LastGprStatus;
    da_u32 FailStep;
    da_u32 FailGprOpcode;
    da_u32 FailGprStatus;
    da_i32 MicStatus;
    da_u32 MicSdwId;
    da_i32 VolumeDbQ16[2];
    da_u32 Muted[2];
} DADA_AUDIO_SNAPSHOT;

/* Pure C helpers implemented in audioreach_pkt.c (host-testable) */
da_u32 DadaTlmmClaimOutputCtl(da_u32 orig_ctl, da_u32 drive_ma);
da_u32 DadaTlmmMuxCtl(da_u32 orig_ctl, da_u32 func, da_u32 drive_ma, da_u32 pull);
int DadaCs35l43IsValidDevId(da_u32 devid);
da_u32 DadaCs35l43EncodeDigVolRaw(da_i32 quarter_db);
da_u32 DadaCs35l43EncodeAmpCtrl(da_u32 orig_val, da_i32 quarter_db);
da_u32 DadaCs35l43EncodeAmpGain(da_u32 orig_val, da_u32 gain_db);
void DadaCs35l43PackBeWrite(da_u32 reg, da_u32 val, da_u32 words_out[2]);
da_i32 DadaAudioDbToGainQ30(da_i32 db_q16);
void DadaAudioScalePcm16(da_u8 *pcm_le, da_u32 bytes, const da_i32 gains_q30[2]);
void DadaAudioScalePcm16WithPeaks(
    da_u8 *pcm_le,
    da_u32 bytes,
    const da_i32 gains_q30[2],
    da_u32 *raw_peak_out,
    da_u32 *scaled_peak_out
);

void DadaArBuildGprHeader(
    da_u8 *pkt,
    da_u32 pkt_size,
    da_u32 src_port,
    da_u32 dst_port,
    da_u32 token,
    da_u32 opcode
);
da_u32 DadaArBuildOobCmdPacket(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 dst_port,
    da_u32 token,
    da_u32 opcode,
    da_u64 payload_dsp_addr,
    da_u32 mem_map_handle,
    da_u32 payload_size
);
da_u32 DadaArBuildGetSpfState(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token
);
da_u32 DadaArBuildMapRegions(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    da_u64 dsp_addr,
    da_u32 byte_size
);
da_u32 DadaArBuildUnmapRegions(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    da_u32 mem_map_handle
);
da_u32 DadaArBuildPrmClk(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    int enable,
    da_u32 clock_id,
    da_u32 freq_hz,
    da_u32 attri
);
da_u32 DadaArBuildPrmHwCore(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    int enable,
    da_u32 param_id,
    da_u32 core_id
);
da_u32 DadaArBuildGraphMgmt(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 token,
    da_u32 opcode,
    const da_u32 *subgraphs,
    da_u32 num_subgraphs
);
da_u32 DadaArBuildGraphOpenPlaybackPayload(da_u8 *oob_buf, da_u32 cap);
da_u32 DadaArBuildGraphOpenCapturePayload(da_u8 *oob_buf, da_u32 cap);
da_u32 DadaArBuildGraphOpenPlayback(da_u8 *pkt, da_u32 cap, da_u32 token);
da_u32 DadaArBuildGraphOpenCapture(da_u8 *pkt, da_u32 cap, da_u32 token);
da_u32 DadaArBuildGraphOpenPlayBackendPayload(da_u8 *oob_buf, da_u32 cap);
da_u32 DadaArBuildGraphOpenCapBackendPayload(da_u8 *oob_buf, da_u32 cap);
da_u32 DadaArBuildGraphOpenPlayBackend(da_u8 *pkt, da_u32 cap, da_u32 token);
da_u32 DadaArBuildGraphOpenPlayBackendWithTapPayload(da_u8 *oob_buf, da_u32 cap);
da_u32 DadaArBuildGraphOpenPlayBackendWithTap(da_u8 *pkt, da_u32 cap, da_u32 token);
da_u32 DadaArBuildGraphOpenCapBackend(da_u8 *pkt, da_u32 cap, da_u32 token);
da_u32 DadaArBuildGraphOpenCapBackendWithHostTxPayload(da_u8 *oob_buf, da_u32 cap);
da_u32 DadaArBuildGraphOpenCapBackendWithHostTx(da_u8 *pkt, da_u32 cap, da_u32 token);
da_u32 DadaArBuildSalSetCfg(da_u32 step, da_u32 token, da_u8 *pkt, da_u32 cap);
da_u32 DadaArBuildPlaybackSetCfg(da_u32 step, da_u32 token, da_u8 *pkt, da_u32 cap);
da_u32 DadaArBuildCaptureSetCfg(da_u32 step, da_u32 token, da_u8 *pkt, da_u32 cap);
da_u32 DadaArBuildVoiceVsidCfg(da_u8 *pkt, da_u32 cap, da_u32 token, da_u32 vsid);
da_u32 DadaArBuildVoiceVcpmRuntimeCfg(da_u8 *pkt, da_u32 cap, da_u32 token, da_u32 vsid, da_u32 volume_index);
da_u32 DadaArBuildVoiceMicMuteCfg(
    da_u8 *pkt,
    da_u32 cap,
    da_u32 token,
    const da_u32 *tx_vol_iids,
    da_u32 count,
    da_u32 muted
);
da_u32 DadaArBuildWriteBufferV2(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 dst_ep_iid,
    da_u32 token,
    da_u64 buf_dsp_addr,
    da_u32 mem_map_handle,
    da_u32 bytes
);
da_u32 DadaArBuildReadBufferV2(
    da_u8 *pkt,
    da_u32 src_port,
    da_u32 dst_ep_iid,
    da_u32 token,
    da_u64 buf_dsp_addr,
    da_u32 mem_map_handle,
    da_u32 bytes
);

/* WCD9395 register sequence table entry & dada-safe table accessor for unit tests */
typedef struct {
    da_u16 Reg;
    da_u8 Space; /* 0 = TX Macro, 1 = VA Macro, 2 = SoundWire WCD9395, 3 = Delay ms */
    da_u8 Value;
} DADA_MIC_REG_OP;

const DADA_MIC_REG_OP *DadaMicGetStartSequence(da_u32 *count_out);
const DADA_MIC_REG_OP *DadaMicGetBiasSequence(da_u32 *count_out);
const DADA_MIC_REG_OP *DadaMicGetSettledSequence(da_u32 *count_out);

#ifdef __cplusplus
}
#endif

#endif
