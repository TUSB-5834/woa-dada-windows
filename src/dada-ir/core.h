/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_IR_CORE_H
#define DADA_IR_CORE_H

#include "abi.h"

/* Xiaomi 15 (dada / SM8750-AB) QUPv3 Wrapper 2 SE7 IR SPI hardware map. */
#define DADA_IR_GCC_PHYS                0x00100000ULL
#define DADA_IR_GCC_SIZE                0x00060000u
#define DADA_IR_GCC_VOTE_REG            0x00052010u
#define DADA_IR_GCC_VOTE_CORE           (1u << 0)
#define DADA_IR_GCC_VOTE_S_AHB          (1u << 1)
#define DADA_IR_GCC_VOTE_M_AHB          (1u << 2)
#define DADA_IR_GCC_VOTE_CORE_2X        (1u << 3)
#define DADA_IR_GCC_VOTE_S7             (1u << 17)
#define DADA_IR_GCC_VOTE_ALL            (DADA_IR_GCC_VOTE_CORE | DADA_IR_GCC_VOTE_S_AHB | \
                                         DADA_IR_GCC_VOTE_M_AHB | DADA_IR_GCC_VOTE_CORE_2X | \
                                         DADA_IR_GCC_VOTE_S7)
#define DADA_IR_GCC_HALT_CORE           0x000232A0u
#define DADA_IR_GCC_HALT_S_AHB          0x0002329Cu
#define DADA_IR_GCC_HALT_M_AHB          0x00023298u
#define DADA_IR_GCC_HALT_CORE_2X        0x000232B4u
#define DADA_IR_GCC_HALT_S7             0x0001E8A8u
#define DADA_IR_GCC_S7_CMD_RCGR         0x0001E8B8u
#define DADA_IR_GCC_S7_CFG_RCGR         0x0001E8BCu
#define DADA_IR_GCC_S7_M_REG            0x0001E8C0u
#define DADA_IR_GCC_S7_N_REG            0x0001E8C4u
#define DADA_IR_GCC_S7_DFS_CMD          (DADA_IR_GCC_S7_CMD_RCGR + 0x14u)
#define DADA_IR_GCC_S7_DFS_CFG(l)       (DADA_IR_GCC_S7_CMD_RCGR + 0x1Cu + 4u * (l))
#define DADA_IR_GCC_S7_DFS_M(l)         (DADA_IR_GCC_S7_CMD_RCGR + 0x5Cu + 4u * (l))
#define DADA_IR_GCC_S7_DFS_N(l)         (DADA_IR_GCC_S7_CMD_RCGR + 0x9Cu + 4u * (l))

#define DADA_IR_SE_PHYS                 0x0089C000ULL
#define DADA_IR_SE_SIZE                 0x00004000u
#define DADA_IR_SE_ID                   7u
#define DADA_IR_SE_PROTO_SPI            1u
#define DADA_IR_GPI_SCRATCH0(pair)      (((uint32_t)(pair) << 16) | (DADA_IR_SE_PROTO_SPI << 4) | DADA_IR_SE_ID)

/* gpi_dma2@800000: ee_offset = 0x10000, GPII n at 0x00810000 + n * 0x4000 (n=0..4). */
#define DADA_IR_GPI_BASE_PHYS           0x00810000ULL
#define DADA_IR_GPI_STRIDE              0x00004000u
#define DADA_IR_GPI_MAX_PROBE           5u
#define DADA_IR_GPI_MAP_SIZE            (DADA_IR_GPI_STRIDE * DADA_IR_GPI_MAX_PROBE)

/* TLMM GPIO 29 = qup2_se7_l1 (SPI MOSI -> IR LED driver): 0x0F100000 + 29 * 0x1000. */
#define DADA_IR_TLMM_MOSI_PHYS          0x0F11D000ULL
#define DADA_IR_TLMM_MOSI_SIZE          0x00001000u
#define DADA_IR_GPIO29_ACTIVE_CTL       0x00000084u /* func=1 (qup2_se7_l1), drv=6mA (2<<6), bias=disable */
#define DADA_IR_GPIO29_IDLE_CTL         0x00000200u /* func=0 (gpio), OE=1 (bit 9), output driven LOW */

typedef struct {
    uint32_t Word[4];
} DADA_IR_TRE;

/* Decode SM8750 gcc_parent_map_0 RCG2 entry (TCXO=0, GPLL0_MAIN=1, GPLL0_EVEN=6). */
uint32_t DadaIrDecodeRcgRateHz(uint32_t cfg, uint32_t m_reg, uint32_t n_reg);

/* Select optimal (clk_idx, clk_div) for target SPI bit clock from RCG/DFS table. */
int DadaIrSelectSpiClock(
    int dfs_enabled,
    const uint32_t dfs_rates_hz[8],
    uint32_t rcg_rate_hz,
    uint32_t target_spi_hz,
    uint32_t *clk_idx_out,
    uint32_t *clk_div_out,
    uint32_t *actual_spi_hz_out
);

/* Build GPI DMA SPI TX-only TRE triplet (CONFIG0, GO TX_ONLY, DMA w/ Buffer). */
void DadaIrBuildConfig0Tre(DADA_IR_TRE *tre, uint32_t word_bits, uint32_t clk_idx, uint32_t clk_div);
void DadaIrBuildGoTxTre(DADA_IR_TRE *tre, uint32_t cs);
void DadaIrBuildDmaTxTre(DADA_IR_TRE *tre, uint64_t dma_addr, uint32_t length);

/* Encode alternating mark/space microsecond durations into active-high 8-bit MSB-first SPI bitstream. */
int DadaIrEncodePatternToSpi8(
    uint32_t carrier_hz,
    uint32_t duty_pct,
    const uint32_t *pattern_us,
    uint32_t pattern_count,
    uint32_t spi_hz,
    uint8_t *out_buf,
    uint32_t out_cap,
    uint32_t *out_bytes
);

/* Standard protocol microsecond pattern builders (for CLI tool & unit tests). */
uint32_t DadaIrBuildNecPattern(uint32_t code_msb, uint32_t *pattern_us, uint32_t cap);
uint32_t DadaIrBuildSamsungPattern(uint32_t code_msb, uint32_t *pattern_us, uint32_t cap);
uint32_t DadaIrBuildSonyPattern(uint32_t code_lsb, uint32_t bits, uint32_t *pattern_us, uint32_t cap);

#endif
