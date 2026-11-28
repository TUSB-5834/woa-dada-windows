/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "core.h"

uint32_t DadaIrDecodeRcgRateHz(uint32_t cfg, uint32_t m_reg, uint32_t n_reg) {
    uint32_t src = (cfg >> 8) & 0x7u;
    uint64_t parent_hz = 0;
    /* SM8750 gcc_parent_map_0 (gcc-sun.c): TCXO=0, GPLL0_MAIN=1, GPLL0_EVEN=6. */
    if (src == 0u) parent_hz = 19200000ULL;
    else if (src == 1u) parent_hz = 600000000ULL;
    else if (src == 6u) parent_hz = 300000000ULL;
    else return 0u;

    uint32_t hid = cfg & 0x1Fu;
    uint64_t rate = (hid != 0u) ? ((parent_hz * 2ULL) / (uint64_t)(hid + 1u)) : parent_hz;

    uint32_t mode = (cfg >> 12) & 0x3u;
    if (mode != 0u) {
        uint32_t m = m_reg & 0xFFFFu;
        uint32_t n = ((~n_reg) & 0xFFFFu) + m;
        if (m == 0u || n == 0u || m > n) return 0u;
        rate = (rate * (uint64_t)m) / (uint64_t)n;
    }
    if (rate == 0ULL || rate > 600000000ULL) return 0u;
    return (uint32_t)rate;
}

int DadaIrSelectSpiClock(
    int dfs_enabled,
    const uint32_t dfs_rates_hz[8],
    uint32_t rcg_rate_hz,
    uint32_t target_spi_hz,
    uint32_t *clk_idx_out,
    uint32_t *clk_div_out,
    uint32_t *actual_spi_hz_out
) {
    if (!clk_idx_out || !clk_div_out || !actual_spi_hz_out) return 0;
    if (target_spi_hz == 0u) target_spi_hz = DADA_IR_DEFAULT_SPI_HZ;
    if (target_spi_hz < DADA_IR_MIN_SPI_HZ || target_spi_hz > DADA_IR_MAX_SPI_HZ) return 0;

    uint32_t best_idx = 0u;
    uint32_t best_div = 0u;
    uint32_t best_actual = 0u;
    uint32_t best_err = 0xFFFFFFFFu;

    uint32_t levels = dfs_enabled ? 8u : 1u;
    for (uint32_t i = 0u; i < levels; i++) {
        uint32_t src_hz = dfs_enabled ? (dfs_rates_hz ? dfs_rates_hz[i] : 0u) : rcg_rate_hz;
        if (src_hz < target_spi_hz) continue;

        /* Try nearest integer divider (round to nearest, clamped to 1..4095). */
        uint32_t div = (src_hz + target_spi_hz / 2u) / target_spi_hz;
        if (div == 0u) div = 1u;
        if (div > 4095u) continue;

        uint32_t actual = src_hz / div;
        uint32_t err = (actual >= target_spi_hz) ? (actual - target_spi_hz) : (target_spi_hz - actual);
        if (err < best_err) {
            best_err = err;
            best_idx = i;
            best_div = div;
            best_actual = actual;
            if (err == 0u) break;
        }
    }

    if (best_div == 0u || best_actual == 0u) return 0;
    *clk_idx_out = best_idx;
    *clk_div_out = best_div;
    *actual_spi_hz_out = best_actual;
    return 1;
}

void DadaIrBuildConfig0Tre(DADA_IR_TRE *tre, uint32_t word_bits, uint32_t clk_idx, uint32_t clk_div) {
    /* MSM_GPI_SPI_CONFIG0_TRE:
     *   word0 = (pack=3 << 24) | (flags=0 << 8) | (word_bits - 4)
     *   word1 = 0 (zero inter-word and cs-clk delay for gapless IR carrier)
     *   word2 = ((clk_idx & 0xF) << 16) | (clk_div & 0xFFF)
     *   word3 = (0x22 << 16) | CHAIN(1)
     */
    if (word_bits < 4u) word_bits = 8u;
    if (word_bits > 32u) word_bits = 32u;
    tre->Word[0] = (3u << 24) | ((word_bits - 4u) & 0x1Fu);
    tre->Word[1] = 0u;
    tre->Word[2] = ((clk_idx & 0xFu) << 16) | (clk_div & 0xFFFu);
    tre->Word[3] = 0x00220001u;
}

void DadaIrBuildGoTxTre(DADA_IR_TRE *tre, uint32_t cs) {
    /* MSM_GPI_SPI_GO_TRE: cmd = 1 (SPI_TX_ONLY), cs, flags=0, chain=1 (no rx link). */
    tre->Word[0] = ((cs & 0x7u) << 8) | 1u;
    tre->Word[1] = 0u;
    tre->Word[2] = 0u;
    tre->Word[3] = 0x00200001u;
}

void DadaIrBuildDmaTxTre(DADA_IR_TRE *tre, uint64_t dma_addr, uint32_t length) {
    /* MSM_GPI_DMA_W_BUFFER_TRE: type=0x10, ieot=1 (bit 9), chain=0. */
    tre->Word[0] = (uint32_t)(dma_addr & 0xFFFFFFFFULL);
    tre->Word[1] = (uint32_t)(dma_addr >> 32);
    tre->Word[2] = length & 0x00FFFFFFu;
    tre->Word[3] = 0x00100200u;
}

int DadaIrEncodePatternToSpi8(
    uint32_t carrier_hz,
    uint32_t duty_pct,
    const uint32_t *pattern_us,
    uint32_t pattern_count,
    uint32_t spi_hz,
    uint8_t *out_buf,
    uint32_t out_cap,
    uint32_t *out_bytes
) {
    if (!pattern_us || !out_buf || !out_bytes) return 0;
    if (pattern_count == 0u || pattern_count > DADA_IR_MAX_PATTERN_COUNT) return 0;
    if (carrier_hz < DADA_IR_MIN_CARRIER_HZ || carrier_hz > DADA_IR_MAX_CARRIER_HZ) return 0;
    if (spi_hz < carrier_hz * 3u || spi_hz > DADA_IR_MAX_SPI_HZ) return 0;
    if (duty_pct == 0u) duty_pct = DADA_IR_DEFAULT_DUTY_PCT;
    if (duty_pct < 10u || duty_pct > 50u) return 0;

    uint64_t total_us = 0ULL;
    for (uint32_t i = 0u; i < pattern_count; i++) {
        if (pattern_us[i] == 0u || pattern_us[i] > DADA_IR_MAX_TOTAL_US) return 0;
        total_us += (uint64_t)pattern_us[i];
        if (total_us > DADA_IR_MAX_TOTAL_US) return 0;
    }

    uint64_t total_bits = (total_us * (uint64_t)spi_hz + 500000ULL) / 1000000ULL;
    /* Reserve 1 trailing zero byte so MOSI always settles LOW before GPIO idle switch. */
    uint64_t needed_bytes = (total_bits + 7ULL) / 8ULL + 1ULL;
    if (needed_bytes == 0ULL || needed_bytes > (uint64_t)out_cap || needed_bytes > (uint64_t)DADA_IR_MAX_RAW_BYTES) {
        return 0;
    }

    uint32_t total_bytes = (uint32_t)needed_bytes;
    uint32_t out_pos = 0u;
    uint8_t cur_byte = 0u;

    /* Carrier period in SPI bits (exact integer Bresenham accumulator to avoid long-frame drift).
     * Write each output byte strictly once so encoding directly into MmNonCached DMA memory stays <1 ms. */
    uint64_t bit_idx = 0ULL;
    uint64_t elapsed_us = 0ULL;
    for (uint32_t seg = 0u; seg < pattern_count; seg++) {
        elapsed_us += (uint64_t)pattern_us[seg];
        uint64_t seg_end_bit = (elapsed_us * (uint64_t)spi_hz + 500000ULL) / 1000000ULL;
        if (seg_end_bit > total_bits) seg_end_bit = total_bits;

        if ((seg & 1u) == 0u) {
            /* Mark segment: modulate active-high carrier at carrier_hz and duty_pct%. */
            uint64_t phase = 0ULL;
            uint64_t high_threshold = ((uint64_t)spi_hz * (uint64_t)duty_pct) / 100ULL;
            if (high_threshold < (uint64_t)carrier_hz) {
                high_threshold = (uint64_t)carrier_hz; /* At least 1 high bit per carrier cycle */
            }
            while (bit_idx < seg_end_bit) {
                if (phase < high_threshold) {
                    cur_byte |= (uint8_t)(0x80u >> (bit_idx & 7u));
                }
                phase += (uint64_t)carrier_hz;
                if (phase >= (uint64_t)spi_hz) {
                    phase -= (uint64_t)spi_hz;
                }
                bit_idx++;
                if ((bit_idx & 7u) == 0u) {
                    out_buf[out_pos++] = cur_byte;
                    cur_byte = 0u;
                }
            }
        } else {
            /* Space segment: flush any partial byte, then emit whole zero bytes. */
            if (bit_idx < seg_end_bit && (bit_idx & 7u) != 0u) {
                uint64_t next_byte_bit = (bit_idx + 7ULL) & ~7ULL;
                if (seg_end_bit >= next_byte_bit) {
                    out_buf[out_pos++] = cur_byte;
                    cur_byte = 0u;
                    bit_idx = next_byte_bit;
                } else {
                    bit_idx = seg_end_bit;
                }
            }
            uint64_t full_zero_bytes = (seg_end_bit - bit_idx) >> 3;
            for (uint64_t z = 0ULL; z < full_zero_bytes; z++) {
                out_buf[out_pos++] = 0u;
            }
            bit_idx += full_zero_bytes << 3;
            if (bit_idx < seg_end_bit) {
                bit_idx = seg_end_bit;
            }
        }
    }

    if ((bit_idx & 7u) != 0u) {
        out_buf[out_pos++] = cur_byte;
    }
    while (out_pos < total_bytes) {
        out_buf[out_pos++] = 0u;
    }

    *out_bytes = total_bytes;
    return 1;
}

uint32_t DadaIrBuildNecPattern(uint32_t code_msb, uint32_t *pattern_us, uint32_t cap) {
    if (!pattern_us || cap < 67u) return 0u;
    uint32_t n = 0u;
    pattern_us[n++] = 9000u;
    pattern_us[n++] = 4500u;
    for (uint32_t i = 0u; i < 32u; i++) {
        pattern_us[n++] = 560u;
        pattern_us[n++] = (code_msb & (0x80000000u >> i)) ? 1690u : 560u;
    }
    pattern_us[n++] = 560u;
    return n;
}

uint32_t DadaIrBuildSamsungPattern(uint32_t code_msb, uint32_t *pattern_us, uint32_t cap) {
    if (!pattern_us || cap < 67u) return 0u;
    uint32_t n = 0u;
    pattern_us[n++] = 4500u;
    pattern_us[n++] = 4500u;
    for (uint32_t i = 0u; i < 32u; i++) {
        pattern_us[n++] = 560u;
        pattern_us[n++] = (code_msb & (0x80000000u >> i)) ? 1680u : 560u;
    }
    pattern_us[n++] = 560u;
    return n;
}

uint32_t DadaIrBuildSonyPattern(uint32_t code_lsb, uint32_t bits, uint32_t *pattern_us, uint32_t cap) {
    if (!pattern_us || (bits != 12u && bits != 15u && bits != 20u)) return 0u;
    if (cap < 1u + 2u * bits) return 0u;
    uint32_t n = 0u;
    pattern_us[n++] = 2400u;
    for (uint32_t i = 0u; i < bits; i++) {
        pattern_us[n++] = 600u;
        pattern_us[n++] = ((code_lsb >> i) & 1u) ? 1200u : 600u;
    }
    return n;
}
