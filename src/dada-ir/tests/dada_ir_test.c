/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../core.h"

static void test_rcg_and_dfs_clock_selection(void) {
    /* 1. Direct TCXO 19.2 MHz (src=0, hid_div=0 or 1, mode=0) -> 19.2 MHz. */
    assert(DadaIrDecodeRcgRateHz(0x00000000u, 0u, 0u) == 19200000u);
    assert(DadaIrDecodeRcgRateHz(0x00000001u, 0u, 0u) == 19200000u);

    /* 2. GPLL0_EVEN 300 MHz * 4 / 15 = 80 MHz (cfg=0x2601, m=4, n=~(15-4)=0xFFF4). */
    assert(DadaIrDecodeRcgRateHz(0x00002601u, 4u, 0xFFF4u) == 80000000u);

    /* 3. GPLL0_MAIN 600 MHz / 5 (hid = 2*5 - 1 = 9) = 120 MHz. */
    assert(DadaIrDecodeRcgRateHz((1u << 8) | 9u, 0u, 0u) == 120000000u);

    /* 4. Non-DFS selection for 1.92 MHz from 19.2 MHz TCXO => idx=0, div=10, exact 1.92 MHz. */
    uint32_t idx = 99u, div = 0u, actual = 0u;
    assert(DadaIrSelectSpiClock(0, NULL, 19200000u, 1920000u, &idx, &div, &actual) == 1);
    assert(idx == 0u && div == 10u && actual == 1920000u);

    /* 5. DFS table selection: picks exact level 0 (19.2 MHz / 10) for 1.92 MHz,
     *    and picks level 4 (80 MHz / 700 = 114285 Hz) for 114285 Hz. */
    const uint32_t dfs[8] = { 19200000u, 32000000u, 48000000u, 64000000u, 80000000u, 96000000u, 100000000u, 120000000u };
    assert(DadaIrSelectSpiClock(1, dfs, 0u, 1920000u, &idx, &div, &actual) == 1);
    assert(idx == 0u && div == 10u && actual == 1920000u);

    assert(DadaIrSelectSpiClock(1, dfs, 0u, 114285u, &idx, &div, &actual) == 1);
    assert(actual >= 114200u && actual <= 114350u);

    /* Out-of-range SPI clock rejected. */
    assert(DadaIrSelectSpiClock(0, NULL, 19200000u, 1000u, &idx, &div, &actual) == 0);
    assert(DadaIrSelectSpiClock(0, NULL, 19200000u, 25000000u, &idx, &div, &actual) == 0);
}

static void test_gpi_tre_encoding(void) {
    /* Verify Xiaomi 15 QUPv3_2 SE7 SPI scratch0 & TREs match msm_gpi.h and qcom-ir. */
    assert(DADA_IR_GPI_SCRATCH0(1u) == 0x00010017u);
    assert(DADA_IR_GPI_SCRATCH0(0u) == 0x00000017u);

    DADA_IR_TRE c0, go, dma;
    DadaIrBuildConfig0Tre(&c0, 8u, 4u, 0x2BCu);
    assert(c0.Word[0] == 0x03000004u);
    assert(c0.Word[1] == 0x00000000u);
    assert(c0.Word[2] == 0x000402BCu);
    assert(c0.Word[3] == 0x00220001u);

    DadaIrBuildGoTxTre(&go, 0u);
    assert(go.Word[0] == 0x00000001u);
    assert(go.Word[1] == 0u && go.Word[2] == 0u && go.Word[3] == 0x00200001u);

    DadaIrBuildDmaTxTre(&dma, 0x81234000ULL, 24000u);
    assert(dma.Word[0] == 0x81234000u);
    assert(dma.Word[1] == 0u);
    assert(dma.Word[2] == 24000u);
    assert(dma.Word[3] == 0x00100200u);
}

static void test_carrier_waveform_and_protocols(void) {
    /* 1. Single 1000 us mark + 1000 us space at 38 kHz, 30% duty, 1.92 MHz SPI. */
    static uint8_t buf[32768];
    const uint32_t pat[2] = { 1000u, 1000u };
    uint32_t out_bytes = 0u;
    assert(DadaIrEncodePatternToSpi8(38000u, 30u, pat, 2u, 1920000u, buf, sizeof(buf), &out_bytes) == 1);
    /* 2000 us * 1.92 MHz = 3840 bits = 480 bytes + 1 trailing zero byte = 481 bytes. */
    assert(out_bytes == 481u);
    assert(buf[out_bytes - 1u] == 0u); /* LED safety: trailing byte must be 0x00 */

    /* Count 1-bits and rising edges in mark (first 1920 bits = 240 bytes) and space (next 240 bytes). */
    uint32_t mark_ones = 0u, rising_edges = 0u, prev = 0u;
    for (uint32_t b = 0u; b < 1920u; b++) {
        uint32_t bit = (buf[b >> 3] >> (7u - (b & 7u))) & 1u;
        mark_ones += bit;
        if (bit && !prev) rising_edges++;
        prev = bit;
    }
    /* Expect ~38 carrier cycles in 1000 us and ~30% duty (~576 ones). */
    assert(rising_edges >= 37u && rising_edges <= 39u);
    assert(mark_ones >= 550u && mark_ones <= 610u);

    /* Space half must be 100% zero. */
    for (uint32_t i = 240u; i < out_bytes; i++) {
        assert(buf[i] == 0u);
    }

    /* 2. NEC 32-bit, Samsung 32-bit, and Sony 12-bit builders + encoding. */
    uint32_t p[128];
    uint32_t n_nec = DadaIrBuildNecPattern(0x00FF01FEu, p, 128u);
    assert(n_nec == 67u && p[0] == 9000u && p[1] == 4500u && p[66] == 560u);
    assert(DadaIrEncodePatternToSpi8(38000u, 30u, p, n_nec, 1920000u, buf, sizeof(buf), &out_bytes) == 1);
    assert(out_bytes > 14000u && out_bytes < 18000u && buf[out_bytes - 1u] == 0u);

    uint32_t n_sam = DadaIrBuildSamsungPattern(0xE0E040BFu, p, 128u);
    assert(n_sam == 67u && p[0] == 4500u && p[1] == 4500u);
    assert(DadaIrEncodePatternToSpi8(38000u, 33u, p, n_sam, 1920000u, buf, sizeof(buf), &out_bytes) == 1);
    assert(out_bytes > 13000u && out_bytes < 17000u && buf[out_bytes - 1u] == 0u);

    uint32_t n_sony = DadaIrBuildSonyPattern(0x0A90u, 12u, p, 128u);
    assert(n_sony == 25u && p[0] == 2400u);
    assert(DadaIrEncodePatternToSpi8(40000u, 33u, p, n_sony, 1920000u, buf, sizeof(buf), &out_bytes) == 1);
    assert(out_bytes > 4000u && out_bytes < 7000u && buf[out_bytes - 1u] == 0u);

    /* 3. Bounds/rejection checks. */
    assert(DadaIrEncodePatternToSpi8(10000u, 30u, pat, 2u, 1920000u, buf, sizeof(buf), &out_bytes) == 0);
    assert(DadaIrEncodePatternToSpi8(38000u, 80u, pat, 2u, 1920000u, buf, sizeof(buf), &out_bytes) == 0);
    assert(DadaIrEncodePatternToSpi8(38000u, 30u, pat, 2u, 1920000u, buf, 100u, &out_bytes) == 0);
}

int main(void) {
    test_rcg_and_dfs_clock_selection();
    test_gpi_tre_encoding();
    test_carrier_waveform_and_protocols();
    puts("Dada IR host unit tests passed: SM8750 RCG/DFS clock solver, QUPv3_2 SE7 GPI TREs, 38/40kHz carrier modulator, NEC/Samsung/Sony protocols");
    return 0;
}
