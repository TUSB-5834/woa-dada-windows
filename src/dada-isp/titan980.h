/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdint.h>

/* Dada uses identity DMA. Keep every ICP-visible allocation wholly inside
 * the selected subset of shared1 + shared2, including alignment padding. */
#define DADA_ICP_DMA_BEGIN 0xA0000000ULL
#define DADA_ICP_DMA_END   0xE0000000ULL

static inline int DadaIcpDmaFits(uint64_t pa, uint64_t bytes) {
    return bytes != 0 && pa >= DADA_ICP_DMA_BEGIN && pa < DADA_ICP_DMA_END &&
           bytes <= DADA_ICP_DMA_END - pa;
}

/* cam_v980_100_vcd_info. VCD 8 is a bandwidth vote, handled separately. */
static const uint32_t kPerfDomains[] = { 0u, 1u, 2u, 6u, 7u };
#define DADA_CESTA_BW_DOMAIN 8u
#define DADA_CESTA_VCD_STATUS(d) (0x266Cu + 0x210u * (d))

typedef struct {
    uint32_t Offset;
    uint32_t Value;
} DADA_TITAN_REG;

/* cam980_cpas100_addr_trans_client_info, populated by __cam_icp_v2_power_resume.
 * The first word is the enable register. Only ICP1 uses this translation. */
static const DADA_TITAN_REG kIcp1AddrTrans[] = {
    { 0x5508u, 1u }, { 0x5518u, 0x08000000u }, { 0x5520u, 0x04000000u },
    { 0x5528u, 0u }, { 0x5530u, 0xFC000000u }, { 0x5538u, 0u },
    { 0x5540u, 0xFC000000u }, { 0x5548u, 0u }
};

/* Reference only. dada.dtb selects enable-secure-qos-update, so SCM owns
 * these writes. Keep the enabled fields of ports 0..9 in table order.
 * The ICP0 and ICP1 descriptors (ports 10 and 11) are disabled. */
static const DADA_TITAN_REG kNrtQosReference[] = {
    { 0x5638u, 0x30u }, { 0x5838u, 0x30u }, /* IPE WR */
    { 0x6038u, 0x30u }, { 0x6238u, 0x30u }, /* OFE WR */
    { 0x6438u, 0x03u },                     /* OFE RD */
    { 0x6638u, 0x03u }, { 0x4A88u, 2u }, { 0x4AA0u, 0x14141414u }, /* CRE */
    { 0x6838u, 0x22u }, { 0x4B08u, 2u },   /* JPEG */
    { 0x4B20u, 0x10101010u }, { 0x4B24u, 0x10101010u },
    { 0x6A38u, 0x03u }, { 0x6C38u, 0x03u }, /* IPE RD */
    { 0x6E38u, 0x03u }                      /* CDM IPE/OFE */
};
