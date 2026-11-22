/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_WLAN_RESOURCE_CONTRACT_H
#define DADA_WLAN_RESOURCE_CONTRACT_H
#include <stddef.h>
#include <stdint.h>
#define DWL_MEMORY_RESOURCES 6u
typedef struct { uint64_t base; uint32_t bytes, read_only; } DWL_MEMORY_RESOURCE;
extern const DWL_MEMORY_RESOURCE DwlMemoryResources[DWL_MEMORY_RESOURCES];
int DwlMemoryContractValid(const DWL_MEMORY_RESOURCE *resources, size_t count);
#endif
