/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "resource_contract.h"
const DWL_MEMORY_RESOURCE DwlMemoryResources[DWL_MEMORY_RESOURCES] = {
    {0x40400000, 0x200000, 0}, {0x40100000, 0x1000, 0},
    {0x40000000, 0x1000, 0}, {0x01c00000, 0x3000, 0},
    {0x15000000, 0x1000, 0}, {0x15001000, 0xff000, 1}
};
int DwlMemoryContractValid(const DWL_MEMORY_RESOURCE *resources, size_t count)
{
    if (!resources || count != DWL_MEMORY_RESOURCES) return 0;
    for (size_t i = 0; i < count; i++) {
        if (resources[i].base != DwlMemoryResources[i].base ||
            resources[i].bytes != DwlMemoryResources[i].bytes ||
            resources[i].read_only != DwlMemoryResources[i].read_only) return 0;
    }
    return 1;
}
