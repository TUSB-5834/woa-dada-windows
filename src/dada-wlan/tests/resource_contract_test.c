/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../resource_contract.h"
int main(void)
{
    DWL_MEMORY_RESOURCE resources[DWL_MEMORY_RESOURCES];
    memcpy(resources, DwlMemoryResources, sizeof(resources));
    assert(DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES));
    assert(!DwlMemoryContractValid(NULL, DWL_MEMORY_RESOURCES));
    assert(!DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES - 1));
    assert(!DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES + 1));
    for (unsigned i = 0; i < DWL_MEMORY_RESOURCES; i++) {
        resources[i].base++; assert(!DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES)); resources[i].base--;
        resources[i].bytes++; assert(!DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES)); resources[i].bytes--;
        resources[i].read_only ^= 1; assert(!DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES)); resources[i].read_only ^= 1;
    }
    resources[5].bytes = 0x200000; /* Reject legacy wider SMMU apertures. */
    assert(!DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES));
    memcpy(resources, DwlMemoryResources, sizeof(resources));
    resources[1] = resources[0]; assert(!DwlMemoryContractValid(resources, DWL_MEMORY_RESOURCES));
    puts("WLAN resource tests passed: exact board apertures, readonly context, duplicates and malformed lists");
}
