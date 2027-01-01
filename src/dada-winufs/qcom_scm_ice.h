/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm SM8750 ARM64 SCM + SHM Bridge + ICE Wrapped-Key programming. */

#ifndef DADA_WINUFS_QCOM_SCM_ICE_H
#define DADA_WINUFS_QCOM_SCM_ICE_H

#include <stdint.h>
#include <stddef.h>

struct _WINUFS_EXT;

#define QCOM_SCM_WRAPPED_KEY_SIZE  100U
#define QCOM_SCM_SW_SECRET_SIZE    32U

int64_t WinUfsScmProgramIceKey(
    struct _WINUFS_EXT *Ext,
    uint32_t SlotIndex,
    const uint8_t *WrappedKey,
    uint32_t KeySize,
    int64_t *OutShmStatus);

int64_t WinUfsScmClearIceKey(
    struct _WINUFS_EXT *Ext,
    uint32_t SlotIndex);

int64_t WinUfsScmDeriveSwSecret(
    struct _WINUFS_EXT *Ext,
    const uint8_t *WrappedKey,
    uint32_t KeySize,
    uint8_t OutSecret[QCOM_SCM_SW_SECRET_SIZE]);

#endif /* DADA_WINUFS_QCOM_SCM_ICE_H */
