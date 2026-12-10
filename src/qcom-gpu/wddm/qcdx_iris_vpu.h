/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * SM8750 Iris VPU35 (Gen3.5, 4-pipe) Stage 1 Hardware Bring-Up & HFI Gen2 Core.
 */
#ifndef QCDX_IRIS_VPU_H
#define QCDX_IRIS_VPU_H

#include "qcdx_abi.h"

typedef struct QCDX_ADAPTER QCDX_ADAPTER;

NTSTATUS QcdxIrisHandleInfoEscape(QCDX_ADAPTER *a, qct_escape_dada_iris_info_t *info);
VOID QcdxIrisShutdown(QCDX_ADAPTER *a);

#endif /* QCDX_IRIS_VPU_H */
