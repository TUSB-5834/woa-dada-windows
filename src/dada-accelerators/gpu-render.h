/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#pragma once
#include <ntifs.h>

typedef enum {
    DadaRenderEntry = 100,
    DadaRenderInitialize,
    DadaRenderAddDevice,
    DadaRenderStartDevice,
    DadaRenderBind,
    DadaRenderPower,
    DadaRenderMmu,
    DadaRenderBuffers,
    DadaRenderGmu,
    DadaRenderCore,
    DadaRenderMemory,
    DadaRenderWorker,
    DadaRenderReady,
    DadaRenderDxgkRegistration,
    DadaRenderBridgeRegistration,
    DadaRenderDeviceInfo,
    DadaRenderResources,
    DadaRenderAddComplete,
    DadaRenderDisplayStart,
    DadaRenderScanoutStart,
    DadaRenderBridgeAttach,
    DadaRenderPowerState,
    DadaRenderPanelClocks,
    DadaRenderCommitVidPn,
    DadaRenderSetRate,
    DadaRenderBrightness
} DADA_RENDER_STAGE;

VOID DadaRenderOpenTrace(PDRIVER_OBJECT driver);
VOID DadaRenderCloseTrace(VOID);
VOID DadaRenderRecord(DADA_RENDER_STAGE stage, NTSTATUS status);
NTSTATUS DadaRenderAuthenticate(VOID);
