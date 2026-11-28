/* SPDX-License-Identifier: GPL-3.0-or-later */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "public.h"

static char buffer[4096];
static DADA_WLAN_EXTENDED_SNAPSHOT snapshot;
static unsigned used;
static void text(const char *s) { while (*s && used < sizeof(buffer)) buffer[used++] = *s++; }
static void number(uint32_t value)
{
    char digits[10]; unsigned count = 0;
    do { digits[count++] = (char)('0' + value % 10); value /= 10; } while (value);
    while (count && used < sizeof(buffer)) buffer[used++] = digits[--count];
}
static void field(const char *name, uint32_t value)
{
    text(",\""); text(name); text("\":"); number(value);
}
void mainCRTStartup(void)
{
    HANDLE device = CreateFileW(L"\\\\.\\DadaWlanDiag", GENERIC_READ,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    DWORD bytes = 0, error = 0, written;
    if (device == INVALID_HANDLE_VALUE) error = GetLastError();
    else {
        if (!DeviceIoControl(device, DADA_WLAN_SNAPSHOT_IOCTL, NULL, 0,
                             &snapshot, sizeof(snapshot), &bytes, NULL)) error = GetLastError();
        CloseHandle(device);
    }
    text("{\"collectorVersion\":"); number(2);
    if (!error && ((bytes != sizeof(snapshot) && bytes != sizeof(snapshot.base)) ||
                   snapshot.base.size != sizeof(snapshot.base) || snapshot.base.version != DADA_WLAN_SNAPSHOT_VERSION))
        error = ERROR_INVALID_DATA;
    field("error", error);
    if (!error) {
        field("stage", snapshot.base.stage);
        field("lastStatus", snapshot.base.last_status);
        field("interrupts", snapshot.base.interrupts);
        field("workerTicks", snapshot.base.worker_ticks);
        field("mhiReady", snapshot.base.mhi_ready);
        field("missionMode", snapshot.base.mission_mode);
        field("executionEnvironment", snapshot.base.execution_environment);
        field("systemError", snapshot.base.system_error);
        field("qmiStep", snapshot.base.qmi_step);
        field("qmiFailed", snapshot.base.qmi_failed);
        field("boardId", snapshot.base.board_id);
        field("wmiReady", snapshot.base.wmi_ready);
        field("scanState", snapshot.base.scan_state);
        field("apCount", snapshot.base.ap_count);
        field("runtimeReady", snapshot.base.runtime_ready);
        field("runtimeErrors", snapshot.base.runtime_errors);
        field("joinState", snapshot.base.join_state);
        field("joinFailed", snapshot.base.join_failed);
        field("dmaGuardReason", snapshot.base.dma_guard_reason);
        field("qmiMessage", snapshot.base.qmi_message);
        field("qmiResult", snapshot.base.qmi_result);
        field("qmiError", snapshot.base.qmi_error);
        field("smmuGuardReason", snapshot.base.smmu.dma_guard_reason);
        field("ufsDmaPath", snapshot.base.smmu.stream[0].dma_path);
        field("ufsSctlr", snapshot.base.smmu.stream[0].sctlr);
        if (bytes == sizeof(snapshot)) {
            field("scanRequests", snapshot.scan.scan_requests);
            field("scanLiveRequests", snapshot.scan.scan_live_requests);
            field("scanLiveBatches", snapshot.scan.scan_live_batches);
            field("scanFirstLiveMs", snapshot.scan.scan_first_live_ms);
            field("connectRequests", snapshot.scan.connect_requests);
            field("connectDeferred", snapshot.scan.connect_deferred);
            field("connectEvaluated", snapshot.scan.connect_evaluated);
            field("connectStatus", snapshot.scan.connect_status);
        }
    }
    text("}\r\n");
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), buffer, used, &written, NULL);
    FlushFileBuffers(GetStdHandle(STD_OUTPUT_HANDLE));
    ExitProcess(error ? 1 : 0);
}
