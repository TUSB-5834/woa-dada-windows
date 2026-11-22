/* SPDX-License-Identifier: GPL-3.0-or-later */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "public.h"

static char buffer[4096];
static DADA_WLAN_SNAPSHOT snapshot;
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
    text("{\"collectorVersion\":"); number(DADA_WLAN_SNAPSHOT_VERSION);
    if (!error && (bytes != sizeof(snapshot) || snapshot.size != sizeof(snapshot) || snapshot.version != DADA_WLAN_SNAPSHOT_VERSION))
        error = ERROR_INVALID_DATA;
    field("error", error);
    if (!error) {
        field("stage", snapshot.stage);
        field("lastStatus", snapshot.last_status);
        field("interrupts", snapshot.interrupts);
        field("workerTicks", snapshot.worker_ticks);
        field("mhiReady", snapshot.mhi_ready);
        field("missionMode", snapshot.mission_mode);
        field("executionEnvironment", snapshot.execution_environment);
        field("systemError", snapshot.system_error);
        field("qmiStep", snapshot.qmi_step);
        field("qmiFailed", snapshot.qmi_failed);
        field("boardId", snapshot.board_id);
        field("wmiReady", snapshot.wmi_ready);
        field("scanState", snapshot.scan_state);
        field("apCount", snapshot.ap_count);
        field("runtimeReady", snapshot.runtime_ready);
        field("runtimeErrors", snapshot.runtime_errors);
        field("joinState", snapshot.join_state);
        field("joinFailed", snapshot.join_failed);
        field("dmaGuardReason", snapshot.dma_guard_reason);
        field("qmiMessage", snapshot.qmi_message);
        field("qmiResult", snapshot.qmi_result);
        field("qmiError", snapshot.qmi_error);
        field("smmuGuardReason", snapshot.smmu.dma_guard_reason);
        field("ufsDmaPath", snapshot.smmu.stream[0].dma_path);
        field("ufsSctlr", snapshot.smmu.stream[0].sctlr);
    }
    text("}\r\n");
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), buffer, used, &written, NULL);
    FlushFileBuffers(GetStdHandle(STD_OUTPUT_HANDLE));
    ExitProcess(error ? 1 : 0);
}
