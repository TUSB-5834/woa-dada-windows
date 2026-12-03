/* SPDX-License-Identifier: GPL-3.0-or-later */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "public.h"

static char buffer[16384];
static DADA_WLAN_GROUP_SNAPSHOT response;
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
static const char *const reason_names[] = {
#define WCN_REASON_NAME(name) #name,
    WCN_CONNECT_REASONS(WCN_REASON_NAME)
#undef WCN_REASON_NAME
};
static void reason(uint32_t value)
{
    text("\""); text(value < WcnReasonCount ? reason_names[value] : "Unknown"); text("\"");
}
static void array(const char *name, const uint32_t *values, uint32_t count, uint32_t capacity)
{
    text(",\""); text(name); text("\":[");
    for (uint32_t i = 0; i < count && i < capacity; i++) {
        if (i) text(",");
        number(values[i]);
    }
    text("]");
}
static void evaluation(const char *name, const WCN_CONNECT_EVALUATION *e)
{
    text(",\""); text(name); text("\":");
    if (!e->sequence) { text("null"); return; }
    text("{\"sequence\":"); number(e->sequence);
    field("transaction", e->transaction);
    field("status", e->status);
    text(",\"reason\":"); reason(e->reason);
    field("scanPassed", e->scan_passed);
    field("ssidCount", e->ssid_count);
    field("ssidLength", e->ssid_length);
    field("preferredCount", e->preferred_count);
    field("authCount", e->auth_count);
    array("auth", e->auth, e->auth_count, ARRAYSIZE(e->auth));
    field("unicastCount", e->unicast_count);
    array("unicast", e->unicast, e->unicast_count, ARRAYSIZE(e->unicast));
    field("multicastCount", e->multicast_count);
    array("multicast", e->multicast, e->multicast_count, ARRAYSIZE(e->multicast));
    field("pmfRequested", e->pmf_requested);
    field("pmfAvailable", e->pmf_available);
    field("hidden", e->hidden);
    field("cipher", e->cipher);
    field("considered", e->considered);
    field("matched", e->matched);
    if (e->wps_retries) {
        field("wpsRetries", e->wps_retries);
        text(",\"wpsFirstReject\":"); reason(e->wps_first_reject);
    }
    if (e->first_reject) {
        text(",\"firstReject\":"); reason(e->first_reject);
        field("firstIndex", e->first_index);
        field("firstChannel", e->first_facts.channel);
        field("firstFrequency", e->first_facts.frequency);
        field("firstChannelFlags", e->first_facts.channel_flags);
        field("firstMandatoryRate", e->first_facts.mandatory_rate);
        field("firstRsnGroupSuite", e->first_facts.rsn_group_suite);
        field("firstRsnCaps", e->first_facts.rsn_caps);
        field("firstWantedAkm", e->first_facts.wanted_akm);
        field("firstFtFlags", e->first_facts.ft_flags);
    }
    text(",\"rejections\":{");
    unsigned emitted = 0;
    for (unsigned i = 1; i < WcnReasonCount; i++) {
        if (!e->rejections[i]) continue;
        if (emitted++) text(",");
        reason(i); text(":"); number(e->rejections[i]);
    }
    text("}}");
}
void mainCRTStartup(void)
{
    const DADA_WLAN_CONNECT_SNAPSHOT *snapshot = &response.connect;
    HANDLE device = CreateFileW(L"\\\\.\\DadaWlanDiag", GENERIC_READ,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    DWORD bytes = 0, error = 0, written;
    if (device == INVALID_HANDLE_VALUE) error = GetLastError();
    else {
        if (!DeviceIoControl(device, DADA_WLAN_SNAPSHOT_IOCTL, NULL, 0,
                             &response, sizeof(response), &bytes, NULL)) error = GetLastError();
        CloseHandle(device);
    }
    text("{\"collectorVersion\":"); number(4);
    if (!error && ((bytes != sizeof(response) && bytes != sizeof(*snapshot) && bytes != sizeof(snapshot->previous) && bytes != sizeof(snapshot->previous.base)) ||
                   snapshot->previous.base.size != sizeof(snapshot->previous.base) || snapshot->previous.base.version != DADA_WLAN_SNAPSHOT_VERSION))
        error = ERROR_INVALID_DATA;
    field("error", error);
    if (!error) {
        field("stage", snapshot->previous.base.stage);
        field("lastStatus", snapshot->previous.base.last_status);
        field("interrupts", snapshot->previous.base.interrupts);
        field("workerTicks", snapshot->previous.base.worker_ticks);
        field("mhiReady", snapshot->previous.base.mhi_ready);
        field("missionMode", snapshot->previous.base.mission_mode);
        field("executionEnvironment", snapshot->previous.base.execution_environment);
        field("systemError", snapshot->previous.base.system_error);
        field("qmiStep", snapshot->previous.base.qmi_step);
        field("qmiFailed", snapshot->previous.base.qmi_failed);
        field("boardId", snapshot->previous.base.board_id);
        field("wmiReady", snapshot->previous.base.wmi_ready);
        field("scanState", snapshot->previous.base.scan_state);
        field("apCount", snapshot->previous.base.ap_count);
        field("runtimeReady", snapshot->previous.base.runtime_ready);
        field("runtimeErrors", snapshot->previous.base.runtime_errors);
        field("joinState", snapshot->previous.base.join_state);
        field("joinFailed", snapshot->previous.base.join_failed);
        field("dmaGuardReason", snapshot->previous.base.dma_guard_reason);
        field("qmiMessage", snapshot->previous.base.qmi_message);
        field("qmiResult", snapshot->previous.base.qmi_result);
        field("qmiError", snapshot->previous.base.qmi_error);
        field("smmuGuardReason", snapshot->previous.base.smmu.dma_guard_reason);
        field("ufsDmaPath", snapshot->previous.base.smmu.stream[0].dma_path);
        field("ufsSctlr", snapshot->previous.base.smmu.stream[0].sctlr);
        if (bytes >= sizeof(snapshot->previous)) {
            field("scanRequests", snapshot->previous.scan.scan_requests);
            field("scanLiveRequests", snapshot->previous.scan.scan_live_requests);
            field("scanLiveBatches", snapshot->previous.scan.scan_live_batches);
            field("scanFirstLiveMs", snapshot->previous.scan.scan_first_live_ms);
            field("connectRequests", snapshot->previous.scan.connect_requests);
            field("connectDeferred", snapshot->previous.scan.connect_deferred);
            field("connectEvaluated", snapshot->previous.scan.connect_evaluated);
            field("connectStatus", snapshot->previous.scan.connect_status);
        }
        if (bytes >= sizeof(*snapshot)) {
            evaluation("lastConnect", &snapshot->last);
            evaluation("lastFailedConnect", &snapshot->last_failed);
        }
        if (bytes == sizeof(response)) {
            field("tkipSelected", response.tkip_selected);
            field("tkipKeysParsed", response.tkip_keys_parsed);
            field("tkipKeysSent", response.tkip_keys_sent);
            field("tkipKeysReady", response.tkip_keys_ready);
            field("tkipRx", response.tkip_rx);
            field("tkipMicFailures", response.tkip_mic_failures);
            field("stationGroupTkip", response.station_group_tkip);
            field("stationAuthorized", response.station_authorized);
        }
    }
    text("}\r\n");
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), buffer, used, &written, NULL);
    FlushFileBuffers(GetStdHandle(STD_OUTPUT_HANDLE));
    ExitProcess(error ? 1 : 0);
}
