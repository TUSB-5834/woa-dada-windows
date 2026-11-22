/* SPDX-License-Identifier: GPL-3.0-or-later */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "drv/public.h"

static char buffer[4096];
static DADA_TOUCH_SNAPSHOT snapshot;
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
    HANDLE device = CreateFileW(L"\\\\.\\DadaTouchDiag", GENERIC_READ,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    DWORD bytes = 0, error = 0, written;
    if (device == INVALID_HANDLE_VALUE) error = GetLastError();
    else {
        if (!DeviceIoControl(device, DADA_TOUCH_SNAPSHOT_IOCTL, NULL, 0,
                             &snapshot, sizeof(snapshot), &bytes, NULL)) error = GetLastError();
        CloseHandle(device);
    }
    text("{\"collectorVersion\":"); number(DADA_TOUCH_SNAPSHOT_VERSION);
    if (!error && (bytes != sizeof(snapshot) || snapshot.size != sizeof(snapshot) || snapshot.version != DADA_TOUCH_SNAPSHOT_VERSION))
        error = ERROR_INVALID_DATA;
    field("error", error);
    if (!error) {
        field("stage", snapshot.stage); field("lastStatus", snapshot.last_status); field("ready", snapshot.ready);
        field("gpiInstance", snapshot.gpi_instance); field("sourceClockHz", snapshot.source_clock_hz);
        field("spiDivider", snapshot.spi_divider); field("messages", snapshot.messages);
        field("frames", snapshot.frames); field("invalidFrames", snapshot.invalid_frames);
        field("reportsDelivered", snapshot.reports_delivered); field("maxX", snapshot.max_x);
        field("maxY", snapshot.max_y); field("maxContacts", snapshot.max_contacts);
        field("firmwareBuild", snapshot.firmware_build); field("lastCommand", snapshot.last_command);
        field("lastResponse", snapshot.last_response); field("lastLength", snapshot.last_length);
        field("initializationStage", snapshot.initialization_stage);
        field("touchReports", snapshot.touch_reports); field("rawReports", snapshot.raw_reports);
        field("otherReports", snapshot.other_reports);
        field("lastCommandResponse", snapshot.last_command_response);
        field("lastCommandLength", snapshot.last_command_length);
        field("rawPrefixBytes", snapshot.raw_prefix_bytes);
        text(",\"rawPrefixHex\":\"");
        const char hex[] = "0123456789abcdef";
        for (unsigned i = 0; i < snapshot.raw_prefix_bytes && i < sizeof(snapshot.raw_prefix); i++) {
            char pair[] = {hex[snapshot.raw_prefix[i] >> 4], hex[snapshot.raw_prefix[i] & 15], 0};
            text(pair);
        }
        text("\"");
        field("transport", snapshot.transport); field("fifoDisabled", snapshot.fifo_disabled);
        field("txDepth", snapshot.tx_depth); field("rxDepth", snapshot.rx_depth);
        field("fifoReason", snapshot.fifo_reason); field("fifoIrq", snapshot.fifo_irq);
        field("fifoRxStatus", snapshot.fifo_rx_status); field("fifoTxBytes", snapshot.fifo_tx_bytes);
        field("fifoRxBytes", snapshot.fifo_rx_bytes);
        field("fifoInitialDisabled", snapshot.fifo_initial_disabled); field("fifoControl", snapshot.fifo_control);
        field("geniStatus", snapshot.geni_status); field("fifoTxStatus", snapshot.fifo_tx_status);
        field("geniCommand", snapshot.geni_command); field("geniCommandError", snapshot.geni_command_error);
        field("geniFirmwareError", snapshot.geni_firmware_error); field("geniClockControl", snapshot.geni_clock_control);
        field("geniMasterClock", snapshot.geni_master_clock); field("geniDmaMode", snapshot.geni_dma_mode);
        field("geniIos", snapshot.geni_ios); field("geniFirmwareRevision", snapshot.geni_firmware_revision);
        field("geniClockGate", snapshot.geni_clock_gate); field("geniOutputControl", snapshot.geni_output_control);
        field("smmuSnapshotStatus", snapshot.smmu.status); field("smmuIdr0", snapshot.smmu.idr0);
        field("smmuIdr1", snapshot.smmu.idr1); field("smmuIdr2", snapshot.smmu.idr2);
        field("smmuDmaGuardReason", snapshot.smmu.dma_guard_reason); field("smmuFreeSlots", snapshot.smmu.free_slots);
        field("smmuGlobalControl", snapshot.smmu.global_control); field("smmuScannedGroups", snapshot.smmu.scanned_groups);
        field("smmuFirstFree0", snapshot.smmu.first_free[0]); field("smmuFirstFree1", snapshot.smmu.first_free[1]);
        const char *names[3][4] = {{"ufsSlot", "ufsSmr", "ufsS2cr", "ufsMatches"},
                                  {"gpiSlot", "gpiSmr", "gpiS2cr", "gpiMatches"},
                                  {"qupSlot", "qupSmr", "qupS2cr", "qupMatches"}};
        for (unsigned i = 0; i < 3; i++) {
            DSS_STREAM *s = &snapshot.smmu.stream[i];
            field(names[i][0], s->slot); field(names[i][1], s->smr);
            field(names[i][2], s->s2cr); field(names[i][3], s->matches);
            const char *prefix[] = {"ufs", "gpi", "qup"};
            const char *suffix[] = {"Cbar", "Sctlr", "CbOffset", "DmaPath"};
            uint32_t values[] = {s->cbar, s->sctlr, s->cb_offset, s->dma_path};
            for (unsigned j = 0; j < 4; j++) {
                text(",\""); text(prefix[i]); text(suffix[j]); text("\":"); number(values[j]);
            }
        }
        text(",\"partNumber\":\"");
        for (unsigned i = 0; i < sizeof(snapshot.part_number) && snapshot.part_number[i]; i++) {
            char c = snapshot.part_number[i];
            if (c < 32 || c > 126 || c == '"' || c == '\\') c = '?';
            if (used < sizeof(buffer)) buffer[used++] = c;
        }
        text("\"");
    }
    text("}\r\n");
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), buffer, used, &written, NULL);
    FlushFileBuffers(GetStdHandle(STD_OUTPUT_HANDLE));
    ExitProcess(error ? 1 : 0);
}
