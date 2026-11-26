/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <windows.h>
#include <winioctl.h>
#include "abi.h"

/* Read-only diagnostic & live sample CLI for Xiaomi 15 ADSP Sensor Hub (\\.\DadaSensorsRpc). */

static HANDLE gOut = INVALID_HANDLE_VALUE;
static DADA_SENSORS_SNAPSHOT gSnap;
static DADA_ALS_DIAG gAlsDiag;

static void puts_raw(const char *s) {
    DWORD len = 0, written = 0;
    while (s[len]) len++;
    if (gOut != INVALID_HANDLE_VALUE && len) WriteFile(gOut, s, len, &written, NULL);
}

static void put_u64(ds_u64 v) {
    char buf[32];
    int pos = 0;
    if (v == 0) { puts_raw("0"); return; }
    while (v > 0) {
        buf[pos++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    char out[32];
    for (int i = 0; i < pos; i++) out[i] = buf[pos - 1 - i];
    out[pos] = 0;
    puts_raw(out);
}

static void put_i32(ds_i32 v) {
    if (v < 0) {
        puts_raw("-");
        put_u64((ds_u64)(-(ds_i64)v));
    } else {
        put_u64((ds_u64)v);
    }
}

static void put_hex64(ds_u64 v, int digits) {
    static const char hex[] = "0123456789abcdef";
    char out[20] = "0x";
    for (int i = 0; i < digits; i++) {
        out[2 + i] = hex[(v >> ((digits - 1 - i) * 4)) & 0xfu];
    }
    out[2 + digits] = 0;
    puts_raw(out);
}

static const char *const kSensorNames[DadaSensorCount] = {
    "ambient_light",
    "simple_orientation",
    "gyroscope",
    "accelerometer",
    "device_orientation",
    "gravity",
    "linear_acceleration",
    "magnetometer",
    "relative_orientation",
    "geomagnetic_orientation",
    "proximity",
    "pedometer",
    "activity"
};

void mainCRTStartup(void) {
    gOut = GetStdHandle(STD_OUTPUT_HANDLE);
    const WCHAR *cmd = GetCommandLineW();
    int poll_seconds = 0;
    int do_boot_adsp = 0;
    if (cmd) {
        for (size_t i = 0; cmd[i]; i++) {
            if (cmd[i] == L'-' && cmd[i + 1] == L'-' && cmd[i + 2] == L'b' && cmd[i + 3] == L'o' &&
                cmd[i + 4] == L'o' && cmd[i + 5] == L't' && cmd[i + 6] == L'-' && cmd[i + 7] == L'a' &&
                cmd[i + 8] == L'd' && cmd[i + 9] == L's' && cmd[i + 10] == L'p') {
                do_boot_adsp = 1;
            }
            if (cmd[i] == L'-' && cmd[i + 1] == L'-' && cmd[i + 2] == L'p' && cmd[i + 3] == L'o' &&
                cmd[i + 4] == L'l' && cmd[i + 5] == L'l') {
                poll_seconds = 3;
                for (size_t j = i + 6; cmd[j]; j++) {
                    if (cmd[j] >= L'1' && cmd[j] <= L'9') {
                        poll_seconds = 0;
                        while (cmd[j] >= L'0' && cmd[j] <= L'9') {
                            poll_seconds = poll_seconds * 10 + (int)(cmd[j] - L'0');
                            j++;
                        }
                        break;
                    }
                }
            }
        }
    }

    HANDLE dev = CreateFileW(L"\\\\.\\DadaSensorsRpc", GENERIC_READ | GENERIC_WRITE,
                             FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (dev == INVALID_HANDLE_VALUE) {
        puts_raw("{\"error\":\"open_failed\",\"win32Error\":");
        put_u64(GetLastError());
        puts_raw("}\n");
        ExitProcess(1);
    }

    if (do_boot_adsp) {
        DADA_ADSP_BOOT_REPLY boot_rep;
        DWORD bret = 0;
        if (!DeviceIoControl(dev, DADA_SENSORS_BOOT_ADSP_IOCTL, NULL, 0, &boot_rep, sizeof(boot_rep), &bret, NULL) ||
            bret < sizeof(boot_rep)) {
            puts_raw("{\"error\":\"boot_adsp_ioctl_failed\",\"win32Error\":");
            put_u64(GetLastError());
            puts_raw("}\n");
            CloseHandle(dev);
            ExitProcess(3);
        }
        puts_raw("{\"adspBoot\":{\"step\":"); put_u64(boot_rep.Step);
        puts_raw(",\"ntStatus\":\""); put_hex64((ds_u32)boot_rep.NtStatus, 8);
        puts_raw("\",\"scmRet\":"); put_i32(boot_rep.ScmRet);
        puts_raw(",\"scmRes0\":\""); put_hex64(boot_rep.ScmRes0, 16);
        puts_raw("\",\"waitqSleeps\":"); put_u64(boot_rep.WaitqSleeps);
        puts_raw(",\"interruptedRetries\":"); put_u64(boot_rep.InterruptedRetries);
        puts_raw(",\"dtbCrc32\":\""); put_hex64(boot_rep.DtbCrc32, 8);
        puts_raw("\",\"adspCrc32\":\""); put_hex64(boot_rep.AdspCrc32, 8);
        puts_raw("\"}}\n");
        if (boot_rep.NtStatus < 0) {
            CloseHandle(dev);
            ExitProcess(4);
        }
    }

    if (poll_seconds > 0) {
        for (int tick = 0; tick < poll_seconds * 20; tick++) {
            for (ds_u32 k = 0; k < DadaSensorCount; k++) {
                DADA_SENSOR_SAMPLE sample;
                DWORD ret = 0;
                DeviceIoControl(dev, DADA_SENSOR_READ, &k, sizeof(k), &sample, sizeof(sample), &ret, NULL);
            }
            Sleep(50);
        }
    }

    DWORD returned = 0;
    if (!DeviceIoControl(dev, DADA_SENSORS_SNAPSHOT_IOCTL, NULL, 0, &gSnap, sizeof(gSnap), &returned, NULL) ||
        returned < sizeof(gSnap)) {
        puts_raw("{\"error\":\"snapshot_failed\",\"win32Error\":");
        put_u64(GetLastError());
        puts_raw("}\n");
        CloseHandle(dev);
        ExitProcess(2);
    }
    DWORD als_ret = 0;
    BOOL has_als_diag = DeviceIoControl(
        dev, DADA_SENSORS_ALS_DIAG_IOCTL, NULL, 0, &gAlsDiag, sizeof(gAlsDiag), &als_ret, NULL) &&
        als_ret >= sizeof(gAlsDiag);
    CloseHandle(dev);

    puts_raw("{\n  \"version\": "); put_u64(gSnap.Version);
    puts_raw(",\n  \"linkStatus\": \""); put_hex64((ds_u32)gSnap.LinkStatus, 8);
    puts_raw("\",\n  \"smmuStatus\": \""); put_hex64((ds_u32)gSnap.SmmuStatus, 8);
    puts_raw("\",\n  \"smmuRouteReason\": "); put_u64(gSnap.SmmuRouteReason);
    puts_raw(",\n  \"smmuSlots\": ["); put_u64(gSnap.SmmuSlot0); puts_raw(", "); put_u64(gSnap.SmmuSlot1);
    puts_raw("],\n  \"smmuSmrs\": [\""); put_hex64(gSnap.SmmuSmr0, 8); puts_raw("\", \""); put_hex64(gSnap.SmmuSmr1, 8);
    puts_raw("\"],\n  \"smmuS2cr\": \""); put_hex64(gSnap.SmmuS2cr, 8);
    puts_raw("\",\n  \"smemPartition\": \""); put_hex64(gSnap.SmemPartition, 8);
    puts_raw("\",\n  \"smemPartitionSize\": "); put_u64(gSnap.SmemPartitionSize);
    puts_raw(",\n  \"glinkVersionReady\": "); put_u64(gSnap.GlinkVersionReady);
    puts_raw(",\n  \"glinkTxLength\": "); put_u64(gSnap.GlinkTxLength);
    puts_raw(",\n  \"glinkRxLength\": "); put_u64(gSnap.GlinkRxLength);
    puts_raw(",\n  \"rpc\": {\"opening\": "); put_u64(gSnap.RpcOpening);
    puts_raw(", \"acked\": "); put_u64(gSnap.RpcAcked);
    puts_raw(", \"rcid\": "); put_u64(gSnap.RpcRcid);
    puts_raw(", \"intents\": "); put_u64(gSnap.RpcRemoteIntents);
    puts_raw(", \"invokes\": "); put_u64(gSnap.RpcInvokes);
    puts_raw(", \"responses\": "); put_u64(gSnap.RpcResponses);
    puts_raw(", \"lastResult\": "); put_i32(gSnap.RpcLastResult);
    puts_raw("},\n  \"see\": {\"opening\": "); put_u64(gSnap.SeeOpening);
    puts_raw(", \"acked\": "); put_u64(gSnap.SeeAcked);
    puts_raw(", \"rcid\": "); put_u64(gSnap.SeeRcid);
    puts_raw(", \"intents\": "); put_u64(gSnap.SeeRemoteIntents);
    puts_raw(", \"ownNode\": "); put_u64(gSnap.SeeOwnNode);
    puts_raw(", \"serviceNode\": "); put_u64(gSnap.SeeServiceNode);
    puts_raw(", \"servicePort\": "); put_u64(gSnap.SeeServicePort);
    puts_raw(", \"packetsRx\": "); put_u64(gSnap.SeePacketsRx);
    puts_raw("},\n  \"axisSignMask\": "); put_u64(gSnap.AxisSignMask);
    if (has_als_diag) {
        puts_raw(",\n  \"alsBoled\": {\"calLoaded\": "); put_u64(gAlsDiag.CalLoaded);
        puts_raw(", \"knots\": "); put_u64(gAlsDiag.KnotCount);
        puts_raw(", \"streaming\": "); put_u64(gAlsDiag.StreamingMode);
        puts_raw(", \"displayOn\": "); put_u64(gAlsDiag.DisplayOn);
        puts_raw(", \"brightnessPct\": "); put_u64(gAlsDiag.BrightnessPercent);
        puts_raw(", \"dbv\": "); put_u64(gAlsDiag.Dbv);
        puts_raw(", \"hold\": "); put_u64(gAlsDiag.HoldRemaining);
        puts_raw(", \"center\": ["); put_u64(gAlsDiag.CenterX); puts_raw(", "); put_u64(gAlsDiag.CenterY);
        puts_raw("], \"linearRgbQ16\": [");
        for (int c = 0; c < 3; c++) { if (c) puts_raw(", "); put_u64(gAlsDiag.LinearRgbQ16[c]); }
        puts_raw("], \"previewRgb12\": \""); put_hex64(gAlsDiag.PreviewRgb12, 3);
        puts_raw("\", \"measChMilli\": [");
        for (int c = 0; c < 4; c++) { if (c) puts_raw(", "); put_u64(gAlsDiag.MeasChMilli[c]); }
        puts_raw("], \"leakChMilli\": [");
        for (int c = 0; c < 4; c++) { if (c) puts_raw(", "); put_u64(gAlsDiag.LeakChMilli[c]); }
        puts_raw("], \"rawMilliLux\": "); put_u64(gAlsDiag.RawMilliLux);
        puts_raw(", \"leakMilliLux\": "); put_u64(gAlsDiag.LeakMilliLux);
        puts_raw(", \"compMilliLux\": "); put_u64(gAlsDiag.CompMilliLux);
        puts_raw(", \"filteredMilliLux\": "); put_u64(gAlsDiag.FilteredMilliLux);
        puts_raw("}");
    }
    puts_raw(",\n  \"sensors\": {\n");
    for (ds_u32 k = 0; k < DadaSensorCount; k++) {
        const DADA_SENSOR_DIAG_ENTRY *e = &gSnap.Sensors[k];
        puts_raw("    \""); puts_raw(kSensorNames[k]); puts_raw("\": {");
        puts_raw("\"suid\": \""); put_hex64(e->SuidLow, 16); puts_raw(":"); put_hex64(e->SuidHigh, 16);
        puts_raw("\", \"stage\": "); put_u64(e->Stage);
        puts_raw(", \"events\": "); put_u64(e->Events);
        puts_raw(", \"status\": \""); put_hex64((ds_u32)e->LastStatus, 8);
        puts_raw("\", \"accuracy\": "); put_u64(e->Accuracy);
        puts_raw(", \"time\": "); put_u64(e->LastTime);
        puts_raw(", \"micro\": [");
        for (int m = 0; m < 4; m++) {
            if (m) puts_raw(", ");
            put_i32(e->Micro[m]);
        }
        puts_raw("]}");
        puts_raw(k + 1 < DadaSensorCount ? ",\n" : "\n");
    }
    puts_raw("  }\n}\n");
    ExitProcess(0);
}
