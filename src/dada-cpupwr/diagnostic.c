#include "cpupower.h"
#include <wdmsec.h>

#define SNAPSHOT_WORDS 96u
#define DDR_SNAPSHOT_WORDS 24u
#define GET_CPU_POWER CTL_CODE(FILE_DEVICE_UNKNOWN, 0x830, METHOD_BUFFERED, FILE_READ_ACCESS)
#define SET_CPU_RETENTION CTL_CODE(FILE_DEVICE_UNKNOWN, 0x831, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define GET_CPU_STANDBY CTL_CODE(FILE_DEVICE_UNKNOWN, 0x832, METHOD_BUFFERED, FILE_READ_ACCESS)
#define GET_DDR_POWER CTL_CODE(FILE_DEVICE_UNKNOWN, 0x833, METHOD_BUFFERED, FILE_READ_ACCESS)
#define SET_DDR_MODE CTL_CODE(FILE_DEVICE_UNKNOWN, 0x834, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define SET_CLUSTER_IDLE CTL_CODE(FILE_DEVICE_UNKNOWN, 0x835, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define SET_PLATFORM_IDLE CTL_CODE(FILE_DEVICE_UNKNOWN, 0x836, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define GET_PLATFORM_IDLE CTL_CODE(FILE_DEVICE_UNKNOWN, 0x837, METHOD_BUFFERED, FILE_READ_ACCESS)
#define SET_RPMH_SLEEP CTL_CODE(FILE_DEVICE_UNKNOWN, 0x838, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define GET_RPMH_SLEEP CTL_CODE(FILE_DEVICE_UNKNOWN, 0x839, METHOD_BUFFERED, FILE_READ_ACCESS)
static const GUID ControlGuid = {
    0xfca463e1, 0x4d56, 0x4a2c, {0xad, 0x6e, 0xa9, 0x43, 0x33, 0x08, 0x75, 0x01}};
static UNICODE_STRING Parameters;
static WCHAR ParameterBuffer[512];

ULONG SmReadUlongParam(PCWSTR value_name, ULONG fallback) {
    if (!Parameters.Length)
        return fallback;
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &Parameters, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    HANDLE key;
    if (!NT_SUCCESS(ZwOpenKey(&key, KEY_QUERY_VALUE, &oa)))
        return fallback;
    UCHAR buffer[64];
    ULONG size;
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, value_name);
    NTSTATUS status = ZwQueryValueKey(key, &name, KeyValuePartialInformation, buffer, sizeof(buffer), &size);
    ZwClose(key);
    if (!NT_SUCCESS(status))
        return fallback;
    PKEY_VALUE_PARTIAL_INFORMATION value = (PKEY_VALUE_PARTIAL_INFORMATION)buffer;
    return value->Type == REG_DWORD && value->DataLength == 4 ? *(PULONG)value->Data : fallback;
}

ULONG SmReadRuntimeMode(PUNICODE_STRING path) {
    RtlInitEmptyUnicodeString(&Parameters, ParameterBuffer, sizeof(ParameterBuffer));
    if (!NT_SUCCESS(RtlAppendUnicodeStringToString(&Parameters, path)) ||
        !NT_SUCCESS(RtlAppendUnicodeToString(&Parameters, L"\\Parameters")))
        return 0;
    return SmReadUlongParam(L"EnableRuntime", 0);
}
VOID SmInitRecord(NTSTATUS status) {
    Sm.InitStatus = status;
    if (!Parameters.Length)
        return;
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &Parameters, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    HANDLE key;
    ULONG disposition;
    if (!NT_SUCCESS(ZwCreateKey(&key, KEY_SET_VALUE, &oa, 0, NULL, REG_OPTION_NON_VOLATILE, &disposition)))
        return;
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, L"InitializationStatus");
    ULONG value = (ULONG)status;
    ZwSetValueKey(key, &name, 0, REG_DWORD, &value, sizeof(value));
    ZwClose(key);
}
NTSTATUS SmCreateControlDevice(PDRIVER_OBJECT driver) {
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, L"\\Device\\DadaCpuPower");
    UNICODE_STRING sddl;
    RtlInitUnicodeString(&sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    PDEVICE_OBJECT device;
    NTSTATUS status = IoCreateDeviceSecure(driver, 0, &name, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN,
                                           FALSE, &sddl, &ControlGuid, &device);
    if (!NT_SUCCESS(status))
        return status;
    device->Flags |= DO_BUFFERED_IO;
    Sm.ControlDevice = device;
    UNICODE_STRING link;
    RtlInitUnicodeString(&link, L"\\DosDevices\\DadaCpuPower");
    status = IoCreateSymbolicLink(&link, &name);
    Sm.LinkCreated = NT_SUCCESS(status);
    return status;
}
VOID SmDeleteControlDevice(PDRIVER_OBJECT driver) {
    UNREFERENCED_PARAMETER(driver);
    UNICODE_STRING link;
    RtlInitUnicodeString(&link, L"\\DosDevices\\DadaCpuPower");
    if (Sm.LinkCreated) {
        IoDeleteSymbolicLink(&link);
        Sm.LinkCreated = FALSE;
    }
    if (Sm.ControlDevice) {
        IoDeleteDevice(Sm.ControlDevice);
        Sm.ControlDevice = NULL;
    }
}
NTSTATUS SmCreateClose(PDEVICE_OBJECT device, PIRP irp) {
    UNREFERENCED_PARAMETER(device);
    irp->IoStatus.Status = STATUS_SUCCESS;
    irp->IoStatus.Information = 0;
    IoCompleteRequest(irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}
NTSTATUS SmControl(PDEVICE_OBJECT device, PIRP irp) {
    UNREFERENCED_PARAMETER(device);
    PIO_STACK_LOCATION stack = IoGetCurrentIrpStackLocation(irp);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytes = 0;
    if (stack->Parameters.DeviceIoControl.IoControlCode == GET_CPU_POWER) {
        if (stack->Parameters.DeviceIoControl.OutputBufferLength < SNAPSHOT_WORDS * sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG *out = irp->AssociatedIrp.SystemBuffer;
            RtlZeroMemory(out, SNAPSHOT_WORDS * sizeof(ULONG));
            out[0] = SNAPSHOT_WORDS * sizeof(ULONG);
            out[1] = 2;
            out[2] = Sm.Runtime;
            out[3] = (ULONG)Sm.InitStatus;
            out[4] = Sm.Fault;
            out[5] = Sm.RegisteredMask;
            out[6] = Sm.Queries;
            out[7] = Sm.Sets;
            out[8] = Sm.LastCommand;
            out[9] = Sm.LastDomain;
            out[10] = Sm.LastIndex;
            out[11] = (ULONG)Sm.LastResult;
            for (ULONG d = 0; d < 2; d++) {
                out[12 + d] = Sm.NominalKhz[d];
                out[14 + d] = Sm.ObservedLevel[d];
                out[16 + d] = Sm.ObservedKhz[d];
                out[18 + d] = Sm.Applied[d];
                out[20 + d] = Sm.Ceiling[d];
                out[22 + d] = Sm.Busy[d];
                out[24 + d] = Sm.CoolingBand[d];
                out[26 + d] = (ULONG)Sm.Temperature[d];
                out[28 + d] = Sm.SensorMask[d];
                out[32 + d] = Sm.FirmwareKhz[d][15];
                for (ULONG i = 0; i < 16; i++)
                    out[36 + d * 16 + i] = Sm.FirmwareKhz[d][i];
            }
            for (ULONG i = 0; i < 14; i++)
                out[68 + i] = (ULONG)Sm.SensorTemperature[0][i + 1];
            for (ULONG i = 0; i < 6; i++)
                out[82 + i] = (ULONG)Sm.SensorTemperature[1][i + 1];
            if (Sm.Mailbox)
                out[34] = READ_REGISTER_ULONG((PULONG)(Sm.Mailbox + 4));
            out[88] = Sm.PluginRegistered;
            out[30] = (ULONG)Sm.LastFirmwareStatus;
            out[31] = Sm.Errors;
            out[35] = Sm.Recovery.Recoveries;
            out[89] = (ULONG)Sm.ErrorFirmwareStatus;
            out[90] = Sm.ErrorCommand;
            out[91] = Sm.ErrorDomain;
            out[92] = Sm.ErrorIndex;
            out[93] = (ULONG)Sm.ErrorResult;
            out[94] = Sm.Recovery.HealthySamples;
            out[95] = Sm.LastObservation ? (ULONG)min((KeQueryInterruptTime() - Sm.LastObservation) / 10000, MAXULONG) : MAXULONG;
            bytes = SNAPSHOT_WORDS * sizeof(ULONG);
            status = STATUS_SUCCESS;
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == SET_CPU_RETENTION) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength < sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG req = *(const ULONG *)irp->AssociatedIrp.SystemBuffer;
            if (!req) {
                InterlockedExchange(&Sm.Retention, 0);
                status = STATUS_SUCCESS;
            } else if (SmPsci(0x8400000Au, SM_CPU_SUSPEND) >= 0) {
                InterlockedExchange(&Sm.Retention, 1);
                status = STATUS_SUCCESS;
            } else {
                status = STATUS_NOT_SUPPORTED;
            }
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == GET_CPU_STANDBY) {
        ULONG out_len = stack->Parameters.DeviceIoControl.OutputBufferLength;
        if (out_len < 4 * sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG *out = irp->AssociatedIrp.SystemBuffer;
            out[0] = (ULONG)InterlockedCompareExchange(&Sm.Retention, 0, 0);
            out[1] = (ULONG)InterlockedCompareExchange(&Sm.DisplayOn, 0, 0);
            out[2] = (ULONG)InterlockedCompareExchange(&Sm.RetentionEntries, 0, 0);
            out[3] = (ULONG)InterlockedCompareExchange(&Sm.RetentionRejects, 0, 0);
            if (out_len >= 12 * sizeof(ULONG)) {
                out[4] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleMask, 0, 0);
                out[5] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleEntries[0], 0, 0);
                out[6] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleEntries[1], 0, 0);
                out[7] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleRejects, 0, 0);
                out[8] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleLastErr, 0, 0);
                out[9] = Sm.PsciVersion;
                out[10] = (ULONG)Sm.PsciSuspendFeatures;
                out[11] = (ULONG)Sm.PsciSetModeFeatures;
                if (out_len >= 16 * sizeof(ULONG)) {
                    out[12] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleTests[0], 0, 0);
                    out[13] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleTests[1], 0, 0);
                    out[14] = (ULONG)(Sm.SystemLatency & 0xFFFFFFFFULL);
                    out[15] = (ULONG)InterlockedCompareExchange(&Sm.ClusterIdleDenied, 0, 0);
                    if (out_len >= 32 * sizeof(ULONG)) {
                        for (ULONG c = 0; c < 8u; c++) {
                            out[16u + c] = (ULONG)InterlockedCompareExchange(&Sm.PsciBounceCount[c], 0, 0);
                            out[24u + c] = (ULONG)InterlockedCompareExchange(&Sm.PsciBounceSkipped[c], 0, 0);
                        }
                        bytes = 32 * sizeof(ULONG);
                    } else {
                        bytes = 16 * sizeof(ULONG);
                    }
                } else {
                    bytes = 12 * sizeof(ULONG);
                }
            } else {
                bytes = 4 * sizeof(ULONG);
            }
            status = STATUS_SUCCESS;
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == SET_CLUSTER_IDLE) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength < sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG req = *(const ULONG *)irp->AssociatedIrp.SystemBuffer;
            if (req > 7u) {
                status = STATUS_INVALID_PARAMETER;
            } else if (!req) {
                InterlockedExchange(&Sm.ClusterIdleMask, 0);
                status = STATUS_SUCCESS;
            } else if (InterlockedCompareExchange(&Sm.Retention, 0, 0)) {
                LONG mode_rc = 0;
                if (req & 4u)
                    mode_rc = SmPsci(SM_PSCI_SET_SUSPEND_MODE, 1u);
                InterlockedExchange(&Sm.ClusterIdleLastErr, mode_rc);
                InterlockedExchange(&Sm.ClusterIdleMask, (LONG)(req & 3u));
                status = STATUS_SUCCESS;
            } else {
                status = STATUS_NOT_SUPPORTED;
            }
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == GET_DDR_POWER) {
        if (stack->Parameters.DeviceIoControl.OutputBufferLength < DDR_SNAPSHOT_WORDS * sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG *out = irp->AssociatedIrp.SystemBuffer;
            RtlZeroMemory(out, DDR_SNAPSHOT_WORDS * sizeof(ULONG));
            out[0] = DDR_SNAPSHOT_WORDS * sizeof(ULONG);
            out[1] = 1u;
            out[2] = (ULONG)InterlockedCompareExchange(&Sm.Ddr.Mode, 0, 0);
            out[3] = Sm.Ddr.Available;
            out[4] = Sm.Ddr.CurrentTier;
            out[5] = Sm.Ddr.TargetTier;
            out[6] = Sm.Ddr.Sh0Addr;
            out[7] = Sm.Ddr.Sh0Unit;
            out[8] = Sm.Ddr.Sh0Width;
            out[9] = Sm.Ddr.Sh0Vote;
            out[10] = Sm.Ddr.Mc0Addr;
            out[11] = Sm.Ddr.Mc0Unit;
            out[12] = Sm.Ddr.Mc0Width;
            out[13] = Sm.Ddr.Mc0Vote;
            out[14] = Sm.Ddr.AcvAddr;
            out[15] = Sm.Ddr.AcvVote;
            out[16] = Sm.Ddr.VotesOk;
            out[17] = Sm.Ddr.VotesFail;
            out[18] = Sm.Ddr.SkipsBusy;
            out[19] = (ULONG)Sm.Ddr.LastStatus;
            out[20] = Sm.Ddr.RscMajor;
            out[21] = Sm.Ddr.InitTried;
            bytes = DDR_SNAPSHOT_WORDS * sizeof(ULONG);
            status = STATUS_SUCCESS;
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == SET_DDR_MODE) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength < sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG req = *(const ULONG *)irp->AssociatedIrp.SystemBuffer;
            if (req > 2u) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                SmDdrSetMode(req);
                status = STATUS_SUCCESS;
            }
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == SET_PLATFORM_IDLE) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength < sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG req = *(const ULONG *)irp->AssociatedIrp.SystemBuffer;
            if (req > 3u) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                InterlockedExchange(&Sm.PlatformIdleEnabled, (req & 1u) ? 1 : 0);
                if (req & 2u) {
                    InterlockedExchange(&Sm.AppsPcLastErr, 0);
                    InterlockedExchange(&Sm.AppsPcEnabled, 1);
                } else {
                    InterlockedExchange(&Sm.AppsPcEnabled, 0);
                }
                status = STATUS_SUCCESS;
            }
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == GET_PLATFORM_IDLE) {
        if (stack->Parameters.DeviceIoControl.OutputBufferLength < 16u * sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG *out = irp->AssociatedIrp.SystemBuffer;
            RtlZeroMemory(out, 16u * sizeof(ULONG));
            out[0] = Sm.PlatformStateCount;
            out[1] = (ULONG)InterlockedCompareExchange(&Sm.PlatformIdleEnabled, 0, 0);
            out[2] = (ULONG)InterlockedCompareExchange(&Sm.AppsPcEnabled, 0, 0);
            out[3] = (ULONG)InterlockedCompareExchange(&Sm.PlatformIdleTests, 0, 0);
            out[4] = (ULONG)(InterlockedCompareExchange64(&Sm.PlatformIdleTransitions, 0, 0) & 0xFFFFFFFFULL);
            out[5] = (ULONG)((InterlockedCompareExchange64(&Sm.PlatformIdleResidency100ns, 0, 0) / 10000LL) & 0xFFFFFFFFULL);
            out[6] = (ULONG)InterlockedCompareExchange(&Sm.AppsPcAttempts, 0, 0);
            out[7] = (ULONG)InterlockedCompareExchange(&Sm.AppsPcEntries, 0, 0);
            out[8] = (ULONG)InterlockedCompareExchange(&Sm.AppsPcDenied, 0, 0);
            out[9] = (ULONG)InterlockedCompareExchange(&Sm.AppsPcRejects, 0, 0);
            out[10] = (ULONG)InterlockedCompareExchange(&Sm.AppsPcLastErr, 0, 0);
            out[11] = Sm.PlatformIdleMode;
            out[12] = (ULONG)InterlockedCompareExchange(&Sm.LastBounceState, 0, 0);
            out[13] = (ULONG)InterlockedCompareExchange(&Sm.LastBounceDt, 0, 0);
            out[14] = (ULONG)InterlockedCompareExchange(&Sm.LastBounceCpu, 0, 0);
            out[15] = (ULONG)InterlockedCompareExchange(&Sm.ResidencyQueries, 0, 0);
            bytes = 16u * sizeof(ULONG);
            status = STATUS_SUCCESS;
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == SET_RPMH_SLEEP) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength < sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG req = *(const ULONG *)irp->AssociatedIrp.SystemBuffer;
            if (req > 16u) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                SmDdrSetSleepMode(req);
                status = STATUS_SUCCESS;
            }
        }
    } else if (stack->Parameters.DeviceIoControl.IoControlCode == GET_RPMH_SLEEP) {
        if (stack->Parameters.DeviceIoControl.OutputBufferLength < 16u * sizeof(ULONG))
            status = STATUS_BUFFER_TOO_SMALL;
        else {
            ULONG *out = irp->AssociatedIrp.SystemBuffer;
            RtlZeroMemory(out, 16u * sizeof(ULONG));
            out[0] = (ULONG)InterlockedCompareExchange(&Sm.Ddr.SleepMode, 0, 0);
            out[1] = Sm.Ddr.SleepApplied;
            out[2] = Sm.Ddr.SleepBaselineReady ? 1u : 0u;
            out[3] = Sm.Ddr.SleepTcsMask;
            out[4] = Sm.Ddr.SleepEnters;
            out[5] = Sm.Ddr.SleepExits;
            out[6] = Sm.Ddr.SleepFails;
            for (ULONG i = 0; i < 2u; i++)
                out[7u + i] = Sm.Ddr.ArcOrig[i];
            if (Sm.Ddr.RpmhStats) {
                /* qcom,rpmh-stats (0x0C3F0000): offset 0x48, stride 0x20: aosd, cxsd, ddr counts at +4 */
                out[9]  = READ_REGISTER_ULONG((PULONG)(Sm.Ddr.RpmhStats + 0x48u + 4u));
                out[10] = READ_REGISTER_ULONG((PULONG)(Sm.Ddr.RpmhStats + 0x68u + 4u));
                out[11] = READ_REGISTER_ULONG((PULONG)(Sm.Ddr.RpmhStats + 0x88u + 4u));
            }
            out[12] = Sm.Ddr.PdcVersion;
            out[13] = Sm.Ddr.PdcPin1Cfg;
            out[14] = Sm.Ddr.PdcPin1Armed;
            out[15] = Sm.Ddr.Rsc ? ((READ_REGISTER_ULONG((PULONG)(Sm.Ddr.Rsc + 0x0Cu)) >> 27) & 31u) : 0u; /* ncpt */
            if (stack->Parameters.DeviceIoControl.OutputBufferLength >= 17u * sizeof(ULONG)) {
                out[16] = (ULONG)InterlockedCompareExchange(&Sm.GicrWakeFixes, 0, 0);
                bytes = 17u * sizeof(ULONG);
            } else {
                bytes = 16u * sizeof(ULONG);
            }
            status = STATUS_SUCCESS;
        }
    }
    irp->IoStatus.Status = status;
    irp->IoStatus.Information = bytes;
    IoCompleteRequest(irp, IO_NO_INCREMENT);
    return status;
}
