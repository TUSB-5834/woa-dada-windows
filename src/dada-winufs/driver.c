/* SPDX-License-Identifier: GPL-2.0-only */
/* Xiaomi 15 (SM8750 / dada) Boot-Start UFS Storport Miniport entry points. */

#include "winufs.h"

static VOID WinUfsConsumeHandoff(
    PWINUFS_EXT Ext,
    INTERFACE_TYPE MapBus,
    ULONG SystemIoBusNumber)
{
    PUCHAR va;
    ULONG words;
    ULONG i;
    uint32_t *dst;
    uint32_t w;
    uint64_t maxUnits;
    uint64_t prevEnd = 0;

    for (i = 0; i < 8U; i++) {
        Ext->RoleToSlot[i] = WINUFS_INVALID_SLOT;
    }

    if (Ext->HandoffPhys.QuadPart == 0 || Ext->HandoffLength < UFS_KEY_HANDOFF_SIZE) {
        return;
    }

    va = (PUCHAR)StorPortGetDeviceBase(
        Ext, MapBus, SystemIoBusNumber, Ext->HandoffPhys, UFS_KEY_HANDOFF_SIZE, FALSE);
    if (!va) {
        return;
    }

    /* Aligned 32-bit reads/writes avoid ARM64 Device-nGnRnE unaligned data aborts. */
    Ext->HandoffRawMagic = StorPortReadRegisterUlong(Ext, (PULONG)va);

    dst = (uint32_t *)&Ext->Handoff;
    words = (ULONG)(sizeof(UFS_KEY_HANDOFF) / sizeof(uint32_t));
    for (i = 0; i < words; i++) {
        dst[i] = StorPortReadRegisterUlong(Ext, (PULONG)(va + (i * 4U)));
    }

    if (Ext->Handoff.Magic == UFS_KEY_HANDOFF_MAGIC &&
        Ext->Handoff.Version == UFS_KEY_HANDOFF_VERSION &&
        Ext->Handoff.Count <= UFS_KEY_HANDOFF_ENTRIES &&
        Ext->Handoff.DataUnit == 4096U &&
        Ext->Handoff.WriteOffset == UFS_KEY_HANDOFF_WRITE_OFFSET &&
        Ext->Handoff.WriteCount <= UFS_KEY_HANDOFF_WRITE_MAX &&
        (Ext->Handoff.StartSector % 8ULL) == 0ULL &&
        (Ext->Handoff.Sectors % 8ULL) == 0ULL &&
        Ext->Handoff.Sectors > 0ULL) {

        Ext->UserdataStartLba = Ext->Handoff.StartSector / 8ULL;
        Ext->UserdataNumLbas = Ext->Handoff.Sectors / 8ULL;
        maxUnits = Ext->UserdataNumLbas;
        Ext->HandoffValid = TRUE;

        if (Ext->Handoff.WriteCount > 0U && !Ext->DumpMode) {
            ULONG bytes = Ext->Handoff.WriteCount * sizeof(UFS_KEY_HANDOFF_RANGE);
            UFS_KEY_HANDOFF_RANGE *ranges = NULL;
            if (StorPortAllocatePool(Ext, bytes, 'HKFU', (PVOID *)&ranges) == STOR_STATUS_SUCCESS &&
                ranges != NULL) {
                BOOLEAN ok = TRUE;
                for (i = 0; i < Ext->Handoff.WriteCount; i++) {
                    ULONG off = UFS_KEY_HANDOFF_WRITE_OFFSET + (i * 8U);
                    uint32_t st = StorPortReadRegisterUlong(Ext, (PULONG)(va + off));
                    uint32_t cnt = StorPortReadRegisterUlong(Ext, (PULONG)(va + off + 4U));
                    uint64_t end = (uint64_t)st + (uint64_t)cnt;
                    if (cnt == 0U || (uint64_t)st < prevEnd || end > maxUnits) {
                        ok = FALSE;
                        break;
                    }
                    prevEnd = end;
                    ranges[i].Start = st;
                    ranges[i].Count = cnt;
                }
                if (ok) {
                    Ext->WriteRanges = ranges;
                    Ext->WriteRangeCount = Ext->Handoff.WriteCount;
                } else {
                    StorPortFreePool(Ext, ranges);
                }
            }
        }
    }

    /* Security requirement: zero the entire 64 KiB physical handoff region immediately. */
    w = UFS_KEY_HANDOFF_SIZE / sizeof(uint32_t);
    for (i = 0; i < w; i++) {
        StorPortWriteRegisterUlong(Ext, (PULONG)(va + (i * 4U)), 0U);
    }
    WinUfsDmaWmb();
    Ext->HandoffZeroed = TRUE;

    StorPortFreeDeviceBase(Ext, va);
}

static ULONG WinUfsFindAdapter(
    _In_ PVOID DeviceExtension,
    _In_ PVOID HwContext,
    _In_ PVOID BusInformation,
    _In_z_ PCHAR ArgumentString,
    _Inout_ PPORT_CONFIGURATION_INFORMATION ConfigInfo,
    _Out_ PBOOLEAN Again)
{
    PWINUFS_EXT ext = (PWINUFS_EXT)DeviceExtension;
    PACCESS_RANGE ranges;
    ULONG i;
    ULONG slots;
    ULONG arenaBytes;
    PVOID raw;
    STOR_PHYSICAL_ADDRESS rawPhys;
    ULONG physLen = 0;
    uint64_t rawPa;
    uint64_t alignedPa;
    size_t alignOffset;

    UNREFERENCED_PARAMETER(HwContext);
    UNREFERENCED_PARAMETER(BusInformation);
    UNREFERENCED_PARAMETER(ArgumentString);

    *Again = FALSE;
    RtlZeroMemory(ext, sizeof(*ext));
    ext->DumpMode = (ConfigInfo->DumpMode != 0);

    ranges = *(ConfigInfo->AccessRanges);
    INTERFACE_TYPE mapBus = (ConfigInfo->AdapterInterfaceType == ACPIBus)
                                ? PNPBus
                                : ConfigInfo->AdapterInterfaceType;
    for (i = 0; i < ConfigInfo->NumberOfAccessRanges; i++) {
        if (ranges[i].RangeInMemory == FALSE || ranges[i].RangeLength == 0) {
            continue;
        }
        if (!ext->MmioBase && ranges[i].RangeLength >= 0x400U) {
            /* Match inbox storufs.sys: StorPortGetDeviceBase returns NULL if passed ACPIBus (0x11). */
            ext->MmioBase = (PUCHAR)StorPortGetDeviceBase(
                ext,
                mapBus,
                ConfigInfo->SystemIoBusNumber,
                ranges[i].RangeStart,
                ranges[i].RangeLength,
                FALSE);
            if (!ext->MmioBase && mapBus != PNPBus) {
                mapBus = PNPBus;
                ext->MmioBase = (PUCHAR)StorPortGetDeviceBase(
                    ext,
                    PNPBus,
                    ConfigInfo->SystemIoBusNumber,
                    ranges[i].RangeStart,
                    ranges[i].RangeLength,
                    FALSE);
            }
            if (!ext->MmioBase && mapBus != Internal) {
                mapBus = Internal;
                ext->MmioBase = (PUCHAR)StorPortGetDeviceBase(
                    ext,
                    Internal,
                    ConfigInfo->SystemIoBusNumber,
                    ranges[i].RangeStart,
                    ranges[i].RangeLength,
                    FALSE);
            }
            ext->MmioLength = ranges[i].RangeLength;
        } else if (ext->HandoffLength == 0 && ranges[i].RangeLength == UFS_KEY_HANDOFF_SIZE) {
            /* Second _CRS Memory32Fixed resource: 64 KiB UFKH v2 reserved region. */
            ext->HandoffPhys = ranges[i].RangeStart;
            ext->HandoffLength = ranges[i].RangeLength;
        }
    }

    if (!ext->MmioBase) {
        KeBugCheckEx(0xE17F0001U,
                     (ULONG_PTR)ConfigInfo->AdapterInterfaceType,
                     ConfigInfo->NumberOfAccessRanges,
                     (ConfigInfo->NumberOfAccessRanges > 0) ? (ULONG_PTR)ranges[0].RangeStart.QuadPart : 0,
                     (ConfigInfo->NumberOfAccessRanges > 0) ? ranges[0].RangeLength : 0);
    }

    WinUfsConsumeHandoff(ext, mapBus, ConfigInfo->SystemIoBusNumber);

    if (ext->HandoffValid && !ext->DumpMode) {
        PVOID vpool = NULL;
        if (StorPortAllocatePool(ext, WINUFS_VDISK_POOL_SIZE, 'S2FD', &vpool) == STOR_STATUS_SUCCESS &&
            vpool != NULL) {
            ext->VdiskPool = (uint8_t *)vpool;
            ext->VdiskPoolSize = WINUFS_VDISK_POOL_SIZE;
        }
    }

    ext->Cap = WinUfsReadReg(ext, UFS_REG_CAPABILITIES);
    ext->HciVersion = WinUfsReadReg(ext, UFS_REG_VERSION);
    ext->HwVersion = (ext->MmioLength >= QCOM_UFS_HW_VERSION + 4U)
                         ? WinUfsReadReg(ext, QCOM_UFS_HW_VERSION)
                         : 0U;

    slots = (ext->Cap & UFS_CAP_NUTRS_MASK) + 1U;
    if (slots > WINUFS_MAX_SLOTS) {
        slots = WINUFS_MAX_SLOTS;
    }
    if (ext->DumpMode && slots > WINUFS_DUMP_SLOTS) {
        slots = WINUFS_DUMP_SLOTS;
    }
    ext->NumSlots = slots;
    ext->NumTmSlots = ((ext->Cap >> UFS_CAP_NUTMRS_SHIFT) & UFS_CAP_NUTMRS_MASK) + 1U;

    /* Configure Storport adapter limits before allocating the uncached DMA arena. */
    ConfigInfo->MaximumTransferLength = WINUFS_MAX_XFER_BYTES;
    ConfigInfo->NumberOfPhysicalBreaks = WINUFS_MAX_SG_BREAKS;
    ConfigInfo->AlignmentMask = 3U; /* DWORD alignment for UFSHCI PRDT */
    ConfigInfo->NumberOfBuses = 2;  /* Bus 0: physical UFS LUNs; Bus 1: virtual VHDX LUNs (M7.3) */
    ConfigInfo->MaximumNumberOfTargets = 1;
    ConfigInfo->MaximumNumberOfLogicalUnits = WINUFS_MAX_LUNS;
    ConfigInfo->ScatterGather = TRUE;
    ConfigInfo->Master = TRUE;
    ConfigInfo->CachesData = TRUE;
    ConfigInfo->MapBuffers = STOR_MAP_NON_READ_WRITE_BUFFERS;
    ConfigInfo->Dma64BitAddresses = SCSI_DMA64_MINIPORT_FULL64BIT_SUPPORTED;
    ConfigInfo->SrbType = SRB_TYPE_STORAGE_REQUEST_BLOCK;
    ConfigInfo->AddressType = STORAGE_ADDRESS_TYPE_BTL8;
    ConfigInfo->SynchronizationModel = StorSynchronizeFullDuplex;
    ConfigInfo->ResetTargetSupported = TRUE;
    ConfigInfo->MaxNumberOfIO = (ext->NumSlots > 1U) ? (ext->NumSlots - 1U) : 1U;
    ConfigInfo->MaxIOsPerLun = ext->NumSlots;
    ConfigInfo->InitialLunQueueDepth = ext->NumSlots;
    ConfigInfo->FeatureSupport |= STOR_ADAPTER_DMA_V3_PREFERRED;

    arenaBytes = (ULONG)(sizeof(WINUFS_DMA_HEADER) + (size_t)ext->NumSlots * sizeof(WINUFS_UCD) + 4096U);
    raw = StorPortGetUncachedExtension(ext, ConfigInfo, arenaBytes);
    if (!raw && ext->NumSlots > 8U) {
        ext->NumSlots = 8U;
        ConfigInfo->MaxNumberOfIO = 7U;
        ConfigInfo->MaxIOsPerLun = 8U;
        ConfigInfo->InitialLunQueueDepth = 8U;
        arenaBytes = (ULONG)(sizeof(WINUFS_DMA_HEADER) + (size_t)ext->NumSlots * sizeof(WINUFS_UCD) + 4096U);
        raw = StorPortGetUncachedExtension(ext, ConfigInfo, arenaBytes);
    }
    if (!raw) {
        KeBugCheckEx(0xE17F0002U, arenaBytes, ext->NumSlots, ext->Cap, ext->HciVersion);
    }

    RtlZeroMemory(raw, arenaBytes);
    rawPhys = StorPortGetPhysicalAddress(ext, NULL, raw, &physLen);
    rawPa = (uint64_t)rawPhys.QuadPart;
    alignedPa = (rawPa + 4095ULL) & ~4095ULL;
    alignOffset = (size_t)(alignedPa - rawPa);

    ext->RawUncached = raw;
    ext->DmaPhysBase = alignedPa;
    ext->DmaHeader = (WINUFS_DMA_HEADER *)((uint8_t *)raw + alignOffset);
    ext->Ucds = (WINUFS_UCD *)((uint8_t *)ext->DmaHeader + sizeof(WINUFS_DMA_HEADER));
    ext->ScmExtPage = ext->DmaHeader->ScmExtPage;
    ext->ScmExtPhys = alignedPa + offsetof(WINUFS_DMA_HEADER, ScmExtPage);
    ext->ScmBufPage = ext->DmaHeader->ScmBufPage;
    ext->ScmBufPhys = alignedPa + offsetof(WINUFS_DMA_HEADER, ScmBufPage);

    return SP_RETURN_FOUND;
}

static BOOLEAN WinUfsInitialize(_In_ PVOID DeviceExtension)
{
    PWINUFS_EXT ext = (PWINUFS_EXT)DeviceExtension;
    return WinUfsHwInit(ext);
}

static BOOLEAN WinUfsBuildIo(_In_ PVOID DeviceExtension, _In_ PSCSI_REQUEST_BLOCK LegacySrb)
{
    PWINUFS_EXT ext = (PWINUFS_EXT)DeviceExtension;
    PSTORAGE_REQUEST_BLOCK srb = (PSTORAGE_REQUEST_BLOCK)LegacySrb;
    PWINUFS_SRB_EXT srbExt = (PWINUFS_SRB_EXT)SrbGetMiniportContext(srb);

    if (srbExt) {
        srbExt->SgList = NULL;
    }

    if (SrbGetSrbFunction(srb) == SRB_FUNCTION_EXECUTE_SCSI &&
        SrbGetDataTransferLength(srb) > 0 &&
        srbExt != NULL) {
        srbExt->SgList = StorPortGetScatterGatherList(ext, LegacySrb);
    }

    return TRUE;
}

static BOOLEAN WinUfsHandlePnp(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb)
{
    PSRBEX_DATA_PNP pnpData = (PSRBEX_DATA_PNP)SrbGetSrbExDataByType(Srb, SrbExDataTypePnP);
    if (!pnpData) {
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    if (pnpData->SrbPnPFlags & SRB_PNP_FLAGS_ADAPTER_REQUEST) {
        switch (pnpData->PnPAction) {
        case StorStopDevice:
        case StorRemoveDevice:
        case StorSurpriseRemoval:
            WinUfsHwStop(Ext);
            break;
        default:
            break;
        }
    }

    SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
    StorPortNotification(RequestComplete, Ext, Srb);
    return TRUE;
}

static BOOLEAN WinUfsHandlePower(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb)
{
    PSRBEX_DATA_POWER pwrData = (PSRBEX_DATA_POWER)SrbGetSrbExDataByType(Srb, SrbExDataTypePower);
    if (pwrData && (pwrData->SrbPowerFlags & SRB_POWER_FLAGS_ADAPTER_REQUEST)) {
        if (pwrData->DevicePowerState == StorPowerDeviceD0) {
            if (Ext->Stopped) {
                (void)WinUfsHwInit(Ext);
            }
        } else if (pwrData->DevicePowerState > StorPowerDeviceD0) {
            WinUfsHwStop(Ext);
        }
    }

    SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
    StorPortNotification(RequestComplete, Ext, Srb);
    return TRUE;
}

static BOOLEAN WinUfsStartIo(_In_ PVOID DeviceExtension, _In_ PSCSI_REQUEST_BLOCK LegacySrb)
{
    PWINUFS_EXT ext = (PWINUFS_EXT)DeviceExtension;
    PSTORAGE_REQUEST_BLOCK srb = (PSTORAGE_REQUEST_BLOCK)LegacySrb;
    PWINUFS_SRB_EXT srbExt = (PWINUFS_SRB_EXT)SrbGetMiniportContext(srb);
    ULONG func = SrbGetSrbFunction(srb);

    switch (func) {
    case SRB_FUNCTION_EXECUTE_SCSI:
        return WinUfsSubmitScsiSrb(ext, srb, srbExt);

    case SRB_FUNCTION_IO_CONTROL:
        return WinUfsHandleIoctl(ext, srb);

    case SRB_FUNCTION_PNP:
        return WinUfsHandlePnp(ext, srb);

    case SRB_FUNCTION_POWER:
        return WinUfsHandlePower(ext, srb);

    case SRB_FUNCTION_FLUSH:
    case SRB_FUNCTION_SHUTDOWN:
    case SRB_FUNCTION_CLAIM_DEVICE:
    case SRB_FUNCTION_RELEASE_DEVICE:
    case SRB_FUNCTION_RELEASE_QUEUE:
    case SRB_FUNCTION_FLUSH_QUEUE:
        SrbSetSrbStatus(srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, ext, srb);
        return TRUE;

    case SRB_FUNCTION_RESET_LOGICAL_UNIT:
    case SRB_FUNCTION_RESET_DEVICE:
    case SRB_FUNCTION_RESET_BUS:
        SrbSetSrbStatus(srb, WinUfsResetController(ext) ? SRB_STATUS_SUCCESS : SRB_STATUS_ERROR);
        StorPortNotification(RequestComplete, ext, srb);
        return TRUE;

    default:
        SrbSetSrbStatus(srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, ext, srb);
        return TRUE;
    }
}

static BOOLEAN WinUfsInterrupt(_In_ PVOID DeviceExtension)
{
    return WinUfsProcessInterrupt((PWINUFS_EXT)DeviceExtension);
}

static BOOLEAN WinUfsResetBus(_In_ PVOID DeviceExtension, _In_ ULONG PathId)
{
    UNREFERENCED_PARAMETER(PathId);
    return WinUfsResetController((PWINUFS_EXT)DeviceExtension);
}

static SCSI_ADAPTER_CONTROL_STATUS WinUfsAdapterControl(
    _In_ PVOID DeviceExtension,
    _In_ SCSI_ADAPTER_CONTROL_TYPE ControlType,
    _In_ PVOID Parameters)
{
    PWINUFS_EXT ext = (PWINUFS_EXT)DeviceExtension;

    switch (ControlType) {
    case ScsiQuerySupportedControlTypes: {
        PSCSI_SUPPORTED_CONTROL_TYPE_LIST list = (PSCSI_SUPPORTED_CONTROL_TYPE_LIST)Parameters;
        if (list) {
            if (list->MaxControlType > ScsiQuerySupportedControlTypes)
                list->SupportedTypeList[ScsiQuerySupportedControlTypes] = TRUE;
            if (list->MaxControlType > ScsiStopAdapter)
                list->SupportedTypeList[ScsiStopAdapter] = TRUE;
            if (list->MaxControlType > ScsiRestartAdapter)
                list->SupportedTypeList[ScsiRestartAdapter] = TRUE;
            if (list->MaxControlType > ScsiSetBootConfig)
                list->SupportedTypeList[ScsiSetBootConfig] = TRUE;
            if (list->MaxControlType > ScsiSetRunningConfig)
                list->SupportedTypeList[ScsiSetRunningConfig] = TRUE;
        }
        return ScsiAdapterControlSuccess;
    }

    case ScsiStopAdapter:
        WinUfsHwStop(ext);
        return ScsiAdapterControlSuccess;

    case ScsiRestartAdapter:
        return WinUfsHwInit(ext) ? ScsiAdapterControlSuccess : ScsiAdapterControlUnsuccessful;

    case ScsiSetBootConfig:
    case ScsiSetRunningConfig:
        return ScsiAdapterControlSuccess;

    default:
        return ScsiAdapterControlUnsuccessful;
    }
}

static SCSI_UNIT_CONTROL_STATUS WinUfsUnitControl(
    _In_ PVOID DeviceExtension,
    _In_ SCSI_UNIT_CONTROL_TYPE ControlType,
    _In_ PVOID Parameters)
{
    UNREFERENCED_PARAMETER(DeviceExtension);

    switch (ControlType) {
    case ScsiQuerySupportedUnitControlTypes: {
        PSCSI_SUPPORTED_CONTROL_TYPE_LIST list = (PSCSI_SUPPORTED_CONTROL_TYPE_LIST)Parameters;
        if (list) {
            if (list->MaxControlType > ScsiQuerySupportedUnitControlTypes)
                list->SupportedTypeList[ScsiQuerySupportedUnitControlTypes] = TRUE;
            if (list->MaxControlType > ScsiUnitUsage)
                list->SupportedTypeList[ScsiUnitUsage] = TRUE;
            if (list->MaxControlType > ScsiUnitStart)
                list->SupportedTypeList[ScsiUnitStart] = TRUE;
            if (list->MaxControlType > ScsiUnitPower)
                list->SupportedTypeList[ScsiUnitPower] = TRUE;
            if (list->MaxControlType > ScsiUnitPoFxPowerInfo)
                list->SupportedTypeList[ScsiUnitPoFxPowerInfo] = FALSE;
        }
        return ScsiUnitControlSuccess;
    }

    case ScsiUnitUsage:
    case ScsiUnitStart:
    case ScsiUnitPower:
        return ScsiUnitControlSuccess;

    default:
        return ScsiUnitControlUnsuccessful;
    }
}

NTSTATUS DriverEntry(_In_ PVOID DriverObject, _In_ PVOID RegistryPath)
{
    HW_INITIALIZATION_DATA initData;

    RtlZeroMemory(&initData, sizeof(initData));
    initData.HwInitializationDataSize = sizeof(HW_INITIALIZATION_DATA);
    initData.AdapterInterfaceType = ACPIBus;

    initData.HwFindAdapter = (PVOID)WinUfsFindAdapter;
    initData.HwInitialize = WinUfsInitialize;
    initData.HwBuildIo = WinUfsBuildIo;
    initData.HwStartIo = WinUfsStartIo;
    initData.HwInterrupt = WinUfsInterrupt;
    initData.HwResetBus = WinUfsResetBus;
    initData.HwAdapterControl = WinUfsAdapterControl;
    initData.HwUnitControl = WinUfsUnitControl;

    initData.DeviceExtensionSize = sizeof(WINUFS_EXT);
    initData.SpecificLuExtensionSize = 0;
    initData.SrbExtensionSize = sizeof(WINUFS_SRB_EXT);
    initData.NumberOfAccessRanges = 6;

    initData.MapBuffers = STOR_MAP_NON_READ_WRITE_BUFFERS;
    initData.NeedPhysicalAddresses = TRUE;
    initData.TaggedQueuing = TRUE;
    initData.AutoRequestSense = TRUE;
    initData.MultipleRequestPerLu = TRUE;
    initData.FeatureSupport = STOR_FEATURE_ADAPTER_NOT_REQUIRE_IO_PORT |
                              STOR_FEATURE_DEVICE_NAME_NO_SUFFIX;
    initData.SrbTypeFlags = SRB_TYPE_FLAG_SCSI_REQUEST_BLOCK | SRB_TYPE_FLAG_STORAGE_REQUEST_BLOCK;
    initData.AddressTypeFlags = ADDRESS_TYPE_FLAG_BTL8;

    NTSTATUS status = (NTSTATUS)StorPortInitialize(DriverObject, RegistryPath, &initData, NULL);
    if (status != STATUS_SUCCESS) {
        KeBugCheckEx(0xE17F000AU, (ULONG_PTR)status, 0, 0, 0);
    }
    return status;
}
