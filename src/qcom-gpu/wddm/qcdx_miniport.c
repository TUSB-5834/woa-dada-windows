#include "qcdx_adapter.h"
#include "qcdx_iris_vpu.h"
#include "../regs.h"
#include "../../platform/lock.h"
#include "../../dada-accelerators/gpu-render.h"

static CHAR QcdxDriverRegPathAnsi[260];
static WCHAR QcdxDriverRegPathWide[260];

static VOID QcdxCaptureRegistryPath(PUNICODE_STRING path) {
    if (!path || !path->Buffer || !path->Length) return;
    ULONG wchars = min((ULONG)(path->Length / sizeof(WCHAR)), (ULONG)(RTL_NUMBER_OF(QcdxDriverRegPathWide) - 1));
    RtlCopyMemory(QcdxDriverRegPathWide, path->Buffer, wchars * sizeof(WCHAR));
    QcdxDriverRegPathWide[wchars] = L'\0';
    UNICODE_STRING prefix;
    RtlInitUnicodeString(&prefix, L"\\REGISTRY\\MACHINE\\");
    UNICODE_STRING stripped = *path;
    if (RtlPrefixUnicodeString(&prefix, path, TRUE)) {
        stripped.Buffer = (PWCH)((PUCHAR)path->Buffer + prefix.Length);
        stripped.Length = path->Length - prefix.Length;
        stripped.MaximumLength = path->MaximumLength - prefix.Length;
    }
    ANSI_STRING ansi = {0};
    ansi.Buffer = QcdxDriverRegPathAnsi;
    ansi.MaximumLength = sizeof(QcdxDriverRegPathAnsi);
    if (NT_SUCCESS(RtlUnicodeStringToAnsiString(&ansi, &stripped, FALSE))) {
        ULONG term = min((ULONG)ansi.Length, (ULONG)(sizeof(QcdxDriverRegPathAnsi) - 1));
        QcdxDriverRegPathAnsi[term] = '\0';
    }
}

BOOLEAN QcdxReadServiceDwordParam(PCWSTR valueName, PULONG outValue) {
    if (!QcdxDriverRegPathWide[0] || !valueName || !outValue) return FALSE;
    WCHAR paramPath[300];
    if (!NT_SUCCESS(RtlStringCchCopyW(paramPath, RTL_NUMBER_OF(paramPath), QcdxDriverRegPathWide)) ||
        !NT_SUCCESS(RtlStringCchCatW(paramPath, RTL_NUMBER_OF(paramPath), L"\\Parameters"))) {
        return FALSE;
    }
    UNICODE_STRING keyPath;
    RtlInitUnicodeString(&keyPath, paramPath);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key = NULL;
    if (!NT_SUCCESS(ZwOpenKey(&key, KEY_READ, &attr))) return FALSE;

    UNICODE_STRING name;
    RtlInitUnicodeString(&name, valueName);
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + sizeof(ULONG)];
    } val;
    ULONG resultLength = 0;
    BOOLEAN ok = FALSE;
    if (NT_SUCCESS(ZwQueryValueKey(key, &name, KeyValuePartialInformation, &val, sizeof(val), &resultLength)) &&
        val.info.Type == REG_DWORD && val.info.DataLength == sizeof(ULONG)) {
        RtlCopyMemory(outValue, val.info.Data, sizeof(ULONG));
        ok = TRUE;
    }
    ZwClose(key);
    return ok;
}

VOID QcdxWriteServiceDwordParam(PCWSTR valueName, ULONG value) {
    if (!QcdxDriverRegPathWide[0] || !valueName || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    WCHAR paramPath[300];
    if (!NT_SUCCESS(RtlStringCchCopyW(paramPath, RTL_NUMBER_OF(paramPath), QcdxDriverRegPathWide)) ||
        !NT_SUCCESS(RtlStringCchCatW(paramPath, RTL_NUMBER_OF(paramPath), L"\\Parameters"))) {
        return;
    }
    UNICODE_STRING keyPath;
    RtlInitUnicodeString(&keyPath, paramPath);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key = NULL;
    if (!NT_SUCCESS(ZwOpenKey(&key, KEY_SET_VALUE, &attr))) return;
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, valueName);
    (VOID)ZwSetValueKey(key, &name, 0, REG_DWORD, &value, sizeof(value));
    (VOID)ZwFlushKey(key);
    ZwClose(key);
}

static VOID QcdxEnsureDwordDefault(HANDLE key, PCWSTR valueName, ULONG defaultValue) {
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, valueName);
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + sizeof(ULONG)];
    } val;
    ULONG resultLength = 0;
    if (NT_SUCCESS(ZwQueryValueKey(key, &name, KeyValuePartialInformation, &val, sizeof(val), &resultLength)) &&
        val.info.Type == REG_DWORD && val.info.DataLength == sizeof(ULONG)) {
        return;
    }
    (VOID)ZwSetValueKey(key, &name, 0, REG_DWORD, &defaultValue, sizeof(defaultValue));
}

static BOOLEAN QcdxEnsureSubkeyDefaults(PCWSTR subkeyPath, const PCWSTR *names, ULONG count) {
    UNICODE_STRING uPath;
    RtlInitUnicodeString(&uPath, subkeyPath);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &uPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key = NULL;
    ULONG disposition = 0;
    if (!NT_SUCCESS(ZwCreateKey(&key, KEY_QUERY_VALUE | KEY_SET_VALUE, &attr, 0, NULL,
                                REG_OPTION_NON_VOLATILE, &disposition))) {
        return FALSE;
    }
    for (ULONG i = 0; i < count; i++) {
        QcdxEnsureDwordDefault(key, names[i], 0u);
    }
    ZwClose(key);
    return TRUE;
}

static VOID QcdxEnsureSzDefault(HANDLE key, PCWSTR valueName, PCWSTR defaultStr, ULONG defaultBytes) {
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, valueName);
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + 32];
    } val;
    ULONG resultLength = 0;
    if (NT_SUCCESS(ZwQueryValueKey(key, &name, KeyValuePartialInformation, &val, sizeof(val), &resultLength)) &&
        val.info.Type == REG_SZ && val.info.DataLength >= sizeof(WCHAR)) {
        return;
    }
    (VOID)ZwSetValueKey(key, &name, 0, REG_SZ, (PVOID)defaultStr, defaultBytes);
}

static BOOLEAN QcdxEnsureSzSubkeyDefaults(PCWSTR subkeyPath, const PCWSTR *names, ULONG count) {
    UNICODE_STRING uPath;
    RtlInitUnicodeString(&uPath, subkeyPath);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &uPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key = NULL;
    ULONG disposition = 0;
    if (!NT_SUCCESS(ZwCreateKey(&key, KEY_QUERY_VALUE | KEY_SET_VALUE, &attr, 0, NULL,
                                REG_OPTION_NON_VOLATILE, &disposition))) {
        return FALSE;
    }
    static const WCHAR zeroSz[] = L"0";
    for (ULONG i = 0; i < count; i++) {
        QcdxEnsureSzDefault(key, names[i], zeroSz, sizeof(zeroSz));
    }
    ZwClose(key);
    return TRUE;
}

static BOOLEAN QcdxEnsureSzSubkeyValue(PCWSTR subkeyPath, PCWSTR valueName, PCWSTR defaultStr, ULONG defaultBytes) {
    UNICODE_STRING uPath;
    RtlInitUnicodeString(&uPath, subkeyPath);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &uPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key = NULL;
    ULONG disposition = 0;
    if (!NT_SUCCESS(ZwCreateKey(&key, KEY_QUERY_VALUE | KEY_SET_VALUE, &attr, 0, NULL,
                                REG_OPTION_NON_VOLATILE, &disposition))) {
        return FALSE;
    }
    QcdxEnsureSzDefault(key, valueName, defaultStr, defaultBytes);
    ZwClose(key);
    return TRUE;
}

static VOID QcdxDeleteKeyValue(PCWSTR subkeyPath, PCWSTR valueName) {
    UNICODE_STRING uPath, uName;
    RtlInitUnicodeString(&uPath, subkeyPath);
    RtlInitUnicodeString(&uName, valueName);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &uPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key = NULL;
    if (NT_SUCCESS(ZwOpenKey(&key, KEY_SET_VALUE, &attr))) {
        (VOID)ZwDeleteValueKey(key, &uName);
        ZwClose(key);
    }
}

static BOOLEAN QcdxSyncUmdRegistryTree(PCWSTR qcomRoot, PCWSTR driversRoot,
                                       PCWSTR dx11Key, PCWSTR dx12Key, PCWSTR vkKey,
                                       BOOLEAN nativeGen1Umd) {
    const PCWSTR parentKeys[] = {qcomRoot, driversRoot, vkKey};
    for (ULONG i = 0; i < RTL_NUMBER_OF(parentKeys); i++) {
        if (!QcdxEnsureSubkeyDefaults(parentKeys[i], NULL, 0u)) return FALSE;
    }

    static const PCWSTR dx11Base[] = {L"0xf0181c04", L"0xdc994e62"};
    static const PCWSTR dx12Base[] = {L"0xdb692cfd"};
    BOOLEAN ok11 = QcdxEnsureSubkeyDefaults(dx11Key, dx11Base, RTL_NUMBER_OF(dx11Base));
    BOOLEAN ok12 = QcdxEnsureSubkeyDefaults(dx12Key, dx12Base, RTL_NUMBER_OF(dx12Base));
    BOOLEAN okVk = TRUE;

    if (nativeGen1Umd) {
        /*
         * Native Adreno 830 (0x70D500 -> 0x44050001, a8xx_gen1, UBWC 5.0) UMD active:
         * enable hardware UBWC 5.0 across DX11, DX12, and Vulkan for all render targets,
         * depth/stencil, textures, and cross-API shared DXGI swapchain surfaces.
         * When EnableDpuDirectScanout == 0 (displayCaps == 0), DWM's Segment 1 desktop
         * primary remains Linear for GOP scanout while Segment 2 surfaces use UBWC 5.0.
         */
        QcdxDeleteKeyValue(dx11Key, L"0x8fc519b3");
        QcdxDeleteKeyValue(dx12Key, L"0x8fc519b3");
        QcdxDeleteKeyValue(vkKey, L"0x8fc519b3");
    } else {
        /*
         * When qcdx8480 UMDs run with chipId = 0x70D600 (a8xx_gen2 / UBWC 6.0) for shader
         * compiler compatibility on physical Adreno 830 (a8xx_gen1 / UBWC 5.0), A8xSettings+0x1660
         * bit 12 (0x8fc519b3) must stay 0 so a8xx_gen2 RB/UBWC 6.0 swizzles do not corrupt DWM.
         */
        static const PCWSTR ubwcKey[] = {L"0x8fc519b3"};
        ok11 = ok11 && QcdxEnsureSubkeyDefaults(dx11Key, ubwcKey, RTL_NUMBER_OF(ubwcKey));
        ok12 = ok12 && QcdxEnsureSubkeyDefaults(dx12Key, ubwcKey, RTL_NUMBER_OF(ubwcKey));
        okVk = QcdxEnsureSzSubkeyDefaults(vkKey, ubwcKey, RTL_NUMBER_OF(ubwcKey));
    }
    /*
     * Enable qcvkarm64xum.dll's automatic high-vertex-to-texture-ratio DirectRender punt
     * (QglSettings+0x9064, hash 0xbf4e2477, default 0 = disabled) at threshold "1".
     * Heavy-geometry textured workloads (e.g. FurMark 2's 128 shells x 240k indices = 10.24M tris)
     * otherwise stay in Concurrent Binning, repeatedly overflowing and reallocating visibility
     * streams (1 -> 4 -> 8 -> 17 -> 34 MiB) and running ~40-50% slower than OpenGL-on-D3D12,
     * while untextured/mixed passes (denominator == 0 or drawCount/denom > 1) keep GMEM Binning.
     */
    {
        static const WCHAR oneSz[] = L"1";
        okVk = okVk && QcdxEnsureSzSubkeyValue(vkKey, L"0xbf4e2477", oneSz, sizeof(oneSz));
    }
    return ok11 && ok12 && okVk;
}

VOID QcdxEnsureUmdRegistryDefaults(QCDX_ADAPTER *a, BOOLEAN ubwcActive) {
    if (!a || InterlockedCompareExchange(&a->UmdRegistrySynced, 0, 0) != 0 ||
        KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    (VOID)ubwcActive;
    UNICODE_STRING swRoot;
    RtlInitUnicodeString(&swRoot, L"\\REGISTRY\\MACHINE\\SOFTWARE");
    OBJECT_ATTRIBUTES rootAttr;
    InitializeObjectAttributes(&rootAttr, &swRoot, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE hRoot = NULL;
    if (!NT_SUCCESS(ZwOpenKey(&hRoot, KEY_READ, &rootAttr))) {
        return;
    }
    ZwClose(hRoot);

    BOOLEAN nativeGen1Umd = (a->ChipIdOverride == QCT_CHIP_ID_ADRENO_830);
    BOOLEAN ok64 = QcdxSyncUmdRegistryTree(
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM\\Drivers",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM\\Drivers\\Dx11UMD",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM\\Drivers\\Dx12UMD",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM\\Drivers\\VKUMD",
        nativeGen1Umd);

    /*
     * 32-bit WoW64 processes (x86/CHPE qcdx11x86um.dll, qcdx12x86um.dll, OpenGLOn12, etc.)
     * read HKLM\SOFTWARE\WOW6432Node\QCOM\Drivers\{Dx11UMD,Dx12UMD,VKUMD}. Because 32-bit
     * qcdx12chpeum.dll/qcdx12x86um.dll (32.0.141.366) receive compat chipId 0x70D600 via
     * IoIs32bitProcess(NULL), keep 0x8fc519b3 = 0 under WOW6432Node so 32-bit callers never
     * enable a8xx_gen2 UBWC 6.0 on physical Adreno 830 while 64-bit callers run native UBWC 5.0.
     */
    BOOLEAN ok32 = QcdxEnsureSubkeyDefaults(L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node", NULL, 0u) &&
                   QcdxSyncUmdRegistryTree(
                       L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM",
                       L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM\\Drivers",
                       L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM\\Drivers\\Dx11UMD",
                       L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM\\Drivers\\Dx12UMD",
                       L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM\\Drivers\\VKUMD",
                       FALSE);
    if (ok64 && ok32) {
        InterlockedExchange(&a->UmdRegistrySynced, 1);
    }
}

#ifndef STATUS_CALLBACK_BYPASS
#define STATUS_CALLBACK_BYPASS ((NTSTATUS)0xC0000503L)
#endif
#ifndef KEY_WOW64_64KEY
#define KEY_WOW64_64KEY 0x0100u
#endif
#ifndef KEY_WOW64_32KEY
#define KEY_WOW64_32KEY 0x0200u
#endif

static LARGE_INTEGER QcdxWow64RegCookie;
static volatile LONG QcdxWow64RegRegistered = 0;
static volatile LONG QcdxWow64RegRedirectActive = 0;

static __inline WCHAR QcdxAsciiLowerW(WCHAR c) {
    return (c >= L'A' && c <= L'Z') ? (WCHAR)(c + (L'a' - L'A')) : c;
}

static LONG QcdxMatchUmdKeySuffix(PCUNICODE_STRING name) {
    static const struct {
        PCWSTR Suffix;
        ULONG Len;
    } kSuffixes[3] = {
        { L"dx11umd", 7u },
        { L"dx12umd", 7u },
        { L"vkumd",   5u },
    };
    if (!name || !name->Buffer || name->Length < 10u) return -1;
    ULONG len = name->Length / sizeof(WCHAR);
    while (len > 0 && name->Buffer[len - 1] == L'\\') len--;
    for (LONG idx = 0; idx < 3; idx++) {
        ULONG sLen = kSuffixes[idx].Len;
        if (len < sLen) continue;
        if (len > sLen && name->Buffer[len - sLen - 1] != L'\\') continue;
        BOOLEAN match = TRUE;
        for (ULONG i = 0; i < sLen; i++) {
            if (QcdxAsciiLowerW(name->Buffer[len - sLen + i]) != kSuffixes[idx].Suffix[i]) {
                match = FALSE;
                break;
            }
        }
        if (match) return idx;
    }
    return -1;
}

static NTSTATUS QcdxWow64UmdRegCallback(PVOID callbackContext, PVOID arg1, PVOID arg2) {
    UNREFERENCED_PARAMETER(callbackContext);
    if ((REG_NOTIFY_CLASS)(ULONG_PTR)arg1 != RegNtPreOpenKeyEx) {
        return STATUS_SUCCESS;
    }
    if (InterlockedCompareExchange(&QcdxWow64RegRedirectActive, 0, 0) == 0 ||
        KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_SUCCESS;
    }
    PREG_OPEN_KEY_INFORMATION_V1 info = (PREG_OPEN_KEY_INFORMATION_V1)arg2;
    if (!info || !info->CompleteName || !info->CompleteName->Buffer ||
        !info->CompleteName->Length || !info->ResultObject) {
        return STATUS_SUCCESS;
    }
    /*
     * Only redirect 32-bit WoW64 user-mode read opens. Kernel-mode opens (including our
     * own ZwOpenKey below) have CheckAccessMode == KernelMode, preventing recursion.
     */
    if (info->CheckAccessMode != UserMode || !IoIs32bitProcess(NULL)) {
        return STATUS_SUCCESS;
    }
    if ((info->DesiredAccess & (KEY_SET_VALUE | KEY_CREATE_SUB_KEY | DELETE |
                                WRITE_DAC | WRITE_OWNER | GENERIC_WRITE | GENERIC_ALL)) != 0) {
        return STATUS_SUCCESS;
    }

    LONG umdIdx = QcdxMatchUmdKeySuffix(info->CompleteName);
    if (umdIdx < 0) {
        return STATUS_SUCCESS;
    }

    /*
     * Qualcomm's 32-bit qcdx11x86um.dll / qcdx12x86um.dll pass KEY_WOW64_64KEY (0x101) to
     * RegOpenKeyExA("Software\\QCOM\\Drivers\\Dx1[12]UMD"), bypassing WOW6432Node and reading
     * the 64-bit native Adreno 830 UBWC 5.0 tree while running with compat chipId 0x70D600
     * (a8xx_gen2 / UBWC 6.0). Redirect exact 64-bit UMD key opens from 32-bit processes to
     * HKLM\SOFTWARE\WOW6432Node\QCOM\Drivers\{Dx11UMD,Dx12UMD,VKUMD} where 0x8fc519b3 = 0.
     */
    WCHAR fullBuf[256];
    ULONG pos = 0;
    if (info->RootObject) {
        PCUNICODE_STRING rootName = NULL;
        NTSTATUS idStatus = CmCallbackGetKeyObjectIDEx(&QcdxWow64RegCookie, info->RootObject,
                                                       NULL, &rootName, 0);
        if (!NT_SUCCESS(idStatus) || !rootName || !rootName->Buffer) {
            return STATUS_SUCCESS;
        }
        ULONG rootChars = rootName->Length / sizeof(WCHAR);
        while (rootChars > 0 && rootName->Buffer[rootChars - 1] == L'\\') rootChars--;
        if (rootChars >= RTL_NUMBER_OF(fullBuf) - 2u) {
            CmCallbackReleaseKeyObjectIDEx(rootName);
            return STATUS_SUCCESS;
        }
        RtlCopyMemory(fullBuf, rootName->Buffer, rootChars * sizeof(WCHAR));
        pos = rootChars;
        CmCallbackReleaseKeyObjectIDEx(rootName);
        if (info->CompleteName->Buffer[0] != L'\\') {
            fullBuf[pos++] = L'\\';
        }
    }
    ULONG subChars = info->CompleteName->Length / sizeof(WCHAR);
    while (subChars > 0 && info->CompleteName->Buffer[subChars - 1] == L'\\') subChars--;
    if (pos + subChars >= RTL_NUMBER_OF(fullBuf)) {
        return STATUS_SUCCESS;
    }
    RtlCopyMemory(fullBuf + pos, info->CompleteName->Buffer, subChars * sizeof(WCHAR));
    pos += subChars;
    fullBuf[pos] = L'\0';

    UNICODE_STRING fullName;
    fullName.Buffer = fullBuf;
    fullName.Length = (USHORT)(pos * sizeof(WCHAR));
    fullName.MaximumLength = (USHORT)((pos + 1u) * sizeof(WCHAR));

    static const PCWSTR kSrcPaths[3] = {
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM\\Drivers\\Dx11UMD",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM\\Drivers\\Dx12UMD",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\QCOM\\Drivers\\VKUMD",
    };
    static const PCWSTR kDstPaths[3] = {
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM\\Drivers\\Dx11UMD",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM\\Drivers\\Dx12UMD",
        L"\\REGISTRY\\MACHINE\\SOFTWARE\\WOW6432Node\\QCOM\\Drivers\\VKUMD",
    };

    UNICODE_STRING expectedSrc;
    RtlInitUnicodeString(&expectedSrc, kSrcPaths[umdIdx]);
    if (!RtlEqualUnicodeString(&fullName, &expectedSrc, TRUE)) {
        return STATUS_SUCCESS;
    }

    UNICODE_STRING targetDst;
    RtlInitUnicodeString(&targetDst, kDstPaths[umdIdx]);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &targetDst, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    ACCESS_MASK openAccess = (info->DesiredAccess &
                              (STANDARD_RIGHTS_READ | KEY_QUERY_VALUE | KEY_ENUMERATE_SUB_KEYS | KEY_NOTIFY));
    if (!openAccess) openAccess = KEY_READ;

    HANDLE hKey = NULL;
    NTSTATUS st = ZwOpenKey(&hKey, openAccess, &oa);
    if (!NT_SUCCESS(st)) {
        return STATUS_SUCCESS;
    }

    PVOID keyObj = NULL;
    POBJECT_TYPE keyType = info->ObjectType ? (POBJECT_TYPE)info->ObjectType : *CmKeyObjectType;
    st = ObReferenceObjectByHandle(hKey, openAccess, keyType, KernelMode, &keyObj, NULL);
    ZwClose(hKey);
    if (!NT_SUCCESS(st) || !keyObj) {
        return STATUS_SUCCESS;
    }

    *info->ResultObject = keyObj;
    info->GrantedAccess = openAccess;
    if (info->Disposition) {
        *info->Disposition = REG_OPENED_EXISTING_KEY;
    }
    return STATUS_CALLBACK_BYPASS;
}

static VOID QcdxRegisterWow64RegRedirect(VOID) {
    if (!DadaGpuDriverObject || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (InterlockedCompareExchange(&QcdxWow64RegRegistered, 1, 0) != 0) return;

    static const PCWSTR kAltitudes[] = {
        L"327510", L"327511", L"327512", L"327513", L"327514"
    };
    NTSTATUS st = STATUS_UNSUCCESSFUL;
    for (ULONG i = 0; i < RTL_NUMBER_OF(kAltitudes); i++) {
        UNICODE_STRING alt;
        RtlInitUnicodeString(&alt, kAltitudes[i]);
        st = CmRegisterCallbackEx(QcdxWow64UmdRegCallback, &alt, DadaGpuDriverObject,
                                  NULL, &QcdxWow64RegCookie, NULL);
        if (NT_SUCCESS(st)) {
            return;
        }
    }
    InterlockedExchange(&QcdxWow64RegRegistered, 0);
}

static VOID QcdxUnregisterWow64RegRedirect(VOID) {
    InterlockedExchange(&QcdxWow64RegRedirectActive, 0);
    if (InterlockedExchange(&QcdxWow64RegRegistered, 0) != 0) {
        (VOID)CmUnRegisterCallback(QcdxWow64RegCookie);
        QcdxWow64RegCookie.QuadPart = 0;
    }
}

static BOOLEAN Barrier(PVOID context) {
    UNREFERENCED_PARAMETER(context);
    return TRUE;
}

static VOID Synchronize(PVOID context) {
    QCDX_ADAPTER *a = context;
    BOOLEAN result = FALSE;
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, Barrier, a, 0, &result);
    if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
}

static VOID WakeDpcRoutine(PKDPC dpc, PVOID context, PVOID first, PVOID second) {
    UNREFERENCED_PARAMETER(dpc);
    UNREFERENCED_PARAMETER(first);
    UNREFERENCED_PARAMETER(second);
    QCDX_ADAPTER *a = context;
    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
}

static VOID DisplayWakeDpcRoutine(PKDPC dpc, PVOID context, PVOID first, PVOID second) {
    UNREFERENCED_PARAMETER(dpc);
    UNREFERENCED_PARAMETER(first);
    UNREFERENCED_PARAMETER(second);
    QCDX_ADAPTER *a = context;
    KeSetEvent(&a->DisplayWake, IO_NO_INCREMENT, FALSE);
}

static VOID VsyncWakeDpcRoutine(PKDPC dpc, PVOID context, PVOID first, PVOID second) {
    UNREFERENCED_PARAMETER(dpc);
    UNREFERENCED_PARAMETER(first);
    UNREFERENCED_PARAMETER(second);
    QCDX_ADAPTER *a = context;
    KeSetEvent(&a->VsyncWake, IO_NO_INCREMENT, FALSE);
}

static VOID RegisterHardwareInfo(PDEVICE_OBJECT device) {
    HANDLE key = NULL;
    if (!NT_SUCCESS(IoOpenDeviceRegistryKey(device, PLUGPLAY_REGKEY_DRIVER, KEY_SET_VALUE, &key))) return;
    static const struct {
        PCWSTR Name;
        PCWSTR Value;
    } strings[] = {
        {L"HardwareInformation.AdapterString", L"Qualcomm\x00AE Adreno\x2122 830"},
        {L"HardwareInformation.ChipType", L"Qualcomm\x00AE Adreno\x2122 830"},
        {L"HardwareInformation.DacType", L"Internal"},
        {L"HardwareInformation.BiosString", L"UEFI"}
    };
    UNICODE_STRING name, value;
    for (ULONG i = 0; i < RTL_NUMBER_OF(strings); i++) {
        RtlInitUnicodeString(&name, strings[i].Name);
        RtlInitUnicodeString(&value, strings[i].Value);
        ZwSetValueKey(key, &name, 0, REG_SZ, value.Buffer, value.Length + sizeof(WCHAR));
    }
    ULONG bytes = QCDX_SEGMENT_BYTES;
    ULONGLONG wideBytes = bytes;
    RtlInitUnicodeString(&name, L"HardwareInformation.MemorySize");
    ZwSetValueKey(key, &name, 0, REG_DWORD, &bytes, sizeof(bytes));
    RtlInitUnicodeString(&name, L"HardwareInformation.qwMemorySize");
    ZwSetValueKey(key, &name, 0, REG_QWORD, &wideBytes, sizeof(wideBytes));
    ZwClose(key);
}

static BOOLEAN SyncExecDirql(PVOID host, GPU_DIRQL_ROUTINE routine, PVOID context) {
    QCDX_ADAPTER *a = (QCDX_ADAPTER *)host;
    if (!a || !routine) return FALSE;
    if (a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
        BOOLEAN result = FALSE;
        NTSTATUS st = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, routine, context, 0, &result);
        return NT_SUCCESS(st) ? result : FALSE;
    }
    return routine(context);
}

static BOOLEAN QueryRegStringValue(HANDLE key, PCWSTR valName, WCHAR *outBuf, SIZE_T outChars) {
    UCHAR raw[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 520 * sizeof(WCHAR)];
    PKEY_VALUE_PARTIAL_INFORMATION info = (PKEY_VALUE_PARTIAL_INFORMATION)raw;
    UNICODE_STRING uname;
    ULONG needed = 0;
    RtlInitUnicodeString(&uname, valName);
    NTSTATUS st = ZwQueryValueKey(key, &uname, KeyValuePartialInformation, info, sizeof(raw), &needed);
    if (!NT_SUCCESS(st) || (info->Type != REG_SZ && info->Type != REG_EXPAND_SZ) || info->DataLength < sizeof(WCHAR)) {
        return FALSE;
    }
    SIZE_T chars = info->DataLength / sizeof(WCHAR);
    const WCHAR *src = (const WCHAR *)info->Data;
    while (chars > 0 && src[chars - 1] == L'\0') chars--;
    if (chars == 0 || chars >= outChars) return FALSE;
    RtlCopyMemory(outBuf, src, chars * sizeof(WCHAR));
    outBuf[chars] = L'\0';
    return TRUE;
}

static VOID ReadUmdFirmwareDirFromRegistry(PDEVICE_OBJECT device) {
    HANDLE key = NULL;
    if (!NT_SUCCESS(IoOpenDeviceRegistryKey(device, PLUGPLAY_REGKEY_DRIVER, KEY_QUERY_VALUE, &key))) return;
    WCHAR dirBuf[260];
    if (QueryRegStringValue(key, L"FirmwareDir", dirBuf, RTL_NUMBER_OF(dirBuf))) {
        GpuSetUmdFirmwareDir(dirBuf);
    } else if (QueryRegStringValue(key, L"UserModeDriverCompiler", dirBuf, RTL_NUMBER_OF(dirBuf))) {
        /* Fallback: strip filename from "%13%\qcdx12arm64xum.dll" -> "%13%" */
        WCHAR *lastSlash = NULL;
        for (WCHAR *p = dirBuf; *p; p++) {
            if (*p == L'\\' || *p == L'/') lastSlash = p;
        }
        if (lastSlash && lastSlash > dirBuf) {
            *lastSlash = L'\0';
            GpuSetUmdFirmwareDir(dirBuf);
        }
    }
    ZwClose(key);
}

static NTSTATUS AddDevice(PDEVICE_OBJECT device, PVOID *context) {
    DadaRenderRecord(DadaRenderAddDevice, STATUS_PENDING);
    QCDX_ADAPTER *a = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*a), QCDX_TAG);
    if (!a) return STATUS_INSUFFICIENT_RESOURCES;

    RegisterHardwareInfo(device);
    ReadUmdFirmwareDirFromRegistry(device);

    GpuInitialize(&a->Hardware, Synchronize, a);
    a->Hardware.SyncExec = SyncExecDirql;
    KeInitializeSpinLock(&a->QueueLock);
    KeInitializeSpinLock(&a->ContextLock);
    KeInitializeSpinLock(&a->SchedLogLock);
    KeInitializeSpinLock(&a->VideoAllocLock);
    KeInitializeEvent(&a->Wake, SynchronizationEvent, FALSE);
    KeInitializeEvent(&a->DisplayWake, SynchronizationEvent, FALSE);
    KeInitializeEvent(&a->VsyncWake, SynchronizationEvent, FALSE);
    KeInitializeEvent(&a->VideoWake, SynchronizationEvent, FALSE);
    InitializeListHead(&a->Pending);
    InitializeListHead(&a->VideoPending);
    InitializeListHead(&a->Free);
    InitializeListHead(&a->Inflight);
    InitializeListHead(&a->Contexts);
    InitializeListHead(&a->NativeFences);
    InitializeListHead(&a->VideoAllocList);
    a->NextVideoVa = QCDX_VIDEO_VA_BASE;
    KeInitializeDpc(&a->WakeDpc, WakeDpcRoutine, a);
    KeInitializeDpc(&a->DisplayWakeDpc, DisplayWakeDpcRoutine, a);
    KeInitializeDpc(&a->VsyncWakeDpc, VsyncWakeDpcRoutine, a);
    ExInitializeRundownProtection(&a->ScanoutAccess);
    KeInitializeMutex(&a->PerfCtrLock, 0);
    for (ULONG i = 0; i < QCDX_QUEUE_DEPTH; i++) {
        InsertTailList(&a->Free, &a->Jobs[i].Entry);
    }

    LARGE_INTEGER freq = {0};
    (VOID)KeQueryPerformanceCounter(&freq);
    a->QpcFreqKhz = freq.QuadPart > 0 ? (ULONGLONG)freq.QuadPart / 1000ULL : 19200ULL;
    a->AlwaysOnKhz = 19200ULL;

    if (QcdxDriverRegPathAnsi[0]) {
        RtlStringCchCopyA(a->RegistryPathAnsi, RTL_NUMBER_OF(a->RegistryPathAnsi), QcdxDriverRegPathAnsi);
    }
    ULONG revOverride = 0;
    if (QcdxReadServiceDwordParam(L"ChipRevIdOverride", &revOverride) && revOverride) {
        if (revOverride == QCT_REVID_ADRENO_8440_R1) {
            /* 0xD600010A breaks Adreno 830 DX11/DWM (0x887A0005); self-heal back to 0. */
            QcdxWriteServiceDwordParam(L"ChipRevIdOverride", 0u);
            revOverride = 0u;
        }
        a->ChipRevIdOverride = revOverride;
    }
    ULONG idOverride = 0;
    if (QcdxReadServiceDwordParam(L"ChipIdOverride", &idOverride) && idOverride) {
        a->ChipIdOverride = idOverride;
    }
    ULONG enableDisplay = 1;
    (VOID)QcdxReadServiceDwordParam(L"EnableUnifiedDisplay", &enableDisplay);
    a->EnableUnifiedDisplay = (enableDisplay != 0);
    ULONG enableDpu = 1;
    (VOID)QcdxReadServiceDwordParam(L"EnableDpuDirectScanout", &enableDpu);
    a->EnableDpuDirectScanout = enableDpu;
    ULONG enableDpuUbwc = 1;
    (VOID)QcdxReadServiceDwordParam(L"EnableDpuUbwc", &enableDpuUbwc);
    a->EnableDpuUbwc = (enableDpuUbwc != 0) && (a->ChipIdOverride == QCT_CHIP_ID_ADRENO_830);
    ULONG enableDirectFlipMpo = 0;
    (VOID)QcdxReadServiceDwordParam(L"EnableDirectFlipMpo", &enableDirectFlipMpo);
    if (enableDirectFlipMpo == 3u) {
        /* One-shot MPO2 test mode: immediately disarm registry to safe 1 (DirectFlip-only)
         * and flush to disk before enabling 2-plane MPO for this boot only. */
        QcdxWriteServiceDwordParam(L"EnableDirectFlipMpo", 1u);
        a->EnableDirectFlipMpo = 2u;
    } else {
        a->EnableDirectFlipMpo = (enableDirectFlipMpo > 2u) ? 2u : enableDirectFlipMpo;
    }
    ULONG enableLtpoVrr = 0;
    (VOID)QcdxReadServiceDwordParam(L"EnableLtpoVrr", &enableLtpoVrr);
    a->EnableLtpoVrr = (enableLtpoVrr != 0u) ? 1u : 0u;
    ULONG enableHdr10 = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableHdr10", &enableHdr10);
    a->EnableHdr10 = (enableHdr10 != 0u) ? 1u : 0u;
    ULONG enableHdrFp16 = 0u;
    (VOID)QcdxReadServiceDwordParam(L"EnableHdrFp16", &enableHdrFp16);
    if (enableHdrFp16 == 2u) {
        /* One-shot FP16 test mode: immediately disarm registry back to safe 0
         * and flush to disk before enabling HDR FP16 scanout for this boot only. */
        QcdxWriteServiceDwordParam(L"EnableHdrFp16", 0u);
        a->EnableHdrFp16 = 1u;
    } else {
        a->EnableHdrFp16 = (enableHdrFp16 != 0u) ? 1u : 0u;
    }
    ULONG enableHwCursor = 0u;
    (VOID)QcdxReadServiceDwordParam(L"EnableHwCursor", &enableHwCursor);
    a->EnableHwCursor = (enableHwCursor != 0u) ? 1u : 0u;
    ULONG enableVirtDisp = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableVirtualDisplay", &enableVirtDisp);
    a->EnableVirtualDisplay = (enableVirtDisp != 0u) ? 1u : 0u;
    a->VidPnRotation = D3DKMDT_VPPR_IDENTITY;
    ULONG hdrPeakNits = 1600u;
    (VOID)QcdxReadServiceDwordParam(L"HdrPeakNits", &hdrPeakNits);
    if (hdrPeakNits < 600u) hdrPeakNits = 600u;
    if (hdrPeakNits > 1600u) hdrPeakNits = 1600u;
    a->HdrPeakNits = hdrPeakNits;
    ULONG hdrToneMapMode = 1u;
    (VOID)QcdxReadServiceDwordParam(L"HdrToneMapMode", &hdrToneMapMode);
    a->HdrToneMapMode = (hdrToneMapMode <= 1u) ? hdrToneMapMode : 1u;
    ULONG enableMultiNode = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableMultiNode", &enableMultiNode);
    a->EnableMultiNode = (enableMultiNode != 0u) ? 1u : 0u;
    ULONG enableHwSchedInit = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableWddm32HwSched", &enableHwSchedInit);
    a->EnableWddm32HwSched = (enableHwSchedInit != 0u);
    ULONG enableNativeGpuFence = 0;
    (VOID)QcdxReadServiceDwordParam(L"EnableNativeGpuFence", &enableNativeGpuFence);
    a->EnableNativeGpuFence = (enableNativeGpuFence != 0u) ? 1u : 0u;
    a->NativeGpuFenceActive = FALSE;
    ULONG enableGgpmCounters = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableGgpmCounters", &enableGgpmCounters);
    a->EnableGgpmCounters = (enableGgpmCounters != 0u) ? 1u : 0u;
    ULONG enableIrisVpu = 2u;
    (VOID)QcdxReadServiceDwordParam(L"EnableIrisVpu", &enableIrisVpu);
    a->EnableIrisVpu = (enableIrisVpu > 2u) ? 2u : enableIrisVpu;
    ExInitializeRundownProtection(&a->IrisVpuRundown);
    a->ActiveNodeCount = QcdxIrisGetActiveNodesPure(a->EnableIrisVpu, a->EnableMultiNode);
    a->EnableDirectSubmit = TRUE;
    a->DpuInitStatus = STATUS_NOT_SUPPORTED;
    ULONG kgslRegFix = 0;
    if (QcdxReadServiceDwordParam(L"KgslRegFix", &kgslRegFix)) {
        a->Hardware.KgslRegFix = kgslRegFix;
    }
    ULONG refRegInit = 0;
    (VOID)QcdxReadServiceDwordParam(L"EnableRefRegInit", &refRegInit);
    a->Hardware.RefRegInit = refRegInit ? 1u : 0u;
    ULONG enableHtwLlcc = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableHtwLlcc", &enableHtwLlcc);
    a->Hardware.EnableHtwLlcc = enableHtwLlcc ? 1u : 0u;
    ULONG enableCoherentHtw = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableCoherentHtw", &enableCoherentHtw);
    if (enableCoherentHtw > 2u) enableCoherentHtw = 2u;
    a->Hardware.EnableCoherentHtw = enableCoherentHtw;
    ULONG enable48BitGpuVa = 1u;
    (VOID)QcdxReadServiceDwordParam(L"Enable48BitGpuVa", &enable48BitGpuVa);
    a->Hardware.Enable48BitVa = enable48BitGpuVa ? 1u : 0u;
    ULONG enableGmuIfpc = 1u; /* Default ON (1) verified with IfpcHyst=0xEA60 + 300 us watchdog; 0=off, 2=armed-safe, 3=one-shot */
    (VOID)QcdxReadServiceDwordParam(L"EnableGmuIfpc", &enableGmuIfpc);
    if (enableGmuIfpc >= 3u) {
        QcdxWriteServiceDwordParam(L"EnableGmuIfpc", 2u);
        enableGmuIfpc = 2u;
    }
    a->Hardware.EnableIfpc = enableGmuIfpc;
    ULONG ifpcHyst = 0xEA60u; /* 60000 XO ticks = 3.125 ms: keeps idle IFPC savings without mid-frame thrash */
    (VOID)QcdxReadServiceDwordParam(L"IfpcHyst", &ifpcHyst);
    a->Hardware.IfpcHyst = ifpcHyst;
#if defined(__clang__) && (defined(_M_ARM64) || defined(__aarch64__))
    {
        ULONGLONG ctr = 0;
        __asm__ __volatile__("mrs %0, ctr_el0" : "=r"(ctr));
        ULONG dline = 4u << ((ULONG)((ctr >> 16) & 0xFu));
        a->PtCacheLineBytes = (dline >= 16u && dline <= 256u) ? dline : 64u;
    }
#else
    a->PtCacheLineBytes = 64u;
#endif
    ULONG smmuActlrOr = 0u;
    (VOID)QcdxReadServiceDwordParam(L"SmmuActlrOrMask", &smmuActlrOr);
    a->Hardware.SmmuActlrOrMask = smmuActlrOr;
    /* Multi-ring with Gen8 Level-1 hardware preemption (PreemptLevel=1 -> 0x0141):
     * preserves per-ring TTBR0/context affinity across RB0..RB3 while preempting mid-IB1 at
     * Draw/Bin/Dispatch boundaries (~0.5 ms switch, ~1.1 ms urgent turnaround; set 0 for Drain-to-Idle). */
    ULONG enableMultiRing = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableMultiRing", &enableMultiRing);
    a->Hardware.EnableMultiRing = enableMultiRing ? 1u : 0u;
    ULONG preemptLevel = 1u;
    (VOID)QcdxReadServiceDwordParam(L"PreemptLevel", &preemptLevel);
    if (preemptLevel > 3u) preemptLevel = 3u;
    a->Hardware.PreemptLevel = preemptLevel;
    ULONG preemptSkipSaveRestore = 0u;
    (VOID)QcdxReadServiceDwordParam(L"PreemptSkipSaveRestore", &preemptSkipSaveRestore);
    a->Hardware.PreemptSkipSaveRestore = preemptSkipSaveRestore ? 1u : 0u;
    ULONG enableIb1ListMarker = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableIb1ListMarker", &enableIb1ListMarker);
    if (enableIb1ListMarker > 2u) enableIb1ListMarker = 2u;
    a->Hardware.EnableIb1ListMarker = enableIb1ListMarker;
    ULONG preemptTimeoutMs = 2000u;
    (VOID)QcdxReadServiceDwordParam(L"PreemptTimeoutMs", &preemptTimeoutMs);
    if (preemptTimeoutMs < 200u) preemptTimeoutMs = 200u;
    if (preemptTimeoutMs > 10000u) preemptTimeoutMs = 10000u;
    a->Hardware.PreemptTimeoutMs = preemptTimeoutMs;
    ULONG gopScanoutHz = 60u;
    if (QcdxReadServiceDwordParam(L"GopScanoutHz", &gopScanoutHz)) {
        if (gopScanoutHz < 15u) gopScanoutHz = 15u;
        if (gopScanoutHz > 120u) gopScanoutHz = 120u;
    }
    a->GopScanoutHz = gopScanoutHz;
    QcdxReloadLtpoConfig(a);
    QcdxReloadGpuThermalConfig(a);

    *context = a;
    DadaRenderRecord(DadaRenderAddComplete, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

VOID QcdxReloadLtpoConfig(QCDX_ADAPTER *a) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    ULONG enableLtpo = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableLtpoIdle", &enableLtpo);
    a->LtpoEnabled = (enableLtpo != 0u);
    ULONG ltpoIdleHz = 10u;
    if (QcdxReadServiceDwordParam(L"LtpoIdleHz", &ltpoIdleHz)) {
        if (ltpoIdleHz != 1u && ltpoIdleHz != 10u && ltpoIdleHz != 24u &&
            ltpoIdleHz != 30u && ltpoIdleHz != 40u && ltpoIdleHz != 60u) {
            ltpoIdleHz = 10u;
        }
    }
    a->LtpoIdleHz = ltpoIdleHz;
    ULONG ltpoDelayMs = 1500u;
    if (QcdxReadServiceDwordParam(L"LtpoIdleDelayMs", &ltpoDelayMs)) {
        if (ltpoDelayMs < 500u) ltpoDelayMs = 500u;
        if (ltpoDelayMs > 10000u) ltpoDelayMs = 10000u;
    }
    a->LtpoIdleDelayMs = ltpoDelayMs;
}

VOID QcdxReloadGpuThermalConfig(QCDX_ADAPTER *a) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    ULONG floorKhz = 832000u; /* Sustained >=832 MHz floor below emergency temp; 0 = unlimited step-down */
    if (QcdxReadServiceDwordParam(L"GpuThermalFloorKhz", &floorKhz)) {
        if (floorKhz > 1200000u) floorKhz = 1200000u;
    }
    a->Hardware.ThermalFloorKhz = floorKhz;

    ULONG targetC = 110u; /* Passive step-down trigger (C) */
    if (QcdxReadServiceDwordParam(L"GpuThermalTargetC", &targetC)) {
        if (targetC < 85u) targetC = 85u;
        if (targetC > 116u) targetC = 116u;
    }
    a->Hardware.ThermalTargetDeciC = targetC * 10u;

    ULONG emergC = 118u; /* Hard safety override (always <= 120 C, below 125 C SM8750 critical) */
    if (QcdxReadServiceDwordParam(L"GpuThermalEmergC", &emergC)) {
        if (emergC > 120u) emergC = 120u;
    }
    if (emergC < targetC + 2u) emergC = (targetC + 2u <= 120u) ? (targetC + 2u) : 120u;
    a->Hardware.ThermalEmergDeciC = emergC * 10u;

    ULONG maxKhz = 0u;
    (VOID)QcdxReadServiceDwordParam(L"MaxGpuKhz", &maxKhz);
    a->Hardware.MaxKhz = maxKhz;

    ULONG fixedKhz = 0u;
    (VOID)QcdxReadServiceDwordParam(L"FixedGpuKhz", &fixedKhz);
    if (maxKhz && fixedKhz > maxKhz) fixedKhz = maxKhz;
    a->Hardware.FixedKhz = fixedKhz;

    ULONG enableGpuLlccPte = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableGpuLlccPte", &enableGpuLlccPte);
    a->EnableGpuLlccPte = enableGpuLlccPte ? 1u : 0u;

    ULONG enableContig64kPte = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableContig64kPte", &enableContig64kPte);
    a->EnableContig64kPte = enableContig64kPte ? 1u : 0u;

    ULONG enableZeroPte = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableZeroPte", &enableZeroPte);
    a->EnableZeroPte = enableZeroPte ? 1u : 0u;

    ULONG enableFastCtxSwitch = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableFastCtxSwitch", &enableFastCtxSwitch);
    a->Hardware.EnableFastCtxSwitch = enableFastCtxSwitch ? 1u : 0u;

    /* Hot-reload preemption mode (0=drain, 1=L1 default, 2=L2, 3=hybrid RB3 L1) and IB1LIST marker mode (0/1/2)
     * so live A/B experiments can switch without rebooting (all 4 rings' preempt records are initialized at boot). */
    ULONG preemptLevel = 1u;
    (VOID)QcdxReadServiceDwordParam(L"PreemptLevel", &preemptLevel);
    if (preemptLevel > 3u) preemptLevel = 3u;
    a->Hardware.PreemptLevel = preemptLevel;

    ULONG enableIb1ListMarker = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableIb1ListMarker", &enableIb1ListMarker);
    if (enableIb1ListMarker > 2u) enableIb1ListMarker = 2u;
    a->Hardware.EnableIb1ListMarker = enableIb1ListMarker;

    ULONG skipPtCacheFlush = 1u;
    (VOID)QcdxReadServiceDwordParam(L"SkipPtCacheFlush", &skipPtCacheFlush);
    a->SkipPtCacheFlush = skipPtCacheFlush ? 1u : 0u;

    ULONG enableFastDpuFlip = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableFastDpuFlip", &enableFastDpuFlip);
    a->EnableFastDpuFlip = (enableFastDpuFlip <= 2u) ? enableFastDpuFlip : 1u;

    /*
     * With DXGK_DISPLAY_DRIVERCAPS_EXTENSION.VirtualModeSupport=1 (EnableLtpoVrr!=0),
     * Windows 11 pre-rotates both SetPointerShape pixels and SetPointerPosition (X,Y)
     * into physical panel space across 0/90/180/270 deg -> default CursorRotMode=2
     * (passthrough). When VirtualModeSupport=0, Windows passes logical coords+bitmap -> 0.
     */
    ULONG cursorRotMode = (a->EnableLtpoVrr != 0u) ? 2u : 0u;
    (VOID)QcdxReadServiceDwordParam(L"CursorRotMode", &cursorRotMode);
    if (cursorRotMode > 3u) cursorRotMode = (a->EnableLtpoVrr != 0u) ? 2u : 0u;
    if (cursorRotMode != a->CursorRotMode) {
        a->CursorRotMode = cursorRotMode;
        if (a->DisplayActive && a->EnableHwCursor != 0u && !a->Stopping) {
            QcdxDpuRefreshCursorColor(a);
        }
    }

    ULONG enableGpuSvm = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableGpuSvm", &enableGpuSvm);
    a->EnableGpuSvm = (enableGpuSvm <= 2u) ? enableGpuSvm : 1u;

    ULONG enableGmuIfpc = a->Hardware.EnableIfpc;
    if (QcdxReadServiceDwordParam(L"EnableGmuIfpc", &enableGmuIfpc)) {
        if (enableGmuIfpc == 3u) {
            /* Boot-safe one-shot test: disarm registry back to 2 BEFORE activating IFPC so any
             * TDR reset or crash/reboot automatically boots cleanly in armed-safe mode. */
            QcdxWriteServiceDwordParam(L"EnableGmuIfpc", 2u);
            a->Hardware.EnableIfpc = 3u;
            if (a->Hardware.IfpcArmed && !a->Hardware.IfpcActive) {
                (VOID)GpuIfpcSetActive(&a->Hardware, TRUE);
            }
        } else if (enableGmuIfpc == 4u) {
            /* Explicit live disarm from one-shot mode -> reset registry back to 2 */
            QcdxWriteServiceDwordParam(L"EnableGmuIfpc", 2u);
            a->Hardware.EnableIfpc = 2u;
            if (a->Hardware.IfpcArmed && a->Hardware.IfpcActive) {
                (VOID)GpuIfpcSetActive(&a->Hardware, FALSE);
            }
        } else {
            if (enableGmuIfpc > 2u) enableGmuIfpc = 2u;
            if (!(a->Hardware.EnableIfpc == 3u && enableGmuIfpc == 2u)) {
                a->Hardware.EnableIfpc = enableGmuIfpc;
                if (a->Hardware.IfpcArmed) {
                    BOOLEAN wantActive = (enableGmuIfpc == 1u) ? TRUE : FALSE;
                    if ((wantActive && !a->Hardware.IfpcActive) || (!wantActive && a->Hardware.IfpcActive)) {
                        (VOID)GpuIfpcSetActive(&a->Hardware, wantActive);
                    }
                }
            }
        }
    }

    /* Hot-reload Smart DVFS + CPU-GPU Shared Thermal Budget controls (default enabled). */
    ULONG enableSmartDvfs = 1u;
    (VOID)QcdxReadServiceDwordParam(L"EnableSmartDvfs", &enableSmartDvfs);
    a->Hardware.EnableSmartDvfs = enableSmartDvfs ? 1u : 0u;

    ULONG smartTargetPct = 68u;
    if (QcdxReadServiceDwordParam(L"SmartDvfsTargetPct", &smartTargetPct)) {
        if (smartTargetPct < 45u) smartTargetPct = 45u;
        if (smartTargetPct > 85u) smartTargetPct = 85u;
    }
    a->Hardware.SmartDvfsTargetPct = smartTargetPct;

    ULONG cpuTargetC = 90u;
    if (QcdxReadServiceDwordParam(L"CpuThermalTargetC", &cpuTargetC)) {
        if (cpuTargetC != 0u) {
            if (cpuTargetC < 75u) cpuTargetC = 75u;
            if (cpuTargetC > 105u) cpuTargetC = 105u;
        }
    }
    a->Hardware.CpuThermalTargetDeciC = cpuTargetC * 10u;

    ULONG cpuFloorKhz = 660000u;
    if (QcdxReadServiceDwordParam(L"CpuAssistFloorKhz", &cpuFloorKhz)) {
        if (cpuFloorKhz < 342000u) cpuFloorKhz = 342000u;
        if (cpuFloorKhz > 967000u) cpuFloorKhz = 967000u;
    }
    a->Hardware.CpuAssistFloorKhz = cpuFloorKhz;
}

VOID QcdxUbwcGuardTick(QCDX_ADAPTER *a) {
    UNREFERENCED_PARAMETER(a);
}

static VOID QcdxSignalFenceMonotonicMiniport64(volatile LONG64 *ptr, ULONGLONG val) {
    if (!ptr) return;
    LONG64 cur = InterlockedCompareExchange64(ptr, 0, 0);
    while ((ULONGLONG)cur < val) {
        LONG64 prev = InterlockedCompareExchange64(ptr, (LONG64)val, cur);
        if (prev == cur) break;
        cur = prev;
    }
}

static VOID QcdxRecordResetDiag(QCDX_ADAPTER *a, ULONG kind, ULONG node) {
    if (!a) return;
    ULONG rMask = 0u;
    for (ULONG r = 0u; r < GPU_MAX_RINGS; r++) {
        if (a->RingIrq[r].Read != a->RingIrq[r].Write) rMask |= (1u << r);
    }
    ULONG infCnt = 0u, pendCnt = 0u;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    for (PLIST_ENTRY e = a->Inflight.Flink; e != &a->Inflight && infCnt < 65535u; e = e->Flink) infCnt++;
    for (PLIST_ENTRY e = a->Pending.Flink; e != &a->Pending && pendCnt < 65535u; e = e->Flink) pendCnt++;
    KeReleaseSpinLock(&a->QueueLock, old);

    InterlockedIncrement(&a->SchedResetCnt);
    a->LastResetKindNode = ((kind & 0xFFFFu) << 16) | (node & 0xFFFFu);
    a->LastResetRingMask = ((a->Hardware.CurRing & 0xFFFFu) << 16) | (rMask & 0xFFFFu);
    a->LastResetQueues = ((infCnt & 0xFFFFu) << 16) | (pendCnt & 0xFFFFu);
    a->LastResetFlags = (((ULONG)InterlockedCompareExchange(&a->PreemptPending, 0, 0) & 0xFFFFu) << 16) |
                        (((ULONG)InterlockedCompareExchange(&a->SuspendPendingCount, 0, 0) & 0xFFu) << 8) |
                        ((ULONG)InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0) & 0xFFu);
    QcdxTraceRecord(a, 0xF1u, a->LastResetKindNode, a->LastResetRingMask,
                    a->LastResetQueues, (NTSTATUS)a->Failed);
}

static VOID StopWorkerInternal(QCDX_ADAPTER *a, BOOLEAN stopHardware) {
    InterlockedIncrement(&a->Generation);
    InterlockedExchange(&a->Failed, STATUS_DEVICE_NOT_READY);
    InterlockedExchange(&a->Stopping, 1);

    if (a->FenceWatchdogTimer) {
        ExDeleteTimer(a->FenceWatchdogTimer, TRUE, TRUE, NULL);
        a->FenceWatchdogTimer = NULL;
        InterlockedExchange(&a->FenceWatchdogArmed, 0);
    }

    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&a->DisplayWake, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&a->VsyncWake, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&a->VideoWake, IO_NO_INCREMENT, FALSE);
    if (a->VideoThread) {
        ZwWaitForSingleObject(a->VideoThread, FALSE, NULL);
        ZwClose(a->VideoThread);
        a->VideoThread = NULL;
    }
    if (a->VsyncThread) {
        ZwWaitForSingleObject(a->VsyncThread, FALSE, NULL);
        ZwClose(a->VsyncThread);
        a->VsyncThread = NULL;
    }
    if (a->DisplayThread) {
        ZwWaitForSingleObject(a->DisplayThread, FALSE, NULL);
        ZwClose(a->DisplayThread);
        a->DisplayThread = NULL;
    }
    if (a->Thread) {
        ZwWaitForSingleObject(a->Thread, FALSE, NULL);
        ZwClose(a->Thread);
        a->Thread = NULL;
    }
    QcdxSchedLogResetAll(a);
    if (stopHardware && a->Hardware.Online) {
        PLATFORM_LOCK_GUARD gpuBootGuard = {0};
        (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);
        GpuStop(&a->Hardware);
        PlatformLockRelease(&gpuBootGuard);
    }

    QcdxRetire(a);
    for (ULONG r = 0u; r < GPU_MAX_RINGS; r++) {
        while (a->RingIrq[r].Read != a->RingIrq[r].Write) {
            ULONG slot = a->RingIrq[r].Read % RTL_NUMBER_OF(a->RingIrq[r].Records);
            if (a->RingIrq[r].Records[slot].ExtraFenceCpuVa) {
                QcdxSignalFenceMonotonicMiniport64(a->RingIrq[r].Records[slot].ExtraFenceCpuVa,
                                                   a->RingIrq[r].Records[slot].ExtraFenceValue);
                a->RingIrq[r].Records[slot].ExtraFenceCpuVa = NULL;
            }
            if (a->RingIrq[r].Records[slot].FenceCpuVa) {
                QcdxSignalFenceMonotonicMiniport64(a->RingIrq[r].Records[slot].FenceCpuVa,
                                                   a->RingIrq[r].Records[slot].FenceValue);
                a->RingIrq[r].Records[slot].FenceCpuVa = NULL;
            }
            a->RingIrq[r].Read++;
        }
    }
    PLIST_ENTRY entry;
    while ((entry = ExInterlockedRemoveHeadList(&a->Pending, &a->QueueLock))) {
        QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
        if (job->Dma.Operation == QcdxDmaSignalFence &&
            job->Dma.Destination && (((ULONG_PTR)job->Dma.Destination & 7) == 0)) {
            QcdxSignalFenceMonotonicMiniport64((volatile LONG64 *)job->Dma.Destination,
                                               job->Dma.MonitoredFenceValue);
        }
        if (job->IsHwQueue && job->ProgressFenceCpuVa) {
            QcdxSignalFenceMonotonicMiniport64(job->ProgressFenceCpuVa, job->ProgressFenceId);
            job->ProgressFenceCpuVa = NULL;
        }
        QcdxFinishJob(job, TRUE);
        QcdxRecycleJob(a, job);
    }
    while ((entry = ExInterlockedRemoveHeadList(&a->VideoPending, &a->QueueLock))) {
        QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
        if (job->IsHwQueue && job->ProgressFenceCpuVa) {
            QcdxSignalFenceMonotonicMiniport64(job->ProgressFenceCpuVa, job->ProgressFenceId);
            job->ProgressFenceCpuVa = NULL;
        }
        QcdxFinishJob(job, TRUE);
        QcdxRecycleJob(a, job);
    }
    KeMemoryBarrier();
}

static VOID StopWorker(QCDX_ADAPTER *a) {
    StopWorkerInternal(a, TRUE);
}

static NTSTATUS StartWorker(QCDX_ADAPTER *a) {
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    InterlockedIncrement(&a->KernelMapGen);
    InterlockedExchange(&a->Stopping, 0);
    InterlockedExchange(&a->FenceWatchdogArmed, 0);
    if (!a->FenceWatchdogTimer) {
        a->FenceWatchdogTimer = ExAllocateTimer(QcdxFenceWatchdogCallback, a, EX_TIMER_HIGH_RESOLUTION);
    }
    NTSTATUS status = PsCreateSystemThread(&a->Thread, SYNCHRONIZE, &attributes, NULL, NULL, QcdxWorker, a);
    if (NT_SUCCESS(status) && a->EnableIrisVpu >= 2u) {
        NTSTATUS vst = PsCreateSystemThread(&a->VideoThread, SYNCHRONIZE, &attributes, NULL, NULL, QcdxVideoWorker, a);
        if (!NT_SUCCESS(vst)) {
            a->VideoThread = NULL; /* Graceful fallback to shared QcdxWorker */
        }
    }
    if (NT_SUCCESS(status) && a->DisplayActive) {
        status = PsCreateSystemThread(&a->DisplayThread, SYNCHRONIZE, &attributes, NULL, NULL, QcdxDisplayWorker, a);
        if (NT_SUCCESS(status)) {
            status = PsCreateSystemThread(&a->VsyncThread, SYNCHRONIZE, &attributes, NULL, NULL, QcdxVsyncWorker, a);
        }
        if (!NT_SUCCESS(status)) {
            InterlockedExchange(&a->Stopping, 1);
            KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
            KeSetEvent(&a->DisplayWake, IO_NO_INCREMENT, FALSE);
            KeSetEvent(&a->VsyncWake, IO_NO_INCREMENT, FALSE);
            KeSetEvent(&a->VideoWake, IO_NO_INCREMENT, FALSE);
            if (a->VideoThread) {
                ZwWaitForSingleObject(a->VideoThread, FALSE, NULL);
                ZwClose(a->VideoThread);
                a->VideoThread = NULL;
            }
            if (a->VsyncThread) {
                ZwWaitForSingleObject(a->VsyncThread, FALSE, NULL);
                ZwClose(a->VsyncThread);
                a->VsyncThread = NULL;
            }
            if (a->DisplayThread) {
                ZwWaitForSingleObject(a->DisplayThread, FALSE, NULL);
                ZwClose(a->DisplayThread);
                a->DisplayThread = NULL;
            }
            ZwWaitForSingleObject(a->Thread, FALSE, NULL);
            ZwClose(a->Thread);
            a->Thread = NULL;
        }
    }
    return status;
}

NTSTATUS QcdxStopDeviceInternal(QCDX_ADAPTER *a) {
    if (!a) return STATUS_SUCCESS;
    InterlockedExchange(&QcdxWow64RegRedirectActive, 0);
    StopWorker(a);
    QcdxIrisShutdown(a);
    GpuStop(&a->Hardware);
    QcdxDisplayStop(a);
    QcdxMemoryStop(a);
    GpuUnbind(&a->Hardware);
    a->GpuRegisters.QuadPart = 0;
    return STATUS_SUCCESS;
}

static NTSTATUS StopDevice(PVOID context) {
    return QcdxStopDeviceInternal((QCDX_ADAPTER *)context);
}

static NTSTATUS StartDevice(PVOID context, PDXGK_START_INFO start, PDXGKRNL_INTERFACE dxgk,
                            PULONG sources, PULONG children) {
    UNREFERENCED_PARAMETER(start);
    QCDX_ADAPTER *a = context;
    a->Dxgk = *dxgk;
    *sources = 0;
    *children = 0;
    InterlockedExchange(&a->Failed, 0);

    DadaRenderRecord(DadaRenderStartDevice, STATUS_PENDING);

    DXGK_DEVICE_INFO info = {0};
    NTSTATUS status = dxgk->DxgkCbGetDeviceInformation(dxgk->DeviceHandle, &info);
    DadaRenderRecord(DadaRenderDeviceInfo, status);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (!info.TranslatedResourceList) {
        DadaRenderRecord(DadaRenderResources, STATUS_DEVICE_CONFIGURATION_ERROR);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    PHYSICAL_ADDRESS registers = {0};
    ULONG length = 0;
    PHYSICAL_ADDRESS gopBase = {0};
    ULONG gopLength = 0;
    for (ULONG list = 0; list < info.TranslatedResourceList->Count; list++) {
        PCM_PARTIAL_RESOURCE_LIST resources = &info.TranslatedResourceList->List[list].PartialResourceList;
        for (ULONG i = 0; i < resources->Count; i++) {
            PCM_PARTIAL_RESOURCE_DESCRIPTOR r = resources->PartialDescriptors + i;
            if (r->Type == CmResourceTypeMemory && r->u.Memory.Start.QuadPart == 0x03D00000) {
                registers = r->u.Memory.Start;
                length = r->u.Memory.Length;
            } else if (r->Type == CmResourceTypeMemory &&
                       r->u.Memory.Start.QuadPart == 0xFC800000 &&
                       r->u.Memory.Length >= 0x01000000) {
                gopBase = r->u.Memory.Start;
                gopLength = r->u.Memory.Length;
                a->GopResourceLength = gopLength;
            }
        }
    }

    if (a->EnableUnifiedDisplay) {
        NTSTATUS dispStatus = QcdxDisplayStart(a, gopBase, gopLength);
        if (!NT_SUCCESS(dispStatus)) return dispStatus;
        if (a->DisplayActive) {
            a->NumVidPnSources = a->EnableVirtualDisplay ? 2u : 1u;
            a->NumChildren = a->EnableVirtualDisplay ? 2u : 1u;
            a->VirtDisplay.Connected = FALSE;
            a->VirtDisplay.Active = FALSE;
            a->VirtDisplay.Visible = FALSE;
            a->VirtDisplay.Width = 1920u;
            a->VirtDisplay.Height = 1080u;
            a->VirtDisplay.RefreshRate = 120u;
            *sources = a->NumVidPnSources;
            *children = a->NumChildren;
        }
    }

    status = (registers.QuadPart == 0x03D00000 && length == GPU_WINDOW)
             ? STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
    DadaRenderRecord(DadaRenderResources, status);
    if (!NT_SUCCESS(status)) {
        QcdxDisplayStop(a);
        return status;
    }

    status = DadaRenderAuthenticate();
    if (!NT_SUCCESS(status)) {
        QcdxDisplayStop(a);
        return status;
    }

    DadaRenderRecord(DadaRenderBind, STATUS_PENDING);
    a->GpuRegisters = registers;
    a->GpuRegisterSize = length;

    PLATFORM_LOCK_GUARD gpuBootGuard = {0};
    (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);

    status = GpuBind(&a->Hardware, registers, length);
    if (NT_SUCCESS(status)) status = GpuStart(&a->Hardware);
    if (NT_SUCCESS(status)) ExReInitializeRundownProtection(&a->IrisVpuRundown);

    if (NT_SUCCESS(status)) DadaRenderRecord(DadaRenderMemory, STATUS_PENDING);
    if (NT_SUCCESS(status)) status = QcdxMemoryStart(a);
    if (NT_SUCCESS(status) && a->DisplayActive && a->EnableDpuDirectScanout) {
        (VOID)QcdxDpuInitialize(a);
    }
    if (NT_SUCCESS(status)) {
        ULONG directSubmit = 1u;
        (VOID)QcdxReadServiceDwordParam(L"EnableDirectSubmit", &directSubmit);
        a->EnableDirectSubmit = (directSubmit != 0u);

        ULONG enableHwSched = 1u;
        (VOID)QcdxReadServiceDwordParam(L"EnableWddm32HwSched", &enableHwSched);
        a->EnableWddm32HwSched = (enableHwSched != 0u);
        a->HwSchedActive = FALSE;

        if (dxgk->Size >= FIELD_OFFSET(DXGKRNL_INTERFACE, DxgkCbQueryFeatureSupport) + sizeof(PVOID) &&
            dxgk->DxgkCbQueryFeatureSupport) {
            NTSTATUS hwschSt = STATUS_NOT_SUPPORTED;
            NTSTATUS nfenceSt = STATUS_NOT_SUPPORTED;
            BOOLEAN usedFeatureSvc = FALSE;

            if (a->EnableNativeGpuFence && dxgk->DxgkCbQueryServices) {
                DXGK_FEATURE_INTERFACE featIface = {0};
                featIface.Size = sizeof(featIface);
                featIface.Version = DXGK_FEATURE_INTERFACE_VERSION_1;
                NTSTATUS svcSt = dxgk->DxgkCbQueryServices(dxgk->DeviceHandle, DxgkServicesFeature,
                                                           (PINTERFACE)&featIface);
                if (NT_SUCCESS(svcSt) && featIface.IsFeatureEnabled) {
                    usedFeatureSvc = TRUE;
                    DXGKARGCB_ISFEATUREENABLED2 hwFe = {0};
                    hwFe.FeatureId = DXGK_FEATURE_HWSCH;
                    hwschSt = featIface.IsFeatureEnabled(dxgk->DeviceHandle, &hwFe);
                    a->HwSchedActive = (a->EnableWddm32HwSched && NT_SUCCESS(hwschSt) && hwFe.Result.Enabled)
                                       ? TRUE : FALSE;

                    DXGKARGCB_ISFEATUREENABLED2 nfFe = {0};
                    nfFe.FeatureId = DXGK_FEATURE_NATIVE_FENCE;
                    nfenceSt = featIface.IsFeatureEnabled(dxgk->DeviceHandle, &nfFe);
                    a->NativeGpuFenceActive = (a->EnableNativeGpuFence && NT_SUCCESS(nfenceSt) && nfFe.Result.Enabled)
                                              ? TRUE : FALSE;
                }
                if (NT_SUCCESS(svcSt) && featIface.InterfaceDereference) {
                    featIface.InterfaceDereference(featIface.Context);
                }
            }

            if (!usedFeatureSvc) {
                DXGKARGCB_QUERYFEATURESUPPORT hwsch = {0};
                hwsch.DeviceHandle = dxgk->DeviceHandle;
                hwsch.FeatureId = DXGK_FEATURE_HWSCH;
                hwsch.DriverSupportState = a->EnableWddm32HwSched
                                           ? DXGK_FEATURE_SUPPORT_STABLE
                                           : DXGK_FEATURE_SUPPORT_ALWAYS_OFF;
                hwschSt = dxgk->DxgkCbQueryFeatureSupport(&hwsch);
                a->HwSchedActive = (a->EnableWddm32HwSched && NT_SUCCESS(hwschSt) && hwsch.Enabled) ? TRUE : FALSE;

                DXGKARGCB_QUERYFEATURESUPPORT nfence = {0};
                nfence.DeviceHandle = dxgk->DeviceHandle;
                nfence.FeatureId = DXGK_FEATURE_NATIVE_FENCE;
                nfence.DriverSupportState = a->EnableNativeGpuFence
                                            ? DXGK_FEATURE_SUPPORT_STABLE
                                            : DXGK_FEATURE_SUPPORT_ALWAYS_OFF;
                nfenceSt = dxgk->DxgkCbQueryFeatureSupport(&nfence);
                a->NativeGpuFenceActive = (a->EnableNativeGpuFence && NT_SUCCESS(nfenceSt) && nfence.Enabled)
                                          ? TRUE : FALSE;
            }

            QcdxTraceRecord(a, QCT_TRACE_START_DEVICE, 0xFEAu,
                            (a->HwSchedActive ? 1u : 0u) |
                            (a->NativeGpuFenceActive ? 2u : 0u) |
                            (a->EnableDirectSubmit ? 4u : 0u) |
                            (a->EnableWddm32HwSched ? 8u : 0u) |
                            (a->EnableMultiNode ? 16u : 0u),
                            (uint32_t)hwschSt, nfenceSt);
        }

        QcdxEnsureUmdRegistryDefaults(a, QcdxDpuUbwcActive(a));
        if (a->ChipIdOverride == QCT_CHIP_ID_ADRENO_830) {
            QcdxRegisterWow64RegRedirect();
            InterlockedExchange(&QcdxWow64RegRedirectActive, 1);
        } else {
            InterlockedExchange(&QcdxWow64RegRedirectActive, 0);
        }
    }

    if (NT_SUCCESS(status)) DadaRenderRecord(DadaRenderWorker, STATUS_PENDING);
    if (NT_SUCCESS(status)) status = StartWorker(a);

    PlatformLockRelease(&gpuBootGuard);

    DadaRenderRecord(DadaRenderReady, status);
    QcdxTraceRecord(a, QCT_TRACE_START_DEVICE,
                    a->ChipRevIdOverride ? a->ChipRevIdOverride : QCT_REVID_ADRENO_830_R1,
                    (uint32_t)a->Hardware.Online, a->Hardware.PerfCount, status);
    if (!NT_SUCCESS(status)) StopDevice(a);
    return status;
}

static NTSTATUS RemoveDevice(PVOID context) {
    QCDX_ADAPTER *a = context;
    KeRemoveQueueDpc(&a->WakeDpc);
    KeRemoveQueueDpc(&a->DisplayWakeDpc);
    KeRemoveQueueDpc(&a->VsyncWakeDpc);
    KeFlushQueuedDpcs();
    ExFreePoolWithTag(a, QCDX_TAG);
    return STATUS_SUCCESS;
}

static BOOLEAN InterruptRoutine(PVOID context, ULONG message) {
    UNREFERENCED_PARAMETER(message);
    QCDX_ADAPTER *a = context;
    BOOLEAN handled = FALSE;

    InterlockedIncrement(&a->Hardware.IsrEntryCount);
    a->Hardware.LastRbbmInt = 0u;
    a->Hardware.LastPreFsr = 0u;
    a->Hardware.LastPreFarLo = 0u;
    a->Hardware.LastPreFarHi = 0u;

    for (ULONG i = 0; i < 4 + RTL_NUMBER_OF(a->Hardware.Vm); i++) {
        if (GpuInterrupt(&a->Hardware, i)) handled = TRUE;
    }
    ULONG preFsr = a->Hardware.LastPreFsr;
    ULONG preFarLo = a->Hardware.LastPreFarLo;
    ULONG preFarHi = a->Hardware.LastPreFarHi;
    ULONG preRbbm = a->Hardware.LastRbbmInt;
    if (handled && a->Hardware.Fault && !InterlockedCompareExchange(&a->Failed, (LONG)a->Hardware.Fault, 0)) {
        InterlockedIncrement(&a->TraceFaultCount);
        a->LastFaultFsr = preFsr;
        a->LastFaultRbbm = preRbbm;
        a->LastFaultFar = ((ULONGLONG)preFarHi << 32) | preFarLo;
        QcdxTraceRecord(a, QCT_TRACE_GPU_FAULT,
                        preFsr ? preFsr : preRbbm, preFarLo, preFarHi, (NTSTATUS)a->Hardware.Fault);
        KeMemoryBarrier();
        ULONG curR = (a->Hardware.CurRing < GPU_MAX_RINGS) ? a->Hardware.CurRing : 0u;
        for (ULONG pass = 0u; pass < GPU_MAX_RINGS; pass++) {
            ULONG r = (curR + pass) % GPU_MAX_RINGS;
            if (a->RingIrq[r].Read != a->RingIrq[r].Write) {
                ULONG slot = a->RingIrq[r].Read % RTL_NUMBER_OF(a->RingIrq[r].Records);
                if (a->RingIrq[r].Records[slot].IsHwQueue) {
                    a->FaultHwQueue = a->RingIrq[r].Records[slot].HwQueue
                                      ? a->RingIrq[r].Records[slot].HwQueue->DxgkHandle : NULL;
                    a->FaultHwNode = a->RingIrq[r].Records[slot].Node;
                    InterlockedExchange64(&a->FaultHwFence, (LONG64)a->RingIrq[r].Records[slot].FenceValue);
                } else {
                    InterlockedExchange64(&a->FaultFence,
                                          ((LONG64)a->RingIrq[r].Records[slot].Node << 32) |
                                          a->RingIrq[r].Records[slot].Fence);
                }
                break;
            }
        }
    }
    if (handled) {
        QcdxInterruptComplete(a);
        a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    } else {
        if (!a->Hardware.IfpcActive && a->Hardware.Online && a->Hardware.NrRings > 1u &&
            InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0) == GPU_PREEMPT_TRIGGERED) {
            GpuPreemptHandleRbbmIntDirql(&a->Hardware, A8XX_RBBM_INT_0_CP_SW);
        }
        if (QcdxHasReadyRingIrq(a)) {
            QcdxInterruptComplete(a);
            if (!a->Hardware.IfpcActive && a->Hardware.Online && a->Hardware.NrRings > 1u) {
                GpuPreemptHandleRbbmIntDirql(&a->Hardware, A8XX_RBBM_INT_0_CP_CACHE_FLUSH_TS);
            }
            handled = TRUE;
        }
    }
    return handled;
}

static VOID DpcRoutine(PVOID context) {
    QCDX_ADAPTER *a = context;
    BOOLEAN schedPending = (InterlockedExchange(&a->SchedulerDpcPending, 0) != 0);
    BOOLEAN nfPending = (InterlockedExchange(&a->NativeFenceDpcPending, 0) != 0);
    if (schedPending || nfPending) {
        a->Dxgk.DxgkCbNotifyDpc(a->Dxgk.DeviceHandle);
    }
    GpuDpc(&a->Hardware);
    BOOLEAN needWake = QcdxRetireFastDpc(a);
    if (!needWake && a->Hardware.Online && a->Hardware.NrRings > 1u &&
        (InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0) == GPU_PREEMPT_TRIGGERED ||
         InterlockedCompareExchange(&a->Hardware.RingSwitchPending, 0, 0) != 0)) {
        needWake = TRUE;
    }
    if (!needWake && a->Hardware.Online &&
        (KeQueryInterruptTime() - a->Hardware.PerfLast >= 200000ULL)) {
        needWake = TRUE;
    }
    if (needWake) {
        KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    }
    if (nfPending) {
        QcdxNativeFenceDpcNotify(a);
    }
}

static NTSTATUS DispatchIoRequest(PVOID context, ULONG source, PVIDEO_REQUEST_PACKET packet) {
    UNREFERENCED_PARAMETER(context);
    UNREFERENCED_PARAMETER(source);
    if (packet && packet->StatusBlock) packet->StatusBlock->Status = 1;
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS QueryChildRelations(PVOID context, PDXGK_CHILD_DESCRIPTOR descriptors, ULONG bytes) {
    return QcdxDisplayChildRelations((QCDX_ADAPTER *)context, descriptors, bytes);
}

static NTSTATUS QueryChildStatus(PVOID context, PDXGK_CHILD_STATUS status, BOOLEAN nonDestructive) {
    UNREFERENCED_PARAMETER(nonDestructive);
    return QcdxDisplayChildStatus((QCDX_ADAPTER *)context, status);
}

static NTSTATUS QueryDeviceDescriptor(PVOID context, ULONG child, PDXGK_DEVICE_DESCRIPTOR descriptor) {
    return QcdxDisplayDeviceDescriptor((QCDX_ADAPTER *)context, child, descriptor);
}

static NTSTATUS ResetToFence(QCDX_ADAPTER *a, ULONG aborted[QCDX_MAX_NODES], BOOLEAN allowIdleSkip) {
    ULONG boundary[QCDX_MAX_NODES] = {0};
    LONG prevFailed = InterlockedCompareExchange(&a->Failed, 0, 0);
    ULONG prevHwFault = a->Hardware.Fault;
    LONG prevSlumbered = InterlockedCompareExchange(&a->GmuSlumbered, 0, 0);
    LONG prevPreempt = InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0);
    QcdxFreezeFences(a, boundary);
    /* Stop workers WITHOUT tearing down GPU hardware first so allowIdleSkip can inspect live
     * hardware ring state cleanly and so hardware stop/start is serialized under GpuMpssBootLock. */
    StopWorkerInternal(a, FALSE);
    InterlockedExchange64(&a->FaultFence, 0);
    InterlockedExchange64(&a->FaultHwFence, 0);
    a->FaultHwQueue = NULL;

    BOOLEAN ringsIdle = (a->Hardware.Memory.Cpu != NULL) ? GpuAllRingsIdle(&a->Hardware) : FALSE;
    ULONG triggerMask = (allowIdleSkip ? 0x01u : 0u) |
                        (prevFailed != 0 ? 0x02u : 0u) |
                        (prevHwFault != 0 ? 0x04u : 0u) |
                        (!a->Hardware.Online ? 0x08u : 0u) |
                        (prevSlumbered != 0 ? 0x10u : 0u) |
                        (prevPreempt != GPU_PREEMPT_NONE ? 0x20u : 0u) |
                        (!ringsIdle ? 0x40u : 0u) |
                        ((a->LastResetKindNode & 0xFFFF0000u));

    BOOLEAN gpuHealthyIdle = FALSE;
    if (allowIdleSkip && prevFailed == 0 && prevHwFault == 0 &&
        a->Hardware.Online && a->Hardware.Powered &&
        a->Hardware.Stage >= 6 && a->Hardware.Memory.Cpu &&
        prevSlumbered == 0 &&
        prevPreempt == GPU_PREEMPT_NONE &&
        ringsIdle) {
        gpuHealthyIdle = TRUE;
    }

    NTSTATUS status = STATUS_SUCCESS;
    if (!gpuHealthyIdle) {
        PLATFORM_LOCK_GUARD gpuBootGuard = {0};
        (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);

        /* During a TDR/hang recovery where no hardware fault ISR fired (Fault == 0), force the
         * hard-stop path (halt CP + halt GBIF + GX GDSC force_off, skip HFI PREPARE_SLUMBER). */
        if (a->Hardware.Online && a->Hardware.Fault == 0 &&
            (allowIdleSkip || prevFailed != 0 || !ringsIdle)) {
            a->Hardware.Fault = (ULONG)STATUS_IO_TIMEOUT;
        }
        GpuStop(&a->Hardware);
        status = STATUS_UNSUCCESSFUL;
        for (ULONG attempt = 0; attempt < 3u; attempt++) {
            a->Hardware.ResetRetryAttempt = attempt;
            status = GpuStart(&a->Hardware);
            if (NT_SUCCESS(status) ||
                (status != STATUS_INSUFFICIENT_RESOURCES &&
                 status != STATUS_IO_TIMEOUT &&
                 status != STATUS_DEVICE_BUSY)) {
                break;
            }
            LARGE_INTEGER delay;
            delay.QuadPart = -500000LL; /* 50 ms for Mm/GMU/RSC recovery */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
        a->Hardware.ResetRetryAttempt = 0u;
        if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, &a->Memory.Segment, QCDX_SEGMENT_ADDRESS);
        if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, &a->Memory.Commands, QCDX_COMMAND_ADDRESS);
        if (NT_SUCCESS(status)) {
            InterlockedIncrement(&a->KernelMapGen);
            InterlockedExchange(&a->GmuSlumbered, 0);
            if (prevSlumbered != 0) {
                InterlockedExchange(&a->GmuSlumberFaultTripped, 1);
            }
        } else {
            QcdxTraceRecord(a, 0xF1u, 0xBAD00000u | (a->Hardware.Stage & 0xFFu) |
                            ((a->Hardware.StartFailSubStage & 0xFFu) << 8),
                            a->Hardware.StartFailReg0, a->Hardware.StartFailReg1, status);
            if (prevFailed == 0) {
                QcdxWriteServiceDwordParam(L"FirstResetTrigger", triggerMask);
            }
            QcdxWriteServiceDwordParam(L"LastResetFailStage",
                                       (a->Hardware.Stage & 0xFFFFu) | ((a->Hardware.StartFailSubStage & 0xFFFFu) << 16));
            QcdxWriteServiceDwordParam(L"LastResetFailStatus", (ULONG)status);
            QcdxWriteServiceDwordParam(L"LastResetFailReg0", a->Hardware.StartFailReg0);
            QcdxWriteServiceDwordParam(L"LastResetFailReg1", a->Hardware.StartFailReg1);
            QcdxWriteServiceDwordParam(L"LastResetFailReg2", a->Hardware.StartFailReg2);
            QcdxWriteServiceDwordParam(L"LastResetFailRscc", a->Hardware.StartFailRscc);
            QcdxWriteServiceDwordParam(L"LastResetFailDbg0", a->Hardware.StartFailDbg0);
            QcdxWriteServiceDwordParam(L"LastResetFailDbg1", a->Hardware.StartFailDbg1);
            QcdxWriteServiceDwordParam(L"LastResetTrigger", triggerMask);
            QcdxWriteServiceDwordParam(L"LastResetPrevFailed", (ULONG)prevFailed);
            QcdxWriteServiceDwordParam(L"LastResetPrevFault", prevHwFault);
        }
        PlatformLockRelease(&gpuBootGuard);
    }

    if (NT_SUCCESS(status)) {
        ULONG nodes = QcdxActiveNodes(a);
        for (ULONG node = 0; node < nodes; node++) {
            a->Completed[node] = aborted[node] = boundary[node];
        }
        InterlockedExchange(&a->PendingTlbFlush, 1);
        QcdxSchedLogOnReset(a);
    }
    InterlockedExchange(&a->Failed, NT_SUCCESS(status) ? 0 : status);
    InterlockedExchange(&a->PreemptPending, 0);
    if (a->DisplayActive) {
        InterlockedExchange(&a->MpoTraceBudget, 8);
    }
    return status;
}

static NTSTATUS SetPowerState(PVOID context, ULONG uid, DEVICE_POWER_STATE state, POWER_ACTION action) {
    QCDX_ADAPTER *a = context;
    if (a) {
        QcdxTraceRecord(a, 0xFCu, 0x10000000u | (uid & 0xFFFFu), (ULONG)state, (ULONG)action, STATUS_SUCCESS);
    }
    if (action == PowerActionShutdown || action == PowerActionShutdownReset || action == PowerActionShutdownOff) {
        return STATUS_SUCCESS;
    }
    if (state < PowerDeviceD0 || state > PowerDeviceD3) return STATUS_INVALID_PARAMETER;
    if (a && a->DisplayActive && uid == 0) {
        return QcdxDisplaySetPower(a, uid, state == PowerDeviceD0);
    }
    if (a && a->DisplayActive && uid == 1u && a->NumChildren >= 2u) {
        return STATUS_SUCCESS;
    }
    if (uid != DISPLAY_ADAPTER_HW_ID) return STATUS_NOT_SUPPORTED;
    if (a && a->DisplayActive && state != PowerDeviceD0) {
        (VOID)QcdxDisplaySetPower(a, uid, FALSE);
    }
    if (!a->GpuRegisters.QuadPart) {
        if (a && a->DisplayActive && state == PowerDeviceD0) {
            (VOID)QcdxDisplaySetPower(a, uid, TRUE);
        }
        return STATUS_SUCCESS;
    }
    if (state != PowerDeviceD0) {
        if (a->Thread) StopWorkerInternal(a, FALSE);
        {
            ULONG enableSlumber = 0u;
            (VOID)QcdxReadServiceDwordParam(L"EnableGmuSlumber", &enableSlumber);
            if (a->Hardware.Online) {
                if (enableSlumber != 0u) InterlockedExchange(&a->GmuSlumbered, 1);
                PLATFORM_LOCK_GUARD gpuBootGuard = {0};
                (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);
                GpuStop(&a->Hardware);
                PlatformLockRelease(&gpuBootGuard);
                if (enableSlumber != 0u) {
                    InterlockedIncrement(&a->GmuSlumberEnters);
                    QcdxTraceRecord(a, 0xFCu, 0x20000001u, (ULONG)a->GmuSlumberEnters, 0u, STATUS_SUCCESS);
                }
            }
        }
        return STATUS_SUCCESS;
    }
    NTSTATUS status = STATUS_SUCCESS;
    if (!a->Thread) {
        BOOLEAN wasSlumbered = (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0);
        QcdxRecordResetDiag(a, 4u, 0u);
        ULONG aborted[QCDX_MAX_NODES] = {0};
        status = ResetToFence(a, aborted, FALSE);
        if (NT_SUCCESS(status)) {
            InterlockedExchange(&a->GmuSlumbered, 0);
            if (wasSlumbered) InterlockedIncrement(&a->GmuSlumberExits);
            status = StartWorker(a);
        }
    }
    if (NT_SUCCESS(status) && a && a->DisplayActive) {
        (VOID)QcdxDisplaySetPower(a, uid, TRUE);
    }
    return status;
}

static BOOLEAN ResetDeviceDirql(PVOID context) {
    QCDX_ADAPTER *a = (QCDX_ADAPTER *)context;
    if (a->Hardware.Powered && a->Hardware.Stage >= 6 && GpuGxIsOn(&a->Hardware)) {
        BOOLEAN heldKa = FALSE;
        if (a->Hardware.IfpcActive) {
            Gw(&a->Hardware, REG_A8XX_GMU_PWR_COL_KEEPALIVE, 1u);
            (VOID)Gr(&a->Hardware, REG_A8XX_GMU_PWR_COL_KEEPALIVE);
            heldKa = TRUE;
        }
        if (!heldKa || ((Gr(&a->Hardware, REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u) == 0u && GpuGxIsOn(&a->Hardware))) {
            Gw(&a->Hardware, REG_A8XX_CP_SQE_CNTL, 3);
            a->Hardware.RbbmIntMask = 0u;
            Gw(&a->Hardware, REG_A8XX_RBBM_INT_0_MASK, 0);
        }
        if (heldKa) {
            Gw(&a->Hardware, REG_A8XX_GMU_PWR_COL_KEEPALIVE, 0u);
        }
    }
    return TRUE;
}

static VOID ResetDevice(PVOID context) {
    QCDX_ADAPTER *a = context;
    InterlockedExchange(&a->Failed, STATUS_DEVICE_HARDWARE_ERROR);
    if (!a->Hardware.Powered || a->Hardware.Stage < 6 || !a->Hardware.Registers) return;
    /* Serialize with InterruptRoutine via SyncExec so GMU_PWR_COL_KEEPALIVE (0x1F7E4)
     * is never clobbered concurrently across IRQLs. At > DISPATCH_LEVEL (crashdump),
     * avoid writing 0x1F7E4 and only touch GX if already powered and unfenced. */
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL && a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
        BOOLEAN res = FALSE;
        (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, ResetDeviceDirql, a, 0, &res);
    } else if (GpuGxIsOn(&a->Hardware) && (Gr(&a->Hardware, REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u) == 0u) {
        Gw(&a->Hardware, REG_A8XX_CP_SQE_CNTL, 3);
        a->Hardware.RbbmIntMask = 0u;
        Gw(&a->Hardware, REG_A8XX_RBBM_INT_0_MASK, 0);
    }
}

static VOID UnloadDriver(VOID) {
    GpuFirmwareFreeCache();
    QcdxUnregisterWow64RegRedirect();
    DadaRenderCloseTrace();
}

static VOID QcdxFeatureInterfaceNoop(PVOID ctx) {
    (VOID)ctx;
}

typedef struct {
    DXGK_FEATURE_ID FeatureId;
    UINT32 InFlags;
    UINT16 MinSupportedVersion;
    UINT16 MaxSupportedVersion;
    UINT32 OutFlags; /* bit0=SupportedByDriver, bit1=SupportedOnCurrentConfig, bit2=Experimental */
} QCDX_QUERYFEATURESUPPORT2_ARG;

typedef NTSTATUS (APIENTRY *PFN_QCDX_QUERYFEATURESUPPORT2)(IN_CONST_HANDLE hAdapter,
                                                           QCDX_QUERYFEATURESUPPORT2_ARG *pArgs);

typedef struct {
    USHORT Size;
    USHORT Version;
    PVOID Context;
    PINTERFACE_REFERENCE InterfaceReference;
    PINTERFACE_DEREFERENCE InterfaceDereference;
    PDXGKDDI_QUERYFEATURESUPPORT QueryFeatureSupport;
    PDXGKDDI_QUERYFEATUREINTERFACE QueryFeatureInterface;
    PFN_QCDX_QUERYFEATURESUPPORT2 QueryFeatureSupport2;
} QCDX_DXGKDDI_FEATURE_INTERFACE_2;

static VOID QcdxFillFeatureSupportCommon(const QCDX_ADAPTER *a, DXGK_FEATURE_ID featureId,
                                         UINT16 *minVer, UINT16 *maxVer,
                                         BOOLEAN *supportedByDriver, BOOLEAN *supportedOnCfg) {
    *minVer = 0u;
    *maxVer = 0u;
    *supportedByDriver = FALSE;
    *supportedOnCfg = FALSE;
    if (featureId == DXGK_FEATURE_HWSCH) {
        /* Official qcdxkm8480.sys (0x1402d57e0): Feature[0] min=1, max=1 */
        *minVer = 1u;
        *maxVer = 1u;
        *supportedByDriver = a->EnableWddm32HwSched ? TRUE : FALSE;
        *supportedOnCfg = a->EnableWddm32HwSched ? TRUE : FALSE;
    } else if (featureId == DXGK_FEATURE_NATIVE_FENCE) {
        /* Official qcdxkm8480.sys (0x14072fa18): Feature[37] drv=1, cfg=1; accept v0..v1 */
        *minVer = 0u;
        *maxVer = 1u;
        *supportedByDriver = a->EnableNativeGpuFence ? TRUE : FALSE;
        *supportedOnCfg = a->EnableNativeGpuFence ? TRUE : FALSE;
    }
}

static NTSTATUS APIENTRY QcdxQueryFeatureSupport(IN_CONST_HANDLE hAdapter,
                                                 INOUT_PDXGKARG_QUERYFEATURESUPPORT pArgs) {
    QCDX_ADAPTER *a = hAdapter;
    if (!a || !pArgs) return STATUS_INVALID_PARAMETER;

    UINT16 minVer = 0u, maxVer = 0u;
    BOOLEAN drv = FALSE, cfg = FALSE;
    QcdxFillFeatureSupportCommon(a, pArgs->FeatureId, &minVer, &maxVer, &drv, &cfg);
    pArgs->MinSupportedVersion = minVer;
    pArgs->MaxSupportedVersion = maxVer;
    pArgs->SupportedByDriver = drv;
    pArgs->SupportedOnCurrentConfig = cfg;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY QcdxQueryFeatureSupport2(IN_CONST_HANDLE hAdapter,
                                                  QCDX_QUERYFEATURESUPPORT2_ARG *pArgs) {
    QCDX_ADAPTER *a = hAdapter;
    if (!a || !pArgs) return STATUS_INVALID_PARAMETER;

    UINT16 minVer = 0u, maxVer = 0u;
    BOOLEAN drv = FALSE, cfg = FALSE;
    QcdxFillFeatureSupportCommon(a, pArgs->FeatureId, &minVer, &maxVer, &drv, &cfg);
    pArgs->MinSupportedVersion = minVer;
    pArgs->MaxSupportedVersion = maxVer;
    pArgs->OutFlags = (pArgs->OutFlags & ~7u) | (drv ? 1u : 0u) | (cfg ? 2u : 0u);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY QcdxQueryFeatureInterface(IN_CONST_HANDLE hAdapter,
                                                   INOUT_PDXGKARG_QUERYFEATUREINTERFACE pArgs) {
    (VOID)hAdapter;
    (VOID)pArgs;
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS QueryInterface(PVOID context, PQUERY_INTERFACE query) {
    QCDX_ADAPTER *a = context;
    /* {94BB3993-C6C3-4DA7-8949-A1138232E759} GUID_WDDM_INTERFACE_FEATURE */
    static const GUID kDxgkFeatureInterfaceGuid =
        {0x94bb3993u, 0xc6c3u, 0x4da7u, {0x89u, 0x49u, 0xa1u, 0x13u, 0x82u, 0x32u, 0xe7u, 0x59u}};
    if (query && query->InterfaceType &&
        RtlEqualMemory(query->InterfaceType, &kDxgkFeatureInterfaceGuid, sizeof(kDxgkFeatureInterfaceGuid))) {
        if (!a || !a->EnableNativeGpuFence) {
            return STATUS_NOT_SUPPORTED;
        }
        if (!query->Interface) {
            return STATUS_INVALID_PARAMETER;
        }
        if (query->Version == 2u) {
            if (query->Size < sizeof(QCDX_DXGKDDI_FEATURE_INTERFACE_2)) {
                return STATUS_BUFFER_TOO_SMALL;
            }
            QCDX_DXGKDDI_FEATURE_INTERFACE_2 *fi2 = (QCDX_DXGKDDI_FEATURE_INTERFACE_2 *)query->Interface;
            RtlZeroMemory(fi2, sizeof(*fi2));
            fi2->Size = sizeof(*fi2);
            fi2->Version = 2u;
            fi2->Context = a;
            fi2->InterfaceReference = QcdxFeatureInterfaceNoop;
            fi2->InterfaceDereference = QcdxFeatureInterfaceNoop;
            fi2->QueryFeatureSupport = QcdxQueryFeatureSupport;
            fi2->QueryFeatureInterface = QcdxQueryFeatureInterface;
            fi2->QueryFeatureSupport2 = QcdxQueryFeatureSupport2;
            return STATUS_SUCCESS;
        }
        if (query->Version == DXGK_FEATURE_INTERFACE_VERSION_1) {
            if (query->Size < sizeof(DXGKDDI_FEATURE_INTERFACE)) {
                return STATUS_BUFFER_TOO_SMALL;
            }
            DXGKDDI_FEATURE_INTERFACE *fi = (DXGKDDI_FEATURE_INTERFACE *)query->Interface;
            RtlZeroMemory(fi, sizeof(*fi));
            fi->Size = sizeof(DXGKDDI_FEATURE_INTERFACE);
            fi->Version = DXGK_FEATURE_INTERFACE_VERSION_1;
            fi->Context = a;
            fi->InterfaceReference = QcdxFeatureInterfaceNoop;
            fi->InterfaceDereference = QcdxFeatureInterfaceNoop;
            fi->QueryFeatureSupport = QcdxQueryFeatureSupport;
            fi->QueryFeatureInterface = QcdxQueryFeatureInterface;
            return STATUS_SUCCESS;
        }
        return STATUS_NOT_SUPPORTED;
    }
    return QcdxBrightnessInterface(context, query);
}

typedef struct {
    CHAR Magic[8];              /* "QCDXDBG5" */
    ULONG Reason;
    ULONG Failed;
    ULONG LastUserFaultStatus;
    ULONG LastFaultFsr;
    ULONG LastFaultRbbm;
    ULONG TraceSeq;
    ULONGLONG LastFaultFar;
    ULONG TraceSubmitCount;
    ULONG TraceFaultCount;
    ULONG ScanoutSegment;
    ULONG ScanoutPitch;
    ULONG Completed[QCDX_MAX_NODES];
    ULONG LastSubmitted[QCDX_MAX_NODES];
    ULONG HwSubmitted;
    ULONG HwFenceBr;
    ULONG HwFenceBv;
    ULONG RbRptrMem;
    ULONG RbRptrBvMem;
    ULONG RbWptr;
    ULONG RbRptrReg;
    ULONG RbbmIntNow;
    ULONG SmmuFsrNow;
    ULONG IrqRead;
    ULONG IrqWrite;
    ULONG WorkerFlags;          /* bit0=WorkerBusy, bit1=PreemptPending, bit2=PendingEmpty, bit3=InflightEmpty, bit4=Online */
    ULONG RbbmStatus[6];        /* 0x0012..0x0017 */
    ULONG RbbmBrStatus;         /* 0x001A */
    ULONG RbbmBvStatus;         /* 0x001C */
    ULONG RbbmMiscStatus;       /* 0x001E */
    ULONG ActiveKgslRegFix;     /* KgslRegFix reg value */
    ULONG CpIntGlobal;          /* 0x08B5 CP_INTERRUPT_STATUS_GLOBAL */
    ULONG RbCtxSwitchGmem;      /* pipe1 0x8E50 */
    struct {
        ULONG HwFault;          /* 0x08B3 CP_HW_FAULT_STATUS_PIPE */
        ULONG IntPipe;          /* 0x08B7 CP_INTERRUPT_STATUS_PIPE */
        ULONG PipeStatus;       /* 0x08B9 CP_PIPE_STATUS_PIPE */
        ULONG SqeStatus;        /* 0x08BB CP_SQE_STATUS_PIPE */
        ULONG ChickenDbg;       /* 0x08B2 CP_CHICKEN_DBG_PIPE */
        ULONG RoqAvailIb1;      /* 0x0919 CP_ROQ_AVAIL_IB1 */
        ULONG RoqAvailIb2;      /* 0x091A CP_ROQ_AVAIL_IB2 */
        ULONG Ib1Lo;            /* 0x0900 */
        ULONG Ib1Hi;            /* 0x0901 */
        ULONG Ib1Rem;           /* 0x0902 */
        ULONG Ib2Lo;            /* 0x0904 */
        ULONG Ib2Hi;            /* 0x0905 */
        ULONG Ib2Rem;           /* 0x0906 */
        ULONG Ib3Lo;            /* 0x0908 */
        ULONG Ib3Hi;            /* 0x0909 */
        ULONG Ib3Rem;           /* 0x090A */
        ULONG SqeStat[36];      /* 0x08F0/0x08F1 [0..35] (PC + regs) */
    } PipeDbg[3];               /* [0]=pipe1(BR), [1]=pipe2(BV), [2]=pipe6(DDE_BR) */
    ULONGLONG LastIbVa;
    ULONGLONG LastIbRoot;
    ULONG LastIbWords;
    ULONG LastIbCount;
    ULONG LastIbDwords[256];
    ULONGLONG LastIb2Va;
    ULONG LastIb2Words;
    ULONG LastIb2Copied;
    ULONG LastIb2Dwords[320];
    ULONG EntryCount;
    ULONG Reserved;
} QCDX_TDR_DBG_HEADER;

static NTSTATUS QcdxPopulateDbgInfo(QCDX_ADAPTER *a, UINT reason, PVOID buffer, SIZE_T bufferSize) {
    const SIZE_T minHdr = FIELD_OFFSET(QCDX_TDR_DBG_HEADER, LastIbDwords);
    if (!a || !buffer) {
        return STATUS_INVALID_PARAMETER;
    }
    if (bufferSize < minHdr) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    RtlZeroMemory(buffer, bufferSize);
    QCDX_TDR_DBG_HEADER *hdr = (QCDX_TDR_DBG_HEADER *)buffer;
    RtlCopyMemory(hdr->Magic, "QCDXDBG6", 8);
    hdr->Reason = reason;
    hdr->Failed = (ULONG)a->Failed;
    hdr->LastUserFaultStatus = (ULONG)a->LastUserFaultStatus;
    hdr->LastFaultFsr = a->LastFaultFsr;
    hdr->LastFaultRbbm = a->LastFaultRbbm;
    hdr->TraceSeq = (ULONG)a->TraceSeq;
    hdr->LastFaultFar = a->LastFaultFar;
    hdr->TraceSubmitCount = (ULONG)a->TraceSubmitCount;
    hdr->TraceFaultCount = (ULONG)a->TraceFaultCount;
    hdr->ScanoutSegment = a->ScanoutSegment;
    hdr->ScanoutPitch = a->ScanoutPitch;
    for (ULONG n = 0; n < QcdxActiveNodes(a); n++) {
        hdr->Completed[n] = a->Completed[n];
        hdr->LastSubmitted[n] = a->LastSubmitted[n];
    }
    hdr->HwSubmitted = (ULONG)a->Hardware.Submitted;
    if (a->Hardware.Memory.Cpu) {
        hdr->HwFenceBr = *(volatile ULONG *)a->Hardware.Memory.Cpu;
        hdr->HwFenceBv = *(volatile ULONG *)(a->Hardware.Memory.Cpu + 8);
        hdr->RbRptrMem = *(volatile ULONG *)(a->Hardware.Memory.Cpu + 64);
        hdr->RbRptrBvMem = *(volatile ULONG *)(a->Hardware.Memory.Cpu + 68);
    }
    hdr->RbWptr = (ULONG)(a->Hardware.WriteIndex & 8191u);
    hdr->ActiveKgslRegFix = a->Hardware.KgslRegFix;
    if (a->Hardware.Powered && a->Hardware.Registers) {
        if (a->Hardware.Stage >= 6) {
            /* Never touch DIRQL's private GMU_PWR_COL_KEEPALIVE (0x1F7E4) from PASSIVE/DISPATCH.
             * At PASSIVE_LEVEL, take PowerLock + refcounted GPU_OOB_GPU_SET so GX stays powered
             * throughout the 60+ register debug dump; at elevated IRQL (bugcheck), skip GX reads
             * when IFPC is active to avoid any AHB fence / keepalive race. */
            BOOLEAN lockedPower = FALSE;
            BOOLEAN heldOob = FALSE;
            BOOLEAN canReadGx = FALSE;
            if (!a->Hardware.IfpcActive) {
                canReadGx = GpuGxIsOn(&a->Hardware) &&
                            ((Gr(&a->Hardware, REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u) == 0u);
            } else if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                KeWaitForSingleObject(&a->Hardware.PowerLock, Executive, KernelMode, FALSE, NULL);
                lockedPower = TRUE;
                if (NT_SUCCESS(GpuOobSet(&a->Hardware, GPU_OOB_GPU_SET))) {
                    heldOob = TRUE;
                    (VOID)GpuWaitActiveTransitionEx(&a->Hardware, 10000u);
                    for (ULONG fw = 0u; fw < 100u && (Gr(&a->Hardware, REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u) != 0u; fw++) {
                        KeStallExecutionProcessor(5);
                    }
                    canReadGx = ((Gr(&a->Hardware, REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u) == 0u) &&
                                GpuGxIsOn(&a->Hardware);
                }
            }
            if (canReadGx) {
                Gw(&a->Hardware, REG_A8XX_CP_APERTURE_CNTL_HOST, 0);
                (VOID)Gr(&a->Hardware, REG_A8XX_CP_APERTURE_CNTL_HOST);
                hdr->RbRptrReg = Gr(&a->Hardware, REG_A6XX_CP_RB_RPTR);
                hdr->RbbmIntNow = Gr(&a->Hardware, REG_A8XX_RBBM_INT_0_STATUS);
                for (ULONG i = 0; i < 6; i++) {
                    hdr->RbbmStatus[i] = Gr(&a->Hardware, 0x12u + i);
                }
                hdr->RbbmBrStatus = Gr(&a->Hardware, 0x1Au);
                hdr->RbbmBvStatus = Gr(&a->Hardware, 0x1Cu);
                hdr->RbbmMiscStatus = Gr(&a->Hardware, 0x1Eu);
                hdr->CpIntGlobal = Gr(&a->Hardware, 0x8B5u);
                static const ULONG dbgPipes[3] = { 1u, 2u, 6u };
                for (ULONG idx = 0; idx < 3; idx++) {
                    ULONG pipe = dbgPipes[idx];
                    Gw(&a->Hardware, REG_A8XX_CP_APERTURE_CNTL_HOST, pipe << 12);
                    (VOID)Gr(&a->Hardware, REG_A8XX_CP_APERTURE_CNTL_HOST);
                    if (pipe == 1u) {
                        hdr->RbCtxSwitchGmem = Gr(&a->Hardware, 0x8E50u);
                    }
                    hdr->PipeDbg[idx].HwFault = Gr(&a->Hardware, 0x8B3u);
                    hdr->PipeDbg[idx].IntPipe = Gr(&a->Hardware, 0x8B7u);
                    hdr->PipeDbg[idx].PipeStatus = Gr(&a->Hardware, 0x8B9u);
                    hdr->PipeDbg[idx].SqeStatus = Gr(&a->Hardware, 0x8BBu);
                    hdr->PipeDbg[idx].ChickenDbg = Gr(&a->Hardware, 0x8B2u);
                    hdr->PipeDbg[idx].RoqAvailIb1 = Gr(&a->Hardware, 0x919u);
                    hdr->PipeDbg[idx].RoqAvailIb2 = Gr(&a->Hardware, 0x91Au);
                    hdr->PipeDbg[idx].Ib1Lo = Gr(&a->Hardware, 0x900u);
                    hdr->PipeDbg[idx].Ib1Hi = Gr(&a->Hardware, 0x901u);
                    hdr->PipeDbg[idx].Ib1Rem = Gr(&a->Hardware, 0x902u);
                    hdr->PipeDbg[idx].Ib2Lo = Gr(&a->Hardware, 0x904u);
                    hdr->PipeDbg[idx].Ib2Hi = Gr(&a->Hardware, 0x905u);
                    hdr->PipeDbg[idx].Ib2Rem = Gr(&a->Hardware, 0x906u);
                    hdr->PipeDbg[idx].Ib3Lo = Gr(&a->Hardware, 0x908u);
                    hdr->PipeDbg[idx].Ib3Hi = Gr(&a->Hardware, 0x909u);
                    hdr->PipeDbg[idx].Ib3Rem = Gr(&a->Hardware, 0x90Au);
                    for (ULONG s = 0; s < 36u; s++) {
                        Gw(&a->Hardware, 0x8F0u, s);
                        hdr->PipeDbg[idx].SqeStat[s] = Gr(&a->Hardware, 0x8F1u);
                    }
                }
                Gw(&a->Hardware, REG_A8XX_CP_APERTURE_CNTL_HOST, 0);
                (VOID)Gr(&a->Hardware, REG_A8XX_CP_APERTURE_CNTL_HOST);
            }
            if (heldOob) {
                GpuOobClear(&a->Hardware, GPU_OOB_GPU_SET);
            }
            if (lockedPower) {
                KeReleaseMutex(&a->Hardware.PowerLock, FALSE);
            }
        }
        if (a->Hardware.Stage >= 3 && a->Hardware.Vm[0].Tables.Mdl) {
            PUCHAR m = a->Hardware.Registers + 0xA0000;
            hdr->SmmuFsrNow = GpuRead(m, a->Hardware.CbBase + 0x58);
        }
    }
    hdr->IrqRead = a->RingIrq[0].Read;
    hdr->IrqWrite = a->RingIrq[0].Write;
    hdr->WorkerFlags = (a->WorkerBusy ? 1u : 0u) |
                       (a->PreemptPending ? 2u : 0u) |
                       (IsListEmpty(&a->Pending) ? 4u : 0u) |
                       (IsListEmpty(&a->Inflight) ? 8u : 0u) |
                       (a->Hardware.Online ? 16u : 0u);
    hdr->LastIbVa = a->LastIbVa;
    hdr->LastIbRoot = a->LastIbRoot;
    hdr->LastIbWords = a->LastIbWords;
    hdr->LastIbCount = a->LastIbCount;
    if (bufferSize >= sizeof(QCDX_TDR_DBG_HEADER)) {
        RtlCopyMemory(hdr->LastIbDwords, a->LastIbDwords, sizeof(hdr->LastIbDwords));
        hdr->LastIb2Va = a->LastIb2Va;
        hdr->LastIb2Words = a->LastIb2Words;
        hdr->LastIb2Copied = a->LastIb2Copied;
        RtlCopyMemory(hdr->LastIb2Dwords, a->LastIb2Dwords, sizeof(hdr->LastIb2Dwords));

        SIZE_T avail = bufferSize - sizeof(QCDX_TDR_DBG_HEADER);
        ULONG maxEntries = (ULONG)(avail / sizeof(qct_dada_trace_entry_t));
        ULONG total = (ULONG)a->TraceSeq;
        ULONG count = min(total, min(maxEntries, (ULONG)QCT_DADA_TRACE_CAPACITY));
        hdr->EntryCount = count;
        qct_dada_trace_entry_t *dst = (qct_dada_trace_entry_t *)(hdr + 1);
        ULONG start = total - count;
        for (ULONG i = 0; i < count; i++) {
            dst[i] = a->TraceRing[(start + i) % QCT_DADA_TRACE_CAPACITY];
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CollectDbgInfo(HANDLE adapter, const DXGKARG_COLLECTDBGINFO *p) {
    QCDX_ADAPTER *a = adapter;
    const SIZE_T minHdr = FIELD_OFFSET(QCDX_TDR_DBG_HEADER, LastIbDwords);
    if (!a || !p || !p->pBuffer) {
        return STATUS_INVALID_PARAMETER;
    }
    if (p->BufferSize < minHdr) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    NTSTATUS status = QcdxPopulateDbgInfo(a, p->Reason, p->pBuffer, p->BufferSize);
    if (NT_SUCCESS(status) && p->pExtension) {
        p->pExtension->BucketingKey = a->LastFaultFsr ? a->LastFaultFsr : (ULONG)a->Failed;
    }
    return status;
}

static NTSTATUS APIENTRY CollectDbgInfo2(HANDLE adapter, DXGKARG_COLLECTDBGINFO2 *p) {
    QCDX_ADAPTER *a = adapter;
    const SIZE_T minHdr = FIELD_OFFSET(QCDX_TDR_DBG_HEADER, LastIbDwords);
    if (!a || !p || !p->pBuffer) {
        return STATUS_INVALID_PARAMETER;
    }
    if (p->BufferSize < minHdr) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    NTSTATUS status = QcdxPopulateDbgInfo(a, p->Reason, p->pBuffer, p->BufferSize);
    if (NT_SUCCESS(status) && p->pExtension) {
        p->pExtension->BucketingKey = a->LastFaultFsr ? a->LastFaultFsr : (ULONG)a->Failed;
    }
    return status;
}

static NTSTATUS APIENTRY StopCapture(HANDLE adapter, const DXGKARG_STOPCAPTURE *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_SUCCESS;
}

static VOID APIENTRY SetStablePowerState(HANDLE adapter, const DXGKARG_SETSTABLEPOWERSTATE *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
}

static NTSTATUS APIENTRY CalibrateGpuClock(HANDLE adapter, UINT32 node, UINT32 engine,
                                           DXGKARG_CALIBRATEGPUCLOCK *p) {
    QCDX_ADAPTER *a = adapter;
    if (node >= QcdxActiveNodes(a) || engine || !p) return STATUS_INVALID_PARAMETER;
    LARGE_INTEGER freq = {0};
    LARGE_INTEGER before = KeQueryPerformanceCounter(&freq);
    ULONGLONG counter = 0;
    NTSTATUS status = GpuTimestamp(&a->Hardware, &counter);
    LARGE_INTEGER after = KeQueryPerformanceCounter(NULL);
    ULONGLONG cpu = (ULONGLONG)before.QuadPart + ((ULONGLONG)(after.QuadPart - before.QuadPart) / 2ULL);
    if (!NT_SUCCESS(status)) {
        ULONGLONG f = (ULONGLONG)freq.QuadPart;
        counter = (!f || f == 19200000ULL) ? cpu : (cpu / f) * 19200000ULL + ((cpu % f) * 19200000ULL) / f;
    }
    RtlZeroMemory(p, sizeof(*p));
    p->GpuFrequency = 19200000ULL;
    p->GpuClockCounter = counter;
    p->CpuClockCounter = cpu;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CancelCommand(HANDLE adapter, const DXGKARG_CANCELCOMMAND *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CreateDevice(HANDLE adapter, DXGKARG_CREATEDEVICE *p) {
    QCDX_DEVICE *d = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*d), QCDX_TAG);
    if (!d) return STATUS_INSUFFICIENT_RESOURCES;
    d->Adapter = adapter;
    d->Process = p->hKmdProcess;
    p->hDevice = d;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DestroyDevice(HANDLE device) {
    QCDX_DEVICE *d = device;
    if (d) {
        if (d->Adapter) {
            QcdxIrisCleanupOwner(d->Adapter, d, NULL);
        }
        ExFreePoolWithTag(d, QCDX_TAG);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CreateProcess(HANDLE adapter, DXGKARG_CREATEPROCESS *p) {
    QCDX_ADAPTER *a = adapter;
    if (p->Flags.VirtualMachineProcess || p->Flags.VirtualMachineWorkerProcess) return STATUS_NOT_SUPPORTED;

    QCDX_PROCESS *process = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*process), QCDX_TAG);
    if (!process) return STATUS_INSUFFICIENT_RESOURCES;

    process->Owner = PsGetCurrentProcess();
    ObReferenceObject(process->Owner);
    KeInitializeMutex(&process->Lock, 0);
    process->System = (p->Flags.SystemProcess != 0);

    if (!process->System && a->Dxgk.DxgkCbReserveGpuVirtualAddressRange) {
        /*
         * Reserve [2 MiB, 1 GiB) with 2 MiB PDE alignment so VidMm never hands out
         * user GPU VAs inside Adreno 830's hardware GMEM window [0x04000000, 0x04C00000),
         * and also best-effort reserve [64 KiB, 2 MiB).
         */
        DXGKARGCB_RESERVEGPUVIRTUALADDRESSRANGE sub2m = {0};
        sub2m.hDxgkProcess = p->hDxgkProcess;
        sub2m.BaseAddress = 0x10000ULL;
        sub2m.SizeInBytes = 0x200000ULL - 0x10000ULL;
        sub2m.Alignment = 0x10000ULL;
        (VOID)a->Dxgk.DxgkCbReserveGpuVirtualAddressRange(a->Dxgk.DeviceHandle, &sub2m);

        DXGKARGCB_RESERVEGPUVIRTUALADDRESSRANGE lowRange = {0};
        lowRange.hDxgkProcess = p->hDxgkProcess;
        lowRange.BaseAddress = 0x200000ULL;
        lowRange.SizeInBytes = QCDX_MINIPORT_RESERVED_ADDR_BASE - 0x200000ULL;
        lowRange.Alignment = 0x200000ULL;
        NTSTATUS lowStatus = a->Dxgk.DxgkCbReserveGpuVirtualAddressRange(a->Dxgk.DeviceHandle, &lowRange);
        if (!NT_SUCCESS(lowStatus)) {
            /* Fallback: at minimum reserve the 2 MiB-aligned GMEM window [0x04000000, 0x04E00000). */
            RtlZeroMemory(&lowRange, sizeof(lowRange));
            lowRange.hDxgkProcess = p->hDxgkProcess;
            lowRange.BaseAddress = QCDX_GMEM_VA_BASE;
            lowRange.SizeInBytes = 0x00E00000ULL;
            lowRange.Alignment = 0x200000ULL;
            (VOID)a->Dxgk.DxgkCbReserveGpuVirtualAddressRange(a->Dxgk.DeviceHandle, &lowRange);
        }

        DXGKARGCB_RESERVEGPUVIRTUALADDRESSRANGE range = {0};
        range.hDxgkProcess = p->hDxgkProcess;
        range.BaseAddress = QCDX_MINIPORT_RESERVED_ADDR_BASE;
        range.SizeInBytes = QCDX_MINIPORT_RESERVED_ADDR_SIZE;
        range.Alignment = 0x200000ULL;
        NTSTATUS status = a->Dxgk.DxgkCbReserveGpuVirtualAddressRange(a->Dxgk.DeviceHandle, &range);
        process->Reserved = NT_SUCCESS(status) && range.StartVirtualAddress == range.BaseAddress;
    }

    if (!process->System) {
        QcdxEnsureUmdRegistryDefaults(a, QcdxDpuUbwcActive(a));
    }

    p->hKmdProcess = process;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DestroyProcess(HANDLE adapter, HANDLE handle) {
    QCDX_ADAPTER *a = adapter;
    QCDX_PROCESS *process = handle;
    if (process) {
        if (a) {
            InterlockedCompareExchangePointer((PVOID volatile *)&a->PagingProcess, NULL, process);
        }
        if (a && process->Owner) {
            QcdxIrisCleanupOwner(a, NULL, (PVOID)process->Owner);
        }
        if (a && process->Root) {
            QcdxWaitGpuIdleForUnmap(a);
            (VOID)GpuRestoreDefaultRoot(&a->Hardware, process->Root);
        }
        ObDereferenceObject(process->Owner);
        ExFreePoolWithTag(process, QCDX_TAG);
    }
    return STATUS_SUCCESS;
}

static SIZE_T APIENTRY GetRootPageTableSize(HANDLE adapter, DXGKARG_GETROOTPAGETABLESIZE *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || p->PhysicalAdapterIndex || p->NumberOfPte > 512) return 0;
    p->NumberOfPte = 512;
    return PAGE_SIZE;
}

static VOID APIENTRY SetRootPageTable(HANDLE adapter, const DXGKARG_SETROOTPAGETABLE *p) {
    QCDX_ADAPTER *a = adapter;
    QCDX_CONTEXT *c = p ? p->hContext : NULL;
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    ULONGLONG physical = 0;

    if (!c || c->Adapter != a) {
        status = STATUS_INVALID_HANDLE;
        goto fail;
    }
    if (p->NumEntries != 512) {
        status = STATUS_INVALID_BUFFER_SIZE;
        goto fail;
    }
    status = QcdxPhysicalAddress(a, p->Address.SegmentId, p->Address.SegmentOffset, &physical);
    if (!NT_SUCCESS(status)) goto fail;
    if (!physical || (physical & 4095ULL) || (physical >> 44)) {
        status = STATUS_INVALID_ADDRESS;
        goto fail;
    }
    if (c->System) {
        ULONG pagingNode = QcdxIrisGetPagingNodePure(a->EnableIrisVpu);
        if (c->Node == pagingNode) {
            if (c->AddressSpace) {
                InterlockedExchangePointer((PVOID volatile *)&a->PagingProcess, c->AddressSpace);
                InterlockedExchange64((volatile LONG64 *)&c->AddressSpace->Root, (LONG64)physical);
            }
            InterlockedExchange64((volatile LONG64 *)&a->PagingRoot, (LONG64)physical);
        } else if (c->AddressSpace) {
            InterlockedExchange64((volatile LONG64 *)&c->AddressSpace->Root, (LONG64)physical);
        }
        QcdxTraceRecord(a, QCT_TRACE_SET_ROOT_PT, (uint32_t)physical, (uint32_t)(physical >> 32),
                        c->Node | 0x80000000u, STATUS_SUCCESS);
        return;
    }
    if (!c->Virtual || !c->AddressSpace) {
        status = STATUS_INVALID_DEVICE_STATE;
        goto fail;
    }

    QCDX_PROCESS *process = c->AddressSpace;
    KeWaitForSingleObject(&process->Lock, Executive, KernelMode, FALSE, NULL);
    ULONGLONG oldRoot = process->Root;
    if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0) {
        /* GPU is in display-off GMU Slumber (kernel PT freed by GpuStop); defer
         * QcdxCopyKernelMappings until QcdxWorker resumes GMU on first submit. */
        InterlockedExchange(&process->KernelMappedGen, 0);
        InterlockedExchange64((volatile LONG64 *)&process->Root, (LONG64)physical);
        KeReleaseMutex(&process->Lock, FALSE);
        QcdxTraceRecord(a, QCT_TRACE_SET_ROOT_PT, (uint32_t)physical, (uint32_t)(physical >> 32),
                        c->Node | 0x40000000u, STATUS_SUCCESS);
        return;
    }
    status = QcdxCopyKernelMappings(a, physical);
    if (status == STATUS_DEVICE_NOT_READY &&
        (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 || !a->Hardware.Online)) {
        InterlockedExchange(&process->KernelMappedGen, 0);
        InterlockedExchange64((volatile LONG64 *)&process->Root, (LONG64)physical);
        KeReleaseMutex(&process->Lock, FALSE);
        QcdxTraceRecord(a, QCT_TRACE_SET_ROOT_PT, (uint32_t)physical, (uint32_t)(physical >> 32),
                        c->Node | 0x40000000u, STATUS_SUCCESS);
        return;
    }
    if (NT_SUCCESS(status)) {
        LONG curGen = InterlockedCompareExchange(&a->KernelMapGen, 0, 0);
        if (curGen) {
            process->KernelMappedRoot = physical;
            KeMemoryBarrier();
            InterlockedExchange(&process->KernelMappedGen, curGen);
        }
        InterlockedExchange64((volatile LONG64 *)&process->Root, (LONG64)physical);
    }
    KeReleaseMutex(&process->Lock, FALSE);
    if (NT_SUCCESS(status) && oldRoot && oldRoot != physical) {
        (VOID)GpuRestoreDefaultRoot(&a->Hardware, oldRoot);
    }
    QcdxTraceRecord(a, QCT_TRACE_SET_ROOT_PT, (uint32_t)physical, (uint32_t)(physical >> 32), c->Node, status);
    if (NT_SUCCESS(status)) return;

fail:
    InterlockedExchange(&a->Failed, status);
    KeSetEvent(&a->Wake, 0, FALSE);
}

static NTSTATUS APIENTRY CreateContext(HANDLE device, DXGKARG_CREATECONTEXT *p) {
    QCDX_DEVICE *d = device;
    if (!d || !p || p->NodeOrdinal >= QcdxActiveNodes(d->Adapter) || p->EngineAffinity > 1) {
        return STATUS_INVALID_PARAMETER;
    }
    if (p->Flags.VirtualAddressing && !p->Flags.SystemContext &&
        (!d->Process || (!d->Process->Reserved && !d->Process->System))) {
        return STATUS_NOT_SUPPORTED;
    }

    qct_create_context_privdata_t priv = {0};
    if (p->PrivateDriverDataSize) {
        if (p->PrivateDriverDataSize < QCT_CREATE_CONTEXT_PRIVDATA_SIZE || !p->pPrivateDriverData) {
            return STATUS_INVALID_PARAMETER;
        }
        __try {
            RtlCopyMemory(&priv, p->pPrivateDriverData, sizeof(priv));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return GetExceptionCode();
        }
    }

    QCDX_CONTEXT *c = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*c), QCDX_TAG);
    if (!c) return STATUS_INSUFFICIENT_RESOURCES;

    c->Adapter = d->Adapter;
    c->Process = PsGetCurrentProcess();
    c->AddressSpace = d->Process;
    c->DxgkHandle = p->hContext;
    c->Node = p->NodeOrdinal;
    c->Virtual = (p->Flags.VirtualAddressing != 0);
    c->System = (p->Flags.SystemContext != 0);
    c->HwQueueSupported = (p->Flags.HwQueueSupported != 0);
    c->UmdApiType = priv.umdApiType;
    c->EnginePrivate = priv.enginePrivate;
    c->Priority = priv.priority;
    c->PriorityBand = 1u; /* Default DXGK_SCHEDULING_PRIORITY_BAND_NORMAL until SetContextSchedulingProperties */
    c->InProcessPriority = 0;

    if (c->System && c->AddressSpace && c->Node == QcdxIrisGetPagingNodePure(c->Adapter->EnableIrisVpu)) {
        InterlockedExchangePointer((PVOID volatile *)&c->Adapter->PagingProcess, c->AddressSpace);
        ULONGLONG procRoot = (ULONGLONG)InterlockedCompareExchange64((volatile LONG64 *)&c->AddressSpace->Root, 0, 0);
        if (procRoot) {
            InterlockedExchange64((volatile LONG64 *)&c->Adapter->PagingRoot, (LONG64)procRoot);
        }
    }

    ObReferenceObject(c->Process);
    ExInitializeRundownProtection(&c->Jobs);

    KIRQL old;
    KeAcquireSpinLock(&c->Adapter->ContextLock, &old);
    InsertTailList(&c->Adapter->Contexts, &c->Entry);
    KeReleaseSpinLock(&c->Adapter->ContextLock, old);

    ULONG dmaBufSize = priv.dmaBufferSize;
    if (dmaBufSize < PAGE_SIZE || dmaBufSize > 0x100000u) dmaBufSize = QCDX_DMA_BYTES;
    ULONG privSize = priv.dmaBufferPrivateDataSize;
    if (!privSize) privSize = (c->Virtual && !c->System) ? 0x4000u : (ULONG)sizeof(QCDX_DMA);
    if (privSize < sizeof(QCDX_DMA)) privSize = sizeof(QCDX_DMA);
    else if (privSize > 0x10000u) privSize = 0x10000u;

    p->hContext = c;
    RtlZeroMemory(&p->ContextInfo, sizeof(p->ContextInfo));
    p->ContextInfo.DmaBufferSize = dmaBufSize;
    p->ContextInfo.DmaBufferPrivateDataSize = privSize;
    /*
     * VidMm (dxgmms2!VIDMM_DMA_POOL::AddDmaBufferToPool) requires a valid
     * Aperture segment in DmaBufferSegmentSet whenever DXGCONTEXT::Initialize
     * calls CreateDmaPool on a GpuMmuSupported=1 node — including win32kbase
     * SystemDevice (DeviceType==2) / SystemContext (ContextType==2) contexts
     * which still invoke CreateDmaPool even when VirtualAddressing=1.
     * Normal user-mode VirtualAddressing contexts skip CreateDmaPool entirely.
     * Segment 2 is our CacheCoherent Aperture segment.
     */
    p->ContextInfo.DmaBufferSegmentSet = 2u;
    p->ContextInfo.AllocationListSize = priv.allocationListSize ? min(priv.allocationListSize, 1024u) : 256u;
    p->ContextInfo.PatchLocationListSize = priv.patchLocationListSize ? min(priv.patchLocationListSize, 1024u) : 128u;
    p->ContextInfo.Caps.NoPatchingRequired = (c->Virtual || c->System) ? 1 : 0;
    InterlockedIncrement(&c->Adapter->TraceCtxCount);
    QcdxTraceRecord(c->Adapter, QCT_TRACE_CREATE_CTX, c->Node, c->UmdApiType,
                    (c->Virtual ? 1u : 0u) | (c->System ? 2u : 0u), STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DestroyContext(HANDLE context) {
    QCDX_CONTEXT *c = context;
    if (!c) return STATUS_INVALID_HANDLE;

    KIRQL old;
    KeAcquireSpinLock(&c->Adapter->ContextLock, &old);
    c->Closing = TRUE;
    if (InterlockedExchange(&c->SuspendPending, 0) != 0) {
        InterlockedDecrement(&c->Adapter->SuspendPendingCount);
    }
    RemoveEntryList(&c->Entry);
    KeReleaseSpinLock(&c->Adapter->ContextLock, old);

    ExWaitForRundownProtectionRelease(&c->Jobs);
    QcdxSchedLogContextDestroyed(c->Adapter, c->Node, c);
    KeAcquireSpinLock(&c->Adapter->Hardware.RingLock, &old);
    for (ULONG r = 0u; r < GPU_MAX_RINGS; r++) {
        if (c->Adapter->Hardware.Rings[r].LastContextCookie == (ULONGLONG)c) {
            c->Adapter->Hardware.Rings[r].LastContextValid = FALSE;
        }
    }
    if (c->Adapter->Hardware.LastContextCookie == (ULONGLONG)c) {
        c->Adapter->Hardware.LastContextValid = FALSE;
    }
    KeReleaseSpinLock(&c->Adapter->Hardware.RingLock, old);
    ObDereferenceObject(c->Process);
    ExFreePoolWithTag(c, QCDX_TAG);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY OpenAllocation(HANDLE device, const DXGKARG_OPENALLOCATION *p) {
    QCDX_DEVICE *d = device;
    if (!d || !p) return STATUS_INVALID_PARAMETER;
    for (ULONG i = 0; i < p->NumAllocations; i++) {
        DXGKARGCB_GETHANDLEDATA data = {0};
        data.hObject = p->pOpenAllocation[i].hAllocation;
        data.Type = DXGK_HANDLE_ALLOCATION;
        PVOID allocation = NULL;
        if (d->Adapter->Dxgk.DxgkCbAcquireHandleData && d->Adapter->Dxgk.DxgkCbReleaseHandleData) {
            DXGKARG_RELEASE_HANDLE release = NULL;
            allocation = d->Adapter->Dxgk.DxgkCbAcquireHandleData(&data, &release);
            if (release) {
                DXGKARGCB_RELEASEHANDLEDATA args = {release, DXGK_HANDLE_ALLOCATION};
                d->Adapter->Dxgk.DxgkCbReleaseHandleData(args);
            }
        } else if (d->Adapter->Dxgk.DxgkCbGetHandleData) {
            allocation = d->Adapter->Dxgk.DxgkCbGetHandleData(&data);
        }
        if (!allocation) return STATUS_INVALID_HANDLE;
        p->pOpenAllocation[i].hDeviceSpecificAllocation = allocation;

        /*
         * Populate output metadata on both Create (Flags.Create == 1) and cross-API
         * shared NT-handle OpenAllocation (Flags.Create == 0), where libgsluser reads
         * +0x30 (AlignedSize) into memdesc->size64 and +0xC8 (UniqueHandle) into
         * memdesc->kmd_handle.
         */
        if (p->pOpenAllocation[i].pPrivateDriverData &&
            p->pOpenAllocation[i].PrivateDriverDataSize >= sizeof(qct_allocation_info_t)) {
            QCDX_ALLOCATION *alloc = (QCDX_ALLOCATION *)allocation;
            qct_allocation_info_t *out = (qct_allocation_info_t *)p->pOpenAllocation[i].pPrivateDriverData;
            out->reserved_020 = 0xFC000000ULL;
            RtlZeroMemory(out->reserved_0b8 + 8, sizeof(uint64_t));
            if (p->Flags.Create) {
                if (alloc->VideoVa != 0ULL && out->sharedPrivateHandle == 0ULL) {
                    /* Return VCM VideoVa at +0x28 even for shareable Primary+VideoDecode MPO surfaces */
                    out->sharedPrivateHandle = alloc->VideoVa;
                    out->crcTransient_0d8 = 0ULL;
                } else if ((out->cpuMemFlags & (QCT_CPUMEM_FLAG_SHAREABLE | QCT_CPUMEM_FLAG_SHARED_HANDLE)) == 0u) {
                    /* Match qcdxkm8480.sys 0x1406f70b0: return VCM VideoVa at +0x28 for non-shared allocs */
                    out->sharedPrivateHandle = alloc->VideoVa;
                    out->crcTransient_0d8 = 0ULL;
                }
                out->cpuMemFlags = alloc->OutCpuMemFlags;
            } else if (alloc->VideoVa != 0ULL && out->sharedPrivateHandle == 0ULL) {
                out->sharedPrivateHandle = alloc->VideoVa;
            }
            out->totalMultiChunkSize = alloc->AlignedSize;
            RtlCopyMemory(out->reserved_0b8, &alloc->TotalAlignedSize, sizeof(uint64_t));
            out->allocMetadata = alloc->UniqueHandle;
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CloseAllocation(HANDLE device, const DXGKARG_CLOSEALLOCATION *p) {
    UNREFERENCED_PARAMETER(device);
    UNREFERENCED_PARAMETER(p);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DescribeAllocation(HANDLE adapter, DXGKARG_DESCRIBEALLOCATION *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || !p->hAllocation) return STATUS_INVALID_PARAMETER;
    QCDX_ALLOCATION *alloc = p->hAllocation;
    ULONG w = alloc->Info.subresources[0].width;
    ULONG h = alloc->Info.subresources[0].height;
    if ((!w || !h) && a && a->DisplayActive && alloc->SegmentId == 1u) {
        w = a->DisplayInfo.Width;
        h = a->DisplayInfo.Height;
    }
    uint32_t rot = 0u;
    RtlCopyMemory(&rot, alloc->Info.reserved_058, sizeof(rot));
    if ((alloc->Info.allocFlags & 0x100u) != 0u && ((rot - 1u) & ~2u) == 0u) {
        ULONG tmp = w;
        w = h;
        h = tmp;
    }
    D3DDDIFORMAT fmt = QcdxTranslatePixelFormat(alloc->Info.format);
    ULONG refreshNum = alloc->Info.primaryWidth;   /* +0x4C: RefreshRate.Numerator in qcdxkm8480 */
    ULONG refreshDen = alloc->Info.primaryHeight;  /* +0x50: RefreshRate.Denominator in qcdxkm8480 */
    if (!refreshNum || !refreshDen) {
        refreshNum = (a && a->RefreshRate) ? a->RefreshRate : 60u;
        refreshDen = 1u;
    }
    p->Width = w ? w : 1u;
    p->Height = h ? h : 1u;
    p->Format = (fmt != D3DDDIFMT_UNKNOWN) ? fmt : D3DDDIFMT_A8R8G8B8;
    p->MultisampleMethod.NumSamples = alloc->Info.sampleCount ? alloc->Info.sampleCount : 1u;
    p->MultisampleMethod.NumQualityLevels = 0u;
    p->RefreshRate.Numerator = refreshNum;
    p->RefreshRate.Denominator = refreshDen;
    /*
     * Match official qcdxkm8480.sys DxKmDdiDescribeAllocation (sub_1406F6020):
     * Leave p->Rotation (initialized to -1 sentinel by dxgkrnl), p->Flags, and
     * p->PrivateDriverFormatAttribute untouched so DXGDEVICE::SetDisplayMode
     * does not fail with STATUS_GRAPHICS_TRY_AGAIN_LATER (0xC01E0005).
     */
    if (a) {
        QcdxTraceRecord(a, 0xF0u, (p->Width << 16) | (p->Height & 0xFFFFu),
                        ((uint32_t)p->Format << 16) | (p->RefreshRate.Numerator & 0xFFFFu),
                        (p->RefreshRate.Denominator << 16) | (rot & 0xFFFFu), STATUS_SUCCESS);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY QueryCurrentFence(HANDLE adapter, DXGKARG_QUERYCURRENTFENCE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    p->CurrentFence = a->Completed[p->NodeOrdinal];
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY PreemptCommand(HANDLE adapter, const DXGKARG_PREEMPTCOMMAND *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    a->Preemption[p->NodeOrdinal] = p->PreemptionFenceId;
    InterlockedOr(&a->PreemptPending, 1L << p->NodeOrdinal);
    if (p->NodeOrdinal == QCT_VED_NODE_DECODE || p->NodeOrdinal == QCT_VED_NODE_ENCODE) {
        KeSetEvent(&a->VideoWake, IO_NO_INCREMENT, FALSE);
    }
    if (a->Hardware.NrRings > 1u) {
        GpuPreemptRequestSync(&a->Hardware);
    }
    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY GetNodeMetadata(HANDLE adapter, UINT node, DXGKARG_GETNODEMETADATA *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || node >= QcdxActiveNodes(a)) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(p, sizeof(*p));
    p->GpuMmuSupported = 1;
    uint32_t enableIris = a ? a->EnableIrisVpu : 0u;
    uint32_t enableMulti = a ? a->EnableMultiNode : 0u;
    uint32_t engType = 0u, ctxSched = 0u;
    if (!QcdxIrisGetNodeMetaPure(enableIris, enableMulti, node, &engType, &ctxSched, NULL)) {
        return STATUS_INVALID_PARAMETER;
    }
    p->EngineType = (DXGK_ENGINE_TYPE)engType;
    if (a && a->HwSchedActive && ctxSched != 0u) {
        p->Flags.ContextSchedulingSupported = 1;
        p->Flags.RingBufferFenceRelease = 0;
        p->Flags.MaxInFlightHwQueueBuffers = 8;
    }
    if (enableIris >= 2u) {
        static const PCWSTR kIrisNames[QCDX_MAX_NODES] = {
            L"3D Core", L"Paging", L"HW Rotator", L"Video Engine 1",
            L"Compute", L"Decryption", L"Video Engine 2", L"Video Engine 3"
        };
        return RtlStringCchCopyW(p->FriendlyName, RTL_NUMBER_OF(p->FriendlyName), kIrisNames[node]);
    }
    if (enableMulti) {
        static const PCWSTR kMultiNames[5] = {
            L"Adreno 830 3D", L"Paging", L"Copy", L"Video Processing", L"Compute"
        };
        return RtlStringCchCopyW(p->FriendlyName, RTL_NUMBER_OF(p->FriendlyName), kMultiNames[node]);
    }
    return RtlStringCchCopyW(p->FriendlyName, RTL_NUMBER_OF(p->FriendlyName),
                             (node == 0) ? L"Qualcomm\x00AE Adreno\x2122 830" : L"Qualcomm\x00AE Adreno\x2122 830 Paging");
}

static NTSTATUS APIENTRY ResetFromTimeout(HANDLE adapter) {
    QCDX_ADAPTER *a = adapter;
    if (a) {
        QcdxRecordResetDiag(a, 1u, 0xFFFFu);
    }
    ULONG aborted[QCDX_MAX_NODES] = {0};
    return ResetToFence(adapter, aborted, TRUE);
}

static NTSTATUS APIENTRY RestartFromTimeout(HANDLE adapter) {
    QCDX_ADAPTER *a = adapter;
    if (a->Failed) return (NTSTATUS)a->Failed;
    return StartWorker(a);
}

static NTSTATUS APIENTRY QueryDependentEngineGroup(HANDLE adapter, DXGKARG_QUERYDEPENDENTENGINEGROUP *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    p->DependentNodeOrdinalMask = (1u << QcdxActiveNodes(a)) - 1u;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY QueryEngineStatus(HANDLE adapter, DXGKARG_QUERYENGINESTATUS *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    p->EngineStatus.Value = 0;
    p->EngineStatus.Responsive = !a->Failed;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY ResetEngine(HANDLE adapter, DXGKARG_RESETENGINE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    QcdxRecordResetDiag(a, 2u, p->NodeOrdinal);
    ULONG aborted[QCDX_MAX_NODES] = {0};
    NTSTATUS status = ResetToFence(a, aborted, FALSE);
    if (NT_SUCCESS(status)) p->LastAbortedFenceId = aborted[p->NodeOrdinal];
    return NT_SUCCESS(status) ? RestartFromTimeout(a) : status;
}

static NTSTATUS APIENTRY ResetHwEngine(HANDLE adapter, DXGKARG_RESETHWENGINE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    QcdxRecordResetDiag(a, 3u, p->NodeOrdinal);
    ULONG aborted[QCDX_MAX_NODES] = {0};
    return ResetToFence(a, aborted, FALSE);
}

static NTSTATUS APIENTRY ResumeHwEngine(HANDLE adapter, DXGKARG_RESUMEHWENGINE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    return RestartFromTimeout(a);
}

DRIVER_INITIALIZE DriverEntry;
NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    union {
        DRIVER_INITIALIZATION_DATA Fields;
        UCHAR Storage[0x680];
    } registration;
    C_ASSERT(DXGKDDI_INTERFACE_VERSION == DXGKDDI_INTERFACE_VERSION_WDDM3_2);
    C_ASSERT(DXGKDDI_INTERFACE_VERSION == 0x11007);
    C_ASSERT(sizeof(DRIVER_INITIALIZATION_DATA) <= 0x680);
    C_ASSERT(FIELD_OFFSET(DRIVER_INITIALIZATION_DATA, DxgkDdiCollectDbgInfo2) == 0x5F0);
    C_ASSERT(sizeof(registration) >= 0x680);

    RtlZeroMemory(&registration, sizeof(registration));
    PDRIVER_INITIALIZATION_DATA d = &registration.Fields;
    d->Version = DXGKDDI_INTERFACE_VERSION_WDDM3_2;
    d->DxgkDdiAddDevice = AddDevice;
    d->DxgkDdiStartDevice = StartDevice;
    d->DxgkDdiStopDevice = StopDevice;
    d->DxgkDdiRemoveDevice = RemoveDevice;
    d->DxgkDdiInterruptRoutine = InterruptRoutine;
    d->DxgkDdiDpcRoutine = DpcRoutine;
    d->DxgkDdiDispatchIoRequest = DispatchIoRequest;
    d->DxgkDdiQueryChildRelations = QueryChildRelations;
    d->DxgkDdiQueryChildStatus = QueryChildStatus;
    d->DxgkDdiQueryDeviceDescriptor = QueryDeviceDescriptor;
    d->DxgkDdiSetPowerState = SetPowerState;
    d->DxgkDdiResetDevice = ResetDevice;
    d->DxgkDdiUnload = UnloadDriver;
    d->DxgkDdiQueryInterface = QueryInterface;
    d->DxgkDdiCollectDbgInfo = CollectDbgInfo;
    d->DxgkDdiCollectDbgInfo2 = CollectDbgInfo2;
    d->DxgkDdiStopCapture = StopCapture;
    d->DxgkDdiSetStablePowerState = SetStablePowerState;
    d->DxgkDdiCalibrateGpuClock = CalibrateGpuClock;
    d->DxgkDdiPresent = QcdxPresent;
    d->DxgkDdiControlInterrupt = QcdxControlInterrupt;
    d->DxgkDdiCancelCommand = CancelCommand;
    d->DxgkDdiQueryAdapterInfo = QcdxQueryAdapterInfo;
    d->DxgkDdiCreateDevice = CreateDevice;
    d->DxgkDdiDestroyDevice = DestroyDevice;
    d->DxgkDdiCreateAllocation = QcdxCreateAllocation;
    d->DxgkDdiDestroyAllocation = QcdxDestroyAllocation;
    d->DxgkDdiOpenAllocation = OpenAllocation;
    d->DxgkDdiCloseAllocation = CloseAllocation;
    d->DxgkDdiDescribeAllocation = DescribeAllocation;
    d->DxgkDdiGetStandardAllocationDriverData = QcdxStandardAllocation;
    d->DxgkDdiCreateContext = CreateContext;
    d->DxgkDdiDestroyContext = DestroyContext;
    d->DxgkDdiCreateProcess = CreateProcess;
    d->DxgkDdiDestroyProcess = DestroyProcess;
    d->DxgkDdiGetRootPageTableSize = GetRootPageTableSize;
    d->DxgkDdiSetRootPageTable = SetRootPageTable;
    d->DxgkDdiSubmitCommandVirtual = QcdxSubmitCommandVirtual;
    d->DxgkDdiRender = QcdxRender;
    d->DxgkDdiRenderKm = QcdxRender;
    d->DxgkDdiPatch = QcdxPatch;
    d->DxgkDdiSubmitCommand = QcdxSubmitCommand;
    d->DxgkDdiEscape = QcdxEscape;
    d->DxgkDdiBuildPagingBuffer = QcdxBuildPagingBuffer;
    d->DxgkDdiValidateUpdateAllocationProperty = QcdxValidateUpdateAllocationProperty;
    d->DxgkDdiPreemptCommand = PreemptCommand;
    d->DxgkDdiQueryCurrentFence = QueryCurrentFence;
    d->DxgkDdiGetNodeMetadata = GetNodeMetadata;
    d->DxgkDdiResetFromTimeout = ResetFromTimeout;
    d->DxgkDdiRestartFromTimeout = RestartFromTimeout;
    d->DxgkDdiQueryDependentEngineGroup = QueryDependentEngineGroup;
    d->DxgkDdiQueryEngineStatus = QueryEngineStatus;
    d->DxgkDdiResetEngine = ResetEngine;
    d->DxgkDdiCreateHwQueue = QcdxCreateHwQueue;
    d->DxgkDdiDestroyHwQueue = QcdxDestroyHwQueue;
    d->DxgkDdiSubmitCommandToHwQueue = QcdxSubmitCommandToHwQueue;
    d->DxgkDdiResetHwEngine = ResetHwEngine;
    d->DxgkDdiSetSchedulingLogBuffer = QcdxSetSchedulingLogBuffer;
    d->DxgkDdiSetupPriorityBands = QcdxSetupPriorityBands;
    d->DxgkDdiNotifyFocusPresent = QcdxNotifyFocusPresent;
    d->DxgkDdiSetContextSchedulingProperties = QcdxSetContextSchedulingProperties;
    d->DxgkDdiNotifyContextPriorityChange = QcdxNotifyContextPriorityChange;
    d->DxgkDdiSuspendContext = QcdxSuspendContext;
    d->DxgkDdiResumeContext = QcdxResumeContext;
    d->DxgkDdiResumeHwEngine = ResumeHwEngine;
    d->DxgkDdiSignalMonitoredFence = QcdxSignalMonitoredFence;
    d->DxgkDdiPresentToHwQueue = QcdxPresentToHwQueue;

    QcdxCaptureRegistryPath(path);
    ULONG enableDisplay = 1;
    (VOID)QcdxReadServiceDwordParam(L"EnableUnifiedDisplay", &enableDisplay);
    if (enableDisplay != 0) {
        QcdxDisplayRegisterDdi(d);
    }
    ULONG enableNativeFence = 0;
    (VOID)QcdxReadServiceDwordParam(L"EnableNativeGpuFence", &enableNativeFence);
    if (enableNativeFence != 0) {
        d->DxgkDdiCreateNativeFence = QcdxCreateNativeFence;
        d->DxgkDdiDestroyNativeFence = QcdxDestroyNativeFence;
        d->DxgkDdiOpenNativeFence = QcdxOpenNativeFence;
        d->DxgkDdiCloseNativeFence = QcdxCloseNativeFence;
        d->DxgkDdiUpdateMonitoredValues = QcdxUpdateMonitoredValues;
        d->DxgkDdiUpdateCurrentValuesFromCpu = QcdxUpdateCurrentValuesFromCpu;
        d->DxgkDdiSetNativeFenceLogBuffer = QcdxSetNativeFenceLogBuffer;
        d->DxgkDdiUpdateNativeFenceLogs = QcdxUpdateNativeFenceLogs;
    }
    DadaGpuDriverObject = object;
    DadaRenderOpenTrace(object);
    DadaRenderRecord(DadaRenderEntry, STATUS_PENDING);

    NTSTATUS status = DxgkInitialize(object, path, d);
    DadaRenderRecord(DadaRenderDxgkRegistration, status);
    DadaRenderRecord(DadaRenderInitialize, status);
    if (!NT_SUCCESS(status)) DadaRenderCloseTrace();
    return status;
}
