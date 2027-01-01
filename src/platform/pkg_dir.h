/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Shared kernel-mode DriverStore (%13%) package directory helper.
 * Reads ImagePath from the driver's Services registry key during DriverEntry
 * so drivers can load read-only firmware/assets straight from their own
 * DriverStore\FileRepository\<pkg>\ directory (DCH / Run-From-Driver-Store),
 * with legacy paths kept as fallback. */
#ifndef DADA_PLATFORM_PKG_DIR_H
#define DADA_PLATFORM_PKG_DIR_H

#include <ntddk.h>

#define DADA_PKG_DIR_MAX_CHARS 260u

#ifdef DADA_PKG_DIR_DEFINE
WCHAR gDadaPkgDir[DADA_PKG_DIR_MAX_CHARS] = { 0 };
#else
extern WCHAR gDadaPkgDir[DADA_PKG_DIR_MAX_CHARS];
#endif

static __inline BOOLEAN DadaPkgDirStartsWithCI(const WCHAR *s, const WCHAR *prefix) {
    while (*prefix) {
        WCHAR a = *s++;
        WCHAR b = *prefix++;
        if (a >= L'A' && a <= L'Z') a = (WCHAR)(a + (L'a' - L'A'));
        if (b >= L'A' && b <= L'Z') b = (WCHAR)(b + (L'a' - L'A'));
        if (a != b) return FALSE;
    }
    return TRUE;
}

static __inline VOID DadaPkgDirSave(PUNICODE_STRING registryPath) {
    if (!registryPath || !registryPath->Buffer || registryPath->Length == 0u) return;

    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, registryPath, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    HANDLE hKey = NULL;
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) return;

    DECLARE_CONST_UNICODE_STRING(valName, L"ImagePath");
    ULONG bufSize = 1088u;
    UCHAR *buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, bufSize, 'gPkD');
    if (buf) {
        ULONG retLen = 0u;
        NTSTATUS st = ZwQueryValueKey(hKey, (PUNICODE_STRING)&valName, KeyValuePartialInformation,
                                      buf, bufSize, &retLen);
        if (NT_SUCCESS(st)) {
            PKEY_VALUE_PARTIAL_INFORMATION info = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
            if ((info->Type == REG_SZ || info->Type == REG_EXPAND_SZ) && info->DataLength >= sizeof(WCHAR)) {
                ULONG wchars = info->DataLength / sizeof(WCHAR);
                const WCHAR *src = (const WCHAR *)info->Data;
                while (wchars > 0u && src[wchars - 1u] == L'\0') wchars--;

                /* Copy and normalize into NT path */
                WCHAR tmp[DADA_PKG_DIR_MAX_CHARS];
                ULONG pos = 0u;
                const WCHAR *prefix = NULL;
                if (wchars >= 9u && DadaPkgDirStartsWithCI(src, L"System32\\")) {
                    prefix = L"\\SystemRoot\\";
                } else if (wchars >= 3u &&
                           ((src[0] >= L'A' && src[0] <= L'Z') || (src[0] >= L'a' && src[0] <= L'z')) &&
                           src[1] == L':' && src[2] == L'\\') {
                    prefix = L"\\??\\";
                }
                if (prefix) {
                    while (*prefix && pos + 1u < DADA_PKG_DIR_MAX_CHARS) tmp[pos++] = *prefix++;
                }
                for (ULONG i = 0u; i < wchars && pos + 1u < DADA_PKG_DIR_MAX_CHARS; i++) {
                    tmp[pos++] = (src[i] == L'/') ? L'\\' : src[i];
                }
                tmp[pos] = L'\0';

                /* Strip executable filename, keeping trailing backslash */
                ULONG lastSlash = 0u;
                BOOLEAN found = FALSE;
                for (ULONG i = 0u; i < pos; i++) {
                    if (tmp[i] == L'\\') { lastSlash = i; found = TRUE; }
                }
                if (found && lastSlash + 2u < DADA_PKG_DIR_MAX_CHARS) {
                    for (ULONG i = 0u; i <= lastSlash; i++) gDadaPkgDir[i] = tmp[i];
                    gDadaPkgDir[lastSlash + 1u] = L'\0';
                }
            }
        }
        ExFreePoolWithTag(buf, 'gPkD');
    }
    ZwClose(hKey);
}

static __inline BOOLEAN DadaPkgDirBuildPath(const WCHAR *rel, WCHAR *out, ULONG outChars) {
    if (!gDadaPkgDir[0] || !rel || !out || outChars < 8u) return FALSE;
    ULONG pos = 0u;
    for (ULONG i = 0u; gDadaPkgDir[i] && pos + 1u < outChars; i++) out[pos++] = gDadaPkgDir[i];
    if (gDadaPkgDir[pos] != L'\0') return FALSE;
    while (*rel == L'\\' || *rel == L'/') rel++;
    while (*rel) {
        if (pos + 1u >= outChars) return FALSE;
        out[pos++] = (*rel == L'/') ? L'\\' : *rel;
        rel++;
    }
    out[pos] = L'\0';
    return TRUE;
}

static __inline BOOLEAN DadaPkgDirFileExists(const WCHAR *ntPath) {
    if (!ntPath || !ntPath[0]) return FALSE;
    UNICODE_STRING u;
    RtlInitUnicodeString(&u, ntPath);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &u, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    HANDLE h = NULL;
    NTSTATUS st = ZwOpenFile(&h, FILE_READ_ATTRIBUTES | SYNCHRONIZE, &oa, &iosb,
                             FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                             FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE);
    if (NT_SUCCESS(st)) {
        ZwClose(h);
        return TRUE;
    }
    return FALSE;
}

/* Query shared DadaFirmware extension INF DriverStore root from
 * HKLM\SYSTEM\CurrentControlSet\Control\DadaFirmware\RootDir and build an NT path
 * (\SystemRoot\System32\... or \??\X:\...) with optional relative suffix. */
static __inline BOOLEAN DadaFwDirBuildPath(const WCHAR *rel, WCHAR *out, ULONG outChars) {
    if (!out || outChars < 16u) return FALSE;
    out[0] = L'\0';

    DECLARE_CONST_UNICODE_STRING(keyPath, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Control\\DadaFirmware");
    DECLARE_CONST_UNICODE_STRING(valName, L"RootDir");
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, (PUNICODE_STRING)&keyPath, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    HANDLE hKey = NULL;
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) return FALSE;

    BOOLEAN ok = FALSE;
    ULONG bufSize = 1088u;
    UCHAR *buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, bufSize, 'wFkD');
    if (buf) {
        ULONG retLen = 0u;
        NTSTATUS st = ZwQueryValueKey(hKey, (PUNICODE_STRING)&valName, KeyValuePartialInformation,
                                      buf, bufSize, &retLen);
        if (NT_SUCCESS(st)) {
            PKEY_VALUE_PARTIAL_INFORMATION info = (PKEY_VALUE_PARTIAL_INFORMATION)buf;
            if ((info->Type == REG_SZ || info->Type == REG_EXPAND_SZ) && info->DataLength >= sizeof(WCHAR)) {
                ULONG wchars = info->DataLength / sizeof(WCHAR);
                const WCHAR *src = (const WCHAR *)info->Data;
                while (wchars > 0u && (src[wchars - 1u] == L'\0' || src[wchars - 1u] == L'\\' || src[wchars - 1u] == L'/')) {
                    wchars--;
                }
                if (wchars > 0u) {
                    /* Normalize X:\Windows\System32\... -> \SystemRoot\System32\... */
                    ULONG pos = 0u;
                    ULONG sys32Off = 0u;
                    BOOLEAN hasSys32 = FALSE;
                    if (wchars >= 12u && src[1] == L':') {
                        for (ULONG i = 2u; i + 10u <= wchars; i++) {
                            if (DadaPkgDirStartsWithCI(src + i, L"\\System32\\")) {
                                sys32Off = i;
                                hasSys32 = TRUE;
                                break;
                            }
                        }
                    }
                    if (hasSys32) {
                        const WCHAR *pfx = L"\\SystemRoot";
                        while (*pfx && pos + 1u < outChars) out[pos++] = *pfx++;
                        for (ULONG i = sys32Off; i < wchars && pos + 1u < outChars; i++) {
                            out[pos++] = (src[i] == L'/') ? L'\\' : src[i];
                        }
                    } else if (wchars >= 3u && src[1] == L':' && (src[2] == L'\\' || src[2] == L'/')) {
                        const WCHAR *pfx = L"\\??\\";
                        while (*pfx && pos + 1u < outChars) out[pos++] = *pfx++;
                        for (ULONG i = 0u; i < wchars && pos + 1u < outChars; i++) {
                            out[pos++] = (src[i] == L'/') ? L'\\' : src[i];
                        }
                    } else if (src[0] == L'\\') {
                        for (ULONG i = 0u; i < wchars && pos + 1u < outChars; i++) {
                            out[pos++] = (src[i] == L'/') ? L'\\' : src[i];
                        }
                    }
                    if (pos > 0u && pos + 1u < outChars) {
                        if (rel && rel[0]) {
                            while (*rel == L'\\' || *rel == L'/') rel++;
                            if (*rel) {
                                if (pos + 1u < outChars) out[pos++] = L'\\';
                                while (*rel && pos + 1u < outChars) {
                                    out[pos++] = (*rel == L'/') ? L'\\' : *rel;
                                    rel++;
                                }
                            }
                        }
                        if ((!rel || !*rel) && pos < outChars) {
                            out[pos] = L'\0';
                            ok = TRUE;
                        }
                    }
                }
            }
        }
        ExFreePoolWithTag(buf, 'wFkD');
    }
    ZwClose(hKey);
    if (!ok) out[0] = L'\0';
    return ok;
}

#endif /* DADA_PLATFORM_PKG_DIR_H */
