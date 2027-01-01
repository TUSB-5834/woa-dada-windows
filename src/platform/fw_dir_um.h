/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Shared user-mode DadaFirmware extension INF DriverStore root helper.
 * Queries HKLM\SYSTEM\CurrentControlSet\Control\DadaFirmware\RootDir. */
#ifndef DADA_PLATFORM_FW_DIR_UM_H
#define DADA_PLATFORM_FW_DIR_UM_H

#include <windows.h>

static __inline int DadaFwUmBuildPath(const WCHAR *rel, WCHAR *out, size_t outChars) {
    if (!out || outChars < 16u) return 0;
    out[0] = L'\0';

    HKEY hKey = NULL;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE,
                      L"SYSTEM\\CurrentControlSet\\Control\\DadaFirmware",
                      0, KEY_READ, &hKey) != ERROR_SUCCESS) {
        return 0;
    }
    WCHAR root[MAX_PATH];
    DWORD type = 0;
    DWORD cb = sizeof(root);
    LSTATUS ls = RegQueryValueExW(hKey, L"RootDir", NULL, &type, (LPBYTE)root, &cb);
    RegCloseKey(hKey);
    if (ls != ERROR_SUCCESS || (type != REG_SZ && type != REG_EXPAND_SZ) || cb < sizeof(WCHAR)) {
        return 0;
    }
    size_t n = cb / sizeof(WCHAR);
    if (n > MAX_PATH) n = MAX_PATH;
    while (n > 0u && (root[n - 1u] == L'\0' || root[n - 1u] == L'\\' || root[n - 1u] == L'/')) n--;
    if (n == 0u || n + 1u >= outChars) return 0;

    size_t pos = 0u;
    for (size_t i = 0u; i < n; i++) out[pos++] = (root[i] == L'/') ? L'\\' : root[i];
    if (rel && rel[0]) {
        while (*rel == L'\\' || *rel == L'/') rel++;
        if (*rel) {
            if (pos + 1u >= outChars) { out[0] = L'\0'; return 0; }
            out[pos++] = L'\\';
            while (*rel) {
                if (pos + 1u >= outChars) { out[0] = L'\0'; return 0; }
                out[pos++] = (*rel == L'/') ? L'\\' : *rel;
                rel++;
            }
        }
    }
    out[pos] = L'\0';
    return 1;
}

#endif /* DADA_PLATFORM_FW_DIR_UM_H */
