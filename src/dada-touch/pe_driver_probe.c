/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Configure an owned entry trace and probe only the known touch/WDF services. */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winternl.h>
#include "drv/trace_path.h"
__declspec(dllimport) LONG NTAPI NtLoadDriver(PUNICODE_STRING path);
__declspec(dllimport) LONG NTAPI RtlAdjustPrivilege(ULONG id, BOOLEAN enable, BOOLEAN thread, PBOOLEAN old);

static void text(const char *s)
{
    DWORD bytes = 0, written;
    while (s[bytes]) bytes++;
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), s, bytes, &written, NULL);
    FlushFileBuffers(GetStdHandle(STD_OUTPUT_HANDLE));
}
static void hex(ULONG value)
{
    char data[11] = "0x00000000";
    const char digits[] = "0123456789abcdef";
    for (unsigned i = 0; i < 8; i++) data[9 - i] = digits[(value >> (i * 4)) & 15];
    text(data);
}
static BOOL guard(void)
{
    WCHAR path[512]; HKEY key;
    const WCHAR expected[] = L"X:\\Windows";
    if (GetWindowsDirectoryW(path, 512) != 10) return FALSE;
    for (unsigned i = 0; i < 10; i++) {
        WCHAR a = path[i], b = expected[i];
        if (a >= L'a' && a <= L'z') a -= L'a' - L'A';
        if (b >= L'a' && b <= L'z') b -= L'a' - L'A';
        if (a != b) return FALSE;
    }
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SYSTEM\\CurrentControlSet\\Control\\MiniNT", 0,
                      KEY_READ, &key) != ERROR_SUCCESS) return FALSE;
    RegCloseKey(key); return TRUE;
}
static BOOL setup_flag(void)
{
    const WCHAR *command = GetCommandLineW();
    const WCHAR flag[] = L"--setup";
    for (unsigned i = 0; command[i]; i++) {
        unsigned j = 0;
        while (flag[j] && command[i + j] == flag[j]) j++;
        if (!flag[j] && (!command[i + j] || command[i + j] == L' ')) return TRUE;
    }
    return FALSE;
}
static DWORD setup(void)
{
    WCHAR path[512];
    DWORD length = GetEnvironmentVariableW(L"DADA_TOUCH_LOG", path, 512);
    const WCHAR suffix[] = L"\\kernel-stage.bin";
    if (length + sizeof(suffix) / sizeof(WCHAR) > 512 ||
        !DadaTracePathValid((const uint16_t *)path, length, 0, 0)) return ERROR_INVALID_NAME;
    path[1] = L'?'; /* Win32 \\?\Volume{} -> native \??\Volume{}. */
    for (unsigned i = 0; i < sizeof(suffix) / sizeof(WCHAR); i++) path[length + i] = suffix[i];
    HKEY key; DWORD disposition;
    LONG error = RegCreateKeyExW(HKEY_LOCAL_MACHINE,
        L"SYSTEM\\CurrentControlSet\\Services\\dada_touch\\Parameters", 0, NULL, 0,
        KEY_SET_VALUE, NULL, &key, &disposition);
    if (error != ERROR_SUCCESS) return (DWORD)error;
    error = RegSetValueExW(key, L"TraceFile", 0, REG_SZ, (const BYTE *)path,
                          (length + sizeof(suffix) / sizeof(WCHAR)) * sizeof(WCHAR));
    RegCloseKey(key);
    if (error != ERROR_SUCCESS) return (DWORD)error;
    error = RegCreateKeyExW(HKEY_LOCAL_MACHINE,
        L"SYSTEM\\CurrentControlSet\\Services\\DadaTouchLoaderProbe", 0, NULL, 0,
        KEY_SET_VALUE, NULL, &key, &disposition);
    if (error != ERROR_SUCCESS) return (DWORD)error;
    static const WCHAR image[] = L"\\??\\X:\\DadaTouch\\driver\\dada_loader_probe.sys";
    DWORD type = 1, start = 3;
    error = RegSetValueExW(key, L"ImagePath", 0, REG_EXPAND_SZ, (const BYTE *)image, sizeof(image));
    if (error == ERROR_SUCCESS) error = RegSetValueExW(key, L"Type", 0, REG_DWORD, (const BYTE *)&type, sizeof(type));
    if (error == ERROR_SUCCESS) error = RegSetValueExW(key, L"Start", 0, REG_DWORD, (const BYTE *)&start, sizeof(start));
    RegCloseKey(key);
    if (error != ERROR_SUCCESS) return (DWORD)error;
    error = RegCreateKeyExW(HKEY_LOCAL_MACHINE,
        L"SYSTEM\\CurrentControlSet\\Services\\DadaTouchLoaderProbe\\Parameters", 0, NULL, 0,
        KEY_SET_VALUE, NULL, &key, &disposition);
    if (error != ERROR_SUCCESS) return (DWORD)error;
    error = RegSetValueExW(key, L"TraceFile", 0, REG_SZ, (const BYTE *)path,
                          (length + sizeof(suffix) / sizeof(WCHAR)) * sizeof(WCHAR));
    RegCloseKey(key); return (DWORD)error;
}
static LONG load(const WCHAR *path, const char *name)
{
    unsigned length = 0;
    while (path[length]) length++;
    UNICODE_STRING string = {(USHORT)(length * 2), (USHORT)((length + 1) * 2), (PWSTR)path};
    LONG status = NtLoadDriver(&string);
    text("{\"service\":\""); text(name); text("\",\"ntStatus\":\""); hex((ULONG)status); text("\"}\r\n");
    return status;
}
void mainCRTStartup(void)
{
    if (!guard()) { text("{\"peGuard\":false}\r\n"); ExitProcess(10); }
    if (setup_flag()) {
        DWORD error = setup(); text("{\"traceSetupError\":\""); hex(error); text("\"}\r\n");
        ExitProcess(error ? 11 : 0);
    }
    struct { ULONG length, options; } ci = {8, 0}; ULONG returned;
    LONG ci_status = NtQuerySystemInformation((SYSTEM_INFORMATION_CLASS)103, &ci, sizeof(ci), &returned);
    text("{\"codeIntegrityStatus\":\""); hex((ULONG)ci_status);
    text("\",\"codeIntegrityOptions\":\""); hex(ci.options); text("\"}\r\n");
    BOOLEAN old, ignored;
    LONG status = RtlAdjustPrivilege(10, TRUE, FALSE, &old); /* SeLoadDriverPrivilege */
    text("{\"loadPrivilegeStatus\":\""); hex((ULONG)status); text("\"}\r\n");
    if (status < 0) ExitProcess(12);
    load(L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\DadaTouchLoaderProbe", "native-loader-control");
    load(L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\WdfLdr", "WdfLdr");
    load(L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\Wdf01000", "Wdf01000");
    LONG hid_status = load(L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\mshidkmdf", "mshidkmdf");
    LONG touch_status = load(L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\dada_touch", "dada_touch");
    (VOID)RtlAdjustPrivilege(10, old, FALSE, &ignored);
    ExitProcess(hid_status == 0 || touch_status == 0 ? 2 : 0);
}
