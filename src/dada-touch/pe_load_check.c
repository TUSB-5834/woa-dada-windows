/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Read-only image mapping checks and clock correction inside this test WinPE. */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "dada_test_time.h"

static void text(const char *s)
{
    DWORD count = 0, written;
    while (s[count]) count++;
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), s, count, &written, NULL);
    FlushFileBuffers(GetStdHandle(STD_OUTPUT_HANDLE));
}
static void number(DWORD value)
{
    char data[11]; unsigned n = 10;
    data[10] = 0;
    do { data[--n] = (char)('0' + value % 10); value /= 10; } while (value);
    text(data + n);
}
static BOOL guard(void)
{
    WCHAR path[512]; HKEY key;
    const WCHAR expected[] = L"X:\\Windows";
    DWORD bytes = GetWindowsDirectoryW(path, 512);
    if (bytes != 10) return FALSE;
    for (DWORD i = 0; i < bytes; i++) {
        WCHAR a = path[i], b = expected[i];
        if (a >= L'a' && a <= L'z') a -= L'a' - L'A';
        if (b >= L'a' && b <= L'z') b -= L'a' - L'A';
        if (a != b) return FALSE;
    }
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SYSTEM\\CurrentControlSet\\Control\\MiniNT", 0,
                      KEY_READ, &key) != ERROR_SUCCESS) return FALSE;
    RegCloseKey(key); return TRUE;
}
static void image(const WCHAR *path, const char *name)
{
    HANDLE file = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, 0, NULL);
    DWORD error = 0;
    if (file == INVALID_HANDLE_VALUE) error = GetLastError();
    else {
        HANDLE section = CreateFileMappingW(file, NULL, PAGE_READONLY | SEC_IMAGE, 0, 0, NULL);
        if (!section) error = GetLastError();
        else {
            PVOID view = MapViewOfFile(section, FILE_MAP_READ, 0, 0, 0);
            if (!view) error = GetLastError();
            else UnmapViewOfFile(view);
            CloseHandle(section);
        }
        CloseHandle(file);
    }
    text("{\"stage\":\"image-map\",\"image\":\""); text(name);
    text("\",\"error\":"); number(error); text("}\r\n");
}
void mainCRTStartup(void)
{
    if (!guard()) { text("{\"stage\":\"pe-guard\",\"allowed\":false}\r\n"); ExitProcess(10); }
    SYSTEMTIME current, build = DADA_PE_BUILD_TIME;
    FILETIME current_file, build_file;
    GetSystemTime(&current);
    if (!SystemTimeToFileTime(&current, &current_file) || !SystemTimeToFileTime(&build, &build_file)) ExitProcess(11);
    text("{\"stage\":\"pe-clock\",\"originalYear\":"); number(current.wYear);
    BOOL corrected = FALSE; DWORD error = 0;
    if (CompareFileTime(&current_file, &build_file) < 0) {
        corrected = SetSystemTime(&build);
        if (!corrected) error = GetLastError();
    }
    text(",\"corrected\":"); text(corrected ? "true" : "false");
    text(",\"error\":"); number(error); text("}\r\n");
    image(L"X:\\DadaTouch\\old-driver.sys", "r35-original");
    image(L"X:\\DadaTouch\\driver\\dada_touch.sys", "candidate");
    ExitProcess(error ? 12 : 0);
}
