/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Register the pinned original Microsoft catalog only in the test WinPE. */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <wincrypt.h>
#include <wintrust.h>
#include <softpub.h>
#include <mscat.h>
#include "stock_catalog.h"

static const GUID subsystem = DRIVER_ACTION_VERIFY;
static GUID verify_action = WINTRUST_ACTION_GENERIC_VERIFY_V2;
static WINTRUST_DATA trust;
static WINTRUST_CATALOG_INFO member;
static BYTE digest[32];
static WCHAR tag[65];
static char output_buffer[512];
static DWORD used;

static void text(const char *value)
{
    while (*value && used < sizeof(output_buffer)) output_buffer[used++] = *value++;
}

static void number(DWORD value)
{
    char digits[10]; DWORD count = 0;
    do { digits[count++] = (char)('0' + value % 10); value /= 10; } while (value);
    while (count && used < sizeof(output_buffer)) output_buffer[used++] = digits[--count];
}

static void report(const char *stage, DWORD index, DWORD status)
{
    DWORD written;
    used = 0; text("{\"stage\":\""); text(stage); text("\",\"member\":"); number(index);
    text(",\"status\":"); number(status); text("}\r\n");
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), output_buffer, used, &written, NULL);
    FlushFileBuffers(GetStdHandle(STD_OUTPUT_HANDLE));
}

static BOOL is_pe(void)
{
    WCHAR directory[32]; HKEY key;
    if (GetWindowsDirectoryW(directory, 32) != 10) return FALSE;
    const WCHAR expected[] = L"X:\\Windows";
    for (DWORD i = 0; i < 10; i++) {
        WCHAR actual = directory[i], required = expected[i];
        if (actual >= L'a' && actual <= L'z') actual -= L'a' - L'A';
        if (required >= L'a' && required <= L'z') required -= L'a' - L'A';
        if (actual != required) return FALSE;
    }
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SYSTEM\\CurrentControlSet\\Control\\MiniNT",
                      0, KEY_READ, &key) != ERROR_SUCCESS) return FALSE;
    RegCloseKey(key); return TRUE;
}

static DWORD verify_member(HCATADMIN admin, DWORD index)
{
    HANDLE file = CreateFileW(DADA_STOCK_MEMBERS[index].path, GENERIC_READ,
                              FILE_SHARE_READ, NULL, OPEN_EXISTING, 0, NULL);
    if (file == INVALID_HANDLE_VALUE) return GetLastError();
    DWORD bytes = sizeof(digest);
    if (!CryptCATAdminCalcHashFromFileHandle2(admin, file, &bytes, digest, 0)) {
        DWORD error = GetLastError(); CloseHandle(file); return error;
    }
    if (bytes != sizeof(digest)) { CloseHandle(file); return ERROR_INVALID_DATA; }
    static const WCHAR hex[] = L"0123456789ABCDEF";
    for (DWORD i = 0; i < sizeof(digest); i++) {
        if (digest[i] != DADA_STOCK_MEMBERS[index].digest[i]) {
            CloseHandle(file); return ERROR_INVALID_DATA;
        }
        tag[2 * i] = hex[digest[i] >> 4]; tag[2 * i + 1] = hex[digest[i] & 15];
    }
    tag[64] = 0;
    member.cbStruct = sizeof(member); member.pcwszCatalogFilePath = DADA_STOCK_CATALOG_PATH;
    member.pcwszMemberTag = tag; member.pcwszMemberFilePath = DADA_STOCK_MEMBERS[index].path;
    member.hMemberFile = file; member.pbCalculatedFileHash = digest;
    member.cbCalculatedFileHash = sizeof(digest); member.hCatAdmin = admin;
    trust.cbStruct = sizeof(trust); trust.dwUIChoice = WTD_UI_NONE;
    trust.fdwRevocationChecks = WTD_REVOKE_NONE; trust.dwUnionChoice = WTD_CHOICE_CATALOG;
    trust.pCatalog = &member; trust.dwStateAction = WTD_STATEACTION_VERIFY;
    /* Use the local trust chain. Keep offline PE startup independent of URLs. */
    trust.dwProvFlags = WTD_CACHE_ONLY_URL_RETRIEVAL;
    LONG status = WinVerifyTrust(NULL, &verify_action, &trust);
    trust.dwStateAction = WTD_STATEACTION_CLOSE;
    WinVerifyTrust(NULL, &verify_action, &trust);
    CloseHandle(file); return (DWORD)status;
}

void mainCRTStartup(void)
{
    if (!is_pe()) { report("pe-guard", 0, ERROR_ACCESS_DENIED); ExitProcess(1); }
    HCATADMIN admin;
    if (!CryptCATAdminAcquireContext2(&admin, &subsystem, L"SHA256", NULL, 0)) {
        report("catalog-context", 0, GetLastError()); ExitProcess(1);
    }
    for (DWORD i = 0; i < sizeof(DADA_STOCK_MEMBERS) / sizeof(DADA_STOCK_MEMBERS[0]); i++) {
        DWORD status = verify_member(admin, i); report("catalog-member-trust", i, status);
        if (status) { CryptCATAdminReleaseContext(admin, 0); ExitProcess(1); }
    }
    HCATINFO catalog = NULL;
    DWORD status = ERROR_SUCCESS;
    for (DWORD attempt = 0; attempt < 3; attempt++) {
        catalog = CryptCATAdminAddCatalog(admin, DADA_STOCK_CATALOG_PATH, DADA_STOCK_CATALOG_NAME, 0);
        status = catalog ? ERROR_SUCCESS : GetLastError();
        if (status != RPC_S_UNKNOWN_IF || attempt == 2) break;
        Sleep(500);
    }
    report("catalog-registration", 0, status);
    if (catalog) CryptCATAdminReleaseCatalogContext(admin, catalog, 0);
    CryptCATAdminReleaseContext(admin, 0);
    /* Both members have passed WinVerifyTrust. Some WinPE builds omit the
     * catalog RPC interface. Return a distinct result so the test loader can
     * try its preloaded CatRoot catalog; kernel signature checks still decide
     * whether each driver is permitted to load. Trust failures always exit 1. */
    ExitProcess(status == RPC_S_UNKNOWN_IF ? 2 : status ? 1 : 0);
}
