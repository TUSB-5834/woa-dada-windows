/* Import the pinned public test certificate only inside X:\Windows WinPE. */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <wincrypt.h>
#include "diag_bootstrap_cert.h" /* generated public DER; no private key */

static BOOL output(const char *text)
{
    DWORD size = 0, written;
    HANDLE handle = GetStdHandle(STD_OUTPUT_HANDLE);
    while (text[size]) ++size;
    if (!WriteFile(handle, text, size, &written, NULL) || written != size) return FALSE;
    /* The caller redirects stdout to the guarded ESP log. */
    FlushFileBuffers(handle);
    return TRUE;
}

static BOOL is_pe(void)
{
    HKEY key;
    WCHAR directory[512];
    static const WCHAR expected[] = L"X:\\Windows";
    DWORD length = GetWindowsDirectoryW(directory, 512), index;
    if (length != sizeof(expected) / sizeof(expected[0]) - 1) return FALSE;
    for (index = 0; index < length; ++index) {
        WCHAR actual = directory[index], required = expected[index];
        if (actual >= L'a' && actual <= L'z') actual -= L'a' - L'A';
        if (required >= L'a' && required <= L'z') required -= L'a' - L'A';
        if (actual != required) return FALSE;
    }
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SYSTEM\\CurrentControlSet\\Control\\MiniNT",
                      0, KEY_READ, &key) != ERROR_SUCCESS) return FALSE;
    RegCloseKey(key);
    return TRUE;
}

static DWORD install_public_certificate(void)
{
    static const WCHAR *const names[] = {L"ROOT", L"TrustedPublisher"};
    PCCERT_CONTEXT certificate;
    unsigned index;
    if (!is_pe()) {
        output("{\"stage\":\"pe-guard\",\"allowed\":false,\"certificateStoresModified\":false}\r\n");
        return 10;
    }
    output("{\"stage\":\"pe-guard\",\"allowed\":true}\r\n");
    certificate = CertCreateCertificateContext(X509_ASN_ENCODING | PKCS_7_ASN_ENCODING,
                                               DADA_DIAG_PUBLIC_CERT, sizeof(DADA_DIAG_PUBLIC_CERT));
    if (!certificate) return 11;
    for (index = 0; index < sizeof(names) / sizeof(names[0]); ++index) {
        HCERTSTORE store = CertOpenStore(CERT_STORE_PROV_SYSTEM_W, 0, 0,
                                         CERT_SYSTEM_STORE_LOCAL_MACHINE, names[index]);
        if (!store) { CertFreeCertificateContext(certificate); return 12; }
        if (!CertAddCertificateContextToStore(store, certificate, CERT_STORE_ADD_USE_EXISTING, NULL)) {
            CertCloseStore(store, 0); CertFreeCertificateContext(certificate); return 13;
        }
        CertCloseStore(store, 0);
    }
    CertFreeCertificateContext(certificate);
    output("{\"stage\":\"public-test-certificate\",\"installedInPe\":true,\"privateKeyImported\":false}\r\n");
    return 0;
}

#ifdef DADA_DIAG_BOOTSTRAP_HOST_TEST
int main(void)
{
    return (int)install_public_certificate();
}
#else
void mainCRTStartup(void)
{
    ExitProcess(install_public_certificate());
}
#endif
