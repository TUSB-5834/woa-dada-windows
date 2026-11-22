#define WIN32_LEAN_AND_MEAN
#include <windows.h>
static WCHAR path[512], native[560];
void mainCRTStartup(void)
{
    DWORD n = GetEnvironmentVariableW(L"DADA_WLAN_LOG", path, 512);
    if (!n || n > 480 || path[0] != '\\' || path[1] != '\\' || path[2] != '?' || path[3] != '\\') ExitProcess(1);
    for (DWORD i=0; i<=n; i++) native[i]=path[i];
    native[1]='?';
    const WCHAR suffix[]=L"\\kernel-stage.bin";
    DWORD i=0; do {native[n+i]=suffix[i];} while(suffix[i++]);
    HKEY key;
    LONG error=RegCreateKeyExW(HKEY_LOCAL_MACHINE,L"SYSTEM\\CurrentControlSet\\Services\\dada_wlan\\Parameters",0,NULL,0,KEY_SET_VALUE,NULL,&key,NULL);
    if(error==ERROR_SUCCESS){error=RegSetValueExW(key,L"TraceFile",0,REG_SZ,(BYTE*)native,(n+i)*sizeof(WCHAR));RegCloseKey(key);}
    ExitProcess(error==ERROR_SUCCESS?0:1);
}
