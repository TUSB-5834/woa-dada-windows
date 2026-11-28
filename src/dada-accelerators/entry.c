/* Native LLVM uses the same GS initialization and WDF entry order as the WDK. */
#include <ntddk.h>
void __security_init_cookie(void);
DRIVER_INITIALIZE DadaAcceleratorEntry;
#ifdef DADA_KMDF
DRIVER_INITIALIZE FxDriverEntry;
#else
DRIVER_INITIALIZE DriverEntry;
#endif

__declspec(safebuffers)
NTSTATUS DadaAcceleratorEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path)
{
    __security_init_cookie();
#ifdef DADA_KMDF
    return FxDriverEntry(driver, path);
#else
    return DriverEntry(driver, path);
#endif
}
