#include "gpu.h"
#include "regs.h"
#include "perf-table.h"
#include "policy.h"
#include "../platform/lock.h"

typedef struct { ULONG Status,Address,Type,Size,MessageSize,Dropped,RxWatermark,TxWatermark,RxRequest,TxRequest,Read,Write; } HFI_QUEUE;
typedef struct { ULONG Version,Size,Offset,Stride,Count,Active; HFI_QUEUE Queue[3]; } HFI_TABLE;
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU) || defined(QCDX_KM_8750)
PDRIVER_OBJECT DadaGpuDriverObject;
#endif
typedef struct {
    WCHAR Name[64];
    PUCHAR Data;
    ULONG Size;
} GPU_FW_CACHE_ENTRY;
static GPU_FW_CACHE_ENTRY g_GpuFwCache[4];
static volatile LONG g_GpuFwCacheLock;
static WCHAR g_GpuUmdFwDir[260];

static BOOLEAN GpuCharEqI(WCHAR a, WCHAR b) {
    if (a >= L'A' && a <= L'Z') a = (WCHAR)(a - L'A' + L'a');
    if (b >= L'A' && b <= L'Z') b = (WCHAR)(b - L'A' + L'a');
    return a == b;
}

static PCWSTR GpuFindSubstrI(PCWSTR haystack, PCWSTR needle) {
    if (!haystack || !needle || !*needle) return NULL;
    for (PCWSTR p = haystack; *p; p++) {
        PCWSTR a = p, b = needle;
        while (*a && *b && GpuCharEqI(*a, *b)) { a++; b++; }
        if (!*b) return p;
    }
    return NULL;
}

VOID GpuSetUmdFirmwareDir(PCWSTR rawDir) {
    g_GpuUmdFwDir[0] = L'\0';
    if (!rawDir || !rawDir[0]) return;
    /* Trim trailing backslashes/whitespace from rawDir */
    SIZE_T len = wcslen(rawDir);
    while (len > 0 && (rawDir[len - 1] == L'\\' || rawDir[len - 1] == L'/' || rawDir[len - 1] == L' ')) {
        len--;
    }
    if (len == 0) return;

    WCHAR tmp[260];
    if (len >= RTL_NUMBER_OF(tmp)) return;
    RtlCopyMemory(tmp, rawDir, len * sizeof(WCHAR));
    tmp[len] = L'\0';

    UNICODE_STRING dst;
    RtlInitEmptyUnicodeString(&dst, g_GpuUmdFwDir, sizeof(g_GpuUmdFwDir));

    /* Normalize X:\Windows\System32\... -> \SystemRoot\System32\...\ so it works on any
     * system drive letter and at earliest boot before DOS drive links. */
    PCWSTR sys32 = GpuFindSubstrI(tmp, L"\\System32\\");
    if (sys32 && tmp[0] != L'\\' && tmp[1] == L':') {
        if (!NT_SUCCESS(RtlAppendUnicodeToString(&dst, L"\\SystemRoot")) ||
            !NT_SUCCESS(RtlAppendUnicodeToString(&dst, sys32)) ||
            !NT_SUCCESS(RtlAppendUnicodeToString(&dst, L"\\"))) {
            g_GpuUmdFwDir[0] = L'\0';
        }
        return;
    }
    if (tmp[0] != L'\\' && tmp[1] == L':') {
        if (!NT_SUCCESS(RtlAppendUnicodeToString(&dst, L"\\??\\")) ||
            !NT_SUCCESS(RtlAppendUnicodeToString(&dst, tmp)) ||
            !NT_SUCCESS(RtlAppendUnicodeToString(&dst, L"\\"))) {
            g_GpuUmdFwDir[0] = L'\0';
        }
        return;
    }
    if (tmp[0] == L'\\') {
        if (!NT_SUCCESS(RtlAppendUnicodeToString(&dst, tmp)) ||
            !NT_SUCCESS(RtlAppendUnicodeToString(&dst, L"\\"))) {
            g_GpuUmdFwDir[0] = L'\0';
        }
    }
}

BOOLEAN GpuBuildUmdFirmwarePath(PCWSTR name, WCHAR *outBuf, SIZE_T outChars) {
    if (!name || !name[0] || !outBuf || outChars < 8 || !g_GpuUmdFwDir[0]) return FALSE;
    UNICODE_STRING dst;
    RtlInitEmptyUnicodeString(&dst, outBuf, (USHORT)(outChars * sizeof(WCHAR)));
    if (!NT_SUCCESS(RtlAppendUnicodeToString(&dst, g_GpuUmdFwDir)) ||
        !NT_SUCCESS(RtlAppendUnicodeToString(&dst, name))) {
        outBuf[0] = L'\0';
        return FALSE;
    }
    return TRUE;
}

VOID GpuFirmwareFreeCache(VOID) {
    while (InterlockedCompareExchange(&g_GpuFwCacheLock, 1, 0) != 0) {}
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_GpuFwCache); i++) {
        if (g_GpuFwCache[i].Data) {
            ExFreePoolWithTag(g_GpuFwCache[i].Data, GPU_TAG);
            g_GpuFwCache[i].Data = NULL;
            g_GpuFwCache[i].Size = 0;
            g_GpuFwCache[i].Name[0] = L'\0';
        }
    }
    InterlockedExchange(&g_GpuFwCacheLock, 0);
}

NTSTATUS GpuFirmware(PCWSTR name,PUCHAR *data,PULONG size) {
    if (!name || !data || !size) return STATUS_INVALID_PARAMETER;
    /* Fast path: serve from NonPagedPool RAM cache so GpuStart() on standby wake
     * NEVER calls ZwCreateFile/NTFS/UFS while storage or Power Manager is resuming. */
    while (InterlockedCompareExchange(&g_GpuFwCacheLock, 1, 0) != 0) {}
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_GpuFwCache); i++) {
        if (g_GpuFwCache[i].Data && _wcsicmp(g_GpuFwCache[i].Name, name) == 0) {
            ULONG cachedSize = g_GpuFwCache[i].Size;
            PUCHAR copy = ExAllocatePool2(POOL_FLAG_NON_PAGED, cachedSize, GPU_TAG);
            if (copy) {
                RtlCopyMemory(copy, g_GpuFwCache[i].Data, cachedSize);
                *data = copy;
                *size = cachedSize;
                InterlockedExchange(&g_GpuFwCacheLock, 0);
                return STATUS_SUCCESS;
            }
            InterlockedExchange(&g_GpuFwCacheLock, 0);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }
    InterlockedExchange(&g_GpuFwCacheLock, 0);

    UNICODE_STRING path;RtlInitUnicodeString(&path,name);
    HANDLE directory = NULL;
    OBJECT_ATTRIBUTES attr;
    IO_STATUS_BLOCK io;HANDLE file = NULL;
    NTSTATUS status = STATUS_OBJECT_NAME_NOT_FOUND;
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU) || defined(QCDX_KM_8750)
    /* Search order:
     *   1. External override directory (\SystemRoot\System32\drivers\dada-gpu\)
     *   2. Adreno UMD extension DriverStore directory (HKR\FirmwareDir / UserModeDriverCompiler)
     *   3. Own KMD DriverStore directory (%13%) fallback */
    {
        WCHAR extBuf[128];
        UNICODE_STRING extPath;
        RtlInitEmptyUnicodeString(&extPath, extBuf, sizeof(extBuf));
        if (NT_SUCCESS(RtlAppendUnicodeToString(&extPath, L"\\SystemRoot\\System32\\drivers\\dada-gpu\\")) &&
            NT_SUCCESS(RtlAppendUnicodeToString(&extPath, name))) {
            InitializeObjectAttributes(&attr, &extPath, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
            status = ZwCreateFile(&file, FILE_GENERIC_READ, &attr, &io, NULL, 0, FILE_SHARE_READ, FILE_OPEN,
                                  FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
        }
    }
    if (!NT_SUCCESS(status)) {
        WCHAR umdBuf[300];
        if (GpuBuildUmdFirmwarePath(name, umdBuf, RTL_NUMBER_OF(umdBuf))) {
            UNICODE_STRING umdPath;
            RtlInitUnicodeString(&umdPath, umdBuf);
            InitializeObjectAttributes(&attr, &umdPath, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
            status = ZwCreateFile(&file, FILE_GENERIC_READ, &attr, &io, NULL, 0, FILE_SHARE_READ, FILE_OPEN,
                                  FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
        }
    }
    if (!NT_SUCCESS(status)) {
        NTSTATUS openStatus = IoGetDriverDirectory(DadaGpuDriverObject, DriverDirectoryImage, 0, &directory);
        if (!NT_SUCCESS(openStatus)) return openStatus;
        InitializeObjectAttributes(&attr,&path,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,directory,NULL);
        status=ZwCreateFile(&file,FILE_GENERIC_READ,&attr,&io,NULL,0,FILE_SHARE_READ,FILE_OPEN,FILE_SYNCHRONOUS_IO_NONALERT|FILE_NON_DIRECTORY_FILE,NULL,0);
        if (directory) ZwClose(directory);
    }
#else
    InitializeObjectAttributes(&attr,&path,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,directory,NULL);
    status=ZwCreateFile(&file,FILE_GENERIC_READ,&attr,&io,NULL,0,FILE_SHARE_READ,FILE_OPEN,FILE_SYNCHRONOUS_IO_NONALERT|FILE_NON_DIRECTORY_FILE,NULL,0);
#endif
    if(!NT_SUCCESS(status))return status;
    FILE_STANDARD_INFORMATION info;
    status=ZwQueryInformationFile(file,&io,&info,sizeof(info),FileStandardInformation);
    if(NT_SUCCESS(status) && (info.EndOfFile.QuadPart<=0 || info.EndOfFile.QuadPart>0x40000))status=STATUS_INVALID_IMAGE_FORMAT;
    if(NT_SUCCESS(status)) {
        *size=(ULONG)info.EndOfFile.QuadPart;*data=ExAllocatePool2(POOL_FLAG_NON_PAGED,*size,GPU_TAG);
        if(!*data)status=STATUS_INSUFFICIENT_RESOURCES;
        else {
            status=ZwReadFile(file,NULL,NULL,NULL,&io,*data,*size,NULL,NULL);
            if(NT_SUCCESS(status) && io.Information!=*size)status=STATUS_END_OF_FILE;
            if(!NT_SUCCESS(status)){ExFreePoolWithTag(*data,GPU_TAG);*data=NULL;}
        }
    }
    ZwClose(file);
    if (NT_SUCCESS(status) && *data && *size) {
        PUCHAR cached = ExAllocatePool2(POOL_FLAG_NON_PAGED, *size, GPU_TAG);
        if (cached) {
            RtlCopyMemory(cached, *data, *size);
            while (InterlockedCompareExchange(&g_GpuFwCacheLock, 1, 0) != 0) {}
            BOOLEAN stored = FALSE;
            for (ULONG i = 0; i < RTL_NUMBER_OF(g_GpuFwCache); i++) {
                if (g_GpuFwCache[i].Data && _wcsicmp(g_GpuFwCache[i].Name, name) == 0) {
                    stored = TRUE;
                    break;
                }
                if (!g_GpuFwCache[i].Data) {
                    SIZE_T nlen = wcslen(name);
                    if (nlen < RTL_NUMBER_OF(g_GpuFwCache[i].Name)) {
                        RtlCopyMemory(g_GpuFwCache[i].Name, name, (nlen + 1) * sizeof(WCHAR));
                        g_GpuFwCache[i].Data = cached;
                        g_GpuFwCache[i].Size = *size;
                        stored = TRUE;
                        cached = NULL;
                    }
                    break;
                }
            }
            InterlockedExchange(&g_GpuFwCacheLock, 0);
            if (cached) ExFreePoolWithTag(cached, GPU_TAG);
        }
    }
    return status;
}
static NTSTATUS Allocate(GPU *g,GPU_BO *bo,ULONG vm,ULONG size,ULONGLONG address) {
    NTSTATUS status=GpuAllocate(bo,size);
    return NT_SUCCESS(status)?GpuMap(g,vm,bo,address):status;
}
static NTSTATUS Load(GPU *g) {
    PUCHAR data=NULL;ULONG size=0;
    NTSTATUS status=GpuFirmware(GPU_FIRMWARE_PATH(L"gen80000_gmu.bin"),&data,&size);
    if(!NT_SUCCESS(status))return status;
    for(ULONG at=0;at<size;) {
        if(size-at<16){status=STATUS_INVALID_IMAGE_FORMAT;break;}
        ULONG *block=(PULONG)(data+at),address=block[0],bytes=block[1];
        at+=16;
        if(bytes>size-at || (bytes|address)&3){status=STATUS_INVALID_IMAGE_FORMAT;break;}
        if(bytes) {
            if(address<0x4000 && bytes<=0x4000-address) {
                for(ULONG i=0;i<bytes/4;i++)Gw(g,REG_A6XX_GMU_CM3_ITCM_START+address/4+i,((PULONG)(data+at))[i]);
            } else if(address>=0x10004000 && address<0x10008000 && bytes<=0x10008000-address) {
                for(ULONG i=0;i<bytes/4;i++)Gw(g,REG_A6XX_GMU_CM3_DTCM_START+(address-0x10004000)/4+i,((PULONG)(data+at))[i]);
            } else if(address>=0x4000 && address<0x1000000 && bytes<=0x1000000-address)
                RtlCopyMemory(g->Cache.Cpu+address-0x4000,data+at,bytes);
            else {status=STATUS_INVALID_IMAGE_FORMAT;break;}
        }
        at+=bytes;
    }
    ExFreePoolWithTag(data,GPU_TAG);KeMemoryBarrier();return status;
}
static VOID Queues(GPU *g) {
    HFI_TABLE *t=(PVOID)g->Hfi.Cpu;
    t->Size=sizeof(*t);t->Offset=6;t->Stride=12;t->Count=t->Active=3;
    for(ULONG i=0;i<3;i++) {
        HFI_QUEUE *q=t->Queue+i;
        q->Status=1;q->Address=(ULONG)g->Hfi.Address+(i+1)*4096;q->Type=0xA00|i;q->Size=1024;
        q->RxWatermark=q->TxWatermark=q->RxRequest=1;
    }
}
static VOID DrainDbgQueue(GPU *g) {
    if(!g || !g->Hfi.Cpu)return;
    volatile HFI_TABLE *t=(PVOID)g->Hfi.Cpu;
    volatile HFI_QUEUE *dbg=t->Queue+2;
    volatile ULONG *in=(PULONG)(g->Hfi.Cpu+12288);
    BOOLEAN drained=FALSE;
    for(ULONG iter=0u;iter<64u;iter++) {
        ULONG r=dbg->Read,w=dbg->Write;
        if(r>=1024u || w>=1024u || r==w)break;
        KeMemoryBarrier();
        ULONG header=in[r],n=(header>>8)&255u,available=(w-r)&1023u;
        ULONG step=(n>=1u && n<=256u && ((n+3u)&~3u)<=available)?((n+3u)&~3u):available;
        if(!step)break;
        g->StartFailDbg0=header;
        g->StartFailDbg1=(n>=2u)?in[(r+1u)&1023u]:0u;
        KeMemoryBarrier();
        dbg->Read=(r+step)&1023u;
        drained=TRUE;
    }
    if(drained && g->Registers && g->Powered && g->Stage>=4) {
        Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,4u); /* HFI_IRQ_DBGQ_MASK = BIT(2) */
    }
}
static NTSTATUS Send(GPU *g,ULONG id,PULONG data,ULONG words) {

    if(!words || words>255)return STATUS_INVALID_PARAMETER;
    DrainDbgQueue(g);
    volatile HFI_TABLE *t=(PVOID)g->Hfi.Cpu;volatile HFI_QUEUE *tx=t->Queue,*rx=t->Queue+1;
    volatile ULONG *out=(PULONG)(g->Hfi.Cpu+4096),*in=(PULONG)(g->Hfi.Cpu+8192);
    ULONG at=tx->Write,space=(tx->Read-at-1)&1023,padded=(words+3)&~3u;
    if(at>=1024 || tx->Read>=1024 || space<padded)return STATUS_DEVICE_BUSY;
    g->Sequence=(g->Sequence+1)%4095;data[0]=(g->Sequence<<20)|(words<<8)|id;
    for(ULONG i=0;i<padded;i++)out[(at+i)&1023]=i<words?data[i]:0xFAFAFAFA;
    KeMemoryBarrier();tx->Write=(at+padded)&1023;Gw(g,REG_A6XX_GMU_HOST2GMU_INTR_SET,1);
    ULONGLONG end=KeQueryInterruptTime()+10000000;
    do {
        DrainDbgQueue(g);
        ULONG r=rx->Read,w=rx->Write;
        if(r>=1024 || w>=1024)return STATUS_DEVICE_PROTOCOL_ERROR;
        if(r!=w) {
            KeMemoryBarrier();
            ULONG header=in[r],n=(header>>8)&255,available=(w-r)&1023;
            if(n<3 || n>20 || ((n+3)&~3u)>available)return STATUS_DEVICE_PROTOCOL_ERROR;
            ULONG original=in[(r+1)&1023],error=in[(r+2)&1023];

            KeMemoryBarrier();rx->Read=(r+n+3)&~3u;rx->Read&=1023;
            Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,1);
            if((header&255)==100)return STATUS_DEVICE_HARDWARE_ERROR;
            if(((header>>16)&15)!=1 || original!=data[0])continue;
            return error?STATUS_DEVICE_PROTOCOL_ERROR:STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(10);
    } while(KeQueryInterruptTime()<end && (!g->Fault || id==33));
    DrainDbgQueue(g);
    return g->Fault?(NTSTATUS)g->Fault:STATUS_IO_TIMEOUT;
}
static NTSTATUS Bandwidth(GPU *g,PULONG bw) {
    ULONG addr=0,aux=0,n=0;NTSTATUS status;
    RtlZeroMemory(bw,160*sizeof(ULONG));
#ifdef QCDX_KM_8750
    /*
     * Keep bw_index = 0 as UNVOTE (0x40000000) EXCLUSIVELY for true GMU Slumber
     * (HFI_H2F_MSG_PREPARE_SLUMBER id=33 right before GMU_CM3_SYSRESET=1).
     * NEVER place UNVOTE at bw_index = 1 while GMU Cortex-M3 is running out of DDR
     * (g->Cache / g->Hfi live in LPDDR5X; dropping GPU DRV 9 DDR vote while GMU is
     * awake causes an instant bus hang when APSS Mode 1 collapses LPDDR5X!).
     */
    ULONG uniqueBw[16];
    ULONG bwCount=1u;
    uniqueBw[0]=0u;
    RtlZeroMemory(g->PerfBwIndex,sizeof(g->PerfBwIndex));
    if(g->PerfCount>1u) {
        for(ULONG p=1u;p<g->PerfCount;p++) {
            ULONG b=g->PerfBw[p]?g->PerfBw[p]:2136718u;
            ULONG idx=0u;
            for(ULONG k=1u;k<bwCount;k++) {
                if(uniqueBw[k]==b){idx=k;break;}
            }
            if(!idx) {
                if(bwCount<16u){idx=bwCount++;uniqueBw[idx]=b;}
                else idx=bwCount-1u;
            }
            g->PerfBwIndex[p]=idx;
        }
    } else {
        uniqueBw[1]=2136718u;
        bwCount=2u;
        g->PerfBwIndex[1]=1u;
    }
    g->BwCount=bwCount;
    bw[1]=bwCount;
#else
    bw[1]=g->PerfCount?g->PerfCount:2;
#endif
    bw[2]=1;bw[3]=3;bw[4]=1;
    status=GpuDb(g,"CN0",&addr,&aux,&n);
    if(!NT_SUCCESS(status))return status;
    bw[6]=addr;bw[12]=0x40000000;bw[18]=0x60000001;
    static const PCSTR names[]={"SH0","MC0","ACV"};
    ULONG units[3],widths[3],vcd[3];
    for(ULONG i=0;i<3;i++) {
        status=GpuDb(g,names[i],&addr,&aux,&n);if(!NT_SUCCESS(status) || n<8)return STATUS_DEVICE_CONFIGURATION_ERROR;
        bw[24+i]=addr;units[i]=GpuRead(g->Db,aux);
        ULONG tail=GpuRead(g->Db,aux+4);widths[i]=tail&65535;vcd[i]=(tail>>16)&255;
        if(!units[i] && i<2)return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    for(ULONG i=0;i<3;i++) {
        ULONG commit=i==2 || vcd[i]!=vcd[i+1]?0x40000000:0;
        bw[32+i]=commit;if(commit)bw[5]|=1u<<i;
#ifdef QCDX_KM_8750
        for(ULONG j=1;j<bw[1];j++) {
            ULONG bandwidth=uniqueBw[j];
#else
        for(ULONG j=1;j<bw[1];j++) {
            ULONG bandwidth=g->PerfCount?g->PerfBw[j]:2136718;
#endif
            if(i==2) {
                ULONG acvVote=bandwidth>=10687500u?4u:0u;
                bw[32+j*8+i]=acvVote?(commit|0x20000000u|acvVote):commit;
            } else {
                ULONGLONG peak=(ULONGLONG)bandwidth*widths[i]*1000/((i?4:16)*units[i]);
                ULONG vote=(ULONG)min(max(peak,1),0x3FFF);
                bw[32+j*8+i]=commit|0x20000000|(vote<<14)|vote;
            }
        }
    }
    return STATUS_SUCCESS;
}
static NTSTATUS AcdPower(VOID) {
    PHYSICAL_ADDRESS address;address.QuadPart=0x0C300000;
    PUCHAR qmp=MmMapIoSpaceEx(address,0x400,PAGE_READWRITE|PAGE_NOCACHE);
    address.QuadPart=0x00406000;
    PUCHAR ipcc=MmMapIoSpaceEx(address,4096,PAGE_READWRITE|PAGE_NOCACHE);
    NTSTATUS status=STATUS_INSUFFICIENT_RESOURCES;
    PLATFORM_LOCK_GUARD guard={0};
    BOOLEAN locked=FALSE;
    if(!qmp || !ipcc)goto done;
    status=PlatformLockAcquire(&guard,FALSE);
    if(!NT_SUCCESS(status))goto done;
    locked=TRUE;
    status=STATUS_DEVICE_CONFIGURATION_ERROR;
    ULONG mailbox=GpuRead(qmp,0x38);
    if(GpuRead(qmp,0)!=0x4D41494C || GpuRead(qmp,4)!=1 || GpuRead(qmp,0x34)<68 || mailbox>0x400-68)goto done;
    if(!(GpuRead(qmp,0x24)==0xFFFF && GpuRead(qmp,0x28)==0xFFFF && GpuRead(qmp,0x2C)==0xFFFF &&
         GpuRead(qmp,0x14)==0xFFFF && GpuRead(qmp,0x18)==0xFFFF && GpuRead(qmp,0x30)==0xFFFF)) {
        GpuWrite(qmp,0x10,GpuRead(qmp,0x0C));GpuWrite(qmp,0x24,0xFFFF);GpuWrite(ipcc,0x0C,0);
        status=GpuPoll(qmp,0x28,MAXULONG,0xFFFF,1000000);if(!NT_SUCCESS(status))goto done;
        GpuWrite(qmp,0x2C,0xFFFF);GpuWrite(ipcc,0x0C,0);
        status=GpuPoll(qmp,0x14,MAXULONG,0xFFFF,1000000);if(!NT_SUCCESS(status))goto done;
        GpuWrite(qmp,0x18,0xFFFF);GpuWrite(ipcc,0x0C,0);
        status=GpuPoll(qmp,0x30,MAXULONG,0xFFFF,1000000);if(!NT_SUCCESS(status))goto done;
    }
    status=GpuPoll(qmp,mailbox,MAXULONG,0,1000000);if(!NT_SUCCESS(status))goto done;
    const CHAR message[64]="{class: gpu, res: acd, val: 1}";
    for(ULONG i=0;i<sizeof(message)/4;i++){ULONG word;RtlCopyMemory(&word,message+i*4,4);GpuWrite(qmp,mailbox+4+i*4,word);}
    GpuWrite(qmp,mailbox,sizeof(message));GpuRead(qmp,mailbox);GpuWrite(ipcc,0x0C,0);
    status=GpuPoll(qmp,mailbox,MAXULONG,0,1000000);
done:
    if(locked)PlatformLockRelease(&guard);
    if(ipcc)MmUnmapIoSpace(ipcc,4096);
    if(qmp)MmUnmapIoSpace(qmp,0x400);
    return status;
}
static NTSTATUS Configure(GPU *g) {
    PHYSICAL_ADDRESS fuseAddress;fuseAddress.QuadPart=0x221c8000;
    PUCHAR fuse=MmMapIoSpaceEx(fuseAddress,4096,PAGE_READONLY|PAGE_NOCACHE);
    if(!fuse)return STATUS_INSUFFICIENT_RESOURCES;
    g->SpeedBin=GpuRead(fuse,0x138)&511;MmUnmapIoSpace(fuse,4096);
    ULONG mask=GpuSpeedMask(g->SpeedBin);if(!mask)return STATUS_NOT_SUPPORTED;
    ULONG cx=0,addr=0,aux=0,n=0;
    NTSTATUS status=GpuArc(g,"cx.lvl","mx.lvl",64,&cx);
    if(NT_SUCCESS(status))status=GpuDb(g,"mx.lvl",&addr,&aux,&n);
    if(!NT_SUCCESS(status))return status;
    ULONG perf[64]={0,0,1,0,3,0,0xFFFFFFFF,0},acd[37]={0,1,0,1,0};g->PerfCount=1;
    for(ULONG i=0;i<RTL_NUMBER_OF(GpuOpps);i++)if(GpuOpps[i].Mask&mask) {
        const GPU_OPP *opp=GpuOpps+i;ULONG gx=0,mxindex=MAXULONG;
        status=GpuArc(g,"gfx.lvl","gmxc.lvl",opp->Level,&gx);if(!NT_SUCCESS(status))return status;
        for(ULONG j=0;j<n/2;j++) {
            USHORT v=(USHORT)(GpuRead(g->Db,(aux+j*2)&~3u)>>(((aux+j*2)&3)*8));
            if(v>=opp->Level){mxindex=j;break;}
        }
        if(mxindex==MAXULONG || g->PerfCount>=GPU_PERF_LEVELS)return STATUS_NOT_SUPPORTED;
        ULONG index=g->PerfCount++,at=5+index*3;
        perf[at]=gx;perf[at+1]=0xFFFC000|(mxindex<<8)|255;perf[at+2]=opp->Khz;
        g->PerfKhz[index]=opp->Khz;g->PerfBw[index]=opp->Bandwidth;
        if(opp->Acd){acd[2]|=1u<<index;acd[5+acd[4]++]=opp->Acd;}
    }
#ifdef QCDX_KM_8750
    g->DownSamples=g->CoolingBand=0;
    g->CoolingLast=0;
    g->GpuUtilPct=0;
    g->ClxStatus=0;
    g->IfpcArmed=0;
    g->IfpcActive=0;
#else
    g->MaxKhz=g->FixedKhz=g->DownSamples=g->CoolingBand=0;
#endif
    perf[3]=g->PerfCount;ULONG at=5+g->PerfCount*3;
    perf[at++]=2;perf[at++]=2;perf[at++]=0;perf[at++]=0;perf[at++]=cx;perf[at++]=500000;
    status=Send(g,15,perf,at);if(!NT_SUCCESS(status))return status;
    ULONG bw[160];status=Bandwidth(g,bw);if(!NT_SUCCESS(status))return status;
    status=Send(g,3,bw,RTL_NUMBER_OF(bw));if(!NT_SUCCESS(status))return status;
    if(acd[2]) {
        static volatile LONG sAcdQmpDone=0;
        if(InterlockedCompareExchange(&sAcdQmpDone,0,0)==0) {
            status=AcdPower();
            if(!NT_SUCCESS(status))return status;
            InterlockedExchange(&sAcdQmpDone,1);
        }
        ULONG feature[]={0,12,1,0};status=Send(g,11,feature,RTL_NUMBER_OF(feature));if(!NT_SUCCESS(status))return status;
        status=Send(g,7,acd,RTL_NUMBER_OF(acd));if(!NT_SUCCESS(status))return status;
#ifdef QCDX_KM_8750
        /* Match Xiaomi 15 Android gen8_hfi_send_acd_feature_ctrl post-table SET_VALUE(0x70, 0x2C). */
        ULONG acdVal[]={0,0x70u,0x2Cu,0};
        if(NT_SUCCESS(Send(g,13,acdVal,RTL_NUMBER_OF(acdVal))))g->ClxStatus|=4u;
#endif
    }
#ifdef QCDX_KM_8750
    /*
     * Enable GMU CLX (Feature 21 + Gen8 14-word threshold table msg 8), matching
     * Xiaomi 15 Android msm_kgsl.ko gen8_hfi_send_clx_feature_ctrl. Non-fatal if
     * firmware declines so boot stays resilient. Skip on fallback TDR retries.
     */
    if(g->ResetRetryAttempt==0u) {
        ULONG clxFeat[]={0,21u,1u,0};
        if(NT_SUCCESS(Send(g,11,clxFeat,RTL_NUMBER_OF(clxFeat)))) {
            g->ClxStatus|=1u;
            ULONG clxTbl[]={
                0,0x00020001u,0x31370000u,0,0,1u,0,100u,
                0x30770000u,0,0,1u,0,50u
            };
            if(NT_SUCCESS(Send(g,8,clxTbl,RTL_NUMBER_OF(clxTbl))))g->ClxStatus|=2u;
        }
    }
    /*
     * Enable GMU IFPC (Feature 9 + hysteresis in 19.2 MHz XO ticks, default 0x1680 = 300 us),
     * matching Xiaomi 15 Android msm_kgsl.ko gen8_hfi_send_ifpc_feature_ctrl (0x5d048).
     * On fallback TDR retries, explicitly disable IFPC (Feature 9 = 0) so GMU boots safely.
     */
    if(g->EnableIfpc!=0u && g->ResetRetryAttempt==0u) {
        /* 0xEA60 = 60,000 XO ticks @ 19.2 MHz = 3.125 ms: keeps 100% idle IFPC power savings
         * while eliminating mid-frame GX collapse/wake thrashing during 120 Hz desktop/3D bursts. */
        ULONG hyst=g->IfpcHyst?g->IfpcHyst:0xEA60u;
        if(hyst<0x0F00u)hyst=0x0F00u;
        if(hyst>0xFFFFu)hyst=0xFFFFu;
        ULONG ifpcFeat[]={0,9u,1u,hyst};
        if(NT_SUCCESS(Send(g,11,ifpcFeat,RTL_NUMBER_OF(ifpcFeat)))) {
            g->IfpcArmed=1u;
            g->ClxStatus|=8u;
        }
    } else if(g->ResetRetryAttempt>0u) {
        ULONG ifpcOff[]={0,9u,0u,0u};
        (VOID)Send(g,11,ifpcOff,RTL_NUMBER_OF(ifpcOff));
    }
#endif
    ULONG start[]={0,0};status=Send(g,14,start,2);
#ifdef QCDX_KM_8750
    /* On fallback TDR retries, send HFI_MSG_START (10) before the initial DCVS vote
     * (matching AuxiliaryOS a8xx-gmu.c hfi_start sequence). */
    if(NT_SUCCESS(status) && g->ResetRetryAttempt>0u) {
        status=Send(g,10,start,1);
        if(NT_SUCCESS(status))g->GmuStartNotified=TRUE;
    }
    /* Match Xiaomi 15 gen8_hfi_start (0x5d538 -> 0x5d558) + gen8_gpu_boot (0x5a868 -> 0x5a888):
     * set initial DCVS vote here; HFI_MSG_START (10) and GMU power counters run in
     * GpuGmuNotifyGpuStart() right after OOB_BOOT_SLUMBER is acquired in Core(). */
    if(NT_SUCCESS(status))status=GpuSetFrequency(g,1);
#else
    if(NT_SUCCESS(status))status=Send(g,10,start,1);
    if(NT_SUCCESS(status))status=GpuSetFrequency(g,1);
    if(NT_SUCCESS(status)) {
        Gw(g,REG_A6XX_GPU_GMU_AO_GPU_CX_BUSY_MASK,0xff000000u);
        Gw(g,REG_A6XX_GMU_POWER_COUNTER_SELECT_0,(Gr(g,REG_A6XX_GMU_POWER_COUNTER_SELECT_0)&~255u)|32u);
        Gw(g,REG_A6XX_GMU_POWER_COUNTER_ENABLE,1u);
        g->PerfLast=KeQueryInterruptTime();g->BusyLast=((ULONGLONG)Gr(g,0x1fca1)<<32)|Gr(g,0x1fca0);
    }
#endif
    return status;
}
#ifdef QCDX_KM_8750
NTSTATUS GpuGmuNotifyGpuStart(GPU *g) {
    ULONG start[]={0,0};
    NTSTATUS status=STATUS_SUCCESS;
    if(!g->GmuStartNotified) {
        status=Send(g,10,start,1);
        if(NT_SUCCESS(status))g->GmuStartNotified=TRUE;
    }
    if(NT_SUCCESS(status)) {
        Gw(g,REG_A6XX_GPU_GMU_AO_GPU_CX_BUSY_MASK,0xff000000u);
        Gw(g,REG_A6XX_GMU_POWER_COUNTER_SELECT_0,(Gr(g,REG_A6XX_GMU_POWER_COUNTER_SELECT_0)&~255u)|32u);
        /* Match Xiaomi 15 Android gen8_start (0x51980): select XOCLK_4 = 4 (hardware IFPC collapse count). */
        Gw(g,REG_A6XX_GMU_POWER_COUNTER_SELECT_1,4u);
        Gw(g,REG_A6XX_GMU_POWER_COUNTER_ENABLE,1u);
        g->PerfLast=KeQueryInterruptTime();g->BusyLast=((ULONGLONG)Gr(g,0x1fca1)<<32)|Gr(g,0x1fca0);
    }
    return status;
}
#endif
NTSTATUS GpuSetFrequency(GPU *g,ULONG index) {
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL || !index || index>=g->PerfCount)return STATUS_INVALID_PARAMETER;
#ifdef QCDX_KM_8750
    ULONG bwIdx=(g->PerfBwIndex[index]>=1u && g->PerfBwIndex[index]<g->BwCount)?g->PerfBwIndex[index]:1u;
    ULONG message[]={0,1,index,bwIdx};
#else
    ULONG message[]={0,1,index,index};
#endif
    NTSTATUS status=Send(g,30,message,4);

    if(NT_SUCCESS(status)){
        g->PerfIndex=index;
#ifdef QCDX_KM_8750
        InterlockedExchange(&g->StandbyBwZero,0);
#endif
    }
    return status;
}
LONG GpuTemperature(GPU *g) {
    LONG temperature=MINLONG;
    if(g->Thermal)for(ULONG i=1;i<=8;i++) {
        ULONG raw=GpuRead(g->Thermal,0xA0+i*4);LONG value=((LONG)(raw<<20))>>20;
        if((raw&(1u<<21)) && value>=-400)temperature=max(temperature,value);
    }
    return temperature;
}
#ifdef QCDX_KM_8750
LONG GpuCpuTemperature(GPU *g,LONG *perfMaxOut,LONG *primeMaxOut) {
    LONG domainMax[2]={MINLONG,MINLONG};
    static const ULONG kMaxSensor[2]={14u,6u};
    for(ULONG d=0;d<2;d++) {
        if(!g->CpuThermal[d])continue;
        for(ULONG i=1;i<=kMaxSensor[d];i++) {
            ULONG raw=GpuRead(g->CpuThermal[d],0xA0+i*4);
            LONG value=((LONG)(raw<<20))>>20;
            if(raw!=MAXULONG && (raw&(1u<<21)) && value>=-400 && value<=2000)
                domainMax[d]=max(domainMax[d],value);
        }
    }
    if(perfMaxOut)*perfMaxOut=domainMax[0];
    if(primeMaxOut)*primeMaxOut=domainMax[1];
    return max(domainMax[0],domainMax[1]);
}
#endif
static VOID GovernLocked(GPU *g) {
    if(!g->Online || !g->PerfCount || g->Fault)return;
    DrainDbgQueue(g);
    ULONGLONG now=KeQueryInterruptTime(),elapsed=now-g->PerfLast;
    if(elapsed<200000)return;
    ULONG high,low;do{high=Gr(g,0x1fca1);low=Gr(g,0x1fca0);}while(high!=Gr(g,0x1fca1));
    ULONGLONG busy=((ULONGLONG)high<<32)|low,delta=busy>=g->BusyLast?busy-g->BusyLast:0,ticks=elapsed*192/100;
    g->PerfLast=now;g->BusyLast=busy;
    ULONG utilization=delta>=ticks?100:(ULONG)(delta*100/ticks);
#ifdef QCDX_KM_8750
    g->GpuUtilPct=utilization;
    if(g->PerfIndex<GPU_PERF_LEVELS) {
        InterlockedExchangeAdd64(&g->FreqResidency[g->PerfIndex],(LONG64)ticks);
    }
    ULONGLONG busyTicks=delta<ticks?delta:ticks;
    InterlockedExchangeAdd64(&g->PowerActiveTicks,(LONG64)busyTicks);
    InterlockedExchangeAdd64(&g->PowerIdleTicks,(LONG64)(ticks-busyTicks));
    InterlockedExchange(&g->IfpcCount,(LONG)Gr(g,REG_A6XX_GMU_POWER_COUNTER_XOCLK_4_L));
#endif
    LONG temperature=GpuTemperature(g);
    ULONG maximum=g->PerfCount-1;
    if(g->MaxKhz)while(maximum>1 && g->PerfKhz[maximum]>g->MaxKhz)maximum--;
    KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);
#ifdef QCDX_KM_8750
    ULONGLONG completed=GpuTotalCompletedFences(g);
    BOOLEAN pending=!GpuAllRingsIdle(g);
#else
    ULONGLONG completed=g->Memory.Cpu?*(volatile ULONGLONG *)g->Memory.Cpu:0;
    BOOLEAN pending=g->Submitted>completed;
#endif
    ULONGLONG lastSubmit=g->LastSubmitTime;
    KeReleaseSpinLock(&g->RingLock,old);
    if(!pending)g->PendingSince=0;
    else if(!g->PendingSince || completed!=g->PendingCompleted)g->PendingSince=now;
    g->PendingCompleted=completed;
#ifdef QCDX_KM_8750
    BOOLEAN slow=pending && g->PendingSince && now-g->PendingSince>=400000;
#else
    BOOLEAN slow=pending && g->PendingSince && now-g->PendingSince>=200000;
#endif
#ifdef QCDX_KM_8750
    BOOLEAN active=pending || (lastSubmit && now>=lastSubmit && (now-lastSubmit)<2500000ULL);
    if(!active && utilization<=2u) {
        g->SmoothUtilPct=utilization;
    } else if(g->SmoothUtilPct==0u && utilization>2u) {
        g->SmoothUtilPct=utilization;
    } else {
        g->SmoothUtilPct=(g->SmoothUtilPct*3u+utilization+2u)/4u;
    }
    ULONG maxBand=g->PerfCount>2?g->PerfCount-2:0;
    if(temperature!=MINLONG) {
        ULONG targetDeciC=g->ThermalTargetDeciC?g->ThermalTargetDeciC:1100u;
        ULONG emergDeciC=g->ThermalEmergDeciC?g->ThermalEmergDeciC:1180u;
        ULONG floorBand=maxBand;
        if(g->ThermalFloorKhz) {
            ULONG floorIdx=GpuChooseLevel(g->PerfKhz,g->PerfCount-1,g->ThermalFloorKhz);
            floorBand=(g->PerfCount-1>floorIdx)?(g->PerfCount-1-floorIdx):0u;
            if(floorBand>maxBand)floorBand=maxBand;
        }
        g->CoolingBand=GpuStepWiseCooling(g->CoolingBand,maxBand,floorBand,temperature,
                                          (int)targetDeciC,(int)emergDeciC,now,&g->CoolingLast);
    }
    ULONG thermalMax=(g->PerfCount-1>g->CoolingBand)?(g->PerfCount-1-g->CoolingBand):1u;
    if(maximum>thermalMax)maximum=thermalMax;
    if(g->EnableSmartDvfs && g->CpuThermalTargetDeciC) {
        LONG cpuT=GpuCpuTemperature(g,NULL,NULL);
        ULONG cpuFloorKhz=g->CpuAssistFloorKhz?g->CpuAssistFloorKhz:660000u;
        ULONG cpuFloorIdx=GpuChooseLevel(g->PerfKhz,g->PerfCount-1,cpuFloorKhz);
        ULONG cpuFloorBand=(g->PerfCount-1>cpuFloorIdx)?(g->PerfCount-1-cpuFloorIdx):0u;
        if(cpuFloorBand>maxBand)cpuFloorBand=maxBand;
        g->CpuAssistBand=GpuCpuSharedCooling8750(g->CpuAssistBand,maxBand,cpuFloorBand,
                                                 (int)cpuT,(int)g->CpuThermalTargetDeciC,
                                                 g->SmoothUtilPct,now,&g->CpuAssistLast);
        ULONG cpuMax=(g->PerfCount-1>g->CpuAssistBand)?(g->PerfCount-1-g->CpuAssistBand):1u;
        if(maximum>cpuMax)maximum=cpuMax;
    } else {
        g->CpuAssistBand=0u;
    }
#else
    if(temperature!=MINLONG)g->CoolingBand=GpuCoolingBand(g->CoolingBand,temperature);
    ULONG limit=GpuCoolingKhz(g->CoolingBand);
    if(limit)while(maximum>1 && g->PerfKhz[maximum]>limit)maximum--;
#endif
    if(temperature==MINLONG)maximum=1;
#ifdef QCDX_KM_8750
    BOOLEAN hold=g->RaisedAt && now>=g->RaisedAt && (now-g->RaisedAt)<1000000ULL && active &&
                 (g->SmoothUtilPct>=25u || utilization>=25u);
    ULONG target=g->FixedKhz?GpuChooseLevel(g->PerfKhz,maximum,g->FixedKhz):
        (g->EnableSmartDvfs?
            GpuSmartDemand8750(g->PerfKhz,g->PerfIndex,utilization,g->SmoothUtilPct,
                               maximum,g->SmartDvfsTargetPct?g->SmartDvfsTargetPct:68u,slow,hold):
            GpuResponsiveDemand(g->PerfKhz,g->PerfIndex,utilization,maximum,slow,hold));
    target=g->FixedKhz?target:
        GpuDelayDown8750(target,g->PerfIndex,utilization,g->SmoothUtilPct,maximum,active,&g->DownSamples);
#else
    BOOLEAN hold=g->RaisedAt && now-g->RaisedAt<1000000 &&
        (pending || (lastSubmit && now-lastSubmit<=2000000));
    ULONG target=g->FixedKhz?GpuChooseLevel(g->PerfKhz,maximum,g->FixedKhz):
        GpuResponsiveDemand(g->PerfKhz,g->PerfIndex,utilization,maximum,slow,hold);
    target=GpuDelayDown(target,g->PerfIndex,utilization,maximum,&g->DownSamples);
#endif
#ifdef QCDX_KM_8750
    BOOLEAN displayGated=(InterlockedCompareExchange(&g->DisplayGated,0,0)!=0);
    BOOLEAN wasStandbyBw=(InterlockedCompareExchange(&g->StandbyBwZero,0,0)!=0);
    if(displayGated && !pending) {
        if(wasStandbyBw)return;
        if(!active) {
            /* Drop to OPP 1 (PerfIndex=1, bw_index=1) while display is gated off. */
            if(g->PerfIndex==1u) {
                InterlockedExchange(&g->StandbyBwZero,1);
                return;
            }
            ULONG msg[]={0u,1u,1u,1u};
            if(NT_SUCCESS(Send(g,30,msg,4))) {
                g->PerfIndex=1u;
                InterlockedExchange(&g->StandbyBwZero,1);
            }
            return;
        }
    }
    if(wasStandbyBw && !pending && !active)return;
    if(target!=g->PerfIndex || wasStandbyBw) {
#else
    if(target!=g->PerfIndex) {
#endif
        ULONG previous=g->PerfIndex;
        NTSTATUS status=GpuSetFrequency(g,target);
        if(status==STATUS_IO_TIMEOUT && !g->Fault) {
            DrainDbgQueue(g);
            LARGE_INTEGER retryDelay;
            retryDelay.QuadPart=-50000LL; /* 5 ms */
            KeDelayExecutionThread(KernelMode,FALSE,&retryDelay);
            status=GpuSetFrequency(g,target);
        }
        if(!NT_SUCCESS(status))g->Fault=(ULONG)status;
        else if(target>previous)g->RaisedAt=now;
    }
}
VOID GpuGovern(GPU *g) {
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    GovernLocked(g);
    KeReleaseMutex(&g->PowerLock,FALSE);
}
NTSTATUS GpuGmuStart(GPU *g) {

    /* Assert FAL/FALNEXT before RSCC wake so a kexec-retained RSCC/GMU state wakes cleanly. */
    Gw(g,REG_A8XX_GPU_GMU_CX_GMU_CX_FALNEXT_INTF,1);
    Gw(g,REG_A8XX_GPU_GMU_CX_GMU_CX_FAL_INTF,1);
    if(GpuRead(g->Registers,0x50010)&(1u<<16)) {
        Gw(g,REG_A6XX_GMU_RSCC_CONTROL_REQ,2);
        NTSTATUS status=GpuPoll(g->Registers,REG_A6XX_GMU_RSCC_CONTROL_ACK*4,2,2,100000);
        if(!NT_SUCCESS(status)) {
            g->StartFailSubStage=0x30u;
            g->StartFailReg0=GpuRead(g->Registers,0x50010);
            g->StartFailReg1=GpuRead(g->Registers,REG_A6XX_GMU_RSCC_CONTROL_ACK*4);
        }
        if(NT_SUCCESS(status)) {
            status=GpuPoll(g->Registers,0x50404,MAXULONG,0,100000);
            if(!NT_SUCCESS(status)) {
                g->StartFailSubStage=0x31u;
                g->StartFailReg0=GpuRead(g->Registers,0x50010);
                g->StartFailReg1=GpuRead(g->Registers,0x50404);
            }
        }
        Gw(g,REG_A6XX_GMU_RSCC_CONTROL_REQ,0);
        if(!NT_SUCCESS(status))return status;
    }
    Gw(g,REG_A6XX_GMU_AHB_FENCE_STATUS_CLR,7);Gw(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL,0);
    NTSTATUS status=Allocate(g,&g->Cache,1,0xFFC000,0x4000);

    if(NT_SUCCESS(status))status=Allocate(g,&g->Dummy,1,0x4000,0x60000000);
    if(NT_SUCCESS(status))status=Allocate(g,&g->Debug,1,0x7000,0x60400000);
    if(NT_SUCCESS(status))status=Allocate(g,&g->Log,1,0x4000,0x60004000);
    if(NT_SUCCESS(status))status=Allocate(g,&g->Hfi,1,0x4000,0x60008000);
    if(!NT_SUCCESS(status)){g->StartFailSubStage=0x36u;return status;}
    Queues(g);status=Load(g);if(!NT_SUCCESS(status)){g->StartFailSubStage=0x37u;return status;}
    ULONG bw[160];status=Bandwidth(g,bw);if(!NT_SUCCESS(status)){g->StartFailSubStage=0x38u;return status;}
    status=GpuRscWrite(g,bw[6],bw[18]);
    if(!NT_SUCCESS(status)){g->StartFailSubStage=0x32u;g->StartFailReg0=bw[6];g->StartFailReg1=bw[18];return status;}
    for(ULONG i=0;i<2 && NT_SUCCESS(status);i++) {
        status=GpuRscWrite(g,bw[24+i],bw[40+i]);
        if(!NT_SUCCESS(status)){g->StartFailSubStage=0x32u+(i+1u);g->StartFailReg0=bw[24+i];g->StartFailReg1=bw[40+i];return status;}
    }
#ifdef QCDX_KM_8750
    /* Match Xiaomi 15 Android gen8_gmu_register_config (0x576fc): initialize GMU_PWR_COL_STATE = 0xF. */
    Gw(g,REG_A8XX_GMU_PWR_COL_STATE,0xFu);
#endif
    Gw(g,REG_A8XX_GPU_GMU_CX_GMU_CX_FALNEXT_INTF,1);
    Gw(g,REG_A8XX_GPU_GMU_CX_GMU_CX_FAL_INTF,1);
    Gw(g,REG_A6XX_GMU_CM3_SYSRESET,1);Gw(g,REG_A6XX_GMU_CM3_FW_INIT_RESULT,0);
    Gw(g,REG_A6XX_GMU_CM3_BOOT_CONFIG,2);
    Gw(g,REG_A6XX_GMU_HFI_QTBL_ADDR,(ULONG)g->Hfi.Address);Gw(g,REG_A6XX_GMU_HFI_QTBL_INFO,1);
#ifdef QCDX_KM_8750
    /* Match Linux mainline a6xx_gmu.c (A8xx) & qcdxkm8480.sys A8xx (0x14079252c):
     * BIT(31) | (0x32 << 18) | 0x8C0 = 0x80C808C0 -> fence range [0x8C0..0x8CC] covering
     * CP_CONTEXT_SWITCH_CNTL (0x8C0) through CP_CONTEXT_SWITCH_LEVEL_STATUS (0x8CB).
     * Note: 0x80C808A0 (A7xx lower=0x8A0) only covered [0x8A0..0x8AC], leaving 0x8C3 outside
     * FENCE_RANGE_0 and causing FENCE_ERR storms without waking GX on multi-ring preemption. */
    Gw(g,REG_A6XX_GMU_AHB_FENCE_RANGE_0,0x80C808C0u);
#else
    Gw(g,REG_A6XX_GMU_AHB_FENCE_RANGE_0,0x80C808C0);
#endif
    Gw(g,REG_A6XX_GMU_CM3_CFG,0x4052);
    Gw(g,REG_A8XX_GMU_GENERAL_10,0x8000100);
    Gw(g,REG_A8XX_GMU_GENERAL_8,(ULONG)g->Log.Address|3);Gw(g,REG_A8XX_GMU_GENERAL_9,0);
    /* GMU_GENERAL_11 holds the Virtual Register Bank (VRB) IOVA and survives GMU reset & kexec.
     * After hot-booting from Android (msm_kgsl.ko -> kexec -> AuxOS -> Windows), stale Android
     * VRB IOVA causes GMU CM3 SMMU fault/timeout on HFI_H2F_MSG_CORE_FW_START (seq=9). Always zero it. */
    Gw(g,REG_A8XX_GMU_GENERAL_11,0);
    for(ULONG i=0;i<4;i++)Gw(g,REG_A6XX_GBIF_QSB_SIDE0+i,0x71E20);
    Gw(g,REG_A8XX_GBIF_CX_CONFIG,0x20023000);Gw(g,REG_A6XX_GMU_MRC_GBIF_QOS_CTRL,0x33);
    /* Clear any bus halt preserved across a retained CX GDSC / kexec. */
    Gw(g,REG_A6XX_GBIF_HALT,0);
    Gw(g,REG_A6XX_GMU_SYS_BUS_CONFIG,1);Gw(g,REG_A6XX_GMU_ICACHE_CONFIG,1);Gw(g,REG_A6XX_GMU_DCACHE_CONFIG,1);
    Gw(g,REG_A6XX_GMU_AO_HOST_INTERRUPT_CLR,0xFFFFFFFF);
    Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,0xFFFFFFFF);
    KeMemoryBarrier();
    Gw(g,REG_A6XX_GMU_CM3_SYSRESET,0);
    g->GmuResetReleased=TRUE;
    ULONGLONG end=KeQueryInterruptTime()+1000000;
    do {
        if(g->Fault)return (NTSTATUS)g->Fault;
        if((Gr(g,REG_A6XX_GMU_CM3_FW_INIT_RESULT)&0x1FF)==0x100)break;
        LARGE_INTEGER delay;delay.QuadPart=-1000;KeDelayExecutionThread(KernelMode,FALSE,&delay);
    } while(KeQueryInterruptTime()<end);
    status=(Gr(g,REG_A6XX_GMU_CM3_FW_INIT_RESULT)&0x1FF)==0x100?STATUS_SUCCESS:STATUS_IO_TIMEOUT;
    if(!NT_SUCCESS(status)) {
        g->StartFailSubStage=0x39u;
        g->StartFailReg0=Gr(g,REG_A6XX_GMU_CM3_FW_INIT_RESULT);
        g->StartFailReg1=Gr(g,REG_A6XX_GMU_AO_GPU_CX_BUSY_STATUS);
        return status;
    }
    g->Stage=4;
    Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,0xFFFFFFFF);Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_MASK,0xFFFFFFFC);
    Gw(g,REG_A6XX_GMU_AO_HOST_INTERRUPT_CLR,0xFFFFFFFF);
    Gw(g,REG_A6XX_GMU_AO_HOST_INTERRUPT_MASK,~GMU_AO_IRQ_ENABLE_BITS);
    Gw(g,REG_A6XX_GMU_HFI_CTRL_INIT,1);
    status=GpuPoll(g->Registers,REG_A6XX_GMU_HFI_CTRL_STATUS*4,1,1,100000);
    if(!NT_SUCCESS(status)) {
        g->StartFailSubStage=0x3Au;
        g->StartFailReg0=Gr(g,REG_A6XX_GMU_HFI_CTRL_STATUS);
        g->StartFailReg1=Gr(g,REG_A6XX_GMU_GMU2HOST_INTR_INFO);
    }
    if(NT_SUCCESS(status)){
        status=Configure(g);
        if(!NT_SUCCESS(status)) {
            g->StartFailSubStage=0x3Bu;
            g->StartFailReg0=Gr(g,REG_A6XX_GMU_GMU2HOST_INTR_INFO);
            g->StartFailReg1=g->Sequence;
            g->StartFailReg2=GpuRead(g->Registers,0x68024u);
            g->StartFailRscc=GpuRead(g->Registers,0x50010u);
            DrainDbgQueue(g);
            if(g->StartFailDbg0==0u && g->Log.Cpu) {
                const volatile ULONG *lw=(const volatile ULONG *)g->Log.Cpu;
                for(ULONG i=0u;i<64u;i++) {
                    if(lw[i]!=0u) {
                        g->StartFailDbg0=lw[i];
                        g->StartFailDbg1=(i+1u<64u)?lw[i+1u]:0u;
                        break;
                    }
                }
            }
        }
    }
    if(NT_SUCCESS(status))g->Stage=5;
    return status;
}
VOID GpuGmuStop(GPU *g) {
#ifdef QCDX_KM_8750
    if(g->Stage>=4) {
        if(!g->Fault) {
            /* Match qualcomm-linux/kgsl adreno_gen8_gmu.c gen8_gmu_power_off():
             * 1. Wait for lowest idle (IFPC: RPMH_POWER_STATE == 0xF && !GpuGxIsOn) */
            if(g->IfpcActive) {
                ULONGLONG endIfpc=KeQueryInterruptTime()+500000ULL; /* 50 ms */
                while(KeQueryInterruptTime()<endIfpc) {
                    if((Gr(g,REG_A8XX_GMU_PWR_COL_STATE)&0xFu)==0xFu && !GpuGxIsOn(g))break;
                    KeStallExecutionProcessor(50);
                }
            }
            /* 2. Complete any outstanding GPU RSCC TCS0..9 RPMh votes */
            for(ULONG t=0u;t<10u;t++) {
                (VOID)GpuPoll(g->Registers,0x50000u+(0x34Au+t*0xA8u)*4u,1u,1u,10000u);
            }
            /* 3. gen8_gmu_notify_slumber(): disable power counters, send PREPARE_SLUMBER
             *    with {hdr, bw=0 (UNVOTE), freq=0}, allow AHB fence, assert FALNEXT_INTF Qactive */
            Gw(g,REG_A6XX_GMU_POWER_COUNTER_ENABLE,0u);
            {
                ULONG slumber[]={0u,0u,0u};
                (VOID)Send(g,33u,slumber,3u);
            }
            Gw(g,REG_A6XX_GMU_AHB_FENCE_STATUS_CLR,7u);
            Gw(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL,0u);
            Gw(g,REG_A8XX_GPU_GMU_CX_GMU_CX_FALNEXT_INTF,1u);
            KeMemoryBarrier();
            /* 4. gen8_gmu_wait_for_idle(): wait up to 100 ms for CXGXCPUBUSYIGNAHB (bit 30) == 0
             *    so GMU CM3 finishes programming RSCC sleep TCS and unvoting GPU DDR/CX before reset! */
            (VOID)GpuPoll(g->Registers,REG_A6XX_GMU_AO_GPU_CX_BUSY_STATUS*4u,1u<<30,0u,100000u);
        } else {
            /* Drain any in-flight GPU RSCC TCS0..9 RPMh votes before resetting CM3/RSCC
             * so a timed-out HFI DCVS vote cannot leave RSCC wedged across reset. */
            for(ULONG t=0u;t<10u;t++) {
                (VOID)GpuPoll(g->Registers,0x50000u+(0x34Au+t*0xA8u)*4u,1u,1u,2000u);
            }
            Gw(g,REG_A6XX_GMU_POWER_COUNTER_ENABLE,0u);
            Gw(g,REG_A6XX_GMU_AHB_FENCE_STATUS_CLR,7u);
            Gw(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL,0u);
            Gw(g,REG_A8XX_GPU_GMU_CX_GMU_CX_FALNEXT_INTF,1u);
        }
    }
    /* Clear keepalive votes before CM3 reset so GX collapse is never blocked. */
    Gw(g,REG_A8XX_GMU_PWR_COL_KEEPALIVE,0u);
    Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);
    if(g->GmuResetReleased) {
        Gw(g,REG_A6XX_GMU_CM3_SYSRESET,1u);
        KeMemoryBarrier();
    }
    /* Match SM8750 sun-gx_clkctl (0x03D68024 = Registers + 0x68024) qcom_gxclkctl_force_off():
     * on hard stop (or if GX is still powered after slumber), force GX GDSC SW_COLLAPSE=1
     * and wait for PWR_ON (bit 31) == 0 BEFORE RSCC sleep and CX GDSC collapse.
     * Without collapsing GX first, the next GMU boot hangs in HFI_H2F_MSG_CORE_FW_START (seq=9). */
    if(g->Registers && (g->Fault || (GpuRead(g->Registers,0x68024u) & 0x80000000u))) {
        ULONG gxGdsc=GpuRead(g->Registers,0x68024u);
        GpuWrite(g->Registers,0x68024u,gxGdsc | 1u);
        KeMemoryBarrier();
        (VOID)GpuPoll(g->Registers,0x68024u,0x80000000u,0u,20000u);
    }
    if(g->Stage>=4) {
        /* 5. gen8_rscc_sleep_sequence(): assert CM3_SYSRESET=1, trigger RSCC_CONTROL_REQ bit 0,
         *    wait up to 100 ms for GEN8_GPU_RSCC_RSC_STATUS0_DRV0 (0x50010) bit 16 == 1. */
        Gw(g,REG_A6XX_GMU_CM3_SYSRESET,1u);
        KeMemoryBarrier();
        Gw(g,REG_A6XX_GMU_RSCC_CONTROL_REQ,1u);
        KeMemoryBarrier();
        (VOID)GpuPoll(g->Registers,0x50010u,1u<<16,1u<<16,100000u);
        Gw(g,REG_A6XX_GMU_RSCC_CONTROL_REQ,0u);
        Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_MASK,0xFFFFFFFFu);
        Gw(g,REG_A6XX_GMU_AO_HOST_INTERRUPT_MASK,0xFFFFFFFFu);
        (VOID)GpuPoll(g->Registers,REG_A8XX_GMU_GX_PWR_STATUS*4u,3u,3u,10000u);
    }
    g->GmuResetReleased=FALSE;
#else
    if(g->Stage>=4) {
        ULONG slumber[]={0,0,0};Send(g,33,slumber,3);
        Gw(g,REG_A6XX_GMU_AHB_FENCE_STATUS_CLR,7);Gw(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL,0);
    }
    if(g->GmuResetReleased)Gw(g,REG_A6XX_GMU_CM3_SYSRESET,1);
    if(g->Stage>=4) {
        Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_MASK,0xFFFFFFFF);
        Gw(g,REG_A6XX_GMU_AO_HOST_INTERRUPT_MASK,0xFFFFFFFF);
        Gw(g,REG_A6XX_GMU_CM3_SYSRESET,1);
        Gw(g,REG_A6XX_GMU_RSCC_CONTROL_REQ,1);
        GpuPoll(g->Registers,0x50010,1u<<16,1u<<16,10000);
        Gw(g,REG_A6XX_GMU_RSCC_CONTROL_REQ,0);
    }
    g->GmuResetReleased=FALSE;
#endif
}
#ifdef QCDX_KM_8750
BOOLEAN GpuGxIsOn(GPU *g) {
    if(!g || !g->Powered || !g->Registers || g->Stage<4)return FALSE;
    return ((Gr(g,REG_A8XX_GMU_GX_PWR_STATUS) & 3u)==0u) ? TRUE : FALSE;
}
NTSTATUS GpuOobSet(GPU *g,ULONG oobType) {
    if(!g || !g->Powered || !g->Registers || g->Stage<4 || oobType>=6u)return STATUS_INVALID_PARAMETER;
    if(oobType==GPU_OOB_GPU_SET) {
        if(g->IfpcGpuOobRef++ > 0u)return STATUS_SUCCESS;
    }
    ULONG setBit=1u<<(30u-2u*oobType);
    ULONG ackBit=1u<<(31u-oobType);
    Gw(g,REG_A6XX_GMU_HOST2GMU_INTR_SET,setBit);
    NTSTATUS status=GpuPoll(g->Registers,REG_A6XX_GMU_GMU2HOST_INTR_INFO*4u,ackBit,ackBit,100000u);
    Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,ackBit);
    if(!NT_SUCCESS(status) && oobType==GPU_OOB_GPU_SET) {
        if(g->IfpcGpuOobRef>0u)g->IfpcGpuOobRef--;
    }
    return status;
}
VOID GpuOobClear(GPU *g,ULONG oobType) {
    if(!g || !g->Powered || !g->Registers || g->Stage<4 || oobType>=6u)return;
    if(oobType==GPU_OOB_GPU_SET) {
        if(g->IfpcGpuOobRef==0u)return;
        if(--g->IfpcGpuOobRef > 0u)return;
    }
    ULONG ackBit=1u<<(31u-oobType);
    ULONG clrBit=1u<<(31u-2u*oobType);
    Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,ackBit);
    Gw(g,REG_A6XX_GMU_HOST2GMU_INTR_SET,clrBit);
    /* Match qcdxkm8480.sys A8xGmuSetGpuPower (0x140049bc0..0x140049c40): confirm clrBit
     * drains from GMU_HOST2GMU_INTR_RAW_STATUS (0x1F996) so back-to-back Clear->Set cannot race. */
    (VOID)GpuPoll(g->Registers,REG_A6XX_GMU_HOST2GMU_INTR_RAW_STATUS*4u,clrBit,0u,8000u);
}
NTSTATUS GpuFencedWrite(GPU *g,ULONG regWord,ULONG value,ULONG fenceMask) {
    if(!g || !g->Registers)return STATUS_INVALID_PARAMETER;
    Gw(g,regWord,value);
    for(ULONG tries=0u;tries<200u;tries++) {
#if defined(__clang__) && (defined(_M_ARM64) || defined(__aarch64__))
        /* Match Xiaomi 15 gen8_fenced_write (0x510f8): full system DSB so posted MMIO write hits
         * the AHB fence before reading GMU_AHB_FENCE_STATUS (0x23B13). */
        __asm__ volatile("dsb sy" ::: "memory");
#else
        KeMemoryBarrier();
#endif
        if((Gr(g,REG_A6XX_GMU_AHB_FENCE_STATUS) & fenceMask)==0u)return STATUS_SUCCESS;
        if(tries==0u)InterlockedIncrement(&g->IfpcFencedRetries);
        KeStallExecutionProcessor(10);
        Gw(g,regWord,value);
    }
    InterlockedIncrement(&g->IfpcFencedTimeouts);
    return STATUS_IO_TIMEOUT;
}
NTSTATUS GpuWaitActiveTransitionEx(GPU *g,ULONG maxUs) {
    if(!g || !g->Registers)return STATUS_INVALID_PARAMETER;
    ULONG steps=(maxUs+4u)/5u;
    if(steps==0u)steps=1u;
    for(ULONG tries=0u;tries<steps;tries++) {
        if((Gr(g,REG_A8XX_GMU_PWR_COL_STATE) & 0xFu)==0u)return STATUS_SUCCESS;
        KeStallExecutionProcessor(5);
    }
    return STATUS_IO_TIMEOUT;
}
NTSTATUS GpuWaitActiveTransition(GPU *g) {
    /* Match Xiaomi 15 gen8_gmu_wait_for_active_transition (0x5a620): wait up to 50 ms for
     * GMU_PWR_COL_STATE (0x1F7E9) [3:0] == 0 (active). */
    return GpuWaitActiveTransitionEx(g,50000u);
}
NTSTATUS GpuIfpcSetActive(GPU *g,BOOLEAN active) {
    if(!g || KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_SUCCESS;
    if(g->Online && g->Powered && g->Stage>=6 && !g->Fault && g->IfpcArmed) {
        if(active && g->IfpcBootOobHeld) {
            GpuOobClear(g,GPU_OOB_BOOT_SLUMBER);
            g->IfpcBootOobHeld=0u;
            g->IfpcActive=1u;
        } else if(!active && !g->IfpcBootOobHeld) {
            status=GpuOobSet(g,GPU_OOB_BOOT_SLUMBER);
            if(NT_SUCCESS(status)) {
                (VOID)GpuWaitActiveTransitionEx(g,10000u);
                for(ULONG fw=0u;fw<100u && (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)!=0u;fw++)KeStallExecutionProcessor(5);
                if(g->RbbmIntMask && GpuGxIsOn(g) && (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)==0u) {
                    Gw(g,REG_A8XX_RBBM_INT_0_MASK,g->RbbmIntMask);
                }
                g->IfpcBootOobHeld=1u;
                g->IfpcActive=0u;
            }
        }
    }
    KeReleaseMutex(&g->PowerLock,FALSE);
    return status;
}
NTSTATUS GpuSetStandbyBw(GPU *g,BOOLEAN standby) {
    if(!g || KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_SUCCESS;
    if(g->Online && g->Powered && g->Stage>=5 && !g->Fault) {
        if(standby) {
            if(InterlockedCompareExchange(&g->StandbyBwZero,0,0)==0) {
                BOOLEAN idle=FALSE;
                for(ULONG wait=0;wait<10u;wait++) {
                    KIRQL old;
                    KeAcquireSpinLock(&g->RingLock,&old);
                    idle=GpuAllRingsIdle(g);
                    KeReleaseSpinLock(&g->RingLock,old);
                    if(idle)break;
                    LARGE_INTEGER dt;dt.QuadPart=-20000LL;
                    KeDelayExecutionThread(KernelMode,FALSE,&dt);
                }
                if(idle) {
                    /* Drop GMU DDR/CNOC vote to bw_index = 1 (0x40000000 UNVOTE for SH0/MC0/ACV;
                     * bw_index = 1 satisfies GMU's hardcoded min_bw = 1 clamp at 0x9722) so GPU
                     * DRV 9 releases MC0/DDR_AUX completely for ddr/cxsd/aosd standby! */
                    ULONG msg[]={0u,1u,1u,1u};
                    status=Send(g,30,msg,4);
                    if(NT_SUCCESS(status)) {
                        g->PerfIndex=1u;
                        InterlockedExchange(&g->StandbyBwZero,1);
                    }
                } else {
                    status=STATUS_DEVICE_BUSY;
                }
            }
        } else {
            if(InterlockedCompareExchange(&g->StandbyBwZero,0,0)!=0) {
                ULONG idx=(g->PerfIndex>=1u && g->PerfIndex<g->PerfCount)?g->PerfIndex:1u;
                ULONG bwIdx=(g->PerfBwIndex[idx]>=1u && g->PerfBwIndex[idx]<g->BwCount)?g->PerfBwIndex[idx]:1u;
                ULONG msg[]={0u,1u,idx,bwIdx};
                status=Send(g,30,msg,4);
                if(status==STATUS_IO_TIMEOUT && !g->Fault) {
                    DrainDbgQueue(g);
                    LARGE_INTEGER retryDelay;
                    retryDelay.QuadPart=-50000LL; /* 5 ms */
                    KeDelayExecutionThread(KernelMode,FALSE,&retryDelay);
                    status=Send(g,30,msg,4);
                }
                if(NT_SUCCESS(status)) {
                    InterlockedExchange(&g->StandbyBwZero,0);
                } else {
                    g->Fault=(ULONG)status;
                }
            }
        }
    }
    KeReleaseMutex(&g->PowerLock,FALSE);
    return status;
}
#endif
