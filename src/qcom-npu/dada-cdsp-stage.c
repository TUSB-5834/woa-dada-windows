/* Reconstruct the signed Xiaomi split MDT payloads without changing the DSP.
 * Expected hashes cover both metadata blobs and the relocated, zero-padded
 * images. Qualcomm PAS authenticates the firmware during a later boot stage.
 */
#include "npu.h"
#include <bcrypt.h>
#include "../platform/pkg_dir.h"

#define CDSP_POOL_TAG 'fCsD'
#define CDSP_HASH_BYTES 32
C_ASSERT(sizeof(DADA_CDSP_STAGE_RESULT) == 136);
C_ASSERT(sizeof(DADA_CDSP_IMAGE_RESULT) == 56);
#define CDSP_ELF_HEADER_BYTES 52
#define CDSP_PROGRAM_HEADER_BYTES 32

typedef struct {
    ULONG PasId, LinkedBase, MetadataBytes, ImageBytes, LoadSegments;
    PCWSTR MetadataPath, SegmentTemplate;
    UCHAR MetadataHash[CDSP_HASH_BYTES], ImageHash[CDSP_HASH_BYTES];
} CDSP_IMAGE_SPEC;

static const CDSP_IMAGE_SPEC BoardImages[] = {
    {37, 0x9f200000, 4044, 0x8000, 1, L"CDSP\\cdsp_dtb.mdt", L"CDSP\\cdsp_dtb.b00",
     {0x81,0xac,0x95,0x10,0xbf,0x12,0xc7,0xf8,0xe2,0xf9,0x0f,0x01,0x4f,0x36,0xc1,0xc0,
      0xd0,0x27,0xb0,0xb1,0x3e,0x04,0xda,0xf0,0x6d,0xac,0x9a,0x97,0x3e,0x16,0x1a,0x80},
     {0xca,0xf9,0x53,0x85,0x8e,0x8a,0x80,0xaa,0xbe,0x37,0xe3,0x28,0xc2,0x64,0x5d,0x31,
      0x55,0xc7,0x74,0x1e,0x04,0x6c,0x2a,0x95,0x84,0xb5,0x9d,0x65,0xd7,0x49,0x76,0x7d}},
    {18, 0x9d200000, 5084, 0x1900000, 14, L"CDSP\\cdsp.mdt", L"CDSP\\cdsp.b00",
     {0x51,0x70,0x14,0x33,0x62,0xc0,0x3b,0x7d,0x18,0x3a,0x74,0xe5,0xc5,0xae,0x6a,0xc4,
      0x66,0xd8,0x02,0x76,0x59,0x7d,0xda,0x81,0xdd,0xe0,0xfd,0x3b,0x85,0xe9,0x9a,0x0f},
     {0x65,0x84,0xcc,0x5c,0x3f,0xbc,0x3d,0x9f,0x13,0x47,0x83,0x35,0x44,0x86,0x91,0x39,
      0xac,0xc9,0xdd,0x7f,0xe5,0xaa,0x1f,0x2f,0xf0,0x6f,0xa5,0x73,0x4a,0x1f,0x64,0xc0}}
};

static ULONG ReadLe16(const UCHAR *p)
{
    return (ULONG)p[0] | ((ULONG)p[1] << 8);
}

static ULONG ReadLe32(const UCHAR *p)
{
    return ReadLe16(p) | (ReadLe16(p + 2) << 16);
}

static NTSTATUS ReadImageFile(HANDLE directory, PCWSTR path, PUCHAR buffer, ULONG expected)
{
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES attributes;
    IO_STATUS_BLOCK io;
    FILE_STANDARD_INFORMATION info;
    HANDLE file;

    RtlInitUnicodeString(&name, path);
    InitializeObjectAttributes(&attributes, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, directory, NULL);
    NTSTATUS status = ZwCreateFile(&file, FILE_READ_DATA | FILE_READ_ATTRIBUTES | SYNCHRONIZE,
        &attributes, &io, NULL, 0, FILE_SHARE_READ, FILE_OPEN,
        FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(status)) return status;
    status = ZwQueryInformationFile(file, &io, &info, sizeof(info), FileStandardInformation);
    if (NT_SUCCESS(status) && info.EndOfFile.QuadPart != (LONGLONG)expected)
        status = STATUS_INVALID_IMAGE_FORMAT;
    if (NT_SUCCESS(status)) {
        status = ZwReadFile(file, NULL, NULL, NULL, &io, buffer, expected, NULL, NULL);
        if (NT_SUCCESS(status) && io.Information != expected) status = STATUS_END_OF_FILE;
    }
    ZwClose(file);
    return status;
}

static NTSTATUS CheckHash(BCRYPT_ALG_HANDLE sha, PUCHAR data, ULONG size,
                          const UCHAR expected[CDSP_HASH_BYTES], UCHAR actual[CDSP_HASH_BYTES])
{
    NTSTATUS status = BCryptHash(sha, NULL, 0, data, size, actual, CDSP_HASH_BYTES);
    if (NT_SUCCESS(status) && RtlCompareMemory(actual, expected, CDSP_HASH_BYTES) != CDSP_HASH_BYTES)
        status = STATUS_IMAGE_CHECKSUM_MISMATCH;
    return status;
}

static NTSTATUS LoadSegments(HANDLE directory, const CDSP_IMAGE_SPEC *spec, const UCHAR *mdt,
                             PUCHAR image, DADA_CDSP_STAGE_RESULT *report, DADA_CDSP_IMAGE_RESULT *stat)
{
    const ULONG first = ReadLe32(mdt + 28), count = ReadLe16(mdt + 44);
    UNICODE_STRING pattern;
    WCHAR path[32];
    ULONG previousEnd = 0;
    RtlInitUnicodeString(&pattern, spec->SegmentTemplate);
    ULONG chars = pattern.Length / sizeof(WCHAR);
    if (chars < 2 || chars >= RTL_NUMBER_OF(path)) return STATUS_INVALID_PARAMETER;
    RtlCopyMemory(path, pattern.Buffer, pattern.Length);
    path[chars] = 0;
    if (ReadLe32(mdt) != 0x464c457f || mdt[4] != 1 || mdt[5] != 1 ||
        first != CDSP_ELF_HEADER_BYTES || ReadLe16(mdt + 42) != CDSP_PROGRAM_HEADER_BYTES ||
        !count || count > 100 || count > (spec->MetadataBytes - first) / CDSP_PROGRAM_HEADER_BYTES)
        return STATUS_INVALID_IMAGE_FORMAT;

    for (ULONG i = 0; i < count; ++i) {
        const UCHAR *ph = mdt + first + i * CDSP_PROGRAM_HEADER_BYTES;
        ULONG fileBytes = ReadLe32(ph + 16), memoryBytes = ReadLe32(ph + 20);
        ULONG address = ReadLe32(ph + 12), flags = ReadLe32(ph + 24);
        if (ReadLe32(ph) != 1 || !memoryBytes || ((flags >> 24) & 7) == 2) continue;
        report->Segment = i;
        report->Stage = DADA_CDSP_STAGE_LAYOUT;
        if (address < spec->LinkedBase || fileBytes > memoryBytes) return STATUS_INVALID_IMAGE_FORMAT;
        ULONG offset = address - spec->LinkedBase;
        if (offset < previousEnd || offset > spec->ImageBytes || memoryBytes > spec->ImageBytes - offset)
            return STATUS_INVALID_IMAGE_FORMAT;
        previousEnd = offset + memoryBytes;
        if (fileBytes) {
            path[chars - 2] = (WCHAR)(L'0' + i / 10);
            path[chars - 1] = (WCHAR)(L'0' + i % 10);
            report->Stage = DADA_CDSP_STAGE_SEGMENT;
            NTSTATUS status = ReadImageFile(directory, path, image + offset, fileBytes);
            if (!NT_SUCCESS(status)) return status;
        }
        // ExAllocatePool2 zeroes all bytes, including BSS and inter-segment gaps.
        ++stat->LoadSegments;
        stat->CopiedBytes += fileBytes;
        stat->BssBytes += memoryBytes - fileBytes;
    }
    report->Stage = DADA_CDSP_STAGE_LAYOUT;
    report->Segment = DADA_CDSP_STAGE_NO_SEGMENT;
    if (stat->LoadSegments != spec->LoadSegments ||
        (previousEnd + PAGE_SIZE - 1) / PAGE_SIZE != spec->ImageBytes / PAGE_SIZE)
        return STATUS_INVALID_IMAGE_FORMAT;
    return STATUS_SUCCESS;
}

static NTSTATUS StageOne(HANDLE directory, BCRYPT_ALG_HANDLE sha, const CDSP_IMAGE_SPEC *spec,
                         DADA_CDSP_STAGE_RESULT *report, DADA_CDSP_IMAGE_RESULT *stat)
{
    UCHAR metadataHash[CDSP_HASH_BYTES];
    PUCHAR image = NULL;
    stat->PasId = report->CurrentPas = spec->PasId;
    report->Stage = DADA_CDSP_STAGE_METADATA;
    report->Segment = DADA_CDSP_STAGE_NO_SEGMENT;
    PUCHAR metadata = ExAllocatePool2(POOL_FLAG_PAGED, spec->MetadataBytes, CDSP_POOL_TAG);
    if (!metadata) return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS status = ReadImageFile(directory, spec->MetadataPath, metadata, spec->MetadataBytes);
    if (!NT_SUCCESS(status)) goto done;
    stat->MetadataBytes = spec->MetadataBytes;
    report->Stage = DADA_CDSP_STAGE_METADATA_HASH;
    status = CheckHash(sha, metadata, spec->MetadataBytes, spec->MetadataHash, metadataHash);
    if (!NT_SUCCESS(status)) goto done;
    report->Stage = DADA_CDSP_STAGE_LAYOUT;
    image = ExAllocatePool2(POOL_FLAG_PAGED, spec->ImageBytes, CDSP_POOL_TAG);
    if (!image) { status = STATUS_INSUFFICIENT_RESOURCES; goto done; }
    status = LoadSegments(directory, spec, metadata, image, report, stat);
    if (!NT_SUCCESS(status)) goto done;
    stat->ImageBytes = spec->ImageBytes;
    report->Stage = DADA_CDSP_STAGE_IMAGE_HASH;
    status = CheckHash(sha, image, spec->ImageBytes, spec->ImageHash, stat->ImageSha256);
done:
    if (image) ExFreePoolWithTag(image, CDSP_POOL_TAG);
    ExFreePoolWithTag(metadata, CDSP_POOL_TAG);
    return status;
}

VOID DadaPrepareCdspImages(WDFDEVICE device, DADA_CDSP_STAGE_RESULT *result)
{
    HANDLE directory = NULL;
    BCRYPT_ALG_HANDLE sha = NULL;
    RtlZeroMemory(result, sizeof(*result));
    result->Abi = QCOM_NPU_ABI;
    result->Stage = DADA_CDSP_STAGE_DIRECTORY;
    result->Segment = DADA_CDSP_STAGE_NO_SEGMENT;
    NTSTATUS status = STATUS_INVALID_DEVICE_STATE;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) goto done;
    PDRIVER_OBJECT driver = WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(device));
    /* Prefer external extracted firmware directory (\SystemRoot\System32\drivers\dada-cdsp),
     * falling back to DriverStore (%13%). */
    status = STATUS_OBJECT_NAME_NOT_FOUND;
    {
        UNICODE_STRING extDirName;
        OBJECT_ATTRIBUTES extOa;
        IO_STATUS_BLOCK extIo;
        RtlInitUnicodeString(&extDirName, L"\\SystemRoot\\System32\\drivers\\dada-cdsp");
        InitializeObjectAttributes(&extOa, &extDirName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
        HANDLE extDir = NULL;
        if (NT_SUCCESS(ZwCreateFile(&extDir, FILE_LIST_DIRECTORY | SYNCHRONIZE, &extOa, &extIo, NULL, 0,
                                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, FILE_OPEN,
                                    FILE_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
            UNICODE_STRING probeName;
            OBJECT_ATTRIBUTES probeOa;
            HANDLE probeFile = NULL;
            RtlInitUnicodeString(&probeName, L"CDSP\\cdsp.mdt");
            InitializeObjectAttributes(&probeOa, &probeName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, extDir, NULL);
            if (NT_SUCCESS(ZwCreateFile(&probeFile, FILE_READ_ATTRIBUTES | SYNCHRONIZE, &probeOa, &extIo, NULL, 0,
                                        FILE_SHARE_READ, FILE_OPEN,
                                        FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
                ZwClose(probeFile);
                directory = extDir;
                status = STATUS_SUCCESS;
            } else {
                ZwClose(extDir);
            }
        }
    }
    if (!NT_SUCCESS(status)) {
        WCHAR fwDirBuf[DADA_PKG_DIR_MAX_CHARS];
        if (DadaFwDirBuildPath(L"", fwDirBuf, RTL_NUMBER_OF(fwDirBuf))) {
            UNICODE_STRING fwDirName;
            OBJECT_ATTRIBUTES fwOa;
            IO_STATUS_BLOCK fwIo;
            RtlInitUnicodeString(&fwDirName, fwDirBuf);
            InitializeObjectAttributes(&fwOa, &fwDirName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
            HANDLE fwDir = NULL;
            if (NT_SUCCESS(ZwCreateFile(&fwDir, FILE_LIST_DIRECTORY | SYNCHRONIZE, &fwOa, &fwIo, NULL, 0,
                                        FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, FILE_OPEN,
                                        FILE_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
                UNICODE_STRING probeName;
                OBJECT_ATTRIBUTES probeOa;
                HANDLE probeFile = NULL;
                RtlInitUnicodeString(&probeName, L"CDSP\\cdsp.mdt");
                InitializeObjectAttributes(&probeOa, &probeName, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, fwDir, NULL);
                if (NT_SUCCESS(ZwCreateFile(&probeFile, FILE_READ_ATTRIBUTES | SYNCHRONIZE, &probeOa, &fwIo, NULL, 0,
                                            FILE_SHARE_READ, FILE_OPEN,
                                            FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
                    ZwClose(probeFile);
                    directory = fwDir;
                    status = STATUS_SUCCESS;
                } else {
                    ZwClose(fwDir);
                }
            }
        }
    }
    if (!NT_SUCCESS(status)) {
        status = IoGetDriverDirectory(driver, DriverDirectoryImage, 0, &directory);
    }
    if (!NT_SUCCESS(status)) goto done;
    result->Stage = DADA_CDSP_STAGE_HASH_PROVIDER;
    status = BCryptOpenAlgorithmProvider(&sha, BCRYPT_SHA256_ALGORITHM, NULL, 0);
    if (!NT_SUCCESS(status)) goto done;
    for (ULONG i = 0; i < RTL_NUMBER_OF(BoardImages); ++i) {
        status = StageOne(directory, sha, &BoardImages[i], result, &result->Images[i]);
        if (!NT_SUCCESS(status)) goto done;
        ++result->CompletedImages;
    }
    result->Stage = DADA_CDSP_STAGE_COMPLETE;
    result->CurrentPas = 0;
done:
    result->Status = (ULONG)status;
    if (sha) BCryptCloseAlgorithmProvider(sha, 0);
    if (directory) ZwClose(directory);
}
