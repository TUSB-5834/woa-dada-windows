#ifndef DADA_DIAG_PUBLIC_H
#define DADA_DIAG_PUBLIC_H
#include <stdint.h>

/* METHOD_BUFFERED, FILE_READ_DATA, FILE_DEVICE_UNKNOWN, function 0x900. */
#define DADA_DIAG_IOCTL_SNAPSHOT 0x00226400u
#define DADA_DIAG_VERSION 1u
#define DADA_DIAG_ITEM_COUNT 5u
typedef struct {
    uint32_t item, result, offset, size, header_word_count;
    uint32_t header[4];
} DADA_DIAG_ITEM;
typedef struct {
    uint32_t size, version, generation, windows_build;
    uint32_t attach_result, partition, partition_size, unexpected_writes;
    uint32_t range_errors, toc_magic, toc_version, toc_entries;
    uint32_t free_uncached, free_cached;
    DADA_DIAG_ITEM items[DADA_DIAG_ITEM_COUNT];
} DADA_DIAG_SNAPSHOT;
#endif
