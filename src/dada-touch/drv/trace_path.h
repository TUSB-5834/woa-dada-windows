/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_TOUCH_TRACE_PATH_H
#define DADA_TOUCH_TRACE_PATH_H
#include <stddef.h>
#include <stdint.h>

static int DadaTracePathValid(const uint16_t *path, size_t units, int native, int file)
{
    static const char volume[] = "Volume{";
    static const char marker[] = "\\EFI\\DADA\\TOUCH-R35\\logs\\BOOT-";
    static const char suffix[] = "\\kernel-stage.bin";
    const size_t folder = 48 + sizeof(marker) - 1;
    if (!path || units < folder + 1 || units >= 512 || path[0] != '\\' ||
        path[1] != (native ? '?' : '\\') || path[2] != '?' || path[3] != '\\' || path[47] != '}') return 0;
    for (size_t i = 0; i < sizeof(volume) - 1; i++) if (path[4 + i] != (uint16_t)volume[i]) return 0;
    for (size_t i = 11; i < 47; i++) {
        uint16_t c = path[i];
        if (i == 19 || i == 24 || i == 29 || i == 34) { if (c != '-') return 0; }
        else if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return 0;
    }
    for (size_t i = 0; i < sizeof(marker) - 1; i++) if (path[48 + i] != (uint16_t)marker[i]) return 0;
    size_t end = units;
    if (file) {
        if (units < folder + sizeof(suffix)) return 0;
        end -= sizeof(suffix) - 1;
        for (size_t i = 0; i < sizeof(suffix) - 1; i++) if (path[end + i] != (uint16_t)suffix[i]) return 0;
    }
    for (size_t i = folder; i < end; i++) {
        uint16_t c = path[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') ||
              (c >= 'A' && c <= 'Z') || c == '-')) return 0;
    }
    return end > folder;
}
#endif
