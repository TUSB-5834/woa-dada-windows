/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <uchar.h>
#include "../drv/trace_path.h"

int main(void)
{
    uint16_t path[512] = u"\\\\?\\Volume{728b434a-bb79-4162-87d3-99c74f19dc7b}\\EFI\\DADA\\TOUCH-R35\\logs\\BOOT-1-2";
    size_t units = 0;
    while (path[units]) units++;
    assert(DadaTracePathValid(path, units, 0, 0));
    assert(!DadaTracePathValid(path, units, 1, 0));
    assert(!DadaTracePathValid(NULL, units, 0, 0));
    for (size_t n = 0; n <= 48; n++) assert(!DadaTracePathValid(path, n, 0, 0));
    path[11] = 'g'; assert(!DadaTracePathValid(path, units, 0, 0)); path[11] = '7';
    path[19] = '0'; assert(!DadaTracePathValid(path, units, 0, 0)); path[19] = '-';
    path[52] = '.'; assert(!DadaTracePathValid(path, units, 0, 0)); path[52] = '\\';
    assert(DadaTracePathValid(path, units, 0, 0));
    path[units] = '\\'; path[units + 1] = '.'; path[units + 2] = '.';
    assert(!DadaTracePathValid(path, units + 3, 0, 0));
    const uint16_t suffix[] = u"\\kernel-stage.bin";
    memcpy(path + units, suffix, sizeof(suffix)); units += sizeof(suffix) / sizeof(suffix[0]) - 1;
    path[1] = '?';
    assert(DadaTracePathValid(path, units, 1, 1));
    assert(!DadaTracePathValid(path, units, 1, 0));
    path[units - 1] = 'x'; assert(!DadaTracePathValid(path, units, 1, 1));
    assert(!DadaTracePathValid(path, 512, 1, 1));
    puts("Trace path tests passed: Win32/native roots, GUID, owned folder, traversal and bounds");
}
