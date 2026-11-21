#include "smem_transport.h"
#include <string.h>

#define TOC_MAGIC 0x434f5424u
#define PART_MAGIC 0x54525024u
#define ITEM_CANARY 0xa5a5u
#define SMP_MAGIC 0x504d5324u
#define OUT_SIZE 0x158u
#define TOC_OFFSET (DADA_SMEM_SIZE - 0x1000u)

static uint32_t rd(DADA_SMEM *s, unsigned region, uint32_t at)
{ return s->io.read32(s->io.cookie, region, at); }
static void wr(DADA_SMEM *s, unsigned region, uint32_t at, uint32_t value)
{ s->io.write32(s->io.cookie, region, at, value); }
static void fence(DADA_SMEM *s) { s->io.fence(s->io.cookie); }
static uint32_t smem(DADA_SMEM *s, uint32_t at) { return rd(s, DADA_SMEM_REGION, at); }
static void put(DADA_SMEM *s, uint32_t at, uint32_t value)
{ wr(s, DADA_SMEM_REGION, at, value); }
static int hosts(uint32_t pair)
{ return pair == 0x00020000u || pair == 0x00000002u; }
static int io_valid(const DADA_SMEM *s)
{ return s && s->io.read32 && s->io.write32 && s->io.fence && s->io.stall_us; }
static void clear_fifos(DADA_SMEM *s)
{ s->descriptor = s->tx = s->tx_length = s->rx = s->rx_length = s->ready = 0; }

void dada_smem_init(DADA_SMEM *s, const DADA_SMEM_IO *io)
{
    if (!s) return;
    memset(s, 0, sizeof(*s));
    if (io) s->io = *io;
}

void dada_smem_detach(DADA_SMEM *s)
{
    DADA_SMEM_IO io;
    if (!s) return;
    io = s->io;
    dada_smem_init(s, &io);
}

DADA_SMEM_RESULT dada_smem_attach(DADA_SMEM *s)
{
    uint32_t count, i, entry, base, length;
    if (!s) return DadaSmemInvalid;
    dada_smem_detach(s);
    if (!io_valid(s)) return DadaSmemInvalid;
    if (smem(s, TOC_OFFSET) != TOC_MAGIC) return DadaSmemWaiting;
    fence(s);
    count = smem(s, TOC_OFFSET + 8);
    if (count > 64) return DadaSmemInvalid;
    for (i = 0; i < count; ++i) {
        entry = TOC_OFFSET + 32 + i * 48;
        if (!hosts(smem(s, entry + 12))) continue;
        base = smem(s, entry); length = smem(s, entry + 4);
        if (base < 32 || length < 32 || ((base | length) & 7) ||
            base >= TOC_OFFSET || length > TOC_OFFSET - base)
            return DadaSmemInvalid;
        if (smem(s, base) != PART_MAGIC || !hosts(smem(s, base + 4)) ||
            smem(s, base + 8) != length) return DadaSmemInvalid;
        s->partition = base; s->partition_size = length;
        return DadaSmemOk;
    }
    return DadaSmemWaiting;
}

DADA_SMEM_RESULT dada_smem_find(DADA_SMEM *s, uint32_t item,
    uint32_t *offset, uint32_t *size)
{
    uint32_t free_at, cached, cursor, base, tag, bytes, padding;
    uint32_t pad_data, pad_header, remaining, found = 0, found_size = 0;
    if (offset) *offset = 0;
    if (size) *size = 0;
    if (!io_valid(s) || !s->partition || item > 0xffffu) return DadaSmemInvalid;
    fence(s);
    free_at = smem(s, s->partition + 12);
    cached = smem(s, s->partition + 16);
    if (free_at < 32 || ((free_at | cached) & 7) ||
        free_at > cached || cached > s->partition_size) return DadaSmemInvalid;
    /* Scan the complete list even when the requested item precedes corruption. */
    for (cursor = 32; cursor < free_at;) {
        if (free_at - cursor < 16) return DadaSmemInvalid;
        base = s->partition + cursor;
        tag = smem(s, base); bytes = smem(s, base + 4);
        padding = smem(s, base + 8);
        pad_data = padding & 0xffffu; pad_header = padding >> 16;
        remaining = free_at - cursor - 16;
        if ((tag & 0xffffu) != ITEM_CANARY || pad_data > bytes ||
            ((bytes | pad_header) & 7) || pad_header > remaining ||
            bytes > remaining - pad_header) return DadaSmemInvalid;
        if ((tag >> 16) == item) {
            if (found) return DadaSmemInvalid;
            found = base + 16 + pad_header; found_size = bytes - pad_data;
        }
        cursor += 16 + pad_header + bytes;
    }
    if (!found) return DadaSmemWaiting;
    if (offset) *offset = found;
    if (size) *size = found_size;
    return DadaSmemOk;
}

static DADA_SMEM_RESULT allocate_out(DADA_SMEM *s)
{
    uint32_t attempt, free_at, cached, base, i, length;
    DADA_SMEM_RESULT result = dada_smem_find(s, DADA_SMEM_OUT_ITEM, &s->outgoing, &length);
    if (result == DadaSmemOk) return length >= OUT_SIZE ? DadaSmemOk : DadaSmemInvalid;
    if (result != DadaSmemWaiting) return result;
    for (attempt = 0; attempt < 10000; ++attempt) {
        wr(s, DADA_MUTEX_REGION, 0, 1); fence(s);
        if (rd(s, DADA_MUTEX_REGION, 0) == 1) break;
        s->io.stall_us(s->io.cookie, 1);
    }
    if (attempt == 10000) return DadaSmemLockBusy;
    result = dada_smem_find(s, DADA_SMEM_OUT_ITEM, &s->outgoing, &length);
    if (result == DadaSmemWaiting) {
        free_at = smem(s, s->partition + 12);
        cached = smem(s, s->partition + 16);
        if (free_at < 32 || ((free_at | cached) & 7) ||
            free_at > cached || cached > s->partition_size) result = DadaSmemInvalid;
        else if (cached - free_at < 16 + OUT_SIZE) result = DadaSmemNoSpace;
        else {
            base = s->partition + free_at;
            put(s, base, ITEM_CANARY | (DADA_SMEM_OUT_ITEM << 16));
            put(s, base + 4, OUT_SIZE); put(s, base + 8, 0); put(s, base + 12, 0);
            for (i = 0; i < OUT_SIZE; i += 4) put(s, base + 16 + i, 0);
            fence(s); put(s, s->partition + 12, free_at + 16 + OUT_SIZE);
            s->outgoing = base + 16; result = DadaSmemOk;
        }
    } else if (result == DadaSmemOk && length < OUT_SIZE) result = DadaSmemInvalid;
    fence(s); wr(s, DADA_MUTEX_REGION, 0, 0);
    return result;
}

void dada_smem_kick(DADA_SMEM *s, uint32_t signal)
{
    if (!io_valid(s) || (signal != 0 && signal != 2)) return;
    fence(s); wr(s, DADA_IPCC_REGION, 0x0c, (3u << 16) | signal);
}

static DADA_SMEM_RESULT locate(DADA_SMEM *s, uint32_t item,
    uint32_t minimum, uint32_t alignment, uint32_t *offset, uint32_t *size)
{
    DADA_SMEM_RESULT result = dada_smem_find(s, item, offset, size);
    if (result == DadaSmemOk && (*size < minimum || (*offset & (alignment - 1))))
        return DadaSmemInvalid;
    return result;
}

DADA_SMEM_RESULT dada_smem_prepare(DADA_SMEM *s)
{
    uint32_t length = 0, i, version, outgoing = 0;
    DADA_SMEM_RESULT result, r_in, r_out, r_desc, r_tx, r_rx;
    result = dada_smem_attach(s);
    if (result != DadaSmemOk) return result;
    r_in = locate(s, DADA_SMEM_IN_ITEM, OUT_SIZE, 4, &s->incoming, &length);
    r_out = locate(s, DADA_SMEM_OUT_ITEM, OUT_SIZE, 4, &outgoing, &length);
    r_desc = locate(s, DADA_SMEM_DESC_ITEM, 16, 4, &s->descriptor, &length);
    r_tx = locate(s, DADA_SMEM_TX_ITEM, 32, 8, &s->tx, &s->tx_length);
    r_rx = locate(s, DADA_SMEM_RX_ITEM, 32, 8, &s->rx, &s->rx_length);
    if (r_in == DadaSmemInvalid || r_out == DadaSmemInvalid ||
        r_desc == DadaSmemInvalid || r_tx == DadaSmemInvalid || r_rx == DadaSmemInvalid ||
        ((s->tx_length | s->rx_length) & 7) ||
        (outgoing && smem(s, outgoing) != 0 && smem(s, outgoing) != SMP_MAGIC)) {
        clear_fifos(s); return DadaSmemInvalid;
    }
    result = allocate_out(s);
    if (result != DadaSmemOk) { clear_fifos(s); return result; }
    if (smem(s, s->outgoing) == 0) {
        for (i = 0; i < OUT_SIZE; i += 4) put(s, s->outgoing + i, 0);
        put(s, s->outgoing + 8, 2u << 16); put(s, s->outgoing + 12, 16);
        put(s, s->outgoing, SMP_MAGIC);
        version = s->incoming ? smem(s, s->incoming + 4) & 0xffu : 2u;
        if (!version) version = 2;
        fence(s); put(s, s->outgoing + 4, (1u << 8) | version);
    }
    dada_smem_kick(s, 2);
    if (r_desc != DadaSmemOk || r_tx != DadaSmemOk || r_rx != DadaSmemOk) {
        clear_fifos(s); return DadaSmemWaiting;
    }
    s->ready = 1;
    return DadaSmemOk;
}

DADA_SMEM_RESULT dada_smem_send(DADA_SMEM *s, const void *data, size_t size)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t head, tail, available, padded, i, j, value;
    if (!io_valid(s) || !s->ready || !p || !size || !s->descriptor || !s->tx ||
        s->tx_length < 32 || size > s->tx_length - 16) return DadaSmemInvalid;
    head = smem(s, s->descriptor + 4); tail = smem(s, s->descriptor);
    if (head >= s->tx_length || tail >= s->tx_length || ((head | tail) & 7))
        return DadaSmemInvalid;
    fence(s);
    available = tail <= head ? s->tx_length - head + tail : tail - head;
    padded = ((uint32_t)size + 7) & ~7u;
    if (available < padded + 16) return DadaSmemNoSpace;
    for (i = 0; i < padded; i += 4) {
        value = 0;
        for (j = 0; j < 4 && i + j < size; ++j) value |= (uint32_t)p[i + j] << (8 * j);
        put(s, s->tx + (head + i) % s->tx_length, value);
    }
    fence(s); put(s, s->descriptor + 4, (head + padded) % s->tx_length);
    dada_smem_kick(s, 0);
    return DadaSmemOk;
}

DADA_SMEM_RESULT dada_smem_rx_available(DADA_SMEM *s, uint32_t *tail, uint32_t *size)
{
    uint32_t head, current;
    if (tail) *tail = 0;
    if (size) *size = 0;
    if (!io_valid(s) || !s->ready || !tail || !size || !s->descriptor || !s->rx ||
        s->rx_length < 32) return DadaSmemInvalid;
    head = smem(s, s->descriptor + 12); current = smem(s, s->descriptor + 8);
    if (head >= s->rx_length || current >= s->rx_length || ((head | current) & 7))
        return DadaSmemInvalid;
    fence(s); *tail = current;
    *size = head < current ? s->rx_length - current + head : head - current;
    return *size ? DadaSmemOk : DadaSmemWaiting;
}

DADA_SMEM_RESULT dada_smem_read_rx(DADA_SMEM *s, uint32_t offset, void *data, size_t size)
{
    uint8_t *p = (uint8_t *)data;
    uint32_t tail, available, distance, position, word, count, j;
    size_t i = 0;
    DADA_SMEM_RESULT result = dada_smem_rx_available(s, &tail, &available);
    if (result != DadaSmemOk) return result;
    if (!p || offset >= s->rx_length) return DadaSmemInvalid;
    distance = offset >= tail ? offset - tail : s->rx_length - tail + offset;
    if (distance > available || size > available - distance) return DadaSmemInvalid;
    while (i < size) {
        position = (offset + (uint32_t)i) % s->rx_length;
        word = smem(s, s->rx + (position & ~3u));
        count = 4 - (position & 3);
        if (count > size - i) count = (uint32_t)(size - i);
        for (j = 0; j < count; ++j) p[i + j] = (uint8_t)(word >> (8 * ((position & 3) + j)));
        i += count;
    }
    return DadaSmemOk;
}

DADA_SMEM_RESULT dada_smem_consume_rx(DADA_SMEM *s, uint32_t size)
{
    uint32_t tail, available;
    DADA_SMEM_RESULT result = dada_smem_rx_available(s, &tail, &available);
    if (result != DadaSmemOk) return result;
    if (!size || (size & 7) || size > available) return DadaSmemInvalid;
    fence(s); put(s, s->descriptor + 8, (tail + size) % s->rx_length);
    return DadaSmemOk;
}
