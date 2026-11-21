#include "smem_transport.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define PART 0x1000u
#define PART_SIZE 0x10000u
#define TOC (DADA_SMEM_SIZE - 0x1000u)
typedef struct {
    uint32_t memory[DADA_SMEM_SIZE / 4];
    uint32_t mutex, ipcc, smem_writes, mutex_writes, kicks, stalls, barriers;
    int lock_busy;
} FAKE;
static FAKE fake;
static DADA_SMEM transport;
static uint32_t descriptor, incoming, outgoing, tx, rx;

static uint32_t read32(void *cookie, unsigned region, uint32_t offset)
{
    FAKE *f = (FAKE *)cookie;
    assert(!(offset & 3));
    if (region == DADA_SMEM_REGION) {
        assert(offset <= DADA_SMEM_SIZE - 4);
        return f->memory[offset / 4];
    }
    if (region == DADA_MUTEX_REGION) {
        assert(offset == 0);
        return f->lock_busy ? 2 : f->mutex;
    }
    assert(region == DADA_IPCC_REGION && offset == 0x0c);
    return f->ipcc;
}
static void write32(void *cookie, unsigned region, uint32_t offset, uint32_t value)
{
    FAKE *f = (FAKE *)cookie;
    assert(!(offset & 3));
    if (region == DADA_SMEM_REGION) {
        assert(offset <= DADA_SMEM_SIZE - 4);
        f->memory[offset / 4] = value; ++f->smem_writes;
    } else if (region == DADA_MUTEX_REGION) {
        assert(offset == 0);
        f->mutex = value; ++f->mutex_writes;
    } else {
        assert(region == DADA_IPCC_REGION && offset == 0x0c);
        f->ipcc = value; ++f->kicks;
    }
}
static void barrier(void *cookie) { ++((FAKE *)cookie)->barriers; }
static void stall(void *cookie, uint32_t delay)
{ assert(delay == 1); ++((FAKE *)cookie)->stalls; }
static void set(uint32_t offset, uint32_t value) { fake.memory[offset / 4] = value; }
static uint32_t get(uint32_t offset) { return fake.memory[offset / 4]; }
static uint32_t add(uint32_t item, uint32_t size)
{
    uint32_t free_at = get(PART + 12), aligned = (size + 7) & ~7u;
    uint32_t base = PART + free_at;
    assert(free_at + 16 + aligned <= PART_SIZE);
    set(base, 0xa5a5u | (item << 16)); set(base + 4, aligned);
    set(base + 8, aligned - size); set(base + 12, 0);
    set(PART + 12, free_at + 16 + aligned);
    return base + 16;
}
static void fixture(int with_out)
{
    DADA_SMEM_IO io = { &fake, read32, write32, barrier, stall };
    memset(&fake, 0, sizeof(fake));
    set(TOC, 0x434f5424u); set(TOC + 4, 1); set(TOC + 8, 1);
    set(TOC + 32, PART); set(TOC + 36, PART_SIZE); set(TOC + 44, 0x20000u);
    set(PART, 0x54525024u); set(PART + 4, 0x20000u); set(PART + 8, PART_SIZE);
    set(PART + 12, 32); set(PART + 16, PART_SIZE);
    incoming = add(DADA_SMEM_IN_ITEM, 0x158);
    set(incoming, 0x504d5324u); set(incoming + 4, 0x102u);
    set(incoming + 8, 2); set(incoming + 12, 16);
    outgoing = with_out ? add(DADA_SMEM_OUT_ITEM, 0x158) : 0;
    descriptor = add(DADA_SMEM_DESC_ITEM, 16);
    tx = add(DADA_SMEM_TX_ITEM, 128); rx = add(DADA_SMEM_RX_ITEM, 128);
    dada_smem_init(&transport, &io);
}
static void clear_counts(void)
{ fake.smem_writes = fake.mutex_writes = fake.kicks = fake.stalls = fake.barriers = 0; }
static void no_writes(void)
{ assert(!fake.smem_writes && !fake.mutex_writes && !fake.kicks); }

static void test_layout_and_allocation(void)
{
    uint32_t offset = 9, size = 9, free_at;
    fixture(0);
    assert(dada_smem_attach(&transport) == DadaSmemOk);
    assert(dada_smem_find(&transport, DADA_SMEM_RX_ITEM, &offset, &size) == DadaSmemOk);
    assert(offset == rx && size == 128);
    assert(dada_smem_find(&transport, 65536, &offset, &size) == DadaSmemInvalid);
    assert(!offset && !size);
    no_writes(); free_at = get(PART + 12);
    assert(dada_smem_prepare(&transport) == DadaSmemOk);
    assert(transport.ready && transport.outgoing == PART + free_at + 16);
    assert(get(PART + 12) == free_at + 16 + 0x158);
    assert(get(transport.outgoing) == 0x504d5324u);
    assert(get(transport.outgoing + 4) == 0x102);
    assert(get(transport.outgoing + 8) == 0x20000);
    assert(get(transport.outgoing + 12) == 16);
    assert(fake.mutex == 0 && fake.mutex_writes == 2 && fake.kicks == 1);
    clear_counts();
    assert(dada_smem_prepare(&transport) == DadaSmemOk);
    assert(!fake.smem_writes && !fake.mutex_writes && fake.kicks == 1);
    puts("SMEM: read-only discovery and bounded outgoing allocation passed");
}

static void test_malformed(void)
{
    uint32_t offset, size;
    fixture(1); set(TOC + 8, 65);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(TOC + 32, PART + 1);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(TOC + 36, DADA_SMEM_SIZE);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(PART + 8, PART_SIZE - 8);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(PART + 12, 40);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(PART + 16, PART_SIZE + 8);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(rx - 16, 0); /* corrupt metadata after the outgoing item */
    assert(dada_smem_attach(&transport) == DadaSmemOk);
    assert(dada_smem_find(&transport, DADA_SMEM_OUT_ITEM, &offset, &size) == DadaSmemInvalid);
    assert(!offset && !size);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(rx - 12, 0xfffffff8u);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(rx - 8, 129);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(rx - 8, 0x00010000u);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(rx - 8, 1); /* resulting FIFO length is not aligned */
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(outgoing, 0xdeadbeefu);
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    fixture(1); set(rx - 16, 0xa5a5u | (DADA_SMEM_OUT_ITEM << 16));
    assert(dada_smem_prepare(&transport) == DadaSmemInvalid); no_writes();
    puts("SMEM: malformed boundaries, padding, duplicates and FIFO lengths rejected before writes");
}

static void test_failure_cleanup(void)
{
    uint8_t data[8] = {0};
    fixture(1); assert(dada_smem_prepare(&transport) == DadaSmemOk);
    set(TOC, 0); clear_counts();
    assert(dada_smem_prepare(&transport) == DadaSmemWaiting);
    assert(!transport.ready && !transport.descriptor && !transport.tx && !transport.rx);
    assert(dada_smem_send(&transport, data, sizeof(data)) == DadaSmemInvalid); no_writes();
    fixture(0); fake.lock_busy = 1;
    assert(dada_smem_prepare(&transport) == DadaSmemLockBusy);
    assert(fake.mutex_writes == 10000 && fake.stalls == 10000);
    assert(!fake.smem_writes && !fake.kicks && !transport.ready && !transport.descriptor);
    fixture(0); set(PART + 16, get(PART + 12));
    assert(dada_smem_prepare(&transport) == DadaSmemNoSpace);
    assert(!fake.smem_writes && !fake.kicks && fake.mutex == 0 && !transport.ready);
    fixture(1); set(rx - 16, 0xa5a5u | (900u << 16));
    assert(dada_smem_prepare(&transport) == DadaSmemWaiting);
    assert(!transport.ready && !transport.descriptor && !transport.tx && !transport.rx);
    clear_counts(); dada_smem_detach(&transport); no_writes();
    assert(!transport.partition && transport.io.cookie == &fake);
    puts("SMEM: retries clear stale addresses; busy lock and allocation backpressure stay bounded");
}

static void test_fifo(void)
{
    uint8_t data[10] = {1,2,3,4,5,6,7,8,9,10}, output[16];
    uint8_t *memory = (uint8_t *)fake.memory;
    uint32_t i, tail, available;
    fixture(1); assert(dada_smem_prepare(&transport) == DadaSmemOk);
    set(descriptor + 4, 120); set(descriptor, 80); clear_counts();
    assert(dada_smem_send(&transport, data, sizeof(data)) == DadaSmemOk);
    for (i = 0; i < 16; ++i) assert(memory[tx + (120 + i) % 128] == (i < 10 ? data[i] : 0));
    assert(get(descriptor + 4) == 8 && fake.ipcc == 0x30000 && fake.kicks == 1);
    set(descriptor + 4, 48); set(descriptor, 64); clear_counts();
    assert(dada_smem_send(&transport, data, 8) == DadaSmemNoSpace); no_writes();
    set(descriptor + 4, 49);
    assert(dada_smem_send(&transport, data, 8) == DadaSmemInvalid); no_writes();
    set(descriptor + 8, 120); set(descriptor + 12, 16);
    for (i = 0; i < 24; ++i) memory[rx + (120 + i) % 128] = (uint8_t)(0x40 + i);
    assert(dada_smem_rx_available(&transport, &tail, &available) == DadaSmemOk);
    assert(tail == 120 && available == 24);
    assert(dada_smem_read_rx(&transport, 121, output, 11) == DadaSmemOk);
    for (i = 0; i < 11; ++i) assert(output[i] == 0x41 + i);
    assert(dada_smem_read_rx(&transport, 121, output, 24) == DadaSmemInvalid);
    assert(dada_smem_read_rx(&transport, 128, output, 1) == DadaSmemInvalid);
    assert(dada_smem_consume_rx(&transport, 9) == DadaSmemInvalid); no_writes();
    assert(dada_smem_consume_rx(&transport, 16) == DadaSmemOk);
    assert(get(descriptor + 8) == 8);
    clear_counts();
    assert(dada_smem_read_rx(&transport, 8, output, 16) == DadaSmemInvalid); /* incomplete frame */
    assert(dada_smem_consume_rx(&transport, 16) == DadaSmemInvalid); no_writes();
    set(descriptor + 12, 9);
    assert(dada_smem_rx_available(&transport, &tail, &available) == DadaSmemInvalid);
    assert(!tail && !available); no_writes();
    puts("SMEM: TX/RX wrap, zero padding, partial frames and invalid cursors passed");
}
int main(void)
{
    test_layout_and_allocation(); test_malformed(); test_failure_cleanup(); test_fifo();
    puts("SMEM transport host assertions passed; simulated memory only");
    return 0;
}
