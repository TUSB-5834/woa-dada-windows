#ifndef DADA_SMEM_TRANSPORT_H
#define DADA_SMEM_TRANSPORT_H
#include <stddef.h>
#include <stdint.h>

/* Port of the SMEM and GLINK FIFO operations in Ace link.c@631adde2.
 * The OS supplies register access, ordering, and bounded delay callbacks. */
#define DADA_SMEM_SIZE 0x200000u
#define DADA_SMEM_REGION 0u
#define DADA_MUTEX_REGION 1u
#define DADA_IPCC_REGION 2u
#define DADA_SMEM_IN_ITEM 443u
#define DADA_SMEM_OUT_ITEM 429u
#define DADA_SMEM_DESC_ITEM 478u
#define DADA_SMEM_TX_ITEM 479u
#define DADA_SMEM_RX_ITEM 480u

typedef enum {
    DadaSmemOk, DadaSmemWaiting, DadaSmemInvalid,
    DadaSmemLockBusy, DadaSmemNoSpace
} DADA_SMEM_RESULT;
typedef struct {
    void *cookie;
    uint32_t (*read32)(void *, unsigned region, uint32_t offset);
    void (*write32)(void *, unsigned region, uint32_t offset, uint32_t value);
    void (*fence)(void *);
    void (*stall_us)(void *, uint32_t);
} DADA_SMEM_IO;
typedef struct {
    DADA_SMEM_IO io;
    uint32_t partition, partition_size;
    uint32_t incoming, outgoing, descriptor;
    uint32_t tx, tx_length, rx, rx_length;
    unsigned ready;
} DADA_SMEM;

void dada_smem_init(DADA_SMEM *, const DADA_SMEM_IO *);
void dada_smem_detach(DADA_SMEM *);
/* attach/find only read shared memory. prepare may allocate/publish the
 * outgoing SMP2P item and must be explicitly enabled by the caller. */
DADA_SMEM_RESULT dada_smem_attach(DADA_SMEM *);
DADA_SMEM_RESULT dada_smem_find(DADA_SMEM *, uint32_t item,
    uint32_t *offset, uint32_t *size);
DADA_SMEM_RESULT dada_smem_prepare(DADA_SMEM *);
DADA_SMEM_RESULT dada_smem_send(DADA_SMEM *, const void *, size_t);
DADA_SMEM_RESULT dada_smem_rx_available(DADA_SMEM *, uint32_t *tail, uint32_t *size);
DADA_SMEM_RESULT dada_smem_read_rx(DADA_SMEM *, uint32_t offset, void *, size_t);
DADA_SMEM_RESULT dada_smem_consume_rx(DADA_SMEM *, uint32_t size);
void dada_smem_kick(DADA_SMEM *, uint32_t signal);
#endif
