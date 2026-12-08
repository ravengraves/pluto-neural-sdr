#ifndef KBNN_WIRE_H
#define KBNN_WIRE_H
#include <stddef.h>
#include <stdint.h>

#define KBNN_CELL 78
#define KBNN_CHUNK 58
#define KBNN_ADDR_CHUNK 56
#define KBNN_MTU 1472
#define KBNN_SLOTS 64

typedef void (*kbnn_deliver_fn)(void *, const uint8_t *, size_t);
struct kbnn_address { uint8_t source, group; };
struct kbnn_assembly {
    struct kbnn_address address;
    uint32_t id, crc, mask;
    uint16_t length;
    uint64_t expires;
    uint8_t data[KBNN_MTU];
};
struct kbnn_wire_rx {
    uint8_t pending[KBNN_CELL];
    size_t used;
    struct kbnn_assembly slots[KBNN_SLOTS];
    struct { uint32_t id, crc; uint64_t expires; struct kbnn_address address; } delivered[128];
    unsigned next_delivered;
    uint64_t cells, idle, packets, duplicates, bad_cells, bad_packets, expired;
    uint64_t idle_missing,idle_duplicates;
    struct { uint32_t session, sequence; int valid; } idle_source[256];
    /* Valid during the synchronous delivery callback. Zero source denotes KUD1. */
    struct kbnn_address last_packet;
    uint8_t joined[32];
    int filter;
    uint64_t filtered;
    kbnn_deliver_fn deliver;
    void *opaque;
};
uint32_t kbnn_crc32(const void *, size_t);
void kbnn_cell(uint8_t out[KBNN_CELL], uint32_t id, const uint8_t *data,
               size_t length, size_t offset, uint32_t packet_crc);
void kbnn_idle_cell(uint8_t out[KBNN_CELL], uint32_t sequence,uint32_t session,uint32_t *random);
/* source 0 writes the legacy format. Nonzero sources write KUD2. */
void kbnn_address_cell(uint8_t out[KBNN_CELL], struct kbnn_address, uint32_t id,
                       const uint8_t *data, size_t length, size_t offset, uint32_t packet_crc);
void kbnn_address_idle(uint8_t out[KBNN_CELL], struct kbnn_address, uint32_t sequence,
                       uint32_t session, uint32_t *random);
void kbnn_wire_join(struct kbnn_wire_rx *, uint8_t group);
void kbnn_wire_init(struct kbnn_wire_rx *, kbnn_deliver_fn, void *);
void kbnn_wire_feed(struct kbnn_wire_rx *, const uint8_t *, size_t, uint64_t now_ms);
#endif
