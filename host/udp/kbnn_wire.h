#ifndef KBNN_WIRE_H
#define KBNN_WIRE_H
#include <stddef.h>
#include <stdint.h>

#define KBNN_CELL 78
#define KBNN_CHUNK 58
#define KBNN_MTU 1472
#define KBNN_SLOTS 64

typedef void (*kbnn_deliver_fn)(void *, const uint8_t *, size_t);
struct kbnn_assembly {
    uint32_t id, crc, mask;
    uint16_t length;
    uint64_t expires;
    uint8_t data[KBNN_MTU];
};
struct kbnn_wire_rx {
    uint8_t pending[KBNN_CELL];
    size_t used;
    struct kbnn_assembly slots[KBNN_SLOTS];
    struct { uint32_t id, crc; uint64_t expires; } delivered[128];
    unsigned next_delivered;
    uint64_t cells, idle, packets, duplicates, bad_cells, bad_packets, expired;
    uint64_t idle_missing,idle_duplicates;
    uint32_t idle_session,last_idle;
    int have_idle;
    kbnn_deliver_fn deliver;
    void *opaque;
};
uint32_t kbnn_crc32(const void *, size_t);
void kbnn_cell(uint8_t out[KBNN_CELL], uint32_t id, const uint8_t *data,
               size_t length, size_t offset, uint32_t packet_crc);
void kbnn_idle_cell(uint8_t out[KBNN_CELL], uint32_t sequence,uint32_t session,uint32_t *random);
void kbnn_wire_init(struct kbnn_wire_rx *, kbnn_deliver_fn, void *);
void kbnn_wire_feed(struct kbnn_wire_rx *, const uint8_t *, size_t, uint64_t now_ms);
#endif
