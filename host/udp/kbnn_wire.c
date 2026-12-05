#include "kbnn_wire.h"
#include <string.h>

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}
static unsigned get16(const uint8_t *p) { return p[0] | (unsigned)p[1]<<8; }
static void put32(uint8_t *p, uint32_t v) {
    for (unsigned i=0; i<4; i++) p[i]=(uint8_t)(v>>(8*i));
}
static void put16(uint8_t *p, unsigned v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }

uint32_t kbnn_crc32(const void *data, size_t n) {
    const uint8_t *p=data;
    uint32_t c=~0u;
    for (size_t i=0; i<n; i++) {
        c^=p[i];
        for (unsigned k=0; k<8; k++) c=(c>>1)^(0xedb88320u & (0u-(c&1)));
    }
    return ~c;
}

void kbnn_cell(uint8_t out[KBNN_CELL], uint32_t id, const uint8_t *data,
               size_t length, size_t offset, uint32_t crc) {
    memset(out,0,KBNN_CELL);
    memcpy(out,"KUD1",4);
    put32(out+4,id); put16(out+8,(unsigned)length); put16(out+10,(unsigned)offset);
    put32(out+12,crc);
    size_t n=length-offset;
    if (n>KBNN_CHUNK) n=KBNN_CHUNK;
    if (n) memcpy(out+16,data+offset,n);
    put32(out+74,kbnn_crc32(out,74));
}

void kbnn_idle_cell(uint8_t out[KBNN_CELL],uint32_t sequence,uint32_t session,uint32_t *random) {
    memset(out,0,KBNN_CELL); memcpy(out,"KUD1",4);
    /* Vary even the punctured information prefix between idle codewords. */
    for (unsigned i=4; i<74; i++) {
        uint32_t x=*random; x^=x<<13; x^=x>>17; x^=x<<5;
        *random=x; out[i]=(uint8_t)x;
    }
    put16(out+8,65535);
    put32(out+4,sequence); put32(out+12,session);
    put32(out+74,kbnn_crc32(out,74));
}

void kbnn_wire_init(struct kbnn_wire_rx *r, kbnn_deliver_fn callback, void *opaque) {
    memset(r,0,sizeof(*r)); r->deliver=callback; r->opaque=opaque;
}

static void consume(struct kbnn_wire_rx *r, const uint8_t *c, uint64_t now) {
    r->cells++;
    unsigned length=get16(c+8), offset=get16(c+10);
    if (length==65535) {
        uint32_t id=get32(c+4),session=get32(c+12);
        if (r->have_idle && session==r->idle_session) {
            uint32_t delta=id-r->last_idle;
            if (!delta) r->idle_duplicates++;
            else if (delta>1 && delta<1000000) r->idle_missing+=delta-1;
        }
        r->have_idle=1; r->last_idle=id; r->idle_session=session; r->idle++; return;
    }
    if (length>KBNN_MTU || offset%KBNN_CHUNK || (length ? offset>=length : offset!=0)) {
        r->bad_cells++; return;
    }
    uint32_t id=get32(c+4), crc=get32(c+12);
    for (unsigned i=0; i<128; i++) {
        if (r->delivered[i].expires>now && r->delivered[i].id==id && r->delivered[i].crc==crc) {
            r->duplicates++; return;
        }
    }
    struct kbnn_assembly *slot=NULL, *free_slot=NULL, *oldest=&r->slots[0];
    for (unsigned i=0; i<KBNN_SLOTS; i++) {
        struct kbnn_assembly *s=&r->slots[i];
        if (s->mask && s->expires<=now) { s->mask=0; r->expired++; }
        if (!s->mask && !free_slot) free_slot=s;
        if (s->expires<oldest->expires) oldest=s;
        if (s->mask && s->id==id && s->crc==crc && s->length==length) slot=s;
    }
    if (!slot) {
        slot=free_slot ? free_slot : oldest;
        if (slot->mask) r->expired++;
        memset(slot,0,sizeof(*slot)); slot->id=id; slot->crc=crc; slot->length=(uint16_t)length;
        slot->expires=now+10000;
    }
    unsigned bit=offset/KBNN_CHUNK;
    if (slot->mask & (1u<<bit)) { r->duplicates++; return; }
    size_t n=length-offset; if (n>KBNN_CHUNK) n=KBNN_CHUNK;
    if (n) memcpy(slot->data+offset,c+16,n);
    slot->mask|=1u<<bit;
    unsigned fragments=length ? (length+KBNN_CHUNK-1)/KBNN_CHUNK : 1;
    if (slot->mask!=((1u<<fragments)-1)) return;
    if (kbnn_crc32(slot->data,length)!=crc) r->bad_packets++;
    else {
        unsigned k=r->next_delivered++%128;
        r->delivered[k].id=id; r->delivered[k].crc=crc; r->delivered[k].expires=now+60000;
        r->packets++; r->deliver(r->opaque,slot->data,length);
    }
    slot->mask=0;
}

void kbnn_wire_feed(struct kbnn_wire_rx *r, const uint8_t *data, size_t size, uint64_t now) {
    for (size_t i=0; i<size; i++) {
        r->pending[r->used++]=data[i];
        if (r->used<4) continue;
        if (memcmp(r->pending,"KUD1",4)) {
            memmove(r->pending,r->pending+1,--r->used); continue;
        }
        if (r->used<KBNN_CELL) continue;
        if (get32(r->pending+74)==kbnn_crc32(r->pending,74)) {
            consume(r,r->pending,now); r->used=0;
        } else {
            r->bad_cells++;
            memmove(r->pending,r->pending+1,--r->used);
        }
    }
}
