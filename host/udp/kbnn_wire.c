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
    kbnn_address_cell(out,(struct kbnn_address){0,0},id,data,length,offset,crc);
}

void kbnn_address_cell(uint8_t out[KBNN_CELL], struct kbnn_address address, uint32_t id,
                       const uint8_t *data, size_t length, size_t offset, uint32_t crc) {
    size_t chunk=address.source ? KBNN_ADDR_CHUNK : KBNN_CHUNK;
    memset(out,0,KBNN_CELL);
    memcpy(out,address.source ? "KUD2" : "KUD1",4);
    put32(out+4,id); put16(out+8,(unsigned)length); put16(out+10,(unsigned)offset);
    put32(out+12,crc);
    size_t n=length-offset;
    if (n>chunk) n=chunk;
    if (n) memcpy(out+16,data+offset,n);
    if (address.source) { out[72]=address.source; out[73]=address.group; }
    put32(out+74,kbnn_crc32(out,74));
}

void kbnn_idle_cell(uint8_t out[KBNN_CELL],uint32_t sequence,uint32_t session,uint32_t *random) {
    kbnn_address_idle(out,(struct kbnn_address){0,0},sequence,session,random);
}

void kbnn_address_idle(uint8_t out[KBNN_CELL], struct kbnn_address address, uint32_t sequence,
                       uint32_t session, uint32_t *random) {
    memset(out,0,KBNN_CELL); memcpy(out,address.source ? "KUD2" : "KUD1",4);
    /* Vary even the punctured information prefix between idle codewords. */
    for (unsigned i=4; i<74; i++) {
        uint32_t x=*random; x^=x<<13; x^=x>>17; x^=x<<5;
        *random=x; out[i]=(uint8_t)x;
    }
    if (address.source) { out[72]=address.source; out[73]=address.group; }
    put16(out+8,65535);
    put32(out+4,sequence); put32(out+12,session);
    put32(out+74,kbnn_crc32(out,74));
}

void kbnn_wire_init(struct kbnn_wire_rx *r, kbnn_deliver_fn callback, void *opaque) {
    memset(r,0,sizeof(*r)); r->deliver=callback; r->opaque=opaque;
}

void kbnn_wire_join(struct kbnn_wire_rx *r, uint8_t group) {
    r->filter=1;
    r->joined[group/8]|=(uint8_t)(1u<<(group%8));
}

static int same_address(struct kbnn_address a, struct kbnn_address b) {
    return a.source==b.source && a.group==b.group;
}

static void consume(struct kbnn_wire_rx *r, const uint8_t *c, uint64_t now) {
    r->cells++;
    int tagged=c[3]=='2';
    struct kbnn_address address={0,0};
    unsigned chunk=tagged ? KBNN_ADDR_CHUNK : KBNN_CHUNK;
    if (tagged) {
        address.source=c[72]; address.group=c[73];
        if (!address.source) { r->bad_cells++; return; }
        if (r->filter && address.group && !(r->joined[address.group/8] & (1u<<(address.group%8)))) {
            r->filtered++; return;
        }
    }
    unsigned length=get16(c+8), offset=get16(c+10);
    if (length==65535) {
        uint32_t id=get32(c+4),session=get32(c+12);
        if (r->idle_source[address.source].valid && session==r->idle_source[address.source].session) {
            uint32_t delta=id-r->idle_source[address.source].sequence;
            if (!delta) r->idle_duplicates++;
            else if (delta>1 && delta<1000000) r->idle_missing+=delta-1;
        }
        r->idle_source[address.source].valid=1; r->idle_source[address.source].sequence=id;
        r->idle_source[address.source].session=session; r->idle++; return;
    }
    if (length>KBNN_MTU || offset%chunk || (length ? offset>=length : offset!=0)) {
        r->bad_cells++; return;
    }
    uint32_t id=get32(c+4), crc=get32(c+12);
    for (unsigned i=0; i<128; i++) {
        if (r->delivered[i].expires>now && r->delivered[i].id==id && r->delivered[i].crc==crc &&
            same_address(r->delivered[i].address,address)) {
            r->duplicates++; return;
        }
    }
    struct kbnn_assembly *slot=NULL, *free_slot=NULL, *oldest=&r->slots[0];
    for (unsigned i=0; i<KBNN_SLOTS; i++) {
        struct kbnn_assembly *s=&r->slots[i];
        if (s->mask && s->expires<=now) { s->mask=0; r->expired++; }
        if (!s->mask && !free_slot) free_slot=s;
        if (s->expires<oldest->expires) oldest=s;
        if (s->mask && s->id==id && s->crc==crc && s->length==length && same_address(s->address,address)) slot=s;
    }
    if (!slot) {
        slot=free_slot ? free_slot : oldest;
        if (slot->mask) r->expired++;
        memset(slot,0,sizeof(*slot)); slot->id=id; slot->crc=crc; slot->length=(uint16_t)length;
        slot->address=address; slot->expires=now+10000;
    }
    unsigned bit=offset/chunk;
    if (slot->mask & (1u<<bit)) { r->duplicates++; return; }
    size_t n=length-offset; if (n>chunk) n=chunk;
    if (n) memcpy(slot->data+offset,c+16,n);
    slot->mask|=1u<<bit;
    unsigned fragments=length ? (length+chunk-1)/chunk : 1;
    if (slot->mask!=((1u<<fragments)-1)) return;
    if (kbnn_crc32(slot->data,length)!=crc) r->bad_packets++;
    else {
        unsigned k=r->next_delivered++%128;
        r->delivered[k].id=id; r->delivered[k].crc=crc; r->delivered[k].expires=now+60000;
        r->delivered[k].address=address; r->last_packet=address;
        r->packets++; r->deliver(r->opaque,slot->data,length);
    }
    slot->mask=0;
}

void kbnn_wire_feed(struct kbnn_wire_rx *r, const uint8_t *data, size_t size, uint64_t now) {
    for (size_t i=0; i<size; i++) {
        r->pending[r->used++]=data[i];
        if (r->used<4) continue;
        if (memcmp(r->pending,"KUD",3) || (r->pending[3]!='1' && r->pending[3]!='2')) {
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
