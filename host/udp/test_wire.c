#include "kbnn_wire.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t expected[KBNN_MTU];
static unsigned delivered;
static size_t expected_length;
static void accept(void *unused,const uint8_t *data,size_t length) {
    (void)unused;
    assert(length==expected_length && !memcmp(data,expected,length)); delivered++;
}
static void test_addressed(void) {
    struct kbnn_wire_rx rx;
    struct kbnn_address a={7,18}, b={203,18}, unjoined={7,19};
    uint8_t cell[KBNN_CELL];
    kbnn_wire_init(&rx,accept,NULL);
    kbnn_wire_join(&rx,18);
    expected_length=KBNN_MTU; delivered=0;
    uint32_t crc=kbnn_crc32(expected,expected_length);
    /* Same sequence, payload and packet CRC must stay distinct per sender. */
    for (unsigned offset=0;offset<expected_length;offset+=KBNN_ADDR_CHUNK) {
        kbnn_address_cell(cell,unjoined,9,expected,expected_length,offset,crc);
        kbnn_wire_feed(&rx,cell,sizeof(cell),100);
        kbnn_address_cell(cell,a,9,expected,expected_length,offset,crc);
        kbnn_wire_feed(&rx,cell,sizeof(cell),100);
        if (offset+KBNN_ADDR_CHUNK>=expected_length) {
            assert(delivered==1 && rx.last_packet.source==a.source && rx.last_packet.group==18);
        }
        kbnn_address_cell(cell,b,9,expected,expected_length,offset,crc);
        kbnn_wire_feed(&rx,cell,sizeof(cell),100);
    }
    assert(delivered==2 && rx.last_packet.source==b.source && rx.filtered==27);
    kbnn_wire_feed(&rx,cell,sizeof(cell),101);
    assert(delivered==2 && rx.duplicates==1);
    expected_length=0;
    struct kbnn_address broadcast={7,0};
    kbnn_address_cell(cell,broadcast,9,expected,0,0,kbnn_crc32(expected,0));
    cell[72]^=1; kbnn_wire_feed(&rx,cell,sizeof(cell),102);
    assert(delivered==2 && rx.bad_cells==1); // Source is covered by cell CRC.
    cell[72]^=1; kbnn_wire_feed(&rx,cell,sizeof(cell),103);
    assert(delivered==3 && rx.last_packet.source==7 && rx.last_packet.group==0);
    kbnn_cell(cell,9,expected,0,0,kbnn_crc32(expected,0));
    kbnn_wire_feed(&rx,cell,sizeof(cell),104);
    assert(delivered==4 && rx.last_packet.source==0); // Legacy is broadcast.
    uint32_t random=1293;
    for (unsigned i=0;i<5;i++) {
        kbnn_address_idle(cell,a,100+i,44,&random); kbnn_wire_feed(&rx,cell,KBNN_CELL,105);
        kbnn_address_idle(cell,b,8000+i,44,&random); kbnn_wire_feed(&rx,cell,KBNN_CELL,105);
    }
    assert(rx.idle==10 && !rx.idle_missing && !rx.idle_duplicates);
    kbnn_address_idle(cell,a,106,44,&random); kbnn_wire_feed(&rx,cell,KBNN_CELL,106);
    assert(rx.idle_missing==1);
    /* Opening a group cannot complete an earlier packet from a different group. */
    expected_length=57; delivered=0; kbnn_wire_init(&rx,accept,NULL);
    uint32_t short_crc=kbnn_crc32(expected,expected_length);
    kbnn_address_cell(cell,a,14,expected,expected_length,0,short_crc);
    kbnn_wire_feed(&rx,cell,KBNN_CELL,200);
    kbnn_address_cell(cell,unjoined,14,expected,expected_length,56,short_crc);
    kbnn_wire_feed(&rx,cell,KBNN_CELL,200);
    assert(!delivered);
    kbnn_address_cell(cell,a,14,expected,expected_length,56,short_crc);
    kbnn_wire_feed(&rx,cell,KBNN_CELL,201);
    assert(delivered==1 && rx.last_packet.group==a.group);
    kbnn_address_cell(cell,unjoined,14,expected,expected_length,0,short_crc);
    kbnn_wire_feed(&rx,cell,KBNN_CELL,201);
    assert(delivered==2 && rx.last_packet.group==unjoined.group);
    puts("PASS addressed UDP: sender isolation, MTU, broadcast, group filtering, protected tags, per-source idle gaps");
}
int main(void) {
    assert(kbnn_crc32("123456789",9)==0xcbf43926);
    for (size_t i=0;i<sizeof(expected);i++) expected[i]=(uint8_t)(i*71+19);
    memcpy(expected+7,"KUD1",4); /* Payload magic must never become a false datagram. */
    const unsigned lengths[]={0,1,57,58,59,78,128,1024,KBNN_MTU};
    struct kbnn_wire_rx r;
    for (unsigned k=0;k<sizeof(lengths)/sizeof(lengths[0]);k++) {
        expected_length=lengths[k]; delivered=0; kbnn_wire_init(&r,accept,NULL);
        unsigned fragments=expected_length?(unsigned)((expected_length+57)/58):1;
        uint8_t cells[26][KBNN_CELL];
        for (unsigned j=0;j<fragments;j++) kbnn_cell(cells[j],k,expected,expected_length,j*58,kbnn_crc32(expected,expected_length));
        /* Reverse order, byte-at-a-time input and duplicated fragments. */
        for (unsigned j=fragments;j>0;j--) {
            for (unsigned b=0;b<KBNN_CELL;b++) kbnn_wire_feed(&r,cells[j-1]+b,1,100);
            kbnn_wire_feed(&r,cells[j-1],KBNN_CELL,100);
        }
        assert(delivered==1);
        for (unsigned j=0;j<fragments;j++) kbnn_wire_feed(&r,cells[j],KBNN_CELL,100);
        assert(delivered==1);
    }
    expected_length=128; delivered=0; kbnn_wire_init(&r,accept,NULL);
    uint8_t c[3][KBNN_CELL];
    for (unsigned j=0;j<3;j++) kbnn_cell(c[j],10,expected,128,j*58,kbnn_crc32(expected,128));
    kbnn_wire_feed(&r,c[0],KBNN_CELL,100); kbnn_wire_feed(&r,c[2],KBNN_CELL,100);
    assert(!delivered); /* Lost fragment must not produce a truncated packet. */
    c[1][20]^=1; kbnn_wire_feed(&r,c[1],KBNN_CELL,100); assert(!delivered);
    /* Arbitrary byte deletion and noise, then an independently framed packet. */
    kbnn_wire_feed(&r,c[1]+37,41,101);
    uint8_t garbage[117]; memset(garbage,0xa5,sizeof(garbage)); kbnn_wire_feed(&r,garbage,sizeof(garbage),101);
    for (unsigned j=0;j<3;j++) {
        kbnn_cell(c[j],11,expected,128,j*58,kbnn_crc32(expected,128)); kbnn_wire_feed(&r,c[j],KBNN_CELL,102);
    }
    assert(delivered==1 && r.bad_cells>0);
    /* A CRC-valid fragment with a different whole-packet CRC is isolated. */
    delivered=0; kbnn_wire_init(&r,accept,NULL);
    for (unsigned j=0;j<3;j++) {
        kbnn_cell(c[j],12,expected,128,j*58,kbnn_crc32(expected,128)^1); kbnn_wire_feed(&r,c[j],78,103);
    }
    assert(!delivered && r.bad_packets==1);
    /* Timed-out fragments cannot combine with a delayed tail. */
    kbnn_wire_init(&r,accept,NULL);
    for (unsigned j=0;j<3;j++) kbnn_cell(c[j],13,expected,128,j*58,kbnn_crc32(expected,128));
    kbnn_wire_feed(&r,c[0],78,100); kbnn_wire_feed(&r,c[1],78,10200); kbnn_wire_feed(&r,c[2],78,10201);
    assert(!delivered && r.expired==1);
    kbnn_wire_init(&r,accept,NULL);
    uint32_t random=918723;
    for (unsigned i=0;i<10000;i++) {
        kbnn_idle_cell(c[0],i,99,&random); kbnn_wire_feed(&r,c[0],78,i);
    }
    assert(!delivered && !r.bad_cells && r.idle==10000);
    assert(!r.idle_missing && !r.idle_duplicates);
    kbnn_idle_cell(c[0],10002,99,&random); kbnn_wire_feed(&r,c[0],78,10001);
    kbnn_wire_feed(&r,c[0],78,10002);
    assert(r.idle_missing==2 && r.idle_duplicates==1);
    kbnn_idle_cell(c[0],1,100,&random); kbnn_wire_feed(&r,c[0],78,10003);
    assert(r.idle_missing==2); /* A peer reboot is not a huge loss counter jump. */
    test_addressed();
    puts("PASS UDP framing: all lengths, ordering, duplicates, corruption, loss, resync, expiry");
    return 0;
}
