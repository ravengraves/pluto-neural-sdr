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
    puts("PASS UDP framing: all lengths, ordering, duplicates, corruption, loss, resync, expiry");
    return 0;
}
