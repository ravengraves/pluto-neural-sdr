/* Ordinary UDP range probe/echo application; it has no Pluto dependencies. */
#define _POSIX_C_SOURCE 200809L
#include "kbnn_wire.h"
#include <arpa/inet.h>
#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t stopped;
static void handler(int sig) { (void)sig; stopped=1; }
static uint64_t now_us(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000000+(uint64_t)t.tv_nsec/1000;
}
static void put32(uint8_t *p,uint32_t v) { for (unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(8*i)); }
static uint32_t get32(const uint8_t *p) { return p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static struct sockaddr_in endpoint(const char *s) {
    char b[100]; if (strlen(s)>=sizeof(b)) exit(2); strcpy(b,s);
    char *p=strrchr(b,':'); if (!p) exit(2); *p++=0;
    char *end; long port=strtol(p,&end,10);
    struct sockaddr_in a={.sin_family=AF_INET,.sin_port=htons((uint16_t)port)};
    if (*end || port<1 || port>65535 || inet_pton(AF_INET,b,&a.sin_addr)!=1) exit(2);
    return a;
}
int main(int argc,char **argv) {
    const char *listen="127.0.0.1:5001",*send="127.0.0.1:5000";
    unsigned count=100,size=128,interval=500; int echo=0;
    for (int i=1;i<argc;i++) {
        if (!strcmp(argv[i],"--echo")) { echo=1; continue; }
        if (!strcmp(argv[i],"--help")) {
            printf("%s [--echo] [--listen IP:PORT] [--send IP:PORT] [--count 100] [--size 128] [--interval-ms 500]\n",argv[0]); return 0;
        }
        if (i+1==argc) return 2;
        const char *k=argv[i],*v=argv[++i];
        if (!strcmp(k,"--listen")) listen=v;
        else if (!strcmp(k,"--send")) send=v;
        else if (!strcmp(k,"--count")) count=(unsigned)strtoul(v,NULL,10);
        else if (!strcmp(k,"--size")) size=(unsigned)strtoul(v,NULL,10);
        else if (!strcmp(k,"--interval-ms")) interval=(unsigned)strtoul(v,NULL,10);
        else return 2;
    }
    if (!count || count>1000000 || size<24 || size>KBNN_MTU || interval<20) return 2;
    signal(SIGINT,handler); signal(SIGTERM,handler);
    int fd=socket(AF_INET,SOCK_DGRAM,0);
    struct sockaddr_in local=endpoint(listen),dest=endpoint(send);
    if (fd<0 || bind(fd,(struct sockaddr *)&local,sizeof(local))) { perror("bind"); return 1; }
    uint8_t *seen=calloc(count,1); if (!seen) return 1;
    unsigned sent=0,received=0,corrupt=0,duplicate=0;
    double rtt_total=0,rtt_min=1e12,rtt_max=0;
    uint64_t next=now_us(),last=next;
    uint32_t run=(uint32_t)next^(uint32_t)getpid();
    printf("%s listen=%s send=%s size=%u interval_ms=%u\n",echo?"ECHO":"PROBE",listen,send,size,interval); fflush(stdout);
    while (!stopped && (echo || sent<count || (received<sent && now_us()<last+5000000))) {
        uint64_t now=now_us();
        if (!echo && sent<count && now>=next) {
            uint8_t data[KBNN_MTU];
            for (unsigned i=0;i<size;i++) data[i]=(uint8_t)(i*71+sent*17);
            memcpy(data,"KPR1",4); put32(data+4,run); put32(data+8,sent);
            put32(data+12,(uint32_t)now); put32(data+16,(uint32_t)(now>>32));
            put32(data+size-4,kbnn_crc32(data,size-4));
            if (sendto(fd,data,size,0,(struct sockaddr *)&dest,sizeof(dest))!=(ssize_t)size) { perror("sendto"); break; }
            sent++; last=now; next=now+(uint64_t)interval*1000;
        }
        struct pollfd p={.fd=fd,.events=POLLIN};
        if (poll(&p,1,10)<=0) continue;
        uint8_t data[KBNN_MTU+1]; ssize_t length=recv(fd,data,sizeof(data),MSG_TRUNC);
        if (length<24 || length>KBNN_MTU || memcmp(data,"KPR1",4) || get32(data+length-4)!=kbnn_crc32(data,(size_t)length-4)) { corrupt++; continue; }
        if (echo) {
            if (sendto(fd,data,(size_t)length,0,(struct sockaddr *)&dest,sizeof(dest))==length) received++;
            continue;
        }
        unsigned seq=get32(data+8);
        if ((unsigned)length!=size || get32(data+4)!=run || seq>=sent) { corrupt++; continue; }
        if (seen[seq]) { duplicate++; continue; }
        seen[seq]=1; received++;
        uint64_t time=(uint64_t)get32(data+12)|((uint64_t)get32(data+16)<<32);
        double rtt=(now_us()-time)/1000.; rtt_total+=rtt;
        if (rtt<rtt_min) rtt_min=rtt;
        if (rtt>rtt_max) rtt_max=rtt;
        printf("reply seq=%u bytes=%zd rtt_ms=%.2f received=%u/%u\n",seq,length,rtt,received,sent); fflush(stdout);
    }
    if (echo) printf("SUMMARY echo_packets=%u corrupt=%u\n",received,corrupt);
    else printf("SUMMARY sent=%u received=%u lost=%u loss_pct=%.2f corrupt=%u duplicates=%u rtt_min_ms=%.2f rtt_mean_ms=%.2f rtt_max_ms=%.2f\n",
        sent,received,sent-received,sent?100.*(sent-received)/sent:0,corrupt,duplicate,
        received?rtt_min:0,received?rtt_total/received:0,rtt_max);
    free(seen); close(fd); return corrupt?1:0;
}
