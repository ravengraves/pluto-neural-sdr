/* Host-side bidirectional UDP <-> Pluto TDD modem. See README.md. */
#define _GNU_SOURCE
#include "kbnn_wire.h"
#include "kbnn_radio_quality.h"
#include "kbnn_reliability.h"
#include <iio.h>
#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netdb.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

enum { MODE=2,TONE_AMP=4,MCS=11,SIGMA2=12,W_SCALE=13,TX_BLOCKS=14,RX_OK=16,RX_BAD=17,
       RX_FRAMES=19,RX_OVERRUN=23,TX_UNDERRUN=24,RX_LEVEL=29,AGC_CFG=33,AGC_STAT=34,
       BOOT_PROFILE=35,BOOT_STATUS=36,PROFILE_REQUEST=37,ACTIVE_PROFILE=38,LINK_STATUS=39,NODE_ADDRESS=60,BNN_CTRL=40,TXMASK=45,RXMASK=46,RX_NOISE=47,RX_SIG=48,SYNC_CTL=49,
       TDD_CFG=51,TDD_STAT=52,RX_MCS=53,BAND_CFG=54,TDD_TIME=55,ULOFF=56 };
#define QUEUE 256

struct node {
    const char *ip,*uri,*role,*listen,*forward,*nn_path,*nn_mode;
    struct kbnn_reliability nn;
    struct kbnn_address address;
    int tagged_rx, align_cells;
    unsigned slots,txmask,rxmask,mod,repeat,tx_batch,rx_batch,kernel_buffers;
    int decoder_on,plane_on,history_option;
    int profile_request,frame_profile,follow_profile,live_profile;
    uint32_t learned_profile;
    int txmask_set,rxmask_set,rx_bandwidth_set,nn_experimental;
    double frequency,tx_gain,rx_gain,rx_bandwidth,seconds;
    unsigned band,eblk,iters,guard,rs;
    unsigned squelch_seed;
    int squelch_gain_comp;
    int ctl,sock,hub,ta,rx_gain_auto;
    uint32_t sequence,packet_id,random,w_word,idle_sequence,session;
    struct iio_context *phy_ctx,*tx_ctx,*rx_ctx;
    struct iio_device *phy,*tx_dev,*rx_dev;
    struct iio_channel *rx_rf,*tx_rf;
    struct iio_buffer *tx_buf,*rx_buf;
    pthread_t tx_thread,rx_thread;
    int tx_started,rx_started,configured,agc;
    atomic_bool stop;
    pthread_mutex_t queue_lock,dest_lock,wire_lock;
    uint8_t queue[QUEUE][KBNN_CELL];
    unsigned head,count;
    struct sockaddr_in destination;
    int has_destination,fixed_destination;
    struct kbnn_wire_rx wire;
    atomic_ulong udp_in,udp_out,udp_drop,no_destination,tx_timeouts,rx_timeouts;
    atomic_ulong rx_bytes,tx_bytes;
    double last_sigma,pending_sigma;
    unsigned rephases,last_nominal;
};
static struct node n={.profile_request=-1,.ctl=-1,.sock=-1,.ip="",.role="hub",
    .listen="127.0.0.1:5000",.frequency=906e6,.tx_gain=0,.rx_gain=73,.rx_gain_auto=1,.rx_bandwidth=2000000,.band=24,.eblk=50,.iters=12,.guard=1,
    .queue_lock=PTHREAD_MUTEX_INITIALIZER,.dest_lock=PTHREAD_MUTEX_INITIALIZER,
    .wire_lock=PTHREAD_MUTEX_INITIALIZER,.slots=3,.repeat=4,.nn_mode="off"};
static volatile sig_atomic_t interrupted;
static volatile sig_atomic_t requested_mode=-1;
static void nn_signal(int sig) { requested_mode=sig==SIGUSR1?1:0; }
static void signal_handler(int sig) { (void)sig; interrupted=1; }
static uint64_t millis(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t);
    return (uint64_t)t.tv_sec*1000+(uint64_t)t.tv_nsec/1000000;
}
static void pause_ms(unsigned ms) { struct timespec t={ms/1000,(long)(ms%1000)*1000000}; nanosleep(&t,NULL); }
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;
}
static void put32(uint8_t *p,uint32_t v) { for (unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(8*i)); }
static void fatal(const char *message) { fprintf(stderr,"ERROR: %s\n",message); exit(1); }
static double number(const char *text) {
    char *end; errno=0; double value=strtod(text,&end);
    if (errno || end==text || *end || !isfinite(value)) fatal("invalid numeric option");
    return value;
}
static void iio_check(int r,const char *what) {
    if (r<0) { char b[200]; snprintf(b,sizeof(b),"%s: %s",what,strerror(-r)); fatal(b); }
}

/* Existing kbnn_ctl control protocol. All application data uses libiio. */
static int reg_op(unsigned reg,uint32_t *value,int write) {
    uint8_t request[24]={0},reply[64];
    uint32_t seq=++n.sequence;
    put32(request,0x3143424b); put32(request+4,seq); request[8]=1;
    request[12]=(uint8_t)(write?2:3); request[14]=(uint8_t)(write?8:4);
    put32(request+16,reg*4); if (write) put32(request+20,*value);
    for (unsigned attempt=0;attempt<3;attempt++) {
        if (send(n.ctl,request,write?24:20,0)<0) continue;
        uint64_t end=millis()+300;
        while (millis()<end) {
            struct pollfd p={.fd=n.ctl,.events=POLLIN};
            int64_t left=(int64_t)end-(int64_t)millis();
            if (left<=0 || poll(&p,1,(int)left)<=0) break;
            ssize_t size=recv(n.ctl,reply,sizeof(reply),0);
            if (size<20 || get32(reply)!=0x3152424b || get32(reply+4)!=seq) continue;
            if (reply[10] || reply[11] || reply[17]) return -1;
            if (!write) { if (size<24 || reply[18]!=4) return -1; *value=get32(reply+20); }
            return 0;
        }
    }
    return -1;
}
static uint32_t rd(unsigned reg) {
    uint32_t v=0;
    if (reg_op(reg,&v,0)) fatal("register service unavailable; run host/pluto_ctl.py bootstrap --ip ADDRESS --images");
    return v;
}
static void wr(unsigned reg,uint32_t v) {
    if (reg_op(reg,&v,1)) fatal("FPGA register write failed");
}
static struct sockaddr_in endpoint(const char *text) {
    char copy[256]; if (strlen(text)>=sizeof(copy)) fatal("endpoint too long");
    strcpy(copy,text); char *colon=strrchr(copy,':');
    if (!colon) fatal("endpoint must be IPv4:PORT");
    *colon++=0; char *end; long port=strtol(colon,&end,10);
    if (*end || port<1 || port>65535) fatal("invalid UDP port");
    struct sockaddr_in a={.sin_family=AF_INET,.sin_port=htons((uint16_t)port)};
    if (inet_pton(AF_INET,copy,&a.sin_addr)!=1) fatal("endpoint needs a numeric IPv4 address");
    return a;
}
static struct iio_context *context(const char *uri) {
    struct iio_context *c=iio_create_context_from_uri(uri);
    if (!c) { perror("iio_create_context_from_uri"); fatal("cannot open Pluto"); }
    iio_check(iio_context_set_timeout(c,10000),"IIO timeout"); return c;
}
static struct iio_device *device(struct iio_context *c,const char *name) {
    struct iio_device *d=iio_context_find_device(c,name); if (!d) fatal(name); return d;
}
static struct iio_channel *channel(struct iio_device *d,const char *name,int output) {
    struct iio_channel *c=iio_device_find_channel(d,name,output); if (!c) fatal(name); return c;
}
static void attr(struct iio_channel *c,const char *key,long long value) {
    iio_check(iio_channel_attr_write_longlong(c,key,value),key);
}
static void check_attr(struct iio_channel *c,const char *key,long long expected,long long tolerance) {
    long long actual;
    iio_check(iio_channel_attr_read_longlong(c,key,&actual),key);
    if (llabs(actual-expected)>tolerance) {
        char message[200];
        snprintf(message,sizeof(message),"%s readback %lld, expected %lld (+/-%lld)",key,actual,expected,tolerance);
        fatal(message);
    }
}
static void text_attr(struct iio_channel *c,const char *key,const char *value) {
    char actual[100];
    iio_check((int)iio_channel_attr_write(c,key,value),key);
    iio_check((int)iio_channel_attr_read(c,key,actual,sizeof(actual)),key);
    actual[strcspn(actual,"\r\n")]=0;
    if (strcmp(actual,value)) fatal("radio text attribute readback mismatch");
}
static void device_text_attr(struct iio_device *d,const char *key,const char *value) {
    char actual[100];
    iio_check((int)iio_device_attr_write(d,key,value),key);
    iio_check((int)iio_device_attr_read(d,key,actual,sizeof(actual)),key);
    actual[strcspn(actual,"\r\n")]=0;
    if (strcmp(actual,value)) fatal("radio device attribute readback mismatch");
}
static uint32_t spi_rd(unsigned reg) {
    uint32_t v; iio_check(iio_device_reg_read(n.phy,reg,&v),"AD9361 SPI read"); return v;
}
static void spi_wr(unsigned reg,uint32_t value) {
    iio_check(iio_device_reg_write(n.phy,reg,value),"AD9361 SPI write");
}

static void cleanup(void) {
    atomic_store(&n.stop,1);
    if (n.configured && n.ctl>=0) {
        uint32_t v=0; reg_op(MODE,&v,1); reg_op(AGC_CFG,&v,1);
        if (n.align_cells) reg_op(NODE_ADDRESS,&v,1);
    }
    if (n.tx_buf) iio_buffer_cancel(n.tx_buf);
    if (n.rx_buf) iio_buffer_cancel(n.rx_buf);
    if (n.tx_started) pthread_join(n.tx_thread,NULL);
    if (n.rx_started) pthread_join(n.rx_thread,NULL);
    if (n.agc && n.phy) {
        uint32_t v;
        if (!iio_device_reg_read(n.phy,0xfb,&v)) (void)iio_device_reg_write(n.phy,0xfb,v&~1u);
    }
    if (n.tx_buf) iio_buffer_destroy(n.tx_buf);
    if (n.rx_buf) iio_buffer_destroy(n.rx_buf);
    if (n.tx_ctx && n.tx_ctx!=n.phy_ctx) iio_context_destroy(n.tx_ctx);
    if (n.rx_ctx && n.rx_ctx!=n.phy_ctx && n.rx_ctx!=n.tx_ctx) iio_context_destroy(n.rx_ctx);
    if (n.phy_ctx) iio_context_destroy(n.phy_ctx);
    if (n.sock>=0) close(n.sock);
    if (n.ctl>=0) close(n.ctl);
}

static void delivered(void *opaque,const uint8_t *data,size_t length) {
    (void)opaque;
    pthread_mutex_lock(&n.dest_lock);
    int has=n.has_destination; struct sockaddr_in dest=n.destination;
    pthread_mutex_unlock(&n.dest_lock);
    if (!has) { atomic_fetch_add(&n.no_destination,1); return; }
    uint8_t tagged[6+KBNN_MTU];
    if (n.tagged_rx) {
        memcpy(tagged,"KUA1",4);
        tagged[4]=n.wire.last_packet.source; tagged[5]=n.wire.last_packet.group;
        memcpy(tagged+6,data,length);
        data=tagged; length+=6;
    }
    if (sendto(n.sock,data,length,0,(struct sockaddr *)&dest,sizeof(dest))==(ssize_t)length)
        atomic_fetch_add(&n.udp_out,1);
    else atomic_fetch_add(&n.udp_drop,1);
}
static void enqueue(const uint8_t *data,size_t length) {
    unsigned chunk=n.address.source ? KBNN_ADDR_CHUNK : KBNN_CHUNK;
    unsigned fragments=length ? (unsigned)((length+chunk-1)/chunk) : 1;
    pthread_mutex_lock(&n.queue_lock);
    if (fragments>QUEUE-n.count) { atomic_fetch_add(&n.udp_drop,1); pthread_mutex_unlock(&n.queue_lock); return; }
    uint32_t id=++n.packet_id,crc=kbnn_crc32(data,length);
    for (unsigned i=0;i<fragments;i++) {
        kbnn_address_cell(n.queue[(n.head+n.count)%QUEUE],n.address,id,data,length,i*chunk,crc); n.count++;
    }
    pthread_mutex_unlock(&n.queue_lock); atomic_fetch_add(&n.udp_in,1);
}
static void *transmit(void *unused) {
    (void)unused;
    while (!atomic_load(&n.stop)) {
        uint8_t *p=iio_buffer_start(n.tx_buf);
        pthread_mutex_lock(&n.queue_lock);
        for (unsigned i=0;i<n.tx_batch;i++,p+=KBNN_CELL) {
            if (n.count) { memcpy(p,n.queue[n.head],KBNN_CELL); n.head=(n.head+1)%QUEUE; n.count--; }
            else kbnn_address_idle(p,n.address,n.idle_sequence++,n.session,&n.random);
        }
        pthread_mutex_unlock(&n.queue_lock);
        ssize_t r=iio_buffer_push(n.tx_buf);
        if (r>0) atomic_fetch_add(&n.tx_bytes,(unsigned long)r);
        if (r<0 && !atomic_load(&n.stop)) {
            if (r==-ETIMEDOUT || r==-EAGAIN) { atomic_fetch_add(&n.tx_timeouts,1); pause_ms(20); }
            else { fprintf(stderr,"TX IIO: %s\n",strerror((int)-r)); atomic_store(&n.stop,1); }
        }
    }
    return NULL;
}
static void *receive(void *unused) {
    (void)unused;
    while (!atomic_load(&n.stop)) {
        ssize_t r=iio_buffer_refill(n.rx_buf);
        if (r<0) {
            if (atomic_load(&n.stop)) break;
            if (r==-ETIMEDOUT || r==-EAGAIN) { atomic_fetch_add(&n.rx_timeouts,1); continue; }
            fprintf(stderr,"RX IIO: %s\n",strerror((int)-r)); atomic_store(&n.stop,1); break;
        }
        pthread_mutex_lock(&n.wire_lock);
        atomic_fetch_add(&n.rx_bytes,(unsigned long)r);
        kbnn_wire_feed(&n.wire,iio_buffer_start(n.rx_buf),(size_t)r,millis());
        pthread_mutex_unlock(&n.wire_lock);
    }
    return NULL;
}

static void setup_radio(void) {
    uint32_t version=rd(1);
    bool rich_demod=(version>>16)==9;
    if (rd(0)!=0x4b424e4e || ((version>>16)!=7 && (version>>16)!=8 && !rich_demod) || (version&0xe401)!=0xe401 ||
        ((version>>16)==8 && rd(61)!=0x48430421u) || (rich_demod && rd(61)!=0x52424431u))
        fatal("requires current TDD firmware with phase-scrambled repetition and AGC");
    if (n.profile_request==1 && !(version&0x40)) fatal("automatic frame profiles require feature 0x0040");
    n.live_profile=(version&0x80)!=0;
    n.frame_profile=(version&0x40) && n.profile_request!=0;
    n.follow_profile=n.frame_profile && !n.hub;
    if(n.frame_profile && n.hub && n.eblk<5) fatal("NR profile eblk must be at least five");
    if(n.frame_profile && n.hub && n.repeat>1 && (n.mod+1u)*(unsigned)__builtin_popcount(n.band)>4)
        fatal("repeat RAM supports up to four QPSK, two 16-QAM or one 64-QAM subcarrier groups");
    uint32_t mask=n.follow_profile || n.slots==32?0xffffffffu:(1u<<n.slots)-1;
    if(!n.txmask_set)n.txmask=n.hub?1:mask&~1u;
    if(!n.rxmask_set)n.rxmask=n.hub?mask&~1u:1;
    if((!n.txmask && !n.follow_profile) || !n.rxmask || ((n.txmask|n.rxmask)&~mask) || (n.txmask&n.rxmask) || ((n.txmask&1)!= (unsigned)n.hub))fatal("invalid/disjoint slot masks or slot-0 owner");
    if(!n.tx_batch)n.tx_batch=n.follow_profile ? 64 : n.band==24?4:n.hub?(8u<<n.mod):64;
    if(!n.rx_batch)n.rx_batch=n.follow_profile ? 16 : n.band==24?8:n.hub?64:(8u<<n.mod);
    if(!n.kernel_buffers)n.kernel_buffers=4;
    if((n.tx_batch&1) || (n.rx_batch&1) || n.kernel_buffers>8)fatal("DMA cell batches must be even; kernel buffers must be 1..8");
    if(!n.rx_bandwidth_set)n.rx_bandwidth=!n.frame_profile && n.band==24?2000000:6144000;
    if(n.follow_profile && !(n.rxmask&1u))fatal("automatic UE must receive the NR reference slot");
    if(n.nn_path && !n.follow_profile && !n.nn_experimental && (n.band!=255 || n.eblk!=20 || n.iters!=6 || n.repeat!=1))
        fatal("NN training profile is full-band/e20/6iter/R1; use --nn-profile experimental for other profiles");
    if(n.band!=24 && !(version&8))fatal("wideband streaming requires DMA-valid firmware (feature 0x0008); flash the updated verified image");
    n.squelch_gain_comp=(version&0x8000)!=0;
    if (rd(MODE)!=0) fatal("modem already active; stop its current owner before starting this node");
    uint32_t address_reg=rd(NODE_ADDRESS);
    n.align_cells=address_reg>>16==0x4d43 && (rd(LINK_STATUS)&(1u<<13));
    if (n.address.source && (!n.frame_profile || !n.align_cells))
        fatal("addressed multicast requires automatic profiles and multicast firmware");
    uint32_t ctrl=rd(BNN_CTRL);
    if(n.decoder_on) {
        uint32_t status=(rd(44)>>12)&15;
        bool ready=(version&0x20) && (status&8) ? (status & (1u<<n.mod)) != 0 :
                                                  status == (1u|(n.mod<<1));
        if(!(version&16) || (n.follow_profile ? status!=15 : !ready))
            fatal("load and verify a matching decoder model before enabling it");
    }
    uint32_t plane_mod=(ctrl>>8)&15;
    if(n.history_option && !rich_demod) fatal("--history requires RBD1 firmware");
    if(!rich_demod && n.plane_on && (!(ctrl&1u) || (plane_mod!=15 && (n.follow_profile || plane_mod!=n.mod))))
        fatal("swap a matching plane image before enabling it");
    n.configured=1; wr(MODE,0); wr(AGC_CFG,0);
    if (address_reg>>16==0x4d43) {
        wr(NODE_ADDRESS,(n.align_cells ? 0x100u : 0u) | n.address.source);
        if ((rd(NODE_ADDRESS)&255)!=n.address.source) fatal("node address readback mismatch");
    }
    wr(BNN_CTRL,(ctrl&~7u) | (n.plane_on?(rich_demod?1u:(ctrl&3u)):0u) | (n.decoder_on?4u:0u));
    n.phy_ctx=context(n.uri); n.phy=device(n.phy_ctx,"ad9361-phy");
    spi_wr(0xfb,spi_rd(0xfb)&~1u);
    char value[100];
    iio_check((int)iio_device_debug_attr_read(n.phy,"adi,frequency-division-duplex-mode-enable",value,sizeof(value)),"FDD mode check");
    if (atoi(value)!=1) fatal("AD9361 is in obsolete TDD driver mode; reboot the Pluto");
    iio_check((int)iio_device_attr_write(n.phy,"ensm_mode","pinctrl_fdd_indep"),"ENSM pin control");
    n.rx_rf=channel(n.phy,"voltage0",0); n.tx_rf=channel(n.phy,"voltage0",1);
    /* Establish the complete profile instead of inheriting a previous IIO
       application's port, FIR, tracking or calibration settings. */
    text_attr(n.rx_rf,"rf_port_select","A_BALANCED");
    text_attr(n.tx_rf,"rf_port_select","A");
    attr(n.rx_rf,"filter_fir_en",0); attr(n.tx_rf,"filter_fir_en",0);
    attr(n.rx_rf,"quadrature_tracking_en",1);
    attr(n.rx_rf,"bb_dc_offset_tracking_en",1);
    attr(n.rx_rf,"rf_dc_offset_tracking_en",1);
    device_text_attr(n.phy,"calib_mode","auto");
    device_text_attr(n.phy,"trx_rate_governor","nominal");
    attr(n.rx_rf,"sampling_frequency",7680000); attr(n.tx_rf,"sampling_frequency",7680000);
    /* Narrow RX noise bandwidth; retain the established TX filter. The OFDM
       mask sets occupied bandwidth independently of these analog filters. */
    attr(n.rx_rf,"rf_bandwidth",(long long)n.rx_bandwidth); attr(n.tx_rf,"rf_bandwidth",6144000);
    attr(channel(n.phy,"altvoltage0",1),"powerdown",0);
    attr(channel(n.phy,"altvoltage1",1),"powerdown",0);
    attr(channel(n.phy,"altvoltage0",1),"frequency",(long long)n.frequency);
    attr(channel(n.phy,"altvoltage1",1),"frequency",(long long)n.frequency);
    text_attr(n.rx_rf,"gain_control_mode","manual");
    if (n.rx_gain_auto) {
        double minimum,step,maximum;
        iio_check((int)iio_channel_attr_read(n.rx_rf,"hardwaregain_available",value,sizeof(value)),"RX gain range");
        if (sscanf(value," [ %lf %lf %lf ]",&minimum,&step,&maximum)!=3 ||
            !isfinite(maximum) || maximum<minimum || step<=0 || maximum>73)
            fatal("unrecognized RX hardware gain range");
        n.rx_gain=maximum;
    }
    iio_check(iio_channel_attr_write_double(n.rx_rf,"hardwaregain",n.rx_gain),"RX seed gain");
    iio_check(iio_channel_attr_write_double(n.tx_rf,"hardwaregain",n.tx_gain),"TX attenuation");
    check_attr(n.rx_rf,"sampling_frequency",7680000,8);
    check_attr(n.tx_rf,"sampling_frequency",7680000,8);
    check_attr(n.rx_rf,"rf_bandwidth",(long long)n.rx_bandwidth,0);
    check_attr(n.tx_rf,"rf_bandwidth",6144000,0);
    check_attr(n.rx_rf,"filter_fir_en",0,0); check_attr(n.tx_rf,"filter_fir_en",0,0);
    check_attr(n.rx_rf,"quadrature_tracking_en",1,0);
    check_attr(n.rx_rf,"bb_dc_offset_tracking_en",1,0);
    check_attr(n.rx_rf,"rf_dc_offset_tracking_en",1,0);
    check_attr(channel(n.phy,"altvoltage0",1),"frequency",(long long)n.frequency,0);
    check_attr(channel(n.phy,"altvoltage1",1),"frequency",(long long)n.frequency,0);
    check_attr(channel(n.phy,"altvoltage0",1),"powerdown",0,0);
    check_attr(channel(n.phy,"altvoltage1",1),"powerdown",0,0);
    if (!(spi_rd(0x15)&0x80)) fatal("independent FDD pin control was not enabled");
    wr(TONE_AMP,((n.frame_profile?61u:69u)<<24)|(48u<<16)); wr(SYNC_CTL,0x2809a00d);
    if(!n.follow_profile)
        wr(MCS,((n.repeat==4?2u:n.repeat==2?1u:0u)<<24)|(n.iters<<16)|(n.eblk<<8)|n.mod);
    wr(RX_MCS,0);
    wr(SIGMA2,671089); n.last_nominal=400; n.w_word=(3u<<16)|400; wr(W_SCALE,n.w_word);
    wr(BAND_CFG,(n.band|(n.rs<<8))|(1u<<10)); wr(TXMASK,n.txmask); wr(RXMASK,n.rxmask);
    wr(TDD_TIME,0x28081428);
    wr(TDD_CFG,(n.hub?1u:2u)|((n.slots-1)<<2)|(n.guard<<7)|((uint32_t)n.frame_profile<<19)|(1u<<13)|(1u<<15)|(1u<<17)|((uint32_t)(n.ta&4095)<<20));
    if(n.hub && n.frame_profile && n.live_profile) {
        unsigned log_repeat=n.repeat==4?2u:n.repeat==2?1u:0u;
        uint32_t profile=n.mod|(n.eblk<<2)|(n.iters<<8)|(log_repeat<<13)|(n.rs<<15)|
                         (n.band<<16)|(n.guard<<24)|((n.slots-1)<<27);
        wr(PROFILE_REQUEST,profile);
        for(unsigned attempt=0;attempt<100;attempt++) {
            uint32_t status=rd(LINK_STATUS);
            if(status&14u) fatal("NR startup profile rejected");
            if((status&17u)==16u && rd(ACTIVE_PROFILE)==profile) break;
            if(attempt==99) fatal("NR startup profile commit timed out");
            usleep(1000);
        }
    }
    spi_wr(0xfc,(spi_rd(0xfc)&31)|(1u<<5)); spi_wr(0xfe,(spi_rd(0xfe)&31)|(1u<<5));
    unsigned seed=spi_rd(0x2b0)&127,imax=spi_rd(0xfd)&127;
    n.squelch_seed=seed;
    unsigned ramp=seed+50; if (ramp>imax) ramp=imax;
    /* Target raw RMS220: L=46. A full-gain seed also permits full-gain
       acquisition; a 10dB seed reproduces the old ~60dB ramp ceiling. */
    wr(AGC_CFG,(seed<<1)|(imax<<8)|(46u<<15)|(ramp<<21));
    spi_wr(0xfb,spi_rd(0xfb)|1); n.agc=1;
    wr(AGC_CFG,1|(seed<<1)|(imax<<8)|(46u<<15)|(ramp<<21));
    /* USB claims its interface exclusively; one context supplies both streams. */
    if (!strncmp(n.uri,"usb:",4)) n.tx_ctx=n.rx_ctx=n.phy_ctx;
    else { n.tx_ctx=context(n.uri); n.rx_ctx=context(n.uri); }
    n.tx_dev=device(n.tx_ctx,"cf-ad9361-dds-core-lpc"); n.rx_dev=device(n.rx_ctx,"cf-ad9361-lpc");
    iio_channel_enable(channel(n.tx_dev,"voltage0",1)); iio_channel_enable(channel(n.tx_dev,"voltage1",1));
    iio_channel_enable(channel(n.rx_dev,"voltage0",0)); iio_channel_enable(channel(n.rx_dev,"voltage1",0));
    iio_check(iio_device_set_kernel_buffers_count(n.tx_dev,n.kernel_buffers),"TX kernel buffers");
    iio_check(iio_device_set_kernel_buffers_count(n.rx_dev,n.kernel_buffers),"RX kernel buffers");
    if (iio_device_get_sample_size(n.tx_dev)!=4 || iio_device_get_sample_size(n.rx_dev)!=4)
        fatal("requires exactly two16-bit I/Q DMA channels");
    n.tx_buf=iio_device_create_buffer(n.tx_dev,n.tx_batch*KBNN_CELL/4,false);
    n.rx_buf=iio_device_create_buffer(n.rx_dev,n.rx_batch*KBNN_CELL/4,false);
    if (!n.tx_buf || !n.rx_buf) { perror("IIO buffer"); fatal("cannot allocate modem DMA buffers"); }
    if (iio_buffer_step(n.tx_buf)!=4 || iio_buffer_step(n.rx_buf)!=4) fatal("unexpected DMA stride");
    wr(MODE,1);
    if (pthread_create(&n.tx_thread,NULL,transmit,NULL)) fatal("TX thread");
    n.tx_started=1;
    if (pthread_create(&n.rx_thread,NULL,receive,NULL)) fatal("RX thread");
    n.rx_started=1;
    if (n.follow_profile)
        fprintf(stderr,"READY role=%s ip=%s uri=%s LO=%.3fMHz RXbw=%.3fMHz txmask=0x%08x rxmask=0x%08x %s=%d decoder=%d\n",
                n.role,n.ip,n.uri,n.frequency/1e6,n.rx_bandwidth/1e6,n.txmask,n.rxmask,rich_demod?"history":"plane",n.plane_on,n.decoder_on);
    else fprintf(stderr,"READY role=%s ip=%s uri=%s LO=%.3fMHz band=0x%02x mod=%u e%u R%u iters%u TX=%.2fdB listen=%s forward=%s AGCseed=%u RXbw=%.3fMHz RXseed=%.1fdB AGCramp=%u GS=%u\n",
        n.role,n.ip,n.uri,n.frequency/1e6,n.band,n.mod,n.eblk,n.repeat,n.iters,n.tx_gain,n.listen,n.forward?n.forward:"last UDP sender",seed,n.rx_bandwidth/1e6,n.rx_gain,ramp,n.guard);
    fprintf(stderr,"FRAME_PROFILE %s\n",n.follow_profile?"awaiting NR header":n.frame_profile?"NR advertises":"fixed");
    if (!n.follow_profile) fprintf(stderr,"PLAN slots=%u txmask=0x%08x rxmask=0x%08x superframe_ms=%.6f NN=%s model=%s profile=%s\n",n.slots,n.txmask,n.rxmask,(14*(n.slots+1)+n.guard*n.slots)*1096/7680.,n.nn_mode,n.nn_path?n.nn_path:"none",n.nn_experimental?"experimental":"strict");
    fprintf(stderr,"DMA tx_batch_cells=%u rx_batch_cells=%u kernel_buffers=%u\n",n.tx_batch,n.rx_batch,n.kernel_buffers);
}

static int double_compare(const void *a,const void *b) {
    double x=*(const double *)a,y=*(const double *)b; return (x>y)-(x<y);
}
static int calibration_skip(void) {
    if(!strcmp(n.nn_mode,"on") && n.last_nominal && (n.w_word&65535)!=n.last_nominal) {
        n.w_word=(n.w_word&0xffff0000u)|n.last_nominal;wr(W_SCALE,n.w_word);
        fprintf(stderr,"NN fallback=invalid_measurements nominal=%u\n",n.last_nominal);
    }
    return 1;
}
static uint32_t advertised_profile(void) {
    if(n.live_profile && n.frame_profile) {
        unsigned role=(rd(LINK_STATUS)>>5)&3u;
        if(role==1u) return rd(ACTIVE_PROFILE);
        if(role!=2u) return 0;
        return (rd(BOOT_STATUS)&1u) ? rd(BOOT_PROFILE) : 0;
    }
    if(n.follow_profile) return (rd(BOOT_STATUS)&1u) ? rd(BOOT_PROFILE) : 0;
    uint32_t mcs=rd(MCS), band=rd(BAND_CFG), slots=rd(TDD_CFG);
    unsigned e=(mcs>>8)&63u, iters=(mcs>>16)&31u, repeat=(mcs>>24)&3u, guard=(slots>>7)&7u;
    if(e<5) e=5;
    if(e>50) e=50;
    return (mcs&3u) | e<<2 | (iters?iters:1u)<<8 | (repeat==3?2u:repeat)<<13 |
           ((band>>8)&1u)<<15 | ((band&255u)?(band&255u):255u)<<16 |
           (guard?guard:1u)<<24 | ((slots>>2)&31u)<<27;
}

static int noise_update(void) {
    static double s2[32],h2[32],raw_noise[32],raw_signal[32];
    static unsigned attempts,valid;
    if (n.frame_profile) {
        uint32_t profile=advertised_profile();
        if (n.learned_profile!=profile) {
            n.learned_profile=profile;
            valid=attempts=0; n.pending_sigma=0; n.last_sigma=0;
            if (profile) {
                n.mod=profile&3u; n.eblk=(profile>>2)&63u; n.iters=(profile>>8)&31u;
                n.repeat=1u<<((profile>>13)&3u); n.rs=(profile>>15)&1u; n.band=(profile>>16)&255u;
                n.guard=(profile>>24)&7u; n.slots=1u+(profile>>27);
                fprintf(stderr,"NR_PROFILE mod=%u e=%u iters=%u repeat=%u band=0x%02x rs=%u guard=%u slots=%u\n",
                        n.mod,n.eblk,n.iters,n.repeat,n.band,n.rs,n.guard,n.slots);
            } else fprintf(stderr,"NR_PROFILE lost\n");
        }
        if (!profile || !n.band) return 0;
    }
    unsigned groups=0;for(unsigned b=n.band;b;b>>=1)groups+=b&1;
    double denominator=13.*groups; static unsigned gain_steps[32];
    {
        double noise=rd(RX_NOISE),signal=rd(RX_SIG);
        double sq=noise*1024/denominator,hq=signal*2048/denominator-sq;
        if (sq>0 && hq>.5*sq) {
            unsigned index=rd(AGC_STAT)&127;
            gain_steps[valid]=index>n.squelch_seed ? ((index-n.squelch_seed)*21)/64 : 0;
            raw_noise[valid]=noise;raw_signal[valid]=signal;
            s2[valid]=sq/67108864.; h2[valid++]=hq/67108864.;
        }
    }
    if(++attempts<32)return 0;
    unsigned used=valid;attempts=valid=0;
    if (used<8) return calibration_skip();
    double sorted[32]; memcpy(sorted,s2,used*sizeof(double)); qsort(sorted,used,sizeof(double),double_compare);
    double median=sorted[used/2],sigma=0,h=0; unsigned keep=0,steps=0;
    for (unsigned i=0;i<used;i++) if (s2[i]>=median*.5 && s2[i]<=median*2) {
        sigma+=s2[i]; h+=h2[i]; steps+=gain_steps[i]; keep++;
    }
    if (!keep) return calibration_skip();
    sigma/=keep; h/=keep;
    /* Fabric AGC measures total ADC power. Near sensitivity its target can
       be mostly noise, so valid pilots need not have unit channel power.
       The old h>=0.1 guard froze the strong-link LLR scale after a fade. */
    if (!kbnn_pilot_estimate_usable(h,sigma)) return calibration_skip();
    if (sigma<.001) sigma=.001;
    if (n.last_sigma) {
        if (fabs(10*log10(sigma/n.last_sigma))>10) {
            if (!n.pending_sigma || fabs(10*log10(sigma/n.pending_sigma))>3) { n.pending_sigma=sigma; return calibration_skip(); }
        }
        sigma=sqrt(sigma*n.last_sigma);
    }
    n.pending_sigma=0; n.last_sigma=sigma;
    double amplitude2=n.mod==0?.5:n.mod==1?.1:1./42;
    unsigned ws=(unsigned)lround(8*amplitude2/sigma); if (ws>65535) ws=65535; if (!ws) ws=1;
    double snr=10*log10(h/sigma),noise_rms=1760/pow(10,snr/20);
    int sq=(int)floor(log2(noise_rms*noise_rms/4*pow(10,.9)));
    if (sq>17) sq=17;
    if (sq<0) sq=0;
    /* Feature 0x8000 fixes the RTL's gain-dependent squelch arithmetic.
       Its base is referenced to the seed gain, whereas this estimate is
       measured at the operating gain. Avoid counting that gain twice.
       Zero disables squelch, so keep a minimum enabled exponent of one. */
    sq=kbnn_squelch_base(sq,steps/keep,n.squelch_gain_comp);
    n.last_nominal=ws;
    uint32_t sigma_reg=(uint32_t)lround(sigma*67108864.);
    if(n.nn_path && strcmp(n.nn_mode,"off") && (n.nn_experimental ||
        (n.band==255 && n.eblk==20 && n.iters==6 && n.repeat==1))) {
        qsort(raw_noise,used,sizeof(double),double_compare);qsort(raw_signal,used,sizeof(double),double_compare);
        double noise=used%2?raw_noise[used/2]:(raw_noise[used/2-1]+raw_noise[used/2])*.5;
        double signal=used%2?raw_signal[used/2]:(raw_signal[used/2-1]+raw_signal[used/2])*.5;
        double feature_noise=floor(noise*104/denominator),feature_signal=floor(signal*104/denominator);
        unsigned candidate=kbnn_reliability_predict(&n.nn,feature_noise,feature_signal,sigma_reg,ws,n.mod);
        fprintf(stderr,"NN mode=%s nominal=%u candidate=%u noise=%.3f signal=%.3f sigma2_reg=%u mod=%u\n",n.nn_mode,ws,candidate,feature_noise,feature_signal,sigma_reg,n.mod);
        if(!strcmp(n.nn_mode,"on"))ws=candidate;
    }
    n.w_word=(3u<<16)|((unsigned)sq<<19)|ws;
    wr(SIGMA2,sigma_reg); wr(W_SCALE,n.w_word);
    return 1;
}

int main(int argc,char **argv) {
    kbnn_wire_init(&n.wire,delivered,NULL);
    for (int i=1;i<argc;i++) {
        if (!strcmp(argv[i],"--help")) {
            printf("Usage: %s --role hub|rover --ip PLUTO_IP [--uri IIO_URI] [--listen IP:PORT] [--forward IP:PORT] [--frame-profile auto|fixed] [--freq HZ] [--tx-gain DB] [--rx-gain DB|auto] [--rx-bandwidth HZ] [--guard SYMBOLS] [--ta SAMPLES] [--seconds N] [--tx-batch-cells N] [--rx-batch-cells N] [--kernel-buffers N] [--slots N] [--tx-mask MASK] [--rx-mask MASK] [--mod 0|1|2] [--eblk N] [--iters N] [--repeat 1|2|4] [--band MASK] [--rs 0|1] [--decoder on|off] [--history on|off] [--plane on|off] [--node-address 1..255] [--tx-group 0..255] [--join-group 0..255] [--rx-format raw|tagged] [--nn-model JSON] [--nn-mode off|shadow|on] [--nn-profile strict|experimental]\nDefaults: 1.17MHz band0x18,7.68MSps,QPSK e50,R4,TX0dB,RXseed=maximum available (73dB at906MHz),RXbw2MHz,LO906MHz,UDP127.0.0.1:5000. RX gain seeds fabric AGC; it remains adaptive. Without --forward reply to last local sender.\n",argv[0]); return 0;
        }
        if (i+1>=argc) fatal("missing option value");
        const char *key=argv[i],*v=argv[++i];
        if (!strcmp(key,"--role")) n.role=v;
        else if (!strcmp(key,"--ip")) n.ip=v;
        else if (!strcmp(key,"--uri")) n.uri=v;
        else if (!strcmp(key,"--listen")) n.listen=v;
        else if (!strcmp(key,"--forward")) n.forward=v;
        else if (!strcmp(key,"--node-address") || !strcmp(key,"--tx-group") || !strcmp(key,"--join-group")) {
            char *end;
            errno=0;
            unsigned long value=strtoul(v,&end,0);
            if (errno || end==v || *end || value>255) fatal("address or group must be 0..255");
            if (!strcmp(key,"--node-address")) {
                if (!value) fatal("device address zero is reserved");
                n.address.source=(uint8_t)value;
            } else if (!strcmp(key,"--tx-group")) n.address.group=(uint8_t)value;
            else kbnn_wire_join(&n.wire,(uint8_t)value);
        }
        else if (!strcmp(key,"--rx-format")) {
            if (strcmp(v,"raw") && strcmp(v,"tagged")) fatal("--rx-format expects raw or tagged");
            n.tagged_rx=!strcmp(v,"tagged");
        }
        else if (!strcmp(key,"--frame-profile")) {
            if (!strcmp(v,"auto")) n.profile_request=1;
            else if (!strcmp(v,"fixed")) n.profile_request=0;
            else fatal("--frame-profile expects auto or fixed");
        }
        else if (!strcmp(key,"--freq")) n.frequency=number(v);
        else if (!strcmp(key,"--tx-gain")) n.tx_gain=number(v);
        else if (!strcmp(key,"--rx-gain")) {
            n.rx_gain_auto=!strcmp(v,"auto"); n.rx_gain=n.rx_gain_auto?73:number(v);
        }
        else if (!strcmp(key,"--rx-bandwidth")) {n.rx_bandwidth=number(v);n.rx_bandwidth_set=1;}
        else if (!strcmp(key,"--tx-batch-cells") || !strcmp(key,"--rx-batch-cells") || !strcmp(key,"--kernel-buffers")) {
            double x=number(v);if(x<1 || x>256 || x!=floor(x))fatal("invalid DMA buffering option");
            if(!strcmp(key,"--tx-batch-cells"))n.tx_batch=(unsigned)x;
            else if(!strcmp(key,"--rx-batch-cells"))n.rx_batch=(unsigned)x;
            else n.kernel_buffers=(unsigned)x;
        }
        else if (!strcmp(key,"--decoder") || !strcmp(key,"--plane") || !strcmp(key,"--history")) {
            if(strcmp(v,"on") && strcmp(v,"off"))fatal("expected on or off");
            if(!strcmp(key,"--decoder"))n.decoder_on=!strcmp(v,"on");
            else { n.plane_on=!strcmp(v,"on"); n.history_option=!strcmp(key,"--history"); }
        }
        else if (!strcmp(key,"--nn-model")) n.nn_path=v;
        else if (!strcmp(key,"--nn-mode")) n.nn_mode=v;
        else if (!strcmp(key,"--nn-profile")) {if(strcmp(v,"strict") && strcmp(v,"experimental"))fatal("invalid NN profile");n.nn_experimental=!strcmp(v,"experimental");}
        else if (!strcmp(key,"--slots") || !strcmp(key,"--mod") || !strcmp(key,"--eblk") || !strcmp(key,"--iters") || !strcmp(key,"--repeat") || !strcmp(key,"--rs")) {
            double x=number(v);if(x<0 || x>50 || x!=floor(x))fatal("invalid integer radio option");
            if(!strcmp(key,"--slots"))n.slots=(unsigned)x;
            else if(!strcmp(key,"--mod"))n.mod=(unsigned)x;
            else if(!strcmp(key,"--eblk"))n.eblk=(unsigned)x;
            else if(!strcmp(key,"--rs")){if(x>1)fatal("--rs expects 0 or 1"); n.rs=(unsigned)x;}
            else if(!strcmp(key,"--iters"))n.iters=(unsigned)x;
            else n.repeat=(unsigned)x;
        }
        else if (!strcmp(key,"--band") || !strcmp(key,"--tx-mask") || !strcmp(key,"--rx-mask")) {
            char *end;errno=0;unsigned long x=strtoul(v,&end,0);if(errno || end==v || *end || x>0xfffffffful)fatal("invalid mask");
            if(!strcmp(key,"--band"))n.band=(unsigned)x;
            else if(!strcmp(key,"--tx-mask")){n.txmask=(unsigned)x;n.txmask_set=1;}
            else {n.rxmask=(unsigned)x;n.rxmask_set=1;}
        }
        else if (!strcmp(key,"--guard")) {
            double g=number(v); if (g<1 || g>7 || g!=floor(g)) fatal("guard must be 1..7 symbols"); n.guard=(unsigned)g;
        }
        else if (!strcmp(key,"--ta")) {
            double t=number(v); if (t< -2048 || t>2047 || t!=floor(t)) fatal("invalid TA"); n.ta=(int)t;
        }
        else if (!strcmp(key,"--seconds")) n.seconds=number(v);
        else fatal("unknown option");
    }
    if (strcmp(n.role,"hub") && strcmp(n.role,"rover")) fatal("role must be hub or rover");
    if (n.frequency<325e6 || n.frequency>3.8e9 || n.tx_gain>0 || n.tx_gain< -89.75 || n.ta< -2048 || n.ta>2047 || n.seconds<0)
        fatal("invalid radio configuration");
    if (n.rx_gain< -3 || n.rx_gain>73 || n.rx_gain!=floor(n.rx_gain) || n.rx_bandwidth<1500000 || n.rx_bandwidth>6144000 || n.rx_bandwidth!=floor(n.rx_bandwidth))
        fatal("RX seed gain must be an integer -3..73 dB; RX bandwidth must be 1.5..6.144 MHz");
    if (n.address.group && !n.address.source) fatal("--tx-group requires --node-address");
    n.hub=!strcmp(n.role,"hub");
    if(n.slots<2 || n.slots>32 || n.mod>2 || n.eblk<4 || n.eblk>50 || n.iters<1 || n.iters>31 || (n.repeat!=1 && n.repeat!=2 && n.repeat!=4) || !n.band || n.band>255)fatal("invalid modem profile");
    unsigned shifted=n.band;while(!(shifted&1))shifted>>=1;if(shifted&(shifted+1))fatal("band must be contiguous");
    if(strcmp(n.nn_mode,"off") && strcmp(n.nn_mode,"on") && strcmp(n.nn_mode,"shadow"))fatal("invalid NN mode");
    if(!n.nn_path && strcmp(n.nn_mode,"off"))fatal("NN mode requires --nn-model");
    if(n.nn_path) {
        char error[200];if(kbnn_reliability_load(&n.nn,n.nn_path,error,sizeof(error)))fatal(error);
    }
    char uri[256]; if (!n.uri) { snprintf(uri,sizeof(uri),"ip:%s",n.ip); n.uri=uri; }
    n.random=(uint32_t)millis()^(uint32_t)getpid()^0x91ae01u; if (!n.random) n.random=1;
    FILE *random_file=fopen("/dev/urandom","rb");
    if (random_file) {
        uint32_t seed;
        if (fread(&seed,sizeof(seed),1,random_file)==1 && seed) n.random=seed;
        fclose(random_file);
    }
    n.packet_id=n.random; n.sequence=n.random; n.session=n.random; n.idle_sequence=n.random^0xb81a732fu;
    signal(SIGINT,signal_handler); signal(SIGTERM,signal_handler); signal(SIGPIPE,SIG_IGN);signal(SIGUSR1,nn_signal);signal(SIGUSR2,nn_signal);
    atexit(cleanup);
    struct sockaddr_in control={.sin_family=AF_INET,.sin_port=htons(7777)};
    if (inet_pton(AF_INET,n.ip,&control.sin_addr)!=1) fatal("--ip must be numeric IPv4");
    n.ctl=socket(AF_INET,SOCK_DGRAM,0);
    if (n.ctl<0 || connect(n.ctl,(struct sockaddr *)&control,sizeof(control))) fatal("control socket");
    n.sock=socket(AF_INET,SOCK_DGRAM,0);
    struct sockaddr_in listen=endpoint(n.listen);
    if (n.sock<0 || bind(n.sock,(struct sockaddr *)&listen,sizeof(listen))) { perror("UDP bind"); fatal("listen socket"); }
    if (n.forward) {
        n.destination=endpoint(n.forward);
        if (n.destination.sin_port==listen.sin_port && (n.destination.sin_addr.s_addr==listen.sin_addr.s_addr ||
            (listen.sin_addr.s_addr==INADDR_ANY && n.destination.sin_addr.s_addr==htonl(INADDR_LOOPBACK))))
            fatal("forward destination points back to the listening socket");
        n.has_destination=n.fixed_destination=1;
    }
    setup_radio();
    uint64_t begin=millis(),next=begin+1000,next_sample=begin+1000;
    while (!interrupted && !atomic_load(&n.stop) && (!n.seconds || millis()-begin<n.seconds*1000)) {
        if(requested_mode>=0) {
            int on=requested_mode;requested_mode=-1;
            if(on && !n.nn_path)fprintf(stderr,"NNMODE refused=no_model\n");
            else {
                n.nn_mode=on?"on":"off";
                if(!on && n.last_nominal){n.w_word=(n.w_word&0xffff0000u)|n.last_nominal;wr(W_SCALE,n.w_word);}
                fprintf(stderr,"NNMODE mode=%s nominal=%u\n",n.nn_mode,n.last_nominal);
            }
        }
        struct pollfd p={.fd=n.sock,.events=POLLIN};
        uint64_t now=millis();int wait=next_sample>now?(int)(next_sample-now):0;if(wait>20)wait=20;
        if (poll(&p,1,wait)>0 && (p.revents&POLLIN)) {
            uint8_t data[KBNN_MTU+1]; struct sockaddr_in from; socklen_t size=sizeof(from);
            ssize_t length=recvfrom(n.sock,data,sizeof(data),MSG_TRUNC,(struct sockaddr *)&from,&size);
            if (length<0 || length>KBNN_MTU) atomic_fetch_add(&n.udp_drop,1);
            else {
                if (!n.fixed_destination) { pthread_mutex_lock(&n.dest_lock); n.destination=from; n.has_destination=1; pthread_mutex_unlock(&n.dest_lock); }
                enqueue(data,(size_t)length);
            }
        }
        if(millis()>=next_sample)next_sample=millis()+(noise_update()?1000:4);
        if (millis()>=next) {
            next=millis()+1000;
            uint32_t status=rd(TDD_STAT),agc=rd(AGC_STAT),u=rd(ULOFF);
            uint32_t ok=rd(RX_OK),bad=rd(RX_BAD),over=rd(RX_OVERRUN),under=rd(TX_UNDERRUN);
            pthread_mutex_lock(&n.queue_lock); unsigned queued=n.count; pthread_mutex_unlock(&n.queue_lock);
            pthread_mutex_lock(&n.wire_lock);
            fprintf(stderr,"STAT udp_in=%lu udp_out=%lu drop=%lu nodest=%lu queue_cells=%u bad_cell=%llu bad_packet=%llu dup=%llu expired=%llu hw_ok=%u hw_bad=%u rx_overrun=%u tx_underrun=%u referenced=%u age=%u gain_index=%u sigma2=%.5f wscale=%u uloff=%d tx_wait=%lu rx_wait=%lu rx_bytes=%lu tx_bytes=%lu wire_cells=%llu idle_cells=%llu idle_missing=%llu idle_dup=%llu filtered_cells=%llu rephases=%u nn=%s nominal=%u\n",
                atomic_load(&n.udp_in),atomic_load(&n.udp_out),atomic_load(&n.udp_drop),atomic_load(&n.no_destination),queued,
                (unsigned long long)n.wire.bad_cells,(unsigned long long)n.wire.bad_packets,(unsigned long long)n.wire.duplicates,(unsigned long long)n.wire.expired,
                ok,bad,over,under,status>>31,(status>>28)&7,agc&127,n.last_sigma,n.w_word&65535,
                (u>>31)?(int16_t)(u&65535):0,atomic_load(&n.tx_timeouts),atomic_load(&n.rx_timeouts),
                atomic_load(&n.rx_bytes),atomic_load(&n.tx_bytes),(unsigned long long)n.wire.cells,(unsigned long long)n.wire.idle,
                (unsigned long long)n.wire.idle_missing,(unsigned long long)n.wire.idle_duplicates,(unsigned long long)n.wire.filtered,n.rephases,n.nn_mode,n.last_nominal);
            pthread_mutex_unlock(&n.wire_lock);
        }
    }
    fprintf(stderr,"STOP: returning modem to MODE0\n"); return atomic_load(&n.stop)?1:0;
}
