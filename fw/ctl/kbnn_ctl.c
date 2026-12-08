/* kbnn_ctl: fast register access and BNN image swapping on the ADALM-Pluto (kbnn modem, VERSION >= 0x0004_0000).
 *
 *   kbnn_ctl get <reg>                      reg = name (MODE, BNN_CTRL, ...), word index (0..1023) or 0x43c00xxx
 *   kbnn_ctl set <reg> <val>
 *   kbnn_ctl dump                           all named registers
 *   kbnn_ctl info <image.kbd>               parse only (no hardware access)
 *   kbnn_ctl load [--verify] [--rows N] <image.kbd>     write the image (path left disabled)
 *   kbnn_ctl verify [--rows N] <image.kbd>  read back all AUX words + N rows (0 = all; default 16)
 *   kbnn_ctl swap [--verify] [--rows N] [--mode-cycle] [--zero] <image.kbd>
 *   kbnn_ctl bench [N]                      time N SCRATCH writes / reads
 *   kbnn_ctl serve [--port 7777] [--daemon] [--pidfile P] [--log L]   UDP daemon (protocol below)
 *   (KBNN_SIM build only) kbnn_ctl simcheck <image.kbd>   compare the emulated WRAM/AUX with the image
 *
 * Memory map assumptions (rtl/modem/kbnn_modem_top.v header, docs/BNN_DEC_INTERFACE.md sections 5/6):
 *   * The modem's AXI4-Lite slave sits at physical 0x43C0_0000 (the stock device tree's mwipcore window) on GP0; all
 *     registers are 32-bit words at BASE + 4*index, index < 64, so one 4 KB page covers them. /dev/mem is opened with
 *     O_SYNC, which on ARM Linux 4.19 maps the page uncached / strongly ordered: every access goes to the bus in program
 *     order, nothing is merged or cached.
 *   * 40 BNN_CTRL {[0] enable, [1] zero delta, [9:8] modulation}. The engine bus (41..43) belongs to the host only while
 *     enable = 0. Since build 35 (VERSION 0x0004_0100) enable = 0 is a synchronous soft reset of the wrapper (sequencer,
 *     queue, replay), so an image can be swapped while the modem runs (MODE stays 1, no resync); the engine finishes a
 *     dot-product run in progress (<= 1,093 clocks, BNN_STATUS[0] = busy) and ignores commits until then, so `swap` polls
 *     busy to 0 before writing. --mode-cycle (fallback for older bitstreams, where disabling mid-symbol could leave the
 *     sequencer stuck in S_WAIT) additionally sets MODE 0 around the load and restores MODE afterwards (link resyncs).
 *   * 41 BNN_ADDR: engine word address; auto-increments after every BNN_DATA write and every read request; 0x4007 wraps
 *     to 0x4000 (staging window of the 8 x 32-bit words of one 256-bit row). Reads back the current address.
 *   * 42 BNN_DATA: write = engine write at BNN_ADDR; read = result latched by the last read request (4 pclk later).
 *   * 43 BNN_OP: [31] = 1 commit staging -> WRAM row [15:0] (BNN_ADDR unchanged); [31] = 0 read request at BNN_ADDR.
 *   * 44 BNN_STATUS: [0] engine busy, [1] path active.
 *   * Engine bus: 0x1000 + a = AUX[a] (16 bit, reads sign-extended), 0x4000 + k = staging word k, 0x4800 = commit,
 *     0x8000 + (row << 3) + k = read word k of WRAM row `row`.
 *
 * UDP protocol (all little-endian; one request datagram -> one reply datagram, max 65,507 bytes each):
 *   request  = { u32 magic 'KBC1' (0x3143424B), u32 seq, u16 nops, u16 flags (0) }  then nops x op
 *   op       = { u8 code, u8 arg, u16 len, u8 payload[len] }
 *   reply    = { u32 magic 'KBR1' (0x3152424B), u32 seq, u16 nops, u16 status, u32 elapsed_us (whole batch) }
 *              then one result per executed op: { u8 code, u8 status, u16 len, u8 payload[len] }
 *   codes    1 PING          -> u32 proto (1), u32 ID, u32 VERSION, u32 nslots
 *            2 REG_WRITE     payload u32 offset (byte offset in the page, or absolute address), u32 value -> -
 *            3 REG_READ      payload u32 offset -> u32 value
 *            4 IMG_UPLOAD    arg = slot; payload u32 total, u32 offset, bytes  -> u32 received (+ parse on completion;
 *                            offset 0 starts a new upload, chunks must not leave gaps)
 *            5 IMG_SWAP      arg = slot; payload u32 flags (bit0 verify, bit1 MODE cycle, bit2 zero delta,
 *                            bit3 load only / leave disabled)[, u32 verify rows (default 16, 0 = all)]
 *                            -> u32 elapsed_us, u32 writes, u32 mismatches, u32 ctrl
 *            6 IMG_INFO      arg = slot -> u32 valid, u32 crc32, u32 size, u32 mod, u32 rows, u32 aux
 *            7 BUS_READ      payload u32 engine addr, u32 count (<= 1024) -> count x u32 (read requests)
 *            8 IMG_VERIFY    arg = slot; payload u32 rows (0 = all) -> u32 mismatches, u32 words read, u32 elapsed_us
 *            9 SLEEP_US      payload u32 us (<= 1 s)
 *           10 EXIT          daemon exits after replying
 *   op status: 0 ok, 1 bad op/length, 2 bad argument, 3 image error, 4 hardware/timeout, 5 reply too large,
 *              0xFE skipped (an earlier op of the batch failed).
 *   Retries: the daemon remembers the last reply; a request with the same seq from the same peer is answered from that
 *   cache without executing it again (so a retried write batch is not applied twice).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>

#define KBNN_BASE 0x43C00000u /* physical address of the modem's AXI-Lite window */
#define KBNN_PAGE 4096u
#define NREGW (KBNN_PAGE / 4)

enum { R_ID = 0, R_VERSION = 1, R_MODE = 2, R_SCRATCH = 7, R_BNN_CTRL = 40, R_BNN_ADDR = 41, R_BNN_DATA = 42,
       R_BNN_OP = 43, R_BNN_STATUS = 44, R_PLANE_ACTIVATION = 61 };
#define KBNN_ID 0x4B424E4Eu
#define HARDCLIP_ABI 0x48430421u
#define SIM_PLANE_VERSION 0x00070000u /* v4 plane RAM model; decoder is exercised in Verilator. */
#define E_STAGE 0x4000u
#define E_AUX 0x1000u
#define E_ROWRD 0x8000u
#define OP_COMMIT 0x80000000u

#define VW 256
#define NW (VW / 32) /* 32-bit words per WRAM row */
#define WDEPTH 1024
#define XDEPTH 2048
#define MAX_IMG (128 * 1024)
#define NSLOTS 4

static const struct { const char *name; int idx; } REGNAMES[] = {
    {"ID", 0}, {"VERSION", 1}, {"MODE", 2}, {"TONE_INC", 3}, {"TONE_AMP", 4}, {"ADC_VALID_CNT", 5}, {"DAC_VALID_CNT", 6},
    {"SCRATCH", 7}, {"STATUS", 8}, {"RX_SAMPLES", 9}, {"TX_SAMPLES", 10}, {"MCS", 11}, {"SIGMA2", 12}, {"W_SCALE", 13},
    {"TX_BLOCKS_SENT", 14}, {"TX_IDLE", 15}, {"RX_OK", 16}, {"RX_BAD", 17}, {"RX_IDLE", 18}, {"RX_FRAMES", 19},
    {"RX_CFO", 20}, {"RX_CPE", 21}, {"TX_SYMBOLS", 22}, {"RX_OVERRUNS", 23}, {"TX_UNDERRUNS", 24}, {"DBG_TX", 25},
    {"DBG_RX", 26}, {"DBG_FFT", 27}, {"DBG_BYTES", 28}, {"RX_LEVEL", 29}, {"DBG_RXWORD", 30}, {"DBG_MISC", 31},
    {"TX_MASK0", 32}, {"TX_MASK1", 33}, {"TX_MASK2", 34}, {"TX_MASK3", 35}, {"RX_MASK0", 36}, {"RX_MASK1", 37},
    {"RX_MASK2", 38}, {"RX_MASK3", 39}, {"BNN_CTRL", 40}, {"BNN_ADDR", 41}, {"BNN_DATA", 42}, {"BNN_OP", 43},
    {"BNN_STATUS", 44}, {"BOOT_PROFILE", 35}, {"BOOT_STATUS", 36}, {"NR_PROFILE_REQUEST", 37},
    {"ACTIVE_PROFILE", 38}, {"LINK_CTRL_STATUS", 39}, {"TDD_CFG", 51}, {"BAND_CFG", 54},
    {"SLOT_CONTROL", 57}, {"ACTIVE_TX_MASK", 58}, {"ACTIVE_RX_MASK", 59}, {"NODE_ADDRESS", 60}, {"PLANE_ACTIVATION", 61},
};
#define NREGNAMES ((int)(sizeof REGNAMES / sizeof REGNAMES[0]))

/* ------------------------------------------------------------------ parsed image */
typedef struct {
    int valid;
    uint32_t crc, size, hw_min;
    uint8_t mod, kind;
    uint16_t nrows, naux;
    uint16_t row_idx[WDEPTH];       /* in file order (ascending) */
    uint32_t row[WDEPTH][NW];
    uint8_t aux_set[XDEPTH];
    uint16_t aux[XDEPTH];
} kimg;

static kimg g_slots[NSLOTS];
static kimg g_cli_img;

static uint32_t crc32_buf(const uint8_t *d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

/* .kbd parser (docs/BNN_DEC_INTERFACE.md section 6, host/kbd_image.py read_kbd); every read is bounds checked. */
static int img_parse(const uint8_t *d, size_t n, kimg *im, char *err, size_t errn) {
    memset(im, 0, sizeof *im);
    if (n < 64 || memcmp(d, "KBNNDENS", 8) != 0) { snprintf(err, errn, "not a .kbd image"); return -1; }
    if (le16(d + 8) != 1) { snprintf(err, errn, "format version %u (supported: 1)", le16(d + 8)); return -1; }
    if (le16(d + 16) != VW || le16(d + 20) != WDEPTH || le16(d + 22) != XDEPTH) {
        snprintf(err, errn, "geometry vw %u wdepth %u xdepth %u (engine: 256/1024/2048)", le16(d + 16), le16(d + 20), le16(d + 22));
        return -1;
    }
    im->hw_min = le32(d + 12);
    im->kind = d[28];
    im->mod = d[29];
    size_t p = 64;
    int ended = 0;
    while (p < n) {
        uint8_t t = d[p++];
        if (t == 0xFF) { ended = 1; break; }
        if (t == 1) {
            if (p + 2 + VW / 8 > n) goto trunc;
            unsigned row = le16(d + p); p += 2;
            if (row >= WDEPTH) { snprintf(err, errn, "row %u out of range", row); return -1; }
            if (im->nrows >= WDEPTH) { snprintf(err, errn, "too many rows"); return -1; }
            im->row_idx[im->nrows] = (uint16_t)row;
            for (int k = 0; k < NW; k++) im->row[im->nrows][k] = le32(d + p + 4 * k);
            im->nrows++;
            p += VW / 8;
        } else if (t == 2) {
            if (p + 4 > n) goto trunc;
            unsigned a = le16(d + p), cnt = le16(d + p + 2); p += 4;
            if (a + cnt > XDEPTH) { snprintf(err, errn, "AUX block 0x%x+%u out of range", a, cnt); return -1; }
            if (p + 2 * (size_t)cnt > n) goto trunc;
            for (unsigned k = 0; k < cnt; k++) { im->aux[a + k] = le16(d + p + 2 * k); im->aux_set[a + k] = 1; }
            p += 2 * (size_t)cnt;
        } else if (t == 3) {
            if (p + 17 > n) goto trunc;
            unsigned e = d[p++];
            if (8 * e + 8 > XDEPTH) { snprintf(err, errn, "program entry %u out of range", e); return -1; }
            for (int k = 0; k < 8; k++) { im->aux[8 * e + k] = le16(d + p + 2 * k); im->aux_set[8 * e + k] = 1; }
            p += 16;
        } else {
            snprintf(err, errn, "unknown record type %u at byte %zu", t, p - 1);
            return -1;
        }
    }
    if (!ended) goto trunc;
    for (int a = 0; a < XDEPTH; a++) im->naux += im->aux_set[a];
    im->crc = crc32_buf(d, n);
    im->size = (uint32_t)n;
    im->valid = 1;
    return 0;
trunc:
    snprintf(err, errn, "truncated image");
    return -1;
}

static int img_load_file(const char *path, kimg *im) {
    static uint8_t buf[MAX_IMG + 1];
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "%s: %s\n", path, strerror(errno)); return -1; }
    size_t n = fread(buf, 1, sizeof buf, f);
    fclose(f);
    if (n > MAX_IMG) { fprintf(stderr, "%s: larger than %u bytes\n", path, MAX_IMG); return -1; }
    char err[128];
    if (img_parse(buf, n, im, err, sizeof err)) { fprintf(stderr, "%s: %s\n", path, err); return -1; }
    return 0;
}

/* ------------------------------------------------------------------ register access */

#ifdef KBNN_SIM
/* Fake register file: models the engine bus semantics of kbnn_modem_top / kbnn_bnn_dense that the loader relies on.
 * With KBNN_SIM_STATE=<file> the state lives in a shared file mapping, so separate CLI invocations (and the daemon) see
 * the same "board". */
typedef struct {
    uint32_t regs[NREGW];
    uint32_t wram[WDEPTH][NW];
    uint16_t aux[XDEPTH];
    uint32_t stage[NW];
    uint16_t eng_addr;
    uint32_t eng_rdata;
    uint32_t host_ignored;  /* host bus accesses dropped because BNN_CTRL.enable = 1 */
    uint32_t nwrites, nreads;
} simstate;
static simstate *S;
static FILE *g_trace;   /* KBNN_SIM_TRACE=<file>: log every register write as "index value" */

static void sim_init(void) {
    const char *path = getenv("KBNN_SIM_STATE");
    if (path) {
        int fd = open(path, O_RDWR | O_CREAT, 0644);
        if (fd < 0 || ftruncate(fd, sizeof(simstate)) != 0) { perror(path); exit(1); }
        S = mmap(NULL, sizeof(simstate), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        close(fd);
        if (S == MAP_FAILED) { perror("mmap"); exit(1); }
    } else {
        S = calloc(1, sizeof(simstate));
    }
    const char *tr = getenv("KBNN_SIM_TRACE");
    if (tr) g_trace = fopen(tr, "w");
    S->regs[R_ID] = KBNN_ID;
    S->regs[R_VERSION] = getenv("KBNN_SIM_HARDCLIP") ? 0x0008ffffu : SIM_PLANE_VERSION;
    S->regs[R_PLANE_ACTIVATION] = getenv("KBNN_SIM_HARDCLIP") ? HARDCLIP_ABI : 0;
}
static uint16_t sim_inc(uint16_t a) { return a == 0x4007 ? 0x4000 : (uint16_t)(a + 1); }
static void sim_bus_write(uint16_t a, uint32_t v) {
    if (S->regs[R_BNN_CTRL] & 1) { S->host_ignored++; return; }
    if (a >= E_AUX && a < E_AUX + XDEPTH) S->aux[a - E_AUX] = (uint16_t)v;
    else if (a >= E_STAGE && a < E_STAGE + NW) S->stage[a - E_STAGE] = v;
    else if (a == 0x4800) memcpy(S->wram[v % WDEPTH], S->stage, sizeof S->stage);
}
static uint32_t sim_bus_read(uint16_t a) {
    if (a >= E_AUX && a < E_AUX + XDEPTH) return (uint32_t)(int32_t)(int16_t)S->aux[a - E_AUX];
    if (a >= E_ROWRD && a < E_ROWRD + WDEPTH * NW) return S->wram[(a - E_ROWRD) / NW][(a - E_ROWRD) % NW];
    return 0;
}
static void sim_write(unsigned i, uint32_t v) {
    S->nwrites++;
    if (g_trace) fprintf(g_trace, "%u 0x%08x\n", i, v);
    switch (i) {
    case R_BNN_ADDR: S->eng_addr = (uint16_t)v; break;
    case R_BNN_DATA: sim_bus_write(S->eng_addr, v); S->eng_addr = sim_inc(S->eng_addr); break;
    case R_BNN_OP:
        if (v & OP_COMMIT) sim_bus_write(0x4800, v & 0xFFFF);
        else {
            if (S->regs[R_BNN_CTRL] & 1) S->host_ignored++; else S->eng_rdata = sim_bus_read(S->eng_addr);
            S->eng_addr = sim_inc(S->eng_addr);
        }
        break;
    case R_ID: case R_VERSION: case R_BNN_STATUS: case R_PLANE_ACTIVATION: break; /* read only */
    default: if (i < NREGW) S->regs[i] = v;
    }
}
static uint32_t sim_read(unsigned i) {
    S->nreads++;
    switch (i) {
    case R_BNN_ADDR: return S->eng_addr;
    case R_BNN_DATA: return S->eng_rdata;
    case R_BNN_STATUS: return 0;
    default: return i < NREGW ? S->regs[i] : 0;
    }
}
static inline void wr(unsigned i, uint32_t v) { sim_write(i, v); }
static inline uint32_t rd(unsigned i) { return sim_read(i); }
static inline void barrier(void) {}
static int hw_open(void) { if (!S) sim_init(); return 0; }
#else
static volatile uint32_t *g_regs;   /* the mmapped register page */
static inline void wr(unsigned i, uint32_t v) { g_regs[i] = v; }
static inline uint32_t rd(unsigned i) { return g_regs[i]; }
#if defined(__arm__)
static inline void barrier(void) { __asm__ volatile("dsb" ::: "memory"); }
#else
static inline void barrier(void) { __sync_synchronize(); }
#endif
static int hw_open(void) {
    if (g_regs) return 0;
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("/dev/mem"); return -1; }
    void *m = mmap(NULL, KBNN_PAGE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, KBNN_BASE);
    close(fd);
    if (m == MAP_FAILED) { perror("mmap 0x43c00000"); return -1; }
    g_regs = (volatile uint32_t *)m;
    return 0;
}
#endif

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* register name / index / absolute address -> word index, -1 if invalid */
static int reg_index(const char *s) {
    for (int i = 0; i < NREGNAMES; i++)
        if (strcasecmp(s, REGNAMES[i].name) == 0) return REGNAMES[i].idx;
    char *end;
    unsigned long v = strtoul(s, &end, 0);
    if (*end) return -1;
    if (v < NREGW) return (int)v;
    if (v >= KBNN_BASE && v < KBNN_BASE + KBNN_PAGE && (v & 3) == 0) return (int)((v - KBNN_BASE) / 4);
    return -1;
}
/* protocol offset: byte offset inside the page, or an absolute address in the window */
static int off_index(uint32_t off) {
    if (off >= KBNN_BASE && off < KBNN_BASE + KBNN_PAGE) off -= KBNN_BASE;
    if (off >= KBNN_PAGE || (off & 3)) return -1;
    return (int)(off / 4);
}

static int check_board(uint32_t hw_min, char *err, size_t errn) {
    uint32_t id = rd(R_ID), ver = rd(R_VERSION);
    if (id != KBNN_ID) { snprintf(err, errn, "ID 0x%08x is not the kbnn modem", id); return -1; }
    if ((ver >> 16) != (hw_min >> 16) || ver < hw_min) {
        snprintf(err, errn, "bitstream VERSION 0x%08x does not support this image (needs 0x%08x, same major)", ver, hw_min);
        return -1;
    }
    if ((ver >> 16) == 8u && rd(R_PLANE_ACTIVATION) != HARDCLIP_ABI) {
        snprintf(err, errn, "hardclip activation capability mismatch"); return -1;
    }
    return 0;
}

/* engine word read through BNN_OP read request + BNN_DATA. The DSB makes sure the request write has reached the slave
 * and the dummy BNN_ADDR read (a full bus round trip, >> 4 pclk) separates it from the BNN_DATA read. */
static uint32_t bus_read(uint32_t a) {
    wr(R_BNN_ADDR, a);
    wr(R_BNN_OP, 0);
    barrier();
    (void)rd(R_BNN_ADDR);
    barrier();
    return rd(R_BNN_DATA);
}

static int wait_engine_idle(void) {
    for (int i = 0; i < 100000; i++)
        if ((rd(R_BNN_STATUS) & 1) == 0) return 0;
    return -1;
}

/* Write the image (BNN_CTRL.enable must already be 0). Returns the number of register writes, -1 on a readback error. */
static long img_write(const kimg *im, char *err, size_t errn) {
    long n = 0;
    wr(R_BNN_ADDR, E_STAGE); n++;
    for (int r = 0; r < im->nrows; r++) {
        const uint32_t *w = im->row[r];
        for (int k = 0; k < NW; k++) wr(R_BNN_DATA, w[k]);
        wr(R_BNN_OP, OP_COMMIT | im->row_idx[r]);
        n += NW + 1;
    }
    barrier();
    uint32_t a = rd(R_BNN_ADDR) & 0xFFFF;
    if (im->nrows && a != E_STAGE) { snprintf(err, errn, "BNN_ADDR 0x%04x after the rows (expected 0x4000: staging wrap)", a); return -1; }
    int prev = -2;
    for (int i = 0; i < XDEPTH; i++) {
        if (!im->aux_set[i]) continue;
        if (i != prev + 1) { wr(R_BNN_ADDR, E_AUX + (uint32_t)i); n++; }
        wr(R_BNN_DATA, im->aux[i]); n++;
        prev = i;
    }
    barrier();
    a = rd(R_BNN_ADDR) & 0xFFFF;
    if (prev >= 0 && a != E_AUX + (uint32_t)prev + 1) { snprintf(err, errn, "BNN_ADDR 0x%04x after AUX (expected 0x%04x)", a, E_AUX + prev + 1); return -1; }
    return n;
}

/* Read back all AUX words and `sample` rows (0 = all, spread like host/pluto_bnn.py). Returns mismatches. */
static long img_verify(const kimg *im, int sample, long *nread, int verbose) {
    long bad = 0, nr = 0;
    int step = 1, cnt = im->nrows;
    if (sample > 0 && sample < im->nrows) { step = im->nrows / sample; if (step < 1) step = 1; cnt = sample; }
    for (int j = 0, r = 0; j < cnt && r < im->nrows; j++, r += step) {
        for (int k = 0; k < NW; k++) {
            uint32_t addr = E_ROWRD + ((uint32_t)im->row_idx[r] << 3) + (uint32_t)k;
            uint32_t v = bus_read(addr); nr++;
            if (v != im->row[r][k]) {
                usleep(10); v = bus_read(addr); nr++;   /* distinguish a late read from a real mismatch */
                if (v != im->row[r][k]) {
                    if (verbose && bad < 5) fprintf(stderr, "  row %u word %d: read 0x%08x != image 0x%08x\n", im->row_idx[r], k, v, im->row[r][k]);
                    bad++;
                } else if (verbose) fprintf(stderr, "  row %u word %d: first read late (ok on retry)\n", im->row_idx[r], k);
            }
        }
    }
    for (int a = 0; a < XDEPTH; a++) {
        if (!im->aux_set[a]) continue;
        uint32_t v = bus_read(E_AUX + (uint32_t)a) & 0xFFFF; nr++;
        /* AUX[4] = program entry 0's A_BASE is patched by the RTL wrapper to 0x220 + 81*g for every group it runs */
        if (a == 4 && v >= 0x220 && (v - 0x220) % 81 == 0 && (v - 0x220) / 81 < 8) continue;
        if (v != im->aux[a]) {
            usleep(10); v = bus_read(E_AUX + (uint32_t)a) & 0xFFFF; nr++;
            if (v != im->aux[a]) {
                if (verbose && bad < 5) fprintf(stderr, "  AUX[0x%03x]: read 0x%04x != image 0x%04x\n", a, v, im->aux[a]);
                bad++;
            }
        }
    }
    if (nread) *nread = nr;
    return bad;
}

enum { SW_VERIFY = 1, SW_MODECYCLE = 2, SW_ZERO = 4, SW_LOADONLY = 8, SW_FORCE = 16 };
typedef struct { uint32_t elapsed_us, writes, mismatches, ctrl, mode; uint32_t t_write_us, t_verify_us; } swap_res;

/* (MODE 0 if SW_MODECYCLE) -> disable -> wait engine idle -> write image -> (verify) -> enable with mod -> (restore MODE) */
static int img_swap(const kimg *im, uint32_t flags, int sample, swap_res *res, char *err, size_t errn) {
    memset(res, 0, sizeof *res);
    if (!im->valid) { snprintf(err, errn, "slot holds no image"); return 3; }
    if (check_board(im->hw_min, err, errn)) return 4;
    uint64_t t0 = now_us();
    uint32_t mode = rd(R_MODE);
    res->mode = mode;
    int cycle = (flags & SW_MODECYCLE) && mode != 0;
    if (cycle) wr(R_MODE, 0);
    wr(R_BNN_CTRL, rd(R_BNN_CTRL) & ~1u);
    barrier();
    if (wait_engine_idle()) { snprintf(err, errn, "engine stays busy (BNN_STATUS 0x%08x)", rd(R_BNN_STATUS)); goto fail; }
    long n = img_write(im, err, errn);
    if (n < 0) goto fail;
    res->writes = (uint32_t)n;
    uint64_t t1 = now_us();
    res->t_write_us = (uint32_t)(t1 - t0);
    if (flags & SW_VERIFY) {
        long nr;
        res->mismatches = (uint32_t)img_verify(im, sample, &nr, 0);
        res->t_verify_us = (uint32_t)(now_us() - t1);
        if (res->mismatches) { snprintf(err, errn, "verify: %u mismatches", res->mismatches); goto fail; }
    }
    uint32_t ctrl = (flags & SW_LOADONLY) ? 0u : (1u | ((flags & SW_ZERO) ? 2u : 0u) | ((uint32_t)(im->mod == 255 ? 15 : im->mod & 15) << 8));
    ctrl |= rd(R_BNN_CTRL) & 4u;  /* independent soft-demapper enable */
    wr(R_BNN_CTRL, ctrl);
    res->ctrl = ctrl;
    if (cycle) wr(R_MODE, mode);
    barrier();
    res->elapsed_us = (uint32_t)(now_us() - t0);
    return 0;
fail:
    if (cycle) wr(R_MODE, mode);   /* path stays disabled */
    res->elapsed_us = (uint32_t)(now_us() - t0);
    return 4;
}

/* ------------------------------------------------------------------ UDP daemon */
#define PROTO_VERSION 1
#define REQ_MAGIC 0x3143424Bu
#define REP_MAGIC 0x3152424Bu
#define MAXDG 65507
enum { OP_PING = 1, OP_REG_WRITE = 2, OP_REG_READ = 3, OP_IMG_UPLOAD = 4, OP_IMG_SWAP = 5, OP_IMG_INFO = 6,
       OP_BUS_READ = 7, OP_IMG_VERIFY = 8, OP_SLEEP = 9, OP_EXIT = 10, OP_NEURAL_ENABLES = 11, OP_UE_BAND = 12 };
enum { ST_OK = 0, ST_BADOP = 1, ST_BADARG = 2, ST_IMG = 3, ST_HW = 4, ST_TOOBIG = 5, ST_SKIP = 0xFE };

static struct { int slot; uint32_t total, end; uint8_t buf[MAX_IMG]; } g_up = {.slot = -1};
static int g_exit;

static void logf_(const char *fmt, ...) {
    char ts[32];
    time_t t = time(NULL);
    strftime(ts, sizeof ts, "%H:%M:%S", localtime(&t));
    fprintf(stderr, "%s ", ts);
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
    fflush(stderr);
}

/* executes one op; writes the result payload to out (capacity cap); returns status, *olen = payload length */
static int exec_op(uint8_t code, uint8_t arg, const uint8_t *p, uint16_t len, uint8_t *out, size_t cap, uint16_t *olen) {
    char err[160] = "";
    *olen = 0;
    switch (code) {
    case OP_PING:
        if (cap < 16) return ST_TOOBIG;
        put32(out, PROTO_VERSION); put32(out + 4, rd(R_ID)); put32(out + 8, rd(R_VERSION)); put32(out + 12, NSLOTS);
        *olen = 16;
        return ST_OK;
    case OP_REG_WRITE: {
        if (len != 8) return ST_BADOP;
        int i = off_index(le32(p));
        if (i < 0) return ST_BADARG;
        wr((unsigned)i, le32(p + 4));
        return ST_OK;
    }
    case OP_UE_BAND: {
        if (len != 4) return ST_BADOP;
        uint32_t band = le32(p);
        if (!band || band > 255 || (rd(51) & 0x80003u) != 0x80002u)
            return ST_BADARG;
        wr(54, (rd(54) & ~255u) | band);
        return ST_OK;
    }
    case OP_NEURAL_ENABLES: {
        if (len != 8) return ST_BADOP;
        uint32_t mask = le32(p), value = le32(p + 4);
        if (!mask || (mask & ~5u) || (value & ~mask)) return ST_BADARG;
        if (cap < 4) return ST_TOOBIG;
        wr(R_BNN_CTRL, (rd(R_BNN_CTRL) & ~mask) | value);
        barrier();
        put32(out, rd(R_BNN_CTRL)); *olen = 4;
        return ST_OK;
    }
    case OP_REG_READ: {
        if (len != 4) return ST_BADOP;
        int i = off_index(le32(p));
        if (i < 0) return ST_BADARG;
        if (cap < 4) return ST_TOOBIG;
        barrier();
        put32(out, rd((unsigned)i)); *olen = 4;
        return ST_OK;
    }
    case OP_IMG_UPLOAD: {
        if (len < 8) return ST_BADOP;
        uint32_t total = le32(p), off = le32(p + 4), n = len - 8u;
        if (arg >= NSLOTS || total == 0 || total > MAX_IMG || off + n > total) return ST_BADARG;
        if (off == 0) { g_up.slot = arg; g_up.total = total; g_up.end = 0; }
        if (g_up.slot != arg || g_up.total != total || off > g_up.end) return ST_BADARG;
        memcpy(g_up.buf + off, p + 8, n);
        if (off + n > g_up.end) g_up.end = off + n;
        if (cap < 4) return ST_TOOBIG;
        put32(out, g_up.end); *olen = 4;
        if (g_up.end == g_up.total) {
            int s = g_up.slot;
            g_up.slot = -1;
            if (img_parse(g_up.buf, g_up.total, &g_slots[s], err, sizeof err)) { logf_("upload slot %d: %s", s, err); return ST_IMG; }
            if (check_board(g_slots[s].hw_min, err, sizeof err)) {
                g_slots[s].valid = 0;
                logf_("upload slot %d: %s", s, err); return ST_HW;
            }
            logf_("slot %d: image %u bytes crc 0x%08x mod %u, %u rows, %u AUX", s, g_slots[s].size, g_slots[s].crc,
                  g_slots[s].mod, g_slots[s].nrows, g_slots[s].naux);
        }
        return ST_OK;
    }
    case OP_IMG_SWAP: {
        if (arg >= NSLOTS || (len != 4 && len != 8)) return ST_BADARG;
        uint32_t flags = le32(p);
        int sample = len == 8 ? (int)le32(p + 4) : 16;
        swap_res r;
        int st = img_swap(&g_slots[arg], flags, sample, &r, err, sizeof err);
        if (cap < 16) return ST_TOOBIG;
        put32(out, r.elapsed_us); put32(out + 4, r.writes); put32(out + 8, r.mismatches); put32(out + 12, r.ctrl);
        *olen = 16;
        logf_("swap slot %d flags 0x%x: %s, %u writes, write %u us, verify %u us, total %u us, ctrl 0x%x%s%s", arg, flags,
              st ? "FAILED" : "ok", r.writes, r.t_write_us, r.t_verify_us, r.elapsed_us, r.ctrl, st ? ": " : "", err);
        return st;
    }
    case OP_IMG_INFO: {
        if (arg >= NSLOTS) return ST_BADARG;
        if (cap < 24) return ST_TOOBIG;
        const kimg *im = &g_slots[arg];
        put32(out, (uint32_t)im->valid); put32(out + 4, im->crc); put32(out + 8, im->size); put32(out + 12, im->mod);
        put32(out + 16, im->nrows); put32(out + 20, im->naux);
        *olen = 24;
        return ST_OK;
    }
    case OP_BUS_READ: {
        if (len != 8) return ST_BADOP;
        uint32_t a = le32(p), cnt = le32(p + 4);
        if (cnt > 1024 || a > 0xFFFF) return ST_BADARG;
        if (cap < 4 * (size_t)cnt) return ST_TOOBIG;
        if (rd(R_BNN_CTRL) & 1) return ST_HW;       /* host bus not owned while enabled */
        for (uint32_t k = 0; k < cnt; k++) put32(out + 4 * k, bus_read(a + k));
        *olen = (uint16_t)(4 * cnt);
        return ST_OK;
    }
    case OP_IMG_VERIFY: {
        if (arg >= NSLOTS || len != 4) return ST_BADARG;
        if (!g_slots[arg].valid) return ST_IMG;
        if (check_board(g_slots[arg].hw_min, err, sizeof err)) return ST_HW;
        if (rd(R_BNN_CTRL) & 1) return ST_HW;
        if (cap < 12) return ST_TOOBIG;
        uint64_t t0 = now_us();
        long nr;
        long bad = img_verify(&g_slots[arg], (int)le32(p), &nr, 0);
        put32(out, (uint32_t)bad); put32(out + 4, (uint32_t)nr); put32(out + 8, (uint32_t)(now_us() - t0));
        *olen = 12;
        return ST_OK;
    }
    case OP_SLEEP:
        if (len != 4 || le32(p) > 1000000) return ST_BADARG;
        usleep(le32(p));
        return ST_OK;
    case OP_EXIT:
        g_exit = 1;
        return ST_OK;
    default:
        return ST_BADOP;
    }
}

static size_t handle(const uint8_t *q, size_t n, uint8_t *rep) {
    uint64_t t0 = now_us();
    size_t rp = 16;
    uint16_t nops = 0, status = 0;
    if (n < 12 || le32(q) != REQ_MAGIC) return 0;   /* not for us: no reply */
    uint16_t want = le16(q + 8);
    size_t p = 12;
    int failed = 0;
    for (uint16_t i = 0; i < want; i++) {
        if (p + 4 > n || rp + 4 > MAXDG) { status = 1; break; }
        uint8_t code = q[p], arg = q[p + 1];
        uint16_t len = le16(q + p + 2);
        if (p + 4 + len > n) { status = 1; break; }
        uint16_t olen = 0;
        int st = failed ? ST_SKIP : exec_op(code, arg, q + p + 4, len, rep + rp + 4, MAXDG - rp - 4, &olen);
        if (st != ST_OK) failed = 1;
        rep[rp] = code; rep[rp + 1] = (uint8_t)st; rep[rp + 2] = (uint8_t)olen; rep[rp + 3] = (uint8_t)(olen >> 8);
        rp += 4 + olen;
        p += 4 + len;
        nops++;
    }
    put32(rep, REP_MAGIC);
    memcpy(rep + 4, q + 4, 4);
    rep[8] = (uint8_t)nops; rep[9] = (uint8_t)(nops >> 8);
    rep[10] = (uint8_t)status; rep[11] = (uint8_t)(status >> 8);
    put32(rep + 12, (uint32_t)(now_us() - t0));
    return rp;
}

static int serve(int port, int daemonize, const char *pidfile, const char *logfile) {
    if (hw_open()) return 1;
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) { perror("socket"); return 1; }
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    int bufsz = 1 << 20;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, &bufsz, sizeof bufsz);
    setsockopt(s, SOL_SOCKET, SO_SNDBUF, &bufsz, sizeof bufsz);
    struct sockaddr_in sa = {0};
    sa.sin_family = AF_INET;
    sa.sin_port = htons((uint16_t)port);
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(s, (struct sockaddr *)&sa, sizeof sa)) { perror("bind"); return 1; }
    if (daemonize) {
        pid_t pid = fork();
        if (pid < 0) { perror("fork"); return 1; }
        if (pid > 0) { printf("kbnn_ctl daemon pid %d port %d\n", (int)pid, port); return 0; }
        setsid();
        int fd = open(logfile ? logfile : "/dev/null", O_WRONLY | O_CREAT | O_APPEND, 0644);
        int nul = open("/dev/null", O_RDONLY);
        if (nul >= 0) { dup2(nul, 0); close(nul); }
        if (fd >= 0) { dup2(fd, 1); dup2(fd, 2); close(fd); }
    }
    if (pidfile) {
        FILE *f = fopen(pidfile, "w");
        if (f) { fprintf(f, "%d\n", (int)getpid()); fclose(f); }
    }
    signal(SIGPIPE, SIG_IGN);
    logf_("kbnn_ctl serve: port %d, ID 0x%08x VERSION 0x%08x", port, rd(R_ID), rd(R_VERSION));
    static uint8_t q[MAXDG + 1], rep[MAXDG + 16], last[MAXDG + 16];
    size_t lastn = 0;
    uint32_t lastseq = 0;
    struct sockaddr_in lastpeer = {0};
    while (!g_exit) {
        struct sockaddr_in peer;
        socklen_t pl = sizeof peer;
        ssize_t n = recvfrom(s, q, sizeof q, 0, (struct sockaddr *)&peer, &pl);
        if (n < 0) { if (errno == EINTR) continue; perror("recvfrom"); break; }
        if (n >= 12 && le32(q) == REQ_MAGIC && lastn && le32(q + 4) == lastseq &&
            peer.sin_addr.s_addr == lastpeer.sin_addr.s_addr && peer.sin_port == lastpeer.sin_port) {
            sendto(s, last, lastn, 0, (struct sockaddr *)&peer, pl);   /* retry: resend, do not re-execute */
            continue;
        }
        size_t rn = handle(q, (size_t)n, rep);
        if (!rn) continue;
        sendto(s, rep, rn, 0, (struct sockaddr *)&peer, pl);
        memcpy(last, rep, rn); lastn = rn; lastseq = le32(q + 4); lastpeer = peer;
    }
    logf_("kbnn_ctl serve: exit");
    if (pidfile) unlink(pidfile);
    close(s);
    return 0;
}

/* ------------------------------------------------------------------ CLI */
static void usage(void) {
    fputs("usage: kbnn_ctl get <reg> | set <reg> <val> | dump | info <img> | load [--verify] [--rows N] [--force] <img>\n"
          "       | verify [--rows N] <img> | swap [--verify] [--rows N] [--mode-cycle] [--zero] <img> | bench [N]\n"
          "       | serve [--port 7777] [--daemon] [--pidfile P] [--log L]"
#ifdef KBNN_SIM
          " | simcheck <img>   (KBNN_SIM build, state file: KBNN_SIM_STATE)"
#endif
          "\n", stderr);
}

int main(int argc, char **argv) {
    if (argc < 2) { usage(); return 2; }
    const char *cmd = argv[1];
    int verify = 0, rows = 16, modecycle = 0, zero = 0, force = 0, port = 7777, daemonize = 0;
    const char *pidfile = NULL, *logfile = NULL, *pos[4] = {0};
    int npos = 0;
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "--verify")) verify = 1;
        else if (!strcmp(a, "--rows") && i + 1 < argc) rows = atoi(argv[++i]);
        else if (!strcmp(a, "--mode-cycle")) modecycle = 1;
        else if (!strcmp(a, "--zero")) zero = 1;
        else if (!strcmp(a, "--force")) force = 1;
        else if (!strcmp(a, "--port") && i + 1 < argc) port = atoi(argv[++i]);
        else if (!strcmp(a, "--daemon")) daemonize = 1;
        else if (!strcmp(a, "--pidfile") && i + 1 < argc) pidfile = argv[++i];
        else if (!strcmp(a, "--log") && i + 1 < argc) logfile = argv[++i];
        else if (a[0] == '-' && a[1] == '-') { fprintf(stderr, "unknown option %s\n", a); usage(); return 2; }
        else if (npos < 4) pos[npos++] = a;
    }
    char err[160] = "";

    if (!strcmp(cmd, "info")) {
        if (npos < 1 || img_load_file(pos[0], &g_cli_img)) return 1;
        const kimg *im = &g_cli_img;
        printf("%s: %u bytes crc32 0x%08x, mod %u, kind %u, hw_version_min 0x%08x, %u WRAM rows, %u AUX words\n", pos[0],
               im->size, im->crc, im->mod, im->kind, im->hw_min, im->nrows, im->naux);
        return 0;
    }
    if (!strcmp(cmd, "serve")) return serve(port, daemonize, pidfile, logfile);
    if (hw_open()) return 1;

    if (!strcmp(cmd, "get") && npos == 1) {
        int i = reg_index(pos[0]);
        if (i < 0) { fprintf(stderr, "bad register %s\n", pos[0]); return 2; }
        printf("0x%08x\n", rd((unsigned)i));
        return 0;
    }
    if (!strcmp(cmd, "set") && npos == 2) {
        int i = reg_index(pos[0]);
        if (i < 0) { fprintf(stderr, "bad register %s\n", pos[0]); return 2; }
        uint32_t v = (uint32_t)strtoul(pos[1], NULL, 0);
        uint64_t t0 = now_us();
        wr((unsigned)i, v);
        barrier();
        uint32_t back = rd((unsigned)i);
        printf("%s = 0x%08x (read back, %llu us)\n", pos[0], back, (unsigned long long)(now_us() - t0));
        return 0;
    }
    if (!strcmp(cmd, "dump")) {
        for (int i = 0; i < NREGNAMES; i++) printf("  %-14s 0x%08x\n", REGNAMES[i].name, rd((unsigned)REGNAMES[i].idx));
        return 0;
    }
    if (!strcmp(cmd, "bench")) {
        int n = npos ? atoi(pos[0]) : 100000;
        if (n <= 0) n = 100000;
        uint32_t keep = rd(R_SCRATCH);
        uint64_t t0 = now_us();
        for (int i = 0; i < n; i++) wr(R_SCRATCH, (uint32_t)i);
        barrier();
        uint64_t t1 = now_us();
        volatile uint32_t sink = 0;
        for (int i = 0; i < n; i++) sink += rd(R_SCRATCH);
        uint64_t t2 = now_us();
        (void)sink;
        wr(R_SCRATCH, keep);
        printf("%d writes: %llu us (%.1f ns each); %d reads: %llu us (%.1f ns each)\n", n, (unsigned long long)(t1 - t0),
               1000.0 * (double)(t1 - t0) / n, n, (unsigned long long)(t2 - t1), 1000.0 * (double)(t2 - t1) / n);
        return 0;
    }
    if ((!strcmp(cmd, "load") || !strcmp(cmd, "verify") || !strcmp(cmd, "swap")
#ifdef KBNN_SIM
         || !strcmp(cmd, "simcheck")
#endif
         ) && npos == 1) {
        if (img_load_file(pos[0], &g_cli_img)) return 1;
        const kimg *im = &g_cli_img;
        if (check_board(im->hw_min, err, sizeof err)) { fprintf(stderr, "%s\n", err); return 1; }
#ifdef KBNN_SIM
        if (!strcmp(cmd, "simcheck")) {
            long bad = 0;
            for (int r = 0; r < im->nrows; r++)
                if (memcmp(S->wram[im->row_idx[r]], im->row[r], sizeof im->row[r])) bad++;
            for (int a = 0; a < XDEPTH; a++)
                if (im->aux_set[a] && S->aux[a] != im->aux[a]) bad++;
            printf("simcheck %s: %ld mismatches (%u rows, %u AUX words; %u host accesses ignored while enabled; BNN_CTRL 0x%08x, MODE %u)\n",
                   pos[0], bad, im->nrows, im->naux, S->host_ignored, S->regs[R_BNN_CTRL], S->regs[R_MODE]);
            return bad ? 1 : 0;
        }
#endif
        if (!strcmp(cmd, "verify")) {
            if (rd(R_BNN_CTRL) & 1) { fprintf(stderr, "BNN_CTRL.enable = 1: the host does not own the engine bus (disable first)\n"); return 1; }
            uint64_t t0 = now_us();
            long nr, bad = img_verify(im, rows, &nr, 1);
            printf("verify %s: %ld words read back, %ld mismatches, %llu us\n", pos[0], nr, bad, (unsigned long long)(now_us() - t0));
            return bad ? 1 : 0;
        }
        swap_res r;
        uint32_t flags = (verify ? SW_VERIFY : 0) | (zero ? SW_ZERO : 0) | (modecycle ? SW_MODECYCLE : 0);
        (void)force;   /* accepted for compatibility: disabling is a soft reset since build 35 */
        if (!strcmp(cmd, "load")) flags = (flags & ~(uint32_t)SW_MODECYCLE) | SW_LOADONLY;
        int st = img_swap(im, flags, rows, &r, err, sizeof err);
        printf("%s %s: mod %u, %u register writes in %u us, verify %u us (%u mismatches), total %u us; BNN_CTRL 0x%08x%s%s\n",
               cmd, pos[0], im->mod, r.writes, r.t_write_us, r.t_verify_us, r.mismatches, r.elapsed_us, r.ctrl,
               (!strcmp(cmd, "swap") && modecycle && r.mode) ? " (MODE cycled through 0)" : "", st ? "" : "");
        if (st) { fprintf(stderr, "error: %s\n", err); return 1; }
        return 0;
    }
    usage();
    return 2;
}
