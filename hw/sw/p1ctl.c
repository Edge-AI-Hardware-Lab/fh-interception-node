/* p1ctl.c -- control program for the node on the board: replay, live capture, retune timing and hopping test emitter.
 * fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <getopt.h>
#include <signal.h>
#include <math.h>
#include "p1hw.h"
#include "p1hw_wave.h"
#include "ad9361_api.h"
#include "ad9361.h"
#include "dac_core.h"
#include "platform.h"

struct ad9361_rf_phy *p1_radio_init(uint64_t lo_hz, uint32_t fs, uint32_t bw,
                                    int gain_db, uint32_t txatt_mdb);
int p1_radio_reg(struct ad9361_rf_phy *phy, uint32_t reg);
uint32_t gpio_ctrl_out(void);
void gpio_init(uint32_t device_id);

static volatile uint32_t *Wr, *Nd, *Rdma, *Ddma, *Tdma, *Ad;
static volatile sig_atomic_t stop_req;
static void on_sig(int s) { (void)s; stop_req = 1; }

static struct {
    double lo, fs, bw, gain, txatt, fnode, secs, f1, f2;
    int pol, thr, settle, dwell, shift, chunk, n, once, fastlock, noinit;
    int hops; double dwell_us, on_us, span, symrate, amp;
    const char *buf, *out;
    long long probe;
    int win;
    double ramp_us;
    int norepark;
} o = { 2.44e9, 50e6, 0, 30, 89.75, 110e6, 10, 2.44e9, 2.46e9,
        2, 112, 8, 256, 4, 1, 20, 0, 0, 0,
        16, 2000, 1000, 40e6, 1e6, 0.5,
        "heap,huge", NULL, -1, 2, 0, 0 };

static int pl_loaded(void)
{
    char s[32] = "";
    FILE *f = fopen("/sys/class/fpga_manager/fpga0/state", "r");
    if (f) { if (!fgets(s, sizeof s, f)) s[0] = 0; fclose(f); }
    return !strncmp(s, "operating", 9);
}

static int open_pl(void)
{
    if (!pl_loaded()) { fprintf(stderr, "PL not loaded (fpga0 state != operating)\n"); return -1; }
    p1_ps_fixup(1);
    sleep_us(20000);
    Wr   = p1_map(P1_WRAP_BASE, 0x1000);
    Nd   = p1_map(P1_NODE_BASE, 0x1000);
    Rdma = p1_map(P1_REPDMA_BASE, 0x1000);
    Ddma = p1_map(P1_DESCDMA_BASE, 0x1000);
    Tdma = p1_map(P1_DACDMA_BASE, 0x1000);
    Ad   = p1_map(P1_AD9361_BASE, 0x10000);
    if (rd32(Wr, W_ID) != P1HW_ID || rd32(Nd, N_ID) != P1CH_ID) {
        fprintf(stderr, "wrong bitstream: wrapper ID 0x%08X node ID 0x%08X\n", rd32(Wr, W_ID), rd32(Nd, N_ID));
        return -1;
    }
    if (dmac_check(Rdma, "replay") || dmac_check(Ddma, "desc") || dmac_check(Tdma, "dac-dma")) return -1;
    return 0;
}

static void node_config(void)
{
    wr32(Nd, N_CTRL, 0x2);  sleep_us(20);
    wr32(Nd, N_CTRL, 0x0);  sleep_us(20);
    wr32(Nd, N_THR,  (32u << 16) | (uint32_t)(o.thr & 0xFFF));
    wr32(Nd, N_NFS,  (16384u << 16) | (4u << 8) | 1u);
    wr32(Nd, N_SEG,  (64u << 24) | (3u << 16) | (6u << 8) | 1u);
    wr32(Nd, N_WIN,  (uint32_t)(o.win & 7)
                     | (o.norepark ? (1u << 16) : 0u));
    wr32(Nd, N_SCAN, ((uint32_t)o.settle << 16) | (uint32_t)o.dwell);
    wr32(Nd, N_TRK,  (3u << 24) | (3u << 16) | (12u << 8) | 32u);
    wr32(Nd, N_TRK2, (1u << 24) | (64u << 16) | 4096u);
    wr32(Nd, N_CAL,  (512u << 16) | 88u);
    wr32(Nd, N_CTRL, ((uint32_t)(o.pol & 3) << 2) | 1u);
}

static void wrap_start(int live)
{
    uint32_t base = ((uint32_t)(o.shift & 7) << 4) | (live ? 1u : 0u);
    wr32(Wr, W_CTRL, base);
    wr32(Wr, W_CTRL, base | 4u);  sleep_us(10);
    wr32(Wr, W_CTRL, base);
    wr32(Wr, W_CTRL, base | 2u);
}

static void print_counters(FILE *f, double t)
{
    uint64_t cyc = wrap_cycles(Wr), smp = wrap_samples(Wr);
    fprintf(f, "%10.3f cyc %llu samp %llu (%.4f MS/s) desc %u ovf %u starve %u | node desc %u frames %u drop %u retune %u stat 0x%X ctrl_out 0x%02X\n",
            t, (unsigned long long)cyc, (unsigned long long)smp,
            cyc ? smp / (cyc / o.fnode) / 1e6 : 0.0,
            rd32(Wr, W_DESC_CNT), rd32(Wr, W_LIVE_OVF), rd32(Wr, W_REP_STARVE),
            rd32(Nd, N_CNT_DESC), rd32(Nd, N_CNT_FRAME), rd32(Nd, N_CNT_DROP),
            rd32(Nd, N_CNT_RETUNE), rd32(Nd, N_STAT), rd32(Wr, W_CTRL_OUT));
    fflush(f);
}

#define NSLOT 3
static struct p1_buf dbuf;
static int slot_id[NSLOT], nfly;
static unsigned slot_head;
static uint64_t ndesc_logged;
static FILE *dout;

static int desc_init(void)
{
    size_t bytes = (size_t)NSLOT * o.chunk * 24;
    if (p1_buf_alloc(&dbuf, bytes, o.buf)) return -1;
    memset(dbuf.va, 0, dbuf.len);
    p1_buf_clean(&dbuf, 0, dbuf.len);
    dmac_reset(Ddma);
    for (nfly = 0; nfly < NSLOT; nfly++)
        slot_id[nfly] = dmac_submit(Ddma, 0, dbuf.pa + (uint64_t)nfly * o.chunk * 24, o.chunk * 24, 0);
    slot_head = 0;
    if (o.out && !(dout = fopen(o.out, "wb"))) { perror(o.out); return -1; }
    return 0;
}

static int desc_poll(void)
{
    int got = 0;
    while (dmac_done(Ddma, slot_id[slot_head])) {
        size_t off = (size_t)slot_head * o.chunk * 24;
        p1_buf_invalidate(&dbuf, off, o.chunk * 24);
        if (dout) fwrite((char *)dbuf.va + off, 24, o.chunk, dout);
        ndesc_logged += o.chunk; got += o.chunk;
        slot_id[slot_head] = dmac_submit(Ddma, 0, dbuf.pa + off, o.chunk * 24, 0);
        slot_head = (slot_head + 1) % NSLOT;
    }
    return got;
}

static void desc_close(void)
{
    if (dout) { fclose(dout); dout = NULL; }
    printf("descriptors logged: %llu\n", (unsigned long long)ndesc_logged);
}

static size_t load_scene(const char *fn, uint32_t **words)
{
    FILE *f = fopen(fn, "rb");
    size_t n = 0, cap = 1 << 20, len = strlen(fn);
    uint32_t *w;
    char line[64];
    if (!f) { perror(fn); return 0; }
    w = malloc(cap * 4);
    if (len > 4 && !strcmp(fn + len - 4, ".hex")) {
        while (fgets(line, sizeof line, f)) {
            if (line[0] == '/' || line[0] == '\n' || line[0] == '@') continue;
            if (n == cap) w = realloc(w, (cap *= 2) * 4);
            w[n++] = (uint32_t)strtoul(line, NULL, 16);
        }
    } else {
        size_t r;
        while ((r = fread(w + n, 4, cap - n, f)) > 0) { n += r; if (n == cap) w = realloc(w, (cap *= 2) * 4); }
    }
    fclose(f);
    *words = w;
    return n;
}

static int cmd_replay(const char *scene)
{
    struct p1_buf sb;
    uint32_t *w;
    size_t n = load_scene(scene, &w), ntail = o.once ? 8192 : 0, bytes;
    double t0, tlast = 0, tquiet;
    uint64_t want;
    int id;

    if (!n) return 1;

    if ((n + ntail) & 1) ntail++;
    bytes = (n + ntail) * 4;
    if (bytes > (16u << 20)) { fprintf(stderr, "scene too long for one DMA transfer (%zu B)\n", bytes); return 1; }
    printf("scene %s: %zu samples + %zu zero samples, %s\n", scene, n, ntail, o.once ? "single pass" : "cyclic");
    if (p1_buf_alloc(&sb, bytes, o.buf)) return 1;
    memcpy(sb.va, w, n * 4);
    memset((char *)sb.va + n * 4, 0, ntail * 4);
    p1_buf_clean(&sb, 0, bytes);
    free(w);

    wr32(Wr, W_CTRL, 0);
    dmac_reset(Rdma);
    node_config();
    if (desc_init()) return 1;
    if (o.probe >= 0) {
        wr32(Wr, W_PROBE_LO, (uint32_t)o.probe);
        wr32(Wr, W_PROBE_HI, (uint32_t)((unsigned long long)o.probe >> 32));
    }
    wrap_start(0);
    id = dmac_submit(Rdma, sb.pa, 0, (uint32_t)bytes, !o.once);
    want = n + ntail;
    t0 = now_s(); tquiet = t0;
    while (!stop_req) {
        double t = now_s();
        if (desc_poll()) tquiet = t;
        if (t - tlast >= 1.0) { print_counters(stdout, t - t0); tlast = t; }
        if (o.once) {
            if (dmac_done(Rdma, id) && wrap_samples(Wr) >= want && t - tquiet > 0.2) break;
        } else if (t - t0 >= o.secs) break;
    }
    print_counters(stdout, now_s() - t0);
    if (o.probe >= 0) {
        uint32_t lo = rd32(Wr, W_PROBE_T_LO);
        uint64_t pt = ((uint64_t)rd32(Wr, W_PROBE_T_HI) << 32) | lo;
        printf("probe: sample %lld %s, entered the node at cycle %llu\n", o.probe,
               (rd32(Wr, W_STATUS) & 8) ? "hit" : "NOT hit", (unsigned long long)pt);
    }
    wr32(Wr, W_CTRL, 0);
    dmac_reset(Rdma);
    desc_close();
    return 0;
}

static struct ad9361_rf_phy *radio(void)
{
    struct ad9361_rf_phy *phy;
    uint32_t bw = o.bw > 0 ? (uint32_t)o.bw : (uint32_t)o.fs;
    if (bw > 56000000u) bw = 56000000u;
    printf("radio: LO %.6f GHz, %.2f MS/s, RF BW %.2f MHz, gain %.0f dB, TX att %.2f dB\n",
           o.lo / 1e9, o.fs / 1e6, bw / 1e6, o.gain, o.txatt);
    phy = p1_radio_init((uint64_t)o.lo, (uint32_t)o.fs, bw, (int)o.gain, (uint32_t)(o.txatt * 1000));
    if (phy) printf("radio: PRODUCT_ID 0x%02X, BBPLL/Rx/Tx lock regs (0x05E, 0x247, 0x287) 0x%02X 0x%02X 0x%02X, CTRL_OUT 0x%02X\n",
                    p1_radio_reg(phy, 0x037), p1_radio_reg(phy, 0x05E), p1_radio_reg(phy, 0x247),
                    p1_radio_reg(phy, 0x287), gpio_ctrl_out());
    return phy;
}

static int live_loop(const char *what)
{
    double t0, tlast = 0;
    wr32(Wr, W_CTRL, 0);
    node_config();
    if (desc_init()) return 1;
    wrap_start(1);
    printf("%s: %.0f s\n", what, o.secs);
    t0 = now_s();
    while (!stop_req && now_s() - t0 < o.secs) {
        double t = now_s();
        desc_poll();
        if (t - tlast >= 1.0) { print_counters(stdout, t - t0); tlast = t; }
    }
    print_counters(stdout, now_s() - t0);
    wr32(Wr, W_CTRL, 0);
    desc_close();
    return 0;
}

static int cmd_live(void)
{
    if (!o.noinit && !radio()) return 1;
    return live_loop("live");
}

static int cmd_retune(void)
{
    struct ad9361_rf_phy *phy;
    FILE *f = fopen(o.out ? o.out : "e3_retune.csv", "w");
    int k;
    if (!f) { perror("csv"); return 1; }
    o.lo = o.f1;
    if (!(phy = radio())) return 1;
    if (o.fastlock) {
        ad9361_set_rx_lo_freq(phy, (uint64_t)o.f1); ad9361_rx_fastlock_store(phy, 0);
        ad9361_set_rx_lo_freq(phy, (uint64_t)o.f2); ad9361_rx_fastlock_store(phy, 1);
        ad9361_set_rx_lo_freq(phy, (uint64_t)o.f1);
        sleep_us(10000);
    }
    fprintf(f, "k,from_hz,to_hz,mode,status,t0,fall,rise,fall_minus_t0_cyc,rise_minus_fall_cyc,rise_minus_t0_cyc,relock_us,api_us,lock_reg\n");
    for (k = 0; k < o.n && !stop_req; k++) {
        double to = (k & 1) ? o.f1 : o.f2, from = (k & 1) ? o.f2 : o.f1, a0, a1;
        uint32_t st, t0, tf, tr, lk;
        wr32(Wr, W_RET_CTRL, (1u << 8) | 6u);
        a0 = now_s();
        if (o.fastlock) ad9361_rx_fastlock_recall(phy, (k & 1) ? 0 : 1);
        else            ad9361_set_rx_lo_freq(phy, (uint64_t)to);
        a1 = now_s();
        sleep_us(5000);
        st = rd32(Wr, W_STATUS); t0 = rd32(Wr, W_RET_T0); tf = rd32(Wr, W_RET_FALL); tr = rd32(Wr, W_RET_RISE);
        lk = (uint32_t)p1_radio_reg(phy, 0x247);
        fprintf(f, "%d,%.0f,%.0f,%s,0x%X,%u,%u,%u,%d,%d,%d,%.3f,%.1f,0x%02X\n", k, from, to,
                o.fastlock ? "fastlock" : "vcocal", st, t0, tf, tr,
                (st & 4) ? (int)(tf - t0) : -1, (st & 6) == 6 ? (int)(tr - tf) : -1,
                (st & 2) ? (int)(tr - t0) : -1,
                (st & 6) == 6 ? (tr - tf) / o.fnode * 1e6 : -1.0, (a1 - a0) * 1e6, lk);
        if (k < 4 || k % 50 == 0)
            printf("retune %d -> %.3f MHz: fall %s rise %s relock %.3f us (api %.0f us)\n", k, to / 1e6,
                   (st & 4) ? "seen" : "none", (st & 2) ? "seen" : "none",
                   (st & 6) == 6 ? (tr - tf) / o.fnode * 1e6 : -1.0, (a1 - a0) * 1e6);
        sleep_us(2000);
    }
    fclose(f);
    return 0;
}

static int cmd_hop(void)
{
    struct ad9361_rf_phy *phy;
    struct p1_buf tb;
    size_t dwell = (size_t)llround(o.dwell_us * 1e-6 * o.fs), on = (size_t)llround(o.on_us * 1e-6 * o.fs);
    size_t total = (size_t)o.hops * dwell;
    int id, ret;
    char tname[256];
    FILE *tf;

    if (total * 8 > (16u << 20)) { fprintf(stderr, "hop cycle %zu samples exceeds one 16 MB transfer\n", total); return 1; }
    if (!(phy = radio())) return 1;
    if (p1_buf_alloc(&tb, total * 8, o.buf)) return 1;
    snprintf(tname, sizeof tname, "%s.truth.csv", o.out ? o.out : "hop");
    if (!(tf = fopen(tname, "w"))) { perror(tname); return 1; }
    p1_hop_wave((uint64_t *)tb.va, tf, o.hops, dwell, on, o.fs, o.span, o.symrate, o.amp,
                (size_t)llround(o.ramp_us * 1e-6 * o.fs));
    fclose(tf);
    p1_buf_clean(&tb, 0, total * 8);
    printf("hop: %d hops x %zu samples (%.0f us), burst %zu samples, cycle %.3f ms, truth %s\n",
           o.hops, dwell, o.dwell_us, on, total / o.fs * 1e3, tname);

    dac_init(phy, DATA_SEL_DMA, 0);
    ret = dac_datasel(phy, -1, DATA_SEL_DMA);
    if (ret) printf("dac_datasel returned %d\n", ret);
    dmac_reset(Tdma);
    id = dmac_submit(Tdma, tb.pa, 0, (uint32_t)(total * 8), 1);
    if (id < 0) return 1;
    ret = live_loop("hop");
    dmac_reset(Tdma);
    wr32(Tdma, DMAC_CONTROL, 0);
    return ret;
}

static int cmd_status(void)
{
    volatile uint32_t *crl = p1_map(PS_CRL_APB, 0x1000), *g = p1_map(PS_GPIO_BASE, 0x1000);
    printf("PL0/1/2_REF 0x%08X 0x%08X 0x%08X  SPI0_REF 0x%08X  RST_LPD_IOU2 0x%08X\n",
           rd32(crl, CRL_PL0_REF), rd32(crl, CRL_PL1_REF), rd32(crl, CRL_PL2_REF),
           rd32(crl, CRL_SPI0_REF), rd32(crl, CRL_RST_LPD_IOU2));
    printf("GPIO bank4 RO 0x%08X (RESETB bit14, CTRL_OUT[7:0])  bank5 RO 0x%08X (pl_resetn0 bit31)\n",
           rd32(g, 0x070), rd32(g, 0x074));
    if (open_pl()) return 1;
    printf("axi_ad9361 VERSION 0x%08X  RSTN 0x%08X  STATUS 0x%08X  CLK_FREQ 0x%08X\n",
           rd32(Ad, 0x000), rd32(Ad, 0x040), rd32(Ad, 0x05C), rd32(Ad, 0x054));
    printf("wrapper CTRL 0x%08X STATUS 0x%08X  node CTRL 0x%08X STAT 0x%08X THR 0x%08X SCAN 0x%08X\n",
           rd32(Wr, W_CTRL), rd32(Wr, W_STATUS), rd32(Nd, N_CTRL), rd32(Nd, N_STAT),
           rd32(Nd, N_THR), rd32(Nd, N_SCAN));
    print_counters(stdout, 0);
    return 0;
}

static int cmd_spi(int argc, char **argv)
{
    struct spi_device sd;
    uint32_t reg;
    memset(&sd, 0, sizeof sd);
    if (argc < 1) return 1;
    p1_ps_fixup(0);
    spi_init(0, 1, 0);
    reg = (uint32_t)strtoul(argv[0], NULL, 0);
    if (argc > 1) ad9361_spi_write(&sd, reg, (uint32_t)strtoul(argv[1], NULL, 0));
    printf("AD9361[0x%03X] = 0x%02X\n", reg, ad9361_spi_read(&sd, reg));
    return 0;
}

int main(int argc, char **argv)
{
    static struct option lo[] = {
        {"lo", 1, 0, 'L'}, {"fs", 1, 0, 'F'}, {"bw", 1, 0, 'B'}, {"gain", 1, 0, 'G'},
        {"txatt", 1, 0, 'A'}, {"fnode", 1, 0, 'N'}, {"secs", 1, 0, 'S'}, {"f1", 1, 0, '1'},
        {"f2", 1, 0, '2'}, {"pol", 1, 0, 'p'}, {"thr", 1, 0, 't'}, {"settle", 1, 0, 's'},
        {"dwell", 1, 0, 'd'}, {"shift", 1, 0, 'k'}, {"chunk", 1, 0, 'c'}, {"n", 1, 0, 'n'},
        {"once", 0, 0, 'o'}, {"fastlock", 0, 0, 'f'}, {"noinit", 0, 0, 'I'}, {"buf", 1, 0, 'b'},
        {"out", 1, 0, 'O'}, {"hops", 1, 0, 'h'}, {"dwell-us", 1, 0, 'D'}, {"on-us", 1, 0, 'u'},
        {"span", 1, 0, 'P'}, {"symrate", 1, 0, 'R'}, {"amp", 1, 0, 'a'}, {"probe", 1, 0, 'q'}, {"win", 1, 0, 'w'},
        {"ramp-us", 1, 0, 'r'}, {"norepark", 0, 0, 'X'},
        {0, 0, 0, 0} };
    const char *cmd;
    int c;

    if (argc < 2) { fprintf(stderr, "usage: p1ctl status|spi|replay|live|retune|hop [options]\n"); return 2; }
    cmd = argv[1];
    optind = 2;
    while ((c = getopt_long(argc, argv, "", lo, NULL)) != -1) {
        switch (c) {
        case 'L': o.lo = atof(optarg); break;      case 'F': o.fs = atof(optarg); break;
        case 'B': o.bw = atof(optarg); break;      case 'G': o.gain = atof(optarg); break;
        case 'A': o.txatt = atof(optarg); break;   case 'N': o.fnode = atof(optarg); break;
        case 'S': o.secs = atof(optarg); break;    case '1': o.f1 = atof(optarg); break;
        case '2': o.f2 = atof(optarg); break;      case 'p': o.pol = atoi(optarg); break;
        case 't': o.thr = atoi(optarg); break;     case 's': o.settle = atoi(optarg); break;
        case 'd': o.dwell = atoi(optarg); break;   case 'k': o.shift = atoi(optarg); break;
        case 'c': o.chunk = atoi(optarg); break;   case 'n': o.n = atoi(optarg); break;
        case 'o': o.once = 1; break;               case 'f': o.fastlock = 1; break;
        case 'I': o.noinit = 1; break;             case 'b': o.buf = optarg; break;
        case 'O': o.out = optarg; break;           case 'h': o.hops = atoi(optarg); break;
        case 'D': o.dwell_us = atof(optarg); break; case 'u': o.on_us = atof(optarg); break;
        case 'P': o.span = atof(optarg); break;    case 'R': o.symrate = atof(optarg); break;
        case 'a': o.amp = atof(optarg); break;     case 'q': o.probe = atoll(optarg); break;
        case 'w': o.win = atoi(optarg); break;   case 'r': o.ramp_us = atof(optarg); break;
        case 'X': o.norepark = 1; break;
        default: return 2;
        }
    }
    if (o.chunk < 1) o.chunk = 1;
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    if (!strcmp(cmd, "spi")) return cmd_spi(argc - optind, argv + optind);
    if (!strcmp(cmd, "status")) return cmd_status();
    if (open_pl()) return 1;
    if (!strcmp(cmd, "replay")) {
        if (optind >= argc) { fprintf(stderr, "replay needs a scene file (.hex or raw int16 I/Q)\n"); return 2; }
        return cmd_replay(argv[optind]);
    }
    if (!strcmp(cmd, "live"))   return cmd_live();
    if (!strcmp(cmd, "retune")) return cmd_retune();
    if (!strcmp(cmd, "hop"))    return cmd_hop();
    fprintf(stderr, "unknown command %s\n", cmd);
    return 2;
}
