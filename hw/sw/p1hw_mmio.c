/* p1hw_mmio.c -- memory-mapped register access, DMA buffers and DMA helpers.
 * fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "p1hw.h"

static int mem_fd = -1;

volatile uint32_t *p1_map(uint32_t phys, size_t len)
{
    void *p;
    if (mem_fd < 0) {
        mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
        if (mem_fd < 0) { perror("open /dev/mem"); exit(2); }
    }
    p = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, phys);
    if (p == MAP_FAILED) { fprintf(stderr, "mmap 0x%08X: %s\n", phys, strerror(errno)); exit(2); }
    return (volatile uint32_t *)p;
}

double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + 1e-9 * t.tv_nsec;
}

void sleep_us(unsigned us)
{
    struct timespec t = { us / 1000000u, (long)(us % 1000000u) * 1000L };
    while (nanosleep(&t, &t) && errno == EINTR) ;
}

uint64_t wrap_cycles(volatile uint32_t *w)
{
    uint32_t lo = rd32(w, W_CYC_LO);
    return ((uint64_t)rd32(w, W_CYC_HI) << 32) | lo;
}

uint64_t wrap_samples(volatile uint32_t *w)
{
    uint32_t lo = rd32(w, W_SAMP_LO);
    return ((uint64_t)rd32(w, W_SAMP_HI) << 32) | lo;
}

#ifndef PL1_REF_EXPECT
#define PL1_REF_EXPECT 0x01010600u
#endif
#ifndef PL2_REF_EXPECT
#define PL2_REF_EXPECT 0x01010300u
#endif

#define SPI0_REF_PROVEN 0x01010A00u

static void fix(volatile uint32_t *b, uint32_t off, uint32_t mask, uint32_t want,
                const char *name, int verbose)
{
    uint32_t v = rd32(b, off);
    if ((v & mask) != (want & mask)) {
        wr32(b, off, (v & ~mask) | (want & mask));
        if (verbose) printf("  fix %-14s 0x%08X -> 0x%08X\n", name, v, rd32(b, off));
    } else if (verbose > 1) printf("  ok  %-14s 0x%08X\n", name, v);
}

int p1_ps_fixup(int verbose)
{
    volatile uint32_t *crl = p1_map(PS_CRL_APB, 0x1000);
    volatile uint32_t *afi;
    uint32_t r;

    if (verbose) printf("PS fix-ups\n");

    fix(crl, CRL_PL0_REF, 1u << 24, 1u << 24, "PL0_REF CLKACT", verbose);

    fix(crl, CRL_PL1_REF, 0x013F3F07u, PL1_REF_EXPECT, "PL1_REF", verbose);
    fix(crl, CRL_PL2_REF, 0x013F3F07u, PL2_REF_EXPECT, "PL2_REF", verbose);
    fix(crl, CRL_SPI0_REF, 0xFFFFFFFFu, SPI0_REF_PROVEN, "SPI0_REF", verbose);

    r = rd32(crl, CRL_RST_LPD_IOU2);
    if (r & ((1u << 3) | (1u << 18))) {
        wr32(crl, CRL_RST_LPD_IOU2, r & ~((1u << 3) | (1u << 18)));
        if (verbose) printf("  fix RST_LPD_IOU2  0x%08X -> 0x%08X\n", r, rd32(crl, CRL_RST_LPD_IOU2));
    }

    {
        static const uint32_t afifm[3] = { 0xFD380000u, 0xFD390000u, 0xFD3A0000u };
        static const char *nm[3][2] = { {"AFIFM2 RDCTRL", "AFIFM2 WRCTRL"},
                                        {"AFIFM3 RDCTRL", "AFIFM3 WRCTRL"},
                                        {"AFIFM4 RDCTRL", "AFIFM4 WRCTRL"} };
        int i;
        for (i = 0; i < 3; i++) {
            afi = p1_map(afifm[i], 0x1000);
            fix(afi, 0x000, 3u, 0u, nm[i][0], verbose);
            fix(afi, 0x014, 3u, 0u, nm[i][1], verbose);
            munmap((void *)afi, 0x1000);
        }
        afi = p1_map(0xFF419000u, 0x1000);
        fix(afi, 0x000, 0x300u, 0u, "LPD AFI_FS", verbose);
        munmap((void *)afi, 0x1000);
    }
    munmap((void *)crl, 0x1000);
    return 0;
}

struct p1_heap_alloc { uint64_t len; uint32_t fd; uint32_t fd_flags; uint64_t heap_flags; };
#define P1_HEAP_ALLOC _IOWR('H', 0x0, struct p1_heap_alloc)

static uint64_t va2pa(void *va)
{
    static int pm = -1;
    uint64_t e = 0;
    long ps = sysconf(_SC_PAGESIZE);
    if (pm < 0) pm = open("/proc/self/pagemap", O_RDONLY);
    if (pm < 0) return 0;
    if (pread(pm, &e, 8, ((uintptr_t)va / ps) * 8) != 8) return 0;
    if (!(e >> 63)) return 0;
    return (e & ((1ull << 55) - 1)) * ps + ((uintptr_t)va % ps);
}

static int check_contig(struct p1_buf *b)
{
    long ps = sysconf(_SC_PAGESIZE);
    size_t o;
    b->pa = va2pa(b->va);
    if (!b->pa) { fprintf(stderr, "pagemap gave no PFN (run as root)\n"); return -1; }
    for (o = ps; o < b->len; o += ps)
        if (va2pa((char *)b->va + o) != b->pa + o) {
            fprintf(stderr, "buffer not contiguous at +0x%zx\n", o); return -1;
        }
    if (b->pa + b->len > 0x100000000ull) {
        fprintf(stderr, "buffer at 0x%llx is above 4 GB; the DMAs are 32-bit\n",
                (unsigned long long)b->pa); return -1;
    }
    return 0;
}

#define P1_MAGIC 0x50314D43414D4121ull
static int find_by_token(struct p1_buf *b)
{
    uint64_t base = 0x6FE00000ull, size = 0x10000000ull, token, pa = 0;
    const char *env = getenv("P1_CMA");
    size_t i, pg = 4096, np = b->len / 4096;
    volatile uint64_t *w;
    char *win;
    int mfd;

    if (env) { char *c; base = strtoull(env, &c, 0); if (*c == ',') size = strtoull(c + 1, NULL, 0); }
    token = ((uint64_t)time(NULL) << 32) ^ ((uint64_t)getpid() << 16) ^ (uint64_t)(uintptr_t)b->va;
    for (i = 0; i < np; i++) {
        uint64_t *p = (uint64_t *)((char *)b->va + i * pg);
        p[0] = P1_MAGIC; p[1] = token; p[2] = i;
    }
    p1_buf_clean(b, 0, b->len);
    if ((mfd = open("/dev/mem", O_RDONLY)) < 0) { perror("/dev/mem"); return -1; }
    win = mmap(NULL, size, PROT_READ, MAP_SHARED, mfd, (off_t)base);
    close(mfd);
    if (win == MAP_FAILED) { perror("mmap CMA window"); return -1; }
    for (i = 0; i + b->len <= size; i += pg) {
        w = (volatile uint64_t *)(win + i);
        if (w[0] == P1_MAGIC && w[1] == token && w[2] == 0) { pa = base + i; break; }
    }
    if (pa)
        for (i = 0; i < np; i++) {
            w = (volatile uint64_t *)(win + (pa - base) + i * pg);
            if (w[0] != P1_MAGIC || w[1] != token || w[2] != i) {
                fprintf(stderr, "buffer not contiguous at page %zu\n", i); pa = 0; break;
            }
        }
    munmap(win, size);
    if (!pa) { fprintf(stderr, "buffer not found in the CMA window 0x%llx+0x%llx\n",
                       (unsigned long long)base, (unsigned long long)size); return -1; }
    b->pa = pa;
    memset(b->va, 0, b->len);
    p1_buf_clean(b, 0, b->len);
    return 0;
}

static int alloc_phys(struct p1_buf *b, size_t len, uint64_t pa)
{
    b->va = (void *)p1_map((uint32_t)pa, len);
    b->pa = pa; b->len = len; b->uncached = 1; b->fd = -1;
    return 0;
}

static int alloc_heap(struct p1_buf *b, size_t len)
{
    static const char *heaps[] = { "/dev/dma_heap/linux,cma", "/dev/dma_heap/reserved",
                                   "/dev/dma_heap/default_cma_region", NULL };
    int i, hf;
    for (i = 0; heaps[i]; i++) {
        struct p1_heap_alloc a = { len, 0, O_RDWR | O_CLOEXEC, 0 };
        if ((hf = open(heaps[i], O_RDWR)) < 0) continue;
        if (ioctl(hf, P1_HEAP_ALLOC, &a) < 0) { close(hf); continue; }
        close(hf);
        b->va = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, a.fd, 0);
        if (b->va == MAP_FAILED) { close(a.fd); continue; }
        b->len = len; b->uncached = 0; b->fd = a.fd;
        memset(b->va, 0, len);
        if (va2pa(b->va) && check_contig(b) == 0) { printf("buffer: %s pa 0x%08llx len %zu\n", heaps[i],
                                           (unsigned long long)b->pa, len); return 0; }
        if (find_by_token(b) == 0) { printf("buffer: %s pa 0x%08llx len %zu (token scan, contiguous)\n",
                                            heaps[i], (unsigned long long)b->pa, len); return 0; }
        munmap(b->va, len); close(a.fd);
    }
    return -1;
}

static int alloc_huge(struct p1_buf *b, size_t len)
{
    if (len > (2u << 20)) return -1;
    b->va = mmap(NULL, 2u << 20, PROT_READ | PROT_WRITE,
                 MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_POPULATE, -1, 0);
    if (b->va == MAP_FAILED) return -1;
    mlock(b->va, 2u << 20);
    b->len = len; b->uncached = 0; b->fd = -1;
    memset(b->va, 0, len);
    if (check_contig(b)) { munmap(b->va, 2u << 20); return -1; }
    printf("buffer: huge page pa 0x%08llx len %zu\n", (unsigned long long)b->pa, len);
    return 0;
}

int p1_buf_alloc(struct p1_buf *b, size_t len, const char *how)
{
    char tmp[128], *tok, *save = NULL;
    len = (len + 4095) & ~(size_t)4095;
    snprintf(tmp, sizeof tmp, "%s", how ? how : "heap,huge");
    for (tok = strtok_r(tmp, ",", &save); tok; tok = strtok_r(NULL, ",", &save)) {
        if (!strncmp(tok, "phys:", 5)) return alloc_phys(b, len, strtoull(tok + 5, NULL, 0));
        if (!strcmp(tok, "heap") && alloc_heap(b, len) == 0) return 0;
        if (!strcmp(tok, "huge") && alloc_huge(b, len) == 0) return 0;
    }
    fprintf(stderr, "no DMA buffer of %zu bytes (tried %s); see /proc/iomem for a phys: region\n",
            len, how ? how : "heap,huge");
    return -1;
}

static unsigned dline(void)
{
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    return 4u << ((ctr >> 16) & 0xF);
}

void p1_buf_clean(struct p1_buf *b, size_t off, size_t len)
{
    uintptr_t a, e, L = dline();
    if (b->uncached) { __asm__ volatile("dsb sy" ::: "memory"); return; }
    a = ((uintptr_t)b->va + off) & ~(L - 1);
    e = (uintptr_t)b->va + off + len;
    for (; a < e; a += L) __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

void p1_buf_invalidate(struct p1_buf *b, size_t off, size_t len)
{
    uintptr_t a, e, L = dline();
    if (b->uncached) { __asm__ volatile("dsb sy" ::: "memory"); return; }
    a = ((uintptr_t)b->va + off) & ~(L - 1);
    e = (uintptr_t)b->va + off + len;
    for (; a < e; a += L) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

int dmac_check(volatile uint32_t *d, const char *name)
{
    uint32_t id = rd32(d, DMAC_ID), ver = rd32(d, DMAC_VERSION);
    printf("%-9s DMAC id 0x%08X version %u.%u.%c\n", name, id, ver >> 16, (ver >> 8) & 0xFF, ver & 0xFF);
    return id == 0x444D4143u ? 0 : -1;
}

void dmac_reset(volatile uint32_t *d)
{
    wr32(d, DMAC_CONTROL, 0);
    sleep_us(100);
    wr32(d, DMAC_IRQ_PENDING, 0x3);
    wr32(d, DMAC_CONTROL, 1);
}

int dmac_submit(volatile uint32_t *d, uint64_t src, uint64_t dst, uint32_t len, int cyclic)
{
    double t0 = now_s();
    int id;
    while (rd32(d, DMAC_SUBMIT) & 1)
        if (now_s() - t0 > 1.0) { fprintf(stderr, "dmac: request queue full\n"); return -1; }
    id = (int)rd32(d, DMAC_TRANSFER_ID);
    wr32(d, DMAC_FLAGS, cyclic ? 1u : 0u);
    wr32(d, DMAC_SRC_ADDR, (uint32_t)src);
    wr32(d, DMAC_DEST_ADDR, (uint32_t)dst);
    wr32(d, DMAC_X_LEN, len - 1);
    wr32(d, DMAC_Y_LEN, 0);
    wr32(d, DMAC_SUBMIT, 1);
    return id;
}

int dmac_done(volatile uint32_t *d, int id)
{
    return (int)((rd32(d, DMAC_DONE) >> id) & 1u);
}
