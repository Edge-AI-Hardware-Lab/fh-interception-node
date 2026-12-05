/* p1hw.h -- register map and helper declarations for the node on the board.
 * fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.
 */

#ifndef P1HW_H
#define P1HW_H
#include <stdint.h>
#include <stddef.h>

#define P1_AD9361_BASE   0x99020000u
#define P1_ADCDMA_BASE   0x9C400000u
#define P1_DACDMA_BASE   0x9C420000u
#define P1_WRAP_BASE     0x9C440000u
#define P1_NODE_BASE     0x9C450000u
#define P1_REPDMA_BASE   0x9C460000u
#define P1_DESCDMA_BASE  0x9C470000u
#define P1_SYSID_BASE    0x85000000u

#define PS_CRL_APB       0xFF5E0000u
#define CRL_SPI0_REF     0x07C
#define CRL_PL0_REF      0x0C0
#define CRL_PL1_REF      0x0C4
#define CRL_PL2_REF      0x0C8
#define CRL_RST_LPD_IOU2 0x238
#define PS_GPIO_BASE     0xFF0A0000u
#define PS_SPI0_BASE     0xFF040000u

#define W_ID        0x000
#define W_CTRL      0x004
#define W_STATUS    0x008
#define W_CYC_LO    0x010
#define W_CYC_HI    0x014
#define W_SAMP_LO   0x018
#define W_SAMP_HI   0x01C
#define W_LIVE_OVF  0x020
#define W_REP_STARVE 0x024
#define W_PROBE_LO  0x028
#define W_PROBE_HI  0x02C
#define W_PROBE_T_LO 0x030
#define W_PROBE_T_HI 0x034
#define W_SNAP_ARM  0x040
#define W_RET_CTRL  0x044
#define W_RET_T0    0x048
#define W_RET_RISE  0x04C
#define W_RET_FALL  0x050
#define W_CTRL_OUT  0x054
#define W_DESC_CNT  0x058
#define W_SNAP(ch)  (0x400 + 4 * (ch))
#define P1HW_ID     0x50314857u

#define N_ID     0x00
#define N_CTRL   0x04
#define N_STAT   0x08
#define N_THR    0x0C
#define N_NFS    0x10
#define N_SEG    0x14
#define N_WIN    0x18
#define N_SCAN   0x1C
#define N_TRK    0x20
#define N_TRK2   0x24
#define N_CAL    0x28
#define N_CNT_DESC   0x2C
#define N_CNT_RETUNE 0x30
#define N_CNT_BLIND  0x34
#define N_CNT_FRAME  0x38
#define N_CNT_DROP   0x3C
#define N_ORC    0x40
#define P1CH_ID  0x50314348u

#define DMAC_VERSION      0x000
#define DMAC_ID           0x00C
#define DMAC_IRQ_PENDING  0x084
#define DMAC_CONTROL      0x400
#define DMAC_TRANSFER_ID  0x404
#define DMAC_SUBMIT       0x408
#define DMAC_FLAGS        0x40C
#define DMAC_DEST_ADDR    0x410
#define DMAC_SRC_ADDR     0x414
#define DMAC_X_LEN        0x418
#define DMAC_Y_LEN        0x41C
#define DMAC_DONE         0x428
#define DMAC_ACTIVE_ID    0x42C
#define DMAC_CUR_DEST     0x434
#define DMAC_CUR_SRC      0x438

struct p1_desc {
    uint32_t start;
    uint32_t end;
    int16_t  fc;
    uint16_t bw;
    uint32_t pkid;
    uint32_t cyc;
    uint32_t samp;
};

volatile uint32_t *p1_map(uint32_t phys, size_t len);
static inline uint32_t rd32(volatile uint32_t *b, uint32_t off) { return b[off >> 2]; }
static inline void wr32(volatile uint32_t *b, uint32_t off, uint32_t v) { b[off >> 2] = v; }

int p1_ps_fixup(int verbose);

struct p1_buf { void *va; uint64_t pa; size_t len; int uncached; int fd; };
int  p1_buf_alloc(struct p1_buf *b, size_t len, const char *how);
void p1_buf_clean(struct p1_buf *b, size_t off, size_t len);
void p1_buf_invalidate(struct p1_buf *b, size_t off, size_t len);

int  dmac_check(volatile uint32_t *d, const char *name);
void dmac_reset(volatile uint32_t *d);
int  dmac_submit(volatile uint32_t *d, uint64_t src, uint64_t dst, uint32_t len, int cyclic);
int  dmac_done(volatile uint32_t *d, int id);

double now_s(void);
void sleep_us(unsigned us);
uint64_t wrap_cycles(volatile uint32_t *w);
uint64_t wrap_samples(volatile uint32_t *w);

#endif
