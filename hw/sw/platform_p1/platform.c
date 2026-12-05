/* platform.c -- no-OS AD9361 platform layer using the processing system SPI and GPIO directly.
 * fh-interception-node: Real-Time Interception of Frequency-Hopping Drone Control Links.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <errno.h>
#include <fcntl.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include "../util.h"
#include "parameters.h"
#include "platform.h"
#include "adc_core.h"
#include "dac_core.h"

#define SPI_CR   0x00
#define SPI_ISR  0x04
#define SPI_EN   0x14
#define SPI_TXD  0x1C
#define SPI_RXD  0x20
#define ISR_RXNE (1u << 4)

static volatile uint32_t *spi_regs, *gpio_regs;

static volatile uint32_t *map_phys(uint32_t pa, size_t len)
{
    static int fd = -1;
    void *p;
    if (fd < 0 && (fd = open("/dev/mem", O_RDWR | O_SYNC)) < 0) return NULL;
    p = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, pa);
    return p == MAP_FAILED ? NULL : (volatile uint32_t *)p;
}

static inline uint32_t R(volatile uint32_t *b, uint32_t o) { return b[o >> 2]; }
static inline void W(volatile uint32_t *b, uint32_t o, uint32_t v) { b[o >> 2] = v; }

static double tnow(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + 1e-9 * t.tv_nsec;
}

int32_t spi_init(uint32_t device_id, uint8_t clk_pha, uint8_t clk_pol)
{
    (void)device_id; (void)clk_pha; (void)clk_pol;
    if (!spi_regs) spi_regs = map_phys(PS_SPI0_PHYS, 0x1000);
    if (!spi_regs) { printf("%s: cannot map SPI0\n", __func__); return -1; }
    W(spi_regs, SPI_EN, 0);
    return 0;
}

int spi_write_then_read(struct spi_device *spi,
        const unsigned char *txbuf, unsigned n_tx,
        unsigned char *rxbuf, unsigned n_rx)
{
    const uint32_t crb = 0x1u | (1u << 2) | (7u << 3) | (1u << 14) | (1u << 15) | (1u << 17);
    unsigned n = n_tx + n_rx, i, got = 0;
    double t0;
    (void)spi;
    if (!spi_regs || n == 0 || n > 120) return -EINVAL;

    W(spi_regs, SPI_EN, 0);
    W(spi_regs, SPI_CR, crb | (0xFu << 10));
    for (i = 0; i < 256 && (R(spi_regs, SPI_ISR) & ISR_RXNE); i++) (void)R(spi_regs, SPI_RXD);
    W(spi_regs, SPI_ISR, 0x7F);
    W(spi_regs, SPI_EN, 1);
    W(spi_regs, SPI_CR, crb | (0xEu << 10));
    for (i = 0; i < n; i++) W(spi_regs, SPI_TXD, i < n_tx ? txbuf[i] : 0x00);
    W(spi_regs, SPI_CR, crb | (0xEu << 10) | (1u << 16));

    t0 = tnow();
    while (got < n) {
        if (R(spi_regs, SPI_ISR) & ISR_RXNE) {
            uint8_t b = (uint8_t)R(spi_regs, SPI_RXD);
            if (got >= n_tx && rxbuf) rxbuf[got - n_tx] = b;
            got++;
        } else if (tnow() - t0 > 0.05) {
            W(spi_regs, SPI_CR, crb | (0xFu << 10));
            W(spi_regs, SPI_EN, 0);
            printf("%s: timeout, %u of %u bytes\n", __func__, got, n);
            return -EIO;
        }
    }
    W(spi_regs, SPI_CR, crb | (0xFu << 10));
    W(spi_regs, SPI_EN, 0);
    return 0;
}

static void pin_bank(unsigned pin, unsigned *bank, unsigned *bit)
{
    if (pin < 78) { *bank = pin / 26; *bit = pin % 26; }
    else          { *bank = 3 + (pin - 78) / 32; *bit = (pin - 78) % 32; }
}

void gpio_init(uint32_t device_id)
{
    (void)device_id;
    if (!gpio_regs) gpio_regs = map_phys(PS_GPIO_PHYS, 0x1000);
    if (!gpio_regs) printf("%s: cannot map GPIO\n", __func__);
}

void gpio_direction(uint16_t pin, uint8_t direction)
{
    unsigned bank, bit;
    uint32_t m;
    if (!gpio_regs) gpio_init(0);
    if (!gpio_regs) return;
    pin_bank(pin, &bank, &bit);
    m = 1u << bit;
    if (direction) {
        W(gpio_regs, 0x204 + 0x40 * bank, R(gpio_regs, 0x204 + 0x40 * bank) | m);
        W(gpio_regs, 0x208 + 0x40 * bank, R(gpio_regs, 0x208 + 0x40 * bank) | m);
    } else {
        W(gpio_regs, 0x208 + 0x40 * bank, R(gpio_regs, 0x208 + 0x40 * bank) & ~m);
        W(gpio_regs, 0x204 + 0x40 * bank, R(gpio_regs, 0x204 + 0x40 * bank) & ~m);
    }
}

bool gpio_is_valid(int number)
{
    return number >= 0;
}

void gpio_data(uint16_t pin, uint8_t data)
{
    unsigned bank, bit;
    if (!gpio_regs) gpio_init(0);
    if (!gpio_regs) return;
    pin_bank(pin, &bank, &bit);

    if (bit < 16)
        W(gpio_regs, 0x000 + 8 * bank, ((~(1u << bit) & 0xFFFFu) << 16) | ((data ? 1u : 0u) << bit));
    else
        W(gpio_regs, 0x004 + 8 * bank, ((~(1u << (bit - 16)) & 0xFFFFu) << 16) | ((data ? 1u : 0u) << (bit - 16)));
}

void gpio_set_value(unsigned gpio, int value)
{
    gpio_data(gpio, value);
}

uint32_t gpio_ctrl_out(void)
{
    if (!gpio_regs) gpio_init(0);
    return gpio_regs ? (R(gpio_regs, 0x060 + 4 * 4) & 0xFFu) : 0xFFFFFFFFu;
}

static void nsleep_us(unsigned long us)
{
    struct timespec t = { us / 1000000ul, (long)(us % 1000000ul) * 1000L };
    while (nanosleep(&t, &t) && errno == EINTR) ;
}

void udelay(unsigned long usecs)
{
    nsleep_us(usecs);
}

void mdelay(unsigned long msecs)
{
    nsleep_us(msecs * 1000ul);
}

unsigned long msleep_interruptible(unsigned int msecs)
{
    nsleep_us(msecs * 1000ul);
    return 0;
}

void axiadc_init(struct ad9361_rf_phy *phy)
{
    adc_init(phy);
    dac_init(phy, DATA_SEL_DDS, 0);
}

int axiadc_post_setup(struct ad9361_rf_phy *phy)
{
    return ad9361_post_setup(phy);
}

unsigned int axiadc_read(struct axiadc_state *st, unsigned long reg)
{
    unsigned int val;
    adc_read(st->phy, reg, &val);
    return val;
}

void axiadc_write(struct axiadc_state *st, unsigned reg, unsigned val)
{
    adc_write(st->phy, reg, val);
}

int axiadc_set_pnsel(struct axiadc_state *st, int channel, enum adc_pn_sel sel)
{
    unsigned reg;
    uint32_t version = axiadc_read(st, 0x4000);

    if (PCORE_VERSION_MAJOR(version) > 7) {
        reg = axiadc_read(st, ADI_REG_CHAN_CNTRL_3(channel));
        reg &= ~ADI_ADC_PN_SEL(~0);
        reg |= ADI_ADC_PN_SEL(sel);
        axiadc_write(st, ADI_REG_CHAN_CNTRL_3(channel), reg);
    } else {
        reg = axiadc_read(st, ADI_REG_CHAN_CNTRL(channel));
        if (sel == ADC_PN_CUSTOM) {
            reg |= ADI_PN_SEL;
        } else if (sel == ADC_PN9) {
            reg &= ~ADI_PN23_TYPE;
            reg &= ~ADI_PN_SEL;
        } else {
            reg |= ADI_PN23_TYPE;
            reg &= ~ADI_PN_SEL;
        }
        axiadc_write(st, ADI_REG_CHAN_CNTRL(channel), reg);
    }
    return 0;
}

void axiadc_idelay_set(struct axiadc_state *st, unsigned lane, unsigned val)
{
    if (PCORE_VERSION_MAJOR(st->pcore_version) > 8) {
        axiadc_write(st, ADI_REG_DELAY(lane), val);
    } else {
        axiadc_write(st, ADI_REG_DELAY_CNTRL, 0);
        axiadc_write(st, ADI_REG_DELAY_CNTRL,
                ADI_DELAY_ADDRESS(lane) | ADI_DELAY_WDATA(val) | ADI_DELAY_SEL);
    }
}
