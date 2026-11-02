/*
 * RA4M1 I2C master (IIC, for Wire) and SPI master (for the SPI library).
 *
 * The bits are clocked by the simulator outside: a bus step is a call over the
 * link that waits for the answer, and the guest's clock then moves on by the
 * time the step took. The I2C steps run from a short timer, not inside the
 * register access: the interrupt code must have returned before the next
 * interrupt of the same line, as on the chip, where the next event is a whole
 * byte later. Polled SPI runs inside the register access.
 *
 * Not modelled: I2C slave mode, 10-bit addresses, arbitration, clock timeouts;
 * SPI slave mode, hardware SSL pins, parity, and interrupts other than RXI / TXI.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"
#include "r4link.h"

#define PFS_PMR     (1u << 16)
#define PSEL_SPI    6
#define PSEL_IIC    7

/* ---- I2C ---- */

#define ICCR1       0x00
#define ICCR2       0x01
#define ICMR1       0x02
#define ICMR2       0x03
#define ICFER       0x05
#define ICSER       0x06
#define ICIER       0x07
#define ICSR2       0x09
#define ICBRL       0x10
#define ICBRH       0x11
#define ICDRT       0x12
#define ICDRR       0x13

#define CR1_IICRST  0x40
#define CR2_BBSY    0x80
#define CR2_MST     0x40
#define CR2_TRS     0x20
#define CR2_SP      0x08
#define CR2_RS      0x04
#define CR2_ST      0x02
#define SR2_TDRE    0x80
#define SR2_TEND    0x40
#define SR2_RDRF    0x20
#define SR2_NACKF   0x10
#define SR2_STOP    0x08
#define SR2_START   0x04
#define SR2_AL      0x02
#define SR2_TMOF    0x01
#define IE_TIE      0x80
#define IE_TEIE     0x40
#define IE_RIE      0x20
#define SR2_ERRS    (SR2_NACKF | SR2_STOP | SR2_START | SR2_AL | SR2_TMOF)

/* ICIER bits 0-4 enable the ICSR2 flags in a different order */
static uint8_t eri_flags(uint8_t ie)
{
    return ((ie & 0x10) ? SR2_NACKF : 0) | ((ie & 0x08) ? SR2_STOP : 0) |
           ((ie & 0x04) ? SR2_START : 0) | ((ie & 0x02) ? SR2_AL : 0) |
           ((ie & 0x01) ? SR2_TMOF : 0);
}

enum { OP_NONE, OP_START, OP_ADDR, OP_WRITE, OP_READ };

#define IIC_STEP_NS 10000   /* the interrupt code has returned by then */
#define EV_IIC(ch, n) ((ch) ? 58 + (n) : 53 + (n))  /* n: 0 RXI 1 TXI 2 TEI 3 ERI */

static void iic_events(RA4M1Iic *c, uint8_t flags)
{
    uint8_t ie = c->regs[ICIER];

    if ((flags & SR2_RDRF) && (ie & IE_RIE)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 0));
    }
    if ((flags & SR2_TDRE) && (ie & IE_TIE)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 1));
    }
    if ((flags & SR2_TEND) && (ie & IE_TEIE)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 2));
    }
    if (flags & eri_flags(ie)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 3));
    }
}

static void iic_set(RA4M1Iic *c, uint8_t flags)
{
    uint8_t rising = flags & ~c->regs[ICSR2];

    c->regs[ICSR2] |= flags;
    iic_events(c, rising);
}

/* The chip's SCL / SDA pins on this board: only IIC1 on P100 / P101 (A5 / A4) */
static bool iic_pins_ok(RA4M1 *s, int ch)
{
    uint32_t scl = s->port[1].pfs[0], sda = s->port[1].pfs[1];

    return ch == 1 && (scl & PFS_PMR) && (sda & PFS_PMR) &&
           ((scl >> 24) & 0x1F) == PSEL_IIC && ((sda >> 24) & 0x1F) == PSEL_IIC;
}

static uint32_t iic_hz(RA4M1Iic *c)
{
    uint64_t base = ra4m1_pclk_hz(c->s, 'B') >> ((c->regs[ICMR1] >> 4) & 7);
    uint32_t n = (c->regs[ICBRH] & 0x1F) + (c->regs[ICBRL] & 0x1F) + 2;

    return base / n;
}

/* One step on the wires. No pins on this board: nobody answers, as with no device. */
static uint32_t iic_call(RA4M1Iic *c, int op, uint32_t data)
{
    if (!iic_pins_ok(c->s, c->ch)) {
        return op == 6 ? 0xFF : 1;
    }
    if (!c->owned) {
        c->owned = true;
        ra4m1_out_buspins(c->s, c->ch, 1 * 16 + 0, 1 * 16 + 1, -1, 0);
    }
    return ra4m1_bus_call(E32_EV_I2C, c->ch, op | (data << 8), iic_hz(c));
}

static void iic_after_stop(RA4M1Iic *c)
{
    c->regs[ICCR2] &= ~(CR2_BBSY | CR2_MST | CR2_TRS | CR2_SP);
    c->regs[ICSR2] &= ~(SR2_TDRE | SR2_TEND);
    c->reading = false;
    c->addr_phase = false;
}

static void iic_step(void *opaque)
{
    RA4M1Iic *c = opaque;
    int op = c->op;
    uint32_t r;

    c->op = OP_NONE;
    switch (op) {
    case OP_START:
        c->regs[ICCR2] &= ~(CR2_ST | CR2_RS);
        c->regs[ICCR2] |= CR2_BBSY | CR2_MST | CR2_TRS;
        c->regs[ICSR2] &= ~(SR2_TEND | SR2_RDRF);
        c->addr_phase = true;
        c->reading = false;
        iic_set(c, SR2_START | SR2_TDRE);
        break;
    case OP_ADDR:
        /* The address goes out with the START: 0 START + read, 1 START + write */
        r = iic_call(c, (c->tx & 1) ? 0 : 1, c->tx >> 1);
        c->addr_phase = false;
        if (r & 1) {
            iic_set(c, SR2_NACKF);
        } else if (c->tx & 1) {
            c->regs[ICCR2] &= ~CR2_TRS;
            c->reading = true;
            c->rx = 0xFF;           /* the first read of ICDRR is a dummy */
            iic_set(c, SR2_RDRF);
        } else {
            iic_set(c, SR2_TDRE | SR2_TEND);
        }
        break;
    case OP_WRITE:
        r = iic_call(c, 5, c->tx);
        iic_set(c, (r & 1) ? SR2_NACKF : (SR2_TDRE | SR2_TEND));
        break;
    case OP_READ:
        /* ACK or NACK follows from the next step (model: last byte before STOP = NACK) */
        c->rx = iic_call(c, 6, 0);
        iic_set(c, SR2_RDRF);
        break;
    }
    if (c->stop_req && c->op == OP_NONE) {
        c->stop_req = false;
        if (c->regs[ICCR2] & CR2_MST) {
            iic_call(c, 3, 0);
        }
        iic_after_stop(c);
        iic_set(c, SR2_STOP);
    }
}

static void iic_arm(RA4M1Iic *c, int op)
{
    c->op = op;
    timer_mod(c->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + IIC_STEP_NS);
}

static uint32_t iic_read8(RA4M1Iic *c, uint32_t ofs)
{
    uint8_t v;

    switch (ofs) {
    case ICCR1:
        return c->regs[ICCR1] | 0x0F;   /* SCL and SDA read high when idle */
    case ICDRR:
        v = c->rx;
        c->regs[ICSR2] &= ~SR2_RDRF;
        /* Reading the byte starts the next one, unless a STOP or START was asked */
        if (c->reading && c->op == OP_NONE && !c->stop_req &&
            !(c->regs[ICCR2] & (CR2_SP | CR2_RS | CR2_ST))) {
            iic_arm(c, OP_READ);
        }
        return v;
    default:
        return c->regs[ofs];
    }
}

static void iic_write8(RA4M1Iic *c, uint32_t ofs, uint8_t v)
{
    switch (ofs) {
    case ICCR1:
        c->regs[ICCR1] = v;
        if (v & CR1_IICRST) {           /* internal reset: bus state and flags */
            timer_del(c->timer);
            c->op = OP_NONE;
            c->stop_req = false;
            c->regs[ICCR2] = 0;
            c->regs[ICSR2] = 0;
            c->reading = false;
            c->addr_phase = false;
        }
        break;
    case ICCR2:
        if (v & (CR2_ST | CR2_RS)) {
            c->regs[ICCR2] |= v & (CR2_ST | CR2_RS);
            iic_arm(c, OP_START);
        }
        if (v & CR2_SP) {
            c->regs[ICCR2] |= CR2_SP;
            c->stop_req = true;
            if (c->op == OP_NONE) {
                iic_arm(c, OP_NONE);
            }
        }
        break;
    case ICIER: {
        uint8_t old = c->regs[ICIER];
        uint8_t now = v & ~old;         /* newly enabled */

        c->regs[ICIER] = v;
        /* Newly enabled and the flag is already up */
        c->regs[ICIER] = now;
        iic_events(c, c->regs[ICSR2]);
        c->regs[ICIER] = v;
        break;
    }
    case ICSR2:                         /* flags are cleared by writing 0 */
        c->regs[ICSR2] &= v | SR2_TDRE;
        break;
    case ICDRT:
        c->regs[ICDRT] = v;
        c->tx = v;
        c->regs[ICSR2] &= ~(SR2_TDRE | SR2_TEND);
        iic_arm(c, c->addr_phase ? OP_ADDR : OP_WRITE);
        break;
    case ICDRR:
        break;
    default:
        c->regs[ofs] = v;
        break;
    }
}

static uint32_t iic_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    uint32_t v = 0;
    unsigned i;

    for (i = 0; i < size; i++) {
        v |= iic_read8(dev, ofs + i) << (8 * i);
    }
    return v;
}

static void iic_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    unsigned i;

    for (i = 0; i < size; i++) {
        iic_write8(dev, ofs + i, v >> (8 * i));
    }
}

static void iic_reset(RA4M1Iic *c)
{
    timer_del(c->timer);
    c->op = OP_NONE;
    c->stop_req = false;
    c->reading = false;
    c->addr_phase = false;
    memset(c->regs, 0, sizeof(c->regs));
    c->regs[ICCR1] = 0x1F;
    c->regs[ICMR1] = 0x08;
    c->regs[ICMR2] = 0x06;
    c->regs[ICFER] = 0x72;
    c->regs[ICSER] = 0x09;
    c->regs[ICBRL] = 0xFF;
    c->regs[ICBRH] = 0xFF;
    c->regs[ICDRR] = 0xFF;
}

/* ---- SPI ---- */

#define SPCR        0x00
#define SPSR        0x03
#define SPDR        0x04
#define SPBR        0x0A
#define SPCMD0      0x10
#define SPDCR2      0x20

#define SPCR_SPRIE  0x80
#define SPCR_SPE    0x40
#define SPCR_SPTIE  0x20
#define SPCR_MSTR   0x08
#define SPSR_SPRF   0x80
#define SPSR_SPTEF  0x20
#define EV_SPI_RXI  173
#define EV_SPI_TXI  174

/* SPI0 on this board: RSPCK P102 (D13), MOSI P411 (D11), MISO P410 (D12) */
static bool spi_pins_ok(RA4M1 *s)
{
    static const uint8_t pins[3][2] = { { 1, 2 }, { 4, 11 }, { 4, 10 } };
    int i;

    for (i = 0; i < 3; i++) {
        uint32_t pfs = s->port[pins[i][0]].pfs[pins[i][1]];

        if (!(pfs & PFS_PMR) || ((pfs >> 24) & 0x1F) != PSEL_SPI) {
            return false;
        }
    }
    return true;
}

static uint16_t spi_cmd(RA4M1Spi *c)
{
    return lduw_le_p(c->regs + SPCMD0);
}

/* Give the pins to the model; the clock pin must rest at the idle level of the mode */
static void spi_own(RA4M1 *s, RA4M1Spi *c)
{
    int idle = (spi_cmd(c) >> 1) & 1;

    if (!(c->regs[SPCR] & SPCR_SPE) || !spi_pins_ok(s)) {
        return;
    }
    if (!c->owned || c->idle != idle) {
        c->owned = true;
        c->idle = idle;
        ra4m1_out_buspins(s, 2, 1 * 16 + 2, 4 * 16 + 11, 4 * 16 + 10, idle);
    }
}

/* Bits of one transfer from SPB */
static int spi_bytes(uint16_t cmd)
{
    int spb = (cmd >> 8) & 0xF;

    if (spb >= 4 && spb <= 7) {
        return 1;
    }
    if (spb >= 8) {
        return 2;       /* 9 to 16 bits */
    }
    return spb == 1 ? 3 : 4;    /* 0 and 1: 20 and 24 bits, 2 and 3: 32 bits */
}

static uint32_t spi_khz(RA4M1 *s, RA4M1Spi *c)
{
    uint64_t pclka = ra4m1_pclk_hz(s, 'A');
    int brdv = (spi_cmd(c) >> 2) & 3;

    return pclka / (2 * (c->regs[SPBR] + 1u) * (1u << brdv)) / 1000;
}

static void spi_transfer(RA4M1 *s, RA4M1Spi *c, uint32_t v)
{
    uint16_t cmd = spi_cmd(c);
    int n = spi_bytes(cmd), i;
    bool lsb = (cmd >> 12) & 1, swap = (c->regs[SPDCR2] & 1) && n == 4;
    uint32_t mode = (cmd & 1) << 1 | ((cmd >> 1) & 1) | (uint32_t)lsb << 2;
    uint32_t in = 0;

    if (!(c->regs[SPCR] & SPCR_SPE)) {
        return;
    }
    spi_own(s, c);
    if (swap) {
        v = bswap32(v);
    }
    for (i = 0; i < n; i++) {
        int sh = lsb ? 8 * i : 8 * (n - 1 - i);
        uint32_t b = (v >> sh) & 0xFF, r = 0xFF;

        if (c->owned) {
            r = ra4m1_bus_call(E32_EV_SPI, 0, 0 | (b << 8),
                               mode | (spi_khz(s, c) << 8));
        }
        in |= (r & 0xFF) << sh;
    }
    if (c->rx_count == ARRAY_SIZE(c->rxq)) {    /* overrun: the oldest goes */
        c->rx_head = (c->rx_head + 1) % ARRAY_SIZE(c->rxq);
        c->rx_count--;
    }
    c->rxq[(c->rx_head + c->rx_count++) % ARRAY_SIZE(c->rxq)] =
        swap ? bswap32(in) : in;
    c->regs[SPSR] |= SPSR_SPRF | SPSR_SPTEF;
    if (c->regs[SPCR] & SPCR_SPRIE) {
        ra4m1_event(s, EV_SPI_RXI);
    }
    if (c->regs[SPCR] & SPCR_SPTIE) {
        ra4m1_event(s, EV_SPI_TXI);
    }
}

static uint32_t spi_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    RA4M1Spi *c = dev;

    if (ofs >= SPDR && ofs < SPDR + 4) {
        uint32_t v = c->rxq[c->rx_head];

        if (ofs == SPDR && c->rx_count) {
            c->rx_head = (c->rx_head + 1) % ARRAY_SIZE(c->rxq);
            if (--c->rx_count == 0) {
                c->regs[SPSR] &= ~SPSR_SPRF;
            }
        }
        return (v >> (8 * (ofs - SPDR))) &
               (size == 4 ? 0xFFFFFFFFu : (1u << (8 * size)) - 1);
    }
    return ldn_le_p(c->regs + ofs, size);
}

static void spi_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    RA4M1Spi *c = dev;

    if (ofs >= SPDR && ofs < SPDR + 4) {
        spi_transfer(s, c, v);
        return;
    }
    if (ofs == SPSR && size == 1) {
        c->regs[SPSR] &= v | SPSR_SPTEF;    /* flags are cleared by writing 0 */
        return;
    }
    stn_le_p(c->regs + ofs, size, v);
    spi_own(s, c);
}

static void spi_reset(RA4M1Spi *c)
{
    memset(c->regs, 0, sizeof(c->regs));
    c->regs[SPSR] = SPSR_SPTEF;
    c->rx_head = c->rx_count = 0;
}

/* ---- Both ---- */

/* PFS changed: a bus may have lost its pins */
void ra4m1_bus_pins_changed(RA4M1 *s)
{
    int i;

    for (i = 0; i < 2; i++) {
        if (s->iic[i].owned && !iic_pins_ok(s, i)) {
            s->iic[i].owned = false;
            ra4m1_out_buspins(s, i, -1, -1, -1, 0);
        }
    }
    if (s->spi.owned && !spi_pins_ok(s)) {
        s->spi.owned = false;
        ra4m1_out_buspins(s, 2, -1, -1, -1, 0);
    }
}

void ra4m1_bus_reset(RA4M1 *s)
{
    int i;

    for (i = 0; i < 2; i++) {
        if (s->iic[i].owned) {
            s->iic[i].owned = false;
            ra4m1_out_buspins(s, i, -1, -1, -1, 0);
        }
        iic_reset(&s->iic[i]);
    }
    if (s->spi.owned) {
        s->spi.owned = false;
        ra4m1_out_buspins(s, 2, -1, -1, -1, 0);
    }
    spi_reset(&s->spi);
}

void ra4m1_bus_init(RA4M1 *s)
{
    int i;

    for (i = 0; i < 2; i++) {
        s->iic[i].s = s;
        s->iic[i].ch = i;
        s->iic[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, iic_step, &s->iic[i]);
        ra4m1_add_block(s, 0x40053000 + i * 0x100, 0x18, iic_read, iic_write,
                        &s->iic[i]);
    }
    ra4m1_add_block(s, 0x40072000, 0x40, spi_read, spi_write, &s->spi);
}
