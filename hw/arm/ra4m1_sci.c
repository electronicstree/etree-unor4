/*
 * RA4M1 SCI in asynchronous mode (UART), channels 0, 1, 2 and 9.
 * Frame timing comes from the baud rate registers. FIFO mode (SCI0) and the
 * I2C / SPI modes of the SCI are not modelled yet.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"

#define SCR_TIE     0x80
#define SCR_RIE     0x40
#define SCR_TE      0x20
#define SCR_RE      0x10
#define SCR_TEIE    0x04
#define SSR_TDRE    0x80
#define SSR_RDRF    0x40
#define SSR_ORER    0x20
#define SSR_FER     0x10
#define SSR_PER     0x08
#define SSR_TEND    0x04
#define SSR_DR      0x01    /* FIFO mode: receive data ready */
#define FCR_FM      0x0001
#define FCR_RFRST   0x0002
#define FCR_TFRST   0x0004

/* Bits in one frame */
static int frame_bits(RA4M1Sci *c)
{
    int bits = 1 + 8 + 1;   /* start, data, stop */

    if (c->smr & 0x40) {
        bits -= 1;          /* CHR: 7 bits */
    }
    if (!(c->scmr & 0x10)) {
        bits += 1;          /* CHR1 = 0: 9 bits */
    }
    if (c->smr & 0x20) {
        bits += 1;          /* parity */
    }
    if (c->smr & 0x08) {
        bits += 1;          /* 2 stop bits */
    }
    return bits;
}

/* PCLKA clocks per bit x 256 (with the bit rate modulation) */
static uint64_t clocks_per_bit_256(RA4M1Sci *c)
{
    int n = c->smr & 3;
    int base;
    uint64_t div, m;

    /* Clocks per bit from SEMR: BGDM bit 6, ABCS bit 4, ABCSE bit 3 */
    if (c->semr & 0x08) {
        base = 12;
    } else if ((c->semr & 0x40) && (c->semr & 0x10)) {
        base = 8;
    } else if ((c->semr & 0x40) || (c->semr & 0x10)) {
        base = 16;
    } else {
        base = 32;
    }
    div = (uint64_t)base * (1u << (2 * n)) * (c->brr + 1ull);
    /* BRME bit 2: bit rate x M / 256 */
    m = (c->semr & 0x04) ? c->mddr : 256;
    if (m == 0) {
        m = 256;
    }
    return div * 65536 / m;
}

/* Length of one frame in ns */
static int64_t frame_ns(RA4M1Sci *c)
{
    uint64_t pclk = ra4m1_pclk_hz(c->s, 'A');

    return frame_bits(c) * clocks_per_bit_256(c) * 1000 / 256 * 1000000 / pclk;
}

static uint32_t sci_baud(RA4M1Sci *c)
{
    return ra4m1_pclk_hz(c->s, 'A') * 256 / clocks_per_bit_256(c);
}

static bool fifo_on(RA4M1Sci *c)
{
    return c->fcr & FCR_FM;
}

static int fifo_ttrg(RA4M1Sci *c)
{
    return (c->fcr >> 4) & 15;
}

/* FIFO mode: TDFE comes on when the TX FIFO holds TTRG bytes or fewer */
static void fifo_tx_level(RA4M1Sci *c)
{
    if (c->txn <= fifo_ttrg(c) && !(c->ssr & SSR_TDRE)) {
        c->ssr |= SSR_TDRE;
        if (c->scr & SCR_TIE) {
            ra4m1_event(c->s, c->ev_txi);
        }
    }
}

static void tx_load(RA4M1Sci *c)
{
    if (fifo_on(c)) {
        c->tsr = c->txq[0];
        c->txn--;
        memmove(c->txq, c->txq + 1, c->txn);
    } else {
        c->tsr = c->tdr;
        c->tdr_full = false;
        c->ssr |= SSR_TDRE;
    }
    c->tsr_busy = true;
    c->ssr &= ~SSR_TEND;
    timer_mod(c->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + frame_ns(c));
    if (c->ch == 1) {
        ra4m1_wifi_rx(c->s, c->tsr);    /* Serial2 goes to the Wi-Fi module */
    } else {
        ra4m1_out_uart(c->s, c->ch, c->tsr, sci_baud(c));
    }
    if (fifo_on(c)) {
        fifo_tx_level(c);
    } else if (c->scr & SCR_TIE) {
        ra4m1_event(c->s, c->ev_txi);
    }
}

/* FIFO mode: a byte written to FTDR */
static void fifo_tx_write(RA4M1Sci *c, uint8_t v)
{
    if (c->txn < 16) {
        c->txq[c->txn++] = v;
    }
    if (!c->tsr_busy) {
        tx_load(c);
    }
}

static void tx_done(void *opaque)
{
    RA4M1Sci *c = opaque;

    c->tsr_busy = false;
    if (fifo_on(c) ? c->txn > 0 : c->tdr_full) {
        tx_load(c);
    } else {
        c->ssr |= SSR_TEND;
        if (c->scr & SCR_TEIE) {
            ra4m1_event(c->s, c->ev_tei);
        }
    }
}

void ra4m1_sci_rx(RA4M1 *s, int ch, uint8_t byte)
{
    RA4M1Sci *c = &s->sci[ch];

    if (!(c->scr & SCR_RE)) {
        return;
    }
    if (fifo_on(c)) {
        if (c->rxn >= 16) {
            c->lsr |= 1;
            c->ssr |= SSR_ORER;
            if (c->scr & SCR_RIE) {
                ra4m1_event(s, c->ev_eri);
            }
            return;
        }
        /* RXI for every byte (the trigger level and the DR time-out are not modelled) */
        c->rxq[c->rxn++] = byte;
        c->ssr |= SSR_RDRF | SSR_DR;
        if (c->scr & SCR_RIE) {
            ra4m1_event(s, c->ev_rxi);
        }
        return;
    }
    if (c->ssr & SSR_RDRF) {
        c->ssr |= SSR_ORER;
        if (c->scr & SCR_RIE) {
            ra4m1_event(s, c->ev_eri);
        }
        return;
    }
    c->rdr = byte;
    c->ssr |= SSR_RDRF;
    if (c->scr & SCR_RIE) {
        ra4m1_event(s, c->ev_rxi);
    }
}

int64_t ra4m1_sci_frame_ns(RA4M1 *s, int ch)
{
    return frame_ns(&s->sci[ch]);
}

/* The receiver is on and its last byte has been read */
bool ra4m1_sci_rx_ready(RA4M1 *s, int ch)
{
    RA4M1Sci *c = &s->sci[ch];

    if (!(c->scr & SCR_RE)) {
        return false;
    }
    return fifo_on(c) ? c->rxn < 16 : !(c->ssr & SSR_RDRF);
}

static uint8_t fifo_rx_read(RA4M1Sci *c)
{
    uint8_t v = 0;

    if (c->rxn > 0) {
        v = c->rxq[0];
        c->rxn--;
        memmove(c->rxq, c->rxq + 1, c->rxn);
    }
    return v;
}

static void fcr_write(RA4M1Sci *c, uint16_t v)
{
    if (v & FCR_RFRST) {
        c->rxn = 0;
    }
    if (v & FCR_TFRST) {
        c->txn = 0;
    }
    c->fcr = v & ~(FCR_RFRST | FCR_TFRST);     /* the reset bits clear themselves */
    if (fifo_on(c) && c->txn <= fifo_ttrg(c)) {
        c->ssr |= SSR_TDRE;
    }
}

/* FIFO registers are 16 bits wide: their value is not split into bytes */
static bool fifo_read16(RA4M1Sci *c, uint32_t ofs, uint32_t *v)
{
    switch (ofs) {
    case 0x10:
        *v = fifo_rx_read(c);
        return true;
    case 0x14:
        *v = c->fcr;
        return true;
    case 0x16:
        *v = c->rxn | c->txn << 8;
        return true;
    case 0x18:
        *v = c->lsr;
        return true;
    }
    return false;
}

static bool fifo_write16(RA4M1Sci *c, uint32_t ofs, uint32_t v)
{
    switch (ofs) {
    case 0x0E:
        if (fifo_on(c)) {
            fifo_tx_write(c, v);
        }
        return true;
    case 0x14:
        fcr_write(c, v);
        return true;
    case 0x18:
        c->lsr &= v;
        return true;
    }
    return false;
}

static uint8_t sci_read8(RA4M1Sci *c, uint32_t ofs)
{
    switch (ofs) {
    case 0:
        return c->smr;
    case 1:
        return c->brr;
    case 2:
        return c->scr;
    case 3:
        return c->tdr;
    case 4:
        return c->ssr;
    case 5:
        c->ssr &= ~SSR_RDRF;
        return c->rdr;
    case 6:
        return c->scmr;
    case 7:
        return c->semr;
    case 0x11:
        return fifo_on(c) ? fifo_rx_read(c) : c->other[ofs];   /* FRDRL */
    case 0x12:
        return c->mddr;
    case 0x14:
        return c->fcr;
    case 0x15:
        return c->fcr >> 8;
    case 0x16:
        return c->rxn;
    case 0x17:
        return c->txn;
    case 0x18:
        return c->lsr;
    default:
        return c->other[ofs];
    }
}

static void sci_write8(RA4M1Sci *c, uint32_t ofs, uint8_t v)
{
    uint8_t old;

    switch (ofs) {
    case 0:
        c->smr = v;
        break;
    case 1:
        c->brr = v;
        break;
    case 2:
        old = c->scr;
        c->scr = v;
        if ((v & (SCR_TE | SCR_RE)) != (old & (SCR_TE | SCR_RE))) {
            ra4m1_out_uart_cfg(c->s, c->ch, (v & (SCR_TE | SCR_RE)) != 0,
                               sci_baud(c));
        }
        /*
         * TXI only when TE is switched on with TIE set. Setting TIE alone
         * gives no TXI: the FSP driver then writes the first byte itself.
         */
        if ((v & SCR_TE) && (v & SCR_TIE) && (c->ssr & SSR_TDRE) &&
            !(old & SCR_TE)) {
            ra4m1_event(c->s, c->ev_txi);
        } else if (fifo_on(c) && (v & SCR_TE) && (v & SCR_TIE) &&
                   !(old & SCR_TIE) && (c->ssr & SSR_TDRE)) {
            /* FIFO mode: TXI as long as TDFE and TIE are both on */
            ra4m1_event(c->s, c->ev_txi);
        }
        if ((v & SCR_TEIE) && !(old & SCR_TEIE) && (c->ssr & SSR_TEND) &&
            (v & SCR_TE)) {
            ra4m1_event(c->s, c->ev_tei);
        }
        if (!(v & SCR_TE) && (old & SCR_TE)) {
            /* Transmitter off: everything back to idle */
            timer_del(c->timer);
            c->tsr_busy = false;
            c->tdr_full = false;
            c->ssr |= SSR_TDRE | SSR_TEND;
        }
        break;
    case 3:
        c->tdr = v;
        c->ssr &= ~SSR_TDRE;
        c->tdr_full = true;
        if (!c->tsr_busy) {
            tx_load(c);
        }
        break;
    case 4:
        if (fifo_on(c)) {
            /* Flags cleared by writing 0, but only once their cause is gone */
            uint8_t clr = ~v & (SSR_TDRE | SSR_RDRF | SSR_ORER | SSR_FER |
                                SSR_PER | SSR_DR);

            if (c->txn <= fifo_ttrg(c)) {
                clr &= ~SSR_TDRE;
            }
            if (c->rxn > 0) {
                clr &= ~(SSR_RDRF | SSR_DR);
            }
            c->ssr &= ~clr;
            break;
        }
        /* Error flags and RDRF are cleared by writing 0 */
        c->ssr &= v | ~(SSR_ORER | SSR_FER | SSR_PER | SSR_RDRF);
        break;
    case 6:
        c->scmr = v;
        break;
    case 7:
        c->semr = v;
        break;
    case 0x0E:
        break;                      /* FTDRH: MPBT only */
    case 0x0F:
        if (fifo_on(c)) {
            fifo_tx_write(c, v);    /* FTDRL */
        }
        break;
    case 0x12:
        c->mddr = v;
        break;
    case 0x14:
        fcr_write(c, (c->fcr & 0xFF00) | v);
        break;
    case 0x15:
        fcr_write(c, (c->fcr & 0x00FF) | v << 8);
        break;
    case 0x18:
        c->lsr &= v;
        break;
    default:
        c->other[ofs] = v;
        break;
    }
}

static uint32_t sci_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    uint32_t v = 0;
    unsigned i;

    if (size == 2 && fifo_read16(dev, ofs, &v)) {
        return v;
    }
    for (i = 0; i < size; i++) {
        v |= (uint32_t)sci_read8(dev, ofs + i) << (8 * i);
    }
    return v;
}

static void sci_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    unsigned i;

    if (size == 2 && fifo_write16(dev, ofs, v)) {
        return;
    }
    for (i = 0; i < size; i++) {
        sci_write8(dev, ofs + i, v >> (8 * i));
    }
}

void ra4m1_sci_reset(RA4M1 *s)
{
    int i;

    for (i = 0; i < 10; i++) {
        RA4M1Sci *c = &s->sci[i];

        if (!c->timer) {
            continue;
        }
        timer_del(c->timer);
        c->smr = c->scr = c->tdr = c->rdr = c->semr = 0;
        c->brr = 0xFF;
        c->tdr = 0xFF;
        c->ssr = SSR_TDRE | SSR_TEND;
        c->scmr = 0xF2;
        c->mddr = 0xFF;
        c->tsr_busy = c->tdr_full = false;
        c->fcr = 0xF800;
        c->lsr = 0;
        c->txn = c->rxn = 0;
        memset(c->other, 0, sizeof(c->other));
    }
}

void ra4m1_sci_init(RA4M1 *s)
{
    /* Events: elc_defines.h. The RA4M1 has channels 0, 1, 2 and 9 only. */
    static const struct {
        int ch, rxi;
    } tab[] = { { 0, 152 }, { 1, 158 }, { 2, 163 }, { 9, 168 } };
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(tab); i++) {
        RA4M1Sci *c = &s->sci[tab[i].ch];

        c->s = s;
        c->ch = tab[i].ch;
        c->ev_rxi = tab[i].rxi;
        c->ev_txi = tab[i].rxi + 1;
        c->ev_tei = tab[i].rxi + 2;
        c->ev_eri = tab[i].rxi + 3;
        c->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, tx_done, c);
        ra4m1_add_block(s, 0x40070000 + tab[i].ch * 0x20, 0x20, sci_read,
                        sci_write, c);
    }
}
