/*
 * RA4M1 CAN controller, normal mailbox mode: 32 mailboxes, acceptance masks,
 * interrupts, error counters. The bits on the wire (stuffing, CRC, ACK, arbitration)
 * are done by the simulator outside: a frame goes out with E32_EV_CAN_TX, the
 * result comes back with E32_EV_CAN_DONE, other nodes' frames with E32_EV_CAN_RX.
 *
 * Not modelled: FIFO mailbox mode, transmit abort of a frame already handed over,
 * ID priority between waiting mailboxes (first asked goes first), the bus lock event.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"
#include "r4link.h"

#define MB(n)       (0x200 + 16 * (n))
#define MB_DL       4
#define MB_D        6
#define MB_TS       14
#define MKR(g)      (0x400 + 4 * (g))
#define MKIVLR      0x428
#define MIER        0x42C
#define MCTL(n)     (0x820 + (n))
#define CTLR        0x840
#define STR         0x842
#define BCR         0x844
#define EIER        0x84C
#define EIFR        0x84D
#define RECR        0x84E
#define TECR        0x84F
#define MSSR        0x852
#define MSMR        0x853
#define TSR         0x854
#define TCR         0x858

#define CT_TRMREQ   0x80
#define CT_RECREQ   0x40
#define CT_ONESHOT  0x10
#define CT_TRMABT   0x04    /* transmit: aborted */
#define CT_MSGLOST  0x04    /* receive: message lost */
#define CT_TRMACT   0x02
#define CT_SENT     0x01
#define CT_NEW      0x01

#define ST_NDST     (1u << 0)
#define ST_SDST     (1u << 1)
#define ST_NMLST    (1u << 4)
#define ST_EST      (1u << 7)
#define ST_RSTST    (1u << 8)
#define ST_HLTST    (1u << 9)
#define ST_SLPST    (1u << 10)
#define ST_EPST     (1u << 11)
#define ST_BOST     (1u << 12)

#define CTLR_TSRC   (1u << 5)
#define CTLR_MLM    (1u << 3)

#define EI_EW       (1u << 1)
#define EI_EP       (1u << 2)
#define EI_BOE      (1u << 3)
#define EI_BOR      (1u << 4)
#define EI_OR       (1u << 5)

#define EV_ERR      74
#define EV_RX       77
#define EV_TX       78

#define PSEL_CAN    0x10
#define PFS_PMR     (1u << 16)
#define PIN_TX      (1 * 16 + 3)    /* P103, D10 */
#define PIN_RX      (1 * 16 + 2)    /* P102, D13 */

/* The ACK error code the model reports: an ACK error does not count while error passive */
#define ECC_ACK     0xD9

enum { ACTIVE, PASSIVE, BUSOFF };

static uint16_t ctlr(RA4M1Can *c)
{
    return lduw_le_p(c->regs + CTLR);
}

static bool in_operation(RA4M1Can *c)
{
    return ((ctlr(c) >> 8) & 3) == 0 && !(ctlr(c) & (1u << 10));
}

static uint64_t bit_ps(RA4M1 *s, RA4M1Can *c)
{
    uint32_t bcr = ldl_le_p(c->regs + BCR);
    uint64_t brp = ((bcr >> 16) & 0x3FF) + 1;
    uint64_t tq = 1 + (bcr >> 28) + 1 + ((bcr >> 8) & 7) + 1;

    return brp * tq * 1000000000000ULL / ra4m1_pclk_hz(s, 'B');
}

static uint32_t sample_point(RA4M1Can *c)
{
    uint32_t bcr = ldl_le_p(c->regs + BCR);
    uint32_t ts1 = (bcr >> 28) + 1, ts2 = ((bcr >> 8) & 7) + 1;

    return (1 + ts1) * 1000 / (1 + ts1 + ts2);
}

static bool pins_ok(RA4M1 *s)
{
    uint32_t tx = s->port[1].pfs[3], rx = s->port[1].pfs[2];

    return (tx & PFS_PMR) && (rx & PFS_PMR) && ((tx >> 24) & 0x1F) == PSEL_CAN &&
           ((rx >> 24) & 0x1F) == PSEL_CAN;
}

/* Tell the model the pins, timing, mode and error state */
static void can_conf(RA4M1 *s, RA4M1Can *c)
{
    uint8_t tcr = c->regs[TCR];
    uint32_t mode = 0, ps = 0, tx = 0, rx = 0, pack;

    if (pins_ok(s) && (ldl_le_p(c->regs + BCR) >> 16)) {
        ps = bit_ps(s, c);
        tx = ra4m1_board_pin(PIN_TX);
        rx = ra4m1_board_pin(PIN_RX);
    }
    if (!in_operation(c)) {
        mode |= 1;
    }
    if (tcr & 1) {                      /* TSTE: TSTM 1 listen, 2 external, 3 internal loopback */
        int tstm = (tcr >> 1) & 3;

        if (tstm == 1) {
            mode |= 2;
        } else if (tstm >= 2) {
            mode |= 4;                  /* needs no ACK */
        }
    }
    pack = rx | (mode << 8) | ((uint32_t)c->state << 16);
    if (tx == c->last_tx && pack == c->last_pack && ps == c->last_ps) {
        return;
    }
    c->last_tx = tx;
    c->last_pack = pack;
    c->last_ps = ps;
    ra4m1_out_raw(E32_EV_CAN_CONF, tx, pack, ps, sample_point(c));
}

static void send_frame(RA4M1 *s, RA4M1Can *c, int n)
{
    uint8_t *m = c->regs + MB(n);
    uint32_t id = ldl_le_p(m), b;
    int dlc = m[MB_DL] & 0xF;
    uint32_t a;

    if (id & (1u << 31)) {
        b = (id & 0x1FFFFFFF) | 0x80000000u;
    } else {
        b = (id >> 18) & 0x7FF;
    }
    if (id & (1u << 30)) {
        b |= 0x40000000u;
    }
    a = (dlc > 8 ? 8 : dlc) | (c->regs[MCTL(n)] & CT_ONESHOT ? 0x10 : 0) | (n << 8);
    ra4m1_out_raw(E32_EV_CAN_TX, a, b, ldl_le_p(m + MB_D), ldl_le_p(m + MB_D + 4));
}

/* An internal loopback frame: nothing reaches the pins */
static bool internal_loop(RA4M1Can *c)
{
    return (c->regs[TCR] & 1) && ((c->regs[TCR] >> 1) & 3) == 3;
}

static void store_rx(RA4M1Can *c, uint32_t b, int dlc, uint32_t d0, uint32_t d1)
{
    uint32_t id, mkiv = ldl_le_p(c->regs + MKIVLR);
    bool ide = b & 0x80000000u, rtr = b & 0x40000000u;
    int n, pick = -1;
    uint8_t *m;

    id = ide ? (b & 0x1FFFFFFF) : ((b & 0x7FF) << 18);
    for (n = 0; n < RA4M1_CAN_MB; n++) {
        uint32_t mb = ldl_le_p(c->regs + MB(n));
        uint32_t mask = (mkiv & (1u << n)) ? 0x1FFFFFFF
                                           : ldl_le_p(c->regs + MKR(n / 4));

        if (!(c->regs[MCTL(n)] & CT_RECREQ) || !!(mb & (1u << 31)) != ide ||
            !!(mb & (1u << 30)) != rtr || ((mb ^ id) & mask & 0x1FFFFFFF)) {
            continue;
        }
        if (!(c->regs[MCTL(n)] & CT_NEW)) {
            pick = n;
            break;
        }
        if (pick < 0) {
            pick = n;
        }
    }
    if (pick < 0) {
        return;
    }
    if (c->regs[MCTL(pick)] & CT_NEW) {
        /* Full: overwrite, or keep the old one in overrun mode */
        c->regs[MCTL(pick)] |= CT_MSGLOST;
        c->regs[EIFR] |= EI_OR;
        if (c->regs[EIER] & EI_OR) {
            ra4m1_event(c->s, EV_ERR);
        }
        if (ctlr(c) & CTLR_MLM) {
            return;
        }
    }
    m = c->regs + MB(pick);
    stl_le_p(m, id | (ide ? 1u << 31 : 0) | (rtr ? 1u << 30 : 0));
    stw_le_p(m + MB_DL, dlc > 8 ? 8 : dlc);
    stl_le_p(m + MB_D, d0);
    stl_le_p(m + MB_D + 4, d1);
    c->regs[MCTL(pick)] |= CT_NEW;
    if (ldl_le_p(c->regs + MIER) & (1u << pick)) {
        ra4m1_event(c->s, EV_RX);
    }
}

static void update_state(RA4M1 *s, RA4M1Can *c)
{
    int old = c->state;
    uint8_t ei = 0;
    bool warn = c->tec >= 96 || c->rec >= 96;

    if (c->state != BUSOFF) {
        if (c->tec > 255) {
            c->state = BUSOFF;
        } else if (c->tec >= 128 || c->rec >= 128) {
            c->state = PASSIVE;
        } else {
            c->state = ACTIVE;
        }
    }
    if (warn && !c->warned) {
        ei |= EI_EW;
    }
    c->warned = warn;
    if (c->state == PASSIVE && old == ACTIVE) {
        ei |= EI_EP;
    }
    if (c->state == BUSOFF && old != BUSOFF) {
        ei |= EI_BOE;
        /* Automatic recovery after 128 x 11 recessive bits */
        timer_mod(c->bus_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  bit_ps(s, c) * 1408 / 1000);
    }
    if (ei) {
        c->regs[EIFR] |= ei;
        if (c->regs[EIER] & ei) {
            ra4m1_event(s, EV_ERR);
        }
    }
    if (c->state != old) {
        can_conf(s, c);
    }
}

static void bus_recovered(void *opaque)
{
    RA4M1Can *c = opaque;
    int n;

    c->state = ACTIVE;
    c->tec = c->rec = 0;
    c->warned = false;
    c->regs[EIFR] |= EI_BOR;
    if (c->regs[EIER] & EI_BOR) {
        ra4m1_event(c->s, EV_ERR);
    }
    can_conf(c->s, c);
    /* The model dropped what was waiting while the bus was off */
    for (n = 0; n < RA4M1_CAN_MB; n++) {
        if (c->regs[MCTL(n)] & CT_TRMACT) {
            send_frame(c->s, c, n);
        }
    }
}

/* The frame of mailbox n is finished */
static void tx_finished(RA4M1 *s, RA4M1Can *c, int n)
{
    c->regs[MCTL(n)] &= ~CT_TRMACT;
    c->regs[MCTL(n)] |= CT_SENT;
    if (ldl_le_p(c->regs + MIER) & (1u << n)) {
        ra4m1_event(s, EV_TX);
    }
    /* Loopback modes: our own frame comes back */
    if ((c->regs[TCR] & 1) && ((c->regs[TCR] >> 1) & 3) >= 2) {
        uint8_t *m = c->regs + MB(n);
        uint32_t id = ldl_le_p(m), b;

        b = (id & (1u << 31)) ? ((id & 0x1FFFFFFF) | 0x80000000u)
                              : ((id >> 18) & 0x7FF);
        if (id & (1u << 30)) {
            b |= 0x40000000u;
        }
        store_rx(c, b, m[MB_DL] & 0xF, ldl_le_p(m + MB_D), ldl_le_p(m + MB_D + 4));
    }
}

void ra4m1_can_rx(RA4M1 *s, int dlc, uint32_t b, uint32_t d0, uint32_t d1)
{
    RA4M1Can *c = &s->can;

    if (!in_operation(c)) {
        return;
    }
    if (c->rec > 0) {
        c->rec = c->rec > 127 ? 120 : c->rec - 1;
        update_state(s, c);
    }
    store_rx(c, b, dlc, d0, d1);
}

/* kind: 0 sent, 1 arbitration lost, 2 send error, 3 receive error, 4 given up */
void ra4m1_can_done(RA4M1 *s, int kind, uint32_t b)
{
    RA4M1Can *c = &s->can;
    int n = b & 0x1F;
    int info = (b >> 8) & 0xFF;

    switch (kind) {
    case 0:
        if (c->tec > 0) {
            c->tec--;
        }
        if (c->regs[MCTL(n)] & CT_TRMACT) {
            tx_finished(s, c, n);
        }
        break;
    case 2:
        if (!(info == ECC_ACK && c->state == PASSIVE)) {
            c->tec += 8;
        }
        break;
    case 3:
        c->rec += c->rec < 255 ? 1 : 0;
        break;
    case 4:
        /* One-shot frame that failed: over, but not sent */
        c->regs[MCTL(n)] &= ~(CT_TRMACT | CT_TRMREQ);
        c->regs[MCTL(n)] |= CT_SENT;
        if (ldl_le_p(c->regs + MIER) & (1u << n)) {
            ra4m1_event(s, EV_TX);
        }
        break;
    default:
        break;
    }
    update_state(s, c);
}

static uint32_t status(RA4M1Can *c)
{
    uint16_t ct = ctlr(c);
    uint32_t st = 0;
    int n;

    for (n = 0; n < RA4M1_CAN_MB; n++) {
        uint8_t m = c->regs[MCTL(n)];

        if (m & CT_RECREQ) {
            st |= (m & CT_NEW) ? ST_NDST : 0;
            st |= (m & CT_MSGLOST) ? ST_NMLST : 0;
        } else if (m & CT_SENT) {
            st |= ST_SDST;
        }
    }
    if (((ct >> 8) & 1)) {
        st |= ST_RSTST;
    } else if (((ct >> 8) & 3) == 2) {
        st |= ST_HLTST;
    }
    if (ct & (1u << 10)) {
        st |= ST_SLPST;
    }
    if (c->tec >= 96 || c->rec >= 96) {
        st |= ST_EST;
    }
    if (c->state == PASSIVE) {
        st |= ST_EPST;
    }
    if (c->state == BUSOFF) {
        st |= ST_BOST;
    }
    return st;
}

/* The mailbox search: lowest number with the wanted flag. Bit 7 = none. */
static uint8_t search(RA4M1Can *c)
{
    int n;

    for (n = 0; n < RA4M1_CAN_MB; n++) {
        uint8_t m = c->regs[MCTL(n)];

        switch (c->regs[MSMR] & 3) {
        case 0:
            if ((m & CT_RECREQ) && (m & CT_NEW)) {
                return n;
            }
            break;
        case 1:
            if (!(m & CT_RECREQ) && (m & CT_SENT)) {
                return n;
            }
            break;
        case 2:
            if ((m & CT_RECREQ) && (m & CT_MSGLOST)) {
                return n;
            }
            break;
        }
    }
    return 0x80;
}

static uint32_t can_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    RA4M1Can *c = &s->can;
    uint8_t b[2];

    switch (ofs) {
    case STR:
    case STR + 1:
        stw_le_p(b, status(c));
        return size == 2 ? lduw_le_p(b) : b[ofs - STR];
    case MSSR:
        return search(c);
    case RECR:
        return c->rec;
    case TECR:
        return c->tec > 255 ? 255 : c->tec;
    case TSR:
        return (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1000) & 0xFFFF;
    default:
        return ldn_le_p(c->regs + ofs, size);
    }
}

static void mctl_write(RA4M1 *s, RA4M1Can *c, int n, uint8_t v)
{
    uint8_t old = c->regs[MCTL(n)];

    if (v & CT_RECREQ) {
        /* Receive mailbox: flags are cleared by writing 0 */
        c->regs[MCTL(n)] = (v & 0xD0) | (old & v & (CT_NEW | CT_MSGLOST));
        return;
    }
    /* Transmit mailbox: SENTDATA goes when it is written 0 with TRMREQ already 0 */
    c->regs[MCTL(n)] = (v & 0xD0) | (old & CT_TRMACT) |
                       (old & CT_SENT & ((old & CT_TRMREQ) ? 0xFF : v));
    if ((v & CT_TRMREQ) && !(old & CT_TRMREQ)) {
        c->regs[MCTL(n)] &= ~CT_SENT;
        c->regs[MCTL(n)] |= CT_TRMACT;
        if (!in_operation(c)) {
            return;     /* sent when the controller starts */
        }
        if (internal_loop(c)) {
            tx_finished(s, c, n);
            return;
        }
        if (c->state != BUSOFF) {
            send_frame(s, c, n);
        }
    }
}

static void can_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v, unsigned size)
{
    RA4M1Can *c = &s->can;
    unsigned i;

    if (ofs >= MCTL(0) && ofs < MCTL(RA4M1_CAN_MB)) {
        for (i = 0; i < size; i++) {
            mctl_write(s, c, ofs - MCTL(0) + i, v >> (8 * i));
        }
        return;
    }
    switch (ofs) {
    case STR:
    case MSSR:
    case RECR:
    case TECR:
    case TSR:
        return;
    case CTLR: {
        bool was_op = in_operation(c);

        stw_le_p(c->regs + CTLR, v & ~CTLR_TSRC);
        can_conf(s, c);
        if (!was_op && in_operation(c)) {
            /* Mailboxes asked for before the start go out now */
            int n;

            for (n = 0; n < RA4M1_CAN_MB; n++) {
                if (c->regs[MCTL(n)] & CT_TRMACT) {
                    send_frame(s, c, n);
                }
            }
        }
        if ((v >> 8 & 1) && !c->state) {
            c->tec = c->rec = 0;    /* reset mode clears the error counters */
            c->warned = false;
        }
        return;
    }
    case EIFR:
        c->regs[EIFR] &= v;
        return;
    case TCR:
        c->regs[TCR] = v;
        can_conf(s, c);
        return;
    default:
        stn_le_p(c->regs + ofs, size, v);
        return;
    }
}

/* PFS changed: the CAN pins may have come or gone */
void ra4m1_can_pins_changed(RA4M1 *s)
{
    can_conf(s, &s->can);
}

void ra4m1_can_reset(RA4M1 *s)
{
    RA4M1Can *c = &s->can;

    timer_del(c->bus_timer);
    memset(c->regs, 0, sizeof(c->regs));
    stw_le_p(c->regs + CTLR, 0x0500);   /* reset + sleep */
    c->tec = c->rec = 0;
    c->state = ACTIVE;
    c->warned = false;
    if (c->last_ps) {
        c->last_tx = c->last_pack = 0;
        c->last_ps = 0;
        ra4m1_out_raw(E32_EV_CAN_CONF, 0, 0, 0, 0);
    }
}

void ra4m1_can_init(RA4M1 *s)
{
    RA4M1Can *c = &s->can;

    c->s = s;
    c->bus_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bus_recovered, c);
    ra4m1_add_block(s, 0x40050000, sizeof(c->regs), can_read, can_write, NULL);
}
