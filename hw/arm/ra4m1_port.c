/*
 * RA4M1 I/O ports: PCNTR1-4 and the pin function registers PmnPFS.
 *
 * 32-bit PCNTR1 has PODR in bits 16-31 and PDR in bits 0-15, but as 16-bit
 * registers PODR is at +0 and PDR at +2 (the header and the manual say so).
 * All PCNTR registers are like this.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"

#define PFS_PODR    (1u << 0)
#define PFS_PIDR    (1u << 1)
#define PFS_PDR     (1u << 2)
#define PFS_PCR     (1u << 4)
#define PFS_NCODR   (1u << 6)
#define PFS_ISEL    (1u << 14)
#define PFS_PMR     (1u << 16)
#define PFS_OWNER   (PFS_PMR | (0x1Fu << 24))   /* PMR + PSEL */

#define ICU_IRQCR   0x40006000
#define IRQMD_FALL  0
#define IRQMD_RISE  1
#define IRQMD_BOTH  2
#define IRQMD_LOW   3

/* The chip's IRQn pins (they work when PFS.ISEL is set) */
static const struct {
    uint8_t port, pin, irq;
} irq_pins[] = {
    { 1, 5, 0 }, { 4, 0, 0 }, { 2, 6, 0 }, { 2, 0, 0 },
    { 1, 4, 1 }, { 1, 1, 1 }, { 2, 5, 1 },
    { 1, 0, 2 }, { 0, 2, 2 }, { 2, 13, 2 },
    { 1, 10, 3 }, { 0, 4, 3 }, { 2, 12, 3 },
    { 1, 11, 4 }, { 4, 11, 4 }, { 4, 2, 4 },
    { 3, 2, 5 }, { 4, 10, 5 }, { 4, 1, 5 },
    { 3, 1, 6 }, { 4, 9, 6 }, { 0, 0, 6 },
    { 0, 1, 7 }, { 0, 15, 7 }, { 4, 8, 7 },
    { 3, 4, 9 }, { 5, 1, 11 }, { 5, 2, 12 }, { 0, 11, 15 },
};

static int irq_of_pin(int port, int pin)
{
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(irq_pins); i++) {
        if (irq_pins[i].port == port && irq_pins[i].pin == pin) {
            return irq_pins[i].irq;
        }
    }
    return -1;
}

static void pin_update(RA4M1 *s, int p, int pin)
{
    RA4M1Port *o = &s->port[p];
    uint32_t cfg = o->pfs[pin];
    int st;

    if (cfg & PFS_PMR) {
        /* A peripheral owns the pin. Its pull-up still counts (I2C lines). */
        st = (cfg & PFS_PCR) ? RA_PIN_PULLUP : RA_PIN_Z;
        if (st != o->reported[pin]) {
            o->reported[pin] = st;
            ra4m1_out_pull(s, p, pin, st == RA_PIN_PULLUP);
        }
        return;
    }
    if (o->pdr & (1u << pin)) {
        if (o->podr & (1u << pin)) {
            st = (cfg & PFS_NCODR) ? RA_PIN_Z : RA_PIN_HIGH;
        } else {
            st = RA_PIN_LOW;
        }
    } else {
        st = (cfg & PFS_PCR) ? RA_PIN_PULLUP : RA_PIN_Z;
    }
    if (st != o->reported[pin]) {
        o->reported[pin] = st;
        ra4m1_out_pin(s, p, pin, st);
    }
}

static void port_update(RA4M1 *s, int p)
{
    int pin;

    for (pin = 0; pin < 16; pin++) {
        pin_update(s, p, pin);
    }
}

static uint32_t pidr(RA4M1Port *o)
{
    return (o->input & ~o->pdr) | (o->podr & o->pdr);
}

/* Register word w (0-3) as a 32-bit value */
static uint32_t pcntr_get(RA4M1Port *o, int w)
{
    switch (w) {
    case 0:
        return o->pdr | ((uint32_t)o->podr << 16);
    case 1:
        return pidr(o);
    default:
        return 0;   /* the set / reset registers read as 0 */
    }
}

static void pcntr_set(RA4M1 *s, int p, int w, uint32_t v, uint32_t mask)
{
    RA4M1Port *o = &s->port[p];
    uint32_t cur;

    switch (w) {
    case 0:
        cur = (pcntr_get(o, 0) & ~mask) | (v & mask);
        o->pdr = cur;
        o->podr = cur >> 16;
        break;
    case 2: /* PCNTR3: bits 0-15 set, bits 16-31 reset */
        v &= mask;
        o->podr |= v;
        o->podr &= ~(v >> 16);
        break;
    default:
        return;
    }
    port_update(s, p);
    if (p == 0 || p == 2) {
        ra4m1_matrix_update(s);     /* these ports carry the LED matrix */
    }
}

/* Bits of the 32-bit word for an access at byte offset ofs */
static int word_shift(uint32_t ofs, unsigned size)
{
    /* Halfwords are swapped: offset 0 = bits 16-31, offset 2 = bits 0-15 */
    int half = (ofs & 2) ? 0 : 16;

    return size == 1 ? half + ((ofs & 1) ? 0 : 8) : half;
}

static uint32_t pcntr_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    int p = ofs / 0x20;
    int w = (ofs & 0x1F) / 4;
    uint32_t v;

    if (p >= RA4M1_NUM_PORTS || w > 3) {
        return 0;
    }
    v = pcntr_get(&s->port[p], w);
    if (size == 4) {
        return v;
    }
    v >>= word_shift(ofs, size);
    return size == 2 ? (v & 0xFFFF) : (v & 0xFF);
}

static void pcntr_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                        unsigned size)
{
    int p = ofs / 0x20;
    int w = (ofs & 0x1F) / 4;
    int sh;

    if (p >= RA4M1_NUM_PORTS || w > 3) {
        return;
    }
    if (size == 4) {
        pcntr_set(s, p, w, v, 0xFFFFFFFF);
        return;
    }
    sh = word_shift(ofs, size);
    pcntr_set(s, p, w, v << sh, (size == 2 ? 0xFFFFu : 0xFFu) << sh);
}

static uint32_t pfs_get(RA4M1Port *o, int pin)
{
    uint32_t v = o->pfs[pin];

    if (o->podr & (1u << pin)) {
        v |= PFS_PODR;
    }
    if (pidr(o) & (1u << pin)) {
        v |= PFS_PIDR;
    }
    if (o->pdr & (1u << pin)) {
        v |= PFS_PDR;
    }
    return v;
}

static uint32_t pfs_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    int p = ofs / 0x40, pin = (ofs & 0x3F) / 4;
    uint8_t b[4];

    if (p >= RA4M1_NUM_PORTS) {
        return 0;
    }
    stl_le_p(b, pfs_get(&s->port[p], pin));
    return ldn_le_p(b + (ofs & 3), size);
}

static void pfs_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    int p = ofs / 0x40, pin = (ofs & 0x3F) / 4;
    RA4M1Port *o;
    uint8_t b[4];
    uint32_t val, old;

    if (p >= RA4M1_NUM_PORTS) {
        return;
    }
    o = &s->port[p];
    stl_le_p(b, pfs_get(o, pin));
    stn_le_p(b + (ofs & 3), size, v);
    val = ldl_le_p(b);
    old = o->pfs[pin];
    o->podr = (o->podr & ~(1u << pin)) | ((val & PFS_PODR) ? 1u << pin : 0);
    o->pdr = (o->pdr & ~(1u << pin)) | ((val & PFS_PDR) ? 1u << pin : 0);
    o->pfs[pin] = val & ~(PFS_PODR | PFS_PIDR | PFS_PDR);
    if ((old ^ o->pfs[pin]) & PFS_OWNER) {
        ra4m1_gpt_pins_changed(s);
        ra4m1_bus_pins_changed(s);
        ra4m1_can_pins_changed(s);
        if ((old & PFS_PMR) && !(o->pfs[pin] & PFS_PMR)) {
            /* The pin is plain again: its level must be sent even if unchanged */
            o->reported[pin] = 0xFF;
        }
    }
    pin_update(s, p, pin);
    if (p == 0 || p == 2) {
        ra4m1_matrix_update(s);
    }
}

void ra4m1_port_input(RA4M1 *s, int port, int pin, int level)
{
    uint16_t bit = 1u << pin;
    RA4M1Port *o;
    int irq, md;
    bool was;

    if (port >= RA4M1_NUM_PORTS || pin >= 16) {
        return;
    }
    o = &s->port[port];
    was = (o->input & bit) != 0;
    o->input = (o->input & ~bit) | (level ? bit : 0);
    if (was == !!level || !(o->pfs[pin] & PFS_ISEL)) {
        return;
    }
    irq = irq_of_pin(port, pin);
    if (irq < 0) {
        return;
    }
    md = s->irqcr[irq] & 3;
    if ((md == IRQMD_FALL && !level) || (md == IRQMD_RISE && level) ||
        md == IRQMD_BOTH) {
        ra4m1_event(s, irq + 1);    /* the ICU event IRQn is n + 1 */
    }
}

/* Every slice: a low-level interrupt stays asserted while the pin is low */
void ra4m1_port_slice(RA4M1 *s)
{
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(irq_pins); i++) {
        RA4M1Port *o = &s->port[irq_pins[i].port];
        int pin = irq_pins[i].pin;

        if ((s->irqcr[irq_pins[i].irq] & 3) == IRQMD_LOW &&
            (o->pfs[pin] & PFS_ISEL) && !(o->input & (1u << pin))) {
            ra4m1_event(s, irq_pins[i].irq + 1);
        }
    }
}

static uint32_t irqcr_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    return ldn_le_p(s->irqcr + ofs, size);
}

static void irqcr_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                        unsigned size)
{
    stn_le_p(s->irqcr + ofs, size, v);
}

void ra4m1_port_reset(RA4M1 *s)
{
    int p, pin;

    for (p = 0; p < RA4M1_NUM_PORTS; p++) {
        uint16_t input = s->port[p].input;  /* the outside does not change */

        for (pin = 0; pin < 16; pin++) {
            if (s->port[p].reported[pin] != RA_PIN_Z) {
                ra4m1_out_pin(s, p, pin, RA_PIN_Z);
            }
        }
        memset(&s->port[p], 0, sizeof(s->port[p]));
        s->port[p].input = input;
    }
    memset(s->irqcr, 0, sizeof(s->irqcr));
}

void ra4m1_port_init(RA4M1 *s)
{
    ra4m1_add_block(s, 0x40040000, RA4M1_NUM_PORTS * 0x20, pcntr_read,
                    pcntr_write, NULL);
    ra4m1_add_block(s, 0x40040800, RA4M1_NUM_PORTS * 0x40, pfs_read, pfs_write,
                    NULL);
    ra4m1_add_block(s, ICU_IRQCR, sizeof(s->irqcr), irqcr_read, irqcr_write,
                    NULL);
}
