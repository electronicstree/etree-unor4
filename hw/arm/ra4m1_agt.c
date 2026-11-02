/*
 * RA4M1 AGT: 16-bit low power timer, used by the Arduino core for millis().
 * Timer mode with underflow interrupt. Compare match and pin output: later.
 *
 * The counter is computed from the virtual clock, with an exact tick anchor
 * so periods with a fractional ns length do not drift.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "ra4m1.h"

#define CR_TSTART   0x01
#define CR_TCSTF    0x02
#define CR_TSTOP    0x04
#define CR_TEDGF    0x10
#define CR_TUNDF    0x20
#define CR_TCMAF    0x40
#define CR_TCMBF    0x80
#define CR_FLAGS    (CR_TEDGF | CR_TUNDF | CR_TCMAF | CR_TCMBF)

static uint64_t agt_hz(RA4M1Agt *a)
{
    uint64_t pclkb = ra4m1_pclk_hz(a->s, 'B');

    switch ((a->mr1 >> 4) & 7) { /* TCK */
    case 0:
        return pclkb;
    case 1:
        return pclkb / 8;
    case 3:
        return pclkb / 2;
    case 4: /* LOCO */
    case 6: /* sub-clock */
        return 32768 >> (a->mr2 & 7);
    default:
        return pclkb;
    }
}

static int64_t agt_ns_at(RA4M1Agt *a, uint64_t ticks)
{
    return a->anchor_ns + muldiv64(ticks, NANOSECONDS_PER_SECOND, a->anchor_hz);
}

static void agt_arm(RA4M1Agt *a)
{
    timer_mod(a->timer, agt_ns_at(a, a->elapsed_ticks));
}

/* Start counting from a->count now */
static void agt_start(RA4M1Agt *a)
{
    a->anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    a->anchor_hz = agt_hz(a);
    a->elapsed_ticks = (uint64_t)a->count + 1;
    a->running = true;
    agt_arm(a);
}

static uint16_t agt_value(RA4M1Agt *a)
{
    int64_t now;
    uint64_t ticks;

    if (!a->running) {
        return a->count;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    ticks = muldiv64(now - a->anchor_ns, a->anchor_hz, NANOSECONDS_PER_SECOND);
    if (ticks >= a->elapsed_ticks) {
        return 0;
    }
    return a->elapsed_ticks - ticks - 1;
}

static void agt_stop(RA4M1Agt *a)
{
    a->count = agt_value(a);
    a->running = false;
    timer_del(a->timer);
}

static void agt_underflow(void *opaque)
{
    RA4M1Agt *a = opaque;

    a->cr |= CR_TUNDF;
    a->elapsed_ticks += (uint64_t)a->reload + 1;
    agt_arm(a);
    ra4m1_event(a->s, a->event);
}

static uint32_t agt_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    RA4M1Agt *a = dev;
    uint8_t b[16] = { 0 };

    stw_le_p(b + 0, agt_value(a));
    stw_le_p(b + 2, a->cma);
    stw_le_p(b + 4, a->cmb);
    b[8] = (a->cr & ~CR_TCSTF) | (a->running ? CR_TCSTF : 0);
    b[9] = a->mr1;
    b[10] = a->mr2;
    b[12] = a->ioc;
    b[13] = a->isr;
    b[14] = a->cmsr;
    b[15] = a->iosel;
    return ldn_le_p(b + ofs, size);
}

static void agt_write8(RA4M1Agt *a, uint32_t ofs, uint8_t v)
{
    switch (ofs) {
    case 8: {
        /* Flags are cleared by writing 0 */
        uint8_t flags = a->cr & v & CR_FLAGS;

        a->cr = flags | (v & CR_TSTART);
        if (v & CR_TSTOP) {
            a->cr &= ~CR_TSTART;
            agt_stop(a);
            a->count = 0xFFFF;
            a->reload = 0xFFFF;
        } else if ((v & CR_TSTART) && !a->running) {
            agt_start(a);
        } else if (!(v & CR_TSTART) && a->running) {
            agt_stop(a);
        }
        break;
    }
    case 9:
        a->mr1 = v;
        break;
    case 10:
        a->mr2 = v;
        break;
    case 12:
        a->ioc = v;
        break;
    case 13:
        a->isr = v;
        break;
    case 14:
        a->cmsr = v;
        break;
    case 15:
        a->iosel = v;
        break;
    }
}

static void agt_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    RA4M1Agt *a = dev;
    unsigned i;

    if (ofs == 0 && size == 2) {
        /* Written to the reload register and the counter */
        bool run = a->running;

        if (run) {
            agt_stop(a);
        }
        a->reload = v;
        a->count = v;
        if (run) {
            agt_start(a);
        }
    } else if (ofs == 2 && size == 2) {
        a->cma = v;
    } else if (ofs == 4 && size == 2) {
        a->cmb = v;
    } else {
        for (i = 0; i < size; i++) {
            agt_write8(a, ofs + i, v >> (8 * i));
        }
    }
}

void ra4m1_agt_reset(RA4M1 *s)
{
    int i;

    for (i = 0; i < 2; i++) {
        RA4M1Agt *a = &s->agt[i];

        timer_del(a->timer);
        a->running = false;
        a->reload = a->count = a->cma = a->cmb = 0xFFFF;
        a->cr = a->mr1 = a->mr2 = a->ioc = a->isr = a->cmsr = a->iosel = 0;
    }
}

void ra4m1_agt_init(RA4M1 *s)
{
    static const int events[2] = { 30, 33 };
    int i;

    for (i = 0; i < 2; i++) {
        RA4M1Agt *a = &s->agt[i];

        a->s = s;
        a->ch = i;
        a->event = events[i];
        a->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, agt_underflow, a);
        ra4m1_add_block(s, 0x40084000 + i * 0x100, 0x10, agt_read, agt_write,
                        a);
    }
}
