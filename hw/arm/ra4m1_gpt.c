/*
 * RA4M1 GPT: general PWM timers. Channels 0-1 are 32-bit, 2-7 are 16-bit.
 * Used by analogWrite(), tone() and FspTimer.
 *
 * Saw-wave counting up. The counter comes from the virtual clock with an
 * exact tick anchor. Timer callbacks run only for events the ICU listens to, so
 * a fast PWM with no interrupt costs nothing here: the model draws the wave.
 *
 * Not modelled: triangle waves (treated as twice the period), input capture,
 * dead time, ELC start / stop sources. Buffered compare and period values take
 * effect at once, not at the next overflow (at most one period early).
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "ra4m1.h"

#define GTSTR       0x04
#define GTSTP       0x08
#define GTCLR       0x0C
#define GTSSR       0x10
#define GTCSR       0x18
#define GTCR        0x2C
#define GTUDDTYC    0x30
#define GTIOR       0x34
#define GTST        0x3C
#define GTBER       0x40
#define GTCNT       0x48
#define GTCCRA      0x4C
#define GTCCRB      0x50
#define GTCCRC      0x54    /* buffer of A */
#define GTCCRE      0x58    /* buffer of B */
#define GTPR        0x64
#define GTPBR       0x68

#define R(g, ofs)   ((g)->regs[(ofs) / 4])

#define GTCR_CST    1u
#define BER_BD0     (1u << 0)   /* compare buffers off */
#define BER_BD1     (1u << 1)   /* period buffer off */
#define BER_CCRSWT  (1u << 22)  /* transfer the buffers now */
#define ST_TCFA     (1u << 0)
#define ST_TCFB     (1u << 1)
#define ST_TCFPO    (1u << 6)
#define ST_FLAGS    0xFFu

#define PFS_PMR     (1u << 16)
#define PSEL_GPT    3

#define EV_CMPA(ch) (87 + 8 * (ch))
#define EV_CMPB(ch) (88 + 8 * (ch))
#define EV_OVF(ch)  (93 + 8 * (ch))

/* The chip's GTIOC pins: PSEL 3 connects them */
static const struct {
    uint8_t port, pin, ch, ab;
} gpt_pins[] = {
    { 1, 7, 0, 0 }, { 1, 6, 0, 1 }, { 3, 0, 0, 0 }, { 1, 8, 0, 1 },
    { 2, 13, 0, 0 }, { 2, 12, 0, 1 },
    { 1, 5, 1, 0 }, { 1, 4, 1, 1 }, { 1, 9, 1, 0 }, { 1, 10, 1, 1 },
    { 1, 3, 2, 0 }, { 1, 2, 2, 1 }, { 1, 13, 2, 0 }, { 5, 0, 2, 0 },
    { 5, 1, 2, 1 },
    { 1, 11, 3, 0 }, { 1, 12, 3, 1 }, { 5, 2, 3, 1 },
    { 3, 2, 4, 0 }, { 3, 1, 4, 1 }, { 2, 5, 4, 0 }, { 2, 4, 4, 1 },
    { 1, 1, 5, 0 }, { 1, 0, 5, 1 }, { 4, 9, 5, 0 }, { 4, 8, 5, 1 },
    { 4, 11, 6, 0 }, { 4, 10, 6, 1 }, { 4, 0, 6, 0 }, { 4, 1, 6, 1 },
    { 3, 4, 7, 0 }, { 3, 3, 7, 1 },
};
#define NUM_GPT_PINS ARRAY_SIZE(gpt_pins)

static uint32_t g_last_duty[NUM_GPT_PINS], g_last_hz[NUM_GPT_PINS];

static uint32_t gpt_mask(RA4M1Gpt *g)
{
    return g->ch < 2 ? 0xFFFFFFFFu : 0xFFFFu;
}

static uint64_t gpt_period(RA4M1Gpt *g)
{
    return (uint64_t)(R(g, GTPR) & gpt_mask(g)) + 1;
}

static uint64_t gpt_hz(RA4M1Gpt *g)
{
    return ra4m1_pclk_hz(g->s, 'D') >> ((R(g, GTCR) >> 23) & 0xF);
}

static bool icu_listens(RA4M1 *s, int event)
{
    int n;

    for (n = 0; n < RA4M1_NUM_IRQ; n++) {
        if ((s->ielsr[n] & 0x1FF) == (uint32_t)event) {
            return true;
        }
    }
    return ra4m1_dmac_listens(s, event);
}

/* Ticks since the anchor, plus the count at the anchor */
static uint64_t gpt_pos(RA4M1Gpt *g)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    return g->anchor_cnt + muldiv64(now - g->anchor_ns, g->anchor_hz,
                                    NANOSECONDS_PER_SECOND);
}

static uint32_t gpt_count(RA4M1Gpt *g)
{
    return g->running ? gpt_pos(g) % gpt_period(g) : R(g, GTCNT);
}

/* First position after pos that has the count "off" */
static uint64_t next_at(uint64_t pos, uint64_t p, uint64_t off)
{
    uint64_t d = (off % p + p - pos % p) % p;

    return pos + (d ? d : p);
}

/*
 * The status flags without an interrupt: there are no callbacks then, so they are
 * worked out when the guest looks at them (it may poll for an overflow).
 */
static void gpt_flags(RA4M1Gpt *g)
{
    uint64_t pos, p;

    if (!g->running || !g->anchor_hz) {
        return;
    }
    pos = gpt_pos(g);
    p = gpt_period(g);
    if (pos <= g->st_pos) {
        return;
    }
    if (next_at(g->st_pos, p, 0) <= pos) {
        R(g, GTST) |= ST_TCFPO;
    }
    if (next_at(g->st_pos, p, R(g, GTCCRA)) <= pos) {
        R(g, GTST) |= ST_TCFA;
    }
    if (next_at(g->st_pos, p, R(g, GTCCRB)) <= pos) {
        R(g, GTST) |= ST_TCFB;
    }
    g->st_pos = pos;
}

/* Set the timer for the next event after position pos that the ICU listens to */
static void gpt_arm(RA4M1Gpt *g, uint64_t pos)
{
    RA4M1 *s = g->s;
    uint64_t p = gpt_period(g), next = UINT64_MAX, t;

    timer_del(g->timer);
    if (!g->running || !g->anchor_hz) {
        return;
    }
    if (icu_listens(s, EV_OVF(g->ch))) {
        next = next_at(pos, p, 0);
    }
    if (icu_listens(s, EV_CMPA(g->ch))) {
        t = next_at(pos, p, R(g, GTCCRA));
        next = MIN(next, t);
    }
    if (icu_listens(s, EV_CMPB(g->ch))) {
        t = next_at(pos, p, R(g, GTCCRB));
        next = MIN(next, t);
    }
    if (next == UINT64_MAX) {
        return;
    }
    g->next_pos = next;
    timer_mod(g->timer, g->anchor_ns + muldiv64(next - g->anchor_cnt,
                                                NANOSECONDS_PER_SECOND,
                                                g->anchor_hz));
}

static void gpt_fire(void *opaque)
{
    RA4M1Gpt *g = opaque;
    uint64_t pos = g->next_pos, p = gpt_period(g), cnt = pos % p;

    /* Set up the next one first: the interrupt code may change the registers */
    gpt_arm(g, pos);
    if (cnt == 0) {
        R(g, GTST) |= ST_TCFPO;
        ra4m1_event(g->s, EV_OVF(g->ch));
    }
    if (cnt == R(g, GTCCRA) % p) {
        R(g, GTST) |= ST_TCFA;
        ra4m1_event(g->s, EV_CMPA(g->ch));
    }
    if (cnt == R(g, GTCCRB) % p) {
        R(g, GTST) |= ST_TCFB;
        ra4m1_event(g->s, EV_CMPB(g->ch));
    }
}

/* What one output does now: duty in 1/1000 %, 0xFFFFFFFF = it does not own the pin */
static void pin_want(RA4M1Gpt *g, int ab, uint32_t *duty, uint32_t *hz)
{
    uint32_t ior = R(g, GTIOR) >> (ab ? 16 : 0);
    uint32_t forced = (R(g, GTUDDTYC) >> (ab ? 24 : 16)) & 3;
    uint32_t cfg = ior & 0x1F;
    uint32_t end = (cfg >> 2) & 3, cmp = cfg & 3;
    uint64_t p = gpt_period(g), rate = gpt_hz(g), hi;
    uint32_t c = R(g, ab ? GTCCRB : GTCCRA);

    *duty = 0xFFFFFFFFu;
    *hz = 0;
    if (!(ior & (1u << 8))) {   /* OAE / OBE */
        return;
    }
    if (!g->running) {
        *duty = (cfg & 0x10) ? 100000 : 0;  /* level at the start of counting */
        return;
    }
    *hz = muldiv64(rate, 1, p);
    if (((R(g, GTCR) >> 16) & 7) >= 4) {
        *hz /= 2;               /* triangle wave */
    }
    if (forced & 2) {           /* OADTY: forced 0 % / 100 % */
        *duty = (forced & 1) ? 100000 : 0;
        return;
    }
    if (cmp == 3 && end == 0) { /* toggle at compare: half the rate, 50 % */
        *hz /= 2;
        *duty = 50000;
        return;
    }
    hi = (uint64_t)c + 1;       /* high from count 0 up to and including c */
    if (hi > p) {
        hi = p;
    }
    if (end == 2 && cmp == 1) {
        *duty = muldiv64(hi, 100000, p);
    } else if (end == 1 && cmp == 2) {
        *duty = muldiv64(p - hi, 100000, p);
    } else {
        *duty = (cfg & 0x10) ? 100000 : 0;
    }
}

static void gpt_update_pins(RA4M1 *s, int ch)
{
    unsigned i;

    for (i = 0; i < NUM_GPT_PINS; i++) {
        uint32_t duty = 0xFFFFFFFFu, hz = 0, pfs;

        if (ch >= 0 && gpt_pins[i].ch != ch) {
            continue;
        }
        pfs = s->port[gpt_pins[i].port].pfs[gpt_pins[i].pin];
        if ((pfs & PFS_PMR) && ((pfs >> 24) & 0x1F) == PSEL_GPT) {
            pin_want(&s->gpt[gpt_pins[i].ch], gpt_pins[i].ab, &duty, &hz);
        }
        if (duty != g_last_duty[i] || hz != g_last_hz[i]) {
            g_last_duty[i] = duty;
            g_last_hz[i] = hz;
            ra4m1_out_pwm(s, gpt_pins[i].port, gpt_pins[i].pin, duty, hz);
        }
    }
}

/* PFS changed: a pin was given to, or taken from, a timer */
void ra4m1_gpt_pins_changed(RA4M1 *s)
{
    gpt_update_pins(s, -1);
}

/* IELSR changed: some channel may need its callbacks now */
void ra4m1_gpt_icu_changed(RA4M1 *s)
{
    int i;

    for (i = 0; i < RA4M1_NUM_GPT; i++) {
        if (s->gpt[i].running) {
            gpt_arm(&s->gpt[i], gpt_pos(&s->gpt[i]));
        }
    }
}

static void gpt_start(RA4M1Gpt *g)
{
    if (g->running) {
        return;
    }
    g->anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    g->anchor_cnt = R(g, GTCNT);
    g->anchor_hz = gpt_hz(g);
    g->st_pos = g->anchor_cnt;
    g->running = true;
    gpt_arm(g, g->anchor_cnt);
}

static void gpt_stop(RA4M1Gpt *g)
{
    if (!g->running) {
        return;
    }
    R(g, GTCNT) = gpt_count(g);
    g->running = false;
    timer_del(g->timer);
}

/* New rate, period or count while running: go on from the count of this moment */
static void gpt_reanchor(RA4M1Gpt *g, uint32_t cnt)
{
    g->anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    gpt_flags(g);
    g->anchor_cnt = cnt;
    g->anchor_hz = gpt_hz(g);
    g->st_pos = cnt;
    gpt_arm(g, cnt);
}

static void gpt_timing_changed(RA4M1Gpt *g, uint32_t old_cnt)
{
    if (g->running) {
        gpt_reanchor(g, old_cnt % gpt_period(g));
    }
}

/* ELC source A (0) or B (1) fired: bits 16 / 17 of the start and clear source registers */
void ra4m1_gpt_elc(RA4M1 *s, int source)
{
    uint32_t bit = 1u << (16 + source);
    int i;

    for (i = 0; i < RA4M1_NUM_GPT; i++) {
        RA4M1Gpt *g = &s->gpt[i];

        if (R(g, GTCSR) & bit) {
            R(g, GTCNT) = 0;
            if (g->running) {
                gpt_reanchor(g, 0);
            }
        }
        if ((R(g, GTSSR) & bit) && !g->running) {
            gpt_start(g);
            gpt_update_pins(s, i);
        }
    }
}

static void gpt_write32(RA4M1 *s, RA4M1Gpt *g, uint32_t ofs, uint32_t v)
{
    uint32_t mask = gpt_mask(g), cnt = gpt_count(g);
    int i;

    switch (ofs) {
    case GTSTR:     /* the same in every channel: one bit per channel */
        for (i = 0; i < RA4M1_NUM_GPT; i++) {
            if (v & (1u << i)) {
                gpt_start(&s->gpt[i]);
                gpt_update_pins(s, i);
            }
        }
        return;
    case GTSTP:
        for (i = 0; i < RA4M1_NUM_GPT; i++) {
            if (v & (1u << i)) {
                gpt_stop(&s->gpt[i]);
                gpt_update_pins(s, i);
            }
        }
        return;
    case GTCLR:
        for (i = 0; i < RA4M1_NUM_GPT; i++) {
            if (v & (1u << i)) {
                R(&s->gpt[i], GTCNT) = 0;
                if (s->gpt[i].running) {
                    gpt_reanchor(&s->gpt[i], 0);
                }
            }
        }
        return;
    case GTCR:
        R(g, GTCR) = v & ~GTCR_CST;
        if (v & GTCR_CST) {
            gpt_start(g);
        } else {
            gpt_stop(g);
        }
        gpt_timing_changed(g, cnt);
        break;
    case GTST:      /* flags are cleared by writing 0 */
        gpt_flags(g);
        R(g, GTST) = (R(g, GTST) & ~ST_FLAGS) | (R(g, GTST) & v & ST_FLAGS);
        return;
    case GTBER:
        R(g, GTBER) = v & ~BER_CCRSWT;
        if (v & BER_CCRSWT) {
            R(g, GTCCRA) = R(g, GTCCRC);
            R(g, GTCCRB) = R(g, GTCCRE);
        }
        break;
    case GTCNT:
        R(g, GTCNT) = v & mask;
        if (g->running) {
            gpt_reanchor(g, v & mask);
        }
        return;
    case GTPR:
        R(g, GTPR) = v & mask;
        gpt_timing_changed(g, cnt);
        break;
    case GTPBR:
        R(g, GTPBR) = v & mask;
        if (!(R(g, GTBER) & BER_BD1) && ((R(g, GTBER) >> 20) & 3)) {
            R(g, GTPR) = v & mask;
            gpt_timing_changed(g, cnt);
        }
        break;
    case GTCCRA:
    case GTCCRB:
        R(g, ofs) = v & mask;
        gpt_timing_changed(g, cnt);
        break;
    case GTCCRC:
        R(g, GTCCRC) = v & mask;
        if (!(R(g, GTBER) & BER_BD0) && ((R(g, GTBER) >> 16) & 3)) {
            R(g, GTCCRA) = v & mask;
            gpt_timing_changed(g, cnt);
        }
        break;
    case GTCCRE:
        R(g, GTCCRE) = v & mask;
        if (!(R(g, GTBER) & BER_BD0) && ((R(g, GTBER) >> 18) & 3)) {
            R(g, GTCCRB) = v & mask;
            gpt_timing_changed(g, cnt);
        }
        break;
    default:
        R(g, ofs) = v;
        break;
    }
    gpt_update_pins(s, g->ch);
}

static uint32_t gpt_read32(RA4M1 *s, RA4M1Gpt *g, uint32_t ofs)
{
    uint32_t run = 0;
    int i;

    switch (ofs) {
    case GTSTR:
    case GTSTP:
        for (i = 0; i < RA4M1_NUM_GPT; i++) {
            run |= s->gpt[i].running ? 1u << i : 0;
        }
        return ofs == GTSTR ? run : ~run;
    case GTCR:
        return R(g, GTCR) | (g->running ? GTCR_CST : 0);
    case GTCNT:
        return gpt_count(g);
    case GTST:
        gpt_flags(g);
        return R(g, GTST);
    default:
        return R(g, ofs);
    }
}

static uint32_t gpt_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    int ch = ofs / 0x100;
    uint8_t b[4];

    if (ch >= RA4M1_NUM_GPT) {
        return 0;
    }
    ofs &= 0xFF;
    stl_le_p(b, gpt_read32(s, &s->gpt[ch], ofs & ~3u));
    return ldn_le_p(b + (ofs & 3), size);
}

static void gpt_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    int ch = ofs / 0x100;
    RA4M1Gpt *g;
    uint8_t b[4];

    if (ch >= RA4M1_NUM_GPT) {
        return;
    }
    g = &s->gpt[ch];
    ofs &= 0xFF;
    if (size != 4) {
        /* Part of a register: the other bytes stay as they read now */
        stl_le_p(b, gpt_read32(s, g, ofs & ~3u));
        stn_le_p(b + (ofs & 3), size, v);
        v = ldl_le_p(b);
    }
    gpt_write32(s, g, ofs & ~3u, v);
}

void ra4m1_gpt_reset(RA4M1 *s)
{
    int i, ofs;

    for (i = 0; i < RA4M1_NUM_GPT; i++) {
        RA4M1Gpt *g = &s->gpt[i];
        uint32_t mask = gpt_mask(g);

        timer_del(g->timer);
        g->running = false;
        memset(g->regs, 0, sizeof(g->regs));
        for (ofs = GTCCRA; ofs <= GTPBR + 4; ofs += 4) {
            R(g, ofs) = mask;
        }
    }
    /* Nothing owns a pin any more: tell the outside before the ports reset */
    for (i = 0; i < (int)NUM_GPT_PINS; i++) {
        if (g_last_duty[i] != 0xFFFFFFFFu) {
            g_last_duty[i] = 0xFFFFFFFFu;
            g_last_hz[i] = 0;
            ra4m1_out_pwm(s, gpt_pins[i].port, gpt_pins[i].pin, 0xFFFFFFFFu, 0);
        }
    }
}

void ra4m1_gpt_init(RA4M1 *s)
{
    int i;

    for (i = 0; i < RA4M1_NUM_GPT; i++) {
        s->gpt[i].s = s;
        s->gpt[i].ch = i;
        s->gpt[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, gpt_fire, &s->gpt[i]);
    }
    for (i = 0; i < (int)NUM_GPT_PINS; i++) {
        g_last_duty[i] = 0xFFFFFFFFu;
    }
    ra4m1_add_block(s, 0x40078000, RA4M1_NUM_GPT * 0x100, gpt_read, gpt_write,
                    NULL);
}
