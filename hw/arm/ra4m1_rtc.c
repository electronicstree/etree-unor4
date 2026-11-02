/*
 * RA4M1 RTC in calendar mode. Keeps BCD counters, moved on once a second of
 * virtual time. It goes on running through a chip reset, like the real one; its
 * interrupts are off after a reset because the ICU forgot them.
 *
 * Not modelled: binary count mode, 12-hour mode, the 30-second adjust, time capture,
 * and the clock error adjustment registers (stored only).
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"

#define R64CNT      0x00
#define RSECCNT     0x02
#define RMINCNT     0x04
#define RHRCNT      0x06
#define RWKCNT      0x08
#define RDAYCNT     0x0A
#define RMONCNT     0x0C
#define RYRCNT      0x0E
#define RSECAR      0x10
#define RMINAR      0x12
#define RHRAR       0x14
#define RWKAR       0x16
#define RDAYAR      0x18
#define RMONAR      0x1A
#define RYRAR       0x1C
#define RYRAREN     0x1E
#define RCR1        0x22
#define RCR2        0x24

#define RCR1_AIE    0x01
#define RCR1_CIE    0x02
#define RCR1_PIE    0x04
#define RCR2_START  0x01
#define RCR2_RESET  0x02
#define AR_ENB      0x80

#define EV_ALARM    38
#define EV_PERIOD   39
#define EV_CARRY    40

static int from_bcd(uint8_t v)
{
    return (v >> 4) * 10 + (v & 15);
}

static uint8_t to_bcd(int v)
{
    return ((v / 10) << 4) | (v % 10);
}

/* Carry from seconds to the year: returns the new value, *carry when it wrapped */
static void bump(uint8_t *reg, int lo, int hi, bool *carry)
{
    int v = from_bcd(*reg) + 1;

    *carry = v > hi;
    *reg = to_bcd(*carry ? lo : v);
}

static int days_in_month(int mon, int yr)
{
    static const uint8_t d[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

    if (mon == 2 && yr % 4 == 0) {
        return 29;      /* 00..99 means 2000..2099: every fourth year */
    }
    return d[(mon - 1) % 12];
}

static void next_second(RA4M1Rtc *r)
{
    uint8_t *x = r->regs;
    bool c;

    bump(&x[RSECCNT], 0, 59, &c);
    if (!c) {
        return;
    }
    bump(&x[RMINCNT], 0, 59, &c);
    if (!c) {
        return;
    }
    bump(&x[RHRCNT], 0, 23, &c);
    if (!c) {
        return;
    }
    x[RWKCNT] = (x[RWKCNT] + 1) % 7;
    bump(&x[RDAYCNT], 1, days_in_month(from_bcd(x[RMONCNT]),
                                       from_bcd(x[RYRCNT])), &c);
    if (!c) {
        return;
    }
    bump(&x[RMONCNT], 1, 12, &c);
    if (c) {
        bump(&x[RYRCNT], 0, 99, &c);
    }
}

static bool alarm_field(uint8_t ar, uint8_t cnt, uint8_t mask)
{
    return !(ar & AR_ENB) || (ar & mask) == (cnt & mask);
}

static bool alarm_match(RA4M1Rtc *r)
{
    uint8_t *x = r->regs;

    /* At least one field must be enabled */
    if (!((x[RSECAR] | x[RMINAR] | x[RHRAR] | x[RWKAR] | x[RDAYAR] | x[RMONAR] |
           x[RYRAREN]) & AR_ENB)) {
        return false;
    }
    return alarm_field(x[RSECAR], x[RSECCNT], 0x7F) &&
           alarm_field(x[RMINAR], x[RMINCNT], 0x7F) &&
           alarm_field(x[RHRAR], x[RHRCNT], 0x3F) &&
           alarm_field(x[RWKAR], x[RWKCNT], 0x07) &&
           alarm_field(x[RDAYAR], x[RDAYCNT], 0x3F) &&
           alarm_field(x[RMONAR], x[RMONCNT], 0x1F) &&
           (!(x[RYRAREN] & AR_ENB) || x[RYRAR] == x[RYRCNT]);
}

static void rtc_second(void *opaque)
{
    RA4M1Rtc *r = opaque;

    r->sec_ns += NANOSECONDS_PER_SECOND;
    timer_mod(r->sec_timer, r->sec_ns + NANOSECONDS_PER_SECOND);
    next_second(r);
    if (r->regs[RCR1] & RCR1_CIE) {
        ra4m1_event(r->s, EV_CARRY);
    }
    if ((r->regs[RCR1] & RCR1_AIE) && alarm_match(r)) {
        ra4m1_event(r->s, EV_ALARM);
    }
}

/* Period from RCR1.PES: 6 = 1/256 s .. 14 = 1 s, 15 = 2 s. 0: off. */
static int64_t period_ns(RA4M1Rtc *r)
{
    int pes = r->regs[RCR1] >> 4;

    if (pes < 6 || !(r->regs[RCR1] & RCR1_PIE) || !(r->regs[RCR2] & RCR2_START)) {
        return 0;
    }
    return pes == 15 ? 2 * NANOSECONDS_PER_SECOND
                     : NANOSECONDS_PER_SECOND >> (14 - pes);
}

static void rtc_period(void *opaque)
{
    RA4M1Rtc *r = opaque;
    int64_t p = period_ns(r);

    if (!p) {
        return;
    }
    r->per_ns += p;
    timer_mod(r->per_timer, r->per_ns);
    ra4m1_event(r->s, EV_PERIOD);
}

static void period_restart(RA4M1Rtc *r)
{
    int64_t p = period_ns(r);

    timer_del(r->per_timer);
    if (p) {
        r->per_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + p;
        timer_mod(r->per_timer, r->per_ns);
    }
}

static void rtc_start_stop(RA4M1Rtc *r, bool on)
{
    timer_del(r->sec_timer);
    if (on) {
        r->sec_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(r->sec_timer, r->sec_ns + NANOSECONDS_PER_SECOND);
    }
}

static uint32_t rtc_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    RA4M1Rtc *r = &s->rtc;

    if (ofs == R64CNT && size == 1) {
        if (!(r->regs[RCR2] & RCR2_START)) {
            return 0;
        }
        return ((qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - r->sec_ns) * 64 /
                NANOSECONDS_PER_SECOND) & 0x7F;
    }
    return ldn_le_p(r->regs + ofs, size);
}

static void rtc_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v, unsigned size)
{
    RA4M1Rtc *r = &s->rtc;
    uint8_t old1 = r->regs[RCR1], old2 = r->regs[RCR2];

    if (ofs == R64CNT) {
        return;
    }
    stn_le_p(r->regs + ofs, size, v);
    if (ofs == RCR2) {
        r->regs[RCR2] &= ~RCR2_RESET;   /* done at once */
        if ((old2 ^ r->regs[RCR2]) & RCR2_START) {
            rtc_start_stop(r, r->regs[RCR2] & RCR2_START);
            period_restart(r);
        }
    } else if (ofs == RCR1 && ((old1 ^ r->regs[RCR1]) & 0xF4)) {
        period_restart(r);
    }
}

/* A chip reset: the calendar goes on; interrupts are off until the sketch sets them again */
void ra4m1_rtc_reset(RA4M1 *s)
{
    RA4M1Rtc *r = &s->rtc;

    r->regs[RCR1] = 0;
    timer_del(r->per_timer);
}

void ra4m1_rtc_init(RA4M1 *s)
{
    RA4M1Rtc *r = &s->rtc;

    r->s = s;
    r->sec_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtc_second, r);
    r->per_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtc_period, r);
    r->regs[RDAYCNT] = 1;
    r->regs[RMONCNT] = 1;
    ra4m1_add_block(s, 0x40044000, sizeof(r->regs), rtc_read, rtc_write, NULL);
}
