/*
 * RA4M1 watchdog timer (WDT) in register-start mode, as the Arduino WDT
 * library uses it through the FSP: WDTCR sets the period and the clock
 * divider, the first refresh (0x00 then 0xFF to WDTRR) starts the count,
 * an underflow or a refresh outside the window resets the chip.
 *
 * Not modelled: the NMI instead of a reset (WDTRCR.RSTIRQS = 0: only the
 * status flag is set), auto-start from the option bytes, the IWDT.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "system/runstate.h"
#include "ra4m1.h"

#define WDT_BASE    0x40044200

#define SR_UNDFF    0x4000
#define SR_REFEF    0x8000

/* WDTCR.CKS -> PCLKB divider (0 = setting not allowed on the chip) */
static uint32_t wdt_div(uint16_t cr)
{
    static const uint16_t div[16] = {
        1, 4, 16, 32, 64, 256, 512, 2048, 8192, 0, 0, 0, 0, 0, 0, 128
    };

    return div[(cr >> 4) & 15];
}

/* WDTCR.TOPS -> counts in one period */
static uint32_t wdt_period(uint16_t cr)
{
    static const uint16_t counts[4] = { 1024, 4096, 8192, 16384 };

    return counts[cr & 3];
}

static int64_t wdt_tick_ns(RA4M1 *s)
{
    uint64_t hz = ra4m1_pclk_hz(s, 'B');
    uint32_t div = wdt_div(s->wdt.cr);

    if (!div) {
        div = 1;
    }
    return (int64_t)div * 1000000000LL / (hz ? hz : 1);
}

/* Counter value now (counts down from period - 1) */
static uint32_t wdt_count(RA4M1 *s)
{
    RA4M1Wdt *w = &s->wdt;
    int64_t ticks;
    uint32_t p = wdt_period(w->cr);

    if (!w->running) {
        return 0;
    }
    ticks = (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - w->start_ns) /
            wdt_tick_ns(s);
    return ticks >= p ? 0 : p - 1 - ticks;
}

static void wdt_fire(RA4M1 *s, uint16_t flag)
{
    RA4M1Wdt *w = &s->wdt;

    w->sr |= flag;
    w->running = false;
    timer_del(w->timer);
    if (w->rcr & 0x80) {
        fprintf(stderr, "[wdt] %.6f %s: chip reset\n",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9,
                flag == SR_UNDFF ? "watchdog underflow" : "refresh outside the window");
        fflush(stderr);
        s->reset_cause = RA4M1_RESET_WDT;
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

static void wdt_timeout(void *opaque)
{
    wdt_fire(opaque, SR_UNDFF);
}

static void wdt_restart(RA4M1 *s)
{
    RA4M1Wdt *w = &s->wdt;

    w->running = true;
    w->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_mod(w->timer, w->start_ns + wdt_period(w->cr) * wdt_tick_ns(s));
}

/*
 * Refresh window: RPSS = where it opens (100 / 75 / 50 / 25 % of the period
 * left), RPES = where it closes (0 / 25 / 50 / 75 % left).
 */
static bool wdt_in_window(RA4M1 *s)
{
    static const uint32_t open_pct[4] = { 25, 50, 75, 100 };
    static const uint32_t close_pct[4] = { 75, 50, 25, 0 };
    uint32_t p = wdt_period(s->wdt.cr);
    uint64_t left = (uint64_t)wdt_count(s) * 100;

    return left <= (uint64_t)open_pct[(s->wdt.cr >> 12) & 3] * p &&
           left >= (uint64_t)close_pct[(s->wdt.cr >> 8) & 3] * p;
}

static void wdt_refresh(RA4M1 *s)
{
    RA4M1Wdt *w = &s->wdt;

    if (w->running && !wdt_in_window(s)) {
        wdt_fire(s, SR_REFEF);
        return;
    }
    w->started = true;      /* WDTCR is fixed from the first refresh on */
    wdt_restart(s);
}

static uint32_t wdt_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    RA4M1Wdt *w = &s->wdt;
    uint32_t v;

    switch (ofs) {
    case 0:
        v = w->rr;
        break;
    case 2:
        v = w->cr;
        break;
    case 4:
        v = (wdt_count(s) & 0x3FFF) | w->sr;
        break;
    case 6:
        v = w->rcr;
        break;
    case 8:
        v = w->cstpr;
        break;
    default:
        v = 0;
        break;
    }
    return size == 1 ? v & 0xFF : v;
}

static void wdt_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    RA4M1Wdt *w = &s->wdt;

    switch (ofs) {
    case 0:
        /* WDTRR: 0x00 then 0xFF refreshes (and the first time starts) */
        if (v == 0xFF && w->rr == 0x00) {
            wdt_refresh(s);
        }
        w->rr = v & 0xFF;
        break;
    case 2:
        if (!w->started) {
            w->cr = v & 0x33F3;
        }
        break;
    case 4:
        /* UNDFF / REFEF: cleared by writing 0 */
        w->sr &= v | ~(SR_UNDFF | SR_REFEF);
        break;
    case 6:
        if (!w->started) {
            w->rcr = v & 0x80;
        }
        break;
    case 8:
        if (!w->started) {
            w->cstpr = v & 0x80;
        }
        break;
    }
}

void ra4m1_wdt_reset(RA4M1 *s)
{
    RA4M1Wdt *w = &s->wdt;

    timer_del(w->timer);
    w->running = w->started = false;
    w->rr = 0xFF;
    w->cr = 0x33F3;
    w->sr = 0;
    w->rcr = 0;
    w->cstpr = 0x80;
}

void ra4m1_wdt_init(RA4M1 *s)
{
    s->wdt.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, wdt_timeout, s);
    ra4m1_add_block(s, WDT_BASE, 0x10, wdt_read, wdt_write, NULL);
}
