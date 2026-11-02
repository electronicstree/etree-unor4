/*
 * RA4M1 CTSU: capacitive touch, as the Arduino_CapacitiveTouch library uses it.
 * For each enabled channel: write event (the DTC loads the settings), a measurement,
 * read event (the DTC takes the counters); then the end event.
 *
 * There is no capacitance here. A pad is "touched" when its pin is pulled low from
 * outside (a button to GND stands for the finger), against a pull-up this block
 * asks for; the LOVE pad has no pin and comes from the board drawing. The counts are
 * chosen so the library's thresholds work; they are not what a real pad gives.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"

#define CR0         0x00
#define CHAC        0x06
#define NUM_CHAC    5
#define ST          0x11
#define SC          0x18
#define RC          0x1A

#define CR0_STRT    0x01
#define CR0_INIT    0x10
#define ST_MEASURE  2       /* any non-zero state: the library looks at the low 3 bits */

#define EV_WRITE    66
#define EV_READ     67
#define EV_END      68

#define STEP_NS     1000
#define MEASURE_NS  500000  /* one channel; an estimate of the library's settings */

#define COUNT_OPEN  8000
#define COUNT_TOUCH 14000   /* the library's example threshold is 2000 above the baseline */

#define TS_LOVE     27

/* The chip's TS channels that have a pin on this board */
static const struct {
    uint8_t ts, port, pin;
} ts_pins[] = {
    { 9, 3, 1 },    /* D0 */
    { 8, 3, 2 },    /* D1 */
    { 13, 1, 4 },   /* D2 */
    { 34, 1, 5 },   /* D3 */
    { 12, 1, 11 },  /* D6 */
    { 11, 3, 4 },   /* D8 */
    { 2, 3, 3 },    /* D9 */
    { 7, 4, 11 },   /* D11 */
    { 6, 4, 10 },   /* D12 */
    { 21, 0, 0 },   /* A1 */
    { 22, 0, 1 },   /* A2 */
};

enum { PH_IDLE, PH_WRITE, PH_MEASURE, PH_READ };

static bool channel_on(RA4M1Ctsu *c, int ts)
{
    return c->regs[CHAC + ts / 8] & (1u << (ts % 8));
}

static bool touched(RA4M1 *s, int ts)
{
    unsigned i;

    if (ts == TS_LOVE) {
        return s->ctsu.love;
    }
    for (i = 0; i < ARRAY_SIZE(ts_pins); i++) {
        if (ts_pins[i].ts == ts) {
            return !(s->port[ts_pins[i].port].input & (1u << ts_pins[i].pin));
        }
    }
    return false;
}

static void arm(RA4M1Ctsu *c, int phase, int64_t ns)
{
    c->phase = phase;
    timer_mod(c->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
}

static void step(void *opaque)
{
    RA4M1Ctsu *c = opaque;
    RA4M1 *s = c->s;
    uint16_t count;

    switch (c->phase) {
    case PH_WRITE:
        /* The next enabled channel, or the end of the round */
        do {
            c->ts++;
        } while (c->ts < NUM_CHAC * 8 && !channel_on(c, c->ts));
        if (c->ts >= NUM_CHAC * 8) {
            c->phase = PH_IDLE;
            c->regs[CR0] &= ~CR0_STRT;
            c->regs[ST] = 0;
            ra4m1_event(s, EV_END);
            break;
        }
        c->regs[ST] = ST_MEASURE;
        ra4m1_event(s, EV_WRITE);
        arm(c, PH_MEASURE, MEASURE_NS);
        break;
    case PH_MEASURE:
        count = touched(s, c->ts) ? COUNT_TOUCH : COUNT_OPEN;
        stw_le_p(c->regs + SC, count);
        stw_le_p(c->regs + RC, COUNT_OPEN);
        ra4m1_event(s, EV_READ);
        arm(c, PH_WRITE, STEP_NS);
        break;
    default:
        break;
    }
}

static void update_pulls(RA4M1 *s, RA4M1Ctsu *c, const uint8_t *old)
{
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(ts_pins); i++) {
        int ts = ts_pins[i].ts;
        uint8_t bit = 1u << (ts % 8);

        if ((old[ts / 8] ^ c->regs[CHAC + ts / 8]) & bit) {
            ra4m1_out_pull(s, ts_pins[i].port, ts_pins[i].pin,
                           c->regs[CHAC + ts / 8] & bit);
        }
    }
}

static uint32_t ctsu_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    return ldn_le_p(s->ctsu.regs + ofs, size);
}

static void ctsu_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v, unsigned size)
{
    RA4M1Ctsu *c = &s->ctsu;
    uint8_t old[NUM_CHAC];

    if (ofs == SC || ofs == RC || ofs == ST) {
        return;
    }
    memcpy(old, c->regs + CHAC, NUM_CHAC);
    stn_le_p(c->regs + ofs, size, v);
    update_pulls(s, c, old);
    if (ofs != CR0) {
        return;
    }
    if (v & CR0_INIT) {
        timer_del(c->timer);
        c->phase = PH_IDLE;
        c->regs[ST] = 0;
        c->regs[CR0] &= ~(CR0_INIT | CR0_STRT);
    } else if ((v & CR0_STRT) && c->phase == PH_IDLE) {
        c->ts = -1;
        /* From a timer: the DTC writes to this block, not from inside this write */
        arm(c, PH_WRITE, STEP_NS);
    }
}

/* The LOVE pad on the board drawing */
void ra4m1_ctsu_love(RA4M1 *s, bool touch)
{
    s->ctsu.love = touch;
}

void ra4m1_ctsu_reset(RA4M1 *s)
{
    RA4M1Ctsu *c = &s->ctsu;

    timer_del(c->timer);
    c->phase = PH_IDLE;
    memset(c->regs, 0, sizeof(c->regs));
}

void ra4m1_ctsu_init(RA4M1 *s)
{
    RA4M1Ctsu *c = &s->ctsu;

    c->s = s;
    c->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, step, c);
    ra4m1_add_block(s, 0x40081000, sizeof(c->regs), ctsu_read, ctsu_write, NULL);
}
