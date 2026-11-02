/*
 * The UNO R4 WiFi's 12 x 8 LED matrix: 96 charlieplexed LEDs on 11 pins of the chip
 * that are not on any header. The library lights one LED at a time, 10000 times a
 * second. This watches those pins and adds up each LED's lit time; every 20 ms the
 * LEDs that were lit are sent out, only when the picture has changed, so the
 * simulator never has to follow the scanning itself.
 *
 * On or off only: brightness is not modelled.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "ra4m1.h"
#include "r4link.h"

#define NUM_LEDS    96
#define NUM_PINS    11
#define WINDOW_NS   20000000
#define LIT_NS      30000       /* lit for at least this long in a window: about one scan pulse */

/* The pins of the matrix, as in the board's pin table */
static const uint8_t mx_pins[NUM_PINS][2] = {
    { 0, 3 }, { 0, 4 }, { 0, 11 }, { 0, 12 }, { 0, 13 }, { 0, 15 },
    { 2, 4 }, { 2, 5 }, { 2, 6 }, { 2, 12 }, { 2, 13 },
};

/* LED number -> anode, cathode (index in mx_pins) */
static const uint8_t mx_leds[NUM_LEDS][2] = {
    { 7, 3 }, { 3, 7 }, { 7, 4 }, { 4, 7 }, { 3, 4 }, { 4, 3 }, { 7, 8 }, { 8, 7 },
    { 3, 8 }, { 8, 3 }, { 4, 8 }, { 8, 4 }, { 7, 0 }, { 0, 7 }, { 3, 0 }, { 0, 3 },
    { 4, 0 }, { 0, 4 }, { 8, 0 }, { 0, 8 }, { 7, 6 }, { 6, 7 }, { 3, 6 }, { 6, 3 },
    { 4, 6 }, { 6, 4 }, { 8, 6 }, { 6, 8 }, { 0, 6 }, { 6, 0 }, { 7, 5 }, { 5, 7 },
    { 3, 5 }, { 5, 3 }, { 4, 5 }, { 5, 4 }, { 8, 5 }, { 5, 8 }, { 0, 5 }, { 5, 0 },
    { 6, 5 }, { 5, 6 }, { 7, 1 }, { 1, 7 }, { 3, 1 }, { 1, 3 }, { 4, 1 }, { 1, 4 },
    { 8, 1 }, { 1, 8 }, { 0, 1 }, { 1, 0 }, { 6, 1 }, { 1, 6 }, { 5, 1 }, { 1, 5 },
    { 7, 2 }, { 2, 7 }, { 3, 2 }, { 2, 3 }, { 4, 2 }, { 2, 4 }, { 8, 2 }, { 2, 8 },
    { 0, 2 }, { 2, 0 }, { 6, 2 }, { 2, 6 }, { 5, 2 }, { 2, 5 }, { 1, 2 }, { 2, 1 },
    { 7, 10 }, { 10, 7 }, { 3, 10 }, { 10, 3 }, { 4, 10 }, { 10, 4 }, { 8, 10 }, { 10, 8 },
    { 0, 10 }, { 10, 0 }, { 6, 10 }, { 10, 6 }, { 5, 10 }, { 10, 5 }, { 1, 10 }, { 10, 1 },
    { 2, 10 }, { 10, 2 }, { 7, 9 }, { 9, 7 }, { 3, 9 }, { 9, 3 }, { 4, 9 }, { 9, 4 },
};

static int8_t led_of[NUM_PINS][NUM_PINS];

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/* Which LED do the pins light now? -1 = none, or not one clear LED */
static int lit_led(RA4M1 *s)
{
    int hi = -1, lo = -1, i;

    for (i = 0; i < NUM_PINS; i++) {
        RA4M1Port *o = &s->port[mx_pins[i][0]];
        uint16_t bit = 1u << mx_pins[i][1];

        if (o->pdr & bit) {
            if (o->podr & bit) {
                if (hi >= 0) {
                    return -1;
                }
                hi = i;
            } else {
                if (lo >= 0) {
                    return -1;
                }
                lo = i;
            }
        }
    }
    return hi >= 0 && lo >= 0 ? led_of[hi][lo] : -1;
}

/* A port with matrix pins changed */
void ra4m1_matrix_update(RA4M1 *s)
{
    RA4M1Matrix *m = &s->matrix;
    int led = lit_led(s);
    int64_t now;

    if (led == m->cur) {
        return;
    }
    now = now_ns();
    if (m->cur >= 0) {
        m->lit_ns[m->cur] += now - m->since;
    }
    m->cur = led;
    m->since = now;
}

static void send_picture(RA4M1 *s, const uint32_t *w)
{
    RA4M1Matrix *m = &s->matrix;

    if (memcmp(w, m->shown, sizeof(m->shown))) {
        memcpy(m->shown, w, sizeof(m->shown));
        ra4m1_out_raw(E32_EV_MATRIX, 0, w[0], w[1], w[2]);
    }
}

static void window_end(void *opaque)
{
    RA4M1 *s = opaque;
    RA4M1Matrix *m = &s->matrix;
    int64_t now = now_ns();
    uint32_t w[3] = { 0, 0, 0 };
    int i;

    if (m->cur >= 0) {
        m->lit_ns[m->cur] += now - m->since;
        m->since = now;
    }
    for (i = 0; i < NUM_LEDS; i++) {
        if (m->lit_ns[i] >= LIT_NS) {
            w[i / 32] |= 1u << (i % 32);
        }
    }
    memset(m->lit_ns, 0, sizeof(m->lit_ns));
    send_picture(s, w);
    timer_mod(m->timer, now + WINDOW_NS);
}

void ra4m1_matrix_reset(RA4M1 *s)
{
    RA4M1Matrix *m = &s->matrix;
    static const uint32_t none[3] = { 0, 0, 0 };

    memset(m->lit_ns, 0, sizeof(m->lit_ns));
    m->cur = -1;
    send_picture(s, none);
    timer_mod(m->timer, now_ns() + WINDOW_NS);
}

void ra4m1_matrix_init(RA4M1 *s)
{
    int i;

    memset(led_of, -1, sizeof(led_of));
    for (i = 0; i < NUM_LEDS; i++) {
        led_of[mx_leds[i][0]][mx_leds[i][1]] = i;
    }
    s->matrix.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, window_end, s);
}
