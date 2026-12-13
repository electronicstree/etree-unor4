/*
 * RA4M1 ADC14: software-started scans. Inputs come from the Proteus model as
 * a fraction of the 5V rail (AVCC), with the rail and the AREF pin in volts,
 * so every reference of ADHVREFCNT works: AVCC, VREFH0 (AREF pin), the
 * internal 1.43 V, or none (discharge). Group and trigger modes: later.
 *
 * The Arduino core writes AR_INTERNAL_1_5V / 2_0V / 2_5V (25 / 29 / 31, codes
 * for other RA chips) into ADHVREFCNT as they are: on the RA4M1 that is
 * HVSEL 1 (AREF pin) for 1.5 V and 2.0 V and HVSEL 3 (no reference) for 2.5 V.
 * The model does what the register says, as the chip does.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"

#define ADCSR       0x00
#define ADANSA0     0x04
#define ADANSA1     0x06
#define ADCER       0x0E
#define ADEXICR     0x12
#define ADTSDR      0x1A
#define ADOCDR      0x1C
#define ADDR0       0x20
#define ADHVREFCNT  0x8A
#define V_INTERNAL  1.43    /* internal reference (the core's AR_INTERNAL_VOLTAGE) */
#define V_TEMP      1.05    /* temperature sensor output at about 25 C */
#define AN_AVCC     16      /* P500 / AN016: 5V through 1 / 8.33 on the board */
#define ADST        0x8000u
#define ADIE        0x1000u
#define NS_PER_CH   2000    /* about right for 14 bits with default sampling */
#define EV_SCAN_END 41

static uint16_t reg16(RA4M1Adc *d, uint32_t ofs)
{
    return lduw_le_p(d->regs + ofs);
}

static int adc_channels(RA4M1Adc *d)
{
    return ctpop16(reg16(d, ADANSA0)) + ctpop16(reg16(d, ADANSA1)) +
           ctpop16(reg16(d, ADEXICR) & 0x0300);
}

/* The high reference now (volts); 0 = none (HVSEL 3, discharge) */
static double adc_ref(RA4M1Adc *d)
{
    switch (d->regs[ADHVREFCNT] & 3) {
    case 0:
        return d->avcc_uv / 1e6;
    case 1:
        return d->aref_uv / 1e6;
    case 2:
        return V_INTERNAL;
    default:
        return 0.0;
    }
}

/* volts -> code of the set resolution and alignment */
static uint16_t adc_code_v(RA4M1Adc *d, double volts)
{
    static const int bits[4] = { 12, 10, 8, 14 };
    uint16_t er = reg16(d, ADCER);
    int b = bits[(er >> 1) & 3];
    double ref = adc_ref(d), full = (1u << b) - 1;
    uint32_t code;

    if (volts <= 0.0) {
        code = 0;
    } else if (ref < 0.01 || volts >= ref) {
        code = full;
    } else {
        code = (uint32_t)(volts / ref * full + 0.5);
    }

    return (er & 0x8000) ? code << (16 - b) : code;  /* ADRFMT: left aligned */
}

/* An input given as 0..65535 of the rail */
static uint16_t adc_code(RA4M1Adc *d, uint32_t frac16)
{
    return adc_code_v(d, frac16 / 65535.0 * (d->avcc_uv / 1e6));
}

static void adc_done(void *opaque)
{
    RA4M1Adc *d = opaque;
    uint16_t csr = reg16(d, ADCSR);
    uint32_t mask = reg16(d, ADANSA0) | ((uint32_t)reg16(d, ADANSA1) << 16);
    int ch;

    for (ch = 0; ch < 28; ch++) {
        if (mask & (1u << ch)) {
            stw_le_p(d->regs + ADDR0 + 2 * ch, adc_code(d, d->input[ch]));
        }
    }
    /* Temperature sensor about 25 C and internal reference: not from pins */
    if (reg16(d, ADEXICR) & 0x0100) {
        stw_le_p(d->regs + ADTSDR, adc_code_v(d, V_TEMP));
    }
    if (reg16(d, ADEXICR) & 0x0200) {
        stw_le_p(d->regs + ADOCDR, adc_code_v(d, V_INTERNAL));
    }
    if (((csr >> 13) & 3) != 2) {   /* not continuous */
        stw_le_p(d->regs + ADCSR, csr & ~ADST);
    } else {
        timer_mod(d->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  NS_PER_CH * MAX(adc_channels(d), 1));
    }
    if (csr & ADIE) {
        ra4m1_event(d->s, EV_SCAN_END);
    }
}

static uint32_t adc_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    RA4M1Adc *d = dev;

    return ldn_le_p(d->regs + ofs, size);
}

static void adc_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    RA4M1Adc *d = dev;
    uint16_t old = reg16(d, ADCSR), now;

    /* The result registers are read only */
    if (ofs >= ADDR0 && ofs < ADDR0 + 2 * 28) {
        return;
    }
    stn_le_p(d->regs + ofs, size, v);
    if (ofs <= ADCSR + 1) {
        now = reg16(d, ADCSR);
        if ((now & ADST) && !(old & ADST)) {
            timer_mod(d->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      NS_PER_CH * MAX(adc_channels(d), 1));
        } else if (!(now & ADST) && (old & ADST)) {
            timer_del(d->timer);
        }
    }
}

void ra4m1_adc_input(RA4M1 *s, int channel, uint32_t frac16)
{
    if (channel == 0x100) {
        s->adc.avcc_uv = frac16;        /* here: microvolts */
    } else if (channel == 0x101) {
        s->adc.aref_uv = frac16;
    } else if (channel >= 0 && channel < 28 && channel != AN_AVCC) {
        s->adc.input[channel] = MIN(frac16, 65535u);
    }
}

void ra4m1_adc_reset(RA4M1 *s)
{
    timer_del(s->adc.timer);
    memset(s->adc.regs, 0, sizeof(s->adc.regs));
}

void ra4m1_adc_init(RA4M1 *s)
{
    s->adc.s = s;
    s->adc.avcc_uv = 5000000;           /* until the model says otherwise */
    s->adc.aref_uv = 0;
    s->adc.input[AN_AVCC] = (uint32_t)(65535 / 8.33 + 0.5);
    s->adc.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, adc_done, &s->adc);
    ra4m1_add_block(s, 0x4005C000, 0x100, adc_read, adc_write, &s->adc);
}
