/*
 * RA4M1 DAC12, channel 0 on P014 (A0 on the UNO R4). analogWrite(A0, value).
 * The output is the fraction value / 4095 of the reference: the model makes the
 * voltage. Channel 1 has no pin on this board.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"

#define DACR        4
#define DADPR       5
#define DACR_DAOE0  (1u << 6)
#define DADPR_LEFT  (1u << 7)
#define DAC_PORT    0
#define DAC_PIN     14
#define OFF         0xFFFFFFFFu

static uint32_t g_last = OFF;

static void dac_update(RA4M1 *s)
{
    uint32_t v = lduw_le_p(s->dac);

    if (s->dac[DADPR] & DADPR_LEFT) {
        v >>= 4;
    }
    v = (s->dac[DACR] & DACR_DAOE0) ? (v & 0xFFF) : OFF;
    if (v != g_last) {
        g_last = v;
        ra4m1_out_dac(s, DAC_PORT, DAC_PIN, v);
    }
}

static uint32_t dac_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    return ldn_le_p(s->dac + ofs, size);
}

static void dac_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    stn_le_p(s->dac + ofs, size, v);
    dac_update(s);
}

void ra4m1_dac_reset(RA4M1 *s)
{
    memset(s->dac, 0, sizeof(s->dac));
    s->dac[DACR] = 0x1F;
    dac_update(s);
}

void ra4m1_dac_init(RA4M1 *s)
{
    ra4m1_add_block(s, 0x4005E000, sizeof(s->dac), dac_read, dac_write, NULL);
}
