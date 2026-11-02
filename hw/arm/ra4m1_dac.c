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
#include "r4link.h"

#define DACR       4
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

/*
 * Op-amp. The library's default channel 0 is the one on the header: + P000 (A1),
 * - P001 (A2), output P002 (A3). The other channels have no pins on this board.
 * The amplifier itself is in the model's analog circuit.
 */
#define AMPC        0x0B
#define AMPMON      0x0C
#define AMP_PLUS    (0 * 16 + 0)
#define AMP_MINUS   (0 * 16 + 1)
#define AMP_OUT     (0 * 16 + 2)

static uint32_t amp_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    if (ofs == AMPMON) {
        return s->opamp[AMPC] & 0xF;    /* it is on as soon as it is asked for */
    }
    return ldn_le_p(s->opamp + ofs, size);
}

static void amp_update(RA4M1 *s, uint8_t old)
{
    uint8_t now = s->opamp[AMPC];

    if ((old ^ now) & 1) {
        ra4m1_out_raw(E32_EV_OPAMP, ra4m1_board_pin(AMP_OUT), now & 1,
                      ra4m1_board_pin(AMP_PLUS) |
                      (ra4m1_board_pin(AMP_MINUS) << 8), 0);
    }
}

static void amp_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v, unsigned size)
{
    uint8_t old = s->opamp[AMPC];

    stn_le_p(s->opamp + ofs, size, v);
    amp_update(s, old);
}

void ra4m1_dac_reset(RA4M1 *s)
{
    uint8_t old = s->opamp[AMPC];

    memset(s->dac, 0, sizeof(s->dac));
    s->dac[DACR] = 0x1F;
    dac_update(s);
    memset(s->opamp, 0, sizeof(s->opamp));
    amp_update(s, old);
}

void ra4m1_dac_init(RA4M1 *s)
{
    ra4m1_add_block(s, 0x4005E000, sizeof(s->dac), dac_read, dac_write, NULL);
    ra4m1_add_block(s, 0x40086000, sizeof(s->opamp), amp_read, amp_write, NULL);
}
