/*
 * RA4M1 DTC and DMAC: memory moves started by an event.
 * Used by analogWave (DTC: samples to the DAC) and SoftwareSerial (DMAC: samples to
 * and from a port, at the times of a timer).
 *
 * Their registers are plain storage in the peripheral window; this file acts on
 * them when an event arrives. Moves take no time. Not modelled: software start, the
 * DMAC's offset mode and its source / destination extended repeat areas.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "ra4m1.h"

#define OFS(a)      ((a) - RA4M1_PERIPH_BASE)

/* ---- Memory ---- */

static uint32_t mem_read(hwaddr a, int size)
{
    uint8_t b[4] = { 0 };

    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, b, size);
    return ldl_le_p(b);
}

static void mem_write(hwaddr a, uint32_t v, int size)
{
    uint8_t b[4];

    stl_le_p(b, v);
    address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, b, size);
}

/* Address modes: 0 fixed, 1 offset, 2 increment, 3 decrement */
static uint32_t step(uint32_t a, int mode, int size)
{
    if (mode == 2) {
        return a + size;
    }
    return mode == 3 ? a - size : a;
}

/* ---- DTC ---- */

#define DTCVBR      OFS(0x40005404)
#define DTCST       OFS(0x4000540C)

/* One info block. Returns true when the CPU gets the interrupt. *chain: go on with the next. */
static bool dtc_info(hwaddr info, bool *chain, bool *done)
{
    uint32_t word = mem_read(info, 4);
    uint32_t src = mem_read(info + 4, 4);
    uint32_t dst = mem_read(info + 8, 4);
    uint32_t blocks = mem_read(info + 12, 2);
    uint32_t length = mem_read(info + 14, 2);
    int dm = (word >> 18) & 3, rep_src = (word >> 20) & 1, each = (word >> 21) & 1;
    int cm = (word >> 22) & 3, sm = (word >> 26) & 3;
    int size = 1 << ((word >> 28) & 3), mode = (word >> 30) & 3;
    int n = 1, i;
    bool end = false;
    uint32_t src0 = src, dst0 = dst;

    if (mode == 2) {            /* block: the low byte of length is the block size */
        n = length & 0xFF ? length & 0xFF : 256;
    }
    for (i = 0; i < n; i++) {
        mem_write(dst, mem_read(src, size), size);
        src = step(src, sm, size);
        dst = step(dst, dm, size);
    }
    switch (mode) {
    case 0:                     /* normal */
        length = (length - 1) & 0xFFFF;
        end = length == 0;
        break;
    case 1: {                   /* repeat: high byte reloads the low byte */
        uint32_t lo = ((length & 0xFF) - 1) & 0xFF;
        uint32_t reload = length >> 8;

        if (lo == 0) {
            /* Back to the start of the repeat area */
            int span = (reload ? reload : 256) * size;

            lo = reload;
            if (rep_src) {
                src = sm == 3 ? src + span : (sm == 2 ? src - span : src);
            } else {
                dst = dm == 3 ? dst + span : (dm == 2 ? dst - span : dst);
            }
        }
        length = (reload << 8) | lo;
        break;
    }
    default:                    /* block: the repeat area goes back to its start each block */
        blocks = (blocks - 1) & 0xFFFF;
        end = blocks == 0;
        if (rep_src) {
            src = src0;
        } else {
            dst = dst0;
        }
        break;
    }
    mem_write(info + 4, src, 4);
    mem_write(info + 8, dst, 4);
    mem_write(info + 12, blocks, 2);
    mem_write(info + 14, length, 2);
    *chain = cm == 1 || (cm == 3 && end);
    *done = end;
    /* A repeat transfer never ends: its "end" interrupt does not come */
    return end || (each && !cm);
}

/*
 * An event with IELSR.DTCE reached line n. Returns true when the CPU must get the
 * interrupt as well (transfer finished, or asked for at each transfer).
 */
bool ra4m1_dtc_event(RA4M1 *s, int line)
{
    uint32_t vbr = ldl_le_p(s->regs + DTCVBR);
    hwaddr info;
    bool cpu = false, chain, done = false;
    int guard = 0;

    if (!(s->regs[DTCST] & 1)) {
        return true;    /* the DTC is stopped: the interrupt goes to the CPU */
    }
    info = mem_read(vbr + 4 * line, 4);
    do {
        cpu = dtc_info(info, &chain, &done);
        info += 16;
    } while (chain && ++guard < 16);
    if (done) {
        s->ielsr[line] &= ~RA4M1_IELSR_DTCE;
    }
    return cpu;
}

/* ---- DMAC ---- */

#define DMAC(ch)    OFS(0x40005000 + 0x40 * (ch))
#define DMSAR       0x00
#define DMDAR       0x04
#define DMCRA       0x08
#define DMCRB       0x0C
#define DMTMD       0x10
#define DMINT       0x13
#define DMAMD       0x14
#define DMCNT       0x1C
#define DMSTS       0x1E
#define DTIE        0x10
#define DTIF        0x80
#define DELSR(ch)   OFS(0x40006280 + 4 * (ch))
#define EV_DMAC(ch) (17 + (ch))

static void dmac_transfer(RA4M1 *s, int ch)
{
    uint8_t *r = s->regs + DMAC(ch);
    uint32_t md = lduw_le_p(r + DMTMD), am = lduw_le_p(r + DMAMD);
    uint32_t src = ldl_le_p(r + DMSAR), dst = ldl_le_p(r + DMDAR);
    uint32_t cra = ldl_le_p(r + DMCRA), crb = ldl_le_p(r + DMCRB);
    int size = 1 << ((md >> 8) & 3), mode = (md >> 14) & 3;
    int sm = (am >> 14) & 3, dm = (am >> 6) & 3, dts = (md >> 12) & 3;
    bool end = false;
    int i, n = 1;

    if (mode == 2) {
        n = cra & 0x3FF ? cra & 0x3FF : 1024;
    }
    for (i = 0; i < n; i++) {
        mem_write(dst, mem_read(src, size), size);
        src = step(src, sm, size);
        dst = step(dst, dm, size);
    }
    if (mode == 0) {
        cra = (cra - 1) & 0xFFFF;
        end = cra == 0;
    } else if (mode == 1) {
        uint32_t lo = ((cra & 0x3FF) - 1) & 0x3FF, reload = (cra >> 16) & 0x3FF;

        if (lo == 0) {
            int span = (reload ? reload : 1024) * size;

            lo = reload;
            if (dts == 1) {
                src = sm == 3 ? src + span : (sm == 2 ? src - span : src);
            } else if (dts == 0) {
                dst = dm == 3 ? dst + span : (dm == 2 ? dst - span : dst);
            }
            crb = (crb - 1) & 0xFFFF;
            end = crb == 0;
        }
        cra = (reload << 16) | lo;
    } else {
        crb = (crb - 1) & 0xFFFF;
        end = crb == 0;
    }
    stl_le_p(r + DMSAR, src);
    stl_le_p(r + DMDAR, dst);
    stl_le_p(r + DMCRA, cra);
    stl_le_p(r + DMCRB, crb);
    if (end) {
        r[DMCNT] &= ~1;
        if (r[DMINT] & DTIE) {
            r[DMSTS] |= DTIF;
            ra4m1_event(s, EV_DMAC(ch));
        }
    }
}

bool ra4m1_dmac_listens(RA4M1 *s, int event)
{
    int ch;

    for (ch = 0; ch < 4; ch++) {
        if ((int)(ldl_le_p(s->regs + DELSR(ch)) & 0x1FF) == event) {
            return true;
        }
    }
    return false;
}

void ra4m1_dmac_event(RA4M1 *s, int event)
{
    int ch;

    for (ch = 0; ch < 4; ch++) {
        if ((int)(ldl_le_p(s->regs + DELSR(ch)) & 0x1FF) == event &&
            (s->regs[DMAC(ch) + DMCNT] & 1)) {
            dmac_transfer(s, ch);
        }
    }
}
