/*
 * RA4M1 data flash: 8 KB at 0x40100000, the memory behind the EEPROM library.
 * Programmed with the flash controller's commands (FACI). Commands finish at once:
 * the chip's erase and write times are not modelled.
 *
 * The contents survive a reset. With -append "... dflash=<file>" (last item) they are
 * also kept in a file, so they survive between simulation runs like a real chip.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"

#define DF_BASE     0x40100000
#define DF_SIZE     0x2000
#define DF_BLOCK    0x400

#define FACI_BASE   0x407EC100  /* registers we model start at offset 0x100 */
#define FSARL       0x08
#define FSARH       0x10
#define FCR         0x14
#define FEARL       0x18
#define FEARH       0x20
#define FSTATR00    0x28
#define FSTATR1     0x2C
#define FWBL0       0x30
#define FSTATR2     0xF0

#define FCR_OPST    0x80
#define CMD_PROGRAM 1
#define CMD_BLANK   3
#define CMD_ERASE   4
#define FRDY        (1u << 6)
#define BCERR       (1u << 3)

#define FENTRYR_ADDR 0x407EFFB2

static uint32_t df_addr(uint16_t lo, uint16_t hi)
{
    /* 0xFE000000 + offset for the data flash */
    return (((uint32_t)hi << 16) | lo) & (DF_SIZE - 1);
}

static void df_save(RA4M1 *s)
{
    FILE *f;

    if (!s->dflash_dirty || !s->dflash_file) {
        s->dflash_dirty = false;
        return;
    }
    s->dflash_dirty = false;
    f = fopen(s->dflash_file, "wb");
    if (!f) {
        fprintf(stderr, "etree-unor4: cannot write %s\n", s->dflash_file);
        fflush(stderr);
        return;
    }
    fwrite(s->dflash, 1, DF_SIZE, f);
    fclose(f);
}

static void df_command(RA4M1 *s, uint8_t cmd)
{
    uint32_t start = df_addr(lduw_le_p(s->faci + FSARL), lduw_le_p(s->faci + FSARH));
    uint32_t end = df_addr(lduw_le_p(s->faci + FEARL), lduw_le_p(s->faci + FEARH));
    uint32_t i;

    switch (cmd & 0x7F) {
    case CMD_PROGRAM:
        /* Flash bits can only go from 1 to 0 */
        s->dflash[start] &= s->faci[FWBL0];
        s->dflash_dirty = true;
        break;
    case CMD_ERASE:
        start &= ~(DF_BLOCK - 1);
        memset(s->dflash + start, 0xFF, end >= start ? end - start + 1 : DF_BLOCK);
        s->dflash_dirty = true;
        break;
    case CMD_BLANK:
        s->faci[FSTATR00] &= ~BCERR;
        for (i = start; i <= end && i < DF_SIZE; i++) {
            if (s->dflash[i] != 0xFF) {
                s->faci[FSTATR00] |= BCERR;
                break;
            }
        }
        break;
    }
}

static uint32_t faci_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    if (ofs == FSTATR1) {
        return (s->faci[FCR] & FCR_OPST) ? FRDY : 0;
    }
    if (ofs == FSTATR2) {
        return 0;   /* no errors */
    }
    return ldn_le_p(s->faci + ofs, size);
}

static void faci_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                       unsigned size)
{
    stn_le_p(s->faci + ofs, size, v);
    if (ofs == FCR && (v & FCR_OPST)) {
        df_command(s, v);
    }
}

/* FENTRYR: the key in the top byte is not stored */
static uint32_t fentry_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    return s->fentryr;
}

static void fentry_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                         unsigned size)
{
    s->fentryr = v & 0xFF;
    if (!s->fentryr) {
        df_save(s);     /* leaving program mode: a good moment to save */
    }
}

static uint32_t df_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    return ldn_le_p(s->dflash + ofs, size);
}

static void df_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v, unsigned size)
{
    /* Only the flash commands change it */
}

void ra4m1_flash_reset(RA4M1 *s)
{
    memset(s->faci, 0, sizeof(s->faci));
    s->fentryr = 0;
}

void ra4m1_flash_init(RA4M1 *s, const char *file)
{
    s->dflash = g_malloc(DF_SIZE);
    memset(s->dflash, 0xFF, DF_SIZE);
    if (file) {
        gchar *data;
        gsize len;

        s->dflash_file = g_strdup(file);
        if (g_file_get_contents(file, &data, &len, NULL)) {
            memcpy(s->dflash, data, MIN(len, DF_SIZE));
            g_free(data);
        }
    }
    ra4m1_add_block(s, DF_BASE, DF_SIZE, df_read, df_write, NULL);
    ra4m1_add_block(s, FACI_BASE, sizeof(s->faci), faci_read, faci_write, NULL);
    ra4m1_add_block(s, FENTRYR_ADDR, 2, fentry_read, fentry_write, NULL);
}
