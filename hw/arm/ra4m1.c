/*
 * Renesas RA4M1 (R7FA4M1AB) machine for the Arduino UNO R4.
 * Peripherals are modelled from the FSP register headers and the RA4M1 manual.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/core/irq.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "ra4m1.h"

#define FLASH_SIZE      0x40000
#define SKETCH_BASE     0x4000
#define SRAM_BASE       0x20000000
#define SRAM_SIZE       0x8000
#define IDCODE_BASE     0x01010000
#define IDCODE_SIZE     0x10000
#define CPU_HZ          48000000ULL

/* Offsets inside the peripheral window */
#define OFS(a)          ((a) - RA4M1_PERIPH_BASE)
#define FCACHE          OFS(0x4001C000)
#define SYSTEM          OFS(0x4001E000)
#define ICU_IELSR       OFS(0x40006300)
#define IR_BIT          (1u << 16)
#define ELCR            OFS(0x40041000)
#define ELSR(n)         OFS(0x40041010 + 4 * (n))   /* 0 GPT A, 1 GPT B */

void ra4m1_add_block(RA4M1 *s, uint32_t addr, uint32_t size, RA4M1Read rd,
                     RA4M1Write wr, void *dev)
{
    RA4M1Block *b = &s->block[s->nblocks++];

    assert(s->nblocks <= RA4M1_MAX_BLOCKS);
    b->base = OFS(addr);
    b->size = size;
    b->read = rd;
    b->write = wr;
    b->dev = dev;
}

/* ---- Clocks ---- */

uint64_t ra4m1_pclk_hz(RA4M1 *s, char which)
{
    uint32_t div = ldl_le_p(s->regs + SYSTEM + 0x20); /* SCKDIVCR */
    uint64_t src;
    int shift;

    switch (s->regs[SYSTEM + 0x26] & 7) { /* SCKSCR */
    case 0:
        src = 48000000;     /* HOCO: the R4's option bytes select 48 MHz */
        break;
    case 1:
        src = 8000000;      /* MOCO */
        break;
    case 2:
        src = 32768;        /* LOCO */
        break;
    default:
        src = CPU_HZ;
        break;
    }
    switch (which) {
    case 'A':
        shift = 12;
        break;
    case 'B':
        shift = 8;
        break;
    case 'C':
        shift = 4;
        break;
    default:
        shift = 0;
        break;
    }
    return src >> ((div >> shift) & 7);
}

/* ---- ICU: events to NVIC lines ---- */

void ra4m1_event(RA4M1 *s, int event)
{
    int n;

    /* ELC: the event may start or clear timers */
    if (s->regs[ELCR] & 0x80) {
        for (n = 0; n < 2; n++) {
            if (lduw_le_p(s->regs + ELSR(n)) == event) {
                ra4m1_gpt_elc(s, n);
            }
        }
    }
    ra4m1_dmac_event(s, event);
    for (n = 0; n < RA4M1_NUM_IRQ; n++) {
        if ((s->ielsr[n] & 0x1FF) == (uint32_t)event) {
            if ((s->ielsr[n] & RA4M1_IELSR_DTCE) && !ra4m1_dtc_event(s, n)) {
                continue;   /* the DTC took it: no interrupt for the CPU */
            }
            s->ielsr[n] |= IR_BIT;
            qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->armv7m), n), 1);
        }
    }
}

static uint32_t icu_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    uint8_t b[4];

    stl_le_p(b, s->ielsr[ofs / 4]);
    return ldn_le_p(b + (ofs & 3), size);
}

static void icu_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    int n = ofs / 4;
    uint8_t b[4];
    uint32_t old = s->ielsr[n], val;

    stl_le_p(b, old);
    stn_le_p(b + (ofs & 3), size, v);
    val = ldl_le_p(b);
    /* IR can only be cleared by software */
    if (!(old & IR_BIT)) {
        val &= ~IR_BIT;
    }
    s->ielsr[n] = val;
    if ((old & IR_BIT) && !(val & IR_BIT)) {
        qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->armv7m), n), 0);
    }
    if ((old ^ val) & 0x1FF) {
        ra4m1_gpt_icu_changed(s);   /* a timer event may have a listener now */
    }
}

/* ---- Peripheral window ---- */

static uint32_t guest_pc(void)
{
    return current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0;
}

static void trace_access(RA4M1 *s, hwaddr a, unsigned size, bool wr, uint32_t v)
{
    gpointer key = GUINT_TO_POINTER((guint)((a << 1) | wr));

    if (s->trace && !g_hash_table_contains(s->seen, key)) {
        g_hash_table_add(s->seen, key);
        fprintf(stderr, "[io] %s 0x%08x size %u val 0x%x pc~0x%x\n",
                wr ? "W" : "R", (uint32_t)(RA4M1_PERIPH_BASE + a), size, v,
                guest_pc());
        fflush(stderr);
    }
}

static uint64_t periph_read(void *opaque, hwaddr a, unsigned size)
{
    RA4M1 *s = opaque;
    uint32_t v;
    int i;

    for (i = 0; i < s->nblocks; i++) {
        RA4M1Block *b = &s->block[i];

        if (a >= b->base && a - b->base < b->size) {
            return b->read(s, b->dev, a - b->base, size);
        }
    }
    v = ldn_le_p(s->regs + a, size);
    switch (a) {
    case SYSTEM + 0x3C: { /* OSCSF: the clocks that are on are stable */
        uint8_t st = 0;
        if (!(s->regs[SYSTEM + 0x36] & 1)) {
            st |= 1 << 0;   /* HOCO */
        }
        if (!(s->regs[SYSTEM + 0x32] & 1)) {
            st |= 1 << 3;   /* main oscillator */
        }
        if (!(s->regs[SYSTEM + 0x2A] & 1)) {
            st |= 1 << 5;   /* PLL */
        }
        v = st;
        break;
    }
    case SYSTEM + 0xA0: /* OPCCR: OPCMTSF always "transition done" */
        v &= ~0x10u;
        break;
    case FCACHE + 0x104: /* FCACHEIV: invalidate is done at once */
        v = 0;
        break;
    }
    trace_access(s, a, size, false, v);
    return v;
}

static void periph_write(void *opaque, hwaddr a, uint64_t v, unsigned size)
{
    RA4M1 *s = opaque;
    int i;

    for (i = 0; i < s->nblocks; i++) {
        RA4M1Block *b = &s->block[i];

        if (a >= b->base && a - b->base < b->size) {
            b->write(s, b->dev, a - b->base, v, size);
            return;
        }
    }
    trace_access(s, a, size, true, v);
    stn_le_p(s->regs + a, size, v);
}

static const MemoryRegionOps periph_ops = {
    .read = periph_read,
    .write = periph_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4, .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 4, .unaligned = true },
};

/* The chip runs: from now on a reset is a software reset unless told otherwise */
static void ra4m1_runstate(void *opaque, bool running, RunState state)
{
    RA4M1 *s = opaque;

    if (running && s->reset_cause == RA4M1_RESET_POWERON) {
        s->reset_cause = RA4M1_RESET_SOFTWARE;
    }
}

static void ra4m1_reset_regs(void *opaque)
{
    RA4M1 *s = opaque;

    /* CWSF (RSTSR2 bit 0) survives every reset but power-on */
    if (s->reset_cause != RA4M1_RESET_POWERON) {
        s->rstsr2 = s->regs[SYSTEM + 0x411] & 1;
    } else {
        s->rstsr2 = 0;
    }
    memset(s->regs, 0, RA4M1_PERIPH_SIZE);
    /* Reset status: RSTSR0.PORF power-on, RSTSR1 bit 1 WDTRF, bit 2 SWRF; the RESET pin clears all */
    switch (s->reset_cause) {
    case RA4M1_RESET_POWERON:
        s->regs[SYSTEM + 0x410] = 0x01;
        break;
    case RA4M1_RESET_WDT:
        s->regs[SYSTEM + 0xC0] = 0x02;
        break;
    case RA4M1_RESET_SOFTWARE:
        s->regs[SYSTEM + 0xC0] = 0x04;
        break;
    default:
        break;
    }
    s->regs[SYSTEM + 0x411] = s->rstsr2;
    /* QEMU resets twice before the first run: those stay power-on resets */
    if (runstate_is_running()) {
        s->reset_cause = RA4M1_RESET_SOFTWARE;   /* unless a pin / WDT says otherwise */
    }
    ra4m1_wdt_reset(s);
    stl_le_p(s->regs + SYSTEM + 0x20, 0x44044444); /* SCKDIVCR */
    s->regs[SYSTEM + 0x26] = 1;                    /* SCKSCR = MOCO */
    s->regs[SYSTEM + 0x2A] = 1;                    /* PLLCR: off */
    s->regs[SYSTEM + 0x32] = 1;                    /* MOSCCR: off */
    s->regs[SYSTEM + 0x36] = 1;                    /* HOCOCR: off */
    s->regs[SYSTEM + 0xA0] = 2;                    /* OPCCR */
    s->regs[SYSTEM + 0x4B1] = 0x10;                /* VBTSR: VBTBOK */
    memset(s->ielsr, 0, sizeof(s->ielsr));
    ra4m1_rtc_reset(s);
    ra4m1_flash_reset(s);
    ra4m1_can_reset(s);
    ra4m1_ctsu_reset(s);
    ra4m1_matrix_reset(s);
    ra4m1_bus_reset(s);     /* before the ports: buses and PWM off, then the pins float */
    ra4m1_gpt_reset(s);
    ra4m1_dac_reset(s);
    ra4m1_port_reset(s);
    ra4m1_agt_reset(s);
    ra4m1_sci_reset(s);
    ra4m1_wifi_reset(s);
    ra4m1_usb_reset(s);
    ra4m1_adc_reset(s);
    ra4m1_link_reset(s);
}

/*
 * Firmware: a .bin is placed at 0x4000 (what the Arduino bootloader does);
 * an Intel .hex has absolute addresses.
 */
static void load_hex(uint8_t *flash, const char *text, const char *name)
{
    uint32_t base = 0;
    const char *p = text;

    while ((p = strchr(p, ':'))) {
        unsigned n, adr, type, i, b;

        if (sscanf(p + 1, "%2x%4x%2x", &n, &adr, &type) != 3) {
            break;
        }
        if (type == 1) {
            break;
        } else if (type == 4 && n == 2) {
            sscanf(p + 9, "%4x", &base);
            base <<= 16;
        } else if (type == 2 && n == 2) {
            sscanf(p + 9, "%4x", &base);
            base <<= 4;
        } else if (type == 0) {
            for (i = 0; i < n; i++) {
                if (sscanf(p + 9 + 2 * i, "%2x", &b) != 1) {
                    ra4m1_fail("%s: bad hex line", name);
                }
                if (base + adr + i < FLASH_SIZE) {
                    flash[base + adr + i] = b;
                }
            }
        }
        p++;
    }
}

static void load_firmware(uint8_t *flash, const char *name)
{
    gchar *data;
    gsize len;
    GError *err = NULL;
    uint32_t sp, pc;

    memset(flash, 0xFF, FLASH_SIZE);
    if (!name) {
        ra4m1_fail("no firmware file");
    }
    if (!g_file_get_contents(name, &data, &len, &err)) {
        ra4m1_fail("cannot read %s: %s", name, err->message);
    }
    if (len && data[0] == ':') {
        load_hex(flash, data, name);
    } else {
        if (len > FLASH_SIZE - SKETCH_BASE) {
            ra4m1_fail("%s is larger than the 256 KB flash: it is not a sketch "
                       "for the UNO R4", name);
        }
        memcpy(flash + SKETCH_BASE, data, len);
    }
    g_free(data);
    /* We have no bootloader: the reset vector goes straight to the sketch. */
    memcpy(flash, flash + SKETCH_BASE, 8);
    sp = ldl_le_p(flash);
    pc = ldl_le_p(flash + 4);
    if (sp <= SRAM_BASE || sp > SRAM_BASE + SRAM_SIZE ||
        !(pc & 1) || pc <= SKETCH_BASE || pc >= FLASH_SIZE) {
        ra4m1_fail("%s is not a sketch for the UNO R4 (SP 0x%08x, reset 0x%08x):"
                   " choose board \"Arduino UNO R4 WiFi\" or \"Arduino UNO R4 Minima\""
                   " in the IDE", name, sp,
                   pc);
    }
}

/* ---- Machine ---- */

static void ra4m1_init(MachineState *machine)
{
    RA4M1 *s = g_new0(RA4M1, 1);
    MemoryRegion *sysmem = get_system_memory();
    Clock *sysclk;
    DeviceState *armv7m;

    s->machine = machine;
    s->trace = getenv("RA4M1_TRACE") != NULL;
    s->seen = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->regs = g_malloc0(RA4M1_PERIPH_SIZE);

    sysclk = clock_new(OBJECT(machine), "SYSCLK");
    clock_set_hz(sysclk, CPU_HZ);

    memory_region_init_rom(&s->flash, NULL, "ra4m1.flash",
                           FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, 0, &s->flash);
    memory_region_init_ram(&s->sram, NULL, "ra4m1.sram", SRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, SRAM_BASE, &s->sram);
    memory_region_init_rom(&s->idcode, NULL, "ra4m1.idcode",
                           IDCODE_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, IDCODE_BASE, &s->idcode);
    memory_region_init_io(&s->periph, OBJECT(machine), &periph_ops, s,
                          "ra4m1.periph", RA4M1_PERIPH_SIZE);
    memory_region_add_subregion(sysmem, RA4M1_PERIPH_BASE, &s->periph);

    ra4m1_link_init(s);
    load_firmware(memory_region_get_ram_ptr(&s->flash),
                  machine->kernel_filename);
    memset(memory_region_get_ram_ptr(&s->idcode), 0xFF, IDCODE_SIZE);

    object_initialize_child(OBJECT(machine), "armv7m", &s->armv7m, TYPE_ARMV7M);
    armv7m = DEVICE(&s->armv7m);
    qdev_prop_set_uint32(armv7m, "num-irq", RA4M1_NUM_IRQ);
    qdev_prop_set_uint8(armv7m, "num-prio-bits", 4);
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m4"));
    qdev_prop_set_bit(armv7m, "enable-bitband", true);
    qdev_connect_clock_in(armv7m, "cpuclk", sysclk);
    object_property_set_link(OBJECT(&s->armv7m), "memory", OBJECT(sysmem),
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), &error_fatal);

    ra4m1_add_block(s, 0x40006300, RA4M1_NUM_IRQ * 4, icu_read, icu_write,
                    NULL);
    ra4m1_port_init(s);
    ra4m1_agt_init(s);
    ra4m1_sci_init(s);
    ra4m1_adc_init(s);
    ra4m1_gpt_init(s);
    ra4m1_dac_init(s);
    ra4m1_bus_init(s);
    ra4m1_rtc_init(s);
    ra4m1_can_init(s);
    ra4m1_ctsu_init(s);
    ra4m1_matrix_init(s);
    ra4m1_wifi_init(s, machine->kernel_cmdline);
    ra4m1_usb_init(s, machine->kernel_cmdline);
    ra4m1_wdt_init(s);
    s->reset_cause = RA4M1_RESET_POWERON;
    qemu_add_vm_change_state_handler(ra4m1_runstate, s);
    {
        /* The file name may have spaces: it is the rest of the command line */
        const char *cmd = machine->kernel_cmdline;
        const char *df = cmd ? strstr(cmd, "dflash=") : NULL;

        ra4m1_flash_init(s, df && df[7] ? df + 7 : NULL);
    }

    ra4m1_reset_regs(s);
    qemu_register_reset(ra4m1_reset_regs, s);
    armv7m_load_kernel(s->armv7m.cpu, NULL, 0, FLASH_SIZE);
    ra4m1_link_start(s);
}

static void ra4m1_machine_init(MachineClass *mc)
{
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-m4"),
        NULL
    };

    mc->desc = "Renesas RA4M1 (Arduino UNO R4)";
    mc->init = ra4m1_init;
    mc->valid_cpu_types = valid_cpu_types;
}

DEFINE_MACHINE_ARM("ra4m1-unor4", ra4m1_machine_init)
