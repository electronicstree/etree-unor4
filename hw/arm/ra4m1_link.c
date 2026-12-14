/*
 * Link between the RA4M1 machine and the Proteus model: shared memory + two
 * events (r4link.h). Lockstep like the ESP32 engine: a virtual-clock timer stops
 * the guest at every slice, the model grants the next one.
 *
 * Start: -append "link=<tag> parent=<pid> slice=<us>" (no link: text log only).
 * Needs -icount, so virtual time is exactly the guest's time.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "system/cpu-timers.h"
#include "qemu/seqlock.h"
#include "qemu/thread.h"
#include "qemu/atomic.h"
#include "system/cpu-timers-internal.h"
#include "exec/icount.h"
#include "system/runstate.h"
#include "hw/core/boards.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "r4link.h"
#include "ra4m1.h"

#define MAX_CODE    (RA4M1_NUM_PORTS * 16)
#define OUT_UNKNOWN 0xFF

static E32Shared *g_sh;
static HANDLE g_grant, g_reached, g_parent;
static QEMUTimer *g_timer;
static int64_t g_slice_ns = 100000;
static uint8_t g_pin_of_code[MAX_CODE];     /* port * 16 + pin -> board pin */
static int16_t g_code_of_pin[E32LINK_MAX_PINS];
static bool g_en_held;          /* the RESET pin is low */
static bool g_held_in_reset;    /* the reset for that has been done */
static int g_last_runs = -1;    /* last E32_EV_RESET value sent */
static GString *g_line[10];

void G_NORETURN ra4m1_fail(const char *fmt, ...)
{
    char text[512];
    va_list ap;

    va_start(ap, fmt);
    g_vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    fprintf(stderr, "etree-unor4: %s\n", text);
    fflush(stderr);
    if (g_sh) {
        g_strlcpy(g_sh->errorText, text, sizeof(g_sh->errorText));
        InterlockedExchange(&g_sh->engineState, E32_STATE_FAILED);
        SetEvent(g_reached);
    }
    exit(1);
}

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void push(int type, int a, uint32_t b, uint32_t c, uint32_t r)
{
    E32Event e = { .ns = now_ns(), .type = type, .a = a, .b = b, .c = c,
                   .reserved = r };

    /* Ring full: the model is behind, wait for it */
    while (!e32_push_p(&g_sh->toModel, &e)) {
        if (g_sh->quit) {
            exit(0);
        }
        SetEvent(g_reached);
        Sleep(1);
    }
}

void ra4m1_out_pin(RA4M1 *s, int port, int pin, int state)
{
    int bp;

    if (!g_sh) {
        if (getenv("RA4M1_PINLOG")) {
            static const char * const name[] = { "Z", "0", "1", "pullup" };

            fprintf(stderr, "[pin] %.6f P%d%02d = %s\n", now_ns() / 1e9, port,
                    pin, name[state]);
            fflush(stderr);
        }
        return;
    }
    bp = g_pin_of_code[port * 16 + pin];
    if (!bp) {
        return;     /* not on this board */
    }
    switch (state) {
    case RA_PIN_LOW:
    case RA_PIN_HIGH:
        /* PIN_OUT alone: it also makes the pin an output in the model */
        push(E32_EV_PIN_OUT, bp, state == RA_PIN_HIGH, 0, 0);
        break;
    case RA_PIN_PULLUP:
        push(E32_EV_PULL, bp, 1, 0, 0);
        push(E32_EV_PIN_DIR, bp, 0, 0, 0);
        break;
    default:
        push(E32_EV_PULL, bp, 0, 0, 0);
        push(E32_EV_PIN_DIR, bp, 0, 0, 0);
        break;
    }
}

/* duty1000 = 0xFFFFFFFF: the timer no longer owns the pin */
void ra4m1_out_pwm(RA4M1 *s, int port, int pin, uint32_t duty1000, uint32_t hz)
{
    int bp;

    if (!g_sh) {
        if (getenv("RA4M1_PINLOG")) {
            fprintf(stderr, "[pwm] %.6f P%d%02d duty %u/1000 %% %u Hz\n",
                    now_ns() / 1e9, port, pin, duty1000, hz);
            fflush(stderr);
        }
        return;
    }
    bp = g_pin_of_code[port * 16 + pin];
    if (bp) {
        push(E32_EV_PWM, bp, duty1000, hz, 0);
    }
}

/* value12 = 0xFFFFFFFF: the DAC output is off */
void ra4m1_out_dac(RA4M1 *s, int port, int pin, uint32_t value12)
{
    int bp;

    if (!g_sh) {
        if (getenv("RA4M1_PINLOG")) {
            fprintf(stderr, "[dac] %.6f P%d%02d = %u\n", now_ns() / 1e9, port,
                    pin, value12);
            fflush(stderr);
        }
        return;
    }
    bp = g_pin_of_code[port * 16 + pin];
    if (bp) {
        push(E32_EV_DAC, bp, value12, 0, 0);
    }
}

int ra4m1_board_pin(int code)
{
    return g_sh ? g_pin_of_code[code] : 0;
}

void ra4m1_out_raw(int type, uint32_t a, uint32_t b, uint32_t c, uint32_t r)
{
    if (g_sh) {
        push(type, a, b, c, r);
    }
}

/* The pull-up of a pin a peripheral owns (I2C lines) */
void ra4m1_out_pull(RA4M1 *s, int port, int pin, bool on)
{
    int bp;

    if (g_sh) {
        bp = g_pin_of_code[port * 16 + pin];
        if (bp) {
            push(E32_EV_PULL, bp, on, 0, 0);
        }
    }
}

void ra4m1_out_buspins(RA4M1 *s, int bus, int p0, int p1, int p2, int idle)
{
    uint32_t b = 0;

    if (!g_sh) {
        return;
    }
    if (p0 >= 0) {
        b |= g_pin_of_code[p0];
    }
    if (p1 >= 0) {
        b |= (uint32_t)g_pin_of_code[p1] << 8;
    }
    if (p2 >= 0) {
        b |= (uint32_t)g_pin_of_code[p2] << 16;
    }
    push(E32_EV_BUSPINS, bus, b, idle ? 0x80000000u : 0, 0);
}

/* The bus step took this long outside: the guest's clock catches up */
static void advance_clock(int64_t ns)
{
    if (ns <= 0) {
        return;
    }
    seqlock_write_lock(&timers_state.vm_clock_seqlock,
                       &timers_state.vm_clock_lock);
    qatomic_set(&timers_state.qemu_icount_bias,
                timers_state.qemu_icount_bias + ns);
    seqlock_write_unlock(&timers_state.vm_clock_seqlock,
                         &timers_state.vm_clock_lock);
    /* Work out how far the guest may run again: timers may be due now */
    if (first_cpu) {
        cpu_exit(first_cpu);
    }
}

/*
 * An I2C or SPI step. The guest stands still here while the simulator clocks
 * the bits. Without a link nobody is on the bus.
 */
uint32_t ra4m1_bus_call(int type, int bus, uint32_t b, uint32_t c)
{
    HANDLE h[2] = { g_grant, g_parent };
    LONG seq;

    if (!g_sh) {
        return type == E32_EV_I2C && (b & 0xFF) != 6 ? 1 : 0xFF;
    }
    seq = InterlockedIncrement(&g_sh->busReqSeq);
    push(type, bus, b, c, seq);
    SetEvent(g_reached);    /* wake the model: it stops its slice and does the step */
    for (;;) {
        if (g_sh->quit) {
            exit(0);
        }
        if (InterlockedCompareExchange(&g_sh->busRespSeq, 0, 0) == seq) {
            break;
        }
        if (WaitForMultipleObjects(2, h, FALSE, 200) == WAIT_OBJECT_0 + 1) {
            exit(0);
        }
    }
    advance_clock(g_sh->busElapsedNs);
    return (uint32_t)g_sh->busResp;
}

/* SCI channel -> link UART number: Serial (internal), Serial1 (D0 / D1), Serial2 */
static int uart_of_sci(int ch)
{
    switch (ch) {
    case 9:
        return 0;
    case 2:
        return 1;
    case 1:
        return 2;
    default:
        return 3;
    }
}

static int sci_of_uart(int u)
{
    static const int tab[4] = { 9, 2, 1, 0 };

    return tab[u & 3];
}

/*
 * A UART was switched on or off. Serial1 (SCI2) owns D1 / D0 while it is on:
 * BUSPINS tells the model (bus 4 = its UART number 1). Serial has its own pins.
 */
void ra4m1_out_uart_cfg(RA4M1 *s, int ch, bool on, uint32_t baud)
{
    if (!g_sh) {
        return;
    }
    push(E32_EV_UART_BAUD, uart_of_sci(ch), baud, 0, 0);
    if (ch == 2) {
        uint32_t tx = g_pin_of_code[0x32], rx = g_pin_of_code[0x31];

        push(E32_EV_BUSPINS, 4, on ? (tx | (rx << 8)) : 0, baud, 0);
    }
}

void ra4m1_out_uart(RA4M1 *s, int ch, uint8_t byte, uint32_t baud)
{
    if (g_sh) {
        push(E32_EV_UART_TX, uart_of_sci(ch), byte, baud, 0);
        return;
    }
    if (!g_line[ch]) {
        g_line[ch] = g_string_new(NULL);
    }
    if (byte == '\n') {
        fprintf(stderr, "[sci%d] %.6f %s\n", ch, now_ns() / 1e9,
                g_line[ch]->str);
        fflush(stderr);
        g_string_truncate(g_line[ch], 0);
    } else if (byte != '\r') {
        g_string_append_c(g_line[ch], byte);
    }
}

static void apply_inputs(RA4M1 *s)
{
    E32Event e;

    while (e32_pop_p(&g_sh->toEngine, &e)) {
        switch (e.type) {
        case E32_EV_PIN_IN:
            if (e.a < E32LINK_MAX_PINS && g_code_of_pin[e.a] >= 0) {
                int code = g_code_of_pin[e.a];

                ra4m1_port_input(s, code / 16, code % 16, e.b != 0);
            }
            break;
        case E32_EV_UART_RX:   /* Minima: Serial is USB when the sketch uses it */
            if (e.a != 0 || !ra4m1_usb_rx(s, e.b)) {
                ra4m1_sci_rx(s, sci_of_uart(e.a), e.b);
            }
            break;
        case E32_EV_ADC:
            ra4m1_adc_input(s, e.a, e.b);
            break;
        case E32_EV_TOUCH_V:    /* the LOVE pad: b = 0 touched */
            ra4m1_ctsu_love(s, e.b == 0);
            break;
        case E32_EV_CAN_RX:
            ra4m1_can_rx(s, e.a & 0xF, e.b, e.c, e.reserved);
            break;
        case E32_EV_I2CS:       /* I2C slave: what the master did on the wires */
            ra4m1_iic_slave_event(s, e.a, e.b);
            break;
        case E32_EV_CAN_DONE:
            ra4m1_can_done(s, e.a, e.b);
            break;
        case E32_EV_EN:
            if (!e.b && !g_en_held) {
                g_en_held = true;
                s->reset_cause = RA4M1_RESET_PIN;
                qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
            } else if (e.b && g_en_held) {
                g_en_held = false;
                s->reset_cause = RA4M1_RESET_PIN;
                qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
            }
            break;
        default:
            break;
        }
    }
}

static void lockstep_cb(void *opaque)
{
    RA4M1 *s = opaque;
    HANDLE h[2] = { g_grant, g_parent };
    int64_t now = now_ns(), grant, next;

    e32_store64(&g_sh->reachedNs, now);
    SetEvent(g_reached);
    for (;;) {
        if (g_sh->quit) {
            exit(0);
        }
        grant = e32_load64(&g_sh->grantNs);
        if (grant > now) {
            break;
        }
        if (WaitForMultipleObjects(2, h, FALSE, 200) == WAIT_OBJECT_0 + 1) {
            exit(0);    /* the simulator is gone */
        }
    }
    apply_inputs(s);
    ra4m1_port_slice(s);
    if (g_en_held && g_held_in_reset) {
        /* RESET low: the CPU does not run. Time goes on, the pins stay off. */
        CPU(s->armv7m.cpu)->halted = 1;
        cpu_exit(CPU(s->armv7m.cpu));
    }
    next = now + g_slice_ns;
    timer_mod(g_timer, next < grant ? next : grant);
}

void ra4m1_link_init(RA4M1 *s)
{
    const char *cmd = s->machine->kernel_cmdline;
    char tag[64] = "", map[128], grant[128], reached[128];
    unsigned long parent = 0;
    double slice = 0;
    const char *p;
    HANDLE hmap;
    int i;

    if (!cmd || !cmd[0]) {
        return;
    }
    p = strstr(cmd, "link=");
    if (p) {
        sscanf(p + 5, "%63s", tag);
    }
    p = strstr(cmd, "parent=");
    if (p) {
        parent = strtoul(p + 7, NULL, 10);
    }
    p = strstr(cmd, "slice=");
    if (p) {
        slice = atof(p + 6);
    }
    if (!tag[0] || !parent) {
        return;
    }
    if (!icount_enabled()) {
        ra4m1_fail("-icount is needed with a link");
    }
    if (slice >= 1) {
        g_slice_ns = slice * 1000;
    }
    e32_names(tag, map, grant, reached);
    hmap = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, map);
    if (!hmap) {
        ra4m1_fail("link %s not found", map);
    }
    g_sh = MapViewOfFile(hmap, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(E32Shared));
    if (!g_sh || g_sh->magic != E32LINK_MAGIC ||
        g_sh->version != E32LINK_VERSION ||
        g_sh->structSize != sizeof(E32Shared)) {
        g_sh = NULL;
        ra4m1_fail("link version mismatch (model and engine are from different "
                   "releases)");
    }
    g_grant = OpenEventA(SYNCHRONIZE | EVENT_MODIFY_STATE, FALSE, grant);
    g_reached = OpenEventA(SYNCHRONIZE | EVENT_MODIFY_STATE, FALSE, reached);
    g_parent = OpenProcess(SYNCHRONIZE, FALSE, parent);
    if (!g_grant || !g_reached || !g_parent) {
        ra4m1_fail("cannot open the link events or the parent process");
    }
    memset(g_code_of_pin, 0xFF, sizeof(g_code_of_pin));
    for (i = 1; i <= g_sh->pinmap[0] && i < E32LINK_MAX_PINS; i++) {
        int code = g_sh->pinmap[i];

        if (code >= 0 && code < MAX_CODE) {
            g_pin_of_code[code] = i;
            g_code_of_pin[i] = code;
        }
    }
}

void ra4m1_link_start(RA4M1 *s)
{
    if (!g_sh) {
        return;
    }
    g_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, lockstep_cb, s);
    timer_mod(g_timer, now_ns() + g_slice_ns);
    e32_store64(&g_sh->baseNs, now_ns());
    e32_store64(&g_sh->reachedNs, now_ns());
    g_sh->sliceNs = g_slice_ns;
    InterlockedExchange(&g_sh->engineState, E32_STATE_RUNNING);
    SetEvent(g_reached);
}

void ra4m1_link_reset(RA4M1 *s)
{
    g_held_in_reset = g_en_held;
    if (g_sh && g_sh->engineState == E32_STATE_RUNNING &&
        !(g_en_held && g_last_runs == 0)) {
        g_last_runs = !g_en_held;
        push(E32_EV_RESET, 0, !g_en_held, 0, 0);
    }
}
