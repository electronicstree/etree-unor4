/*
 * RA4M1 USBFS (USB full-speed device) for the UNO R4 Minima, plus a fake PC
 * host inside the engine.
 *
 * On the Minima `Serial` is native USB: TinyUSB's dcd_rusb2.c drives this
 * block. The host here plugs the board in, enumerates it (device and
 * configuration descriptors, address, configuration), sends the CDC line
 * coding and DTR, then moves CDC data: what the sketch prints goes out as
 * link UART 0 (Serial), bytes from the model's UART 0 come back as CDC data.
 *
 * Modelled from what dcd_rusb2.c uses (core 1.6.0): one buffer per pipe,
 * no double buffering, no DMA. The interrupt is level-like: whenever a status
 * that is enabled is set and the ICU line has no request pending, the event
 * is raised again.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "ra4m1.h"

#define USB_BASE        0x40090000
#define USB_SIZE        0x410
#define EV_USBFS_INT    51

/* Register offsets (rusb2_reg_t) */
#define R_SYSCFG        0x000
#define R_SYSSTS0       0x004
#define R_DVSTCTR0      0x008
#define R_CFIFO         0x014
#define R_D0FIFO        0x018
#define R_D1FIFO        0x01C
#define R_CFIFOSEL      0x020
#define R_CFIFOCTR      0x022
#define R_D0FIFOSEL     0x028
#define R_D0FIFOCTR     0x02A
#define R_D1FIFOSEL     0x02C
#define R_D1FIFOCTR     0x02E
#define R_INTENB0       0x030
#define R_BRDYENB       0x036
#define R_NRDYENB       0x038
#define R_BEMPENB       0x03A
#define R_INTSTS0       0x040
#define R_BRDYSTS       0x046
#define R_NRDYSTS       0x048
#define R_BEMPSTS       0x04A
#define R_FRMNUM        0x04C
#define R_USBADDR       0x050
#define R_USBREQ        0x054
#define R_USBVAL        0x056
#define R_USBINDX       0x058
#define R_USBLENG       0x05A
#define R_DCPMAXP       0x05E
#define R_DCPCTR        0x060
#define R_PIPESEL       0x064
#define R_PIPECFG       0x068
#define R_PIPEMAXP      0x06C
#define R_PIPEPERI      0x06E
#define R_PIPECTR1      0x070   /* PIPE1CTR .. PIPE9CTR, 2 bytes each */
#define R_PIPETR1       0x090   /* PIPE1TRE, PIPE1TRN .. PIPE5, 4 bytes each */

#define SYSCFG_DPRPU    0x0010
#define SYSCFG_SCKE     0x0400

/* INTSTS0 */
#define IS_VBINT        0x8000
#define IS_RESM         0x4000
#define IS_SOFR         0x2000
#define IS_DVST         0x1000
#define IS_CTRT         0x0800
#define IS_BEMP         0x0400
#define IS_NRDY         0x0200
#define IS_BRDY         0x0100
#define IS_VBSTS        0x0080
#define IS_VALID        0x0008
#define IS_LATCHED      (IS_VBINT | IS_RESM | IS_SOFR | IS_DVST | IS_CTRT)

/* PIPEnCTR / DCPCTR */
#define CTR_BSTS        0x8000
#define CTR_INBUFM      0x4000
#define CTR_ACLRM       0x0200
#define CTR_SQCLR       0x0100
#define CTR_CCPL        0x0004
#define CTR_PID         0x0003
#define PID_NAK         0
#define PID_BUF         1

/* FIFO control */
#define FCTR_BVAL       0x8000
#define FCTR_BCLR       0x4000
#define FCTR_FRDY       0x2000
#define FSEL_ISEL       0x0020

#define PIPECFG_TYPE(v) (((v) >> 14) & 3)
#define PIPECFG_SHTNAK  0x0080
#define PIPECFG_DIR     0x0010
#define TRE_TRENB       0x0200
#define TRE_TRCLR       0x0100

#define NPIPE           10
#define PKT             64
#define RXQ             4096

/* The host's steps */
enum {
    H_WAIT_PULLUP,      /* until the device switches its D+ pull-up on */
    H_RESET,            /* bus reset */
    H_DEV_DESC,
    H_SET_ADDRESS,
    H_CFG_HEAD,
    H_CFG_ALL,
    H_SET_CONFIG,
    H_LINE_CODING,
    H_LINE_STATE,
    H_RUN,              /* configured: CDC data both ways */
};

/* A control transfer */
enum { C_IDLE, C_DATA_IN, C_DATA_OUT, C_STATUS };

typedef struct RA4M1Usb {
    RA4M1 *s;
    QEMUTimer *timer;
    bool log;
    bool dbg;               /* RA4M1_USBDBG: every register step */

    /* registers */
    uint16_t syscfg, dvstctr0, intenb0, brdyenb, nrdyenb, bempenb;
    uint16_t latched, dvsq, ctsq;
    bool valid;
    uint16_t brdysts, nrdysts, bempsts;
    uint16_t usbaddr, req, val, indx, leng;
    uint16_t dcpmaxp, cfifosel, d0fifosel, d1fifosel, pipesel;
    uint16_t pipecfg[NPIPE], pipemaxp[NPIPE], pipeperi[NPIPE];
    uint16_t pid[NPIPE], aclrm[NPIPE];
    uint16_t tre[NPIPE], trn[NPIPE], trncnt[NPIPE];
    uint16_t physlew, dpusr0r[4];

    /* one buffer per pipe */
    uint8_t buf[NPIPE][PKT];
    int len[NPIPE];         /* bytes in the buffer */
    int rd[NPIPE];          /* read position (OUT data) */
    bool in_ready[NPIPE];   /* IN: a whole packet waits for the host */
    bool ccpl;              /* the device asked for the status stage */

    /* host */
    int step;
    int64_t wait_until;     /* the host does nothing before this time */
    int cphase;
    uint8_t setup[8];
    uint8_t cdata[512];
    int clen, cgot;
    bool out_given, stalled;
    uint16_t cfg_total;
    int comm_if, data_in_ep, data_out_ep;
    uint32_t baud;
    int64_t tx_free;        /* the PC reads the next IN packet at this time */
    uint8_t rxq[RXQ];
    int rx_head, rx_n;
    char *inject;           /* RA4M1_USB_RX: text sent once after DTR, for tests */
} RA4M1Usb;

static RA4M1Usb usb;

static int64_t now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static void ulog(const char *fmt, ...) G_GNUC_PRINTF(1, 2);
static void ulog(const char *fmt, ...)
{
    va_list ap;

    if (!usb.log) {
        return;
    }
    fprintf(stderr, "[usb] %.6f ", now_ns() / 1e9);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
    fflush(stderr);
}

/* ---- interrupt ---- */

static uint16_t intsts0(void)
{
    uint16_t v = usb.latched | IS_VBSTS | (usb.dvsq << 4) | usb.ctsq;

    if (usb.valid) {
        v |= IS_VALID;
    }
    if (usb.brdysts & usb.brdyenb) {
        v |= IS_BRDY;
    }
    if (usb.bempsts & usb.bempenb) {
        v |= IS_BEMP;
    }
    if (usb.nrdysts & usb.nrdyenb) {
        v |= IS_NRDY;
    }
    return v;
}

static void update_irq(void)
{
    RA4M1 *s = usb.s;
    int n;

    if (!(intsts0() & usb.intenb0 & 0xFF00)) {
        return;
    }
    for (n = 0; n < RA4M1_NUM_IRQ; n++) {
        if ((s->ielsr[n] & 0x1FF) == EV_USBFS_INT && (s->ielsr[n] & (1u << 16))) {
            if (usb.dbg) {
                ulog("irq: still pending (sts %04x)", intsts0());
            }
            return;     /* a request is still pending: the handler will see it */
        }
    }
    if (usb.dbg) {
        ulog("irq raised (sts %04x brdy %04x)", intsts0(), usb.brdysts);
    }
    ra4m1_event(s, EV_USBFS_INT);
}

static void kick(int64_t delay)
{
    int64_t t = now_ns() + delay;

    if (t < usb.wait_until) {
        t = usb.wait_until;
    }
    if (!timer_pending(usb.timer) || timer_expire_time_ns(usb.timer) > t) {
        timer_mod(usb.timer, t);
    }
}

/* ---- pipes and FIFOs ---- */

static bool pipe_is_in(int p)
{
    if (p == 0) {
        return (usb.cfifosel & FSEL_ISEL) != 0;
    }
    return (usb.pipecfg[p] & PIPECFG_DIR) != 0;
}

static int pipe_mps(int p)
{
    int m = p ? usb.pipemaxp[p] & 0x7FF : usb.dcpmaxp & 0x7F;

    return m > 0 && m <= PKT ? m : PKT;
}

static void pipe_clear(int p)
{
    usb.len[p] = 0;
    usb.rd[p] = 0;
    usb.in_ready[p] = false;
}

static void fifo_write(int p, uint32_t v, unsigned size)
{
    unsigned i;

    if (p < 0 || p >= NPIPE) {
        return;
    }
    for (i = 0; i < size; i++) {
        if (usb.len[p] < PKT) {
            usb.buf[p][usb.len[p]++] = v >> (8 * i);
        }
    }
    if (usb.len[p] >= pipe_mps(p)) {
        usb.in_ready[p] = true;     /* a full packet goes by itself */
        kick(1000);
    }
}

static uint32_t fifo_read(int p, unsigned size)
{
    uint32_t v = 0;
    unsigned i;

    if (p < 0 || p >= NPIPE) {
        return 0;
    }
    for (i = 0; i < size; i++) {
        if (usb.rd[p] < usb.len[p]) {
            v |= (uint32_t)usb.buf[p][usb.rd[p]++] << (8 * i);
        }
    }
    if (usb.rd[p] >= usb.len[p] && usb.len[p]) {
        pipe_clear(p);              /* all read: the buffer is free again */
        kick(1000);
    }
    return v;
}

static uint16_t fifo_ctr(int p, bool sel_ok)
{
    uint16_t v = sel_ok ? FCTR_FRDY : 0;

    if (p >= 0 && p < NPIPE) {
        v |= (pipe_is_in(p) ? usb.len[p] : usb.len[p] - usb.rd[p]) & 0xFFF;
    }
    return v;
}

static void fifo_ctr_write(int p, uint16_t v)
{
    if (p < 0 || p >= NPIPE) {
        return;
    }
    if (v & FCTR_BCLR) {
        pipe_clear(p);
        kick(1000);
    }
    if ((v & FCTR_BVAL) && pipe_is_in(p)) {
        usb.in_ready[p] = true;     /* short packet (or zero length) */
        kick(1000);
    }
}

static uint16_t pipe_ctr(int p)
{
    uint16_t v = usb.pid[p] | usb.aclrm[p] | CTR_BSTS;

    if (p && pipe_is_in(p) && (usb.in_ready[p] || usb.len[p])) {
        v |= CTR_INBUFM;
    }
    return v;
}

static void pipe_ctr_write(int p, uint16_t v)
{
    if (usb.dbg) {
        ulog("pipe %d ctr <- %04x (len %d ready %d)", p, v, usb.len[p], usb.in_ready[p]);
    }
    usb.pid[p] = v & CTR_PID;
    if (p) {
        usb.aclrm[p] = v & CTR_ACLRM;
        if (v & CTR_ACLRM) {
            pipe_clear(p);
        }
    } else if (v & CTR_CCPL) {
        usb.ccpl = true;
    }
    kick(1000);
}

/* ---- the host ---- */

static void pc_out(uint8_t b)
{
    ra4m1_out_uart(usb.s, 9, b, usb.baud);  /* link UART 0 = Serial */
}

static void start_setup(uint8_t type, uint8_t request, uint16_t value,
                        uint16_t index, uint16_t length)
{
    usb.setup[0] = type;
    usb.setup[1] = request;
    usb.req = type | (request << 8);
    usb.val = value;
    usb.indx = index;
    usb.leng = length;
    usb.clen = length;
    usb.cgot = 0;
    usb.ccpl = false;
    usb.out_given = false;
    usb.stalled = false;
    usb.pid[0] = PID_NAK;           /* a new setup NAKs the DCP */
    pipe_clear(0);
    usb.valid = true;
    if (length == 0) {
        usb.ctsq = 5;               /* control write, no data */
        usb.cphase = C_STATUS;
    } else if (type & 0x80) {
        usb.ctsq = 1;               /* control read data stage */
        usb.cphase = C_DATA_IN;
    } else {
        usb.ctsq = 3;               /* control write data stage */
        usb.cphase = C_DATA_OUT;
    }
    usb.latched |= IS_CTRT;
    ulog("setup %02x %02x %04x %04x %u", type, request, value, index, length);
    update_irq();
}

/* One step of the control transfer. True when it has ended. */
static bool control_poll(void)
{
    if ((usb.pid[0] & 2) && usb.cphase != C_IDLE) {     /* STALL */
        ulog("request %02x %02x stalled", usb.setup[0], usb.setup[1]);
        usb.stalled = true;
        usb.ctsq = 0;
        usb.cphase = C_IDLE;
        return true;
    }
    switch (usb.cphase) {
    case C_DATA_IN:
        if (usb.pid[0] == PID_BUF && usb.in_ready[0]) {
            int n = usb.len[0];

            if (usb.cgot + n > (int)sizeof(usb.cdata)) {
                n = sizeof(usb.cdata) - usb.cgot;
            }
            memcpy(usb.cdata + usb.cgot, usb.buf[0], n);
            usb.cgot += n;
            pipe_clear(0);
            usb.bempsts |= 1;
            if (n < pipe_mps(0) || usb.cgot >= usb.clen) {   /* short packet or all of it */
                usb.ctsq = 2;       /* control read status stage */
                usb.cphase = C_STATUS;
            }
            update_irq();
        }
        return false;
    case C_DATA_OUT:
        if (!usb.out_given && usb.pid[0] == PID_BUF && !usb.len[0]) {
            memcpy(usb.buf[0], usb.cdata, usb.clen);
            usb.len[0] = usb.clen;
            usb.rd[0] = 0;
            usb.out_given = true;
            usb.brdysts |= 1;
            update_irq();
        }
        if (usb.out_given && usb.ccpl) {
            usb.cphase = C_STATUS;
        }
        if (usb.cphase != C_STATUS) {
            return false;
        }
        /* fall through */
    case C_STATUS:
        if (usb.ccpl && usb.pid[0] == PID_BUF) {
            usb.ccpl = false;
            usb.ctsq = 0;           /* idle again: the status stage is done */
            usb.latched |= IS_CTRT;
            usb.cphase = C_IDLE;
            update_irq();
            return true;
        }
        return false;
    default:
        return true;
    }
}

/* The configuration descriptor: the CDC interfaces and the data endpoints */
static void parse_config(void)
{
    int i = 0, cur_class = -1, cur_if = -1;

    usb.comm_if = 0;
    usb.data_in_ep = usb.data_out_ep = -1;
    while (i + 1 < usb.cgot && usb.cdata[i] >= 2) {
        const uint8_t *d = usb.cdata + i;

        if (d[1] == 4 && d[0] >= 9) {           /* interface */
            cur_if = d[2];
            cur_class = d[5];
            if (cur_class == 2) {
                usb.comm_if = cur_if;           /* CDC communication */
            }
        } else if (d[1] == 5 && d[0] >= 7) {    /* endpoint */
            if (cur_class == 0x0A && (d[3] & 3) == 2) {   /* CDC data, bulk */
                if (d[2] & 0x80) {
                    usb.data_in_ep = d[2] & 0xF;
                } else {
                    usb.data_out_ep = d[2] & 0xF;
                }
            }
        }
        i += d[0];
    }
    ulog("CDC: comm interface %d, data IN ep %d, OUT ep %d", usb.comm_if,
         usb.data_in_ep, usb.data_out_ep);
}

static int pipe_of_ep(int ep, bool in)
{
    int p;

    for (p = 1; p < NPIPE; p++) {
        if (PIPECFG_TYPE(usb.pipecfg[p]) && (usb.pipecfg[p] & 0xF) == ep &&
            ((usb.pipecfg[p] & PIPECFG_DIR) != 0) == in) {
            return p;
        }
    }
    return -1;
}

static void next_step(int step, int64_t delay)
{
    usb.step = step;
    usb.wait_until = now_ns() + delay;
    kick(0);
}

static void run_data(void)
{
    int64_t now = now_ns();
    int p;

    /* IN pipes: the PC reads them; CDC data no faster than the baud rate */
    for (p = 1; p < NPIPE; p++) {
        if (!usb.in_ready[p] || !(usb.pipecfg[p] & PIPECFG_DIR)) {
            continue;
        }
        if ((usb.pipecfg[p] & 0xF) == usb.data_in_ep) {
            int i;

            if (now < usb.tx_free) {
                kick(usb.tx_free - now);
                continue;
            }
            for (i = 0; i < usb.len[p]; i++) {
                pc_out(usb.buf[p][i]);
            }
            if (usb.dbg) {
                ulog("IN pipe %d: %d bytes to the PC", p, usb.len[p]);
            }
            usb.tx_free = now + (int64_t)usb.len[p] * 10 * 1000000000LL / usb.baud;
        }
        pipe_clear(p);
        usb.brdysts |= 1 << p;
        update_irq();
    }

    /* OUT: bytes from the PC */
    p = pipe_of_ep(usb.data_out_ep, false);
    if (p > 0 && usb.rx_n && usb.pid[p] == PID_BUF && !usb.len[p]) {
        int n = MIN(usb.rx_n, pipe_mps(p)), i;

        for (i = 0; i < n; i++) {
            usb.buf[p][i] = usb.rxq[usb.rx_head];
            usb.rx_head = (usb.rx_head + 1) % RXQ;
        }
        usb.rx_n -= n;
        usb.len[p] = n;
        usb.rd[p] = 0;
        usb.trncnt[p]++;
        if ((usb.pipecfg[p] & PIPECFG_SHTNAK) &&
            (n < pipe_mps(p) ||
             ((usb.tre[p] & TRE_TRENB) && usb.trncnt[p] >= usb.trn[p]))) {
            usb.pid[p] = PID_NAK;   /* end of the transfer */
        }
        usb.brdysts |= 1 << p;
        update_irq();
    }
}

static void host_poll(void *opaque)
{
    int64_t now = now_ns();

    if (now < usb.wait_until) {
        kick(0);
        return;
    }
    switch (usb.step) {
    case H_WAIT_PULLUP:
        if (usb.syscfg & SYSCFG_DPRPU) {
            ulog("device connected (D+ pull-up)");
            next_step(H_RESET, 10 * 1000000);
        }
        break;
    case H_RESET:
        usb.dvstctr0 = 2;           /* RHST: full speed */
        usb.dvsq = 1;               /* default state */
        usb.latched |= IS_DVST;
        ulog("bus reset");
        update_irq();
        usb.cphase = -1;            /* the next request is not started yet */
        next_step(H_DEV_DESC, 2 * 1000000);
        break;
    default:
        if (usb.step == H_RUN) {
            run_data();
            break;
        }
        if (usb.cphase == -1) {
            switch (usb.step) {
            case H_DEV_DESC:
                start_setup(0x80, 6, 0x0100, 0, 18);
                break;
            case H_SET_ADDRESS:
                /* The hardware answers SET_ADDRESS by itself */
                usb.usbaddr = 5;
                usb.dvsq = 2;       /* address state */
                usb.latched |= IS_DVST;
                update_irq();
                ulog("address 5");
                usb.cphase = -1;
                next_step(H_CFG_HEAD, 2 * 1000000);
                return;
            case H_CFG_HEAD:
                start_setup(0x80, 6, 0x0200, 0, 9);
                break;
            case H_CFG_ALL:
                start_setup(0x80, 6, 0x0200, 0, MIN(usb.cfg_total, sizeof(usb.cdata)));
                break;
            case H_SET_CONFIG:
                start_setup(0x00, 9, 1, 0, 0);
                break;
            case H_LINE_CODING:
                stl_le_p(usb.cdata, usb.baud);
                usb.cdata[4] = 0;   /* 1 stop bit */
                usb.cdata[5] = 0;   /* no parity */
                usb.cdata[6] = 8;   /* 8 data bits */
                start_setup(0x21, 0x20, 0, usb.comm_if, 7);
                break;
            case H_LINE_STATE:
                start_setup(0x21, 0x22, 3, usb.comm_if, 0);     /* DTR + RTS */
                break;
            }
            kick(1000);
            break;
        }
        if (!control_poll()) {
            break;
        }
        /* the request has ended */
        switch (usb.step) {
        case H_DEV_DESC:
            ulog("device descriptor %d bytes, VID %04x PID %04x", usb.cgot,
                 lduw_le_p(usb.cdata + 8), lduw_le_p(usb.cdata + 10));
            break;
        case H_CFG_HEAD:
            usb.cfg_total = lduw_le_p(usb.cdata + 2);
            break;
        case H_CFG_ALL:
            parse_config();
            break;
        case H_SET_CONFIG:
            usb.dvsq = 3;           /* configured */
            ulog("configured");
            break;
        case H_LINE_STATE:
            ulog("DTR on: Serial is open (%u baud)", usb.baud);
            if (usb.inject) {
                int i;

                for (i = 0; usb.inject[i] && usb.rx_n < RXQ; i++) {
                    usb.rxq[(usb.rx_head + usb.rx_n++) % RXQ] = usb.inject[i];
                }
            }
            break;
        }
        usb.cphase = -1;
        next_step(usb.step + 1, 1000000);
        break;
    }
}

/* A byte from the model's UART 0. False: USB is not in use, use the SCI. */
bool ra4m1_usb_rx(RA4M1 *s, uint8_t byte)
{
    if (usb.step == H_WAIT_PULLUP) {
        return false;
    }
    if (usb.rx_n < RXQ) {
        usb.rxq[(usb.rx_head + usb.rx_n++) % RXQ] = byte;
    }
    if (usb.step == H_RUN) {
        kick(1000);
    }
    return true;
}

/* ---- registers ---- */

static int curpipe(uint16_t sel)
{
    return sel & 0xF;
}

static uint32_t usb_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    uint32_t v = 0;
    uint8_t b[4];

    switch (ofs) {
    case R_CFIFO:
        return fifo_read(curpipe(usb.cfifosel), size);
    case R_D0FIFO:
        return fifo_read(curpipe(usb.d0fifosel), size);
    case R_D1FIFO:
        return fifo_read(curpipe(usb.d1fifosel), size);
    }
    ofs &= ~1u;
    switch (ofs) {
    case R_SYSCFG:
        v = usb.syscfg;
        break;
    case R_SYSSTS0:
        v = 1;                      /* LNST: J state */
        break;
    case R_DVSTCTR0:
        v = usb.dvstctr0;
        break;
    case R_CFIFOSEL:
        v = usb.cfifosel;
        break;
    case R_CFIFOCTR:
        v = fifo_ctr(curpipe(usb.cfifosel), true);
        break;
    case R_D0FIFOSEL:
        v = usb.d0fifosel;
        break;
    case R_D0FIFOCTR:
        v = fifo_ctr(curpipe(usb.d0fifosel), curpipe(usb.d0fifosel) != 0);
        break;
    case R_D1FIFOSEL:
        v = usb.d1fifosel;
        break;
    case R_D1FIFOCTR:
        v = fifo_ctr(curpipe(usb.d1fifosel), curpipe(usb.d1fifosel) != 0);
        break;
    case R_INTENB0:
        v = usb.intenb0;
        break;
    case R_BRDYENB:
        v = usb.brdyenb;
        break;
    case R_NRDYENB:
        v = usb.nrdyenb;
        break;
    case R_BEMPENB:
        v = usb.bempenb;
        break;
    case R_INTSTS0:
        v = intsts0();
        break;
    case R_BRDYSTS:
        v = usb.brdysts;
        break;
    case R_NRDYSTS:
        v = usb.nrdysts;
        break;
    case R_BEMPSTS:
        v = usb.bempsts;
        break;
    case R_FRMNUM:
        v = (now_ns() / 1000000) & 0x7FF;
        break;
    case R_USBADDR:
        v = usb.usbaddr;
        break;
    case R_USBREQ:
        v = usb.req;
        break;
    case R_USBVAL:
        v = usb.val;
        break;
    case R_USBINDX:
        v = usb.indx;
        break;
    case R_USBLENG:
        v = usb.leng;
        break;
    case R_DCPMAXP:
        v = usb.dcpmaxp;
        break;
    case R_DCPCTR:
        v = pipe_ctr(0);
        break;
    case R_PIPESEL:
        v = usb.pipesel;
        break;
    case R_PIPECFG:
        v = usb.pipesel < NPIPE ? usb.pipecfg[usb.pipesel] : 0;
        break;
    case R_PIPEMAXP:
        v = usb.pipesel < NPIPE ? usb.pipemaxp[usb.pipesel] : 0;
        break;
    case R_PIPEPERI:
        v = usb.pipesel < NPIPE ? usb.pipeperi[usb.pipesel] : 0;
        break;
    case 0x0F0:
        v = usb.physlew;
        break;
    default:
        if (ofs >= R_PIPECTR1 && ofs < R_PIPECTR1 + 18) {
            v = pipe_ctr(1 + (ofs - R_PIPECTR1) / 2);
        } else if (ofs >= R_PIPETR1 && ofs < R_PIPETR1 + 20) {
            int p = 1 + (ofs - R_PIPETR1) / 4;

            v = (ofs & 2) ? usb.trncnt[p] : usb.tre[p];
        } else if (ofs >= 0x400 && ofs < 0x408) {
            v = usb.dpusr0r[(ofs - 0x400) / 2];
        }
        break;
    }
    /* 32-bit reads span two 16-bit registers: build them from the halves */
    if (size == 4 && !(ofs & 2)) {
        v |= usb_read(s, dev, ofs + 2, 2) << 16;
        return v;
    }
    stl_le_p(b, v);
    return ldn_le_p(b + (ofs & 1), MIN(size, 2u));
}

static void usb_write16(uint32_t ofs, uint16_t v);

static void usb_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    switch (ofs) {
    case R_CFIFO:
        fifo_write(curpipe(usb.cfifosel), v, size);
        return;
    case R_D0FIFO:
        fifo_write(curpipe(usb.d0fifosel), v, size);
        return;
    case R_D1FIFO:
        fifo_write(curpipe(usb.d1fifosel), v, size);
        return;
    }
    if (size == 4) {
        usb_write16(ofs, v & 0xFFFF);
        usb_write16(ofs + 2, v >> 16);
        return;
    }
    if (size == 1) {
        /* a byte write: merge it into the 16-bit register */
        uint32_t old = usb_read(s, dev, ofs & ~1u, 2);

        v = (ofs & 1) ? (old & 0x00FF) | (v << 8) : (old & 0xFF00) | (v & 0xFF);
        ofs &= ~1u;
    }
    usb_write16(ofs, v);
}

static void usb_write16(uint32_t ofs, uint16_t v)
{
    switch (ofs) {
    case R_SYSCFG:
        usb.syscfg = v;
        if (v & SYSCFG_DPRPU) {
            kick(1000);
        }
        break;
    case R_DVSTCTR0:
        usb.dvstctr0 = (usb.dvstctr0 & 7) | (v & ~7u);
        break;
    case R_CFIFOSEL:
        usb.cfifosel = v;
        break;
    case R_CFIFOCTR:
        fifo_ctr_write(curpipe(usb.cfifosel), v);
        break;
    case R_D0FIFOSEL:
        usb.d0fifosel = v;
        break;
    case R_D0FIFOCTR:
        fifo_ctr_write(curpipe(usb.d0fifosel), v);
        break;
    case R_D1FIFOSEL:
        usb.d1fifosel = v;
        break;
    case R_D1FIFOCTR:
        fifo_ctr_write(curpipe(usb.d1fifosel), v);
        break;
    case R_INTENB0:
        usb.intenb0 = v;
        update_irq();
        break;
    case R_BRDYENB:
        usb.brdyenb = v;
        update_irq();
        break;
    case R_NRDYENB:
        usb.nrdyenb = v;
        update_irq();
        break;
    case R_BEMPENB:
        usb.bempenb = v;
        update_irq();
        break;
    case R_INTSTS0:
        /* write 0 clears; VALID is cleared the same way */
        usb.latched &= v | ~IS_LATCHED;
        if (!(v & IS_VALID)) {
            usb.valid = false;
            kick(1000);
        }
        break;
    case R_BRDYSTS:
        usb.brdysts &= v;
        if (usb.dbg) {
            ulog("BRDYSTS <- %04x -> %04x", v, usb.brdysts);
        }
        break;
    case R_NRDYSTS:
        usb.nrdysts &= v;
        break;
    case R_BEMPSTS:
        usb.bempsts &= v;
        break;
    case R_DCPMAXP:
        usb.dcpmaxp = v;
        break;
    case R_DCPCTR:
        pipe_ctr_write(0, v);
        break;
    case R_PIPESEL:
        usb.pipesel = v & 0xF;
        break;
    case R_PIPECFG:
        if (usb.pipesel && usb.pipesel < NPIPE) {
            usb.pipecfg[usb.pipesel] = v;
        }
        break;
    case R_PIPEMAXP:
        if (usb.pipesel && usb.pipesel < NPIPE) {
            usb.pipemaxp[usb.pipesel] = v;
        }
        break;
    case R_PIPEPERI:
        if (usb.pipesel && usb.pipesel < NPIPE) {
            usb.pipeperi[usb.pipesel] = v;
        }
        break;
    case 0x0F0:
        usb.physlew = v;
        break;
    default:
        if (ofs >= R_PIPECTR1 && ofs < R_PIPECTR1 + 18) {
            pipe_ctr_write(1 + (ofs - R_PIPECTR1) / 2, v);
        } else if (ofs >= R_PIPETR1 && ofs < R_PIPETR1 + 20) {
            int p = 1 + (ofs - R_PIPETR1) / 4;

            if (ofs & 2) {
                usb.trn[p] = v;
            } else {
                usb.tre[p] = v & TRE_TRENB;
                if (v & TRE_TRCLR) {
                    usb.trncnt[p] = 0;
                }
            }
        } else if (ofs >= 0x400 && ofs < 0x408) {
            usb.dpusr0r[(ofs - 0x400) / 2] = v;
        }
        break;
    }
}

void ra4m1_usb_reset(RA4M1 *s)
{
    QEMUTimer *t = usb.timer;
    bool log = usb.log, dbg = usb.dbg;
    uint32_t baud = usb.baud;
    char *inject = usb.inject;

    timer_del(t);
    memset(&usb, 0, sizeof(usb));
    usb.s = s;
    usb.timer = t;
    usb.log = log;
    usb.dbg = dbg;
    usb.baud = baud;
    usb.inject = inject;
    usb.dcpmaxp = 0x40;
    usb.cphase = -1;
    usb.step = H_WAIT_PULLUP;
    usb.data_in_ep = usb.data_out_ep = -1;
}

void ra4m1_usb_init(RA4M1 *s, const char *cmdline)
{
    const char *p = cmdline ? strstr(cmdline, "usbbaud=") : NULL;
    const char *rx = getenv("RA4M1_USB_RX");

    usb.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, host_poll, NULL);
    usb.log = getenv("RA4M1_PINLOG") || getenv("RA4M1_TRACE") ||
              getenv("RA4M1_USBLOG");
    usb.dbg = usb.log && getenv("RA4M1_USBDBG");
    usb.baud = p ? strtoul(p + 8, NULL, 10) : 0;
    if (usb.baud < 300 || usb.baud > 4000000 || usb.baud == 1200) {
        usb.baud = 9600;    /* 1200 with DTR off would start the bootloader */
    }
    if (rx) {
        usb.inject = g_strcompress(rx);
    }
    ra4m1_add_block(s, USB_BASE, USB_SIZE, usb_read, usb_write, NULL);
    ra4m1_usb_reset(s);
}
