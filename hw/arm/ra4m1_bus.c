/*
 * RA4M1 I2C master (IIC, for Wire) and SPI master (for the SPI library).
 *
 * The bits are clocked by the simulator outside: a bus step is a call over the
 * link that waits for the answer, and the guest's clock then moves on by the
 * time the step took. The I2C steps run from a short timer, not inside the
 * register access: the interrupt code must have returned before the next
 * interrupt of the same line, as on the chip, where the next event is a whole
 * byte later. Polled SPI runs inside the register access.
 *
 * I2C slave mode: see below. Not modelled: 10-bit addresses, arbitration, clock timeouts;
 * SPI slave mode, hardware SSL pins, parity, and interrupts other than RXI / TXI.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "ra4m1.h"
#include "r4link.h"

#define PFS_PMR     (1u << 16)
#define PSEL_SPI    6
#define PSEL_IIC    7

/* ---- I2C ---- */

#define ICCR1       0x00
#define ICCR2       0x01
#define ICMR1       0x02
#define ICMR2       0x03
#define ICFER       0x05
#define ICSER       0x06
#define ICIER       0x07
#define ICSR2       0x09
#define ICBRL       0x10
#define ICBRH       0x11
#define ICDRT       0x12
#define ICDRR       0x13

#define CR1_IICRST  0x40
#define CR2_BBSY    0x80
#define CR2_MST     0x40
#define CR2_TRS     0x20
#define CR2_SP      0x08
#define CR2_RS      0x04
#define CR2_ST      0x02
#define SR2_TDRE    0x80
#define SR2_TEND    0x40
#define SR2_RDRF    0x20
#define SR2_NACKF   0x10
#define SR2_STOP    0x08
#define SR2_START   0x04
#define SR2_AL      0x02
#define SR2_TMOF    0x01
#define IE_TIE      0x80
#define IE_TEIE     0x40
#define IE_RIE      0x20
#define SR2_ERRS    (SR2_NACKF | SR2_STOP | SR2_START | SR2_AL | SR2_TMOF)

/* ICIER bits 0-4 enable the ICSR2 flags in a different order */
static uint8_t eri_flags(uint8_t ie)
{
    return ((ie & 0x10) ? SR2_NACKF : 0) | ((ie & 0x08) ? SR2_STOP : 0) |
           ((ie & 0x04) ? SR2_START : 0) | ((ie & 0x02) ? SR2_AL : 0) |
           ((ie & 0x01) ? SR2_TMOF : 0);
}

enum { OP_NONE, OP_START, OP_ADDR, OP_WRITE, OP_READ };

#define IIC_STEP_NS 10000   /* the interrupt code has returned by then */
#define EV_IIC(ch, n) ((ch) ? 58 + (n) : 53 + (n))  /* n: 0 RXI 1 TXI 2 TEI 3 ERI */

static void iic_events(RA4M1Iic *c, uint8_t flags)
{
    uint8_t ie = c->regs[ICIER];

    if ((flags & SR2_RDRF) && (ie & IE_RIE)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 0));
    }
    if ((flags & SR2_TDRE) && (ie & IE_TIE)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 1));
    }
    if ((flags & SR2_TEND) && (ie & IE_TEIE)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 2));
    }
    if (flags & eri_flags(ie)) {
        ra4m1_event(c->s, EV_IIC(c->ch, 3));
    }
}

static void iic_set(RA4M1Iic *c, uint8_t flags)
{
    uint8_t rising = flags & ~c->regs[ICSR2];

    c->regs[ICSR2] |= flags;
    iic_events(c, rising);
}

/*
 * The chip's SCL / SDA pins on this board: IIC1 on P100 / P101 (A5 / A4,
 * Wire), IIC0 on P400 / P401 (the Qwiic connector, Wire1). SCL is pin 0 and
 * SDA pin 1 of the port in both cases.
 */
static int iic_port(int ch)
{
    return ch ? 1 : 4;
}

static bool iic_pins_ok(RA4M1 *s, int ch)
{
    uint32_t scl = s->port[iic_port(ch)].pfs[0], sda = s->port[iic_port(ch)].pfs[1];

    return (scl & PFS_PMR) && (sda & PFS_PMR) &&
           ((scl >> 24) & 0x1F) == PSEL_IIC && ((sda >> 24) & 0x1F) == PSEL_IIC;
}

static uint32_t iic_hz(RA4M1Iic *c)
{
    uint64_t base = ra4m1_pclk_hz(c->s, 'B') >> ((c->regs[ICMR1] >> 4) & 7);
    uint32_t n = (c->regs[ICBRH] & 0x1F) + (c->regs[ICBRL] & 0x1F) + 2;

    return base / n;
}

/* One step on the wires. No pins on this board: nobody answers, as with no device. */
static uint32_t iic_call(RA4M1Iic *c, int op, uint32_t data)
{
    if (!iic_pins_ok(c->s, c->ch)) {
        return op == 6 ? 0xFF : 1;
    }
    if (!c->owned) {
        c->owned = true;
        ra4m1_out_buspins(c->s, c->ch, iic_port(c->ch) * 16 + 0, iic_port(c->ch) * 16 + 1, -1, 0);
    }
    return ra4m1_bus_call(E32_EV_I2C, c->ch, op | (data << 8), iic_hz(c));
}

static void iic_after_stop(RA4M1Iic *c)
{
    c->regs[ICCR2] &= ~(CR2_BBSY | CR2_MST | CR2_TRS | CR2_SP);
    c->regs[ICSR2] &= ~(SR2_TDRE | SR2_TEND);
    c->reading = false;
    c->addr_phase = false;
}

static void iic_step(void *opaque)
{
    RA4M1Iic *c = opaque;
    int op = c->op;
    uint32_t r;

    c->op = OP_NONE;
    switch (op) {
    case OP_START:
        c->regs[ICCR2] &= ~(CR2_ST | CR2_RS);
        c->regs[ICCR2] |= CR2_BBSY | CR2_MST | CR2_TRS;
        c->regs[ICSR2] &= ~(SR2_TEND | SR2_RDRF);
        c->addr_phase = true;
        c->reading = false;
        iic_set(c, SR2_START | SR2_TDRE);
        break;
    case OP_ADDR:
        /* The address goes out with the START: 0 START + read, 1 START + write */
        r = iic_call(c, (c->tx & 1) ? 0 : 1, c->tx >> 1);
        c->addr_phase = false;
        if (r & 1) {
            iic_set(c, SR2_NACKF);
        } else if (c->tx & 1) {
            c->regs[ICCR2] &= ~CR2_TRS;
            c->reading = true;
            c->rx = 0xFF;           /* the first read of ICDRR is a dummy */
            iic_set(c, SR2_RDRF);
        } else {
            iic_set(c, SR2_TDRE | SR2_TEND);
        }
        break;
    case OP_WRITE:
        r = iic_call(c, 5, c->tx);
        iic_set(c, (r & 1) ? SR2_NACKF : (SR2_TDRE | SR2_TEND));
        break;
    case OP_READ:
        /* ACK or NACK follows from the next step (model: last byte before STOP = NACK) */
        c->rx = iic_call(c, 6, 0);
        iic_set(c, SR2_RDRF);
        break;
    }
    if (c->stop_req && c->op == OP_NONE) {
        c->stop_req = false;
        if (c->regs[ICCR2] & CR2_MST) {
            iic_call(c, 3, 0);
        }
        iic_after_stop(c);
        iic_set(c, SR2_STOP);
    }
}

static void iic_arm(RA4M1Iic *c, int op)
{
    c->op = op;
    timer_mod(c->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + IIC_STEP_NS);
}

/* ---- I2C slave (Wire.begin(address), FSP r_iic_slave) ----
 *
 * The model is the slave on the wires: it ACKs our address and every byte the
 * master writes, and sends the bytes we give it, holding SCL low (clock
 * stretching) while it has none, as the RA4M1 does. Its reports (START +
 * address, byte received, byte sent + the master's ACK, STOP) are queued here
 * and given to the CPU one at a time, in the chip's order: the address byte in
 * ICDRR (RDRF, the driver's dummy read), each data byte (RDRF), a repeated
 * START or a STOP (flag + ERI). The next one waits until the driver has taken
 * the last one, so a slow sketch loses nothing (the chip would stretch SCL).
 * Sending: what the driver writes to ICDRT goes to the model at once, two
 * bytes ahead at most (ICDRT + shift register); TEND and ICMR3.ACKBR follow
 * the master's ACK / NACK of each byte.
 */
#define ICMR3       0x04
#define ICSR1       0x08
#define SARL0       0x0A
#define CR1_ICE     0x80
#define SER_SAR0E   0x01
#define SR1_AAS0    0x01
#define MR3_ACKBR   0x04

enum { SQ_ADDR, SQ_ADDR_RS, SQ_RSTART, SQ_BYTE, SQ_STOP };

static void slave_kick(RA4M1Iic *c)
{
    if (c->sq_n && !timer_pending(c->stimer)) {
        timer_mod(c->stimer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + IIC_STEP_NS);
    }
}

static void slave_push(RA4M1Iic *c, int kind, int data)
{
    if (c->sq_n < (int)ARRAY_SIZE(c->sq)) {
        c->sq[(c->sq_head + c->sq_n) % ARRAY_SIZE(c->sq)] = kind << 8 | (data & 0xFF);
        c->sq_n++;
    }
    slave_kick(c);
}

static void slave_tx_to_model(RA4M1Iic *c, uint8_t v)
{
    ra4m1_out_raw(E32_EV_I2CS_TX, c->ch, v, 0, 0);
    c->s_pending++;
}

/* Nothing left to send for this transaction */
static void slave_tx_clear(RA4M1Iic *c)
{
    if (c->s_pending || c->s_txd_full) {
        ra4m1_out_raw(E32_EV_I2CS_TX, c->ch, 0x100, 0, 0);
    }
    c->s_pending = 0;
    c->s_txd_full = false;
    c->s_tdre_after_addr = false;
}

/* Gives the next queued bus event to the CPU, when it has taken the last one */
static void slave_pump(void *opaque)
{
    RA4M1Iic *c = opaque;

    while (c->sq_n) {
        uint8_t sr = c->regs[ICSR2];
        uint16_t it;
        int kind, data;

        /* The driver has not yet read the last byte / cleared a flag it was told about */
        if ((sr & SR2_RDRF) || (sr & (SR2_START | SR2_STOP) & eri_flags(c->regs[ICIER]))) {
            return;
        }
        it = c->sq[c->sq_head];
        c->sq_head = (c->sq_head + 1) % ARRAY_SIZE(c->sq);
        c->sq_n--;
        kind = it >> 8;
        data = it & 0xFF;
        switch (kind) {
        case SQ_RSTART:             /* repeated START: closes the last transaction */
            slave_tx_clear(c);
            c->regs[ICCR2] &= ~CR2_TRS;
            c->regs[ICSR2] &= ~(SR2_TDRE | SR2_TEND);
            iic_set(c, SR2_START);
            break;
        case SQ_ADDR:
        case SQ_ADDR_RS:
            c->s_active = true;
            c->s_rw = data & 1;
            c->regs[ICSR1] |= SR1_AAS0;
            c->regs[ICCR2] |= CR2_BBSY;
            c->regs[ICCR2] = (c->regs[ICCR2] & ~CR2_TRS) | (c->s_rw ? CR2_TRS : 0);
            c->regs[ICMR3] &= ~MR3_ACKBR;
            if (kind == SQ_ADDR) {
                c->regs[ICSR2] |= SR2_START;    /* the driver's first RXI clears it */
            }
            c->s_tdre_after_addr = c->s_rw;
            c->rx = data;                       /* the address byte: a dummy read */
            iic_set(c, SR2_RDRF);
            break;
        case SQ_BYTE:
            c->rx = data;
            iic_set(c, SR2_RDRF);
            break;
        case SQ_STOP:
            slave_tx_clear(c);
            c->s_active = false;
            c->regs[ICSR1] &= ~SR1_AAS0;
            c->regs[ICCR2] &= ~(CR2_BBSY | CR2_TRS);
            c->regs[ICSR2] &= ~(SR2_TDRE | SR2_TEND);
            iic_set(c, SR2_STOP);
            break;
        }
        /* a flag the driver must clear stops the queue for now */
    }
}

/* Slave on / off, after the driver changed ICCR1, ICSER or SARL0 */
static void slave_conf(RA4M1Iic *c)
{
    int addr = c->regs[SARL0] >> 1;
    bool on = (c->regs[ICCR1] & CR1_ICE) && !(c->regs[ICCR1] & CR1_IICRST) &&
              (c->regs[ICSER] & SER_SAR0E) && addr && !(c->regs[ICCR2] & CR2_MST) &&
              iic_pins_ok(c->s, c->ch);

    if (on == c->slave_on && (!on || addr == c->slave_addr)) {
        return;
    }
    c->slave_on = on;
    c->slave_addr = addr;
    c->sq_n = c->sq_head = 0;
    c->s_active = false;
    c->s_pending = 0;
    c->s_txd_full = false;
    c->s_tdre_after_addr = false;
    timer_del(c->stimer);
    if (on && !c->owned) {
        c->owned = true;
        ra4m1_out_buspins(c->s, c->ch, iic_port(c->ch) * 16 + 0, iic_port(c->ch) * 16 + 1, -1, 0);
    }
    /* 0x40000000: clock stretching while sending (the model holds SCL low) */
    ra4m1_out_raw(E32_EV_I2CS_CONF, c->ch, on ? 0xC0000000u | addr : 0, 0, 0);
}

/* A bus report from the model: op 0 START + address (data 1 = master reads),
 * 1 byte received, 2 byte sent (bit 16 = the master's NACK), 3 STOP */
void ra4m1_iic_slave_event(RA4M1 *s, int bus, uint32_t b)
{
    RA4M1Iic *c;
    int op = b & 0xFF, data = (b >> 8) & 0xFF;

    if (bus < 0 || bus > 1) {
        return;
    }
    c = &s->iic[bus];
    if (!c->slave_on) {
        return;
    }
    switch (op) {
    case 0: {
        /* a START while addressed (the last event is not a STOP) is a repeated START */
        bool rs = c->sq_n ?
            (c->sq[(c->sq_head + c->sq_n - 1) % ARRAY_SIZE(c->sq)] >> 8) != SQ_STOP :
            c->s_active;

        if (rs) {
            slave_push(c, SQ_RSTART, 0);
            slave_push(c, SQ_ADDR_RS, c->slave_addr << 1 | (data & 1));
        } else {
            slave_push(c, SQ_ADDR, c->slave_addr << 1 | (data & 1));
        }
        break;
    }
    case 1:
        slave_push(c, SQ_BYTE, data);
        break;
    case 2:
        if (c->s_pending > 0) {
            c->s_pending--;
        }
        if (b & 0x10000) {
            c->regs[ICMR3] |= MR3_ACKBR;
            iic_set(c, SR2_NACKF);
        } else {
            c->regs[ICMR3] &= ~MR3_ACKBR;
        }
        if (!(b & 0x10000) && c->s_active && c->s_rw) {
            /* the model took a byte: ICDRT moves on (or there is room), TDRE */
            if (c->s_txd_full) {
                c->s_txd_full = false;
                slave_tx_to_model(c, c->s_txd);
            }
            iic_set(c, SR2_TDRE);
        }
        if (!c->s_pending && !c->s_txd_full) {
            iic_set(c, SR2_TEND);
        }
        break;
    case 3:
        slave_push(c, SQ_STOP, 0);
        break;
    }
}

/* The driver wrote ICDRT while the master reads from us */
static void slave_write_dr(RA4M1Iic *c, uint8_t v)
{
    c->regs[ICSR2] &= ~(SR2_TDRE | SR2_TEND);
    if (c->s_pending < 2) {
        slave_tx_to_model(c, v);
        if (c->s_pending < 2) {
            iic_set(c, SR2_TDRE);       /* room for one more */
        }
    } else {
        c->s_txd = v;
        c->s_txd_full = true;
    }
}

/* The driver read ICDRR */
static uint8_t slave_read_dr(RA4M1Iic *c)
{
    c->regs[ICSR2] &= ~SR2_RDRF;
    if (c->s_tdre_after_addr) {         /* master reads: TDRE after the address byte */
        c->s_tdre_after_addr = false;
        iic_set(c, SR2_TDRE);
    }
    slave_kick(c);
    return c->rx;
}

static uint32_t iic_read8(RA4M1Iic *c, uint32_t ofs)
{
    uint8_t v;

    switch (ofs) {
    case ICCR1:
        return c->regs[ICCR1] | 0x0F;   /* SCL and SDA read high when idle */
    case ICDRR:
        if (c->slave_on && !(c->regs[ICCR2] & CR2_MST)) {
            return slave_read_dr(c);
        }
        v = c->rx;
        c->regs[ICSR2] &= ~SR2_RDRF;
        /* Reading the byte starts the next one, unless a STOP or START was asked */
        if (c->reading && c->op == OP_NONE && !c->stop_req &&
            !(c->regs[ICCR2] & (CR2_SP | CR2_RS | CR2_ST))) {
            iic_arm(c, OP_READ);
        }
        return v;
    default:
        return c->regs[ofs];
    }
}

static void iic_write8(RA4M1Iic *c, uint32_t ofs, uint8_t v)
{
    switch (ofs) {
    case ICCR1:
        c->regs[ICCR1] = v;
        if (v & CR1_IICRST) {           /* internal reset: bus state and flags */
            timer_del(c->timer);
            c->op = OP_NONE;
            c->stop_req = false;
            c->regs[ICCR2] = 0;
            c->regs[ICSR2] = 0;
            c->reading = false;
            c->addr_phase = false;
        }
        slave_conf(c);
        break;
    case ICSER:
    case SARL0:
        c->regs[ofs] = v;
        slave_conf(c);
        break;
    case ICCR2:
        if (v & (CR2_ST | CR2_RS)) {
            c->regs[ICCR2] |= v & (CR2_ST | CR2_RS);
            iic_arm(c, OP_START);
        }
        if (v & CR2_SP) {
            c->regs[ICCR2] |= CR2_SP;
            c->stop_req = true;
            if (c->op == OP_NONE) {
                iic_arm(c, OP_NONE);
            }
        }
        break;
    case ICIER: {
        uint8_t old = c->regs[ICIER];
        uint8_t now = v & ~old;         /* newly enabled */

        c->regs[ICIER] = v;
        /* Newly enabled and the flag is already up */
        c->regs[ICIER] = now;
        iic_events(c, c->regs[ICSR2]);
        c->regs[ICIER] = v;
        slave_kick(c);
        break;
    }
    case ICSR2:                         /* flags are cleared by writing 0 */
        c->regs[ICSR2] &= v | SR2_TDRE;
        slave_kick(c);
        break;
    case ICDRT:
        if (c->slave_on && c->s_active && c->s_rw) {
            c->regs[ICDRT] = v;
            slave_write_dr(c, v);
            break;
        }
        c->regs[ICDRT] = v;
        c->tx = v;
        c->regs[ICSR2] &= ~(SR2_TDRE | SR2_TEND);
        iic_arm(c, c->addr_phase ? OP_ADDR : OP_WRITE);
        break;
    case ICDRR:
        break;
    default:
        c->regs[ofs] = v;
        break;
    }
}

static uint32_t iic_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    uint32_t v = 0;
    unsigned i;

    for (i = 0; i < size; i++) {
        v |= iic_read8(dev, ofs + i) << (8 * i);
    }
    return v;
}

static void iic_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    unsigned i;

    for (i = 0; i < size; i++) {
        iic_write8(dev, ofs + i, v >> (8 * i));
    }
}

static void iic_reset(RA4M1Iic *c)
{
    timer_del(c->timer);
    timer_del(c->stimer);
    if (c->slave_on) {
        ra4m1_out_raw(E32_EV_I2CS_CONF, c->ch, 0, 0, 0);
    }
    c->slave_on = c->s_active = c->s_txd_full = c->s_tdre_after_addr = false;
    c->s_pending = c->sq_n = c->sq_head = 0;
    c->op = OP_NONE;
    c->stop_req = false;
    c->reading = false;
    c->addr_phase = false;
    memset(c->regs, 0, sizeof(c->regs));
    c->regs[ICCR1] = 0x1F;
    c->regs[ICMR1] = 0x08;
    c->regs[ICMR2] = 0x06;
    c->regs[ICFER] = 0x72;
    c->regs[ICSER] = 0x09;
    c->regs[ICBRL] = 0xFF;
    c->regs[ICBRH] = 0xFF;
    c->regs[ICDRR] = 0xFF;
}

/* ---- SPI ---- */

#define SPCR        0x00
#define SPSR        0x03
#define SPDR        0x04
#define SPBR        0x0A
#define SPCMD0      0x10
#define SPDCR2      0x20

#define SPCR_SPRIE  0x80
#define SPCR_SPE    0x40
#define SPCR_SPTIE  0x20
#define SPCR_MSTR   0x08
#define SPSR_SPRF   0x80
#define SPSR_SPTEF  0x20
#define EV_SPI_RXI(ch)  (173 + 5 * (ch))   /* SPI0 173, SPI1 178 */
#define EV_SPI_TXI(ch)  (174 + 5 * (ch))

/*
 * SPI pins: RSPCK, MOSI, MISO as port * 16 + pin. UNO R4 WiFi: SPI0 on P102
 * (D13), P411 (D11), P410 (D12). UNO R4 Minima: SPI1 on P111 (D13), P109
 * (D11), P110 (D12). Both channels go to the model as its SPI bus (2).
 * The set the sketch connected (PSEL 6) wins; -1 when a line has no pin.
 */
static int spi_pin(RA4M1 *s, const uint8_t *cand, int n)
{
    int i;

    for (i = 0; i < n; i++) {
        uint32_t pfs = s->port[cand[i] >> 4].pfs[cand[i] & 15];

        if ((pfs & PFS_PMR) && ((pfs >> 24) & 0x1F) == PSEL_SPI) {
            return cand[i];
        }
    }
    return -1;
}

static bool spi_pins(RA4M1 *s, int *sck, int *mosi, int *miso)
{
    static const uint8_t c_sck[] = { 0x12, 0x1B };
    static const uint8_t c_mosi[] = { 0x4B, 0x19, 0x11 };
    static const uint8_t c_miso[] = { 0x4A, 0x1A, 0x10 };

    *sck = spi_pin(s, c_sck, ARRAY_SIZE(c_sck));
    *mosi = spi_pin(s, c_mosi, ARRAY_SIZE(c_mosi));
    *miso = spi_pin(s, c_miso, ARRAY_SIZE(c_miso));
    return *sck >= 0 && *mosi >= 0 && *miso >= 0;
}

static bool spi_pins_ok(RA4M1 *s)
{
    int a, b, c;

    return spi_pins(s, &a, &b, &c);
}

static uint16_t spi_cmd(RA4M1Spi *c)
{
    return lduw_le_p(c->regs + SPCMD0);
}

/* Give the pins to the model; the clock pin must rest at the idle level of the mode */
static void spi_own(RA4M1 *s, RA4M1Spi *c)
{
    int idle = (spi_cmd(c) >> 1) & 1;

    int sck, mosi, miso;

    if (!(c->regs[SPCR] & SPCR_SPE) || !spi_pins(s, &sck, &mosi, &miso)) {
        return;
    }
    if (!c->owned || c->idle != idle || c->pins != (sck | mosi << 8 | miso << 16)) {
        c->owned = true;
        c->idle = idle;
        c->pins = sck | mosi << 8 | miso << 16;
        ra4m1_out_buspins(s, 2, sck, mosi, miso, idle);
    }
}

/* Bits of one transfer from SPB */
static int spi_bytes(uint16_t cmd)
{
    int spb = (cmd >> 8) & 0xF;

    if (spb >= 4 && spb <= 7) {
        return 1;
    }
    if (spb >= 8) {
        return 2;       /* 9 to 16 bits */
    }
    return spb == 1 ? 3 : 4;    /* 0 and 1: 20 and 24 bits, 2 and 3: 32 bits */
}

static uint32_t spi_khz(RA4M1 *s, RA4M1Spi *c)
{
    uint64_t pclka = ra4m1_pclk_hz(s, 'A');
    int brdv = (spi_cmd(c) >> 2) & 3;

    return pclka / (2 * (c->regs[SPBR] + 1u) * (1u << brdv)) / 1000;
}

static void spi_transfer(RA4M1 *s, RA4M1Spi *c, uint32_t v)
{
    uint16_t cmd = spi_cmd(c);
    int n = spi_bytes(cmd), i;
    bool lsb = (cmd >> 12) & 1, swap = (c->regs[SPDCR2] & 1) && n == 4;
    uint32_t mode = (cmd & 1) << 1 | ((cmd >> 1) & 1) | (uint32_t)lsb << 2;
    uint32_t in = 0;

    if (!(c->regs[SPCR] & SPCR_SPE)) {
        return;
    }
    spi_own(s, c);
    if (swap) {
        v = bswap32(v);
    }
    for (i = 0; i < n; i++) {
        int sh = lsb ? 8 * i : 8 * (n - 1 - i);
        uint32_t b = (v >> sh) & 0xFF, r = 0xFF;

        if (c->owned) {
            r = ra4m1_bus_call(E32_EV_SPI, 0, 0 | (b << 8),
                               mode | (spi_khz(s, c) << 8));
        }
        in |= (r & 0xFF) << sh;
    }
    if (c->rx_count == ARRAY_SIZE(c->rxq)) {    /* overrun: the oldest goes */
        c->rx_head = (c->rx_head + 1) % ARRAY_SIZE(c->rxq);
        c->rx_count--;
    }
    c->rxq[(c->rx_head + c->rx_count++) % ARRAY_SIZE(c->rxq)] =
        swap ? bswap32(in) : in;
    c->regs[SPSR] |= SPSR_SPRF | SPSR_SPTEF;
    if (c->regs[SPCR] & SPCR_SPRIE) {
        ra4m1_event(s, EV_SPI_RXI(c->ch));
    }
    if (c->regs[SPCR] & SPCR_SPTIE) {
        ra4m1_event(s, EV_SPI_TXI(c->ch));
    }
}

static uint32_t spi_read(RA4M1 *s, void *dev, uint32_t ofs, unsigned size)
{
    RA4M1Spi *c = dev;

    if (ofs >= SPDR && ofs < SPDR + 4) {
        uint32_t v = c->rxq[c->rx_head];

        if (ofs == SPDR && c->rx_count) {
            c->rx_head = (c->rx_head + 1) % ARRAY_SIZE(c->rxq);
            if (--c->rx_count == 0) {
                c->regs[SPSR] &= ~SPSR_SPRF;
            }
        }
        return (v >> (8 * (ofs - SPDR))) &
               (size == 4 ? 0xFFFFFFFFu : (1u << (8 * size)) - 1);
    }
    return ldn_le_p(c->regs + ofs, size);
}

static void spi_write(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                      unsigned size)
{
    RA4M1Spi *c = dev;

    if (ofs >= SPDR && ofs < SPDR + 4) {
        spi_transfer(s, c, v);
        return;
    }
    if (ofs == SPSR && size == 1) {
        c->regs[SPSR] &= v | SPSR_SPTEF;    /* flags are cleared by writing 0 */
        return;
    }
    stn_le_p(c->regs + ofs, size, v);
    spi_own(s, c);
}

static void spi_reset(RA4M1Spi *c)
{
    memset(c->regs, 0, sizeof(c->regs));
    c->regs[SPSR] = SPSR_SPTEF;
    c->rx_head = c->rx_count = 0;
}

/* ---- Both ---- */

/* PFS changed: a bus may have lost its pins */
void ra4m1_bus_pins_changed(RA4M1 *s)
{
    int i;

    for (i = 0; i < 2; i++) {
        if (s->iic[i].owned && !iic_pins_ok(s, i)) {
            s->iic[i].owned = false;
            ra4m1_out_buspins(s, i, -1, -1, -1, 0);
        }
    }
    for (i = 0; i < 2; i++) {
        if (s->spi[i].owned && !spi_pins_ok(s)) {
            s->spi[i].owned = false;
            ra4m1_out_buspins(s, 2, -1, -1, -1, 0);
        }
    }
}

void ra4m1_bus_reset(RA4M1 *s)
{
    int i;

    for (i = 0; i < 2; i++) {
        if (s->iic[i].owned) {
            s->iic[i].owned = false;
            ra4m1_out_buspins(s, i, -1, -1, -1, 0);
        }
        iic_reset(&s->iic[i]);
    }
    for (i = 0; i < 2; i++) {
        if (s->spi[i].owned) {
            s->spi[i].owned = false;
            ra4m1_out_buspins(s, 2, -1, -1, -1, 0);
        }
        spi_reset(&s->spi[i]);
    }
}

void ra4m1_bus_init(RA4M1 *s)
{
    int i;

    for (i = 0; i < 2; i++) {
        s->iic[i].s = s;
        s->iic[i].ch = i;
        s->iic[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, iic_step, &s->iic[i]);
        s->iic[i].stimer = timer_new_ns(QEMU_CLOCK_VIRTUAL, slave_pump, &s->iic[i]);
        ra4m1_add_block(s, 0x40053000 + i * 0x100, 0x18, iic_read, iic_write,
                        &s->iic[i]);
    }
    for (i = 0; i < 2; i++) {
        s->spi[i].ch = i;
        ra4m1_add_block(s, 0x40072000 + i * 0x100, 0x40, spi_read, spi_write,
                        &s->spi[i]);
    }
}
