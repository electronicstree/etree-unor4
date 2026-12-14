/*
 * Renesas RA4M1 machine: shared definitions.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_RA4M1_H
#define HW_ARM_RA4M1_H

#include "system/memory.h"
#include "hw/arm/armv7m.h"
#include "qemu/timer.h"

#define RA4M1_PERIPH_BASE   0x40000000
#define RA4M1_PERIPH_SIZE   0x800000
#define RA4M1_NUM_IRQ       32
#define RA4M1_NUM_PORTS     15
#define RA4M1_MAX_BLOCKS    32
#define RA4M1_NUM_GPT       8
#define RA4M1_NUM_PIN_IRQ   16
#define RA4M1_IELSR_DTCE    (1u << 24)

typedef struct RA4M1 RA4M1;

typedef uint32_t (*RA4M1Read)(RA4M1 *s, void *dev, uint32_t ofs, unsigned size);
typedef void (*RA4M1Write)(RA4M1 *s, void *dev, uint32_t ofs, uint32_t v,
                           unsigned size);

typedef struct RA4M1Block {
    uint32_t base, size;    /* offset inside the peripheral window */
    RA4M1Read read;
    RA4M1Write write;
    void *dev;
} RA4M1Block;

/* AGT: 16-bit down counter */
typedef struct RA4M1Agt {
    RA4M1 *s;
    int ch;
    int event;
    QEMUTimer *timer;
    uint16_t reload, count;  /* count: value when stopped / at the anchor */
    uint16_t cma, cmb;
    uint8_t cr, mr1, mr2, ioc, isr, cmsr, iosel;
    bool running;
    int64_t anchor_ns;       /* time of the last (re)start */
    uint64_t anchor_hz;
    uint64_t elapsed_ticks;  /* ticks from the anchor to the next underflow */
} RA4M1Agt;

/* SCI in asynchronous mode (no FIFO yet) */
typedef struct RA4M1Sci {
    RA4M1 *s;
    int ch;
    int ev_rxi, ev_txi, ev_tei, ev_eri;
    QEMUTimer *timer;
    uint8_t smr, brr, scr, tdr, ssr, rdr, scmr, semr, mddr;
    uint8_t other[0x20];
    uint8_t tsr;
    bool tsr_busy, tdr_full;
    GString *line;
    /* FIFO mode (FCR.FM = 1, SCI0 / SCI1): 16 entries each way */
    uint16_t fcr;
    uint8_t lsr;
    uint8_t txq[16], rxq[16];
    int txn, rxn;
} RA4M1Sci;

typedef struct RA4M1Adc {
    RA4M1 *s;
    QEMUTimer *timer;
    uint32_t input[28];     /* outside voltage, 0..65535 = 0..AVCC (the 5V rail) */
    uint32_t avcc_uv, aref_uv;  /* the rail and the AREF pin, microvolts */
    uint8_t regs[0x100];
} RA4M1Adc;

/* GPT: general PWM timer */
typedef struct RA4M1Gpt {
    RA4M1 *s;
    int ch;
    QEMUTimer *timer;
    uint32_t regs[0x100 / 4];
    bool running;
    int64_t anchor_ns;
    uint64_t anchor_cnt, anchor_hz;
    uint64_t next_pos;      /* count position of the armed event */
    uint64_t st_pos;        /* position the status flags are worked out up to */
} RA4M1Gpt;

/* I2C master */
typedef struct RA4M1Iic {
    RA4M1 *s;
    int ch;
    QEMUTimer *timer;
    uint8_t regs[0x18];
    uint8_t tx, rx;
    int op;                 /* the step the timer will do */
    bool stop_req, addr_phase, reading, owned;
    /* Slave mode (Wire.begin(address)): bus events from the model, given to the CPU in order */
    QEMUTimer *stimer;
    bool slave_on, s_active, s_rw, s_tdre_after_addr, s_txd_full;
    int slave_addr, s_pending;   /* bytes in the model's TX FIFO */
    uint8_t s_txd;               /* ICDRT waiting for room in the model */
    uint16_t sq[64];             /* queue: kind << 8 | data */
    int sq_head, sq_n;
} RA4M1Iic;

/* SPI master */
typedef struct RA4M1Spi {
    int ch;
    uint8_t regs[0x40];
    uint32_t rxq[4];        /* the library writes two words before it reads one */
    int rx_head, rx_count;
    bool owned;
    int idle;               /* clock level between transfers */
    int pins;               /* SCK | MOSI << 8 | MISO << 16 given to the model */
} RA4M1Spi;

/* RTC, calendar mode */
typedef struct RA4M1Rtc {
    RA4M1 *s;
    QEMUTimer *sec_timer, *per_timer;
    uint8_t regs[0x60];
    int64_t sec_ns;         /* start of the current second */
    int64_t per_ns;         /* next periodic interrupt */
} RA4M1Rtc;

/* CAN: mailbox mode */
#define RA4M1_CAN_MB 32
typedef struct RA4M1Can {
    RA4M1 *s;
    QEMUTimer *bus_timer;   /* bus-off recovery */
    uint8_t regs[0x860];
    int tec, rec, state;
    bool warned;
    uint32_t last_tx, last_pack;
    uint64_t last_ps;
} RA4M1Can;

/* Touch */
typedef struct RA4M1Ctsu {
    RA4M1 *s;
    QEMUTimer *timer;
    uint8_t regs[0x24];
    int phase, ts;
    bool love;              /* the LOVE pad is touched */
} RA4M1Ctsu;

/* The board's LED matrix */
typedef struct RA4M1Matrix {
    QEMUTimer *timer;
    int64_t lit_ns[96];     /* lit time of each LED in this window */
    int64_t since;          /* the current LED came on at this time */
    int cur;                /* the LED lit now, -1 none */
    uint32_t shown[3];      /* the picture last sent */
} RA4M1Matrix;

/* Watchdog (register-start mode) */
typedef struct RA4M1Wdt {
    QEMUTimer *timer;
    uint16_t cr, sr;
    uint8_t rr, rcr, cstpr;
    bool started;           /* first refresh done: WDTCR is fixed */
    bool running;
    int64_t start_ns;       /* last refresh */
} RA4M1Wdt;

/* Why the chip was last reset: sets RSTSR0 / RSTSR1 after the reset */
enum {
    RA4M1_RESET_SOFTWARE,   /* SYSRESETREQ (NVIC_SystemReset): the default */
    RA4M1_RESET_POWERON,
    RA4M1_RESET_PIN,
    RA4M1_RESET_WDT,
};

typedef struct RA4M1Port {
    uint16_t pdr, podr, eodr;
    uint16_t input;             /* level from outside */
    uint32_t pfs[16];           /* config bits without PODR / PIDR / PDR */
    uint8_t reported[16];       /* last pin state sent out */
} RA4M1Port;

struct RA4M1 {
    MachineState *machine;
    ARMv7MState armv7m;
    MemoryRegion flash, sram, idcode, periph;
    uint8_t *regs;              /* registers without a model: plain storage */
    GHashTable *seen;
    bool trace;

    RA4M1Block block[RA4M1_MAX_BLOCKS];
    int nblocks;

    uint32_t ielsr[RA4M1_NUM_IRQ];
    RA4M1Port port[RA4M1_NUM_PORTS];
    RA4M1Agt agt[2];
    RA4M1Sci sci[10];
    RA4M1Adc adc;
    RA4M1Gpt gpt[RA4M1_NUM_GPT];
    uint8_t irqcr[RA4M1_NUM_PIN_IRQ];
    uint8_t dac[0x10];
    uint8_t opamp[0x40];
    RA4M1Iic iic[2];
    RA4M1Spi spi[2];        /* SPI0 (UNO R4 WiFi), SPI1 (Minima) */
    RA4M1Rtc rtc;
    RA4M1Can can;
    RA4M1Ctsu ctsu;
    RA4M1Matrix matrix;
    RA4M1Wdt wdt;
    int reset_cause;            /* RA4M1_RESET_*, for the next reset */
    uint8_t rstsr2;             /* CWSF: kept over every reset but power-on */
    uint8_t *dflash;
    char *dflash_file;
    bool dflash_dirty;
    uint8_t faci[0x100];
    uint16_t fentryr;
};

/* Pin drive state seen from outside */
enum { RA_PIN_Z, RA_PIN_LOW, RA_PIN_HIGH, RA_PIN_PULLUP };

void ra4m1_add_block(RA4M1 *s, uint32_t addr, uint32_t size, RA4M1Read rd,
                     RA4M1Write wr, void *dev);
void ra4m1_event(RA4M1 *s, int event);
uint64_t ra4m1_pclk_hz(RA4M1 *s, char which);

void ra4m1_port_init(RA4M1 *s);
void ra4m1_port_reset(RA4M1 *s);
void ra4m1_agt_init(RA4M1 *s);
void ra4m1_agt_reset(RA4M1 *s);
void ra4m1_sci_init(RA4M1 *s);
void ra4m1_sci_reset(RA4M1 *s);
void ra4m1_sci_rx(RA4M1 *s, int ch, uint8_t byte);
int64_t ra4m1_sci_frame_ns(RA4M1 *s, int ch);
bool ra4m1_sci_rx_ready(RA4M1 *s, int ch);
void ra4m1_wdt_init(RA4M1 *s);
void ra4m1_wdt_reset(RA4M1 *s);
void ra4m1_wifi_init(RA4M1 *s, const char *cmdline);
void ra4m1_usb_init(RA4M1 *s, const char *cmdline);
void ra4m1_usb_reset(RA4M1 *s);
bool ra4m1_usb_rx(RA4M1 *s, uint8_t byte);
void ra4m1_wifi_reset(RA4M1 *s);
void ra4m1_wifi_rx(RA4M1 *s, uint8_t byte);
void ra4m1_adc_init(RA4M1 *s);
void ra4m1_adc_reset(RA4M1 *s);

void ra4m1_gpt_init(RA4M1 *s);
void ra4m1_gpt_reset(RA4M1 *s);
void ra4m1_gpt_pins_changed(RA4M1 *s);
void ra4m1_gpt_icu_changed(RA4M1 *s);
void ra4m1_gpt_elc(RA4M1 *s, int source);
bool ra4m1_dtc_event(RA4M1 *s, int line);
bool ra4m1_dmac_listens(RA4M1 *s, int event);
void ra4m1_dmac_event(RA4M1 *s, int event);
void ra4m1_dac_init(RA4M1 *s);
void ra4m1_dac_reset(RA4M1 *s);
void ra4m1_bus_init(RA4M1 *s);
void ra4m1_bus_reset(RA4M1 *s);
void ra4m1_bus_pins_changed(RA4M1 *s);
void ra4m1_iic_slave_event(RA4M1 *s, int bus, uint32_t b);
void ra4m1_flash_init(RA4M1 *s, const char *file);
void ra4m1_flash_reset(RA4M1 *s);
void ra4m1_rtc_init(RA4M1 *s);
void ra4m1_rtc_reset(RA4M1 *s);
void ra4m1_matrix_init(RA4M1 *s);
void ra4m1_matrix_reset(RA4M1 *s);
void ra4m1_matrix_update(RA4M1 *s);
void ra4m1_ctsu_init(RA4M1 *s);
void ra4m1_ctsu_reset(RA4M1 *s);
void ra4m1_ctsu_love(RA4M1 *s, bool touch);
void ra4m1_can_init(RA4M1 *s);
void ra4m1_can_reset(RA4M1 *s);
void ra4m1_can_pins_changed(RA4M1 *s);
void ra4m1_can_rx(RA4M1 *s, int dlc, uint32_t b, uint32_t d0, uint32_t d1);
void ra4m1_can_done(RA4M1 *s, int kind, uint32_t b);

void ra4m1_port_slice(RA4M1 *s);
void ra4m1_port_input(RA4M1 *s, int port, int pin, int level);
void ra4m1_adc_input(RA4M1 *s, int channel, uint32_t frac16);

/*
 * The outside world: the link to the Proteus model. Without a link
 * (-append link=...) these print a text log, for bring-up.
 */
void ra4m1_link_init(RA4M1 *s);
void ra4m1_link_start(RA4M1 *s);
void ra4m1_link_reset(RA4M1 *s);
void ra4m1_out_pin(RA4M1 *s, int port, int pin, int state);
void ra4m1_out_pwm(RA4M1 *s, int port, int pin, uint32_t duty1000, uint32_t hz);
void ra4m1_out_dac(RA4M1 *s, int port, int pin, uint32_t value12);
void ra4m1_out_pull(RA4M1 *s, int port, int pin, bool on);
/* Pins as port * 16 + pin, -1 = none. All -1: the bus lets go of its pins. */
void ra4m1_out_buspins(RA4M1 *s, int bus, int p0, int p1, int p2, int idle);
uint32_t ra4m1_bus_call(int type, int bus, uint32_t b, uint32_t c);
/* port * 16 + pin -> board pin, 0 = not on this board */
int ra4m1_board_pin(int code);
void ra4m1_out_raw(int type, uint32_t a, uint32_t b, uint32_t c, uint32_t r);
void ra4m1_out_uart(RA4M1 *s, int ch, uint8_t byte, uint32_t baud);
void ra4m1_out_uart_cfg(RA4M1 *s, int ch, bool on, uint32_t baud);
void G_NORETURN ra4m1_fail(const char *fmt, ...) G_GNUC_PRINTF(1, 2);

#endif
