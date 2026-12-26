/*
 * RMT (remote control) transmitter of the ESP32, ESP32-S3 and ESP32-C3
 *
 * A channel's RAM holds symbols: two (level, duration) halves of 1 and 15 bits
 * in each word. TX_START sends them from the channel's first word. A zero
 * duration ends the transmission, and so does the end of the channel's blocks
 * unless wrap is enabled. Every TX_LIM symbols sent raise the threshold
 * interrupt, from which drivers refill the half of the RAM already sent.
 *
 * Interrupts are timed here. The symbols go to SimulIDE, which plays them
 * one after another on the pin selected in the GPIO matrix. See rmt_bridge.
 *
 * Not modelled: receiving, carrier, continuous (loop) mode, synchronous
 * start, DMA, and access to RAM through the FIFO registers.
 *
 * Copyright (c) 2026 Anis Abdellatif
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "system/simuliface.h"
#include "hw/irq.h"
#include "hw/xtensa/esp32/esp32_rmt.h"

struct Esp32RmtLayout {
    bool v2;                /* Registers of S3 and C3 */
    int tx_channels;
    int channels;           /* Channels with RAM */
    int words;              /* RAM words in a channel's block */
    hwaddr int_raw;         /* INT_ST, INT_ENA, INT_CLR follow */
    hwaddr ram;
    hwaddr conf0;           /* CHnCONF0, "stride" bytes apart */
    int stride;
    hwaddr tx_lim;
    hwaddr sys_conf;        /* v2 */
    int mem_size_bits;
    uint32_t bridge;        /* Address in SimulIDE */
};

static const Esp32RmtLayout rmt_layouts[] = {
    [ESP32_RMT_ESP32] = {
        .tx_channels = 8, .channels = 8, .words = 64,
        .int_raw = 0xA0, .ram = 0x800, .conf0 = 0x20, .stride = 8, .tx_lim = 0xD0,
        .mem_size_bits = 4, .bridge = 0x56000,
    },
    [ESP32_RMT_ESP32S3] = {
        .v2 = true, .tx_channels = 4, .channels = 8, .words = 48,
        .int_raw = 0x70, .ram = 0x800, .conf0 = 0x20, .stride = 4, .tx_lim = 0xA0,
        .sys_conf = 0xC0, .mem_size_bits = 4, .bridge = 0x16000,
    },
    [ESP32_RMT_ESP32C3] = {
        .v2 = true, .tx_channels = 2, .channels = 4, .words = 48,
        .int_raw = 0x38, .ram = 0x400, .conf0 = 0x10, .stride = 4, .tx_lim = 0x58,
        .sys_conf = 0x68, .mem_size_bits = 3, .bridge = 0x16000,
    },
};

/* ESP32: CHnCONF1 follows CHnCONF0 */
#define E32_TX_START        (1u << 0)
#define E32_REF_ALWAYS_ON   (1u << 17)
#define E32_IDLE_OUT_LV     (1u << 18)
#define E32_IDLE_OUT_EN     (1u << 19)
#define E32_CONF1_WT        (E32_TX_START | (7u << 2) | (1u << 16)) /* Resets of RAM pointers and divider */
#define E32_APB_CONF        0xF0
#define E32_MEM_TX_WRAP_EN  (1u << 1)

/* S3 and C3: CHnCONF0 */
#define V2_TX_START         (1u << 0)
#define V2_MEM_TX_WRAP_EN   (1u << 4)
#define V2_IDLE_OUT_LV      (1u << 5)
#define V2_IDLE_OUT_EN      (1u << 6)
#define V2_TX_STOP          (1u << 7)
#define V2_CONF0_WT         (V2_TX_START | (3u << 1) | V2_TX_STOP | (3u << 23))

/* Bridge registers of each channel, 0x10 apart */
enum {
    BRIDGE_SYMBOL = 0,      /* [0:31] symbol, [32:63] tick in ps */
    BRIDGE_END    = 4,      /* Level after the symbols already sent */
    BRIDGE_STOP   = 8,      /* Drop the symbols not played yet */
};

/* Symbols are read this long before their turn, so SimulIDE never runs out of them. */
#define RMT_LEAD_NS 2000

typedef struct RmtConf {
    unsigned blocks;
    unsigned limit;         /* TX_LIM */
    bool wrap;
    bool idle_en;
    bool idle_level;
    uint64_t tick_ps;
} RmtConf;

static void rmt_bridge(Esp32RmtState *s, int channel, int reg, uint64_t value)
{
    writeReg(s->layout->bridge + channel * 0x10 + reg, value);
}

static void rmt_conf(Esp32RmtState *s, int c, RmtConf *cf)
{
    const Esp32RmtLayout *l = s->layout;
    uint32_t conf0 = s->regs[(l->conf0 + l->stride * c) / 4];
    uint64_t clk, num = 1, den = 1;
    unsigned div;

    cf->limit = s->regs[l->tx_lim / 4 + c] & 0x1FF;
    if (l->v2) {
        uint32_t sys = s->regs[l->sys_conf / 4];
        const uint64_t sclk[4] = { 0, simuGetApbFreq(), 17500000, 40000000 };
        unsigned a = extract32(sys, 12, 6);
        unsigned b = extract32(sys, 18, 6);

        cf->blocks = extract32(conf0, 16, l->mem_size_bits);
        cf->wrap = conf0 & V2_MEM_TX_WRAP_EN;
        cf->idle_en = conf0 & V2_IDLE_OUT_EN;
        cf->idle_level = conf0 & V2_IDLE_OUT_LV;
        div = extract32(conf0, 8, 8);
        clk = sclk[extract32(sys, 24, 2)];
        num = extract32(sys, 4, 8) + 1;     /* Group divider: num + a/b */
        if (b) {
            num = num * b + a;
            den = b;
        }
    } else {
        uint32_t conf1 = s->regs[(l->conf0 + l->stride * c) / 4 + 1];

        cf->blocks = extract32(conf0, 24, l->mem_size_bits);
        cf->wrap = s->regs[E32_APB_CONF / 4] & E32_MEM_TX_WRAP_EN;
        cf->idle_en = conf1 & E32_IDLE_OUT_EN;
        cf->idle_level = conf1 & E32_IDLE_OUT_LV;
        div = extract32(conf0, 0, 8);
        clk = conf1 & E32_REF_ALWAYS_ON ? simuGetApbFreq() : 1000000;
    }
    cf->blocks = MAX(cf->blocks, 1);
    div = div ? div : 256;
    cf->tick_ps = clk ? 1000000000000ULL * num * div / (den * clk) : 0;
}

static void rmt_update_irq(Esp32RmtState *s)
{
    const uint32_t *r = &s->regs[s->layout->int_raw / 4];

    qemu_set_irq(s->irq, (r[0] & r[2]) != 0);
}

static void rmt_raise(Esp32RmtState *s, uint32_t bits)
{
    s->regs[s->layout->int_raw / 4] |= bits;
    rmt_update_irq(s);
}

/* Sends SimulIDE the symbols until the next threshold, or the end. */
static void rmt_fetch(Esp32RmtState *s, int c)
{
    const Esp32RmtLayout *l = s->layout;
    Esp32RmtTx *t = &s->tx[c];
    unsigned words, batch;
    RmtConf cf;

    rmt_conf(s, c, &cf);
    words = MIN(cf.blocks, l->channels - c) * l->words;
    batch = cf.limit ? cf.limit : words;

    for (unsigned n = 0; n < batch && !t->done; n++) {
        uint32_t symbol, ticks0, ticks1;

        if (t->pos >= words) {
            if (!cf.wrap) {
                t->done = true;
                break;
            }
            t->pos = 0;
        }
        symbol = s->ram[c * l->words + t->pos++];
        ticks0 = extract32(symbol, 0, 15);
        ticks1 = ticks0 ? extract32(symbol, 16, 15) : 0;
        t->done = !ticks1;
        if (!ticks0) {
            break;
        }
        t->level = extract32(symbol, ticks1 ? 31 : 15, 1);
        t->ps += (ticks0 + ticks1) * cf.tick_ps;
        rmt_bridge(s, c, BRIDGE_SYMBOL, symbol | cf.tick_ps << 32);
    }
    if (t->done) {
        rmt_bridge(s, c, BRIDGE_END, cf.idle_en ? cf.idle_level : t->level);
    }
}

static void rmt_arm(Esp32RmtTx *t)
{
    timer_mod(t->timer, t->start_ns + t->ps / 1000 - (t->done ? 0 : RMT_LEAD_NS));
}

static void rmt_timer(void *opaque)
{
    Esp32RmtTx *t = opaque;
    Esp32RmtState *s = t->rmt;
    int c = t->channel;

    if (!t->busy) {
        return;
    }
    if (t->threshold) {
        t->threshold = false;
        if (s->regs[s->layout->tx_lim / 4 + c] & 0x1FF) {
            rmt_raise(s, 1u << ((s->layout->v2 ? 8 : 24) + c));
        }
        rmt_arm(t); /* Last: arming a timer advances the clock if the CPUs are idle */
    } else if (t->done) {
        t->busy = false;
        rmt_raise(s, 1u << (s->layout->v2 ? c : 3 * c));
    } else {
        int64_t end_ns = t->start_ns + t->ps / 1000;

        rmt_fetch(s, c);
        t->threshold = true;
        timer_mod(t->timer, end_ns);
    }
}

static void rmt_start(Esp32RmtState *s, int c)
{
    Esp32RmtTx *t = &s->tx[c];

    t->busy = true;
    t->done = t->threshold = false;
    t->pos = 0;
    t->ps = 0;
    t->start_ns = getQemu_ns();
    rmt_fetch(s, c);
    rmt_arm(t);
}

static void rmt_stop(Esp32RmtState *s, int c)
{
    if (s->tx[c].busy) {
        s->tx[c].busy = false;
        timer_del(s->tx[c].timer);
        rmt_bridge(s, c, BRIDGE_STOP, 0);
    }
}

static uint64_t esp32_rmt_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32RmtState *s = opaque;
    const Esp32RmtLayout *l = s->layout;

    if (addr >= l->ram) {
        addr = (addr - l->ram) / 4;
        return addr < l->channels * l->words ? s->ram[addr] : 0;
    }
    if (addr == l->int_raw + 4) {   /* INT_ST */
        return s->regs[l->int_raw / 4] & s->regs[l->int_raw / 4 + 2];
    }
    return s->regs[addr / 4];
}

static void esp32_rmt_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    Esp32RmtState *s = opaque;
    const Esp32RmtLayout *l = s->layout;
    hwaddr conf = addr - l->conf0;
    int c = conf / l->stride;

    if (addr >= l->ram) {
        addr = (addr - l->ram) / 4;
        if (addr < l->channels * l->words) {
            s->ram[addr] = value;
        }
        return;
    }
    if (addr == l->int_raw || addr == l->int_raw + 4) {
        return;
    }
    if (addr == l->int_raw + 12) {  /* INT_CLR */
        s->regs[l->int_raw / 4] &= ~value;
        rmt_update_irq(s);
        return;
    }
    s->regs[addr / 4] = value;
    if (addr == l->int_raw + 8) {   /* INT_ENA */
        rmt_update_irq(s);
        return;
    }
    if (addr < l->conf0 || c >= l->tx_channels) {
        return;
    }
    if (l->v2) {
        s->regs[addr / 4] &= ~V2_CONF0_WT;
        if (value & V2_TX_STOP) {
            rmt_stop(s, c);
        }
        if (value & V2_TX_START) {
            rmt_start(s, c);
        }
    } else if (conf % l->stride == 4) {
        s->regs[addr / 4] &= ~E32_CONF1_WT;
        if (value & E32_TX_START) {
            rmt_start(s, c);
        }
    }
}

static const MemoryRegionOps esp32_rmt_ops = {
    .read = esp32_rmt_read,
    .write = esp32_rmt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void esp32_rmt_reset(DeviceState *dev)
{
    Esp32RmtState *s = ESP32_RMT(dev);
    const Esp32RmtLayout *l = s->layout;

    for (int c = 0; c < ESP32_RMT_CHANNELS; c++) {
        rmt_stop(s, c);
    }
    memset(s->regs, 0, sizeof(s->regs));
    for (int c = 0; c < l->tx_channels; c++) {
        /* DIV_CNT = 2, MEM_SIZE = 1 */
        s->regs[(l->conf0 + l->stride * c) / 4] = l->v2 ? 2u << 8 | 1u << 16 : 2u | 1u << 24;
        s->regs[l->tx_lim / 4 + c] = 128;
    }
    if (l->v2) {
        /* SCLK_DIV_NUM = 1, SCLK_SEL = APB, SCLK_ACTIVE */
        s->regs[l->sys_conf / 4] = 1u << 4 | 1u << 24 | 1u << 26;
    }
    rmt_update_irq(s);
}

static void esp32_rmt_realize(DeviceState *dev, Error **errp)
{
    Esp32RmtState *s = ESP32_RMT(dev);

    s->layout = &rmt_layouts[s->chip];
}

static void esp32_rmt_init(Object *obj)
{
    Esp32RmtState *s = ESP32_RMT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_rmt_ops, s, TYPE_ESP32_RMT, ESP32_RMT_IO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    for (int c = 0; c < ESP32_RMT_CHANNELS; c++) {
        s->tx[c].rmt = s;
        s->tx[c].channel = c;
        s->tx[c].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rmt_timer, &s->tx[c]);
    }
}

static void esp32_rmt_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, esp32_rmt_reset);
    dc->realize = esp32_rmt_realize;
}

static const TypeInfo esp32_rmt_info = {
    .name = TYPE_ESP32_RMT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32RmtState),
    .instance_init = esp32_rmt_init,
    .class_init = esp32_rmt_class_init,
};

static void esp32_rmt_register_types(void)
{
    type_register_static(&esp32_rmt_info);
}

type_init(esp32_rmt_register_types)
