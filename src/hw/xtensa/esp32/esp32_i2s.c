/*
 * I2S controller of the ESP32, ESP32-S3 and ESP32-C3
 *
 * Master in standard and TDM modes, with DMA: the ESP32 has its own, the
 * others use a channel of GDMA. DMA descriptors are followed here, in time
 * with the frame rate. SimulIDE has the wires: it is sent the slots of each
 * frame when a descriptor starts, and plays them on BCK, WS and DOUT. Slots
 * received from DIN are read from it when a descriptor should be full.
 *
 * Not modelled: slave mode with an external clock, PDM, LCD, camera, internal
 * ADC and DAC, MCLK output, LSB first, compression, FIFO access by CPU, and
 * the ESP32 option of sending only one of the stereo samples.
 *
 * Copyright (c) 2026 Anis Abdellatif
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "exec/address-spaces.h"
#include "system/simuliface.h"
#include "hw/irq.h"
#include "hw/registerfields.h"
#include "hw/xtensa/esp32/esp32_i2s.h"

/* ESP32 */
REG32(V1_CONF, 0x08)
    FIELD(V1_CONF, TX_RESET, 0, 1)
    FIELD(V1_CONF, RX_RESET, 1, 1)
    FIELD(V1_CONF, TX_START, 4, 1)
    FIELD(V1_CONF, RX_START, 5, 1)
    FIELD(V1_CONF, TX_SLAVE, 6, 1)
    FIELD(V1_CONF, RX_SLAVE, 7, 1)
    FIELD(V1_CONF, TX_RIGHT_FIRST, 8, 1)
    FIELD(V1_CONF, RX_RIGHT_FIRST, 9, 1)
    FIELD(V1_CONF, TX_MSB_SHIFT, 10, 1)
    FIELD(V1_CONF, RX_MSB_SHIFT, 11, 1)
    FIELD(V1_CONF, TX_SHORT_SYNC, 12, 1)
    FIELD(V1_CONF, RX_SHORT_SYNC, 13, 1)
    FIELD(V1_CONF, RX_MSB_RIGHT, 17, 1)
    FIELD(V1_CONF, SIG_LOOPBACK, 18, 1)
REG32(V1_INT_RAW, 0x0C)
    FIELD(V1_INT_RAW, IN_DONE, 8, 1)
    FIELD(V1_INT_RAW, IN_SUC_EOF, 9, 1)
    FIELD(V1_INT_RAW, OUT_DONE, 11, 1)
    FIELD(V1_INT_RAW, OUT_EOF, 12, 1)
    FIELD(V1_INT_RAW, OUT_TOTAL_EOF, 16, 1)
REG32(V1_INT_ST, 0x10)
REG32(V1_INT_ENA, 0x14)
REG32(V1_INT_CLR, 0x18)
REG32(V1_FIFO_CONF, 0x20)
    FIELD(V1_FIFO_CONF, TX_FIFO_MOD, 13, 3)
    FIELD(V1_FIFO_CONF, RX_FIFO_MOD, 16, 3)
REG32(V1_CONF_CHAN, 0x2C)
    FIELD(V1_CONF_CHAN, TX_CHAN_MOD, 0, 3)
    FIELD(V1_CONF_CHAN, RX_CHAN_MOD, 3, 2)
REG32(V1_OUT_LINK, 0x30)
REG32(V1_IN_LINK, 0x34)
    FIELD(V1_LINK, ADDR, 0, 20)
    FIELD(V1_LINK, STOP, 28, 1)
    FIELD(V1_LINK, START, 29, 1)
    FIELD(V1_LINK, RESTART, 30, 1)
REG32(V1_OUT_EOF_DES_ADDR, 0x38)
REG32(V1_IN_EOF_DES_ADDR, 0x3C)
REG32(V1_OUT_EOF_BFR_DES_ADDR, 0x40)
REG32(V1_LC_CONF, 0x60)
    FIELD(V1_LC_CONF, IN_RST, 0, 1)
    FIELD(V1_LC_CONF, OUT_RST, 1, 1)
REG32(V1_CONF2, 0xA8)
    FIELD(V1_CONF2, CAMERA_EN, 0, 1)
    FIELD(V1_CONF2, LCD_EN, 5, 1)
REG32(V1_CLKM_CONF, 0xAC)
    FIELD(V1_CLKM_CONF, DIV_NUM, 0, 8)
    FIELD(V1_CLKM_CONF, DIV_B, 8, 6)
    FIELD(V1_CLKM_CONF, DIV_A, 14, 6)
REG32(V1_SAMPLE_RATE_CONF, 0xB0)
    FIELD(V1_SAMPLE_RATE_CONF, TX_BCK_DIV, 0, 6)
    FIELD(V1_SAMPLE_RATE_CONF, RX_BCK_DIV, 6, 6)
    FIELD(V1_SAMPLE_RATE_CONF, TX_BITS, 12, 6)
    FIELD(V1_SAMPLE_RATE_CONF, RX_BITS, 18, 6)
REG32(V1_PDM_CONF, 0xB4)
    FIELD(V1_PDM_CONF, TX_PDM_EN, 0, 1)
    FIELD(V1_PDM_CONF, RX_PDM_EN, 1, 1)
REG32(V1_STATE, 0xBC)

/* ESP32-S3 and ESP32-C3: the registers of RX are 4 bytes below the ones of TX */
REG32(V2_RX_CONF, 0x20)
REG32(V2_TX_CONF, 0x24)
    FIELD(V2_CONF, RESET, 0, 1)
    FIELD(V2_CONF, FIFO_RESET, 1, 1)
    FIELD(V2_CONF, START, 2, 1)
    FIELD(V2_CONF, SLAVE, 3, 1)
    FIELD(V2_CONF, MONO, 5, 1)
    FIELD(V2_CONF, CHAN_EQUAL, 6, 1)
    FIELD(V2_CONF, UPDATE, 8, 1)
    FIELD(V2_CONF, WS_IDLE_POL, 17, 1)
    FIELD(V2_CONF, PDM_EN, 20, 1)
    FIELD(V2_CONF, SIG_LOOPBACK, 27, 1)     /* Only TX */
REG32(V2_RX_CONF1, 0x28)
REG32(V2_TX_CONF1, 0x2C)
    FIELD(V2_CONF1, WS_WIDTH, 0, 7)
    FIELD(V2_CONF1, BCK_DIV_NUM, 7, 6)
    FIELD(V2_CONF1, BITS_MOD, 13, 5)
    FIELD(V2_CONF1, CHAN_BITS, 24, 5)
    FIELD(V2_CONF1, MSB_SHIFT, 29, 1)
REG32(V2_RX_CLKM_CONF, 0x30)
REG32(V2_TX_CLKM_CONF, 0x34)
    FIELD(V2_CLKM_CONF, DIV_NUM, 0, 8)
    FIELD(V2_CLKM_CONF, CLK_SEL, 27, 2)
REG32(V2_RX_CLKM_DIV_CONF, 0x38)
REG32(V2_TX_CLKM_DIV_CONF, 0x3C)
    FIELD(V2_CLKM_DIV, Z, 0, 9)
    FIELD(V2_CLKM_DIV, Y, 9, 9)
    FIELD(V2_CLKM_DIV, X, 18, 9)
    FIELD(V2_CLKM_DIV, YN1, 27, 1)
REG32(V2_RX_TDM_CTRL, 0x50)
REG32(V2_TX_TDM_CTRL, 0x54)
    FIELD(V2_TDM_CTRL, CHAN_EN, 0, 16)
    FIELD(V2_TDM_CTRL, TOT_CHAN_NUM, 16, 4)
REG32(V2_STATE, 0x6C)

/* Words of a DMA descriptor: configuration, buffer, next descriptor */
REG32(DESC_CONF, 0)
    FIELD(DESC_CONF, SIZE, 0, 12)
    FIELD(DESC_CONF, LENGTH, 12, 12)
    FIELD(DESC_CONF, EOF, 30, 1)
    FIELD(DESC_CONF, OWNER, 31, 1)

/* Bridge registers: RX is 0x20 above TX */
enum {
    BRIDGE_CONF  = 0x00,    /* Format: starts. See i2s_start */
    BRIDGE_DATA  = 0x08,    /* Two slots, left aligned in 32 bits, first one in the low half */
    BRIDGE_STOP  = 0x10,
    BRIDGE_COUNT = 0x18,    /* Frames received and not read */
    BRIDGE_RX    = 0x20,
};

static uint32_t i2s_bridge(Esp32I2sDir *d, int reg)
{
    return d->i2s->bridge + (d->rx ? BRIDGE_RX : 0) + reg;
}

static uint32_t i2s_ldl(uint32_t addr)
{
    return address_space_ldl_le(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, NULL);
}

/* Reads the format from the registers. Returns the value for BRIDGE_CONF, 0 if not supported. */
static uint64_t i2s_format(Esp32I2sDir *d)
{
    Esp32I2sState *s = d->i2s;
    const uint32_t *r = s->regs;
    uint64_t sclk, div, num = 0, den = 1, bck, bit_ps;
    unsigned slot_bits, ws_width;
    bool ws_first, shift, slave, tx_slave;

    if (!s->gdma) {
        uint32_t conf = r[R_V1_CONF];
        uint32_t clkm = r[R_V1_CLKM_CONF];
        uint32_t rate = r[R_V1_SAMPLE_RATE_CONF];
        uint32_t fifo = r[R_V1_FIFO_CONF];
        uint32_t chan = r[R_V1_CONF_CHAN];
        unsigned mode;

        if (r[R_V1_CONF2] & (R_V1_CONF2_LCD_EN_MASK | R_V1_CONF2_CAMERA_EN_MASK) ||
            r[R_V1_PDM_CONF] & (d->rx ? R_V1_PDM_CONF_RX_PDM_EN_MASK : R_V1_PDM_CONF_TX_PDM_EN_MASK)) {
            return 0;
        }
        /* shortcut: 160 MHz PLL always, add APLL if someone needs its exact frequencies */
        sclk = 160000000;
        div = FIELD_EX32(clkm, V1_CLKM_CONF, DIV_NUM);
        if (FIELD_EX32(clkm, V1_CLKM_CONF, DIV_A)) {
            num = FIELD_EX32(clkm, V1_CLKM_CONF, DIV_B);
            den = FIELD_EX32(clkm, V1_CLKM_CONF, DIV_A);
        }
        tx_slave = FIELD_EX32(conf, V1_CONF, TX_SLAVE);
        d->slots = 2;
        d->copy = false;
        d->slot_mask = 3;
        if (d->rx) {
            bck = FIELD_EX32(rate, V1_SAMPLE_RATE_CONF, RX_BCK_DIV);
            d->bits = FIELD_EX32(rate, V1_SAMPLE_RATE_CONF, RX_BITS);
            mode = FIELD_EX32(fifo, V1_FIFO_CONF, RX_FIFO_MOD);
            slave = conf & (R_V1_CONF_RX_SLAVE_MASK | R_V1_CONF_SIG_LOOPBACK_MASK);
            ws_first = FIELD_EX32(conf, V1_CONF, RX_RIGHT_FIRST);
            shift = FIELD_EX32(conf, V1_CONF, RX_MSB_SHIFT);
            ws_width = FIELD_EX32(conf, V1_CONF, RX_SHORT_SYNC);
            if (mode & 1) {
                bool second = FIELD_EX32(chan, V1_CONF_CHAN, RX_CHAN_MOD) == 2;

                d->slot_mask = second != FIELD_EX32(conf, V1_CONF, RX_MSB_RIGHT) ? 2 : 1;
            }
        } else {
            bck = FIELD_EX32(rate, V1_SAMPLE_RATE_CONF, TX_BCK_DIV);
            d->bits = FIELD_EX32(rate, V1_SAMPLE_RATE_CONF, TX_BITS);
            mode = FIELD_EX32(fifo, V1_FIFO_CONF, TX_FIFO_MOD);
            slave = tx_slave;
            ws_first = FIELD_EX32(conf, V1_CONF, TX_RIGHT_FIRST);
            shift = FIELD_EX32(conf, V1_CONF, TX_MSB_SHIFT);
            ws_width = FIELD_EX32(conf, V1_CONF, TX_SHORT_SYNC);
            if (mode & 1) {
                unsigned mod = FIELD_EX32(chan, V1_CONF_CHAN, TX_CHAN_MOD);

                d->slot_mask = mod == 3 ? 2 : 1;
                d->copy = mod < 3;
            }
        }
        d->bits = d->bits ? MIN(d->bits, 32) : 16;
        d->dma_bytes = d->bits <= 16 ? 2 : 4;
        d->swap = (mode & 1) && d->bits <= 16;
        slot_bits = d->bits;
        if (!ws_width) {
            ws_width = slot_bits;
        }
    } else {
        static const uint32_t sclks[4] = { 40000000, 240000000, 160000000, 0 };
        int o = d->rx ? 1 : 0;
        uint32_t conf = r[R_V2_TX_CONF - o];
        uint32_t conf1 = r[R_V2_TX_CONF1 - o];
        uint32_t clkm = r[R_V2_TX_CLKM_CONF - o];
        uint32_t clkdiv = r[R_V2_TX_CLKM_DIV_CONF - o];
        uint32_t tdm = r[R_V2_TX_TDM_CTRL - o];
        uint32_t z = FIELD_EX32(clkdiv, V2_CLKM_DIV, Z);

        if (conf & R_V2_CONF_PDM_EN_MASK) {
            return 0;
        }
        sclk = sclks[FIELD_EX32(clkm, V2_CLKM_CONF, CLK_SEL)];
        div = FIELD_EX32(clkm, V2_CLKM_CONF, DIV_NUM);
        if (z) {
            den = (FIELD_EX32(clkdiv, V2_CLKM_DIV, X) + 1) * z + FIELD_EX32(clkdiv, V2_CLKM_DIV, Y);
            num = FIELD_EX32(clkdiv, V2_CLKM_DIV, YN1) ? den - z : z;
        }
        bck = FIELD_EX32(conf1, V2_CONF1, BCK_DIV_NUM) + 1;
        tx_slave = FIELD_EX32(r[R_V2_TX_CONF], V2_CONF, SLAVE);
        slave = FIELD_EX32(conf, V2_CONF, SLAVE) ||
                (d->rx && FIELD_EX32(r[R_V2_TX_CONF], V2_CONF, SIG_LOOPBACK));
        ws_first = FIELD_EX32(conf, V2_CONF, WS_IDLE_POL);
        shift = FIELD_EX32(conf1, V2_CONF1, MSB_SHIFT);
        ws_width = FIELD_EX32(conf1, V2_CONF1, WS_WIDTH) + 1;
        slot_bits = FIELD_EX32(conf1, V2_CONF1, CHAN_BITS) + 1;

        d->bits = FIELD_EX32(conf1, V2_CONF1, BITS_MOD) + 1;
        d->dma_bytes = (d->bits + 7) / 8;
        d->slots = FIELD_EX32(tdm, V2_TDM_CTRL, TOT_CHAN_NUM) + 1;
        d->slot_mask = FIELD_EX32(tdm, V2_TDM_CTRL, CHAN_EN) & MAKE_64BIT_MASK(0, d->slots);
        d->copy = conf & R_V2_CONF_CHAN_EQUAL_MASK;
        d->swap = false;
        if (!d->slot_mask || (conf & R_V2_CONF_MONO_MASK)) {
            d->slot_mask = d->slot_mask ? d->slot_mask & -d->slot_mask : 1;
        }
    }
    d->channels = ctpop32(d->slot_mask);

    if (!sclk || (slave && (!d->rx || tx_slave))) {
        return 0;
    }
    div = div ? div : 256;
    bck = bck ? bck : 1;
    /* Rounded to ps here, so SimulIDE and this timer never drift apart */
    bit_ps = muldiv64((div * den + num) * bck, 1000000000, den * (sclk / 1000));
    if (!bit_ps || bit_ps > UINT32_MAX) {
        return 0;
    }
    d->frame_ps = bit_ps * slot_bits * d->slots;

    return bit_ps
         | (uint64_t)(slot_bits - 1) << 32
         | (uint64_t)(d->slots - 1) << 37
         | (uint64_t)(ws_width - 1) << 41
         | (uint64_t)ws_first << 48     /* Level of WS at frame start */
         | (uint64_t)shift << 49        /* Data one bit after WS */
         | (uint64_t)slave << 50;       /* RX uses the clock of TX */
}

static void i2s_update_irq(Esp32I2sState *s)
{
    if (!s->gdma) {
        qemu_set_irq(s->irq, (s->regs[R_V1_INT_RAW] & s->regs[R_V1_INT_ENA]) != 0);
    }
}

/* The descriptor is done */
static void i2s_raise(Esp32I2sDir *d, bool eof, bool last)
{
    Esp32I2sState *s = d->i2s;

    if (s->gdma) {
        int dir = d->rx ? ESP_GDMA_IN_IDX : ESP_GDMA_OUT_IDX;
        uint32_t bits = d->rx ? R_GDMA_INTERRUPT_IN_DONE_MASK : R_GDMA_INTERRUPT_OUT_DONE_MASK;

        if (eof) {
            s->gdma->ch_conf[dir][d->chan].suc_eof_desc_addr = d->desc;
            bits |= d->rx ? R_GDMA_INTERRUPT_IN_SUC_EOF_MASK : R_GDMA_INTERRUPT_OUT_EOF_MASK;
        }
        if (last && !d->rx) {
            bits |= R_GDMA_INTERRUPT_OUT_TOTAL_EOF_MASK;
        }
        esp_gdma_raise_channel(s->gdma, dir, d->chan, bits);
        return;
    }
    if (d->rx) {
        s->regs[R_V1_IN_EOF_DES_ADDR] = d->desc;
        s->regs[R_V1_INT_RAW] |= R_V1_INT_RAW_IN_DONE_MASK | R_V1_INT_RAW_IN_SUC_EOF_MASK;
    } else {
        s->regs[R_V1_INT_RAW] |= R_V1_INT_RAW_OUT_DONE_MASK;
        if (eof) {
            s->regs[R_V1_OUT_EOF_BFR_DES_ADDR] = s->regs[R_V1_OUT_EOF_DES_ADDR];
            s->regs[R_V1_OUT_EOF_DES_ADDR] = d->desc;
            s->regs[R_V1_INT_RAW] |= R_V1_INT_RAW_OUT_EOF_MASK;
        }
        if (last) {
            s->regs[R_V1_INT_RAW] |= R_V1_INT_RAW_OUT_TOTAL_EOF_MASK;
        }
    }
    i2s_update_irq(s);
}

/* Offset in the buffer of a sample */
static size_t i2s_offset(Esp32I2sDir *d, size_t sample, size_t samples)
{
    if (d->swap && (sample ^ 1) < samples) {
        sample ^= 1;
    }
    return sample * d->dma_bytes;
}

/* Sends the frames of the current descriptor to SimulIDE */
static void i2s_play(Esp32I2sDir *d)
{
    size_t samples = d->desc_frames * d->channels, n = 0;
    size_t len = samples * d->dma_bytes;
    g_autofree uint8_t *data = g_malloc(len);
    uint32_t mask = MAKE_64BIT_MASK(32 - d->bits, d->bits);

    address_space_read(&address_space_memory, i2s_ldl(d->desc + 4), MEMTXATTRS_UNSPECIFIED, data, len);

    while (n < samples) {
        uint64_t pair = 0;
        uint32_t value = 0;

        if (d->copy) {
            value = ldn_le_p(data + i2s_offset(d, n, samples), d->dma_bytes) << (32 - 8 * d->dma_bytes);
        }
        for (unsigned slot = 0; slot < d->slots; slot++) {
            uint32_t out = value;

            if (d->slot_mask & (1u << slot)) {
                out = ldn_le_p(data + i2s_offset(d, n++, samples), d->dma_bytes) << (32 - 8 * d->dma_bytes);
            }
            pair |= (uint64_t)(out & mask) << (slot & 1 ? 32 : 0);
            if ((slot & 1) || slot == d->slots - 1) {
                writeReg(i2s_bridge(d, BRIDGE_DATA), pair);
                pair = 0;
            }
        }
    }
}

/* Fills the current descriptor with frames from SimulIDE */
static void i2s_record(Esp32I2sDir *d)
{
    size_t samples = d->desc_frames * d->channels, n = 0;
    size_t len = samples * d->dma_bytes;
    g_autofree uint8_t *data = g_malloc(len);
    uint32_t mask = MAKE_64BIT_MASK(32 - d->bits, d->bits);
    uint32_t conf = i2s_ldl(d->desc);

    while (n < samples) {
        uint64_t pair = 0;

        for (unsigned slot = 0; slot < d->slots; slot++) {
            if (!(slot & 1)) {
                pair = readReg(i2s_bridge(d, BRIDGE_DATA));
            }
            if (d->slot_mask & (1u << slot)) {
                uint32_t in = (pair >> (slot & 1 ? 32 : 0)) & mask;

                stn_le_p(data + i2s_offset(d, n++, samples), d->dma_bytes, in >> (32 - 8 * d->dma_bytes));
            }
        }
    }
    address_space_write(&address_space_memory, i2s_ldl(d->desc + 4), MEMTXATTRS_UNSPECIFIED, data, len);

    conf = FIELD_DP32(conf, DESC_CONF, LENGTH, len);
    conf = FIELD_DP32(conf, DESC_CONF, EOF, 1);
    conf = FIELD_DP32(conf, DESC_CONF, OWNER, 0);
    address_space_stl_le(&address_space_memory, d->desc, conf, MEMTXATTRS_UNSPECIFIED, NULL);
}

static void i2s_stop(Esp32I2sDir *d)
{
    if (d->running) {
        d->running = false;
        timer_del(d->timer);
        writeReg(i2s_bridge(d, BRIDGE_STOP), 0);
    }
}

/* Starts the current descriptor */
static void i2s_begin(Esp32I2sDir *d)
{
    uint32_t conf = d->desc ? i2s_ldl(d->desc) : 0;
    uint32_t bytes = d->rx ? FIELD_EX32(conf, DESC_CONF, SIZE) : FIELD_EX32(conf, DESC_CONF, LENGTH);

    d->desc_frames = bytes / (d->channels * d->dma_bytes);
    if (!d->desc_frames) {
        /* End of the list. SimulIDE plays what it has: TX_START is still set */
        d->running = false;
        return;
    }
    if (!d->rx) {
        i2s_play(d);
    }
    d->end_ps += d->desc_frames * d->frame_ps;
    timer_mod(d->timer, d->end_ps / 1000); /* Last: arming a timer advances the clock if the CPUs are idle */
}

static void i2s_timer(void *opaque)
{
    Esp32I2sDir *d = opaque;
    uint32_t next;
    bool eof = true;

    if (!d->running) {
        return;
    }
    if (d->rx) {
        /* The clock of TX could have started later, or be stopped */
        uint64_t frames = readReg(i2s_bridge(d, BRIDGE_COUNT));

        if (frames < d->desc_frames) {
            d->end_ps = MAX(d->end_ps, getQemu_ns() * 1000) + (d->desc_frames - frames) * d->frame_ps;
            timer_mod(d->timer, d->end_ps / 1000);
            return;
        }
        i2s_record(d);
    } else {
        eof = FIELD_EX32(i2s_ldl(d->desc), DESC_CONF, EOF);
    }
    next = i2s_ldl(d->desc + 8);
    i2s_raise(d, eof, !next);
    d->desc = next;
    i2s_begin(d);
}

static void i2s_start(Esp32I2sDir *d, uint32_t desc)
{
    uint64_t conf = i2s_format(d);

    if (!conf) {
        qemu_log_mask(LOG_UNIMP, "esp32.i2s%d: mode not supported\n", d->i2s->number);
        return;
    }
    d->running = true;
    d->desc = desc;
    writeReg(i2s_bridge(d, BRIDGE_CONF), conf);
    d->end_ps = getQemu_ns() * 1000;
    if (d->rx) {
        d->end_ps += 2 * (conf & UINT32_MAX); /* The last bit can come after WS changes */
    }
    i2s_begin(d);
}

/* First descriptor in the GDMA channel started for this controller */
static bool i2s_gdma_desc(Esp32I2sDir *d, uint32_t *desc)
{
    ESPGdmaState *gdma = d->i2s->gdma;
    int dir = d->rx ? ESP_GDMA_IN_IDX : ESP_GDMA_OUT_IDX;
    uint32_t start = d->rx ? R_GDMA_IN_LINK_START_MASK | R_GDMA_IN_LINK_RESTART_MASK
                           : R_GDMA_OUT_LINK_START_MASK | R_GDMA_OUT_LINK_RESTART_MASK;

    for (uint32_t i = 0; i < ESP_GDMA_GET_CLASS(gdma)->m_channel_count; i++) {
        DmaConfigState *c = &gdma->ch_conf[dir][i];

        if (FIELD_EX32(c->peripheral, GDMA_PERI_SEL, PERI_SEL) == GDMA_I2S0 + d->i2s->number &&
            (c->link & start)) {
            c->link &= ~start;
            d->chan = i;
            *desc = (ESP_GDMA_RAM_ADDR & 0xFFF00000) | FIELD_EX32(c->link, GDMA_OUT_LINK, ADDR);
            return true;
        }
    }
    return false;
}

static uint64_t esp32_i2s_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32I2sState *s = opaque;

    if (addr >= ESP32_I2S_REGS_SIZE) {
        return 0;
    }
    if (addr == (s->gdma ? A_V2_STATE : A_V1_STATE)) {
        return !s->tx.running; /* TX_IDLE */
    }
    if (!s->gdma && addr == A_V1_INT_ST) {
        return s->regs[R_V1_INT_RAW] & s->regs[R_V1_INT_ENA];
    }
    return s->regs[addr / 4];
}

static void i2s_link_v1(Esp32I2sDir *d, uint32_t value)
{
    if (value & R_V1_LINK_STOP_MASK) {
        d->link_on = false;
    }
    if (value & (R_V1_LINK_START_MASK | R_V1_LINK_RESTART_MASK)) {
        d->link_on = true;
    }
}

static void i2s_update_v1(Esp32I2sDir *d, uint32_t start, uint32_t reset, uint32_t link)
{
    uint32_t conf = d->i2s->regs[R_V1_CONF];

    if (!(conf & start) || (conf & reset) || !d->link_on) {
        i2s_stop(d);
    } else if (!d->running) {
        i2s_start(d, 0x3FF00000 | FIELD_EX32(link, V1_LINK, ADDR));
    }
}

static void i2s_write_v1(Esp32I2sState *s, hwaddr addr, uint32_t value)
{
    switch (addr) {
    case A_V1_INT_RAW:
    case A_V1_INT_ST:
    case A_V1_OUT_EOF_DES_ADDR:
    case A_V1_IN_EOF_DES_ADDR:
    case A_V1_OUT_EOF_BFR_DES_ADDR:
        return;
    case A_V1_INT_CLR:
        s->regs[R_V1_INT_RAW] &= ~value;
        i2s_update_irq(s);
        return;
    case A_V1_INT_ENA:
        s->regs[R_V1_INT_ENA] = value;
        i2s_update_irq(s);
        return;
    case A_V1_CONF:
        s->regs[R_V1_CONF] = value;
        break;
    case A_V1_OUT_LINK:
    case A_V1_IN_LINK:
        i2s_link_v1(addr == A_V1_OUT_LINK ? &s->tx : &s->rx, value);
        s->regs[addr / 4] = value & R_V1_LINK_ADDR_MASK;
        break;
    case A_V1_LC_CONF:
        s->regs[R_V1_LC_CONF] = value;
        s->tx.link_on &= !FIELD_EX32(value, V1_LC_CONF, OUT_RST);
        s->rx.link_on &= !FIELD_EX32(value, V1_LC_CONF, IN_RST);
        break;
    default:
        s->regs[addr / 4] = value;
        return;
    }
    i2s_update_v1(&s->tx, R_V1_CONF_TX_START_MASK, R_V1_CONF_TX_RESET_MASK, s->regs[R_V1_OUT_LINK]);
    i2s_update_v1(&s->rx, R_V1_CONF_RX_START_MASK, R_V1_CONF_RX_RESET_MASK, s->regs[R_V1_IN_LINK]);
}

static void i2s_write_v2(Esp32I2sState *s, hwaddr addr, uint32_t value)
{
    s->regs[addr / 4] = value;

    if (addr == A_V2_TX_CONF || addr == A_V2_RX_CONF) {
        Esp32I2sDir *d = addr == A_V2_TX_CONF ? &s->tx : &s->rx;
        uint32_t desc;

        /* Drivers wait for UPDATE to clear */
        s->regs[addr / 4] &= ~(R_V2_CONF_RESET_MASK | R_V2_CONF_FIFO_RESET_MASK | R_V2_CONF_UPDATE_MASK);
        if ((value & R_V2_CONF_RESET_MASK) || !(value & R_V2_CONF_START_MASK)) {
            i2s_stop(d);
        } else if (!d->running && i2s_gdma_desc(d, &desc)) {
            i2s_start(d, desc);
        }
    }
}

static void esp32_i2s_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    Esp32I2sState *s = opaque;

    if (addr >= ESP32_I2S_REGS_SIZE) {
        return;
    }
    if (s->gdma) {
        i2s_write_v2(s, addr, value);
    } else {
        i2s_write_v1(s, addr, value);
    }
}

static const MemoryRegionOps esp32_i2s_ops = {
    .read = esp32_i2s_read,
    .write = esp32_i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void esp32_i2s_reset(DeviceState *dev)
{
    Esp32I2sState *s = ESP32_I2S(dev);

    i2s_stop(&s->tx);
    i2s_stop(&s->rx);
    s->tx.link_on = s->rx.link_on = false;
    memset(s->regs, 0, sizeof(s->regs));
    if (s->gdma) {
        s->regs[R_V2_RX_CONF] = 0x9600;
        s->regs[R_V2_TX_CONF] = 0xB200;
        s->regs[R_V2_RX_CONF1] = 0x2F3DE300;
        s->regs[R_V2_TX_CONF1] = 0x6F3DE300;
        s->regs[R_V2_RX_CLKM_CONF] = s->regs[R_V2_TX_CLKM_CONF] = 2;
        s->regs[R_V2_RX_CLKM_DIV_CONF] = s->regs[R_V2_TX_CLKM_DIV_CONF] = 0x200;
    }
    i2s_update_irq(s);
}

static void esp32_i2s_init(Object *obj)
{
    Esp32I2sState *s = ESP32_I2S(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_i2s_ops, s, TYPE_ESP32_I2S, ESP32_I2S_IO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->tx.i2s = s->rx.i2s = s;
    s->rx.rx = true;
    s->tx.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_timer, &s->tx);
    s->rx.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2s_timer, &s->rx);
}

static void esp32_i2s_class_init(ObjectClass *klass, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), esp32_i2s_reset);
}

static const TypeInfo esp32_i2s_info = {
    .name = TYPE_ESP32_I2S,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32I2sState),
    .instance_init = esp32_i2s_init,
    .class_init = esp32_i2s_class_init,
};

static void esp32_i2s_register_types(void)
{
    type_register_static(&esp32_i2s_info);
}

type_init(esp32_i2s_register_types)
