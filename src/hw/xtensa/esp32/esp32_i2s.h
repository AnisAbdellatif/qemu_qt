/*
 * I2S controller of the ESP32, ESP32-S3 and ESP32-C3
 *
 * Copyright (c) 2026 Anis Abdellatif
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once

#include "hw/sysbus.h"
#include "qemu/timer.h"
#include "hw/xtensa/esp_common/esp_gdma.h"

#define TYPE_ESP32_I2S "misc.esp32.i2s"
OBJECT_DECLARE_SIMPLE_TYPE(Esp32I2sState, ESP32_I2S)

#define ESP32_I2S_IO_SIZE 0x1000
#define ESP32_I2S_REGS_SIZE 0x100

/* Transmitter or receiver */
typedef struct Esp32I2sDir {
    Esp32I2sState *i2s;
    bool rx;
    bool link_on;           /* ESP32: OUT_LINK or IN_LINK started */
    bool running;

    /* Format, taken from the registers at start */
    unsigned bits;          /* Of a sample */
    unsigned dma_bytes;     /* Of a sample in memory */
    unsigned channels;      /* Samples of a frame in memory */
    unsigned slots;         /* Samples of a frame in the wire */
    uint32_t slot_mask;     /* Slots with samples from memory */
    bool copy;              /* The other slots repeat the sample: silence if not */
    bool swap;              /* ESP32: 16 bits mono samples come in swapped pairs */
    uint64_t frame_ps;

    uint32_t chan;          /* GDMA channel */
    uint32_t desc;          /* Current DMA descriptor */
    uint32_t desc_frames;
    uint64_t end_ps;        /* When the current descriptor ends */
    QEMUTimer *timer;
} Esp32I2sDir;

struct Esp32I2sState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;           /* Only ESP32: the others use the interrupts of GDMA */

    /* Set before realize */
    int number;
    uint32_t bridge;        /* Address in SimulIDE */
    ESPGdmaState *gdma;     /* NULL in ESP32, which has its own DMA */

    uint32_t regs[ESP32_I2S_REGS_SIZE / 4];
    Esp32I2sDir tx;
    Esp32I2sDir rx;
};
