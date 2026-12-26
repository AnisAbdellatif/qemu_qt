/*
 * RMT (remote control) transmitter of the ESP32, ESP32-S3 and ESP32-C3
 *
 * Copyright (c) 2026 Anis Abdellatif
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once

#include "hw/sysbus.h"
#include "qemu/timer.h"

#define TYPE_ESP32_RMT "misc.esp32.rmt"
OBJECT_DECLARE_SIMPLE_TYPE(Esp32RmtState, ESP32_RMT)

#define ESP32_RMT_CHANNELS  8       /* The ESP32's: the S3 transmits on 4, the C3 on 2 */
#define ESP32_RMT_REGS_SIZE 0x800
#define ESP32_RMT_RAM_WORDS 512
#define ESP32_RMT_IO_SIZE   0x1000

typedef enum Esp32RmtChip {
    ESP32_RMT_ESP32,
    ESP32_RMT_ESP32S3,
    ESP32_RMT_ESP32C3,
} Esp32RmtChip;

typedef struct Esp32RmtLayout Esp32RmtLayout;

/* A transmission in progress */
typedef struct Esp32RmtTx {
    Esp32RmtState *rmt;
    int channel;
    bool busy;
    bool done;          /* The end was read: the timer finishes the transmission */
    bool threshold;     /* The timer is for a threshold interrupt */
    bool level;         /* Last level sent */
    unsigned pos;       /* Next symbol, from the channel's first word */
    int64_t start_ns;
    uint64_t ps;        /* How long the symbols read so far last */
    QEMUTimer *timer;
} Esp32RmtTx;

struct Esp32RmtState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;

    Esp32RmtChip chip;  /* Set before realize */
    const Esp32RmtLayout *layout;
    uint32_t regs[ESP32_RMT_REGS_SIZE / 4];
    uint32_t ram[ESP32_RMT_RAM_WORDS];
    Esp32RmtTx tx[ESP32_RMT_CHANNELS];
};
