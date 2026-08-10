/*
 * Harbor SPI master controller
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_HARBOR_SPI_H
#define HW_SSI_HARBOR_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_HARBOR_SPI "harbor.spi"
OBJECT_DECLARE_SIMPLE_TYPE(HarborSpiState, HARBOR_SPI)

/* Registers, each in its own 64-bit slot. */
#define HARBOR_SPI_R_CTRL      0x00
#define HARBOR_SPI_R_STATUS    0x08
#define HARBOR_SPI_R_DATA      0x10
#define HARBOR_SPI_R_DIVIDER   0x18
#define HARBOR_SPI_R_CS        0x20
#define HARBOR_SPI_R_DMA_ADDR  0x28
#define HARBOR_SPI_R_DMA_LEN   0x30
#define HARBOR_SPI_R_DMA_CTRL  0x38

struct HarborSpiState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;
    SSIBus *spi;
    qemu_irq irq;
    qemu_irq *cs_lines;

    uint32_t ctrl;
    uint32_t divider;
    uint32_t cs;
    uint64_t dma_addr;
    uint32_t dma_len;
    uint32_t dma_ctrl;

    uint8_t rx_data;
    bool rx_ready;
    bool dma_busy;
    bool dma_done;
    uint8_t dma_busy_reads;

    uint32_t num_cs;
    uint32_t clock_frequency;
    bool dma;
};

#endif /* HW_SSI_HARBOR_SPI_H */
