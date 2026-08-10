/*
 * Harbor SPI master controller
 *
 * Models HarborSpiController from the Harbor framework. Each register sits in
 * its own 64-bit slot, so a 32-bit access lands in the low word on both a
 * 32-bit and a 64-bit fabric.
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/ssi/harbor_spi.h"
#include "hw/ssi/ssi.h"
#include "system/address-spaces.h"
#include "system/dma.h"

/*
 * Bit layout taken from HarborSpiController's CTRL write path in
 * harbor/packages/harbor/lib/src/peripherals/spi.dart: enable(0), cpol(1),
 * cpha(2), loopback(3). There is no separate master/slave bit in the
 * register; mode is fixed at synthesis time.
 */
#define CTRL_ENABLE     (1 << 0)
#define CTRL_CPOL       (1 << 1)
#define CTRL_CPHA       (1 << 2)
#define CTRL_LOOPBACK   (1 << 3)

/*
 * Status register layout, taken from the RTL comment at spi.dart:229
 * ("busy | tx_empty<<1 | rx_ready<<2, plus dma_busy<<3 | dma_done<<4") and
 * matched against the driver's ST_* constants in harbor_spi.zig. There is
 * no overrun bit; that concept does not exist in the real register.
 */
#define STATUS_BUSY     (1 << 0)
#define STATUS_TX_EMPTY (1 << 1)
#define STATUS_RX_READY (1 << 2)
#define STATUS_DMA_BUSY (1 << 3)
#define STATUS_DMA_DONE (1 << 4)

/* DMA_CTRL bit 0 starts a transfer and self-clears. */
#define DMA_CTRL_START  (1 << 0)

static void harbor_spi_update_cs(HarborSpiState *s)
{
    int i;

    for (i = 0; i < s->num_cs; i++) {
        /* The CS register holds the output value, active low on the wire. */
        qemu_set_irq(s->cs_lines[i], !(s->cs & (1 << i)));
    }
}

/*
 * QEMU transfers are synchronous, so a DMA run below completes before this
 * function is ever called. To still satisfy the driver's busy handshake
 * (harbor_spi.zig readDma(), around lines 167-178) dma_busy is left set
 * across the write that started the transfer and cleared here, on STATUS
 * reads.
 *
 * The driver does not poll with a single read per phase: each of its two
 * while loops exits the moment its condition is met, and is immediately
 * followed by a second, confirmatory STATUS read (the "never started" /
 * "never finished" checks). So a successful transfer is observed over
 * exactly four STATUS reads: BUSY=1, BUSY=1, BUSY=0, BUSY=0. Clearing
 * dma_busy on the first read (as opposed to the second) makes that second,
 * confirmatory read see BUSY already gone and fail the transfer with
 * "never started" even though it did. dma_busy_reads counts down from 2 so
 * the bit stays observably set for exactly two reads before clearing, which
 * is what real hardware would look like sampled at these same four points.
 */
static uint32_t harbor_spi_status(HarborSpiState *s)
{
    uint32_t status = STATUS_TX_EMPTY;

    if (s->rx_ready) {
        status |= STATUS_RX_READY;
    }
    if (s->dma_busy) {
        status |= STATUS_DMA_BUSY;
        if (s->dma_busy_reads > 0) {
            s->dma_busy_reads--;
        }
        if (s->dma_busy_reads == 0) {
            s->dma_busy = false;
        }
    }
    if (s->dma_done) {
        status |= STATUS_DMA_DONE;
    }

    return status;
}

static uint8_t harbor_spi_xfer_byte(HarborSpiState *s, uint8_t tx)
{
    if (s->ctrl & CTRL_LOOPBACK) {
        return tx;
    }
    return ssi_transfer(s->spi, tx);
}

static void harbor_spi_transfer(HarborSpiState *s, uint8_t tx)
{
    s->rx_data = harbor_spi_xfer_byte(s, tx);
    s->rx_ready = true;
}

/*
 * No River SoC currently enables the DMA engine below. Creek V1 is the only
 * one carrying this controller and its SPI master has no DMA, while Delta V1
 * uses the SD/SDIO host instead. The engine is kept deliberately: Harbor's
 * controller really does offer it, it was verified working against firmware
 * while Delta still used SPI, and a later SoC may turn it back on. Do not
 * remove it as dead code.
 *
 * The engine writes full bus-width beats: on this 64-bit fabric dma_addr
 * must be 8-byte aligned and dma_len a multiple of 8 (DMA_ALIGN in
 * harbor_spi.zig:135).
 */
#define DMA_ALIGN 8

/*
 * The DMA block engine. Direction is fixed SD -> memory: the hardware
 * latches DMA_CTRL's direction bit but never reads it back, so a transfer
 * always clocks 0xFF out and writes the results over memory (spi.dart /
 * harbor_spi.zig:75-78). There is no mem -> SD path to implement.
 *
 * The driver enforces the DMA_ALIGN rule before ever starting a transfer,
 * so a misaligned or zero-length request here would indicate a driver bug;
 * log it and skip the transfer rather than letting dma_memory_write() see
 * a length of 0 turn into a no-op that still claims success, or write
 * short of a beat boundary.
 */
static void harbor_spi_dma_run(HarborSpiState *s)
{
    g_autofree uint8_t *buf = NULL;
    uint32_t i;

    if (s->dma_len == 0 || s->dma_len % DMA_ALIGN != 0 ||
        s->dma_addr % DMA_ALIGN != 0) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: misaligned DMA transfer (addr=0x%" PRIx64
                      " len=%u)\n", __func__, s->dma_addr, s->dma_len);
        return;
    }

    buf = g_malloc(s->dma_len);
    for (i = 0; i < s->dma_len; i++) {
        buf[i] = harbor_spi_xfer_byte(s, 0xFF);
    }
    dma_memory_write(&address_space_memory, s->dma_addr, buf, s->dma_len,
                     MEMTXATTRS_UNSPECIFIED);
}

static uint64_t harbor_spi_read(void *opaque, hwaddr addr, unsigned int size)
{
    HarborSpiState *s = opaque;

    switch (addr) {
    case HARBOR_SPI_R_CTRL:
        return s->ctrl;
    case HARBOR_SPI_R_STATUS:
        return harbor_spi_status(s);
    case HARBOR_SPI_R_DATA:
        s->rx_ready = false;
        return s->rx_data;
    case HARBOR_SPI_R_DIVIDER:
        return s->divider;
    case HARBOR_SPI_R_CS:
        return s->cs;
    case HARBOR_SPI_R_DMA_ADDR:
        return s->dma ? s->dma_addr : 0;
    case HARBOR_SPI_R_DMA_LEN:
        return s->dma ? s->dma_len : 0;
    case HARBOR_SPI_R_DMA_CTRL:
        return s->dma ? s->dma_ctrl : 0;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad read at 0x%" HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void harbor_spi_write(void *opaque, hwaddr addr, uint64_t val64,
                             unsigned int size)
{
    HarborSpiState *s = opaque;
    uint32_t value = val64;

    switch (addr) {
    case HARBOR_SPI_R_CTRL:
        s->ctrl = value;
        break;
    case HARBOR_SPI_R_STATUS:
        /*
         * A controller built with DMA is write-1-to-clear on DMA_DONE
         * (spi.dart:382-393); every other bit is read-only. Without DMA the
         * whole register stays read-only, as before.
         */
        if (!s->dma) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: write to read-only STATUS\n", __func__);
            break;
        }
        if (value & STATUS_DMA_DONE) {
            s->dma_done = false;
        }
        break;
    case HARBOR_SPI_R_DATA:
        harbor_spi_transfer(s, value & 0xFF);
        break;
    case HARBOR_SPI_R_DIVIDER:
        s->divider = value;
        break;
    case HARBOR_SPI_R_CS:
        s->cs = value;
        harbor_spi_update_cs(s);
        break;
    case HARBOR_SPI_R_DMA_ADDR:
        if (!s->dma) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: DMA register written but DMA is absent\n",
                          __func__);
            break;
        }
        /* Full width: the driver writes a pointer-sized address here. */
        s->dma_addr = val64;
        break;
    case HARBOR_SPI_R_DMA_LEN:
        if (!s->dma) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: DMA register written but DMA is absent\n",
                          __func__);
            break;
        }
        s->dma_len = value;
        break;
    case HARBOR_SPI_R_DMA_CTRL:
        if (!s->dma) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: DMA register written but DMA is absent\n",
                          __func__);
            break;
        }
        if (value & DMA_CTRL_START) {
            /*
             * DMA_CTRL is self-clearing, so nothing persists in dma_ctrl.
             * See the harbor_spi_status() comment for why dma_busy stays
             * observably set for the first two STATUS reads after this
             * write instead of clearing immediately.
             */
            s->dma_busy = true;
            s->dma_busy_reads = 2;
            harbor_spi_dma_run(s);
            s->dma_done = true;
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad write at 0x%" HWADDR_PRIx "\n", __func__, addr);
        break;
    }
}

static const MemoryRegionOps harbor_spi_ops = {
    .read = harbor_spi_read,
    .write = harbor_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
};

static void harbor_spi_reset(DeviceState *dev)
{
    HarborSpiState *s = HARBOR_SPI(dev);

    s->ctrl = 0;
    s->divider = 0;
    s->cs = 0;
    s->dma_addr = 0;
    s->dma_len = 0;
    s->dma_ctrl = 0;
    s->rx_data = 0;
    s->rx_ready = false;
    s->dma_busy = false;
    s->dma_done = false;
    s->dma_busy_reads = 0;

    harbor_spi_update_cs(s);
    qemu_set_irq(s->irq, 0);
}

static void harbor_spi_realize(DeviceState *dev, Error **errp)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    HarborSpiState *s = HARBOR_SPI(dev);
    int i;

    s->spi = ssi_create_bus(dev, "spi");
    sysbus_init_irq(sbd, &s->irq);

    s->cs_lines = g_new0(qemu_irq, s->num_cs);
    for (i = 0; i < s->num_cs; i++) {
        sysbus_init_irq(sbd, &s->cs_lines[i]);
    }

    memory_region_init_io(&s->mmio, OBJECT(s), &harbor_spi_ops, s,
                          TYPE_HARBOR_SPI, 0x1000);
    sysbus_init_mmio(sbd, &s->mmio);
}

static const Property harbor_spi_properties[] = {
    DEFINE_PROP_UINT32("num-cs", HarborSpiState, num_cs, 1),
    DEFINE_PROP_UINT32("clock-frequency", HarborSpiState, clock_frequency, 0),
    DEFINE_PROP_BOOL("dma", HarborSpiState, dma, false),
};

static void harbor_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, harbor_spi_properties);
    device_class_set_legacy_reset(dc, harbor_spi_reset);
    dc->realize = harbor_spi_realize;
}

static const TypeInfo harbor_spi_info = {
    .name          = TYPE_HARBOR_SPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(HarborSpiState),
    .class_init    = harbor_spi_class_init,
};

static void harbor_spi_register_types(void)
{
    type_register_static(&harbor_spi_info);
}

type_init(harbor_spi_register_types)
