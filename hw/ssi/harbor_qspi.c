/*
 * Harbor SPI NOR flash controller with XIP
 *
 * Models HarborSpiFlashController from the Harbor framework. The CPU-side bus
 * port is the execute-in-place window itself: a read in the window makes the
 * controller issue a flash read command on the SPI pins.
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/ssi/harbor_qspi.h"
#include "hw/ssi/ssi.h"

/*
 * Fill the cache line covering line_base with one SPI read command
 * sequence: assert CS once, send the opcode, address and dummy cycles
 * once, then clock cache-line-size data bytes with CS held low, then
 * deassert. This is the "read-ahead line" behaviour of Harbor's own
 * HarborSpiFlashConfig.readAheadLine: one flash command services many
 * bus reads instead of one command per byte.
 *
 * The line is clamped so it never reads past the end of the attached
 * part.
 */
static void harbor_qspi_fill_line(HarborQspiState *s, hwaddr line_base)
{
    uint32_t len = s->cache_line_size;
    uint32_t i;
    int j;

    if (line_base + len > s->size) {
        len = s->size - line_base;
    }

    qemu_set_irq(s->cs_line, 0);

    ssi_transfer(s->spi, s->read_cmd);
    for (j = s->addr_bytes - 1; j >= 0; j--) {
        ssi_transfer(s->spi, (line_base >> (j * 8)) & 0xFF);
    }
    for (j = 0; j < s->dummy_bytes; j++) {
        ssi_transfer(s->spi, 0);
    }

    for (i = 0; i < len; i++) {
        s->line_buf[i] = ssi_transfer(s->spi, 0) & 0xFF;
    }

    qemu_set_irq(s->cs_line, 1);

    s->line_addr = line_base;
    s->line_len = len;
    s->line_valid = true;
}

/*
 * The XIP window is read-only and the m25p80 behind it never changes
 * contents during a run (the CPU bus cannot program or erase it; see
 * harbor_qspi_xip_write() below), so caching what the flash returned for
 * a line is safe: a re-read of the same address is guaranteed to return
 * the same value whether it comes from the buffer or from a fresh SPI
 * command.
 */
static uint64_t harbor_qspi_xip_read(void *opaque, hwaddr addr,
                                     unsigned int size)
{
    HarborQspiState *s = opaque;
    uint64_t value = 0;
    hwaddr mask = s->cache_line_size - 1;
    unsigned int i;

    /*
     * Walk byte by byte so a read that straddles a line boundary just
     * triggers a second refill for the bytes past the boundary. Reads
     * are at most 8 bytes (the bus word), so this loop is cheap and the
     * refill it may trigger only happens at line edges.
     */
    for (i = 0; i < size; i++) {
        hwaddr byte_addr = addr + i;
        hwaddr line_base = byte_addr & ~mask;
        uint32_t offset = byte_addr - line_base;
        uint8_t byte;

        if (!s->line_valid || s->line_addr != line_base) {
            harbor_qspi_fill_line(s, line_base);
        }

        byte = (offset < s->line_len) ? s->line_buf[offset] : 0xFF;
        value |= (uint64_t)byte << (i * 8);
    }

    return value;
}

static void harbor_qspi_xip_write(void *opaque, hwaddr addr,
                                  uint64_t value, unsigned int size)
{
    /*
     * The CPU bus cannot program the part. Harbor routes erase and program
     * through a separate command interface that only the DFU provisioning
     * path drives.
     */
    qemu_log_mask(LOG_GUEST_ERROR,
                  "%s: write to read-only XIP window at 0x%" HWADDR_PRIx "\n",
                  __func__, addr);
}

static const MemoryRegionOps harbor_qspi_xip_ops = {
    .read = harbor_qspi_xip_read,
    .write = harbor_qspi_xip_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
};

static void harbor_qspi_realize(DeviceState *dev, Error **errp)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    HarborQspiState *s = HARBOR_QSPI(dev);

    if (!is_power_of_2(s->cache_line_size)) {
        error_setg(errp, "cache-line-size must be a power of two");
        return;
    }

    s->spi = ssi_create_bus(dev, "spi");
    sysbus_init_irq(sbd, &s->cs_line);

    memory_region_init_io(&s->xip, OBJECT(s), &harbor_qspi_xip_ops, s,
                          TYPE_HARBOR_QSPI ".xip", s->size);
    sysbus_init_mmio(sbd, &s->xip);

    s->line_buf = g_malloc(s->cache_line_size);
}

static void harbor_qspi_unrealize(DeviceState *dev)
{
    HarborQspiState *s = HARBOR_QSPI(dev);

    g_free(s->line_buf);
    s->line_buf = NULL;
}

static void harbor_qspi_reset(DeviceState *dev)
{
    HarborQspiState *s = HARBOR_QSPI(dev);

    qemu_set_irq(s->cs_line, 1);
    s->line_valid = false;
}

static const Property harbor_qspi_properties[] = {
    DEFINE_PROP_UINT64("size", HarborQspiState, size, 16 * MiB),
    DEFINE_PROP_UINT8("read-cmd", HarborQspiState, read_cmd, 0x6B),
    DEFINE_PROP_UINT8("addr-bytes", HarborQspiState, addr_bytes, 3),
    DEFINE_PROP_UINT8("dummy-bytes", HarborQspiState, dummy_bytes, 1),
    /*
     * A real bootloader executes straight out of this XIP window while it
     * also copies flash-resident data through it (Weir's FSBL is one
     * example: its own code and the payload it is copying live in
     * different parts of the same part). Instruction fetches and data
     * reads then land in different, far-apart lines, and a single-line
     * cache cannot hold both at once: whichever was fetched last evicts
     * the other, so nearly every access is a miss. Under that pattern the
     * cost of a miss is what matters, and that cost is 5 + cache-line-size
     * ssi_transfer() calls, so a small default keeps a forced miss cheap.
     * 64 was measured against the real Weir FSBL image: it still gets the
     * multi-line-sequential-run win this cache exists for, and it took
     * the flash copy from not finishing in 10 minutes to under 3.
     * Firmware that does not execute in place from this window (or that
     * separates its code and data footprints by less than a line) can
     * raise this back up for a bigger sequential-run win.
     */
    DEFINE_PROP_UINT32("cache-line-size", HarborQspiState, cache_line_size,
                       64),
};

static void harbor_qspi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, harbor_qspi_properties);
    device_class_set_legacy_reset(dc, harbor_qspi_reset);
    dc->realize = harbor_qspi_realize;
    dc->unrealize = harbor_qspi_unrealize;
}

static const TypeInfo harbor_qspi_info = {
    .name          = TYPE_HARBOR_QSPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(HarborQspiState),
    .class_init    = harbor_qspi_class_init,
};

static void harbor_qspi_register_types(void)
{
    type_register_static(&harbor_qspi_info);
}

type_init(harbor_qspi_register_types)
