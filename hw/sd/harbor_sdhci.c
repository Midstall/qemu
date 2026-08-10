/*
 * Harbor SD/SDIO/eMMC host controller
 *
 * Models HarborSdioController from the Harbor framework. This is NOT the SD
 * Host Controller Interface (SDHCI) register map, despite the device tree's
 * "harbor,sdhci" compatible string: the register layout is Harbor's own, and
 * hw/sd/sdhci.c is not reusable here. Each register sits in its own 8-byte
 * slot, matching every other Harbor peripheral on the byte-addressed fabric.
 *
 * This is native SD mode, not SPI mode: a plain sd-card is attached on an
 * SDBus and driven with sdbus_do_command()/sdbus_read_data()/
 * sdbus_write_data(). The command engine and the ADMA descriptor engine both
 * run to completion synchronously within the register write that starts
 * them (QEMU has no need to model the SD clock bit-by-bit), so STATUS.busy
 * is never observed set by a guest that polls it after the write returns.
 *
 * ADMA is the only data-transfer path a real Harbor driver uses (see
 * harbor_sdio.zig's module comment: the DAT engine paces itself from the SD
 * clock and only ADMA has the matching flow control), but the DATA register
 * also supports a plain PIO data phase for a command that sets the data-
 * present bit without the ADMA bit, matching the register map's own
 * description of DATA as a read/write FIFO.
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/sd/harbor_sdhci.h"
#include "hw/sd/sd.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_HARBOR_SDHCI_BUS "harbor-sdhci-bus"
/* Reuses the SDBus typedef from TYPE_SD_BUS, as bcm2835-sdhost-bus does. */
DECLARE_INSTANCE_CHECKER(SDBus, HARBOR_SDHCI_BUS, TYPE_HARBOR_SDHCI_BUS)

/*
 * CTRL[0] enable, CTRL[5:4] active bus width (0:1-bit, 1:4-bit, 2:8-bit).
 * Taken from sdio.dart's CTRL write path and matched against
 * harbor_sdio.zig's CTRL_ENABLE / CTRL_WIDTH_SHIFT constants.
 */
#define CTRL_ENABLE             (1 << 0)
#define CTRL_WIDTH_SHIFT        4
#define CTRL_WIDTH_MASK         (0x3 << CTRL_WIDTH_SHIFT)
#define CTRL_WMASK              (CTRL_ENABLE | CTRL_WIDTH_MASK)

/* STATUS is read-only: card_detect(0), busy(8), data-ready(9). */
#define STATUS_CARD_DETECT      (1 << 0)
#define STATUS_BUSY             (1 << 8)
#define STATUS_DATA_READY       (1 << 9)

/*
 * CMD[5:0] index, [7:6] response type, [8] data present, [9] direction
 * (0 write, 1 read), [10] use the ADMA descriptor engine.
 */
#define CMD_INDEX_MASK          0x3f
#define CMD_RESP_SHIFT          6
#define CMD_RESP_MASK           (0x3 << CMD_RESP_SHIFT)
#define CMD_DATA_PRESENT        (1 << 8)
#define CMD_DIR_READ            (1 << 9)
#define CMD_USE_ADMA            (1 << 10)

#define RESP_NONE               0
#define RESP_SHORT              1
#define RESP_LONG               2
#define RESP_BUSY               3

/* INT_STATUS / INT_ENABLE, write-1-to-clear on INT_STATUS. */
#define INT_CMD_DONE            (1 << 0)
#define INT_DATA_DONE           (1 << 1)
#define INT_DATA_REQ            (1 << 2)
#define INT_DATA_CRC_ERR        (1 << 3)
#define INT_CMD_TIMEOUT         (1 << 4)
#define INT_WRITE_ERR           (1 << 5)
#define INT_ALL_MASK            0x3f

/* ADMA_ADDR bit[31] of the length word is the end-of-chain flag. */
#define ADMA_DESC_END           (1U << 31)
#define ADMA_DESC_LEN_MASK      0xffff

/*
 * A guard against a malformed or malicious descriptor chain that never sets
 * the end flag: 256 descriptors covers any real transfer (BLK_COUNT is only
 * 16 bits, and a single descriptor's 16-bit length field alone can cover a
 * 64 KiB block run), so hitting this cap always means a broken chain, not a
 * legitimate large transfer.
 */
#define ADMA_MAX_DESCRIPTORS    256

static void harbor_sdhci_irq_bh(void *opaque)
{
    HarborSdhciState *s = opaque;

    qemu_set_irq(s->irq, !!(s->int_status & s->int_enable));
}

/*
 * Raise the interrupt from a bottom half rather than inline.
 *
 * The command and ADMA engines complete synchronously inside the register
 * write that starts them, so calling qemu_set_irq() here would deliver the
 * interrupt while the guest is still executing inside the critical section
 * that issued the command. Real hardware cannot do that: the transfer takes
 * SD clocks, and the interrupt arrives long after the driver has dropped its
 * lock. A guest driver that takes a spinlock around submission and takes the
 * same lock in its handler therefore deadlocks against this model on a
 * single-CPU machine, spinning forever in do_raw_spin_lock().
 *
 * Deferring to a bottom half restores the ordering the driver is entitled to
 * assume: the write returns, the guest leaves its critical section, and only
 * then does the interrupt land.
 */
static void harbor_sdhci_update_irq(HarborSdhciState *s)
{
    qemu_bh_schedule(s->irq_bh);
}

static uint32_t harbor_sdhci_status(HarborSdhciState *s)
{
    uint32_t status = 0;

    if (sdbus_get_inserted(&s->sdbus)) {
        status |= STATUS_CARD_DETECT;
    }
    /*
     * The command and ADMA engines run to completion inside the register
     * write that starts them, so busy is never observed set by a guest that
     * reads STATUS afterwards.
     *
     * Announcing completion from a bottom half instead, so that a polling
     * driver sees busy at least once as it would on real hardware, was tried
     * and is far too slow: it costs a main-loop round trip per 512-byte
     * transfer, and the firmware's own UEFI block reads made no measurable
     * progress in 49 minutes. The interrupt is still deferred, which is cheap
     * because it fires once per request rather than once per transfer.
     */
    if (s->data_active && s->data_remain > 0) {
        status |= STATUS_DATA_READY;
    }

    return status;
}

/*
 * Walk the ADMA descriptor chain starting at ADMA_ADDR, moving exactly
 * total_len bytes between the card and physical memory. Each descriptor is
 * two 32-bit words: [buffer address][length in bits 15:0 | end flag in bit
 * 31]. Descriptors are consecutive in memory (no explicit "next" pointer),
 * so a chain is walked 8 bytes at a time until a descriptor sets the end
 * flag or total_len bytes have moved.
 *
 * Returns true once exactly total_len bytes have been transferred, false on
 * a malformed chain (a zero-length descriptor, or the end flag never seen).
 */
static bool harbor_sdhci_adma_transfer(HarborSdhciState *s, bool is_read,
                                       uint32_t total_len)
{
    hwaddr desc_ptr = s->adma_addr;
    uint32_t bytes_done = 0;
    int i;

    if (total_len == 0) {
        return true;
    }

    trace_harbor_sdhci_adma_start(desc_ptr, total_len);

    for (i = 0; i < ADMA_MAX_DESCRIPTORS && bytes_done < total_len; i++) {
        uint8_t desc_words[8];
        uint32_t addr, ctrl, len, chunk;
        bool end, ok;
        uint8_t *buf;

        if (dma_memory_read(&address_space_memory, desc_ptr, desc_words,
                            sizeof(desc_words), MEMTXATTRS_UNSPECIFIED)
            != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: cannot fetch ADMA descriptor at 0x%"
                          HWADDR_PRIx "\n", __func__, desc_ptr);
            return false;
        }
        addr = ldl_le_p(&desc_words[0]);
        ctrl = ldl_le_p(&desc_words[4]);
        len = ctrl & ADMA_DESC_LEN_MASK;
        end = (ctrl & ADMA_DESC_END) != 0;

        if (len == 0) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: zero-length ADMA descriptor at 0x%"
                          HWADDR_PRIx "\n", __func__, desc_ptr);
            return false;
        }

        chunk = len;
        if (chunk > total_len - bytes_done) {
            chunk = total_len - bytes_done;
        }

        trace_harbor_sdhci_adma_desc(desc_ptr, addr, len, end, chunk);

        buf = g_malloc(chunk);
        if (is_read) {
            sdbus_read_data(&s->sdbus, buf, chunk);
            ok = dma_memory_write(&address_space_memory, addr, buf, chunk,
                                  MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
        } else {
            ok = dma_memory_read(&address_space_memory, addr, buf, chunk,
                                 MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
            if (ok) {
                sdbus_write_data(&s->sdbus, buf, chunk);
            }
        }
        g_free(buf);

        if (!ok) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: ADMA %s of 0x%x bytes at 0x%x failed\n",
                          __func__, is_read ? "write" : "read", chunk, addr);
            return false;
        }

        bytes_done += chunk;
        desc_ptr += 8;

        if (end) {
            break;
        }
    }

    trace_harbor_sdhci_adma_done(bytes_done, total_len);

    return bytes_done == total_len;
}

/*
 * Issue one command on CMD write: build the request from CMD's index plus
 * the already-latched CMD_ARG, run it over the SDBus, and latch the
 * response into RESP0-3 by response type (short: RESP0 only; long R2: all
 * four). A response the card never sent, or one whose length does not match
 * the requested type, is a command timeout. A data-present command then
 * runs its data phase, through ADMA or through the PIO DATA register.
 */
static void harbor_sdhci_do_cmd(HarborSdhciState *s, uint32_t value)
{
    SDRequest request;
    uint8_t resp[16];
    size_t rlen;
    uint32_t index = value & CMD_INDEX_MASK;
    uint32_t resp_type = (value & CMD_RESP_MASK) >> CMD_RESP_SHIFT;
    bool data_present = (value & CMD_DATA_PRESENT) != 0;
    bool dir_read = (value & CMD_DIR_READ) != 0;
    bool use_adma = (value & CMD_USE_ADMA) != 0;
    bool cmd_ok = false;

    /*
     * Keep the whole written value: a guest that reads CMD back expects the
     * data-present, direction and DMA bits it wrote, not just the index and
     * response type.
     */
    s->cmd = value;

    request.cmd = index;
    request.arg = s->cmd_arg;
    request.crc = 0;

    trace_harbor_sdhci_cmd(index, s->cmd_arg, resp_type, data_present,
                           dir_read, use_adma);

    rlen = sdbus_do_command(&s->sdbus, &request, resp, sizeof(resp));

    trace_harbor_sdhci_cmd_resp(rlen, ldl_be_p(&resp[0]));

    switch (resp_type) {
    case RESP_NONE:
        cmd_ok = true;
        break;
    case RESP_LONG:
        if (rlen == 16) {
            s->resp[0] = ldl_be_p(&resp[12]);
            s->resp[1] = ldl_be_p(&resp[8]);
            s->resp[2] = ldl_be_p(&resp[4]);
            s->resp[3] = ldl_be_p(&resp[0]);
            cmd_ok = true;
        }
        break;
    case RESP_SHORT:
    case RESP_BUSY:
        if (rlen == 4) {
            s->resp[0] = ldl_be_p(&resp[0]);
            s->resp[1] = 0;
            s->resp[2] = 0;
            s->resp[3] = 0;
            cmd_ok = true;
        }
        break;
    default:
        break;
    }

    if (!cmd_ok) {
        s->int_status |= INT_CMD_TIMEOUT;
        harbor_sdhci_update_irq(s);
        return;
    }

    s->int_status |= INT_CMD_DONE;

    if (data_present) {
        uint32_t total = s->blk_size * s->blk_count;

        if (use_adma) {
            if (harbor_sdhci_adma_transfer(s, dir_read, total)) {
                s->int_status |= INT_DATA_DONE;
            } else {
                s->int_status |= dir_read ? INT_DATA_CRC_ERR : INT_WRITE_ERR;
            }
        } else {
            s->data_dir_read = dir_read;
            s->data_remain = total;
            s->data_active = total != 0;
            s->int_status |= total != 0 ? INT_DATA_REQ : INT_DATA_DONE;
        }
    }

    harbor_sdhci_update_irq(s);
}

/*
 * A card read pops up to 4 bytes per access from the card, matching the
 * one-word PIO holding register the RTL describes for DATA. A card write
 * (or no data phase at all) reads back the last latched holding value.
 */
static uint32_t harbor_sdhci_data_read(HarborSdhciState *s)
{
    uint8_t buf[4] = { 0, 0, 0, 0 };
    uint32_t n;

    if (!s->data_active || !s->data_dir_read || s->data_remain == 0) {
        return s->data;
    }

    n = s->data_remain < 4 ? s->data_remain : 4;
    sdbus_read_data(&s->sdbus, buf, n);
    s->data = ldl_le_p(buf);
    s->data_remain -= n;
    if (s->data_remain == 0) {
        s->data_active = false;
        s->int_status |= INT_DATA_DONE;
    } else {
        s->int_status |= INT_DATA_REQ;
    }
    harbor_sdhci_update_irq(s);

    return s->data;
}

static void harbor_sdhci_data_write(HarborSdhciState *s, uint32_t value)
{
    uint8_t buf[4];
    uint32_t n;

    s->data = value;

    if (!s->data_active || s->data_dir_read || s->data_remain == 0) {
        return;
    }

    n = s->data_remain < 4 ? s->data_remain : 4;
    stl_le_p(buf, value);
    sdbus_write_data(&s->sdbus, buf, n);
    s->data_remain -= n;
    if (s->data_remain == 0) {
        s->data_active = false;
        s->int_status |= INT_DATA_DONE;
    } else {
        s->int_status |= INT_DATA_REQ;
    }
    harbor_sdhci_update_irq(s);
}

static uint64_t harbor_sdhci_read(void *opaque, hwaddr addr, unsigned size)
{
    HarborSdhciState *s = opaque;

    switch (addr) {
    case HARBOR_SDHCI_R_CTRL:
        return s->ctrl;
    case HARBOR_SDHCI_R_STATUS:
        return harbor_sdhci_status(s);
    case HARBOR_SDHCI_R_CLK_DIV:
        return s->clk_div;
    case HARBOR_SDHCI_R_CMD:
        return s->cmd;
    case HARBOR_SDHCI_R_CMD_ARG:
        return s->cmd_arg;
    case HARBOR_SDHCI_R_RESP0:
        return s->resp[0];
    case HARBOR_SDHCI_R_RESP1:
        return s->resp[1];
    case HARBOR_SDHCI_R_RESP2:
        return s->resp[2];
    case HARBOR_SDHCI_R_RESP3:
        return s->resp[3];
    case HARBOR_SDHCI_R_DATA:
        return harbor_sdhci_data_read(s);
    case HARBOR_SDHCI_R_BLK_SIZE:
        return s->blk_size;
    case HARBOR_SDHCI_R_BLK_COUNT:
        return s->blk_count;
    case HARBOR_SDHCI_R_INT_STATUS:
        return s->int_status;
    case HARBOR_SDHCI_R_INT_ENABLE:
        return s->int_enable;
    case HARBOR_SDHCI_R_ADMA_ADDR:
        return s->adma_addr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad read at 0x%" HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void harbor_sdhci_write(void *opaque, hwaddr addr, uint64_t val64,
                               unsigned size)
{
    HarborSdhciState *s = opaque;
    uint32_t value = val64;

    trace_harbor_sdhci_write(addr, value);

    switch (addr) {
    case HARBOR_SDHCI_R_CTRL:
        s->ctrl = value & CTRL_WMASK;
        break;
    case HARBOR_SDHCI_R_STATUS:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only STATUS\n", __func__);
        break;
    case HARBOR_SDHCI_R_CLK_DIV:
        s->clk_div = value & 0xffff;
        break;
    case HARBOR_SDHCI_R_CMD:
        harbor_sdhci_do_cmd(s, value);
        break;
    case HARBOR_SDHCI_R_CMD_ARG:
        s->cmd_arg = value;
        break;
    case HARBOR_SDHCI_R_RESP0:
    case HARBOR_SDHCI_R_RESP1:
    case HARBOR_SDHCI_R_RESP2:
    case HARBOR_SDHCI_R_RESP3:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only RESP\n", __func__);
        break;
    case HARBOR_SDHCI_R_DATA:
        harbor_sdhci_data_write(s, value);
        break;
    case HARBOR_SDHCI_R_BLK_SIZE:
        s->blk_size = value & 0xfff;
        break;
    case HARBOR_SDHCI_R_BLK_COUNT:
        s->blk_count = value & 0xffff;
        break;
    case HARBOR_SDHCI_R_INT_STATUS:
        s->int_status &= ~(value & INT_ALL_MASK);
        harbor_sdhci_update_irq(s);
        break;
    case HARBOR_SDHCI_R_INT_ENABLE:
        s->int_enable = value & INT_ALL_MASK;
        harbor_sdhci_update_irq(s);
        break;
    case HARBOR_SDHCI_R_ADMA_ADDR:
        s->adma_addr = value;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad write at 0x%" HWADDR_PRIx "\n", __func__, addr);
        break;
    }
}

static const MemoryRegionOps harbor_sdhci_ops = {
    .read = harbor_sdhci_read,
    .write = harbor_sdhci_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
};

static void harbor_sdhci_reset(DeviceState *dev)
{
    HarborSdhciState *s = HARBOR_SDHCI(dev);

    s->ctrl = 0;
    s->clk_div = 124; /* ~400 kHz from a 50 MHz input, matching the RTL */
    s->cmd = 0;
    s->cmd_arg = 0;
    memset(s->resp, 0, sizeof(s->resp));
    s->data = 0;
    s->blk_size = 512;
    s->blk_count = 1;
    s->int_status = 0;
    s->int_enable = 0;
    s->adma_addr = 0;
    s->data_active = false;
    s->data_dir_read = false;
    s->data_remain = 0;

    qemu_set_irq(s->irq, 0);
}

static void harbor_sdhci_realize(DeviceState *dev, Error **errp)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    HarborSdhciState *s = HARBOR_SDHCI(dev);

    memory_region_init_io(&s->mmio, OBJECT(s), &harbor_sdhci_ops, s,
                          TYPE_HARBOR_SDHCI, 0x1000);
    sysbus_init_mmio(sbd, &s->mmio);
    sysbus_init_irq(sbd, &s->irq);
    s->irq_bh = qemu_bh_new(harbor_sdhci_irq_bh, s);
}

static void harbor_sdhci_init(Object *obj)
{
    HarborSdhciState *s = HARBOR_SDHCI(obj);

    qbus_init(&s->sdbus, sizeof(s->sdbus), TYPE_HARBOR_SDHCI_BUS,
             DEVICE(obj), "sd-bus");
}

static void harbor_sdhci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = harbor_sdhci_realize;
    device_class_set_legacy_reset(dc, harbor_sdhci_reset);
    /* SoC-integrated, like the other Harbor controllers; not user-creatable. */
    dc->user_creatable = false;
}

static const TypeInfo harbor_sdhci_types[] = {
    {
        .name           = TYPE_HARBOR_SDHCI,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(HarborSdhciState),
        .class_init     = harbor_sdhci_class_init,
        .instance_init  = harbor_sdhci_init,
    },
    {
        .name           = TYPE_HARBOR_SDHCI_BUS,
        .parent         = TYPE_SD_BUS,
        .instance_size  = sizeof(SDBus),
    },
};

DEFINE_TYPES(harbor_sdhci_types)
