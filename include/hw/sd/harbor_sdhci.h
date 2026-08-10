/*
 * Harbor SD/SDIO/eMMC host controller
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SD_HARBOR_SDHCI_H
#define HW_SD_HARBOR_SDHCI_H

#include "hw/core/sysbus.h"
#include "hw/sd/sd.h"
#include "qom/object.h"

#define TYPE_HARBOR_SDHCI "harbor.sdhci"
OBJECT_DECLARE_SIMPLE_TYPE(HarborSdhciState, HARBOR_SDHCI)

/*
 * Registers, each in its own 8-byte slot: the fabric decodes byte-offset >>
 * 3, matching every other Harbor peripheral. This is NOT the SD Host
 * Controller Interface (SDHCI) register map, despite the "harbor,sdhci"
 * compatible string the device tree uses; see
 * harbor/packages/harbor/lib/src/peripherals/sdio.dart.
 */
#define HARBOR_SDHCI_R_CTRL        0x00
#define HARBOR_SDHCI_R_STATUS      0x08
#define HARBOR_SDHCI_R_CLK_DIV     0x10
#define HARBOR_SDHCI_R_CMD         0x18
#define HARBOR_SDHCI_R_CMD_ARG     0x20
#define HARBOR_SDHCI_R_RESP0       0x28
#define HARBOR_SDHCI_R_RESP1       0x30
#define HARBOR_SDHCI_R_RESP2       0x38
#define HARBOR_SDHCI_R_RESP3       0x40
#define HARBOR_SDHCI_R_DATA        0x48
#define HARBOR_SDHCI_R_BLK_SIZE    0x50
#define HARBOR_SDHCI_R_BLK_COUNT   0x58
#define HARBOR_SDHCI_R_INT_STATUS  0x60
#define HARBOR_SDHCI_R_INT_ENABLE  0x68
#define HARBOR_SDHCI_R_ADMA_ADDR   0x70

struct HarborSdhciState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;
    SDBus sdbus;
    qemu_irq irq;
    /* Interrupts are raised from a bottom half, never inline: see the
     * comment on harbor_sdhci_update_irq(). */
    QEMUBH *irq_bh;

    uint32_t ctrl;
    uint32_t clk_div;
    uint32_t cmd;
    uint32_t cmd_arg;
    uint32_t resp[4];
    uint32_t data;
    uint32_t blk_size;
    uint32_t blk_count;
    uint32_t int_status;
    uint32_t int_enable;
    uint32_t adma_addr;

    /* PIO data-phase state (a command with a data phase but no ADMA). */
    bool data_active;
    bool data_dir_read;
    uint32_t data_remain;
};

#endif /* HW_SD_HARBOR_SDHCI_H */
