/*
 * Harbor SPI NOR flash controller with XIP
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_HARBOR_QSPI_H
#define HW_SSI_HARBOR_QSPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_HARBOR_QSPI "harbor.qspi"
OBJECT_DECLARE_SIMPLE_TYPE(HarborQspiState, HARBOR_QSPI)

struct HarborQspiState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion xip;
    SSIBus *spi;
    qemu_irq cs_line;

    /* Size of the attached part, and so of the XIP window. */
    uint64_t size;
    /* Read opcode. Harbor uses 0x6B, Quad Output Fast Read. */
    uint8_t read_cmd;
    /* Address bytes in the read command. Harbor uses 3. */
    uint8_t addr_bytes;
    /* Dummy cycles after the address, as bytes on the wire. */
    uint8_t dummy_bytes;

    /*
     * Read-ahead cache line. Mirrors HarborSpiFlashConfig.readAheadLine:
     * one SPI read command streams this many bytes into the buffer, and
     * later reads inside that range are served without new SPI traffic.
     */
    uint32_t cache_line_size;
    uint8_t *line_buf;
    hwaddr line_addr;
    /* Valid bytes in line_buf, clamped against size at the end of the part. */
    uint32_t line_len;
    bool line_valid;
};

#endif /* HW_SSI_HARBOR_QSPI_H */
