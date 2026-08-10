/*
 * Midstall River SoC platform
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RISCV_RIVER_H
#define HW_RISCV_RIVER_H

#include "hw/core/boards.h"
#include "hw/riscv/riscv_hart.h"
#include "hw/sd/harbor_sdhci.h"
#include "hw/ssi/harbor_qspi.h"
#include "hw/ssi/harbor_spi.h"
#include "qom/object.h"

#define TYPE_RIVER_MACHINE MACHINE_TYPE_NAME("river")
OBJECT_DECLARE_SIMPLE_TYPE(RiverMachineState, RIVER_MACHINE)

typedef enum RiverSocKind {
    RIVER_SOC_CREEK_V1,
    RIVER_SOC_DELTA_V1,
} RiverSocKind;

/*
 * The storage host at RIVER_DEV_SPI's address is fixed by the SoC, not a
 * board option: Creek V1 carries the Harbor SPI master (with an SD card in
 * SPI mode) and nothing else, Delta V1 carries a native Harbor SD/SDIO/eMMC
 * host and nothing else. Creek's SPI has no DMA; see river_create_spi() and
 * river_create_sdio().
 */

enum {
    RIVER_DEV_CLINT,
    RIVER_DEV_PLIC,
    RIVER_DEV_SRAM,
    RIVER_DEV_UART,
    RIVER_DEV_SPI,
    RIVER_DEV_FLASH,
    RIVER_DEV_DRAM,
    RIVER_DEV_COUNT,
};

struct RiverMachineState {
    /*< private >*/
    MachineState parent_obj;

    /*< public >*/
    RISCVHartArrayState cpus;
    DeviceState *plic;
    MemoryRegion sram;
    HarborQspiState qspi;
    HarborSpiState spi;
    HarborSdhciState sdio;

    RiverSocKind soc;
    uint64_t fsbl_offset;

    int fdt_size;
};

/* The Arty S7-50 system clock, the rate Creek and Delta are built at. */
#define RIVER_CLOCK_FREQ        33333333

/* The DDR3 controller clock, a separate and much faster rate. */
#define RIVER_DDR_CLOCK_FREQ    333333333

/*
 * Harbor computes riscv,ndev as mmioDevices.length + 1, and QEMU's own PLIC
 * device tree writer follows the same convention: it emits riscv,ndev as
 * RIVER_PLIC_NUM_SOURCES - 1 (see create_fdt_plic() in hw/riscv/virt.c and
 * hw/riscv/sifive_u.c). Task 0 confirmed riscv,ndev is 5 in delta_v1.dts, so
 * RIVER_PLIC_NUM_SOURCES must be 6 for the eventual device tree to match.
 */
#define RIVER_PLIC_NUM_SOURCES  6
#define RIVER_PLIC_NUM_PRIORITIES 7
#define RIVER_PLIC_PRIORITY_BASE  0x04
#define RIVER_PLIC_PENDING_BASE   0x1000
#define RIVER_PLIC_ENABLE_BASE    0x2000
#define RIVER_PLIC_ENABLE_STRIDE  0x80
#define RIVER_PLIC_CONTEXT_BASE   0x200000
#define RIVER_PLIC_CONTEXT_STRIDE 0x1000

/* PLIC interrupt lines, taken from the real device tree. */
#define RIVER_UART_IRQ          1
#define RIVER_SPI_IRQ           2

/*
 * The 16550's baudbase for divisor 1. Not derived from RIVER_CLOCK_FREQ:
 * this is the same value used by hw/riscv/virt.c, hw/riscv/k230.c and
 * hw/ppc/e500.c (PPC_SERIAL_MM_BAUDBASE), a QEMU-wide idiom rather than a
 * property of River's own clock tree.
 */
#define RIVER_UART_BAUDBASE      399193

/* The default fsbl-offset: the xc7s50 bitstream slot, 3 MiB. */
#define RIVER_DEFAULT_FSBL_OFFSET 0x300000

/* genip.dart flashLayout(): the FSBL partition is always 1 MiB. */
#define RIVER_FSBL_SIZE           0x100000

#endif /* HW_RISCV_RIVER_H */
