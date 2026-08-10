/*
 * Midstall River SoC platform
 *
 * Creek V1 and Delta V1, RISC-V SoCs built with the Harbor framework.
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "target/riscv/cpu.h"
#include "target/riscv/cpu_bits.h"
#include "hw/block/flash.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/char/serial-mm.h"
#include "hw/intc/riscv_aclint.h"
#include "hw/intc/sifive_plic.h"
#include "hw/riscv/boot.h"
#include "hw/riscv/machines-qom.h"
#include "hw/riscv/river.h"
#include "hw/sd/sd.h"
#include "hw/ssi/harbor_qspi.h"
#include "hw/ssi/harbor_spi.h"
#include "hw/ssi/ssi.h"
#include "system/address-spaces.h"
#include "system/blockdev.h"
#include "system/device_tree.h"
#include "system/system.h"

static const MemMapEntry river_creek_v1_memmap[] = {
    [RIVER_DEV_CLINT] = { 0x02000000,    0x10000 },
    [RIVER_DEV_PLIC]  = { 0x04000000,  0x4000000 },
    [RIVER_DEV_SRAM]  = { 0x08000000,    0x10000 },
    [RIVER_DEV_UART]  = { 0x10000000,     0x1000 },
    [RIVER_DEV_SPI]   = { 0x10001000,     0x1000 },
    [RIVER_DEV_FLASH] = { 0x20000000,  0x1000000 },
    [RIVER_DEV_DRAM]  = { 0x80000000, 0x10000000 },
};

/*
 * Delta shares Creek's map. devices.nix overrides the Creek base 128M to 256M
 * on the Arty S7-50, so both SoCs get 256M. The tables stay separate because
 * only the map is shared today, not the intent.
 */
static const MemMapEntry river_delta_v1_memmap[] = {
    [RIVER_DEV_CLINT] = { 0x02000000,    0x10000 },
    [RIVER_DEV_PLIC]  = { 0x04000000,  0x4000000 },
    [RIVER_DEV_SRAM]  = { 0x08000000,    0x10000 },
    [RIVER_DEV_UART]  = { 0x10000000,     0x1000 },
    [RIVER_DEV_SPI]   = { 0x10001000,     0x1000 },
    [RIVER_DEV_FLASH] = { 0x20000000,  0x1000000 },
    [RIVER_DEV_DRAM]  = { 0x80000000, 0x10000000 },
};

static const MemMapEntry *river_memmap(RiverMachineState *s)
{
    return s->soc == RIVER_SOC_DELTA_V1 ? river_delta_v1_memmap
                                        : river_creek_v1_memmap;
}

/*
 * Creek carries the rc1-s core (RV64IMAC_Zicsr_Zifencei, no FPU) and Delta
 * carries rc1-f (RV64GC_Zicsr_Zifencei, with FPU). Each is modelled as its
 * own CPU type in target/riscv/cpu.c so that only the extensions the real
 * cores implement are visible to firmware; see river_get_default_cpu_type().
 */

static const char *river_get_default_cpu_type(const MachineState *ms)
{
    const RiverMachineState *s = RIVER_MACHINE(ms);

    return s->soc == RIVER_SOC_DELTA_V1 ? TYPE_RISCV_CPU_MIDSTALL_DELTA_V1
                                        : TYPE_RISCV_CPU_MIDSTALL_CREEK_V1;
}

/*
 * The flash partition map, as a device tree `fixed-partitions` node (the
 * standard Linux MTD binding). An FPGA target reserves slot 0 for the
 * config bitstream, so fsbl-offset is not zero and river-fsbl starts after
 * it; an ASIC has no bitstream and passes fsbl-offset=0.
 */
static void river_create_flash_partitions(RiverMachineState *s,
                                          const MemMapEntry *memmap,
                                          const char *flash_node)
{
    void *fdt = MACHINE(s)->fdt;
    hwaddr firmware_offset = s->fsbl_offset + RIVER_FSBL_SIZE;
    char *parts = g_strdup_printf("%s/partitions", flash_node);
    char *node;

    qemu_fdt_add_subnode(fdt, parts);
    qemu_fdt_setprop_string(fdt, parts, "compatible", "fixed-partitions");
    qemu_fdt_setprop_cell(fdt, parts, "#address-cells", 1);
    qemu_fdt_setprop_cell(fdt, parts, "#size-cells", 1);

    if (s->fsbl_offset > 0) {
        node = g_strdup_printf("%s/partition@0", parts);
        qemu_fdt_add_subnode(fdt, node);
        qemu_fdt_setprop_string(fdt, node, "label", "fpga-bitstream");
        qemu_fdt_setprop_cells(fdt, node, "reg", 0, s->fsbl_offset);
        g_free(node);
    }

    node = g_strdup_printf("%s/partition@%" HWADDR_PRIx, parts,
                           s->fsbl_offset);
    qemu_fdt_add_subnode(fdt, node);
    qemu_fdt_setprop_string(fdt, node, "label", "river-fsbl");
    qemu_fdt_setprop_cells(fdt, node, "reg", s->fsbl_offset,
                           RIVER_FSBL_SIZE);
    g_free(node);

    node = g_strdup_printf("%s/partition@%" HWADDR_PRIx, parts,
                           firmware_offset);
    qemu_fdt_add_subnode(fdt, node);
    qemu_fdt_setprop_string(fdt, node, "label", "river-firmware");
    qemu_fdt_setprop_cells(fdt, node, "reg", firmware_offset,
                           memmap[RIVER_DEV_FLASH].size - firmware_offset);
    g_free(node);

    g_free(parts);
}

static void river_create_fdt(RiverMachineState *s, const MemMapEntry *memmap)
{
    MachineState *ms = MACHINE(s);
    uint32_t plic_phandle, intc_phandle, phandle = 1;
    bool delta = s->soc == RIVER_SOC_DELTA_V1;
    char *name;
    void *fdt;

    fdt = ms->fdt = create_device_tree(&s->fdt_size);
    if (!fdt) {
        error_report("create_device_tree() failed");
        exit(1);
    }

    /*
     * Harbor emits a 1/1 cell tree, and every River address fits in 32 bits,
     * so match it. Software written against the Harbor tree then reads the
     * QEMU tree unchanged.
     */
    qemu_fdt_setprop_string(fdt, "/", "model",
                            delta ? "delta_v1" : "creek_v1");
    qemu_fdt_setprop_string(fdt, "/", "compatible",
                            delta ? "midstall,delta-v1" : "midstall,creek-v1");
    qemu_fdt_setprop_cell(fdt, "/", "#address-cells", 1);
    qemu_fdt_setprop_cell(fdt, "/", "#size-cells", 1);

    /* CPU. Harbor puts both clock rates on the cpu node, not on the CLINT. */
    qemu_fdt_add_subnode(fdt, "/cpus");
    qemu_fdt_setprop_cell(fdt, "/cpus", "#address-cells", 1);
    qemu_fdt_setprop_cell(fdt, "/cpus", "#size-cells", 0);

    qemu_fdt_add_subnode(fdt, "/cpus/cpu@0");
    qemu_fdt_setprop_string(fdt, "/cpus/cpu@0", "device_type", "cpu");
    qemu_fdt_setprop_string(fdt, "/cpus/cpu@0", "compatible", "riscv");
    qemu_fdt_setprop_cell(fdt, "/cpus/cpu@0", "reg", 0);
    /*
     * Uppercase, and no riscv,isa-base / riscv,isa-extensions, on purpose:
     * this string is copied verbatim from Harbor's generated tree
     * (/home/ross/Midstall/river/bits/gen/dmaspi-3333/delta_v1.dts). Do not
     * "fix" it to satisfy the DT schema's lowercase preference.
     */
    qemu_fdt_setprop_string(fdt, "/cpus/cpu@0", "riscv,isa",
                            delta ? "RV64IMAFDCSU" : "RV64IMACSU");
    qemu_fdt_setprop_string(fdt, "/cpus/cpu@0", "mmu-type", "riscv,sv39");
    qemu_fdt_setprop_cell(fdt, "/cpus/cpu@0", "clock-frequency",
                          RIVER_CLOCK_FREQ);
    qemu_fdt_setprop_cell(fdt, "/cpus/cpu@0", "timebase-frequency",
                          RIVER_CLOCK_FREQ);
    qemu_fdt_setprop_string(fdt, "/cpus/cpu@0", "status", "okay");

    /*
     * Harbor's tree has no interrupt phandles at all. QEMU adds them because
     * a real guest OS needs them; the addresses and compatibles still match.
     */
    intc_phandle = phandle++;
    qemu_fdt_add_subnode(fdt, "/cpus/cpu@0/interrupt-controller");
    qemu_fdt_setprop_cell(fdt, "/cpus/cpu@0/interrupt-controller",
                          "#interrupt-cells", 1);
    qemu_fdt_setprop(fdt, "/cpus/cpu@0/interrupt-controller",
                     "interrupt-controller", NULL, 0);
    qemu_fdt_setprop_string(fdt, "/cpus/cpu@0/interrupt-controller",
                            "compatible", "riscv,cpu-intc");
    qemu_fdt_setprop_cell(fdt, "/cpus/cpu@0/interrupt-controller", "phandle",
                          intc_phandle);

    /* The plain memory node. The DDR controller is a separate node below. */
    name = g_strdup_printf("/memory@%" HWADDR_PRIx,
                           memmap[RIVER_DEV_DRAM].base);
    qemu_fdt_add_subnode(fdt, name);
    qemu_fdt_setprop_string(fdt, name, "device_type", "memory");
    qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_DRAM].base,
                           memmap[RIVER_DEV_DRAM].size);
    g_free(name);

    qemu_fdt_add_subnode(fdt, "/soc");
    qemu_fdt_setprop_string(fdt, "/soc", "compatible", "simple-bus");
    qemu_fdt_setprop_cell(fdt, "/soc", "#address-cells", 1);
    qemu_fdt_setprop_cell(fdt, "/soc", "#size-cells", 1);
    qemu_fdt_setprop(fdt, "/soc", "ranges", NULL, 0);

    /* On-chip SRAM: the FSBL's stack, .data and .bss before DRAM is trusted */
    name = g_strdup_printf("/soc/sram@%" HWADDR_PRIx,
                           memmap[RIVER_DEV_SRAM].base);
    qemu_fdt_add_subnode(fdt, name);
    {
        static const char * const compat[2] = { "harbor,sram", "mmio-sram" };
        qemu_fdt_setprop_string_array(fdt, name, "compatible",
                                      (char **)&compat, ARRAY_SIZE(compat));
    }
    qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_SRAM].base,
                           memmap[RIVER_DEV_SRAM].size);
    qemu_fdt_setprop_cell(fdt, name, "data-width", 64);
    g_free(name);

    /* The DDR controller. Its reg IS the DRAM window; it needs no model. */
    name = g_strdup_printf("/soc/sdram-controller@%" HWADDR_PRIx,
                           memmap[RIVER_DEV_DRAM].base);
    qemu_fdt_add_subnode(fdt, name);
    {
        static const char * const compat[2] = {
            "harbor,sdram-controller", "harbor,ddr3-sdram"
        };
        qemu_fdt_setprop_string_array(fdt, name, "compatible",
                                      (char **)&compat, ARRAY_SIZE(compat));
    }
    qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_DRAM].base,
                           memmap[RIVER_DEV_DRAM].size);
    qemu_fdt_setprop_string(fdt, name, "sdram-type", "ddr3l");
    qemu_fdt_setprop_cell(fdt, name, "data-width", 16);
    qemu_fdt_setprop_cell(fdt, name, "clock-frequency",
                          RIVER_DDR_CLOCK_FREQ);
    g_free(name);

    /* CLINT. Harbor emits no clock-frequency here; the rate is on the CPU. */
    name = g_strdup_printf("/soc/clint0@%" HWADDR_PRIx,
                           memmap[RIVER_DEV_CLINT].base);
    qemu_fdt_add_subnode(fdt, name);
    qemu_fdt_setprop_string(fdt, name, "compatible", "riscv,clint0");
    qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_CLINT].base,
                           memmap[RIVER_DEV_CLINT].size);
    qemu_fdt_setprop_string(fdt, name, "reg-names", "control");
    qemu_fdt_setprop_cells(fdt, name, "interrupts-extended",
                           intc_phandle, IRQ_M_SOFT,
                           intc_phandle, IRQ_M_TIMER);
    g_free(name);

    /* PLIC */
    plic_phandle = phandle++;
    name = g_strdup_printf("/soc/plic-1-0-0@%" HWADDR_PRIx,
                           memmap[RIVER_DEV_PLIC].base);
    qemu_fdt_add_subnode(fdt, name);
    qemu_fdt_setprop_string(fdt, name, "compatible", "sifive,plic-1.0.0");
    qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_PLIC].base,
                           memmap[RIVER_DEV_PLIC].size);
    qemu_fdt_setprop(fdt, name, "interrupt-controller", NULL, 0);
    qemu_fdt_setprop_cell(fdt, name, "#interrupt-cells", 1);
    qemu_fdt_setprop_cell(fdt, name, "#address-cells", 0);
    qemu_fdt_setprop_cells(fdt, name, "interrupts-extended",
                           intc_phandle, IRQ_M_EXT,
                           intc_phandle, IRQ_S_EXT);
    qemu_fdt_setprop_cell(fdt, name, "riscv,ndev",
                          RIVER_PLIC_NUM_SOURCES - 1);
    qemu_fdt_setprop_cell(fdt, name, "phandle", plic_phandle);
    g_free(name);

    /* UART */
    name = g_strdup_printf("/soc/ns16550a@%" HWADDR_PRIx,
                           memmap[RIVER_DEV_UART].base);
    qemu_fdt_add_subnode(fdt, name);
    qemu_fdt_setprop_string(fdt, name, "compatible", "ns16550a");
    qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_UART].base,
                           memmap[RIVER_DEV_UART].size);
    qemu_fdt_setprop_cell(fdt, name, "reg-shift", 0);
    qemu_fdt_setprop_cell(fdt, name, "reg-io-width", 1);
    qemu_fdt_setprop_cell(fdt, name, "clock-frequency", RIVER_CLOCK_FREQ);
    qemu_fdt_setprop_cell(fdt, name, "interrupt-parent", plic_phandle);
    qemu_fdt_setprop_cell(fdt, name, "interrupts", RIVER_UART_IRQ);

    qemu_fdt_add_subnode(fdt, "/chosen");
    qemu_fdt_setprop_string(fdt, "/chosen", "stdout-path", name);
    g_free(name);

    /* SPI NOR flash: the XIP window and its partition map */
    name = g_strdup_printf("/soc/spi-nor@%" HWADDR_PRIx,
                           memmap[RIVER_DEV_FLASH].base);
    qemu_fdt_add_subnode(fdt, name);
    qemu_fdt_setprop_string(fdt, name, "compatible", "jedec,spi-nor");
    qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_FLASH].base,
                           memmap[RIVER_DEV_FLASH].size);
    qemu_fdt_setprop_cell(fdt, name, "spi-max-frequency", 50000000);
    qemu_fdt_setprop_cell(fdt, name, "spi-tx-bus-width", 4);
    river_create_flash_partitions(s, memmap, name);
    g_free(name);

    if (delta) {
        /*
         * Delta V1 carries a native Harbor SD/SDIO/eMMC host at
         * RIVER_DEV_SPI's address, never a SPI master. Matches
         * dmasdio-3333/delta_v1.dts's sdhci@10001000 node exactly (node
         * name, properties, interrupt number).
         */
        name = g_strdup_printf("/soc/sdhci@%" HWADDR_PRIx,
                               memmap[RIVER_DEV_SPI].base);
        qemu_fdt_add_subnode(fdt, name);
        qemu_fdt_setprop_string(fdt, name, "compatible", "harbor,sdhci");
        qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_SPI].base,
                               memmap[RIVER_DEV_SPI].size);
        qemu_fdt_setprop_cell(fdt, name, "interrupt-parent", plic_phandle);
        qemu_fdt_setprop_cell(fdt, name, "interrupts", RIVER_SPI_IRQ);
        qemu_fdt_setprop_cell(fdt, name, "bus-width", 4);
        qemu_fdt_setprop_cell(fdt, name, "max-frequency", 50000000);
        /*
         * The controller's input clock, which the driver divides down to get
         * the SD clock. max-frequency above is the ceiling on the SD bus and
         * is not a substitute: without this the host cannot derive its clock
         * and refuses to probe.
         */
        qemu_fdt_setprop_cell(fdt, name, "clock-frequency", RIVER_CLOCK_FREQ);
        g_free(name);
    } else {
        /*
         * Creek V1 carries the Harbor SPI master, with an SD card in SPI
         * mode on chip select 0. Creek's SPI has no DMA, so no
         * "harbor,dma" property is ever emitted here.
         */
        name = g_strdup_printf("/soc/spi@%" HWADDR_PRIx,
                               memmap[RIVER_DEV_SPI].base);
        qemu_fdt_add_subnode(fdt, name);
        {
            static const char * const compat[2] = {
                "harbor,spi", "opencores,spi-oc"
            };
            qemu_fdt_setprop_string_array(fdt, name, "compatible",
                                          (char **)&compat, ARRAY_SIZE(compat));
        }
        qemu_fdt_setprop_cells(fdt, name, "reg", memmap[RIVER_DEV_SPI].base,
                               memmap[RIVER_DEV_SPI].size);
        qemu_fdt_setprop_cell(fdt, name, "num-cs", 1);
        qemu_fdt_setprop_cell(fdt, name, "#address-cells", 1);
        qemu_fdt_setprop_cell(fdt, name, "#size-cells", 0);
        qemu_fdt_setprop_cell(fdt, name, "interrupt-parent", plic_phandle);
        qemu_fdt_setprop_cell(fdt, name, "interrupts", RIVER_SPI_IRQ);
        /*
         * The controller's input clock. SCK is this rate over
         * 2 * (DIVIDER + 1), so a driver cannot pick a divider without it.
         */
        qemu_fdt_setprop_cell(fdt, name, "clock-frequency", RIVER_CLOCK_FREQ);
        g_free(name);

        name = g_strdup_printf("/soc/spi@%" HWADDR_PRIx "/mmc@0",
                               memmap[RIVER_DEV_SPI].base);
        qemu_fdt_add_subnode(fdt, name);
        qemu_fdt_setprop_string(fdt, name, "compatible", "mmc-spi-slot");
        qemu_fdt_setprop_cell(fdt, name, "reg", 0);
        qemu_fdt_setprop_cell(fdt, name, "spi-max-frequency", 12000000);
        qemu_fdt_setprop_cells(fdt, name, "voltage-ranges", 0xce4, 0xce4);
        g_free(name);
    }

    if (ms->kernel_cmdline && *ms->kernel_cmdline) {
        qemu_fdt_setprop_string(fdt, "/chosen", "bootargs",
                                ms->kernel_cmdline);
    }
}

/*
 * The QSPI flash controller: its bus port IS the XIP window at
 * RIVER_DEV_FLASH. A stock m25p80 (n25q128a13, 16MB) behind it stands in
 * for Harbor's HarborSpiFlashController; the -drive backing it uses IF_MTD,
 * the QEMU convention for SPI NOR, with an IF_PFLASH fallback so an
 * existing River command line keeps working.
 */
static void river_create_flash(RiverMachineState *s,
                               const MemMapEntry *memmap)
{
    DeviceState *flash_dev;
    DriveInfo *dinfo;
    qemu_irq flash_cs;

    object_initialize_child(OBJECT(s), "qspi", &s->qspi, TYPE_HARBOR_QSPI);
    object_property_set_uint(OBJECT(&s->qspi), "size",
                             memmap[RIVER_DEV_FLASH].size, &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->qspi), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->qspi), 0,
                    memmap[RIVER_DEV_FLASH].base);

    dinfo = drive_get(IF_MTD, 0, 0);
    if (!dinfo) {
        dinfo = drive_get(IF_PFLASH, 0, 0);
    }

    flash_dev = qdev_new("n25q128a13");
    if (dinfo) {
        qdev_prop_set_drive(flash_dev, "drive",
                            blk_by_legacy_dinfo(dinfo));
    }
    qdev_realize_and_unref(flash_dev, BUS(s->qspi.spi), &error_fatal);

    flash_cs = qdev_get_gpio_in_named(flash_dev, SSI_GPIO_CS, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->qspi), 0, flash_cs);
}

/*
 * Creek V1's SPI master, with a Pmod SD card in SPI mode on chip select 0.
 * Only Creek ever calls this: Creek's hardware has no SPI DMA, so "dma" is
 * always false here. harbor_spi.c keeps its DMA engine for a future SoC
 * that does carry it; see hw/ssi/harbor_spi.c.
 */
static void river_create_spi(RiverMachineState *s, const MemMapEntry *memmap)
{
    DeviceState *sd_dev, *card;
    DriveInfo *dinfo;
    qemu_irq sd_cs;

    object_initialize_child(OBJECT(s), "spi", &s->spi, TYPE_HARBOR_SPI);
    object_property_set_uint(OBJECT(&s->spi), "clock-frequency",
                             RIVER_CLOCK_FREQ, &error_abort);
    object_property_set_bool(OBJECT(&s->spi), "dma", false, &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->spi), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->spi), 0, memmap[RIVER_DEV_SPI].base);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->spi), 0,
                       qdev_get_gpio_in(DEVICE(s->plic), RIVER_SPI_IRQ));

    /* The Pmod SD on JA: an SD card in SPI mode on chip select 0. */
    sd_dev = ssi_create_peripheral(s->spi.spi, "ssi-sd");

    dinfo = drive_get(IF_SD, 0, 0);
    card = qdev_new(TYPE_SD_CARD_SPI);
    if (dinfo) {
        qdev_prop_set_drive_err(card, "drive",
                                blk_by_legacy_dinfo(dinfo), &error_fatal);
    }
    qdev_realize_and_unref(card, qdev_get_child_bus(sd_dev, "sd-bus"),
                           &error_fatal);

    sd_cs = qdev_get_gpio_in_named(sd_dev, SSI_GPIO_CS, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->spi), 1, sd_cs);
}

/*
 * Delta V1's storage host: a native Harbor SD/SDIO/eMMC host at
 * RIVER_DEV_SPI's address, with a plain sd-card on its bus backed by the
 * if=sd drive. Delta V1 has no SPI master at all; only Creek V1 wires up
 * river_create_spi().
 */
static void river_create_sdio(RiverMachineState *s, const MemMapEntry *memmap)
{
    DeviceState *card;
    DriveInfo *dinfo;

    object_initialize_child(OBJECT(s), "sdio", &s->sdio, TYPE_HARBOR_SDHCI);
    sysbus_realize(SYS_BUS_DEVICE(&s->sdio), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->sdio), 0, memmap[RIVER_DEV_SPI].base);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->sdio), 0,
                       qdev_get_gpio_in(DEVICE(s->plic), RIVER_SPI_IRQ));

    dinfo = drive_get(IF_SD, 0, 0);
    card = qdev_new(TYPE_SD_CARD);
    if (dinfo) {
        qdev_prop_set_drive_err(card, "drive",
                                blk_by_legacy_dinfo(dinfo), &error_fatal);
    }
    qdev_realize_and_unref(card,
                           qdev_get_child_bus(DEVICE(&s->sdio), "sd-bus"),
                           &error_fatal);
}

static void river_machine_init(MachineState *machine)
{
    RiverMachineState *s = RIVER_MACHINE(machine);
    const MemMapEntry *memmap = river_memmap(s);
    MemoryRegion *system_memory = get_system_memory();
    RISCVBootInfo boot_info;
    g_autofree char *plic_hart_config = NULL;

    if (machine->ram_size != memmap[RIVER_DEV_DRAM].size) {
        char *sz = size_to_str(memmap[RIVER_DEV_DRAM].size);
        error_report("this board requires %s of memory", sz);
        g_free(sz);
        exit(1);
    }

    if (strcmp(machine->cpu_type, river_get_default_cpu_type(machine)) != 0) {
        error_report("cpu type %s does not match soc %s",
                     machine->cpu_type,
                     s->soc == RIVER_SOC_DELTA_V1 ? "delta-v1" : "creek-v1");
        exit(1);
    }

    object_initialize_child(OBJECT(machine), "cpus", &s->cpus,
                            TYPE_RISCV_HART_ARRAY);
    object_property_set_str(OBJECT(&s->cpus), "cpu-type",
                            machine->cpu_type, &error_abort);
    object_property_set_int(OBJECT(&s->cpus), "num-harts", 1, &error_abort);

    /*
     * The hart resets into the flash XIP window at the river-fsbl partition.
     * On an FPGA target slot 0 holds the config bitstream, so the offset is
     * not zero; an ASIC has no bitstream and passes fsbl-offset=0. This must
     * be set before realize: riscv_hart.c copies resetvec into each hart at
     * realize time.
     */
    qdev_prop_set_uint64(DEVICE(&s->cpus), "resetvec",
                         memmap[RIVER_DEV_FLASH].base + s->fsbl_offset);

    sysbus_realize(SYS_BUS_DEVICE(&s->cpus), &error_fatal);

    /* DRAM */
    memory_region_add_subregion(system_memory, memmap[RIVER_DEV_DRAM].base,
                                machine->ram);

    /*
     * On-chip SRAM. The FSBL puts its stack, .data and .bss here so it can run
     * and print before the DRAM is known good.
     */
    memory_region_init_ram(&s->sram, NULL, "riscv.river.sram",
                           memmap[RIVER_DEV_SRAM].size, &error_fatal);
    memory_region_add_subregion(system_memory, memmap[RIVER_DEV_SRAM].base,
                                &s->sram);

    plic_hart_config = riscv_plic_hart_config_string(1);

    s->plic = sifive_plic_create(memmap[RIVER_DEV_PLIC].base,
                                 plic_hart_config, 1, 0,
                                 RIVER_PLIC_NUM_SOURCES,
                                 RIVER_PLIC_NUM_PRIORITIES,
                                 RIVER_PLIC_PRIORITY_BASE,
                                 RIVER_PLIC_PENDING_BASE,
                                 RIVER_PLIC_ENABLE_BASE,
                                 RIVER_PLIC_ENABLE_STRIDE,
                                 RIVER_PLIC_CONTEXT_BASE,
                                 RIVER_PLIC_CONTEXT_STRIDE,
                                 memmap[RIVER_DEV_PLIC].size);

    riscv_aclint_swi_create(memmap[RIVER_DEV_CLINT].base, 0, 1, false);
    riscv_aclint_mtimer_create(memmap[RIVER_DEV_CLINT].base +
                                   RISCV_ACLINT_SWI_SIZE,
                               RISCV_ACLINT_DEFAULT_MTIMER_SIZE, 0, 1,
                               RISCV_ACLINT_DEFAULT_MTIMECMP,
                               RISCV_ACLINT_DEFAULT_MTIME,
                               RIVER_CLOCK_FREQ, true);

    /*
     * Harbor's UART is a plain 16550 with reg-shift 0 and reg-io-width 1, so
     * the stock model matches it byte for byte.
     */
    serial_mm_init(system_memory, memmap[RIVER_DEV_UART].base, 0,
                   qdev_get_gpio_in(DEVICE(s->plic), RIVER_UART_IRQ),
                   RIVER_UART_BAUDBASE, serial_hd(0), DEVICE_LITTLE_ENDIAN);

    river_create_flash(s, memmap);

    if (s->soc == RIVER_SOC_DELTA_V1) {
        river_create_sdio(s, memmap);
    } else {
        river_create_spi(s, memmap);
    }

    river_create_fdt(s, memmap);

    riscv_boot_info_init(&boot_info, &s->cpus);
}

static const QEnumLookup RiverSocKind_lookup = {
    .array = (const char * const[]) {
        [RIVER_SOC_CREEK_V1] = "creek-v1",
        [RIVER_SOC_DELTA_V1] = "delta-v1",
    },
    .size = 2,
};

static int river_get_soc(Object *obj, Error **errp)
{
    RiverMachineState *s = RIVER_MACHINE(obj);

    return s->soc;
}

static void river_set_soc(Object *obj, int value, Error **errp)
{
    RiverMachineState *s = RIVER_MACHINE(obj);

    s->soc = value;
}

static void river_get_fsbl_offset(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    RiverMachineState *s = RIVER_MACHINE(obj);
    uint64_t value = s->fsbl_offset;

    visit_type_uint64(v, name, &value, errp);
}

static void river_set_fsbl_offset(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    RiverMachineState *s = RIVER_MACHINE(obj);
    uint64_t value;

    if (!visit_type_uint64(v, name, &value, errp)) {
        return;
    }
    s->fsbl_offset = value;
}

static void river_machine_instance_init(Object *obj)
{
    RiverMachineState *s = RIVER_MACHINE(obj);

    s->soc = RIVER_SOC_CREEK_V1;
    s->fsbl_offset = RIVER_DEFAULT_FSBL_OFFSET;
}

static void river_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const valid_cpu_types[] = {
        TYPE_RISCV_CPU_MIDSTALL_CREEK_V1,
        TYPE_RISCV_CPU_MIDSTALL_DELTA_V1,
        NULL
    };

    mc->desc = "Midstall River SoC (Creek V1, Delta V1)";
    mc->init = river_machine_init;
    mc->max_cpus = 1;
    /* Fallback only; see river_get_default_cpu_type() for the real pick. */
    mc->default_cpu_type = TYPE_RISCV_CPU_MIDSTALL_CREEK_V1;
    mc->get_default_cpu_type = river_get_default_cpu_type;
    mc->valid_cpu_types = valid_cpu_types;
    mc->default_ram_id = "riscv.river.dram";
    mc->default_ram_size = 0x10000000;

    object_class_property_add_enum(oc, "soc", "RiverSocKind",
                                   &RiverSocKind_lookup,
                                   river_get_soc, river_set_soc);
    object_class_property_set_description(oc, "soc",
        "Select the River SoC: creek-v1 or delta-v1");

    object_class_property_add(oc, "fsbl-offset", "uint64",
                              river_get_fsbl_offset, river_set_fsbl_offset,
                              NULL, NULL);
    object_class_property_set_description(oc, "fsbl-offset",
        "Byte offset of the river-fsbl partition in flash "
        "(0x300000 for the xc7s50 FPGA layout, 0 for an ASIC)");
}

static const TypeInfo river_machine_type_info = {
    .name = TYPE_RIVER_MACHINE,
    .parent = TYPE_MACHINE,
    .class_init = river_machine_class_init,
    .instance_init = river_machine_instance_init,
    .instance_size = sizeof(RiverMachineState),
    .interfaces = riscv64_machine_interfaces,
};

static void river_machine_register_types(void)
{
    type_register_static(&river_machine_type_info);
}

type_init(river_machine_register_types)
