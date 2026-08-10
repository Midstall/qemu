/*
 * QTest for the Harbor SPI master
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define SPI_BASE        0x10001000
#define R_CTRL          (SPI_BASE + 0x00)
#define R_STATUS        (SPI_BASE + 0x08)
#define R_DATA          (SPI_BASE + 0x10)
#define R_DIVIDER       (SPI_BASE + 0x18)
#define R_CS            (SPI_BASE + 0x20)
#define R_DMA_ADDR      (SPI_BASE + 0x28)
#define R_DMA_LEN       (SPI_BASE + 0x30)
#define R_DMA_CTRL      (SPI_BASE + 0x38)

#define CTRL_ENABLE     (1 << 0)
#define CTRL_LOOPBACK   (1 << 3)

/*
 * Status register layout, matched against the driver's ST_* constants in
 * harbor_spi.zig: busy(0), tx_empty(1), rx_ready(2), dma_busy(3),
 * dma_done(4). There is no overrun bit.
 */
#define STATUS_BUSY     (1 << 0)
#define STATUS_TX_EMPTY (1 << 1)
#define STATUS_RX_READY (1 << 2)
#define STATUS_DMA_BUSY (1 << 3)
#define STATUS_DMA_DONE (1 << 4)

#define DMA_CTRL_START  (1 << 0)

/* A scratch address inside delta-v1's DRAM (0x80000000 + 256 MiB). */
#define DMA_TARGET      0x80100000

static void test_reset_values(void)
{
    QTestState *qts = qtest_init("-M river,soc=creek-v1");

    g_assert_cmphex(qtest_readl(qts, R_CTRL), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_DIVIDER), ==, 0);
    /* Nothing queued at reset, so TX is empty and RX is not ready. */
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_TX_EMPTY, ==,
                    STATUS_TX_EMPTY);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_RX_READY, ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_BUSY, ==, 0);

    qtest_quit(qts);
}

static void test_registers_are_64bit_slotted(void)
{
    QTestState *qts = qtest_init("-M river,soc=creek-v1");

    /*
     * Harbor puts each register in its own 64-bit slot, so a 32-bit access
     * lands in the low word. Writing CTRL must not disturb STATUS's slot.
     */
    qtest_writel(qts, R_CTRL, CTRL_ENABLE);
    g_assert_cmphex(qtest_readl(qts, R_CTRL), ==, CTRL_ENABLE);
    g_assert_cmphex(qtest_readl(qts, R_CTRL + 4), ==, 0);

    qtest_writel(qts, R_DIVIDER, 0x0F);
    g_assert_cmphex(qtest_readl(qts, R_DIVIDER), ==, 0x0F);
    g_assert_cmphex(qtest_readl(qts, R_CTRL), ==, CTRL_ENABLE);

    qtest_quit(qts);
}

static void test_loopback_transfer(void)
{
    QTestState *qts = qtest_init("-M river,soc=creek-v1");

    qtest_writel(qts, R_CTRL, CTRL_ENABLE | CTRL_LOOPBACK);
    qtest_writel(qts, R_DATA, 0xA5);

    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_RX_READY, ==,
                    STATUS_RX_READY);
    g_assert_cmphex(qtest_readl(qts, R_DATA), ==, 0xA5);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_RX_READY, ==, 0);

    qtest_quit(qts);
}

static void test_cs_register(void)
{
    QTestState *qts = qtest_init("-M river,soc=creek-v1");

    qtest_writel(qts, R_CS, 0x1);
    g_assert_cmphex(qtest_readl(qts, R_CS), ==, 0x1);

    qtest_quit(qts);
}

/*
 * STATUS_DMA_BUSY sits where the old (wrong) STATUS_OVERRUN used to. Guard
 * against that collision resurfacing: with no DMA activity yet, both DMA
 * bits must read clear.
 */
static void test_status_bits_no_overrun_collision(void)
{
    QTestState *qts = qtest_init("-M river,soc=delta-v1");

    g_assert_cmphex(qtest_readl(qts, R_STATUS) &
                    (STATUS_DMA_BUSY | STATUS_DMA_DONE), ==, 0);

    qtest_quit(qts);
}

/* Without the dma property, STATUS stays entirely read-only. */
static void test_status_write_only_with_dma(void)
{
    QTestState *qts = qtest_init("-M river,soc=creek-v1");
    uint32_t before = qtest_readl(qts, R_STATUS);

    qtest_writel(qts, R_STATUS, 0xFFFFFFFF);
    g_assert_cmphex(qtest_readl(qts, R_STATUS), ==, before);

    qtest_quit(qts);
}

/* With DMA, a STATUS write only clears DMA_DONE (write-1-to-clear). */
static void test_status_dma_done_write_one_to_clear(void)
{
    QTestState *qts = qtest_init("-M river,soc=delta-v1");

    qtest_writel(qts, R_CTRL, CTRL_ENABLE | CTRL_LOOPBACK);
    qtest_writeq(qts, R_DMA_ADDR, DMA_TARGET);
    qtest_writel(qts, R_DMA_LEN, 8);
    qtest_writel(qts, R_DMA_CTRL, DMA_CTRL_START);

    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_DONE, ==,
                    STATUS_DMA_DONE);

    qtest_writel(qts, R_STATUS, STATUS_DMA_DONE);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_DONE, ==, 0);

    qtest_quit(qts);
}

/*
 * The driver's busy handshake (harbor_spi.zig readDma): the first STATUS
 * read after DMA_CTRL=START must observe DMA_BUSY set, and it must still
 * read set on the very next read too (the driver's own confirmatory
 * re-check, see test_dma_busy_handshake_driver_order() below for why that
 * second read matters), before finally clearing.
 */
static void test_dma_busy_handshake(void)
{
    QTestState *qts = qtest_init("-M river,soc=delta-v1");

    qtest_writel(qts, R_CTRL, CTRL_ENABLE | CTRL_LOOPBACK);
    qtest_writeq(qts, R_DMA_ADDR, DMA_TARGET);
    qtest_writel(qts, R_DMA_LEN, 8);
    qtest_writel(qts, R_DMA_CTRL, DMA_CTRL_START);

    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_BUSY, ==,
                    STATUS_DMA_BUSY);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_BUSY, ==,
                    STATUS_DMA_BUSY);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_BUSY, ==, 0);

    qtest_quit(qts);
}

/*
 * The exact poll shape of harbor_spi.zig readDma() (lines 138-190), not the
 * simplified two-read version above. Each of the driver's two while loops
 * exits the instant its condition is met (QEMU's engine is synchronous, so
 * that is on the very first read), and is immediately followed by a second,
 * confirmatory read that decides "never started" / "never finished". A
 * successful transfer is therefore observed over exactly four STATUS reads
 * in this order: BUSY set, BUSY set, BUSY clear, BUSY clear. Getting this
 * wrong (e.g. clearing dma_busy on the first read instead of the second)
 * makes the driver's confirmatory read see BUSY already gone and fail the
 * transfer with "never started" even though the engine ran, which is
 * exactly the bug this test guards against.
 */
static void test_dma_busy_handshake_driver_order(void)
{
    QTestState *qts = qtest_init("-M river,soc=delta-v1");

    qtest_writel(qts, R_CTRL, CTRL_ENABLE | CTRL_LOOPBACK);
    qtest_writeq(qts, R_DMA_ADDR, DMA_TARGET);
    qtest_writel(qts, R_DMA_LEN, 8);
    qtest_writel(qts, R_DMA_CTRL, DMA_CTRL_START);

    /* Loop 1 condition: exits immediately, engine already started. */
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_BUSY, ==,
                    STATUS_DMA_BUSY);
    /* Confirmatory "never started?" check: must still see it busy. */
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_BUSY, ==,
                    STATUS_DMA_BUSY);
    /* Loop 2 condition: exits immediately, engine already finished. */
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_BUSY, ==, 0);
    /* Confirmatory "never finished?" check: must still see it clear. */
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_BUSY, ==, 0);

    /* Step 5: driver clears DMA_DONE. */
    qtest_writel(qts, R_STATUS, STATUS_DMA_DONE);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_DMA_DONE, ==, 0);

    qtest_quit(qts);
}

/*
 * A DMA read clocks 0xFF out for every byte (SD -> mem, loopback stands in
 * for a card here) and must land exactly that many bytes at DMA_ADDR.
 */
static void test_dma_read_lands_bytes(void)
{
    QTestState *qts = qtest_init("-M river,soc=delta-v1");
    uint8_t buf[16];
    uint32_t i;

    qtest_writel(qts, R_CTRL, CTRL_ENABLE | CTRL_LOOPBACK);
    qtest_writeq(qts, R_DMA_ADDR, DMA_TARGET);
    qtest_writel(qts, R_DMA_LEN, sizeof(buf));
    qtest_writel(qts, R_DMA_CTRL, DMA_CTRL_START);

    qtest_memread(qts, DMA_TARGET, buf, sizeof(buf));
    for (i = 0; i < sizeof(buf); i++) {
        g_assert_cmphex(buf[i], ==, 0xFF);
    }

    qtest_quit(qts);
}

/* creek-v1 has no DMA property: the registers stay inert. */
static void test_dma_inert_without_dma_property(void)
{
    QTestState *qts = qtest_init("-M river,soc=creek-v1");

    qtest_writeq(qts, R_DMA_ADDR, DMA_TARGET);
    qtest_writel(qts, R_DMA_LEN, 8);
    qtest_writel(qts, R_DMA_CTRL, DMA_CTRL_START);

    g_assert_cmphex(qtest_readq(qts, R_DMA_ADDR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_DMA_LEN), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) &
                    (STATUS_DMA_BUSY | STATUS_DMA_DONE), ==, 0);

    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/harbor-spi/reset", test_reset_values);
    qtest_add_func("/harbor-spi/slots", test_registers_are_64bit_slotted);
    qtest_add_func("/harbor-spi/loopback", test_loopback_transfer);
    qtest_add_func("/harbor-spi/cs", test_cs_register);
    qtest_add_func("/harbor-spi/status-no-overrun-collision",
                   test_status_bits_no_overrun_collision);
    qtest_add_func("/harbor-spi/status-write-only-with-dma",
                   test_status_write_only_with_dma);
    qtest_add_func("/harbor-spi/dma-done-write-one-to-clear",
                   test_status_dma_done_write_one_to_clear);
    qtest_add_func("/harbor-spi/dma-busy-handshake",
                   test_dma_busy_handshake);
    qtest_add_func("/harbor-spi/dma-busy-handshake-driver-order",
                   test_dma_busy_handshake_driver_order);
    qtest_add_func("/harbor-spi/dma-read-lands-bytes",
                   test_dma_read_lands_bytes);
    qtest_add_func("/harbor-spi/dma-inert-without-dma-property",
                   test_dma_inert_without_dma_property);

    return g_test_run();
}
