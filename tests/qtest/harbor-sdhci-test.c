/*
 * QTest for the Harbor SD/SDIO/eMMC host controller
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define SDHCI_BASE      0x10001000
#define R_CTRL          (SDHCI_BASE + 0x00)
#define R_STATUS        (SDHCI_BASE + 0x08)
#define R_CLK_DIV       (SDHCI_BASE + 0x10)
#define R_CMD           (SDHCI_BASE + 0x18)
#define R_CMD_ARG       (SDHCI_BASE + 0x20)
#define R_RESP0         (SDHCI_BASE + 0x28)
#define R_RESP1         (SDHCI_BASE + 0x30)
#define R_RESP2         (SDHCI_BASE + 0x38)
#define R_RESP3         (SDHCI_BASE + 0x40)
#define R_DATA          (SDHCI_BASE + 0x48)
#define R_BLK_SIZE      (SDHCI_BASE + 0x50)
#define R_BLK_COUNT     (SDHCI_BASE + 0x58)
#define R_INT_STATUS    (SDHCI_BASE + 0x60)
#define R_INT_ENABLE    (SDHCI_BASE + 0x68)
#define R_ADMA_ADDR     (SDHCI_BASE + 0x70)

#define CTRL_ENABLE     (1 << 0)

#define STATUS_CARD_DETECT (1 << 0)

#define CMD_RESP_SHIFT  6
#define RESP_NONE       0
#define RESP_SHORT      1
#define RESP_LONG       2
#define F_DATA          (1 << 8)
#define F_READ          (1 << 9)
#define F_DMA           (1 << 10)

#define I_CMD_DONE      (1 << 0)
#define I_DATA_DONE     (1 << 1)
#define I_CMD_TIMEOUT   (1 << 4)
#define I_ALL           0x3f

#define GO_IDLE         0
#define ALL_SEND_CID    2
#define SEND_REL_ADDR   3
#define SELECT_CARD     7
#define SEND_IF_COND    8
#define READ_SINGLE     17
#define APP_CMD         55
#define SD_SEND_OP_COND 41

/* A scratch address inside delta-v1's DRAM (0x80000000 + 256 MiB). */
#define DMA_TARGET      0x80100000
#define DMA_DESC        0x80101000

/* Blocks seeded with a known pattern by drive_create(). */
#define SEEDED_BLOCKS   4

char *sd_path;

static void drive_create(void)
{
    GError *error = NULL;
    int fd, ret;
    unsigned blk;

    fd = g_file_open_tmp("harbor_sdhci_XXXXXX", &sd_path, &error);
    if (fd == -1) {
        g_error("unable to create sd scratch image: %s", error->message);
    }
    ret = ftruncate(fd, 64 * 1024 * 1024);
    g_assert_cmpint(ret, ==, 0);

    /*
     * Seed the first few blocks with a per-block pattern. A zero-filled image
     * cannot tell a working read apart from a model that returns zeros no
     * matter what, which is exactly the failure worth catching here.
     */
    for (blk = 0; blk < SEEDED_BLOCKS; blk++) {
        uint8_t pattern[512];
        int i;

        for (i = 0; i < 512; i++) {
            pattern[i] = (uint8_t)(blk * 7 + i);
        }
        ret = pwrite(fd, pattern, sizeof(pattern), blk * 512);
        g_assert_cmpint(ret, ==, 512);
    }
    close(fd);
}

static void drive_destroy(void)
{
    unlink(sd_path);
    g_free(sd_path);
}

static QTestState *sdio_start(void)
{
    return qtest_initf(
        "-M river,soc=delta-v1 "
        "-drive if=sd,format=raw,file=%s", sd_path);
}

static void test_reset_values(void)
{
    QTestState *qts = sdio_start();

    g_assert_cmphex(qtest_readl(qts, R_CTRL), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_CLK_DIV), ==, 124);
    g_assert_cmphex(qtest_readl(qts, R_BLK_SIZE), ==, 512);
    g_assert_cmphex(qtest_readl(qts, R_BLK_COUNT), ==, 1);
    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_INT_ENABLE), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_RESP0), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_RESP1), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_RESP2), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_RESP3), ==, 0);
    /* A card is attached on this machine, so card-detect reads set. */
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_CARD_DETECT, ==,
                    STATUS_CARD_DETECT);

    qtest_quit(qts);
}

static void test_registers_are_8byte_slotted(void)
{
    QTestState *qts = sdio_start();

    /*
     * Each register in its own 8-byte slot: writing CTRL must not disturb
     * the neighbouring CLK_DIV slot, and a 32-bit access lands in the low
     * word of its own slot.
     */
    qtest_writel(qts, R_CTRL, CTRL_ENABLE);
    g_assert_cmphex(qtest_readl(qts, R_CTRL), ==, CTRL_ENABLE);
    g_assert_cmphex(qtest_readl(qts, R_CTRL + 4), ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_CLK_DIV), ==, 124);

    qtest_writel(qts, R_CLK_DIV, 0x0F);
    g_assert_cmphex(qtest_readl(qts, R_CLK_DIV), ==, 0x0F);
    g_assert_cmphex(qtest_readl(qts, R_CTRL), ==, CTRL_ENABLE);

    qtest_quit(qts);
}

static void test_int_status_write_one_to_clear(void)
{
    QTestState *qts = sdio_start();

    /* CMD0 has no response: it only sets cmd-done. */
    qtest_writel(qts, R_CTRL, CTRL_ENABLE);
    qtest_writel(qts, R_CMD_ARG, 0);
    qtest_writel(qts, R_CMD, GO_IDLE | (RESP_NONE << CMD_RESP_SHIFT));

    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS) & I_CMD_DONE, ==,
                    I_CMD_DONE);

    /* Clearing an unrelated bit must not disturb cmd-done. */
    qtest_writel(qts, R_INT_STATUS, I_DATA_DONE);
    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS) & I_CMD_DONE, ==,
                    I_CMD_DONE);

    qtest_writel(qts, R_INT_STATUS, I_CMD_DONE);
    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS) & I_CMD_DONE, ==, 0);

    qtest_quit(qts);
}

/*
 * CMD8 (SEND_IF_COND) with the standard 0x1AA check pattern: a v2 card
 * echoes the pattern back in the low byte of its R7 response, so a round
 * trip through the command engine must land it in RESP0.
 */
static void test_cmd_round_trip_latches_response(void)
{
    QTestState *qts = sdio_start();

    qtest_writel(qts, R_CTRL, CTRL_ENABLE);
    qtest_writel(qts, R_CMD_ARG, 0x1aa);
    qtest_writel(qts, R_CMD, SEND_IF_COND | (RESP_SHORT << CMD_RESP_SHIFT));

    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS) & I_CMD_DONE, ==,
                    I_CMD_DONE);
    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS) & I_CMD_TIMEOUT, ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_RESP0) & 0xff, ==, 0xaa);
    g_assert_cmphex(qtest_readl(qts, R_RESP1), ==, 0);

    qtest_quit(qts);
}

/* A command that gets no response at all from an absent card times out. */
static void test_cmd_timeout_without_card(void)
{
    QTestState *qts = qtest_initf("-M river,soc=delta-v1");

    qtest_writel(qts, R_CTRL, CTRL_ENABLE);
    qtest_writel(qts, R_CMD_ARG, 0x1aa);
    qtest_writel(qts, R_CMD, SEND_IF_COND | (RESP_SHORT << CMD_RESP_SHIFT));

    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS) & I_CMD_TIMEOUT, ==,
                    I_CMD_TIMEOUT);
    g_assert_cmphex(qtest_readl(qts, R_INT_STATUS) & I_CMD_DONE, ==, 0);
    g_assert_cmphex(qtest_readl(qts, R_STATUS) & STATUS_CARD_DETECT, ==, 0);

    qtest_quit(qts);
}

/*
 * Run the identification sequence far enough to select the card, then read
 * one block over the ADMA descriptor engine and check the bytes land in
 * memory. This is the exact shape harbor_sdio.zig drives the controller in
 * (see readOneDma() / armDescriptorAt()).
 */
static uint32_t sdio_cmd(QTestState *qts, uint32_t index, uint32_t arg,
                         uint32_t resp_type, uint32_t flags)
{
    qtest_writel(qts, R_CMD_ARG, arg);
    qtest_writel(qts, R_CMD, index | (resp_type << CMD_RESP_SHIFT) | flags);
    return qtest_readl(qts, R_INT_STATUS);
}

static uint32_t sdio_identify(QTestState *qts)
{
    uint32_t status, ocr, rca;
    int tries;

    qtest_writel(qts, R_CTRL, CTRL_ENABLE);

    status = sdio_cmd(qts, GO_IDLE, 0, RESP_NONE, 0);
    g_assert_cmphex(status & I_CMD_DONE, ==, I_CMD_DONE);

    status = sdio_cmd(qts, SEND_IF_COND, 0x1aa, RESP_SHORT, 0);
    g_assert_cmphex(status & I_CMD_DONE, ==, I_CMD_DONE);

    ocr = 0;
    for (tries = 0; tries < 100; tries++) {
        sdio_cmd(qts, APP_CMD, 0, RESP_SHORT, 0);
        sdio_cmd(qts, SD_SEND_OP_COND, 0x40ff8000, RESP_SHORT, 0);
        ocr = qtest_readl(qts, R_RESP0);
        if (ocr & 0x80000000) {
            break;
        }
    }
    g_assert_cmphex(ocr & 0x80000000, ==, 0x80000000);

    status = sdio_cmd(qts, ALL_SEND_CID, 0, RESP_LONG, 0);
    g_assert_cmphex(status & I_CMD_DONE, ==, I_CMD_DONE);

    sdio_cmd(qts, SEND_REL_ADDR, 0, RESP_SHORT, 0);
    rca = qtest_readl(qts, R_RESP0) >> 16;

    status = sdio_cmd(qts, SELECT_CARD, rca << 16, RESP_SHORT, 0);
    g_assert_cmphex(status & I_CMD_DONE, ==, I_CMD_DONE);

    return rca;
}

/*
 * Read a block other than the first and check the payload matches THAT
 * block. A model that ignored the command argument, or always restarted the
 * card at offset zero, would still pass a block-0-only test.
 */
static void test_adma_reads_the_addressed_block(void)
{
    QTestState *qts = sdio_start();
    uint8_t desc[8];
    uint8_t buf[512];
    uint32_t status;
    unsigned blk;
    int i;

    sdio_identify(qts);

    for (blk = 1; blk < SEEDED_BLOCKS; blk++) {
        stl_le_p(&desc[0], DMA_TARGET);
        stl_le_p(&desc[4], 512 | (1U << 31));
        qtest_memwrite(qts, DMA_DESC, desc, sizeof(desc));

        memset(buf, 0xa5, sizeof(buf));
        qtest_memwrite(qts, DMA_TARGET, buf, sizeof(buf));

        qtest_writel(qts, R_BLK_SIZE, 512);
        qtest_writel(qts, R_BLK_COUNT, 1);
        qtest_writel(qts, R_ADMA_ADDR, DMA_DESC);
        status = sdio_cmd(qts, READ_SINGLE, blk * 512, RESP_SHORT,
                          F_DATA | F_READ | F_DMA);

        g_assert_cmphex(status & I_DATA_DONE, ==, I_DATA_DONE);

        qtest_memread(qts, DMA_TARGET, buf, sizeof(buf));
        for (i = 0; i < (int)sizeof(buf); i++) {
            g_assert_cmphex(buf[i], ==, (uint8_t)(blk * 7 + i));
        }
    }

    qtest_quit(qts);
}

static void test_adma_descriptor_transfer_lands_bytes(void)
{
    QTestState *qts = sdio_start();
    uint8_t desc[8];
    uint8_t buf[512];
    uint32_t status;
    int i;

    sdio_identify(qts);

    /* One descriptor: DMA_TARGET, 512 bytes, end flag set. */
    stl_le_p(&desc[0], DMA_TARGET);
    stl_le_p(&desc[4], 512 | (1U << 31));
    qtest_memwrite(qts, DMA_DESC, desc, sizeof(desc));

    /* Poison the target so a no-op transfer cannot pass by accident. */
    memset(buf, 0xa5, sizeof(buf));
    qtest_memwrite(qts, DMA_TARGET, buf, sizeof(buf));

    qtest_writel(qts, R_BLK_SIZE, 512);
    qtest_writel(qts, R_BLK_COUNT, 1);
    qtest_writel(qts, R_ADMA_ADDR, DMA_DESC);
    status = sdio_cmd(qts, READ_SINGLE, 0, RESP_SHORT,
                      F_DATA | F_READ | F_DMA);

    g_assert_cmphex(status & I_CMD_DONE, ==, I_CMD_DONE);
    g_assert_cmphex(status & I_DATA_DONE, ==, I_DATA_DONE);

    qtest_memread(qts, DMA_TARGET, buf, sizeof(buf));
    for (i = 0; i < (int)sizeof(buf); i++) {
        g_assert_cmphex(buf[i], ==, (uint8_t)i);
    }

    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    int ret;

    drive_create();

    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/harbor-sdhci/reset", test_reset_values);
    qtest_add_func("/harbor-sdhci/slots", test_registers_are_8byte_slotted);
    qtest_add_func("/harbor-sdhci/int-status-write-one-to-clear",
                   test_int_status_write_one_to_clear);
    qtest_add_func("/harbor-sdhci/cmd-round-trip",
                   test_cmd_round_trip_latches_response);
    qtest_add_func("/harbor-sdhci/cmd-timeout-without-card",
                   test_cmd_timeout_without_card);
    qtest_add_func("/harbor-sdhci/adma-descriptor-transfer",
                   test_adma_descriptor_transfer_lands_bytes);
    qtest_add_func("/harbor-sdhci/adma-addressed-block",
                   test_adma_reads_the_addressed_block);

    ret = g_test_run();

    drive_destroy();

    return ret;
}
