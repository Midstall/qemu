/*
 * QTest for the Harbor QSPI flash controller
 *
 * Copyright (c) 2026 Midstall Software
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define RIVER_FLASH_BASE   0x20000000
#define RIVER_FLASH_SIZE   0x1000000

/* Cache line size used by the cache-specific tests below, via -global. */
#define TEST_LINE_SIZE     64

/*
 * Build a flash image with a known 32-bit marker at a chosen offset,
 * everywhere else reading back as erased NOR flash.
 *
 * A freshly ftruncate()d file reads back as zero, not as erased NOR flash:
 * POSIX guarantees the bytes past the old EOF read as zero, not 0xFF. Fill
 * the image with the real erased-flash byte value first, so a location the
 * image never wrote reads the way real NOR flash would.
 */
static char *create_flash_image_at(uint64_t offset, uint32_t marker)
{
    char *path = g_strdup("/tmp/harbor-qspi-test-XXXXXX");
    g_autofree uint8_t *erased = g_malloc(RIVER_FLASH_SIZE);
    int fd = g_mkstemp(path);

    g_assert_cmpint(fd, >=, 0);
    memset(erased, 0xFF, RIVER_FLASH_SIZE);
    g_assert_cmpint(write(fd, erased, RIVER_FLASH_SIZE), ==, RIVER_FLASH_SIZE);
    g_assert_cmpint(lseek(fd, offset, SEEK_SET), ==, (off_t)offset);
    g_assert_cmpint(write(fd, &marker, sizeof(marker)), ==, sizeof(marker));
    close(fd);

    return path;
}

static char *create_flash_image(void)
{
    return create_flash_image_at(0x300000, 0xC0DE0001);
}

static void test_xip_read(void)
{
    g_autofree char *path = create_flash_image();
    QTestState *qts;

    qts = qtest_initf("-M river,soc=creek-v1 "
                      "-drive if=mtd,format=raw,file=%s", path);

    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + 0x300000), ==,
                    0xC0DE0001);

    qtest_quit(qts);
    unlink(path);
}

static void test_xip_read_is_not_ram(void)
{
    g_autofree char *path = create_flash_image();
    QTestState *qts;

    qts = qtest_initf("-M river,soc=creek-v1 "
                      "-drive if=mtd,format=raw,file=%s", path);

    /* A word the image never wrote must read back as erased flash. */
    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + 0x400000), ==,
                    0xFFFFFFFF);

    qtest_quit(qts);
    unlink(path);
}

/*
 * The very first XIP read after reset has no valid cache line: it must
 * fall back to a full SPI sequence and fill the line from it.
 */
static void test_xip_read_fresh_line(void)
{
    g_autofree char *path = create_flash_image_at(0x300000, 0xC0DE0002);
    QTestState *qts;

    qts = qtest_initf("-M river,soc=creek-v1 "
                      "-global driver=harbor.qspi,property="
                      "cache-line-size,value=%u "
                      "-drive if=mtd,format=raw,file=%s",
                      TEST_LINE_SIZE, path);

    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + 0x300000), ==,
                    0xC0DE0002);

    qtest_quit(qts);
    unlink(path);
}

/*
 * A second read inside the same line must still return the right bytes
 * from the cached line, not from a mis-tagged or stale buffer.
 */
static void test_xip_read_cached_line(void)
{
    g_autofree char *path = create_flash_image_at(0x300000, 0xC0DE0003);
    QTestState *qts;
    uint32_t second = 0xABBA1234;

    /* A second marker inside the same TEST_LINE_SIZE-byte line. */
    {
        int fd = open(path, O_WRONLY);

        g_assert_cmpint(fd, >=, 0);
        g_assert_cmpint(lseek(fd, 0x300000 + 32, SEEK_SET), ==,
                        0x300000 + 32);
        g_assert_cmpint(write(fd, &second, sizeof(second)), ==,
                        sizeof(second));
        close(fd);
    }

    qts = qtest_initf("-M river,soc=creek-v1 "
                      "-global driver=harbor.qspi,property="
                      "cache-line-size,value=%u "
                      "-drive if=mtd,format=raw,file=%s",
                      TEST_LINE_SIZE, path);

    /* First access fills the line. */
    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + 0x300000), ==,
                    0xC0DE0003);
    /* Second access, same line, different offset: served from the cache. */
    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + 0x300000 + 32), ==,
                    0xABBA1234);
    /* Re-reading the first word again must still be correct. */
    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + 0x300000), ==,
                    0xC0DE0003);

    qtest_quit(qts);
    unlink(path);
}

/*
 * A read whose bytes span two lines must assemble correctly: the byte
 * loop in harbor_qspi_xip_read() has to notice the tag changed partway
 * through and refill for the second half.
 */
static void test_xip_read_straddle(void)
{
    /*
     * TEST_LINE_SIZE is 64, so a line covering 0x300000 ends at
     * 0x30003F. Put the marker at 0x30003E so bytes 0-1 land in that
     * line and bytes 2-3 land in the next one.
     */
    uint64_t marker_off = 0x300000 + TEST_LINE_SIZE - 2;
    g_autofree char *path = create_flash_image_at(marker_off, 0xDEADBEEF);
    QTestState *qts;

    qts = qtest_initf("-M river,soc=creek-v1 "
                      "-global driver=harbor.qspi,property="
                      "cache-line-size,value=%u "
                      "-drive if=mtd,format=raw,file=%s",
                      TEST_LINE_SIZE, path);

    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + marker_off), ==,
                    0xDEADBEEF);

    qtest_quit(qts);
    unlink(path);
}

/*
 * A read of the very last bytes of the part must not run past size: the
 * line-fill clamp (line_base + len > s->size) has to hold even at the
 * exact edge, where the unclamped line would end precisely on the part
 * boundary.
 */
static void test_xip_read_last_bytes(void)
{
    uint64_t marker_off = RIVER_FLASH_SIZE - sizeof(uint32_t);
    g_autofree char *path = create_flash_image_at(marker_off, 0x600DF00D);
    QTestState *qts;

    qts = qtest_initf("-M river,soc=creek-v1 "
                      "-global driver=harbor.qspi,property="
                      "cache-line-size,value=%u "
                      "-drive if=mtd,format=raw,file=%s",
                      TEST_LINE_SIZE, path);

    g_assert_cmphex(qtest_readl(qts, RIVER_FLASH_BASE + marker_off), ==,
                    0x600DF00D);

    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/harbor-qspi/xip-read", test_xip_read);
    qtest_add_func("/harbor-qspi/xip-erased", test_xip_read_is_not_ram);
    qtest_add_func("/harbor-qspi/cache-fresh-line", test_xip_read_fresh_line);
    qtest_add_func("/harbor-qspi/cache-hit", test_xip_read_cached_line);
    qtest_add_func("/harbor-qspi/cache-straddle", test_xip_read_straddle);
    qtest_add_func("/harbor-qspi/cache-last-bytes", test_xip_read_last_bytes);

    return g_test_run();
}
