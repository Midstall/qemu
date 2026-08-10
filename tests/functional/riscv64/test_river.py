#!/usr/bin/env python3
#
# Functional test that boots Midstall's Weir firmware on the River machine
# and checks that it reaches the SD card probe.
#
# River has no published boot image, so this test does not fetch an Asset.
# Instead it uses the weir.img flash image that a Weir build emits, pointed
# to by the RIVER_WEIR_BUILD environment variable. The test skips cleanly
# when that variable is unset or the image is missing.
#
# SPDX-License-Identifier: GPL-2.0-or-later

import os

from qemu_test import QemuSystemTest, wait_for_console_pattern

# Weir's mkflash tool reads the river-fsbl and river-firmware offsets from
# the device tree the firmware was built against, so weir.img does not have
# one fixed layout: an FPGA target reserves slot 0 for the bitstream and puts
# the boot loader above it, while an ASIC target or a tree with no partition
# map starts it at zero. The machine's fsbl-offset property has to agree with
# whichever the image used, so derive it from the image rather than assume.
BLOCK = 4096

SD_SIZE = 32 * 1024 * 1024


class River(QemuSystemTest):

    def detect_fsbl_offset(self, image_path):
        """Return the offset of the first populated block in the image.

        mkflash zero-fills around the partitions, so the first block that is
        neither all zero nor all erased-flash is where the boot loader sits.
        """
        override = os.getenv('RIVER_FSBL_OFFSET')
        if override:
            return int(override, 0)

        with open(image_path, 'rb') as image:
            offset = 0
            while True:
                block = image.read(BLOCK)
                if not block:
                    self.fail(f'{image_path} holds no data')
                if block.strip(b'\x00') and block.strip(b'\xff'):
                    return offset
                offset += BLOCK

    def build_sd_image(self):
        sd_path = self.scratch_file('sd.img')

        with open(sd_path, 'wb') as sd:
            sd.truncate(SD_SIZE)

        return sd_path

    def test_river_weir_boot(self):
        weir_dir = os.getenv('RIVER_WEIR_BUILD')
        if not weir_dir:
            self.skipTest(
                'RIVER_WEIR_BUILD is not set; point it at a directory '
                'holding a locally built Weir tree (weir.img) to run '
                'this test')

        flash_path = os.path.join(weir_dir, 'weir.img')
        if not os.path.exists(flash_path):
            self.skipTest(f'{flash_path} does not exist; build Weir first')

        fsbl_offset = self.detect_fsbl_offset(flash_path)
        sd_path = self.build_sd_image()

        self.set_machine('river')
        self.vm.set_console()
        self.vm.add_args('-machine',
                         f'river,soc=delta-v1,fsbl-offset={fsbl_offset}')
        self.vm.add_args('-drive',
                         f'file={flash_path},if=mtd,format=raw,readonly=on')
        self.vm.add_args('-drive',
                         f'file={sd_path},if=sd,format=raw')
        self.vm.launch()

        # Reaching the SD probe proves the flash XIP window, DRAM, the
        # first-stage boot loader's copy into DRAM and the SDIO path all
        # worked. Delta V1 carries a native SD/SDIO/eMMC host, not a SPI
        # master; only Creek V1 uses SD-in-SPI mode.
        wait_for_console_pattern(self, '[weir] sd: probe done')


if __name__ == '__main__':
    QemuSystemTest.main()
