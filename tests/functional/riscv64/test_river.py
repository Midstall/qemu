#!/usr/bin/env python3
#
# Functional test that boots Midstall's Weir firmware on the River machine
# and checks that it reaches the SD card probe.
#
# River has no published boot image, so this test does not fetch an Asset.
# Instead it assembles a flash image from a Weir tree that the developer
# has already built, pointed to by the RIVER_WEIR_BUILD environment
# variable. The test skips cleanly when that variable is unset or the
# expected files are missing.
#
# SPDX-License-Identifier: GPL-2.0-or-later

import os

from qemu_test import QemuSystemTest, wait_for_console_pattern

# The flash layout matches the one described for the "river" machine: a
# 16MB image with the FSBL at 0x300000 and the packed firmware at 0x400000.
FLASH_SIZE = 16 * 1024 * 1024
FSBL_OFFSET = 0x300000
FIRMWARE_OFFSET = 0x400000

SD_SIZE = 32 * 1024 * 1024


class River(QemuSystemTest):

    def build_flash_image(self, weir_dir):
        flash_path = self.scratch_file('flash.img')

        with open(flash_path, 'wb') as flash:
            flash.truncate(FLASH_SIZE)

            with open(os.path.join(weir_dir, 'weir-fsbl.bin'), 'rb') as fsbl:
                flash.seek(FSBL_OFFSET)
                flash.write(fsbl.read())

            with open(os.path.join(weir_dir, 'weir-firmware-packed.bin'),
                      'rb') as firmware:
                flash.seek(FIRMWARE_OFFSET)
                flash.write(firmware.read())

        return flash_path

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
                'holding a locally built Weir tree (weir-fsbl.bin and '
                'weir-firmware-packed.bin) to run this test')

        fsbl_path = os.path.join(weir_dir, 'weir-fsbl.bin')
        firmware_path = os.path.join(weir_dir, 'weir-firmware-packed.bin')
        if not os.path.exists(fsbl_path) or not os.path.exists(firmware_path):
            self.skipTest(
                f'{weir_dir} does not have both weir-fsbl.bin and '
                'weir-firmware-packed.bin; build Weir first')

        flash_path = self.build_flash_image(weir_dir)
        sd_path = self.build_sd_image()

        self.set_machine('river')
        self.vm.set_console()
        self.vm.add_args('-machine', 'river,soc=delta-v1')
        self.vm.add_args('-drive',
                         f'file={flash_path},if=mtd,format=raw')
        self.vm.add_args('-drive',
                         f'file={sd_path},if=sd,format=raw')
        self.vm.launch()

        wait_for_console_pattern(self, '[weir] sd: probe done')


if __name__ == '__main__':
    QemuSystemTest.main()
