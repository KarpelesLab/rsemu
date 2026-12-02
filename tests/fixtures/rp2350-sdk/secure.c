// tests/rp2350_secure_boot.rs: what the boot ROM says about the image it
// just launched. Built several times — hashed, signed, with a partition
// table, at two versions — and the test decides from this output whether the
// ROM took the path it should have.
//
// SPDX-License-Identifier: MIT

#include <stdio.h>

#include "pico/stdlib.h"

#include "boot/bootrom_constants.h"
#include "hardware/structs/otp.h"
#include "pico/bootrom.h"

#ifndef FIXTURE_VERSION
#define FIXTURE_VERSION 0
#endif

static uint32_t words[32];

int main(void) {
    stdio_init_all();
    printf("secure: version=%d critical=%08lx\n", FIXTURE_VERSION,
           (unsigned long)otp_hw->critical);

    // word 0 echoes the flags; then the boot_info_t: {diagnostic partition,
    // boot type, chosen partition, tbyb/update flags}, the boot diagnostic,
    // and the two reboot parameters.
    int rc = rom_get_sys_info(words, 8, SYS_INFO_BOOT_INFO);
    printf("boot_info: rc=%d flags=%08lx info=%08lx diagnostic=%08lx p0=%08lx p1=%08lx\n", rc,
           (unsigned long)words[0], (unsigned long)words[1], (unsigned long)words[2],
           (unsigned long)words[3], (unsigned long)words[4]);

    rc = rom_get_sys_info(words, 8, SYS_INFO_CRITICAL | SYS_INFO_CPU_INFO);
    printf("sys_info: rc=%d flags=%08lx critical=%08lx cpu=%08lx\n", rc, (unsigned long)words[0],
           (unsigned long)words[1], (unsigned long)words[2]);

    // {flags, partition count | has-partition-table << 8, unpartitioned
    // space location and flags}, then location and flags for each partition.
    rc = rom_get_partition_table_info(words, 32,
                                      PT_INFO_PT_INFO | PT_INFO_PARTITION_LOCATION_AND_FLAGS);
    printf("pt_info: rc=%d", rc);
    for (int i = 0; i < rc && i < 32; i++) printf(" %08lx", (unsigned long)words[i]);
    printf("\n");

    puts("done");
    while (1) tight_loop_contents();
}
