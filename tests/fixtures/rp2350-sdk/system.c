// The parts of an RP2350 that only show up when firmware leans on the boot
// ROM after it has been launched: the second core (the ROM's FIFO handshake),
// flash programming (the ROM's flash helpers, run from RAM with XIP off),
// and a watchdog reboot (which goes back through the ROM, scratch intact).
//
// No GPIO and no floating point: this proves the system blocks and nothing
// about the coprocessors.
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/bootrom.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/watchdog.h"

// The last sector of a 4 MiB flash.
#define TARGET_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
// Marks the second pass, after the watchdog reboot.
#define SECOND_PASS 0x5ec0d0e5u

static void core1_main(void) {
    // Prove which core this is, then square whatever core 0 sends.
    multicore_fifo_push_blocking(0xc0de0000u | sio_hw->cpuid);
    for (;;) {
        uint32_t v = multicore_fifo_pop_blocking();
        multicore_fifo_push_blocking(v * v);
    }
}

int main(void) {
    stdio_init_all();
    if (watchdog_hw->scratch[0] == SECOND_PASS) {
        printf("rebooted: watchdog=%d enable=%d scratch0=%08lx\n",
               watchdog_caused_reboot(), watchdog_enable_caused_reboot(),
               (unsigned long)watchdog_hw->scratch[0]);
        // The flash kept what the first pass programmed.
        const uint8_t *xip = (const uint8_t *)(XIP_BASE + TARGET_OFFSET);
        printf("flash after reboot: %02x %02x %02x %02x\n", xip[0], xip[1], xip[254], xip[255]);
        printf("done\n");
        for (;;) __asm volatile("wfi");
    }

    printf("core0: cpuid=%lu\n", (unsigned long)sio_hw->cpuid);
    multicore_launch_core1(core1_main);
    printf("core1 says %08lx\n", (unsigned long)multicore_fifo_pop_blocking());
    for (uint32_t v = 3; v <= 5; v++) {
        multicore_fifo_push_blocking(v);
        printf("%lu squared is %lu\n", (unsigned long)v,
               (unsigned long)multicore_fifo_pop_blocking());
    }

    // Flash: unique id and JEDEC id through the ROM's direct-mode helpers,
    // then erase a sector, program a page, and read it back through XIP.
    uint8_t id[8];
    flash_get_unique_id(id);
    printf("flash uid:");
    for (int i = 0; i < 8; i++) printf(" %02x", id[i]);
    printf("\n");
    uint8_t txbuf[4] = {0x9f}, rxbuf[4] = {0};
    flash_do_cmd(txbuf, rxbuf, 4);
    printf("jedec: %02x %02x %02x\n", rxbuf[1], rxbuf[2], rxbuf[3]);

    static uint8_t page[FLASH_PAGE_SIZE];
    for (int i = 0; i < FLASH_PAGE_SIZE; i++) page[i] = (uint8_t)(i ^ 0xa5);
    const uint8_t *xip = (const uint8_t *)(XIP_BASE + TARGET_OFFSET);
    // Core 1 is running from flash; park it while XIP is off.
    multicore_lockout_victim_init();
    uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(TARGET_OFFSET, FLASH_SECTOR_SIZE);
    restore_interrupts(irq);
    printf("erased: %02x %02x\n", xip[0], xip[255]);
    irq = save_and_disable_interrupts();
    flash_range_program(TARGET_OFFSET, page, FLASH_PAGE_SIZE);
    restore_interrupts(irq);
    printf("programmed: %s\n", memcmp(xip, page, FLASH_PAGE_SIZE) == 0 ? "match" : "MISMATCH");

    // And the ROM's own view of the chip.
    uint32_t info[5];
    int n = rom_get_sys_info(info, 5, 0x0001 /* SYS_INFO_CHIP_INFO */);
    printf("sys_info: n=%d flags=%08lx package=%08lx\n", n, (unsigned long)info[0],
           (unsigned long)info[1]);

    printf("rebooting\n");
    stdio_flush();
    watchdog_hw->scratch[0] = SECOND_PASS;
    watchdog_reboot(0, 0, 10);
    for (;;) __asm volatile("wfi");
}
