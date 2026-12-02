// tests/rp2350_bootsel.rs: firmware that sends itself to the boot ROM's USB
// bootloader, the way `picotool reboot -u` and every "double-tap" helper
// does — the ROM's `reboot` function with REBOOT_TYPE_BOOTSEL.
//
// The flags parameter (p0, datasheet §5.4.8.24) asks the ROM to leave the
// mass-storage interface out, so the bootloader the host then finds is the
// PICOBOOT interface alone: the test can tell a bootloader entered this way,
// with these arguments, from the one a blank flash falls into.
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "boot/picoboot_constants.h"

int main(void) {
    stdio_init_all();
    printf("rp2350: bootsel\n");
    sleep_ms(5);
    printf("rebooting\n");
    stdio_flush();
    int rc = rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_BOOTSEL | REBOOT2_FLAG_NO_RETURN_ON_SUCCESS,
                        10, BOOTSEL_FLAG_DISABLE_MSD_INTERFACE, 0);
    // Not reached when the ROM takes the request.
    printf("reboot returned %d\n", rc);
    for (;;) {
        __asm volatile("wfi");
    }
}
