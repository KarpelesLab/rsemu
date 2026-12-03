// A RAM image for tests/rp2350_uart_boot.rs: loaded into SRAM by the boot
// ROM's UART bootloader (datasheet §5.8) over QSPI SD2/SD3, then booted by
// it. It says where it is running from and stops.

#include <stdio.h>

#include "pico/stdlib.h"

int main(void) {
    stdio_init_all();
    printf("uart_ram main=%08lx\n", (unsigned long)(uintptr_t)&main);
    printf("done\n");
    return 0;
}
