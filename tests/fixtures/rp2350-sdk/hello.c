// The smallest pico-sdk program that proves a boot: the boot ROM finds this
// image in flash, crt0 and the runtime bring the clocks up through XOSC and
// the PLLs, and stdio prints on UART0 (GP0/GP1) at 115200.
#include <stdio.h>
#include "pico/stdlib.h"

int main(void) {
    stdio_init_all();
    printf("rp2350: hello\n");
    for (int i = 0; i < 3; i++) {
        sleep_ms(10);
        printf("tick %d at %u us\n", i, (unsigned)time_us_32());
    }
    printf("done\n");
    for (;;) {
        __asm volatile("wfi");
    }
}
