// tests/rp2350_usb.rs: pico-sdk's stdio over USB, which is TinyUSB's CDC-ACM
// device on the RP2350's own USB controller. The same text goes to UART0, so
// a failure can be read there.
//
// The program waits for a host to enumerate it and open the port (DTR), says
// hello, and then echoes every line it is sent until one of them is `quit`.
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"

int main(void) {
    stdio_init_all();
    while (!stdio_usb_connected()) {
        sleep_ms(10);
    }
    printf("rp2350: hello over usb\n");
    for (int i = 0; i < 3; i++) {
        sleep_ms(10);
        printf("tick %d at %u us\n", i, (unsigned)time_us_32());
    }
    // More than one 64-byte packet in a single write, so the IN endpoint's
    // multi-buffer path is exercised.
    printf("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ"
           "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ"
           "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ\n");
    printf("ready\n");
    char line[200];
    size_t len = 0;
    for (;;) {
        int c = getchar_timeout_us(100000);
        if (c < 0) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            line[len] = 0;
            printf("echo %u: %s\n", (unsigned)len, line);
            if (strcmp(line, "quit") == 0) {
                break;
            }
            len = 0;
        } else if (len + 1 < sizeof line) {
            line[len++] = (char)c;
        }
    }
    printf("done\n");
    stdio_flush();
    for (;;) {
        __asm volatile("wfi");
    }
}
