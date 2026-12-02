// Peripherals talking to each other over jumper wires, bit by bit, for
// tests/rp2350_wires.rs.
//
// The board is a Pico 2 with one jumper: GP4 (UART1 TX) to GP1 (UART0 RX).
// UART0's TX on GP0 is the console as ever; what UART0 *receives* is
// whatever UART1 puts on the wire.
//
// Everything is on UART0; the last line is `done`.

#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/timer.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

#define BAUD 115200

// Read what has arrived on UART0, with the error bits each read returned.
static uint drain(uint16_t *out, uint max) {
    uint n = 0;
    while (uart_is_readable(uart0) && n < max)
        out[n++] = (uint16_t)uart_get_hw(uart0)->dr;
    return n;
}

static void clear_errors(void) {
    uart_get_hw(uart0)->rsr = 0;
    uart_get_hw(uart0)->icr = 0x7ff;
}

static void show(const char *what, const uint16_t *got, uint n) {
    printf("%s n=%u:", what, n);
    for (uint i = 0; i < n; ++i)
        printf(" %03x", got[i]);
    printf("\n");
}

static volatile uint64_t rx_at;
static volatile uint rx_char;

static void on_uart0_rx(void) {
    rx_at = time_us_64();
    rx_char = uart_get_hw(uart0)->dr;
}

int main(void) {
    stdio_init_all();
    uint16_t got[32];

    uart_init(uart1, BAUD);
    gpio_set_function(4, GPIO_FUNC_UART);
    sleep_ms(1);
    drain(got, 32);
    clear_errors();

    // (a) The same rate at both ends.
    uart_puts(uart1, "jumper!");
    uart_tx_wait_blocking(uart1);
    sleep_us(200);
    uint n = drain(got, 32);
    show("same", got, n);

    // (b) The transmitter at half the receiver's rate: every bit is two.
    uart_set_baudrate(uart1, BAUD / 2);
    uart_putc_raw(uart1, 0x55);
    uart_tx_wait_blocking(uart1);
    sleep_us(400);
    n = drain(got, 32);
    show("slow", got, n);
    printf("slow ris=%03lx\n", uart_get_hw(uart0)->ris & 0x780);
    clear_errors();

    // (c) And at twice it: a start bit too short to be one, for a byte
    // with no other falling edge.
    uart_set_baudrate(uart1, BAUD * 3);
    uart_putc_raw(uart1, 0xff);
    uart_tx_wait_blocking(uart1);
    sleep_us(400);
    n = drain(got, 32);
    show("fast", got, n);
    clear_errors();
    uart_set_baudrate(uart1, BAUD);

    // (d) A break, held for two milliseconds.
    uart_set_break(uart1, true);
    sleep_ms(2);
    uart_set_break(uart1, false);
    sleep_us(200);
    n = drain(got, 32);
    show("break", got, n);
    clear_errors();

    // (e) Parity: even out, odd in, then agreeing.
    uart_set_format(uart1, 8, 1, UART_PARITY_EVEN);
    uart_set_format(uart0, 8, 1, UART_PARITY_ODD);
    uart_putc_raw(uart1, 'p');
    uart_tx_wait_blocking(uart1);
    sleep_us(200);
    n = drain(got, 32);
    clear_errors();
    uart_set_format(uart0, 8, 1, UART_PARITY_EVEN);
    uart_putc_raw(uart1, 'q');
    uart_tx_wait_blocking(uart1);
    sleep_us(200);
    n += drain(got + n, 32 - n);
    uart_set_format(uart0, 8, 1, UART_PARITY_NONE);
    uart_set_format(uart1, 8, 1, UART_PARITY_NONE);
    show("parity", got, n);
    clear_errors();

    // (f) By interrupt: a character is there nine and a half bit times
    // after its start bit, and the handler runs then.
    uart_set_fifo_enabled(uart0, false);
    irq_set_exclusive_handler(UART0_IRQ, on_uart0_rx);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irqs_enabled(uart0, true, false);
    rx_at = 0;
    uint64_t t0 = time_us_64();
    uart_putc_raw(uart1, 'z');
    while (!rx_at)
        tight_loop_contents();
    uart_set_irqs_enabled(uart0, false, false);
    irq_set_enabled(UART0_IRQ, false);
    uart_set_fifo_enabled(uart0, true);
    printf("irq char=%02x us=%lu\n", rx_char & 0xff, (uint32_t)(rx_at - t0));

    printf("done\n");
    while (1)
        tight_loop_contents();
}
