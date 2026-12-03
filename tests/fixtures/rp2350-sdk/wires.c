// Peripherals talking to each other over jumper wires, bit by bit, for
// tests/rp2350_wires.rs.
//
// The board is a Pico 2 with five jumpers:
//
//   GP4  (UART1 TX)  -> GP1  (UART0 RX)
//   GP18 (SPI0 SCK)  -> GP14 (SPI1 SCK)
//   GP17 (SPI0 CSn)  -> GP13 (SPI1 CSn)
//   GP19 (SPI0 TX)   -> GP12 (SPI1 RX)
//   GP15 (SPI1 TX)   -> GP16 (SPI0 RX)
//
// UART0's TX on GP0 is the console as ever; what UART0 *receives* is
// whatever UART1 puts on the wire. SPI0 is a master and SPI1 a slave, as
// in pico-examples' spi/spi_master_slave with both halves on one chip.
//
// Everything is on UART0; the last line is `done`.

#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/spi.h"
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
    // `printf("\n")` is a `putchar`, which does not wait for the line to
    // leave UART0; reconfiguring UART0 under a character still in its FIFO
    // would lose it, as on the part.
    uart_tx_wait_blocking(uart0);
}

static volatile uint64_t rx_at;
static volatile uint rx_char;

static void on_uart0_rx(void) {
    rx_at = time_us_64();
    rx_char = uart_get_hw(uart0)->dr;
}

static volatile uint sck_edges;

static void on_sck(uint gpio, uint32_t events) {
    (void)gpio;
    (void)events;
    ++sck_edges;
}

// Eight bytes each way between SPI0 (master) and SPI1 (slave).
static void spi_exchange(const char *what, uint8_t seed) {
    uint8_t out[8], in[8], answer[8], heard[8];
    for (uint i = 0; i < 8; ++i) {
        out[i] = (uint8_t)(seed + i);
        answer[i] = (uint8_t)(seed * 3 + i * 5);
        in[i] = heard[i] = 0xee;
    }
    // What the slave will say, queued before it is asked: its FIFO is
    // eight deep.
    for (uint i = 0; i < 8; ++i)
        spi_get_hw(spi1)->dr = answer[i];
    uint64_t t0 = time_us_64();
    spi_write_read_blocking(spi0, out, in, 8);
    uint64_t t1 = time_us_64();
    uint n = 0;
    while (spi_is_readable(spi1) && n < 8)
        heard[n++] = (uint8_t)spi_get_hw(spi1)->dr;
    bool ok = n == 8;
    for (uint i = 0; i < 8; ++i)
        ok = ok && in[i] == answer[i] && heard[i] == out[i];
    printf("%s %s master=%02x..%02x slave=%02x..%02x n=%u us=%lu\n", what,
           ok ? "ok" : "BAD", in[0], in[7], heard[0], heard[7], n, (uint32_t)(t1 - t0));
}

static void spi_pair(void) {
    spi_init(spi0, 1000 * 1000);
    spi_init(spi1, 1000 * 1000);
    spi_set_slave(spi1, true);
    for (uint pin = 12; pin <= 19; ++pin)
        gpio_set_function(pin, GPIO_FUNC_SPI);
    spi_exchange("spi mode0", 0xa0);
    // Mode 3 at both ends.
    spi_set_format(spi0, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);
    spi_set_format(spi1, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);
    spi_exchange("spi mode3", 0x31);

    // Nothing queued: the slave sends zeros and still hears. And the clock
    // as the slave's pin sees it, counted by a GPIO interrupt — at 50 kHz,
    // slowly enough for a handler to take each edge.
    spi_set_baudrate(spi0, 50 * 1000);
    gpio_set_irq_enabled_with_callback(14, GPIO_IRQ_EDGE_RISE, true, on_sck);
    uint8_t in = 0xee;
    uint8_t out = 0x5a;
    sck_edges = 0;
    uint64_t t0 = time_us_64();
    spi_write_read_blocking(spi0, &out, &in, 1);
    uint64_t t1 = time_us_64();
    printf("spi empty master=%02x slave=%02lx edges=%u us=%lu\n", in,
           spi_get_hw(spi1)->dr & 0xff, sck_edges, (uint32_t)(t1 - t0));

    // With its pins muxed away the slave hears nothing, and the master
    // reads its own undriven RX pin.
    gpio_set_function(14, GPIO_FUNC_SIO);
    spi_get_hw(spi1)->dr = 0x99;
    spi_write_read_blocking(spi0, &out, &in, 1);
    printf("spi unmuxed master=%02x readable=%d\n", in, spi_is_readable(spi1));
    gpio_set_irq_enabled(14, GPIO_IRQ_EDGE_RISE, false);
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

    spi_pair();

    printf("done\n");
    while (1)
        tight_loop_contents();
}
