// The fixture for tests/rp2350_uart_timing.rs: the time a UART takes. Every
// line it prints is something the test asserts on; `done` is the last.
//
// UART1 runs at 115200 baud, 8N1, with no pin muxed to it, so that what it
// transmits goes nowhere and only its timing is seen: a frame is ten bits of
// (64 x 81 + 24) / 4 = 1302 cycles of the 150 MHz clk_peri, 86.8 us. The
// console on UART0 runs at the same rate.

#include <stdio.h>

#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

static volatile uint32_t rt_at, rt_count, rx_count, tx_irqs;

static void uart1_irq(void) {
    uint32_t mis = uart_get_hw(uart1)->mis;
    if (mis & UART_UARTMIS_TXMIS_BITS) {
        tx_irqs++;
        hw_clear_bits(&uart_get_hw(uart1)->imsc, UART_UARTIMSC_TXIM_BITS);
    }
    if (mis & UART_UARTMIS_RTMIS_BITS) {
        rt_at = time_us_32();
        rt_count++;
    }
    while (uart_is_readable(uart1)) {
        (void) uart_getc(uart1);
        rx_count++;
    }
}

int main(void) {
    stdio_init_all();
    printf("rp2350: uart timing\n");
    uart_tx_wait_blocking(uart0);

    uart_init(uart1, 115200);
    irq_set_exclusive_handler(UART1_IRQ, uart1_irq);
    irq_set_enabled(UART1_IRQ, true);

    // Sixty-four characters as fast as TXFF lets them in, then BUSY waited
    // out: the last write is accepted when 31 frames have gone (32 in the
    // FIFO and one in the shift register), and the line is idle after 64.
    uint32_t t0 = time_us_32();
    for (int i = 0; i < 64; i++) uart_putc_raw(uart1, 'a' + i % 26);
    uint32_t written = time_us_32() - t0;
    uart_tx_wait_blocking(uart1);
    uint32_t done = time_us_32() - t0;
    printf("tx64 written=%u done=%u\n", (unsigned) written, (unsigned) done);

    // TXFE as the last character leaves the FIFO, BUSY until its stop bit.
    uart_putc_raw(uart1, 'x');
    uart_putc_raw(uart1, 'y');
    uint32_t fr0 = uart_get_hw(uart1)->fr;
    busy_wait_us(100);
    uint32_t fr1 = uart_get_hw(uart1)->fr;
    uart_tx_wait_blocking(uart1);
    printf("flags txfe0=%d busy0=%d txfe1=%d busy1=%d\n",
           !!(fr0 & UART_UARTFR_TXFE_BITS), !!(fr0 & UART_UARTFR_BUSY_BITS),
           !!(fr1 & UART_UARTFR_TXFE_BITS), !!(fr1 & UART_UARTFR_BUSY_BITS));

    // UARTEN cleared in the middle of a character: it completes, the next
    // waits in the FIFO until the UART is enabled again.
    uart_putc_raw(uart1, 'A');
    uart_putc_raw(uart1, 'B');
    busy_wait_us(40);
    hw_clear_bits(&uart_get_hw(uart1)->cr, UART_UARTCR_UARTEN_BITS);
    busy_wait_us(300);
    uint32_t fr = uart_get_hw(uart1)->fr;
    t0 = time_us_32();
    hw_set_bits(&uart_get_hw(uart1)->cr, UART_UARTCR_UARTEN_BITS);
    uart_tx_wait_blocking(uart1);
    uint32_t resumed = time_us_32() - t0;
    printf("gate busy=%d txfe=%d resumed=%u\n", !!(fr & UART_UARTFR_BUSY_BITS),
           !!(fr & UART_UARTFR_TXFE_BITS), (unsigned) resumed);

    // The transmit interrupt is a transition: enabled on an idle UART it
    // does not fire; twenty characters drained through the half-full level
    // (sixteen) do, as the third frame ends. The drains above went through
    // it, and the flag they latched is cleared first.
    uart_get_hw(uart1)->icr = UART_UARTICR_TXIC_BITS;
    hw_set_bits(&uart_get_hw(uart1)->imsc, UART_UARTIMSC_TXIM_BITS);
    busy_wait_us(200);
    uint32_t idle_irqs = tx_irqs;
    t0 = time_us_32();
    for (int i = 0; i < 20; i++) uart_putc_raw(uart1, '0' + i % 10);
    while (!tx_irqs) tight_loop_contents();
    uint32_t tx_irq_us = time_us_32() - t0;
    uart_tx_wait_blocking(uart1);
    printf("txirq idle=%u at=%u\n", (unsigned) idle_irqs, (unsigned) tx_irq_us);

    // Loopback, with the receive interrupts on: three characters arrive a
    // frame apart, below the trigger level, and the receive timeout fires
    // 32 bit periods after the last.
    hw_set_bits(&uart_get_hw(uart1)->cr, UART_UARTCR_LBE_BITS);
    uart_set_irqs_enabled(uart1, true, false);
    t0 = time_us_32();
    uart_putc_raw(uart1, '1');
    uart_putc_raw(uart1, '2');
    uart_putc_raw(uart1, '3');
    while (!rt_count) tight_loop_contents();
    printf("rt rx=%u at=%u\n", (unsigned) rx_count, (unsigned) (rt_at - t0));
    uart_set_irqs_enabled(uart1, false, false);
    hw_clear_bits(&uart_get_hw(uart1)->cr, UART_UARTCR_LBE_BITS);

    // A line of stdio: forty characters and CR LF, ten bits each.
    t0 = time_us_32();
    printf("0123456789012345678901234567890123456789\n");
    uart_tx_wait_blocking(uart0);
    uint32_t line = time_us_32() - t0;
    printf("console us=%u\n", (unsigned) line);
    printf("done\n");
    for (;;) tight_loop_contents();
}
