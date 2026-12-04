// The fixture for tests/rp2350_uart_rx.rs: characters from the host arriving
// on a UART at the line's rate. Every line it prints is something the test
// asserts on; `done` is the last.
//
// UART1 runs at 115200 baud, 8N1, RX on GP5: a frame is ten bits of
// (64 x 81 + 24) / 4 = 1302 cycles of the 150 MHz clk_peri, 86.8 us. Each
// `ready` line is the test's cue to send that step's burst to the `uart1`
// port; the console on UART0 is stdio.

#include <stdio.h>

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

#define RX_PIN 5

static volatile uint32_t rx_irqs, rx_irq_at[8];

static void uart1_irq(void) {
    uart_hw_t *hw = uart_get_hw(uart1);
    if (hw->mis & UART_UARTMIS_RXMIS_BITS) {
        if (rx_irqs < 8) rx_irq_at[rx_irqs] = time_us_32();
        rx_irqs++;
        // Read the FIFO below its level (four), which clears the interrupt.
        for (int i = 0; i < 4; i++) (void) hw->dr;
    }
}

static void wait_readable(void) {
    while (!uart_is_readable(uart1)) tight_loop_contents();
}

int main(void) {
    stdio_init_all();
    printf("rp2350: uart rx\n");

    uart_init(uart1, 115200);
    gpio_set_function(RX_PIN, GPIO_FUNC_UART);
    uart_hw_t *hw = uart_get_hw(uart1);

    // A reader fast enough: sixteen characters, each arriving a frame after
    // the last.
    printf("ready fast\n");
    uint32_t at[16];
    char text[17];
    for (int i = 0; i < 16; i++) {
        wait_readable();
        at[i] = time_us_32();
        text[i] = (char) uart_getc(uart1);
    }
    text[16] = 0;
    uint32_t lo = ~0u, hi = 0;
    for (int i = 1; i < 16; i++) {
        uint32_t gap = at[i] - at[i - 1];
        if (gap < lo) lo = gap;
        if (gap > hi) hi = gap;
    }
    printf("fast text=%s min=%u max=%u\n", text, (unsigned) lo, (unsigned) hi);

    // A reader too slow: forty characters while it looks away for 10 ms.
    // The FIFO keeps 32, the rest overrun.
    printf("ready slow\n");
    wait_readable();
    busy_wait_us(10000);
    uint32_t ris = hw->ris;
    int got = 0, last = -1;
    while (uart_is_readable(uart1)) {
        last = (int) (hw->dr & 0xff);
        got++;
    }
    printf("slow got=%d oe=%d last=%d\n", got, !!(ris & UART_UARTRIS_OERIS_BITS), last);
    hw->icr = 0x7ff;

    // RXIFLSEL at an eighth (four): twelve characters raise the receive
    // interrupt three times, four frames apart, each handled by reading four.
    hw_write_masked(&hw->ifls, 0 << UART_UARTIFLS_RXIFLSEL_LSB, UART_UARTIFLS_RXIFLSEL_BITS);
    hw->imsc = UART_UARTIMSC_RXIM_BITS;
    irq_set_exclusive_handler(UART1_IRQ, uart1_irq);
    irq_set_enabled(UART1_IRQ, true);
    printf("ready irq\n");
    uint32_t t0 = time_us_32();
    while (rx_irqs < 3 && time_us_32() - t0 < 100000) tight_loop_contents();
    busy_wait_us(2000);
    printf("irq count=%u gap1=%u gap2=%u left=%d\n", (unsigned) rx_irqs,
           (unsigned) (rx_irq_at[1] - rx_irq_at[0]), (unsigned) (rx_irq_at[2] - rx_irq_at[1]),
           uart_is_readable(uart1));
    irq_set_enabled(UART1_IRQ, false);
    hw->imsc = 0;

    // DMAONERR: an overrun with its interrupt unmasked holds the receive DMA
    // request until UARTICR clears it.
    hw->dmacr = UART_UARTDMACR_RXDMAE_BITS | UART_UARTDMACR_DMAONERR_BITS;
    hw->imsc = UART_UARTIMSC_OEIM_BITS;
    printf("ready dma\n");
    wait_readable();
    busy_wait_us(5000);
    static uint8_t buf[40];
    int ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, uart_get_dreq(uart1, false));
    dma_channel_configure(ch, &c, buf, &hw->dr, 40, true);
    busy_wait_us(1000);
    uint32_t held = 40 - dma_channel_hw_addr(ch)->transfer_count;
    hw->icr = UART_UARTICR_OEIC_BITS;
    busy_wait_us(1000);
    uint32_t after = 40 - dma_channel_hw_addr(ch)->transfer_count;
    dma_channel_abort(ch);
    printf("dma held=%u after=%u first=%d\n", (unsigned) held, (unsigned) after, buf[0]);

    printf("done\n");
    for (;;) sleep_ms(1000);
}
