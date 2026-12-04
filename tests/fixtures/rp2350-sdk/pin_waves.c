// Waveforms on pins nobody observes, as software sees them, for
// tests/rp2350_pin_waves.rs.
//
// No jumpers, no GPIO interrupt enabled, no PIO program sampling a pin:
// each signal below is on a pin that only a register read looks at. On the
// part that read sees the waveform, and the raw edge latch in INTR has every
// edge it made whether or not anybody read in between (datasheet §9.5).
//
//   GP2   PWM slice 1 A, 1 kHz
//   GP18  SPI0 SCK, GP19 SPI0 TX, 100 kHz, mode 0
//   GP4   UART1 TX, 115200 baud
//
// Everything is on UART0; the last line is `done`.

#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "hardware/structs/io_bank0.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

#define PWM_PIN 2
#define SCK_PIN 18
#define TX_PIN 19

// GPIOn's two edge bits in INTR: edge low, edge high.
static uint32_t edges(uint pin) {
    return (io_bank0_hw->intr[pin / 8] >> (4 * (pin % 8) + 2)) & 3;
}

static void ack(uint pin) {
    io_bank0_hw->intr[pin / 8] = 0xcu << (4 * (pin % 8));
}

// A 1 kHz PWM on GP2: 1 MHz counts, 1000 a period, high for `level` of them.
static void pwm_at(uint level) {
    uint slice = pwm_gpio_to_slice_num(PWM_PIN);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&c, 150);
    pwm_config_set_wrap(&c, 999);
    pwm_init(slice, &c, false);
    pwm_set_gpio_level(PWM_PIN, level);
    pwm_set_enabled(slice, true);
}

static void raw_latch(void) {
    gpio_set_function(PWM_PIN, GPIO_FUNC_PWM);
    pwm_at(500);
    ack(PWM_PIN);
    sleep_ms(3);
    // Both edges, without a read of the pin in between.
    printf("pwm edges=%lx\n", (unsigned long)edges(PWM_PIN));
    // Find a rising edge by polling, then watch one phase.
    while (gpio_get(PWM_PIN))
        tight_loop_contents();
    while (!gpio_get(PWM_PIN))
        tight_loop_contents();
    ack(PWM_PIN);
    busy_wait_us(100);
    uint32_t high = edges(PWM_PIN);
    busy_wait_us(500);
    uint32_t fell = edges(PWM_PIN);
    printf("pwm phase high=%lx fell=%lx\n", (unsigned long)high, (unsigned long)fell);
    // A pulse of 1 us a millisecond, never read: only the latch has it.
    pwm_at(1);
    sleep_ms(1);
    ack(PWM_PIN);
    sleep_ms(3);
    printf("pwm pulse edges=%lx\n", (unsigned long)edges(PWM_PIN));
}

static void pio_exec(void) {
    pwm_at(500);
    PIO pio = pio0;
    uint sm = 0;
    // State machine 0 is never enabled, and no program is loaded: only the
    // instructions forced through SMx_INSTR read the pins.
    pio_sm_set_in_pins(pio, sm, PWM_PIN);
    uint high = 0, agree = 0;
    for (uint i = 0; i < 400; ++i) {
        pio_sm_exec(pio, sm, pio_encode_in(pio_pins, 1));
        pio_sm_exec(pio, sm, pio_encode_push(false, false));
        uint32_t seen = pio_sm_get(pio, sm) >> 31;
        bool now = gpio_get(PWM_PIN);
        high += seen;
        agree += seen == now;
        busy_wait_us(13);
    }
    printf("pio exec high=%u agree=%u of 400\n", high, agree);
}

static void spi_pins(void) {
    spi_init(spi0, 100 * 1000);
    spi_set_format(spi0, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(TX_PIN, GPIO_FUNC_SPI);
    // A byte, and its pins polled while it goes out.
    spi_get_hw(spi0)->dr = 0xa5;
    bool was = false;
    uint transitions = 0, bits = 0;
    bool busy;
    do {
        // Whether it was busy before the look, so the look after the frame
        // ends - SCK back at idle - is counted too.
        busy = spi_is_busy(spi0);
        uint32_t all = gpio_get_all();
        bool sck = all >> SCK_PIN & 1;
        if (sck != was) {
            ++transitions;
            if (sck)
                bits = (bits << 1) | (all >> TX_PIN & 1);
            was = sck;
        }
    } while (busy);
    while (spi_is_readable(spi0))
        (void)spi_get_hw(spi0)->dr;
    printf("spi poll transitions=%u bits=%02x\n", transitions, bits);
    // A byte nobody polled: the latch has its clock's edges.
    ack(SCK_PIN);
    spi_get_hw(spi0)->dr = 0x3c;
    while (spi_is_busy(spi0))
        tight_loop_contents();
    while (spi_is_readable(spi0))
        (void)spi_get_hw(spi0)->dr;
    printf("spi intr sck=%lx\n", (unsigned long)edges(SCK_PIN));
}

#define UART_TX_PIN 4

static void uart_pin(void) {
    uart_init(uart1, 115200);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    // 0x55 is 0 1010101 0 1 on the line, LSB first: ten transitions from
    // idle and back.
    uart_get_hw(uart1)->dr = 0x55;
    bool was = true;
    uint transitions = 0;
    bool busy;
    do {
        busy = uart_get_hw(uart1)->fr & UART_UARTFR_BUSY_BITS;
        bool level = gpio_get(UART_TX_PIN);
        if (level != was) {
            ++transitions;
            was = level;
        }
    } while (busy);
    printf("uart poll transitions=%u\n", transitions);
    ack(UART_TX_PIN);
    uart_get_hw(uart1)->dr = 0x0f;
    uart_tx_wait_blocking(uart1);
    printf("uart intr tx=%lx\n", (unsigned long)edges(UART_TX_PIN));
}

int main(void) {
    stdio_init_all();
    printf("pin waves\n");
    raw_latch();
    pio_exec();
    spi_pins();
    uart_pin();
    printf("done\n");
    for (;;)
        sleep_ms(1000);
}
