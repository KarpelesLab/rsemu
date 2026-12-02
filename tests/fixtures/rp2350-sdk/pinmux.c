// The peripherals' signals on the pins, through pico-sdk's own drivers, for
// tests/rp2350_pinmux.rs. That test builds the catalog board plus an EEPROM
// on I2C0, a flash on SPI0 with its chip select on GP17, and two jumpers:
// GP8 -> GP9 (UART1 TX into a PIO receiver) and GP10 -> GP13 (PWM5 A into
// PWM6 B).
//
// The measuring functions follow pico-examples' pwm/measure_duty_cycle
// (BSD-3-Clause), in integers.
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "hardware/uart.h"
#include "pinmux.pio.h"

#define EEPROM 0x50
#define CS_PIN 17
#define U1_TX 8      // UART1 TX (F2), jumpered to
#define PIO_RX 9     // the PIO receiver's pin
#define PWM_OUT 10   // PWM5 A, jumpered to
#define PWM_FREE 11  // PWM5 B: nothing attached
#define PWM_IN 13    // PWM6 B

static void flush(void) {
    uart_tx_wait_blocking(uart0);
}

// ---- (a) the console UART and its pins --------------------------------
static void uart_section(void) {
    printf("uart shown 1\n");
    flush();
    // TX on no pin: the characters are shifted out into nothing.
    gpio_set_function(0, GPIO_FUNC_SIO);
    printf("uart HIDDEN a\n");
    flush();
    // UART0 TX again, on GP2 through the RP2350's UART_AUX function.
    gpio_set_function(2, GPIO_FUNC_UART_AUX);
    printf("uart aux\n");
    flush();
    gpio_set_function(2, GPIO_FUNC_NULL);
    printf("uart HIDDEN b\n");
    flush();
    // Muxed, but the pad's output is overridden off.
    gpio_set_function(0, GPIO_FUNC_UART);
    gpio_set_oeover(0, GPIO_OVERRIDE_LOW);
    printf("uart HIDDEN c\n");
    flush();
    gpio_set_oeover(0, GPIO_OVERRIDE_NORMAL);
    printf("uart shown 2\n");
    flush();

    // RX: the test sends a 'k' when it sees the first line.
    gpio_set_function(1, GPIO_FUNC_SIO);
    printf("rx off\n");
    flush();
    int c = getchar_timeout_us(20000);
    printf("rx off got %d\n", c);
    gpio_set_function(1, GPIO_FUNC_UART);
    c = getchar_timeout_us(20000);
    printf("rx on got %d\n", c);

    // A break: the test holds GP1 low when it sees the first line.
    printf("break?\n");
    flush();
    absolute_time_t until = make_timeout_time_ms(30);
    bool seen = false;
    while (!seen && !time_reached(until))
        seen = uart_get_hw(uart0)->ris & UART_UARTRIS_BERIS_BITS;
    unsigned dr = uart_get_hw(uart0)->dr & 0xfff;
    uart_get_hw(uart0)->icr = UART_UARTICR_BEIC_BITS | UART_UARTICR_FEIC_BITS;
    uart_get_hw(uart0)->rsr = 0;
    printf("break %s dr %03x\n", seen ? "yes" : "no", dr);
}

// ---- (b) PWM out, and everything that can look at it -------------------
static unsigned count_b(uint gpio, enum pwm_clkdiv_mode mode, uint div) {
    // Only the PWM B pins can be used as inputs.
    uint slice = pwm_gpio_to_slice_num(gpio);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv_mode(&cfg, mode);
    pwm_config_set_clkdiv_int(&cfg, div);
    pwm_init(slice, &cfg, false);
    gpio_set_function(gpio, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
    sleep_ms(10);
    pwm_set_enabled(slice, false);
    return pwm_get_counter(slice);
}

static volatile unsigned edges;

static void on_edge(uint gpio, uint32_t events) {
    (void)gpio;
    (void)events;
    edges++;
}

static unsigned count_edges(uint gpio, uint32_t event) {
    edges = 0;
    gpio_set_irq_enabled_with_callback(gpio, event, true, on_edge);
    sleep_ms(10);
    gpio_set_irq_enabled(gpio, event, false);
    return edges;
}

static unsigned sample_high(uint gpio, unsigned samples) {
    unsigned high = 0;
    for (unsigned i = 0; i < samples; i++) {
        high += gpio_get(gpio);
        busy_wait_us(7);
    }
    return high;
}

static unsigned pio_high(PIO pio, uint sm, uint gpio) {
    uint offset = pio_add_program(pio, &sampler_program);
    pio_sm_config c = sampler_program_get_default_config(offset);
    sm_config_set_in_pins(&c, gpio);
    sm_config_set_in_shift(&c, false, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    // One sample a microsecond.
    sm_config_set_clkdiv_int_frac(&c, 150, 0);
    pio_sm_init(pio, sm, offset, &c);
    pio_sm_set_enabled(pio, sm, true);
    unsigned high = 0;
    for (int i = 0; i < 32; i++)
        high += __builtin_popcount(pio_sm_get_blocking(pio, sm));
    pio_sm_set_enabled(pio, sm, false);
    pio_remove_program(pio, &sampler_program, offset);
    return high;
}

static void pwm_section(void) {
    // 10 kHz at clk_sys = 150 MHz: A high a quarter of the time, B three.
    uint out = pwm_gpio_to_slice_num(PWM_OUT);
    pwm_set_wrap(out, 14999);
    pwm_set_chan_level(out, PWM_CHAN_A, 3750);
    pwm_set_chan_level(out, PWM_CHAN_B, 11250);
    gpio_set_function(PWM_OUT, GPIO_FUNC_PWM);
    gpio_set_function(PWM_FREE, GPIO_FUNC_PWM);
    // Stopped at zero, below both compare values: both pins high.
    printf("pwm stopped %d %d\n", gpio_get(PWM_OUT), gpio_get(PWM_FREE));
    pwm_set_enabled(out, true);

    printf("pwm sio a %u b %u of 2000\n", sample_high(PWM_OUT, 2000),
           sample_high(PWM_FREE, 2000));
    printf("pwm duty %u of 15000\n", count_b(PWM_IN, PWM_DIV_B_HIGH, 100));
    printf("pwm rising %u\n", count_b(PWM_IN, PWM_DIV_B_RISING, 1));
    printf("pwm falling %u\n", count_b(PWM_IN, PWM_DIV_B_FALLING, 1));
    printf("pwm irq rise %u\n", count_edges(PWM_IN, GPIO_IRQ_EDGE_RISE));
    printf("pwm irq fall free %u\n", count_edges(PWM_FREE, GPIO_IRQ_EDGE_FALL));
    printf("pwm pio a %u of 1024\n", pio_high(pio1, 0, PWM_OUT));
    printf("pwm pio b %u of 1024\n", pio_high(pio1, 0, PWM_FREE));

    // Muxed away, the pin falls to its pull-down and nothing counts.
    gpio_set_function(PWM_OUT, GPIO_FUNC_SIO);
    printf("pwm unmuxed rising %u\n", count_b(PWM_IN, PWM_DIV_B_RISING, 1));
    pwm_set_enabled(out, false);
}

// ---- (c) UART1 TX into pico-examples' PIO receiver ----------------------
static void pio_uart_section(void) {
    uart_init(uart1, 115200);
    gpio_set_function(U1_TX, GPIO_FUNC_UART);
    printf("uart1 idle %d\n", gpio_get(U1_TX));

    PIO pio = pio0;
    uint sm = 1;
    uint offset = pio_add_program(pio, &uart_rx_program);
    uart_rx_program_init(pio, sm, offset, PIO_RX, 115200);

    const char *text = "PIO hears UART1";
    char got[32] = {0};
    for (unsigned i = 0; text[i]; i++) {
        uart_putc_raw(uart1, text[i]);
        got[i] = uart_rx_program_getc(pio, sm);
    }
    printf("pio rx: %s\n", got);

    // Eight back to back: BUSY falls with the last stop bit, by when the
    // receiver has pushed all of them.
    uart_write_blocking(uart1, (const uint8_t *)"burst-8!", 8);
    uart_tx_wait_blocking(uart1);
    busy_wait_us(20);
    unsigned level = pio_sm_get_rx_fifo_level(pio, sm);
    memset(got, 0, sizeof got);
    for (unsigned i = 0; i < level && i < 8; i++)
        got[i] = uart_rx_program_getc(pio, sm);
    printf("pio burst %u: %s\n", level, got);

    // 8E2 at another rate is not what the receiver expects, but the frame
    // length shows: eleven bits and two stops at 57600 baud.
    uart_set_baudrate(uart1, 57600);
    uart_set_format(uart1, 8, 2, UART_PARITY_EVEN);
    absolute_time_t before = get_absolute_time();
    uart_putc_raw(uart1, 0x55);
    uart_tx_wait_blocking(uart1);
    unsigned took = (unsigned)absolute_time_diff_us(before, get_absolute_time());
    printf("uart1 8e2 frame %u us\n", took);
    uart_set_baudrate(uart1, 115200);
    uart_set_format(uart1, 8, 1, UART_PARITY_NONE);
    pio_sm_restart(pio, sm);
    pio_sm_clear_fifos(pio, sm);

    // With the pin muxed away nothing leaves the chip.
    gpio_set_function(U1_TX, GPIO_FUNC_SIO);
    uart_putc_raw(uart1, 'x');
    uart_tx_wait_blocking(uart1);
    busy_wait_us(200);
    printf("pio unmuxed %u\n", pio_sm_get_rx_fifo_level(pio, sm));
    pio_sm_set_enabled(pio, sm, false);
}

// ---- (d) I2C and SPI reach their targets only through their pins --------
static int eeprom_read(void) {
    uint8_t byte;
    return i2c_read_timeout_us(i2c0, EEPROM, &byte, 1, false, 3000);
}

static void jedec(const char *what) {
    const uint8_t rdid = 0x9f;
    uint8_t id[3] = {0};
    gpio_put(CS_PIN, 0);
    spi_write_blocking(spi0, &rdid, 1);
    spi_read_blocking(spi0, 0, id, 3);
    gpio_put(CS_PIN, 1);
    printf("spi %s %02x %02x %02x\n", what, id[0], id[1], id[2]);
}

static void bus_section(void) {
    i2c_init(i2c0, 100 * 1000);
    printf("i2c unmuxed %d\n", eeprom_read());
    gpio_set_function(4, GPIO_FUNC_I2C);
    gpio_set_function(5, GPIO_FUNC_I2C);
    // No gpio_pull_up: the EEPROM's board has the resistors.
    printf("i2c idle %d %d\n", gpio_get(4), gpio_get(5));
    printf("i2c muxed %d\n", eeprom_read());
    uint8_t byte;
    printf("i2c absent %d\n", i2c_read_timeout_us(i2c0, 0x23, &byte, 1, false, 3000));
    gpio_set_function(5, GPIO_FUNC_SIO);
    printf("i2c scl away %d\n", eeprom_read());
    gpio_set_function(5, GPIO_FUNC_I2C);
    printf("i2c back %d\n", eeprom_read());

    // I2C1 on GP6/GP7 has nothing on it, so no resistors either: on the
    // pads' reset pull-downs the bus is stuck low, and with their pull-ups
    // it is a bus where nobody answers.
    i2c_init(i2c1, 100 * 1000);
    gpio_set_function(6, GPIO_FUNC_I2C);
    gpio_set_function(7, GPIO_FUNC_I2C);
    printf("i2c1 idle %d %d\n", gpio_get(6), gpio_get(7));
    printf("i2c1 floating %d\n", i2c_read_timeout_us(i2c1, EEPROM, &byte, 1, false, 3000));
    gpio_pull_up(6);
    gpio_pull_up(7);
    printf("i2c1 pulled up %d\n", i2c_read_timeout_us(i2c1, EEPROM, &byte, 1, false, 3000));

    spi_init(spi0, 1000 * 1000);
    gpio_init(CS_PIN);
    gpio_put(CS_PIN, 1);
    gpio_set_dir(CS_PIN, GPIO_OUT);
    jedec("unmuxed");
    gpio_set_function(16, GPIO_FUNC_SPI);
    gpio_set_function(18, GPIO_FUNC_SPI);
    gpio_set_function(19, GPIO_FUNC_SPI);
    printf("spi idle sck %d\n", gpio_get(18));
    jedec("muxed");
    gpio_set_function(18, GPIO_FUNC_SIO);
    jedec("sck away");
    gpio_set_function(18, GPIO_FUNC_SPI);
    gpio_set_function(16, GPIO_FUNC_SIO);
    jedec("rx away");
    gpio_set_function(16, GPIO_FUNC_SPI);
    gpio_set_function(19, GPIO_FUNC_SIO);
    jedec("tx away");
    gpio_set_function(19, GPIO_FUNC_SPI);
    jedec("back");
    // Clock polarity is on the pin.
    spi_set_format(spi0, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);
    printf("spi idle sck %d\n", gpio_get(18));
}

int main(void) {
    stdio_init_all();
    printf("rp2350: pinmux\n");
    uart_section();
    pwm_section();
    bus_section();
    // Last: on a board without the GP8-GP9 jumper the receiver hears
    // nothing and this waits for ever.
    pio_uart_section();
    printf("done\n");
    for (;;) {
        __asm volatile("wfi");
    }
}
