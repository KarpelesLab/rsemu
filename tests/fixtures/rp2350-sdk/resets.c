// The RESETS block as firmware uses it, for tests/rp2350_resets.rs.
//
// Each peripheral is configured away from its reset values, held in reset
// with `reset_block`, released with `unreset_block_wait`, and its registers
// printed before and after: they have to come back at the datasheet's reset
// values. Then the driver's own `init` runs again and the peripheral is used,
// to show the reset did not take anything with it that it should not have.
// At the end a `watchdog_reboot` goes back through the boot ROM, and the
// second pass prints the same registers once more.
//
// Stdio is UART0, which is therefore the one UART not reset here. The stock
// board has nothing on SPI0 or I2C0: a transfer reads the pull-up and an
// address is not acknowledged.
//
// Built with PICO_USE_GPIO_COPROCESSOR=0 (see CMakeLists.txt). No floating
// point.
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/resets.h"
#include "hardware/spi.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "hardware/structs/io_bank0.h"
#include "hardware/structs/pads_bank0.h"
#include "hardware/structs/pio.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/timer.h"
#include "hardware/structs/watchdog.h"

// Marks the second pass, after the watchdog reboot.
#define SECOND_PASS 0x7e5e7002u

#define PWM_SLICE 3
#define OUT_PIN 15
#define FUNC_PIN 16
#define IDLE_PIN 20

// The PL022's identification register, which the SDK's struct stops short of:
// a constant that a block held in reset does not answer with.
#define SSPPERIPHID0 ((io_ro_32 *)(SPI0_BASE + 0xfe0))

static void pulse(uint32_t bits) {
    reset_block(bits);
    unreset_block_wait(bits);
}

static void show_uart1(const char *when) {
    uart_hw_t *u = uart_get_hw(uart1);
    printf("uart1 %s: ibrd=%lu fbrd=%lu lcr_h=%02lx cr=%03lx imsc=%02lx dmacr=%lx\n", when,
           (unsigned long)u->ibrd, (unsigned long)u->fbrd, (unsigned long)u->lcr_h,
           (unsigned long)u->cr, (unsigned long)u->imsc, (unsigned long)u->dmacr);
}

static void show_spi0(const char *when) {
    spi_hw_t *s = spi_get_hw(spi0);
    printf("spi0 %s: cr0=%04lx cr1=%lx cpsr=%lu dmacr=%lx sr=%02lx\n", when,
           (unsigned long)s->cr0, (unsigned long)s->cr1, (unsigned long)s->cpsr,
           (unsigned long)s->dmacr, (unsigned long)s->sr);
}

static void show_i2c0(const char *when) {
    i2c_hw_t *i = i2c_get_hw(i2c0);
    printf("i2c0 %s: con=%03lx tar=%03lx fs_hcnt=%lu fs_lcnt=%lu enable=%lx\n", when,
           (unsigned long)i->con, (unsigned long)i->tar, (unsigned long)i->fs_scl_hcnt,
           (unsigned long)i->fs_scl_lcnt, (unsigned long)i->enable);
}

static void show_pwm(const char *when) {
    pwm_slice_hw_t *p = &pwm_hw->slice[PWM_SLICE];
    printf("pwm %s: csr=%02lx div=%03lx top=%04lx cc=%08lx en=%03lx inte=%03lx\n", when,
           (unsigned long)p->csr, (unsigned long)p->div, (unsigned long)p->top,
           (unsigned long)p->cc, (unsigned long)pwm_hw->en, (unsigned long)pwm_hw->inte);
}

static void show_adc(const char *when) {
    printf("adc %s: cs=%08lx fcs=%08lx div=%06lx inte=%lx\n", when, (unsigned long)adc_hw->cs,
           (unsigned long)adc_hw->fcs, (unsigned long)adc_hw->div, (unsigned long)adc_hw->inte);
}

static void show_pio0(const char *when) {
    printf("pio0 %s: ctrl=%lx clkdiv=%08lx pinctrl=%08lx fstat=%08lx addr=%lu inte=%lx\n", when,
           (unsigned long)(pio0_hw->ctrl & 0xf), (unsigned long)pio0_hw->sm[0].clkdiv,
           (unsigned long)pio0_hw->sm[0].pinctrl, (unsigned long)pio0_hw->fstat,
           (unsigned long)pio0_hw->sm[0].addr, (unsigned long)pio0_hw->inte0);
}

static void show_timer1(const char *when) {
    printf("timer1 %s: armed=%lx inte=%lx intr=%lx alarm2=%lu\n", when,
           (unsigned long)timer1_hw->armed, (unsigned long)timer1_hw->inte,
           (unsigned long)timer1_hw->intr, (unsigned long)timer1_hw->alarm[2]);
}

// set x, 21 / in x, 32 / push noblock / jmp 3
static const uint16_t pio_program[] = {0xe035, 0x4020, 0x8000, 0x0003};

static void pio0_run(uint32_t clkdiv) {
    for (unsigned i = 0; i < count_of(pio_program); i++)
        pio0_hw->instr_mem[i] = pio_program[i];
    pio0_hw->sm[0].clkdiv = clkdiv;
    hw_set_bits(&pio0_hw->ctrl, 1);
}

static void pwm_setup(void) {
    pwm_set_clkdiv_int_frac4(PWM_SLICE, 4, 8);
    pwm_set_wrap(PWM_SLICE, 9999);
    pwm_set_chan_level(PWM_SLICE, PWM_CHAN_B, 2500);
    pwm_set_irq_enabled(PWM_SLICE, true);
    pwm_set_enabled(PWM_SLICE, true);
}

// Leave UART1, SPI0, I2C0, PWM, ADC, PIO0 and TIMER1 all configured.
static void configure_everything(void) {
    uart_init(uart1, 9600);
    uart_set_format(uart1, 7, 2, UART_PARITY_EVEN);
    hw_set_bits(&uart_get_hw(uart1)->imsc, UART_UARTIMSC_RXIM_BITS);
    spi_init(spi0, 1000 * 1000);
    spi_set_format(spi0, 16, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);
    i2c_init(i2c0, 400 * 1000);
    i2c_get_hw(i2c0)->enable = 0;
    i2c_get_hw(i2c0)->tar = 0x3c;
    i2c_get_hw(i2c0)->enable = 1;
    pwm_setup();
    adc_init();
    adc_set_clkdiv(99);
    adc_fifo_setup(true, false, 2, false, false);
    adc_irq_set_enabled(true);
    adc_select_input(2);
    pio0_hw->sm[0].pinctrl = 5u << PIO_SM0_PINCTRL_SET_BASE_LSB | 1u << PIO_SM0_PINCTRL_SET_COUNT_LSB;
    pio0_hw->inte0 = PIO_INTR_SM0_BITS;
    pio0_run(8u << 16);
    timer1_hw->alarm[2] = timer1_hw->timerawl + 5 * 1000 * 1000;
    hw_set_bits(&timer1_hw->inte, 1u << 2);
}

static void show_everything(const char *when) {
    show_uart1(when);
    show_spi0(when);
    show_i2c0(when);
    show_pwm(when);
    show_adc(when);
    show_pio0(when);
    show_timer1(when);
}

int main(void) {
    stdio_init_all();
    if (watchdog_hw->scratch[0] == SECOND_PASS) {
        // Everything the first pass left configured went through a reset.
        printf("rebooted: watchdog=%d\n", watchdog_caused_reboot());
        show_everything("rebooted");
        printf("pads rebooted: out=%03lx func=%03lx\n", (unsigned long)pads_bank0_hw->io[OUT_PIN],
               (unsigned long)pads_bank0_hw->io[FUNC_PIN]);
        printf("io rebooted: out=%02lx func=%02lx\n", (unsigned long)io_bank0_hw->io[OUT_PIN].ctrl,
               (unsigned long)io_bank0_hw->io[FUNC_PIN].ctrl);
        printf("done\n");
        for (;;) __asm volatile("wfi");
    }
    printf("rp2350: resets\n");
    printf("reset_done %08lx\n", (unsigned long)resets_hw->reset_done);

    configure_everything();
    show_everything("before");

    // ---- UART1 ----
    pulse(RESETS_RESET_UART1_BITS);
    show_uart1("after");
    uart_init(uart1, 115200);
    // UART1's TX on GP8: with no pin muxed the characters go nowhere.
    gpio_set_function(8, GPIO_FUNC_UART);
    uart_puts(uart1, "uart1 alive\n");
    uart_tx_wait_blocking(uart1);
    show_uart1("again");

    // ---- SPI0 ----
    reset_block(RESETS_RESET_SPI0_BITS);
    // Held in reset: the block does not answer.
    printf("spi0 held: sr=%02lx periphid0=%02lx reset_done=%d\n",
           (unsigned long)spi_get_hw(spi0)->sr, (unsigned long)*SSPPERIPHID0,
           (int)((resets_hw->reset_done >> RESETS_RESET_SPI0_LSB) & 1));
    unreset_block_wait(RESETS_RESET_SPI0_BITS);
    show_spi0("after");
    spi_init(spi0, 1000 * 1000);
    // SPI0 on GP4 (RX), GP22 (SCK) and GP23 (TX). Nothing is on the bus,
    // which then reads its pull-up; with no RX pin it would read zero.
    gpio_set_function(4, GPIO_FUNC_SPI);
    gpio_set_function(22, GPIO_FUNC_SPI);
    gpio_set_function(23, GPIO_FUNC_SPI);
    uint8_t tx = 0x9f, rx = 0;
    spi_write_read_blocking(spi0, &tx, &rx, 1);
    printf("spi0 again: rx=%02x periphid0=%02lx\n", rx, (unsigned long)*SSPPERIPHID0);

    // ---- I2C0 ----
    pulse(RESETS_RESET_I2C0_BITS);
    show_i2c0("after");
    i2c_init(i2c0, 100 * 1000);
    // I2C0 on GP24/GP25, pulled up by their pads: the bus has no part on it
    // to bring resistors, and without a clock line that rises the blocking
    // read below would wait for ever, as it does on the part.
    gpio_set_function(24, GPIO_FUNC_I2C);
    gpio_set_function(25, GPIO_FUNC_I2C);
    gpio_pull_up(24);
    gpio_pull_up(25);
    uint8_t byte;
    printf("i2c0 again: read=%s\n",
           i2c_read_blocking(i2c0, 0x50, &byte, 1, false) < 0 ? "nack" : "ack");

    // ---- PWM ----
    sleep_us(100);
    printf("pwm counting: %s\n", pwm_get_counter(PWM_SLICE) != 0 ? "yes" : "no");
    pulse(RESETS_RESET_PWM_BITS);
    show_pwm("after");
    sleep_us(100);
    printf("pwm stopped: %s\n", pwm_get_counter(PWM_SLICE) == 0 ? "yes" : "no");
    pwm_setup();
    sleep_us(100);
    printf("pwm again: %s\n", pwm_get_counter(PWM_SLICE) != 0 ? "counting" : "stopped");
    pwm_set_enabled(PWM_SLICE, false);

    // ---- ADC ----
    pulse(RESETS_RESET_ADC_BITS);
    show_adc("after");
    adc_init();
    adc_select_input(0);
    printf("adc again: %u\n", adc_read());

    // ---- PIO0 ----
    printf("pio0 rx before: %lu\n", (unsigned long)pio0_hw->rxf[0]);
    pulse(RESETS_RESET_PIO0_BITS);
    show_pio0("after");
    pio0_run(1u << 16);
    while (pio0_hw->fstat & (1u << PIO_FSTAT_RXEMPTY_LSB))
        tight_loop_contents();
    printf("pio0 again: rx=%lu\n", (unsigned long)pio0_hw->rxf[0]);
    hw_clear_bits(&pio0_hw->ctrl, 1);

    // ---- TIMER1 ----
    uint32_t t_before = timer1_hw->timerawl;
    pulse(RESETS_RESET_TIMER1_BITS);
    uint32_t t_after = timer1_hw->timerawl;
    show_timer1("after");
    // The counter went back to zero and counts from there.
    printf("timer1 restarted: %s\n", t_before > 1000 && t_after < 1000 ? "yes" : "no");
    timer1_hw->alarm[2] = timer1_hw->timerawl + 200;
    while (!(timer1_hw->intr & (1u << 2)))
        tight_loop_contents();
    printf("timer1 again: alarm at %s\n",
           timer1_hw->timerawl >= t_after + 200 ? "its time" : "the wrong time");
    hw_clear_bits(&timer1_hw->intr, 1u << 2);

    // ---- IO_BANK0 and PADS_BANK0, which reset separately ----
    gpio_init(OUT_PIN);
    gpio_set_dir(OUT_PIN, GPIO_OUT);
    gpio_put(OUT_PIN, 1);
    gpio_set_function(FUNC_PIN, GPIO_FUNC_PWM);
    gpio_pull_up(FUNC_PIN);
    gpio_set_drive_strength(FUNC_PIN, GPIO_DRIVE_STRENGTH_12MA);
    hw_set_bits(&io_bank0_hw->proc0_irq_ctrl.inte[OUT_PIN / 8], 0xfu << (4 * (OUT_PIN % 8)));
    printf("io before: out=%02lx func=%02lx inte=%08lx pin=%d\n",
           (unsigned long)io_bank0_hw->io[OUT_PIN].ctrl, (unsigned long)io_bank0_hw->io[FUNC_PIN].ctrl,
           (unsigned long)io_bank0_hw->proc0_irq_ctrl.inte[OUT_PIN / 8], gpio_get(OUT_PIN));
    printf("pads before: out=%03lx func=%03lx idle=%03lx\n", (unsigned long)pads_bank0_hw->io[OUT_PIN],
           (unsigned long)pads_bank0_hw->io[FUNC_PIN], (unsigned long)pads_bank0_hw->io[IDLE_PIN]);

    // The IO mux first. Stdio's own pins lose their function with the rest,
    // so nothing is printed until they have it back.
    uart_tx_wait_blocking(uart0);
    pulse(RESETS_RESET_IO_BANK0_BITS);
    uint32_t io_out = io_bank0_hw->io[OUT_PIN].ctrl, io_func = io_bank0_hw->io[FUNC_PIN].ctrl;
    uint32_t io_inte = io_bank0_hw->proc0_irq_ctrl.inte[OUT_PIN / 8];
    int pin = gpio_get(OUT_PIN);
    uint32_t sio_out = (sio_hw->gpio_out >> OUT_PIN) & 1, sio_oe = (sio_hw->gpio_oe >> OUT_PIN) & 1;
    uint32_t pad_out = pads_bank0_hw->io[OUT_PIN];
    gpio_set_function(PICO_DEFAULT_UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(PICO_DEFAULT_UART_RX_PIN, GPIO_FUNC_UART);
    printf("io after: out=%02lx func=%02lx inte=%08lx pin=%d\n", (unsigned long)io_out,
           (unsigned long)io_func, (unsigned long)io_inte, pin);
    // The SIO and the pads are other blocks: they kept what they had.
    printf("io spared: sio_out=%lu sio_oe=%lu pad=%03lx\n", (unsigned long)sio_out,
           (unsigned long)sio_oe, (unsigned long)pad_out);
    gpio_set_function(OUT_PIN, GPIO_FUNC_SIO);
    printf("io again: pin=%d\n", gpio_get(OUT_PIN));

    // Then the pads. ISO is not reset by this line (datasheet 9.7): a pad
    // that was un-isolated comes back un-isolated, one never touched stays
    // isolated.
    uart_tx_wait_blocking(uart0);
    pulse(RESETS_RESET_PADS_BANK0_BITS);
    pad_out = pads_bank0_hw->io[OUT_PIN];
    uint32_t pad_func = pads_bank0_hw->io[FUNC_PIN], pad_idle = pads_bank0_hw->io[IDLE_PIN];
    // The output stage is still enabled and the mux still selects the SIO,
    // but the input buffer is off again: the pin reads 0.
    pin = gpio_get(OUT_PIN);
    io_out = io_bank0_hw->io[OUT_PIN].ctrl;
    gpio_set_function(PICO_DEFAULT_UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(PICO_DEFAULT_UART_RX_PIN, GPIO_FUNC_UART);
    printf("pads after: out=%03lx func=%03lx idle=%03lx pin=%d\n", (unsigned long)pad_out,
           (unsigned long)pad_func, (unsigned long)pad_idle, pin);
    printf("pads spared: io=%02lx\n", (unsigned long)io_out);
    gpio_set_function(OUT_PIN, GPIO_FUNC_SIO);
    printf("pads again: pin=%d\n", gpio_get(OUT_PIN));

    // ---- and all of it at once, through the watchdog and the boot ROM ----
    configure_everything();
    printf("rebooting\n");
    uart_tx_wait_blocking(uart0);
    watchdog_hw->scratch[0] = SECOND_PASS;
    watchdog_reboot(0, 0, 10);
    for (;;) __asm volatile("wfi");
}
