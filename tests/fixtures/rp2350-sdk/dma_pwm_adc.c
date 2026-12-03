// The fixture for tests/rp2350_dma_pwm_adc.rs: the DMA controller, the PWM
// block and the ADC, driven the way pico-sdk firmware drives them. Every
// line it prints is something the test asserts on; `done` is the last.
//
// No `double` anywhere, and no `gpio_put` family: the double-precision and
// GPIO coprocessors are separate work.

#include <stdio.h>
#include <string.h>

#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/uart.h"
#include "pico/stdlib.h"

#define N 64

static uint8_t src8[N], dst8[N];
static uint16_t src16[N], dst16[N];
static uint32_t src32[N], dst32[N];
static uint32_t chain_a[16], chain_b[16], chain_dst[32];

static volatile uint32_t dma_irqs;
static volatile uint32_t pwm_wraps;
static uint pwm_slice;

static void dma_irq0(void) {
    uint32_t ints = dma_hw->ints0;
    dma_hw->ints0 = ints;
    dma_irqs += (uint32_t) __builtin_popcount(ints);
}

static void pwm_irq(void) {
    pwm_clear_irq(pwm_slice);
    pwm_wraps++;
}

static void fill(void) {
    for (uint i = 0; i < N; i++) {
        src8[i] = (uint8_t) (i * 7 + 1);
        src16[i] = (uint16_t) (i * 0x0101 + 0x8000);
        src32[i] = i * 0x01020304u + 0xdeadbeefu;
    }
    for (uint i = 0; i < 16; i++) {
        chain_a[i] = 0xa0000000u + i;
        chain_b[i] = 0xb0000000u + i;
    }
}

// A memory-to-memory copy of `count` transfers of `size`, polled.
static void copy(uint ch, enum dma_channel_transfer_size size, void *dst, const void *src,
                 uint count) {
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, size);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, true);
    dma_channel_configure(ch, &c, dst, src, count, true);
    dma_channel_wait_for_finish_blocking(ch);
}

static void test_copies(uint ch) {
    copy(ch, DMA_SIZE_8, dst8, src8, N);
    printf("copy8 %s\n", memcmp(dst8, src8, sizeof src8) ? "BAD" : "ok");
    copy(ch, DMA_SIZE_16, dst16, src16, N);
    printf("copy16 %s\n", memcmp(dst16, src16, sizeof src16) ? "BAD" : "ok");
    copy(ch, DMA_SIZE_32, dst32, src32, N);
    printf("copy32 %s\n", memcmp(dst32, src32, sizeof src32) ? "BAD" : "ok");
    printf("after: busy=%d count=%u\n", dma_channel_is_busy(ch),
           (unsigned) dma_hw->ch[ch].transfer_count);
}

static void test_irq(uint ch) {
    memset(dst32, 0, sizeof dst32);
    // The polled copies left the channel's raw flag set, as they do on
    // silicon: acknowledge it before routing it to an interrupt.
    dma_hw->intr = 1u << ch;
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq0);
    irq_set_enabled(DMA_IRQ_0, true);
    dma_channel_set_irq0_enabled(ch, true);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_write_increment(&c, true);
    dma_channel_configure(ch, &c, dst32, src32, N, true);
    while (!dma_irqs) tight_loop_contents();
    printf("irq copy %s irqs=%u busy=%d\n", memcmp(dst32, src32, sizeof src32) ? "BAD" : "ok",
           (unsigned) dma_irqs, dma_channel_is_busy(ch));
    dma_channel_set_irq0_enabled(ch, false);
}

static void test_chain(uint a, uint b) {
    dma_channel_config cb = dma_channel_get_default_config(b);
    channel_config_set_transfer_data_size(&cb, DMA_SIZE_32);
    channel_config_set_write_increment(&cb, true);
    dma_channel_configure(b, &cb, chain_dst + 16, chain_b, 16, false);

    dma_channel_config ca = dma_channel_get_default_config(a);
    channel_config_set_transfer_data_size(&ca, DMA_SIZE_32);
    channel_config_set_write_increment(&ca, true);
    channel_config_set_chain_to(&ca, b);
    dma_channel_configure(a, &ca, chain_dst, chain_a, 16, true);

    dma_channel_wait_for_finish_blocking(a);
    dma_channel_wait_for_finish_blocking(b);
    bool ok = !memcmp(chain_dst, chain_a, sizeof chain_a) &&
              !memcmp(chain_dst + 16, chain_b, sizeof chain_b);
    printf("chain %s\n", ok ? "ok" : "BAD");
}

static void test_sniffer(uint ch) {
    static const char check[] = "123456789";
    static uint8_t sink;
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    // In the configuration, because `dma_channel_configure` rewrites CTRL.
    channel_config_set_sniff_enable(&c, true);

    // CRC-32 as zlib computes it: reflected, seeded with ones, inverted.
    dma_sniffer_enable(ch, DMA_SNIFF_CTRL_CALC_VALUE_CRC32R, false);
    dma_sniffer_set_output_reverse_enabled(true);
    dma_sniffer_set_output_invert_enabled(true);
    dma_sniffer_set_data_accumulator(0xffffffffu);
    dma_channel_configure(ch, &c, &sink, check, 9, true);
    dma_channel_wait_for_finish_blocking(ch);
    printf("crc32 %08x\n", (unsigned) dma_sniffer_get_data_accumulator());

    // CRC-16-CCITT (XMODEM flavour: zero seed, MSB first).
    dma_sniffer_set_output_reverse_enabled(false);
    dma_sniffer_set_output_invert_enabled(false);
    dma_sniffer_enable(ch, DMA_SNIFF_CTRL_CALC_VALUE_CRC16, false);
    dma_sniffer_set_data_accumulator(0);
    dma_channel_configure(ch, &c, &sink, check, 9, true);
    dma_channel_wait_for_finish_blocking(ch);
    printf("crc16 %04x\n", (unsigned) dma_sniffer_get_data_accumulator());

    dma_sniffer_enable(ch, DMA_SNIFF_CTRL_CALC_VALUE_SUM, false);
    dma_sniffer_set_data_accumulator(0);
    dma_channel_configure(ch, &c, &sink, check, 9, true);
    dma_channel_wait_for_finish_blocking(ch);
    printf("sum %u\n", (unsigned) dma_sniffer_get_data_accumulator());
    dma_sniffer_disable();
}

static void test_uart(uint ch) {
    static const char text[] =
        "dma-uart: the quick brown fox jumps over the lazy dog 0123456789\r\n";
    stdio_flush();
    uart_tx_wait_blocking(uart0);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, DREQ_UART0_TX);
    dma_channel_configure(ch, &c, &uart0_hw->dr, text, sizeof text - 1, true);
    dma_channel_wait_for_finish_blocking(ch);
    uart_tx_wait_blocking(uart0);
    printf("uart tx finished\n");
}

static void test_timer(uint ch) {
    // clk_sys / 15000: 10 kHz at 150 MHz, so 50 transfers are 5 ms.
    dma_timer_set_fraction(0, 1, 15000);
    memset(dst32, 0, sizeof dst32);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, dma_get_timer_dreq(0));
    uint32_t t0 = time_us_32();
    dma_channel_configure(ch, &c, dst32, src32, 50, true);
    sleep_ms(2);
    uint32_t midway = dma_hw->ch[ch].transfer_count;
    dma_channel_wait_for_finish_blocking(ch);
    uint32_t us = time_us_32() - t0;
    printf("timer-paced %s us=%u midway=%u\n", memcmp(dst32, src32, 50 * 4) ? "BAD" : "ok",
           (unsigned) us, (unsigned) midway);
}

static void test_pwm(void) {
    // GP2 is PWM slice 1, channel A.
    gpio_set_function(2, GPIO_FUNC_PWM);
    pwm_slice = pwm_gpio_to_slice_num(2);
    // 150 MHz / 100 / 15000 = 100 Hz.
    pwm_set_clkdiv_int_frac4(pwm_slice, 100, 0);
    pwm_set_wrap(pwm_slice, 14999);
    pwm_set_chan_level(pwm_slice, PWM_CHAN_A, 7500);
    pwm_clear_irq(pwm_slice);
    pwm_set_irq_enabled(pwm_slice, true);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), pwm_irq);
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);
    pwm_set_enabled(pwm_slice, true);
    uint32_t t0 = time_us_32();
    sleep_ms(105);
    uint32_t wraps = pwm_wraps;
    uint16_t ctr = pwm_get_counter(pwm_slice);
    uint32_t us = time_us_32() - t0;
    pwm_set_enabled(pwm_slice, false);
    pwm_set_irq_enabled(pwm_slice, false);
    // 5 ms into the eleventh period: about half of 15000, and `us` says
    // how far past exactly.
    printf("pwm slice=%u wraps=%u ctr=%u us=%u\n", pwm_slice, (unsigned) wraps, ctr, (unsigned) us);

    // Phase-correct halves the rate.
    pwm_wraps = 0;
    pwm_set_counter(pwm_slice, 0);
    pwm_set_phase_correct(pwm_slice, true);
    pwm_clear_irq(pwm_slice);
    pwm_set_irq_enabled(pwm_slice, true);
    pwm_set_enabled(pwm_slice, true);
    sleep_ms(105);
    wraps = pwm_wraps;
    pwm_set_enabled(pwm_slice, false);
    pwm_set_irq_enabled(pwm_slice, false);
    printf("pwm phase-correct wraps=%u\n", (unsigned) wraps);
}

// The DMA paced by DREQ_PWM_WRAPn, the SDK's way of giving a PWM a new
// level every period: a table of compare values, one word written to the
// slice's CC register per wrap.
static void test_pwm_dma(uint ch) {
    static uint32_t levels[20];
    for (uint i = 0; i < 20; i++) levels[i] = 500 * (i + 1);
    pwm_set_phase_correct(pwm_slice, false);
    pwm_set_counter(pwm_slice, 0);
    // 150 MHz / 1 / 15000 = 10 kHz.
    pwm_set_clkdiv_int_frac4(pwm_slice, 1, 0);
    pwm_set_wrap(pwm_slice, 14999);
    pwm_set_chan_level(pwm_slice, PWM_CHAN_A, 0);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, pwm_get_dreq(pwm_slice));
    dma_channel_configure(ch, &c, &pwm_hw->slice[pwm_slice].cc, levels, 20, true);
    pwm_wraps = 0;
    pwm_clear_irq(pwm_slice);
    pwm_set_irq_enabled(pwm_slice, true);
    // Nothing moves before the slice runs: a request is a wrap.
    busy_wait_us(500);
    uint32_t before = 20 - dma_channel_hw_addr(ch)->transfer_count;
    uint32_t t0 = time_us_32();
    pwm_set_enabled(pwm_slice, true);
    dma_channel_wait_for_finish_blocking(ch);
    uint32_t us = time_us_32() - t0;
    // A tenth of a period on, the wrap that made the last transfer has
    // had its interrupt and the next has not come.
    busy_wait_us(10);
    uint32_t wraps = pwm_wraps;
    uint32_t cc = pwm_hw->slice[pwm_slice].cc;
    pwm_set_enabled(pwm_slice, false);
    pwm_set_irq_enabled(pwm_slice, false);
    printf("pwm dma before=%u transfers=20 wraps=%u cc=%u us=%u\n", (unsigned) before,
           (unsigned) wraps, (unsigned) cc, (unsigned) us);
}

static void test_adc(uint ch) {
    static uint16_t samples[32];
    adc_init();
    adc_gpio_init(26);
    adc_gpio_init(27);
    adc_select_input(0);
    printf("adc0 %u\n", adc_read());
    adc_select_input(1);
    printf("adc1 %u\n", adc_read());
    adc_set_temp_sensor_enabled(true);
    adc_select_input(4);
    printf("adc temp %u\n", adc_read());

    // Free-running, channels 0 and 1 in turn, 100 kS/s, into the FIFO and
    // out of it by DMA.
    adc_select_input(0);
    adc_set_round_robin(0x3);
    adc_fifo_setup(true, true, 1, false, false);
    adc_hw->div = 479u << ADC_DIV_INT_LSB;
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    dma_channel_configure(ch, &c, samples, &adc_hw->fifo, 32, true);
    uint32_t t0 = time_us_32();
    adc_run(true);
    dma_channel_wait_for_finish_blocking(ch);
    uint32_t us = time_us_32() - t0;
    adc_run(false);
    bool over = adc_hw->fcs & ADC_FCS_OVER_BITS;
    adc_fifo_drain();
    bool ok = true;
    for (uint i = 0; i < 32; i++) ok = ok && samples[i] == samples[i & 1];
    printf("adc capture %s s0=%u s1=%u us=%u over=%d\n", ok ? "ok" : "BAD", samples[0],
           samples[1], (unsigned) us, over);
}

int main(void) {
    stdio_init_all();
    printf("rp2350: dma pwm adc\n");
    fill();
    uint a = dma_claim_unused_channel(true);
    uint b = dma_claim_unused_channel(true);
    test_copies(a);
    test_irq(a);
    test_chain(a, b);
    test_sniffer(a);
    test_uart(a);
    test_timer(a);
    test_pwm();
    test_pwm_dma(a);
    test_adc(b);
    printf("done\n");
    for (;;) tight_loop_contents();
}
