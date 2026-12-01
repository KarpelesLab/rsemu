// The firmware shapes benches/rp2350_realtime.rs times: what a program
// spends its life doing once it has started, one shape per executable
// (`PERF_SHAPE`, set in CMakeLists.txt). Each prints one line and then
// does its one thing for ever; nothing here is a test of behaviour.
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

#define SHAPE_SLEEP 1    // sleep_ms(10) in a loop, beside a 1 ms repeating timer
#define SHAPE_PWM 2      // asleep in WFI, woken at 10 kHz by a PWM wrap interrupt
#define SHAPE_BUSY 3     // busy_wait_us(1000) in a loop: a real loop on the timer
#define SHAPE_COMPUTE 4  // arithmetic flat out; core 1 never launched
#define SHAPE_PINGPONG 5 // a word round the inter-core FIFO for ever, both ends blocking
#define SHAPE_DUAL 6     // arithmetic flat out on both cores

static volatile uint32_t events;

#if PERF_SHAPE == SHAPE_SLEEP
static bool repeating_cb(repeating_timer_t *rt) {
    (void) rt;
    events++;
    return true;
}
#endif

#if PERF_SHAPE == SHAPE_PWM
static uint pwm_slice;

static void pwm_irq(void) {
    pwm_clear_irq(pwm_slice);
    events++;
}
#endif

#if PERF_SHAPE == SHAPE_COMPUTE || PERF_SHAPE == SHAPE_DUAL
// A xorshift and a multiply-accumulate: registers only, and a store every
// few thousand iterations so that the loop is plainly not idle.
static void compute(volatile uint32_t *out) {
    uint32_t x = 0x2545f491, acc = 0;
    for (;;) {
        for (uint i = 0; i < 4096; i++) {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            acc = acc * 31 + x;
        }
        *out = acc;
    }
}
#endif

#if PERF_SHAPE == SHAPE_PINGPONG
static void echo(void) {
    for (;;) {
        multicore_fifo_push_blocking(multicore_fifo_pop_blocking() + 1);
    }
}
#endif

#if PERF_SHAPE == SHAPE_DUAL
static volatile uint32_t events1;

static void compute1(void) {
    compute(&events1);
}
#endif

int main(void) {
    stdio_init_all();
    printf("rp2350: perf %d\n", PERF_SHAPE);

#if PERF_SHAPE == SHAPE_SLEEP
    repeating_timer_t rt;
    add_repeating_timer_us(-1000, repeating_cb, NULL, &rt);
    for (;;) {
        sleep_ms(10);
    }
#elif PERF_SHAPE == SHAPE_PWM
    // GP2 is PWM slice 1, channel A: a wrap every 150 MHz / 15000.
    pwm_slice = pwm_gpio_to_slice_num(2);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), pwm_irq);
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);
    pwm_set_clkdiv_int_frac4(pwm_slice, 1, 0);
    pwm_set_wrap(pwm_slice, 14999);
    pwm_clear_irq(pwm_slice);
    pwm_set_irq_enabled(pwm_slice, true);
    pwm_set_enabled(pwm_slice, true);
    for (;;) {
        __wfi();
    }
#elif PERF_SHAPE == SHAPE_BUSY
    for (;;) {
        busy_wait_us(1000);
        events++;
    }
#elif PERF_SHAPE == SHAPE_PINGPONG
    multicore_launch_core1(echo);
    uint32_t value = 0;
    for (;;) {
        multicore_fifo_push_blocking(value);
        value = multicore_fifo_pop_blocking();
        events = value;
    }
#elif PERF_SHAPE == SHAPE_DUAL
    multicore_launch_core1(compute1);
    compute(&events);
#else
    compute(&events);
#endif
}
