// How long pico-sdk's waits really take, measured with the system timer:
// `sleep_ms`, `sleep_us` and `busy_wait_us` of several lengths, and how late
// an alarm's callback runs — alone, and with other interrupts and the other
// core at work. On hardware a sleep returns within microseconds of its
// target whatever else is going on; tests/rp2350_timing.rs asserts that.
//
// Nothing is printed while a set is being measured: the results are kept
// and printed afterwards, so the UART is not part of what is timed.
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

// --- the measurements ------------------------------------------------------

static const uint16_t SLEEP_MS[] = {1, 10, 105};
static const uint16_t SLEEP_US[] = {50, 500, 2500, 12345};
static const uint16_t BUSY_US[] = {10, 500, 2500};
static const uint16_t ALARM_US[] = {100, 1000, 10000};

static volatile uint64_t alarm_ran_at;

static int64_t alarm_cb(alarm_id_t id, void *user_data) {
    (void) id;
    (void) user_data;
    alarm_ran_at = time_us_64();
    return 0;
}

// One set, labelled `tag`: every wait's length and what the timer says it
// took, then each alarm's delay and how long after its target the callback
// read the time.
static void measure(const char *tag) {
    uint32_t ms[count_of(SLEEP_MS)], us[count_of(SLEEP_US)], busy[count_of(BUSY_US)];
    uint32_t late[2][count_of(ALARM_US)];

    for (uint i = 0; i < count_of(SLEEP_MS); i++) {
        uint64_t t0 = time_us_64();
        sleep_ms(SLEEP_MS[i]);
        ms[i] = (uint32_t) (time_us_64() - t0);
    }
    for (uint i = 0; i < count_of(SLEEP_US); i++) {
        uint64_t t0 = time_us_64();
        sleep_us(SLEEP_US[i]);
        us[i] = (uint32_t) (time_us_64() - t0);
    }
    for (uint i = 0; i < count_of(BUSY_US); i++) {
        uint64_t t0 = time_us_64();
        busy_wait_us(BUSY_US[i]);
        busy[i] = (uint32_t) (time_us_64() - t0);
    }
    // An alarm, waited for asleep and then in a loop.
    for (uint how = 0; how < 2; how++) {
        for (uint i = 0; i < count_of(ALARM_US); i++) {
            absolute_time_t target = make_timeout_time_us(ALARM_US[i]);
            alarm_ran_at = 0;
            add_alarm_at(target, alarm_cb, NULL, true);
            while (!alarm_ran_at) {
                if (how == 0) __wfi();
            }
            late[how][i] = (uint32_t) (alarm_ran_at - to_us_since_boot(target));
        }
    }

    for (uint i = 0; i < count_of(SLEEP_MS); i++)
        printf("%s sleep_ms %u %u\n", tag, SLEEP_MS[i], (unsigned) ms[i]);
    for (uint i = 0; i < count_of(SLEEP_US); i++)
        printf("%s sleep_us %u %u\n", tag, SLEEP_US[i], (unsigned) us[i]);
    for (uint i = 0; i < count_of(BUSY_US); i++)
        printf("%s busy_wait_us %u %u\n", tag, BUSY_US[i], (unsigned) busy[i]);
    for (uint i = 0; i < count_of(ALARM_US); i++)
        printf("%s alarm-wfi %u %u\n", tag, ALARM_US[i], (unsigned) late[0][i]);
    for (uint i = 0; i < count_of(ALARM_US); i++)
        printf("%s alarm-spin %u %u\n", tag, ALARM_US[i], (unsigned) late[1][i]);
}

// --- what else is going on -------------------------------------------------

static volatile uint32_t repeats;

static bool repeating_cb(repeating_timer_t *rt) {
    (void) rt;
    repeats++;
    return true;
}

static uint pwm_slice;
static volatile uint32_t pwm_wraps;

static void pwm_irq(void) {
    pwm_clear_irq(pwm_slice);
    pwm_wraps++;
}

// A wrap interrupt every 150 MHz / `div` / 15000.
static void pwm_start(uint div) {
    pwm_wraps = 0;
    pwm_set_clkdiv_int_frac4(pwm_slice, div, 0);
    pwm_set_wrap(pwm_slice, 14999);
    pwm_set_counter(pwm_slice, 0);
    pwm_clear_irq(pwm_slice);
    pwm_set_irq_enabled(pwm_slice, true);
    pwm_set_enabled(pwm_slice, true);
}

static void pwm_stop(void) {
    pwm_set_enabled(pwm_slice, false);
    pwm_set_irq_enabled(pwm_slice, false);
    pwm_clear_irq(pwm_slice);
}

enum { CORE1_SPIN, CORE1_SLEEP };
static volatile uint32_t core1_mode = CORE1_SPIN;
static volatile uint32_t core1_spins, core1_sleeps, core1_worst;

// Core 1: a busy loop, or a loop of its own 700 µs sleeps, each measured
// the way core 0 measures its own.
static void core1_main(void) {
    for (;;) {
        if (core1_mode == CORE1_SPIN) {
            core1_spins++;
        } else {
            uint64_t t0 = time_us_64();
            sleep_us(700);
            uint32_t took = (uint32_t) (time_us_64() - t0);
            // An under-run would show as a very large excess.
            uint32_t over = took - 700;
            if (over > core1_worst) core1_worst = over;
            core1_sleeps++;
        }
    }
}

int main(void) {
    stdio_init_all();
    printf("rp2350: timing\n");

    measure("alone");

    repeating_timer_t rt;
    add_repeating_timer_us(-1000, repeating_cb, NULL, &rt);
    measure("repeating");
    cancel_repeating_timer(&rt);
    printf("repeating callbacks %u\n", (unsigned) repeats);

    // GP2 is PWM slice 1, channel A.
    pwm_slice = pwm_gpio_to_slice_num(2);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), pwm_irq);
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);
    pwm_start(100);
    measure("pwm100");
    pwm_stop();
    printf("pwm100 wraps %u\n", (unsigned) pwm_wraps);
    pwm_start(1);
    measure("pwm10k");
    pwm_stop();
    printf("pwm10k wraps %u\n", (unsigned) pwm_wraps);

    multicore_launch_core1(core1_main);
    measure("core1-spin");
    printf("core1 spins %u\n", (unsigned) core1_spins);
    core1_mode = CORE1_SLEEP;
    measure("core1-sleep");
    printf("core1 sleeps %u worst %u\n", (unsigned) core1_sleeps, (unsigned) core1_worst);

    printf("done\n");
    for (;;) {
        __wfi();
    }
}
