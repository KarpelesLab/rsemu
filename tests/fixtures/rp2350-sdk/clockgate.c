// tests/rp2350_clockgate.rs: the top-level clock gates and the SLEEP state
// (datasheet §6.5.1, §6.5.2), as pico-sdk firmware uses them.
//
// Three sleeps, each measured three ways — with TIMER0, with the always-on
// timer, and with a free-running PWM counter:
//
//   1. "timer": deep sleep with SLEEP_EN1 = CLK_REF_TICKS | CLK_SYS_TIMER0,
//      woken by a TIMER0 alarm 20 ms on. The timer counts through it; the
//      PWM, whose gate is closed, stands still.
//   2. "aon": deep sleep with SLEEP_EN0 = CLK_REF_POWMAN and SLEEP_EN1 = 0,
//      woken by the always-on timer's alarm 30 ms on. TIMER0 and the PWM
//      stand still.
//   3. "light": the same gates and the same alarm, but a plain `wfi` without
//      deep sleep: the chip never enters SLEEP and everything counts.
//
// The gate settings and the deep-sleep enables are those of pico-extras'
// `sleep_goto_sleep_for`, `sleep_goto_sleep_until` and `processor_deep_sleep`
// (pico_sleep, BSD-3-Clause, Copyright (c) 2020 Raspberry Pi (Trading)
// Ltd.), written out here with the SDK's own calls so that the fixture needs
// nothing but pico-sdk.
//
// SPDX-License-Identifier: MIT

#include <stdio.h>

#include "pico/stdlib.h"

#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/powman.h"
#include "hardware/pwm.h"
#include "hardware/structs/clocks.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#ifndef __riscv
#include "hardware/structs/scb.h"
#endif

#define PWM_SLICE 0

static volatile bool woke;

static void quiesce(void) {
    stdio_flush();
    uart_default_tx_wait_blocking();
}

// pico-extras' processor_deep_sleep, and its undoing.
static void deep_sleep(bool on) {
#ifdef __riscv
    // msleep: POWERDOWN, and DEEPSLEEP on core 0.
    uint32_t bits = 0x3;
    if (on) {
        asm volatile("csrs 0xbf0, %0" : : "r"(bits));
    } else {
        asm volatile("csrc 0xbf0, %0" : : "r"(bits));
    }
#else
    if (on) {
        scb_hw->scr |= M33_SCR_SLEEPDEEP_BITS;
    } else {
        scb_hw->scr &= ~M33_SCR_SLEEPDEEP_BITS;
    }
#endif
}

static int64_t timer_woke(alarm_id_t id, void *data) {
    (void)id;
    (void)data;
    woke = true;
    return 0;
}

static void aon_woke(void) {
    powman_timer_disable_alarm();
    powman_clear_alarm();
    woke = true;
}

static void report(const char *what, uint64_t us, uint64_t aon, uint16_t pwm0) {
    uint16_t pwm = (uint16_t)(pwm_get_counter(PWM_SLICE) - pwm0);
    printf("%s: woke us=%lu aon_ms=%lu pwm=%u\n", what, (unsigned long)us, (unsigned long)aon,
           pwm);
}

static void sleep_once(const char *what, bool deep, bool on_aon, uint32_t en0, uint32_t en1) {
    clocks_hw->sleep_en0 = en0;
    clocks_hw->sleep_en1 = en1;
    printf("%s: sleeping\n", what);
    quiesce();
    woke = false;
    uint64_t us = time_us_64();
    uint64_t aon = powman_timer_get_ms();
    uint16_t pwm0 = pwm_get_counter(PWM_SLICE);
    if (on_aon) {
        powman_timer_enable_alarm_at_ms(powman_timer_get_ms() + 30);
    } else {
        add_alarm_in_ms(20, timer_woke, NULL, false);
    }
    deep_sleep(deep);
    while (!woke) __wfi();
    deep_sleep(false);
    us = time_us_64() - us;
    aon = powman_timer_get_ms() - aon;
    clocks_hw->sleep_en0 = ~0u;
    clocks_hw->sleep_en1 = ~0u;
    report(what, us, aon, pwm0);
}

int main(void) {
    stdio_init_all();

    powman_timer_set_1khz_tick_source_lposc();
    powman_timer_set_ms(0);
    powman_timer_start();
    irq_set_exclusive_handler(POWMAN_IRQ_TIMER, aon_woke);
    irq_set_enabled(POWMAN_IRQ_TIMER, true);

    // A free-running counter on clk_sys / 255: about 590 counts a
    // millisecond, a wrap every 111 ms.
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&config, 255);
    pwm_config_set_wrap(&config, 0xffff);
    pwm_init(PWM_SLICE, &config, true);

    printf("awake: enabled0=%08lx enabled1=%08lx\n", (unsigned long)clocks_hw->enabled0,
           (unsigned long)clocks_hw->enabled1);

    sleep_once("timer", true, false, 0,
               CLOCKS_SLEEP_EN1_CLK_REF_TICKS_BITS | CLOCKS_SLEEP_EN1_CLK_SYS_TIMER0_BITS);
    sleep_once("aon", true, true, CLOCKS_SLEEP_EN0_CLK_REF_POWMAN_BITS, 0);
    sleep_once("light", false, true, CLOCKS_SLEEP_EN0_CLK_REF_POWMAN_BITS, 0);
    puts("done");
    while (1) tight_loop_contents();
}
