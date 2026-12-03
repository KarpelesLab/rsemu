// tests/rp2350_lowpower.rs: the DORMANT state and a powered-down switched
// core, as pico-sdk firmware reaches them.
//
// Pass 0 goes dormant three times and measures each sleep twice — with the
// always-on timer, which keeps counting, and with TIMER0, which stands still
// with the clock it counts:
//
//   1. on the crystal, until the test raises GPIO 6 (an edge);
//   2. on the crystal, until the always-on timer's alarm;
//   3. on the ring oscillator, until the test raises GPIO 7 (a level) — and
//      once more with the level still high, which must not sleep at all.
//
// Then it asks POWMAN to power the switched core down for 80 ms. Pass 1 is
// what boots when the alarm brings it back. It first asks for a power-down
// with a GPIO power-up source already standing — GPIO 9 pulled up, waking on
// high — which POWMAN ignores, then powers the core down again with SRAM1
// kept on and GPIO 8 rising as the only way back. Pass 2 is what boots then:
// a word left in SRAM1 is still there and one left in SRAM0 is not.
//
// The clock set-up before going dormant is the sequence of pico-extras'
// `sleep_run_from_dormant_source` (pico_sleep, BSD-3-Clause, Copyright (c)
// 2020 Raspberry Pi (Trading) Ltd.), written out here with the SDK's own
// calls so that the fixture needs nothing but pico-sdk.
//
// SPDX-License-Identifier: MIT

#include <stdio.h>

#include "pico/stdlib.h"

#include "hardware/clocks.h"
#include "hardware/pll.h"
#include "hardware/powman.h"
#include "hardware/structs/pads_bank0.h"
#include "hardware/structs/powman.h"
#include "hardware/structs/rosc.h"
#include "hardware/sync.h"
#include "hardware/xosc.h"
#include "pico/runtime_init.h"

#define PIN_EDGE 6
#define PIN_LEVEL 7
#define PIN_HELD 4
#define PIN_WAKE 8
#define PIN_STANDING 9

// Words in SRAM nothing else uses: the top of SRAM0 and of the main part
// of SRAM1, below the stacks in SRAM8/9.
#define SRAM0_WORD ((volatile uint32_t *)0x2003fff0)
#define SRAM1_WORD ((volatile uint32_t *)0x2007fff0)

static void quiesce(void) {
    stdio_flush();
    uart_default_tx_wait_blocking();
}

// Everything on one stoppable oscillator, and the PLLs off.
static void run_from(bool crystal) {
    uint hz = crystal ? XOSC_HZ : 11 * MHZ;
    clock_configure_undivided(clk_ref,
                              crystal ? CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC
                                      : CLOCKS_CLK_REF_CTRL_SRC_VALUE_ROSC_CLKSRC_PH,
                              0, hz);
    clock_configure_undivided(clk_sys, CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLK_REF, 0, hz);
    clock_stop(clk_adc);
    clock_stop(clk_usb);
    clock_stop(clk_hstx);
    clock_configure_undivided(clk_peri, 0, CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS, hz);
    pll_deinit(pll_sys);
    pll_deinit(pll_usb);
    setup_default_uart();
}

static void rosc_dormant(void) {
    rosc_hw->dormant = ROSC_DORMANT_VALUE_DORMANT;
    while (!(rosc_hw->status & ROSC_STATUS_STABLE_BITS)) tight_loop_contents();
}

static void wake_on(uint pin, uint32_t event) {
    gpio_init(pin);
    gpio_set_input_enabled(pin, true);
    gpio_set_dormant_irq_enabled(pin, event, true);
}

// One sleep, measured both ways.
static void measure(const char *what, void (*sleep)(void)) {
    printf("%s: sleeping\n", what);
    quiesce();
    uint64_t aon = powman_timer_get_ms();
    uint64_t us = time_us_64();
    sleep();
    us = time_us_64() - us;
    aon = powman_timer_get_ms() - aon;
    printf("%s: woke aon_ms=%lu timer_us=%lu\n", what, (unsigned long)aon, (unsigned long)us);
}

int main(void) {
    stdio_init_all();
    unsigned stage = powman_hw->scratch[0];
    powman_hw->scratch[0] = stage + 1;

    if (stage == 2) {
        // GPIO 8 powered the core back up.
        printf("stage 2: chip_reset=%08lx last_pwrup=%08lx sram0=%08lx sram1=%08lx\n",
               (unsigned long)powman_hw->chip_reset, (unsigned long)powman_hw->last_swcore_pwrup,
               (unsigned long)*SRAM0_WORD, (unsigned long)*SRAM1_WORD);
        puts("done");
        while (1) tight_loop_contents();
    }
    if (stage == 1) {
        // The alarm powered the core back up and the ROM booted us again.
        printf("stage 1: chip_reset=%08lx last_pwrup=%08lx state=%08lx slept_ms=%lu "
               "pad4=%03lx aon1=%08lx\n",
               (unsigned long)powman_hw->chip_reset, (unsigned long)powman_hw->last_swcore_pwrup,
               (unsigned long)powman_hw->state,
               (unsigned long)(powman_timer_get_ms() - powman_hw->scratch[2]),
               (unsigned long)pads_bank0_hw->io[PIN_HELD], (unsigned long)powman_hw->scratch[1]);

        powman_power_state sram1_only =
            powman_power_state_with_domain_on(POWMAN_POWER_STATE_NONE, POWMAN_POWER_DOMAIN_SRAM_BANK1);
        // A source that is already asking: the request is ignored.
        gpio_init(PIN_STANDING);
        gpio_pull_up(PIN_STANDING);
        powman_enable_gpio_wakeup(1, PIN_STANDING, false, true);
        int rc = powman_set_power_state(sram1_only);
        printf("standing: rc=%d req=%08lx\n", rc, (unsigned long)powman_hw->current_pwrup_req);
        powman_disable_gpio_wakeup(1);

        // Down with SRAM1 kept, and only a rising GPIO 8 to come back by.
        *SRAM0_WORD = 0x5a5a0000u;
        *SRAM1_WORD = 0x5a5a0001u;
        gpio_init(PIN_WAKE);
        powman_enable_gpio_wakeup(0, PIN_WAKE, true, true);
        printf("gpio: powering down\n");
        quiesce();
        rc = powman_set_power_state(sram1_only);
        if (rc != PICO_OK) printf("refused: %d\n", rc);
        while (1) __wfi();
    }

    // The always-on timer, on the oscillator that outlives the others.
    powman_timer_set_1khz_tick_source_lposc();
    powman_timer_set_ms(1000);
    powman_timer_start();

    run_from(true);
    wake_on(PIN_EDGE, IO_BANK0_DORMANT_WAKE_INTE0_GPIO0_EDGE_HIGH_BITS);
    measure("pin", xosc_dormant);
    gpio_acknowledge_irq(PIN_EDGE, IO_BANK0_DORMANT_WAKE_INTE0_GPIO0_EDGE_HIGH_BITS);
    gpio_set_dormant_irq_enabled(PIN_EDGE, IO_BANK0_DORMANT_WAKE_INTE0_GPIO0_EDGE_HIGH_BITS, false);

    powman_timer_enable_alarm_at_ms(powman_timer_get_ms() + 30);
    measure("alarm", xosc_dormant);
    powman_timer_disable_alarm();
    powman_clear_alarm();

    run_from(false);
    wake_on(PIN_LEVEL, IO_BANK0_DORMANT_WAKE_INTE0_GPIO0_LEVEL_HIGH_BITS);
    measure("level", rosc_dormant);
    // The level is still there: the oscillator must not stop.
    measure("again", rosc_dormant);
    gpio_set_dormant_irq_enabled(PIN_LEVEL, IO_BANK0_DORMANT_WAKE_INTE0_GPIO0_LEVEL_HIGH_BITS,
                                 false);

    // Back to the crystal and the PLLs.
    runtime_init_clocks();
    setup_default_uart();

    // Power the switched core down, a pin left driving high, for 80 ms.
    gpio_init(PIN_HELD);
    gpio_set_dir(PIN_HELD, GPIO_OUT);
    gpio_put(PIN_HELD, 1);
    powman_hw->scratch[1] = 0x5ca1ab1e;
    powman_hw->scratch[2] = (uint32_t)powman_timer_get_ms();
    powman_enable_alarm_wakeup_at_ms(powman_timer_get_ms() + 80);
    printf("powering down\n");
    quiesce();
    int rc = powman_set_power_state(POWMAN_POWER_STATE_NONE);
    if (rc != PICO_OK) printf("refused: %d\n", rc);
    while (1) __wfi();
}
