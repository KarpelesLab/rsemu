// tests/rp2350_reboot.rs: every kind of reset the chip can give itself, and
// what each one leaves behind.
//
// The program is a state machine whose state is POWMAN's SCRATCH0 — the one
// place nothing short of a power-on clears (datasheet §7.3.1) — and each
// pass prints what it finds before arranging the next reset:
//
//   0  power-on                     -> watchdog_enable(), left to time out
//   1  watchdog timeout             -> watchdog_reboot()
//   2  forced watchdog reboot       -> a watchdog event that selects only the
//                                      SIO stage and the PWM block, under
//                                      which this code keeps running; then a
//                                      full reboot with one pad isolated
//   3  ... the pads after it        -> a chip-level reset (POWMAN.WDSEL.RSM)
//   4  ... which clears the scratch -> one that resets the switched core
//   5  ... which isolates the pads  -> watchdog_reboot(), for a reason to lose
//   6  ... and on Arm               -> SYSRESETREQ on this core alone
//   7  REASON cleared by it
//
// SPDX-License-Identifier: MIT

#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/structs/clocks.h"
#include "hardware/structs/pads_bank0.h"
#include "hardware/structs/powman.h"
#include "hardware/structs/psm.h"
#include "hardware/structs/resets.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/watchdog.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#ifndef __riscv
#include "hardware/structs/scb.h"
#endif

#define POWMAN_KEY 0x5afe0000u
// Driven high and left transparent, and driven high and then isolated.
#define PIN_OPEN 4
#define PIN_LATCHED 5

static void quiesce(void) {
    stdio_flush();
    uart_default_tx_wait_blocking();
}

static void report(unsigned stage) {
    printf("stage %u: reason=%lu wd=%d wden=%d wdscr0=%08lx aon1=%08lx chip_reset=%08lx "
           "psm_wdsel=%08lx resets_wdsel=%08lx pad4=%03lx pad5=%03lx\n",
           stage, (unsigned long)watchdog_hw->reason, watchdog_caused_reboot(),
           watchdog_enable_caused_reboot(), (unsigned long)watchdog_hw->scratch[0],
           (unsigned long)powman_hw->scratch[1], (unsigned long)powman_hw->chip_reset,
           (unsigned long)psm_hw->wdsel, (unsigned long)resets_hw->wdsel,
           (unsigned long)pads_bank0_hw->io[PIN_OPEN],
           (unsigned long)pads_bank0_hw->io[PIN_LATCHED]);
}

static void drive_high(unsigned pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 1);
}

// A watchdog event that restarts one system stage and one subsystem, and
// nothing this code is running on.
static void subset(void) {
    drive_high(PIN_OPEN);
    drive_high(PIN_LATCHED);
    hw_set_bits(&pads_bank0_hw->io[PIN_LATCHED], PADS_BANK0_GPIO0_ISO_BITS);
    pwm_set_wrap(0, 0x1234);
    watchdog_hw->scratch[0] = 0x22220000;

    uint32_t clk_sys = clocks_hw->clk[clk_sys].ctrl;
    uint32_t resets = resets_hw->reset;
    uint32_t before = time_us_32();
    printf("before: sio_out=%08lx sio_oe=%08lx pwm_top=%04lx pin4=%d pin5=%d\n",
           (unsigned long)sio_hw->gpio_out, (unsigned long)sio_hw->gpio_oe,
           (unsigned long)pwm_hw->slice[0].top, gpio_get(PIN_OPEN), gpio_get(PIN_LATCHED));
    quiesce();

    psm_hw->wdsel = PSM_WDSEL_SIO_BITS;
    resets_hw->wdsel = RESETS_WDSEL_PWM_BITS;
    hw_set_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_TRIGGER_BITS);

    // Still here.
    uint32_t after = time_us_32();
    printf("subset: reason=%lu sio_out=%08lx sio_oe=%08lx pwm_top=%04lx pin4=%d pin5=%d\n",
           (unsigned long)watchdog_hw->reason, (unsigned long)sio_hw->gpio_out,
           (unsigned long)sio_hw->gpio_oe, (unsigned long)pwm_hw->slice[0].top,
           gpio_get(PIN_OPEN), gpio_get(PIN_LATCHED));
    printf("subset: resets_new=%08lx clk_sys_same=%d timer_ran=%d wdscr0=%08lx wd_ctrl=%08lx\n",
           (unsigned long)(resets_hw->reset ^ resets), clocks_hw->clk[clk_sys].ctrl == clk_sys,
           after - before < 100000u, (unsigned long)watchdog_hw->scratch[0],
           (unsigned long)watchdog_hw->ctrl);
    resets_hw->wdsel = 0;
}

int main(void) {
    stdio_init_all();
    unsigned stage = powman_hw->scratch[0];
    report(stage);
    powman_hw->scratch[0] = stage + 1;

    switch (stage) {
    case 0:
        watchdog_hw->scratch[0] = 0x11110000;
        powman_hw->scratch[1] = 0xaa55aa55;
        quiesce();
        watchdog_enable(20, false);
        break;
    case 1:
        quiesce();
        watchdog_reboot(0, 0, 0);
        break;
    case 2:
        subset();
        quiesce();
        watchdog_reboot(0, 0, 0);
        break;
    case 3:
        watchdog_hw->scratch[0] = 0x33330000;
        powman_hw->wdsel = POWMAN_KEY | POWMAN_WDSEL_RESET_RSM_BITS;
        quiesce();
        watchdog_reboot(0, 0, 0);
        break;
    case 4:
        // PIN_LATCHED has been isolated, and high, all along. Drive the other
        // one again: the switched core's reset is what isolates it.
        drive_high(PIN_OPEN);
        powman_hw->wdsel = POWMAN_KEY | POWMAN_WDSEL_RESET_SWCORE_BITS;
        quiesce();
        watchdog_reboot(0, 0, 0);
        break;
    case 5:
        powman_hw->wdsel = POWMAN_KEY;
        quiesce();
        watchdog_reboot(0, 0, 0);
        break;
#ifndef __riscv
    case 6:
        quiesce();
        // AIRCR: VECTKEY | SYSRESETREQ. This core only (datasheet, AIRCR).
        scb_hw->aircr = 0x05fa0004;
        break;
#endif
    default:
        puts("done");
        break;
    }
    while (1) tight_loop_contents();
}
