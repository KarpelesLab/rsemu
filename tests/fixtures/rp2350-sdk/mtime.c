// The SIO's RISC-V platform timer, read and armed through pico-sdk's
// hardware_riscv_platform_timer on whichever pair of cores runs this, for
// tests/rp2350_mtime.rs and tests/rp2350_riscv_mtime.rs.
//
// runtime_init starts every tick generator, the RISCV one included, so the
// timer counts microseconds from boot. Everything is on UART0; the last line
// is `done`.

#include <stdio.h>

#include "hardware/irq.h"
#include "hardware/riscv_platform_timer.h"
#include "hardware/structs/sio.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/stdlib.h"

static volatile uint64_t fired_mtime;
static volatile uint64_t fired_us;
static volatile uint fired;

static void on_mtimecmp(void) {
    fired_mtime = riscv_timer_get_mtime();
    fired_us = time_us_64();
    fired++;
    // A level: move the comparator out of the way.
    riscv_timer_set_mtimecmp(~0ull);
}

int main(void) {
    stdio_init_all();
    printf("mtime\n");
    printf("ctrl=%lx\n", (unsigned long)sio_hw->mtime_ctrl);

    // It counts the 1 us tick: ten milliseconds by the system timer are ten
    // thousand counts.
    uint64_t m0 = riscv_timer_get_mtime();
    uint64_t t0 = time_us_64();
    busy_wait_us(10000);
    uint64_t m1 = riscv_timer_get_mtime();
    uint64_t t1 = time_us_64();
    printf("counted %u in %u us\n", (unsigned)(m1 - m0), (unsigned)(t1 - t0));

    // Disabled, it stands still; enabled again, it goes on from there.
    riscv_timer_set_enabled(false);
    uint64_t s0 = riscv_timer_get_mtime();
    busy_wait_us(1000);
    uint64_t s1 = riscv_timer_get_mtime();
    riscv_timer_set_enabled(true);
    busy_wait_us(1000);
    uint64_t s2 = riscv_timer_get_mtime();
    printf("stopped %u then %u\n", (unsigned)(s1 - s0), (unsigned)(s2 - s1));

    // Written, it counts on from the new value.
    riscv_timer_set_mtime(0x1234500000000ull);
    busy_wait_us(100);
    uint64_t w = riscv_timer_get_mtime();
    printf("set hi=%x lo>=100 %d\n", (unsigned)(w >> 32), (unsigned)(uint32_t)w >= 100);

    // The comparator, through SIO_IRQ_MTIMECMP on this core: 500 us ahead.
    irq_set_exclusive_handler(SIO_IRQ_MTIMECMP, on_mtimecmp);
    irq_set_enabled(SIO_IRQ_MTIMECMP, true);
    uint64_t target = riscv_timer_get_mtime() + 500;
    uint64_t armed_us = time_us_64();
    riscv_timer_set_mtimecmp(target);
    while (!fired)
        tight_loop_contents();
    printf("fired=%u late=%u after=%u us\n", fired, (unsigned)(fired_mtime - target),
           (unsigned)(fired_us - armed_us));

    // And from a sleep: the interrupt wakes the core.
    target = riscv_timer_get_mtime() + 2000;
    riscv_timer_set_mtimecmp(target);
    while (fired < 2)
        __wfi();
    printf("woke=%u late=%u\n", fired, (unsigned)(fired_mtime - target));
    irq_set_enabled(SIO_IRQ_MTIMECMP, false);
    printf("done\n");
    return 0;
}
