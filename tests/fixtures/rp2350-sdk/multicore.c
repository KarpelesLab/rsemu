// What one core does to the other, and how long it takes to get there, as
// pico-sdk firmware measures it with the system timer: core 1's own
// `sleep_us` (whose alarm lives in core 0's pool and comes back by `SEV`), a
// ping-pong through the inter-core FIFO, a `queue_t` with a blocking
// producer on one core and a blocking consumer on the other, a semaphore
// and a mutex handed from core 0 to a core 1 blocked on them, and
// `multicore_lockout_start_blocking`/`_end_blocking` with the victim asleep
// and spinning. On hardware each hand-off is a few microseconds;
// tests/rp2350_multicore.rs asserts what the board achieves.
//
// Nothing is printed while something is being measured.
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "pico/util/queue.h"

#define PINGS 500
#define ITEMS 2000
#define HANDOFFS 40
#define SLEEPS_EACH 25

enum { CMD_SLEEPS = 1, CMD_PING, CMD_QUEUE, CMD_SEM, CMD_MUTEX, CMD_VICTIM };

static const uint16_t SLEEP_US[] = {50, 700, 2500};

static semaphore_t sem;
static mutex_t mtx;
static queue_t queue;
static volatile uint64_t got_at;
static volatile uint32_t sleep_worst[count_of(SLEEP_US)];
static volatile uint32_t queue_sum;
static volatile bool spin;
static volatile uint32_t spins;

static void core1_main(void) {
    for (;;) {
        uint32_t cmd = multicore_fifo_pop_blocking();
        switch (cmd) {
            case CMD_SLEEPS:
                for (uint i = 0; i < count_of(SLEEP_US); i++) {
                    uint32_t worst = 0;
                    for (uint n = 0; n < SLEEPS_EACH; n++) {
                        uint64_t t0 = time_us_64();
                        sleep_us(SLEEP_US[i]);
                        // An under-run shows as a very large excess.
                        uint32_t over = (uint32_t) (time_us_64() - t0) - SLEEP_US[i];
                        if (over > worst) worst = over;
                    }
                    sleep_worst[i] = worst;
                }
                multicore_fifo_push_blocking(0);
                break;
            case CMD_PING:
                for (uint n = 0; n < PINGS; n++) {
                    multicore_fifo_push_blocking(multicore_fifo_pop_blocking() + 1);
                }
                break;
            case CMD_QUEUE: {
                uint32_t sum = 0, item;
                for (uint n = 0; n < ITEMS; n++) {
                    queue_remove_blocking(&queue, &item);
                    sum += item;
                }
                queue_sum = sum;
                multicore_fifo_push_blocking(0);
                break;
            }
            case CMD_SEM:
                sem_acquire_blocking(&sem);
                got_at = time_us_64();
                multicore_fifo_push_blocking(0);
                break;
            case CMD_MUTEX:
                mutex_enter_blocking(&mtx);
                got_at = time_us_64();
                mutex_exit(&mtx);
                multicore_fifo_push_blocking(0);
                break;
            case CMD_VICTIM:
                // Last, and for good: a lockout victim's FIFO interrupt
                // handler takes every word sent to this core, so from here
                // on core 0 says what it wants through `spin`.
                multicore_lockout_victim_init();
                multicore_fifo_push_blocking(0);
                for (;;) {
                    while (!spin) __wfe();
                    while (spin) spins++;
                }
        }
    }
}

// Core 1's sleeps, with core 0 waiting for them to finish as `how` says.
static void sleeps(const char *tag, bool busy) {
    multicore_fifo_push_blocking(CMD_SLEEPS);
    if (busy) {
        while (!multicore_fifo_rvalid()) tight_loop_contents();
    }
    multicore_fifo_pop_blocking();
    for (uint i = 0; i < count_of(SLEEP_US); i++)
        printf("core1 sleep_us %s %u worst %u\n", tag, SLEEP_US[i], (unsigned) sleep_worst[i]);
}

static void lockout(const char *tag) {
    uint64_t t0 = time_us_64();
    multicore_lockout_start_blocking();
    uint64_t t1 = time_us_64();
    multicore_lockout_end_blocking();
    uint64_t t2 = time_us_64();
    printf("lockout %s start %u end %u\n", tag, (unsigned) (t1 - t0), (unsigned) (t2 - t1));
}

int main(void) {
    stdio_init_all();
    printf("rp2350: multicore\n");
    sem_init(&sem, 0, 1);
    mutex_init(&mtx);
    queue_init(&queue, sizeof(uint32_t), 4);
    multicore_launch_core1(core1_main);

    sleeps("idle", false);
    sleeps("busy", true);

    // Ping-pong: each trip is two FIFO writes, two wake-ups and two reads.
    multicore_fifo_push_blocking(CMD_PING);
    uint32_t value = 0;
    uint64_t t0 = time_us_64();
    for (uint n = 0; n < PINGS; n++) {
        multicore_fifo_push_blocking(value);
        value = multicore_fifo_pop_blocking();
    }
    uint32_t took = (uint32_t) (time_us_64() - t0);
    printf("ping trips %u value %u total %u ns_per_trip %u\n", PINGS, (unsigned) value,
           (unsigned) took, (unsigned) ((uint64_t) took * 1000 / PINGS));

    // A queue of four, so both ends block and wake each other throughout.
    multicore_fifo_push_blocking(CMD_QUEUE);
    t0 = time_us_64();
    for (uint32_t n = 1; n <= ITEMS; n++) queue_add_blocking(&queue, &n);
    multicore_fifo_pop_blocking();
    took = (uint32_t) (time_us_64() - t0);
    printf("queue items %u sum %u total %u ns_per_item %u\n", ITEMS, (unsigned) queue_sum,
           (unsigned) took, (unsigned) ((uint64_t) took * 1000 / ITEMS));

    // A semaphore released to a core blocked on it: from the release to
    // the waiter reading the time.
    uint32_t worst = 0, best = UINT32_MAX;
    for (uint n = 0; n < HANDOFFS; n++) {
        multicore_fifo_push_blocking(CMD_SEM);
        sleep_us(150 + 37 * n);
        t0 = time_us_64();
        sem_release(&sem);
        multicore_fifo_pop_blocking();
        uint32_t late = (uint32_t) (got_at - t0);
        if (late > worst) worst = late;
        if (late < best) best = late;
    }
    printf("sem handoffs %u best %u worst %u\n", HANDOFFS, (unsigned) best, (unsigned) worst);

    // And a mutex, the same way.
    worst = 0, best = UINT32_MAX;
    for (uint n = 0; n < HANDOFFS; n++) {
        mutex_enter_blocking(&mtx);
        multicore_fifo_push_blocking(CMD_MUTEX);
        sleep_us(150 + 37 * n);
        t0 = time_us_64();
        mutex_exit(&mtx);
        multicore_fifo_pop_blocking();
        uint32_t late = (uint32_t) (got_at - t0);
        if (late > worst) worst = late;
        if (late < best) best = late;
    }
    printf("mutex handoffs %u best %u worst %u\n", HANDOFFS, (unsigned) best, (unsigned) worst);

    // Locking the other core out: it is interrupted through the FIFO and
    // answers through it.
    multicore_fifo_push_blocking(CMD_VICTIM);
    multicore_fifo_pop_blocking();
    sleep_us(200);
    lockout("asleep");
    spin = true;
    __sev();
    busy_wait_us(300);
    lockout("busy");
    spin = false;
    printf("core1 spins %u\n", (unsigned) spins);

    printf("done\n");
    for (;;) {
        __wfi();
    }
}
