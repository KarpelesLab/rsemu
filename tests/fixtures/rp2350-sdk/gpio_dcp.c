// The two coprocessors a stock pico-sdk image uses without asking: the GPIO
// coprocessor (CP0) behind hardware_gpio's inline functions, and the
// double-precision coprocessor (CP4) behind every `double` operation.
//
// tests/rp2350_coproc.rs runs this, watches and drives the pins, and compares
// every bit pattern printed below with the host's own arithmetic. The operand
// tables here and there are the same lists; keep them in step.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "hardware/gpio.h"
#include "pico/stdlib.h"

// ---------------------------------------------------------------------------
// GPIO
// ---------------------------------------------------------------------------
// The test wires GP2 to GP3 and GP6 to GP12, and plays the outside world on
// GP10, which is on one net with GP11.
#define LOOP_OUT 2
#define LOOP_IN 3
#define GROUP (0xfu << 6) // GP6..GP9
#define HOST_IN 11
#define ECHO_IN 12

static void wait_for(bool level) {
    while (gpio_get(HOST_IN) != level) {
        tight_loop_contents();
    }
}

static void gpio_part(void) {
    gpio_init(LOOP_OUT);
    gpio_init(LOOP_IN);
    gpio_init(HOST_IN);
    gpio_init(ECHO_IN);
    gpio_init_mask(GROUP);

    gpio_set_dir(LOOP_OUT, GPIO_OUT);
    gpio_put(LOOP_OUT, 1);
    printf("loop 1 -> %d\n", gpio_get(LOOP_IN));
    gpio_put(LOOP_OUT, 0);
    printf("loop 0 -> %d\n", gpio_get(LOOP_IN));

    // GP6 and GP8 high.
    gpio_set_dir_masked(GROUP, GROUP);
    gpio_put_masked(GROUP, 0x5u << 6);
    printf("A in %08lx echo %d dir %d%d level %d%d\n", (unsigned long)(gpio_get_all() & (GROUP | 1u << ECHO_IN)),
           gpio_get(ECHO_IN), gpio_get_dir(6), gpio_get_dir(ECHO_IN), gpio_get_out_level(6), gpio_get_out_level(7));
    wait_for(true);

    // Toggle all four, then GP6 up and GP9 down: GP6 and GP7 high.
    gpio_xor_mask(GROUP);
    gpio_set_mask(1u << 6);
    gpio_clr_mask(1u << 9);
    printf("B in %08lx echo %d host %d\n", (unsigned long)(gpio_get_all() & (GROUP | 1u << ECHO_IN)), gpio_get(ECHO_IN),
           gpio_get(HOST_IN));
    wait_for(false);

    // GP7 back to an input (its pad pulls it low), GP9 high through the
    // 64-bit forms, and the loop pin through them too.
    gpio_set_dir_in_masked(1u << 7);
    gpio_set_mask64(1ull << 9);
    gpio_put_masked64(1ull << LOOP_OUT, 1ull << LOOP_OUT);
    uint64_t all = gpio_get_all64();
    printf("C in %08lx loop %d host %d dir %d%d\n", (unsigned long)(all & (GROUP | 1u << ECHO_IN | 1u << LOOP_IN)),
           gpio_get(LOOP_IN), gpio_get(HOST_IN), gpio_is_dir_out(7), gpio_is_dir_out(9));
    wait_for(true);
    gpio_set_dir_out_masked(1u << 7);
    gpio_put(7, 1);
    gpio_put(6, 0);
    printf("D in %08lx\n", (unsigned long)(gpio_get_all() & (GROUP | 1u << ECHO_IN)));
}

// ---------------------------------------------------------------------------
// Doubles
// ---------------------------------------------------------------------------
static double d(uint64_t bits) {
    double x;
    memcpy(&x, &bits, sizeof x);
    return x;
}

static uint64_t b(double x) {
    uint64_t bits;
    memcpy(&bits, &x, sizeof bits);
    return bits;
}

static void hex64(uint64_t v) {
    printf(" %08lx%08lx", (unsigned long)(v >> 32), (unsigned long)v);
}

// Every pairing of these goes through add, subtract, multiply, divide and
// the comparisons.
static const uint64_t operands[] = {
    0x0000000000000000ull, // 0
    0x8000000000000000ull, // -0
    0x3ff0000000000000ull, // 1
    0xbff8000000000000ull, // -1.5
    0x4008000000000000ull, // 3
    0x3fb999999999999aull, // 0.1
    0x3ff0000000000001ull, // 1 + ulp
    0x3fefffffffffffffull, // 1 - ulp/2
    0x419d6f34547e6b75ull, // 123456789.12345679
    0xbefa36e2eb1c432dull, // -2.5e-5
    0x7fefffffffffffffull, // DBL_MAX
    0x7fe1ccf385ebc8a0ull, // 1e308
    0x0010000000000000ull, // DBL_MIN
    0x80159283b3d6b1c5ull, // -3e-308
    0x0000000000000001ull, // the smallest denormal
    0x000fffffffffffffull, // the largest
    0x7ff0000000000000ull, // inf
    0xfff0000000000000ull, // -inf
    0x7ff8000000000000ull, // nan
    0x4340000000000001ull, // 2^53 + 2
    0x3ca0000000000000ull, // 2^-53
    0xc01c000000000000ull, // -7
};
#define OPERANDS (sizeof operands / sizeof operands[0])

// Every triple of these goes through fma.
static const uint64_t fma_operands[] = {
    0x3ff8000000000000ull, // 1.5
    0xc008000000000000ull, // -3
    0x3fb999999999999aull, // 0.1
    0x3ff0000000000001ull, // 1 + ulp
    0xbfefffffffffffffull, // -(1 - ulp/2)
    0x4341c37937e08000ull, // 1e16
    0xbc9cd2b297d889bcull, // -1e-16
    0x0000000000000000ull, // 0
    0x7ff0000000000000ull, // inf
};
#define FMA_OPERANDS (sizeof fma_operands / sizeof fma_operands[0])

// Values converted to the integer types and to float, and square-rooted.
static const uint64_t unary[] = {
    0x0000000000000000ull, // 0
    0x8000000000000000ull, // -0
    0x3ff0000000000000ull, // 1
    0x4000000000000000ull, // 2
    0x4010000000000000ull, // 4
    0x3fe0000000000000ull, // 0.5
    0xbfe0000000000000ull, // -0.5
    0x3fefffffffffffffull, // just under 1
    0x4002666666666666ull, // 2.3
    0xc002666666666666ull, // -2.3
    0x4004000000000000ull, // 2.5
    0x400c000000000000ull, // 3.5
    0x41dfffffffc00000ull, // INT_MAX
    0x41dfffffffe00000ull, // INT_MAX + 0.5
    0x41e0000000000000ull, // 2^31
    0xc1e0000000000000ull, // INT_MIN
    0xc1e0000000200000ull, // INT_MIN - 1
    0x41efffffffe00000ull, // UINT_MAX
    0x41f0000000000000ull, // 2^32
    0x42a0000000000000ull, // 2^43
    0x43dfffffffffffffull, // just under 2^63
    0xc3d0000000000001ull, // just past -2^62
    0x43e0000000000000ull, // 2^63
    0x43f0000000000000ull, // 2^64
    0x47efffffe0000000ull, // FLT_MAX
    0x47effffff0000000ull, // half way from FLT_MAX to infinity
    0x3ff0000010000000ull, // a tie between two floats: to even
    0x3ff0000030000000ull, // and the other way
    0x380fffffc0000000ull, // just under FLT_MIN
    0x3810000000000000ull, // FLT_MIN
    0x419d6f34547e6b75ull, // 123456789.12345679
    0x7fefffffffffffffull, // DBL_MAX
    0x0010000000000000ull, // DBL_MIN
    0x000fffffffffffffull, // a denormal
    0x7ff0000000000000ull, // inf
    0xfff0000000000000ull, // -inf
    0x7ff8000000000000ull, // nan
};
#define UNARY (sizeof unary / sizeof unary[0])

static const int64_t integers[] = {
    0,
    1,
    -1,
    2147483647ll,
    -2147483648ll,
    123456789ll,
    -987654321ll,
    4294967295ll,
    16777217ll,
    9007199254740993ll,   // 2^53 + 1: a tie
    9007199254740995ll,   // 2^53 + 3: the other way
    -9007199254740993ll,
    9223372036854775807ll,
    (-9223372036854775807ll - 1),
    1152921504606846977ll, // 2^60 + 1
    -4611686018427387905ll,
};
#define INTEGERS (sizeof integers / sizeof integers[0])

static const uint32_t singles[] = {
    0x00000000u, 0x80000000u, 0x3f800000u, 0xc0490fdbu, 0x7f7fffffu, 0x00800000u,
    0x3dcccccdu, 0x7f800000u, 0xff800000u, 0x7fc00000u, 0x4b800001u, 0x33800000u,
};
#define SINGLES (sizeof singles / sizeof singles[0])

static void double_part(void) {
    for (unsigned i = 0; i < OPERANDS; i++) {
        for (unsigned j = 0; j < OPERANDS; j++) {
            volatile double x = d(operands[i]), y = d(operands[j]);
            unsigned cmp = (x < y) | (x <= y) << 1 | (x == y) << 2 | (x >= y) << 3 | (x > y) << 4 | (x != y) << 5 |
                           (unsigned)__builtin_isunordered(x, y) << 6;
            printf("b %u %u", i, j);
            hex64(b(x + y));
            hex64(b(x - y));
            hex64(b(x * y));
            hex64(b(x / y));
            printf(" %02x\n", cmp);
        }
    }
    for (unsigned i = 0; i < FMA_OPERANDS; i++) {
        for (unsigned j = 0; j < FMA_OPERANDS; j++) {
            printf("f %u %u", i, j);
            for (unsigned k = 0; k < FMA_OPERANDS; k++) {
                volatile double x = d(fma_operands[i]), y = d(fma_operands[j]), z = d(fma_operands[k]);
                hex64(b(fma(x, y, z)));
            }
            printf("\n");
        }
    }
    for (unsigned i = 0; i < UNARY; i++) {
        volatile double x = d(unary[i]);
        volatile float f = (float)x;
        uint32_t fbits;
        float fv = f;
        memcpy(&fbits, &fv, sizeof fbits);
        printf("u %u", i);
        hex64(b(sqrt(x)));
        printf(" %08lx %08lx %08lx", (unsigned long)(uint32_t)(int32_t)x, (unsigned long)(uint32_t)x,
               (unsigned long)fbits);
        hex64((uint64_t)(int64_t)x);
        hex64((uint64_t)x);
        printf("\n");
    }
    for (unsigned i = 0; i < INTEGERS; i++) {
        volatile int64_t n = integers[i];
        volatile int32_t n32 = (int32_t)n;
        volatile uint32_t u32 = (uint32_t)n;
        volatile uint64_t u64 = (uint64_t)n;
        printf("i %u", i);
        hex64(b((double)n32));
        hex64(b((double)u32));
        hex64(b((double)n));
        hex64(b((double)u64));
        printf("\n");
    }
    for (unsigned i = 0; i < SINGLES; i++) {
        float fv;
        memcpy(&fv, &singles[i], sizeof fv);
        volatile float f = fv;
        printf("s %u", i);
        hex64(b((double)f));
        printf("\n");
    }
    // printf's own double path: the digit generation is all DCP arithmetic.
    volatile double third = 1.0, three = 3.0, tenth = 0.1, fifth = 0.2;
    printf("p %.17g %.17g %.6f %e\n", third / three, tenth + fifth, sqrt(three), third / (three * 1e300));
}

int main(void) {
    stdio_init_all();
    printf("rp2350: gpio_dcp\n");
    gpio_part();
    double_part();
    printf("done\n");
    for (;;) {
        __asm volatile("wfi");
    }
}
