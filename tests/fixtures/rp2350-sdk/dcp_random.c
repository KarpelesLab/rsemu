// tests/rp2350_dcp_random.rs: a large pseudo-random corpus through pico-sdk's
// `double` routines — which on Arm are sequences of double-precision
// coprocessor instructions — folded into one hash per operation per chunk.
// The test regenerates the operands and computes the same hashes with the
// host's IEEE arithmetic.
//
// What is hashed is each result's bit pattern, with every NaN folded as one
// value (the payload of a generated NaN is not specified).

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#define CHUNKS 48
#define PER_CHUNK 2048

static uint64_t state = 0x9e3779b97f4a7c15ull;

// xorshift64.
static uint64_t next(void) {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
}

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

static uint64_t make(uint64_t sign, uint64_t exponent, uint64_t mantissa) {
    return sign << 63 | (exponent & 0x7ff) << 52 | (mantissa & 0x000fffffffffffffull);
}

static const uint64_t specials[16] = {
    0x0000000000000000ull, 0x8000000000000000ull, 0x7ff0000000000000ull, 0xfff0000000000000ull,
    0x7ff8000000000000ull, 0x0000000000000001ull, 0x000fffffffffffffull, 0x0010000000000000ull,
    0x0010000000000001ull, 0x7fefffffffffffffull, 0x3ff0000000000000ull, 0xbff0000000000000ull,
    0x3fefffffffffffffull, 0x3ff0000000000001ull, 0x4340000000000000ull, 0x433fffffffffffffull,
};

// An operand over the whole format: mostly mid-range, with the shapes that
// find rounding and range defects mixed in.
static uint64_t wide(void) {
    uint64_t r = next();
    uint64_t sign = r >> 63, kind = (r >> 56) & 15, e = (r >> 44) & 0x7ff, m = next();
    switch (kind) {
    case 0:
        return m; // anything at all
    case 1:
        return specials[e & 15];
    case 2:
        return make(sign, 1 + e % 70, m); // just above the denormals
    case 3:
        return make(sign, 0x7fe - e % 70, m); // just below overflow
    case 4:
        return make(sign, 0x3ff - 40 + e % 80, m & ~(~0ull >> (1 + (r & 31)))); // few bits: ties
    case 5:
        return make(sign, 0x3ff - 40 + e % 80, m | (~0ull >> (12 + (r & 31)))); // runs of ones
    case 6:
        return make(sign, 0x3ff + e % 64, m); // integers and near them
    default:
        return make(sign, 0x3ff - 60 + e % 120, m);
    }
}

// An operand whose products and sums stay well inside the normal range.
static uint64_t middle(void) {
    uint64_t r = next(), m = next();
    if (((r >> 56) & 7) == 0) m &= ~(~0ull >> (1 + (r & 31)));
    return make(r >> 63, 0x3ff - 100 + ((r >> 44) & 0x7ff) % 200, m);
}

static uint64_t fold(uint64_t h, uint64_t v) {
    for (int i = 0; i < 8; i++) {
        h ^= (v >> (8 * i)) & 0xff;
        h *= 0x100000001b3ull;
    }
    return h;
}

static uint64_t fold_double(uint64_t h, double x) {
    return fold(h, x != x ? 0x7ff8000000000000ull : b(x));
}

enum { ADD, SUB, MUL, DIV, SQRT, FMA, CMP, TO_INT, TO_FLOAT, FROM_INT, OPS };

int main(void) {
    stdio_init_all();
    printf("rp2350: dcp_random %d x %d\n", CHUNKS, PER_CHUNK);
    for (int chunk = 0; chunk < CHUNKS; chunk++) {
        uint64_t h[OPS];
        for (int i = 0; i < OPS; i++) h[i] = 0xcbf29ce484222325ull;
        for (int n = 0; n < PER_CHUNK; n++) {
            volatile double x = d(wide()), y = d(wide());
            h[ADD] = fold_double(h[ADD], x + y);
            h[SUB] = fold_double(h[SUB], x - y);
            h[MUL] = fold_double(h[MUL], x * y);
            h[DIV] = fold_double(h[DIV], x / y);
            h[SQRT] = fold_double(h[SQRT], sqrt(x));
            h[CMP] = fold(h[CMP], (uint64_t)(x < y) | (uint64_t)(x <= y) << 1 | (uint64_t)(x == y) << 2 |
                                      (uint64_t)(x >= y) << 3 | (uint64_t)(x > y) << 4);
            if (x == x) {
                h[TO_INT] = fold(h[TO_INT], (uint32_t)(int32_t)x);
                h[TO_INT] = fold(h[TO_INT], (uint32_t)x);
                h[TO_INT] = fold(h[TO_INT], (uint64_t)(int64_t)x);
                h[TO_INT] = fold(h[TO_INT], (uint64_t)x);
            }
            volatile float f = (float)x;
            uint32_t fbits;
            float fv = f;
            memcpy(&fbits, &fv, sizeof fbits);
            h[TO_FLOAT] = fold(h[TO_FLOAT], fv != fv ? 0x7fc00000u : fbits);
            h[TO_FLOAT] = fold_double(h[TO_FLOAT], (double)fv);
            uint64_t bits = b(y);
            h[FROM_INT] = fold_double(h[FROM_INT], (double)(int64_t)bits);
            h[FROM_INT] = fold_double(h[FROM_INT], (double)bits);
            h[FROM_INT] = fold_double(h[FROM_INT], (double)(int32_t)bits);
            h[FROM_INT] = fold_double(h[FROM_INT], (double)(uint32_t)bits);
            volatile double p = d(middle()), q = d(middle()), r = d(middle());
            h[FMA] = fold_double(h[FMA], fma(p, q, r));
        }
        printf("c %d", chunk);
        for (int i = 0; i < OPS; i++) printf(" %08lx%08lx", (unsigned long)(h[i] >> 32), (unsigned long)h[i]);
        printf("\n");
    }
    printf("done\n");
    while (1) sleep_ms(1000);
}
