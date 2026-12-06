//! What a wallet-shaped Cortex-M4 firmware costs the host, against real time.
//!
//! GitHub issue #87 measured a hardware wallet's bootloader on an STM32L4 at
//! about ×0.05 of real time. That firmware is not ours to ship; this one is a
//! small C program compiled here that does the same kinds of thing on the
//! `stm32l496` board — the core behind the firewall's filter, as the part has
//! it — so the ratio can be reproduced by anybody and followed over time.
//!
//! # What it runs
//!
//! The catalog `stm32l496` with the core's `idle-skip` on (as the issue's
//! board had it) and its `engine` as asked. The firmware ([`IMAGE`]) puts the
//! core at 80 MHz on the PLL, enables the RNG, SPI1, UART4 and the firewall
//! (three segments nothing touches), starts SysTick at 1 kHz, optionally
//! turns the MPU on with a firmware-shaped layout (flash read-only, SRAM and
//! the peripherals execute-never, a guard under the stack, `PRIVDEFENA`),
//! and loops. A pass:
//!
//! * eight words from the RNG, polling `SR.DRDY` for each;
//! * SHA-256 (FIPS 180-4) over a 512-byte buffer made from them, four times;
//! * sixty-four 256-bit multiply-and-fold products, `UMULL`/`UMLAL` loops;
//! * a 128 × 64 frame cleared and drawn pixel by pixel;
//! * the 1 KiB frame out of SPI1, polling `SR.TXE` per byte, then `BSY`;
//! * a byte out of UART4, polling `ISR.TC`, and a wait for a reply
//!   (`ISR.RXNE`) that never comes, timed out on two SysTicks.
//!
//! The word at offset `0x40` ([`MODE`]) chooses the row: bit 0 turns the
//! MPU on, bit 1 leaves the frame unsent, bit 2 leaves out the hashing and
//! the products and bit 3 the UART exchange, so the polled I/O and the
//! arithmetic can be measured apart:
//!
//! | row | MPU | what a pass leaves out |
//! | --- | --- | --- |
//! | `mpu-off` | off | nothing |
//! | `mpu-on` | on | nothing |
//! | `compute` | on | the SPI frame |
//! | `io` | on | the hashing and the products |
//!
//! # What it reports
//!
//! **Host seconds per virtual second** — the issue's measure — and the
//! real-time ratio beside it, guest cycles per wall second and passes per
//! virtual second; median, minimum and maximum over the runs. Each run
//! checks that SysTick kept time, the loop went round, the firewall stayed
//! on and the UART wait timed out, so a firmware that faulted into `b .`
//! cannot read as a speed-up.
//!
//! # Running it
//!
//! ```text
//! cargo bench --bench l4_wallet
//! cargo bench --bench l4_wallet -- --engine jit-host --runs 5 --millis 500
//! cargo bench --bench l4_wallet -- --only mpu --smoke
//! cargo bench --bench l4_wallet -- --mode 7
//! cargo bench --bench l4_wallet -- --dump /tmp/wallet.bin
//! ```
//!
//! `--mode` runs one row of that mode word instead of the table's, and
//! `--no-skip` turns the core's idle skipping off. `--engine` takes `interp`, `jit` or `jit-host`; without `cpu-arm-v7m-lift`
//! and `jit` the board resolves the last two to the interpreter.
//!
//! # The firmware
//!
//! `arm-none-eabi-gcc` 16.2.1, `-O2 -mcpu=cortex-m4 -mthumb -mfloat-abi=soft
//! -ffreestanding -nostdlib -fno-builtin -fno-tree-loop-distribute-patterns`,
//! linked with the vectors at `0x08000000`, the mode word at `0x08000040`,
//! text and read-only data after them, and `.bss` at `0x20000100`
//! (`_stack_top = 0x20040000`); `objcopy -O binary`. The source, which is
//! this crate's own and under its licence:
//!
//! ```c
//! /* A wallet-shaped firmware for the STM32L496: see benches/l4_wallet.rs. */
//! typedef unsigned int u32;
//! typedef unsigned long long u64;
//! typedef unsigned char u8;
//!
//! #define REG(a) (*(volatile u32 *)(a))
//! #define REG8(a) (*(volatile u8 *)(a))
//!
//! #define FLASH_ACR 0x40022000u
//! #define RCC 0x40021000u
//! #define FW 0x40011c00u
//! #define SYSCFG_CFGR1 0x40010004u
//! #define SYST 0xe000e010u
//! #define MPU 0xe000ed90u
//! #define RNG 0x50060800u
//! #define SPI1 0x40013000u
//! #define UART4 0x40004c00u
//!
//! /* The counters the bench reads: milliseconds, passes, a digest word,
//!  * UART timeouts. */
//! struct counters { volatile u32 ms, passes, digest, timeouts; };
//! #define C ((struct counters *)0x20000000u)
//!
//! extern u32 _stack_top;
//! void reset(void);
//! void systick(void);
//! void spin(void) { for (;;) {} }
//! void *memset(void *d, int c, unsigned n) { u8 *p = d; while (n--) *p++ = (u8)c; return d; }
//!
//! __attribute__((section(".vectors"), used)) const void *vectors[16] = {
//!     &_stack_top, reset, spin, spin, spin, spin, spin, 0, 0, 0, 0, spin, spin, 0, spin, systick,
//! };
//! /* The mode word, at offset 0x40: bit 0 enables the MPU, bit 1 leaves the
//!  * frame unsent, bit 2 leaves out the hashing and the products, bit 3 the
//!  * UART exchange. */
//! __attribute__((section(".mode"), used)) const volatile u32 mode = 1;
//!
//! void systick(void) { C->ms++; }
//!
//! static const u32 K[64] = {
//!     0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
//!     0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
//!     0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
//!     0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
//!     0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
//!     0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
//!     0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
//!     0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
//! };
//!
//! #define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
//!
//! /* FIPS 180-4 §6.2.2, one 64-byte block. */
//! static void sha256_block(u32 h[8], const u8 *p) {
//!     u32 w[64];
//!     for (int t = 0; t < 16; t++)
//!         w[t] = (u32)p[4 * t] << 24 | (u32)p[4 * t + 1] << 16 | (u32)p[4 * t + 2] << 8 | p[4 * t + 3];
//!     for (int t = 16; t < 64; t++) {
//!         u32 s0 = ROR(w[t - 15], 7) ^ ROR(w[t - 15], 18) ^ (w[t - 15] >> 3);
//!         u32 s1 = ROR(w[t - 2], 17) ^ ROR(w[t - 2], 19) ^ (w[t - 2] >> 10);
//!         w[t] = w[t - 16] + s0 + w[t - 7] + s1;
//!     }
//!     u32 a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
//!     for (int t = 0; t < 64; t++) {
//!         u32 t1 = hh + (ROR(e, 6) ^ ROR(e, 11) ^ ROR(e, 25)) + ((e & f) ^ (~e & g)) + K[t] + w[t];
//!         u32 t2 = (ROR(a, 2) ^ ROR(a, 13) ^ ROR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
//!         hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
//!     }
//!     h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
//! }
//!
//! static u8 buffer[512];
//! static u8 frame[1024];
//! static u32 big[3][8];
//!
//! /* A 256 × 256 → 512-bit product, schoolbook, reduced by folding the top
//!  * half back in: the shape of a field multiply. */
//! static void mulmod(u32 r[8], const u32 a[8], const u32 b[8]) {
//!     u32 t[16] = {0};
//!     for (int i = 0; i < 8; i++) {
//!         u64 carry = 0;
//!         for (int j = 0; j < 8; j++) {
//!             u64 v = (u64)a[i] * b[j] + t[i + j] + carry;
//!             t[i + j] = (u32)v;
//!             carry = v >> 32;
//!         }
//!         t[i + 8] = (u32)carry;
//!     }
//!     u64 carry = 0;
//!     for (int i = 0; i < 8; i++) {
//!         u64 v = (u64)t[i] + (u64)t[i + 8] * 977 + carry;
//!         r[i] = (u32)v;
//!         carry = v >> 32;
//!     }
//! }
//!
//! static u32 rng_word(void) {
//!     while (!(REG(RNG + 4) & 1)) {}
//!     return REG(RNG + 8);
//! }
//!
//! static void draw(u32 seed) {
//!     for (int i = 0; i < 1024; i++) frame[i] = 0;
//!     /* Glyph-ish rows: sixteen characters of a five-by-seven font made up
//!      * from the seed, set pixel by pixel. */
//!     for (int ch = 0; ch < 16; ch++) {
//!         u32 glyph = seed ^ (u32)ch * 0x9e3779b9u;
//!         for (int y = 0; y < 7; y++)
//!             for (int x = 0; x < 5; x++)
//!                 if (glyph >> (y * 5 + x) & 1) {
//!                     int px = ch * 8 + x, py = 8 + y;
//!                     frame[(py >> 3) * 128 + px] |= (u8)(1 << (py & 7));
//!                 }
//!     }
//! }
//!
//! static void spi_send(void) {
//!     for (int i = 0; i < 1024; i++) {
//!         while (!(REG(SPI1 + 8) & 2)) {}
//!         REG8(SPI1 + 12) = frame[i];
//!     }
//!     while (REG(SPI1 + 8) & 0x80) {}
//!     while (REG(SPI1 + 8) & 1) (void)REG8(SPI1 + 12);
//! }
//!
//! static void uart_exchange(void) {
//!     REG(UART4 + 0x28) = 0x55;
//!     while (!(REG(UART4 + 0x1c) & 0x40)) {}
//!     u32 until = C->ms + 2;
//!     while (!(REG(UART4 + 0x1c) & 0x20)) {
//!         if (C->ms == until) { C->timeouts++; return; }
//!     }
//!     (void)REG(UART4 + 0x24);
//! }
//!
//! static void mpu_region(u32 n, u32 base, u32 rasr) {
//!     REG(MPU + 8) = n;
//!     REG(MPU + 12) = base;
//!     REG(MPU + 16) = rasr;
//! }
//!
//! void reset(void) {
//!     REG(FLASH_ACR) = (REG(FLASH_ACR) & ~7u) | 4;
//!     REG(RCC + 0x0c) = 0x01002801;            /* MSI /1 x40 /2 = 80 MHz */
//!     REG(RCC) |= 1u << 24;
//!     while (!(REG(RCC) & (1u << 25))) {}
//!     REG(RCC + 0x08) |= 3;
//!     while ((REG(RCC + 0x08) & 0xc) != 0xc) {}
//!     REG(RCC + 0x4c) |= 1u << 18;             /* RNGEN */
//!     REG(RCC + 0x58) |= 1u << 19;             /* UART4EN */
//!     REG(RCC + 0x60) |= 0x1081;               /* SPI1EN, FWEN, SYSCFGEN */
//!     REG(FW + 0x00) = 0x70000; REG(FW + 0x04) = 0x100;
//!     REG(FW + 0x08) = 0x71000; REG(FW + 0x0c) = 0x100;
//!     REG(FW + 0x10) = 0x30000; REG(FW + 0x14) = 0x400;
//!     REG(SYSCFG_CFGR1) &= ~1u;                /* the firewall is on */
//!     REG(SYST + 4) = 79999; REG(SYST + 8) = 0; REG(SYST) = 7;
//!     REG(RNG) = 4;
//!     REG(SPI1 + 4) = 0x1700; REG(SPI1) = 0x035c;
//!     REG(UART4) = 0xd;
//!     if (mode & 1) {
//!         /* PMSAv7: flash read-only and executable, SRAM1 read-write and
//!          * execute-never, the peripherals execute-never, a 256-byte guard at
//!          * the bottom of the stack; PRIVDEFENA for the System space. */
//!         mpu_region(0, 0x08000000, 0x06000000 | (19 << 1) | 1);
//!         mpu_region(1, 0x20000000, 0x13000000 | (17 << 1) | 1);
//!         mpu_region(2, 0x40000000, 0x13050000 | (28 << 1) | 1);
//!         mpu_region(3, 0x2003e000, 0x10000000 | (7 << 1) | 1);
//!         REG(MPU + 4) = 5;
//!         __asm volatile("dsb; isb");
//!     }
//!     u32 h[8];
//!     for (;;) {
//!         for (int i = 0; i < 8; i++) big[0][i] = rng_word();
//!         for (int i = 0; i < 512; i++) buffer[i] = (u8)(big[0][i & 7] >> (i & 24));
//!         for (int i = 0; i < 8; i++) h[i] = K[i] ^ 0x6a09e667u;
//!         if (!(mode & 4)) {
//!             for (int r = 0; r < 4; r++)
//!                 for (int b = 0; b < 512; b += 64) sha256_block(h, buffer + b);
//!             for (int i = 0; i < 8; i++) big[1][i] = h[i];
//!             for (int r = 0; r < 32; r++) {
//!                 mulmod(big[2], big[0], big[1]);
//!                 mulmod(big[0], big[2], big[1]);
//!             }
//!         }
//!         draw(big[0][0]);
//!         if (!(mode & 2)) spi_send();
//!         if (!(mode & 8)) uart_exchange();
//!         C->digest ^= big[0][3];
//!         C->passes++;
//!     }
//! }
//! ```
//!
//! The vector table's function pointers carry the Thumb bit `gcc` gives
//! them; `--dump` writes the image out for `arm-none-eabi-objdump -D -b
//! binary -m arm -M force-thumb --adjust-vma=0x08000000`.

use std::time::Instant;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The firmware, as halfwords: what the toolchain above makes of the
/// source, with the mode word at 1.
const IMAGE: &[u16] = &[
    0x0000, 0x2004, 0x00dd, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0045, 0x0800, 0x0045, 0x0800, 0x0000, 0x0000, //
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0045, 0x0800, //
    0x0045, 0x0800, 0x0000, 0x0000, 0x0045, 0x0800, 0x0049, 0x0800, //
    0x0001, 0x0000, 0xe7fe, 0xbf00, 0xf04f, 0x5200, 0x6813, 0x3301, //
    0x6013, 0x4770, 0xe92d, 0x43f0, 0xb091, 0x4605, 0x2240, 0xf1a1, //
    0x0904, 0x4668, 0x2100, 0xf000, 0xfa9f, 0x4e1a, 0x2700, 0xf10d, //
    0x081c, 0xf859, 0xcf04, 0x4818, 0xf1a8, 0x011c, 0x2200, 0x680b, //
    0xf850, 0x4f04, 0xf04f, 0x0e00, 0xfbec, 0x3e04, 0x189b, 0xf14e, //
    0x0200, 0x4286, 0xf841, 0x3b04, 0xd1f1, 0x3701, 0x2f08, 0xf848, //
    0x2f04, 0xd1e6, 0x1f28, 0x2100, 0xf1ad, 0x0204, 0x351c, 0xf240, //
    0x36d1, 0xf852, 0x3f04, 0x6a14, 0x2700, 0xfbe4, 0x3706, 0x185b, //
    0xf840, 0x3f04, 0xf147, 0x0100, 0x4285, 0xd1f2, 0xb011, 0xe8bd, //
    0x83f0, 0xbf00, 0x013c, 0x2000, 0x011c, 0x2000, 0x49a9, 0x4aaa, //
    0x680b, 0x48aa, 0xe92d, 0x4ff0, 0xf023, 0x0307, 0xf043, 0x0304, //
    0xb0d9, 0x600b, 0x60d0, 0x6813, 0xf043, 0x7380, 0x6013, 0x6813, //
    0x019c, 0xd5fc, 0x6891, 0x4ba0, 0xf041, 0x0103, 0x6091, 0x689a, //
    0xf002, 0x020c, 0x2a0c, 0xd1fa, 0x6cd9, 0x4a9d, 0x489d, 0xf441, //
    0x2180, 0x64d9, 0x6d99, 0xf441, 0x2100, 0x6599, 0x6e19, 0xf441, //
    0x5184, 0xf041, 0x0101, 0x6619, 0xf44f, 0x7480, 0xf44f, 0x23e2, //
    0xf44f, 0x25e0, 0xf8c2, 0x5c00, 0xf44f, 0x3140, 0xf8c2, 0x4c04, //
    0xf8c2, 0x3c08, 0xf44f, 0x6380, 0xf8c2, 0x4c0c, 0xf8c2, 0x1c10, //
    0xf8c2, 0x3c14, 0x6842, 0x4c8c, 0xf04f, 0x23e0, 0xf022, 0x0201, //
    0x6042, 0x2100, 0x615c, 0x4889, 0x6199, 0x2407, 0x611c, 0x4a88, //
    0x2404, 0xf8c0, 0x4800, 0xf44f, 0x54b8, 0x6054, 0xf04f, 0x2040, //
    0xf44f, 0x7457, 0x6014, 0x220d, 0xf8c0, 0x2c00, 0x4a81, 0x6812, //
    0x07d0, 0xd52c, 0xf04f, 0x6200, 0xf8c3, 0x1d98, 0x487e, 0xf8c3, //
    0x2d9c, 0x2201, 0xf8c3, 0x0da0, 0xf8c3, 0x2d98, 0xf04f, 0x5200, //
    0xf8c3, 0x2d9c, 0x4d79, 0xf8c3, 0x5da0, 0x2202, 0xf8c3, 0x2d98, //
    0xf04f, 0x4280, 0xf8c3, 0x2d9c, 0x4c75, 0xf8c3, 0x4da0, 0x2203, //
    0xf8c3, 0x2d98, 0x4873, 0x4974, 0xf8c3, 0x0d9c, 0x2205, 0xf8c3, //
    0x1da0, 0xf8c3, 0x2d94, 0xf3bf, 0x8f4f, 0xf3bf, 0x8f6f, 0x4a6f, //
    0x4b66, 0xf8d3, 0x3804, 0x07d9, 0xd5fa, 0x4b64, 0xf8d3, 0x3808, //
    0xf842, 0x3f04, 0x4b6a, 0x4293, 0xd1f2, 0xf203, 0x4243, 0xf203, //
    0x4344, 0xf1c3, 0x0001, 0x1883, 0x4c66, 0xf003, 0x0107, 0xf003, //
    0x0318, 0xf854, 0x1021, 0xfa21, 0xf303, 0xf802, 0x3f01, 0xf204, //
    0x635f, 0x4293, 0xd1ef, 0x4960, 0xaa10, 0x6808, 0xf080, 0x40d4, //
    0xf480, 0x201e, 0xf480, 0x60cc, 0xf080, 0x0007, 0x6010, 0x6848, //
    0xf080, 0x40d4, 0xf480, 0x201e, 0xf480, 0x60cc, 0xf080, 0x0007, //
    0x6050, 0x3208, 0xa818, 0x4282, 0xf101, 0x0108, 0xd1e5, 0x4a49, //
    0x6812, 0x0752, 0xf140, 0x80aa, 0x4b4e, 0x2100, 0x681a, 0x3360, //
    0xf843, 0x1b04, 0x484d, 0x4283, 0xd1fa, 0xf5a0, 0x7760, 0x2300, //
    0xf04f, 0x0c01, 0xea82, 0x0e03, 0x2505, 0x2600, 0xeb06, 0x0186, //
    0x463c, 0xfa0c, 0xf806, 0xfa2e, 0xf001, 0xf010, 0x0f01, 0xf101, //
    0x0101, 0xd003, 0x7820, 0xea40, 0x0008, 0x7020, 0x42a9, 0xf104, //
    0x0401, 0xd1f0, 0x3601, 0x2e07, 0xf101, 0x0505, 0xd1e6, 0xf1a3, //
    0x43c3, 0x493b, 0xf5a3, 0x0391, 0xf2a3, 0x6347, 0x428b, 0xf107, //
    0x0708, 0xd1d7, 0x4b2b, 0x681b, 0x079b, 0xd527, 0x4b29, 0x681b, //
    0x0718, 0xd418, 0xf04f, 0x2240, 0x2355, 0xf8c2, 0x3c28, 0xf8d2, //
    0x3c1c, 0x0659, 0xd5fb, 0xf04f, 0x5200, 0xf04f, 0x2140, 0x6810, //
    0x3002, 0xe002, 0x6813, 0x4298, 0xd028, 0xf8d1, 0x3c1c, 0x069b, //
    0xd5f8, 0xf8d1, 0x3c24, 0x4a23, 0xf04f, 0x5300, 0x68d1, 0x689a, //
    0x404a, 0x609a, 0x685a, 0x3201, 0x605a, 0xe758, 0x4a14, 0x4921, //
    0x4821, 0x6893, 0x079f, 0xd5fc, 0xf811, 0x3f01, 0x7313, 0x4281, //
    0xd1f7, 0x4a0f, 0x6893, 0x061e, 0xd4fc, 0x6893, 0x07dd, 0xd5c5, //
    0x4b0b, 0x7b1a, 0x689a, 0x07d4, 0xd4fb, 0xe7bf, 0x68d3, 0x3301, //
    0x60d3, 0xe7d8, 0x2000, 0x4002, 0x1000, 0x4002, 0x2801, 0x0100, //
    0x1000, 0x4001, 0x0000, 0x4001, 0x387f, 0x0001, 0x0000, 0x5006, //
    0x3000, 0x4001, 0x0040, 0x0800, 0x0027, 0x0600, 0x0023, 0x1300, //
    0x0039, 0x1305, 0xe000, 0x2003, 0x000f, 0x1000, 0x00fc, 0x2000, //
    0x011c, 0x2000, 0x0100, 0x2000, 0x05b8, 0x0800, 0x0560, 0x2000, //
    0x9b90, 0xe377, 0x015f, 0x2000, 0x055f, 0x2000, 0xe9dd, 0x2110, //
    0x9103, 0x9912, 0x9104, 0x9913, 0x9105, 0x9914, 0x9106, 0x9915, //
    0x9107, 0x9916, 0x4b66, 0x9108, 0x9917, 0x9109, 0x9302, 0x4965, //
    0x4b65, 0x910d, 0x2004, 0x930e, 0xf50d, 0x7b90, 0x4963, 0x900f, //
    0xab17, 0x9301, 0x461c, 0xae18, 0x460b, 0x7858, 0x781d, 0x0400, //
    0xea40, 0x6005, 0x78dd, 0x4328, 0x789d, 0xea40, 0x2005, 0xf844, //
    0x0f04, 0xa827, 0x42a0, 0xf103, 0x0304, 0xd1ee, 0xe9dd, 0x7026, //
    0x9d18, 0x462b, 0xea4f, 0x4cf7, 0xf856, 0x5f04, 0xea8c, 0x4c77, //
    0xea8c, 0x2c97, 0x4607, 0xea4f, 0x40b5, 0x6a34, 0xea80, 0x10f5, //
    0xea80, 0x00d5, 0x4420, 0x4460, 0x4418, 0x45b3, 0x63f0, 0xd1e8, //
    0xe9dd, 0x5904, 0xe9dd, 0xe707, 0xe9cd, 0x210a, 0xf8dd, 0xc034, //
    0x9e03, 0xf8dd, 0x8024, 0x9806, 0xf8cd, 0xb030, 0x4614, 0xe005, //
    0x4635, 0x4677, 0x4626, 0x4686, 0x461c, 0x4650, 0xf8dd, 0xa004, //
    0xf85c, 0x2f04, 0xf85a, 0x1f04, 0xf8cd, 0xa004, 0xea4f, 0x23f0, //
    0xea83, 0x13b0, 0x440a, 0xea83, 0x6370, 0x4413, 0xea27, 0x0a00, //
    0xea00, 0x020e, 0xea8a, 0x0a02, 0xea86, 0x0105, 0xea4f, 0x3274, //
    0xea82, 0x02b4, 0x4021, 0xea06, 0x0b05, 0x4453, 0xea82, 0x52b4, //
    0xea81, 0x010b, 0x4443, 0x440a, 0xeb03, 0x0a09, 0x4413, 0x9a02, //
    0x4594, 0x46b8, 0x46a9, 0xd1cb, 0xe9dd, 0x210a, 0x441a, 0x9b03, //
    0xf8dd, 0xb030, 0x4423, 0x9303, 0x9b04, 0x4433, 0x9304, 0x9b05, //
    0x442b, 0x9305, 0x9b06, 0x4453, 0x9306, 0x9b07, 0x4403, 0x9307, //
    0x9b08, 0x4473, 0x9308, 0x9b09, 0x443b, 0x9309, 0x9b0e, 0x3140, //
    0x428b, 0xf47f, 0xaf6d, 0x980f, 0x3801, 0xf47f, 0xaf67, 0x9b03, //
    0x9311, 0x9b04, 0x9312, 0x9b05, 0x9313, 0x9b06, 0x9314, 0x9b07, //
    0x9315, 0x9b08, 0x9210, 0x9316, 0x4a11, 0x9b09, 0x9317, 0xab10, //
    0x6819, 0x6011, 0x6859, 0x6051, 0x3308, 0xa918, 0x428b, 0xf102, //
    0x0208, 0xd1f5, 0x2420, 0x480b, 0xf1a0, 0x0140, 0xf7ff, 0xfd6a, //
    0x4908, 0xf1a1, 0x0040, 0xf7ff, 0xfd65, 0x3c01, 0xd1f3, 0xe67b, //
    0x06b4, 0x0800, 0x05b4, 0x0800, 0x0760, 0x2000, 0x0560, 0x2000, //
    0x0120, 0x2000, 0x0140, 0x2000, 0xb12a, 0x4402, 0x4603, 0xf803, //
    0x1b01, 0x429a, 0xd1fb, 0x4770, 0x2f98, 0x428a, 0x4491, 0x7137, //
    0xfbcf, 0xb5c0, 0xdba5, 0xe9b5, 0xc25b, 0x3956, 0x11f1, 0x59f1, //
    0x82a4, 0x923f, 0x5ed5, 0xab1c, 0xaa98, 0xd807, 0x5b01, 0x1283, //
    0x85be, 0x2431, 0x7dc3, 0x550c, 0x5d74, 0x72be, 0xb1fe, 0x80de, //
    0x06a7, 0x9bdc, 0xf174, 0xc19b, 0x69c1, 0xe49b, 0x4786, 0xefbe, //
    0x9dc6, 0x0fc1, 0xa1cc, 0x240c, 0x2c6f, 0x2de9, 0x84aa, 0x4a74, //
    0xa9dc, 0x5cb0, 0x88da, 0x76f9, 0x5152, 0x983e, 0xc66d, 0xa831, //
    0x27c8, 0xb003, 0x7fc7, 0xbf59, 0x0bf3, 0xc6e0, 0x9147, 0xd5a7, //
    0x6351, 0x06ca, 0x2967, 0x1429, 0x0a85, 0x27b7, 0x2138, 0x2e1b, //
    0x6dfc, 0x4d2c, 0x0d13, 0x5338, 0x7354, 0x650a, 0x0abb, 0x766a, //
    0xc92e, 0x81c2, 0x2c85, 0x9272, 0xe8a1, 0xa2bf, 0x664b, 0xa81a, //
    0x8b70, 0xc24b, 0x51a3, 0xc76c, 0xe819, 0xd192, 0x0624, 0xd699, //
    0x3585, 0xf40e, 0xa070, 0x106a, 0xc116, 0x19a4, 0x6c08, 0x1e37, //
    0x774c, 0x2748, 0xbcb5, 0x34b0, 0x0cb3, 0x391c, 0xaa4a, 0x4ed8, //
    0xca4f, 0x5b9c, 0x6ff3, 0x682e, 0x82ee, 0x748f, 0x636f, 0x78a5, //
    0x7814, 0x84c8, 0x0208, 0x8cc7, 0xfffa, 0x90be, 0x6ceb, 0xa450, //
    0xa3f7, 0xbef9, 0x78f2, 0xc671, //
];

/// Where the mode word sits in the image.
const MODE: usize = 0x40;

/// The firmware's counters: milliseconds, passes, a digest word, UART
/// timeouts.
const COUNTERS: u32 = 0x2000_0000;

/// `SYSCFG_CFGR1`, whose bit 0 is `FWDIS`.
const SYSCFG_CFGR1: u32 = 0x4001_0004;

/// `MPU_CTRL`.
const MPU_CTRL: u32 = 0xe000_ed94;

/// The core's rate once the firmware has the PLL up.
const HCLK: u64 = 80_000_000;

/// The rows: a name and the mode word.
const ROWS: &[(&str, u32)] = &[("mpu-off", 0), ("mpu-on", 1), ("compute", 3), ("io", 5)];

/// The catalog `stm32l496` with the core's idle skipping as `idle`.
fn source(idle: bool) -> String {
    let entry = catalog::machine("stm32l496").expect("this build ships the board");
    let mut text = entry.source.to_owned();
    let cpu = "    space         = cpubus\n    part          = \"cortex-m4f\"\n";
    assert!(text.contains(cpu), "the catalog board's core moved");
    text = text.replacen(
        cpu,
        &format!(
            "    space         = cpubus\n    idle-skip     = {}\n    part          = \"cortex-m4f\"\n",
            idle
        ),
        1,
    );
    text
}

fn image(mode: u32) -> Vec<u8> {
    let mut bytes: Vec<u8> = IMAGE.iter().flat_map(|h| h.to_le_bytes()).collect();
    bytes[MODE..MODE + 4].copy_from_slice(&mode.to_le_bytes());
    bytes
}

fn boot(mode: u32, engine: &str, idle: bool) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .resolve
        .params
        .push((String::from("engine"), String::from(engine)));
    options.realize.media.insert("firmware", image(mode));
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build("stm32l496", &source(idle), &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"))
}

fn word(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn counters(m: &Machine) -> [u64; 4] {
    [0, 4, 8, 12].map(|o| word(m, COUNTERS + o))
}

fn cpu_ticks(m: &Machine) -> u64 {
    let domain = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    m.clocks().ticks(domain).expect("the forest knows it")
}

fn cpu_hz(m: &Machine) -> u64 {
    let domain = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    let f = m.clocks().domain_frequency(domain).expect("a frequency");
    f.num() / f.den()
}

fn nanos(ns: u64) -> GlobalTime {
    GlobalTime::from_nanos(ns)
}

/// Virtual time the firmware gets to set itself up in, in milliseconds.
const WARM_UP_MS: u64 = 20;

/// What a run must have done.
fn check(label: &str, m: &Machine, mode: u32, before: [u64; 4], ms: u64) {
    let now = counters(m);
    assert_eq!(cpu_hz(m), HCLK, "{label}: the core's rate");
    assert_eq!(word(m, SYSCFG_CFGR1) & 1, 0, "{label}: the firewall is off");
    let mpu = m
        .space("cpubus")
        .expect("the core's space")
        .read(u64::from(MPU_CTRL), Width::U32, MemAttrs::DEBUG)
        .ok();
    if let Some(ctrl) = mpu {
        assert_eq!(ctrl & 1, u64::from(mode & 1), "{label}: MPU_CTRL.ENABLE");
    }
    let ticks = now[0] - before[0];
    assert!(
        ticks.abs_diff(ms) <= 1,
        "{label}: {ticks} SysTicks in {ms} ms"
    );
    assert!(now[1] > before[1], "{label}: the loop did not go round");
    if mode & 8 == 0 {
        assert!(now[3] > before[3], "{label}: no UART reply timed out");
    }
}

struct Measured {
    /// Host seconds per virtual second.
    cost: Vec<f64>,
    /// Guest cycles per wall second.
    rate: Vec<f64>,
    /// Passes of the loop per virtual second.
    passes: u64,
}

fn measure(args: &Args, mode: u32, label: &str) -> Measured {
    let (runs, ms) = if args.smoke {
        (1, 20)
    } else {
        (args.runs, args.millis)
    };
    let mut m = boot(mode, &args.engine, !args.no_skip);
    m.run_for(nanos(WARM_UP_MS * 1_000_000)).expect("it runs");
    let mut out = Measured {
        cost: Vec::new(),
        rate: Vec::new(),
        passes: 0,
    };
    for _ in 0..runs {
        let before = counters(&m);
        let ticks = cpu_ticks(&m);
        let started = Instant::now();
        m.run_for(nanos(ms * 1_000_000)).expect("it runs");
        let wall = started.elapsed().as_secs_f64();
        out.cost.push(wall * 1000.0 / ms as f64);
        out.rate.push((cpu_ticks(&m) - ticks) as f64 / wall);
        check(label, &m, mode, before, ms);
        out.passes = (counters(&m)[1] - before[1]) * 1000 / ms;
    }
    out
}

/// `(median, min, max)`.
fn spread(samples: &[f64]) -> (f64, f64, f64) {
    let mut s = samples.to_vec();
    s.sort_by(f64::total_cmp);
    (s[s.len() / 2], s[0], s[s.len() - 1])
}

fn main() {
    let args = Args::parse(std::env::args().skip(1));
    if let Some(path) = &args.dump {
        std::fs::write(path, image(1)).expect("the image is written");
        println!("wrote {path}");
        return;
    }
    let (runs, ms) = if args.smoke {
        (1, 20)
    } else {
        (args.runs, args.millis)
    };
    println!("rsemu STM32L496 wallet-shaped firmware benchmark (issue #87)");
    println!("  profile   {}", profile());
    println!("  engine    {}", args.engine);
    println!(
        "  {runs} run(s) of {ms} ms of virtual time per row, after {WARM_UP_MS} ms of warm-up, core at 80 MHz, behind the firewall, idle skipping {}",
        if args.no_skip { "off" } else { "on" }
    );
    println!();
    println!(
        "  {:<8} {:>27}   {:>8}   {:>17}   {:>8}",
        "row", "host s / virtual s (min-max)", "x real", "M cycles / wall s", "passes/s"
    );
    let mut ran = 0;
    let custom = args.mode.map(|m| [("custom", m)]);
    let rows: &[(&str, u32)] = match &custom {
        Some(row) => row,
        None => ROWS,
    };
    for &(name, mode) in rows {
        if args.only.as_deref().is_some_and(|o| !name.contains(o)) {
            continue;
        }
        ran += 1;
        let got = measure(&args, mode, name);
        let (cost, lo, hi) = spread(&got.cost);
        let (rate, _, _) = spread(&got.rate);
        println!(
            "  {name:<8} {cost:>9.3} ({lo:>7.3} - {hi:>7.3})   {:>8.3}   {:>17.2}   {:>8}",
            1.0 / cost,
            rate / 1e6,
            got.passes
        );
    }
    if ran == 0 {
        println!("`--only {}` matched no row", args.only.unwrap_or_default());
        std::process::exit(1);
    }
}

fn profile() -> &'static str {
    if cfg!(debug_assertions) {
        "DEBUG — every number below is meaningless; use `cargo bench`"
    } else {
        "optimised (debug assertions off)"
    }
}

struct Args {
    runs: usize,
    millis: u64,
    only: Option<String>,
    smoke: bool,
    dump: Option<String>,
    engine: String,
    mode: Option<u32>,
    no_skip: bool,
}

impl Args {
    fn parse<I: Iterator<Item = String>>(mut args: I) -> Args {
        let mut out = Args {
            runs: 3,
            millis: 200,
            only: None,
            smoke: false,
            dump: None,
            engine: String::from("interp"),
            mode: None,
            no_skip: false,
        };
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--runs" => out.runs = number(args.next(), "--runs").max(1) as usize,
                "--millis" => out.millis = number(args.next(), "--millis").max(1),
                "--only" => out.only = args.next(),
                "--dump" => out.dump = args.next(),
                "--engine" => {
                    out.engine = args.next().unwrap_or_else(|| {
                        eprintln!("--engine takes `interp`, `jit` or `jit-host`");
                        std::process::exit(2);
                    });
                }
                "--smoke" => out.smoke = true,
                "--no-skip" => out.no_skip = true,
                "--mode" => out.mode = Some(number(args.next(), "--mode") as u32),
                // `cargo bench` passes this to every bench target.
                "--bench" => {}
                other => {
                    eprintln!("unknown argument `{other}`");
                    std::process::exit(2);
                }
            }
        }
        out
    }
}

fn number(value: Option<String>, flag: &str) -> u64 {
    value.and_then(|v| v.parse().ok()).unwrap_or_else(|| {
        eprintln!("{flag} takes a number");
        std::process::exit(2);
    })
}
