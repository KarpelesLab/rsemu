//! The K210 system controller (`SYSCTL`, at `0x50440000`).
//!
//! The SDK's `sysctl_t`, thirty-two words:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `git_id` | read-only `[?]`: an arbitrary constant, [`GIT_ID_VALUE`] |
//! | `0x04` | `clk_freq` | read-only `[?]`: the IN0 crystal, 26 000 000 |
//! | `0x08`/`0x0C`/`0x10` | `pll0`/`pll1`/`pll2` | `clkr` (3:0), `clkf` (9:4), `clkod` (13:10), `bwadj` (19:14), `pll_reset` (20), `pll_pwrd` (21), `pll_intfb` (22), `pll_bypass` (23), `pll_test` (24), `pll_out_en` (25); PLL0 adds `pll_test_en` (26), PLL2 `pll_ckin_sel` (27:26) |
//! | `0x18` | `pll_lock` | per PLL n at bit 8n: `pll_lock` (1:0, read-only), `pll_slip_clear` (2, a strobe, reads 0), `test_clk_out` (3) |
//! | `0x1C` | `rom_error` | read-only, 0 |
//! | `0x20` | `clk_sel0` | `aclk_sel` (0), `aclk_divider_sel` (2:1), `apb0/1/2_clk_sel` (5:3, 8:6, 11:9), `spi3_clk_sel` (12), `timer0/1/2_clk_sel` (13–15) |
//! | `0x24` | `clk_sel1` | `spi3_sample_clk_sel` (0) |
//! | `0x28` | `clk_en_cent` | central clock enables (5:0) |
//! | `0x2C` | `clk_en_peri` | peripheral clock enables (27:0, 29) |
//! | `0x30` | `soft_reset` | writing 1 resets the chip; reads 0 |
//! | `0x34` | `peri_reset` | per-block reset (26:0, 29) |
//! | `0x38`–`0x50` | `clk_th0`–`clk_th6` | the clock dividers |
//! | `0x54` | `misc` | `debug_sel` (5:0), `spi_dvp_data_enable` (10) |
//! | `0x58` | `peri` | timer pauses, XIP enables, clock bypasses (24:0) |
//! | `0x5C` | `spi_sleep` | (3:0) |
//! | `0x60` | `reset_status` | `reset_sts_clr` (0, write 1 to clear the rest; reads 0), `pin_reset_sts` (1), `wdt0_reset_sts` (2), `wdt1_reset_sts` (3), `soft_reset_sts` (4) |
//! | `0x64`/`0x68` | `dma_sel0`/`dma_sel1` | the request each DMA channel listens to, 6 bits each |
//! | `0x6C` | `power_sel` | IO bank voltage selects (7:0) |
//!
//! Reserved bits read zero and ignore writes; `0x14` and `0x70`–`0x7C` are
//! reserved words.
//!
//! # Clocks
//!
//! The tree, as `sysctl_clock_get_freq` computes it (SDK `sysctl.c`), with
//! IN0 the 26 MHz crystal:
//!
//! * **PLLs.** `IN0 × (clkf+1) / ((clkr+1) × (clkod+1))`; PLL2's input is
//!   IN0, PLL0 or PLL1 by `pll_ckin_sel`. Unlike the SDK's formula, which
//!   reads only the dividers, the model's PLL produces nothing while its
//!   output is disabled (`pll_out_en` = 0), powered down (`pll_pwrd` = 0) or
//!   held in reset, and passes its input straight through while bypassed.
//! * **ACLK** (the CPU, DMA, FFT, HCLK): IN0 when `aclk_sel` = 0, else
//!   PLL0 / `(2 << aclk_divider_sel)`.
//! * **APB0/1/2**: ACLK / (`apbN_clk_sel` + 1). SRAM0/1, DVP and ROM:
//!   ACLK / (threshold + 1); AI: PLL1 / (threshold + 1).
//! * **SPI0/1/2, I2C0/1/2**: PLL0 / ((threshold + 1) × 2); **SPI3** and
//!   **TIMER0/1/2** the same from PLL0 or IN0 by their select bit;
//!   **I2S0/1/2** from PLL2; **WDT0/1** from IN0.
//! * GPIO, UART1–3, FPIOA and SHA are on APB0; AES and OTP on APB1; RTC on
//!   IN0.
//!
//! [`ClockTree::hz`] answers for any of them ([`SysClock`], the SDK's
//! `sysctl_clock_t` numbering), exactly, and the block publishes a
//! [`ClockTree`] as its [`ExportId::CLOCK_TREE`].
//!
//! ## Re-rating
//!
//! Like `rp.clocks`, the block **re-rates the machine's clock domains** as
//! firmware moves the tree (`docs/techniques/clock-control.md`). A machine
//! file names a `clock` object for each output it wants driven —
//! `clk-cpu`, `clk-apb0`, `clk-apb1`, `clk-apb2`, `clk-ai`, `clk-dvp`,
//! `clk-spi0`, `clk-spi1`, `clk-spi3`, `clk-i2s0`–`2`, `clk-i2c0`–`2`,
//! `clk-timer0`–`2`, `clk-wdt0`, `clk-wdt1` — each declared **directly
//! against the 26 MHz crystal** (`clock = xtal * a / b`); `reference` is
//! that crystal's rate if it is not 26 MHz. Each named domain is asked to run
//! at `rate / reference` whenever a write moves it, so the harts' `mcycle`
//! advances at exactly what `sysctl_clock_get_freq(SYSCTL_CLOCK_CPU)`
//! reports. An output that stops (its PLL powered down under it) asks for
//! nothing and its domain keeps the rate it had: stopping is not modelled.
//! The clock enables (`clk_en_cent`, `clk_en_peri`) are storage: no domain is
//! gated.
//!
//! ## PLL lock
//!
//! A PLL locks at once: `pll_lock` reads 3 for a PLL that is powered
//! (`pll_pwrd` = 1) and out of reset (`pll_reset` = 0), 0 otherwise, so the
//! `while (!sysctl_pll_is_lock(pll)) sysctl_pll_clear_slip(pll);` loops of
//! `sysctl_pll_set_freq` and `sysctl_pll_enable` finish on their first
//! read. (PLL0 is tested for `== 3`, PLL1 and PLL2 for bit 0.)
//!
//! # Reset values `[?]`
//!
//! What the boot ROM leaves, which the SDK reads before it programs
//! anything. Not documented; chosen to agree with the SDK's assumption that
//! the CPU runs at 390 MHz (`sysctl.c`, `cpu_freq`):
//!
//! * PLL0: `clkr` 0, `clkf` 59, `clkod` 1 — 780 MHz — powered, out of reset,
//!   output enabled. PLL1 and PLL2: the dividers `sysctl_pll_fast_enable_pll`
//!   uses (390 MHz) but powered down with the output off.
//! * `clk_sel0` = `0x249`: ACLK = PLL0 / 2 = **390 MHz**, APB0/1/2 = ACLK / 2
//!   = 195 MHz, SPI3 and the timers on IN0.
//! * `clk_th0`–`6` = 0: SPI0/1 and I2C at 390 MHz, the timers and WDTs at
//!   13 MHz.
//! * `clk_en_cent` = `0x3F`; `clk_en_peri` = `0x0C18_0203` (ROM, DMA, SPI3,
//!   AES, FPIOA, SHA, OTP: what the boot ROM uses).
//! * `reset_status` = `0x2` after power-on: a pin reset, which
//!   `sysctl_get_reset_status` reports as `SYSCTL_RESET_STATUS_HARD`.
//! * `dma_sel0`/`dma_sel1` = 0, everything else 0.
//!
//! # Resets
//!
//! A write of 1 to `soft_reset` (`sysctl_reset(SYSCTL_RESET_SOC)`) resets the
//! chip: this block returns to its reset values with `soft_reset_sts` set in
//! `reset_status` (the other status bits are kept until cleared), and the
//! `reset` output **pulses** (for a board that wires it to the harts), and
//! the whole machine is reset through the machine-reset seam — a warm
//! reset, which keeps `reset_status`. The sinks `wdt0-reset` and
//! `wdt1-reset` do the same on a rising edge with `wdt0_reset_sts` /
//! `wdt1_reset_sts`, for a watchdog whose reset is wired here.
//!
//! `peri`'s four XIP enables (`spi0_xip_en`…`spi3_xip_en`, bits 12–15) are
//! the outputs `xip-spi0`…`xip-spi3`, high while the bit is set, for an SPI
//! master's `xip` input (`k210.spi`'s module docs).
//!
//! `peri_reset` is presented on the outputs `rst-<block>`, one per bit, high
//! while the bit is set — `rst-rom`, `rst-dma`, `rst-ai`, `rst-dvp`,
//! `rst-fft`, `rst-gpio`, `rst-spi0`…`rst-spi3`, `rst-i2s0`…`rst-i2s2`,
//! `rst-i2c0`…`rst-i2c2`, `rst-uart1`…`rst-uart3`, `rst-aes`, `rst-fpioa`,
//! `rst-timer0`…`rst-timer2`, `rst-wdt0`, `rst-wdt1`, `rst-sha`, `rst-rtc` —
//! for a block that has a reset input; nothing is reset by the register
//! alone.
//!
//! # DMA handshake routing
//!
//! `dma-req0`…`dma-req32` are the peripherals' request lines, numbered by
//! the SDK's `sysctl_dma_select_t` (`SSI0_RX` = 0 … `I2S0_BF_VOICE` = 32).
//! `dma-ch0`…`dma-ch5` each follow, combinationally, the request their
//! `dma_sel` field selects; a field above 32 selects nothing (low).
//!
//! # Not modelled
//!
//! Clock gating, the PLL lock time and slip detection, the clock bypasses in
//! `peri`, `spi_sleep`, the IO voltage selects (`power_sel`) and the debug
//! mux are storage.
//!
//! Sources: the Kendryte K210 datasheet (system controller and clock
//! chapters); the Kendryte standalone SDK (Copyright 2018 Canaan Inc.,
//! Apache-2.0), `sysctl.h` for the layout and enumerations and `sysctl.c`
//! for the clock formulas and the sequences firmware uses. None of its code
//! is reproduced.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;

use crate::core::clock::{ClockControl, DomainId, Rational};
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, MachineReset, PropertySpec, RealizeCtx, ResetKind,
    SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::k210::fpioa::{read_lanes, write_lanes};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "k210.sysctl";
const STATE_VERSION: u32 = 1;

const BLOCK_BYTES: u64 = 0x1_0000;
/// The crystal on IN0.
pub const IN0_HZ: u64 = 26_000_000;
/// `[?]` What `git_id` reads: an arbitrary constant.
pub const GIT_ID_VALUE: u32 = 0x5f8b_0a6e;

const WORDS: usize = 32;
const GIT_ID: usize = 0;
const CLK_FREQ: usize = 1;
const PLL0: usize = 2;
const PLL_LOCK: usize = 6;
const CLK_SEL0: usize = 8;
const CLK_EN_CENT: usize = 10;
const CLK_EN_PERI: usize = 11;
const SOFT_RESET: usize = 12;
const PERI_RESET: usize = 13;
const PERI: usize = 22;
const CLK_TH0: usize = 14;
const RESET_STATUS: usize = 24;
const DMA_SEL0: usize = 25;
const DMA_SEL1: usize = 26;

/// What a write may change, per word. Zero: read-only or reserved.
const WRITABLE: [u32; WORDS] = [
    0,           // git_id
    0,           // clk_freq
    0x07FF_FFFF, // pll0
    0x03FF_FFFF, // pll1
    0x0FFF_FFFF, // pll2
    0,           // reserved
    0x0008_0808, // pll_lock: test_clk_out only
    0,           // rom_error
    0x0000_FFFF, // clk_sel0
    0x0000_0001, // clk_sel1
    0x0000_003F, // clk_en_cent
    0x2FFF_FFFF, // clk_en_peri
    0,           // soft_reset: a strobe
    0x27FF_FFFF, // peri_reset
    0x000F_FFFF, // clk_th0
    0xFFFF_FFFF, // clk_th1
    0x00FF_FFFF, // clk_th2
    0xFFFF_FFFF, // clk_th3
    0xFFFF_FFFF, // clk_th4
    0xFFFF_FFFF, // clk_th5
    0x0000_FFFF, // clk_th6
    0x0000_043F, // misc
    0x01FF_FFFF, // peri
    0x0000_000F, // spi_sleep
    0,           // reset_status: handled apart
    0x3FFF_FFFF, // dma_sel0
    0x0000_003F, // dma_sel1
    0x0000_00FF, // power_sel
    0,
    0,
    0,
    0,
];

// PLL fields.
const PLL_RESET: u32 = 1 << 20;
const PLL_PWRD: u32 = 1 << 21;
const PLL_BYPASS: u32 = 1 << 23;
const PLL_OUT_EN: u32 = 1 << 25;

const fn pll(clkr: u32, clkf: u32, clkod: u32) -> u32 {
    clkr | (clkf << 4) | (clkod << 10) | (clkf << 14)
}

// `reset_status` bits.
const RESET_STS_CLR: u32 = 1 << 0;
const PIN_RESET_STS: u32 = 1 << 1;
const WDT0_RESET_STS: u32 = 1 << 2;
const WDT1_RESET_STS: u32 = 1 << 3;
const SOFT_RESET_STS: u32 = 1 << 4;
const RESET_STS: u32 = 0x1E;

/// The registers as the boot ROM leaves them; see "Reset values".
const BOOT: [u32; WORDS] = {
    let mut r = [0u32; WORDS];
    r[GIT_ID] = GIT_ID_VALUE;
    r[CLK_FREQ] = IN0_HZ as u32;
    r[PLL0] = pll(0, 59, 1) | PLL_PWRD | PLL_OUT_EN;
    r[PLL0 + 1] = pll(0, 59, 3);
    r[PLL0 + 2] = pll(0, 59, 3);
    r[CLK_SEL0] = 0x249;
    r[CLK_EN_CENT] = 0x3F;
    r[CLK_EN_PERI] = 0x0C18_0203;
    r[RESET_STATUS] = PIN_RESET_STS;
    r
};

/// One of the clocks `sysctl_clock_get_freq` answers for, by its
/// `sysctl_clock_t` number (SDK `sysctl.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct SysClock(pub u8);

macro_rules! sys_clocks {
    ($($name:ident = $value:expr,)*) => {
        impl SysClock {
            $(
                #[doc = concat!("`SYSCTL_CLOCK_", stringify!($name), "`.")]
                pub const $name: SysClock = SysClock($value);
            )*
        }
    };
}

sys_clocks! {
    PLL0 = 0, PLL1 = 1, PLL2 = 2, CPU = 3, SRAM0 = 4, SRAM1 = 5, APB0 = 6, APB1 = 7,
    APB2 = 8, ROM = 9, DMA = 10, AI = 11, DVP = 12, FFT = 13, GPIO = 14, SPI0 = 15,
    SPI1 = 16, SPI2 = 17, SPI3 = 18, I2S0 = 19, I2S1 = 20, I2S2 = 21, I2C0 = 22,
    I2C1 = 23, I2C2 = 24, UART1 = 25, UART2 = 26, UART3 = 27, AES = 28, FPIOA = 29,
    TIMER0 = 30, TIMER1 = 31, TIMER2 = 32, WDT0 = 33, WDT1 = 34, SHA = 35, OTP = 36,
    RTC = 37, ACLK = 40, HCLK = 41, IN0 = 42,
}

/// The outputs a machine file may name a `clock` object for.
const OUTPUTS: [(&str, SysClock); 20] = [
    ("clk-cpu", SysClock::CPU),
    ("clk-apb0", SysClock::APB0),
    ("clk-apb1", SysClock::APB1),
    ("clk-apb2", SysClock::APB2),
    ("clk-ai", SysClock::AI),
    ("clk-dvp", SysClock::DVP),
    ("clk-spi0", SysClock::SPI0),
    ("clk-spi1", SysClock::SPI1),
    ("clk-spi3", SysClock::SPI3),
    ("clk-i2s0", SysClock::I2S0),
    ("clk-i2s1", SysClock::I2S1),
    ("clk-i2s2", SysClock::I2S2),
    ("clk-i2c0", SysClock::I2C0),
    ("clk-i2c1", SysClock::I2C1),
    ("clk-i2c2", SysClock::I2C2),
    ("clk-timer0", SysClock::TIMER0),
    ("clk-timer1", SysClock::TIMER1),
    ("clk-timer2", SysClock::TIMER2),
    ("clk-wdt0", SysClock::WDT0),
    ("clk-wdt1", SysClock::WDT1),
];

/// `peri_reset`'s bits, as the `rst-<name>` outputs.
const PERI_RESETS: [(u32, &str); 28] = [
    (0, "rst-rom"),
    (1, "rst-dma"),
    (2, "rst-ai"),
    (3, "rst-dvp"),
    (4, "rst-fft"),
    (5, "rst-gpio"),
    (6, "rst-spi0"),
    (7, "rst-spi1"),
    (8, "rst-spi2"),
    (9, "rst-spi3"),
    (10, "rst-i2s0"),
    (11, "rst-i2s1"),
    (12, "rst-i2s2"),
    (13, "rst-i2c0"),
    (14, "rst-i2c1"),
    (15, "rst-i2c2"),
    (16, "rst-uart1"),
    (17, "rst-uart2"),
    (18, "rst-uart3"),
    (19, "rst-aes"),
    (20, "rst-fpioa"),
    (21, "rst-timer0"),
    (22, "rst-timer1"),
    (23, "rst-timer2"),
    (24, "rst-wdt0"),
    (25, "rst-wdt1"),
    (26, "rst-sha"),
    (29, "rst-rtc"),
];

/// `peri`'s XIP enables, as the `xip-spiN` outputs (SDK `sysctl.h`,
/// `sysctl_peri_t`).
const XIP_ENABLES: [(u32, &str); 4] = [
    (12, "xip-spi0"),
    (13, "xip-spi1"),
    (14, "xip-spi2"),
    (15, "xip-spi3"),
];

/// The DMA requests (`sysctl_dma_select_t`) and channels.
const DMA_REQUESTS: usize = 33;
const DMA_CHANNELS: usize = 6;
const RESET_PIN: &str = "reset";
const WDT_PINS: [&str; 2] = ["wdt0-reset", "wdt1-reset"];

/// The clock tree's rates, computed from the registers.
struct Tree<'a> {
    r: &'a [u32; WORDS],
    in0: Rational,
}

impl Tree<'_> {
    fn field(&self, word: usize, shift: u32, width: u32) -> u64 {
        u64::from((self.r[word] >> shift) & ((1 << width) - 1))
    }

    /// PLL `n`'s output; zero while it produces nothing.
    fn pll(&self, n: usize) -> Rational {
        let cfg = self.r[PLL0 + n];
        let fin = match n {
            2 => match (cfg >> 26) & 3 {
                0 => self.in0,
                1 => self.pll(0),
                2 => self.pll(1),
                _ => Rational::integer(0),
            },
            _ => self.in0,
        };
        if cfg & PLL_OUT_EN == 0 {
            return Rational::integer(0);
        }
        if cfg & PLL_BYPASS != 0 {
            return fin;
        }
        if cfg & PLL_PWRD == 0 || cfg & PLL_RESET != 0 {
            return Rational::integer(0);
        }
        let nr = u64::from(cfg & 0xf) + 1;
        let nf = u64::from((cfg >> 4) & 0x3f) + 1;
        let od = u64::from((cfg >> 10) & 0xf) + 1;
        fin.checked_scale(nf, nr * od).unwrap_or(Rational::integer(0))
    }

    fn aclk(&self) -> Rational {
        if self.r[CLK_SEL0] & 1 == 0 {
            self.in0
        } else {
            let shift = self.field(CLK_SEL0, 1, 2);
            self.div(self.pll(0), 2 << shift)
        }
    }

    fn div(&self, rate: Rational, by: u64) -> Rational {
        rate.checked_scale(1, by).unwrap_or(Rational::integer(0))
    }

    /// `source / ((threshold + 1) × 2)`.
    fn even(&self, source: Rational, word: usize, shift: u32, width: u32) -> Rational {
        self.div(source, (self.field(word, shift, width) + 1) * 2)
    }

    /// `source / (threshold + 1)`.
    fn gated(&self, source: Rational, word: usize, shift: u32, width: u32) -> Rational {
        self.div(source, self.field(word, shift, width) + 1)
    }

    fn select(&self, bit: u32) -> Rational {
        if self.r[CLK_SEL0] & (1 << bit) != 0 {
            self.pll(0)
        } else {
            self.in0
        }
    }

    fn hz(&self, clock: SysClock) -> Rational {
        let th = |n: usize| CLK_TH0 + n;
        match clock {
            SysClock::PLL0 => self.pll(0),
            SysClock::PLL1 => self.pll(1),
            SysClock::PLL2 => self.pll(2),
            SysClock::CPU | SysClock::DMA | SysClock::FFT | SysClock::ACLK | SysClock::HCLK => {
                self.aclk()
            }
            SysClock::SRAM0 => self.gated(self.aclk(), th(0), 0, 4),
            SysClock::SRAM1 => self.gated(self.aclk(), th(0), 4, 4),
            SysClock::AI => self.gated(self.pll(1), th(0), 8, 4),
            SysClock::DVP => self.gated(self.aclk(), th(0), 12, 4),
            SysClock::ROM => self.gated(self.aclk(), th(0), 16, 4),
            SysClock::APB0 => self.gated(self.aclk(), CLK_SEL0, 3, 3),
            SysClock::APB1 | SysClock::AES | SysClock::OTP => {
                self.gated(self.aclk(), CLK_SEL0, 6, 3)
            }
            SysClock::APB2 => self.gated(self.aclk(), CLK_SEL0, 9, 3),
            SysClock::GPIO
            | SysClock::UART1
            | SysClock::UART2
            | SysClock::UART3
            | SysClock::FPIOA
            | SysClock::SHA => self.gated(self.aclk(), CLK_SEL0, 3, 3),
            SysClock::SPI0 => self.even(self.pll(0), th(1), 0, 8),
            SysClock::SPI1 => self.even(self.pll(0), th(1), 8, 8),
            SysClock::SPI2 => self.even(self.pll(0), th(1), 16, 8),
            SysClock::SPI3 => self.even(self.select(12), th(1), 24, 8),
            SysClock::TIMER0 => self.even(self.select(13), th(2), 0, 8),
            SysClock::TIMER1 => self.even(self.select(14), th(2), 8, 8),
            SysClock::TIMER2 => self.even(self.select(15), th(2), 16, 8),
            SysClock::I2S0 => self.even(self.pll(2), th(3), 0, 16),
            SysClock::I2S1 => self.even(self.pll(2), th(3), 16, 16),
            SysClock::I2S2 => self.even(self.pll(2), th(4), 0, 16),
            SysClock::I2C0 => self.even(self.pll(0), th(5), 8, 8),
            SysClock::I2C1 => self.even(self.pll(0), th(5), 16, 8),
            SysClock::I2C2 => self.even(self.pll(0), th(5), 24, 8),
            SysClock::WDT0 => self.even(self.in0, th(6), 0, 8),
            SysClock::WDT1 => self.even(self.in0, th(6), 8, 8),
            SysClock::RTC | SysClock::IN0 => self.in0,
            _ => Rational::integer(0),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    regs: [u32; WORDS],
    /// The DMA request lines' levels, bit n for `dma-req<n>`.
    dma_req: u64,
}

impl State {
    fn boot(reset_status: u32) -> State {
        let mut regs = BOOT;
        regs[RESET_STATUS] = reset_status;
        State { regs, dma_req: 0 }
    }

    fn read(&self, word: usize) -> u32 {
        match word {
            PLL_LOCK => {
                let mut v = self.regs[PLL_LOCK];
                for n in 0..3 {
                    let cfg = self.regs[PLL0 + n];
                    if cfg & PLL_PWRD != 0 && cfg & PLL_RESET == 0 {
                        v |= 3 << (8 * n);
                    }
                }
                v
            }
            _ => self.regs[word],
        }
    }

    /// A write's effect on its register. Returns whether it asked for a
    /// soft reset.
    fn write(&mut self, word: usize, value: u32, mask: u32) -> bool {
        match word {
            SOFT_RESET => value & mask & 1 != 0,
            RESET_STATUS => {
                if value & mask & RESET_STS_CLR != 0 {
                    self.regs[RESET_STATUS] &= !RESET_STS;
                }
                false
            }
            _ => {
                let mask = mask & WRITABLE[word];
                self.regs[word] = (self.regs[word] & !mask) | (value & mask);
                false
            }
        }
    }

    /// The request channel `ch` follows, if any.
    fn selected(&self, ch: usize) -> Option<usize> {
        let field = if ch < 5 {
            (self.regs[DMA_SEL0] >> (6 * ch)) & 0x3f
        } else {
            self.regs[DMA_SEL1] & 0x3f
        } as usize;
        (field < DMA_REQUESTS).then_some(field)
    }

    fn dma_channels(&self) -> [bool; DMA_CHANNELS] {
        core::array::from_fn(|ch| {
            self.selected(ch)
                .is_some_and(|req| self.dma_req & (1 << req) != 0)
        })
    }
}

/// The clock tree a sibling block may ask for rates: this block's
/// [`ExportId::CLOCK_TREE`], through
/// `BindCtx::export_as::<ClockTree>(path, ExportId::CLOCK_TREE)`.
#[derive(Debug)]
pub struct ClockTree {
    regs: Weak<Registers>,
}

impl ClockTree {
    /// The exact rate of `clock` in hertz now; zero while it is stopped.
    #[must_use]
    pub fn hz(&self, clock: SysClock) -> Rational {
        self.regs
            .upgrade()
            .map_or(Rational::integer(0), |regs| regs.hz(clock))
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    /// The crystal the named clock objects are declared against.
    reference: u64,
    /// Which object the machine file named for each output: an index into
    /// [`OUTPUTS`].
    named: Vec<(usize, String)>,
    /// The domains those names resolved to, at bind.
    domains: Mutex<Vec<(usize, DomainId)>>,
    /// What each of `domains` was last asked to run at.
    asked: Mutex<Vec<Option<Rational>>>,
    control: Mutex<Option<Arc<ClockControl>>>,
    reset_out: Mutex<Option<WireSource>>,
    dma_out: Mutex<[Option<WireSource>; DMA_CHANNELS]>,
    /// The `rst-<block>` and `xip-spiN` outputs: the register word and the
    /// bit each follows.
    rst_out: Mutex<Vec<(usize, u32, WireSource)>>,
    machine: Mutex<Option<Arc<MachineReset>>>,
    /// The sinks handed out; a net holds its sinks weakly.
    sinks: Mutex<Vec<Arc<InPin>>>,
}

impl Registers {
    fn hz(&self, clock: SysClock) -> Rational {
        let regs = self.state.lock().regs;
        Tree {
            r: &regs,
            in0: Rational::integer(self.reference),
        }
        .hz(clock)
    }

    /// Drive everything derived from the registers: the DMA channels, the
    /// peripheral resets and the clock domains. No lock held on entry; none
    /// held across an outward call.
    fn refresh(&self) {
        let state = *self.state.lock();
        self.drive_dma(&state);
        let rst: Vec<(usize, u32, WireSource)> = self.rst_out.lock().clone();
        for (word, bit, line) in rst {
            line.set(Level::from_bool(state.regs[word] & (1 << bit) != 0));
        }
        self.drive_domains(&state.regs);
    }

    fn drive_dma(&self, state: &State) {
        let levels = state.dma_channels();
        let outs = self.dma_out.lock().clone();
        for (out, level) in outs.iter().zip(levels) {
            if let Some(out) = out {
                out.set(Level::from_bool(level));
            }
        }
    }

    /// Ask the scheduler to run each named output's domain at its rate,
    /// relative to the crystal every one is declared against. A stopped
    /// output asks for nothing.
    fn drive_domains(&self, regs: &[u32; WORDS]) {
        let control = self.control.lock().clone();
        let Some(control) = control else { return };
        let reference = Rational::integer(self.reference);
        let tree = Tree {
            r: regs,
            in0: reference,
        };
        let domains = self.domains.lock().clone();
        let mut requests = Vec::new();
        {
            let mut asked = self.asked.lock();
            asked.resize(domains.len(), None);
            for (i, &(output, domain)) in domains.iter().enumerate() {
                let hz = tree.hz(OUTPUTS[output].1);
                let Some(ratio) = hz.checked_div(reference) else {
                    continue;
                };
                if ratio.is_zero() || asked[i] == Some(ratio) {
                    continue;
                }
                asked[i] = Some(ratio);
                requests.push((domain, ratio));
            }
        }
        for (domain, ratio) in requests {
            control.request_ratio(domain, ratio);
        }
    }

    /// The chip resets: this block to its reset values with `status` added
    /// to `reset_status`, then the harts (or the machine).
    fn chip_reset(&self, status: u32) {
        {
            let mut s = self.state.lock();
            let kept = s.regs[RESET_STATUS] & RESET_STS;
            let dma_req = s.dma_req;
            *s = State::boot(kept | status);
            s.dma_req = dma_req;
        }
        self.refresh();
        let out = self.reset_out.lock().clone();
        if let Some(out) = out {
            out.set(Level::High);
            out.set(Level::Low);
        }
        // The whole chip resets, not only the harts: a warm machine reset,
        // which keeps `reset_status` (see `Device::reset`).
        let machine = self.machine.lock().clone();
        if let Some(machine) = machine {
            machine.request();
        }
    }

    fn input(&self, which: Input, high: bool) {
        match which {
            Input::DmaReq(n) => {
                let state = {
                    let mut s = self.state.lock();
                    s.dma_req = (s.dma_req & !(1 << n)) | (u64::from(high) << n);
                    *s
                };
                self.drive_dma(&state);
            }
            Input::Wdt(n) => {
                if high {
                    self.chip_reset(if n == 0 { WDT0_RESET_STS } else { WDT1_RESET_STS });
                }
            }
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // No register here has a read side effect.
        let state = self.state.lock();
        read_lanes(offset, dst, |word| match (word / 4) as usize {
            w if w < WORDS => state.read(w),
            _ => 0,
        })
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let mut soft = false;
        {
            let mut state = self.state.lock();
            let before = *state;
            write_lanes(offset, src, |word, value, mask| {
                let w = (word / 4) as usize;
                if w < WORDS {
                    soft |= state.write(w, value, mask);
                }
            })?;
            if soft && attrs.debug {
                // A debugger's write must not reset the chip.
                *state = before;
                return Err(BusError::BadAccess);
            }
        }
        if soft {
            self.chip_reset(SOFT_RESET_STS);
        } else {
            self.refresh();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

#[derive(Debug, Clone, Copy)]
enum Input {
    DmaReq(u32),
    Wdt(u32),
}

#[derive(Debug)]
struct InPin {
    regs: Weak<Registers>,
    which: Input,
    inputs: FanIn,
}

impl WireSink for InPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        let before = self.inputs.resolve(Resolve::Or).is_high();
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if high != before
            && let Some(regs) = self.regs.upgrade()
        {
            regs.input(self.which, high);
        }
    }
}

/// The K210 system controller.
#[derive(Debug)]
pub struct Sysctl {
    regs: Arc<Registers>,
    tree: Arc<ClockTree>,
    region: RegionRef,
}

impl Sysctl {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a property of the wrong kind or value, or one
    /// this class does not know.
    pub fn new(props: &Props) -> Result<Sysctl> {
        let mut r = props.reader();
        let reference = r.or("reference", IN0_HZ)?;
        if reference == 0 {
            return Err(Error::Property(String::from(
                "`reference` is the crystal's rate and cannot be zero",
            )));
        }
        let mut named = Vec::new();
        for (index, (prop, _)) in OUTPUTS.iter().enumerate() {
            if let Some(name) = r.optional_str(prop)? {
                named.push((index, String::from(name)));
            }
        }
        r.finish()?;
        Ok(Sysctl::build(reference, named))
    }

    fn build(reference: u64, named: Vec<(usize, String)>) -> Sysctl {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::boot(PIN_RESET_STS)),
            reference,
            named,
            domains: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            asked: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            control: Mutex::with_rank(LockRank::LEAF, None),
            reset_out: Mutex::with_rank(LockRank::LEAF, None),
            dma_out: Mutex::with_rank(LockRank::LEAF, Default::default()),
            rst_out: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            machine: Mutex::with_rank(LockRank::LEAF, None),
            sinks: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        });
        let tree = Arc::new(ClockTree {
            regs: Arc::downgrade(&regs),
        });
        let region = Arc::new(Region::io(
            "sysctl",
            BLOCK_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Sysctl { regs, tree, region }
    }

    /// The exact rate of `clock` in hertz now.
    #[must_use]
    pub fn hz(&self, clock: SysClock) -> Rational {
        self.regs.hz(clock)
    }

    fn numbered(port: &str, prefix: &str, count: usize) -> Option<usize> {
        let n: usize = port.strip_prefix(prefix)?.parse().ok()?;
        (n < count && port == format!("{prefix}{n}")).then_some(n)
    }
}

impl Default for Sysctl {
    fn default() -> Sysctl {
        Sysctl::build(IN0_HZ, Vec::new())
    }
}

impl Device for Sysctl {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // What a soft or watchdog reset asks for: the whole chip.
        *self.regs.machine.lock() = Some(ctx.machine_reset()?);
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let mut s = self.regs.state.lock();
            let status = if kind.is_power_on() {
                PIN_RESET_STS
            } else {
                s.regs[RESET_STATUS]
            };
            let dma_req = s.dma_req;
            *s = State::boot(status);
            s.dma_req = dma_req;
        }
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for word in s.regs {
            w.write_u32(word)?;
        }
        w.write_u64(s.dma_req)
        // The rates are derived; the domains and the wires are wiring.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::boot(0);
        for (w, word) in s.regs.iter_mut().enumerate() {
            let value = r.read_u32()?;
            *word = match w {
                GIT_ID | CLK_FREQ => BOOT[w],
                RESET_STATUS => value & RESET_STS,
                _ => value & WRITABLE[w],
            };
        }
        s.dma_req = r.read_u64()?;
        if s.dma_req >> DMA_REQUESTS != 0 {
            return Err(Error::State(format!(
                "SYSCTL snapshot raises DMA requests beyond {}",
                DMA_REQUESTS - 1
            )));
        }
        *self.regs.state.lock() = s;
        Ok(())
    }

    fn after_load(&self) {
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == ExportId::CLOCK_TREE).then(|| Export::Opaque(Arc::clone(&self.tree) as Arc<_>))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == RESET_PIN {
            source.set(Level::Low);
            *self.regs.reset_out.lock() = Some(source);
        } else if let Some(ch) = Sysctl::numbered(port, "dma-ch", DMA_CHANNELS) {
            self.regs.dma_out.lock()[ch] = Some(source);
        } else if let Some(&(bit, _)) = PERI_RESETS.iter().find(|(_, name)| *name == port) {
            self.regs.rst_out.lock().push((PERI_RESET, bit, source));
        } else if let Some(&(bit, _)) = XIP_ENABLES.iter().find(|(_, name)| *name == port) {
            self.regs.rst_out.lock().push((PERI, bit, source));
        } else {
            return Err(Error::Config {
                at: String::from(port),
                message: format!(
                    "a `{CLASS_NAME}` drives `reset`, `dma-ch0`…`dma-ch5`, `xip-spi0`…`xip-spi3` \
                     and `rst-<block>`; \
                     not `{port}`"
                ),
            });
        }
        self.regs.refresh();
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let which = if let Some(n) = Sysctl::numbered(port, "dma-req", DMA_REQUESTS) {
            Input::DmaReq(n as u32)
        } else {
            Input::Wdt(WDT_PINS.iter().position(|p| *p == port)? as u32)
        };
        let line = match which {
            Input::DmaReq(n) => n,
            Input::Wdt(n) => DMA_REQUESTS as u32 + n,
        };
        let pin = Arc::new(InPin {
            regs: Arc::downgrade(&self.regs),
            which,
            inputs: FanIn::new(sources),
        });
        self.regs.sinks.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line })
    }

    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        *self.regs.control.lock() = Some(control);
        self.regs.asked.lock().clear();
        // The domains were declared at whatever the machine file wrote; the
        // first request says what the boot ROM left.
        let regs = self.regs.state.lock().regs;
        self.regs.drive_domains(&regs);
    }
}

impl Instance for Sysctl {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        let mut resolved = Vec::with_capacity(self.regs.named.len());
        for (output, name) in &self.regs.named {
            let domain = ctx.peer(name)?.domain().ok_or_else(|| Error::Config {
                at: String::from(ctx.path()),
                message: format!(
                    "`{}` names `{name}`, which has no clock domain of its own; declare it as \
                     `object {name} \"clock\" {{ clock = <the 26 MHz crystal> * a / b }}`",
                    OUTPUTS[*output].0
                ),
            })?;
            resolved.push((*output, domain));
        }
        *self.regs.domains.lock() = resolved;
        Ok(())
    }
}

const fn clock_prop(name: &'static str) -> PropertySpec {
    PropertySpec {
        name,
        kind: ValueKind::Str,
        required: false,
        summary: "the clock object this output re-rates; it must be declared directly against \
                  the crystal",
    }
}

/// The `k210.sysctl` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "K210 system controller: PLLs, clock selects and dividers that re-rate the \
              machine's clock domains, soft and peripheral resets, and DMA request routing",
    properties: &[
        PropertySpec {
            name: "reference",
            kind: ValueKind::Uint,
            required: false,
            summary: "the crystal on IN0, which the named clock objects are declared against, \
                      in Hz (default 26000000)",
        },
        clock_prop("clk-cpu"),
        clock_prop("clk-apb0"),
        clock_prop("clk-apb1"),
        clock_prop("clk-apb2"),
        clock_prop("clk-ai"),
        clock_prop("clk-dvp"),
        clock_prop("clk-spi0"),
        clock_prop("clk-spi1"),
        clock_prop("clk-spi3"),
        clock_prop("clk-i2s0"),
        clock_prop("clk-i2s1"),
        clock_prop("clk-i2s2"),
        clock_prop("clk-i2c0"),
        clock_prop("clk-i2c1"),
        clock_prop("clk-i2c2"),
        clock_prop("clk-timer0"),
        clock_prop("clk-timer1"),
        clock_prop("clk-timer2"),
        clock_prop("clk-wdt0"),
        clock_prop("clk-wdt1"),
    ],
    construct: |props| Ok(Box::new(Sysctl::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sysctl::new(props)?)))
}

/// What the validator should know about `k210.sysctl`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("reference", ValueKind::Uint))
        .region("")
        .region("regs")
        .port(RESET_PIN, PortDir::Out)
        .port_bank("dma-req", PortDir::In, DMA_REQUESTS as u32)
        .port_bank("dma-ch", PortDir::Out, DMA_CHANNELS as u32);
    for (prop, _) in OUTPUTS {
        schema = schema.prop(PropSchema::new(prop, ValueKind::Str));
    }
    for &(_, port) in PERI_RESETS.iter().chain(&XIP_ENABLES) {
        schema = schema.port(port, PortDir::Out);
    }
    for port in WDT_PINS {
        schema = schema.port(port, PortDir::In);
    }
    vec![schema]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::clock::ClockForest;
    use crate::dev::k210::fpioa::testkit::{drive_into, probe, read, read_debug, write};

    const MHZ: u64 = 1_000_000;

    fn reg(word: usize) -> u64 {
        4 * word as u64
    }

    fn rd(dev: &Sysctl, word: usize) -> u32 {
        read(&*dev.regs, reg(word))
    }

    fn wr(dev: &Sysctl, word: usize, value: u32) {
        write(&*dev.regs, reg(word), value);
    }

    /// A bitfield store the way C compiles one on a volatile struct: read,
    /// modify, write the word.
    fn field(dev: &Sysctl, word: usize, shift: u32, width: u32, value: u32) {
        let mask = ((1u32 << width) - 1) << shift;
        let old = rd(dev, word);
        wr(dev, word, (old & !mask) | ((value << shift) & mask));
    }

    /// A Sysctl with `clk-cpu` and `clk-apb0` on domains of a forest, as
    /// bind and the machine layer would leave it.
    fn board() -> (Sysctl, Arc<ClockControl>, [DomainId; 2]) {
        let dev = Sysctl::default();
        let mut forest = ClockForest::new();
        let xtal = forest
            .add_oscillator("xtal", Rational::integer(IN0_HZ))
            .unwrap();
        let cpu = forest.add_domain("clk_cpu", xtal, 15, 1).unwrap();
        let apb0 = forest.add_domain("clk_apb0", xtal, 15, 2).unwrap();
        *dev.regs.domains.lock() = vec![(0, cpu), (1, apb0)];
        let control = Arc::new(ClockControl::new());
        Device::attach_clock_control(&dev, Arc::clone(&control));
        (dev, control, [cpu, apb0])
    }

    fn asked(control: &ClockControl, domain: DomainId) -> Option<Rational> {
        control
            .take()
            .iter()
            .rev()
            .find(|r| r.domain == domain)
            .map(|r| r.ratio())
    }

    #[test]
    fn reset_values_and_read_back() {
        let dev = Sysctl::default();
        assert_eq!(rd(&dev, GIT_ID), GIT_ID_VALUE);
        assert_eq!(rd(&dev, CLK_FREQ), 26_000_000);
        assert_eq!(rd(&dev, PLL0), 0x022E_C7B0);
        assert_eq!(rd(&dev, PLL_LOCK), 3, "PLL0 locked, PLL1/2 powered down");
        assert_eq!(rd(&dev, CLK_SEL0), 0x249);
        assert_eq!(rd(&dev, RESET_STATUS), PIN_RESET_STS);
        assert_eq!(rd(&dev, DMA_SEL0), 0);
        assert_eq!(dev.hz(SysClock::CPU), Rational::integer(390 * MHZ));
        assert_eq!(dev.hz(SysClock::APB0), Rational::integer(195 * MHZ));
        assert_eq!(dev.hz(SysClock::SPI0), Rational::integer(390 * MHZ));
        assert_eq!(dev.hz(SysClock::TIMER0), Rational::integer(13 * MHZ));
        assert!(dev.hz(SysClock::AI).is_zero(), "PLL1 is off");
        // Read-only words ignore writes; reserved bits read zero.
        wr(&dev, GIT_ID, 0);
        assert_eq!(rd(&dev, GIT_ID), GIT_ID_VALUE);
        for (w, mask) in WRITABLE.iter().enumerate() {
            if *mask == 0 || w == SOFT_RESET || w == PLL_LOCK {
                continue;
            }
            wr(&dev, w, 0xFFFF_FFFF);
            assert_eq!(rd(&dev, w), *mask, "word {w}");
        }
        wr(&dev, SOFT_RESET, 0);
        assert_eq!(rd(&dev, SOFT_RESET), 0);
        assert_eq!(rd(&dev, 0x7C / 4), 0);
    }

    /// `sysctl_pll_set_freq(SYSCTL_PLL0, 806000000)`, register for register:
    /// the dividers are the ones `sysctl_pll_source_set_freq` would write
    /// for 806 MHz (NR 1, NF 62, OD 2).
    fn sdk_pll0_set_freq(dev: &Sysctl) {
        field(dev, CLK_SEL0, 0, 1, 0); // ACLK to IN0
        field(dev, PLL0, 25, 1, 0); // pll_out_en = 0
        field(dev, PLL0, 21, 1, 0); // pll_pwrd = 0
        let cfg = rd(dev, PLL0) & !0x000F_FFFF;
        wr(dev, PLL0, cfg | pll(0, 61, 1)); // the atomic write of the dividers
        field(dev, PLL0, 21, 1, 1); // power on
        field(dev, PLL0, 20, 1, 0); // reset pulse
        field(dev, PLL0, 20, 1, 1);
        assert_eq!(rd(dev, PLL_LOCK) & 3, 0, "in reset: not locked");
        field(dev, PLL0, 20, 1, 0);
        let mut polls = 0;
        while rd(dev, PLL_LOCK) & 3 != 3 {
            field(dev, PLL_LOCK, 2, 1, 1); // sysctl_pll_clear_slip
            polls += 1;
            assert!(polls < 10, "the lock loop terminates");
        }
        field(dev, PLL0, 25, 1, 1); // pll_out_en = 1
        field(dev, CLK_SEL0, 0, 1, 1); // ACLK back to PLL0
    }

    #[test]
    fn pll_programming_re_rates_the_cpu() {
        let (dev, control, [cpu, apb0]) = board();
        // At attach: what the boot ROM left, 390 MHz = 26 MHz × 15.
        let batch = control.take();
        assert!(batch.iter().any(|r| r.domain == cpu && r.ratio() == Rational::integer(15)));
        assert!(
            batch
                .iter()
                .any(|r| r.domain == apb0 && r.ratio() == Rational::new(15, 2).unwrap())
        );
        // Switching ACLK to IN0 is asked for too.
        field(&dev, CLK_SEL0, 0, 1, 0);
        assert_eq!(asked(&control, cpu), Some(Rational::ONE));
        field(&dev, CLK_SEL0, 0, 1, 1);
        let _ = control.take();

        sdk_pll0_set_freq(&dev);
        assert_eq!(dev.hz(SysClock::PLL0), Rational::integer(806 * MHZ));
        assert_eq!(dev.hz(SysClock::CPU), Rational::integer(403 * MHZ));
        assert_eq!(asked(&control, cpu), Some(Rational::new(31, 2).unwrap()));
        // sysctl_clock_set_threshold(SYSCTL_THRESHOLD_APB0, 3): ACLK / 4.
        field(&dev, CLK_SEL0, 3, 3, 3);
        assert_eq!(asked(&control, apb0), Some(Rational::new(31, 8).unwrap()));
        // Nothing moved, nothing asked.
        field(&dev, CLK_EN_PERI, 0, 1, 1);
        assert!(control.take().is_empty());
    }

    #[test]
    fn the_cpu_divider_and_the_pll2_input_select() {
        let dev = Sysctl::default();
        // aclk_divider_sel = 1: PLL0 / 4.
        field(&dev, CLK_SEL0, 1, 2, 1);
        assert_eq!(dev.hz(SysClock::CPU), Rational::integer(195 * MHZ));
        // PLL2 from PLL0 (780 MHz) / 2 × 1, powered, out.
        wr(&dev, PLL0 + 2, pll(1, 0, 0) | (1 << 26) | PLL_PWRD | PLL_OUT_EN);
        assert_eq!(dev.hz(SysClock::PLL2), Rational::integer(390 * MHZ));
        assert_eq!(rd(&dev, PLL_LOCK), 0x03_0003);
        // Bypassed: the input passes through.
        field(&dev, PLL0 + 2, 23, 1, 1);
        assert_eq!(dev.hz(SysClock::PLL2), Rational::integer(780 * MHZ));
    }

    #[test]
    fn dma_select_routes_a_request_to_a_channel() {
        let dev = Sysctl::default();
        let (_w, ch1) = probe(&dev, "dma-ch1");
        let (_w5, ch5) = probe(&dev, "dma-ch5");
        let (_wr, sha) = drive_into(&dev, "dma-req21");
        sha.set(Level::High);
        assert!(!ch1.high(), "channel 1 listens to SSI0_RX");
        // sysctl_dma_select(SYSCTL_DMA_CHANNEL_1, SYSCTL_DMA_SELECT_SHA_RX_REQ).
        field(&dev, DMA_SEL0, 6, 6, 21);
        assert!(ch1.high());
        sha.set(Level::Low);
        assert!(!ch1.high());
        field(&dev, DMA_SEL1, 0, 6, 21);
        sha.set(Level::High);
        assert!(ch5.high());
        // A selector above 32 selects nothing.
        field(&dev, DMA_SEL1, 0, 6, 40);
        assert!(!ch5.high());
    }

    #[test]
    fn the_xip_enables_drive_their_outputs() {
        let dev = Sysctl::default();
        let (_w, xip3) = probe(&dev, "xip-spi3");
        let (_w0, xip0) = probe(&dev, "xip-spi0");
        assert!(!xip3.high());
        // `sysctl->peri.spi3_xip_en = 1`, as Kboot writes it.
        field(&dev, PERI, 15, 1, 1);
        assert!(xip3.high());
        assert!(!xip0.high());
        field(&dev, PERI, 15, 1, 0);
        assert!(!xip3.high());
    }

    #[test]
    fn soft_reset_pulses_reset_and_reports_itself() {
        use crate::core::device::Deferred;
        use crate::core::hosts::HostObjects;
        use crate::core::space::RequesterId;

        let dev = Sysctl::default();
        let hosts = HostObjects::new();
        let mut deferred = Deferred::new();
        let mut ctx = RealizeCtx::new("sysctl", RequesterId::default(), &mut deferred, &hosts);
        Device::realize(&dev, &mut ctx).unwrap();
        let machine = MachineReset::open(&hosts).unwrap();
        let (_w, reset) = probe(&dev, "reset");
        let (_w2, rst_dma) = probe(&dev, "rst-dma");
        field(&dev, PERI_RESET, 1, 1, 1);
        assert!(rst_dma.high());
        field(&dev, CLK_SEL0, 1, 2, 2);
        // sysctl_reset(SYSCTL_RESET_SOC).
        field(&dev, SOFT_RESET, 0, 1, 1);
        assert_eq!(reset.rises(), 1);
        assert!(!reset.high());
        assert_eq!(machine.take(), Some(ResetKind::Warm), "the whole chip resets");
        assert_eq!(rd(&dev, CLK_SEL0), 0x249, "the block reset too");
        assert!(!rst_dma.high());
        // sysctl_get_reset_status: SOFT, then the clear.
        let status = rd(&dev, RESET_STATUS);
        assert_eq!(status & (WDT0_RESET_STS | WDT1_RESET_STS), 0);
        assert_ne!(status & SOFT_RESET_STS, 0);
        field(&dev, RESET_STATUS, 0, 1, 1);
        assert_eq!(rd(&dev, RESET_STATUS), 0);
        // A watchdog's reset line.
        let (_w3, wdt) = drive_into(&dev, "wdt1-reset");
        wdt.set(Level::High);
        assert_eq!(reset.rises(), 2);
        assert_eq!(rd(&dev, RESET_STATUS), WDT1_RESET_STS);
        // Power-on: a pin reset.
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(rd(&dev, RESET_STATUS), PIN_RESET_STS);
    }

    #[test]
    fn debug_accesses_are_side_effect_free() {
        let dev = Sysctl::default();
        let before = *dev.regs.state.lock();
        for w in 0..WORDS {
            read_debug(&*dev.regs, reg(w));
        }
        assert_eq!(
            dev.regs
                .write(reg(SOFT_RESET), &1u32.to_le_bytes(), MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let saved = Sysctl::default();
        sdk_pll0_set_freq(&saved);
        field(&saved, DMA_SEL0, 12, 6, 7);
        field(&saved, CLK_TH0 + 5, 8, 8, 9);
        field(&saved, RESET_STATUS, 0, 1, 1);
        let (_w, req) = drive_into(&saved, "dma-req7");
        req.set(Level::High);
        let restored = Sysctl::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_eq!(restored.hz(SysClock::CPU), Rational::integer(403 * MHZ));
        assert_eq!(
            restored.hz(SysClock::I2C0),
            Rational::integer(806 * MHZ / 20)
        );
    }
}
