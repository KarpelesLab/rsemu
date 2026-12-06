//! The SAM D5x clock system: OSCCTRL, OSC32KCTRL, GCLK and MCLK as one
//! device (`samd51.clocks`; DS60001507N §14, §15, §28, §29).
//!
//! The four blocks are separate on the bus but not in what they compute: a
//! generic clock generator's rate is its source oscillator's divided down,
//! the DFLL48M's closed loop and a DPLL's reference are generic-clock
//! *channels*, and the CPU's clock is generator 0 divided by `MCLK.CPUDIV`.
//! So, as `st.rcc` does for an STM32, one device holds them all and exposes
//! each as a window: `oscctrl`, `osc32kctrl`, `gclk` (also the `regs`
//! region) and `mclk`.
//!
//! # The oscillators (OSCCTRL, §28; OSC32KCTRL, §29)
//!
//! | Window offset | Register |
//! | --- | --- |
//! | oscctrl `0x00` | `EVCTRL` |
//! | oscctrl `0x04`, `0x08`, `0x0c` | `INTENCLR`, `INTENSET`, `INTFLAG` |
//! | oscctrl `0x10` | `STATUS` |
//! | oscctrl `0x14`, `0x18` | `XOSCCTRL0`, `XOSCCTRL1` |
//! | oscctrl `0x1c`…`0x2c` | `DFLLCTRLA`, `DFLLCTRLB`, `DFLLVAL`, `DFLLMUL`, `DFLLSYNC` |
//! | oscctrl `0x30 + 0x14n` | DPLL*n*: `CTRLA`, `RATIO`, `CTRLB`, `SYNCBUSY`, `STATUS` |
//! | osc32kctrl `0x00`…`0x0c` | `INTENCLR`, `INTENSET`, `INTFLAG`, `STATUS` |
//! | osc32kctrl `0x10`, `0x14`, `0x16`, `0x17`, `0x1c` | `RTCCTRL`, `XOSC32K`, `CFDCTRL`, `EVCTRL`, `OSCULP32K` |
//!
//! * **XOSC0/1** run at the `xosc0`/`xosc1` property's rate when enabled; an
//!   oscillator a board has not fitted (rate 0) never becomes ready.
//! * **DFLL48M** runs at 48 MHz in open loop (its reset state: enabled,
//!   on demand, feeding generator 0). In closed loop (`DFLLCTRLB.MODE`) it
//!   runs at `DFLLMUL.MUL` times its reference, generic-clock channel 0
//!   (§28.6.4.2); with `USBCRM` the reference is the USB start-of-frame and
//!   the output 48 MHz. The lock flags rise with the loop.
//! * **DPLL0/1**: `f = f_CKR × (LDR + 1 + LDRFRAC/32)` (§28.6.5), where
//!   `f_CKR` is generic-clock channel 1 or 2, XOSC32K, or XOSC0/1 divided by
//!   `2 × (DIV + 1)` (`DPLLCTRLB.DIV`, §28.8.15). `LOCK` and `CLKRDY` rise
//!   once enabled with a running reference.
//! * **XOSC32K** runs at 32.768 kHz when enabled (and the `xosc32k`
//!   property says a crystal is fitted); **OSCULP32K** always runs.
//!
//! Every oscillator is ready, and every lock achieved, **the moment** it is
//! enabled: start-up and lock times are not modelled, so a firmware's wait on
//! `STATUS` ends at its first read. The ready and lock interrupt flags are
//! raised at that moment, as they would be later on the part. Clock failure
//! detection never fires.
//!
//! # The generators (GCLK, §14)
//!
//! | Window offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST` |
//! | `0x04` | `SYNCBUSY`: always zero |
//! | `0x20 + 4n` | `GENCTRLn`, *n* = 0…11 (generator 0 resets to `0x106`: DFLL48M, enabled) |
//! | `0x80 + 4m` | `PCHCTRLm`, *m* = 0…47: `GEN`, `CHEN`, `WRTLOCK` |
//!
//! A generator's rate is its source's divided by `DIV` (0 and 1 both mean
//! one), or by `2^(DIV+1)` with `DIVSEL` (§14.8.3); `DIV` is eight bits wide
//! except on generator 1, which may also be the source of the others
//! (`SRC` = 3). `GCLK_IN` pads are not modelled and read as stopped.
//! `PCHCTRL.WRTLOCK` locks the channel and the generator it names until the
//! next reset (§14.6.3.4).
//!
//! # The main clock (MCLK, §15)
//!
//! | Window offset | Register |
//! | --- | --- |
//! | `0x01`, `0x02`, `0x03` | `INTENCLR`, `INTENSET`, `INTFLAG`: `CKRDY` |
//! | `0x04`, `0x05` | `HSDIV` (read-only 1), `CPUDIV` |
//! | `0x10`…`0x20` | `AHBMASK`, `APBAMASK`…`APBDMASK` |
//!
//! `CLK_CPU` is generator 0 divided by `CPUDIV`; a write takes effect at once
//! and `CKRDY` stays set. The bus masks are storage: a peripheral whose bus
//! clock is masked still answers (gating is not modelled).
//!
//! # Driving the scheduler's clock domains
//!
//! The rates are exact [`Rational`]s, and — as `st.rcc` does it — the device
//! re-rates the clock domains a board names in its `outputs` property: the
//! keys `cpu` (`CLK_CPU`), `gen0`…`gen11` and `pch0`…`pch47` name
//! `"clock"` objects, each a **direct child** of an oscillator whose rate is
//! the `reference` property (48 MHz by default); the request is the output's
//! rate over the reference. An output whose rate is zero — a stopped
//! generator, a disabled channel — leaves its domain at the rate it had
//! (`st.rcc`'s deviation: stopping a domain is a gate, not a rating). The
//! request reaches the scheduler at its next boundary
//! ([`ClockControl`]).
//!
//! The RTC's clock is not one of them: it keeps the 32.768 kHz can of its
//! own, and the `rtc1k` output says whether `OSC32KCTRL.RTCCTRL` picked a
//! 1.024 kHz source (`ULP1K`, `XOSC1K`) — high — or a 32.768 kHz one, for
//! `samd51.rtc`'s `osc1k` input.
//!
//! Sources: the DS sections above; offsets and reset values from the
//! SAMD51 DFP's `component/oscctrl.h`, `osc32kctrl.h`, `gclk.h`, `mclk.h`
//! (Apache-2.0, © Microchip Technology Inc.). No emulator source of any
//! licence was consulted.

use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::clock::{ClockControl, DomainId, Rational};
use crate::core::device::{DeviceClass, Export, ExportId, PropertySpec, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, Shared, merge};
use crate::machine::realize::BindCtx;
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "samd51.clocks";
const STATE_VERSION: u32 = 1;

/// The generic clock generators.
pub const GENERATORS: usize = 12;
/// The peripheral channels.
pub const CHANNELS: usize = 48;

const WIN_OSCCTRL: usize = 0;
const WIN_OSC32K: usize = 1;
const WIN_GCLK: usize = 2;
const WIN_MCLK: usize = 3;

// OSCCTRL bits.
const XOSCRDY0: u32 = 1 << 0;
const DFLLRDY: u32 = 1 << 8;
const DFLLLCKF: u32 = 1 << 10;
const DFLLLCKC: u32 = 1 << 11;
const OSC_INT_MASK: u32 = 0x0f0f_1f0f;
const ENABLE: u32 = 1 << 1;
const DFLL_MODE: u32 = 1 << 0;
const DFLL_USBCRM: u32 = 1 << 3;

// OSC32KCTRL bits.
const XOSC32KRDY: u32 = 1 << 0;
const O32_INT_MASK: u32 = 0x5;

// GENCTRL bits.
const GENEN: u32 = 1 << 8;
const DIVSEL: u32 = 1 << 12;
const GENCTRL_MASK: u32 = 0xffff_3f0f;
const CHEN: u32 = 1 << 6;
const WRTLOCK: u32 = 1 << 7;

// Generator sources (GENCTRL.SRC).
const SRC_XOSC0: u32 = 0;
const SRC_XOSC1: u32 = 1;
const SRC_GCLKGEN1: u32 = 3;
const SRC_OSCULP32K: u32 = 4;
const SRC_XOSC32K: u32 = 5;
const SRC_DFLL: u32 = 6;
const SRC_DPLL0: u32 = 7;
const SRC_DPLL1: u32 = 8;

/// The DFLL's open-loop and USB-recovery rate.
const DFLL_HZ: u64 = 48_000_000;
/// The 32 kHz oscillators.
const OSC32K_HZ: u64 = 32_768;

/// One DPLL's registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Dpll {
    ctrla: u32,
    ratio: u32,
    ctrlb: u32,
}

impl Dpll {
    const RESET: Dpll = Dpll {
        ctrla: 0x80,
        ratio: 0,
        ctrlb: 0x20,
    };
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    // OSCCTRL
    osc_evctrl: u32,
    osc_ints: Ints,
    xoscctrl: [u32; 2],
    dfllctrla: u32,
    dfllctrlb: u32,
    dfllval: u32,
    dfllmul: u32,
    dpll: [Dpll; 2],
    // OSC32KCTRL
    o32_ints: Ints,
    rtcctrl: u32,
    xosc32k: u32,
    cfdctrl: u32,
    o32_evctrl: u32,
    osculp32k: u32,
    // GCLK
    genctrl: [u32; GENERATORS],
    pchctrl: [u32; CHANNELS],
    // MCLK
    mclk_ints: Ints,
    cpudiv: u32,
    masks: [u32; 5],
}

/// MCLK's bus masks at reset: `AHBMASK`, `APBAMASK`…`APBDMASK`.
const MASKS_RESET: [u32; 5] = [0x00ff_ffff, 0x7ff, 0x1_8056, 0x2000, 0];

impl State {
    fn reset() -> State {
        let mut genctrl = [0; GENERATORS];
        genctrl[0] = 0x106;
        State {
            osc_evctrl: 0,
            osc_ints: Ints::default(),
            xoscctrl: [0x80; 2],
            dfllctrla: 0x82,
            dfllctrlb: 0,
            dfllval: 0,
            dfllmul: 0,
            dpll: [Dpll::RESET; 2],
            o32_ints: Ints::default(),
            rtcctrl: 0,
            xosc32k: 0x2080,
            cfdctrl: 0,
            o32_evctrl: 0,
            osculp32k: 0,
            genctrl,
            pchctrl: [0; CHANNELS],
            mclk_ints: Ints {
                en: 0,
                flag: 1,
            },
            cpudiv: 1,
            masks: MASKS_RESET,
        }
    }

    /// Whether `RTCCTRL.RTCSEL` picks a 1.024 kHz source.
    fn rtc_1k(&self) -> bool {
        matches!(self.rtcctrl & 7, 0 | 4)
    }

    fn gclk_reset(&mut self) {
        let fresh = State::reset();
        self.genctrl = fresh.genctrl;
        self.pchctrl = fresh.pchctrl;
    }
}

/// The board's oscillators, which are properties of the board, not of the
/// chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Board {
    xosc: [u64; 2],
    xosc32k: bool,
}

/// Every rate the device computes, in hertz.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Rates {
    /// The generators' outputs (zero when stopped).
    pub generator: [Rational; GENERATORS],
    /// The peripheral channels' outputs (zero when disabled).
    pub pch: [Rational; CHANNELS],
    /// `CLK_CPU`.
    pub cpu: Rational,
    /// The DFLL48M.
    pub dfll: Rational,
    /// DPLL0 and DPLL1.
    pub dpll: [Rational; 2],
}

const ZERO: Rational = Rational::integer(0);

/// How deep a chain of generator-to-oscillator-to-channel references is
/// followed before it is called a loop and stopped.
const DEPTH: u32 = 8;

impl State {
    fn xosc(&self, board: &Board, n: usize) -> Rational {
        if self.xoscctrl[n] & ENABLE != 0 {
            Rational::integer(board.xosc[n])
        } else {
            ZERO
        }
    }

    fn xosc32k(&self, board: &Board) -> Rational {
        if self.xosc32k & ENABLE != 0 && board.xosc32k {
            Rational::integer(OSC32K_HZ)
        } else {
            ZERO
        }
    }

    fn dfll(&self, board: &Board, depth: u32) -> Rational {
        if self.dfllctrla & ENABLE == 0 {
            return ZERO;
        }
        if self.dfllctrlb & DFLL_MODE == 0 || self.dfllctrlb & DFLL_USBCRM != 0 {
            return Rational::integer(DFLL_HZ);
        }
        let mul = u64::from(self.dfllmul & 0xffff);
        self.channel(board, 0, depth)
            .checked_scale(mul, 1)
            .unwrap_or(ZERO)
    }

    fn dpll(&self, board: &Board, n: usize, depth: u32) -> Rational {
        let d = &self.dpll[n];
        if d.ctrla & ENABLE == 0 {
            return ZERO;
        }
        let reference = match d.ctrlb >> 5 & 7 {
            0 => self.channel(board, 1 + n, depth),
            1 => self.xosc32k(board),
            r @ (2 | 3) => {
                let div = u64::from(d.ctrlb >> 16 & 0x7ff);
                self.xosc(board, r as usize - 2)
                    .checked_scale(1, 2 * (div + 1))
                    .unwrap_or(ZERO)
            }
            _ => ZERO,
        };
        let ldr = u64::from(d.ratio & 0x1fff);
        let frac = u64::from(d.ratio >> 16 & 0x1f);
        reference
            .checked_scale((ldr + 1) * 32 + frac, 32)
            .unwrap_or(ZERO)
    }

    fn source(&self, board: &Board, src: u32, which: usize, depth: u32) -> Rational {
        match src {
            SRC_XOSC0 => self.xosc(board, 0),
            SRC_XOSC1 => self.xosc(board, 1),
            SRC_GCLKGEN1 if which != 1 => self.generator(board, 1, depth),
            SRC_OSCULP32K => Rational::integer(OSC32K_HZ),
            SRC_XOSC32K => self.xosc32k(board),
            SRC_DFLL => self.dfll(board, depth),
            SRC_DPLL0 => self.dpll(board, 0, depth),
            SRC_DPLL1 => self.dpll(board, 1, depth),
            // GCLK_IN pads, and the reserved codes.
            _ => ZERO,
        }
    }

    fn generator(&self, board: &Board, g_index: usize, depth: u32) -> Rational {
        if depth == 0 {
            return ZERO;
        }
        let g = self.genctrl[g_index];
        if g & GENEN == 0 {
            return ZERO;
        }
        let src = self.source(board, g & 0xf, g_index, depth - 1);
        let div_bits = if g_index == 1 { 16u64 } else { 8 };
        let div = u64::from(g >> 16) & ((1 << div_bits) - 1);
        let divisor = if g & DIVSEL != 0 {
            1u64 << (div + 1).min(div_bits + 1)
        } else {
            div.max(1)
        };
        src.checked_scale(1, divisor).unwrap_or(ZERO)
    }

    fn channel(&self, board: &Board, ch: usize, depth: u32) -> Rational {
        let p = self.pchctrl[ch];
        if p & CHEN == 0 {
            return ZERO;
        }
        self.generator(board, (p & 0xf) as usize, depth)
    }

    fn rates(&self, board: &Board) -> Rates {
        let generator: [Rational; GENERATORS] = core::array::from_fn(|g| self.generator(board, g, DEPTH));
        let pch: [Rational; CHANNELS] = core::array::from_fn(|c| {
            let p = self.pchctrl[c];
            match generator.get((p & 0xf) as usize) {
                Some(rate) if p & CHEN != 0 => *rate,
                _ => ZERO,
            }
        });
        let cpu = generator[0]
            .checked_scale(1, u64::from(self.cpudiv.max(1)))
            .unwrap_or(ZERO);
        Rates {
            generator,
            pch,
            cpu,
            dfll: self.dfll(board, DEPTH),
            dpll: [self.dpll(board, 0, DEPTH), self.dpll(board, 1, DEPTH)],
        }
    }

    /// OSCCTRL's `STATUS`, as it stands: every enabled oscillator ready.
    fn osc_status(&self, board: &Board) -> u32 {
        let mut s = 0;
        for n in 0..2 {
            if !self.xosc(board, n).is_zero() {
                s |= XOSCRDY0 << n;
            }
        }
        if self.dfllctrla & ENABLE != 0 {
            s |= DFLLRDY;
            if self.dfllctrlb & DFLL_MODE != 0 {
                s |= DFLLLCKF | DFLLLCKC;
            }
        }
        for n in 0..2 {
            if self.dpll_locked(board, n) {
                // LCKR, and the ratio update complete.
                s |= (1 << 16 | 1 << 19) << (8 * n);
            }
        }
        s
    }

    fn dpll_locked(&self, board: &Board, n: usize) -> bool {
        !self.dpll(board, n, DEPTH).is_zero()
    }

    /// Raise the flags for whatever became ready between `before` and now.
    fn raise(&mut self, board: &Board, before: u32, before32: bool) {
        let after = self.osc_status(board);
        self.osc_ints.flag |= after & !before;
        let rdy32 = !self.xosc32k(board).is_zero();
        if rdy32 && !before32 {
            self.o32_ints.flag |= XOSC32KRDY;
        }
        // A DPLL that lost its lock raises LCKF.
        for n in 0..2 {
            let lckr = (1 << 16) << (8 * n);
            if before & lckr != 0 && after & lckr == 0 {
                self.osc_ints.flag |= (1 << 17) << (8 * n);
            }
        }
    }
}

/// The SAM D5x clock system.
#[derive(Debug)]
pub struct Clocks {
    board: Board,
    reference: u64,
    state: Mutex<State>,
    /// `outputs`, as the machine file named them: the output's key and the
    /// object's name. Configuration, fixed at construction.
    named: Vec<(Output, String)>,
    /// The same, resolved to domains at bind. Derived; never saved.
    domains: Mutex<Vec<(Output, DomainId)>>,
    control: Mutex<Option<Arc<ClockControl>>>,
    /// The rates last asked of each domain, so a write that changes nothing
    /// asks nothing. Derived; never saved.
    driven: Mutex<Vec<(Output, Rational)>>,
    /// The shared half, for [`CLOCKS_PORT`].
    me: Mutex<Weak<Shared<Clocks>>>,
}

/// What a `samd51.clocks` publishes for a sibling that needs the rates
/// themselves rather than a clock domain re-rated to them — the FREQM, which
/// measures one generic clock against another: an opaque handle to the
/// block, downcast to `Shared<Clocks>`, whose [`Clocks::rates`] it asks.
pub const CLOCKS_PORT: ExportId = ExportId(0x5601);

/// One rate the device can drive a domain from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Output {
    /// `CLK_CPU`.
    Cpu,
    /// Generator *n*'s output.
    Gen(u8),
    /// Peripheral channel *n*'s output.
    Pch(u8),
}

impl Output {
    fn parse(key: &str) -> Option<Output> {
        if key == "cpu" {
            return Some(Output::Cpu);
        }
        if let Some(n) = key.strip_prefix("gen") {
            let n: u8 = n.parse().ok()?;
            return (usize::from(n) < GENERATORS).then_some(Output::Gen(n));
        }
        let n: u8 = key.strip_prefix("pch")?.parse().ok()?;
        (usize::from(n) < CHANNELS).then_some(Output::Pch(n))
    }

    fn rate(self, rates: &Rates) -> Rational {
        match self {
            Output::Cpu => rates.cpu,
            Output::Gen(n) => rates.generator[usize::from(n)],
            Output::Pch(n) => rates.pch[usize::from(n)],
        }
    }
}

impl Clocks {
    fn new(board: Board, reference: u64, named: Vec<(Output, String)>) -> Clocks {
        Clocks {
            board,
            reference,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            named,
            domains: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            control: Mutex::with_rank(LockRank::WIRE, None),
            driven: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            me: Mutex::with_rank(LockRank::WIRE, Weak::new()),
        }
    }

    /// Every rate as the registers now set them.
    #[must_use]
    pub fn rates(&self) -> Rates {
        self.state.lock().rates(&self.board)
    }

    /// Ask the scheduler for whatever rates have changed. Called with no
    /// lock of the state held.
    fn drive(&self) {
        let control = self.control.lock().clone();
        let Some(control) = control else { return };
        let domains = self.domains.lock().clone();
        if domains.is_empty() {
            return;
        }
        let rates = self.rates();
        let reference = Rational::integer(self.reference);
        let mut driven = self.driven.lock();
        for (out, domain) in domains {
            let hz = out.rate(&rates);
            if hz.is_zero() {
                continue;
            }
            if driven.iter().any(|(o, r)| *o == out && *r == hz) {
                continue;
            }
            if let Some(ratio) = hz.checked_div(reference) {
                control.request_ratio(domain, ratio);
            }
            driven.retain(|(o, _)| *o != out);
            driven.push((out, hz));
        }
    }

    fn oscctrl_read(&self, s: &State, offset: u32) -> u32 {
        let dpll_word = |off: u32| -> Option<(usize, u32)> {
            let rel = off.checked_sub(0x30)?;
            let n = (rel / 0x14) as usize;
            (n < 2).then_some((n, rel % 0x14))
        };
        match offset {
            0x00 => s.osc_evctrl,
            0x04 | 0x08 => s.osc_ints.en,
            0x0c => s.osc_ints.flag,
            0x10 => s.osc_status(&self.board),
            0x14 => s.xoscctrl[0],
            0x18 => s.xoscctrl[1],
            0x1c => s.dfllctrla,
            0x20 => s.dfllctrlb,
            0x24 => s.dfllval,
            0x28 => s.dfllmul,
            // DFLLSYNC: never busy.
            0x2c => 0,
            o => match dpll_word(o) {
                Some((n, 0x00)) => s.dpll[n].ctrla,
                Some((n, 0x04)) => s.dpll[n].ratio,
                Some((n, 0x08)) => s.dpll[n].ctrlb,
                Some((n, 0x10)) => {
                    let lock = u32::from(s.dpll_locked(&self.board, n));
                    lock | lock << 1
                }
                _ => 0,
            },
        }
    }

    fn oscctrl_write(&self, s: &mut State, offset: u32, value: u32, mask: u32) {
        match offset {
            0x00 => s.osc_evctrl = merge(s.osc_evctrl, value, mask) & 3,
            0x04 => s.osc_ints.clear_enable(value & mask),
            0x08 => s.osc_ints.set_enable(value & mask, OSC_INT_MASK),
            0x0c => s.osc_ints.ack(value & mask),
            0x14 => s.xoscctrl[0] = merge(s.xoscctrl[0], value, mask) & 0x0ff3_ffc6,
            0x18 => s.xoscctrl[1] = merge(s.xoscctrl[1], value, mask) & 0x0ff3_ffc6,
            0x1c => s.dfllctrla = merge(s.dfllctrla, value, mask) & 0xc2,
            0x20 => s.dfllctrlb = merge(s.dfllctrlb, value, mask) & 0xff,
            0x24 => s.dfllval = merge(s.dfllval, value, mask),
            0x28 => s.dfllmul = merge(s.dfllmul, value, mask) & 0xfcff_ffff,
            o if (0x30..0x58).contains(&o) => {
                let n = ((o - 0x30) / 0x14) as usize;
                let d = &mut s.dpll[n];
                match (o - 0x30) % 0x14 {
                    0x00 => d.ctrla = merge(d.ctrla, value, mask) & 0xc2,
                    0x04 => d.ratio = merge(d.ratio, value, mask) & 0x001f_1fff,
                    0x08 => d.ctrlb = merge(d.ctrlb, value, mask) & 0x07ff_ffff,
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn osc32k_read(&self, s: &State, offset: u32) -> u32 {
        match offset {
            0x00 | 0x04 => s.o32_ints.en,
            0x08 => s.o32_ints.flag,
            0x0c => u32::from(!s.xosc32k(&self.board).is_zero()),
            0x10 => s.rtcctrl,
            0x14 => s.xosc32k | s.cfdctrl << 16 | s.o32_evctrl << 24,
            0x1c => s.osculp32k,
            _ => 0,
        }
    }

    fn osc32k_write(&self, s: &mut State, offset: u32, value: u32, mask: u32) {
        match offset {
            0x00 => s.o32_ints.clear_enable(value & mask),
            0x04 => s.o32_ints.set_enable(value & mask, O32_INT_MASK),
            0x08 => s.o32_ints.ack(value & mask),
            0x10 => s.rtcctrl = merge(s.rtcctrl, value, mask) & 7,
            0x14 => {
                // XOSC32K (16 bits, locked by its own WRTLOCK), CFDCTRL and
                // EVCTRL share the word.
                if mask & 0xffff != 0 && s.xosc32k & 1 << 12 == 0 {
                    s.xosc32k = merge(s.xosc32k, value, mask & 0xffff) & 0x77de;
                }
                if mask & 0x00ff_0000 != 0 {
                    s.cfdctrl = value >> 16 & 7;
                }
                if mask & 0xff00_0000 != 0 {
                    s.o32_evctrl = value >> 24 & 1;
                }
            }
            0x1c if s.osculp32k & 1 << 15 == 0 => {
                // CALIB (13:8) is factory trim the model keeps as storage.
                s.osculp32k = merge(s.osculp32k, value, mask) & 0xbf06;
            }
            _ => {}
        }
    }

    fn gclk_read(s: &State, offset: u32) -> u32 {
        match offset {
            0x00 | 0x04 => 0,
            o if (0x20..0x50).contains(&o) => s.genctrl[((o - 0x20) / 4) as usize],
            o if (0x80..0x140).contains(&o) => s.pchctrl[((o - 0x80) / 4) as usize],
            _ => 0,
        }
    }

    fn gclk_write(s: &mut State, offset: u32, value: u32, mask: u32) {
        match offset {
            0x00 if mask & 1 != 0 && value & 1 != 0 => s.gclk_reset(),
            o if (0x20..0x50).contains(&o) => {
                let g = ((o - 0x20) / 4) as usize;
                let locked = s
                    .pchctrl
                    .iter()
                    .any(|p| p & WRTLOCK != 0 && (p & 0xf) as usize == g);
                if !locked {
                    let mut v = merge(s.genctrl[g], value, mask) & GENCTRL_MASK;
                    if g != 1 {
                        // Eight division-factor bits on every generator but 1.
                        v &= 0x00ff_ffff;
                    }
                    s.genctrl[g] = v;
                }
            }
            o if (0x80..0x140).contains(&o) => {
                let c = ((o - 0x80) / 4) as usize;
                if s.pchctrl[c] & WRTLOCK == 0 {
                    s.pchctrl[c] = merge(s.pchctrl[c], value, mask) & 0xcf;
                }
            }
            _ => {}
        }
    }

    fn mclk_read(s: &State, offset: u32) -> u32 {
        match offset {
            // INTENCLR, INTENSET and INTFLAG are bytes 1, 2 and 3 of word 0.
            0x00 => s.mclk_ints.en << 8 | s.mclk_ints.en << 16 | s.mclk_ints.flag << 24,
            0x04 => 1 | s.cpudiv << 8,
            o if (0x10..=0x20).contains(&o) => s.masks[((o - 0x10) / 4) as usize],
            _ => 0,
        }
    }

    fn mclk_write(s: &mut State, offset: u32, value: u32, mask: u32) {
        match offset {
            0x00 => {
                if mask & 0xff00 != 0 {
                    s.mclk_ints.clear_enable(value >> 8 & 1);
                }
                if mask & 0x00ff_0000 != 0 {
                    s.mclk_ints.set_enable(value >> 16, 1);
                }
                if mask & 0xff00_0000 != 0 {
                    s.mclk_ints.ack(value >> 24 & 1);
                }
            }
            0x04 if mask & 0xff00 != 0 => {
                // A power of two from 1 to 128 (§15.8.5); anything else is
                // not a setting the part has, and is ignored.
                let div = value >> 8 & 0xff;
                if div.is_power_of_two() {
                    s.cpudiv = div;
                    s.mclk_ints.flag |= 1;
                }
            }
            o if (0x10..=0x20).contains(&o) => {
                let i = ((o - 0x10) / 4) as usize;
                s.masks[i] = merge(s.masks[i], value, mask);
            }
            _ => {}
        }
    }

    fn access(&self, window: usize, offset: u32, value: u32, mask: u32) {
        {
            let mut s = self.state.lock();
            let before = s.osc_status(&self.board);
            let before32 = !s.xosc32k(&self.board).is_zero();
            match window {
                WIN_OSCCTRL => self.oscctrl_write(&mut s, offset, value, mask),
                WIN_OSC32K => self.osc32k_write(&mut s, offset, value, mask),
                WIN_GCLK => Clocks::gclk_write(&mut s, offset, value, mask),
                WIN_MCLK => Clocks::mclk_write(&mut s, offset, value, mask),
                _ => {}
            }
            s.raise(&self.board, before, before32);
        }
        self.drive();
    }

    fn read_window(&self, window: usize, offset: u32) -> u32 {
        let s = self.state.lock();
        match window {
            WIN_OSCCTRL => self.oscctrl_read(&s, offset),
            WIN_OSC32K => self.osc32k_read(&s, offset),
            WIN_GCLK => Clocks::gclk_read(&s, offset),
            WIN_MCLK => Clocks::mclk_read(&s, offset),
            _ => 0,
        }
    }
}

/// The interrupt lines, NVIC 1 to 7.
const IRQS: [&str; 7] = ["mclk", "xosc0", "xosc1", "dfll", "dpll0", "dpll1", "osc32k"];

impl Peripheral for Clocks {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        *self.me.lock() = Arc::downgrade(shared);
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        if which != CLOCKS_PORT {
            return None;
        }
        let me = self.me.lock().upgrade()?;
        Some(Export::Opaque(me))
    }

    fn window_perid(&self, window: usize) -> Option<u32> {
        // OSCCTRL, OSC32KCTRL, GCLK and MCLK: the DFP's ID_* numbers.
        [4, 5, 7, 2].get(window).copied()
    }

    fn window_pac_exempt(&self, window: usize, offset: u32) -> u32 {
        // Each INTFLAG: OSCCTRL's (§28.5.8), OSC32KCTRL's (§29.5.7) and
        // MCLK's (§15.5.8); GCLK has none (§14.5.8).
        let flag = match window {
            0 => (0x0c, 0x10),
            1 => (0x08, 0x0c),
            3 => (0x03, 0x04),
            _ => return 0,
        };
        periph::exempt_ranges(offset, &[flag])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        self.read_window(WIN_GCLK, offset)
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        self.access(WIN_GCLK, offset, value, mask);
    }

    fn windows(&self) -> &[(&'static str, u64)] {
        &[
            ("oscctrl", periph::BLOCK_BYTES),
            ("osc32kctrl", periph::BLOCK_BYTES),
            ("gclk", periph::BLOCK_BYTES),
            ("mclk", periph::BLOCK_BYTES),
        ]
    }

    fn window_read(&self, _ctx: &mut Ctx<'_>, window: usize, offset: u32, _mask: u32, _debug: bool) -> u32 {
        self.read_window(window, offset)
    }

    fn window_write(&self, ctx: &mut Ctx<'_>, window: usize, offset: u32, value: u32, mask: u32) {
        let before = self.state.lock().rtc_1k();
        self.access(window, offset, value, mask);
        let after = self.state.lock().rtc_1k();
        if before != after {
            ctx.drive(0, Level::from_bool(after));
        }
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &IRQS
    }

    fn outputs(&self) -> &[&'static str] {
        &["rtc1k"]
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        ctx.drive(0, Level::from_bool(self.state.lock().rtc_1k()));
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        let osc = s.osc_ints.pending();
        let mut lines = u32::from(s.mclk_ints.pending() != 0);
        for (bit, group) in [0x5u32, 0xa, 0x1f00, 0x000f_0000, 0x0f00_0000].iter().enumerate() {
            if osc & group != 0 {
                lines |= 1 << (bit + 1);
            }
        }
        if s.o32_ints.pending() != 0 {
            lines |= 1 << 6;
        }
        lines
    }

    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let mut resolved = Vec::with_capacity(self.named.len());
        for (out, name) in &self.named {
            let peer = ctx.peer(name)?;
            let domain = peer.domain().ok_or_else(|| Error::Config {
                at: String::from(ctx.path()),
                message: format!(
                    "`outputs` names `{name}`, which has no clock domain; give it one with \
                     `object {name} \"clock\" {{ clock = … }}`"
                ),
            })?;
            resolved.push((*out, domain));
        }
        *self.domains.lock() = resolved;
        Ok(())
    }

    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        *self.control.lock() = Some(control);
        // The reset rates have to be asked for once, or the domains would
        // keep whatever the machine file declared until the guest wrote.
        self.driven.lock().clear();
        self.drive();
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::reset();
        self.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.osc_evctrl)?;
        s.osc_ints.save(w)?;
        for x in s.xoscctrl {
            w.write_u32(x)?;
        }
        for v in [s.dfllctrla, s.dfllctrlb, s.dfllval, s.dfllmul] {
            w.write_u32(v)?;
        }
        for d in s.dpll {
            w.write_u32(d.ctrla)?;
            w.write_u32(d.ratio)?;
            w.write_u32(d.ctrlb)?;
        }
        s.o32_ints.save(w)?;
        for v in [s.rtcctrl, s.xosc32k, s.cfdctrl, s.o32_evctrl, s.osculp32k] {
            w.write_u32(v)?;
        }
        for g in s.genctrl {
            w.write_u32(g)?;
        }
        for p in s.pchctrl {
            w.write_u32(p)?;
        }
        s.mclk_ints.save(w)?;
        w.write_u32(s.cpudiv)?;
        for m in s.masks {
            w.write_u32(m)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        s.osc_evctrl = r.read_u32()? & 3;
        s.osc_ints = Ints::load(r, OSC_INT_MASK)?;
        for x in &mut s.xoscctrl {
            *x = r.read_u32()? & 0x0ff3_ffc6;
        }
        s.dfllctrla = r.read_u32()? & 0xc2;
        s.dfllctrlb = r.read_u32()? & 0xff;
        s.dfllval = r.read_u32()?;
        s.dfllmul = r.read_u32()? & 0xfcff_ffff;
        for d in &mut s.dpll {
            d.ctrla = r.read_u32()? & 0xc2;
            d.ratio = r.read_u32()? & 0x001f_1fff;
            d.ctrlb = r.read_u32()? & 0x07ff_ffff;
        }
        s.o32_ints = Ints::load(r, O32_INT_MASK)?;
        s.rtcctrl = r.read_u32()? & 7;
        s.xosc32k = r.read_u32()? & 0x77de;
        s.cfdctrl = r.read_u32()? & 7;
        s.o32_evctrl = r.read_u32()? & 1;
        s.osculp32k = r.read_u32()? & 0xbf06;
        for g in &mut s.genctrl {
            *g = r.read_u32()? & GENCTRL_MASK;
        }
        for p in &mut s.pchctrl {
            *p = r.read_u32()? & 0xcf;
        }
        s.mclk_ints = Ints::load(r, 1)?;
        let cpudiv = r.read_u32()?;
        s.cpudiv = if cpudiv.is_power_of_two() && cpudiv <= 128 { cpudiv } else { 1 };
        for m in &mut s.masks {
            *m = r.read_u32()?;
        }
        *self.state.lock() = s;
        self.driven.lock().clear();
        self.drive();
        Ok(())
    }
}

/// The `samd51.clocks` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x OSCCTRL, OSC32KCTRL, GCLK and MCLK: the oscillators, the DFLL and DPLLs, \
              the generic clock generators and channels, CLK_CPU, and the domains they drive",
    properties: &[
        PropertySpec {
            name: "xosc0",
            kind: ValueKind::Uint,
            required: false,
            summary: "the crystal on XIN0/XOUT0 in Hz (0, the default, for none fitted)",
        },
        PropertySpec {
            name: "xosc1",
            kind: ValueKind::Uint,
            required: false,
            summary: "the crystal on XIN1/XOUT1 in Hz (0, the default, for none fitted)",
        },
        PropertySpec {
            name: "xosc32k",
            kind: ValueKind::Bool,
            required: false,
            summary: "whether a 32.768 kHz crystal is fitted on XIN32/XOUT32 (default true)",
        },
        PropertySpec {
            name: "reference",
            kind: ValueKind::Uint,
            required: false,
            summary: "the rate in Hz of the oscillator every driven clock object hangs off (default 48000000)",
        },
        PropertySpec {
            name: "outputs",
            kind: ValueKind::Map,
            required: false,
            summary: "which clock objects to re-rate: keys `cpu`, `gen0`…`gen11`, `pch0`…`pch47`, \
                      values the objects' names",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Clocks>> {
    periph::build(props, |r, _| {
        let board = Board {
            xosc: [r.or("xosc0", 0u64)?, r.or("xosc1", 0u64)?],
            xosc32k: r.or("xosc32k", true)?,
        };
        let reference = r.or("reference", 48_000_000u64)?;
        if reference == 0 {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from("`reference` cannot be zero"),
            });
        }
        let mut named = Vec::new();
        if let Some(map) = r.optional_map("outputs")? {
            for (key, value) in map.iter() {
                let out = Output::parse(key).ok_or_else(|| Error::Config {
                    at: String::from(CLASS_NAME),
                    message: format!(
                        "`outputs` has `{key}`, which is not `cpu`, `gen0`…`gen11` or `pch0`…`pch47`"
                    ),
                })?;
                let name = value
                    .as_str()
                    .map(ToString::to_string)
                    .or_else(|| value.as_link().map(|l| l.as_str().to_string()))
                    .ok_or_else(|| Error::Config {
                        at: String::from(CLASS_NAME),
                        message: format!("`outputs.{key}` must name a clock object"),
                    })?;
                named.push((out, name));
            }
        }
        Ok(Clocks::new(board, reference, named))
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &IRQS)
        .prop(PropSchema::new("xosc0", ValueKind::Uint))
        .prop(PropSchema::new("xosc1", ValueKind::Uint))
        .prop(PropSchema::new("xosc32k", ValueKind::Bool))
        .prop(PropSchema::new("reference", ValueKind::Uint))
        .prop(PropSchema::new("outputs", ValueKind::Map))
        .port("rtc1k", crate::machine::validate::PortDir::Out)
        .region("oscctrl")
        .region("osc32kctrl")
        .region("gclk")
        .region("mclk")
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn clocks() -> Block<Clocks> {
        build(&Props::new().with("xosc0", 12_000_000u64)).unwrap()
    }

    fn win(c: &Block<Clocks>, name: &str, offset: u32, value: u32) {
        let region = c.region(name).unwrap();
        crate::dev::samd51::periph::region_poke(&region, offset, value);
    }

    fn win_peek(c: &Block<Clocks>, name: &str, offset: u32) -> u32 {
        let region = c.region(name).unwrap();
        crate::dev::samd51::periph::region_peek(&region, offset)
    }

    fn hz(r: Rational) -> u64 {
        assert_eq!(r.den(), 1, "{r:?} is a whole number of hertz");
        r.num()
    }

    #[test]
    fn out_of_reset_the_cpu_runs_on_the_dfll_at_48_mhz() {
        let c = clocks();
        let r = c.peripheral().rates();
        assert_eq!(hz(r.cpu), 48_000_000);
        assert_eq!(hz(r.generator[0]), 48_000_000);
        assert_eq!(win_peek(&c, "oscctrl", 0x10) & DFLLRDY, DFLLRDY);
        assert_eq!(win_peek(&c, "gclk", 0x20), 0x106);
        assert_eq!(win_peek(&c, "mclk", 0x00) >> 24, 1, "CKRDY");
    }

    #[test]
    fn dpll0_from_xosc32k_at_120_mhz_then_the_cpu_switches_to_it() {
        let c = clocks();
        // XOSC32K on, then DPLL0 = 32768 × (3661 + 1 + 0) ≈ 119.99 MHz.
        win(&c, "osc32kctrl", 0x14, ENABLE | 1 << 2 | 1 << 3);
        assert_eq!(win_peek(&c, "osc32kctrl", 0x0c) & 1, 1);
        win(&c, "oscctrl", 0x30 + 0x04, 3661);
        win(&c, "oscctrl", 0x30 + 0x08, 1 << 5);
        win(&c, "oscctrl", 0x30, ENABLE);
        assert_eq!(win_peek(&c, "oscctrl", 0x30 + 0x10), 3, "LOCK | CLKRDY");
        assert_eq!(hz(c.peripheral().rates().dpll[0]), 32_768 * 3662);
        win(&c, "gclk", 0x20, GENEN | SRC_DPLL0);
        assert_eq!(hz(c.peripheral().rates().cpu), 32_768 * 3662);
        // CPUDIV = 2.
        c.shared().run(|p, ctx| p.window_write(ctx, WIN_MCLK, 0x04, 2 << 8, 0xff00));
        assert_eq!(hz(c.peripheral().rates().cpu), 32_768 * 3662 / 2);
    }

    #[test]
    fn dpll_from_a_divided_xosc_and_a_fraction() {
        let c = clocks();
        win(&c, "oscctrl", 0x14, ENABLE);
        // REFCLK = XOSC0, DIV = 2: 12 MHz / 6 = 2 MHz; × (59 + 1 + 16/32).
        win(&c, "oscctrl", 0x30 + 0x08, 2 << 5 | 2 << 16);
        win(&c, "oscctrl", 0x30 + 0x04, 59 | 16 << 16);
        win(&c, "oscctrl", 0x30, ENABLE);
        assert_eq!(hz(c.peripheral().rates().dpll[0]), 121_000_000);
    }

    #[test]
    fn a_generator_divides_and_a_channel_follows_it() {
        let c = clocks();
        // Generator 2: DFLL / 48 = 1 MHz; channel 9 (TC0/TC1) on it.
        win(&c, "gclk", 0x28, GENEN | SRC_DFLL | 48 << 16);
        win(&c, "gclk", 0x80 + 9 * 4, CHEN | 2);
        let r = c.peripheral().rates();
        assert_eq!(hz(r.pch[9]), 1_000_000);
        // DIVSEL: 2^(DIV+1).
        win(&c, "gclk", 0x28, GENEN | SRC_DFLL | DIVSEL | 3 << 16);
        assert_eq!(hz(c.peripheral().rates().pch[9]), 3_000_000);
        // A locked channel keeps its generator, too.
        win(&c, "gclk", 0x80 + 9 * 4, CHEN | WRTLOCK | 2);
        win(&c, "gclk", 0x28, 0);
        assert_eq!(hz(c.peripheral().rates().pch[9]), 3_000_000);
    }

    #[test]
    fn closed_loop_dfll_multiplies_its_reference_channel() {
        let c = clocks();
        // Generator 3 on OSCULP32K, channel 0 on it, DFLL closed loop ×1465.
        win(&c, "gclk", 0x2c, GENEN | SRC_OSCULP32K);
        win(&c, "gclk", 0x80, CHEN | 3);
        win(&c, "oscctrl", 0x28, 1465);
        win(&c, "oscctrl", 0x20, DFLL_MODE);
        assert_eq!(hz(c.peripheral().rates().dfll), 32_768 * 1465);
        assert_eq!(win_peek(&c, "oscctrl", 0x10) & DFLLLCKC, DFLLLCKC);
        // USB clock recovery locks to the start of frame: 48 MHz.
        win(&c, "oscctrl", 0x20, DFLL_MODE | DFLL_USBCRM);
        assert_eq!(hz(c.peripheral().rates().dfll), 48_000_000);
    }

    #[test]
    fn a_ready_flag_raises_its_interrupt_line() {
        let c = clocks();
        win(&c, "oscctrl", 0x08, XOSCRDY0);
        win(&c, "oscctrl", 0x14, ENABLE);
        assert_eq!(c.irq(), 1 << 1, "xosc0");
        win(&c, "oscctrl", 0x0c, XOSCRDY0);
        assert_eq!(c.irq(), 0);
    }

    #[test]
    fn a_generator_loop_is_stopped_not_followed_forever() {
        let c = clocks();
        // Generator 1 from DPLL0, DPLL0 referenced to channel 1 on generator 1.
        win(&c, "gclk", 0x80 + 4, CHEN | 1);
        win(&c, "oscctrl", 0x30, ENABLE);
        win(&c, "gclk", 0x24, GENEN | SRC_DPLL0);
        assert!(c.peripheral().rates().generator[1].is_zero());
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = clocks();
        win(&a, "gclk", 0x28, GENEN | SRC_DFLL | 48 << 16);
        win(&a, "oscctrl", 0x14, ENABLE);
        let b = clocks();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().rates(), a.peripheral().rates());
    }
}
