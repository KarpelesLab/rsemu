//! The K210 field-programmable IO array (`FPIOA`, at `0x502B0000`).
//!
//! Forty-eight pads, each of which can carry any one of 256 peripheral
//! signals ("functions"). The register block is the SDK's `fpioa_t`:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00 + 4n` | `io[n]` (`fpioa_io_config_t`), n = 0..47 | the pad's function and electrical setup, below |
//! | `0xC0`–`0xDC` | `tie.en[0..8]` | per function: force its input to `tie.val` |
//! | `0xE0`–`0xFC` | `tie.val[0..8]` | the forced level |
//!
//! `io[n]`: `ch_sel` (7:0) the function, `ds` (11:8) drive strength,
//! `oe_en` (12), `oe_inv` (13), `do_sel` (14), `do_inv` (15), `pu` (16),
//! `pd` (17), `sl` (19), `ie_en` (20), `ie_inv` (21), `di_inv` (22), `st`
//! (23), and the read-only `pad_di` (31), the level on the pad. Bits 18 and
//! 24–30 are reserved: they read zero and ignore writes. `ds`, `sl` and `st`
//! are stored and have no effect.
//!
//! # A pad, from the function out
//!
//! A function presents an output level and an output enable, and is handed
//! an input level ([`Fabric`]). For the pad `n` whose `ch_sel` is `f`:
//!
//! * **Output enable.** The function's enable as its hardware presents it is
//!   `raw_oe`. The pad drives when `oe_en && (raw_oe ^ oe_inv)`.
//! * **Output level.** `(do_sel ? raw_oe : out) ^ do_inv`.
//! * **Input.** The pad's level reaches `f` when the input buffer is enabled
//!   (`ie_en`, and `ie_inv` as below), inverted by `di_inv`. A function's
//!   input is its `tie` value while `tie.en` has its bit; otherwise the OR of
//!   every pad that selects it and has its input enabled, and **low** when
//!   none does `[?]`.
//!
//! ## Signal polarity `[?]`
//!
//! The SDK's per-function default table (`fpioa.c`, `function_config`) sets
//! `oe_inv` and `ie_inv` for exactly the functions whose enables are
//! active-low in hardware — the DW_apb_ssi data lines `SPI0_D0`–`D7`,
//! `SPI1_D0`–`D7` and `SPI_SLAVE_D0`, whose `ssi_oe_n` is active-low, and
//! (`oe_inv` only) the SCCB pair. The polarities of those internal signals
//! are not published, so this model lets a peripheral speak plainly: the
//! [`Fabric`] API takes the **logical** enable ("I am driving"), and the
//! fabric turns it into the raw signal with the polarity the SDK's default
//! table implies ([`NATIVE_OE_INV`]). Under the SDK's own configuration —
//! which is what `fpioa_set_function` writes — the pad then drives exactly
//! when the peripheral says so. The input enable is treated the same way: a
//! function always wants its input, and the pad's buffer is enabled when
//! `ie_en` is set and `ie_inv` equals the function's default
//! ([`NATIVE_IE_INV`]). Firmware that flips either bit away from the
//! default gets the inverted behaviour, as it would on silicon.
//!
//! # The pad's level
//!
//! `io0`…`io47` are the pads, each a port that is both a wire **source**
//! (what the pad presents) and a **sink** (what something outside drives
//! into it):
//!
//! * A pad whose output is enabled drives its level strongly, and reads it
//!   back.
//! * Otherwise it presents its pull — `pu` a weak high, `pd` a weak low
//!   (`pu` wins if both are set `[?]`), neither Hi-Z — and reads what a wire
//!   into the pad delivers if one is drawn, else its pull: high for `pu`,
//!   low for `pd` or for nothing at all `[?]` (a floating CMOS input has no
//!   defined level; low is the deterministic choice).
//!
//! On a net that resolves itself (`wire … { pull = "up" }` and the like) the
//! pull and an external open-drain driver combine on the net, and the level
//! the net settles to is what the sink delivers.
//!
//! # Reset values
//!
//! `[?]` The datasheet says only that "all IO have a default reset function"
//! and names the ISP and JTAG pads. This model powers on with `io0`–`io3` on
//! `JTAG_TCLK`, `JTAG_TDI`, `JTAG_TMS` and `JTAG_TDO`, `io4` on `UARTHS_RX`
//! and `io5` on `UARTHS_TX` (the ISP pair), each with the SDK's default
//! configuration for that function, and every other pad on `RESV0` with all
//! other fields zero — no output, no input, no pull. `tie` resets with the
//! two SPI arbitration inputs (`SPI0_ARB`, `SPI1_ARB`) tied high, which the
//! SDK header documents as the default.
//!
//! Sources: the Kendryte K210 datasheet (FPIOA chapter); the Kendryte
//! standalone SDK (Copyright 2018 Canaan Inc., Apache-2.0), `fpioa.h` for the
//! layout and the function numbers and `fpioa.c` for the per-function
//! defaults, transcribed as facts. None of its code is reproduced.

use alloc::boxed::Box;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, ExportId, RealizeCtx, ResetKind, SinkPin};
use crate::core::device::Export;
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Drive, FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "k210.fpioa";
const STATE_VERSION: u32 = 1;

/// How many pads the FPIOA has.
pub const PADS: usize = 48;
/// How many functions a pad can select.
pub const FUNCTIONS: usize = 256;
/// The words of a 256-bit function mask.
const WORDS: usize = FUNCTIONS / 32;

/// The handle [`Fpioa`] publishes for the blocks whose signals it carries:
/// a [`Fabric`], through `BindCtx::export_as::<Fabric>(path, FPIOA_FABRIC)`.
pub const FPIOA_FABRIC: ExportId = ExportId(0x5400);

/// The register block's size on the bus: one 64 KiB APB slot.
const BLOCK_BYTES: u64 = 0x1_0000;
const TIE_EN: u64 = 0xC0;
const TIE_VAL: u64 = 0xE0;
const TIE_END: u64 = 0x100;

// `fpioa_io_config_t` fields.
const CH_SEL: u32 = 0xff;
const OE_EN: u32 = 1 << 12;
const OE_INV: u32 = 1 << 13;
const DO_SEL: u32 = 1 << 14;
const DO_INV: u32 = 1 << 15;
const PU: u32 = 1 << 16;
const PD: u32 = 1 << 17;
const IE_EN: u32 = 1 << 20;
const IE_INV: u32 = 1 << 21;
const DI_INV: u32 = 1 << 22;
const PAD_DI: u32 = 1 << 31;
/// Every read/write field: all but `resv0` (18), `resv1` (30:24) and the
/// read-only `pad_di` (31).
const IO_WRITABLE: u32 = 0x00FB_FFFF;

/// One of the 256 signals a pad can carry, by its `fpioa_function_t` number
/// (SDK `fpioa.h`). Every value is a function; the constants name the ones
/// this crate's K210 blocks drive or read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct Function(pub u8);

macro_rules! functions {
    ($($(#[$doc:meta])* $name:ident = $value:expr,)*) => {
        impl Function {
            $($(#[$doc])* pub const $name: Function = Function($value);)*
        }
    };
}

functions! {
    /// JTAG test clock.
    JTAG_TCLK = 0,
    /// JTAG test data in.
    JTAG_TDI = 1,
    /// JTAG test mode select.
    JTAG_TMS = 2,
    /// JTAG test data out.
    JTAG_TDO = 3,
    /// SPI0 data 0 (`D1`–`D7` follow).
    SPI0_D0 = 4,
    /// SPI0 chip select 0 (`SS1`–`SS3` follow).
    SPI0_SS0 = 12,
    /// SPI0 arbitration input (tied high out of reset).
    SPI0_ARB = 16,
    /// SPI0 serial clock.
    SPI0_SCLK = 17,
    /// UARTHS receive.
    UARTHS_RX = 18,
    /// UARTHS transmit.
    UARTHS_TX = 19,
    /// GPIOHS pin 0 (`GPIOHS1`–`31` follow).
    GPIOHS0 = 24,
    /// GPIO pin 0 (`GPIO1`–`7` follow).
    GPIO0 = 56,
    /// UART1 receive.
    UART1_RX = 64,
    /// UART1 transmit.
    UART1_TX = 65,
    /// UART2 receive.
    UART2_RX = 66,
    /// UART2 transmit.
    UART2_TX = 67,
    /// UART3 receive.
    UART3_RX = 68,
    /// UART3 transmit.
    UART3_TX = 69,
    /// SPI1 data 0 (`D1`–`D7` follow).
    SPI1_D0 = 70,
    /// SPI1 chip select 0 (`SS1`–`SS3` follow).
    SPI1_SS0 = 78,
    /// SPI1 arbitration input (tied high out of reset).
    SPI1_ARB = 82,
    /// SPI1 serial clock.
    SPI1_SCLK = 83,
    /// SPI slave data.
    SPI_SLAVE_D0 = 84,
    /// SPI slave select.
    SPI_SLAVE_SS = 85,
    /// SPI slave clock.
    SPI_SLAVE_SCLK = 86,
    /// The reserved function `fpioa_set_function` parks a displaced pad on.
    RESV0 = 120,
    /// I2C0 clock.
    I2C0_SCLK = 126,
    /// I2C0 data.
    I2C0_SDA = 127,
    /// I2C1 clock.
    I2C1_SCLK = 128,
    /// I2C1 data.
    I2C1_SDA = 129,
    /// I2C2 clock.
    I2C2_SCLK = 130,
    /// I2C2 data.
    I2C2_SDA = 131,
    /// DVP camera clock output.
    CMOS_XCLK = 132,
    /// DVP camera reset.
    CMOS_RST = 133,
    /// DVP camera power down.
    CMOS_PWDN = 134,
    /// DVP vertical sync.
    CMOS_VSYNC = 135,
    /// DVP horizontal reference.
    CMOS_HREF = 136,
    /// DVP pixel clock.
    CMOS_PCLK = 137,
    /// DVP data 0 (`D1`–`D7` follow).
    CMOS_D0 = 138,
    /// SCCB clock.
    SCCB_SCLK = 146,
    /// SCCB data.
    SCCB_SDA = 147,
}

impl Function {
    /// `FUNC_GPIOHS0 + n`.
    #[must_use]
    pub const fn gpiohs(n: u8) -> Function {
        Function(Function::GPIOHS0.0 + (n & 31))
    }

    /// `FUNC_GPIO0 + n`.
    #[must_use]
    pub const fn gpio(n: u8) -> Function {
        Function(Function::GPIO0.0 + (n & 7))
    }

    #[inline]
    fn word(self) -> usize {
        usize::from(self.0) / 32
    }

    #[inline]
    fn bit(self) -> u32 {
        1 << (self.0 % 32)
    }
}

/// The functions whose output enable is active-low in hardware: the SDK
/// default table's `oe_inv` bits (`fpioa.c`), as a 256-bit mask. See
/// "Signal polarity" in the module docs.
pub const NATIVE_OE_INV: [u32; WORDS] = [0xff0, 0, 0x0010_3fc0, 0, 0x000c_0000, 0, 0, 0];
/// The functions whose default `ie_inv` is set (`fpioa.c`).
pub const NATIVE_IE_INV: [u32; WORDS] = [0xff0, 0, 0x0010_3fc0, 0, 0, 0, 0, 0];

/// What `tie.en`/`tie.val` reset to: `SPI0_ARB` and `SPI1_ARB` tied high.
const TIE_RESET: [u32; WORDS] = [1 << 16, 0, 1 << 18, 0, 0, 0, 0, 0];

/// `io[n]` out of reset; see "Reset values" in the module docs. The six
/// named pads hold the SDK default for their function.
const fn io_reset(n: usize) -> u32 {
    const DS: u32 = 0xf << 8;
    const ST: u32 = 1 << 23;
    match n {
        // JTAG inputs: input enabled, Schmitt trigger.
        0..=2 => n as u32 | IE_EN | ST,
        // JTAG_TDO: an output at full drive.
        3 => 3 | DS | OE_EN,
        // UARTHS_RX.
        4 => Function::UARTHS_RX.0 as u32 | IE_EN | ST,
        // UARTHS_TX.
        5 => Function::UARTHS_TX.0 as u32 | DS | OE_EN,
        _ => Function::RESV0.0 as u32,
    }
}

/// Told when the input of a function it watches changes level.
pub trait FunctionListener: Send + Sync {
    /// One or more of the watched functions' inputs moved. Called with **no
    /// lock of the fabric's held**, so the listener may read
    /// ([`Fabric::inputs`]) or drive ([`Fabric::drive`]) from here.
    fn inputs_changed(&self, fabric: &Fabric);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    io: [u32; PADS],
    tie_en: [u32; WORDS],
    tie_val: [u32; WORDS],
    /// What each function presents: its output level…
    fn_out: [u32; WORDS],
    /// …and its logical output enable ("driving").
    fn_oe: [u32; WORDS],
    /// The level a wire into each pad delivers.
    ext: u64,
    // Derived, recomputed by `settle`; never saved.
    drives: [Drive; PADS],
    pad_in: u64,
    fn_in: [u32; WORDS],
}

impl State {
    fn power_on() -> State {
        let mut io = [0; PADS];
        for (n, word) in io.iter_mut().enumerate() {
            *word = io_reset(n);
        }
        let mut state = State {
            io,
            tie_en: TIE_RESET,
            tie_val: TIE_RESET,
            fn_out: [0; WORDS],
            fn_oe: [0; WORDS],
            ext: 0,
            drives: [Drive::HiZ; PADS],
            pad_in: 0,
            fn_in: [0; WORDS],
        };
        state.settle(0);
        state
    }

    /// Recompute every pad and every function input from the registers and
    /// the functions' outputs. `wired` is the pads a wire drives into.
    fn settle(&mut self, wired: u64) {
        let mut fn_in = [0u32; WORDS];
        let mut pad_in = 0u64;
        for (n, &cfg) in self.io.iter().enumerate() {
            let f = Function((cfg & CH_SEL) as u8);
            let (w, bit) = (f.word(), f.bit());
            let raw_oe = ((self.fn_oe[w] ^ NATIVE_OE_INV[w]) & bit) != 0;
            let oe = cfg & OE_EN != 0 && (raw_oe ^ (cfg & OE_INV != 0));
            let data = if cfg & DO_SEL != 0 {
                raw_oe
            } else {
                self.fn_out[w] & bit != 0
            } ^ (cfg & DO_INV != 0);
            let pull = if cfg & PU != 0 {
                Drive::WeakHigh
            } else if cfg & PD != 0 {
                Drive::WeakLow
            } else {
                Drive::HiZ
            };
            self.drives[n] = if oe {
                Drive::strong(Level::from_bool(data))
            } else {
                pull
            };
            let level = if oe {
                data
            } else if wired & (1 << n) != 0 {
                self.ext & (1 << n) != 0
            } else {
                pull == Drive::WeakHigh
            };
            if level {
                pad_in |= 1 << n;
            }
            let native_ie_inv = NATIVE_IE_INV[w] & bit != 0;
            let ie = cfg & IE_EN != 0 && (cfg & IE_INV != 0) == native_ie_inv;
            if ie && (level ^ (cfg & DI_INV != 0)) {
                fn_in[w] |= bit;
            }
        }
        for (w, word) in fn_in.iter_mut().enumerate() {
            *word = (*word & !self.tie_en[w]) | (self.tie_val[w] & self.tie_en[w]);
        }
        self.pad_in = pad_in;
        self.fn_in = fn_in;
    }

    fn read(&self, word: u64) -> u32 {
        match word {
            0..TIE_EN => {
                let n = (word / 4) as usize;
                let di = if self.pad_in & (1 << n) != 0 { PAD_DI } else { 0 };
                self.io[n] | di
            }
            TIE_EN..TIE_VAL => self.tie_en[((word - TIE_EN) / 4) as usize],
            TIE_VAL..TIE_END => self.tie_val[((word - TIE_VAL) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&mut self, word: u64, value: u32, mask: u32) {
        let merge = |old: u32| (old & !mask) | (value & mask);
        match word {
            0..TIE_EN => {
                let slot = &mut self.io[(word / 4) as usize];
                *slot = merge(*slot) & IO_WRITABLE;
            }
            TIE_EN..TIE_VAL => {
                let slot = &mut self.tie_en[((word - TIE_EN) / 4) as usize];
                *slot = merge(*slot);
            }
            TIE_VAL..TIE_END => {
                let slot = &mut self.tie_val[((word - TIE_VAL) / 4) as usize];
                *slot = merge(*slot);
            }
            _ => {}
        }
    }
}

/// What changed in one update, to be acted on with no lock held.
struct Changes {
    pads: Vec<(usize, Drive)>,
    inputs: [u32; WORDS],
}

/// The FPIOA's routing, shared with every block whose signals cross it.
///
/// A peripheral **drives** its functions ([`Fabric::drive`],
/// [`Fabric::drive_range`]) — an output level and a logical output enable
/// each, which the fabric presents on every pad that selects the function —
/// **reads** their inputs ([`Fabric::input`], [`Fabric::inputs`]), and may
/// **watch** them ([`Fabric::watch`]) to be told when one changes. A
/// function nobody drives presents low with its output disabled. The
/// outputs a peripheral presents are part of this block's snapshot.
#[derive(Debug)]
pub struct Fabric {
    state: Mutex<State>,
    /// The pads a wire drives into.
    wired: AtomicU64,
    out: Mutex<Vec<Option<WireSource>>>,
    listeners: Mutex<Vec<Listener>>,
}

struct Listener {
    who: Weak<dyn FunctionListener>,
    mask: [u32; WORDS],
}

impl core::fmt::Debug for Listener {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Listener").field("mask", &self.mask).finish()
    }
}

impl Fabric {
    fn new() -> Fabric {
        Fabric {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
            wired: AtomicU64::new(0),
            out: Mutex::with_rank(LockRank::LEAF, vec![None; PADS]),
            listeners: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Present `level` and the output enable `oe` (true: driving) for
    /// function `f`.
    pub fn drive(&self, f: Function, level: bool, oe: bool) {
        let (w, bit) = (f.word(), f.bit());
        self.update(|s| {
            s.fn_out[w] = (s.fn_out[w] & !bit) | if level { bit } else { 0 };
            s.fn_oe[w] = (s.fn_oe[w] & !bit) | if oe { bit } else { 0 };
        });
    }

    /// Present the outputs of `count` (at most 32) consecutive functions from
    /// `first` at once: bit `i` of `out`/`oe` is function `first + i`, and
    /// only the bits in `mask` change.
    pub fn drive_range(&self, first: Function, count: u8, mask: u32, out: u32, oe: u32) {
        let count = u32::from(count.min(32));
        let mask = if count == 32 { mask } else { mask & ((1 << count) - 1) };
        self.update(|s| {
            for i in (0..count).filter(|i| mask & (1 << i) != 0) {
                let f = Function(first.0.wrapping_add(i as u8));
                let (w, bit) = (f.word(), f.bit());
                let set = |word: &mut u32, on: bool| *word = (*word & !bit) | if on { bit } else { 0 };
                set(&mut s.fn_out[w], out & (1 << i) != 0);
                set(&mut s.fn_oe[w], oe & (1 << i) != 0);
            }
        });
    }

    /// The input function `f` is handed now.
    #[must_use]
    pub fn input(&self, f: Function) -> bool {
        self.state.lock().fn_in[f.word()] & f.bit() != 0
    }

    /// The inputs of `count` (at most 32) consecutive functions from `first`,
    /// bit `i` for function `first + i`.
    #[must_use]
    pub fn inputs(&self, first: Function, count: u8) -> u32 {
        let fn_in = self.state.lock().fn_in;
        let mut word = 0;
        for i in 0..u32::from(count.min(32)) {
            let f = Function(first.0.wrapping_add(i as u8));
            if fn_in[f.word()] & f.bit() != 0 {
                word |= 1 << i;
            }
        }
        word
    }

    /// The level on pad `n`: what `io[n].pad_di` reads.
    #[must_use]
    pub fn pad(&self, n: usize) -> bool {
        n < PADS && self.state.lock().pad_in & (1 << n) != 0
    }

    /// Ask to be told when the input of any of `count` consecutive functions
    /// from `first` changes. The fabric holds `who` weakly.
    pub fn watch(&self, who: Weak<dyn FunctionListener>, first: Function, count: u8) {
        let mut mask = [0u32; WORDS];
        for i in 0..count {
            let f = Function(first.0.wrapping_add(i));
            mask[f.word()] |= f.bit();
        }
        self.listeners.lock().push(Listener { who, mask });
    }

    /// Change the state, settle it, and act on what moved — with the lock
    /// released first (the re-entrancy contract).
    fn update(&self, f: impl FnOnce(&mut State)) {
        let changes = {
            let mut s = self.state.lock();
            let (before, inputs) = (s.drives, s.fn_in);
            f(&mut s);
            s.settle(self.wired.load(Ordering::Acquire));
            Changes {
                pads: (0..PADS)
                    .filter(|&n| s.drives[n] != before[n])
                    .map(|n| (n, s.drives[n]))
                    .collect(),
                inputs: core::array::from_fn(|w| s.fn_in[w] ^ inputs[w]),
            }
        };
        self.act(&changes);
    }

    fn act(&self, changes: &Changes) {
        if !changes.pads.is_empty() {
            let sources: Vec<(WireSource, Drive)> = {
                let out = self.out.lock();
                changes
                    .pads
                    .iter()
                    .filter_map(|&(n, d)| out[n].clone().map(|s| (s, d)))
                    .collect()
            };
            for (source, drive) in sources {
                source.drive(drive);
            }
        }
        if changes.inputs.iter().any(|w| *w != 0) {
            let who: Vec<Arc<dyn FunctionListener>> = {
                let mut listeners = self.listeners.lock();
                listeners.retain(|l| l.who.strong_count() > 0);
                listeners
                    .iter()
                    .filter(|l| l.mask.iter().zip(&changes.inputs).any(|(m, c)| m & c != 0))
                    .filter_map(|l| l.who.upgrade())
                    .collect()
            };
            for listener in who {
                listener.inputs_changed(self);
            }
        }
    }

    /// Something outside drove pad `n` to `high`.
    fn wire_in(&self, n: usize, high: bool) {
        self.update(|s| {
            s.ext = (s.ext & !(1 << n)) | (u64::from(high) << n);
        });
    }

    /// Drive every connected pad with what it presents now.
    fn redrive(&self) {
        let drives = self.state.lock().drives;
        let sources: Vec<(usize, WireSource)> = {
            let out = self.out.lock();
            (0..PADS)
                .filter_map(|n| out[n].clone().map(|s| (n, s)))
                .collect()
        };
        for (n, source) in sources {
            source.drive(drives[n]);
        }
    }
}

impl MemOps for Fabric {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // No register here has a read side effect.
        let state = self.state.lock();
        read_lanes(offset, dst, |word| state.read(word))
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        // A debug write is an ordinary write: every register is plain
        // storage whose effect is the level it sets, which is what a
        // debugger poking a pad means.
        let mut words = Vec::with_capacity(2);
        write_lanes(offset, src, |word, value, mask| words.push((word, value, mask)))?;
        self.update(|s| {
            for (word, value, mask) in words {
                s.write(word, value, mask);
            }
        });
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// Serve a read of `dst.len()` bytes at `offset` from a block of 32-bit
/// registers: 1, 2, 4 or 8 bytes, naturally aligned. `word(offset)` reads
/// the register at a word offset.
pub(crate) fn read_lanes(
    offset: u64,
    dst: &mut [u8],
    mut word: impl FnMut(u64) -> u32,
) -> MemResult {
    let len = dst.len();
    if !matches!(len, 1 | 2 | 4 | 8) || !offset.is_multiple_of(len as u64) {
        return Err(BusError::BadAccess);
    }
    if len == 8 {
        dst[..4].copy_from_slice(&word(offset).to_le_bytes());
        dst[4..].copy_from_slice(&word(offset + 4).to_le_bytes());
    } else {
        let lane = (offset & 3) as usize;
        let value = word(offset & !3).to_le_bytes();
        dst.copy_from_slice(&value[lane..lane + len]);
    }
    Ok(())
}

/// Split a write of 1, 2, 4 or 8 naturally aligned bytes into 32-bit
/// register writes: `write(word_offset, value, mask)`, `mask` the bytes the
/// access covers. A register that is write-one-to-clear must act on
/// `value & mask` only.
pub(crate) fn write_lanes(
    offset: u64,
    src: &[u8],
    mut write: impl FnMut(u64, u32, u32),
) -> MemResult {
    let len = src.len();
    if !matches!(len, 1 | 2 | 4 | 8) || !offset.is_multiple_of(len as u64) {
        return Err(BusError::BadAccess);
    }
    if len == 8 {
        let lo = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let hi = u32::from_le_bytes([src[4], src[5], src[6], src[7]]);
        write(offset, lo, u32::MAX);
        write(offset + 4, hi, u32::MAX);
    } else {
        let lane = (offset & 3) as usize;
        let mut bytes = [0u8; 4];
        bytes[lane..lane + len].copy_from_slice(src);
        let mask = if len == 4 {
            u32::MAX
        } else {
            ((1u32 << (8 * len)) - 1) << (8 * lane)
        };
        write(offset & !3, u32::from_le_bytes(bytes), mask);
    }
    Ok(())
}

/// A pad as something a wire drives into.
#[derive(Debug)]
struct PadSink {
    fabric: Weak<Fabric>,
    pad: usize,
    inputs: FanIn,
}

impl WireSink for PadSink {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if let Some(fabric) = self.fabric.upgrade() {
            fabric.wire_in(self.pad, high);
        }
    }
}

/// The K210 FPIOA.
#[derive(Debug)]
pub struct Fpioa {
    fabric: Arc<Fabric>,
    region: RegionRef,
    /// The sinks handed out for the pads; a net holds its sinks weakly.
    sinks: Mutex<Vec<Arc<PadSink>>>,
}

impl Fpioa {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Fpioa> {
        props.reader().finish()?;
        Ok(Fpioa::default())
    }

    /// The routing, as sibling blocks reach it.
    #[must_use]
    pub fn fabric(&self) -> Arc<Fabric> {
        Arc::clone(&self.fabric)
    }

    fn pad_port(port: &str) -> Option<usize> {
        let n: usize = port.strip_prefix("io")?.parse().ok()?;
        (n < PADS && port == alloc::format!("io{n}")).then_some(n)
    }
}

impl Default for Fpioa {
    fn default() -> Fpioa {
        let fabric = Arc::new(Fabric::new());
        let region = Arc::new(Region::io(
            "fpioa",
            BLOCK_BYTES,
            Arc::clone(&fabric) as Arc<dyn MemOps>,
        ));
        Fpioa {
            fabric,
            region,
            sinks: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }
}

impl Device for Fpioa {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The peripherals' outputs are theirs, not this block's registers:
        // they survive, as their own resets decide.
        self.fabric.update(|s| {
            let (fn_out, fn_oe, ext) = (s.fn_out, s.fn_oe, s.ext);
            *s = State::power_on();
            s.fn_out = fn_out;
            s.fn_oe = fn_oe;
            s.ext = ext;
        });
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.fabric.state.lock();
        let words = s
            .io
            .iter()
            .chain(&s.tie_en)
            .chain(&s.tie_val)
            .chain(&s.fn_out)
            .chain(&s.fn_oe);
        for word in words {
            w.write_u32(*word)?;
        }
        w.write_u64(s.ext)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::power_on();
        for word in &mut s.io {
            *word = r.read_u32()? & IO_WRITABLE;
        }
        let words = s
            .tie_en
            .iter_mut()
            .chain(&mut s.tie_val)
            .chain(&mut s.fn_out)
            .chain(&mut s.fn_oe);
        for word in words {
            *word = r.read_u32()?;
        }
        s.ext = r.read_u64()?;
        if s.ext >> PADS != 0 {
            return Err(Error::State(alloc::format!(
                "FPIOA snapshot drives pads beyond io{}",
                PADS - 1
            )));
        }
        // Derived state only; the wires are driven in `after_load`, once
        // every device holds its restored state.
        s.settle(self.fabric.wired.load(Ordering::Acquire));
        *self.fabric.state.lock() = s;
        Ok(())
    }

    fn after_load(&self) {
        self.fabric.redrive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == FPIOA_FABRIC).then(|| Export::Opaque(Arc::clone(&self.fabric) as Arc<_>))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let n = Fpioa::pad_port(port).ok_or_else(|| Error::Config {
            at: alloc::string::String::from(port),
            message: alloc::format!("a `{CLASS_NAME}` drives `io0`…`io47`; `{port}` is none of them"),
        })?;
        let drive = self.fabric.state.lock().drives[n];
        self.fabric.out.lock()[n] = Some(source.clone());
        source.drive(drive);
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let n = Fpioa::pad_port(port)?;
        let pin = Arc::new(PadSink {
            fabric: Arc::downgrade(&self.fabric),
            pad: n,
            inputs: FanIn::new(sources),
        });
        self.sinks.lock().push(Arc::clone(&pin));
        self.fabric.wired.fetch_or(1 << n, Ordering::AcqRel);
        // From now on the pad reads its wire, which starts low.
        self.fabric.update(|_| {});
        Some(SinkPin {
            sink: pin,
            line: n as u32,
        })
    }
}

impl Instance for Fpioa {}

/// The `k210.fpioa` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "K210 FPIOA: 48 pads, each muxed to one of 256 peripheral functions, with \
              per-pad pulls and inversions and per-function input ties",
    properties: &[],
    construct: |props| Ok(Box::new(Fpioa::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Fpioa::new(props)?)))
}

/// What the validator should know about `k210.fpioa`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port_bank("io", PortDir::InOut, PADS as u32),
    ]
}

/// What the pin blocks' tests share: a probe on an output port.
#[cfg(test)]
pub(crate) mod testkit {
    use super::*;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireIdAllocator};

    /// Remembers the last level it was told and counts rising edges.
    #[derive(Debug, Default)]
    pub(crate) struct Probe {
        level: AtomicU32,
        rises: AtomicU32,
    }

    impl Probe {
        pub(crate) fn high(&self) -> bool {
            self.level.load(Ordering::Relaxed) != 0
        }

        pub(crate) fn rises(&self) -> u32 {
            self.rises.load(Ordering::Relaxed)
        }
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            let was = self.level.swap(u32::from(level.is_high()), Ordering::Relaxed);
            if was == 0 && level.is_high() {
                self.rises.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    /// Put a probe on output `port` of `dev`. Keep the wire alive.
    pub(crate) fn probe(dev: &dyn Device, port: &str) -> (Arc<Wire>, Arc<Probe>) {
        let id = WireIdAllocator::new().alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(port, WireSource::new(Arc::clone(&wire), id))
            .expect("the device drives this port");
        (wire, probe)
    }

    /// A wire from a test into input `port` of `dev`.
    pub(crate) fn drive_into(dev: &dyn Device, port: &str) -> (Arc<Wire>, WireSource) {
        let id = WireIdAllocator::new().alloc();
        let pin = dev.sink(port, &[id]).expect("the device listens on this port");
        let wire = Wire::builder()
            .source(id)
            .sink(pin.sink, pin.line)
            .build_shared();
        (Arc::clone(&wire), WireSource::new(wire, id))
    }

    pub(crate) fn read(ops: &dyn MemOps, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        ops.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    pub(crate) fn read_debug(ops: &dyn MemOps, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        ops.read(offset, &mut b, MemAttrs::DEBUG).unwrap();
        u32::from_le_bytes(b)
    }

    pub(crate) fn write(ops: &dyn MemOps, offset: u64, value: u32) {
        ops.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// `fpioa_set_function_raw` for the GPIO functions: the SDK default
    /// configuration (`fpioa.c`) of `FUNC_GPIOHSn`/`FUNC_GPIOn`.
    pub(crate) fn set_gpio_function(fpioa: &Fpioa, pad: usize, f: Function) {
        let cfg = u32::from(f.0) | (0xf << 8) | OE_EN | IE_EN | (1 << 23);
        write(&*fpioa.fabric, 4 * pad as u64, cfg);
    }
}

#[cfg(test)]
mod tests {
    use super::testkit::*;
    use super::*;
    use crate::core::sync::AtomicU32;

    #[test]
    fn reset_values_and_read_back() {
        let dev = Fpioa::default();
        let ops = &*dev.fabric;
        assert_eq!(read(ops, 0x00), 0x0090_0000);
        assert_eq!(read(ops, 0x0C), 0x0000_1F03);
        assert_eq!(read(ops, 0x10), 0x0090_0012);
        assert_eq!(read(ops, 0x14), 0x0000_1F13);
        assert_eq!(read(ops, 0x18), 120);
        assert_eq!(read(ops, 4 * 47), 120);
        assert_eq!(read(ops, TIE_EN), 1 << 16);
        assert_eq!(read(ops, TIE_EN + 8), 1 << 18);
        assert_eq!(read(ops, TIE_VAL), 1 << 16);
        assert!(dev.fabric.input(Function::SPI0_ARB));
        assert!(dev.fabric.input(Function::SPI1_ARB));
        // Reserved bits and pad_di do not take writes.
        write(ops, 0x18, 0xFFFF_FFFF);
        assert_eq!(read(ops, 0x18) & !PAD_DI, IO_WRITABLE);
        write(ops, TIE_VAL + 4, 0xDEAD_BEEF);
        assert_eq!(read(ops, TIE_VAL + 4), 0xDEAD_BEEF);
        // A byte write touches its byte only.
        dev.fabric
            .write(0x18 + 1, &[0x00], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(ops, 0x18) & 0xFFFF, 0x00FF);
        assert_eq!(read(ops, 0x100), 0);
    }

    #[test]
    fn a_function_output_reaches_its_pad_wire() {
        let dev = Fpioa::default();
        let (_w, probe) = probe(&dev, "io7");
        set_gpio_function(&dev, 7, Function::gpiohs(3));
        let fabric = dev.fabric();
        fabric.drive(Function::gpiohs(3), true, true);
        assert!(probe.high());
        assert!(fabric.pad(7));
        assert_ne!(read(&*fabric, 4 * 7) & PAD_DI, 0);
        fabric.drive(Function::gpiohs(3), false, true);
        assert!(!probe.high());
        // do_inv inverts the level on the pad.
        let cfg = read(&*fabric, 4 * 7);
        write(&*fabric, 4 * 7, cfg | DO_INV);
        assert!(probe.high());
        // Output disabled: the pad presents its pull.
        write(&*fabric, 4 * 7, cfg | PU);
        fabric.drive(Function::gpiohs(3), false, false);
        assert_eq!(dev.fabric.state.lock().drives[7], Drive::WeakHigh);
        assert!(fabric.pad(7), "an undriven pad with a pull-up reads high");
    }

    #[test]
    fn a_pad_input_reaches_its_function_with_inversion_and_ties() {
        let dev = Fpioa::default();
        let (_w, outside) = drive_into(&dev, "io10");
        set_gpio_function(&dev, 10, Function::gpio(2));
        let fabric = dev.fabric();
        assert!(!fabric.input(Function::gpio(2)));
        outside.set(Level::High);
        assert!(fabric.input(Function::gpio(2)));
        assert_eq!(fabric.inputs(Function::GPIO0, 8), 0b100);
        // di_inv.
        let cfg = read(&*fabric, 40);
        write(&*fabric, 40, cfg | DI_INV);
        assert!(!fabric.input(Function::gpio(2)));
        // ie_en off: the function hears nothing.
        write(&*fabric, 40, cfg & !IE_EN);
        assert!(!fabric.input(Function::gpio(2)));
        // A tie wins over the pad.
        write(&*fabric, 40, cfg);
        write(&*fabric, TIE_EN + 4, 1 << (58 - 32));
        assert!(!fabric.input(Function::gpio(2)), "tie_val is 0");
        write(&*fabric, TIE_VAL + 4, 1 << (58 - 32));
        outside.set(Level::Low);
        assert!(fabric.input(Function::gpio(2)));
    }

    #[test]
    fn the_spi_data_lines_drive_when_the_peripheral_says_so() {
        let dev = Fpioa::default();
        let (_w, probe) = probe(&dev, "io20");
        let fabric = dev.fabric();
        // FUNC_SPI0_D0's SDK default: oe_en, oe_inv, ie_en, ie_inv, st, ds.
        let cfg = u32::from(Function::SPI0_D0.0) | (0xf << 8) | OE_EN | OE_INV | IE_EN | IE_INV;
        write(&*fabric, 80, cfg | (1 << 23));
        fabric.drive(Function::SPI0_D0, true, true);
        assert!(probe.high());
        fabric.drive(Function::SPI0_D0, true, false);
        assert_eq!(dev.fabric.state.lock().drives[20], Drive::HiZ);
        // And the input buffer is open under the default ie_inv.
        let (_w2, outside) = drive_into(&dev, "io20");
        outside.set(Level::High);
        assert!(fabric.input(Function::SPI0_D0));
    }

    #[derive(Default)]
    struct Counter(AtomicU32);

    impl FunctionListener for Counter {
        fn inputs_changed(&self, _fabric: &Fabric) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn a_listener_hears_only_its_functions() {
        let dev = Fpioa::default();
        let fabric = dev.fabric();
        let counter = Arc::new(Counter::default());
        let weak: Weak<dyn FunctionListener> = Arc::downgrade(&counter) as Weak<_>;
        fabric.watch(weak, Function::GPIO0, 8);
        set_gpio_function(&dev, 1, Function::gpio(0));
        set_gpio_function(&dev, 2, Function::gpiohs(0));
        let (_w, outside) = drive_into(&dev, "io2");
        outside.set(Level::High);
        assert_eq!(counter.0.load(Ordering::Relaxed), 0);
        // Loop GPIO0's own output back through its pad.
        fabric.drive(Function::gpio(0), true, true);
        assert_eq!(counter.0.load(Ordering::Relaxed), 1);
        assert!(fabric.input(Function::gpio(0)));
    }

    #[test]
    fn debug_reads_are_side_effect_free() {
        let dev = Fpioa::default();
        let before = *dev.fabric.state.lock();
        assert_eq!(read_debug(&*dev.fabric, 0x10), 0x0090_0012);
        assert_eq!(*dev.fabric.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let saved = Fpioa::default();
        set_gpio_function(&saved, 9, Function::gpiohs(5));
        write(&*saved.fabric, TIE_EN + 12, 0x55);
        saved.fabric.drive(Function::gpiohs(5), true, true);
        saved.fabric.drive(Function::UART1_TX, true, false);
        let restored = Fpioa::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.fabric.state.lock();
        assert_eq!(before, *restored.fabric.state.lock());
        assert!(restored.fabric.pad(9));
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(read(&*saved.fabric, 4 * 9), 120);
    }
}
