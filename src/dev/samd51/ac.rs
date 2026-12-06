//! The SAM D5x analog comparators (`samd51.ac`; DS60001507N §46).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST` (0), `ENABLE` (1) |
//! | `0x01` | `CTRLB`: `START0/1`, write-only |
//! | `0x02` | `EVCTRL`: `COMPEO0/1` (1:0), `WINEO0` (4), `COMPEI0/1` (9:8), `INVEI0/1` (13:12); enable-protected |
//! | `0x04`, `0x05`, `0x06` | `INTENCLR`, `INTENSET`, `INTFLAG`: `COMP0/1` (1:0), `WIN0` (4) |
//! | `0x07` | `STATUSA`: `STATE0/1` (1:0), `WSTATE0` (5:4) |
//! | `0x08` | `STATUSB`: `READY0/1` |
//! | `0x09` | `DBGCTRL` |
//! | `0x0a` | `WINCTRL`: `WEN0` (0), `WINTSEL0` (2:1) |
//! | `0x0c`, `0x0d` | `SCALER0/1`: `VALUE` (5:0) |
//! | `0x10`, `0x14` | `COMPCTRL0/1`: `ENABLE`, `SINGLE`, `INTSEL` (4:3), `RUNSTDBY`, `MUXNEG` (10:8), `MUXPOS` (14:12), `SWAP`, `SPEED`, `HYSTEN`, `HYST` (21:20), `FLEN` (26:24), `OUT` (29:28) |
//! | `0x20` | `SYNCBUSY`: always zero |
//! | `0x24` | `CALIB`: reset `0x0101`; enable-protected |
//!
//! # The comparison
//!
//! There is no analogue world behind the pins, so every input is a level in
//! millivolts, as on `samd51.adc`: `AIN0`…`AIN3` (the `ain-mv` property,
//! changed at run time with [`Ac::set_millivolts`]), the scaler `VSCALE =
//! VDDANA × (VALUE + 1) / 64` of each comparator (§46.8.11, `vddana-mv`), the
//! bandgap at 1.1 V (§19.6.2), ground, and DAC0's output (`dac-mv`, or what
//! a `samd51.dac` linked to this block hands it through [`Ac::set_dac`]).
//! A comparator's output is one when its positive input is above its
//! negative one (§46.6.1). `COMPCTRLx.SWAP` exchanges the inputs and inverts
//! the output, so an exactly equal pair reads one swapped and zero not —
//! the inversion the DS's offset-compensation note describes. With
//! `HYSTEN`, in continuous mode only, the output rises when the difference
//! passes `+h/2` and falls when it passes `−h/2`, `h` being `HYST`'s 25 to
//! 100 mV: the DS gives the width, not how it straddles zero, so it is taken
//! as symmetric.
//!
//! # Time
//!
//! The comparators sample on `GCLK_AC` — the object's `clock`, generic clock
//! channel 32 — and the model takes one sample a tick while something is
//! changing and none while nothing is. Enabling a comparator in continuous
//! mode (`CTRLA.ENABLE` and `COMPCTRLx.ENABLE`), or starting a single-shot
//! one, costs [`STARTUP`] ticks — the "2–3 cycles" of Figures 46-2 and 46-3;
//! the analogue start-up time on top of them is an electrical figure the
//! model does not add. Then samples are taken one a tick; with
//! `COMPCTRLx.FLEN` a 3- or 5-sample majority filter (§46.6.7) holds the
//! output until `N/2 + 1` of the last `N` agree, and the first output comes
//! with the `N`th sample. At that output `STATUSB.READYx` rises, `STATUSA`
//! takes the state, and the interrupt flag rises as `INTSEL` asks:
//! on a toggle, a rising or a falling edge of the output (compared with the
//! one before, zero at the start), or at the end of every single-shot
//! comparison (`EOC`). In continuous mode the output follows every change of
//! its inputs, a sample — and, filtered, a few samples — later.
//!
//! A single-shot comparison is started by `CTRLB.STARTx`, which also clears
//! `READYx`, or by a `socx` event — a rising edge, falling with `INVEIx`,
//! with `COMPEIx` set — which does not (§46.6.2.4.2).
//!
//! # Window mode (§46.6.4)
//!
//! With `WINCTRL.WEN0` the pair judges a window: both outputs one (the
//! shared input above both thresholds) is `ABOVE`, both zero `BELOW`, and
//! one of each `INSIDE`, whichever comparator holds the upper limit.
//! `STATUSA.WSTATE0` shows it, and `INTFLAG.WIN0` rises when it moves to
//! what `WINTSEL0` asks for (above, inside, below, or out of the window).
//! In single-shot window mode either start starts both.
//!
//! # Outputs
//!
//! The event outputs are levels, "a copy of the comparator status" and of
//! the window's inside state (§46.6.12): `ev-comp0`, `ev-comp1` and
//! `ev-win0`, each low while its `EO` bit is clear; the EVSYS detects their
//! edges. `cmp0` and `cmp1` are the `CMPx` pins (PA12/PA18 and PA13/PA19 on
//! function M): the comparator's state while `COMPCTRLx.OUT` routes it,
//! low otherwise; the asynchronous and synchronous routes differ only by a
//! sampling delay that the model does not have. The interrupt line is the
//! DFP's `AC_IRQn` (122).
//!
//! # Not modelled
//!
//! `SPEED`, `RUNSTDBY`, `DBGCTRL` and `CALIB` are storage: an ideal
//! comparator has no speed or bias to trim. Sleep-mode asynchronous
//! detection behaves as continuous sampling.
//!
//! # Write protection
//!
//! Given `pac` and `perid` (72, `ID_AC`), every register but `CTRLB` and
//! `INTFLAG` is guarded by the PAC (§46.5.8).
//!
//! Sources: the DS chapter above and §19.6.2 for the bandgap; offsets,
//! reset values, the interrupt number, the generic clock channel, the
//! event generator (107–109) and user (59, 60) numbers and the pin functions
//! from the SAMD51 DFP's `component/ac.h`, `instance/ac.h`, `samd51j20a.h`,
//! `pio/samd51j20a.h` and `atdf/ATSAMD51J20A.atdf` (Apache-2.0, © Microchip
//! Technology Inc.). No emulator source of any licence was consulted.

use alloc::format;
use alloc::sync::{Arc, Weak};

use crate::core::device::{DeviceClass, Export, ExportId, PropertySpec, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::adc::BANDGAP_MV;
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, Shared, merge, read_regs, write_regs};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.ac";
const STATE_VERSION: u32 = 1;

/// What a `samd51.ac` publishes for the DAC that feeds its `DAC0` input: an
/// opaque handle to the block, downcast to `Shared<Ac>`, whose
/// [`Ac::set_dac`] it calls.
pub const AC_PORT: ExportId = ExportId(0x5603);

/// `GCLK_AC` cycles from an enable or a start to the first sample.
pub const STARTUP: u32 = 3;

/// The comparators' shared input pins.
pub const PINS: usize = 4;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
// EVCTRL.
const COMPEO: [u32; 2] = [1 << 0, 1 << 1];
const WINEO0: u32 = 1 << 4;
const COMPEI: [u32; 2] = [1 << 8, 1 << 9];
const INVEI: [u32; 2] = [1 << 12, 1 << 13];
const EVCTRL_MASK: u32 = 0x3313;
// INTFLAG.
const COMP: [u32; 2] = [1 << 0, 1 << 1];
const WIN0: u32 = 1 << 4;
const INT_MASK: u32 = 0x13;
// WINCTRL.
const WEN0: u32 = 1 << 0;
// COMPCTRLx.
const C_ENABLE: u32 = 1 << 1;
const C_SINGLE: u32 = 1 << 2;
const C_SWAP: u32 = 1 << 15;
const C_HYSTEN: u32 = 1 << 19;
const COMPCTRL_MASK: u32 = 0x373b_f75e;

const INTSEL_TOGGLE: u32 = 0;
const INTSEL_RISING: u32 = 1;
const INTSEL_FALLING: u32 = 2;
const INTSEL_EOC: u32 = 3;

const WSTATE_ABOVE: u32 = 0;
const WSTATE_INSIDE: u32 = 1;
const WSTATE_BELOW: u32 = 2;

// Outputs, in `outputs()` order.
const OUT_EV_COMP: [u32; 2] = [0, 1];
const OUT_EV_WIN: u32 = 2;
const OUT_CMP: [u32; 2] = [3, 4];

const R_CTRLA: u32 = 0;
const R_CTRLB: u32 = 1;
const R_EVCTRL: u32 = 2;
const R_INTENCLR: u32 = 3;
const R_INTENSET: u32 = 4;
const R_INTFLAG: u32 = 5;
const R_STATUSA: u32 = 6;
const R_STATUSB: u32 = 7;
const R_DBGCTRL: u32 = 8;
const R_WINCTRL: u32 = 9;
const R_SCALER: u32 = 10; // + n
const R_COMPCTRL: u32 = 12; // + n
const R_SYNCBUSY: u32 = 14;
const R_CALIB: u32 = 15;

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00 => (R_CTRLA, 0x00, 1),
        0x01 => (R_CTRLB, 0x01, 1),
        0x02 | 0x03 => (R_EVCTRL, 0x02, 2),
        0x04 => (R_INTENCLR, 0x04, 1),
        0x05 => (R_INTENSET, 0x05, 1),
        0x06 => (R_INTFLAG, 0x06, 1),
        0x07 => (R_STATUSA, 0x07, 1),
        0x08 => (R_STATUSB, 0x08, 1),
        0x09 => (R_DBGCTRL, 0x09, 1),
        0x0a => (R_WINCTRL, 0x0a, 1),
        0x0c | 0x0d => (R_SCALER + at - 0x0c, at, 1),
        0x10..=0x17 => (R_COMPCTRL + (at - 0x10) / 4, at & !3, 4),
        0x20..=0x23 => (R_SYNCBUSY, 0x20, 4),
        0x24 | 0x25 => (R_CALIB, 0x24, 2),
        _ => return None,
    })
}

/// The levels behind the multiplexers, in millivolts. Part of the snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Analog {
    ain: [u32; PINS],
    vddana: u32,
    dac0: u32,
}

/// Where a comparator stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Phase {
    /// Disabled, or a single-shot comparator between comparisons.
    #[default]
    Idle,
    /// Counting the start-up ticks that remain.
    Starting(u32),
    /// Taking the first `N` samples: how many so far.
    Sampling(u32),
    /// Continuous, with a valid output.
    Running,
}

impl Phase {
    fn code(self) -> (u32, u32) {
        match self {
            Phase::Idle => (0, 0),
            Phase::Starting(n) => (1, n),
            Phase::Sampling(n) => (2, n),
            Phase::Running => (3, 0),
        }
    }

    fn from_code(kind: u32, n: u32) -> Phase {
        match kind {
            1 => Phase::Starting(n.min(STARTUP)),
            2 => Phase::Sampling(n.min(5)),
            3 => Phase::Running,
            _ => Phase::Idle,
        }
    }
}

/// One comparator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Comp {
    compctrl: u32,
    scaler: u32,
    phase: Phase,
    /// The samples, newest in bit 0.
    hist: u32,
    state: bool,
    ready: bool,
    /// The `socx` event input's level.
    soc_in: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    evctrl: u32,
    ints: Ints,
    dbgctrl: u32,
    winctrl: u32,
    calib: u32,
    comp: [Comp; 2],
    wstate: u32,
    /// The inputs changed since the outputs last settled: sample again.
    dirty: bool,
    tick: u64,
}

impl State {
    fn fresh(tick: u64, dbgctrl: u32, soc_in: [bool; 2]) -> State {
        let mut comp = [Comp::default(); 2];
        for (c, level) in comp.iter_mut().zip(soc_in) {
            c.soc_in = level;
        }
        State {
            ctrla: 0,
            evctrl: 0,
            ints: Ints::default(),
            dbgctrl,
            winctrl: 0,
            calib: 0x0101,
            comp,
            wstate: WSTATE_ABOVE,
            dirty: false,
            tick,
        }
    }

    fn on(&self, x: usize) -> bool {
        self.ctrla & ENABLE != 0 && self.comp[x].compctrl & C_ENABLE != 0
    }

    fn single(&self, x: usize) -> bool {
        self.comp[x].compctrl & C_SINGLE != 0
    }

    fn window(&self) -> bool {
        self.winctrl & WEN0 != 0
    }

    /// The filter length: 1, 3 or 5 samples.
    fn flen(&self, x: usize) -> u32 {
        match self.comp[x].compctrl >> 24 & 7 {
            1 => 3,
            2 => 5,
            _ => 1,
        }
    }

    fn statusa(&self) -> u32 {
        u32::from(self.comp[0].state) | u32::from(self.comp[1].state) << 1 | self.wstate << 4
    }

    fn statusb(&self) -> u32 {
        u32::from(self.comp[0].ready) | u32::from(self.comp[1].ready) << 1
    }

    /// Whether a sample a tick is wanted.
    fn busy(&self) -> bool {
        (0..2).any(|x| match self.comp[x].phase {
            Phase::Starting(_) | Phase::Sampling(_) => true,
            Phase::Running => self.dirty,
            Phase::Idle => false,
        })
    }

    /// Bring comparator `x` to where its enables put it: started in
    /// continuous mode, idle in single-shot mode or when off.
    fn rearm(&mut self, x: usize) {
        if self.on(x) {
            if !self.single(x) && self.comp[x].phase == Phase::Idle {
                self.comp[x].phase = Phase::Starting(STARTUP);
            }
        } else {
            self.comp[x].phase = Phase::Idle;
            self.comp[x].ready = false;
        }
    }

    /// Start a single-shot comparison on `x`, and on the pair in window
    /// mode.
    fn start_single(&mut self, x: usize, clear_ready: bool) {
        let both = self.window() && self.single(0) && self.single(1);
        for y in 0..2 {
            if (y == x || both) && self.on(y) && self.single(y) {
                self.comp[y].phase = Phase::Starting(STARTUP);
                self.comp[y].hist = 0;
                if clear_ready {
                    self.comp[y].ready = false;
                }
            }
        }
    }

    /// The level of input `mux` of comparator `x`, positive or negative.
    fn level(&self, a: &Analog, x: usize, negative: bool) -> i64 {
        let ctl = self.comp[x].compctrl;
        let vscale = u64::from(a.vddana) * u64::from(self.comp[x].scaler + 1) / 64;
        let mv = if negative {
            match ctl >> 8 & 7 {
                m @ 0..=3 => u64::from(a.ain[m as usize]),
                4 => 0,
                5 => vscale,
                6 => u64::from(BANDGAP_MV),
                _ => u64::from(a.dac0),
            }
        } else {
            match ctl >> 12 & 7 {
                m @ 0..=3 => u64::from(a.ain[m as usize]),
                4 => vscale,
                _ => 0,
            }
        };
        mv as i64
    }

    /// One raw sample of comparator `x`.
    fn sample(&self, a: &Analog, x: usize) -> bool {
        let ctl = self.comp[x].compctrl;
        let d = self.level(a, x, false) - self.level(a, x, true);
        // Hysteresis around the previous sample, continuous mode only.
        let half = if ctl & C_HYSTEN != 0 && ctl & C_SINGLE == 0 {
            i64::from((ctl >> 20 & 3) + 1) * 25 / 2
        } else {
            0
        };
        let last = self.comp[x].hist & 1 != 0;
        let above = |d: i64| if last { d > -half } else { d > half };
        if ctl & C_SWAP != 0 { !above(-d) } else { above(d) }
    }

    /// Comparator `x` has a new output `out`, at the end of a comparison
    /// (`done`) or a change in continuous mode.
    fn output(&mut self, x: usize, out: bool, done: bool) {
        let old = self.comp[x].state;
        self.comp[x].state = out;
        self.comp[x].ready = true;
        let fire = match self.comp[x].compctrl >> 3 & 3 {
            INTSEL_TOGGLE => old != out,
            INTSEL_RISING => !old && out,
            INTSEL_FALLING => old && !out,
            INTSEL_EOC => done && self.single(x),
            _ => false,
        };
        if fire {
            self.ints.flag |= COMP[x];
        }
    }

    /// The window function after the outputs moved.
    fn update_window(&mut self) {
        if !self.window() {
            return;
        }
        let w = match (self.comp[0].state, self.comp[1].state) {
            (true, true) => WSTATE_ABOVE,
            (false, false) => WSTATE_BELOW,
            _ => WSTATE_INSIDE,
        };
        let old = core::mem::replace(&mut self.wstate, w);
        if old == w {
            return;
        }
        let fire = match self.winctrl >> 1 & 3 {
            0 => w == WSTATE_ABOVE,
            1 => w == WSTATE_INSIDE,
            2 => w == WSTATE_BELOW,
            _ => old == WSTATE_INSIDE,
        };
        if fire {
            self.ints.flag |= WIN0;
        }
    }

    /// One tick of sampling.
    fn step(&mut self, a: &Analog) {
        let mut settled = true;
        for x in 0..2 {
            let n = self.flen(x);
            let mask = (1u32 << n) - 1;
            match self.comp[x].phase {
                Phase::Idle => continue,
                Phase::Starting(left) => {
                    self.comp[x].phase = if left > 1 {
                        Phase::Starting(left - 1)
                    } else {
                        Phase::Sampling(0)
                    };
                    settled = false;
                    continue;
                }
                Phase::Sampling(_) | Phase::Running => {}
            }
            let raw = self.sample(a, x);
            let c = &mut self.comp[x];
            c.hist = (c.hist << 1 | u32::from(raw)) & 0x1f;
            let votes = (c.hist & mask).count_ones();
            let out = votes > n / 2;
            match c.phase {
                Phase::Sampling(k) if k + 1 < n => {
                    c.phase = Phase::Sampling(k + 1);
                    settled = false;
                }
                Phase::Sampling(_) => {
                    let single = self.single(x);
                    self.comp[x].phase = if single { Phase::Idle } else { Phase::Running };
                    self.output(x, out, true);
                    // A continuous comparator keeps sampling until its
                    // filter agrees with its inputs.
                    self.dirty |= !single;
                    settled = false;
                }
                _ => {
                    if out != c.state {
                        self.output(x, out, false);
                    }
                    // Settled once every filtered sample agrees with what
                    // the inputs now give.
                    let c = &self.comp[x];
                    let uniform = c.hist & mask == if raw { mask } else { 0 };
                    if !uniform || out != raw {
                        settled = false;
                    }
                }
            }
        }
        self.update_window();
        if settled {
            self.dirty = false;
        }
    }
}

/// A SAM D5x AC.
#[derive(Debug)]
pub struct Ac {
    analog: Mutex<Analog>,
    state: Mutex<State>,
    /// The levels last driven on the outputs: derived, re-driven by
    /// `announce`.
    driven: Mutex<[bool; 5]>,
    /// The shared half, for [`AC_PORT`] and to wake the block when an input
    /// moves.
    me: Mutex<Weak<Shared<Ac>>>,
}

impl Ac {
    /// Set what input pin `AINn` reads, in millivolts. An input past `AIN3`
    /// is ignored.
    pub fn set_millivolts(&self, pin: usize, mv: u32) {
        if let Some(slot) = self.analog.lock().ain.get_mut(pin) {
            *slot = mv;
        }
        self.inputs_moved();
    }

    /// What input pin `AINn` reads, in millivolts.
    #[must_use]
    pub fn millivolts(&self, pin: usize) -> Option<u32> {
        self.analog.lock().ain.get(pin).copied()
    }

    /// Set the level of the `DAC0` input, in millivolts: what a linked
    /// `samd51.dac` calls as its output 0 moves.
    pub fn set_dac(&self, mv: u32) {
        self.analog.lock().dac0 = mv;
        self.inputs_moved();
    }

    /// Set VDDANA, the scalers' supply, in millivolts.
    pub fn set_vddana(&self, mv: u32) {
        self.analog.lock().vddana = mv;
        self.inputs_moved();
    }

    /// The comparators' outputs (`STATUSA.STATE0/1`).
    #[must_use]
    pub fn states(&self) -> [bool; 2] {
        let s = self.state.lock();
        [s.comp[0].state, s.comp[1].state]
    }

    /// An input moved: sample again from the next tick. Called with no lock
    /// held.
    fn inputs_moved(&self) {
        let me = self.me.lock().upgrade();
        match me {
            Some(shared) => shared.input(|p, ctx| {
                p.mark_dirty();
                p.drive(ctx, false);
            }),
            None => self.mark_dirty(),
        }
    }

    /// A running comparator samples again; one starting up or idle takes
    /// the new levels at its next sample anyway.
    fn mark_dirty(&self) {
        let mut s = self.state.lock();
        s.dirty = s.comp.iter().any(|c| c.phase == Phase::Running);
    }

    fn drive(&self, ctx: &mut Ctx<'_>, force: bool) {
        let levels = {
            let s = self.state.lock();
            let pin = |x: usize| s.comp[x].ready && s.comp[x].state && s.comp[x].compctrl >> 28 & 3 != 0;
            [
                s.evctrl & COMPEO[0] != 0 && s.comp[0].ready && s.comp[0].state,
                s.evctrl & COMPEO[1] != 0 && s.comp[1].ready && s.comp[1].state,
                s.evctrl & WINEO0 != 0 && s.window() && s.wstate == WSTATE_INSIDE,
                pin(0),
                pin(1),
            ]
        };
        let mut driven = self.driven.lock();
        let lines = [OUT_EV_COMP[0], OUT_EV_COMP[1], OUT_EV_WIN, OUT_CMP[0], OUT_CMP[1]];
        for (i, line) in lines.into_iter().enumerate() {
            if force || driven[i] != levels[i] {
                ctx.drive(line, Level::from_bool(levels[i]));
            }
        }
        *driven = levels;
    }
}

impl Peripheral for Ac {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        *self.me.lock() = Arc::downgrade(shared);
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        if which != AC_PORT {
            return None;
        }
        let me = self.me.lock().upgrade()?;
        Some(Export::Opaque(me))
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // CTRLB and INTFLAG (§46.5.8).
        periph::exempt_ranges(offset, &[(0x01, 0x02), (0x06, 0x07)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            R_CTRLA => s.ctrla,
            R_EVCTRL => s.evctrl,
            R_INTENCLR | R_INTENSET => s.ints.en,
            R_INTFLAG => s.ints.flag,
            R_STATUSA => s.statusa(),
            R_STATUSB => s.statusb(),
            R_DBGCTRL => s.dbgctrl,
            R_WINCTRL => s.winctrl,
            R_CALIB => s.calib,
            id if (R_SCALER..R_SCALER + 2).contains(&id) => s.comp[(id - R_SCALER) as usize].scaler,
            id if (R_COMPCTRL..R_COMPCTRL + 2).contains(&id) => s.comp[(id - R_COMPCTRL) as usize].compctrl,
            // CTRLB is write-only; SYNCBUSY never busy.
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        {
            let mut s = self.state.lock();
            write_regs(offset, value, mask, layout, |id, v, m| {
                let enabled = s.ctrla & ENABLE != 0;
                match id {
                    R_CTRLA => {
                        if v & SWRST != 0 {
                            let soc = [s.comp[0].soc_in, s.comp[1].soc_in];
                            *s = State::fresh(s.tick, s.dbgctrl, soc);
                            return;
                        }
                        s.ctrla = merge(s.ctrla, v, m) & ENABLE;
                        for x in 0..2 {
                            s.rearm(x);
                        }
                    }
                    R_CTRLB => {
                        for x in 0..2 {
                            if v >> x & 1 != 0 {
                                s.start_single(x, true);
                            }
                        }
                    }
                    R_EVCTRL if !enabled => s.evctrl = merge(s.evctrl, v, m) & EVCTRL_MASK,
                    R_INTENCLR => s.ints.clear_enable(v),
                    R_INTENSET => s.ints.set_enable(v, INT_MASK),
                    R_INTFLAG => s.ints.ack(v),
                    R_DBGCTRL => s.dbgctrl = v & 1,
                    R_WINCTRL => {
                        s.winctrl = merge(s.winctrl, v, m) & 7;
                        s.update_window();
                    }
                    R_CALIB if !enabled => s.calib = merge(s.calib, v, m) & 3 | 0x0100,
                    id if (R_SCALER..R_SCALER + 2).contains(&id) => {
                        let x = (id - R_SCALER) as usize;
                        s.comp[x].scaler = v & 0x3f;
                        s.dirty = true;
                    }
                    id if (R_COMPCTRL..R_COMPCTRL + 2).contains(&id) => {
                        let x = (id - R_COMPCTRL) as usize;
                        let old = s.comp[x].compctrl;
                        // Writing ENABLE locks every other field (§46.8.12).
                        let writable = if old & C_ENABLE != 0 { C_ENABLE } else { COMPCTRL_MASK };
                        s.comp[x].compctrl = merge(old, v, m & writable);
                        if (old ^ s.comp[x].compctrl) & C_ENABLE != 0 {
                            s.comp[x].phase = Phase::Idle;
                            s.comp[x].hist = 0;
                        }
                        s.rearm(x);
                    }
                    _ => {}
                }
            });
        }
        self.drive(ctx, false);
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn outputs(&self) -> &[&'static str] {
        &["ev-comp0", "ev-comp1", "ev-win0", "cmp0", "cmp1"]
    }

    fn input(&self, port: &str) -> Option<u32> {
        match port {
            "soc0" => Some(0),
            "soc1" => Some(1),
            _ => None,
        }
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        {
            let mut s = self.state.lock();
            let x = line as usize;
            let high = level.is_high();
            let old = core::mem::replace(&mut s.comp[x].soc_in, high);
            let edge = if s.evctrl & INVEI[x] != 0 { old && !high } else { !old && high };
            if edge && s.evctrl & COMPEI[x] != 0 {
                s.start_single(x, false);
            }
        }
        self.drive(ctx, false);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        self.drive(ctx, true);
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        s.busy().then_some(s.tick + 1)
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let analog = *self.analog.lock();
        {
            let mut s = self.state.lock();
            if to <= s.tick {
                return;
            }
            if s.busy() {
                // One sample, at the next tick.
                s.tick += 1;
                s.step(&analog);
            } else {
                s.tick = to;
            }
        }
        self.drive(ctx, false);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let soc = [s.comp[0].soc_in, s.comp[1].soc_in];
        *s = State::fresh(s.tick, 0, soc);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let a = *self.analog.lock();
        let s = *self.state.lock();
        for v in a.ain.iter().chain([a.vddana, a.dac0].iter()) {
            w.write_u32(*v)?;
        }
        for v in [s.ctrla, s.evctrl, s.dbgctrl, s.winctrl, s.calib, s.wstate] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        for c in &s.comp {
            let (kind, n) = c.phase.code();
            for v in [c.compctrl, c.scaler, kind, n, c.hist] {
                w.write_u32(v)?;
            }
            for b in [c.state, c.ready, c.soc_in] {
                w.write_bool(b)?;
            }
        }
        w.write_bool(s.dirty)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut a = Analog {
            ain: [0; PINS],
            vddana: 0,
            dac0: 0,
        };
        for v in &mut a.ain {
            *v = r.read_u32()?;
        }
        a.vddana = r.read_u32()?;
        a.dac0 = r.read_u32()?;
        let mut s = State::fresh(0, 0, [false; 2]);
        s.ctrla = r.read_u32()? & ENABLE;
        s.evctrl = r.read_u32()? & EVCTRL_MASK;
        s.dbgctrl = r.read_u32()? & 1;
        s.winctrl = r.read_u32()? & 7;
        s.calib = r.read_u32()? & 0x0103;
        s.wstate = r.read_u32()? & 3;
        s.ints = Ints::load(r, INT_MASK)?;
        for c in &mut s.comp {
            c.compctrl = r.read_u32()? & COMPCTRL_MASK;
            c.scaler = r.read_u32()? & 0x3f;
            let kind = r.read_u32()?;
            let n = r.read_u32()?;
            c.phase = Phase::from_code(kind, n);
            c.hist = r.read_u32()? & 0x1f;
            c.state = r.read_bool()?;
            c.ready = r.read_bool()?;
            c.soc_in = r.read_bool()?;
        }
        s.dirty = r.read_bool()?;
        s.tick = r.read_u64()?;
        *self.analog.lock() = a;
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.ac` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x AC: two comparators of millivolt levels, window mode, filters, events",
    properties: &[
        PropertySpec {
            name: "ain-mv",
            kind: ValueKind::List,
            required: false,
            summary: "AIN0..AIN3's levels in millivolts, indexed by pin (default 0)",
        },
        PropertySpec {
            name: "vddana-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "VDDANA, which the scalers divide (default 3300)",
        },
        PropertySpec {
            name: "dac-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the DAC0 input until a linked DAC sets it (default 0)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

/// The largest level a property may give, as `samd51.adc` has it.
const MAX_MV: u64 = 10_000;

fn millivolts(prop: &str, v: u64) -> Result<u32> {
    if v > MAX_MV {
        return Err(Error::Property(format!(
            "`{prop}` is {v} mV; a SAM D5x analog input stays under {MAX_MV}"
        )));
    }
    Ok(v as u32)
}

fn build(props: &Props) -> Result<Block<Ac>> {
    periph::build(props, |r, _| {
        let mut ain = [0u32; PINS];
        if let Some(items) = r.optional_list("ain-mv")? {
            if items.len() > PINS {
                return Err(Error::Property(format!(
                    "`ain-mv` lists {} pins, and the AC has {PINS}",
                    items.len()
                )));
            }
            for (slot, v) in ain.iter_mut().zip(items) {
                *slot = millivolts("ain-mv", v.to_uint("ain-mv")?)?;
            }
        }
        let vddana = match r.optional::<u64>("vddana-mv")? {
            Some(v) => millivolts("vddana-mv", v)?,
            None => 3300,
        };
        let dac0 = match r.optional::<u64>("dac-mv")? {
            Some(v) => millivolts("dac-mv", v)?,
            None => 0,
        };
        Ok(Ac {
            analog: Mutex::with_rank(LockRank::DEVICE, Analog { ain, vddana, dac0 }),
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, 0, [false; 2])),
            driven: Mutex::with_rank(LockRank::DEVICE, [false; 5]),
            me: Mutex::with_rank(LockRank::WIRE, Weak::new()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .prop(PropSchema::new("ain-mv", ValueKind::List))
        .prop(PropSchema::new("vddana-mv", ValueKind::Uint))
        .prop(PropSchema::new("dac-mv", ValueKind::Uint))
        .port("ev-comp0", PortDir::Out)
        .port("ev-comp1", PortDir::Out)
        .port("ev-win0", PortDir::Out)
        .port("cmp0", PortDir::Out)
        .port("cmp1", PortDir::Out)
        .port("soc0", PortDir::In)
        .port("soc1", PortDir::In)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn ac() -> Block<Ac> {
        build(&Props::new()).unwrap()
    }

    /// COMPCTRL for AIN`pos` against `neg`'s mux code, with `extra`.
    fn compctrl(pos: u32, neg: u32, extra: u32) -> u32 {
        3 << 16 | pos << 12 | neg << 8 | extra
    }

    #[test]
    fn continuous_mode_follows_its_inputs_after_start_up() {
        let a = ac();
        a.peripheral().set_millivolts(0, 1500);
        a.poke_n(0x05, 1, COMP[0]);
        // AIN0 against the bandgap (1.1 V), interrupt on a toggle.
        a.poke(0x10, compctrl(0, 6, C_ENABLE));
        a.poke_n(0x00, 1, ENABLE);
        assert_eq!(a.peek_n(0x08, 1), 0, "not ready during start-up");
        periph::run_for(&a, u64::from(STARTUP));
        assert_eq!(a.peek_n(0x08, 1), 0);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x08, 1), 1, "READY0 with the first sample");
        assert_eq!(a.peek_n(0x07, 1), 1, "1.5 V above 1.1 V");
        assert_eq!(a.peek_n(0x06, 1), COMP[0], "a toggle from zero");
        a.poke_n(0x06, 1, COMP[0]);
        a.peripheral().set_millivolts(0, 900);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 0);
        assert_eq!(a.peek_n(0x06, 1), COMP[0]);
        assert_eq!(a.peripheral().irq(), 1);
    }

    #[test]
    fn a_five_sample_filter_waits_for_a_majority() {
        let a = ac();
        a.peripheral().set_millivolts(0, 2000);
        a.poke(0x10, compctrl(0, 4, C_ENABLE | 2 << 24));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, u64::from(STARTUP) + 4);
        assert_eq!(a.peek_n(0x08, 1), 0, "the fifth sample is the first output");
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 1);
        a.peripheral().set_millivolts(0, 0);
        periph::run_for(&a, 2);
        assert_eq!(a.peek_n(0x07, 1), 1, "two of five");
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "three of five");
    }

    #[test]
    fn single_shot_compares_once_per_start_and_flags_eoc() {
        let a = ac();
        a.peripheral().set_millivolts(2, 500);
        a.poke_n(0x0c, 1, 31);
        a.poke_n(0x05, 1, COMP[0]);
        // AIN2 against VSCALE = 3300 × 32/64 = 1650 mV, EOC.
        a.poke(0x10, compctrl(2, 5, C_ENABLE | C_SINGLE | INTSEL_EOC << 3));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, 10);
        assert_eq!(a.peek_n(0x08, 1), 0, "idle until started");
        a.poke_n(0x01, 1, 1);
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x08, 1), 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "0.5 V under 1.65 V");
        assert_eq!(a.peek_n(0x06, 1), COMP[0], "end of comparison");
        a.peripheral().set_millivolts(2, 3000);
        periph::run_for(&a, 10);
        assert_eq!(a.peek_n(0x07, 1), 0, "no new comparison without a start");
        a.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "COMPEI0 is clear: the event is ignored");
    }

    #[test]
    fn the_window_reports_inside_and_drives_its_event() {
        let a = ac();
        a.peripheral().set_millivolts(0, 1000);
        a.poke_n(0x0c, 1, 31); // 1650 mV upper
        a.poke_n(0x0d, 1, 15); // 825 mV lower
        a.poke(0x10, compctrl(0, 5, C_ENABLE));
        a.poke(0x14, compctrl(0, 5, C_ENABLE));
        a.poke_n(0x02, 2, WINEO0);
        a.poke_n(0x05, 1, WIN0);
        a.poke_n(0x0a, 1, WEN0 | 3 << 1);
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x07, 1) >> 4, WSTATE_INSIDE);
        a.peripheral().set_millivolts(0, 2000);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1) >> 4, WSTATE_ABOVE);
        assert_eq!(a.peek_n(0x06, 1) & WIN0, WIN0, "left the window");
    }

    #[test]
    fn swap_inverts_and_hysteresis_holds_near_the_threshold() {
        let a = ac();
        a.peripheral().set_millivolts(0, 1110);
        // HYST 50 mV: ±25 mV around the bandgap.
        a.poke(0x10, compctrl(0, 6, C_ENABLE | C_HYSTEN | 1 << 20));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, u64::from(STARTUP) + 1);
        assert_eq!(a.peek_n(0x07, 1), 0, "10 mV above is inside the band");
        a.peripheral().set_millivolts(0, 1130);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 1);
        a.peripheral().set_millivolts(0, 1090);
        periph::run_for(&a, 1);
        assert_eq!(a.peek_n(0x07, 1), 1, "10 mV below still holds");
        let b = ac();
        b.peripheral().set_millivolts(0, 1500);
        b.poke(0x10, compctrl(0, 6, C_ENABLE | C_SWAP));
        b.poke_n(0x00, 1, ENABLE);
        periph::run_for(&b, u64::from(STARTUP) + 1);
        assert_eq!(b.peek_n(0x07, 1), 1, "swapped and inverted: the same answer");
    }

    #[test]
    fn an_enabled_comparator_locks_its_control() {
        let a = ac();
        a.poke(0x10, compctrl(0, 6, C_ENABLE));
        a.poke(0x10, compctrl(1, 4, C_ENABLE));
        assert_eq!(a.peek(0x10) >> 12 & 7, 0);
        a.poke(0x10, 0);
        a.poke(0x10, compctrl(1, 4, 0));
        assert_eq!(a.peek(0x10) >> 12 & 7, 1);
    }

    #[test]
    fn reads_have_no_side_effects_and_a_snapshot_round_trips() {
        let a = ac();
        a.peripheral().set_millivolts(1, 700);
        a.poke(0x10, compctrl(1, 6, C_ENABLE | 1 << 24));
        a.poke_n(0x00, 1, ENABLE);
        periph::run_for(&a, 2);
        for off in (0..0x28).step_by(4) {
            let _ = a.peek(off);
        }
        let b = ac();
        periph::round_trip(&a, &b);
        periph::run_for(&b, 10);
        assert_eq!(b.peek_n(0x08, 1), 1);
        assert_eq!(b.peek_n(0x07, 1), 0, "0.7 V under the bandgap");
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x24) & 0xffff, 0x0101);
    }
}
