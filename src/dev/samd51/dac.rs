//! The SAM D5x digital-to-analog converter (`samd51.dac`; DS60001507N §47).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST` (0), `ENABLE` (1) |
//! | `0x01` | `CTRLB`: `DIFF` (0), `REFSEL` (2:1); reset `0x02` (VDDANA) |
//! | `0x02` | `EVCTRL`: `STARTEI0/1`, `EMPTYEO0/1`, `INVEI0/1`, `RESRDYEO0/1` |
//! | `0x04`, `0x05`, `0x06` | `INTENCLR`, `INTENSET`, `INTFLAG`: `UNDERRUN0/1` (1:0), `EMPTY0/1` (3:2), `RESRDY0/1` (5:4), `OVERRUN0/1` (7:6) |
//! | `0x07` | `STATUS`: `READY0/1` (1:0), `EOC0/1` (3:2) |
//! | `0x08` | `SYNCBUSY`: always zero |
//! | `0x0c`, `0x0e` | `DACCTRL0`, `DACCTRL1`: `LEFTADJ`, `ENABLE`, `CCTRL`, `FEXT`, `RUNSTDBY`, `DITHER`, `REFRESH` (11:8), `OSR` (15:13) |
//! | `0x10`, `0x12` | `DATA0`, `DATA1` |
//! | `0x14`, `0x16` | `DATABUF0`, `DATABUF1` |
//! | `0x18` | `DBGCTRL` |
//! | `0x1c`, `0x1e` | `RESULT0`, `RESULT1` |
//!
//! `CTRLB`, `EVCTRL` and `DACCTRLx` are enable-protected (§47.6.2.1).
//!
//! # A conversion (§47.6.2.4)
//!
//! A DAC with `DACCTRLx.ENABLE` set while the controller is enabled is ready
//! at once — `STATUS.READYx` rises with the enable; the start-up time is not
//! modelled — and converts what it is given:
//!
//! * without `EVCTRL.STARTEIx`, every write of `DATAx`;
//! * with it, every `startx` event — a rising edge on the input, a falling
//!   one with `INVEIx` — which first moves `DATABUFx` into `DATAx`. An event
//!   that finds nothing written to `DATABUFx` since the last move sets
//!   `INTFLAG.UNDERRUNx` and converts nothing.
//!
//! Either way the value enters the DAC's internal buffer at once: `EMPTYx`
//! rises in `INTFLAG`, the DMA request `dma-emptyx` rises, and with
//! `EMPTYEOx` the event `ev-emptyx` pulses (§47.6.4, §47.6.6); a write of
//! `DATAx` or `DATABUFx`, or of one to the flag, takes `EMPTYx` and the
//! request down again. The conversion takes `TCONV = 24` cycles of
//! `GCLK_DAC` — the object's `clock`, generic clock channel 42 — and the DAC
//! is a two-stage pipeline that can start the next one 12 cycles after the
//! last; a conversion asked for sooner waits for its slot, and a newer value
//! asked for while one waits replaces it. At the end, `STATUS.EOCx` rises
//! (a write of `DATAx` clears it) and the output takes the new level:
//!
//! ```text
//! VOUTx = code × VREF / 4095
//! ```
//!
//! where `code` is `DATAx[11:0]`, or `DATAx[15:4]` with `DACCTRLx.LEFTADJ`,
//! and `VREF` is `CTRLB.REFSEL`'s: `vrefa-mv` for the unbuffered and the
//! buffered external reference, `vddana-mv`, or `intref-mv` (the SUPC's
//! 1.0 V reset selection; the SUPC is not followed).
//!
//! In **differential** mode (`CTRLB.DIFF`) both DACs convert `DATA0` as a
//! 12-bit two's-complement value on DAC0's timing, `DACCTRL0` configuring
//! both: `VOUT0 = VREF/2 + D × VREF / 4094` and `VOUT1 = VREF/2 − D × VREF /
//! 4094`, so that `VOUT0 − VOUT1 = D × VREF / 2047` (§47.6.9.4).
//!
//! # Dithering and interpolation (§47.6.9.5–§47.6.9.7)
//!
//! Each start runs the data path of Figure 47-11: `DATABUF` → `DITHER` →
//! `SINC` → the DAC. With `DACCTRLx.DITHER`, `DATAx` is a 16-bit value and
//! the dither stage turns it into sixteen 12-bit sub-codes, the first
//! `DATAx[3:0]` of them `DATAx[15:4] + 1` and the rest `DATAx[15:4]`, so
//! their mean is the 16-bit value; it takes a new `DATAx` — moving
//! `DATABUFx`, raising `EMPTYx` — only every sixteenth sub-code. With
//! `DACCTRLx.OSR` *n* non-zero, the SINC stage is a third-order
//! interpolator by `R = 2^n`: it takes a new input every `R` starts and
//! gives an output at every one, computed as a cascaded-integrator-comb
//! interpolator of order three (three combs at the input rate, zero
//! stuffing, three integrators at the output rate) divided by its DC gain
//! `R²`, truncated. That is a third-order SINC filter's exact
//! response — the DS's figures plot its mask — but the DS gives neither the
//! filter's arithmetic width nor its rounding, so the last bit of an output
//! is the model's choice. With both, the dither stage steps once per input
//! the SINC stage takes. Outputs are clamped to 12 bits.
//!
//! With `DACCTRLx.FEXT` and a non-zero `OSR` the filter is **standalone**:
//! its output goes to `RESULTx` instead of the DAC (whose output stays at
//! zero), raising `RESRDYx` in `INTFLAG`, the DMA request `dma-resrdyx`
//! (cleared by writing one to the flag) and, with `RESRDYEOx`, the event
//! `ev-resrdyx`; a result that lands while `RESRDYx` is still set sets
//! `OVERRUNx`.
//!
//! # What the outputs reach
//!
//! The levels are in millivolts, as `samd51.adc`'s inputs are. A host reads
//! them with [`Dac::millivolts`] — `None` while a DAC is not enabled, its
//! pin tri-stated — through the handle the block publishes as [`DAC_PORT`]. DAC0's output is also an internal input of the AC and the
//! ADCs (§47.6.9.1): given `adc0`, `adc1` and `ac` links, every change of
//! it is handed to those blocks (`Rail::Dac0` on an ADC, the `DAC0` negative
//! input on the AC), and a disabled DAC0 reads zero there.
//!
//! # Interrupts, DMA and events
//!
//! The five NVIC lines are the DFP's: `other` (123) for `UNDERRUNx` and
//! `OVERRUNx`, `empty0`/`empty1` (124, 125) and `resrdy0`/`resrdy1` (126,
//! 127). The DMA triggers are `DAC_DMAC_ID_EMPTY0/1` (72, 73) and
//! `_RESRDY0/1` (74, 75); in differential mode only `EMPTY0` is requested.
//! EVSYS users 61 and 62 (`DAC_START_0/1`) reach the `start0`/`start1`
//! inputs; the generators are 110–113 (`DAC_EMPTY_0/1`, `DAC_RESRDY_0/1`).
//!
//! # Not modelled
//!
//! The start-up time, the conversion refresh (`REFRESH` re-converts the same
//! value, which changes no level here), the output buffer current
//! (`CCTRL`), standby and debug behaviour (`RUNSTDBY`, `DBGCTRL`): storage.
//!
//! # Write protection
//!
//! Given `pac` and `perid` (105, `ID_DAC`), every register but `INTFLAG` and
//! the `DATABUFx` pair is guarded by the PAC (§47.5.8).
//!
//! Sources: the DS chapter above; offsets, reset values, the interrupt
//! numbers, the generic clock channel, the DMA triggers and the event
//! generator and user numbers from the SAMD51 DFP's `component/dac.h`,
//! `instance/dac.h`, `samd51j20a.h` and `atdf/ATSAMD51J20A.atdf`
//! (Apache-2.0, © Microchip Technology Inc.). No emulator source of any
//! licence was consulted.

use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, Export, ExportId, PropertySpec, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::ac::{AC_PORT, Ac};
use crate::dev::samd51::adc::{ADC_PORT, Adc, Rail};
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, Shared, merge, read_regs, write_regs};
use crate::machine::realize::BindCtx;
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.dac";
const STATE_VERSION: u32 = 1;

// CTRLA.
const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
// CTRLB.
const DIFF: u32 = 1 << 0;
const CTRLB_RESET: u32 = 0x02;
// EVCTRL.
const STARTEI: [u32; 2] = [1 << 0, 1 << 1];
const EMPTYEO: [u32; 2] = [1 << 2, 1 << 3];
const INVEI: [u32; 2] = [1 << 4, 1 << 5];
const RESRDYEO: [u32; 2] = [1 << 6, 1 << 7];
// INTFLAG.
const UNDERRUN: [u32; 2] = [1 << 0, 1 << 1];
const EMPTY: [u32; 2] = [1 << 2, 1 << 3];
const RESRDY: [u32; 2] = [1 << 4, 1 << 5];
const OVERRUN: [u32; 2] = [1 << 6, 1 << 7];
// DACCTRLx.
const LEFTADJ: u32 = 1 << 0;
const DAC_ENABLE: u32 = 1 << 1;
const FEXT: u32 = 1 << 5;
const DITHER: u32 = 1 << 7;
const DACCTRL_MASK: u32 = 0xefef;

/// `GCLK_DAC` cycles from a conversion's start to a stable output.
pub const TCONV: u64 = 24;
/// `GCLK_DAC` cycles from one start to the next the pipeline accepts.
pub const PIPELINE: u64 = 12;

// Output lines, in `outputs()` order.
const OUT_DMA_EMPTY: [u32; 2] = [0, 1];
const OUT_DMA_RESRDY: [u32; 2] = [2, 3];
const OUT_EV_EMPTY: [u32; 2] = [4, 5];
const OUT_EV_RESRDY: [u32; 2] = [6, 7];

const R_CTRLA: u32 = 0;
const R_CTRLB: u32 = 1;
const R_EVCTRL: u32 = 2;
const R_INTENCLR: u32 = 3;
const R_INTENSET: u32 = 4;
const R_INTFLAG: u32 = 5;
const R_STATUS: u32 = 6;
const R_SYNCBUSY: u32 = 7;
const R_DACCTRL: u32 = 8; // + n
const R_DATA: u32 = 10; // + n
const R_DATABUF: u32 = 12; // + n
const R_DBGCTRL: u32 = 14;
const R_RESULT: u32 = 15; // + n

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00 => (R_CTRLA, 0x00, 1),
        0x01 => (R_CTRLB, 0x01, 1),
        0x02 => (R_EVCTRL, 0x02, 1),
        0x04 => (R_INTENCLR, 0x04, 1),
        0x05 => (R_INTENSET, 0x05, 1),
        0x06 => (R_INTFLAG, 0x06, 1),
        0x07 => (R_STATUS, 0x07, 1),
        0x08..=0x0b => (R_SYNCBUSY, 0x08, 4),
        0x0c..=0x0f => (R_DACCTRL + (at - 0x0c) / 2, at & !1, 2),
        0x10..=0x13 => (R_DATA + (at - 0x10) / 2, at & !1, 2),
        0x14..=0x17 => (R_DATABUF + (at - 0x14) / 2, at & !1, 2),
        0x18 => (R_DBGCTRL, 0x18, 1),
        0x1c..=0x1f => (R_RESULT + (at - 0x1c) / 2, at & !1, 2),
        _ => return None,
    })
}

/// The third-order SINC interpolator of one channel: a cascaded integrator
/// comb, three combs at the input rate and three integrators at the output
/// rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Sinc {
    /// The combs' delay elements.
    comb: [i64; 3],
    /// The integrators.
    integ: [i64; 3],
}

impl Sinc {
    /// One output sample at rate `r`: `input` is the comb output's new
    /// sample on the first output of each input period, `None` (a stuffed
    /// zero) on the others.
    fn step(&mut self, input: Option<i64>, r: i64) -> i64 {
        let mut x = 0;
        if let Some(mut v) = input {
            for d in &mut self.comb {
                let out = v - *d;
                *d = v;
                v = out;
            }
            x = v;
        }
        for i in &mut self.integ {
            *i += x;
            x = *i;
        }
        // The DC gain of an order-3 interpolator by R is R².
        x.div_euclid(r * r)
    }
}

/// One DAC's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Chan {
    dacctrl: u32,
    data: u32,
    databuf: u32,
    /// `DATABUFx` written since its last move into `DATAx`.
    buf_full: bool,
    result: u32,
    eoc: bool,
    /// The level of the `startx` event input.
    start_in: bool,
    /// The dither stage's position, 0…15.
    dither: u32,
    /// The SINC stage's position within its input period, 0…R−1.
    osr: u32,
    sinc: Sinc,
    /// The tick the pipeline accepts the next start at.
    slot: u64,
    /// A code waiting for its slot.
    waiting: Option<u32>,
    /// The conversions under way — the pipeline holds two — each the tick
    /// it ends and its code.
    converting: [Option<(u64, u32)>; 2],
    /// The code the output stands at; `None` before the first conversion.
    code: Option<u32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    evctrl: u32,
    ints: Ints,
    dbgctrl: u32,
    ch: [Chan; 2],
    tick: u64,
}

impl State {
    fn fresh(tick: u64, dbgctrl: u32, start_in: [bool; 2]) -> State {
        let mut ch = [Chan::default(); 2];
        for (c, level) in ch.iter_mut().zip(start_in) {
            c.start_in = level;
        }
        State {
            ctrla: 0,
            ctrlb: CTRLB_RESET,
            evctrl: 0,
            ints: Ints::default(),
            dbgctrl,
            ch,
            tick,
        }
    }

    fn diff(&self) -> bool {
        self.ctrlb & DIFF != 0
    }

    /// The control register that configures DAC `n`: in differential mode
    /// `DACCTRL0` serves both.
    fn ctl(&self, n: usize) -> u32 {
        if self.diff() { self.ch[0].dacctrl } else { self.ch[n].dacctrl }
    }

    /// Whether DAC `n` is enabled and ready.
    fn ready(&self, n: usize) -> bool {
        self.ctrla & ENABLE != 0 && self.ctl(n) & DAC_ENABLE != 0
    }

    fn status(&self) -> u32 {
        let mut v = 0;
        for n in 0..2 {
            if self.ready(n) {
                v |= 1 << n;
            }
            if self.ch[n].eoc {
                v |= 4 << n;
            }
        }
        v
    }

    /// The 12-bit code `DATAx` holds, without dithering.
    fn code12(&self, n: usize, data: u32) -> u32 {
        if self.ctl(n) & LEFTADJ != 0 {
            data >> 4 & 0xfff
        } else {
            data & 0xfff
        }
    }

    /// One start of DAC `n`'s data path. `event` is a start event (which
    /// moves `DATABUFx`); otherwise `DATAx` was just written. Returns the
    /// event pulses to make.
    fn start(&mut self, n: usize, event: bool) -> u32 {
        let mut pulses = 0;
        let ctl = self.ctl(n);
        let r = 1i64 << (ctl >> 13 & 7).min(5);
        let dither = ctl & DITHER != 0;
        let c = self.ch[n];
        let needs_input = c.osr == 0;
        let mut input = None;
        if needs_input {
            if c.dither == 0 {
                if event {
                    if !c.buf_full {
                        self.ints.flag |= UNDERRUN[n];
                        return 0;
                    }
                    self.ch[n].data = c.databuf;
                    self.ch[n].buf_full = false;
                }
                // The value is in the internal buffer: EMPTY.
                self.ints.flag |= EMPTY[n];
                if self.evctrl & EMPTYEO[n] != 0 {
                    pulses |= 1 << OUT_EV_EMPTY[n];
                }
            }
            let data = self.ch[n].data;
            let x = if dither {
                let base = data >> 4 & 0xfff;
                (base + u32::from(self.ch[n].dither < (data & 0xf))).min(0xfff)
            } else if self.diff() {
                // DATA0 as a 12-bit two's-complement value, offset to be
                // unsigned through the filter.
                (self.code12(0, data) ^ 0x800) & 0xfff
            } else {
                self.code12(n, data)
            };
            self.ch[n].dither = if dither { (self.ch[n].dither + 1) % 16 } else { 0 };
            input = Some(i64::from(x));
        }
        let y = if r == 1 {
            input.unwrap_or(0)
        } else {
            self.ch[n].sinc.step(input, r)
        };
        self.ch[n].osr = if r == 1 { 0 } else { (self.ch[n].osr + 1) % r as u32 };
        let y = y.clamp(0, 0xfff) as u32;
        if ctl & FEXT != 0 && r > 1 {
            if self.ints.flag & RESRDY[n] != 0 {
                self.ints.flag |= OVERRUN[n];
            }
            self.ch[n].result = y;
            self.ints.flag |= RESRDY[n];
            if self.evctrl & RESRDYEO[n] != 0 {
                pulses |= 1 << OUT_EV_RESRDY[n];
            }
            return pulses;
        }
        // To the DAC, at its next slot.
        let tick = self.tick;
        let c = &mut self.ch[n];
        if c.slot <= tick
            && let Some(free) = c.converting.iter_mut().find(|v| v.is_none())
        {
            *free = Some((tick + TCONV, y));
            c.slot = tick + PIPELINE;
            c.waiting = None;
        } else {
            c.waiting = Some(y);
        }
        pulses
    }

    /// The tick of the next thing to happen: a conversion ending, or a
    /// waiting one reaching its slot.
    fn next(&self) -> Option<u64> {
        let mut at: Option<u64> = None;
        for c in &self.ch {
            for t in [
                c.converting[0].map(|(end, _)| end),
                c.converting[1].map(|(end, _)| end),
                c.waiting.map(|_| c.slot),
            ]
            .into_iter()
            .flatten()
            {
                at = Some(at.map_or(t, |a| a.min(t)));
            }
        }
        at
    }

    /// Run everything due at or before `to`; returns whether DAC0's output
    /// moved.
    fn run_to(&mut self, to: u64) -> bool {
        let mut moved = false;
        while let Some(at) = self.next().filter(|at| *at <= to) {
            self.tick = self.tick.max(at);
            for n in 0..2 {
                let tick = self.tick;
                let diff = self.ctrlb & DIFF != 0;
                // The earlier conversion first.
                let mut order = [0usize, 1];
                let ends = self.ch[n].converting.map(|v| v.map_or(u64::MAX, |(end, _)| end));
                if ends[1] < ends[0] {
                    order = [1, 0];
                }
                for k in order {
                    let c = &mut self.ch[n];
                    if let Some((end, code)) = c.converting[k]
                        && end <= tick
                    {
                        c.converting[k] = None;
                        c.eoc = true;
                        if c.code != Some(code) {
                            c.code = Some(code);
                            moved |= n == 0 || diff;
                        }
                        if diff && n == 0 {
                            self.ch[1].eoc = true;
                            self.ch[1].code = Some(code);
                        }
                    }
                }
                let c = &mut self.ch[n];
                if let Some(code) = c.waiting
                    && c.slot <= tick
                    && let Some(free) = c.converting.iter_mut().find(|v| v.is_none())
                {
                    *free = Some((tick + TCONV, code));
                    c.waiting = None;
                    c.slot = tick + PIPELINE;
                }
            }
        }
        self.tick = self.tick.max(to);
        moved
    }
}

/// The levels behind the reference selection, in millivolts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Refs {
    vddana: u32,
    vrefa: u32,
    intref: u32,
}

/// The links to the blocks DAC0's output is an internal input of.
#[derive(Debug, Default)]
struct Links {
    adc: Vec<Weak<Shared<Adc>>>,
    ac: Option<Weak<Shared<Ac>>>,
}

/// What a `samd51.dac` publishes for a host that reads its outputs: an
/// opaque handle to the block, downcast to `Shared<Dac>`, whose
/// [`Dac::millivolts`] it asks.
pub const DAC_PORT: ExportId = ExportId(0x5604);

/// A SAM D5x DAC controller.
#[derive(Debug)]
pub struct Dac {
    refs: Mutex<Refs>,
    state: Mutex<State>,
    /// The `adc0`, `adc1` and `ac` properties: configuration.
    paths: Vec<(&'static str, String)>,
    links: Mutex<Links>,
    /// The DMA request levels last driven: derived, re-driven by `announce`.
    driven: Mutex<[bool; 4]>,
    /// The internal DAC0 level last handed to the links.
    told: Mutex<Option<u32>>,
    /// The shared half, for [`DAC_PORT`].
    me: Mutex<Weak<Shared<Dac>>>,
}

impl Dac {
    /// The level DAC `n`'s output stands at, in millivolts; `None` while it
    /// is not enabled (its pin is tri-stated) or has converted nothing.
    #[must_use]
    pub fn millivolts(&self, n: usize) -> Option<u32> {
        let refs = *self.refs.lock();
        let s = self.state.lock();
        if n > 1 || !s.ready(n) {
            return None;
        }
        let code = s.ch[n].code?;
        Some(Self::level(&s, &refs, n, code))
    }

    /// Set a reference level, in millivolts: `vddana`, `vrefa` or
    /// `intref`. An unknown name is ignored.
    pub fn set_reference(&self, which: &str, mv: u32) {
        let mut refs = self.refs.lock();
        match which {
            "vddana" => refs.vddana = mv,
            "vrefa" => refs.vrefa = mv,
            "intref" => refs.intref = mv,
            _ => {}
        }
    }

    fn level(s: &State, refs: &Refs, n: usize, code: u32) -> u32 {
        let vref = u64::from(match s.ctrlb >> 1 & 3 {
            0 | 2 => refs.vrefa,
            1 => refs.vddana,
            _ => refs.intref,
        });
        if s.diff() {
            // The code went through the path offset by half scale.
            let d = i64::from(code) - 0x800;
            let half = vref as i64 * 1000 / 2;
            let swing = d * vref as i64 * 1000 / 4094;
            let mv = if n == 0 { half + swing } else { half - swing };
            (mv.max(0) / 1000) as u32
        } else {
            (u64::from(code) * vref / 4095) as u32
        }
    }

    /// DAC0's level as the AC and the ADCs see it: zero while disabled.
    fn internal(&self) -> u32 {
        self.millivolts(0).unwrap_or(0)
    }

    /// Hand DAC0's level to the linked blocks if it moved. Called with no
    /// lock held.
    fn tell(&self) {
        let mv = self.internal();
        {
            let mut told = self.told.lock();
            if *told == Some(mv) {
                return;
            }
            *told = Some(mv);
        }
        let (adcs, ac) = {
            let l = self.links.lock();
            (l.adc.clone(), l.ac.clone())
        };
        for adc in adcs.iter().filter_map(Weak::upgrade) {
            adc.p.set_level(Rail::Dac0, mv);
        }
        if let Some(ac) = ac.and_then(|w| w.upgrade()) {
            ac.p.set_dac(mv);
        }
    }

    fn drive(&self, ctx: &mut Ctx<'_>, pulses: u32, force: bool) {
        let levels = {
            let s = self.state.lock();
            let f = s.ints.flag;
            [
                f & EMPTY[0] != 0,
                f & EMPTY[1] != 0 && !s.diff(),
                f & RESRDY[0] != 0,
                f & RESRDY[1] != 0,
            ]
        };
        {
            let mut driven = self.driven.lock();
            let lines = [OUT_DMA_EMPTY[0], OUT_DMA_EMPTY[1], OUT_DMA_RESRDY[0], OUT_DMA_RESRDY[1]];
            for (i, line) in lines.into_iter().enumerate() {
                if force || driven[i] != levels[i] {
                    ctx.drive(line, Level::from_bool(levels[i]));
                }
            }
            *driven = levels;
        }
        for line in 4..8 {
            if pulses >> line & 1 != 0 {
                ctx.pulse(line);
            }
        }
    }
}

impl Peripheral for Dac {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        *self.me.lock() = Arc::downgrade(shared);
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        if which != DAC_PORT {
            return None;
        }
        let me = self.me.lock().upgrade()?;
        Some(Export::Opaque(me))
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG and the DATABUFx pair (§47.5.8).
        periph::exempt_ranges(offset, &[(0x06, 0x07), (0x14, 0x18)])
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["other", "empty0", "empty1", "resrdy0", "resrdy1"]
    }

    fn irq(&self) -> u32 {
        let p = self.state.lock().ints.pending();
        u32::from(p & (UNDERRUN[0] | UNDERRUN[1] | OVERRUN[0] | OVERRUN[1]) != 0)
            | u32::from(p & EMPTY[0] != 0) << 1
            | u32::from(p & EMPTY[1] != 0) << 2
            | u32::from(p & RESRDY[0] != 0) << 3
            | u32::from(p & RESRDY[1] != 0) << 4
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            R_CTRLA => s.ctrla,
            R_CTRLB => s.ctrlb,
            R_EVCTRL => s.evctrl,
            R_INTENCLR | R_INTENSET => s.ints.en,
            R_INTFLAG => s.ints.flag,
            R_STATUS => s.status(),
            R_DBGCTRL => s.dbgctrl,
            id if (R_DACCTRL..R_DACCTRL + 2).contains(&id) => s.ch[(id - R_DACCTRL) as usize].dacctrl,
            id if (R_DATA..R_DATA + 2).contains(&id) => s.ch[(id - R_DATA) as usize].data,
            id if (R_DATABUF..R_DATABUF + 2).contains(&id) => s.ch[(id - R_DATABUF) as usize].databuf,
            id if (R_RESULT..R_RESULT + 2).contains(&id) => s.ch[(id - R_RESULT) as usize].result,
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut pulses = 0;
        {
            let mut s = self.state.lock();
            write_regs(offset, value, mask, layout, |id, v, m| {
                let enabled = s.ctrla & ENABLE != 0;
                match id {
                    R_CTRLA => {
                        if v & SWRST != 0 {
                            let start_in = [s.ch[0].start_in, s.ch[1].start_in];
                            *s = State::fresh(s.tick, s.dbgctrl, start_in);
                            return;
                        }
                        s.ctrla = merge(s.ctrla, v, m) & ENABLE;
                    }
                    R_CTRLB if !enabled => s.ctrlb = merge(s.ctrlb, v, m) & 7,
                    R_EVCTRL if !enabled => s.evctrl = merge(s.evctrl, v, m) & 0xff,
                    R_INTENCLR => s.ints.clear_enable(v),
                    R_INTENSET => s.ints.set_enable(v, 0xff),
                    R_INTFLAG => s.ints.ack(v),
                    R_DBGCTRL => s.dbgctrl = v & 1,
                    id if (R_DACCTRL..R_DACCTRL + 2).contains(&id) && !enabled => {
                        let n = (id - R_DACCTRL) as usize;
                        s.ch[n].dacctrl = merge(s.ch[n].dacctrl, v, m) & DACCTRL_MASK;
                        s.ch[n].dither = 0;
                        s.ch[n].osr = 0;
                        s.ch[n].sinc = Sinc::default();
                    }
                    id if (R_DATA..R_DATA + 2).contains(&id) => {
                        let n = (id - R_DATA) as usize;
                        s.ch[n].data = merge(s.ch[n].data, v, m) & 0xffff;
                        s.ch[n].eoc = false;
                        s.ints.flag &= !EMPTY[n];
                        let ch = if s.diff() { 0 } else { n };
                        if s.ready(ch) && s.evctrl & STARTEI[ch] == 0 && (!s.diff() || n == 0) {
                            pulses |= s.start(ch, false);
                        }
                    }
                    id if (R_DATABUF..R_DATABUF + 2).contains(&id) => {
                        let n = (id - R_DATABUF) as usize;
                        s.ch[n].databuf = merge(s.ch[n].databuf, v, m) & 0xffff;
                        s.ch[n].buf_full = true;
                        s.ints.flag &= !EMPTY[n];
                    }
                    _ => {}
                }
            });
            let tick = s.tick;
            s.run_to(tick);
        }
        self.drive(ctx, pulses, false);
        self.tell();
    }

    fn outputs(&self) -> &[&'static str] {
        &[
            "dma-empty0",
            "dma-empty1",
            "dma-resrdy0",
            "dma-resrdy1",
            "ev-empty0",
            "ev-empty1",
            "ev-resrdy0",
            "ev-resrdy1",
        ]
    }

    fn input(&self, port: &str) -> Option<u32> {
        match port {
            "start0" => Some(0),
            "start1" => Some(1),
            _ => None,
        }
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let n = line as usize;
        let pulses = {
            let mut s = self.state.lock();
            let high = level.is_high();
            let old = core::mem::replace(&mut s.ch[n].start_in, high);
            let edge = if s.evctrl & INVEI[n] != 0 { old && !high } else { !old && high };
            // In differential mode DAC0's event drives the pair.
            let ch = if s.diff() { 0 } else { n };
            if edge && s.evctrl & STARTEI[n] != 0 && s.ready(ch) && (!s.diff() || n == 0) {
                s.start(ch, true)
            } else {
                0
            }
        };
        self.drive(ctx, pulses, false);
        self.tell();
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        self.drive(ctx, 0, true);
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        s.next().map(|at| at.max(s.tick + 1))
    }

    fn advance(&self, _ctx: &mut Ctx<'_>, to: u64) {
        let moved = {
            let mut s = self.state.lock();
            if to <= s.tick {
                return;
            }
            s.run_to(to)
        };
        if moved {
            self.tell();
        }
    }

    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let mut links = Links::default();
        for (name, path) in &self.paths {
            if *name == "ac" {
                let ac = ctx.export_as::<Shared<Ac>>(path, AC_PORT)?;
                links.ac = Some(Arc::downgrade(&ac));
            } else {
                let adc = ctx.export_as::<Shared<Adc>>(path, ADC_PORT)?;
                links.adc.push(Arc::downgrade(&adc));
            }
        }
        *self.links.lock() = links;
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.state.lock();
            let start_in = [s.ch[0].start_in, s.ch[1].start_in];
            *s = State::fresh(s.tick, 0, start_in);
        }
        *self.told.lock() = None;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let refs = *self.refs.lock();
        let s = *self.state.lock();
        for v in [refs.vddana, refs.vrefa, refs.intref, s.ctrla, s.ctrlb, s.evctrl, s.dbgctrl] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        for c in &s.ch {
            for v in [c.dacctrl, c.data, c.databuf, c.result, c.dither, c.osr] {
                w.write_u32(v)?;
            }
            for b in [c.buf_full, c.eoc, c.start_in] {
                w.write_bool(b)?;
            }
            for v in c.sinc.comb.iter().chain(&c.sinc.integ) {
                w.write_u64(*v as u64)?;
            }
            w.write_u64(c.slot)?;
            w.write_u64(c.waiting.map_or(u64::MAX, u64::from))?;
            for v in c.converting {
                match v {
                    Some((end, code)) => {
                        w.write_bool(true)?;
                        w.write_u64(end)?;
                        w.write_u32(code)?;
                    }
                    None => w.write_bool(false)?,
                }
            }
            w.write_u64(c.code.map_or(u64::MAX, u64::from))?;
        }
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let refs = Refs {
            vddana: r.read_u32()?,
            vrefa: r.read_u32()?,
            intref: r.read_u32()?,
        };
        let mut s = State::fresh(0, 0, [false; 2]);
        s.ctrla = r.read_u32()? & ENABLE;
        s.ctrlb = r.read_u32()? & 7;
        s.evctrl = r.read_u32()? & 0xff;
        s.dbgctrl = r.read_u32()? & 1;
        s.ints = Ints::load(r, 0xff)?;
        let opt = |v: u64| u32::try_from(v).ok();
        for c in &mut s.ch {
            c.dacctrl = r.read_u32()? & DACCTRL_MASK;
            c.data = r.read_u32()? & 0xffff;
            c.databuf = r.read_u32()? & 0xffff;
            c.result = r.read_u32()? & 0xfff;
            c.dither = r.read_u32()? % 16;
            c.osr = r.read_u32()? % 32;
            c.buf_full = r.read_bool()?;
            c.eoc = r.read_bool()?;
            c.start_in = r.read_bool()?;
            for v in c.sinc.comb.iter_mut() {
                *v = r.read_u64()? as i64;
            }
            for v in c.sinc.integ.iter_mut() {
                *v = r.read_u64()? as i64;
            }
            c.slot = r.read_u64()?;
            c.waiting = opt(r.read_u64()?);
            for v in &mut c.converting {
                *v = if r.read_bool()? {
                    let end = r.read_u64()?;
                    Some((end, r.read_u32()? & 0xfff))
                } else {
                    None
                };
            }
            c.code = opt(r.read_u64()?);
        }
        s.tick = r.read_u64()?;
        *self.refs.lock() = refs;
        *self.state.lock() = s;
        // The linked blocks' snapshots carry the level already.
        let mv = self.internal();
        *self.told.lock() = Some(mv);
        Ok(())
    }
}

const MV_PROPS: [(&str, &str, u32); 3] = [
    ("vddana-mv", "VDDANA, the reference REFSEL 1 selects (default 3300)", 3300),
    ("vrefa-mv", "the VREFA pin, for REFSEL 0 and 2 (default VDDANA)", 0),
    ("intref-mv", "the internal reference REFSEL 3 selects (default 1000, SUPC's reset selection)", 1000),
];

/// The links DAC0's output is handed to.
const LINKS: [&str; 3] = ["adc0", "adc1", "ac"];

/// The `samd51.dac` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x DAC: two 12-bit DACs or one differential, dithering, SINC interpolation, events and DMA",
    properties: &[
        PropertySpec {
            name: "vddana-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[0].1,
        },
        PropertySpec {
            name: "vrefa-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[1].1,
        },
        PropertySpec {
            name: "intref-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: MV_PROPS[2].1,
        },
        PropertySpec {
            name: "adc0",
            kind: ValueKind::Link,
            required: false,
            summary: "a samd51.adc whose DAC0 input follows DAC0's output",
        },
        PropertySpec {
            name: "adc1",
            kind: ValueKind::Link,
            required: false,
            summary: "a second samd51.adc whose DAC0 input follows DAC0's output",
        },
        PropertySpec {
            name: "ac",
            kind: ValueKind::Link,
            required: false,
            summary: "a samd51.ac whose DAC0 negative input follows DAC0's output",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

/// The largest level a property may give, as `samd51.adc` has it.
const MAX_MV: u64 = 10_000;

fn build(props: &Props) -> Result<Block<Dac>> {
    periph::build(props, |r, _| {
        let mut mv = |name: &str, default: u32| -> Result<u32> {
            match r.optional::<u64>(name)? {
                Some(v) if v > MAX_MV => Err(Error::Property(format!(
                    "`{name}` is {v} mV; a SAM D5x analog level stays under {MAX_MV}"
                ))),
                Some(v) => Ok(v as u32),
                None => Ok(default),
            }
        };
        let vddana = mv("vddana-mv", 3300)?;
        let refs = Refs {
            vddana,
            vrefa: mv("vrefa-mv", vddana)?,
            intref: mv("intref-mv", 1000)?,
        };
        let mut paths = Vec::new();
        for name in LINKS {
            if let Some(l) = r.optional_link(name)? {
                paths.push((name, l.as_str().to_string()));
            }
        }
        Ok(Dac {
            refs: Mutex::with_rank(LockRank::DEVICE, refs),
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, 0, [false; 2])),
            paths,
            links: Mutex::with_rank(LockRank::WIRE, Links::default()),
            driven: Mutex::with_rank(LockRank::DEVICE, [false; 4]),
            told: Mutex::with_rank(LockRank::DEVICE, None),
            me: Mutex::with_rank(LockRank::WIRE, Weak::new()),
        })
    })
}

glue!(build, {
    let mut s = periph::schema(CLASS_NAME, &["other", "empty0", "empty1", "resrdy0", "resrdy1"]);
    for (name, _, _) in MV_PROPS {
        s = s.prop(PropSchema::new(name, ValueKind::Uint));
    }
    for name in LINKS {
        s = s.prop(PropSchema::new(name, ValueKind::Link));
    }
    s.port("dma-empty0", PortDir::Out)
        .port("dma-empty1", PortDir::Out)
        .port("dma-resrdy0", PortDir::Out)
        .port("dma-resrdy1", PortDir::Out)
        .port("ev-empty0", PortDir::Out)
        .port("ev-empty1", PortDir::Out)
        .port("ev-resrdy0", PortDir::Out)
        .port("ev-resrdy1", PortDir::Out)
        .port("start0", PortDir::In)
        .port("start1", PortDir::In)
});

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn dac() -> Block<Dac> {
        build(&Props::new()).unwrap()
    }

    fn event(d: &Block<Dac>, n: u32) {
        d.shared().run(|p, ctx| p.set_input(ctx, n, Level::High));
        d.shared().run(|p, ctx| p.set_input(ctx, n, Level::Low));
    }

    #[test]
    fn a_data_write_converts_after_tconv() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE);
        d.poke_n(0x00, 1, ENABLE);
        assert_eq!(d.peek_n(0x07, 1), 1, "READY0 with the enable");
        assert_eq!(d.peripheral().millivolts(0), None, "nothing converted yet");
        d.poke_n(0x10, 2, 2048);
        assert_eq!(d.peek_n(0x06, 1) & EMPTY[0], EMPTY[0], "in the internal buffer");
        periph::run_for(&d, TCONV - 1);
        assert_eq!(d.peek_n(0x07, 1) & 4, 0);
        periph::run_for(&d, 1);
        assert_eq!(d.peek_n(0x07, 1) & 4, 4, "EOC0");
        // 2048 × 3300 / 4095.
        assert_eq!(d.peripheral().millivolts(0), Some(1650));
        assert_eq!(d.peripheral().millivolts(1), None, "DAC1 not enabled");
    }

    #[test]
    fn the_pipeline_takes_a_start_every_12_cycles_and_the_newest_waits() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE);
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x10, 2, 100);
        d.poke_n(0x10, 2, 200);
        d.poke_n(0x10, 2, 4095);
        periph::run_for(&d, TCONV);
        assert_eq!(d.peripheral().millivolts(0), Some(100 * 3300 / 4095));
        periph::run_for(&d, PIPELINE);
        assert_eq!(d.peripheral().millivolts(0), Some(3300), "the newest replaced 200");
    }

    #[test]
    fn a_start_event_moves_databuf_and_an_empty_one_underruns() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE | LEFTADJ);
        d.poke_n(0x02, 1, STARTEI[0]);
        d.poke_n(0x00, 1, ENABLE);
        event(&d, 0);
        assert_eq!(d.peek_n(0x06, 1), UNDERRUN[0]);
        d.poke_n(0x14, 2, 0xfff0);
        event(&d, 0);
        assert_eq!(d.peek_n(0x10, 2), 0xfff0, "DATABUF moved");
        periph::run_for(&d, TCONV);
        assert_eq!(d.peripheral().millivolts(0), Some(3300));
    }

    #[test]
    fn differential_mode_balances_around_half_vref() {
        let d = dac();
        d.poke_n(0x01, 1, 0x02 | DIFF);
        d.poke_n(0x0c, 2, DAC_ENABLE);
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x10, 2, 2047);
        periph::run_for(&d, TCONV);
        let (v0, v1) = (
            d.peripheral().millivolts(0).unwrap(),
            d.peripheral().millivolts(1).unwrap(),
        );
        assert_eq!(v0, 3300);
        assert_eq!(v1, 0);
        d.poke_n(0x10, 2, 0xfff & (-1000i32) as u32);
        periph::run_for(&d, TCONV);
        let (v0, v1) = (
            d.peripheral().millivolts(0).unwrap(),
            d.peripheral().millivolts(1).unwrap(),
        );
        // VREF/2 ∓ 1000 × VREF / 4094, truncated.
        assert_eq!((v0, v1), (843, 2456));
    }

    #[test]
    fn dithering_averages_sixteen_sub_codes() {
        let d = dac();
        d.poke_n(0x01, 1, 0x02);
        d.poke_n(0x0c, 2, DAC_ENABLE | DITHER);
        d.poke_n(0x02, 1, STARTEI[0]);
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x14, 2, 0x1204);
        let mut codes = Vec::new();
        for _ in 0..16 {
            event(&d, 0);
            periph::run_for(&d, TCONV);
            codes.push(d.peripheral().state.lock().ch[0].code.unwrap());
        }
        assert_eq!(codes.iter().filter(|c| **c == 0x121).count(), 4);
        assert_eq!(codes.iter().filter(|c| **c == 0x120).count(), 12);
        assert_eq!(d.peek_n(0x06, 1) & UNDERRUN[0], 0, "one DATABUF per 16 events");
        event(&d, 0);
        assert_eq!(d.peek_n(0x06, 1) & UNDERRUN[0], UNDERRUN[0]);
    }

    #[test]
    fn a_standalone_filter_settles_on_its_input() {
        let d = dac();
        d.poke_n(0x0c, 2, DAC_ENABLE | FEXT | 2 << 13);
        d.poke_n(0x02, 1, STARTEI[0]);
        d.poke_n(0x05, 1, RESRDY[0]);
        d.poke_n(0x00, 1, ENABLE);
        let mut last = 0;
        for i in 0..64 {
            if i % 4 == 0 {
                d.poke_n(0x14, 2, 1000);
            }
            event(&d, 0);
            last = d.peek_n(0x1c, 2);
            d.poke_n(0x06, 1, RESRDY[0]);
        }
        assert_eq!(last, 1000, "a step settles to the input");
        assert_eq!(d.peripheral().millivolts(0), None, "nothing reaches the DAC");
        d.poke_n(0x14, 2, 1000);
        event(&d, 0);
        event(&d, 0);
        assert_eq!(d.peek_n(0x06, 1) & OVERRUN[0], OVERRUN[0]);
    }

    #[test]
    fn enable_protection_and_reads_without_side_effects() {
        let d = dac();
        d.poke_n(0x00, 1, ENABLE);
        d.poke_n(0x01, 1, 0x07);
        assert_eq!(d.peek_n(0x01, 1), CTRLB_RESET);
        for off in (0..0x20).step_by(4) {
            let _ = d.peek(off);
        }
        assert_eq!(d.peek_n(0x06, 1), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = dac();
        a.poke_n(0x0c, 2, DAC_ENABLE);
        a.poke_n(0x00, 1, ENABLE);
        a.poke_n(0x10, 2, 3000);
        periph::run_for(&a, 5);
        let b = dac();
        periph::round_trip(&a, &b);
        periph::run_for(&b, TCONV);
        assert_eq!(b.peripheral().millivolts(0), Some(3000 * 3300 / 4095));
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek_n(0x01, 1), CTRLB_RESET);
    }
}
