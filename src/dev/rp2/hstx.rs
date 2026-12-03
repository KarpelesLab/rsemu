//! The RP2350 high-speed serial transmitter (`HSTX`, datasheet §12.11).
//!
//! Two register blocks on one object:
//!
//! | Region | Address | Offset | Register | |
//! | --- | --- | --- | --- | --- |
//! | `ctrl` | `0x400c0000` | `0x00` | `CSR` | `EN`, `EXPAND_EN`, `COUPLED_MODE`/`SEL`, `SHIFT`, `N_SHIFTS`, `CLKPHASE`, `CLKDIV` |
//! | | | `0x04`… | `BIT0`…`BIT7` | the bit crossbar: `SEL_P`, `SEL_N`, `INV`, `CLK` for each of the eight outputs |
//! | | | `0x24` | `EXPAND_SHIFT` | the command expander's two banks of shift and count |
//! | | | `0x28` | `EXPAND_TMDS` | which bits of the expander's register each TMDS lane encodes |
//! | `fifo` | `0x50600000` | `0x00` | `STAT` | `LEVEL`, `FULL`, `EMPTY`, `WOF` (write one to clear) |
//! | | | `0x04` | `FIFO` | write-only: push a word |
//!
//! ```text
//! object hstx "rp.hstx" { clock = clk_hstx, io = io_bank0, clocks = clocks }
//! map mem 0x400c0000 size 0x4000 = hstx.ctrl
//! map mem 0x50600000 size 0x4000 = hstx.fifo
//! wire hstx.dreq   -> dma.dreq52     # DREQ_HSTX
//! wire resets.hstx -> hstx.reset
//! ```
//!
//! # The datapath
//!
//! **One tick of this device's clock domain is one cycle of `clk_hstx`.** Each
//! cycle, in this order:
//!
//! 1. **The output shift register** (§12.11.2). A word still being shifted is
//!    rotated right by `CSR.SHIFT`. A word on its last of `CSR.N_SHIFTS`
//!    cycles is replaced — from the command expander if `EXPAND_EN`, else
//!    straight from the FIFO — and if nothing is there the register is empty
//!    and stops, to refill on the first cycle a word exists.
//! 2. **The command expander** (§12.11.5) pops at most one word from the
//!    FIFO: a command if it has none, else the data word its command is
//!    waiting for. So a command, and each `NOP`, costs a cycle in which the
//!    expander has nothing to give, exactly as the datasheet warns.
//!
//! A command is `opcode << 12 | count`: `RAW` (0), `RAW_REPEAT` (1), `TMDS`
//! (2), `TMDS_REPEAT` (3), `NOP` (15). `count` is how many words the command
//! hands the output shift register, zero meaning without end. Each word
//! handed over is the expander's register — through the TMDS encoder for the
//! two encoded commands — after which that register is rotated right by the
//! bank's `x_SHIFT`; a plain command pops a new data word after
//! `x_N_SHIFTS` of them, a `_REPEAT` command never does.
//!
//! **The TMDS encoder** is the DVI 1.0 algorithm (§3.2.2 of the DVI
//! specification, Figure 3-5: transition minimisation, then DC balance
//! against a running disparity), once per lane. Lane *n* encodes the top
//! `Ln_NBITS + 1` bits of the low byte of the expander's register rotated
//! right by `Ln_ROT`, and its ten-bit symbol is bits `10n + 9 : 10n` of the
//! word handed on, first bit out in the lowest.
//!
//! **The bit crossbar** (§12.11.3) and **clock generator** (§12.11.4) turn
//! the shift register into eight pins, two bits a cycle: output *i* is bit
//! `SEL_P` of the register in the first half of a cycle and bit `SEL_N` in
//! the second, or the generated clock, inverted if `INV`. The clock is a
//! counter of half cycles, `CLKPHASE` at rest and stepped twice on every
//! cycle the shift register holds data after the first, high in the second
//! half of each period of `CLKDIV` cycles. In coupled mode (§12.11.6)
//! indices 24–31 select the pad outputs of PIO `COUPLED_SEL` for GPIO 12–19
//! instead.
//!
//! # Lazily advanced
//!
//! Nothing here runs a cycle at a time. A catch-up walks from one FIFO pop or
//! register load to the next, skips the cycles in between in closed form, and
//! takes a whole `RAW_REPEAT` — a blanking interval — in one step. So the
//! cost is per *word*, not per cycle: a 640×480 DVI stream is one step per
//! visible pixel and one per command.
//!
//! **The FIFO drains at the rate the stream consumes it**, computed on
//! demand: `STAT` read by a processor is the level at that processor's own
//! instant.
//!
//! # `dreq`, and one deliberate difference from silicon
//!
//! `dreq` is a level for the DMA controller's `dreq52`, in the sense
//! [`dma`](super::dma) defines: high means one more write to `FIFO` is good
//! now. On the part that is "the FIFO is not full", and a DMA channel keeps
//! the FIFO topped up one word at a time. Here every such word would be a
//! scheduling round of its own — a round for the pop that makes room, a
//! round for the transfer — some five million of them a second for DVI.
//!
//! So the request has **hysteresis**: it rises when the FIFO has drained to
//! `dreq-level` words (default 4) and stays up until the FIFO is full. The
//! stream is the same, word for word and cycle for cycle, as long as the DMA
//! answers within the time those words last — it answers on the next cycle.
//! What differs is what software could see of it: `STAT.LEVEL` sampled
//! during a DMA-fed stream swings between `dreq-level` and 8 instead of
//! sitting at 7 or 8, and a channel's last word is written up to
//! `8 − dreq-level` pops later than on the part. `dreq-level = 7` is the
//! silicon's rule, at the silicon's price. The instant the request will next
//! rise is this device's event: the stream is run ahead on a copy to find
//! it, and the copy is adopted when the event arrives, so the cycles are
//! simulated once.
//!
//! # The pins (datasheet §9.4, Table 677: function 0 on GPIO 12–19)
//!
//! `io` names the `rp.io-bank0` whose pins the outputs are on; the block is
//! output-only and enables all eight. The outputs are a waveform in the
//! [`pins`](super::pins) sense: a pin nobody observes costs nothing and is
//! evaluated when it is read, at the reader's instant; an observed one gets
//! an event per clk_sys cycle while the stream is moving, each showing the
//! half-cycle that instant falls in. `clocks` names the `rp.clocks` whose
//! clk_hstx and clk_sys rates relate the two; without it they are taken as
//! equal. Faster than clk_sys nothing on the chip can sample, and nothing
//! here tries.
//!
//! # The stream, for something that wants the picture
//!
//! A display does not want pins, it wants words. [`Hub`], published as
//! [`HSTX_STREAM`], is where a consumer registers a [`StreamSink`]; it is
//! then handed every word loaded into the output shift register, in order,
//! as [`Run`]s — a word and how many times in a row — with the [`Layout`]
//! that says what the crossbar makes of it. [`Layout::serial`] is the bit
//! sequence one output sends for one load. [`dvi`](super::dvi) is such a
//! consumer. With none registered nothing is collected.
//!
//! # Decided where the datasheet is silent
//!
//! * **Which cycle the expander pops on** — the order above. It is the
//!   simplest machine that satisfies every statement in §12.11.5: one pop a
//!   cycle, no data on the cycle a command is popped, and no gap in the
//!   output with `N_SHIFTS` > 1.
//! * **The encoder's output word**: three symbols at bits 0, 10 and 20 and
//!   zero above, as §12.11.3's TMDS crossbar example and pico-examples'
//!   `dvi_out_hstx_encoder` (BSD-3-Clause) place them.
//! * **The running disparity** is kept across commands and cleared only
//!   while `EN` is low. DVI clears it in every blanking period; the
//!   datasheet does not say the HSTX does, and no decoder can tell.
//! * **An empty shift register holds its last value** on the pins; `EN` low
//!   makes it zero.
//! * **Reserved opcodes** 4–14 are treated as `NOP`.
//! * A command whose count ends inside a data word discards the rest of it.
//!
//! # Not modelled
//!
//! * The asynchronous crossings: a FIFO write is in the FIFO on the HSTX
//!   cycle it is made on, and the control registers cost no extra bus
//!   cycles.
//! * Coupled mode's extra cycle of delay; the PIO outputs are as last
//!   presented by that block.
//! * The clock gate (`CLK_HSTX` in `clocks`' `ENABLE`/`WAKE_EN`) and the
//!   300 ps the outputs are matched to.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.HSTX` (bit 3;
//! [`resetin`]). Its rising edge puts every register back to
//! its reset value, empties the FIFO and the datapath and drops `dreq`; a
//! held block reads zero and drops writes, on both regions.
//!
//! Sources: the RP2350 datasheet §12.11; pico-sdk `hardware/regs/hstx_ctrl.h`
//! and `hstx_fifo.h` (BSD-3-Clause); pico-examples
//! `hstx/dvi_out_hstx_encoder` and `hstx/spi_lcd` (BSD-3-Clause) for how
//! firmware drives the block; the DVI 1.0 specification (DDWG, 1999) for
//! TMDS. No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::any::Any;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::clocks::{Clock, Rates};
use crate::dev::rp2::pins::{PIN_BANK, PinBank, PinFunction, PinWave};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.hstx";
const STATE_VERSION: u32 = 1;

/// The data request output (`DREQ_HSTX`).
pub const DREQ_PIN: &str = "dreq";

/// The handle a consumer of the word stream asks for: the block's [`Hub`],
/// as an [`Export::Opaque`].
pub const HSTX_STREAM: ExportId = ExportId(0x5212);

/// The FIFO's depth (§12.11.1).
pub const FIFO_DEPTH: usize = 8;
/// How many outputs the crossbar has.
pub const OUTPUTS: usize = 8;
/// The first GPIO the outputs are on.
pub const FIRST_PIN: u32 = 12;
/// `FUNCSEL` for HSTX (Table 677, F0).
pub const FUNCSEL_HSTX: u32 = 0;
/// The eight pins, as a bank mask.
const PIN_MASK: u64 = 0xff << FIRST_PIN;

const CSR: u64 = 0x00;
const BIT0: u64 = 0x04;
const BIT7: u64 = 0x20;
const EXPAND_SHIFT: u64 = 0x24;
const EXPAND_TMDS: u64 = 0x28;

const STAT: u64 = 0x00;
const FIFO: u64 = 0x04;

const CSR_MASK: u32 = 0xff1f_1f73;
const CSR_RESET: u32 = 0x1005_0600;
const CSR_EN: u32 = 1 << 0;
const CSR_EXPAND_EN: u32 = 1 << 1;
const CSR_COUPLED_MODE: u32 = 1 << 4;
const BIT_MASK: u32 = 0x0003_1f1f;
const BIT_INV: u32 = 1 << 16;
const BIT_CLK: u32 = 1 << 17;
const EXPAND_SHIFT_MASK: u32 = 0x1f1f_1f1f;
const EXPAND_SHIFT_RESET: u32 = 0x0100_0100;
const EXPAND_TMDS_MASK: u32 = 0x00ff_ffff;

const STAT_WOF: u32 = 1 << 10;
const STAT_EMPTY: u32 = 1 << 9;
const STAT_FULL: u32 = 1 << 8;

/// `RAW_REPEAT`: bit 0 of an opcode is "repeat", bit 1 "encoded".
const OP_REPEAT: u8 = 1;
const OP_ENCODED: u8 = 2;
/// The highest opcode that is a data command.
const OP_LAST: u32 = 3;

/// The `dreq-level` that is not the silicon's rule but costs a seventh of
/// it: see the module documentation.
const DEFAULT_DREQ_LEVEL: u64 = 4;

/// "No event": the request will not rise by itself.
const NO_EVENT: u64 = u64::MAX;

/// How far ahead the stream is run to find when the request next rises. A
/// stream that pops nothing for this long is looked at again then.
const AHEAD_CYCLES: u64 = 1 << 16;

/// A five-bit count in which zero means 32.
#[inline]
fn count32(field: u32) -> u32 {
    match field & 0x1f {
        0 => 32,
        n => n,
    }
}

/// One TMDS character: `d` encoded against the running disparity `cnt`,
/// which is updated. Bit 0 of the result is the first bit on the wire.
///
/// DVI 1.0 §3.2.2, Figure 3-5.
#[must_use]
pub fn tmds_encode(d: u8, cnt: &mut i8) -> u16 {
    let ones = d.count_ones();
    // Transition minimisation: XNOR when the byte has more ones than zeros.
    let xnor = ones > 4 || (ones == 4 && d & 1 == 0);
    let mut q_m = u16::from(d & 1);
    for i in 1..8 {
        let prev = (q_m >> (i - 1)) & 1;
        let bit = (u16::from(d) >> i) & 1;
        let next = if xnor { !(prev ^ bit) & 1 } else { prev ^ bit };
        q_m |= next << i;
    }
    let q8 = u16::from(!xnor);
    let n1 = (q_m & 0xff).count_ones() as i8;
    let n0 = 8 - n1;
    // DC balance.
    let (invert, q9) = if *cnt == 0 || n1 == n0 {
        *cnt = if q8 == 0 {
            cnt.wrapping_add(n0 - n1)
        } else {
            cnt.wrapping_add(n1 - n0)
        };
        (q8 == 0, q8 ^ 1)
    } else if (*cnt > 0 && n1 > n0) || (*cnt < 0 && n0 > n1) {
        *cnt = cnt.wrapping_add(2 * q8 as i8 + (n0 - n1));
        (true, 1)
    } else {
        *cnt = cnt.wrapping_add(-2 * (q8 ^ 1) as i8 + (n1 - n0));
        (false, 0)
    };
    let data = if invert { !q_m & 0xff } else { q_m & 0xff };
    data | (q8 << 8) | (q9 << 9)
}

/// The four TMDS control characters, indexed by `C1 << 1 | C0` (DVI 1.0
/// §3.2.2): on lane 0, `C0` is HSYNC and `C1` VSYNC.
pub const TMDS_CONTROL: [u16; 4] = [0x354, 0x0ab, 0x154, 0x2ab];

/// What a ten-bit TMDS character is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tmds {
    /// A data character, decoded.
    Data(u8),
    /// A control character: `C1 << 1 | C0`.
    Control(u8),
}

/// Decode one TMDS character, first bit on the wire in bit 0. Any character
/// that is not one of the four control ones decodes as data, as a receiver
/// outside a control period takes it (DVI 1.0 §3.3.3).
#[must_use]
pub fn tmds_decode(symbol: u16) -> Tmds {
    let symbol = symbol & 0x3ff;
    if let Some(c) = TMDS_CONTROL.iter().position(|&s| s == symbol) {
        return Tmds::Control(c as u8);
    }
    let q = if symbol & 0x200 != 0 { !symbol & 0xff } else { symbol & 0xff };
    let xor = symbol & 0x100 != 0;
    let mut d = q & 1;
    for i in 1..8 {
        let t = ((q >> i) ^ (q >> (i - 1))) & 1;
        d |= (if xor { t } else { t ^ 1 }) << i;
    }
    Tmds::Data(d as u8)
}

/// The same word loaded into the output shift register `loads` times in a
/// row: `loads × N_SHIFTS` cycles of output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Run {
    /// The word, as loaded.
    pub word: u32,
    /// How many consecutive loads of it.
    pub loads: u64,
}

/// What the crossbar and the shifter make of a loaded word: `CSR` and the
/// eight `BITn` registers, as they stood while a batch of [`Run`]s went out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// `CSR`.
    pub csr: u32,
    /// `BIT0`…`BIT7`.
    pub bit: [u32; OUTPUTS],
}

impl Layout {
    /// How many cycles a loaded word is shifted for (`N_SHIFTS`; 1–32).
    #[must_use]
    pub fn shifts(&self) -> u32 {
        count32(self.csr >> 16)
    }

    /// The right-rotate applied each cycle (`SHIFT`).
    #[must_use]
    pub fn shift(&self) -> u32 {
        (self.csr >> 8) & 0x1f
    }

    /// Whether output `output` carries the generated clock, not data.
    #[must_use]
    pub fn is_clock(&self, output: usize) -> bool {
        self.bit.get(output).is_some_and(|b| b & BIT_CLK != 0)
    }

    /// For data output `output`, which bit of a loaded word is on the pin in
    /// each half cycle of the load, in order: `2 × N_SHIFTS` indices, and
    /// whether the pin inverts them. What a consumer precomputes once per
    /// layout to pull a serial stream out of each [`Run`].
    #[must_use]
    pub fn taps(&self, output: usize) -> (Vec<u8>, bool) {
        let bit = self.bit.get(output).copied().unwrap_or(0);
        let (p, n) = (bit & 0x1f, (bit >> 8) & 0x1f);
        let mut taps = Vec::with_capacity(2 * self.shifts() as usize);
        for k in 0..self.shifts() {
            let turn = k * self.shift();
            taps.push(((p + turn) % 32) as u8);
            taps.push(((n + turn) % 32) as u8);
        }
        (taps, bit & BIT_INV != 0)
    }

    /// The bits output `output` sends for one load of `word`, first in bit
    /// 0: `2 × N_SHIFTS` of them (at most 64).
    #[must_use]
    pub fn serial(&self, output: usize, word: u32) -> u64 {
        let (taps, invert) = self.taps(output);
        let mut bits = 0u64;
        for (k, tap) in taps.iter().enumerate() {
            bits |= u64::from((word >> tap) & 1) << k;
        }
        if invert {
            bits ^= u64::MAX >> (64 - taps.len().min(64));
        }
        bits
    }
}

/// A consumer of the word stream. See the module documentation.
pub trait StreamSink: fmt::Debug + Send + Sync {
    /// `runs` were loaded into the output shift register, in order, under
    /// `layout`. Called with **no lock of the HSTX's held**; cycles in which
    /// the shift register was empty are not reported.
    fn stream(&self, layout: &Layout, runs: &[Run]);

    /// The stream stopped and its history is void: `EN` went low, or the
    /// block was reset.
    fn stopped(&self) {}
}

/// Where a [`StreamSink`] registers: what the block publishes as
/// [`HSTX_STREAM`].
#[derive(Debug)]
pub struct Hub {
    sinks: Mutex<Vec<Weak<dyn StreamSink>>>,
    /// Somebody is registered: runs are worth collecting.
    collecting: AtomicBool,
}

impl Hub {
    fn new() -> Hub {
        Hub {
            sinks: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            collecting: AtomicBool::new(false),
        }
    }

    /// Register `sink`, which the hub keeps weakly. It sees the stream from
    /// the next word loaded.
    pub fn attach(&self, sink: Weak<dyn StreamSink>) {
        self.sinks.lock().push(sink);
        self.collecting.store(true, Ordering::Release);
    }

    #[inline]
    fn collecting(&self) -> bool {
        self.collecting.load(Ordering::Acquire)
    }

    fn sinks(&self) -> Vec<Arc<dyn StreamSink>> {
        self.sinks.lock().iter().filter_map(Weak::upgrade).collect()
    }
}

/// Add `loads` of `word` to a batch, merging with a run of the same word.
#[inline]
fn push_run(out: &mut Option<&mut Vec<Run>>, word: u32, loads: u64) {
    if let Some(out) = out {
        match out.last_mut() {
            Some(last) if last.word == word => last.loads += loads,
            _ => out.push(Run { word, loads }),
        }
    }
}

/// Why [`State::run`] returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stop {
    /// The cycles asked for have passed.
    Budget,
    /// The request rose (only when asked to stop there).
    Requested,
    /// Nothing will change until a register or the FIFO is written.
    Idle,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    csr: u32,
    bit: [u32; OUTPUTS],
    expand_shift: u32,
    expand_tmds: u32,
    fifo: [u32; FIFO_DEPTH],
    level: u8,
    wof: bool,
    /// The request: see the module documentation, "`dreq`".
    requesting: bool,
    /// The output shift register, and how many cycles its word has left,
    /// the current one included. Zero is empty.
    sr: u32,
    sh_left: u8,
    /// The clock generator: its count of half cycles, and whether the first
    /// data cycle (which does not step it) has been.
    clk_phase: u8,
    clk_started: bool,
    /// The command expander: a command is active, its opcode, how many words
    /// it still owes (`x_inf`: without end), and its data register — valid,
    /// and good for `x_uses` more words before a refill.
    x_cmd: bool,
    x_op: u8,
    x_left: u16,
    x_inf: bool,
    x_valid: bool,
    x_sr: u32,
    x_uses: u8,
    /// The TMDS encoders' running disparities, per lane.
    disparity: [i8; 3],
    /// The tick of its own domain this state stands at.
    tick: u64,
}

impl State {
    fn power_on() -> State {
        State {
            csr: CSR_RESET,
            bit: [0; OUTPUTS],
            expand_shift: EXPAND_SHIFT_RESET,
            expand_tmds: 0,
            fifo: [0; FIFO_DEPTH],
            level: 0,
            wof: false,
            requesting: true,
            sr: 0,
            sh_left: 0,
            clk_phase: 0,
            clk_started: false,
            x_cmd: false,
            x_op: 0,
            x_left: 0,
            x_inf: false,
            x_valid: false,
            x_sr: 0,
            x_uses: 0,
            disparity: [0; 3],
            tick: 0,
        }
    }

    fn enabled(&self) -> bool {
        self.csr & CSR_EN != 0
    }

    /// The generated clock's period, in half cycles.
    fn clk_period(&self) -> u32 {
        2 * match self.csr >> 28 {
            0 => 16,
            n => n,
        }
    }

    /// What `EN` low does: the shifter, the expander, the clock generator
    /// and the encoders back to rest. The FIFO keeps its contents.
    fn flush(&mut self) {
        self.sr = 0;
        self.sh_left = 0;
        self.clk_phase = (((self.csr >> 24) & 0xf) % self.clk_period()) as u8;
        self.clk_started = false;
        self.x_cmd = false;
        self.x_valid = false;
        self.x_left = 0;
        self.x_inf = false;
        self.x_uses = 0;
        self.x_sr = 0;
        self.disparity = [0; 3];
    }

    fn layout(&self) -> Layout {
        Layout {
            csr: self.csr,
            bit: self.bit,
        }
    }

    fn push(&mut self, word: u32, low: u8) {
        if usize::from(self.level) == FIFO_DEPTH {
            self.wof = true;
            return;
        }
        self.fifo[usize::from(self.level)] = word;
        self.level += 1;
        self.note_level(low);
    }

    fn pop(&mut self, low: u8) -> u32 {
        let word = self.fifo[0];
        self.fifo.copy_within(1.., 0);
        self.level -= 1;
        self.note_level(low);
        word
    }

    /// The request's hysteresis: up at `low` words or fewer, down when full.
    fn note_level(&mut self, low: u8) {
        if self.level <= low {
            self.requesting = true;
        } else if usize::from(self.level) == FIFO_DEPTH {
            self.requesting = false;
        }
    }

    /// Step the clock generator over `cycles` data cycles.
    fn clock(&mut self, cycles: u64) {
        let period = u64::from(self.clk_period());
        self.clk_phase = ((u64::from(self.clk_phase) + 2 * (cycles % period)) % period) as u8;
    }

    /// The three lanes' characters for the expander's register.
    fn tmds(&mut self) -> u32 {
        let mut word = 0u32;
        for lane in 0..3 {
            let cfg = self.expand_tmds >> (8 * lane);
            let rot = cfg & 0x1f;
            let nbits = ((cfg >> 5) & 7) + 1;
            let byte = (self.x_sr.rotate_right(rot) & 0xff) as u8 & (0xffu8 << (8 - nbits));
            let symbol = tmds_encode(byte, &mut self.disparity[lane as usize]);
            word |= u32::from(symbol) << (10 * lane);
        }
        word
    }

    /// The expander's (shift, count) bank for the command in hand.
    fn bank(&self) -> (u32, u32) {
        let bank = if self.x_op & OP_ENCODED != 0 {
            self.expand_shift >> 16
        } else {
            self.expand_shift
        };
        (bank & 0x1f, count32(bank >> 8))
    }

    /// Step 2 of a cycle: the expander pops a command or the data it waits
    /// for, if the FIFO has a word.
    fn expander_pop(&mut self, low: u8) {
        if self.level == 0 {
            return;
        }
        if !self.x_cmd {
            let word = self.pop(low);
            let op = (word >> 12) & 0xf;
            if op <= OP_LAST {
                self.x_cmd = true;
                self.x_op = op as u8;
                self.x_left = (word & 0xfff) as u16;
                self.x_inf = self.x_left == 0;
                self.x_valid = false;
            }
        } else if !self.x_valid {
            self.x_sr = self.pop(low);
            self.x_valid = true;
            self.x_uses = self.bank().1 as u8;
        }
    }

    /// The word the output shift register refills with, if there is one.
    fn next_word(&mut self, low: u8) -> Option<u32> {
        if self.csr & CSR_EXPAND_EN == 0 {
            return (self.level > 0).then(|| self.pop(low));
        }
        if !(self.x_cmd && self.x_valid) {
            return None;
        }
        let word = if self.x_op & OP_ENCODED != 0 { self.tmds() } else { self.x_sr };
        self.x_sr = self.x_sr.rotate_right(self.bank().0);
        if self.x_op & OP_REPEAT == 0 {
            self.x_uses -= 1;
            if self.x_uses == 0 {
                self.x_valid = false;
            }
        }
        if !self.x_inf {
            self.x_left -= 1;
            if self.x_left == 0 {
                self.x_cmd = false;
                self.x_valid = false;
            }
        }
        Some(word)
    }

    /// Run `budget` cycles, or fewer: up to the cycle the request rises on if
    /// `until_request`, and no further than the last cycle anything happens
    /// on. Returns how many cycles were run and why it stopped. Words loaded
    /// into the shift register go to `out`.
    fn run(
        &mut self,
        budget: u64,
        low: u8,
        mut out: Option<&mut Vec<Run>>,
        until_request: bool,
    ) -> (u64, Stop) {
        if !self.enabled() {
            return (0, Stop::Idle);
        }
        let expand = self.csr & CSR_EXPAND_EN != 0;
        let n = u64::from(count32(self.csr >> 16));
        let shift = u64::from((self.csr >> 8) & 0x1f);
        let mut left = budget;
        while left > 0 {
            if until_request && self.requesting {
                return (budget - left, Stop::Requested);
            }
            let can_pop = expand && self.level > 0 && !(self.x_cmd && self.x_valid);
            if self.sh_left > 1 {
                // Shifting. With nothing for the expander to pop, every
                // cycle up to the refill is the same.
                let k = if can_pop { 1 } else { left.min(u64::from(self.sh_left) - 1) };
                self.sh_left -= k as u8;
                self.sr = self.sr.rotate_right(((k * shift) % 32) as u32);
                self.clock(k);
                if can_pop {
                    self.expander_pop(low);
                }
                left -= k;
                continue;
            }
            // A refill is due. A repeat command is whole periods of
            // load-and-shift with nothing else going on; all but its last
            // word are taken at once.
            if expand && self.x_cmd && self.x_valid && self.x_op & OP_REPEAT != 0 {
                let owed = if self.x_inf { u64::MAX } else { u64::from(self.x_left) - 1 };
                let m = owed.min(left / n);
                if m > 0 {
                    let xs = self.bank().0;
                    let last;
                    if self.x_op & OP_ENCODED != 0 {
                        let mut word = 0;
                        for _ in 0..m {
                            word = self.tmds();
                            push_run(&mut out, word, 1);
                            self.x_sr = self.x_sr.rotate_right(xs);
                        }
                        last = word;
                    } else if xs == 0 {
                        last = self.x_sr;
                        push_run(&mut out, last, m);
                    } else {
                        if out.is_some() {
                            for i in 0..m {
                                let turn = ((i * u64::from(xs)) % 32) as u32;
                                push_run(&mut out, self.x_sr.rotate_right(turn), 1);
                            }
                        }
                        let turn = |k: u64| ((k % 32) * u64::from(xs) % 32) as u32;
                        last = self.x_sr.rotate_right(turn(m - 1));
                        self.x_sr = self.x_sr.rotate_right(turn(m));
                    }
                    if !self.x_inf {
                        self.x_left -= m as u16;
                    }
                    self.sr = last.rotate_right((((n - 1) * shift) % 32) as u32);
                    self.sh_left = 1;
                    let mut cycles = m * n;
                    if !self.clk_started {
                        self.clk_started = true;
                        cycles -= 1;
                    }
                    self.clock(cycles);
                    left -= m * n;
                    continue;
                }
            }
            match self.next_word(low) {
                Some(word) => {
                    self.sr = word;
                    self.sh_left = n as u8;
                    if self.clk_started {
                        self.clock(1);
                    } else {
                        self.clk_started = true;
                    }
                    push_run(&mut out, word, 1);
                }
                None => {
                    self.sh_left = 0;
                    if !can_pop {
                        return (budget - left, Stop::Idle);
                    }
                }
            }
            if expand {
                self.expander_pop(low);
            }
            left -= 1;
        }
        if until_request && self.requesting {
            (budget, Stop::Requested)
        } else {
            (budget, Stop::Budget)
        }
    }

    /// The eight outputs in half `half` (0 or 1) of the cycle the state
    /// stands in, bit *i* for output *i*. `coupled` is the PIO pad outputs
    /// for GPIO 12–19.
    fn outputs(&self, half: u32, coupled: u8) -> u8 {
        let period = self.clk_period();
        let clk = (u32::from(self.clk_phase) + half) % period >= period / 2;
        let view = if self.csr & CSR_COUPLED_MODE != 0 {
            (self.sr & 0x00ff_ffff) | (u32::from(coupled) << 24)
        } else {
            self.sr
        };
        let mut levels = 0u8;
        for (i, bit) in self.bit.iter().enumerate() {
            let level = if bit & BIT_CLK != 0 {
                clk
            } else {
                let sel = if half == 0 { bit & 0x1f } else { (bit >> 8) & 0x1f };
                (view >> sel) & 1 != 0
            };
            if level != (bit & BIT_INV != 0) {
                levels |= 1 << i;
            }
        }
        levels
    }
}

/// The stream run ahead to the cycle the request next rises on: the state it
/// will be in there, and the words loaded on the way.
#[derive(Debug)]
struct Ahead {
    state: State,
    runs: Vec<Run>,
}

/// Where the outputs are: the bank, function 0, and the PIO functions
/// coupled mode borrows outputs from.
#[derive(Debug)]
struct Pins {
    bank: Arc<PinBank>,
    function: Arc<PinFunction>,
    pio: [Arc<PinFunction>; 3],
    rates: Option<Arc<Rates>>,
}

#[derive(Debug)]
struct Inner {
    state: State,
    ahead: Option<Ahead>,
    /// The last catch-up found nothing left that time alone could change,
    /// and nothing has been written since.
    idle: bool,
}

struct Core {
    /// `dreq-level`.
    low: u8,
    inner: Mutex<Inner>,
    dreq: Mutex<Option<WireSource>>,
    /// What `dreq` was last told; derived.
    dreq_driven: AtomicBool,
    dreq_wired: AtomicBool,
    hub: Arc<Hub>,
    pins: Mutex<Option<Arc<Pins>>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    /// Time passing changes nothing — disabled, or stalled on an empty FIFO
    /// — so a catch-up is a store. The state's own tick then lags `tick`,
    /// and [`Core::enter`] brings it up.
    quiet: AtomicBool,
    lazy: LazyLink,
    reset: ResetInput,
}

impl fmt::Debug for Core {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Hstx");
        match self.inner.try_lock() {
            Some(inner) => s.field("state", &inner.state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

/// What a catch-up or an access leaves to do once the lock is released.
#[derive(Debug, Default)]
struct Outcome {
    layout: Option<Layout>,
    runs: Vec<Run>,
}

impl Core {
    fn pins(&self) -> Option<Arc<Pins>> {
        self.pins.lock().clone()
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Take the lock, with the state standing where the device does: while
    /// it was quiet, catch-ups moved only the published tick.
    fn enter(&self) -> crate::core::sync::MutexGuard<'_, Inner> {
        let mut inner = self.inner.lock();
        let tick = self.tick.load(Ordering::Relaxed);
        if tick > inner.state.tick {
            inner.state.tick = tick;
        }
        inner
    }

    /// Publish the tick and the next event, running the stream ahead to find
    /// the latter if nothing has yet. Called under the lock.
    fn republish(&self, inner: &mut Inner) {
        self.tick.store(inner.state.tick, Ordering::Relaxed);
        self.quiet
            .store(inner.idle || !inner.state.enabled(), Ordering::Release);
        let state = &inner.state;
        if state.requesting || !state.enabled() || !self.dreq_wired.load(Ordering::Acquire) {
            inner.ahead = None;
            self.next_event.store(NO_EVENT, Ordering::Relaxed);
            return;
        }
        if inner.ahead.is_none() {
            let mut copy = *state;
            let mut runs = Vec::new();
            let out = self.hub.collecting().then_some(&mut runs);
            let (used, stop) = copy.run(AHEAD_CYCLES, self.low, out, true);
            if stop != Stop::Idle {
                copy.tick = state.tick + used.max(1);
                inner.ahead = Some(Ahead { state: copy, runs });
            }
        }
        let at = inner.ahead.as_ref().map_or(NO_EVENT, |a| a.state.tick);
        self.next_event.store(at, Ordering::Relaxed);
    }

    /// Bring the state to `tick`. Called under the lock.
    fn advance_locked(&self, inner: &mut Inner, tick: u64, outcome: &mut Outcome) {
        if tick <= inner.state.tick {
            return;
        }
        let collecting = self.hub.collecting();
        if collecting {
            outcome.layout = Some(inner.state.layout());
        }
        match inner.ahead.take() {
            // The cycles up to the event have been simulated once already.
            Some(ahead) if ahead.state.tick <= tick => {
                inner.state = ahead.state;
                outcome.runs.extend(ahead.runs);
            }
            _ => {}
        }
        let budget = tick - inner.state.tick;
        if budget > 0 {
            let out = collecting.then_some(&mut outcome.runs);
            let (_, stop) = inner.state.run(budget, self.low, out, false);
            inner.idle = stop == Stop::Idle;
            inner.state.tick = tick;
        }
    }

    /// Hand the words of a catch-up to whoever consumes the stream, and
    /// drive `dreq`. Called with **no lock held**.
    fn finish(&self, outcome: Outcome) {
        if let (Some(layout), false) = (outcome.layout, outcome.runs.is_empty()) {
            for sink in self.hub.sinks() {
                sink.stream(&layout, &outcome.runs);
            }
        }
        self.refresh_dreq();
    }

    /// Drive `dreq`. Called with **no lock held**.
    fn refresh_dreq(&self) {
        if !self.dreq_wired.load(Ordering::Acquire) {
            return;
        }
        let level = self.inner.lock().state.requesting;
        if self.dreq_driven.swap(level, Ordering::AcqRel) != level {
            self.drive_dreq(level);
        }
    }

    fn drive_dreq(&self, level: bool) {
        let line = self.dreq.lock().clone();
        if let Some(line) = line {
            line.set(Level::from_bool(level));
        }
    }

    /// Simulate to `tick`. Called with **no lock held**.
    fn advance_to(&self, tick: u64) {
        if self.quiet.load(Ordering::Acquire) {
            // Nothing to simulate: the cycles simply pass.
            if tick > self.tick.load(Ordering::Relaxed) {
                self.tick.store(tick, Ordering::Relaxed);
            }
            return;
        }
        let mut outcome = Outcome::default();
        {
            let mut inner = self.enter();
            if tick <= inner.state.tick {
                return;
            }
            self.advance_locked(&mut inner, tick, &mut outcome);
            self.republish(&mut inner);
        }
        self.finish(outcome);
    }

    /// Catch up before a guest access, to where the processor making it
    /// stands — as [`pio`](super::pio) does and for its reason: on a crystal
    /// two processors share the device would otherwise stand where the
    /// round began, and a `while (STAT & FULL)` loop would spin to the
    /// round's end for every eight words.
    fn sync(&self, attrs: MemAttrs) {
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let writer = self
            .lazy
            .handle()
            .and_then(|handle| handle.writer_tick(attrs.requester.0));
        if let Some(at) = writer {
            self.advance_to(at);
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// The PIO pad outputs coupled mode would select, if it is on.
    fn coupled(&self, pins: &Pins, csr: u32) -> u8 {
        if csr & CSR_COUPLED_MODE == 0 {
            return 0;
        }
        match pins.pio.get(((csr >> 5) & 3) as usize) {
            Some(function) => (function.levels().0 >> FIRST_PIN) as u8,
            None => 0,
        }
    }

    /// After a write to a control register, or a reset: put the outputs as
    /// they now stand on the mux, and say whether they are a waveform.
    /// Called with **no lock held**.
    fn pins_changed(&self) {
        let Some(pins) = self.pins() else {
            return;
        };
        let (csr, enabled) = {
            let inner = self.inner.lock();
            (inner.state.csr, inner.state.enabled())
        };
        let coupled = self.coupled(&pins, csr);
        let levels = self.inner.lock().state.outputs(0, coupled);
        pins.bank.drive_function(
            &pins.function,
            PIN_MASK,
            u64::from(levels) << FIRST_PIN,
            PIN_MASK,
        );
        pins.bank
            .set_live(&pins.function, PIN_MASK, if enabled { PIN_MASK } else { 0 });
        if pins.function.watched() & PIN_MASK != 0 {
            pins.bank.wave_changed();
        }
    }

    /// The FIFO was written: an observed stream that had stalled moves again.
    fn fifo_written(&self) {
        if let Some(pins) = self.pins()
            && pins.function.watched() & PIN_MASK != 0
        {
            pins.bank.wave_changed();
        }
    }

    /// Which tick of this domain, and which half of it, bank tick `tick`
    /// falls in. The two domains' positions as the scheduler last published
    /// them are one instant; from there the clocks' rates say.
    fn tick_at(&self, pins: &Pins, tick: u64) -> (u64, u32) {
        let mine = match self.lazy.handle() {
            Some(handle) => handle.present_tick(),
            None => self.tick.load(Ordering::Relaxed),
        };
        let delta = tick.saturating_sub(pins.bank.present_tick());
        let (num, den) = match &pins.rates {
            Some(rates) => {
                let (sys, hstx) = (rates.hz(Clock::SYS), rates.hz(Clock::HSTX));
                (
                    u128::from(hstx.num()) * u128::from(sys.den()),
                    u128::from(hstx.den()) * u128::from(sys.num()),
                )
            }
            None => (1, 1),
        };
        if den == 0 {
            return (mine, 0);
        }
        let halves = u128::from(delta) * 2 * num / den;
        (
            mine.saturating_add((halves / 2).min(u128::from(u64::MAX)) as u64),
            (halves & 1) as u32,
        )
    }

    fn reset_registers(&self) {
        {
            let mut inner = self.enter();
            let tick = inner.state.tick;
            inner.state = State::power_on();
            inner.state.tick = tick;
            inner.ahead = None;
            inner.idle = false;
            self.republish(&mut inner);
        }
        for sink in self.hub.sinks() {
            sink.stopped();
        }
        self.refresh_dreq();
        self.pins_changed();
    }

    fn read_ctrl(&self, offset: u64) -> u32 {
        let inner = self.inner.lock();
        let state = &inner.state;
        match offset {
            CSR => state.csr,
            BIT0..=BIT7 => state.bit[((offset - BIT0) / 4) as usize],
            EXPAND_SHIFT => state.expand_shift,
            EXPAND_TMDS => state.expand_tmds,
            _ => 0,
        }
    }

    fn write_ctrl(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) {
        self.sync(attrs);
        let stopped = {
            let mut inner = self.enter();
            inner.ahead = None;
            inner.idle = false;
            let state = &mut inner.state;
            let mut stopped = false;
            match offset {
                CSR => {
                    let was = state.enabled();
                    state.csr = op.apply(state.csr, wdata) & CSR_MASK;
                    // Low, or leaving low: the datapath is at rest, and
                    // rests where the fields just written put it.
                    if !was || !state.enabled() {
                        state.flush();
                        stopped = was;
                    }
                }
                BIT0..=BIT7 => {
                    let slot = &mut state.bit[((offset - BIT0) / 4) as usize];
                    *slot = op.apply(*slot, wdata) & BIT_MASK;
                }
                EXPAND_SHIFT => {
                    state.expand_shift = op.apply(state.expand_shift, wdata) & EXPAND_SHIFT_MASK;
                }
                EXPAND_TMDS => {
                    state.expand_tmds = op.apply(state.expand_tmds, wdata) & EXPAND_TMDS_MASK;
                }
                _ => {}
            }
            self.republish(&mut inner);
            stopped
        };
        if stopped {
            for sink in self.hub.sinks() {
                sink.stopped();
            }
        }
        self.refresh_dreq();
        self.pins_changed();
        self.settle();
    }

    fn read_fifo(&self, offset: u64, attrs: MemAttrs) -> u32 {
        if !attrs.debug {
            self.sync(attrs);
        }
        let value = {
            let inner = self.inner.lock();
            let state = &inner.state;
            match offset {
                STAT => {
                    let mut v = u32::from(state.level);
                    if state.level == 0 {
                        v |= STAT_EMPTY;
                    }
                    if usize::from(state.level) == FIFO_DEPTH {
                        v |= STAT_FULL;
                    }
                    if state.wof {
                        v |= STAT_WOF;
                    }
                    v
                }
                _ => 0,
            }
        };
        if !attrs.debug {
            self.settle();
        }
        value
    }

    fn write_fifo(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) {
        self.sync(attrs);
        {
            let mut inner = self.enter();
            match offset {
                STAT => {
                    // Write one to clear; a CLR-alias write of the bit
                    // clears it too (`hw_clear_bits`).
                    if wdata & STAT_WOF != 0 && op != AliasOp::Xor {
                        inner.state.wof = false;
                    }
                }
                FIFO => {
                    inner.ahead = None;
                    inner.idle = false;
                    inner.state.push(wdata, self.low);
                }
                _ => {}
            }
            self.republish(&mut inner);
        }
        self.refresh_dreq();
        if offset == FIFO {
            self.fifo_written();
        }
        self.settle();
    }
}

impl PinWave for Core {
    fn wave(&self, tick: u64, asked: u64) -> Option<u64> {
        let pins = self.pins()?;
        if asked & pins.function.selected() & PIN_MASK == 0 {
            return None;
        }
        let (at, half) = self.tick_at(&pins, tick);
        self.advance_to(at);
        let (levels, moving) = {
            let inner = self.inner.lock();
            let state = &inner.state;
            // Standing further on than the instant asked about — an access
            // took it there — it can only show where it is.
            let half = if state.tick > at { 0 } else { half };
            let coupled = self.coupled(&pins, state.csr);
            let moving = state.enabled()
                && (state.sh_left > 0
                    || state.level > 0
                    || (state.x_cmd && state.x_valid)
                    || state.csr & CSR_COUPLED_MODE != 0);
            (state.outputs(half, coupled), moving)
        };
        pins.bank.present(
            &pins.function,
            PIN_MASK,
            u64::from(levels) << FIRST_PIN,
            PIN_MASK,
        );
        (moving && pins.function.watched() & PIN_MASK != 0).then(|| tick.saturating_add(1))
    }
}

impl Resettable for Core {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        self.reset_registers();
    }
}

/// The control registers' view of the block.
#[derive(Debug)]
struct Ctrl(Arc<Core>);

impl RegBlock for Ctrl {
    fn held_in_reset(&self) -> bool {
        self.0.reset.held()
    }

    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(self.0.read_ctrl(offset))
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write would start or stop the stream.
            return Err(BusError::BadAccess);
        }
        self.0.write_ctrl(offset, wdata, op, attrs);
        Ok(())
    }
}

/// The FIFO registers' view of the block.
#[derive(Debug)]
struct Fifo(Arc<Core>);

impl RegBlock for Fifo {
    fn held_in_reset(&self) -> bool {
        self.0.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(self.0.read_fifo(offset, attrs))
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.0.write_fifo(offset, wdata, op, attrs);
        Ok(())
    }
}

/// The RP2350 HSTX.
#[derive(Debug)]
pub struct Hstx {
    core: Arc<Core>,
    ctrl: RegionRef,
    fifo: RegionRef,
    /// The `io` property: the object whose pins the outputs are on.
    io: Option<String>,
    /// The `clocks` property: the object that says what clk_hstx is.
    clocks: Option<String>,
}

impl Hstx {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or out of
    /// range, or is one this class does not know.
    pub fn new(props: &Props) -> Result<Hstx> {
        let mut r = props.reader();
        let low = r.or_range("dreq-level", DEFAULT_DREQ_LEVEL, 0..=(FIFO_DEPTH as u64 - 1))?;
        let io = r.optional_link("io")?.map(|l| String::from(l.as_str()));
        let clocks = r.optional_link("clocks")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        let mut hstx = Hstx::with_dreq_level(low as u8);
        hstx.io = io;
        hstx.clocks = clocks;
        Ok(hstx)
    }

    /// One whose request rises at `low` words in the FIFO or fewer: 7 is the
    /// silicon's rule.
    #[must_use]
    pub fn with_dreq_level(low: u8) -> Hstx {
        let core = Arc::new(Core {
            low: low.min(FIFO_DEPTH as u8 - 1),
            inner: Mutex::with_rank(
                LockRank::DEVICE,
                Inner {
                    state: State::power_on(),
                    ahead: None,
                    idle: false,
                },
            ),
            dreq: Mutex::with_rank(LockRank::WIRE, None),
            dreq_driven: AtomicBool::new(false),
            dreq_wired: AtomicBool::new(false),
            hub: Arc::new(Hub::new()),
            pins: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            quiet: AtomicBool::new(true),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
        });
        let ctrl = Arc::new(Region::io(
            "hstx_ctrl",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::new(Ctrl(Arc::clone(&core))))),
        ));
        let fifo = Arc::new(Region::io(
            "hstx_fifo",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::new(Fifo(Arc::clone(&core))))),
        ));
        Hstx {
            core,
            ctrl,
            fifo,
            io: None,
            clocks: None,
        }
    }

    /// Where a consumer of the word stream registers.
    #[must_use]
    pub fn hub(&self) -> Arc<Hub> {
        Arc::clone(&self.core.hub)
    }

    /// Put the outputs on `bank`'s GPIO 12–19 (function 0), with `rates`
    /// saying what clk_hstx and clk_sys are. `false` if they already are on
    /// a bank.
    pub fn attach(&self, bank: &Arc<PinBank>, rates: Option<Arc<Rates>>) -> bool {
        let pins = Arc::new(Pins {
            bank: Arc::clone(bank),
            function: bank.function(FUNCSEL_HSTX),
            pio: [6, 7, 8].map(|funcsel| bank.function(funcsel)),
            rates,
        });
        {
            let mut held = self.core.pins.lock();
            if held.is_some() {
                return false;
            }
            *held = Some(pins);
        }
        bank.wave_source(Arc::downgrade(&self.core) as Weak<dyn PinWave>);
        self.core.pins_changed();
        true
    }
}

impl Default for Hstx {
    fn default() -> Hstx {
        Hstx::with_dreq_level(DEFAULT_DREQ_LEVEL as u8)
    }
}

impl Device for Hstx {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.core.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.core.reset.save(w)?;
        let state = self.core.enter().state;
        w.write_u32(state.csr)?;
        for bit in state.bit {
            w.write_u32(bit)?;
        }
        w.write_u32(state.expand_shift)?;
        w.write_u32(state.expand_tmds)?;
        for word in state.fifo {
            w.write_u32(word)?;
        }
        w.write_u8(state.level)?;
        w.write_bool(state.wof)?;
        w.write_bool(state.requesting)?;
        w.write_u32(state.sr)?;
        w.write_u8(state.sh_left)?;
        w.write_u8(state.clk_phase)?;
        w.write_bool(state.clk_started)?;
        w.write_bool(state.x_cmd)?;
        w.write_u8(state.x_op)?;
        w.write_u16(state.x_left)?;
        w.write_bool(state.x_inf)?;
        w.write_bool(state.x_valid)?;
        w.write_u32(state.x_sr)?;
        w.write_u8(state.x_uses)?;
        for cnt in state.disparity {
            w.write_u8(cnt as u8)?;
        }
        w.write_u64(state.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.core.reset.load(r)?;
        let mut state = State::power_on();
        state.csr = r.read_u32()? & CSR_MASK;
        for bit in &mut state.bit {
            *bit = r.read_u32()? & BIT_MASK;
        }
        state.expand_shift = r.read_u32()? & EXPAND_SHIFT_MASK;
        state.expand_tmds = r.read_u32()? & EXPAND_TMDS_MASK;
        for word in &mut state.fifo {
            *word = r.read_u32()?;
        }
        state.level = r.read_u8()?;
        if usize::from(state.level) > FIFO_DEPTH {
            return Err(Error::State(format!(
                "snapshot has {} word(s) in an {FIFO_DEPTH}-entry HSTX FIFO",
                state.level
            )));
        }
        state.wof = r.read_bool()?;
        state.requesting = r.read_bool()?;
        state.sr = r.read_u32()?;
        state.sh_left = r.read_u8()?.min(32);
        state.clk_phase = r.read_u8()? % state.clk_period() as u8;
        state.clk_started = r.read_bool()?;
        state.x_cmd = r.read_bool()?;
        state.x_op = r.read_u8()? & OP_LAST as u8;
        state.x_left = r.read_u16()? & 0xfff;
        state.x_inf = r.read_bool()?;
        state.x_valid = r.read_bool()?;
        state.x_sr = r.read_u32()?;
        state.x_uses = r.read_u8()?.min(32);
        for cnt in &mut state.disparity {
            *cnt = r.read_u8()? as i8;
        }
        state.tick = r.read_u64()?;
        // A command in hand owes at least one word, and data in hand is
        // good for at least one: `run` counts both down to zero.
        if state.x_cmd && !state.x_inf && state.x_left == 0 {
            state.x_cmd = false;
        }
        if !state.x_cmd || (state.x_valid && state.x_uses == 0 && state.x_op & OP_REPEAT == 0) {
            state.x_valid = false;
        }
        {
            let mut inner = self.core.inner.lock();
            inner.state = state;
            inner.ahead = None;
            inner.idle = false;
            self.core.republish(&mut inner);
        }
        self.core.dreq_driven.store(state.requesting, Ordering::Release);
        self.core.drive_dreq(state.requesting);
        // Whether the outputs are a waveform follows from the registers, and
        // is derived: without it a read of an unobserved pin would not ask
        // the stream, and would see the level of the machine this one
        // replaced. What is on the pins is the bank's to restore, as for
        // the PWM.
        if let Some(pins) = self.core.pins() {
            let live = if state.enabled() { PIN_MASK } else { 0 };
            pins.bank.set_live(&pins.function, PIN_MASK, live);
        }
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "ctrl" => Some(Arc::clone(&self.ctrl)),
            "fifo" => Some(Arc::clone(&self.fifo)),
            _ => None,
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == HSTX_STREAM)
            .then(|| Export::Opaque(Arc::clone(&self.core.hub) as Arc<dyn Any + Send + Sync>))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.core, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != DREQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("an HSTX drives `{DREQ_PIN}`"),
            });
        }
        *self.core.dreq.lock() = Some(source);
        self.core.dreq_wired.store(true, Ordering::Release);
        let level = {
            let mut inner = self.core.enter();
            self.core.republish(&mut inner);
            inner.state.requesting
        };
        self.core.dreq_driven.store(level, Ordering::Release);
        self.core.drive_dreq(level);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == DREQ_PIN {
            let level = self.core.inner.lock().state.requesting;
            self.core.dreq_driven.store(level, Ordering::Release);
            self.core.drive_dreq(level);
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.core.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.core.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.core.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access can be placed where its processor stands.
        handle.read_at_readers();
        self.core.lazy.attach(handle);
    }
}

impl Instance for Hstx {
    /// Resolve `io` and `clocks` to the objects they name.
    ///
    /// # Errors
    ///
    /// If `io` names something that publishes no pin bank, or `clocks`
    /// something that publishes no clock rates.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let Some(path) = &self.io else {
            return Ok(());
        };
        let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
        let rates = match &self.clocks {
            Some(path) => Some(ctx.export_as::<Rates>(path, ExportId::CLOCK_TREE)?),
            None => None,
        };
        self.attach(&bank, rates);
        Ok(())
    }
}

/// The `rp.hstx` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 HSTX: the FIFO, the command expander with its TMDS encoder, the output \
              shift register, bit crossbar and clock generator on GPIO 12-19, DREQ",
    properties: &[
        PropertySpec {
            name: "dreq-level",
            kind: ValueKind::Uint,
            required: false,
            summary: "the FIFO level at or below which `dreq` rises, to stay up until the FIFO \
                      is full (default 4); 7 is the silicon's \"not full\", an event per word",
        },
        PropertySpec {
            name: "io",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 object whose GPIO 12-19 carry the outputs (default: none)",
        },
        PropertySpec {
            name: "clocks",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.clocks object whose clk_hstx and clk_sys rates place an output on \
                      the pins' clock",
        },
    ],
    construct: |props| Ok(Box::new(Hstx::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Hstx::new(props)?)))
}

/// What the validator should know about `rp.hstx`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("dreq-level", ValueKind::Uint).range(0, FIFO_DEPTH as u64 - 1))
            .prop(PropSchema::new("io", ValueKind::Link))
            .prop(PropSchema::new("clocks", ValueKind::Link))
            .region("")
            .region("ctrl")
            .region("fifo")
            .port(DREQ_PIN, PortDir::Out)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
}

#[cfg(test)]
mod tests;
