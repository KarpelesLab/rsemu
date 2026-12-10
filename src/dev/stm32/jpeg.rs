//! The STM32H7 hardware JPEG codec (`JPEG`, ST **RM0399** §36, the same block
//! as RM0433 §36 on the H743/H753), decoding.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CONFR0` | `START`: begin a conversion, or stop one by clearing it |
//! | `0x04` | `CONFR1` | `NF`, `DE`, `COLSPACE`, `NS`, `HDR`, `YSIZE` |
//! | `0x08` | `CONFR2` | `NMCU`: MCUs in the image, less one |
//! | `0x0c` | `CONFR3` | `XSIZE` |
//! | `0x10`…`0x1c` | `CONFR4`…`CONFR7` | per component: `HD`, `HA`, `QT`, `NB`, `VSF`, `HSF` |
//! | `0x30` | `CR` | `JCEN`, the six interrupt enables, the FIFO flushes `IFF`/`OFF`; `IDMAEN`/`ODMAEN` on the U5 |
//! | `0x34` | `SR` | `IFTF`, `IFNFF`, `OFTF`, `OFNEF`, `EOCF`, `HPDF`, `COF` |
//! | `0x38` | `CFR` | write one to clear `EOCF` and `HPDF` |
//! | `0x40` | `DIR` | the input FIFO: four bytes of the stream a word, the first in bits 7:0 |
//! | `0x44` | `DOR` | the output FIFO |
//! | `0x50`…`0x14c` | `QMEM0`…`QMEM3` | the quantization tables, zig-zag order, four a word |
//! | `0x150`…`0x7fc` | `HUFFMIN` … `HUFFENC_DC1` | the Huffman memories: storage |
//!
//! Offsets are `stm32h747xx.h`'s `JPEG_TypeDef` (cmsis-device-h7,
//! Apache-2.0), bit positions its `JPEG_CR_*`/`JPEG_SR_*`/`JPEG_CONFR*_*`,
//! checked against RM0399 §36.5.
//!
//! # Decoding
//!
//! With `CONFR1.DE` set, `START` decodes the stream written to `DIR` — an
//! ITU-T T.81 baseline (or extended sequential, Huffman) image of eight-bit
//! samples, one to four components, the whole image one interleaved scan —
//! with the decoder in `jpeg/decode.rs`, written from T.81 itself. With
//! `CONFR1.HDR` set the codec reads the header: `DQT` fills `QMEM`, `DHT`
//! replaces the decoding tables, `DRI` sets the restart interval, and at
//! `SOS` the frame is written into `CONFR1`-`CONFR7` (`NF`, `COLSPACE`,
//! `NS`, `YSIZE`, `NMCU`, `XSIZE` and each component's tables, block count
//! and sampling factors) and `HPDF` rises. With `HDR` clear the stream is
//! entropy-coded data alone, decoded as the `CONFR` registers describe it.
//!
//! The output FIFO carries **MCUs in the codec's YCbCr layout**: each
//! component's blocks in turn, in frame order, `Hi × Vi` of them left to
//! right and top to bottom — 4:2:0 is Y0 Y1 Y2 Y3 Cb Cr — each block 64
//! samples in raster order, four to a word with the first in bits 7:0. A
//! grayscale image is one block an MCU. That is what ST's `jpeg_utils`
//! colour conversion expects of `DOR`; turning it into RGB is software's
//! job, as on the part.
//!
//! The Huffman tables a stream without `DHT` is decoded with are the last
//! ones a header defined, or T.81 Annex K's typical tables, which are also
//! what ST's HAL writes into `DHTMEM` at initialisation. The Huffman
//! memories themselves (`HUFFMIN`, `HUFFBASE`, `HUFFSYMB`, `DHTMEM` and the
//! encoder's `HUFFENC_*`) are storage here: what software writes reads back,
//! and the decoder keeps its tables of its own.
//!
//! # The FIFOs and the requests
//!
//! Both FIFOs are sixteen words with a threshold of eight. `IFTF` is set
//! while the input FIFO holds eight words or fewer, `IFNFF` while it is not
//! full; `OFTF` while the output FIFO holds eight or more, `OFNEF` while it
//! holds any. `EOCF` rises when the last MCU is in the output FIFO, and
//! `COF` falls with it. The interrupt `irq` is `SR & CR` over the six flag
//! bits, which line up with their enables.
//!
//! The four FIFO flags and `EOCF` are also driven out as requests — `ift`,
//! `ifnf`, `oft`, `ofne` and `eoc` — all of them while `JCEN` is set. What
//! else gates them is the one difference between the two parts the class
//! models, its `variant` property:
//!
//! * **`"h7"`**, the default: the lines are the MDMA triggers
//!   `jpeg_ift_trg` … `jpeg_eoc_trg` (RM0399 §35.3.2, Table 297; MDMA
//!   requests 17 to 21, §14.3.1 Table 106) and simply **follow the flags**.
//!   §35.3.3: "The interrupt or MDMA trigger generation is independent of
//!   the START bit", and the input flags are generated "regardless of the
//!   state of the JPEG codec kernel"; there is no enable on the trigger
//!   side — an MDMA channel whose `CTBR.TSEL` names the line is what takes
//!   it. `CR` bits 15 and 12:7 are reserved (§35.5.6; `stm32h747xx.h` has
//!   no `JPEG_CR_IDMAEN`): they read zero and a write to them is dropped.
//! * **`"u5"`**: the U5F9/U5G9's block (RM0456 §46), whose FIFOs are GPDMA
//!   requests, has `CR.IDMAEN` (bit 11) and `CR.ODMAEN` (bit 12) —
//!   `stm32u5g9xx.h`'s `JPEG_CR_IDMAEN`/`ODMAEN` — and drives the input pair
//!   only while `IDMAEN` is set, the output pair only while `ODMAEN` is.
//!
//! # A conversion takes time
//!
//! The device is **lazily advanced** on its clock domain, the AHB clock on
//! a board. Decoding a block costs 64 ticks — a sample a cycle, a documented
//! rate rather than a measured one — and a header segment 16. Words written
//! to `DIR` are taken into the decoder's own buffer (up to 8 KiB ahead of
//! it) as they arrive, so the input FIFO fills only once that is full; a
//! decoded MCU goes into the output FIFO as room opens there, and the next
//! is not decoded until the last is all in. Time spent waiting for input or
//! for output room does not count towards the next MCU. Each MCU's end is
//! an event of the device's, so the requests change on their own tick.
//!
//! # What is not modelled
//!
//! * **Encoding.** `START` with `DE` clear runs a conversion that takes
//!   `NMCU + 1` MCUs of input — the blocks `CONFR4`-`CONFR7` give an MCU,
//!   64 bytes each — discards it, raises `EOCF` and outputs nothing. It
//!   neither faults nor hangs firmware that encodes; it makes no JPEG.
//! * A stream the decoder does not take — progressive, lossless,
//!   hierarchical or arithmetic-coded, twelve-bit samples, a scan of some
//!   components only, an MCU of more than ten blocks — ends the conversion
//!   at once with `EOCF`, no `HPDF` and no output.
//! * A sixteen-bit `DQT` entry is saturated to the eight bits `QMEM` holds.
//! * The silicon's inverse DCT rounding is not documented; the decoder's may
//!   differ from it by one in a sample.
//!
//! No emulator, driver, HAL or codec-library source was consulted
//! (ROADMAP.md §1): the register file is RM0399's and the header's, the
//! decoding T.81's.

mod decode;

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU8, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

use decode::{Decoder, Phase, Step};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.jpeg";

/// The snapshot chunk version.
const STATE_VERSION: u32 = 1;

/// The register window: the block's 4 KiB, of which `0x800` decode.
pub const WINDOW: u64 = 0x1000;

/// The interrupt output, `JPEG_IRQn` on the NVIC.
pub const IRQ_PIN: &str = "irq";
/// The input FIFO threshold request (MDMA request 17).
pub const IFT_PIN: &str = "ift";
/// The input FIFO not-full request (MDMA request 18).
pub const IFNF_PIN: &str = "ifnf";
/// The output FIFO threshold request (MDMA request 19).
pub const OFT_PIN: &str = "oft";
/// The output FIFO not-empty request (MDMA request 20).
pub const OFNE_PIN: &str = "ofne";
/// The end-of-conversion request (MDMA request 21).
pub const EOC_PIN: &str = "eoc";

/// Every output, in the bit order of the driven-levels mask.
const OUTPUTS: [&str; 6] = [IRQ_PIN, IFT_PIN, IFNF_PIN, OFT_PIN, OFNE_PIN, EOC_PIN];

/// `CONFR0`…`CONFR7`.
pub const CONFR0: u64 = 0x00;
/// `CONFR1`.
pub const CONFR1: u64 = 0x04;
/// `CONFR2`.
pub const CONFR2: u64 = 0x08;
/// `CONFR3`.
pub const CONFR3: u64 = 0x0c;
/// `CONFR4`, the first component's; `CONFR5`-`CONFR7` follow.
pub const CONFR4: u64 = 0x10;
/// The control register.
pub const CR: u64 = 0x30;
/// The status register.
pub const SR: u64 = 0x34;
/// The flag clear register.
pub const CFR: u64 = 0x38;
/// The data input register.
pub const DIR: u64 = 0x40;
/// The data output register.
pub const DOR: u64 = 0x44;
/// `QMEM0`; the four tables are sixteen words apart.
pub const QMEM0: u64 = 0x50;
/// The end of the memories (`HUFFENC_DC1` ends at `0x7fc`).
const MEM_END: u64 = 0x800;
/// Words of memory from `QMEM0` to the end.
const MEM_WORDS: usize = ((MEM_END - QMEM0) / 4) as usize;

/// `CONFR0.START`.
pub const CONFR0_START: u32 = 1 << 0;
/// `CONFR1.DE`: decode.
pub const CONFR1_DE: u32 = 1 << 3;
/// `CONFR1.HDR`: the stream carries its header.
pub const CONFR1_HDR: u32 = 1 << 8;
const CONFR1_MASK: u32 = 0xffff_01fb;

/// `CR.JCEN`: the codec is enabled.
pub const CR_JCEN: u32 = 1 << 0;
/// `CR.IFTIE` … `CR.HPDIE`, bits 1-6: they line up with `SR`'s flags.
pub const CR_IFTIE: u32 = 1 << 1;
/// `CR.IFNFIE`.
pub const CR_IFNFIE: u32 = 1 << 2;
/// `CR.OFTIE`.
pub const CR_OFTIE: u32 = 1 << 3;
/// `CR.OFNEIE`.
pub const CR_OFNEIE: u32 = 1 << 4;
/// `CR.EOCIE`.
pub const CR_EOCIE: u32 = 1 << 5;
/// `CR.HPDIE`.
pub const CR_HPDIE: u32 = 1 << 6;
/// `CR.IDMAEN` (U5 only; reserved on the H7): the input requests are driven.
pub const CR_IDMAEN: u32 = 1 << 11;
/// `CR.ODMAEN` (U5 only; reserved on the H7): the output requests are driven.
pub const CR_ODMAEN: u32 = 1 << 12;
/// `CR.IFF`: flush the input FIFO. Reads zero.
pub const CR_IFF: u32 = 1 << 13;
/// `CR.OFF`: flush the output FIFO. Reads zero.
pub const CR_OFF: u32 = 1 << 14;

/// Which part's codec an instance is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// RM0399 §35 / RM0433: the requests are MDMA triggers that follow the
    /// flags; `CR` has no `IDMAEN`/`ODMAEN`.
    H7,
    /// RM0456 §46: `CR.IDMAEN`/`ODMAEN` gate the GPDMA requests.
    U5,
}

impl Variant {
    /// The name a machine file writes.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Variant::H7 => "h7",
            Variant::U5 => "u5",
        }
    }

    /// The bits of `CR` that hold what is written.
    const fn cr_mask(self) -> u32 {
        match self {
            Variant::H7 => CR_JCEN | 0x7e,
            Variant::U5 => CR_JCEN | 0x7e | CR_IDMAEN | CR_ODMAEN,
        }
    }
}

/// `SR.IFTF`.
pub const SR_IFTF: u32 = 1 << 1;
/// `SR.IFNFF`.
pub const SR_IFNFF: u32 = 1 << 2;
/// `SR.OFTF`.
pub const SR_OFTF: u32 = 1 << 3;
/// `SR.OFNEF`.
pub const SR_OFNEF: u32 = 1 << 4;
/// `SR.EOCF`.
pub const SR_EOCF: u32 = 1 << 5;
/// `SR.HPDF`.
pub const SR_HPDF: u32 = 1 << 6;
/// `SR.COF`: a conversion is under way.
pub const SR_COF: u32 = 1 << 7;

/// Words each FIFO holds, and the threshold the flags compare against.
pub const FIFO_WORDS: usize = 16;
const FIFO_THRESHOLD: usize = 8;

/// Ticks a block costs to decode, and a header segment to read.
const BLOCK_TICKS: u64 = 64;
const HEADER_TICKS: u64 = 16;

const NO_EVENT: u64 = u64::MAX;

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct State {
    confr: [u32; 8],
    cr: u32,
    eocf: bool,
    hpdf: bool,
    cof: bool,
    inf: VecDeque<u32>,
    outf: VecDeque<u32>,
    /// Words of decoded MCUs not yet in the output FIFO.
    staged: VecDeque<u32>,
    /// `QMEM0` to `HUFFENC_DC1`.
    mem: Vec<u32>,
    dec: Decoder,
    /// Ticks earned toward the next piece of work.
    credit: u64,
    /// The decoder asked for bytes it does not have.
    starved: bool,
    /// Bytes an encode still takes before it ends.
    encode_left: u64,
    tick: u64,
}

impl fmt::Debug for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("State")
            .field("cr", &self.cr)
            .field("cof", &self.cof)
            .field("in", &self.inf.len())
            .field("out", &self.outf.len())
            .field("staged", &self.staged.len())
            .field("tick", &self.tick)
            .finish_non_exhaustive()
    }
}

impl State {
    fn reset(tick: u64) -> State {
        State {
            confr: [0; 8],
            cr: 0,
            eocf: false,
            hpdf: false,
            cof: false,
            inf: VecDeque::with_capacity(FIFO_WORDS),
            outf: VecDeque::with_capacity(FIFO_WORDS),
            staged: VecDeque::new(),
            mem: vec![0; MEM_WORDS],
            dec: Decoder::new(),
            credit: 0,
            starved: false,
            encode_left: 0,
            tick,
        }
    }

    fn sr(&self) -> u32 {
        let mut sr = 0;
        if self.inf.len() <= FIFO_THRESHOLD {
            sr |= SR_IFTF;
        }
        if self.inf.len() < FIFO_WORDS {
            sr |= SR_IFNFF;
        }
        if self.outf.len() >= FIFO_THRESHOLD {
            sr |= SR_OFTF;
        }
        if !self.outf.is_empty() {
            sr |= SR_OFNEF;
        }
        if self.eocf {
            sr |= SR_EOCF;
        }
        if self.hpdf {
            sr |= SR_HPDF;
        }
        if self.cof {
            sr |= SR_COF;
        }
        sr
    }

    fn decoding(&self) -> bool {
        self.confr[1] & CONFR1_DE != 0
    }

    /// Blocks an MCU holds as `CONFR4`-`CONFR7` describe it: an encode's.
    fn confr_blocks(&self) -> u64 {
        let nf = (self.confr[1] & 3) as usize + 1;
        self.confr[4..4 + nf]
            .iter()
            .map(|c| u64::from((c >> 4) & 0xf) + 1)
            .sum()
    }

    /// Whether time spent now goes towards the next piece of work.
    fn working(&self) -> bool {
        self.cof
            && self.decoding()
            && !self.starved
            && self.staged.is_empty()
            && matches!(self.dec.phase(), Phase::Markers | Phase::Scan)
    }

    /// What the next piece of work costs.
    fn cost(&self) -> u64 {
        match self.dec.phase() {
            Phase::Markers => HEADER_TICKS,
            _ => u64::from(self.dec.blocks()) * BLOCK_TICKS,
        }
    }

    /// The levels of the six outputs, one bit each in [`OUTPUTS`] order.
    fn levels(&self, variant: Variant) -> u8 {
        let sr = self.sr();
        let en = self.cr & CR_JCEN != 0;
        let (idma, odma) = match variant {
            // The triggers follow the flags (RM0399 §35.3.3).
            Variant::H7 => (en, en),
            Variant::U5 => (
                en && self.cr & CR_IDMAEN != 0,
                en && self.cr & CR_ODMAEN != 0,
            ),
        };
        u8::from(sr & self.cr & 0x7e != 0)
            | (u8::from(idma && sr & SR_IFTF != 0) << 1)
            | (u8::from(idma && sr & SR_IFNFF != 0) << 2)
            | (u8::from(odma && sr & SR_OFTF != 0) << 3)
            | (u8::from(odma && sr & SR_OFNEF != 0) << 4)
            | (u8::from(en && self.eocf) << 5)
    }

    /// Move what can move without time: the input FIFO into the decoder (or
    /// an encode's sink), decoded words into the output FIFO, and the end of
    /// a conversion whose last MCU is out.
    fn settle(&mut self) {
        if self.cof {
            if self.decoding() {
                let mut taken = false;
                while self.dec.room() >= 4 {
                    let Some(word) = self.inf.pop_front() else {
                        break;
                    };
                    self.dec.absorb(&word.to_le_bytes());
                    taken = true;
                }
                if taken {
                    self.starved = false;
                }
            } else {
                while self.encode_left > 0 {
                    if self.inf.pop_front().is_none() {
                        break;
                    }
                    self.encode_left = self.encode_left.saturating_sub(4);
                }
                if self.encode_left == 0 {
                    self.finish();
                }
            }
        }
        while self.outf.len() < FIFO_WORDS {
            let Some(word) = self.staged.pop_front() else {
                break;
            };
            self.outf.push_back(word);
        }
        if self.cof
            && self.decoding()
            && self.staged.is_empty()
            && matches!(self.dec.phase(), Phase::Done | Phase::Unsupported)
        {
            self.finish();
        }
    }

    fn finish(&mut self) {
        self.cof = false;
        self.eocf = true;
        self.credit = 0;
        self.starved = false;
    }

    /// Spend the credit on decoding, as far as it and the data go.
    fn work(&mut self) {
        let mut out = Vec::new();
        loop {
            self.settle();
            if !self.working() {
                break;
            }
            let cost = self.cost();
            if self.credit < cost {
                break;
            }
            out.clear();
            match self.dec.step(&mut self.mem[..64], &mut out) {
                Step::NeedMore => {
                    self.starved = true;
                    self.credit = 0;
                }
                Step::Header(done) => {
                    self.credit -= cost;
                    if done {
                        let confr = self.dec.confr();
                        let keep = self.confr[1] & (CONFR1_DE | CONFR1_HDR);
                        self.confr[1] = keep | confr[1];
                        self.confr[2..8].copy_from_slice(&confr[2..8]);
                        self.hpdf = true;
                    }
                }
                Step::Mcu => {
                    self.credit -= cost;
                    self.staged.extend(out.iter().copied());
                }
                Step::Done => {}
            }
        }
        if !self.working() {
            // Waiting for bytes or for room does not count.
            self.credit = 0;
        }
    }

    fn start(&mut self) {
        self.cof = true;
        self.credit = 0;
        self.starved = false;
        self.staged.clear();
        if self.decoding() {
            if self.confr[1] & CONFR1_HDR != 0 {
                self.dec.start();
            } else {
                let confr = self.confr;
                self.dec.start_raw(&confr);
            }
        } else {
            let mcus = u64::from(self.confr[2] & 0x03ff_ffff) + 1;
            self.encode_left = mcus * self.confr_blocks() * 64;
        }
    }

    fn stop(&mut self) {
        self.cof = false;
        self.credit = 0;
        self.starved = false;
        self.staged.clear();
        self.encode_left = 0;
    }
}

// ---------------------------------------------------------------------------
// the shared object
// ---------------------------------------------------------------------------

struct Shared {
    /// Which part: what gates the requests and which `CR` bits exist.
    variant: Variant,
    state: Mutex<State>,
    /// The six outputs, at `WIRE` rank.
    outs: Mutex<[Option<WireSource>; 6]>,
    /// The levels last driven, one bit an output.
    driven: AtomicU8,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("variant", &self.variant);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish_non_exhaustive(),
            None => s.field("state", &"<in use>").finish_non_exhaustive(),
        }
    }
}

impl Shared {
    fn new(variant: Variant) -> Shared {
        Shared {
            variant,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            outs: Mutex::with_rank(LockRank::WIRE, [const { None }; 6]),
            driven: AtomicU8::new(0),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            gate: ClockGate::new(),
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    fn republish(&self, st: &State) {
        self.tick.store(st.tick, Ordering::Relaxed);
        let next = if self.gate.live() && st.working() {
            st.tick
                .saturating_add(st.cost().saturating_sub(st.credit).max(1))
        } else {
            NO_EVENT
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    fn advance_to(&self, tick: u64) {
        {
            let mut st = self.state.lock();
            if tick <= st.tick {
                return;
            }
            let elapsed = tick - st.tick;
            st.tick = tick;
            if self.gate.live() {
                if st.working() {
                    st.credit = st.credit.saturating_add(elapsed);
                }
                st.work();
            }
            self.republish(&st);
        }
        self.refresh(false);
    }

    /// Drive whichever outputs changed — every one when `all`. No lock of
    /// ours is held while a wire is driven.
    ///
    /// A wire driven here can bring the MDMA to this codec's registers,
    /// and so to a refresh of its own, before this one has finished. So the
    /// levels are worked out afresh before each output, and an output is
    /// marked driven before it is: whichever refresh comes last leaves every
    /// wire at the codec's present state.
    fn refresh(&self, all: bool) {
        let outs = self.outs.lock().clone();
        if all {
            let levels = self.state.lock().levels(self.variant);
            self.driven.store(levels, Ordering::Relaxed);
            for (i, out) in outs.iter().enumerate() {
                if let Some(out) = out {
                    out.set(Level::from_bool(levels & (1 << i) != 0));
                }
            }
        }
        loop {
            let levels = self.state.lock().levels(self.variant);
            let diff = levels ^ self.driven.load(Ordering::Relaxed);
            if diff == 0 {
                return;
            }
            let bit = diff & diff.wrapping_neg();
            self.driven.fetch_xor(bit, Ordering::Relaxed);
            let i = bit.trailing_zeros() as usize;
            if let Some(out) = &outs[i] {
                out.set(Level::from_bool(levels & bit != 0));
            }
        }
    }

    fn reset_state(&self) {
        {
            let mut st = self.state.lock();
            let tick = st.tick;
            *st = State::reset(tick);
            self.republish(&st);
        }
        self.refresh(false);
    }

    fn read_register(&self, st: &mut State, offset: u64, debug: bool) -> u32 {
        match offset {
            CONFR0 => u32::from(st.cof),
            CONFR1..=0x1c => st.confr[(offset / 4) as usize],
            CR => st.cr,
            SR => st.sr(),
            DOR => {
                if debug {
                    return st.outf.front().copied().unwrap_or(0);
                }
                let word = st.outf.pop_front().unwrap_or(0);
                st.work();
                word
            }
            QMEM0..MEM_END => st.mem[((offset - QMEM0) / 4) as usize],
            _ => 0,
        }
    }

    fn write_register(&self, st: &mut State, offset: u64, value: u32) {
        match offset {
            CONFR0 => {
                if value & CONFR0_START != 0 {
                    if st.cr & CR_JCEN != 0 {
                        st.start();
                    }
                } else {
                    st.stop();
                }
            }
            CONFR1 => st.confr[1] = value & CONFR1_MASK,
            CONFR2 => st.confr[2] = value & 0x03ff_ffff,
            CONFR3 => st.confr[3] = value & 0xffff_0000,
            CONFR4..=0x1c => st.confr[(offset / 4) as usize] = value & 0xffff,
            CR => {
                let was = st.cr;
                st.cr = value & self.variant.cr_mask();
                if was & CR_JCEN != 0 && value & CR_JCEN == 0 {
                    // The core switched off: whatever it was doing stops,
                    // and both FIFOs empty.
                    st.stop();
                    st.inf.clear();
                    st.outf.clear();
                }
                if value & CR_IFF != 0 {
                    st.inf.clear();
                }
                if value & CR_OFF != 0 {
                    st.outf.clear();
                }
            }
            CFR => {
                if value & SR_EOCF != 0 {
                    st.eocf = false;
                }
                if value & SR_HPDF != 0 {
                    st.hpdf = false;
                }
            }
            DIR => {
                if st.cr & CR_JCEN != 0 && st.inf.len() < FIFO_WORDS {
                    st.inf.push_back(value);
                }
            }
            QMEM0..MEM_END => st.mem[((offset - QMEM0) / 4) as usize] = value,
            _ => {}
        }
        st.work();
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// Either level about to move: the ticks before the edge count by the
    /// level they had, and a reset drops the work whose end is the next
    /// event (`Gated::gate_edge`).
    fn gate_edge(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn gate_reset(&self) {
        self.reset_state();
    }

    fn gate_enable(&self, high: bool) {
        if self.gate.clocked() == high {
            self.gate.set_enable(high);
            return;
        }
        // Caught up by `gate_edge`, before the level moved.
        self.gate.set_enable(high);
        {
            let st = self.state.lock();
            self.republish(&st);
        }
        if let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }
}

// ---------------------------------------------------------------------------
// the MMIO face
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl Registers {
    fn read_access(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if !self.shared.gate.live() {
            // No `JPGDECEN`: the block reads zero.
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        if !attrs.debug {
            self.shared
                .lazy
                .sync(self.shared.tick.load(Ordering::Relaxed));
        }
        let value = {
            let mut st = self.shared.state.lock();
            let value = self.shared.read_register(&mut st, offset & !3, attrs.debug);
            self.shared.republish(&st);
            value
        };
        if !attrs.debug {
            self.shared.refresh(false);
        }
        [*a, *b, *c, *d] = value.to_le_bytes();
        Ok(())
    }

    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write would start a conversion or feed the FIFO:
            // refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            return Ok(());
        }
        self.shared
            .lazy
            .sync(self.shared.tick.load(Ordering::Relaxed));
        {
            let mut st = self.shared.state.lock();
            self.shared
                .write_register(&mut st, offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
            self.shared.republish(&st);
        }
        self.shared.refresh(false);
        Ok(())
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let res = self.read_access(offset, dst, attrs);
        if !attrs.debug {
            self.shared.lazy.settle(self.shared.next_event_tick());
        }
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let res = self.write_access(offset, src, attrs);
        if !attrs.debug {
            self.shared.lazy.settle(self.shared.next_event_tick());
        }
        res
    }

    fn steady_read(&self, offset: u64, len: u64) -> bool {
        // Only `DOR` has a side effect. Everything else changes with a write
        // — firmware's, or the MDMA's at one of its events — or at an event
        // of the codec's own: the end of an MCU or a header segment.
        len == 4 && offset & !3 != DOR
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// The STM32H7 JPEG codec.
#[derive(Debug)]
pub struct Jpeg {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Default for Jpeg {
    fn default() -> Jpeg {
        Jpeg::new_codec()
    }
}

impl Jpeg {
    /// Validate `props` and build the codec.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if `variant` is not one of the names, or if a
    /// property this class does not know was given.
    pub fn new(props: &Props) -> Result<Jpeg> {
        let mut r = props.reader();
        let variant = match r.or_enum("variant", "h7", &["h7", "u5"])? {
            "u5" => Variant::U5,
            _ => Variant::H7,
        };
        r.finish()?;
        Ok(Jpeg::with_variant(variant))
    }

    /// Build an H7 codec directly — the route a test takes.
    #[must_use]
    pub fn new_codec() -> Jpeg {
        Jpeg::with_variant(Variant::H7)
    }

    /// Build one of `variant` directly.
    #[must_use]
    pub fn with_variant(variant: Variant) -> Jpeg {
        let shared = Arc::new(Shared::new(variant));
        let region = Arc::new(Region::io(
            "jpeg",
            WINDOW,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Jpeg { shared, region }
    }

    /// Which part's codec this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.variant
    }

    /// Whether a conversion is under way (`SR.COF`).
    #[must_use]
    pub fn is_busy(&self) -> bool {
        self.shared.state.lock().cof
    }
}

impl Device for Jpeg {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the registers.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_state();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.shared.state.lock().clone();
        for v in st.confr {
            w.write_u32(v)?;
        }
        w.write_u32(st.cr)?;
        w.write_bool(st.eocf)?;
        w.write_bool(st.hpdf)?;
        w.write_bool(st.cof)?;
        for fifo in [&st.inf, &st.outf, &st.staged] {
            w.write_u32(fifo.len() as u32)?;
            for &word in fifo {
                w.write_u32(word)?;
            }
        }
        for &word in &st.mem {
            w.write_u32(word)?;
        }
        st.dec.save(w)?;
        w.write_u64(st.credit)?;
        w.write_bool(st.starved)?;
        w.write_u64(st.encode_left)?;
        w.write_u64(st.tick)
        // The wires and the gate are wiring, not codec state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::reset(0);
        for v in &mut st.confr {
            *v = r.read_u32()?;
        }
        st.cr = r.read_u32()? & self.shared.variant.cr_mask();
        st.eocf = r.read_bool()?;
        st.hpdf = r.read_bool()?;
        st.cof = r.read_bool()?;
        for (i, fifo) in [&mut st.inf, &mut st.outf, &mut st.staged]
            .into_iter()
            .enumerate()
        {
            let len = r.read_u32()? as usize;
            if i < 2 && len > FIFO_WORDS || len > r.remaining() / 4 {
                return Err(Error::State(format!("{CLASS_NAME}: a FIFO of {len} words")));
            }
            for _ in 0..len {
                fifo.push_back(r.read_u32()?);
            }
        }
        for word in &mut st.mem {
            *word = r.read_u32()?;
        }
        st.dec = Decoder::load(r)?;
        st.credit = r.read_u64()?;
        st.starved = r.read_bool()?;
        st.encode_left = r.read_u64()?;
        st.tick = r.read_u64()?;
        {
            let mut held = self.shared.state.lock();
            *held = st;
            self.shared.republish(&held);
        }
        self.shared.refresh(true);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(i) = OUTPUTS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a `{CLASS_NAME}` drives {}", OUTPUTS.join(", ")),
            });
        };
        self.shared.outs.lock()[i] = Some(source);
        self.shared.refresh(true);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if OUTPUTS.contains(&port) {
            self.shared.refresh(true);
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn is_lazy(&self) -> bool {
        // Decoding takes time, and the scheduler owns time.
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }

    /// Yes (#219). The next event is where the credit pays for the next
    /// piece of work — a header, an MCU — and short of it a catch-up only
    /// banks ticks: the FIFOs, flags and the six request outputs move when
    /// a piece is done or when the MDMA or the core reaches the registers,
    /// and banked credit adds up however the walk is cut. The event moves
    /// only through a register access (caught up and settled through the
    /// link) or a gate edge (caught up and noted first, `Gated::gate_edge`).
    fn quiet_between_events(&self) -> bool {
        true
    }
}

/// The machine layer's half: nothing to bind, the codec masters no bus.
impl Instance for Jpeg {
    fn bind(&self, _ctx: &BindCtx<'_>) -> Result<()> {
        Ok(())
    }
}

/// The `st.jpeg` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32H7 JPEG codec: T.81 baseline decoding into MCUs in the codec's YCbCr layout, \
              header parsing into CONFR1-7, both FIFOs with their interrupts and MDMA requests \
              (RM0399 §36); encoding is not modelled",
    properties: &[PropertySpec {
        name: "variant",
        kind: ValueKind::Str,
        required: false,
        summary: "which part's codec: \"h7\" (RM0399 §35, default: the MDMA triggers follow the \
                  FIFO flags) or \"u5\" (RM0456 §46: CR.IDMAEN/ODMAEN gate the GPDMA requests)",
    }],
    construct: |props| Ok(Box::new(Jpeg::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Jpeg::new(props)?)))
}

/// What the validator should know about `st.jpeg`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["h7", "u5"]))
        .region("")
        .region("regs");
    for pin in OUTPUTS {
        schema = schema.port(pin, PortDir::Out);
    }
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
