//! The STM32 **DCMI**: the digital camera interface of the F2/F4/F7/H7.
//!
//! A parallel receiver for an 8- to 14-bit camera data bus clocked by the
//! sensor's `PIXCLK`, framed by `HSYNC`/`VSYNC` or by embedded ITU-R BT.656
//! codes, that packs what it latches into 32-bit words in an eight-word FIFO
//! and asks a DMA stream to empty it through `DCMI_DR`. Foundation's Passport
//! takes its QR codes through one (an OVM7690 on an STM32H753), and OneKey's
//! Touch and Pro images carry its constants.
//!
//! # Sources
//!
//! * ST **RM0090** rev 21 (STM32F405/415, F407/417, F427/437, F429/439), §15
//!   "Digital camera interface (DCMI)": the register map of §15.8 —
//!   `DCMI_CR` (`CAPTURE`, `CM`, `CROP`, `JPEG`, `ESS`, `PCKPOL`, `HSPOL`,
//!   `VSPOL`, `FCRC`, `EDM`, `ENABLE`), `DCMI_SR` (`HSYNC`, `VSYNC`, `FNE`),
//!   `DCMI_RIS`/`IER`/`MIS`/`ICR` (`FRAME`, `OVR`, `ERR`, `VSYNC`, `LINE`),
//!   `DCMI_ESCR`/`ESUR`, `DCMI_CWSTRT`/`CWSIZE` and `DCMI_DR` — the
//!   synchronisation of §15.5.3, the capture modes of §15.5.4, crop of
//!   §15.5.5, JPEG of §15.5.6, the FIFO of §15.5.2 and the data packing of
//!   §15.6.
//! * ST **RM0385** (STM32F75x/74x), §18, and **RM0433** (STM32H742/743/750/
//!   753), §34, for the later block: the same registers plus `BSM`, `OEBS`,
//!   `LSM` and `OELS` in `DCMI_CR`, which is `variant = "f7"` here.
//! * ST's CMSIS device headers (`stm32f407xx.h`, `stm32h743xx.h`,
//!   Apache-2.0) for the register offsets and bit positions, checked against
//!   the manuals.
//!
//! No emulator source of any licence and no operating system's camera driver
//! was consulted.
//!
//! # Where the pixels come from
//!
//! A sensor is a separate device (`camera.sensor`, [`crate::dev::camera`])
//! that this one meets through a named DVP port — the `sensor` property —
//! and asks for a frame at each frame boundary ([`CameraSensor::frame`](crate::dev::camera::CameraSensor::frame)). A
//! frame is typed: the active lines' samples, the blanking, which level of
//! each sync is "valid", and whether BT.656 codes are embedded. Nothing in
//! this tree samples `PIXCLK` edges, so the interface latches a frame at a
//! time and schedules what it latched on its own clock.
//!
//! # Time: the clock domain is `PIXCLK`
//!
//! One tick of this device is one pixel clock, so a board sets the rate the
//! way it fixes an LTDC's dot clock:
//!
//! ```text
//!   object dcmi "st.dcmi" { clock = hse * 3 / 2, sensor = "dvp0" }   # a 12 MHz PIXCLK
//! ```
//!
//! The sensor's own PLLs and dividers are not modelled; its blanking is, so a
//! line is `samples + h_blank` ticks and a frame `(lines + v_blank)` lines. A
//! frame starts with its first active line; the vertical blanking follows the
//! last one, and `VSYNC` goes to its blanking level there. When `ENABLE` is
//! set the sensor is taken to be at the start of its vertical blanking, so
//! the first frame begins one blanking interval later.
//!
//! The device is **lazily advanced** (`ROADMAP.md` §4.2): every access first
//! brings it to the accessor's instant, and its next event is the next of
//! these that changes something outside it — a frame boundary, `VSYNC`, a
//! line end while `LINE` is enabled and clear, the instant the FIFO would
//! overflow, the last word of a captured window (`FRAME`), and, while a
//! capture is feeding a DMA request, the line ends (served on demand) or the
//! word arrivals (served in the controller's turn). Each captured word has an
//! arrival tick — the `PIXCLK` that completes it — so a CPU polling `FNE` and
//! reading `DR` sees exactly the words that have arrived, and the FIFO
//! overflows exactly when the ninth word lands on a full FIFO.
//!
//! # The DMA request
//!
//! The `dma` output is high while the FIFO holds a word (RM0090 §15.5.2: "a
//! DMA request is generated each time a complete 32-bit word has been
//! constructed"). It is wired to the request matrix's cells — on an F4,
//! DMA2 stream 1 or stream 7, channel 1 (RM0090 Table 43) — and `st.dma`
//! performs the beat as an ordinary bus read of `DR`, which is what pops the
//! word and drops the line.
//!
//! **Served on demand.** At the realize sweep this device claims its request
//! pins on `st.dma` (`RequestPin::serve_on_demand`), as `stm32.spi` does,
//! and asks the controller to move every beat its request buys at each line
//! end of a capture. A beat is then a function of the frame's own timeline —
//! the line that filled the FIFO — and not of where the scheduler cut a
//! round, and a frame costs the scheduler one wake-up a line rather than one
//! a word. The DMA is taken to have kept up within a line, as it does on the
//! part at any sensible bus load; a stream that is not armed leaves the words
//! in the FIFO, and the overrun is raised at the line end.
//!
//! A request routed some other way — through `st.dmamux`, which keeps its
//! turn — is served in the controller's turn, and then each word's arrival is
//! an event so the line rises on the `PIXCLK` it should.
//!
//! # Synchronisation, polarity and what a disagreement captures
//!
//! With hardware sync (`ESS = 0`), `HSPOL`/`VSPOL` are the levels of `HSYNC`
//! and `VSYNC` *while data is not valid* (§15.8.1). A sensor that drives the
//! other polarity makes the interface treat its blanking as picture: the
//! capture is the blanking intervals' zeros, at the blanking's instants,
//! instead of the image — the symptom on the bench. `PCKPOL` is stored and
//! decides nothing: a frame-level model has no edge to latch on wrongly.
//!
//! With embedded sync (`ESS = 1`) the sensor must send BT.656 codes (its
//! `embedded` timing flag), and the interface classifies each one against
//! `ESCR` under `ESUR`'s unmask (§15.5.3): a frame start, line start, line end
//! or frame end, with `FSC = 0xFF` meaning "the first line start after a frame
//! end" and `FEC = 0xFF` "any code that is none of the others". The codes of
//! one frame — two blanking lines, the active lines, the blanking — are run
//! through that classification and the interface's state machine; a frame in
//! which every active line was recognised is captured, one with codes out of
//! order sets `ERR`, and one whose codes match nothing passes unseen.
//! `VSYNC` and `LINE` are raised in embedded mode only while `CAPTURE` is
//! set, as §15.8.3 says of `VSYNC_RIS`.
//!
//! # Capture, crop, packing
//!
//! `CAPTURE` arms the interface for the next frame start (§15.5.4). In
//! snapshot mode (`CM = 1`) one frame is captured and `CAPTURE` clears at its
//! end; in continuous mode every frame `FCRC` admits (all, one in two, one in
//! four), and clearing `CAPTURE` takes effect at the end of the frame in
//! progress — until then the bit reads back set. With `CROP`, `VST` lines are
//! skipped and `VLINE + 1` taken, and in each `HOFFCNT` `PIXCLK`s skipped and
//! `CAPCNT + 1` taken. The F7/H7's `LSM`/`OELS` then keep every other line
//! and `BSM`/`OEBS` one byte in two, one in four or two in four (applied
//! after the crop). `EDM` packs four bytes or two 10/12/14-bit samples a word,
//! earliest in the least significant position (§15.6), carrying a partial
//! word across lines and padding the last with zeros. In JPEG mode
//! (`JPEG = 1`) every byte with `HSYNC` valid is taken, crop does not apply,
//! and `FRAME` is raised at `VSYNC`.
//!
//! # Interrupts
//!
//! `FRAME` when the last word of a captured window has arrived (`VSYNC` in
//! JPEG mode), `OVR` when a word arrives on a full FIFO — the FIFO is then
//! flushed and the rest of the frame dropped (§15.5.2) — `ERR` for embedded
//! codes out of order, `VSYNC` when `VSYNC` goes to its blanking level, and
//! `LINE` at the end of each line. One `irq` output, `RIS & IER` reduced to a
//! level; F4 `DCMI_IRQn` is position 78 (RM0090 Table 62), the board's to
//! wire.
//!
//! # The clock gate
//!
//! `enable` and `reset` from `RCC_AHB2ENR.DCMIEN` and `RCC_AHB2RSTR.DCMIRST`,
//! bit 0 on the F4 and the H7, as [`gate`] describes. Gated, the block reads
//! zero and drops writes.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::camera::dvp::{self, DvpFrame, DvpPort, bt656};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.dcmi";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the register block decodes: `CR` through `DR`.
pub const REGISTER_BYTES: u64 = 0x2c;

/// The FIFO's depth in 32-bit words (RM0090 §15.5.2).
pub const FIFO_WORDS: u32 = 8;

/// How long, in `PIXCLK`s, the interface waits before asking a silent sensor
/// again. No pixel clock runs while a sensor drives nothing; a board still
/// has one, and this is the grain at which a sensor coming out of power-down
/// is noticed.
const SILENT_RETRY: u64 = 4096;

/// `next_event` when nothing is due.
const NO_EVENT: u64 = u64::MAX;

/// The pin names a machine description wires.
pub mod pin {
    /// The interrupt request: `RIS & IER` as a level.
    pub const IRQ: &str = "irq";
    /// The DMA request: high while the FIFO holds a word.
    pub const DMA: &str = "dma";
}

// -- the register map (RM0090 §15.8) ----------------------------------------

const R_CR: u64 = 0x00;
const R_SR: u64 = 0x04;
const R_RIS: u64 = 0x08;
const R_IER: u64 = 0x0c;
const R_MIS: u64 = 0x10;
const R_ICR: u64 = 0x14;
const R_ESCR: u64 = 0x18;
const R_ESUR: u64 = 0x1c;
const R_CWSTRT: u64 = 0x20;
const R_CWSIZE: u64 = 0x24;
const R_DR: u64 = 0x28;

/// `CR.CAPTURE`.
pub const CR_CAPTURE: u32 = 1 << 0;
/// `CR.CM`: snapshot (one frame) rather than continuous grab.
pub const CR_CM: u32 = 1 << 1;
/// `CR.CROP`.
pub const CR_CROP: u32 = 1 << 2;
/// `CR.JPEG`.
pub const CR_JPEG: u32 = 1 << 3;
/// `CR.ESS`: embedded synchronisation codes.
pub const CR_ESS: u32 = 1 << 4;
/// `CR.PCKPOL`.
pub const CR_PCKPOL: u32 = 1 << 5;
/// `CR.HSPOL`: `HSYNC` is high while data is not valid.
pub const CR_HSPOL: u32 = 1 << 6;
/// `CR.VSPOL`: `VSYNC` is high while data is not valid.
pub const CR_VSPOL: u32 = 1 << 7;
const CR_FCRC_SHIFT: u32 = 8;
const CR_EDM_SHIFT: u32 = 10;
/// `CR.ENABLE`.
pub const CR_ENABLE: u32 = 1 << 14;
const CR_BSM_SHIFT: u32 = 16;
const CR_OEBS: u32 = 1 << 18;
const CR_LSM: u32 = 1 << 19;
const CR_OELS: u32 = 1 << 20;
/// Every `CR` bit an F4 defines.
const CR_MASK_F4: u32 = 0x0000_4fff;
/// And an F7/H7, with `BSM`, `OEBS`, `LSM` and `OELS`.
const CR_MASK_F7: u32 = 0x001f_4fff;

/// `SR.HSYNC`: between lines.
pub const SR_HSYNC: u32 = 1 << 0;
/// `SR.VSYNC`: between frames.
pub const SR_VSYNC: u32 = 1 << 1;
/// `SR.FNE`: the FIFO holds a word.
pub const SR_FNE: u32 = 1 << 2;

/// `RIS.FRAME_RIS`: a frame (or the crop window) has been captured.
pub const IT_FRAME: u32 = 1 << 0;
/// `RIS.OVR_RIS`: the FIFO overflowed.
pub const IT_OVR: u32 = 1 << 1;
/// `RIS.ERR_RIS`: embedded codes arrived out of order.
pub const IT_ERR: u32 = 1 << 2;
/// `RIS.VSYNC_RIS`: `VSYNC` went to its blanking level.
pub const IT_VSYNC: u32 = 1 << 3;
/// `RIS.LINE_RIS`: a line ended.
pub const IT_LINE: u32 = 1 << 4;
const IT_MASK: u32 = 0x1f;

const CWSTRT_MASK: u32 = 0x1fff_3fff;
const CWSIZE_MASK: u32 = 0x3fff_3fff;

/// Which register face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// RM0090's F2/F4 block.
    F4,
    /// RM0385/RM0433's F7/H7 block, with byte and line select.
    F7,
}

impl Variant {
    fn parse(name: &str) -> Result<Variant> {
        match name {
            "f4" => Ok(Variant::F4),
            "f7" | "h7" => Ok(Variant::F7),
            other => Err(Error::Property(alloc::format!(
                "variant: `{other}` is not a DCMI: \"f4\" or \"f7\" (also \"h7\")"
            ))),
        }
    }

    fn cr_mask(self) -> u32 {
        match self {
            Variant::F4 => CR_MASK_F4,
            Variant::F7 => CR_MASK_F7,
        }
    }
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

/// The register file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Regs {
    cr: u32,
    ier: u32,
    ris: u32,
    escr: u32,
    esur: u32,
    cwstrt: u32,
    cwsize: u32,
}

/// The frame the sensor is sending, as sampled at its start.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct FrameRun {
    start: u64,
    lines: u32,
    line_samples: u32,
    /// The last line's own length (a JPEG's is short).
    last_len: u32,
    line_period: u64,
    v_blank: u32,
    /// Whether `LINE` and `VSYNC` are raised for this frame.
    flags: bool,
}

impl FrameRun {
    fn vsync(&self) -> u64 {
        self.start + u64::from(self.lines) * self.line_period
    }

    fn end(&self) -> u64 {
        self.start + u64::from(self.lines + self.v_blank).max(1) * self.line_period
    }

    fn line_end(&self, i: u32) -> u64 {
        let len = if i + 1 == self.lines {
            self.last_len
        } else {
            self.line_samples
        };
        self.start + u64::from(i) * self.line_period + u64::from(len)
    }

    /// The first line end strictly after `after`, if any.
    fn next_line_end(&self, after: u64) -> Option<u64> {
        if self.lines == 0 {
            return None;
        }
        let i = if after < self.start {
            0
        } else {
            (((after - self.start) / self.line_period) as u32).min(self.lines - 1)
        };
        (i..self.lines.min(i + 2))
            .map(|i| self.line_end(i))
            .find(|&t| t > after)
    }

    /// Whether a line ends in `(from, to]`.
    fn line_end_between(&self, from: u64, to: u64) -> bool {
        self.next_line_end(from).is_some_and(|t| t <= to)
    }
}

/// A run of words arriving at a fixed stride.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Seg {
    first: u32,
    tick: u64,
    stride: u64,
    count: u32,
}

/// The words of a frame being captured, and how far the FIFO has got.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Capture {
    words: Vec<u32>,
    segs: Vec<Seg>,
    /// Words already read out of `DR`.
    popped: u32,
    /// When `FRAME` is raised.
    done: u64,
    done_seen: bool,
    /// The FIFO overflowed; the rest of the frame is dropped.
    aborted: bool,
}

impl Capture {
    fn arrival(&self, i: u32) -> Option<u64> {
        let k = self.segs.partition_point(|s| s.first <= i).checked_sub(1)?;
        let s = self.segs[k];
        (i < s.first + s.count).then(|| s.tick + u64::from(i - s.first) * s.stride)
    }

    /// Words that have arrived by `t`.
    fn released(&self, t: u64) -> u32 {
        if self.aborted {
            return self.popped;
        }
        let k = self.segs.partition_point(|s| s.tick <= t);
        let Some(s) = k.checked_sub(1).map(|k| self.segs[k]) else {
            return 0;
        };
        // A run of one has no stride, and all of it has arrived.
        let n = (t - s.tick)
            .checked_div(s.stride)
            .map_or(s.count, |k| (k + 1).min(u64::from(s.count)) as u32);
        s.first + n
    }

    fn push(&mut self, word: u32, tick: u64) {
        let index = self.words.len() as u32;
        self.words.push(word);
        if let Some(s) = self.segs.last_mut() {
            if s.count == 1 && tick > s.tick {
                s.stride = tick - s.tick;
                s.count = 2;
                return;
            }
            if s.count > 1 && tick == s.tick + u64::from(s.count) * s.stride {
                s.count += 1;
                return;
            }
        }
        self.segs.push(Seg {
            first: index,
            tick,
            stride: 0,
            count: 1,
        });
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Regs,
    ticks: u64,
    /// Software cleared `CAPTURE` in continuous mode during a capture.
    stop_pending: bool,
    /// The next frame boundary, while `ENABLE` is set.
    next_frame: u64,
    /// Frames seen since `CAPTURE` was set, for `FCRC`.
    frame_count: u32,
    frame: Option<FrameRun>,
    capture: Option<Capture>,
}

impl State {
    fn reset() -> State {
        State {
            regs: Regs::default(),
            ticks: 0,
            stop_pending: false,
            next_frame: 0,
            frame_count: 0,
            frame: None,
            capture: None,
        }
    }

    fn enabled(&self) -> bool {
        self.regs.cr & CR_ENABLE != 0
    }

    fn live_capture(&self) -> Option<&Capture> {
        self.capture.as_ref().filter(|c| !c.aborted)
    }

    /// Words in the FIFO at `self.ticks`.
    fn fifo_level(&self) -> u32 {
        self.live_capture().map_or(0, |c| {
            c.released(self.ticks)
                .saturating_sub(c.popped)
                .min(FIFO_WORDS)
        })
    }

    fn cr_read(&self) -> u32 {
        let mut cr = self.regs.cr;
        if self.stop_pending {
            cr |= CR_CAPTURE;
        }
        cr
    }

    fn sr(&self) -> u32 {
        let mut sr = 0;
        if self.fifo_level() > 0 {
            sr |= SR_FNE;
        }
        match self.frame {
            Some(f) if self.ticks >= f.start && self.ticks < f.vsync() => {
                let into = (self.ticks - f.start) % f.line_period;
                if into >= u64::from(f.line_samples) {
                    sr |= SR_HSYNC;
                }
            }
            _ => sr |= SR_VSYNC | SR_HSYNC,
        }
        sr
    }
}

// ---------------------------------------------------------------------------
// embedded synchronisation (RM0090 §15.5.3)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Code {
    FrameStart,
    LineStart,
    LineEnd,
    FrameEnd,
    Nothing,
}

/// How a frame's embedded codes go.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Embedded {
    /// Every active line was recognised inside a frame.
    Captured,
    /// The codes matched nothing that delimits a frame.
    Unseen,
    /// Codes arrived out of order.
    Error,
}

fn classify(regs: &Regs, code: u8) -> Code {
    let field = |word: u32, n: u32| (word >> (8 * n)) as u8;
    let hit = |n: u32| {
        let want = field(regs.escr, n);
        let mask = field(regs.esur, n);
        want != 0xff && (code & mask) == (want & mask)
    };
    if hit(0) {
        Code::FrameStart
    } else if hit(1) {
        Code::LineStart
    } else if hit(2) {
        Code::LineEnd
    } else if hit(3) || field(regs.escr, 3) == 0xff {
        Code::FrameEnd
    } else {
        Code::Nothing
    }
}

fn embedded(regs: &Regs, active_lines: u32) -> Embedded {
    let fsc_auto = (regs.escr & 0xff) == 0xff;
    let mut codes = Vec::with_capacity(2 * active_lines as usize + 8);
    for _ in 0..2 {
        codes.extend([bt656::SAV_BLANK, bt656::EAV_BLANK]);
    }
    for _ in 0..active_lines {
        codes.extend([bt656::SAV_ACTIVE, bt656::EAV_ACTIVE]);
    }
    for _ in 0..2 {
        codes.extend([bt656::SAV_BLANK, bt656::EAV_BLANK]);
    }
    // The interface has just been through a frame end, so `FSC = 0xFF` may
    // start a frame at the first line start.
    let (mut in_frame, mut in_line, mut after_end) = (false, false, true);
    let mut lines = 0u32;
    let mut frames = 0u32;
    for code in codes {
        match classify(regs, code) {
            Code::FrameStart => {
                if in_frame {
                    return Embedded::Error;
                }
                in_frame = true;
            }
            Code::LineStart => {
                if !in_frame && fsc_auto && after_end {
                    in_frame = true;
                    after_end = false;
                }
                if in_frame {
                    if in_line {
                        return Embedded::Error;
                    }
                    in_line = true;
                }
            }
            Code::LineEnd => {
                if in_frame {
                    if !in_line {
                        return Embedded::Error;
                    }
                    in_line = false;
                    lines += 1;
                }
            }
            Code::FrameEnd => {
                if in_line {
                    return Embedded::Error;
                }
                if in_frame {
                    frames += 1;
                    in_frame = false;
                }
                after_end = true;
            }
            Code::Nothing => {}
        }
    }
    if frames >= 1 && lines == active_lines && active_lines > 0 {
        Embedded::Captured
    } else {
        Embedded::Unseen
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// What both halves of the device reach.
struct Shared {
    variant: Variant,
    state: Mutex<State>,
    port: Arc<DvpPort>,
    gate: ClockGate,
    irq: Mutex<Option<WireSource>>,
    drq: Mutex<Option<WireSource>>,
    /// The controllers that serve `drq` on demand. Wiring, never saved.
    #[cfg(feature = "dev-stm32-dma")]
    demand: Mutex<Vec<crate::dev::stm32::dma::OnDemand>>,
    lazy: Mutex<Option<LazyHandle>>,
    /// Published for the scheduler's lock-free questions.
    ticks: AtomicU64,
    next_event: AtomicU64,
    /// Catch-up is running on this stack.
    advancing: AtomicBool,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("variant", &self.variant)
            .finish_non_exhaustive()
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// Either level about to move: caught up through the handle, which
    /// notes the interface as reached, so that what fell due before the
    /// edge is raised under the level it had (`Gated::gate_edge`) and a
    /// reset's new event is looked at.
    fn gate_edge(&self) {
        if self.advancing.load(Ordering::Relaxed) {
            return;
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    /// `DCMIEN` moved: `irq` and `dma` read low without a clock
    /// ([`Shared::drive_outputs`]) and from the flags with one, so they
    /// follow the level now — not at the next catch-up, which on an
    /// interface a round's close passes by
    /// (`Device::quiet_between_events`) may be any number of rounds later.
    fn gate_enable(&self, high: bool) {
        self.gate.set_enable(high);
        self.drive_outputs(false);
    }

    fn gate_reset(&self) {
        {
            let mut s = self.state.lock();
            let ticks = s.ticks;
            *s = State::reset();
            s.ticks = ticks;
            self.publish(&s);
        }
        self.drive_outputs(false);
    }
}

impl Shared {
    /// Whether a DMA controller serves the request on demand.
    fn on_demand(&self) -> bool {
        #[cfg(feature = "dev-stm32-dma")]
        {
            !self.demand.lock().is_empty()
        }
        #[cfg(not(feature = "dev-stm32-dma"))]
        {
            false
        }
    }

    fn drq_wired(&self) -> bool {
        self.drq.lock().is_some()
    }

    /// The next instant something happens, strictly after `s.ticks`.
    fn next_boundary(&self, s: &State, on_demand: bool, drq_wired: bool) -> u64 {
        if !s.enabled() {
            return NO_EVENT;
        }
        let now = s.ticks;
        let mut next = s.next_frame.max(now + 1);
        let mut consider = |t: u64| {
            if t > now && t < next {
                next = t;
            }
        };
        if let Some(f) = s.frame {
            consider(f.vsync());
            let capturing = s.live_capture().is_some_and(|c| !c.done_seen);
            let want_line = (f.flags && s.regs.ier & IT_LINE != 0 && s.regs.ris & IT_LINE == 0)
                || (capturing && on_demand);
            if want_line && let Some(t) = f.next_line_end(now) {
                consider(t);
            }
        }
        if let Some(c) = s.live_capture() {
            if !c.done_seen {
                consider(c.done);
            }
            if !on_demand {
                // The ninth word on an eight-word FIFO.
                if let Some(t) = c.arrival(c.popped + FIFO_WORDS) {
                    consider(t);
                }
                // A word into an empty FIFO raises the request.
                if drq_wired
                    && c.released(now) == c.popped
                    && let Some(t) = c.arrival(c.popped)
                {
                    consider(t);
                }
            }
        }
        next
    }

    /// Raise whatever fell due in `(s.ticks, to]`, and stand at `to`. Not a
    /// frame start: that needs the sensor, and is [`Shared::begin_frame`].
    fn settle(&self, s: &mut State, to: u64, on_demand: bool) {
        let from = s.ticks;
        if to <= from {
            return;
        }
        if let Some(f) = s.frame {
            if f.flags && f.line_end_between(from, to) {
                s.regs.ris |= IT_LINE;
            }
            let v = f.vsync();
            if f.flags && v > from && v <= to {
                s.regs.ris |= IT_VSYNC;
            }
        }
        if !on_demand
            && let Some(c) = s.capture.as_mut()
            && !c.aborted
            && c.arrival(c.popped + FIFO_WORDS).is_some_and(|t| t <= to)
        {
            Self::overrun(s);
        }
        if let Some(c) = s.capture.as_mut()
            && !c.done_seen
            && c.done <= to
        {
            c.done_seen = true;
            if !c.aborted {
                s.regs.ris |= IT_FRAME;
            }
            Self::end_of_capture(s);
        }
        s.ticks = to;
    }

    fn overrun(s: &mut State) {
        if let Some(c) = s.capture.as_mut() {
            c.aborted = true;
            c.words.clear();
            c.segs.clear();
        }
        s.regs.ris |= IT_OVR;
    }

    /// The captured window is complete: snapshot mode and a pending stop
    /// clear `CAPTURE` (§15.5.4).
    fn end_of_capture(s: &mut State) {
        if s.regs.cr & CR_CM != 0 || s.stop_pending {
            s.regs.cr &= !CR_CAPTURE;
            s.stop_pending = false;
        }
    }

    /// The frame boundary at `s.ticks`: sample `frame` and decide the capture.
    fn begin_frame(&self, s: &mut State, frame: Option<Arc<DvpFrame>>) {
        let at = s.ticks;
        // A frame that ended without its capture finishing (an overrun, or a
        // window that ran past the frame) still ends the snapshot.
        if let Some(c) = s.capture.take()
            && !c.done_seen
        {
            Self::end_of_capture(s);
        }
        if s.stop_pending {
            s.regs.cr &= !CR_CAPTURE;
            s.stop_pending = false;
        }
        let Some(frame) = frame else {
            s.frame = None;
            s.next_frame = at + SILENT_RETRY;
            return;
        };
        let cr = s.regs.cr;
        let ess = cr & CR_ESS != 0;
        let capture_on = cr & CR_CAPTURE != 0;
        let lines = frame.lines.len() as u32;
        let (seen, err) = if ess {
            if frame.timing.embedded {
                match embedded(&s.regs, lines) {
                    Embedded::Captured => (true, false),
                    Embedded::Unseen => (false, false),
                    Embedded::Error => (false, true),
                }
            } else {
                (false, false)
            }
        } else {
            (true, false)
        };
        if err && capture_on {
            s.regs.ris |= IT_ERR;
        }
        let run = FrameRun {
            start: at,
            lines,
            line_samples: frame.line_samples,
            last_len: frame.lines.last().map_or(0, |l| l.len() as u32),
            line_period: frame.line_period(),
            v_blank: frame.timing.v_blank,
            flags: if ess { seen && capture_on } else { true },
        };
        s.frame = Some(run);
        s.next_frame = run.end();
        if !capture_on || !seen {
            return;
        }
        let k = s.frame_count;
        s.frame_count = s.frame_count.wrapping_add(1);
        let every = match (cr >> CR_FCRC_SHIFT) & 3 {
            0b01 => 2,
            0b10 => 4,
            _ => 1,
        };
        if cr & CR_CM == 0 && !k.is_multiple_of(every) {
            return;
        }
        s.capture = Some(self.pack(&s.regs, &frame, &run));
    }

    /// Latch and pack one frame as the registers say.
    fn pack(&self, regs: &Regs, frame: &DvpFrame, run: &FrameRun) -> Capture {
        let cr = regs.cr;
        let jpeg = cr & CR_JPEG != 0;
        let ess = cr & CR_ESS != 0;
        let t = frame.timing;
        let hs_ok = ess || (cr & CR_HSPOL != 0) != t.hsync_high_valid;
        let vs_ok = ess || (cr & CR_VSPOL != 0) == t.vsync_high_blank;
        let l = run.line_period;
        let w = u64::from(run.line_samples);
        // `(first sample's tick, samples)`, the lines the interface latches.
        let zeros = |n: u32| alloc::vec![0u16; n as usize];
        let mut latched: Vec<(u64, Vec<u16>)> = Vec::new();
        if vs_ok {
            for (i, line) in frame.lines.iter().enumerate() {
                let start = run.start + i as u64 * l;
                if hs_ok {
                    latched.push((start, line.clone()));
                } else {
                    latched.push((start + w, zeros(t.h_blank)));
                }
            }
        } else {
            for j in 0..t.v_blank {
                let start = run.vsync() + u64::from(j) * l;
                if hs_ok {
                    latched.push((start, zeros(run.line_samples)));
                } else {
                    latched.push((start + w, zeros(t.h_blank)));
                }
            }
        }
        if !jpeg && cr & CR_CROP != 0 {
            let vst = ((regs.cwstrt >> 16) & 0x1fff) as usize;
            let vline = ((regs.cwsize >> 16) & 0x3fff) as usize + 1;
            let hoff = (regs.cwstrt & 0x3fff) as usize;
            let cap = (regs.cwsize & 0x3fff) as usize + 1;
            latched = latched
                .into_iter()
                .skip(vst)
                .take(vline)
                .map(|(start, line)| {
                    let end = (hoff + cap).min(line.len());
                    let kept = line.get(hoff..end).map(<[u16]>::to_vec).unwrap_or_default();
                    (start + hoff as u64, kept)
                })
                .collect();
        }
        if self.variant == Variant::F7 && !jpeg {
            if cr & CR_LSM != 0 {
                let odd = usize::from(cr & CR_OELS != 0);
                latched = latched
                    .into_iter()
                    .enumerate()
                    .filter(|(i, _)| i % 2 == odd)
                    .map(|(_, l)| l)
                    .collect();
            }
            let bsm = (cr >> CR_BSM_SHIFT) & 3;
            let oebs = usize::from(cr & CR_OEBS != 0);
            if bsm != 0 {
                for (_, line) in &mut latched {
                    *line = line
                        .iter()
                        .enumerate()
                        .filter(|(j, _)| match bsm {
                            0b01 => j % 2 == oebs,
                            0b10 => j % 4 == 0,
                            _ => (j % 4 < 2) != (oebs == 1),
                        })
                        .map(|(_, &v)| v)
                        .collect();
                }
            }
        }
        // §15.6: four bytes a word on an 8-bit bus, two samples otherwise,
        // the earliest in the least significant position.
        let (per_word, width, mask) = match (cr >> CR_EDM_SHIFT) & 3 {
            0b01 => (2u32, 16u32, 0x03ffu32),
            0b10 => (2, 16, 0x0fff),
            0b11 => (2, 16, 0x3fff),
            _ => (4, 8, 0xff),
        };
        let mut cap = Capture {
            words: Vec::new(),
            segs: Vec::new(),
            popped: 0,
            done: run.vsync(),
            done_seen: false,
            aborted: false,
        };
        let (mut word, mut filled, mut last_tick) = (0u32, 0u32, run.start);
        for (start, line) in &latched {
            for (j, &sample) in line.iter().enumerate() {
                // Latched on the `PIXCLK` of its index; complete one later.
                let tick = start + j as u64 + 1;
                word |= (u32::from(sample) & mask) << (filled * width);
                filled += 1;
                last_tick = tick;
                if filled == per_word {
                    cap.push(word, tick);
                    word = 0;
                    filled = 0;
                }
            }
        }
        if filled > 0 {
            cap.push(word, last_tick);
        }
        if !jpeg {
            // `FRAME` with the window's last word, or — a window with none —
            // at the end of the frame.
            cap.done = cap
                .words
                .last()
                .and_then(|_| cap.arrival(cap.words.len() as u32 - 1))
                .unwrap_or(run.vsync());
        }
        cap
    }

    /// Publish the tick and next event for the scheduler.
    fn publish(&self, s: &State) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        let next = self.next_boundary(s, self.on_demand(), self.drq_wired());
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Drive `irq` and `dma` from the state, and serve the request on demand
    /// when `serve` and it is up. Called with no lock held.
    fn drive_outputs(&self, serve: bool) {
        let (irq, drq) = if self.gate.live() {
            let s = self.state.lock();
            (s.regs.ris & s.regs.ier & IT_MASK != 0, s.fifo_level() > 0)
        } else {
            (false, false)
        };
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(irq));
        }
        let out = self.drq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(drq));
        }
        #[cfg(feature = "dev-stm32-dma")]
        if serve && drq {
            let demand = self.demand.lock().clone();
            for controller in &demand {
                controller.serve();
            }
        }
        #[cfg(not(feature = "dev-stm32-dma"))]
        let _ = serve;
    }

    /// Run until `target` ticks, one boundary at a time, with the outputs
    /// driven and the request served after each, outside the lock.
    fn advance_to(&self, target: u64) {
        let was = self.advancing.swap(true, Ordering::Relaxed);
        let on_demand = self.on_demand();
        let drq_wired = self.drq_wired();
        loop {
            let frame_start = {
                let mut s = self.state.lock();
                if target <= s.ticks {
                    self.publish(&s);
                    break;
                }
                let b = self.next_boundary(&s, on_demand, drq_wired);
                if b > target {
                    self.settle(&mut s, target, on_demand);
                    self.publish(&s);
                    drop(s);
                    self.drive_outputs(false);
                    break;
                }
                self.settle(&mut s, b, on_demand);
                self.publish(&s);
                s.enabled() && b == s.next_frame
            };
            if frame_start {
                // The sensor is asked with nothing of ours held.
                let frame = self.port.frame();
                let mut s = self.state.lock();
                self.begin_frame(&mut s, frame);
                self.publish(&s);
            }
            self.drive_outputs(on_demand);
            if on_demand {
                // Whatever the controller did not take is in the FIFO; past
                // eight words, it has overflowed.
                let mut s = self.state.lock();
                let now = s.ticks;
                if s.live_capture()
                    .is_some_and(|c| c.released(now).saturating_sub(c.popped) > FIFO_WORDS)
                {
                    Self::overrun(&mut s);
                    self.publish(&s);
                    drop(s);
                    self.drive_outputs(false);
                }
            }
        }
        self.advancing.store(was, Ordering::Relaxed);
    }

    /// Bring the interface to the accessor's instant before an access.
    fn sync(&self, attrs: MemAttrs) {
        if attrs.debug || self.advancing.load(Ordering::Relaxed) {
            // A debugger moves nothing; a beat from inside our own catch-up
            // lands where the catch-up stands.
            return;
        }
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else { return };
        // A refusal is our own catch-up further up the stack.
        let _ = handle.sync(AccessKind::Guest);
        if let Some(at) = handle.writer_tick(attrs.requester.0) {
            self.advance_to(at);
        }
    }

    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        let mut s = self.state.lock();
        match offset {
            R_CR => s.cr_read(),
            R_SR => s.sr(),
            R_RIS => s.regs.ris,
            R_IER => s.regs.ier,
            R_MIS => s.regs.ris & s.regs.ier,
            R_ESCR => s.regs.escr,
            R_ESUR => s.regs.esur,
            R_CWSTRT => s.regs.cwstrt,
            R_CWSIZE => s.regs.cwsize,
            R_DR => {
                let now = s.ticks;
                let Some(c) = s.capture.as_mut().filter(|c| !c.aborted) else {
                    return 0;
                };
                if c.popped >= c.released(now) {
                    return 0;
                }
                let word = c.words[c.popped as usize];
                if !debug {
                    c.popped += 1;
                    self.publish(&s);
                }
                word
            }
            _ => 0,
        }
    }

    /// Apply a write. `frame` is the sensor's current frame, fetched before
    /// the lock for a `CR` write that may enable the interface.
    fn write_register(&self, offset: u64, value: u32, frame: Option<&DvpFrame>) {
        let mut s = self.state.lock();
        match offset {
            R_CR => {
                let was = s.regs.cr;
                let cr = value & self.variant.cr_mask();
                if cr & CR_ENABLE == 0 {
                    // Disabled: the interface lets go of the sensor, the FIFO
                    // and any capture.
                    s.frame = None;
                    s.capture = None;
                    s.stop_pending = false;
                    s.regs.cr = cr;
                } else {
                    if was & CR_ENABLE == 0 {
                        let wait = frame.map_or(SILENT_RETRY, |f| {
                            u64::from(f.timing.v_blank).max(1) * f.line_period()
                        });
                        s.next_frame = s.ticks + wait;
                        s.frame = None;
                    }
                    let capturing = s.capture.as_ref().is_some_and(|c| !c.done_seen);
                    if was & CR_CAPTURE == 0 && cr & CR_CAPTURE != 0 {
                        s.frame_count = 0;
                        s.stop_pending = false;
                    }
                    if was & CR_CAPTURE != 0 && cr & CR_CAPTURE == 0 && cr & CR_CM == 0 && capturing
                    {
                        // §15.8.1: "the bit will be effectively cleared after
                        // the frame end".
                        s.stop_pending = true;
                    }
                    s.regs.cr = cr;
                }
            }
            R_IER => s.regs.ier = value & IT_MASK,
            R_ICR => s.regs.ris &= !(value & IT_MASK),
            R_ESCR => s.regs.escr = value,
            R_ESUR => s.regs.esur = value,
            R_CWSTRT => s.regs.cwstrt = value & CWSTRT_MASK,
            R_CWSIZE => s.regs.cwsize = value & CWSIZE_MASK,
            // SR, RIS, MIS and DR are read-only.
            _ => {}
        }
        self.publish(&s);
    }

    fn event_moved(&self) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }
}

/// What an address space dispatches to.
struct Port {
    shared: Arc<Shared>,
}

impl fmt::Debug for Port {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Port").finish_non_exhaustive()
    }
}

impl MemOps for Port {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            dst.fill(0);
            return Ok(());
        }
        self.shared.sync(attrs);
        let value = self.shared.read_register(offset, attrs.debug);
        dst.copy_from_slice(&value.to_le_bytes());
        if !attrs.debug && offset == R_DR {
            // This is where a DMA beat lands: the request follows the FIFO.
            self.shared.drive_outputs(false);
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write would arm a capture or clear a flag.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            return Ok(());
        }
        self.shared.sync(attrs);
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        // The sensor's frame, for the vertical blanking `ENABLE` waits out.
        let frame = if offset == R_CR {
            self.shared.port.frame()
        } else {
            None
        };
        self.shared.write_register(offset, value, frame.as_deref());
        self.shared.drive_outputs(false);
        self.shared.event_moved();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The STM32 digital camera interface.
pub struct Dcmi {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for Dcmi {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Dcmi")
            .field("variant", &self.shared.variant)
            .finish_non_exhaustive()
    }
}

impl Dcmi {
    /// Validate `props` and allocate the interface.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a bad `variant` or an unknown property;
    /// [`Error::Config`] if the `sensor` name is another kind of host object.
    pub fn new(props: &Props) -> Result<Dcmi> {
        let mut r = props.reader();
        let variant = Variant::parse(r.or_str("variant", "f4")?)?;
        let sensor = r.or_str("sensor", dvp::DEFAULT_PORT)?.to_string();
        r.finish()?;
        let port = dvp::attach(props, &sensor)?;
        Ok(Dcmi::with_port(variant, port))
    }

    /// An interface on `port`.
    #[must_use]
    pub fn with_port(variant: Variant, port: Arc<DvpPort>) -> Dcmi {
        let shared = Arc::new(Shared {
            variant,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            port,
            gate: ClockGate::new(),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            drq: Mutex::with_rank(LockRank::WIRE, None),
            #[cfg(feature = "dev-stm32-dma")]
            demand: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            advancing: AtomicBool::new(false),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_BYTES,
            Arc::new(Port {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Dcmi { shared, region }
    }

    /// The port the sensor is plugged into.
    #[must_use]
    pub fn port(&self) -> &Arc<DvpPort> {
        &self.shared.port
    }

    /// `RIS`, without disturbing anything.
    #[must_use]
    pub fn raw_status(&self) -> u32 {
        self.shared.state.lock().regs.ris
    }

    /// Words in the FIFO now.
    #[must_use]
    pub fn fifo_level(&self) -> u32 {
        self.shared.state.lock().fifo_level()
    }

    /// Run the interface to `tick` of its clock, as the scheduler does.
    pub fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    /// Ask every `st.dma` request pin on `dma`, or `st.dmamux` input in front
    /// of one, to serve it on demand.
    #[cfg(feature = "dev-stm32-dma")]
    fn claim_on_demand(&self) {
        use crate::dev::stm32::dma::RequestPin;
        let port = self.shared.drq.lock().clone();
        let mut out = Vec::new();
        if let Some(port) = port {
            let id = port.id();
            port.wire().all_sinks(|sink, _| {
                if let Some(pin) = sink.as_any().and_then(|a| a.downcast_ref::<RequestPin>())
                    && let Some(handle) = pin.serve_on_demand(id)
                {
                    out.push(handle);
                }
                // Through a request router (an H7's DMAMUX1, line 75): served
                // on demand too, where the router passes the line straight
                // through.
                #[cfg(feature = "dev-stm32-dmamux")]
                if let Some(pin) = sink
                    .as_any()
                    .and_then(|a| a.downcast_ref::<crate::dev::stm32::dmamux::InputPin>())
                    && let Some(handle) = pin.serve_on_demand(id)
                {
                    out.push(handle);
                }
                true
            });
        }
        *self.shared.demand.lock() = out;
        let s = self.shared.state.lock();
        self.shared.publish(&s);
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "the STM32 digital camera interface (RM0090 §15, RM0433 §34): hardware or \
              embedded sync, 8-14-bit packing, crop, JPEG, snapshot and continuous capture, \
              its eight-word FIFO and a DMA request, from a camera.sensor's frames",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "\"f4\" (RM0090, default) or \"f7\"/\"h7\" (adds BSM/OEBS/LSM/OELS)",
        },
        PropertySpec {
            name: "sensor",
            kind: ValueKind::Str,
            required: false,
            summary: "the DVP port its camera sensor drives (default \"dvp0\")",
        },
    ],
    construct: |props| Ok(Box::new(Dcmi::new(props)?)),
};

impl Device for Dcmi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // A `map` statement places the registers and `wire` statements the
        // outputs; the sensor plugs itself into the port.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.shared.state.lock();
            let ticks = s.ticks;
            *s = State::reset();
            s.ticks = ticks;
            self.shared.publish(&s);
        }
        self.shared.drive_outputs(false);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        let r = s.regs;
        for v in [r.cr, r.ier, r.ris, r.escr, r.esur, r.cwstrt, r.cwsize] {
            w.write_u32(v)?;
        }
        w.write_u64(s.ticks)?;
        w.write_bool(s.stop_pending)?;
        w.write_u64(s.next_frame)?;
        w.write_u32(s.frame_count)?;
        match s.frame {
            None => w.write_bool(false)?,
            Some(f) => {
                w.write_bool(true)?;
                w.write_u64(f.start)?;
                w.write_u32(f.lines)?;
                w.write_u32(f.line_samples)?;
                w.write_u32(f.last_len)?;
                w.write_u64(f.line_period)?;
                w.write_u32(f.v_blank)?;
                w.write_bool(f.flags)?;
            }
        }
        match &s.capture {
            None => w.write_bool(false)?,
            Some(c) => {
                w.write_bool(true)?;
                w.write_seq_len(c.words.len() as u64)?;
                for word in &c.words {
                    w.write_u32(*word)?;
                }
                w.write_seq_len(c.segs.len() as u64)?;
                for seg in &c.segs {
                    w.write_u32(seg.first)?;
                    w.write_u64(seg.tick)?;
                    w.write_u64(seg.stride)?;
                    w.write_u32(seg.count)?;
                }
                w.write_u32(c.popped)?;
                w.write_u64(c.done)?;
                w.write_bool(c.done_seen)?;
                w.write_bool(c.aborted)?;
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        let mut v = [0u32; 7];
        for slot in &mut v {
            *slot = r.read_u32()?;
        }
        s.regs = Regs {
            cr: v[0] & self.shared.variant.cr_mask(),
            ier: v[1] & IT_MASK,
            ris: v[2] & IT_MASK,
            escr: v[3],
            esur: v[4],
            cwstrt: v[5] & CWSTRT_MASK,
            cwsize: v[6] & CWSIZE_MASK,
        };
        s.ticks = r.read_u64()?;
        s.stop_pending = r.read_bool()?;
        s.next_frame = r.read_u64()?;
        s.frame_count = r.read_u32()?;
        let bad = |m: &str| Error::State(alloc::format!("a DCMI snapshot with {m}"));
        if r.read_bool()? {
            let f = FrameRun {
                start: r.read_u64()?,
                lines: r.read_u32()?,
                line_samples: r.read_u32()?,
                last_len: r.read_u32()?,
                line_period: r.read_u64()?,
                v_blank: r.read_u32()?,
                flags: r.read_bool()?,
            };
            if f.line_period == 0 {
                return Err(bad("a zero line period"));
            }
            s.frame = Some(f);
        }
        if r.read_bool()? {
            let n = r.read_seq_len(4)?;
            let mut words = Vec::with_capacity(n as usize);
            for _ in 0..n {
                words.push(r.read_u32()?);
            }
            let n = r.read_seq_len(24)?;
            let mut segs = Vec::with_capacity(n as usize);
            for _ in 0..n {
                segs.push(Seg {
                    first: r.read_u32()?,
                    tick: r.read_u64()?,
                    stride: r.read_u64()?,
                    count: r.read_u32()?,
                });
            }
            let c = Capture {
                words,
                segs,
                popped: r.read_u32()?,
                done: r.read_u64()?,
                done_seen: r.read_bool()?,
                aborted: r.read_bool()?,
            };
            let covered = c.segs.last().map_or(0, |s| s.first + s.count);
            if covered as usize != c.words.len() || c.popped as usize > c.words.len() {
                return Err(bad("words its arrival table does not account for"));
            }
            s.capture = Some(c);
        }
        {
            let mut st = self.shared.state.lock();
            *st = s;
            self.shared.publish(&st);
        }
        self.shared.drive_outputs(false);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            pin::IRQ => *self.shared.irq.lock() = Some(source),
            pin::DMA => *self.shared.drq.lock() = Some(source),
            other => {
                return Err(Error::Config {
                    at: String::from(other),
                    message: alloc::format!(
                        "a DCMI drives `{}` and `{}` and nothing else",
                        pin::IRQ,
                        pin::DMA
                    ),
                });
            }
        }
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn announce(&self, port: &str) {
        #[cfg(feature = "dev-stm32-dma")]
        if port == pin::DMA {
            self.claim_on_demand();
        }
        let _ = port;
        self.shared.drive_outputs(false);
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.shared.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access is applied where its maker stands.
        handle.read_at_readers();
        *self.shared.lazy.lock() = Some(handle);
    }

    /// Yes (#219). Short of its next boundary a catch-up raises only what
    /// nothing is waiting for — a line end with its interrupt off, words
    /// into a FIFO a controller serves on demand — and drives `irq` and
    /// `dma` to the levels they had, since anything that would move either
    /// is a boundary ([`Shared::next_boundary`]). A boundary lands on its
    /// own tick however the walk is cut. The event moves only through a
    /// register access (caught up through the handle, and said so on the
    /// way out), a `DR` beat of the controller it asked to serve (inside
    /// its own catch-up or that access), or a gate edge (caught up and
    /// noted first, `Gated::gate_edge`).
    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl Instance for Dcmi {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dcmi::new(props)?)))
}

/// What the validator should know about `st.dcmi`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["f4", "f7", "h7"]))
        .prop(PropSchema::new("sensor", ValueKind::Str))
        .port(pin::IRQ, PortDir::Out)
        .port(pin::DMA, PortDir::Out)
        .region("")
        .region("regs");
    // `RCC_AHB2ENR.DCMIEN` and `RCC_AHB2RSTR.DCMIRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
