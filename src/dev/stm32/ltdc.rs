//! ST's LTDC, the LCD-TFT display controller: two layers of guest memory
//! blended over a background colour and scanned out to a parallel-RGB panel.
//!
//! # Sources
//!
//! * ST **RM0433** Rev 9 (STM32H742/743/750/753) §32 "LCD-TFT display
//!   controller (LTDC)" — the synchronous timings and the position the timing
//!   generator holds while disabled (§32.4.1), the shadow registers and their
//!   reload (§32.4.1, §32.7.6), the layer window, pixel formats, their bit
//!   replication and data order (Table 274), the CLUT, the default colour,
//!   colour keying and blending (§32.4.2), the interrupts (§32.5, Table 275)
//!   and the register descriptions and map (§32.7).
//! * ST **RM0090** §16 describes the same block on the STM32F429/439, with
//!   the same register file and the same words for every rule below, so one
//!   class serves both.
//! * ST's CMSIS device header `stm32h743xx.h` (cmsis-device-h7, Apache-2.0)
//!   for `LTDC_TypeDef`, `LTDC_Layer_TypeDef` and the bit positions, checked
//!   against the manual; where the two disagree on a field's width
//!   (`WHSPPOS`, `WVSTPOS`) the manual is followed.
//!
//! **No emulator source of any licence was consulted, and no driver, HAL or
//! LL source either** (`CLAUDE.md`, provenance). wltemu's stop-gap model was
//! not looked at.
//!
//! # The register block
//!
//! A 4 KiB window, as RM0433's memory map gives the block, decoding word
//! accesses only. The global registers run from `SSCR` at `+0x08` to `CDSR`
//! at `+0x48`, layer 1's from `+0x84` to `L1CLUTWR` at `+0xC4`, and layer 2's
//! `+0x80` above those. Everything else in the window, the gaps in the map
//! included, reads zero and ignores a write.
//!
//! **Reserved bits read zero and cannot be written**; the read-only
//! `GCR.DRW`/`DGW`/`DBW` read the `2` the reset value `0x0000 2220` gives them.
//!
//! ## Shadow registers
//!
//! "The shadowed registers are all Layer1 and Layer2 registers except
//! LTDC_LxCLUTWR" (§32.4.1). A write to one lands in its shadow, and "the
//! shadow registers read back the active values. Until the reload has been
//! done, the 'old' value is read" (§32.7.6). What the scan-out uses is always
//! the active set. `SRCR` copies the shadows over:
//!
//! * `IMR` — at once, whether or not the controller is enabled; the bit is
//!   "cleared only by hardware after reload", which here is before the write
//!   returns, so it always reads zero.
//! * `VBR` — "at the beginning of the first line after the active display
//!   area", line `AAH + 1`, which sets `RRIF`. It reads one until then and
//!   "cannot be cleared through register write once it is set". While the
//!   controller is disabled there is no vertical blanking and it waits.
//!
//! The CLUTs are written through `LxCLUTWR` directly, unshadowed. The manual
//! asks for that to happen only in blanking or with the layer disabled; a
//! write at any other time takes effect at once here.
//!
//! # Time: the timing generator
//!
//! The device is **lazily advanced on its own clock domain, which a board
//! sets to the pixel clock** (`ltdc_ker_ck`, the `LCD_CLK` the RCC's PLL
//! makes). One tick is one pixel clock. While `GCR.LTDCEN` is set the timing
//! generator walks `TOTALW + 1` pixels a line and `TOTALH + 1` lines a frame,
//! "with X/Y = 0/0 position as the first horizontal synchronization pixel in
//! the vertical synchronization area"; disabled, it "is reset to X = total
//! width - 1, Y = total height - 1 and held", so the first pixel clock after
//! `LTDCEN` is set starts line 0. `CPSR` reads that position and `CDSR` the
//! phase it is in — `VSYNCS` on lines `0..=VSH`, `HSYNCS` on pixels
//! `0..=HSW`, `VDES` on lines `AVBP + 1..=AAH`, `HDES` on pixels
//! `AHBP + 1..=AAW` — whatever the polarities say. While disabled `CDSR`
//! reads its reset value, `0x0000 000F`.
//!
//! The frame period is therefore `(TOTALW + 1) × (TOTALH + 1)` ticks of the
//! domain, which the scheduler turns into virtual time from the board's
//! rational clock — integer arithmetic throughout, never a nominal 60 Hz.
//! Writing the timing registers while the generator runs takes effect from
//! the pixel it stands on; a position the new totals no longer contain is
//! pulled back to the last pixel of the frame.
//!
//! Nothing happens per pixel. Three lines of a frame are **events**:
//!
//! | Line | What happens there |
//! | --- | --- |
//! | `LIPOS` | `LIF`: "generated when a programmed line is reached", taken to be the first pixel clock of line `LIPOS`, counted as `CPSR.CYPOS` counts. A `LIPOS` past `TOTALH` is never reached. |
//! | `AAH + 1` | the start of vertical blanking: a `VBR` reload and `RRIF`; and a frame completed, which is what the host's frame counter counts |
//! | `AVBP + 1` | the first active line: each enabled layer's fetch begins, which is where a transfer error or a FIFO underrun is found |
//!
//! The scheduler is asked to stop on the ones whose interrupt is enabled (or,
//! for the reload, while one is pending), so each rises on its own tick — and
//! on the first active line whenever a layer is enabled, interrupt or not,
//! because the fetch there reads guest memory over the bus, and a read is
//! something that has to happen on its own tick rather than wherever a
//! catch-up happens to cross the line (#219).
//!
//! The frame count is not an event: it is read by the host and a DSI panel
//! between the controller's catch-ups, and [`Panel::generation`] counts the
//! frames up to where the scheduler last published the controller's domain
//! (`Shared::frames_now`) rather than to where the controller last stood.
//!
//! ## What the fetch can find wrong
//!
//! * **`TERRIF`** — "generated when an AXI bus error occurs during data
//!   transfer". At the first active line the first byte of each enabled
//!   layer's first and last line is read over the bus, as the controller's
//!   own access; a bus error on either sets the flag.
//! * **`FUIF`** — the manual's one deterministic cause: a line length or a
//!   line count "set to less bytes than required" (§32.4.2). A layer whose
//!   `CFBLL - 7` is less than its window's width in bytes, or whose `CFBLNBR`
//!   is less than its window's height, underruns every frame. An AXI too slow
//!   for the pixel clock is the other cause on the part, and is not modelled:
//!   the bus here is always fast enough.
//!
//! The pixels themselves are not fetched in time; see the next section.
//!
//! # The picture
//!
//! [`Panel`]: the panel glued to the controller is `width` × `height` pixels
//! (properties, default 480 × 272), and [`Panel::read_row`] composes a row of
//! it **when it is asked**, from whatever the active registers and guest
//! memory hold then — the same "tearing is the honest answer" rule
//! [`lcd::scanout`](crate::dev::lcd) states, and for the same reason. Each
//! layer's line is one debug read of the bus, so a capture never moves
//! anything in the machine. [`Panel::generation`] counts completed frames.
//!
//! Row `y`, pixel `x` of the glass is timing position `(AHBP + 1 + x, AVBP +
//! 1 + y)`; a glass larger than the active area shows black outside it, and a
//! smaller one crops it. A disabled or unclocked controller shows black.
//!
//! At each position, bottom up (§32.4.2, Figure 248):
//!
//! 1. `Cs` starts as `BCCR`.
//! 2. For layer 1 then layer 2, `C` is the layer's pixel if the layer is
//!    enabled, the position is inside its window and its frame buffer has
//!    that pixel — otherwise the layer's default colour `DCCR`, which "is
//!    used outside the defined layer window or when a layer is disabled", and
//!    the blend still happens ("The blending is always performed between the
//!    two layers even when a layer is disabled"). A pixel past `CFBLL - 7`
//!    bytes or `CFBLNBR` lines — an underrun — is the default colour too:
//!    what the part shows then is not stated.
//! 3. A pixel is converted to ARGB8888 by bit replication; the L formats
//!    take their colour from the layer's CLUT when `CLUTEN` is set (AL44 at
//!    the replicated address the manual gives, `0x11 × L`). With `CLUTEN`
//!    clear an L pixel is shown as a grey of its luminance — the manual says
//!    only that the CLUT "is only useful" for those formats.
//! 4. Colour keying: with `COLKEN` set, a fetched pixel whose RGB equals
//!    `CKCR` becomes `0x00000000`. The comparison is after the CLUT, as the
//!    manual's own example of keying an L8 layer requires.
//! 5. `BC = BF1 × C + BF2 × Cs`, with `BF1` = `CONSTA` (`100`) or `pixel
//!    alpha × CONSTA` (`110`) and `BF2` = `1 − CONSTA` (`101`) or `1 − pixel
//!    alpha × CONSTA` (`111`), all over 255. Every division truncates, as
//!    the DMA2D's do (`dma2d`), and the sum saturates at 255; the manual's
//!    worked example (`0.94 × 128 + 0.06 × 48 = 123`) comes out at 123. A
//!    reserved factor is taken as the constant-alpha one of its pair.
//!
//! The result is RGB888, which is what the 24 data lines carry. Dithering
//! (`GCR.DEN`) and the polarities are stored and change nothing: no host
//! surface is narrower than eight bits a channel, and nothing samples an
//! edge.
//!
//! # A bus master, and the re-entrancy contract
//!
//! The controller masters the space its object names (`space = mem`) with
//! its own requester id. The register state is one [`Mutex`] at
//! [`LockRank::DEVICE`], never held across a bus access or a wire change:
//! the transfer-error probe runs after the critical section, and the two
//! interrupt lines are driven after that.
//!
//! # The clock gate, and the interrupts
//!
//! `enable` and `reset` are `RCC_APB3ENR.LTDCEN` and `RCC_APB3RSTR.LTDCRST`
//! (bit 3 of each on an H7), as [`gate`] describes them: while the gate is
//! shut the block reads zero, drops writes and its timing generator stands
//! still.
//!
//! `irq` is "LTDC global interrupt" (`LTDC_IRQn`, 88 on an H7): `LIF` or
//! `RRIF` with its enable. `err` is "LTDC global error interrupt"
//! (`LTDC_ER_IRQn`, 89): `FUIF` or `TERRIF` with its enable (Figure 249).
//! `ltdc_li_it`, the line trigger to the MDMA, is not an output here.
//!
//! # Not modelled
//!
//! * Per-pixel fetch timing, the layer FIFOs and an AXI-starved underrun.
//! * Dithering, the polarities, and the register access stalls of Table 273.
//!
//! # Feeding a DSI host
//!
//! On a part with a DSI Host (the F469/F479, RM0386) the controller's output
//! goes to the host instead of to pins. With `bus-dsi` built the device
//! publishes it as
//! [`ExportId::PIXEL_SOURCE`](crate::core::device::ExportId::PIXEL_SOURCE):
//! the active area as the timing registers stand, composed a line at a time
//! by the same debug reads as above, whatever glass `width`/`height` give the
//! controller's own panel. `st.dsi` names it (`ltdc = ltdc`) and streams it
//! or sends it as memory writes.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.ltdc";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes of address space the block decodes: RM0433's memory map
/// gives it 4 KiB.
pub const WINDOW: u64 = 0x1000;

/// "LTDC global interrupt": the line and register-reload interrupts.
pub const IRQ_PIN: &str = "irq";

/// "LTDC global error interrupt": FIFO underrun and transfer error.
pub const ERR_PIN: &str = "err";

/// "No event pending."
const NO_EVENT: u64 = u64::MAX;

/// The glass a board gets when it does not say: 480 × 272.
const DEFAULT_WIDTH: u64 = 480;
const DEFAULT_HEIGHT: u64 = 272;

// ---------------------------------------------------------------------------
// registers (RM0433 §32.7)
// ---------------------------------------------------------------------------

/// `SSCR`: `HSW` 27:16, `VSH` 10:0.
pub const SSCR: u64 = 0x08;
/// `BPCR`: `AHBP` 27:16, `AVBP` 10:0.
pub const BPCR: u64 = 0x0c;
/// `AWCR`: `AAW` 27:16, `AAH` 10:0.
pub const AWCR: u64 = 0x10;
/// `TWCR`: `TOTALW` 27:16, `TOTALH` 10:0.
pub const TWCR: u64 = 0x14;
/// `GCR`.
pub const GCR: u64 = 0x18;
/// `SRCR`.
pub const SRCR: u64 = 0x24;
/// `BCCR`.
pub const BCCR: u64 = 0x2c;
/// `IER`.
pub const IER: u64 = 0x34;
/// `ISR`.
pub const ISR: u64 = 0x38;
/// `ICR`.
pub const ICR: u64 = 0x3c;
/// `LIPCR`.
pub const LIPCR: u64 = 0x40;
/// `CPSR`.
pub const CPSR: u64 = 0x44;
/// `CDSR`.
pub const CDSR: u64 = 0x48;

/// Layer 1's registers start here; layer 2's `LAYER_STRIDE` above.
pub const LAYER1: u64 = 0x84;
/// The distance between the two layers' register files.
pub const LAYER_STRIDE: u64 = 0x80;
/// `LxCR`, from the layer's base.
pub const LCR: u64 = 0x00;
/// `LxWHPCR`.
pub const LWHPCR: u64 = 0x04;
/// `LxWVPCR`.
pub const LWVPCR: u64 = 0x08;
/// `LxCKCR`.
pub const LCKCR: u64 = 0x0c;
/// `LxPFCR`.
pub const LPFCR: u64 = 0x10;
/// `LxCACR`.
pub const LCACR: u64 = 0x14;
/// `LxDCCR`.
pub const LDCCR: u64 = 0x18;
/// `LxBFCR`.
pub const LBFCR: u64 = 0x1c;
/// `LxCFBAR`.
pub const LCFBAR: u64 = 0x28;
/// `LxCFBLR`.
pub const LCFBLR: u64 = 0x2c;
/// `LxCFBLNR`.
pub const LCFBLNR: u64 = 0x30;
/// `LxCLUTWR`.
pub const LCLUTWR: u64 = 0x40;

/// The four timing registers: a twelve-bit field at 27:16 and an eleven-bit
/// one at 10:0.
const TIMING_MASK: u32 = 0x0fff_07ff;
/// `GCR.LTDCEN`.
pub const GCR_LTDCEN: u32 = 1 << 0;
/// `GCR`'s writable bits: the four polarities (31:28), `DEN` (16) and
/// `LTDCEN`.
const GCR_MASK: u32 = 0xf001_0001;
/// `GCR.DRW`/`DGW`/`DBW`, read-only, "These bits return the dither ... bits":
/// two each, from the reset value `0x0000 2220`.
const GCR_DITHER_WIDTHS: u32 = 0x0000_2220;
/// `SRCR.IMR`.
pub const SRCR_IMR: u32 = 1 << 0;
/// `SRCR.VBR`.
pub const SRCR_VBR: u32 = 1 << 1;
/// `ISR.LIF` / `IER.LIE` / `ICR.CLIF`.
pub const ISR_LIF: u32 = 1 << 0;
/// `ISR.FUIF`.
pub const ISR_FUIF: u32 = 1 << 1;
/// `ISR.TERRIF`.
pub const ISR_TERRIF: u32 = 1 << 2;
/// `ISR.RRIF`.
pub const ISR_RRIF: u32 = 1 << 3;
/// Every flag.
const ISR_ALL: u32 = 0xf;
/// What `irq` is made of.
const IRQ_FLAGS: u32 = ISR_LIF | ISR_RRIF;
/// What `err` is made of.
const ERR_FLAGS: u32 = ISR_FUIF | ISR_TERRIF;
/// `CDSR` while the controller is disabled: its reset value.
const CDSR_RESET: u32 = 0x0000_000f;

/// `LxCR.LEN`.
pub const LCR_LEN: u32 = 1 << 0;
/// `LxCR.COLKEN`.
pub const LCR_COLKEN: u32 = 1 << 1;
/// `LxCR.CLUTEN`.
pub const LCR_CLUTEN: u32 = 1 << 4;

/// The pixel formats of `LxPFCR.PF` (§32.7.18).
const PF_ARGB8888: u32 = 0;
const PF_RGB888: u32 = 1;
const PF_RGB565: u32 = 2;
const PF_ARGB1555: u32 = 3;
const PF_ARGB4444: u32 = 4;
const PF_L8: u32 = 5;
const PF_AL44: u32 = 6;
const PF_AL88: u32 = 7;

/// Bytes a pixel of format `pf` takes.
const fn bytes_per_pixel(pf: u32) -> u64 {
    match pf {
        PF_ARGB8888 => 4,
        PF_RGB888 => 3,
        PF_L8 | PF_AL44 => 1,
        _ => 2,
    }
}

/// One layer register's writable bits and reset value, by its offset from
/// the layer's base. `None` for an offset no register sits at.
const fn layer_reg(offset: u64) -> Option<(usize, u32, u32)> {
    // (index into `LayerRegs::words`, mask, reset)
    Some(match offset {
        LCR => (0, 0x0000_0013, 0),
        // The manual's widths: WHSPPOS 27:16, WHSTPOS 11:0; WVSPPOS 26:16,
        // WVSTPOS 10:0.
        LWHPCR => (1, 0x0fff_0fff, 0),
        LWVPCR => (2, 0x07ff_07ff, 0),
        LCKCR => (3, 0x00ff_ffff, 0),
        LPFCR => (4, 0x0000_0007, 0),
        LCACR => (5, 0x0000_00ff, 0x0000_00ff),
        LDCCR => (6, 0xffff_ffff, 0),
        LBFCR => (7, 0x0000_0707, 0x0000_0607),
        LCFBAR => (8, 0xffff_ffff, 0),
        // CFBP 28:16, CFBLL 12:0.
        LCFBLR => (9, 0x1fff_1fff, 0),
        LCFBLNR => (10, 0x0000_07ff, 0),
        _ => return None,
    })
}

/// How many shadowed words a layer has.
const LAYER_WORDS: usize = 11;

/// One set of a layer's shadowed registers, in [`layer_reg`]'s order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct LayerRegs {
    words: [u32; LAYER_WORDS],
}

impl LayerRegs {
    const RESET: LayerRegs = {
        let mut words = [0u32; LAYER_WORDS];
        words[5] = 0xff;
        words[7] = 0x607;
        LayerRegs { words }
    };

    const fn cr(&self) -> u32 {
        self.words[0]
    }
    const fn enabled(&self) -> bool {
        self.cr() & LCR_LEN != 0
    }
    /// The window's first and last pixel, in timing coordinates.
    const fn h_window(&self) -> (u32, u32) {
        (self.words[1] & 0xfff, (self.words[1] >> 16) & 0xfff)
    }
    /// The window's first and last line.
    const fn v_window(&self) -> (u32, u32) {
        (self.words[2] & 0x7ff, (self.words[2] >> 16) & 0x7ff)
    }
    const fn color_key(&self) -> u32 {
        self.words[3]
    }
    const fn pf(&self) -> u32 {
        self.words[4] & 0x7
    }
    const fn consta(&self) -> u32 {
        self.words[5] & 0xff
    }
    const fn default_color(&self) -> u32 {
        self.words[6]
    }
    const fn bf1(&self) -> u32 {
        (self.words[7] >> 8) & 0x7
    }
    const fn bf2(&self) -> u32 {
        self.words[7] & 0x7
    }
    const fn address(&self) -> u32 {
        self.words[8]
    }
    /// `CFBLL - 7`: the bytes fetched for a line.
    const fn line_bytes(&self) -> u64 {
        ((self.words[9] & 0x1fff) as u64).saturating_sub(7)
    }
    const fn pitch(&self) -> u64 {
        ((self.words[9] >> 16) & 0x1fff) as u64
    }
    const fn lines(&self) -> u32 {
        self.words[10] & 0x7ff
    }

    /// The window's size in pixels and lines; zero for one whose stop is
    /// before its start.
    fn window_size(&self) -> (u64, u64) {
        let (x0, x1) = self.h_window();
        let (y0, y1) = self.v_window();
        let w = if x1 >= x0 { u64::from(x1 - x0) + 1 } else { 0 };
        let h = if y1 >= y0 { u64::from(y1 - y0) + 1 } else { 0 };
        (w, h)
    }

    /// Whether the frame buffer is too short for the window: "If it is set
    /// to less bytes than required, a FIFO underrun interrupt is generated".
    fn underruns(&self) -> bool {
        let (w, h) = self.window_size();
        self.line_bytes() < w * bytes_per_pixel(self.pf()) || u64::from(self.lines()) < h
    }
}

/// One layer: its two register sets and its CLUT.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Layer {
    /// What a write lands in.
    shadow: LayerRegs,
    /// What the scan-out and a read see.
    active: LayerRegs,
    /// 256 RGB888 entries. An `Arc` so a capture can take it out of the lock
    /// without copying a kilobyte.
    clut: Arc<[u32; 256]>,
}

impl Layer {
    fn reset() -> Layer {
        Layer {
            shadow: LayerRegs::RESET,
            active: LayerRegs::RESET,
            clut: Arc::new([0; 256]),
        }
    }
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

/// Everything the guest can see or change, and the timing generator.
#[derive(Clone, PartialEq, Eq)]
struct State {
    sscr: u32,
    bpcr: u32,
    awcr: u32,
    twcr: u32,
    /// `GCR`'s writable bits.
    gcr: u32,
    /// `SRCR`: `VBR` while a vertical-blanking reload is pending.
    srcr: u32,
    bccr: u32,
    ier: u32,
    isr: u32,
    lipcr: u32,
    layers: [Layer; 2],
    /// The timing generator's position: pixel and line.
    x: u32,
    y: u32,
    /// Frames completed — vertical blanking reached — since reset.
    frames: u64,
    /// Pixel clocks simulated.
    tick: u64,
}

impl fmt::Debug for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("State")
            .field("gcr", &self.gcr)
            .field("isr", &self.isr)
            .field("x", &self.x)
            .field("y", &self.y)
            .field("frames", &self.frames)
            .field("tick", &self.tick)
            .finish_non_exhaustive()
    }
}

/// The few numbers the timing generator walks by.
#[derive(Debug, Clone, Copy)]
struct Timing {
    /// Pixels a line, `TOTALW + 1`.
    tw: u32,
    /// Lines a frame, `TOTALH + 1`.
    th: u32,
    /// The line `LIF` rises on, if the frame has it.
    lipos: Option<u32>,
    /// The first line of vertical blanking, `AAH + 1`.
    vbl: u32,
    /// The first active line, `AVBP + 1`.
    first: u32,
}

impl Timing {
    /// Pixel clocks from `(x, y)` to the first pixel of line `line`, the
    /// next time the generator gets there — a whole frame if it is there now.
    fn ticks_to_line(&self, x: u32, y: u32, line: u32) -> u64 {
        let tw = u64::from(self.tw);
        let th = u64::from(self.th);
        let lines_between = (u64::from(line) + th - u64::from(y) - 1) % th;
        (tw - u64::from(x)) + lines_between * tw
    }

    fn frame_ticks(&self) -> u64 {
        u64::from(self.tw) * u64::from(self.th)
    }
}

/// What one advance left to be done outside the lock.
#[derive(Debug, Default, Clone, Copy)]
struct Followup {
    /// The first active line was reached with a layer enabled: read the
    /// frame buffers' ends over the bus.
    probe: bool,
}

impl State {
    fn reset(tick: u64) -> State {
        State {
            sscr: 0,
            bpcr: 0,
            awcr: 0,
            twcr: 0,
            gcr: 0,
            srcr: 0,
            bccr: 0,
            ier: 0,
            isr: 0,
            lipcr: 0,
            layers: [Layer::reset(), Layer::reset()],
            x: 0,
            y: 0,
            frames: 0,
            tick,
        }
    }

    const fn running(&self) -> bool {
        self.gcr & GCR_LTDCEN != 0
    }

    fn timing(&self) -> Timing {
        let th = (self.twcr & 0x7ff) + 1;
        let lipos = self.lipcr & 0x7ff;
        Timing {
            tw: ((self.twcr >> 16) & 0xfff) + 1,
            th,
            lipos: (lipos < th).then_some(lipos),
            vbl: ((self.awcr & 0x7ff) + 1) % th,
            first: ((self.bpcr & 0x7ff) + 1) % th,
        }
    }

    /// Where the timing generator stands: walking, or held at the last
    /// pixel of the frame.
    fn position(&self) -> (u32, u32) {
        if self.running() {
            (self.x, self.y)
        } else {
            ((self.twcr >> 16) & 0xfff, self.twcr & 0x7ff)
        }
    }

    fn cdsr(&self) -> u32 {
        if !self.running() {
            return CDSR_RESET;
        }
        let (x, y) = (self.x, self.y);
        let hsw = (self.sscr >> 16) & 0xfff;
        let vsh = self.sscr & 0x7ff;
        let ahbp = (self.bpcr >> 16) & 0xfff;
        let avbp = self.bpcr & 0x7ff;
        let aaw = (self.awcr >> 16) & 0xfff;
        let aah = self.awcr & 0x7ff;
        let vdes = y > avbp && y <= aah;
        let hdes = x > ahbp && x <= aaw;
        u32::from(vdes)
            | (u32::from(hdes) << 1)
            | (u32::from(y <= vsh) << 2)
            | (u32::from(x <= hsw) << 3)
    }

    /// Copy every layer's shadow registers to its active set.
    fn reload(&mut self) {
        for layer in &mut self.layers {
            layer.active = layer.shadow;
        }
    }

    fn any_layer_enabled(&self) -> bool {
        self.layers.iter().any(|l| l.active.enabled())
    }

    /// What happens at the first pixel of line `y`.
    fn line_start(&mut self, y: u32, timing: &Timing, follow: &mut Followup) {
        if y == timing.vbl {
            self.frames = self.frames.wrapping_add(1);
            if self.srcr & SRCR_VBR != 0 {
                self.reload();
                self.srcr &= !SRCR_VBR;
                self.isr |= ISR_RRIF;
            }
        }
        if Some(y) == timing.lipos {
            self.isr |= ISR_LIF;
        }
        if y == timing.first {
            if self
                .layers
                .iter()
                .any(|l| l.active.enabled() && l.active.underruns())
            {
                self.isr |= ISR_FUIF;
            }
            follow.probe |= self.any_layer_enabled();
        }
    }

    /// Walk the timing generator `elapsed` pixel clocks.
    fn run(&mut self, elapsed: u64) -> Followup {
        let mut follow = Followup::default();
        let timing = self.timing();
        // A position the totals no longer hold is the last pixel of the frame.
        if self.x >= timing.tw || self.y >= timing.th {
            self.x = timing.tw - 1;
            self.y = timing.th - 1;
        }
        let mut left = elapsed;
        // Whole frames first: each passes every special line once, and every
        // effect but the frame count is a flag that is already set after the
        // first, so k frames are one frame and a count.
        let frame = timing.frame_ticks();
        if left >= frame {
            let k = left / frame;
            left -= k * frame;
            let before = self.frames;
            for line in [timing.vbl, timing.first].into_iter().chain(timing.lipos) {
                self.line_start(line, &timing, &mut follow);
            }
            // `line_start` counted one frame at the vbl line; make it k.
            self.frames = before.wrapping_add(k);
        }
        loop {
            // The next special line, and how far away it is.
            let mut next: Option<(u64, u32)> = None;
            for line in [timing.vbl, timing.first].into_iter().chain(timing.lipos) {
                let d = timing.ticks_to_line(self.x, self.y, line);
                if next.is_none_or(|(best, _)| d < best) {
                    next = Some((d, line));
                }
            }
            let (distance, line) = next.expect("vbl and first are always lines");
            if left < distance {
                let pos = u64::from(self.x) + left;
                let lines = pos / u64::from(timing.tw);
                self.x = (pos % u64::from(timing.tw)) as u32;
                self.y = ((u64::from(self.y) + lines) % u64::from(timing.th)) as u32;
                return follow;
            }
            left -= distance;
            self.x = 0;
            self.y = line;
            // Every special line that is this line.
            self.line_start(line, &timing, &mut follow);
        }
    }

    /// How many vertical blankings the timing generator passes in its next
    /// `elapsed` pixel clocks: what [`State::run`] would add to `frames`,
    /// worked out without walking. Running is the caller's to check.
    fn frames_within(&self, elapsed: u64) -> u64 {
        let timing = self.timing();
        let (x, y) = if self.x >= timing.tw || self.y >= timing.th {
            (timing.tw - 1, timing.th - 1)
        } else {
            (self.x, self.y)
        };
        // In `1..=frame`: standing on the line's first pixel, it was counted.
        let first = timing.ticks_to_line(x, y, timing.vbl);
        if elapsed < first {
            0
        } else {
            1 + (elapsed - first) / timing.frame_ticks()
        }
    }

    /// The pixel clock the next line with something to do starts on: one
    /// whose interrupt is enabled, the reload pending, or the fetch's first
    /// line while a layer is enabled (see the module docs).
    fn next_event(&self) -> Option<u64> {
        if !self.running() {
            return None;
        }
        let timing = self.timing();
        let (x, y) = if self.x >= timing.tw || self.y >= timing.th {
            (timing.tw - 1, timing.th - 1)
        } else {
            (self.x, self.y)
        };
        let mut lines: Vec<u32> = Vec::with_capacity(3);
        if self.ier & ISR_LIF != 0 {
            lines.extend(timing.lipos);
        }
        if self.srcr & SRCR_VBR != 0 {
            lines.push(timing.vbl);
        }
        if self.any_layer_enabled() {
            // The fetch probes guest memory there (`Followup::probe`), with
            // the error interrupt enabled or not.
            lines.push(timing.first);
        }
        lines
            .into_iter()
            .map(|line| timing.ticks_to_line(x, y, line))
            .min()
            .map(|d| self.tick.saturating_add(d))
    }

    fn irq(&self) -> bool {
        self.isr & self.ier & IRQ_FLAGS != 0
    }

    fn err(&self) -> bool {
        self.isr & self.ier & ERR_FLAGS != 0
    }
}

// ---------------------------------------------------------------------------
// the shared object
// ---------------------------------------------------------------------------

/// The controller's guts, shared between the device and its MMIO region.
struct Shared {
    /// Every register, at `DEVICE` rank. **Never held across a bus access or
    /// a wire change.**
    state: Mutex<State>,
    /// The `irq` and `err` outputs, at `WIRE` rank.
    irq: Mutex<Option<WireSource>>,
    err: Mutex<Option<WireSource>>,
    /// The space the frame buffers are read from, weakly: the machine owns the
    /// space, and the controller's own registers are mapped into it.
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// `RCC_APB3ENR.LTDCEN` and `RCC_APB3RSTR.LTDCRST`.
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish_non_exhaustive(),
            None => s.field("state", &"<in use>").finish_non_exhaustive(),
        }
    }
}

impl Shared {
    fn new() -> Shared {
        Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0)),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            err: Mutex::with_rank(LockRank::WIRE, None),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            gate: ClockGate::new(),
        }
    }

    // -- registers -----------------------------------------------------------

    fn read_register(&self, st: &State, offset: u64) -> u32 {
        match offset {
            SSCR => st.sscr,
            BPCR => st.bpcr,
            AWCR => st.awcr,
            TWCR => st.twcr,
            GCR => st.gcr | GCR_DITHER_WIDTHS,
            SRCR => st.srcr,
            BCCR => st.bccr,
            IER => st.ier,
            ISR => st.isr,
            LIPCR => st.lipcr,
            CPSR => {
                let (x, y) = st.position();
                (x << 16) | (y & 0xffff)
            }
            CDSR => st.cdsr(),
            _ => match layer_of(offset) {
                // "The shadow registers read back the active values."
                Some((layer, reg)) => match layer_reg(reg) {
                    Some((i, _, _)) => st.layers[layer].active.words[i],
                    // `LxCLUTWR` is write-only; the gaps read zero.
                    None => 0,
                },
                None => 0,
            },
        }
    }

    fn write_register(&self, st: &mut State, offset: u64, value: u32) {
        match offset {
            SSCR => st.sscr = value & TIMING_MASK,
            BPCR => st.bpcr = value & TIMING_MASK,
            AWCR => st.awcr = value & TIMING_MASK,
            TWCR => st.twcr = value & TIMING_MASK,
            GCR => {
                let was = st.running();
                st.gcr = value & GCR_MASK;
                if st.running() && !was {
                    // Held at the last pixel of the frame: the next pixel
                    // clock is the first of line 0.
                    st.x = (st.twcr >> 16) & 0xfff;
                    st.y = st.twcr & 0x7ff;
                }
            }
            SRCR => {
                if value & SRCR_IMR != 0 {
                    st.reload();
                }
                // VBR "cannot be cleared through register write once it is
                // set".
                st.srcr |= value & SRCR_VBR;
            }
            BCCR => st.bccr = value & 0x00ff_ffff,
            IER => st.ier = value & ISR_ALL,
            ICR => st.isr &= !(value & ISR_ALL),
            LIPCR => st.lipcr = value & 0x7ff,
            _ => {
                let Some((layer, reg)) = layer_of(offset) else {
                    return;
                };
                if reg == LCLUTWR {
                    let index = (value >> 24) as usize;
                    Arc::make_mut(&mut st.layers[layer].clut)[index] = value & 0x00ff_ffff;
                } else if let Some((i, mask, _)) = layer_reg(reg) {
                    st.layers[layer].shadow.words[i] = value & mask;
                }
            }
        }
    }

    // -- the lazy surface ----------------------------------------------------

    /// Catch up before a guest access. A debug access advances nothing.
    fn sync(&self, attrs: MemAttrs) {
        if attrs.debug {
            return;
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
    }

    /// After an access: tell the scheduler the next event.
    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    fn republish(&self, st: &State) {
        self.tick.store(st.tick, Ordering::Relaxed);
        let next = if self.gate.live() {
            st.next_event()
        } else {
            None
        };
        self.next_event
            .store(next.unwrap_or(NO_EVENT), Ordering::Relaxed);
    }

    /// Frames completed up to where the scheduler last published this
    /// controller's domain, or to where the controller stands if an access
    /// took it further: where a controller caught up at every round's close
    /// would stand, and what it would have counted.
    ///
    /// The count moves at every vertical blanking, which is no event of the
    /// controller's ([`State::next_event`]), so a round's close that passes
    /// the controller by (`Device::quiet_between_events`) leaves `frames`
    /// behind; a host redrawing on a new generation would then see the
    /// picture freeze. Counted forward here instead, by arithmetic and
    /// without moving anything: a reader is never a catch-up. The gate
    /// cannot have moved since the controller last stood anywhere — an edge
    /// catches it up first (`Gated::gate_edge`).
    ///
    /// Takes the handle's lock, the slot's and then the state's, one at a
    /// time: call it with no lock of the caller's held at `LEAF`.
    fn frames_now(&self) -> u64 {
        let present = self.lazy.handle().map(|h| h.present_tick());
        let st = self.state.lock();
        match present {
            Some(present) if present > st.tick && self.gate.live() && st.running() => {
                st.frames.wrapping_add(st.frames_within(present - st.tick))
            }
            _ => st.frames,
        }
    }

    /// Simulate forward to `tick`.
    fn advance_to(&self, tick: u64) {
        let follow = {
            let mut st = self.state.lock();
            if tick <= st.tick {
                return;
            }
            let elapsed = tick - st.tick;
            st.tick = tick;
            let follow = if self.gate.live() && st.running() {
                st.run(elapsed)
            } else {
                Followup::default()
            };
            self.republish(&st);
            follow
        };
        if follow.probe {
            self.probe();
        }
        self.refresh_irqs();
    }

    /// Read the first byte of each enabled layer's first and last line, as
    /// the controller's own fetch would, and raise `TERRIF` on a bus error.
    /// Called with no lock of this device held.
    fn probe(&self) {
        let Some((bus, requester)) = self.bus() else {
            return;
        };
        let layers = {
            let st = self.state.lock();
            [st.layers[0].active, st.layers[1].active]
        };
        let attrs = MemAttrs {
            requester,
            ..MemAttrs::DEFAULT
        };
        let mut failed = false;
        for layer in layers.iter().filter(|l| l.enabled()) {
            let (_, h) = layer.window_size();
            let last = h.min(u64::from(layer.lines())).saturating_sub(1);
            let base = u64::from(layer.address());
            for at in [base, base.wrapping_add(last.wrapping_mul(layer.pitch()))] {
                let at = at & 0xffff_ffff;
                if bus.read(at, Width::U8, attrs).is_err() {
                    failed = true;
                }
            }
        }
        if failed {
            self.state.lock().isr |= ISR_TERRIF;
        }
    }

    // -- the interrupts ------------------------------------------------------

    fn refresh_irqs(&self) {
        let (irq, err) = {
            let st = self.state.lock();
            (st.irq(), st.err())
        };
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(irq));
        }
        let source = self.err.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(err));
        }
    }

    fn bus(&self) -> Option<(Arc<AddressSpace>, RequesterId)> {
        let handle = self.bus.lock().clone()?;
        Some((handle.0.upgrade()?, handle.1))
    }

    /// Put the block back to its reset values, keeping its place in time.
    fn reset_state(&self) {
        {
            let mut st = self.state.lock();
            *st = State::reset(st.tick);
            self.republish(&st);
        }
        self.refresh_irqs();
    }
}

/// Which layer `offset` falls in, and its offset from that layer's base.
const fn layer_of(offset: u64) -> Option<(usize, u64)> {
    if offset >= LAYER1 && offset < LAYER1 + LAYER_STRIDE {
        Some((0, offset - LAYER1))
    } else if offset >= LAYER1 + LAYER_STRIDE && offset < LAYER1 + 2 * LAYER_STRIDE {
        Some((1, offset - LAYER1 - LAYER_STRIDE))
    } else {
        None
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// Either level about to move: the pixel clocks before the edge are
    /// counted by the level they had, and a reset moves the next event
    /// (`Gated::gate_edge`).
    fn gate_edge(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn gate_reset(&self) {
        // `RCC_APB3RSTR.LTDCRST`: "It resets the three clock domains."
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

/// The register block, as something an address space dispatches to.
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
            // No `LTDCEN` in the RCC: the block reads zero ([`gate`]).
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        self.shared.sync(attrs);
        let value = {
            let st = self.shared.state.lock();
            self.shared.read_register(&st, offset & !3)
        };
        let bytes = value.to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `GCR` would start the panel and one to `ICR`
            // would drop a flag the guest has not seen: refused.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            return Ok(());
        }
        self.shared.sync(attrs);
        {
            let mut st = self.shared.state.lock();
            self.shared
                .write_register(&mut st, offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
            self.shared.republish(&st);
        }
        self.shared.refresh_irqs();
        Ok(())
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let res = self.read_access(offset, dst, attrs);
        self.shared.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let res = self.write_access(offset, src, attrs);
        self.shared.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// pixels
// ---------------------------------------------------------------------------

/// Widen a `bits`-wide component to eight bits by bit replication: "The
/// selected bit range is concatenated multiple times until it is longer than
/// 8 bits. Of the resulting vector, the 8 MSB bits are chosen."
const fn widen(value: u32, bits: u32) -> u32 {
    let mut out = 0u32;
    let mut have = 0u32;
    while have < 8 {
        out = (out << bits) | value;
        have += bits;
    }
    (out >> (have - 8)) & 0xff
}

/// One raw pixel of format `pf` (`bytes` at least its size) as ARGB8888.
fn convert(pf: u32, bytes: &[u8], clut: Option<&[u32; 256]>) -> u32 {
    let argb = |a: u32, r: u32, g: u32, b: u32| (a << 24) | (r << 16) | (g << 8) | b;
    let lum = |a: u32, index: u32, l: u32| match clut {
        Some(table) => (a << 24) | table[index as usize],
        None => argb(a, l, l, l),
    };
    match pf {
        PF_ARGB8888 => u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]),
        PF_RGB888 => argb(
            0xff,
            u32::from(bytes[2]),
            u32::from(bytes[1]),
            u32::from(bytes[0]),
        ),
        PF_RGB565 => {
            let v = u32::from(u16::from_le_bytes([bytes[0], bytes[1]]));
            argb(
                0xff,
                widen(v >> 11, 5),
                widen((v >> 5) & 0x3f, 6),
                widen(v & 0x1f, 5),
            )
        }
        PF_ARGB1555 => {
            let v = u32::from(u16::from_le_bytes([bytes[0], bytes[1]]));
            argb(
                widen(v >> 15, 1),
                widen((v >> 10) & 0x1f, 5),
                widen((v >> 5) & 0x1f, 5),
                widen(v & 0x1f, 5),
            )
        }
        PF_ARGB4444 => {
            let v = u32::from(u16::from_le_bytes([bytes[0], bytes[1]]));
            argb(
                widen(v >> 12, 4),
                widen((v >> 8) & 0xf, 4),
                widen((v >> 4) & 0xf, 4),
                widen(v & 0xf, 4),
            )
        }
        PF_L8 => {
            let l = u32::from(bytes[0]);
            lum(0xff, l, l)
        }
        PF_AL44 => {
            let a = widen(u32::from(bytes[0]) >> 4, 4);
            let l = widen(u32::from(bytes[0]) & 0xf, 4);
            // "L1, at address 0x11": the replicated nibble is the address.
            lum(a, l, l)
        }
        // AL88: L at the lower address, A above it.
        PF_AL88 => {
            let l = u32::from(bytes[0]);
            lum(u32::from(bytes[1]), l, l)
        }
        // `PF` is three bits and all eight are above.
        _ => 0,
    }
}

/// `BC = BF1 × C + BF2 × Cs` for one layer over what is beneath it.
fn blend(c: u32, cs: [u32; 3], layer: &LayerRegs) -> [u32; 3] {
    let ca = layer.consta();
    let pa_ca = (c >> 24) * ca / 255;
    let f1 = if layer.bf1() == 0b110 { pa_ca } else { ca };
    let f2 = if layer.bf2() == 0b111 {
        255 - pa_ca
    } else {
        255 - ca
    };
    let channel =
        |shift: u32, under: u32| ((f1 * ((c >> shift) & 0xff) + f2 * under) / 255).min(255);
    [channel(16, cs[0]), channel(8, cs[1]), channel(0, cs[2])]
}

/// What a capture copies out of the lock.
struct Frame {
    ahbp: u32,
    avbp: u32,
    active_w: u32,
    active_h: u32,
    bccr: u32,
    layers: [(LayerRegs, Arc<[u32; 256]>); 2],
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32 LTDC.
#[derive(Debug)]
pub struct Ltdc {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The glass: what the panel shows.
    width: u32,
    height: u32,
}

impl Ltdc {
    /// Validate `props` and build the controller.
    ///
    /// * `width`, `height` — the panel's glass, in pixels (default 480 ×
    ///   272). The active area the guest programs is shown in its top-left
    ///   corner.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or one this
    /// class does not know was given; [`Error::Config`] for a zero or
    /// impossible geometry.
    pub fn new(props: &Props) -> Result<Ltdc> {
        let mut r = props.reader();
        let width: u64 = r.or("width", DEFAULT_WIDTH)?;
        let height: u64 = r.or("height", DEFAULT_HEIGHT)?;
        r.finish()?;
        // The timing registers' widest fields: twelve bits across, eleven
        // down.
        if width == 0 || height == 0 || width > 4096 || height > 2048 {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: format!(
                    "the panel is {width}x{height}; the controller drives 1 to 4096 pixels \
                     across and 1 to 2048 lines"
                ),
            });
        }
        Ok(Ltdc::with_glass(width as u32, height as u32))
    }

    /// Build one with a `width` × `height` panel — the route a test takes.
    #[must_use]
    pub fn with_glass(width: u32, height: u32) -> Ltdc {
        let shared = Arc::new(Shared::new());
        let region = Arc::new(Region::io(
            "ltdc",
            WINDOW,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Ltdc {
            shared,
            region,
            width: width.max(1),
            height: height.max(1),
        }
    }

    /// Point the controller at the space its frame buffers are in.
    ///
    /// Normally done by [`Instance::bind`] from the object's `space =`
    /// property; a test that builds its own space calls this.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some((Arc::downgrade(space), requester));
    }

    /// Frames completed — vertical blanking reached — since reset.
    #[must_use]
    pub fn frames(&self) -> u64 {
        self.shared.frames_now()
    }

    /// One frame in pixel clocks, as the timing registers stand:
    /// `(TOTALW + 1) × (TOTALH + 1)`.
    #[must_use]
    pub fn frame_ticks(&self) -> u64 {
        self.shared.state.lock().timing().frame_ticks()
    }

    /// Compose row `y` of the glass into `dst`. See the module docs.
    fn compose_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        compose(&self.shared, self.width, self.height, y, dst);
    }
}

impl Shared {
    /// The registers and CLUTs a capture needs, or `None` for a black screen.
    fn frame(&self) -> Option<Frame> {
        if !self.gate.live() {
            return None;
        }
        let st = self.state.lock();
        if !st.running() {
            return None;
        }
        let ahbp = (st.bpcr >> 16) & 0xfff;
        let avbp = st.bpcr & 0x7ff;
        let aaw = (st.awcr >> 16) & 0xfff;
        let aah = st.awcr & 0x7ff;
        Some(Frame {
            ahbp,
            avbp,
            active_w: aaw.saturating_sub(ahbp),
            active_h: aah.saturating_sub(avbp),
            bccr: st.bccr,
            layers: [
                (st.layers[0].active, Arc::clone(&st.layers[0].clut)),
                (st.layers[1].active, Arc::clone(&st.layers[1].clut)),
            ],
        })
    }
}

/// Compose row `y` of a `width` × `height` glass into `dst`: the active area
/// in its top-left corner, black elsewhere. See the module docs.
fn compose(shared: &Shared, width: u32, height: u32, y: u32, dst: &mut [[u8; 3]]) {
    for pixel in dst.iter_mut() {
        *pixel = [0, 0, 0];
    }
    if y >= height {
        return;
    }
    let Some(frame) = shared.frame() else {
        return;
    };
    if y >= frame.active_h {
        return;
    }
    let row_y = frame.avbp + 1 + y;
    let count = (dst.len() as u32).min(width).min(frame.active_w) as usize;
    let bus = shared.bus();

    // Each layer's line: one debug read, or nothing to fetch.
    let lines: Vec<Option<Vec<u8>>> = frame
        .layers
        .iter()
        .map(|(layer, _)| fetch_line(bus.as_ref(), layer, row_y))
        .collect();

    let bg = [
        (frame.bccr >> 16) & 0xff,
        (frame.bccr >> 8) & 0xff,
        frame.bccr & 0xff,
    ];
    for (i, out) in dst.iter_mut().take(count).enumerate() {
        let x = frame.ahbp + 1 + i as u32;
        let mut cs = bg;
        for ((layer, clut), line) in frame.layers.iter().zip(&lines) {
            let c = layer_pixel(layer, clut, line.as_deref(), x);
            cs = blend(c, cs, layer);
        }
        *out = [cs[0] as u8, cs[1] as u8, cs[2] as u8];
    }
}

/// The controller's output as a DSI host takes it: the active area, whatever
/// glass the board gave the controller itself. Published as
/// [`ExportId::PIXEL_SOURCE`](crate::core::device::ExportId::PIXEL_SOURCE).
#[cfg(feature = "bus-dsi")]
#[derive(Debug)]
struct Output {
    shared: Arc<Shared>,
}

#[cfg(feature = "bus-dsi")]
impl crate::bus::dsi::PixelSource for Output {
    fn active_size(&self) -> (u32, u32) {
        self.shared
            .frame()
            .map_or((0, 0), |f| (f.active_w, f.active_h))
    }

    fn generation(&self) -> u64 {
        self.shared.frames_now()
    }

    fn read_line(&self, y: u32, dst: &mut [[u8; 3]]) {
        compose(&self.shared, u32::MAX, u32::MAX, y, dst);
    }
}

/// The bytes of `layer`'s frame-buffer line for timing line `y`, if the layer
/// is enabled, the line is in its window and in its frame buffer, and the bus
/// gives them.
fn fetch_line(
    bus: Option<&(Arc<AddressSpace>, RequesterId)>,
    layer: &LayerRegs,
    y: u32,
) -> Option<Vec<u8>> {
    let (bus, requester) = bus?;
    if !layer.enabled() {
        return None;
    }
    let (y0, y1) = layer.v_window();
    if y < y0 || y > y1 || y - y0 >= layer.lines() {
        return None;
    }
    let (w, _) = layer.window_size();
    let len = layer.line_bytes().min(w * bytes_per_pixel(layer.pf()));
    let at = u64::from(layer.address()).wrapping_add(u64::from(y - y0).wrapping_mul(layer.pitch()))
        & 0xffff_ffff;
    let mut line = vec![0u8; len as usize];
    let attrs = MemAttrs {
        requester: *requester,
        debug: true,
        ..MemAttrs::DEFAULT
    };
    bus.read_bytes(at, &mut line, attrs).ok()?;
    Some(line)
}

/// Layer `layer`'s colour at timing pixel `x` of a line whose frame-buffer
/// bytes are `line` — the default colour where the layer has no pixel.
fn layer_pixel(layer: &LayerRegs, clut: &[u32; 256], line: Option<&[u8]>, x: u32) -> u32 {
    let (x0, x1) = layer.h_window();
    let Some(line) = line else {
        return layer.default_color();
    };
    if x < x0 || x > x1 {
        return layer.default_color();
    }
    let bpp = bytes_per_pixel(layer.pf()) as usize;
    let at = (x - x0) as usize * bpp;
    let Some(bytes) = line.get(at..at + bpp) else {
        // Past the line length: an underrun.
        return layer.default_color();
    };
    let table = (layer.cr() & LCR_CLUTEN != 0).then_some(clut);
    let c = convert(layer.pf(), bytes, table);
    if layer.cr() & LCR_COLKEN != 0 && c & 0x00ff_ffff == layer.color_key() {
        return 0;
    }
    c
}

impl Panel for Ltdc {
    fn geometry(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    fn generation(&self) -> u64 {
        self.frames()
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        self.compose_row(y, dst);
    }
}

impl Device for Ltdc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `bind` takes the space and a `map` statement places
        // the register block.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_state();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.shared.state.lock().clone();
        for word in [
            st.sscr, st.bpcr, st.awcr, st.twcr, st.gcr, st.srcr, st.bccr, st.ier, st.isr, st.lipcr,
        ] {
            w.write_u32(word)?;
        }
        for layer in &st.layers {
            for word in layer.shadow.words.iter().chain(&layer.active.words) {
                w.write_u32(*word)?;
            }
            for entry in layer.clut.iter() {
                w.write_u32(*entry)?;
            }
        }
        w.write_u32(st.x)?;
        w.write_u32(st.y)?;
        w.write_u64(st.frames)?;
        w.write_u64(st.tick)
        // The wires, the bus and the gate are wiring, not chip state. The
        // frame buffers are guest memory, saved by whatever owns them.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::reset(0);
        for slot in [
            &mut st.sscr,
            &mut st.bpcr,
            &mut st.awcr,
            &mut st.twcr,
            &mut st.gcr,
            &mut st.srcr,
            &mut st.bccr,
            &mut st.ier,
            &mut st.isr,
            &mut st.lipcr,
        ] {
            *slot = r.read_u32()?;
        }
        // Bytes from outside: nothing a guest could not have written.
        st.sscr &= TIMING_MASK;
        st.bpcr &= TIMING_MASK;
        st.awcr &= TIMING_MASK;
        st.twcr &= TIMING_MASK;
        st.gcr &= GCR_MASK;
        st.srcr &= SRCR_VBR;
        st.bccr &= 0x00ff_ffff;
        st.ier &= ISR_ALL;
        st.isr &= ISR_ALL;
        st.lipcr &= 0x7ff;
        for layer in &mut st.layers {
            for set in [&mut layer.shadow, &mut layer.active] {
                for (i, word) in set.words.iter_mut().enumerate() {
                    *word = r.read_u32()? & LAYER_MASKS[i];
                }
            }
            let mut table = [0u32; 256];
            for entry in &mut table {
                *entry = r.read_u32()? & 0x00ff_ffff;
            }
            layer.clut = Arc::new(table);
        }
        st.x = r.read_u32()?;
        st.y = r.read_u32()?;
        st.frames = r.read_u64()?;
        st.tick = r.read_u64()?;
        {
            let mut held = self.shared.state.lock();
            *held = st;
            self.shared.republish(&held);
        }
        self.shared.refresh_irqs();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let slot = match port {
            IRQ_PIN => &self.shared.irq,
            ERR_PIN => &self.shared.err,
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "a `{CLASS_NAME}` drives two pins, `{IRQ_PIN}` and `{ERR_PIN}`"
                    ),
                });
            }
        };
        *slot.lock() = Some(source);
        self.shared.refresh_irqs();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN || port == ERR_PIN {
            self.shared.refresh_irqs();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn is_lazy(&self) -> bool {
        // The timing generator runs on the pixel clock, and the scheduler
        // owns time.
        true
    }

    #[cfg(feature = "bus-dsi")]
    fn export(&self, which: crate::core::device::ExportId) -> Option<crate::core::device::Export> {
        // The output a DSI host streams or sends as memory writes.
        (which == crate::core::device::ExportId::PIXEL_SOURCE).then(|| {
            let port = crate::bus::dsi::SourcePort(Arc::new(Output {
                shared: Arc::clone(&self.shared),
            }));
            crate::core::device::Export::Opaque(
                Arc::new(port) as Arc<dyn core::any::Any + Send + Sync>
            )
        })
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

    /// Yes (#219). The events are the lines with something to do — an
    /// enabled `LIF`, a pending reload, the fetch's first line while a layer
    /// is enabled ([`State::next_event`]) — and short of them a catch-up
    /// walks the position, counts frames and sets flags whose interrupt is
    /// off, all of which a register access catches it up to read, and
    /// re-drives `irq` and `err` to the levels they had. The fetch's read of
    /// guest memory happens only on its own line, an event, however the walk
    /// is cut; the frame count a host or a DSI panel reads is counted forward
    /// to the present ([`Shared::frames_now`]); the picture is composed from
    /// registers that move only through accesses and the reload, an event.
    /// The event moves only through a register access (caught up and settled
    /// through the link) or a gate edge (caught up and noted first,
    /// `Gated::gate_edge`, then said so).
    fn quiet_between_events(&self) -> bool {
        true
    }
}

/// Every layer register's writable bits, in [`layer_reg`]'s order.
const LAYER_MASKS: [u32; LAYER_WORDS] = {
    let offsets = [
        LCR, LWHPCR, LWVPCR, LCKCR, LPFCR, LCACR, LDCCR, LBFCR, LCFBAR, LCFBLR, LCFBLNR,
    ];
    let mut masks = [0u32; LAYER_WORDS];
    let mut i = 0;
    while i < LAYER_WORDS {
        masks[i] = match layer_reg(offsets[i]) {
            Some((_, mask, _)) => mask,
            None => 0,
        };
        i += 1;
    }
    masks
};

/// The machine layer's half: the controller is a bus master.
impl Instance for Ltdc {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the LTDC reads its layers' frame buffers over the bus: add `space = ...` to \
                 the object that declares it",
            ),
        })?;
        self.attach_bus(space, ctx.requester());
        Ok(())
    }
}

/// The `st.ltdc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 LTDC (LCD-TFT display controller): two blended layers of guest memory \
              scanned out to a parallel-RGB panel on the pixel clock (RM0433 §32)",
    properties: &[
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the panel's width in pixels (default 480)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "the panel's height in pixels (default 272)",
        },
    ],
    construct: |props| Ok(Box::new(Ltdc::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static LTDC_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(Ltdc::new(props)?);
        Ok(Built {
            instance: Arc::clone(&device) as Arc<dyn Instance>,
            panel: device as Arc<dyn Panel>,
        })
    },
};

/// The LTDC's [`DisplayHook`](crate::host::display::DisplayHook): its
/// panel, captured into the one panel table the display family's hook reads.
pub const DISPLAY_HOOK: crate::host::display::DisplayHook = crate::host::display::DisplayHook::new(
    "panel.stm32-ltdc",
    crate::host::display::DisplayHook::PANEL,
    install_panel,
    crate::dev::lcd::panel_display::capture::take_hook,
);

/// [`DISPLAY_HOOK`]'s `install`.
fn install_panel(options: &mut crate::machine::BuildOptions) -> Result<()> {
    crate::dev::lcd::panel_display::capture::install_classes(options, &[LTDC_PANEL])
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ltdc::new(props)?)))
}

/// What the validator should know about `st.ltdc`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, 4096))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, 2048))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(ERR_PIN, PortDir::Out);
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
