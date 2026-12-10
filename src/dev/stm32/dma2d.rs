//! ST's DMA2D, the Chrom-ART accelerator: a 2D blitter that masters the bus.
//!
//! # Sources
//!
//! * ST **RM0090** (STM32F405/415, F407/417, F427/437, F429/439) §11 — the
//!   block as the F42x/F43x has it, which is the `"f4"` variant and the
//!   default: the four modes of `CR.MODE` (§11.3.4 and the `CR` description
//!   in §11.5), the input colour modes and their data order in memory
//!   (§11.3.4), the alpha modes of `xGPFCCR.AM`, the CLUT and its automatic
//!   load through `xGPFCCR.START` (§11.3.5), the blender's equations
//!   (§11.3.6), the output pixel format converter (§11.3.7), the AHB dead
//!   time of `AMTCR` (§11.3.9), start/suspend/abort (§11.3.12), the line
//!   watermark, the configuration errors and the interrupts (§11.4), and the
//!   register map (§11.5).
//! * ST **RM0385** (STM32F75x/74x), the DMA2D chapter — the `"f7"` variant:
//!   `AI` and `RBS` in `FGPFCCR`, `BGPFCCR` and `OPFCCR`.
//! * ST **RM0456** (STM32U5), the DMA2D chapter — the `"u5"` variant: on top
//!   of the F7's bits, a three-bit `CR.MODE` with the two fixed-colour
//!   blending modes, `CR.LOM` (line offsets in bytes rather than pixels),
//!   sixteen-bit line offsets, and `OPFCCR.SB`.
//! * ST **RM0399** (STM32H745/755/747/757), the DMA2D chapter — the `"h7"`
//!   variant: the U5's block plus the **YCbCr foreground** of §19.3.14
//!   (`FGPFCCR.CM = 1011` and `CSS`, §19.5.8) and its configuration errors
//!   (§19.3.13). The U5F9/U5G9's block is the same: `stm32u5g9xx.h` has
//!   `DMA2D_FGPFCCR_CSS` where `stm32u585xx.h` does not.
//! * ITU-T **T.871** (JFIF) §7 for the YCbCr-to-RGB coefficients, which the
//!   manual does not give.
//! * ST's CMSIS device headers `stm32f427xx.h`, `stm32u585xx.h`,
//!   `stm32h747xx.h` and `stm32u5g9xx.h` for every register offset, bit
//!   position and field width, checked against the manuals.
//!
//! **No emulator source of any licence was consulted, and no driver, HAL or
//! LL source either** (`CLAUDE.md`, provenance). In particular this is not
//! derived from wltemu's stop-gap model.
//!
//! # The register block
//!
//! `0xC00` bytes: twenty registers from `CR` at `+0x00` to `AMTCR` at
//! `+0x4C`, the foreground CLUT's 256 words at `+0x400` and the background
//! CLUT's at `+0x800` (RM0090 §11.5). Everything is a word access.
//!
//! RM0090 §11.5 makes the configuration registers writable only while no
//! transfer is in progress; once one has started they are read-only. So
//! while `CR.START` reads one, a write reaches only `CR`'s `SUSP`, `ABORT`
//! and six interrupt enables, `IFCR`, and the CLUTs.
//! A CLUT load locks only its own layer's `xGPFCCR` and `xGCMAR`, because a
//! firmware loads the CLUT and programs the transfer that will use it in the
//! same breath.
//!
//! # The modes
//!
//! | `MODE` | | reads | writes |
//! | --- | --- | --- | --- |
//! | `00` | memory-to-memory | FG, raw | FG's format, unchanged |
//! | `01` | memory-to-memory with PFC | FG, converted | the output format |
//! | `10` | memory-to-memory with blending | FG and BG, converted and blended | the output format |
//! | `11` | register-to-memory | — | `OCOLR`, already in the output format |
//! | `100` (U5) | blending, fixed foreground | BG | FG is `FGCOLR` with `FGPFCCR.ALPHA` |
//! | `101` (U5) | blending, fixed background | FG | BG is `BGCOLR` with `BGPFCCR.ALPHA` |
//!
//! Every input colour mode of `xGPFCCR.CM` is converted: ARGB8888, RGB888,
//! RGB565, ARGB1555, ARGB4444, L8, AL44, AL88, L4, A8 and A4, and on the
//! `"h7"` variant the foreground's YCbCr (below). Every output
//! mode of `OPFCCR.CM` is produced: ARGB8888, RGB888, RGB565, ARGB1555 and
//! ARGB4444.
//!
//! ## The data order in memory
//!
//! Pixel 0 is at the lowest address and, inside a byte or a word, in the
//! least significant bits, for every format — RM0090 §11.3.4's data-order
//! table. For the two four-bit formats that means **pixel 0 is the low
//! nibble** (`L0` in bits 3:0 of the byte, `L1` in bits 7:4), and A4 the same.
//! RGB888 is three bytes, blue first. AL44 is alpha in the high nibble and
//! the CLUT index in the low one; AL88 is alpha in the high byte.
//!
//! ## The pixel format converter
//!
//! A component narrower than eight bits is widened by **copying its top bits
//! into the vacated low bits** (`R8 = R5 << 3 | R5 >> 2`), so that full scale
//! stays full scale; ARGB1555's one alpha bit is 0x00 or 0xFF. Then, in
//! order: `AI` inverts the alpha (F7, U5), `AM` applies — `00` leaves it,
//! `01` replaces it with `ALPHA`, `10` multiplies it by `ALPHA`, and the
//! reserved `11` leaves it — and `RBS` swaps red and blue (F7, U5). A8 and A4
//! take their colour from `xGCOLR`; the L and AL formats take theirs from the
//! layer's CLUT, whose alpha is used for L4/L8 only when `CCM` says the CLUT
//! is ARGB8888 (an RGB888 CLUT has none, so the alpha is 0xFF).
//!
//! The output converter drops the low bits of each component — RM0090
//! §11.3.7 — after `OPFCCR.AI` and `RBS`.
//!
//! ## YCbCr (the `"h7"` variant)
//!
//! RM0399 §19.3.14: with `FGPFCCR.CM = 1011` the foreground is the JPEG
//! codec's output, eight-bit samples in 64-byte 8 × 8 blocks, grouped into
//! MCUs as `FGPFCCR.CSS` says (Table 148):
//!
//! | `CSS` | sampling | MCU | blocks, in memory order |
//! | --- | --- | --- | --- |
//! | `00` | 4:4:4 | 8 × 8 | `Y Cb Cr` |
//! | `01` | 4:2:2 | 16 × 8 | `Y1 Y2 Cb12 Cr12` |
//! | `10` | 4:2:0 | 16 × 16 | `Y1 Y2 Y3 Y4 Cb1234 Cr1234` |
//!
//! The Y blocks of an MCU go left to right, then top to bottom; each block
//! is in raster order; a chroma block covers the whole MCU, one sample for
//! each two pixels across (4:2:2, 4:2:0) and each two lines down (4:2:0).
//! The MCUs follow one another left to right along a row of the image
//! `PL + LO` pixels wide — `LO` counted in pixels here, `LOM` or not — and
//! the rows top to bottom, which is how the codec writes them.
//!
//! The conversion is JFIF's (T.871 §7: full-range BT.601),
//!
//! ```text
//!   R = Y + 1.402 (Cr − 128)
//!   G = Y − 0.344136 (Cb − 128) − 0.714136 (Cr − 128)
//!   B = Y + 1.772 (Cb − 128)
//! ```
//!
//! exactly, in integers: the coefficients are six-place decimals, so each
//! component is worked out in millionths, rounded to the nearest integer
//! (half up) and clamped to 0-255; no float is involved. The pixel's alpha is 0xFF, and then `AI`, `AM` and `RBS` apply
//! as for any other mode. A pixel costs what any other foreground pixel
//! does; its three byte reads are not counted apart.
//!
//! ## Blending, and the rounding chosen
//!
//! RM0090 §11.3.6 gives the blender as
//!
//! ```text
//!   αMult = αFG · αBG / 255
//!   αOUT  = αFG + αBG − αMult
//!   COUT  = (CFG · αFG + CBG · αBG − CBG · αMult) / αOUT      C ∈ {R, G, B}
//! ```
//!
//! Every division here is an **integer division that truncates**, the two
//! equations being written without a rounding term; the multiplication of
//! `AM = 10` is the same `α · ALPHA / 255`, truncated. Truncating `αMult`
//! never takes `αOUT` above 255 (`αFG + αBG − 255` is an integer and the
//! exact product is never below it), and `COUT` is a weighted mean of two
//! eight-bit values, so nothing saturates. `αOUT = 0` — both layers fully
//! transparent — gives a zero colour rather than a division by zero. The
//! silicon may round differently by one LSB; nothing in the manual says how,
//! and an integer rule the same on every host is what determinism needs.
//!
//! # A transfer takes time
//!
//! The device is **lazily advanced** on its own clock domain, which a board
//! sets to the AHB clock. One tick is one AHB cycle, and a pixel costs one
//! tick per memory access it makes — one for register-to-memory, two for
//! memory-to-memory with or without conversion and for the U5's fixed-colour
//! blends, three for a blend — with `AMTCR.DT` dead cycles added to each
//! access while `AMTCR.EN` is set (RM0090 §11.3.9: the dead time is inserted
//! between two consecutive accesses on the AHB master port). A CLUT entry
//! costs one access. That is a documented rate, not a claim about the part's
//! FIFOs: the silicon reads whole words and bursts, which this does not try
//! to reproduce.
//!
//! The transfer's end, the end of the watermarked line and the end of a CLUT
//! load are the device's events: the scheduler's rounds end on them, so
//! `TCIF`, `TWIF` and `CTCIF` rise on their own tick and the interrupt with
//! them. Between events the pixels are made whenever the device is caught up
//! — at every round's close, and before any access to its registers — so a
//! core that polls `ISR` sees a transfer progress at the rate above.
//!
//! * **`SUSP`** stops the clock the transfer is counted on; clearing it
//!   resumes from the pixel it stopped at.
//! * **`ABORT`** ends a transfer or a CLUT load where it stands: `START` and
//!   the CLUT `START` bits clear, no flag is raised, the pixels already
//!   written stay written, and `ABORT` itself reads zero once it has acted.
//! * **`LWR`**: `TWIF` rises when the last pixel of line `LW` — counting from
//!   zero — has been written. An `LW` at or past `NL` never fires. `LWR`
//!   resets to zero, so a transfer that never set it raises `TWIF` at the end
//!   of its first line; with `TWIE` clear that is a flag nobody reads.
//! * A **bus fault** on any access sets `TEIF` and ends the transfer (or the
//!   CLUT load) at that pixel.
//!
//! With several things to do — a CLUT load for each layer and a transfer —
//! they run in that order: foreground CLUT, background CLUT, then the
//! transfer, so a `CR.START` written while a CLUT load is still running waits
//! for it.
//!
//! # Configuration errors
//!
//! `CEIF` rises and the transfer does not start when `CR.START` is written
//! with (RM0090 §11.4, and the same list in RM0385 and RM0456):
//!
//! * `NLR.NL` or `NLR.PL` zero;
//! * for every mode that reads the foreground: a reserved `FGPFCCR.CM`, an
//!   `FGMAR` not aligned for that format, or — for L4/A4 — an odd `PL` or an
//!   odd `FGOR` (the next line would start mid-byte);
//! * the same of the background for the modes that read it;
//! * for every mode but memory-to-memory: a reserved `OPFCCR.CM` or an `OMAR`
//!   not aligned for it;
//! * a reserved `MODE` (the U5's `110` and `111`);
//! * on the `"h7"` variant, a YCbCr foreground (RM0399 §19.3.13) in
//!   memory-to-memory mode, with the reserved `CSS = 11`, or with `PL + LO`
//!   not a multiple of the MCU's width: eight pixels for 4:4:4, sixteen for
//!   4:2:2 and 4:2:0. YCbCr is the foreground's only: in `BGPFCCR`, or on
//!   another variant, `1011` is a reserved mode like any other.
//!
//! And when `xGPFCCR.START` is written for a CLUT load whose `xGCMAR` is not
//! word-aligned while `CCM` says ARGB8888, or — `"h7"` — for a CLUT load
//! with `FGPFCCR.CM` YCbCr. `CAEIF` rises when the CPU reads or
//! writes a CLUT while that CLUT is being loaded; the read returns zero and
//! the write is lost.
//!
//! The alignment a format needs is its pixel size: four bytes for ARGB8888,
//! two for the sixteen-bit formats, one for everything else including RGB888.
//!
//! # A bus master, and the re-entrancy contract
//!
//! The accelerator masters the space its object names (`space = dmabus`),
//! with its own requester id, exactly as `st.dma` does — and so an F4's CCM,
//! which no master on the bus matrix reaches, is out of its reach too. The
//! register state is one [`Mutex`] at [`LockRank::DEVICE`]: taken to plan a
//! batch of pixels and released, the batch is made over the bus with nothing
//! held, and the lock is taken again to commit it. The interrupt is driven
//! after that, with nothing held.
//!
//! # TrustZone
//!
//! On an STM32U5 with `TZEN = 1` the DMA2D is a securable master that is not
//! TrustZone-aware: its accesses are Secure exactly when
//! `GTZC1_TZSC_SECCFGR3.DMA2DSEC` is set and privileged when `PRIVCFGR3`'s
//! `DMA2DPRIV` is (RM0456 §5, Table 4). The TZSC writes that into a
//! [`MasterAttrs`] this device publishes as
//! [`TZSC_MASTER`], and every access
//! a transfer or a CLUT load makes carries it — so an MPCBB in front of an
//! SRAM refuses a Non-secure DMA2D's writes into a Secure block as it would
//! the core's. Anywhere no GTZC links the device (every F4, F7, H7 and
//! `TZEN = 0` board) the cell keeps its reset value: Non-secure, unprivileged.
//!
//! # The clock gate
//!
//! `enable` and `reset` are `RCC_AHB1ENR.DMA2DEN` and `RCC_AHB1RSTR.DMA2DRST`
//! — bit 23 of each on an F42x (RM0090 §6.3.5, §6.3.10), bit 18 on a U5
//! (`RCC_AHB1ENR_DMA2DEN_Pos` in CMSIS `stm32u585xx.h`) — as [`gate`]
//! describes them.
//! While the gate is shut the block reads zero and drops writes, and a
//! transfer in progress stops where it is and goes on when the clock comes
//! back.
//!
//! # Not modelled
//!
//! * **YCbCr on the F7**: the F76x/F77x's block (RM0410) has it, but the
//!   `"f7"` variant is RM0385's, where `1011` is reserved.
//! * The part loads a YCbCr transfer's chroma blocks into the foreground
//!   CLUT (§19.3.14); here the CLUT keeps what it held.
//! * **`OPFCCR.SB`** (U5): stored and read back; the output bytes are not
//!   swapped.
//! * The AHB FIFOs and bursts: see the rate above.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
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
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::dev::stm32::master::{MasterAttrs, TZSC_MASTER};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.dma2d";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes the block decodes: the registers and both CLUTs.
pub const WINDOW: u64 = 0xc00;

/// The one interrupt output.
pub const IRQ_PIN: &str = "irq";

/// "No event pending."
const NO_EVENT: u64 = u64::MAX;

/// The most pixels or CLUT entries made per trip through the lock. Bounds how
/// long the state is unlocked against a register write, not how much a
/// catch-up does.
const BATCH: u64 = 1024;

// ---------------------------------------------------------------------------
// registers (RM0090 §11.5)
// ---------------------------------------------------------------------------

/// `CR`.
pub const CR: u64 = 0x00;
/// `ISR`.
pub const ISR: u64 = 0x04;
/// `IFCR`.
pub const IFCR: u64 = 0x08;
/// `FGMAR`.
pub const FGMAR: u64 = 0x0c;
/// `FGOR`.
pub const FGOR: u64 = 0x10;
/// `BGMAR`.
pub const BGMAR: u64 = 0x14;
/// `BGOR`.
pub const BGOR: u64 = 0x18;
/// `FGPFCCR`.
pub const FGPFCCR: u64 = 0x1c;
/// `FGCOLR`.
pub const FGCOLR: u64 = 0x20;
/// `BGPFCCR`.
pub const BGPFCCR: u64 = 0x24;
/// `BGCOLR`.
pub const BGCOLR: u64 = 0x28;
/// `FGCMAR`.
pub const FGCMAR: u64 = 0x2c;
/// `BGCMAR`.
pub const BGCMAR: u64 = 0x30;
/// `OPFCCR`.
pub const OPFCCR: u64 = 0x34;
/// `OCOLR`.
pub const OCOLR: u64 = 0x38;
/// `OMAR`.
pub const OMAR: u64 = 0x3c;
/// `OOR`.
pub const OOR: u64 = 0x40;
/// `NLR`.
pub const NLR: u64 = 0x44;
/// `LWR`.
pub const LWR: u64 = 0x48;
/// `AMTCR`.
pub const AMTCR: u64 = 0x4c;
/// The foreground CLUT, 256 words.
pub const FGCLUT: u64 = 0x400;
/// The background CLUT, 256 words.
pub const BGCLUT: u64 = 0x800;

/// How many register words precede the reserved gap at `+0x50`.
const REGS: usize = 0x50 / 4;

/// `CR` bits.
pub const CR_START: u32 = 1 << 0;
/// `CR.SUSP`.
pub const CR_SUSP: u32 = 1 << 1;
/// `CR.ABORT`.
pub const CR_ABORT: u32 = 1 << 2;
/// `CR.LOM` (U5): line offsets in bytes.
pub const CR_LOM: u32 = 1 << 6;
/// `CR.TEIE` … `CR.CEIE`, bits 13:8, in `ISR`'s order.
const CR_IE: u32 = 0x3f << 8;
/// `CR.MODE` starts here.
const CR_MODE_SHIFT: u32 = 16;

/// `ISR.TEIF`: a bus error.
pub const ISR_TEIF: u32 = 1 << 0;
/// `ISR.TCIF`: transfer complete.
pub const ISR_TCIF: u32 = 1 << 1;
/// `ISR.TWIF`: the watermarked line is done.
pub const ISR_TWIF: u32 = 1 << 2;
/// `ISR.CAEIF`: a CLUT access during its load.
pub const ISR_CAEIF: u32 = 1 << 3;
/// `ISR.CTCIF`: a CLUT load is complete.
pub const ISR_CTCIF: u32 = 1 << 4;
/// `ISR.CEIF`: a configuration error.
pub const ISR_CEIF: u32 = 1 << 5;
/// Every flag `ISR` has.
const ISR_ALL: u32 = 0x3f;

/// `xGPFCCR.CCM`: the CLUT is RGB888.
const PFCCR_CCM: u32 = 1 << 4;
/// `xGPFCCR.START`: load the CLUT.
pub const PFCCR_START: u32 = 1 << 5;
/// `xGPFCCR.AI` (F7, U5).
const PFCCR_AI: u32 = 1 << 20;
/// `xGPFCCR.RBS` (F7, U5).
const PFCCR_RBS: u32 = 1 << 21;
/// `OPFCCR.AI` and `OPFCCR.RBS` are at the same positions.
const OPFCCR_AI: u32 = PFCCR_AI;
const OPFCCR_RBS: u32 = PFCCR_RBS;

/// `AMTCR.EN`.
const AMTCR_EN: u32 = 1 << 0;

// Colour modes, as `xGPFCCR.CM` and `OPFCCR.CM` encode them (RM0090 §11.5).
const CM_ARGB8888: u32 = 0;
const CM_RGB888: u32 = 1;
const CM_RGB565: u32 = 2;
const CM_ARGB1555: u32 = 3;
const CM_ARGB4444: u32 = 4;
const CM_L8: u32 = 5;
const CM_AL44: u32 = 6;
const CM_AL88: u32 = 7;
const CM_L4: u32 = 8;
const CM_A8: u32 = 9;
const CM_A4: u32 = 10;
/// `1011`: YCbCr, the foreground only, on the `"h7"` variant (RM0399 §19.5.8).
const CM_YCBCR: u32 = 11;

/// `FGPFCCR.CSS`, bits 19:18: the chroma subsampling of a YCbCr foreground.
const PFCCR_CSS_SHIFT: u32 = 18;

/// Bits per pixel of each input colour mode, or `None` for a reserved code.
const fn input_bpp(cm: u32) -> Option<u32> {
    match cm {
        CM_ARGB8888 => Some(32),
        CM_RGB888 => Some(24),
        CM_RGB565 | CM_ARGB1555 | CM_ARGB4444 | CM_AL88 => Some(16),
        CM_L8 | CM_AL44 | CM_A8 => Some(8),
        CM_L4 | CM_A4 => Some(4),
        _ => None,
    }
}

/// Bits per pixel of each output colour mode, or `None` for a reserved code.
const fn output_bpp(cm: u32) -> Option<u32> {
    match cm {
        CM_ARGB8888 => Some(32),
        CM_RGB888 => Some(24),
        CM_RGB565 | CM_ARGB1555 | CM_ARGB4444 => Some(16),
        _ => None,
    }
}

/// The alignment, in bytes, an address must have for a pixel of `bpp` bits.
const fn alignment(bpp: u32) -> u32 {
    match bpp {
        32 => 4,
        16 => 2,
        _ => 1,
    }
}

// ---------------------------------------------------------------------------
// which part
// ---------------------------------------------------------------------------

/// Which family's DMA2D an instance is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// RM0090 §11: the F427/437/429/439.
    F4,
    /// RM0385: the F4's block plus `AI` and `RBS` on every converter.
    F7,
    /// RM0456: the F7's plus `LOM`, the fixed-colour blends, sixteen-bit line
    /// offsets and `OPFCCR.SB`.
    U5,
    /// RM0399 (and the U5F9/U5G9's): the U5's plus the YCbCr foreground.
    H7,
}

impl Variant {
    /// The name a machine file writes.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Variant::F4 => "f4",
            Variant::F7 => "f7",
            Variant::U5 => "u5",
            Variant::H7 => "h7",
        }
    }

    /// Whether the block has the U5's additions: the three-bit `MODE`,
    /// `LOM`, sixteen-bit offsets and `OPFCCR.SB`.
    const fn has_u5(self) -> bool {
        matches!(self, Variant::U5 | Variant::H7)
    }

    /// Whether the foreground takes YCbCr (RM0399 §19.3.14).
    const fn has_ycbcr(self) -> bool {
        matches!(self, Variant::H7)
    }

    /// The writable bits of `CR`.
    const fn cr_mask(self) -> u32 {
        match self {
            Variant::F4 | Variant::F7 => 0x0003_3f07,
            Variant::U5 | Variant::H7 => 0x0007_3f47,
        }
    }

    /// The writable bits of `FGPFCCR` (`fg`) or `BGPFCCR`: only the H7's
    /// foreground has `CSS`.
    const fn pfccr_mask(self, fg: bool) -> u32 {
        match self {
            Variant::F4 => 0xff03_ff3f,
            Variant::H7 if fg => 0xff3f_ff3f,
            Variant::F7 | Variant::U5 | Variant::H7 => 0xff33_ff3f,
        }
    }

    /// The writable bits of `OPFCCR`.
    const fn opfccr_mask(self) -> u32 {
        match self {
            Variant::F4 => 0x0000_0007,
            Variant::F7 => 0x0030_0007,
            Variant::U5 | Variant::H7 => 0x0030_0107,
        }
    }

    /// The width of a line-offset field: fourteen bits, sixteen on the U5.
    const fn lo_mask(self) -> u32 {
        match self {
            Variant::F4 | Variant::F7 => 0x3fff,
            Variant::U5 | Variant::H7 => 0xffff,
        }
    }

    /// What a write to register word `index` may set.
    fn reg_mask(self, offset: u64) -> u32 {
        match offset {
            CR => self.cr_mask(),
            FGOR | BGOR | OOR => self.lo_mask(),
            FGPFCCR | BGPFCCR => self.pfccr_mask(offset == FGPFCCR),
            FGCOLR | BGCOLR => 0x00ff_ffff,
            OPFCCR => self.opfccr_mask(),
            NLR => 0x3fff_ffff,
            LWR => 0xffff,
            AMTCR => 0xff01,
            ISR | IFCR => 0,
            _ => u32::MAX,
        }
    }
}

// ---------------------------------------------------------------------------
// the decoded transfer
// ---------------------------------------------------------------------------

/// `CR.MODE`, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// `000`: copy the foreground's bits.
    M2m,
    /// `001`: convert the foreground.
    Pfc,
    /// `010`: blend the foreground over the background.
    Blend,
    /// `011`: fill with `OCOLR`.
    R2m,
    /// `100` (U5): blend a fixed foreground colour over the background.
    BlendFixedFg,
    /// `101` (U5): blend the foreground over a fixed background colour.
    BlendFixedBg,
}

impl Mode {
    /// Whether the foreground is read from memory.
    const fn reads_fg(self) -> bool {
        matches!(
            self,
            Mode::M2m | Mode::Pfc | Mode::Blend | Mode::BlendFixedBg
        )
    }

    /// Whether the background is read from memory.
    const fn reads_bg(self) -> bool {
        matches!(self, Mode::Blend | Mode::BlendFixedFg)
    }

    /// Memory accesses per pixel: the reads it makes plus the one write.
    const fn accesses(self) -> u64 {
        1 + self.reads_fg() as u64 + self.reads_bg() as u64
    }
}

/// One of the three pixel arrays a transfer walks.
#[derive(Debug, Clone, Copy, Default)]
struct Plane {
    /// `xMAR`.
    base: u32,
    /// Bits per pixel.
    bpp: u32,
    /// `xOR.LO`: pixels, or bytes with `LOM`.
    offset: u32,
    /// `CR.LOM` (U5).
    lom: bool,
    /// A YCbCr foreground's MCU shape, `None` for every other format.
    mcu: Option<Mcu>,
}

/// The MCU of a YCbCr foreground (RM0399 §19.3.14, Table 148).
#[derive(Debug, Clone, Copy)]
struct Mcu {
    /// `log2` of the pixels across and the lines down one chroma sample
    /// covers: 0 or 1 each.
    hs: u32,
    vs: u32,
}

impl Mcu {
    /// `FGPFCCR.CSS`, or `None` for the reserved `11`.
    const fn from_css(css: u32) -> Option<Mcu> {
        match css {
            0 => Some(Mcu { hs: 0, vs: 0 }),
            1 => Some(Mcu { hs: 1, vs: 0 }),
            2 => Some(Mcu { hs: 1, vs: 1 }),
            _ => None,
        }
    }

    /// Pixels across.
    const fn width(self) -> u32 {
        8 << self.hs
    }

    /// Lines down.
    const fn height(self) -> u32 {
        8 << self.vs
    }

    /// Y blocks in an MCU.
    const fn y_blocks(self) -> u32 {
        1 << (self.hs + self.vs)
    }

    /// Bytes in an MCU: its Y blocks, a Cb and a Cr.
    const fn bytes(self) -> u32 {
        (self.y_blocks() + 2) * 64
    }
}

impl Plane {
    /// The byte address of pixel `x` of line `y`, and the bit it starts at
    /// inside that byte (non-zero only for the high nibble of a four-bit
    /// format).
    ///
    /// Computed in the guest's 32 bits and only then widened (`CLAUDE.md`,
    /// arithmetic): a plane that runs off the top of the address space wraps,
    /// as the AHB address does.
    fn locate(&self, pl: u32, y: u32, x: u32) -> (u32, u32) {
        let (y, x, pl) = (u64::from(y), u64::from(x), u64::from(pl));
        let bpp = u64::from(self.bpp);
        let bit = if self.lom {
            let stride = pl * bpp / 8 + u64::from(self.offset);
            y * stride * 8 + x * bpp
        } else {
            (y * (pl + u64::from(self.offset)) + x) * bpp
        };
        (self.base.wrapping_add((bit >> 3) as u32), (bit & 7) as u32)
    }

    /// The addresses of pixel `x` of line `y`'s Y, Cb and Cr samples in a
    /// YCbCr plane of MCUs (see "YCbCr", in the module docs). `pl + offset`
    /// is a multiple of the MCU's width, checked at `START`.
    ///
    /// Computed in 32 bits and wrapping, as `locate` is.
    fn locate_ycbcr(&self, mcu: Mcu, pl: u32, y: u32, x: u32) -> [u32; 3] {
        let per_row = pl.wrapping_add(self.offset) / mcu.width();
        let (col, lx) = (x / mcu.width(), x % mcu.width());
        let (row, ly) = (y / mcu.height(), y % mcu.height());
        let at = self.base.wrapping_add(
            row.wrapping_mul(per_row)
                .wrapping_add(col)
                .wrapping_mul(mcu.bytes()),
        );
        let block = (ly / 8) * (mcu.width() / 8) + lx / 8;
        let luma = at.wrapping_add(block * 64 + (ly % 8) * 8 + lx % 8);
        let chroma = at.wrapping_add(mcu.y_blocks() * 64 + (ly >> mcu.vs) * 8 + (lx >> mcu.hs));
        [luma, chroma, chroma.wrapping_add(64)]
    }
}

/// JFIF's YCbCr to RGB (ITU-T T.871 §7), exactly: the coefficients are
/// six-place decimals, so each component is worked out in millionths, in
/// integers, then rounded half up and clamped to 0-255. Returns `0xRRGGBB`.
const fn ycbcr_to_rgb(y: u32, cb: u32, cr: u32) -> u32 {
    // 1.402, 0.344136, 0.714136 and 1.772, in millionths.
    const CR_R: i32 = 1_402_000;
    const CB_G: i32 = 344_136;
    const CR_G: i32 = 714_136;
    const CB_B: i32 = 1_772_000;
    const ONE: i32 = 1_000_000;
    /// Millionths to the nearest integer, half up, clamped. At most
    /// 255 · 10⁶ + 1.772 · 10⁶ · 128, well inside an `i32`.
    const fn round(v: i32) -> u32 {
        let v = (v + ONE / 2).div_euclid(ONE);
        if v < 0 {
            0
        } else if v > 255 {
            255
        } else {
            v as u32
        }
    }
    let (y, cb, cr) = (y as i32 * ONE, cb as i32 - 128, cr as i32 - 128);
    let r = round(y + CR_R * cr);
    let g = round(y - CB_G * cb - CR_G * cr);
    let b = round(y + CB_B * cb);
    (r << 16) | (g << 8) | b
}

/// One layer's input pixel format converter.
#[derive(Debug, Clone, Copy, Default)]
struct Pfc {
    cm: u32,
    /// `CCM`: the CLUT is RGB888, and so has no alpha.
    clut_rgb: bool,
    /// `AM`.
    am: u32,
    /// `ALPHA`.
    alpha: u32,
    /// `AI` (F7, U5).
    ai: bool,
    /// `RBS` (F7, U5).
    rbs: bool,
    /// `xGCOLR`: the colour of an A8/A4 pixel.
    colr: u32,
}

/// `x` of `bits` bits widened to eight by copying its top bits down.
const fn widen(x: u32, bits: u32) -> u32 {
    let x = x & ((1 << bits) - 1);
    let mut out = x << (8 - bits);
    let mut have = bits;
    while have < 8 {
        out |= out >> have;
        have *= 2;
    }
    out & 0xff
}

/// `a · b / 255`, truncated — the blender's product (see the module docs).
const fn mul255(a: u32, b: u32) -> u32 {
    a * b / 255
}

/// Swap the red and blue bytes of a 24-bit colour.
const fn swap_rb(rgb: u32) -> u32 {
    ((rgb & 0xff) << 16) | (rgb & 0x00ff00) | ((rgb >> 16) & 0xff)
}

impl Pfc {
    /// A layer's `xGPFCCR` and `xGCOLR`, decoded.
    fn decode(pfccr: u32, colr: u32) -> Pfc {
        Pfc {
            cm: pfccr & 0xf,
            clut_rgb: pfccr & PFCCR_CCM != 0,
            am: (pfccr >> 16) & 3,
            alpha: pfccr >> 24,
            ai: pfccr & PFCCR_AI != 0,
            rbs: pfccr & PFCCR_RBS != 0,
            colr: colr & 0x00ff_ffff,
        }
    }

    /// The CLUT entry `index`, as (alpha, RGB).
    fn lookup(&self, clut: &[u32; 256], index: u32) -> (u32, u32) {
        let entry = clut[(index & 0xff) as usize];
        let alpha = if self.clut_rgb { 0xff } else { entry >> 24 };
        (alpha, entry & 0x00ff_ffff)
    }

    /// Convert one raw pixel to ARGB8888 (RM0090 §11.3.4).
    fn convert(&self, raw: u32, clut: &[u32; 256]) -> u32 {
        let (mut a, mut rgb) = match self.cm {
            CM_ARGB8888 => (raw >> 24, raw & 0x00ff_ffff),
            CM_RGB888 => (0xff, raw & 0x00ff_ffff),
            CM_RGB565 => (
                0xff,
                (widen(raw >> 11, 5) << 16) | (widen(raw >> 5, 6) << 8) | widen(raw, 5),
            ),
            CM_ARGB1555 => (
                if raw & 0x8000 != 0 { 0xff } else { 0 },
                (widen(raw >> 10, 5) << 16) | (widen(raw >> 5, 5) << 8) | widen(raw, 5),
            ),
            CM_ARGB4444 => (
                widen(raw >> 12, 4),
                (widen(raw >> 8, 4) << 16) | (widen(raw >> 4, 4) << 8) | widen(raw, 4),
            ),
            CM_L8 => self.lookup(clut, raw & 0xff),
            CM_AL44 => (widen(raw >> 4, 4), self.lookup(clut, raw & 0xf).1),
            CM_AL88 => ((raw >> 8) & 0xff, self.lookup(clut, raw & 0xff).1),
            CM_L4 => self.lookup(clut, raw & 0xf),
            CM_A8 => (raw & 0xff, self.colr),
            CM_A4 => (widen(raw, 4), self.colr),
            // `0xYYCbCr`, as `Shared::pixel` reads it; opaque (§19.3.14).
            CM_YCBCR => (
                0xff,
                ycbcr_to_rgb((raw >> 16) & 0xff, (raw >> 8) & 0xff, raw & 0xff),
            ),
            // Refused as a configuration error before a transfer can start.
            _ => (0, 0),
        };
        if self.ai {
            a = 0xff - a;
        }
        a = match self.am {
            1 => self.alpha,
            2 => mul255(a, self.alpha),
            // `00`, and the reserved `11`: unchanged.
            _ => a,
        };
        if self.rbs {
            rgb = swap_rb(rgb);
        }
        (a << 24) | rgb
    }
}

/// The blender, RM0090 §11.3.6, with truncating divisions (module docs).
fn blend(fg: u32, bg: u32) -> u32 {
    let (af, ab) = (fg >> 24, bg >> 24);
    let am = mul255(af, ab);
    let ao = af + ab - am;
    if ao == 0 {
        return 0;
    }
    let mut out = ao << 24;
    for shift in [0, 8, 16] {
        let cf = (fg >> shift) & 0xff;
        let cb = (bg >> shift) & 0xff;
        let c = (cf * af + cb * ab - cb * am) / ao;
        out |= c << shift;
    }
    out
}

/// Pack ARGB8888 into an output colour mode by dropping low bits
/// (RM0090 §11.3.7), after `OPFCCR.AI` and `RBS`.
fn pack(argb: u32, cm: u32, ai: bool, rbs: bool) -> u32 {
    let mut a = argb >> 24;
    if ai {
        a = 0xff - a;
    }
    let rgb = if rbs {
        swap_rb(argb & 0x00ff_ffff)
    } else {
        argb & 0x00ff_ffff
    };
    let (r, g, b) = ((rgb >> 16) & 0xff, (rgb >> 8) & 0xff, rgb & 0xff);
    match cm {
        CM_ARGB8888 => (a << 24) | rgb,
        CM_RGB888 => rgb,
        CM_RGB565 => ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3),
        CM_ARGB1555 => ((a >> 7) << 15) | ((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3),
        CM_ARGB4444 => ((a >> 4) << 12) | ((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4),
        _ => 0,
    }
}

/// Everything a transfer needs, decoded once from the (locked) registers.
#[derive(Debug, Clone, Copy)]
struct Job {
    mode: Mode,
    /// `NLR.PL`.
    pl: u32,
    /// `NLR.NL`.
    nl: u32,
    fg: Plane,
    bg: Plane,
    out: Plane,
    fg_pfc: Pfc,
    bg_pfc: Pfc,
    /// `OPFCCR.CM`.
    out_cm: u32,
    out_ai: bool,
    out_rbs: bool,
    /// `OCOLR`, masked to the output format's width.
    ocolr: u32,
    /// The U5's fixed colours: `xGCOLR` with `xGPFCCR.ALPHA` on top.
    fixed_fg: u32,
    fixed_bg: u32,
    /// Ticks per pixel.
    cost: u64,
}

impl Job {
    /// How many pixels the whole transfer is.
    const fn pixels(&self) -> u64 {
        self.pl as u64 * self.nl as u64
    }
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

/// Everything the block owns.
#[derive(Clone)]
struct State {
    /// `CR` … `AMTCR`, by word. `ISR` holds the flags; `IFCR` is always zero.
    regs: [u32; REGS],
    /// The two CLUTs, foreground then background. Shared with a batch in
    /// flight; a write copies (`Arc::make_mut`).
    clut: [Arc<[u32; 256]>; 2],
    /// The transfer's position: the line, and the pixel within it.
    line: u32,
    px: u32,
    /// Each layer's CLUT load: entries loaded so far.
    clut_at: [u32; 2],
    /// Ticks earned towards the next unit of work and not yet spent.
    credit: u64,
    /// The tick of this device's domain it has been caught up to.
    tick: u64,
    /// Bumped whenever a write starts, aborts or resets work, so that a batch
    /// planned before it commits nothing. Not snapshotted: a snapshot is never
    /// taken with a batch in flight.
    epoch: u32,
}

impl fmt::Debug for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("State")
            .field("cr", &self.regs[0])
            .field("isr", &self.regs[1])
            .field("line", &self.line)
            .field("px", &self.px)
            .field("clut_at", &self.clut_at)
            .field("credit", &self.credit)
            .field("tick", &self.tick)
            .finish_non_exhaustive()
    }
}

impl State {
    fn reset(tick: u64) -> State {
        State {
            regs: [0; REGS],
            clut: [Arc::new([0; 256]), Arc::new([0; 256])],
            line: 0,
            px: 0,
            clut_at: [0; 2],
            credit: 0,
            tick,
            epoch: 0,
        }
    }

    fn reg(&self, offset: u64) -> u32 {
        self.regs[(offset / 4) as usize]
    }

    fn reg_mut(&mut self, offset: u64) -> &mut u32 {
        &mut self.regs[(offset / 4) as usize]
    }

    /// `CR.START`: a transfer is running (or waiting behind a CLUT load).
    fn transferring(&self) -> bool {
        self.reg(CR) & CR_START != 0
    }

    /// Layer `layer`'s CLUT is being loaded.
    fn loading(&self, layer: usize) -> bool {
        self.reg(pfccr_of(layer)) & PFCCR_START != 0
    }

    /// Anything to do at all.
    fn busy(&self) -> bool {
        self.transferring() || self.loading(0) || self.loading(1)
    }

    /// The cost of one memory access: a cycle, plus the dead time.
    fn access_cost(&self) -> u64 {
        let amtcr = self.reg(AMTCR);
        1 + if amtcr & AMTCR_EN != 0 {
            u64::from((amtcr >> 8) & 0xff)
        } else {
            0
        }
    }

    /// Whether `isr & enables` asks for the interrupt.
    fn irq(&self) -> bool {
        self.reg(ISR) & (self.reg(CR) >> 8) & ISR_ALL != 0
    }
}

/// Layer `layer`'s `xGPFCCR`.
const fn pfccr_of(layer: usize) -> u64 {
    if layer == 0 { FGPFCCR } else { BGPFCCR }
}

/// Layer `layer`'s `xGCMAR`.
const fn cmar_of(layer: usize) -> u64 {
    if layer == 0 { FGCMAR } else { BGCMAR }
}

/// A unit of work planned under the lock and made without it.
#[derive(Debug)]
enum Plan {
    /// Load `count` entries of layer `layer`'s CLUT from entry `from`.
    Clut {
        layer: usize,
        from: u32,
        count: u32,
        cmar: u32,
        rgb: bool,
        epoch: u32,
        cost: u64,
    },
    /// Make `count` pixels from (`line`, `px`).
    Pixels {
        job: Box<Job>,
        cluts: [Arc<[u32; 256]>; 2],
        line: u32,
        px: u32,
        count: u64,
        epoch: u32,
    },
}

// ---------------------------------------------------------------------------
// the shared object
// ---------------------------------------------------------------------------

/// The accelerator's guts, shared between the device and its MMIO region.
struct Shared {
    variant: Variant,
    /// Every register, at `DEVICE` rank. **Never held across a bus access or a
    /// wire change.**
    state: Mutex<State>,
    /// The `irq` output, at `WIRE` rank.
    irq: Mutex<Option<WireSource>>,
    /// The space this accelerator masters, weakly: the machine owns the space.
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// `RCC_AHB1ENR.DMA2DEN` and `RCC_AHB1RSTR.DMA2DRST`.
    gate: ClockGate,
    /// The security and privilege its accesses carry, which a U5's TZSC
    /// writes (see "TrustZone", in the module docs). Derived, not saved.
    master: Arc<MasterAttrs>,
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
            irq: Mutex::with_rank(LockRank::WIRE, None),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            gate: ClockGate::new(),
            master: Arc::new(MasterAttrs::new()),
        }
    }

    // -- decode --------------------------------------------------------------

    /// `CR.MODE`, or `None` for a code this variant calls reserved.
    fn mode(&self, cr: u32) -> Option<Mode> {
        let code = (cr >> CR_MODE_SHIFT) & if self.variant.has_u5() { 7 } else { 3 };
        match code {
            0 => Some(Mode::M2m),
            1 => Some(Mode::Pfc),
            2 => Some(Mode::Blend),
            3 => Some(Mode::R2m),
            4 => Some(Mode::BlendFixedFg),
            5 => Some(Mode::BlendFixedBg),
            _ => None,
        }
    }

    /// Decode the transfer the registers describe, or `None` for a
    /// configuration error (RM0090 §11.4; the list is in the module docs).
    fn job(&self, st: &State) -> Option<Job> {
        let cr = st.reg(CR);
        let mode = self.mode(cr)?;
        let lom = self.variant.has_u5() && cr & CR_LOM != 0;
        let nlr = st.reg(NLR);
        let (nl, pl) = (nlr & 0xffff, (nlr >> 16) & 0x3fff);
        if nl == 0 || pl == 0 {
            return None;
        }
        // A layer that is read: its mode, its alignment, and a four-bit
        // format's even pixel count and offset.
        let layer = |pfccr: u64, mar: u64, or: u64| -> Option<Plane> {
            let cm = st.reg(pfccr) & 0xf;
            let bpp = input_bpp(cm)?;
            let base = st.reg(mar);
            let offset = st.reg(or);
            if !base.is_multiple_of(alignment(bpp)) {
                return None;
            }
            if bpp == 4 && (!pl.is_multiple_of(2) || (!lom && !offset.is_multiple_of(2))) {
                return None;
            }
            Some(Plane {
                base,
                bpp,
                offset,
                lom,
                mcu: None,
            })
        };
        let fg_ycbcr = self.variant.has_ycbcr() && st.reg(FGPFCCR) & 0xf == CM_YCBCR;
        let fg = if mode.reads_fg() && fg_ycbcr {
            // RM0399 §19.3.13: not in memory-to-memory mode, not the
            // reserved `CSS`, and `PL + LO` a whole number of MCUs.
            if mode == Mode::M2m {
                return None;
            }
            let mcu = Mcu::from_css((st.reg(FGPFCCR) >> PFCCR_CSS_SHIFT) & 3)?;
            let offset = st.reg(FGOR);
            if !(pl + offset).is_multiple_of(mcu.width()) {
                return None;
            }
            Plane {
                base: st.reg(FGMAR),
                bpp: 8,
                offset,
                lom: false,
                mcu: Some(mcu),
            }
        } else if mode.reads_fg() {
            layer(FGPFCCR, FGMAR, FGOR)?
        } else {
            Plane::default()
        };
        let bg = if mode.reads_bg() {
            layer(BGPFCCR, BGMAR, BGOR)?
        } else {
            Plane::default()
        };
        let out_cm = st.reg(OPFCCR) & 7;
        let out_bpp = if mode == Mode::M2m {
            // The foreground's format on both sides, and no check of `OMAR`.
            fg.bpp
        } else {
            let bpp = output_bpp(out_cm)?;
            if !st.reg(OMAR).is_multiple_of(alignment(bpp)) {
                return None;
            }
            bpp
        };
        let out = Plane {
            base: st.reg(OMAR),
            bpp: out_bpp,
            offset: st.reg(OOR),
            lom,
            mcu: None,
        };
        let opfccr = st.reg(OPFCCR);
        let ocolr = match out_bpp {
            32 => st.reg(OCOLR),
            24 => st.reg(OCOLR) & 0x00ff_ffff,
            _ => st.reg(OCOLR) & 0xffff,
        };
        let fixed = |pfccr: u64, colr: u64| (st.reg(pfccr) & 0xff00_0000) | st.reg(colr);
        Some(Job {
            mode,
            pl,
            nl,
            fg,
            bg,
            out,
            fg_pfc: Pfc::decode(st.reg(FGPFCCR), st.reg(FGCOLR)),
            bg_pfc: Pfc::decode(st.reg(BGPFCCR), st.reg(BGCOLR)),
            out_cm,
            out_ai: opfccr & OPFCCR_AI != 0,
            out_rbs: opfccr & OPFCCR_RBS != 0,
            ocolr,
            fixed_fg: fixed(FGPFCCR, FGCOLR),
            fixed_bg: fixed(BGPFCCR, BGCOLR),
            cost: mode.accesses() * st.access_cost(),
        })
    }

    // -- registers -----------------------------------------------------------

    /// Whether a write to `offset` is refused because work is using it.
    fn locked(st: &State, offset: u64) -> bool {
        if st.transferring() && offset != CR && offset != IFCR {
            return true;
        }
        (st.loading(0) && (offset == FGPFCCR || offset == FGCMAR))
            || (st.loading(1) && (offset == BGPFCCR || offset == BGCMAR))
    }

    fn read_register(&self, st: &mut State, offset: u64, debug: bool) -> u32 {
        match offset {
            IFCR => 0,
            0..=AMTCR => st.reg(offset),
            FGCLUT..WINDOW => {
                let layer = ((offset - FGCLUT) / 0x400) as usize;
                if st.loading(layer) && !debug {
                    // The CLUT is the loader's: RM0090 §11.4.
                    *st.reg_mut(ISR) |= ISR_CAEIF;
                    return 0;
                }
                st.clut[layer][((offset & 0x3ff) / 4) as usize]
            }
            _ => 0,
        }
    }

    fn write_register(&self, st: &mut State, offset: u64, value: u32) {
        match offset {
            CR => self.write_cr(st, value),
            IFCR => *st.reg_mut(ISR) &= !(value & ISR_ALL),
            ISR => {}
            FGPFCCR | BGPFCCR => self.write_pfccr(st, offset, value),
            FGCLUT..WINDOW => {
                let layer = ((offset - FGCLUT) / 0x400) as usize;
                if st.loading(layer) {
                    *st.reg_mut(ISR) |= ISR_CAEIF;
                    return;
                }
                Arc::make_mut(&mut st.clut[layer])[((offset & 0x3ff) / 4) as usize] = value;
            }
            FGMAR..=AMTCR if !Shared::locked(st, offset) => {
                *st.reg_mut(offset) = value & self.variant.reg_mask(offset);
            }
            _ => {}
        }
    }

    /// `CR`: start, suspend, abort, and the rest while idle (RM0090 §11.3.12).
    fn write_cr(&self, st: &mut State, value: u32) {
        let value = value & self.variant.cr_mask();
        let live = CR_SUSP | CR_IE;
        if value & CR_ABORT != 0 && st.busy() {
            // Everything stops where it stands, and nothing is flagged.
            *st.reg_mut(CR) &= !CR_START;
            *st.reg_mut(FGPFCCR) &= !PFCCR_START;
            *st.reg_mut(BGPFCCR) &= !PFCCR_START;
            st.credit = 0;
            st.epoch = st.epoch.wrapping_add(1);
            // The rest of the write lands as if the transfer had been running:
            // an abort does not start the next one in the same store.
            let cr = st.reg(CR);
            *st.reg_mut(CR) = (cr & !live) | (value & live);
            return;
        }
        if st.transferring() {
            // Write-protected but for `SUSP` and the enables; `START` stays.
            let cr = st.reg(CR);
            *st.reg_mut(CR) = (cr & !live) | (value & live);
            return;
        }
        *st.reg_mut(CR) = value & !(CR_START | CR_ABORT);
        if value & CR_START != 0 {
            if self.job(st).is_some() {
                *st.reg_mut(CR) |= CR_START;
                st.line = 0;
                st.px = 0;
                st.epoch = st.epoch.wrapping_add(1);
            } else {
                *st.reg_mut(ISR) |= ISR_CEIF;
            }
        }
    }

    /// `FGPFCCR`/`BGPFCCR`, whose `START` loads the CLUT (RM0090 §11.3.5).
    fn write_pfccr(&self, st: &mut State, offset: u64, value: u32) {
        if Shared::locked(st, offset) {
            return;
        }
        let layer = usize::from(offset == BGPFCCR);
        let value = value & self.variant.pfccr_mask(layer == 0);
        *st.reg_mut(offset) = value & !PFCCR_START;
        if value & PFCCR_START == 0 {
            return;
        }
        // An ARGB8888 CLUT is read a word at a time and must be word-aligned;
        // a YCbCr foreground has the CLUT for its chroma (RM0399 §19.3.13).
        let ycbcr = layer == 0 && self.variant.has_ycbcr() && value & 0xf == CM_YCBCR;
        if ycbcr || (value & PFCCR_CCM == 0 && !st.reg(cmar_of(layer)).is_multiple_of(4)) {
            *st.reg_mut(ISR) |= ISR_CEIF;
            return;
        }
        *st.reg_mut(offset) |= PFCCR_START;
        st.clut_at[layer] = 0;
        st.epoch = st.epoch.wrapping_add(1);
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

    /// Republish the tick and the next event: the tick the current piece of
    /// work — a CLUT load, the transfer, or its watermarked line — ends on.
    ///
    /// Also tells the scheduler whether a round's close may pass the
    /// accelerator by (`quiet_between_events`): exactly when it has no event.
    /// Every way it moves memory spends credit toward one, so with none —
    /// idle, suspended, gated or with no bus — nothing of it moves until an
    /// access, a gate edge or a load works its event out again, and each of
    /// those comes through here.
    fn republish(&self, st: &State) {
        self.tick.store(st.tick, Ordering::Relaxed);
        let next = self.next_event_of(st).unwrap_or(NO_EVENT);
        self.next_event.store(next, Ordering::Relaxed);
        self.lazy.set_quiet(next == NO_EVENT);
    }

    fn next_event_of(&self, st: &State) -> Option<u64> {
        if !self.gate.live() || !st.busy() || st.reg(CR) & CR_SUSP != 0 {
            return None;
        }
        if self.bus.lock().is_none() {
            // Nothing to move anything over: no progress, so no event.
            return None;
        }
        let (units, cost) = if let Some(layer) = (0..2).find(|&l| st.loading(l)) {
            let n = ((st.reg(pfccr_of(layer)) >> 8) & 0xff) + 1;
            (
                u64::from(n.saturating_sub(st.clut_at[layer])),
                st.access_cost(),
            )
        } else {
            let job = self.job(st)?;
            let done = u64::from(st.line) * u64::from(job.pl) + u64::from(st.px);
            let mut units = job.pixels().saturating_sub(done);
            let lw = st.reg(LWR) & 0xffff;
            if lw >= st.line && lw < job.nl {
                let to_mark = (u64::from(lw) + 1) * u64::from(job.pl) - done;
                units = units.min(to_mark);
            }
            (units, job.cost)
        };
        let ticks = units.saturating_mul(cost).saturating_sub(st.credit).max(1);
        Some(st.tick.saturating_add(ticks))
    }

    /// Simulate forward to `tick`: earn the ticks, then spend them.
    fn advance_to(&self, tick: u64) {
        {
            let mut st = self.state.lock();
            if tick <= st.tick {
                return;
            }
            let elapsed = tick - st.tick;
            st.tick = tick;
            if self.gate.live() && st.busy() && st.reg(CR) & CR_SUSP == 0 {
                st.credit = st.credit.saturating_add(elapsed);
            }
        }
        self.work();
        {
            let st = self.state.lock();
            self.republish(&st);
        }
        self.refresh_irq();
    }

    /// Spend the credit: plan under the lock, move without it, commit under
    /// it, until the credit or the work runs out.
    fn work(&self) {
        let Some((bus, requester)) = self.bus() else {
            return;
        };
        let base = MemAttrs::DEFAULT.with_requester(requester);
        loop {
            // Read per batch: a TZSC write between two batches applies from
            // the next one.
            let attrs = self.master.apply(base);
            let plan = {
                let mut st = self.state.lock();
                self.plan(&mut st)
            };
            let Some(plan) = plan else { break };
            match plan {
                Plan::Clut {
                    layer,
                    from,
                    count,
                    cmar,
                    rgb,
                    epoch,
                    cost,
                } => {
                    let mut entries = [0u32; BATCH as usize];
                    let mut done = 0u32;
                    let mut fault = false;
                    for k in 0..count {
                        let i = from + k;
                        let entry = if rgb {
                            read_raw(&bus, attrs, cmar.wrapping_add(i * 3), 0, 24)
                        } else {
                            read_raw(&bus, attrs, cmar.wrapping_add(i * 4), 0, 32)
                        };
                        match entry {
                            Ok(v) => {
                                entries[k as usize] = v;
                                done += 1;
                            }
                            Err(_) => {
                                fault = true;
                                break;
                            }
                        }
                    }
                    let mut st = self.state.lock();
                    if st.epoch != epoch {
                        // Aborted or restarted under us: plan again.
                        continue;
                    }
                    let clut = Arc::make_mut(&mut st.clut[layer]);
                    for k in 0..done {
                        clut[(from + k) as usize] = entries[k as usize];
                    }
                    st.clut_at[layer] = from + done;
                    st.credit = st.credit.saturating_sub(u64::from(done) * cost);
                    let n = ((st.reg(pfccr_of(layer)) >> 8) & 0xff) + 1;
                    if fault {
                        *st.reg_mut(ISR) |= ISR_TEIF;
                        *st.reg_mut(pfccr_of(layer)) &= !PFCCR_START;
                        st.epoch = st.epoch.wrapping_add(1);
                    } else if st.clut_at[layer] >= n {
                        *st.reg_mut(ISR) |= ISR_CTCIF;
                        *st.reg_mut(pfccr_of(layer)) &= !PFCCR_START;
                    }
                    if !st.busy() {
                        st.credit = 0;
                    }
                }
                Plan::Pixels {
                    job,
                    cluts,
                    line,
                    px,
                    count,
                    epoch,
                } => {
                    let (mut y, mut x) = (line, px);
                    let mut done = 0u64;
                    let mut fault = false;
                    while done < count {
                        if self.pixel(&bus, attrs, &job, &cluts, y, x).is_err() {
                            fault = true;
                            break;
                        }
                        done += 1;
                        x += 1;
                        if x == job.pl {
                            x = 0;
                            y += 1;
                        }
                    }
                    let mut st = self.state.lock();
                    if st.epoch != epoch {
                        continue;
                    }
                    // `TWIF` when the watermarked line was among those just
                    // finished: lines `line` .. `y` (exclusive).
                    let lw = st.reg(LWR) & 0xffff;
                    if lw >= line && lw < y {
                        *st.reg_mut(ISR) |= ISR_TWIF;
                    }
                    st.line = y;
                    st.px = x;
                    st.credit = st.credit.saturating_sub(done * job.cost);
                    if fault {
                        *st.reg_mut(ISR) |= ISR_TEIF;
                        *st.reg_mut(CR) &= !CR_START;
                        st.epoch = st.epoch.wrapping_add(1);
                    } else if y >= job.nl {
                        *st.reg_mut(ISR) |= ISR_TCIF;
                        *st.reg_mut(CR) &= !CR_START;
                    }
                    if !st.busy() {
                        st.credit = 0;
                    }
                }
            }
        }
    }

    /// The next batch the credit pays for, if any.
    fn plan(&self, st: &mut State) -> Option<Plan> {
        if !self.gate.live() || st.reg(CR) & CR_SUSP != 0 {
            return None;
        }
        if let Some(layer) = (0..2).find(|&l| st.loading(l)) {
            let pfccr = st.reg(pfccr_of(layer));
            let n = ((pfccr >> 8) & 0xff) + 1;
            let cost = st.access_cost();
            let left = u64::from(n.saturating_sub(st.clut_at[layer]));
            let count = left.min(st.credit / cost).min(BATCH);
            if count == 0 {
                return None;
            }
            return Some(Plan::Clut {
                layer,
                from: st.clut_at[layer],
                count: count as u32,
                cmar: st.reg(cmar_of(layer)),
                rgb: pfccr & PFCCR_CCM != 0,
                epoch: st.epoch,
                cost,
            });
        }
        if !st.transferring() {
            st.credit = 0;
            return None;
        }
        let Some(job) = self.job(st) else {
            // Cannot happen — the registers are locked since the check at
            // `START` — but a transfer that cannot be decoded stops.
            *st.reg_mut(CR) &= !CR_START;
            *st.reg_mut(ISR) |= ISR_CEIF;
            return None;
        };
        let done = u64::from(st.line) * u64::from(job.pl) + u64::from(st.px);
        let left = job.pixels().saturating_sub(done);
        let count = left.min(st.credit / job.cost).min(BATCH);
        if count == 0 {
            return None;
        }
        Some(Plan::Pixels {
            job: Box::new(job),
            cluts: [Arc::clone(&st.clut[0]), Arc::clone(&st.clut[1])],
            line: st.line,
            px: st.px,
            count,
            epoch: st.epoch,
        })
    }

    /// Make one pixel. Nothing of ours is held.
    fn pixel(
        &self,
        bus: &AddressSpace,
        attrs: MemAttrs,
        job: &Job,
        cluts: &[Arc<[u32; 256]>; 2],
        y: u32,
        x: u32,
    ) -> MemResult {
        let read = |plane: &Plane| -> MemResult<u32> {
            if let Some(mcu) = plane.mcu {
                // `0xYYCbCr`, for `Pfc::convert`.
                let mut v = 0;
                for addr in plane.locate_ycbcr(mcu, job.pl, y, x) {
                    v = (v << 8) | read_raw(bus, attrs, addr, 0, 8)?;
                }
                return Ok(v);
            }
            let (addr, shift) = plane.locate(job.pl, y, x);
            read_raw(bus, attrs, addr, shift, plane.bpp)
        };
        let raw = match job.mode {
            Mode::R2m => job.ocolr,
            Mode::M2m => read(&job.fg)?,
            Mode::Pfc => {
                let fg = job.fg_pfc.convert(read(&job.fg)?, &cluts[0]);
                pack(fg, job.out_cm, job.out_ai, job.out_rbs)
            }
            Mode::Blend | Mode::BlendFixedFg | Mode::BlendFixedBg => {
                let fg = if job.mode == Mode::BlendFixedFg {
                    job.fixed_fg
                } else {
                    job.fg_pfc.convert(read(&job.fg)?, &cluts[0])
                };
                let bg = if job.mode == Mode::BlendFixedBg {
                    job.fixed_bg
                } else {
                    job.bg_pfc.convert(read(&job.bg)?, &cluts[1])
                };
                pack(blend(fg, bg), job.out_cm, job.out_ai, job.out_rbs)
            }
        };
        let (addr, shift) = job.out.locate(job.pl, y, x);
        write_raw(bus, attrs, addr, shift, job.out.bpp, raw)
    }

    // -- the interrupt -------------------------------------------------------

    fn refresh_irq(&self) {
        let level = Level::from_bool(self.state.lock().irq());
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(level);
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
            let (tick, epoch) = (st.tick, st.epoch);
            *st = State::reset(tick);
            st.epoch = epoch.wrapping_add(1);
            self.republish(&st);
        }
        self.refresh_irq();
    }
}

/// One pixel of `bpp` bits at `addr` (bit `shift` of it, for a nibble).
///
/// A naturally aligned 16- or 32-bit pixel is one access of that width — a
/// panel on the FMC sees one write, not two — and anything else goes a byte
/// at a time, least significant first.
fn read_raw(
    bus: &AddressSpace,
    attrs: MemAttrs,
    addr: u32,
    shift: u32,
    bpp: u32,
) -> MemResult<u32> {
    let at = u64::from(addr);
    match bpp {
        4 => Ok((bus.read(at, Width::U8, attrs)? as u32 >> shift) & 0xf),
        8 => Ok(bus.read(at, Width::U8, attrs)? as u32),
        16 if addr.is_multiple_of(2) => Ok(bus.read(at, Width::U16, attrs)? as u32),
        32 if addr.is_multiple_of(4) => Ok(bus.read(at, Width::U32, attrs)? as u32),
        _ => {
            let mut v = 0u32;
            for i in 0..bpp / 8 {
                let byte = bus.read(u64::from(addr.wrapping_add(i)), Width::U8, attrs)?;
                v |= (byte as u32) << (8 * i);
            }
            Ok(v)
        }
    }
}

/// The write half of [`read_raw`]. A nibble is a read-modify-write of its
/// byte.
fn write_raw(
    bus: &AddressSpace,
    attrs: MemAttrs,
    addr: u32,
    shift: u32,
    bpp: u32,
    value: u32,
) -> MemResult {
    let at = u64::from(addr);
    match bpp {
        4 => {
            let byte = bus.read(at, Width::U8, attrs)? as u32;
            let byte = (byte & !(0xf << shift)) | ((value & 0xf) << shift);
            bus.write(at, Width::U8, u64::from(byte), attrs)
        }
        8 => bus.write(at, Width::U8, u64::from(value & 0xff), attrs),
        16 if addr.is_multiple_of(2) => bus.write(at, Width::U16, u64::from(value & 0xffff), attrs),
        32 if addr.is_multiple_of(4) => bus.write(at, Width::U32, u64::from(value), attrs),
        _ => {
            for i in 0..bpp / 8 {
                let byte = (value >> (8 * i)) & 0xff;
                bus.write(
                    u64::from(addr.wrapping_add(i)),
                    Width::U8,
                    u64::from(byte),
                    attrs,
                )?;
            }
            Ok(())
        }
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB1RSTR.DMA2DRST`: the same place a bus reset puts it.
        self.reset_state();
    }

    fn gate_enable(&self, high: bool) {
        if self.gate.clocked() == high {
            self.gate.set_enable(high);
            return;
        }
        // The ticks before the edge are counted by the level they had.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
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
            // No `DMA2DEN`: the block reads zero ([`gate`]).
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        self.shared.sync(attrs);
        let value = {
            let mut st = self.shared.state.lock();
            let caeif = st.reg(ISR) & ISR_CAEIF;
            let value = self.shared.read_register(&mut st, offset & !3, attrs.debug);
            (value, st.reg(ISR) & ISR_CAEIF != caeif)
        };
        if value.1 {
            self.shared.refresh_irq();
        }
        let bytes = value.0.to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `CR` would start a transfer and one to `IFCR`
            // would drop a flag the guest has not seen: refused rather than
            // guessed at.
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
        self.shared.refresh_irq();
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

    fn steady_read(&self, offset: u64, len: u64) -> bool {
        // A register read has no side effect. While idle nothing moves but by
        // a write; while busy a bus fault can end the transfer at a pixel that
        // is no event of ours, so a poll then is not steady. A CLUT read may
        // raise `CAEIF`, so it never is.
        len == 4
            && offset < FGCLUT
            && (!self.shared.gate.live() || !self.shared.state.lock().busy())
    }

    fn constraints(&self) -> AccessConstraints {
        // Word registers and word CLUT entries (RM0090 §11.5).
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32 DMA2D (Chrom-ART accelerator).
#[derive(Debug)]
pub struct Dma2d {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Dma2d {
    /// Validate `props` and build the accelerator.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Dma2d> {
        let mut r = props.reader();
        let variant = match r.or_enum("variant", "f4", &["f4", "f7", "u5", "h7"])? {
            "f7" => Variant::F7,
            "u5" => Variant::U5,
            "h7" => Variant::H7,
            _ => Variant::F4,
        };
        r.finish()?;
        Ok(Dma2d::with_variant(variant))
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn with_variant(variant: Variant) -> Dma2d {
        let shared = Arc::new(Shared::new(variant));
        let region = Arc::new(Region::io(
            "dma2d",
            WINDOW,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Dma2d { shared, region }
    }

    /// Which family's block this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.variant
    }

    /// Point the accelerator at the space it masters.
    ///
    /// Normally done by [`Instance::bind`] from the object's `space =`
    /// property; a test that builds its own space calls this.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some((Arc::downgrade(space), requester));
        let st = self.shared.state.lock();
        self.shared.republish(&st);
    }

    /// Whether a transfer or a CLUT load is in progress.
    #[must_use]
    pub fn is_busy(&self) -> bool {
        self.shared.state.lock().busy()
    }
}

impl Device for Dma2d {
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
        for word in st.regs {
            w.write_u32(word)?;
        }
        for clut in &st.clut {
            for &entry in clut.iter() {
                w.write_u32(entry)?;
            }
        }
        w.write_u32(st.line)?;
        w.write_u32(st.px)?;
        w.write_u32(st.clut_at[0])?;
        w.write_u32(st.clut_at[1])?;
        w.write_u64(st.credit)?;
        w.write_u64(st.tick)
        // The `irq` wire, the bus and the gate are wiring, not chip state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::reset(0);
        for word in &mut st.regs {
            *word = r.read_u32()?;
        }
        for clut in &mut st.clut {
            let mut table = [0u32; 256];
            for entry in &mut table {
                *entry = r.read_u32()?;
            }
            *clut = Arc::new(table);
        }
        st.line = r.read_u32()?;
        st.px = r.read_u32()?;
        st.clut_at = [r.read_u32()?, r.read_u32()?];
        st.credit = r.read_u64()?;
        st.tick = r.read_u64()?;
        {
            let mut held = self.shared.state.lock();
            st.epoch = held.epoch.wrapping_add(1);
            *held = st;
            self.shared.republish(&held);
        }
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a `{CLASS_NAME}` drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.shared.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == TZSC_MASTER).then(|| Export::Opaque(Arc::clone(&self.shared.master) as _))
    }

    fn is_lazy(&self) -> bool {
        // A transfer takes bus time, and the scheduler owns time.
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

    /// Yes, while it has no event (#219). Between its events a transfer or
    /// a CLUT load moves pixels and CLUT entries into memory and reads its
    /// layers as the credit pays for them, and a core reading that memory
    /// does not catch the accelerator up: passed by mid-transfer, the core
    /// would see the work as far as wherever the accelerator was last
    /// reached rather than as far as the last close took it. So
    /// `Shared::republish` turns the promise off (`LazyLink::set_quiet`)
    /// whenever an event is pending and back on when none is; while off the
    /// accelerator is caught up at every close, as a device that never
    /// declared.
    ///
    /// With no event, the three promises hold: nothing moves and nothing
    /// is driven (no credit is spent, the IRQ level stands); credit accrues
    /// by addition, which composes; and the event moves only by a register
    /// access through the link, a gate edge (`gate_enable`, which calls
    /// `event_moved`) or a load or reset, which the scheduler sees.
    /// `tests/stm32h753_quiet_devices.rs` reads a buffer while it moves
    /// and compares every round with a board that catches every device up.
    fn quiet_between_events(&self) -> bool {
        true
    }
}

/// The machine layer's half: the accelerator is a bus master.
impl Instance for Dma2d {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the DMA2D masters the bus it reads and writes pixels across: add `space = ...` \
                 to the object that declares it — the space a master on the bus matrix reaches, \
                 which on an F4 excludes CCM (RM0090 §2.3)",
            ),
        })?;
        self.attach_bus(space, ctx.requester());
        Ok(())
    }
}

/// The `st.dma2d` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 DMA2D (Chrom-ART accelerator): fills, copies, pixel-format conversion and \
              blending over the bus, with both CLUTs (RM0090 §11)",
    properties: &[PropertySpec {
        name: "variant",
        kind: ValueKind::Str,
        required: false,
        summary: "which family's block: \"f4\" (RM0090, default), \"f7\" (RM0385: AI, RBS), \
                  \"u5\" (RM0456: LOM, the fixed-colour blends) or \"h7\" (RM0399: the U5's \
                  plus the YCbCr foreground)",
    }],
    construct: |props| Ok(Box::new(Dma2d::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dma2d::new(props)?)))
}

/// What the validator should know about `st.dma2d`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["f4", "f7", "u5", "h7"]))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out);
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
