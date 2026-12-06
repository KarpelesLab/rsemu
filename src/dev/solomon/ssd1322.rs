//! The Solomon Systech **SSD1322**: a 480×128, sixteen-level greyscale OLED
//! controller, here on the 256×64 module a KeepKey carries.
//!
//! Like [`ssd1306`](super::ssd1306) it is a **smart panel**: the picture lives
//! in the controller's own GDDRAM and the guest sends it, a byte at a time, so
//! it presents the device-owned framebuffer seam of [`crate::dev::lcd::panel`].
//! Unlike it, a pixel is four bits, a column address covers four pixels, and
//! the bytes on the bus pass through a greyscale table before they light
//! anything.
//!
//! # Sources
//!
//! Solomon Systech **SSD1322** Advance Information, Rev 1.2 (July 2010), cited
//! as §. No emulator source of any licence was consulted (`ROADMAP.md` §1).
//!
//! # Interfaces (§8.1, Table 7-2)
//!
//! `BS[1:0]` straps one of four; this model has three, chosen by `interface`:
//!
//! * **`i8080`** (§8.1.2): eight data lines, `D/C#` high for data, latched on
//!   the rising edge of `WR#`, driven while `RD#` is low. The transport is
//!   [`crate::bus::i8080`], so a board reaches it either as a memory-mapped
//!   [`Port`] behind an external memory controller (give `dcx-bit` and map the
//!   `i8080` region) or as **pins** a GPIO port bit-bangs — `csx`, `dcx`,
//!   `wrx`, `rdx`, `d0`…`d7` — which is how the KeepKey's STM32F205, a part
//!   with no FSMC, drives it.
//! * **`spi4`** (§8.1.3): eight bits, MSB first, sampled on the rising edge of
//!   `SCLK`, with the `dc` pin sampled on the eighth.
//! * **`spi3`** (§8.1.4): nine bits, the first of which is `D/C#`.
//!
//! The serial modes are write-only (§8.1.3, "only write operations are
//! allowed"). The 6800 interface is not modelled.
//!
//! # Commands and their parameters
//!
//! Table 9-1 sends every **parameter with `D/C#` high** — the same level as
//! display data — so a data byte is a parameter while a command is still
//! collecting them, display data while `5Ch` is in force, and nothing
//! otherwise. A command byte (`D/C#` low) abandons a half-collected command,
//! and ends a `5Ch`/`5Dh` access ("until another command is written",
//! §10.1.3/§10.1.4). The parameter counts are Table 9-1's, and getting one
//! wrong is what desynchronises a stream, so `parameters` is the function to
//! read first.
//!
//! # GDDRAM, and which nibble is which pixel
//!
//! §8.3: 128 rows of 480 four-bit pixels. A **column address** (`15h`, 0-119)
//! covers four `SEG`s, which arrive as **two bytes**, and the pointer moves on
//! after the second (§10.1.5, "after finishing read/write four pixels"). Which
//! nibble of which byte lands on which `SEG` is Figure 10-5, with `A0h`'s
//! nibble re-map bit `A[2]`:
//!
//! | `A[2]` | 1st byte `[7:4]`, `[3:0]` | 2nd byte `[7:4]`, `[3:0]` |
//! | --- | --- | --- |
//! | 0 (reset) | `SEG3`, `SEG2` | `SEG1`, `SEG0` |
//! | 1 | `SEG0`, `SEG1` | `SEG2`, `SEG3` |
//!
//! — so the re-map is what makes "first byte, high nibble" the leftmost pixel,
//! and every driver for a left-to-right module sets it. §10.1.6 says the
//! re-map acts on "the data bus for RAM access", so it is applied as a byte is
//! written or read; GDDRAM is held in `SEG` order. The column address re-map,
//! `A[1]`, "maps RAM column 0 ~ 119 to SEG476-SEG479 ~ SEG0-SEG3", which is a
//! statement about the scan, so it is applied on the way out: Figure 10-5's
//! four rows are reproduced exactly by these two rules.
//!
//! A 256-pixel module is bonded to the middle of the 480 `SEG`s, so its
//! leftmost pixel is column address `1Ch` (`SEG112`): that is `col-offset`, in
//! column addresses, and its default centres the glass.
//!
//! # Rows (§10.1.6-§10.1.8, §10.1.25, Figures 10-6 and 10-7)
//!
//! A row of glass is wired to one or two COM **pads**, and which logical COM
//! line a pad carries is `A0h`'s business. The die has two banks of 64 pads,
//! one either side of the `SEG`s; counting each bank outward from the `SEG`s,
//! pad *j* of the right bank is `COM`*j* and pad *j* of the left bank is
//! `COM`(64 + *j*) (§10.1.6, the `A[5] = 0` pin order). Then:
//!
//! * **`A[5]`**, odd/even split, re-labels the banks: the right carries the
//!   even lines, `COM`2*j*, and the left the odd ones, `COM`(2*j* + 1).
//! * **`B[4]`**, dual COM line mode, drives the left bank with the *same*
//!   lines as the right (Figure 10-7: `COM`*j* and `COM`(64 + *j*) both run to
//!   `ROW`*j*). The datasheet requires `A[5] = 0` and `CAh` ≤ 63 with it; past
//!   that envelope the model keeps the same rule — the left bank copies the
//!   right, whatever the right carries, and a line past 63 reaches no pad.
//!
//! How the glass's rows are bonded to the pads is a module fact, the
//! `com-layout` property, one of the datasheet's three drawings:
//!
//! | `com-layout` | Figure | glass row *g* (from the die) is wired to |
//! | --- | --- | --- |
//! | `sequential` | 10-6, case 1 | right pad *g* below 64, left pad *g* − 64 above |
//! | `odd-even` | 10-6, case 2 | right pad *g*/2 if *g* is even, left pad (*g* − 1)/2 if odd |
//! | `dual` | 10-7 | right pad *g* **and** left pad *g* (at most 64 rows) |
//!
//! — so firmware that selects its module's arrangement sees `ROW`*k* on
//! `COM`*k*, and firmware that selects another sees what the glass would
//! show: interleaved, doubled or half-blank rows. A row wired to two pads that
//! carry different scanned lines is lit by both; the model shows the brighter
//! of the two per pixel. The default is `dual` for glass of 64 rows or fewer
//! (the 256×64 module, whose firmware sets `B[4]`) and `sequential` above.
//!
//! Figures 10-6 and 10-7 draw the die *below* the glass and `ROW0` — the row
//! on `COM0`'s pad, routed without crossing — as the glass row nearest it, the
//! scan running upward. That is `com0-at = "bottom"`, the default: the usual
//! module, die and tail along its lower edge, on which a driver sets `A[4]`
//! (scan `COM[N-1]` to `COM0`) so that RAM row 0 is the top of the picture —
//! the KeepKey's `A0h 14h 11h`. `com0-at = "top"` is the same glass mounted
//! the other way up, which is how Figure 10-8's display examples are drawn
//! (`COM0` the first line); the arithmetic below holds for either, *g* simply
//! being counted from the other edge.
//!
//! Each pad's line *c* then becomes a picture row as before: with a
//! multiplex ratio *N* (`CAh`), display offset *O* (`A2h`) and start line *S*
//! (`A1h`), *c* shows scan line *s* = (*c* + *O*) mod 128 — blank if *s* ≥ *N*
//! — which is RAM row (*S* + *s*) mod 128. Figures 10-8 and 10-9 are that
//! formula's examples, at 128 and 90 MUX. `A[4]` scans `COM[N-1]` to `COM0`,
//! so it reflects *c* within the *N* enabled lines first; Figure 10-5's
//! `A[4] = 1` column (RAM row 0 on `COM127` at 128 MUX) is its example.
//!
//! # Grey
//!
//! §8.8: a pixel's four bits select `GS0`…`GS15`, and the greyscale table
//! (`B8h`, or the linear default of `B9h`) gives each level's current-drive
//! pulse width in DCLKs: brighter is wider, `GS0` is never driven. §8.6 makes
//! the segment current proportional to the contrast (`C1h`) and to the master
//! current's scale factor (`C7h`, 1-16). The intensity handed out is the
//! product of the three, scaled so that full contrast, full scale and the
//! linear table's `GS15` (112 DCLKs) is 255 — and so that the reset contrast,
//! `7Fh`, gives 127 for a lit pixel, the convention
//! [`ssd1306`](super::ssd1306) follows. Integer arithmetic throughout.
//!
//! `B8h`'s table takes effect at the next `00h` (Table 9-1's note 2:
//! "The setting must be followed by the Enable Gray Scale Table command");
//! until then it is staged. `B9h` replaces both at once.
//!
//! `A4h`-`A7h` follow **Table 9-1**: `A4h` entire display off (`GS0`), `A5h`
//! entire display on (`GS15`), `A6h` normal (reset), `A7h` inverse
//! (`GSn` → `GS(15-n)`). §10.1.9's prose swaps `A4h` and `A6h`; the table is
//! the one with the reset marker on `A6h`, and it is the one drivers follow.
//!
//! # Reads (§8.1.2, Figure 8-4)
//!
//! After `5Dh` a data read returns the byte the *previous* read fetched — the
//! first one is the dummy — and fetches the next at the pointer, which moves
//! as a write's does. The byte is assembled through the same nibble re-map. A
//! read with `D/C#` low is Table 8-3's "read status", whose bits the datasheet
//! never defines: it drives zero and consumes nothing. A debugger's read sees
//! the latched byte and moves nothing.
//!
//! # Command lock (§10.1.27)
//!
//! `FDh 16h` locks: every command but `FDh` is ignored, and so is every
//! memory access, until `FDh 12h`.
//!
//! # What is recorded but inert
//!
//! The phase lengths (`B1h`), clock (`B3h`), enhancements (`B4h`, `D1h`),
//! GPIO (`B5h`), pre-charge (`B6h`, `BBh`), `VCOMH` (`BEh`), function select
//! (`ABh`) and partial display (`A8h`/`A9h`) are stored and saved and change
//! no pixel. As on the SSD1306 there is no refresh to model
//! ([`crate::dev::lcd::panel`]), so there is no clock domain and no event.
//!
//! [`Port`]: crate::bus::i8080::Port

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i8080::{
    BusWidth, I8080Slave, MAX_DCX_BIT, Pins as I8080Pins, Port, pin as i8080_pin,
};
use crate::bus::spi::{
    BitOrder, ChipSelect, Format, MAX_CHIP_SELECTS, Mode, SlavePins, SpiSlave, buses as spi_buses,
    pin as spi_pin,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::machine::realize::Instance;

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
const CLASS_NAME: &str = "solomon.ssd1322";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// Column addresses of GDDRAM, each four `SEG`s wide (§8.3, `15h`).
pub const RAM_COLUMNS: u32 = 120;
/// `SEG` outputs, and pixels in one GDDRAM row.
pub const SEGS: u32 = RAM_COLUMNS * 4;
/// Rows of GDDRAM, and COM outputs (§8.3).
pub const RAM_ROWS: u32 = 128;

/// The default glass: the 256×64 module.
pub const DEFAULT_WIDTH: u64 = 256;
/// Ditto.
pub const DEFAULT_HEIGHT: u64 = 64;

/// The name of the region the 8080 interface publishes with a `dcx-bit`.
pub const I8080_REGION: &str = "i8080";

/// The commands of Table 9-1.
pub mod cmd {
    /// `00h`: enable the greyscale table `B8h` loaded.
    pub const ENABLE_GRAY: u8 = 0x00;
    /// `15h`: column start and end address.
    pub const SET_COLUMN: u8 = 0x15;
    /// `5Ch`: data that follows goes to GDDRAM.
    pub const WRITE_RAM: u8 = 0x5c;
    /// `5Dh`: data reads come from GDDRAM.
    pub const READ_RAM: u8 = 0x5d;
    /// `75h`: row start and end address.
    pub const SET_ROW: u8 = 0x75;
    /// `A0h`: re-map and dual COM line mode.
    pub const REMAP: u8 = 0xa0;
    /// `A1h`: display start line.
    pub const START_LINE: u8 = 0xa1;
    /// `A2h`: display offset.
    pub const OFFSET: u8 = 0xa2;
    /// `A4h`: entire display off, every pixel `GS0`.
    pub const ALL_OFF: u8 = 0xa4;
    /// `A5h`: entire display on, every pixel `GS15`.
    pub const ALL_ON: u8 = 0xa5;
    /// `A6h`: normal display.
    pub const NORMAL: u8 = 0xa6;
    /// `A7h`: inverse display.
    pub const INVERSE: u8 = 0xa7;
    /// `A8h`: enable partial display.
    pub const PARTIAL_ON: u8 = 0xa8;
    /// `A9h`: exit partial display.
    pub const PARTIAL_OFF: u8 = 0xa9;
    /// `ABh`: function selection (the `VDD` regulator).
    pub const FUNCTION: u8 = 0xab;
    /// `AEh`: sleep mode on, display off.
    pub const DISPLAY_OFF: u8 = 0xae;
    /// `AFh`: sleep mode off, display on.
    pub const DISPLAY_ON: u8 = 0xaf;
    /// `B1h`: phase lengths.
    pub const PHASE: u8 = 0xb1;
    /// `B3h`: front clock divider and oscillator frequency.
    pub const CLOCK: u8 = 0xb3;
    /// `B4h`: display enhancement A.
    pub const ENHANCE_A: u8 = 0xb4;
    /// `B5h`: the GPIO pins.
    pub const GPIO: u8 = 0xb5;
    /// `B6h`: second pre-charge period.
    pub const PRECHARGE2: u8 = 0xb6;
    /// `B8h`: the greyscale table, `GS1`…`GS15`.
    pub const GRAY_TABLE: u8 = 0xb8;
    /// `B9h`: the default linear greyscale table.
    pub const LINEAR_GRAY: u8 = 0xb9;
    /// `BBh`: pre-charge voltage.
    pub const PRECHARGE_V: u8 = 0xbb;
    /// `BEh`: `VCOMH`.
    pub const VCOMH: u8 = 0xbe;
    /// `C1h`: contrast current.
    pub const CONTRAST: u8 = 0xc1;
    /// `C7h`: master contrast current control.
    pub const MASTER_CURRENT: u8 = 0xc7;
    /// `CAh`: multiplex ratio.
    pub const MUX: u8 = 0xca;
    /// `D1h`: display enhancement B.
    pub const ENHANCE_B: u8 = 0xd1;
    /// `FDh`: command lock.
    pub const LOCK: u8 = 0xfd;
}

/// `A0h`'s first parameter: vertical address increment.
pub const REMAP_VERTICAL: u8 = 1 << 0;
/// `A0h`'s first parameter: column address re-map.
pub const REMAP_COLUMN: u8 = 1 << 1;
/// `A0h`'s first parameter: nibble re-map.
pub const REMAP_NIBBLE: u8 = 1 << 2;
/// `A0h`'s first parameter: scan `COM[N-1]` to `COM0`.
pub const REMAP_COM: u8 = 1 << 4;
/// `A0h`'s first parameter: odd/even COM split.
pub const REMAP_COM_SPLIT: u8 = 1 << 5;
/// `A0h`'s second parameter: dual COM line mode. The parameter's other bits
/// are fixed (`* * 0 B4 0 0 0 1`, Table 9-1) and do nothing here.
pub const REMAP_DUAL_COM: u8 = 1 << 4;

/// The linear table `B9h` loads and reset leaves (Figure 8-13): `GS0` and
/// `GS1` zero, then eight DCLKs a level up to `GS15`'s 112.
pub const LINEAR_TABLE: [u8; 16] = {
    let mut t = [0u8; 16];
    let mut n = 2;
    while n < 16 {
        t[n] = (n as u8 - 1) * 8;
        n += 1;
    }
    t
};

/// The pulse width, in DCLKs, that full contrast and full scale turn into an
/// intensity of 255: the linear table's `GS15`.
const FULL_WIDTH: u32 = 112;

/// Which transport a board strapped with `BS[1:0]` (Table 7-2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Interface {
    /// The 8-bit 8080 parallel bus (§8.1.2).
    #[default]
    I8080,
    /// 4-wire SPI: eight-bit words and a `D/C#` pin (§8.1.3).
    Spi4,
    /// 3-wire SPI: nine-bit words whose first bit is `D/C#` (§8.1.4).
    Spi3,
}

impl Interface {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Interface> {
        match name {
            "i8080" => Some(Interface::I8080),
            "spi4" => Some(Interface::Spi4),
            "spi3" => Some(Interface::Spi3),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Interface::I8080 => "i8080",
            Interface::Spi4 => "spi4",
            Interface::Spi3 => "spi3",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["i8080", "spi4", "spi3"];

    /// Whether this is one of the two SPI framings.
    #[must_use]
    pub const fn is_spi(self) -> bool {
        matches!(self, Interface::Spi4 | Interface::Spi3)
    }
}

/// How the glass's rows are bonded to the COM pads (Figures 10-6 and 10-7).
///
/// **A module fact, not a register**: `A[5]` and `B[4]` say what the pads
/// carry, and firmware sets them to match the glass it was built for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ComLayout {
    /// Figure 10-6, case 1: rows 0-63 on the right bank, 64-127 on the left.
    Sequential,
    /// Figure 10-6, case 2: even rows on the right bank, odd on the left.
    OddEven,
    /// Figure 10-7: every row on both banks, at most 64 of them.
    Dual,
}

impl ComLayout {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<ComLayout> {
        match name {
            "sequential" => Some(ComLayout::Sequential),
            "odd-even" => Some(ComLayout::OddEven),
            "dual" => Some(ComLayout::Dual),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            ComLayout::Sequential => "sequential",
            ComLayout::OddEven => "odd-even",
            ComLayout::Dual => "dual",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["sequential", "odd-even", "dual"];
}

/// Which edge of the picture the glass row on `COM0`'s pad is.
///
/// **A board fact**: Figures 10-6 and 10-7 draw the die below the glass and
/// `ROW0` nearest it, which is [`Com0At::Bottom`]; a module mounted the other
/// way up is [`Com0At::Top`], Figure 10-8's drawing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Com0At {
    /// The die along the lower edge, as Figures 10-6 and 10-7 draw it: a
    /// driver sets `A[4]` to put RAM row 0 at the top.
    #[default]
    Bottom,
    /// The die along the upper edge: `A[4] = 0` puts RAM row 0 at the top.
    Top,
}

impl Com0At {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Com0At> {
        match name {
            "bottom" => Some(Com0At::Bottom),
            "top" => Some(Com0At::Top),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Com0At::Bottom => "bottom",
            Com0At::Top => "top",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["bottom", "top"];
}

/// The pin names a machine description wires, beyond the buses' own.
pub mod pin {
    /// The data/command select, `D/C#`, on 4-wire SPI. High is data.
    pub const DC: &str = "dc";
    /// The reset input, `RES#`. Active low (§8.2).
    pub const RES: &str = "res";

    /// Wire line for [`DC`], past the SPI front end's own lines.
    pub const DC_LINE: u32 = 16;
    /// Wire line for [`RES`].
    pub const RES_LINE: u32 = 17;
}

/// Which GDDRAM access `5Ch`/`5Dh` started, if one is in force.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Access {
    #[default]
    None,
    Write,
    Read,
}

impl Access {
    const fn code(self) -> u8 {
        match self {
            Access::None => 0,
            Access::Write => 1,
            Access::Read => 2,
        }
    }

    /// The inverse. An unknown code loads as no access: a snapshot is
    /// untrusted.
    const fn from_code(code: u8) -> Access {
        match code {
            1 => Access::Write,
            2 => Access::Read,
            _ => Access::None,
        }
    }
}

// ---------------------------------------------------------------------------
// Registers
// ---------------------------------------------------------------------------

/// Everything the command set sets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Registers {
    /// `15h`: the column window, start and end, in column addresses.
    pub column: (u8, u8),
    /// `75h`: the row window.
    pub row: (u8, u8),
    /// `A0h`'s two parameters, as written.
    pub remap: (u8, u8),
    /// `A1h`: the display start line.
    pub start_line: u8,
    /// `A2h`: the display offset.
    pub offset: u8,
    /// `A4h`-`A7h`: the display mode, as the command byte.
    pub mode: u8,
    /// `A8h`: the partial display rows, while it is enabled.
    pub partial: Option<(u8, u8)>,
    /// `ABh`.
    pub function: u8,
    /// `AFh` (on) / `AEh` (off, sleep).
    pub display_on: bool,
    /// `B1h`.
    pub phase: u8,
    /// `B3h`.
    pub clock: u8,
    /// `B4h`'s two parameters.
    pub enhance_a: (u8, u8),
    /// `B5h`.
    pub gpio: u8,
    /// `B6h`.
    pub precharge2: u8,
    /// The greyscale table in effect, `GS0`…`GS15`, in DCLKs.
    pub gray: [u8; 16],
    /// `BBh`.
    pub precharge_v: u8,
    /// `BEh`.
    pub vcomh: u8,
    /// `C1h`.
    pub contrast: u8,
    /// `C7h`: the master current's scale factor less one, 0-15.
    pub master_current: u8,
    /// `CAh`: the multiplex ratio less one.
    pub mux: u8,
    /// `D1h`'s two parameters.
    pub enhance_b: (u8, u8),
    /// `FDh`: whether the interface is locked.
    pub locked: bool,
}

impl Default for Registers {
    fn default() -> Registers {
        Registers::new()
    }
}

impl Registers {
    /// The reset values of Table 9-1 and §8.2.
    #[must_use]
    pub const fn new() -> Registers {
        Registers {
            column: (0, (RAM_COLUMNS - 1) as u8),
            row: (0, (RAM_ROWS - 1) as u8),
            // `B` reads `* * 0 B4 0 0 0 1` in Table 9-1: bit 0 is fixed high.
            remap: (0x00, 0x01),
            start_line: 0,
            offset: 0,
            mode: cmd::NORMAL,
            partial: None,
            // `A[0] = 1`: the internal `VDD` regulator [reset].
            function: 0x01,
            // §8.2: "Display is OFF".
            display_on: false,
            // Phase 1 `0100b` (9 DCLKs), phase 2 `0111b` (7 DCLKs).
            phase: 0x74,
            // Divide by 1, oscillator `0101b`.
            clock: 0x50,
            // Internal `VSL`; normal enhancement.
            enhance_a: (0xa2, 0xb5),
            // Both GPIO pins output low.
            gpio: 0x0a,
            precharge2: 0x08,
            gray: LINEAR_TABLE,
            precharge_v: 0x17,
            vcomh: 0x04,
            contrast: 0x7f,
            master_current: 0x0f,
            mux: (RAM_ROWS - 1) as u8,
            enhance_b: (0xa2, 0x20),
            locked: false,
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The SSD1322 as a device.
#[derive(Debug)]
pub struct Ssd1322 {
    shared: Arc<Shared>,
    /// The SPI bit-level front end. Present whatever the interface is, so the
    /// snapshot has one layout; only an SPI board drives it.
    pins: Arc<SlavePins>,
    /// The 8080 pins, on the same terms.
    gpio: Arc<I8080Pins>,
    /// The 8080 port, on `i8080` with a `dcx-bit`.
    i8080: Option<RegionRef>,
    /// The `dc` and `res` pins handed out, kept alive because a net refers to
    /// its sinks weakly (`core::device`).
    control: Mutex<Vec<Arc<ControlSink>>>,
}

/// Everything both halves of the device reach.
struct Shared {
    state: Mutex<State>,
    interface: Interface,
    /// Visible pixels across.
    width: u32,
    /// Visible pixels down.
    height: u32,
    /// The column address of the glass's leftmost pixel.
    col_offset: u32,
    /// How the glass's rows meet the COM pads.
    com_layout: ComLayout,
    /// Which edge of the picture `COM0`'s row is.
    com0_at: Com0At,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("interface", &self.interface)
            .field("width", &self.width)
            .field("height", &self.height)
            .field("com_layout", &self.com_layout)
            .field("com0_at", &self.com0_at);
        match self.state.try_lock() {
            Some(state) => s.field("regs", &state.regs).finish(),
            None => s.field("regs", &"<in use>").finish(),
        }
    }
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// `RAM_ROWS × SEGS` nibbles, two to a byte: `SEG 2i` in the low nibble
    /// of byte `i` of its row, `SEG 2i+1` in the high one.
    ram: Vec<u8>,
    /// How many times the picture has been able to change.
    generation: u64,
    regs: Registers,
    /// `B8h`'s table, waiting for `00h`.
    staged: [u8; 16],
    /// The command collecting parameters, and how many it wants.
    pending: Option<(u8, u8)>,
    /// Parameters gathered so far. At most fifteen (`B8h`).
    args: [u8; 15],
    args_len: u8,
    /// The access `5Ch`/`5Dh` started.
    access: Access,
    /// The column and row the next byte goes to or comes from.
    pointer: (u8, u8),
    /// Which byte of the column's two is next.
    half: u8,
    /// The read pipeline's latch: what the next data read returns.
    latch: u8,
    /// The `D/C#` pin, for 4-wire SPI. High is data.
    dc: Level,
    /// `RES#`. Starts high: a board that ties it to its power-on circuit must
    /// not hold the part in reset by not naming the pin.
    res: Level,
    /// Command bytes Table 9-1 does not list. Diagnostics only.
    unlisted: u32,
}

impl Ssd1322 {
    /// Validate `props` and build the controller.
    ///
    /// Properties:
    ///
    /// * `interface` — `i8080` (the default), `spi4` or `spi3`.
    /// * `width`, `height` — the glass, 256 × 64 by default.
    /// * `col-offset` — the column address of the glass's leftmost pixel. By
    ///   default the glass is centred on the 480 `SEG`s, which for 256 pixels
    ///   is `1Ch`.
    /// * `com-layout` — `sequential`, `odd-even` or `dual`: how the glass's
    ///   rows are bonded to the COM pads ([`ComLayout`]). `dual` by default
    ///   for 64 rows or fewer, `sequential` above.
    /// * `com0-at` — `bottom` (the default) or `top`: which edge of the
    ///   picture the row on `COM0`'s pad is ([`Com0At`]).
    /// * `bus`, `cs` — the named SPI bus and chip select, for `spi4`/`spi3`.
    /// * `dcx-bit` — for `i8080`: which bit of the byte offset within the
    ///   `i8080` region's mapping is `D/C#`. Without it there is no region and
    ///   a board drives the 8080 pins.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property; [`Error::Config`] for an
    /// unknown interface, a zero or oversized dimension, glass that does not
    /// fit the `SEG`s at its offset, an unknown `com-layout` or `com0-at`, a
    /// `dual` layout on more than 64 rows, a chip select out of range, a bus given
    /// to `i8080` or a `dcx-bit` given to SPI, or a `dcx-bit` beyond
    /// [`MAX_DCX_BIT`].
    pub fn new(props: &Props) -> Result<Ssd1322> {
        let mut r = props.reader();
        let interface_name = r.or("interface", String::from("i8080"))?;
        let width: u64 = r.or("width", DEFAULT_WIDTH)?;
        let height: u64 = r.or("height", DEFAULT_HEIGHT)?;
        let col_offset = r.optional::<u64>("col-offset")?;
        let com_layout_name = r.optional_str("com-layout")?.map(String::from);
        let com0_at_name = r.or("com0-at", String::from("bottom"))?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs: u64 = r.or("cs", 0)?;
        let dcx_bit = r.optional::<u64>("dcx-bit")?;
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        let interface = Interface::from_name(&interface_name).ok_or_else(|| {
            bad(alloc::format!(
                "`interface` is `{interface_name}`; BS[1:0] strap one of {:?} (Table 7-2; the \
                 6800 bus is not modelled)",
                Interface::NAMES
            ))
        })?;
        if width == 0 || height == 0 {
            return Err(bad(alloc::format!(
                "a panel is {width}x{height}; both dimensions must be at least 1"
            )));
        }
        if width > u64::from(SEGS) || height > u64::from(RAM_ROWS) {
            return Err(bad(alloc::format!(
                "a panel is {width}x{height}; the part drives {SEGS} SEGs and {RAM_ROWS} COMs \
                 (§1)"
            )));
        }
        let col_offset = col_offset.unwrap_or((u64::from(RAM_COLUMNS) - width.div_ceil(4)) / 2);
        if col_offset * 4 + width > u64::from(SEGS) {
            return Err(bad(alloc::format!(
                "`col-offset` is {col_offset} and the glass is {width} wide; column address \
                 {col_offset} is SEG{} and the part stops at SEG{}",
                col_offset * 4,
                SEGS - 1
            )));
        }
        let com_layout = match com_layout_name {
            None if height <= u64::from(RAM_ROWS / 2) => ComLayout::Dual,
            None => ComLayout::Sequential,
            Some(name) => ComLayout::from_name(&name).ok_or_else(|| {
                bad(alloc::format!(
                    "`com-layout` is `{name}`; Figures 10-6 and 10-7 bond the glass one of \
                     {:?} ways",
                    ComLayout::NAMES
                ))
            })?,
        };
        if com_layout == ComLayout::Dual && height > u64::from(RAM_ROWS / 2) {
            return Err(bad(alloc::format!(
                "the glass is {height} rows high and `com-layout` is `dual`, which puts every row \
                 on a pad of each bank: 64 rows at most (Figure 10-7)"
            )));
        }
        let com0_at = Com0At::from_name(&com0_at_name).ok_or_else(|| {
            bad(alloc::format!(
                "`com0-at` is `{com0_at_name}`; COM0's row is at one of {:?} edges",
                Com0At::NAMES
            ))
        })?;
        if interface.is_spi() && cs >= MAX_CHIP_SELECTS as u64 {
            return Err(bad(alloc::format!(
                "`cs` is {cs}; an SPI bus routes {MAX_CHIP_SELECTS} chip selects"
            )));
        }
        let dcx_bit = match (interface, dcx_bit) {
            (Interface::I8080, Some(bit)) if bit <= u64::from(MAX_DCX_BIT) => Some(bit as u32),
            (Interface::I8080, Some(bit)) => {
                return Err(bad(alloc::format!(
                    "`dcx-bit` is {bit}; an 8080 port decodes D/C# from offset bits \
                     0-{MAX_DCX_BIT}"
                )));
            }
            (_, Some(_)) => {
                return Err(bad(String::from(
                    "`dcx-bit` is for the 8080 interface; on SPI, D/C# is the `dc` pin or the \
                     ninth bit",
                )));
            }
            (_, None) => None,
        };
        if interface == Interface::I8080 && bus_name.is_some() {
            return Err(bad(String::from(
                "`bus` names an SPI bus, and the 8080 interface is not on one: map the `i8080` \
                 region, or wire the 8080 pins",
            )));
        }

        let shared = Arc::new(Shared {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    ram: alloc::vec![0u8; (RAM_ROWS * SEGS / 2) as usize],
                    generation: 0,
                    regs: Registers::new(),
                    staged: LINEAR_TABLE,
                    pending: None,
                    args: [0; 15],
                    args_len: 0,
                    access: Access::None,
                    pointer: (0, 0),
                    half: 0,
                    latch: 0,
                    dc: Level::Low,
                    res: Level::High,
                    unlisted: 0,
                },
            ),
            interface,
            width: width as u32,
            height: height as u32,
            col_offset: col_offset as u32,
            com_layout,
            com0_at,
        });

        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));
        let gpio = Arc::new(I8080Pins::new(
            Arc::clone(&shared) as Arc<dyn I8080Slave>,
            BusWidth::D8,
        ));
        let i8080 = dcx_bit.map(|bit| {
            let port = Port::new(
                Arc::clone(&shared) as Arc<dyn I8080Slave>,
                BusWidth::D8,
                bit,
            );
            Arc::new(Region::io(
                "ssd1322-i8080",
                port.len(),
                Arc::new(port) as Arc<dyn MemOps>,
            ))
        });
        // The SPI bus wants its slaves at construction, for the reason
        // `st7272a` gives; opening one is allocation into this build's own
        // host-object table.
        if let Some(name) = bus_name {
            let bus = spi_buses::attach(props, &name)?;
            bus.attach(
                ChipSelect(cs as u8),
                Arc::clone(&shared) as Arc<dyn SpiSlave>,
            )?;
        }

        Ok(Ssd1322 {
            shared,
            pins,
            gpio,
            i8080,
            control: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        })
    }

    /// How the glass's rows are bonded to the COM pads.
    #[must_use]
    pub fn com_layout(&self) -> ComLayout {
        self.shared.com_layout
    }

    /// Which edge of the picture the row on `COM0`'s pad is.
    #[must_use]
    pub fn com0_at(&self) -> Com0At {
        self.shared.com0_at
    }

    /// Which transport the board strapped.
    #[must_use]
    pub fn interface(&self) -> Interface {
        self.shared.interface
    }

    /// The visible glass, in pixels.
    #[must_use]
    pub fn size(&self) -> (u32, u32) {
        (self.shared.width, self.shared.height)
    }

    /// The column address of the glass's leftmost pixel.
    #[must_use]
    pub fn col_offset(&self) -> u32 {
        self.shared.col_offset
    }

    /// The command set's registers, as they stand.
    #[must_use]
    pub fn registers(&self) -> Registers {
        self.shared.state.lock().regs
    }

    /// The pixel GDDRAM holds for `seg` of `row`, as its four-bit level.
    #[must_use]
    pub fn pixel(&self, row: u32, seg: u32) -> Option<u8> {
        if row >= RAM_ROWS || seg >= SEGS {
            return None;
        }
        Some(nibble(&self.shared.state.lock().ram, row, seg))
    }

    /// The column and row the next byte goes to or comes from.
    #[must_use]
    pub fn pointer(&self) -> (u8, u8) {
        self.shared.state.lock().pointer
    }

    /// How many command bytes named a command Table 9-1 does not list.
    #[must_use]
    pub fn unlisted_commands(&self) -> u32 {
        self.shared.state.lock().unlisted
    }

    /// This part as an 8080 slave, for a test or an embedder that strobes it.
    #[must_use]
    pub fn i8080_slave(&self) -> Arc<dyn I8080Slave> {
        Arc::clone(&self.shared) as Arc<dyn I8080Slave>
    }

    /// The `i8080` region, on `i8080` with a `dcx-bit`.
    #[must_use]
    pub fn i8080_region(&self) -> Option<RegionRef> {
        self.i8080.clone()
    }

    /// The 8080 pins, for a test or an embedder that drives them directly.
    #[must_use]
    pub fn i8080_pins(&self) -> &Arc<I8080Pins> {
        &self.gpio
    }

    /// This part as an SPI slave, for a test or an embedder that owns its bus.
    #[must_use]
    pub fn spi_slave(&self) -> Arc<dyn SpiSlave> {
        Arc::clone(&self.shared) as Arc<dyn SpiSlave>
    }

    /// The SPI pins, for a controller that drives them directly.
    #[must_use]
    pub fn pins(&self) -> &Arc<SlavePins> {
        &self.pins
    }

    /// This part as a picture.
    #[must_use]
    pub fn panel(&self) -> Arc<dyn Panel> {
        Arc::clone(&self.shared) as Arc<dyn Panel>
    }

    /// Drive `D/C#` without a wire, for a 4-wire SPI test.
    pub fn set_dc(&self, level: Level) {
        self.shared.state.lock().dc = level;
    }

    /// Feed one byte in, as any transport would. `data` is `D/C#`.
    pub fn feed(&self, data: bool, byte: u8) {
        self.shared.feed(data, byte);
    }
}

/// The nibble at `seg` of `row`.
fn nibble(ram: &[u8], row: u32, seg: u32) -> u8 {
    let byte = ram[(row * SEGS / 2 + seg / 2) as usize];
    if seg & 1 == 0 { byte & 0x0f } else { byte >> 4 }
}

/// Set the nibble at `seg` of `row`.
fn set_nibble(ram: &mut [u8], row: u32, seg: u32, value: u8) {
    let byte = &mut ram[(row * SEGS / 2 + seg / 2) as usize];
    if seg & 1 == 0 {
        *byte = (*byte & 0xf0) | (value & 0x0f);
    } else {
        *byte = (*byte & 0x0f) | (value << 4);
    }
}

/// Which `SEG`s, within a column's four, the high and low nibbles of byte
/// `half` of that column land on (Figure 10-5; see the module docs).
const fn lanes(half: u8, nibble_remap: bool) -> (u32, u32) {
    match (nibble_remap, half) {
        (false, 0) => (3, 2),
        (false, _) => (1, 0),
        (true, 0) => (0, 1),
        (true, _) => (2, 3),
    }
}

// ---------------------------------------------------------------------------
// The command set
// ---------------------------------------------------------------------------

impl Shared {
    /// One byte from any transport.
    fn feed(&self, data: bool, byte: u8) {
        let mut state = self.state.lock();
        if data {
            self.data(&mut state, byte);
        } else {
            self.command(&mut state, byte);
        }
    }

    /// A command byte (`D/C#` low).
    fn command(&self, state: &mut State, byte: u8) {
        // §10.1.27: locked, everything but `FDh` is ignored.
        if state.regs.locked && byte != cmd::LOCK {
            return;
        }
        // A new command abandons one still collecting parameters, and ends a
        // RAM access (§10.1.3, "until another command is written").
        state.pending = None;
        state.args_len = 0;
        state.access = Access::None;
        match parameters(byte) {
            0 => self.apply(state, byte, &[]),
            n => state.pending = Some((byte, n)),
        }
    }

    /// A data byte (`D/C#` high): a parameter, display data, or nothing.
    fn data(&self, state: &mut State, byte: u8) {
        if let Some((cmd, wanted)) = state.pending {
            let at = state.args_len as usize;
            if at < state.args.len() {
                state.args[at] = byte;
            }
            state.args_len += 1;
            if state.args_len >= wanted {
                let args = state.args;
                let len = (state.args_len as usize).min(args.len());
                state.pending = None;
                state.args_len = 0;
                self.apply(state, cmd, &args[..len]);
            }
            return;
        }
        if state.regs.locked || state.access != Access::Write {
            return;
        }
        self.write_ram(state, byte);
    }

    /// One byte into GDDRAM at the pointer (§8.3.2, Figure 10-5).
    fn write_ram(&self, state: &mut State, byte: u8) {
        let (col, row) = state.pointer;
        if u32::from(col) < RAM_COLUMNS && u32::from(row) < RAM_ROWS {
            let (hi, lo) = lanes(state.half, state.regs.remap.0 & REMAP_NIBBLE != 0);
            let base = u32::from(col) * 4;
            set_nibble(&mut state.ram, u32::from(row), base + hi, byte >> 4);
            set_nibble(&mut state.ram, u32::from(row), base + lo, byte & 0x0f);
            state.generation = state.generation.wrapping_add(1);
        }
        Self::step(state);
    }

    /// The byte at the pointer, as a read assembles it.
    fn fetch(state: &State) -> u8 {
        let (col, row) = state.pointer;
        if u32::from(col) >= RAM_COLUMNS || u32::from(row) >= RAM_ROWS {
            return 0;
        }
        let (hi, lo) = lanes(state.half, state.regs.remap.0 & REMAP_NIBBLE != 0);
        let base = u32::from(col) * 4;
        (nibble(&state.ram, u32::from(row), base + hi) << 4)
            | nibble(&state.ram, u32::from(row), base + lo)
    }

    /// Move on one byte: the second of a column moves the pointer (§10.1.5,
    /// §10.1.6, Figures 10-3 and 10-4).
    fn step(state: &mut State) {
        state.half ^= 1;
        if state.half != 0 {
            return;
        }
        let regs = &state.regs;
        let (mut col, mut row) = state.pointer;
        let (c0, c1) = regs.column;
        let (r0, r1) = regs.row;
        if regs.remap.0 & REMAP_VERTICAL == 0 {
            if col >= c1 {
                col = c0;
                row = if row >= r1 { r0 } else { row + 1 };
            } else {
                col += 1;
            }
        } else if row >= r1 {
            row = r0;
            col = if col >= c1 { c0 } else { col + 1 };
        } else {
            row += 1;
        }
        state.pointer = (col, row);
    }

    /// Carry out a complete command.
    fn apply(&self, state: &mut State, cmd: u8, args: &[u8]) {
        let a = args.first().copied().unwrap_or(0);
        let b = args.get(1).copied().unwrap_or(0);
        let regs = &mut state.regs;
        // Whether the picture could have moved; a pointer move or an inert
        // analogue parameter leaves it clear.
        let mut visible = false;
        match cmd {
            cmd::ENABLE_GRAY => {
                regs.gray = state.staged;
                visible = true;
            }
            cmd::SET_COLUMN => {
                regs.column = (a & 0x7f, b & 0x7f);
                state.pointer.0 = regs.column.0;
                state.half = 0;
            }
            cmd::SET_ROW => {
                regs.row = (a & 0x7f, b & 0x7f);
                state.pointer.1 = regs.row.0;
                state.half = 0;
            }
            cmd::WRITE_RAM => {
                state.access = Access::Write;
                state.half = 0;
            }
            cmd::READ_RAM => {
                state.access = Access::Read;
                state.half = 0;
            }
            cmd::REMAP => {
                regs.remap = (a, b);
                visible = true;
            }
            cmd::START_LINE => {
                regs.start_line = a & 0x7f;
                visible = true;
            }
            cmd::OFFSET => {
                regs.offset = a & 0x7f;
                visible = true;
            }
            cmd::ALL_OFF..=cmd::INVERSE => {
                regs.mode = cmd;
                visible = true;
            }
            cmd::PARTIAL_ON => regs.partial = Some((a & 0x7f, b & 0x7f)),
            cmd::PARTIAL_OFF => regs.partial = None,
            cmd::FUNCTION => regs.function = a,
            cmd::DISPLAY_OFF => {
                regs.display_on = false;
                visible = true;
            }
            cmd::DISPLAY_ON => {
                regs.display_on = true;
                visible = true;
            }
            cmd::PHASE => regs.phase = a,
            cmd::CLOCK => regs.clock = a,
            cmd::ENHANCE_A => regs.enhance_a = (a, b),
            cmd::GPIO => regs.gpio = a & 0x0f,
            cmd::PRECHARGE2 => regs.precharge2 = a & 0x0f,
            cmd::GRAY_TABLE => {
                // `GS1`…`GS15`; `GS0` has no drive phase at all (§8.8).
                state.staged = [0; 16];
                for (slot, byte) in state.staged[1..].iter_mut().zip(args) {
                    *slot = *byte;
                }
            }
            cmd::LINEAR_GRAY => {
                regs.gray = LINEAR_TABLE;
                state.staged = LINEAR_TABLE;
                visible = true;
            }
            cmd::PRECHARGE_V => regs.precharge_v = a & 0x1f,
            cmd::VCOMH => regs.vcomh = a & 0x07,
            cmd::CONTRAST => {
                regs.contrast = a;
                visible = true;
            }
            cmd::MASTER_CURRENT => {
                regs.master_current = a & 0x0f;
                visible = true;
            }
            cmd::MUX => {
                // 16MUX to 128MUX: `A[6:0]` from 15 (Table 9-1).
                regs.mux = (a & 0x7f).max(15);
                visible = true;
            }
            cmd::ENHANCE_B => regs.enhance_b = (a, b),
            cmd::LOCK => regs.locked = a & 0x04 != 0,
            _ => state.unlisted = state.unlisted.saturating_add(1),
        }
        if visible {
            state.generation = state.generation.wrapping_add(1);
        }
    }

    /// What `RES#` low does (§8.2): every register to its reset value, no
    /// command in flight, no access. GDDRAM is not listed among the things
    /// reset initialises, and survives.
    fn hardware_reset(state: &mut State) {
        state.regs = Registers::new();
        state.staged = LINEAR_TABLE;
        state.pending = None;
        state.args_len = 0;
        state.access = Access::None;
        state.pointer = (0, 0);
        state.half = 0;
        state.generation = state.generation.wrapping_add(1);
    }

    /// The RAM rows picture row `y` shows: one for each COM pad its glass row
    /// is bonded to, `None` where that pad's line is not scanned (module
    /// docs, *Rows*).
    fn ram_rows(&self, regs: &Registers, y: u32) -> [Option<u32>; 2] {
        // The glass row, counted from the die.
        let g = match self.com0_at {
            Com0At::Bottom => self.height - 1 - y,
            Com0At::Top => y,
        };
        let bank = RAM_ROWS / 2;
        let split = regs.remap.0 & REMAP_COM_SPLIT != 0;
        let dual = regs.remap.1 & REMAP_DUAL_COM != 0;
        // The line each bank's pad `j` carries (§10.1.6, Figure 10-7).
        let right = |j: u32| if split { 2 * j } else { j };
        let left = |j: u32| {
            if dual {
                right(j)
            } else if split {
                2 * j + 1
            } else {
                bank + j
            }
        };
        let pads = match self.com_layout {
            ComLayout::Sequential if g < bank => [Some(right(g)), None],
            ComLayout::Sequential => [Some(left(g - bank)), None],
            ComLayout::OddEven if g % 2 == 0 => [Some(right(g / 2)), None],
            ComLayout::OddEven => [Some(left(g / 2)), None],
            ComLayout::Dual => [Some(right(g)), Some(left(g))],
        };
        pads.map(|com| com.and_then(|com| Self::scanned(regs, com)))
    }

    /// The RAM row `COM`*com* shows, if its line is scanned at all
    /// (§10.1.6-§10.1.8, §10.1.25).
    fn scanned(regs: &Registers, com: u32) -> Option<u32> {
        let mux = u32::from(regs.mux) + 1;
        // `A[4]`: `COM[N-1]` to `COM0`.
        let com = if regs.remap.0 & REMAP_COM != 0 {
            (mux + RAM_ROWS - 1 - com) % RAM_ROWS
        } else {
            com
        };
        let scan = (com + u32::from(regs.offset)) % RAM_ROWS;
        (scan < mux).then(|| (u32::from(regs.start_line) + scan) % RAM_ROWS)
    }

    /// The intensity one greyscale level lights at (§8.6, §8.8).
    fn intensity(regs: &Registers, level: u8) -> u8 {
        if level == 0 {
            return 0;
        }
        let width = u32::from(regs.gray[usize::from(level & 0x0f)]);
        let scale = u32::from(regs.master_current) + 1;
        let lit = u32::from(regs.contrast) * scale * width / (16 * FULL_WIDTH);
        lit.min(255) as u8
    }
}

/// How many parameter bytes a command takes (Table 9-1).
const fn parameters(cmd: u8) -> u8 {
    match cmd {
        cmd::SET_COLUMN
        | cmd::SET_ROW
        | cmd::REMAP
        | cmd::PARTIAL_ON
        | cmd::ENHANCE_A
        | cmd::ENHANCE_B => 2,
        cmd::START_LINE
        | cmd::OFFSET
        | cmd::FUNCTION
        | cmd::PHASE
        | cmd::CLOCK
        | cmd::GPIO
        | cmd::PRECHARGE2
        | cmd::PRECHARGE_V
        | cmd::VCOMH
        | cmd::CONTRAST
        | cmd::MASTER_CURRENT
        | cmd::MUX
        | cmd::LOCK => 1,
        cmd::GRAY_TABLE => 15,
        _ => 0,
    }
}

// ---------------------------------------------------------------------------
// The picture
// ---------------------------------------------------------------------------

impl Panel for Shared {
    fn geometry(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    fn generation(&self) -> u64 {
        self.state.lock().generation
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        if y >= self.height {
            return;
        }
        let state = self.state.lock();
        let regs = &state.regs;
        let width = (self.width as usize).min(dst.len());
        // §10.1.13: display off drives no segment.
        if !regs.display_on {
            dst[..width].fill([0; 3]);
            return;
        }
        // The rows: module docs, *Rows*.
        let rows = match self.ram_rows(regs, y) {
            [Some(a), Some(b)] if a == b => [Some(a), None],
            [None, b] => [b, None],
            rows => rows,
        };
        let Some(first) = rows[0] else {
            dst[..width].fill([0; 3]);
            return;
        };
        let column_remap = regs.remap.0 & REMAP_COLUMN != 0;
        let lit = |row: u32, at: u32| -> u8 {
            let stored = nibble(&state.ram, row, at);
            let level = match regs.mode {
                cmd::ALL_OFF => 0,
                cmd::ALL_ON => 15,
                cmd::INVERSE => 15 - stored,
                _ => stored,
            };
            Self::intensity(regs, level)
        };
        for (x, out) in dst[..width].iter_mut().enumerate() {
            let seg = self.col_offset * 4 + x as u32;
            let at = if column_remap { SEGS - 1 - seg } else { seg };
            // A row on two pads scanning different lines: the brighter.
            let i = match rows[1] {
                Some(second) => lit(first, at).max(lit(second, at)),
                None => lit(first, at),
            };
            *out = [i, i, i];
        }
    }
}

// ---------------------------------------------------------------------------
// The transports
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        // §8.1.3: SDIN shifted in on every rising edge of SCLK, D7 first —
        // mode 0, MSB first; §8.1.4 puts D/C# in front as a ninth bit.
        let bits = if self.interface == Interface::Spi3 {
            9
        } else {
            8
        };
        Format::new(Mode::Mode0, bits, BitOrder::MsbFirst)
    }

    fn select(&self, _selected: bool) {
        // Each byte acts as it completes; nothing commits on CS.
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let (data, byte) = match self.interface {
            Interface::Spi3 => (mosi & 0x100 != 0, (mosi & 0xff) as u8),
            // §8.1.3: D/C# is sampled with the eighth bit. Read and released
            // before `feed`, which takes the same lock.
            _ => {
                let dc = self.state.lock().dc.is_high();
                (dc, (mosi & 0xff) as u8)
            }
        };
        self.feed(data, byte);
        // The serial interface is write-only: nothing drives a MISO.
        u32::MAX
    }

    fn peek(&self) -> u32 {
        u32::MAX
    }

    /// Yes: GDDRAM and the registers move with the order of the bits and
    /// nothing timed, there is no output, and `dc` and `res` catch the master
    /// up before they land ([`ControlSink`]).
    fn frame_level(&self) -> bool {
        true
    }
}

impl I8080Slave for Shared {
    fn write(&self, dcx: bool, data: u16) {
        self.feed(dcx, data as u8);
    }

    fn read(&self, dcx: bool) -> u16 {
        if !dcx {
            // "Read status", with no bits defined: module docs, *Reads*.
            return 0;
        }
        let mut state = self.state.lock();
        let out = state.latch;
        if state.access == Access::Read && !state.regs.locked {
            state.latch = Self::fetch(&state);
            Self::step(&mut state);
        }
        u16::from(out)
    }

    fn peek(&self, dcx: bool) -> u16 {
        if dcx {
            u16::from(self.state.lock().latch)
        } else {
            0
        }
    }
}

/// The `dc` or `res` input.
struct ControlSink {
    shared: Arc<Shared>,
    /// The SPI pins, so a level here catches up a master delivering a frame
    /// late before it lands (`crate::bus::spi`, *Frame-level delivery*).
    pins: Arc<SlavePins>,
    line: u32,
}

impl fmt::Debug for ControlSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ControlSink")
            .field("line", &self.line)
            .finish()
    }
}

impl WireSink for ControlSink {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.pins.catch_up();
        let mut state = self.shared.state.lock();
        match self.line {
            pin::DC_LINE => state.dc = level,
            pin::RES_LINE => {
                let was = state.res;
                state.res = level;
                // §8.2: the chip initialises while RES# is low; modelled on
                // the falling edge.
                if was.is_high() && level.is_low() {
                    Shared::hardware_reset(&mut state);
                }
            }
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Ssd1322 {
    fn class(&self) -> &'static DeviceClass {
        &SSD1322_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.shared.state.lock();
            Shared::hardware_reset(&mut state);
            state.latch = 0;
        }
        self.pins.reset();
        self.gpio.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock();
        // The framebuffer is architectural state (`crate::dev::lcd::panel`).
        w.write_bytes(&state.ram)?;
        w.write_u64(state.generation)?;
        let r = &state.regs;
        for byte in [
            r.column.0,
            r.column.1,
            r.row.0,
            r.row.1,
            r.remap.0,
            r.remap.1,
            r.start_line,
            r.offset,
            r.mode,
        ] {
            w.write_u8(byte)?;
        }
        w.write_bool(r.partial.is_some())?;
        let partial = r.partial.unwrap_or((0, 0));
        w.write_u8(partial.0)?;
        w.write_u8(partial.1)?;
        for byte in [
            r.function,
            u8::from(r.display_on),
            r.phase,
            r.clock,
            r.enhance_a.0,
            r.enhance_a.1,
            r.gpio,
            r.precharge2,
        ] {
            w.write_u8(byte)?;
        }
        w.write_all(&r.gray)?;
        for byte in [
            r.precharge_v,
            r.vcomh,
            r.contrast,
            r.master_current,
            r.mux,
            r.enhance_b.0,
            r.enhance_b.1,
            u8::from(r.locked),
        ] {
            w.write_u8(byte)?;
        }
        w.write_all(&state.staged)?;
        let (cmd, wanted) = state.pending.unwrap_or((0, 0));
        w.write_bool(state.pending.is_some())?;
        w.write_u8(cmd)?;
        w.write_u8(wanted)?;
        w.write_all(&state.args)?;
        w.write_u8(state.args_len)?;
        w.write_u8(state.access.code())?;
        w.write_u8(state.pointer.0)?;
        w.write_u8(state.pointer.1)?;
        w.write_u8(state.half)?;
        w.write_u8(state.latch)?;
        w.write_u32(state.unlisted)?;
        drop(state);
        let (rx, tx, count, selected, sck, mosi, loaded) = self.pins.snapshot();
        w.write_u32(rx)?;
        w.write_u32(tx)?;
        w.write_u8(count)?;
        w.write_bool(selected)?;
        w.write_bool(sck)?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)?;
        // `dc` and `res` are other devices' levels, re-driven on restore.
        self.gpio.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ram = r.read_bytes()?.to_vec();
        let generation = r.read_u64()?;
        let mut regs = Registers::new();
        regs.column = (r.read_u8()?, r.read_u8()?);
        regs.row = (r.read_u8()?, r.read_u8()?);
        regs.remap = (r.read_u8()?, r.read_u8()?);
        regs.start_line = r.read_u8()? & 0x7f;
        regs.offset = r.read_u8()? & 0x7f;
        regs.mode = r.read_u8()?;
        // Both always written, so both always read.
        let has_partial = r.read_bool()?;
        let partial = (r.read_u8()?, r.read_u8()?);
        regs.partial = has_partial.then_some(partial);
        regs.function = r.read_u8()?;
        regs.display_on = r.read_u8()? != 0;
        regs.phase = r.read_u8()?;
        regs.clock = r.read_u8()?;
        regs.enhance_a = (r.read_u8()?, r.read_u8()?);
        regs.gpio = r.read_u8()?;
        regs.precharge2 = r.read_u8()?;
        regs.gray.copy_from_slice(r.take(16)?);
        regs.precharge_v = r.read_u8()?;
        regs.vcomh = r.read_u8()?;
        regs.contrast = r.read_u8()?;
        regs.master_current = r.read_u8()? & 0x0f;
        regs.mux = r.read_u8()? & 0x7f;
        regs.enhance_b = (r.read_u8()?, r.read_u8()?);
        regs.locked = r.read_u8()? != 0;
        let mut staged = [0u8; 16];
        staged.copy_from_slice(r.take(16)?);
        let has_pending = r.read_bool()?;
        let cmd = r.read_u8()?;
        let wanted = r.read_u8()?;
        let mut args = [0u8; 15];
        args.copy_from_slice(r.take(15)?);
        let args_len = r.read_u8()?;
        let access = Access::from_code(r.read_u8()?);
        let pointer = (r.read_u8()?, r.read_u8()?);
        let half = r.read_u8()? & 1;
        let latch = r.read_u8()?;
        let unlisted = r.read_u32()?;
        let pins = (
            r.read_u32()?,
            r.read_u32()?,
            r.read_u8()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
        );
        {
            let mut state = self.shared.state.lock();
            // A chunk is untrusted: a RAM of the wrong size is refused
            // rather than indexed past.
            if ram.len() == state.ram.len() {
                state.ram = ram;
            }
            state.generation = generation;
            state.regs = regs;
            state.staged = staged;
            state.pending = has_pending.then_some((cmd, wanted));
            state.args = args;
            state.args_len = args_len.min(15);
            state.access = access;
            state.pointer = pointer;
            state.half = half;
            state.latch = latch;
            state.unlisted = unlisted;
        }
        self.pins.restore(pins);
        // Re-drives the data lines, so no lock may be held here.
        self.gpio.load(r)
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            I8080_REGION => self.i8080.clone(),
            _ => None,
        }
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let control = |line: u32| -> SinkPin {
            let pin = Arc::new(ControlSink {
                shared: Arc::clone(&self.shared),
                pins: Arc::clone(&self.pins),
                line,
            });
            self.control.lock().push(Arc::clone(&pin));
            SinkPin {
                sink: pin as Arc<dyn WireSink>,
                line,
            }
        };
        let interface = self.shared.interface;
        match port {
            pin::RES => Some(control(pin::RES_LINE)),
            // Table 8-1: D/C# is a pin on 4-wire SPI and 8080 (where it is
            // the front end's `dcx`), tied low on 3-wire SPI.
            pin::DC if interface == Interface::Spi4 => Some(control(pin::DC_LINE)),
            spi_pin::SCK_NAME if interface.is_spi() => Some(SinkPin {
                sink: self.pins.sink(spi_pin::SCK),
                line: spi_pin::SCK,
            }),
            spi_pin::MOSI_NAME if interface.is_spi() => Some(SinkPin {
                sink: self.pins.sink(spi_pin::MOSI),
                line: spi_pin::MOSI,
            }),
            spi_pin::CS_NAME if interface.is_spi() => Some(SinkPin {
                sink: self.pins.sink(spi_pin::CS),
                line: spi_pin::CS,
            }),
            _ if interface == Interface::I8080 => self.gpio.port_sink(port),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if self.shared.interface == Interface::I8080 && self.gpio.connect_port(port, source) {
            return Ok(());
        }
        Err(Error::Config {
            at: String::from(port),
            message: alloc::format!(
                "an SSD1322 on `{}` drives nothing there: the serial interfaces are write-only \
                 (§8.1.3), and on the 8080 bus only `d0`…`d7` are outputs",
                self.shared.interface.name()
            ),
        })
    }

    fn announce(&self, port: &str) {
        self.gpio.announce_port(port);
    }
}

impl Instance for Ssd1322 {}

/// The `solomon.ssd1322` device class.
pub static SSD1322_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Solomon Systech SSD1322 480x128 16-level greyscale OLED controller: 4-bit GDDRAM, \
              re-maps, greyscale table, on the 8080 bus (mapped or GPIO pins) or SPI",
    properties: &[
        PropertySpec {
            name: "interface",
            kind: ValueKind::Str,
            required: false,
            summary: "i8080 (default), spi4 (a D/C# pin) or spi3 (nine-bit words) — BS[1:0], \
                      Table 7-2",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "visible pixels across (default 256)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "visible pixels down (default 64)",
        },
        PropertySpec {
            name: "col-offset",
            kind: ValueKind::Uint,
            required: false,
            summary: "the column address of the leftmost pixel (default: centred, 0x1c for 256)",
        },
        PropertySpec {
            name: "com-layout",
            kind: ValueKind::Str,
            required: false,
            summary: "sequential, odd-even or dual: how the glass's rows are bonded to the COM \
                      pads, Figures 10-6/10-7 (default dual for <= 64 rows, else sequential)",
        },
        PropertySpec {
            name: "com0-at",
            kind: ValueKind::Str,
            required: false,
            summary: "bottom (default, Figures 10-6/10-7: the die below the glass) or top: \
                      which edge of the picture COM0's row is",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus to attach to, for spi4/spi3",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select on that bus (default 0)",
        },
        PropertySpec {
            name: "dcx-bit",
            kind: ValueKind::Uint,
            required: false,
            summary: "i8080: which bit of the byte offset within the `i8080` mapping is D/C#. \
                      Without it, no region: the board drives the csx/dcx/wrx/rdx/d pins",
        },
    ],
    construct: |props| Ok(Box::new(Ssd1322::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static SSD1322_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(Ssd1322::new(props)?);
        let panel = device.panel();
        Ok(Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
};

/// Add [`SSD1322_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&SSD1322_CLASS)
}

/// Bind [`SSD1322_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ssd1322::new(props)?)))
}

/// What the validator should know about `solomon.ssd1322`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("interface", ValueKind::Str).values(Interface::NAMES))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, u64::from(SEGS)))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, u64::from(RAM_ROWS)))
        .prop(PropSchema::new("col-offset", ValueKind::Uint).range(0, u64::from(RAM_COLUMNS) - 1))
        .prop(PropSchema::new("com-layout", ValueKind::Str).values(ComLayout::NAMES))
        .prop(PropSchema::new("com0-at", ValueKind::Str).values(Com0At::NAMES))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("dcx-bit", ValueKind::Uint).range(0, u64::from(MAX_DCX_BIT)))
        .region(I8080_REGION)
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(pin::DC, PortDir::In)
        .port(pin::RES, PortDir::In)
        .port(i8080_pin::CSX_NAME, PortDir::In)
        .port(i8080_pin::DCX_NAME, PortDir::In)
        .port(i8080_pin::WRX_NAME, PortDir::In)
        .port(i8080_pin::RDX_NAME, PortDir::In)
        .port_bank(i8080_pin::DATA_PREFIX, PortDir::InOut, 8)
}
