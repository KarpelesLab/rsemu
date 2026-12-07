//! The Solomon Systech SSD1306 / SSD1309 and the Sino Wealth SH1106 and
//! SH1107: the monochrome OLED controller on more hobby boards than anything
//! else.
//!
//! 128×64 or 128×32 dots of white-on-black OLED, driven over 4-wire SPI, 3-wire
//! SPI or I²C, with the picture held in the **controller's own GDDRAM** — which
//! is the whole reason this device exists in the tree and is not another
//! [`st7272a`](crate::dev::sitronix::st7272a). Nothing in guest memory is the
//! screen; the guest *sends* the screen, a byte at a time, and the panel keeps
//! it. See [`crate::dev::lcd::panel`] for what that costs and what it buys.
//!
//! # Sources
//!
//! * Solomon Systech **SSD1306** Advance Information, Rev 1.1 (April 2008),
//!   cited as §.
//! * Solomon Systech **SSD1309** Advance Information, Rev 1.1 (July 2011),
//!   cited as "SSD1309 §n" / "SSD1309 Table n". The SSD1306's command set with
//!   a handful of differences, and so a [`Variant`] of this model rather than a
//!   file — see "The SSD1309" below.
//! * Sino Wealth **SH1106** datasheet Rev 0.1, for the differences [`Variant`]
//!   names. It is a *different vendor's* part and not a Solomon one; it lives
//!   here because a driver treats it as an SSD1306 with two quirks, and
//!   splitting it into its own file would duplicate nine hundred lines to
//!   express a column offset.
//!
//! * Solomon Systech **SSD1312** Advance Information, Rev 1.0 (January 2019),
//!   cited as "SSD1312 §n" from its Appendix III command descriptions, and
//!   "SSD1312 Table 1-1" for its command table — see "The SSD1312" below.
//!   Its init and frame sequence as the BitBox02 Nova sends it is from the
//!   issue that asked for it (#202), which quotes BitBox02 firmware
//!   `src/ui/oled/ssd1312.c` (Apache-2.0); no code was taken from it.
//!
//! * Sino Wealth **SH1107** datasheet V2.1, cited as "SH1107 §n" by the
//!   numbered command of its Command Descriptions. It is the SH1106's command
//!   set on a **128 × 128** RAM with the axes turned — see "The SH1107" below.
//!
//! No emulator was consulted (`ROADMAP.md` §1).
//!
//! # The SH1107
//!
//! The SH1107's display RAM is 128 × 128 bits: sixteen pages (`B0h`-`BFh`)
//! of 128 columns (`00h`-`0Fh` and `10h`-`17h`), a data byte one column of
//! one page, `D0` first, as on the others. What is different is which way
//! round they meet the glass. Its segment remap "changes the relationship
//! between RAM page address and segment driver", and "the direction of both
//! page and byte are reversed" with it (SH1107 §5, §3), so the page and its
//! bits run along the **segments**; its start line "specifies the column
//! address to determine the initial display line or COM0" (SH1107 §17), so a
//! **column is a common line**. A 128-wide, 64-high module therefore takes
//! 64 columns of 16 bytes each, and the reads here follow that:
//!
//! ```text
//!   row counter k (0..mux) ──DCh──► RAM column (start + k)
//!   k ──C0h/C8h (127 - k)──► s ──D3h (+ offset)──► COM pad
//!   page·8 + bit ──A0h/A1h (127 - r)──► SEG pad
//! ```
//!
//! The offset maps the start line onto a COM pad ("if COM16 is the display
//! start line, the value should be 10H", SH1107 §9) and the reversed scan
//! runs the 128 pads backwards (Table 8). Which pads the glass is bonded to is
//! a board fact: `com-base` is the COM pad under the glass's top row (the
//! rows following up the pads, modulo 128), and `seg-flip` puts SEG127 under
//! its left column (on this part alone it counts from SEG127 whatever the
//! width, as its 128 segments have no column offset). The other differences from the SH1106 are commands:
//! `20h`/`21h` choose page or vertical addressing with no parameter
//! (SH1107 §3), vertical addressing wraps the page **without** moving the
//! column, the start line is the two-byte `DCh` (SH1107 §17; `40h`-`7Fh` are
//! not commands), `A8h` and `D3h` take seven bits, `C0h`-`CFh` read bit 3
//! only, and `E0h`/`EEh` (read-modify-write) are accepted and, with no read
//! path on a write-only bus, do nothing. The reset values are the SH1107's
//! own: contrast `80h`, multiplex 128, clock `50h`, VCOM `35h` (SH1107
//! command table).
//!
//! # The SSD1309
//!
//! Its Rev 1.1 command table (Table 9-1 to 9-5) is the SSD1306's, except:
//!
//! * **`26h`/`27h` and `29h`/`2Ah` take seven bytes**, A..G (SSD1309 §10.23,
//!   §10.24): the SSD1306's six and five, plus a start (`F`) and end (`G`)
//!   column. `29h`'s `A` is no longer a dummy but "horizontal scroll by one
//!   column or not". A stream counted the SSD1306's way runs `F` and `G` as
//!   commands, and `G`'s usual `7Fh` lands as start line 63.
//! * **`2Ch`/`2Dh`**, content scroll: seven bytes in the same layout, and it
//!   moves the RAM window one column right or left, once, on the spot
//!   (SSD1309 §10.28). This one is modelled, because it changes GDDRAM.
//! * **`DCh`** sets a GPIO pin's mode and **`FDh`** locks the interface; both
//!   take one byte. While locked (`FDh` with `A[2]` set) the part ignores every
//!   data byte and every command but `FDh` (SSD1309 §10.22).
//! * **No `8Dh`**: VCC is external and there is no charge pump. The table
//!   lists no such command, so it is counted as unlisted — but taken *with*
//!   its parameter byte, because firmware ported from an SSD1306 sends
//!   `8Dh 14h` and the alternative reading runs `14h` as a column address.
//! * The reset clock is `70h` and the reset VCOMH level `34h` (Table 9-5); the
//!   scroll interval table differs too (`100b` = 2 frames … `111b` = 1), which
//!   matters only to a model that animates, and this one does not.
//!
//! # The SSD1312
//!
//! The same 128 × 64 GDDRAM in eight pages and the same display path —
//! `40h` start line, `D3h` offset, `A0h`/`A1h`, `C0h`/`C8h` (SSD1312 §6.7,
//! Tables 2-1/2-2) — so a stream of page-mode frames draws exactly what it
//! would on an SSD1306. Its command table (Table 1-1) differs in:
//!
//! * **`20h`** takes `A[3]` and `A[1:0]`: `02h` page mode (reset), `01h`
//!   *COM-page H-mode*, which is the SSD1306's vertical mode (page first,
//!   then the "row" — a RAM column), and `09h` *SEG-page H-mode*, which has
//!   no SSD1306 counterpart: a byte is eight segments of one common line,
//!   the pointer walks 64 commons then steps to the next of sixteen
//!   SEG-pages (§2.1.3, Figures 2-4/2-6). `00h`, the SSD1306's horizontal
//!   mode, is "invalid" and ignored.
//! * **`21h`/`22h`** are a "line" range of seven bits and a page range of
//!   four, read as rows 0-127 / pages 0-7 in COM-page mode and as commons
//!   0-63 / SEG-pages 0-15 in SEG-page mode; their resets (127/7 or 63/15)
//!   are per mode, so one register pair holds 127/15 and each mode clamps.
//! * **`10h`-`17h`** carry three column bits; `18h`-`1Fh` are not listed.
//! * **`ADh`** selects internal or external IREF and **`FDh`** locks the
//!   interface, one byte each; **`8Dh`** is still the charge pump.
//! * **No scroll commands**: `26h`-`2Fh` and `A3h` are unlisted.
//! * `D9h` counts in pairs of DCLK and `DAh` configures *SEG* pins rather
//!   than COM pins (§2.1.18, §2.1.19); both are recorded and inert, like
//!   the SSD1306's. The resets differ (`8Dh` `12h`, `DAh` `10h`).
//!
//! # GDDRAM, and the one thing everyone gets wrong
//!
//! §8.7: the display RAM is **page addressed**. A page is eight rows; a byte is
//! one column of one page, `D0` the topmost of its eight rows and `D7` the
//! bottom. 128 columns × 8 pages is a 128×64 screen.
//!
//! The SSD1306 has exactly 128 columns of RAM. **The SH1106 has 132**, and a
//! 128-pixel module wires the glass to `SEG2`..`SEG129` — so every address is
//! two columns further along than the same driver would put it on an SSD1306,
//! and a driver written for one produces a two-pixel-shifted, two-pixel-clipped
//! picture on the other. That is [`Variant::column_offset`], it is the single
//! most reported bug in every SSD1306 library, and
//! `the_sh1106_shifts_the_visible_window_two_columns` is the test.
//!
//! # Addressing modes (§10.1.3, `20h`)
//!
//! | Mode | After a byte | At the end of the column range | At the end of the page range |
//! | --- | --- | --- | --- |
//! | Page (`10`, the reset default) | column + 1 | back to column 0, **page unchanged** | — |
//! | Horizontal (`00`) | column + 1 | column ← start, page + 1 | page ← start |
//! | Vertical (`01`) | page + 1 | — | page ← start, column + 1 |
//!
//! Page mode wraps at the end of *RAM* (127, or 131 on an SH1106) rather than
//! at the `21h` column range, because §10.1.3's note says `21h` and `22h` are
//! "for horizontal or vertical addressing mode only". The SH1106 has no `20h`,
//! `21h` or `22h` at all and is always in page mode.
//!
//! # What a viewer sees
//!
//! §10.1.14 `40h`-`7Fh` start line, §10.1.20 `D3h` offset, §10.1.11 `A0h`/`A1h`
//! segment remap, §10.1.17 `C0h`/`C8h` COM scan direction, §10.1.16 `A8h`
//! multiplex ratio, §10.1.12 `A4h`/`A5h`, §10.1.13 `A6h`/`A7h`, §10.1.18
//! `AEh`/`AFh`:
//!
//! ```text
//!   screen row y  ──C0/C8──►  scan index  ──40h,D3h──►  RAM row  ──►  page,bit
//!   screen col x  ──offset──►  SEG index  ──A0h/A1h──►  RAM column
//! ```
//!
//! * Rows at or past the multiplex ratio are **not driven at all** and are
//!   black: `A8h` is how many COM lines exist, and a 128×32 module sets it to
//!   31.
//! * The start line and the offset are both a modulo-64 rotation of the same
//!   row counter, applied in opposite directions: `40h+n` starts the counter at
//!   RAM row `n`, `D3h` shifts the picture *down* by COM. At the reset
//!   multiplex of 64 they are exactly inverse, which is why so much firmware
//!   sets one and ignores the other.
//! * Contrast (`81h`) is the segment drive current, so it scales how bright a
//!   lit pixel is and does nothing to an unlit one. The model hands out that
//!   intensity as an RGB triple and says nothing about what colour the panel is
//!   — `dev/` names no colours (`host::display`).
//!
//! # `A1h`/`C8h` and which way up the glass is
//!
//! Every initialisation sequence in the world sends `A1h` and `C8h`, and the
//! reason is **not** that the picture wants mirroring — it is that the 0.96″ and
//! 1.3″ modules have their glass bonded 180° to the die's nominal `SEG`/`COM`
//! order, and those two commands cancel it. `SEG`-to-glass is a *board* fact
//! that no register can observe, so it is the [`Mount`] property, and a board
//! that buys the ordinary module writes `mount = "rotated"`. Without it, the
//! standard sequence would produce an upside-down picture here and the guest
//! would get the blame for the module's wiring.
//!
//! Not every glass is bonded one of those two ways. `seg-flip` reverses the
//! segments under the glass (the last segment of the visible window — SEG127
//! on a 128-wide SSD1306 — under its left column) and `com-flip` reverses the
//! commons (the last driven row, COM63 on a 64-high glass, along its top). On
//! a die's own order they reach all four orientations: `normal`, `seg-flip`,
//! `com-flip`, and both, which is exactly `rotated`. They compose with `mount`
//! by cancelling, so `mount = "rotated"` with `com-flip` is a glass reversed in
//! its segments only. The BitBox02 Nova's SSD1312 is that case: its firmware's
//! right-way-up frames send `A0h` (SEG0 at column 0) and `C8h` (COM scan
//! remapped) — BitBox02 firmware `src/ui/oled/ssd1312.c`, Apache-2.0 — which
//! only draw upright on glass whose top row is the last common, `com-flip =
//! true` (issue #208).
//!
//! # Both transports, and what differs between them
//!
//! * **4-wire SPI** (§8.1.3): eight bits, MSB first, latched on the rising edge
//!   of `SCLK` — [`Mode::Mode0`] — and the `D/C̅` *pin* says whether the byte is
//!   a command or data. An ordinary [`WireSink`], because that is exactly what
//!   the pin is.
//! * **3-wire SPI** (§8.1.4): nine bits, and the **first** is `D/C̅`. The `D/C̅`
//!   pin is unused and tied low. Expressible with no extra wires at all, which
//!   is why `machines/oled-spi.machine` uses it.
//! * **I²C** (§8.1.5): the slave address is `0111100b` or `0111101b` depending
//!   on `SA0`, and after it comes a **control byte** — `Co` in bit 7, `D/C̅` in
//!   bit 6, the rest zero. `Co = 0` means "everything until the STOP is of this
//!   type", which is how a driver pushes a whole frame behind one `40h`;
//!   `Co = 1` means the next byte is one lone datum and another control byte
//!   follows it. **Reads are not supported over I²C** (§8.1.5.2 lists no read
//!   sequence and the part has no way to drive SDA with data), so this model
//!   NACKs a read address rather than inventing an answer.
//!
//! The command interpreter is one function and all three transports feed it, so
//! `the_i2c_transport_with_control_bytes_lands_in_the_same_ram` is a claim
//! about the *seam* rather than about a second copy of the command set.
//!
//! # What is recorded but inert
//!
//! `8Dh` charge pump, `D5h` clock divide, `D9h` pre-charge, `DAh` COM pins
//! hardware configuration and `DBh` VCOMH deselect are all analogue or timing
//! parameters. They are stored, because firmware writes them and a model that
//! forgot them would desynchronise nothing but would also lose state a snapshot
//! is supposed to carry, and they change no pixel.
//!
//! **The scroll commands `26h`-`2Fh` and `A3h` are parsed and recorded but do
//! not animate.** Their parameter counts are honoured exactly — six for
//! `26h`/`27h` and five for `29h`/`2Ah` on an SSD1306, seven for both on an
//! SSD1309, two for `A3h` — so a stream that uses them stays in sync, which is
//! the failure that would actually corrupt a picture.
//! What is missing is the motion: §10.2.3 scrolls by one column every `n`
//! *frames*, and this device has no frames (see [`crate::dev::lcd::panel`]), so
//! there is no honest tick to move it on. Anything that scrolls would be a made
//! up rate. `2Fh` therefore sets a flag a test can read and moves nothing, and
//! this paragraph is the promise that it is a gap rather than a claim.
//!
//! # Time
//!
//! There is none. This device has no clock domain, is not lazily advanced, and
//! registers no event: every guest-visible effect happens inside the byte that
//! caused it. The refresh that lights the glass runs on an internal RC
//! oscillator with no pin, no readable counter and no interrupt, so modelling
//! it would add a scheduler event nothing could observe.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as i2c_line};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses as i2c_buses};
use crate::bus::spi::{
    BitOrder, ChipSelect, Format, MAX_CHIP_SELECTS, Mode, SlavePins, SpiSlave, buses as spi_buses,
    pin as spi_pin,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::machine::realize::Instance;

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
const CLASS_NAME: &str = "solomon.ssd1306";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// v2 grew the scroll parameters and the pending-command buffer from six bytes
/// to seven (the SSD1309's `26h`/`29h`/`2Ch` take A..G), and added `DCh`'s GPIO
/// and `FDh`'s command lock; [`migrations`] carries a v1 chunk forward.
const STATE_VERSION: u32 = 2;

/// Rows in one GDDRAM page (§8.7).
pub const PAGE_ROWS: u32 = 8;

/// How many rows of GDDRAM the row counter walks, whatever the multiplex ratio
/// is (§10.1.14: the start line selects "a value from 0 to 63").
pub const RAM_ROWS: u32 = 64;

/// The default panel: the 128×64 module (§1).
pub const DEFAULT_WIDTH: u64 = 128;
/// Ditto.
pub const DEFAULT_HEIGHT: u64 = 64;

/// The seven-bit I²C address with `SA0` low (§8.1.5).
pub const I2C_ADDRESS_SA0_LOW: u8 = 0x3c;
/// The same with `SA0` high.
pub const I2C_ADDRESS_SA0_HIGH: u8 = 0x3d;

/// The reset contrast, `7Fh` (§10.1.7).
const RESET_CONTRAST: u8 = 0x7f;
/// The reset clock divide / oscillator frequency, `80h` (§10.1.16).
const RESET_CLOCK: u8 = 0x80;
/// The reset pre-charge period, `22h` (§10.1.21).
const RESET_PRECHARGE: u8 = 0x22;
/// The reset COM pins configuration, `12h` (§10.1.22).
const RESET_COM_PINS: u8 = 0x12;
/// The reset VCOMH deselect level, `20h` (§10.1.23).
const RESET_VCOMH: u8 = 0x20;
/// The SSD1309's reset clock: divide ratio 1, oscillator `0111b` (SSD1309
/// Rev 1.1 Table 9-5, the value its revision history says was corrected from
/// `1000b`).
const SSD1309_RESET_CLOCK: u8 = 0x70;
/// The SSD1309's reset VCOMH deselect level, `34h` (SSD1309 Table 9-5).
const SSD1309_RESET_VCOMH: u8 = 0x34;
/// The SSD1309's reset GPIO setting: the pin driven low (SSD1309 Table 9-4).
const SSD1309_RESET_GPIO: u8 = 0x02;

/// The most parameter bytes any command of the family takes: the SSD1309's
/// `26h`/`27h`, `29h`/`2Ah` and `2Ch`/`2Dh`, A..G.
const MAX_ARGS: usize = 7;

/// The I²C control byte's `Co` bit (§8.1.5.1).
const CONTROL_CO: u8 = 1 << 7;
/// The I²C control byte's `D/C̅` bit.
const CONTROL_DC: u8 = 1 << 6;

// ---------------------------------------------------------------------------
// Variants
// ---------------------------------------------------------------------------

/// Which member of the family this is.
///
/// A real enumeration rather than the `pktkit` newtype pattern (`CLAUDE.md`):
/// every use below is an exhaustive `match` on a closed set of silicon, and a
/// fourth part is a considered addition rather than a constant somebody drops
/// in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[non_exhaustive]
pub enum Variant {
    /// Solomon Systech SSD1306: 128 columns of GDDRAM, all three addressing
    /// modes, the scroll commands.
    #[default]
    Ssd1306,
    /// Solomon Systech SSD1309. The SSD1306's command set with its scroll
    /// setups grown to seven bytes, a one-shot content scroll (`2Ch`/`2Dh`), a
    /// GPIO (`DCh`), a command lock (`FDh`), and no charge pump (`8Dh`) — the
    /// module docs' "The SSD1309".
    Ssd1309,
    /// Sino Wealth SH1106: **132 columns** of GDDRAM, page addressing only, no
    /// scroll, and a `30h`-`33h` pump-voltage command the Solomon parts do not
    /// have.
    Sh1106,
    /// Sino Wealth SH1107: 128 × 128 bits of RAM in sixteen pages, page and
    /// vertical addressing, and its columns on the common lines — the module
    /// docs' "The SH1107".
    Sh1107,
    /// Solomon Systech SSD1312: the SSD1306's 128 × 64 GDDRAM and page mode,
    /// with its own addressing modes (`20h` `01h`/`09h`), no scroll commands,
    /// an IREF select (`ADh`) and a command lock (`FDh`) — the module docs'
    /// "The SSD1312".
    Ssd1312,
}

impl Variant {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Variant> {
        match name {
            "ssd1306" => Some(Variant::Ssd1306),
            "ssd1309" => Some(Variant::Ssd1309),
            "sh1106" => Some(Variant::Sh1106),
            "sh1107" => Some(Variant::Sh1107),
            "ssd1312" => Some(Variant::Ssd1312),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::Ssd1306 => "ssd1306",
            Variant::Ssd1309 => "ssd1309",
            Variant::Sh1106 => "sh1106",
            Variant::Sh1107 => "sh1107",
            Variant::Ssd1312 => "ssd1312",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] =
        &["ssd1306", "ssd1309", "sh1106", "sh1107", "ssd1312"];

    /// How many columns of GDDRAM the part holds.
    #[must_use]
    pub const fn ram_columns(self) -> u32 {
        match self {
            Variant::Sh1106 => 132,
            _ => 128,
        }
    }

    /// Which `SEG` output the leftmost visible pixel of a 128-wide module hangs
    /// off.
    ///
    /// Two on an SH1106, whose 132 columns are centred on a 128-dot glass, and
    /// zero on the Solomon parts. The classic difference, and the one a driver
    /// written for the other part gets wrong.
    #[must_use]
    pub const fn column_offset(self) -> u32 {
        match self {
            Variant::Sh1106 => 2,
            _ => 0,
        }
    }

    /// Whether the part has the Solomon `20h`/`21h`/`22h`, each with
    /// parameters.
    ///
    /// The SH1106's command table has none of them: it is page addressed, full
    /// stop. The SH1107 spells `20h`/`21h` as single bytes.
    #[must_use]
    pub const fn has_addressing_modes(self) -> bool {
        !matches!(self, Variant::Sh1106 | Variant::Sh1107)
    }

    /// Whether the part has the scroll commands, `26h`-`2Fh` and `A3h`.
    ///
    /// The SSD1306 and SSD1309 only: the SSD1312's command table (its
    /// Appendix III, Table 1-1) lists none of them.
    #[must_use]
    pub const fn has_scroll(self) -> bool {
        matches!(self, Variant::Ssd1306 | Variant::Ssd1309)
    }

    /// Whether the part has `FDh`, the command lock (SSD1309 §10.22, SSD1312
    /// Table 1-1).
    #[must_use]
    pub const fn has_command_lock(self) -> bool {
        matches!(self, Variant::Ssd1309 | Variant::Ssd1312)
    }

    /// How many eight-bit pages of RAM the part holds: sixteen on an SH1107
    /// (`B0h`-`BFh`), eight on the rest.
    #[must_use]
    pub const fn ram_pages(self) -> u32 {
        match self {
            Variant::Sh1107 => 16,
            _ => 8,
        }
    }

    /// The register file as the part's reset leaves it, for a panel
    /// `height` rows high.
    #[must_use]
    pub const fn reset_registers(self, height: u32) -> Registers {
        let mut regs = Registers::new();
        regs.column_range = (0, (self.ram_columns() - 1) as u8);
        match self {
            Variant::Sh1107 => {
                // The SH1107 command table's POR column.
                regs.page_range = (0, 15);
                regs.contrast = 0x80;
                regs.multiplex = 0x7f;
                regs.clock = 0x50;
                regs.vcomh = 0x35;
                regs.dc_dc = 0x81;
            }
            Variant::Ssd1309 => {
                regs.page_range = (0, (height / PAGE_ROWS) as u8 - 1);
                regs.multiplex = (height - 1) as u8;
                regs.clock = SSD1309_RESET_CLOCK;
                regs.vcomh = SSD1309_RESET_VCOMH;
            }
            Variant::Ssd1312 => {
                // SSD1312 Table 1-1's resets. `22h`'s page end is 7 in
                // COM-page mode and 15 in SEG-page mode; one register holds
                // 15 and each mode clamps it to its own RAM (module docs).
                regs.page_range = (0, 15);
                regs.multiplex = (height - 1) as u8;
                regs.charge_pump = 0x12;
                regs.com_pins = 0x10;
                regs.dc_dc = 0x40;
            }
            _ => {
                regs.page_range = (0, (height / PAGE_ROWS) as u8 - 1);
                regs.multiplex = (height - 1) as u8;
            }
        }
        regs
    }
}

// ---------------------------------------------------------------------------
// Addressing
// ---------------------------------------------------------------------------

/// How the address pointer advances after a data byte (§10.1.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum AddrMode {
    /// `20h 00`: column first, then page.
    Horizontal,
    /// `20h 01`: page first, then column.
    Vertical,
    /// `20h 10`, and the reset default (§10.1.3: "Page addressing mode
    /// (RESET)").
    #[default]
    Page,
    /// SSD1312 `20h 09h`, SEG-page H-mode: a data byte is eight *segments* of
    /// one common line, and the pointer runs along the commons (SSD1312
    /// §2.1.3, Figure 2-4) — the module docs' "The SSD1312".
    SegPage,
}

impl AddrMode {
    /// The SSD1312's `20h` encoding (SSD1312 Table 1-1, `A[3]` and
    /// `A[1:0]`): `01h` COM-page H-mode, which is the SSD1306's vertical
    /// mode under another name; `02h` page mode; `09h` SEG-page H-mode.
    /// Anything else is "invalid" and `None`.
    const fn from_ssd1312_bits(bits: u8) -> Option<AddrMode> {
        match bits & 0x0b {
            0x01 => Some(AddrMode::Vertical),
            0x02 => Some(AddrMode::Page),
            0x09 => Some(AddrMode::SegPage),
            _ => None,
        }
    }

    /// The two-bit encoding `20h` takes.
    const fn from_bits(bits: u8) -> AddrMode {
        match bits & 0b11 {
            0b00 => AddrMode::Horizontal,
            0b01 => AddrMode::Vertical,
            // `11` is "invalid" in §10.1.3's table; the part is page addressed
            // out of reset and there is nothing else for it to become.
            _ => AddrMode::Page,
        }
    }

    /// A stable code for the snapshot.
    const fn code(self) -> u8 {
        match self {
            AddrMode::Horizontal => 0,
            AddrMode::Vertical => 1,
            AddrMode::Page => 2,
            AddrMode::SegPage => 3,
        }
    }

    /// The inverse. An unknown code loads as the reset mode: a snapshot is
    /// untrusted input.
    const fn from_code(code: u8) -> AddrMode {
        match code {
            0 => AddrMode::Horizontal,
            1 => AddrMode::Vertical,
            3 => AddrMode::SegPage,
            _ => AddrMode::Page,
        }
    }
}

// ---------------------------------------------------------------------------
// Which transport a board wired up
// ---------------------------------------------------------------------------

/// The transport a particular board uses.
///
/// A property rather than something discovered, because it is a *board*
/// decision made with the `BS1`/`BS2` strapping pins at assembly time (§8.1,
/// Table 8-1) and the part cannot change it at runtime.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Interface {
    /// 4-wire SPI: eight-bit words and a `D/C̅` pin (§8.1.3).
    #[default]
    Spi4,
    /// 3-wire SPI: nine-bit words whose first bit is `D/C̅` (§8.1.4).
    Spi3,
    /// I²C, with a control byte in front of every run of bytes (§8.1.5).
    I2c,
}

impl Interface {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Interface> {
        match name {
            "spi4" => Some(Interface::Spi4),
            "spi3" => Some(Interface::Spi3),
            "i2c" => Some(Interface::I2c),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Interface::Spi4 => "spi4",
            Interface::Spi3 => "spi3",
            Interface::I2c => "i2c",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["spi4", "spi3", "i2c"];

    /// Whether this is one of the two SPI framings.
    #[must_use]
    pub const fn is_spi(self) -> bool {
        matches!(self, Interface::Spi4 | Interface::Spi3)
    }
}

/// Which way round the glass is bonded to the die.
///
/// **This is a board fact, not a register.** The controller drives `SEG0`..
/// `SEG127` and `COM0`..`COM63`; which corner of the glass those land on is
/// decided by whoever built the module, and the datasheet's own block diagram
/// and Figure 10-1 draw `SEG` increasing to the right and `COM` downward, which
/// is [`Mount::Normal`].
///
/// The 0.96″ and 1.3″ modules everybody actually buys are bonded the other way
/// up — which is **the entire reason `A1h` and `C8h` exist**, and why every
/// driver's initialisation sequence contains both. A model that had no way to
/// say so would show those boards' output rotated by 180° and would be blaming
/// the guest for the module's wiring.
///
/// The two values are shorthand for the common bondings. A glass reversed on
/// one axis only is the `seg-flip` or `com-flip` property, which composes with
/// this one; [`Mount::Rotated`] is both flips at once (module docs, "`A1h`/`C8h`
/// and which way up the glass is").
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Mount {
    /// `SEG0` and `COM0` at the top left: the die's own order.
    #[default]
    Normal,
    /// `SEG0` and `COM0` at the bottom right: the common module, whose firmware
    /// sends `A1h` and `C8h` to cancel it out.
    Rotated,
}

impl Mount {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Mount> {
        match name {
            "normal" => Some(Mount::Normal),
            "rotated" => Some(Mount::Rotated),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Mount::Normal => "normal",
            Mount::Rotated => "rotated",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["normal", "rotated"];
}

/// The pin names a machine description wires, beyond the bus's own.
pub mod pin {
    /// The data/command select, `D/C̅`. High is data (§8.1.3). 4-wire SPI only.
    pub const DC: &str = "dc";
    /// The reset input, `RES̅`. Active low (§8.5).
    pub const RES: &str = "res";

    /// Wire line for [`DC`]. Numbered past both bus front ends' lines so one
    /// device can host them without a collision.
    pub const DC_LINE: u32 = 16;
    /// Wire line for [`RES`].
    pub const RES_LINE: u32 = 17;
}

// ---------------------------------------------------------------------------
// Registers
// ---------------------------------------------------------------------------

/// Everything the command set sets, and nothing the transports need.
///
/// Split out from the rest of the state so `E3h`-to-reset and the `RES̅` pin
/// can restore the whole lot in one assignment, which is what §8.5 says the
/// pin does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Registers {
    /// `20h`: how the pointer advances.
    pub mode: AddrMode,
    /// The column the next data byte lands in, in RAM columns.
    pub column: u8,
    /// The page the next data byte lands in.
    pub page: u8,
    /// `21h`: the first and last column of the window, horizontal and vertical
    /// modes only.
    pub column_range: (u8, u8),
    /// `22h`: the first and last page of the window.
    pub page_range: (u8, u8),
    /// `40h`-`7Fh`: which RAM row the counter starts at.
    pub start_line: u8,
    /// `D3h`: how far down the picture is shifted, by COM.
    pub offset: u8,
    /// `81h`: segment drive current, and so how bright a lit dot is.
    pub contrast: u8,
    /// `A0h`/`A1h`: `true` when column 127 (or 131) is `SEG0`.
    pub segment_remap: bool,
    /// `C0h`/`C8h`: `true` when the COM scan is remapped, which mirrors the
    /// picture vertically.
    pub com_remap: bool,
    /// `A6h`/`A7h`: `true` when a RAM `0` is a lit dot.
    pub inverse: bool,
    /// `A4h`/`A5h`: `true` when the output ignores RAM and lights everything.
    pub entire_on: bool,
    /// `AEh`/`AFh`: `true` when the panel is lit at all.
    pub display_on: bool,
    /// `A8h`: the multiplex ratio, as the register holds it — one less than the
    /// number of driven COM lines.
    pub multiplex: u8,
    /// `8Dh`: the charge-pump setting. Recorded; inert.
    pub charge_pump: u8,
    /// `D5h`: clock divide and oscillator frequency. Recorded; inert.
    pub clock: u8,
    /// `D9h`: pre-charge period. Recorded; inert.
    pub precharge: u8,
    /// `DAh`: COM pins hardware configuration. Recorded; inert.
    pub com_pins: u8,
    /// `DBh`: VCOMH deselect level. Recorded; inert.
    pub vcomh: u8,
    /// `ADh`: the SH1106's and SH1107's DC-DC control, or the SSD1312's IREF
    /// select. Recorded; inert.
    pub dc_dc: u8,
    /// `2Fh`/`2Eh`: whether scrolling is armed. Recorded; nothing moves — see
    /// the module docs.
    pub scrolling: bool,
    /// The last `26h`/`27h`/`29h`/`2Ah` parameter list, A first: six or five
    /// bytes on an SSD1306, seven (A..G) on an SSD1309, and the bytes a
    /// shorter list does not reach left as they were. Recorded; inert.
    pub scroll: [u8; MAX_ARGS],
    /// `A3h`: the fixed and scrolling row counts. Recorded; inert.
    pub scroll_area: (u8, u8),
    /// `DCh` on the SSD1309: the GPIO pin's mode, `A[1:0]`. Recorded; inert,
    /// as no board here wires the pin.
    pub gpio: u8,
    /// `FDh` on the SSD1309: `true` while the interface is locked, when every
    /// command but `FDh` and every data byte is ignored (SSD1309 §10.22).
    pub locked: bool,
}

impl Default for Registers {
    fn default() -> Registers {
        Registers::new()
    }
}

impl Registers {
    /// Every register at the value §8.5's reset leaves it at.
    #[must_use]
    pub const fn new() -> Registers {
        Registers {
            mode: AddrMode::Page,
            column: 0,
            page: 0,
            column_range: (0, 127),
            page_range: (0, 7),
            start_line: 0,
            offset: 0,
            contrast: RESET_CONTRAST,
            segment_remap: false,
            com_remap: false,
            inverse: false,
            entire_on: false,
            // §8.5: "the display is in OFF state" after reset.
            display_on: false,
            multiplex: 63,
            charge_pump: 0x10,
            clock: RESET_CLOCK,
            precharge: RESET_PRECHARGE,
            com_pins: RESET_COM_PINS,
            vcomh: RESET_VCOMH,
            dc_dc: 0x8b,
            scrolling: false,
            scroll: [0; MAX_ARGS],
            scroll_area: (0, 64),
            // SSD1309 Table 9-4's reset, on every part: only the SSD1309
            // has the register, and one value keeps a migrated chunk equal
            // to a fresh one.
            gpio: SSD1309_RESET_GPIO,
            locked: false,
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The SSD1306 family as a device.
#[derive(Debug)]
pub struct Ssd1306 {
    shared: Arc<Shared>,
    /// The SPI bit-level front end. Present whatever the interface is, so the
    /// snapshot has one fixed layout; only an SPI board ever drives it.
    pins: Arc<SlavePins>,
    /// The I²C bit-level front end, on the same terms.
    wires: Arc<SlaveWires>,
    /// The I²C bus named by the machine file, joined at realize.
    i2c_bus: Option<Arc<I2cBus>>,
    /// The `dc` and `res` pins handed out by [`Device::sink`], kept alive
    /// because a net refers to its sinks weakly (`core::device`).
    control: Mutex<Vec<Arc<ControlSink>>>,
}

/// Everything both halves of the device reach.
struct Shared {
    state: Mutex<State>,
    variant: Variant,
    interface: Interface,
    /// Visible pixels across.
    width: u32,
    /// Visible pixels down.
    height: u32,
    /// Columns of GDDRAM, which is not always [`Shared::width`].
    ram_columns: u32,
    /// Where the leftmost visible pixel sits in `SEG` space.
    column_offset: u32,
    /// The glass's columns run right to left across the visible segment
    /// window: `mount = "rotated"`, or a non-SH1107 `seg-flip`, but not both.
    mirror_x: bool,
    /// The glass's rows run bottom to top across the driven commons:
    /// `mount = "rotated"` or `com-flip`, but not both.
    mirror_y: bool,
    /// SH1107: the COM pad under the glass's top row.
    com_base: u32,
    /// SH1107: SEG127, not SEG0, under the glass's left column. The other
    /// parts fold their `seg-flip` into [`Shared::mirror_x`].
    sh1107_seg_flip: bool,
    /// The seven-bit I²C address, whatever the interface is.
    address: u8,
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// `ram_columns × pages` bytes of GDDRAM (§8.7).
    ram: Vec<u8>,
    /// How many times the picture has been able to change.
    generation: u64,
    /// The command set's registers.
    regs: Registers,
    /// The command waiting for parameters, and how many it still wants.
    pending: Option<(u8, u8)>,
    /// Parameters gathered so far. At most seven (the SSD1309's `26h`).
    args: [u8; MAX_ARGS],
    /// How many of `args` are filled.
    args_len: u8,
    /// The `D/C̅` pin, for 4-wire SPI. High is data.
    dc: Level,
    /// The `RES̅` pin. Low resets.
    ///
    /// It starts **high**, not at the low level a fresh net idles at: a board
    /// that ties `RES̅` to its power-on circuit must not hold this part in
    /// reset merely because the machine file did not name the pin.
    res: Level,
    /// The I²C transaction's state: whether the next byte is a control byte,
    /// and what the last one said.
    i2c: I2cPhase,
    /// How many bytes named a command the datasheet does not list. Diagnostics
    /// only.
    unlisted: u32,
}

/// Where an I²C transaction has got to (§8.1.5.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum I2cPhase {
    /// Not addressed.
    #[default]
    Idle,
    /// The next byte is a control byte.
    Control,
    /// Every byte until the STOP is of this type. `true` is data.
    Stream(bool),
    /// Exactly one byte of this type, then another control byte (`Co = 1`).
    One(bool),
}

impl I2cPhase {
    /// A stable code for the snapshot.
    const fn code(self) -> u8 {
        match self {
            I2cPhase::Idle => 0,
            I2cPhase::Control => 1,
            I2cPhase::Stream(false) => 2,
            I2cPhase::Stream(true) => 3,
            I2cPhase::One(false) => 4,
            I2cPhase::One(true) => 5,
        }
    }

    /// The inverse. An unknown code loads as idle: a snapshot is untrusted.
    const fn from_code(code: u8) -> I2cPhase {
        match code {
            1 => I2cPhase::Control,
            2 => I2cPhase::Stream(false),
            3 => I2cPhase::Stream(true),
            4 => I2cPhase::One(false),
            5 => I2cPhase::One(true),
            _ => I2cPhase::Idle,
        }
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("variant", &self.variant)
            .field("interface", &self.interface)
            .field("width", &self.width)
            .field("height", &self.height);
        match self.state.try_lock() {
            // The RAM is the bulk of the state and never what the reader of a
            // failing test wants first.
            Some(state) => s.field("regs", &state.regs).finish(),
            None => s.field("regs", &"<in use>").finish(),
        }
    }
}

impl Ssd1306 {
    /// Validate `props` and build the controller.
    ///
    /// Properties:
    ///
    /// * `variant` — `ssd1306` (the default), `ssd1309`, `sh1106`, `sh1107` or
    ///   `ssd1312`.
    /// * `width`, `height` — the visible glass. 128 × 64 by default; the other
    ///   common module is 128 × 32, which also wants `multiplex` set by its
    ///   firmware.
    /// * `interface` — `spi4` (the default), `spi3` or `i2c`.
    /// * `mount` — `normal` (the default) or `rotated`, which is the common
    ///   module and the reason its firmware sends `A1h` and `C8h`.
    /// * `seg-flip`, `com-flip` — a glass bonded with its segments (the last
    ///   one under its left column) or its commons (the last one along its top
    ///   row) reversed. Each cancels the same half of a `rotated` mount (module
    ///   docs, "`A1h`/`C8h` and which way up the glass is").
    /// * `bus`, `cs` — the named SPI bus and chip select, for `spi4`/`spi3`.
    /// * `address` — the seven-bit I²C address, for `i2c`. `0x3c` by default,
    ///   which is `SA0` low (§8.1.5).
    /// * `com-base` — an SH1107's glass: the COM pad under its top row
    ///   (module docs, "The SH1107"). On an SH1107, `seg-flip` counts from
    ///   SEG127 and `com-flip` turns the glass's rows before `com-base` places
    ///   them, as `rotated` does.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property; [`Error::Config`] for an
    /// unknown variant or interface, a zero or oversized dimension, a height
    /// that is not a whole number of eight-row pages, a width wider than the
    /// part's GDDRAM, a chip select out of range, or a bus property that does
    /// not match the interface.
    pub fn new(props: &Props) -> Result<Ssd1306> {
        let mut r = props.reader();
        let variant_name = r.or("variant", String::from("ssd1306"))?;
        let interface_name = r.or("interface", String::from("spi4"))?;
        let mount_name = r.or("mount", String::from("normal"))?;
        let width: u64 = r.or("width", DEFAULT_WIDTH)?;
        let height: u64 = r.or("height", DEFAULT_HEIGHT)?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs: u64 = r.or("cs", 0)?;
        let address: u64 = r.or("address", u64::from(I2C_ADDRESS_SA0_LOW))?;
        let com_base: u64 = r.or("com-base", 0u64)?;
        let seg_flip: bool = r.or("seg-flip", false)?;
        let com_flip: bool = r.or("com-flip", false)?;
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        let variant = Variant::from_name(&variant_name).ok_or_else(|| {
            bad(alloc::format!(
                "`variant` is `{variant_name}`; this model covers {:?}",
                Variant::NAMES
            ))
        })?;
        let interface = Interface::from_name(&interface_name).ok_or_else(|| {
            bad(alloc::format!(
                "`interface` is `{interface_name}`; the strapping pins choose one of {:?} (§8.1, \
                 Table 8-1)",
                Interface::NAMES
            ))
        })?;
        let mount = Mount::from_name(&mount_name).ok_or_else(|| {
            bad(alloc::format!(
                "`mount` is `{mount_name}`; a module's glass is bonded one of {:?} ways round, \
                 which is a board fact rather than a register",
                Mount::NAMES
            ))
        })?;
        if width == 0 || height == 0 {
            return Err(bad(alloc::format!(
                "a panel is {width}x{height}; both dimensions must be at least 1"
            )));
        }
        let sh1107 = variant == Variant::Sh1107;
        if com_base != 0 && !sh1107 {
            return Err(bad(String::from(
                "`com-base` describes an SH1107's glass; the other parts put their pages on \
                 the commons, which `mount`, `seg-flip` and `com-flip` cover",
            )));
        }
        if com_base > 127 {
            return Err(bad(alloc::format!(
                "`com-base` is {com_base}; an SH1107 has COM0-COM127"
            )));
        }
        if sh1107 && (width > 128 || height > 128) {
            return Err(bad(alloc::format!(
                "a {width}x{height} panel; an SH1107 drives 128 segments and 128 commons"
            )));
        }
        if !sh1107 && height > u64::from(RAM_ROWS) {
            return Err(bad(alloc::format!(
                "`height` is {height}; the row counter walks {RAM_ROWS} rows (§10.1.14), so no \
                 member of this family drives more"
            )));
        }
        if !sh1107 && !height.is_multiple_of(u64::from(PAGE_ROWS)) {
            return Err(bad(alloc::format!(
                "`height` is {height}; GDDRAM is eight-row pages (§8.7), so a panel is a whole \
                 number of them"
            )));
        }
        let ram_columns = u64::from(variant.ram_columns());
        let column_offset = u64::from(variant.column_offset());
        if width + column_offset > ram_columns {
            return Err(bad(alloc::format!(
                "`width` is {width} and a {} holds {ram_columns} columns of GDDRAM with the \
                 visible window starting at SEG{column_offset}",
                variant.name()
            )));
        }
        if address > 0x7f {
            return Err(bad(alloc::format!(
                "`address` is {address:#x}; an I²C target address is seven bits"
            )));
        }
        if interface.is_spi() && cs >= MAX_CHIP_SELECTS as u64 {
            return Err(bad(alloc::format!(
                "`cs` is {cs}; an SPI bus routes {MAX_CHIP_SELECTS} chip selects"
            )));
        }

        // GDDRAM is the part's, not the panel's: an SH1106 holds 132 columns
        // whatever glass is bonded to it, and a driver that addresses column
        // 130 must find RAM there rather than a fault.
        let ram = alloc::vec![0u8; ram_columns as usize * variant.ram_pages() as usize];
        let regs = variant.reset_registers(height as u32);

        let shared = Arc::new(Shared {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    ram,
                    generation: 0,
                    regs,
                    pending: None,
                    args: [0; MAX_ARGS],
                    args_len: 0,
                    dc: Level::Low,
                    res: Level::High,
                    i2c: I2cPhase::Idle,
                    unlisted: 0,
                },
            ),
            variant,
            interface,
            width: width as u32,
            height: height as u32,
            ram_columns: ram_columns as u32,
            column_offset: column_offset as u32,
            mirror_x: (mount == Mount::Rotated) != (seg_flip && !sh1107),
            mirror_y: (mount == Mount::Rotated) != com_flip,
            com_base: com_base as u32,
            sh1107_seg_flip: seg_flip && sh1107,
            address: address as u8,
        });

        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));
        let wires = Arc::new(SlaveWires::new(Arc::clone(&shared) as Arc<dyn I2cSlave>));

        // Opening a bus is allocation into this build's own host-object table
        // and nothing outside the machine can see it, which is why it is here;
        // *joining* one is the outward half and happens in `realize`
        // (`CLAUDE.md`, two-phase construction).
        let mut i2c_bus = None;
        if let Some(name) = bus_name {
            match interface {
                Interface::I2c => i2c_bus = Some(i2c_buses::attach(props, &name)?),
                _ => {
                    let bus = spi_buses::attach(props, &name)?;
                    // The SPI bus wants its slaves at construction: a controller
                    // only reaches them when the guest drives a transfer, so
                    // this is where `st7272a` does it too.
                    bus.attach(
                        ChipSelect(cs as u8),
                        Arc::clone(&shared) as Arc<dyn SpiSlave>,
                    )?;
                }
            }
        }

        Ok(Ssd1306 {
            shared,
            pins,
            wires,
            i2c_bus,
            control: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        })
    }

    /// Which part this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.variant
    }

    /// Which transport the board wired up.
    #[must_use]
    pub fn interface(&self) -> Interface {
        self.shared.interface
    }

    /// The visible glass, in pixels.
    #[must_use]
    pub fn size(&self) -> (u32, u32) {
        (self.shared.width, self.shared.height)
    }

    /// The seven-bit I²C address this part answers (§8.1.5).
    #[must_use]
    pub fn address(&self) -> Address {
        Address::Seven(self.shared.address)
    }

    /// The command set's registers, as they stand.
    #[must_use]
    pub fn registers(&self) -> Registers {
        self.shared.state.lock().regs
    }

    /// One byte of GDDRAM: `page` of 0..8, `column` of 0..[`Variant::ram_columns`].
    #[must_use]
    pub fn gddram(&self, page: u32, column: u32) -> Option<u8> {
        if column >= self.shared.ram_columns {
            // Not `ram.get`: the backing store is one flat vector, so a column
            // past the end of one page is a byte of the next, and answering
            // with it would be a silently wrong read rather than a miss.
            return None;
        }
        let state = self.shared.state.lock();
        let at = page as usize * self.shared.ram_columns as usize + column as usize;
        state.ram.get(at).copied()
    }

    /// Every byte of GDDRAM, page 0 first.
    #[must_use]
    pub fn contents(&self) -> Vec<u8> {
        self.shared.state.lock().ram.clone()
    }

    /// How many bytes named a command the datasheet does not list.
    #[must_use]
    pub fn unlisted_commands(&self) -> u32 {
        self.shared.state.lock().unlisted
    }

    /// This part as an SPI slave, for a test or an embedder that owns its own
    /// bus.
    #[must_use]
    pub fn spi_slave(&self) -> Arc<dyn SpiSlave> {
        Arc::clone(&self.shared) as Arc<dyn SpiSlave>
    }

    /// This part as an I²C target, on the same terms.
    #[must_use]
    pub fn i2c_slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.shared) as Arc<dyn I2cSlave>
    }

    /// This part as a picture.
    #[must_use]
    pub fn panel(&self) -> Arc<dyn Panel> {
        Arc::clone(&self.shared) as Arc<dyn Panel>
    }

    /// The panel's SPI pins, for a controller that drives them directly.
    #[must_use]
    pub fn pins(&self) -> &Arc<SlavePins> {
        &self.pins
    }

    /// The panel's I²C lines, ditto.
    #[must_use]
    pub fn wires(&self) -> &Arc<SlaveWires> {
        &self.wires
    }

    /// Drive the `D/C̅` pin without a wire, for a 4-wire SPI test.
    pub fn set_dc(&self, level: Level) {
        self.shared.state.lock().dc = level;
    }

    /// Feed one byte in, as the transport would.
    ///
    /// `data` is what the `D/C̅` pin or the control byte said. Public because
    /// every transport funnels into it and a test that wants to assert the
    /// *command set* should not have to pick one.
    pub fn feed(&self, data: bool, byte: u8) {
        self.shared.feed(data, byte);
    }
}

// ---------------------------------------------------------------------------
// The command set
// ---------------------------------------------------------------------------

impl Shared {
    /// One byte from any transport.
    fn feed(&self, data: bool, byte: u8) {
        let mut state = self.state.lock();
        if state.regs.locked {
            // SSD1309 §10.22: a locked interface takes no memory access and
            // no command but the one that unlocks it.
            if !data {
                self.locked_command(&mut state, byte);
            }
            return;
        }
        if data {
            self.write_ram(&mut state, byte);
        } else {
            self.command(&mut state, byte);
        }
    }

    /// A data byte: into GDDRAM at the pointer, then advance it (§8.7, §10.1.3).
    fn write_ram(&self, state: &mut State, byte: u8) {
        if state.regs.mode == AddrMode::SegPage {
            self.write_seg_page(state, byte);
            return;
        }
        let columns = self.ram_columns;
        let at = state.regs.page as usize * columns as usize + state.regs.column as usize;
        if let Some(slot) = state.ram.get_mut(at) {
            *slot = byte;
        }
        state.generation = state.generation.wrapping_add(1);

        let regs = &mut state.regs;
        let last_column = (columns - 1) as u8;
        match regs.mode {
            AddrMode::Page => {
                // §10.1.1: "the column address pointer is increased by one …
                // if it reaches the end, it is reset to 0 and the page address
                // is *not* changed". The end is the end of RAM, not `21h`'s
                // window: §10.1.3's note makes `21h` horizontal/vertical only.
                regs.column = if regs.column >= last_column {
                    0
                } else {
                    regs.column + 1
                };
            }
            AddrMode::Horizontal => {
                if regs.column >= regs.column_range.1 {
                    regs.column = regs.column_range.0;
                    regs.page = if regs.page >= regs.page_range.1 {
                        regs.page_range.0
                    } else {
                        regs.page + 1
                    };
                } else {
                    regs.column += 1;
                }
            }
            // Reached only on an SSD1312, and dispatched above.
            AddrMode::SegPage => {}
            AddrMode::Vertical if self.variant == Variant::Sh1107 => {
                // SH1107 §3: "If the page address reaches the page end
                // address, the page address is reset to page start address
                // and column address is not changed."
                regs.page = if regs.page >= regs.page_range.1 {
                    regs.page_range.0
                } else {
                    regs.page + 1
                };
            }
            AddrMode::Vertical => {
                // The SSD1312 keeps one page end for both of its modes and
                // this one has eight pages (`reset_registers`).
                let last_page = regs.page_range.1.min(self.variant.ram_pages() as u8 - 1);
                if regs.page >= last_page {
                    regs.page = regs.page_range.0;
                    regs.column = if regs.column >= regs.column_range.1 {
                        regs.column_range.0
                    } else {
                        regs.column + 1
                    };
                } else {
                    regs.page += 1;
                }
            }
        }
    }

    /// A data byte in the SSD1312's SEG-page H-mode (SSD1312 §2.1.3, Figure
    /// 2-4): `regs.page` is a SEG-page of eight segments (0..=15), and
    /// `regs.column` a common line (0..=63). The byte's `D0` is the first of
    /// the eight segments, so it is the transpose of a page-mode byte: bit
    /// `i` lands in RAM column `8·page + i`, at the row `column` names.
    ///
    /// The pointer runs along the commons to the `21h` end, then on to the
    /// next SEG-page, wrapping both at the `22h` end (Figure 2-6). The ends
    /// are clamped to this mode's 63 and 15, which is what lets one pair of
    /// registers hold both modes' reset values.
    fn write_seg_page(&self, state: &mut State, byte: u8) {
        let columns = self.ram_columns as usize;
        let regs = state.regs;
        let row = usize::from(regs.column.min(63));
        let base = (row / PAGE_ROWS as usize) * columns + usize::from(regs.page.min(15)) * 8;
        let bit = row % PAGE_ROWS as usize;
        for i in 0..8 {
            if let Some(slot) = state.ram.get_mut(base + i) {
                *slot = (*slot & !(1 << bit)) | (((byte >> i) & 1) << bit);
            }
        }
        state.generation = state.generation.wrapping_add(1);

        let regs = &mut state.regs;
        let last_column = regs.column_range.1.min(63);
        let last_page = regs.page_range.1.min(15);
        if regs.column >= last_column {
            regs.column = regs.column_range.0.min(63);
            regs.page = if regs.page >= last_page {
                regs.page_range.0.min(15)
            } else {
                regs.page + 1
            };
        } else {
            regs.column += 1;
        }
    }

    /// A command byte while `FDh` holds the interface locked: only `FDh` and
    /// its parameter are heard (SSD1309 §10.22, "the OLED driver IC ignore all
    /// the commands (except FDh 12h A[2]=0b) during the Lock state").
    fn locked_command(&self, state: &mut State, byte: u8) {
        if byte == 0xfd || matches!(state.pending, Some((0xfd, _))) {
            self.command(state, byte);
        }
    }

    /// A command byte, or one of the parameters a previous one is waiting for.
    fn command(&self, state: &mut State, byte: u8) {
        if let Some((cmd, wanted)) = state.pending {
            let at = state.args_len as usize;
            if at < state.args.len() {
                state.args[at] = byte;
            }
            state.args_len += 1;
            if state.args_len >= wanted {
                let args = state.args;
                let len = state.args_len;
                state.pending = None;
                state.args_len = 0;
                self.apply(state, cmd, &args[..(len as usize).min(args.len())]);
            }
            return;
        }
        match self.parameters(byte) {
            0 => self.apply(state, byte, &[]),
            n => {
                state.pending = Some((byte, n));
                state.args_len = 0;
            }
        }
    }

    /// How many parameter bytes a command takes (§10.1, §10.2).
    ///
    /// The single most important function in the file for a stream that must
    /// not desynchronise: a command whose count is wrong swallows a pixel or
    /// leaves a parameter to be read as a command, and the picture after it is
    /// garbage rather than merely wrong.
    fn parameters(&self, cmd: u8) -> u8 {
        if self.variant == Variant::Sh1107 {
            // The SH1107's double-byte commands (its command table): contrast,
            // multiplex, DC-DC, offset, clock, pre-charge, VCOM, start line.
            return match cmd {
                0x81 | 0xa8 | 0xad | 0xd3 | 0xd5 | 0xd9 | 0xdb | 0xdc => 1,
                _ => 0,
            };
        }
        let solomon = self.variant.has_addressing_modes();
        if self.variant == Variant::Ssd1309 {
            match cmd {
                // SSD1309 Table 9-2, §10.23/§10.24/§10.28: the scroll setups
                // and the content scroll take A..G, seven bytes each — one
                // more than the SSD1306's `26h` and two more than its `29h`.
                // Counting six or five here leaves `F`/`G` to be run as
                // commands, and the usual `G = 7Fh` lands as start line 63.
                0x26 | 0x27 | 0x29 | 0x2a | 0x2c | 0x2d => return 7,
                // SSD1309 Table 9-4/§10.20, Table 9-1/§10.22: GPIO and the
                // command lock, both double-byte.
                0xdc | 0xfd => return 1,
                // `8Dh` is not on the SSD1309's command table: VCC is external
                // and there is no pump. Firmware carried over from an SSD1306
                // still sends `8Dh 14h`, and what the silicon does with a
                // pattern it does not list is unspecified ("unexpected
                // results can occur", Table 9-6's note). Taking the pair as
                // one unlisted command keeps the `14h` from landing as a
                // column address, which is the reading that disturbs nothing.
                _ => {}
            }
        }
        let scroll = self.variant.has_scroll();
        match cmd {
            0x81 | 0x8d | 0xa8 | 0xd3 | 0xd5 | 0xd9 | 0xda | 0xdb => 1,
            // SH1106 `ADh`, DC-DC control mode set, and SSD1312 `ADh`, IREF
            // select (SSD1312 §2.1.12): one parameter. The SSD1306 and SSD1309
            // have no `ADh` and treat it as unlisted.
            0xad if matches!(self.variant, Variant::Sh1106 | Variant::Ssd1312) => 1,
            // SSD1312 Table 1-1: the command lock, as on the SSD1309.
            0xfd if self.variant == Variant::Ssd1312 => 1,
            0x20 if solomon => 1,
            0x21 | 0x22 if solomon => 2,
            0xa3 if scroll => 2,
            // §10.2.1/§10.2.2: `26h`/`27h` take A..F, six bytes, three of them
            // dummies. Getting this wrong is the classic desynchronisation.
            0x26 | 0x27 if scroll => 6,
            // §10.2.4: `29h`/`2Ah` take A..E, five bytes.
            0x29 | 0x2a if scroll => 5,
            _ => 0,
        }
    }

    /// Carry out a complete command.
    fn apply(&self, state: &mut State, cmd: u8, args: &[u8]) {
        let arg = args.first().copied().unwrap_or(0);
        let last_column = (self.ram_columns - 1) as u8;
        let pages = (self.height / PAGE_ROWS) as u8;
        // Whether the picture could have moved. Set by the arms that change the
        // output mapping; a pointer move or an inert analogue parameter leaves
        // it clear, so a host that draws only on change is not woken by a
        // driver setting its column address a thousand times.
        let mut visible = true;
        if self.variant == Variant::Sh1107
            && let Some(changed) = Shared::apply_sh1107(state, cmd, arg)
        {
            if changed {
                state.generation = state.generation.wrapping_add(1);
            }
            return;
        }
        match cmd {
            // §10.1.1/§10.1.2: the column address, four bits at a time. Page
            // addressing only, and the SH1106's only way to set a column.
            0x00..=0x0f => {
                state.regs.column = (state.regs.column & 0xf0) | (cmd & 0x0f);
                visible = false;
            }
            // SSD1312 Table 1-1: `10h`-`17h`, three high bits of a 128-column
            // address. The rest of the row is not on its table.
            0x18..=0x1f if self.variant == Variant::Ssd1312 => {
                state.unlisted = state.unlisted.saturating_add(1);
                visible = false;
            }
            0x10..=0x1f => {
                state.regs.column = (state.regs.column & 0x0f) | ((cmd & 0x0f) << 4);
                if state.regs.column > last_column {
                    state.regs.column = last_column;
                }
                visible = false;
            }
            // SSD1312 §2.1.3: page, COM-page H or SEG-page H; any other
            // setting is "invalid", and leaves the mode it found.
            0x20 if self.variant == Variant::Ssd1312 => {
                if let Some(mode) = AddrMode::from_ssd1312_bits(arg) {
                    state.regs.mode = mode;
                }
                visible = false;
            }
            // SSD1312 §2.1.4/§2.1.5: seven bits of line and four of page,
            // whichever mode they end up serving (see `write_seg_page`).
            0x21 | 0x22 if self.variant == Variant::Ssd1312 => {
                let mask = if cmd == 0x21 { 0x7f } else { 0x0f };
                let lo = args.first().copied().unwrap_or(0) & mask;
                let hi = args.get(1).copied().unwrap_or(mask) & mask;
                if cmd == 0x21 {
                    state.regs.column_range = (lo, hi);
                    state.regs.column = lo;
                } else {
                    state.regs.page_range = (lo, hi);
                    state.regs.page = lo;
                }
                visible = false;
            }
            // §10.1.3: memory addressing mode.
            0x20 if self.variant.has_addressing_modes() => {
                state.regs.mode = AddrMode::from_bits(arg);
                visible = false;
            }
            // §10.1.4: the column window, horizontal and vertical modes.
            0x21 if self.variant.has_addressing_modes() => {
                let lo = args.first().copied().unwrap_or(0).min(last_column);
                let hi = args.get(1).copied().unwrap_or(last_column).min(last_column);
                state.regs.column_range = (lo, hi);
                state.regs.column = lo;
                visible = false;
            }
            // §10.1.5: the page window.
            0x22 if self.variant.has_addressing_modes() => {
                let lo = args.first().copied().unwrap_or(0) & 0x07;
                let hi = args.get(1).copied().unwrap_or(pages - 1) & 0x07;
                state.regs.page_range = (lo, hi);
                state.regs.page = lo;
                visible = false;
            }
            // §10.2.1-§10.2.4 (SSD1309 §10.23/§10.24): scroll setup.
            // Recorded, inert — module docs.
            0x26 | 0x27 | 0x29 | 0x2a if self.variant.has_scroll() => {
                for (slot, byte) in state.regs.scroll.iter_mut().zip(args) {
                    *slot = *byte;
                }
                visible = false;
            }
            // SSD1309 §10.28: content scroll, one column, once.
            0x2c | 0x2d if self.variant == Variant::Ssd1309 => {
                Shared::content_scroll(state, cmd == 0x2d, args);
            }
            0x2e if self.variant.has_scroll() => {
                state.regs.scrolling = false;
                visible = false;
            }
            0x2f if self.variant.has_scroll() => {
                state.regs.scrolling = true;
                visible = false;
            }
            // SH1106 `30h`-`33h`: pump output voltage. Recorded in the DC-DC
            // slot; inert.
            0x30..=0x33 if self.variant == Variant::Sh1106 => {
                state.regs.dc_dc = cmd;
                visible = false;
            }
            // §10.1.14: display start line.
            0x40..=0x7f => state.regs.start_line = cmd & 0x3f,
            // §10.1.7: contrast.
            0x81 => state.regs.contrast = arg,
            // §10.1.11: segment remap.
            0xa0 => state.regs.segment_remap = false,
            0xa1 => state.regs.segment_remap = true,
            // §10.1.12: entire display on.
            0xa4 => state.regs.entire_on = false,
            0xa5 => state.regs.entire_on = true,
            // §10.1.13: normal / inverse.
            0xa6 => state.regs.inverse = false,
            0xa7 => state.regs.inverse = true,
            // §10.2.5: vertical scroll area. Recorded; inert.
            0xa3 if self.variant.has_scroll() => {
                state.regs.scroll_area = (
                    args.first().copied().unwrap_or(0),
                    args.get(1).copied().unwrap_or(64),
                );
                visible = false;
            }
            // §10.1.16: multiplex ratio. The datasheet's valid range is 16 to
            // 64 lines, i.e. a register value of 15 to 63; "invalid entries are
            // ignored" is the note under the table, so a smaller one is.
            0xa8 => {
                if arg >= 15 {
                    state.regs.multiplex = arg & 0x3f;
                }
            }
            // The SSD1309 has no pump; see `parameters`.
            0x8d if self.variant == Variant::Ssd1309 => {
                state.unlisted = state.unlisted.saturating_add(1);
                visible = false;
            }
            // §10.1.9: charge pump. Recorded; inert.
            0x8d => {
                state.regs.charge_pump = arg;
                visible = false;
            }
            // SH1106 `ADh`: DC-DC control; SSD1312 `ADh`: IREF select.
            // Recorded; inert.
            0xad if matches!(self.variant, Variant::Sh1106 | Variant::Ssd1312) => {
                state.regs.dc_dc = arg;
                visible = false;
            }
            // §10.1.18: display off / on.
            0xae => state.regs.display_on = false,
            0xaf => state.regs.display_on = true,
            // §10.1.6: the page for page addressing.
            0xb0..=0xb7 => {
                state.regs.page = cmd & 0x07;
                visible = false;
            }
            // §10.1.17: COM output scan direction.
            0xc0 => state.regs.com_remap = false,
            0xc8 => state.regs.com_remap = true,
            // §10.1.20: display offset.
            0xd3 => state.regs.offset = arg & 0x3f,
            // §10.1.16/§10.1.21/§10.1.22/§10.1.23: analogue and timing.
            // Recorded; inert.
            0xd5 => {
                state.regs.clock = arg;
                visible = false;
            }
            0xd9 => {
                state.regs.precharge = arg;
                visible = false;
            }
            0xda => {
                state.regs.com_pins = arg;
                visible = false;
            }
            0xdb => {
                state.regs.vcomh = arg;
                visible = false;
            }
            // SSD1309 §10.20: GPIO. Recorded; inert.
            0xdc if self.variant == Variant::Ssd1309 => {
                state.regs.gpio = arg & 0x03;
                visible = false;
            }
            // SSD1309 §10.22 and SSD1312 Table 1-1: command lock, `A[2]`.
            0xfd if self.variant.has_command_lock() => {
                state.regs.locked = arg & 0x04 != 0;
                visible = false;
            }
            // §10.1.24: NOP.
            0xe3 => visible = false,
            _ => {
                state.unlisted = state.unlisted.saturating_add(1);
                visible = false;
            }
        }
        if visible {
            state.generation = state.generation.wrapping_add(1);
        }
    }

    /// SSD1309 `2Ch`/`2Dh` (§10.28, Table 9-2): move the RAM inside the window
    /// — pages `B..=D`, columns `F..=G` — one column right (`2Ch`) or left
    /// (`2Dh`), once.
    ///
    /// The column that leaves one end comes back in at the other, as the
    /// continuous scroll's Figures 10-7/10-8 draw it; Table 10-4's flow
    /// rewrites that column straight after ("Write RAM on the beginning
    /// column"), so a driver following it cannot tell the rotation from a
    /// fill. The window is in RAM columns, so it moves before `A0h`/`A1h` maps
    /// the picture to the glass. A backwards or one-column window (§10.28's
    /// notes require `D >= B` and `G > F`) moves nothing.
    fn content_scroll(state: &mut State, left: bool, args: &[u8]) {
        let at = |i: usize| args.get(i).copied().unwrap_or(0);
        let (first_page, last_page) = (at(1) & 0x07, at(3) & 0x07);
        let (first, last) = (usize::from(at(5) & 0x7f), usize::from(at(6) & 0x7f));
        if last_page < first_page || last <= first {
            return;
        }
        for page in first_page..=last_page {
            let base = usize::from(page) * 128;
            if let Some(row) = state.ram.get_mut(base + first..=base + last) {
                if left {
                    row.rotate_left(1);
                } else {
                    row.rotate_right(1);
                }
            }
        }
        state.generation = state.generation.wrapping_add(1);
    }

    /// The commands the SH1107 spells differently from the SH1106, or has
    /// and the others do not. `Some(changed)` when `cmd` was one of them,
    /// `changed` whether the picture could have moved; `None` for the rest,
    /// which the shared table handles.
    fn apply_sh1107(state: &mut State, cmd: u8, arg: u8) -> Option<bool> {
        let regs = &mut state.regs;
        Some(match cmd {
            // SH1107 §2: three high bits of a 128-column address.
            0x10..=0x17 => {
                regs.column = (regs.column & 0x0f) | ((cmd & 0x07) << 4);
                false
            }
            // SH1107 §3: page (20h) or vertical (21h) addressing, no
            // parameter.
            0x20 => {
                regs.mode = AddrMode::Page;
                false
            }
            0x21 => {
                regs.mode = AddrMode::Vertical;
                false
            }
            // SH1107 §6: 1 to 128 lines.
            0xa8 => {
                regs.multiplex = arg & 0x7f;
                true
            }
            // SH1107 §10: DC-DC. Recorded; inert.
            0xad => {
                regs.dc_dc = arg;
                false
            }
            // SH1107 §12: sixteen pages.
            0xb0..=0xbf => {
                regs.page = cmd & 0x0f;
                false
            }
            // SH1107 §13: bit 3 is the direction, the low three don't care.
            0xc0..=0xcf => {
                regs.com_remap = cmd & 0x08 != 0;
                true
            }
            // SH1107 §9: seven bits of COM.
            0xd3 => {
                regs.offset = arg & 0x7f;
                true
            }
            // SH1107 §17: the start line, a column.
            0xdc => {
                regs.start_line = arg & 0x7f;
                true
            }
            // SH1107 §18/§19: read-modify-write and its end. Only reads
            // would differ, and nothing reads over this bus.
            0xe0 | 0xee => false,
            // Not on the SH1107's command table: the SSD1306's start lines,
            // charge pump, COM pins and the SH1106's pump voltages.
            0x30..=0x33 | 0x40..=0x7f | 0x8d | 0xda => {
                state.unlisted = state.unlisted.saturating_add(1);
                false
            }
            _ => return None,
        })
    }

    /// What §8.5's `RES̅` pulse does: every register back to its default.
    ///
    /// **GDDRAM survives.** The datasheet's power-on flow (§8.5, and the
    /// application note's initialisation sequence) has software clear the
    /// screen itself precisely because reset does not, and a model that
    /// blanked it would hide the flicker a real module shows.
    fn hardware_reset(&self, state: &mut State) {
        state.regs = self.variant.reset_registers(self.height);
        state.pending = None;
        state.args_len = 0;
        state.i2c = I2cPhase::Idle;
        state.generation = state.generation.wrapping_add(1);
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

        // The module's own wiring, before any register is consulted: a rotated
        // mount is glass glued on upside down, a flip is glass reversed on one
        // axis, and no command can see either.
        let y = if self.mirror_y {
            self.height - 1 - y
        } else {
            y
        };

        // §10.1.18: display off drives nothing at all, whatever RAM holds.
        // §10.1.16: only `multiplex + 1` COM lines exist, so a 128x32 module
        // driven at 64MUX by mistake still only lights 32 rows.
        let mux = u32::from(regs.multiplex) + 1;
        if !regs.display_on || y >= mux {
            dst[..width].fill([0, 0, 0]);
            return;
        }

        let lit = [regs.contrast, regs.contrast, regs.contrast];
        let dark = [0u8, 0, 0];

        // §10.1.12: "Entire display ON … Output ignores RAM content". There is
        // no RAM content left for `A7h` to invert, so `A5h` wins outright.
        if regs.entire_on {
            dst[..width].fill(lit);
            return;
        }

        if self.variant == Variant::Sh1107 {
            self.sh1107_row(&state, y, &mut dst[..width], lit, dark);
            return;
        }

        // The row counter: `C0h`/`C8h` choose which end it starts at, `40h`
        // where in RAM it starts, `D3h` how far down the picture sits. Both
        // rotations are modulo 64 and in opposite directions — see the module
        // docs.
        let scan = if regs.com_remap { mux - 1 - y } else { y };
        let ram_row = (u32::from(regs.start_line) + scan + RAM_ROWS
            - u32::from(regs.offset) % RAM_ROWS)
            % RAM_ROWS;
        let page = ram_row / PAGE_ROWS;
        let bit = ram_row % PAGE_ROWS;
        let base = page as usize * self.ram_columns as usize;

        for (x, out) in dst[..width].iter_mut().enumerate() {
            // The glass hangs off `SEG(x + offset)`; `A1h` mirrors which RAM
            // column feeds a given SEG, which is why the offset is applied
            // first and the mirror second.
            let x = if self.mirror_x {
                self.width - 1 - x as u32
            } else {
                x as u32
            };
            let seg = x + self.column_offset;
            let column = if regs.segment_remap {
                self.ram_columns - 1 - seg
            } else {
                seg
            };
            let byte = state.ram.get(base + column as usize).copied().unwrap_or(0);
            let on = (byte >> bit) & 1 != 0;
            *out = if on != regs.inverse { lit } else { dark };
        }
    }
}

impl Shared {
    /// One glass row of an SH1107 (module docs, "The SH1107"): `y` already
    /// turned for the mount and `com-flip`, `dst` the visible width.
    fn sh1107_row(&self, state: &State, y: u32, dst: &mut [[u8; 3]], lit: [u8; 3], dark: [u8; 3]) {
        let regs = &state.regs;
        // Which COM pad this glass row is on, then which step of the row
        // counter drives that pad: the offset undone, then the scan.
        let pad = (self.com_base + y) % 128;
        let s = (pad + 128 - u32::from(regs.offset)) % 128;
        let k = if regs.com_remap { 127 - s } else { s };
        if k > u32::from(regs.multiplex) {
            dst.fill(dark);
            return;
        }
        let column = (u32::from(regs.start_line) + k) % 128;
        for (x, out) in dst.iter_mut().enumerate() {
            let x = if self.mirror_x {
                self.width - 1 - x as u32
            } else {
                x as u32
            };
            let seg = if self.sh1107_seg_flip { 127 - x } else { x };
            let bit_row = if regs.segment_remap { 127 - seg } else { seg };
            let at = (bit_row / PAGE_ROWS) as usize * self.ram_columns as usize + column as usize;
            let byte = state.ram.get(at).copied().unwrap_or(0);
            let on = (byte >> (bit_row % PAGE_ROWS)) & 1 != 0;
            *out = if on != regs.inverse { lit } else { dark };
        }
    }
}

// ---------------------------------------------------------------------------
// The SPI face
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        // §8.1.3: "D/C̅ … SDIN is shifted into an 8-bit shift register on every
        // rising edge of SCLK in the order of D7, D6, … D0" — Mode 0, MSB
        // first. §8.1.4's 3-wire framing is the same with a ninth bit in front.
        let bits = match self.interface {
            Interface::Spi3 => 9,
            _ => 8,
        };
        Format::new(Mode::Mode0, bits, BitOrder::MsbFirst)
    }

    fn select(&self, _selected: bool) {
        // Nothing commits on CS. Each byte is acted on as it completes (§8.1.3
        // describes no frame longer than a byte), and a multi-byte command's
        // parameters survive a chip select that goes away between them —
        // firmware that raises CS between a `81h` and its contrast byte is
        // doing something odd, but the part does not forget.
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let (data, byte) = match self.interface {
            // §8.1.4: the first of nine bits is D/C̅.
            Interface::Spi3 => (mosi & 0x100 != 0, (mosi & 0xff) as u8),
            // §8.1.3: the pin says which it is, sampled with the byte. Read
            // into a local and released before `feed`, which takes the same
            // lock — this one is not re-entrant.
            _ => {
                let dc = self.state.lock().dc.is_high();
                (dc, (mosi & 0xff) as u8)
            }
        };
        self.feed(data, byte);
        // SDOUT does not exist on the SPI interface of this part; an undriven,
        // pulled-up MISO reads as ones.
        u32::MAX
    }

    fn peek(&self) -> u32 {
        u32::MAX
    }

    /// Yes: GDDRAM and the register file move with the order of the bits and
    /// nothing timed, the SPI face has no output at all, and `D/C̅` and `RES̅`
    /// catch the master up before they land ([`ControlSink`]).
    fn frame_level(&self) -> bool {
        true
    }
}

// ---------------------------------------------------------------------------
// The I²C face
// ---------------------------------------------------------------------------

impl I2cSlave for Shared {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let Address::Seven(seven) = address else {
            // §8.1.5 gives one seven-bit address and no ten-bit form.
            return Ack::Nack;
        };
        if seven != self.address {
            return Ack::Nack;
        }
        if dir == Direction::Read {
            // §8.1.5.2: the I²C interface writes only. There is no read
            // sequence in the datasheet and no way for the part to drive SDA
            // with GDDRAM, so answering one would be invention.
            return Ack::Nack;
        }
        self.state.lock().i2c = I2cPhase::Control;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let next = {
            let mut state = self.state.lock();
            match state.i2c {
                I2cPhase::Idle => return Ack::Nack,
                // §8.1.5.1: `Co` in bit 7, `D/C̅` in bit 6, the rest zero.
                I2cPhase::Control => {
                    let data = byte & CONTROL_DC != 0;
                    state.i2c = if byte & CONTROL_CO != 0 {
                        I2cPhase::One(data)
                    } else {
                        I2cPhase::Stream(data)
                    };
                    return Ack::Ack;
                }
                I2cPhase::Stream(data) => data,
                I2cPhase::One(data) => {
                    state.i2c = I2cPhase::Control;
                    data
                }
            }
        };
        self.feed(next, byte);
        Ack::Ack
    }

    fn read(&self) -> u8 {
        // Never reached: `address` NACKs a read. An undriven, pulled-up SDA.
        0xff
    }

    fn stop(&self) {
        self.state.lock().i2c = I2cPhase::Idle;
    }

    fn peek(&self) -> u8 {
        0xff
    }
}

// ---------------------------------------------------------------------------
// The control pins
// ---------------------------------------------------------------------------

/// One of the panel's two control inputs.
struct ControlSink {
    shared: Arc<Shared>,
    /// The SPI pins, so a level here can catch up a master delivering a frame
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
        // `D/C̅` is sampled with a byte's last bit, and `RES̅` throws away the
        // byte in flight: either way the bits before this level moved must
        // arrive first.
        self.pins.catch_up();
        let mut state = self.shared.state.lock();
        match self.line {
            pin::DC_LINE => state.dc = level,
            pin::RES_LINE => {
                let was = state.res;
                state.res = level;
                // §8.5: the part initialises while `RES̅` is low. Modelled on
                // the falling edge, which is when a board's power-on circuit
                // and a driver's GPIO pulse both do it.
                if was.is_high() && level.is_low() {
                    self.shared.hardware_reset(&mut state);
                }
            }
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Ssd1306 {
    fn class(&self) -> &'static DeviceClass {
        &SSD1306_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The one outward action: joining the I²C bus. The SPI bus wants its
        // slaves earlier, for the reason `new` gives.
        if let Some(bus) = &self.i2c_bus {
            bus.attach(Arc::clone(&self.shared) as Arc<dyn I2cSlave>)?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.shared.state.lock();
            self.shared.hardware_reset(&mut state);
            // GDDRAM survives a board reset for the same reason it survives a
            // `RES̅` pulse: §8.5 does not clear it, and the initialisation
            // sequence every driver ships clears it itself.
        }
        self.pins.reset();
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock();
        // **The framebuffer is architectural state**, and this is the line that
        // makes it so: a device-owned picture has no RAM device to be saved
        // with, unlike `lcd.scanout`'s, so it goes here or it is lost
        // (`crate::dev::lcd::panel`).
        w.write_bytes(&state.ram)?;
        w.write_u64(state.generation)?;
        let r = &state.regs;
        w.write_u8(r.mode.code())?;
        w.write_u8(r.column)?;
        w.write_u8(r.page)?;
        w.write_u8(r.column_range.0)?;
        w.write_u8(r.column_range.1)?;
        w.write_u8(r.page_range.0)?;
        w.write_u8(r.page_range.1)?;
        w.write_u8(r.start_line)?;
        w.write_u8(r.offset)?;
        w.write_u8(r.contrast)?;
        w.write_bool(r.segment_remap)?;
        w.write_bool(r.com_remap)?;
        w.write_bool(r.inverse)?;
        w.write_bool(r.entire_on)?;
        w.write_bool(r.display_on)?;
        w.write_u8(r.multiplex)?;
        w.write_u8(r.charge_pump)?;
        w.write_u8(r.clock)?;
        w.write_u8(r.precharge)?;
        w.write_u8(r.com_pins)?;
        w.write_u8(r.vcomh)?;
        w.write_u8(r.dc_dc)?;
        w.write_bool(r.scrolling)?;
        for byte in r.scroll {
            w.write_u8(byte)?;
        }
        w.write_u8(r.scroll_area.0)?;
        w.write_u8(r.scroll_area.1)?;
        w.write_u8(r.gpio)?;
        w.write_bool(r.locked)?;
        // The half-finished command, so a snapshot taken between `81h` and its
        // parameter resumes rather than reading the contrast as a command.
        w.write_bool(state.pending.is_some())?;
        let (cmd, wanted) = state.pending.unwrap_or((0, 0));
        w.write_u8(cmd)?;
        w.write_u8(wanted)?;
        for byte in state.args {
            w.write_u8(byte)?;
        }
        w.write_u8(state.args_len)?;
        w.write_u8(state.i2c.code())?;
        w.write_u32(state.unlisted)?;
        drop(state);
        // Both bit-level front ends, always, so the chunk has one layout
        // whatever the board wired up.
        let (rx, tx, count, selected, sck, mosi, loaded) = self.pins.snapshot();
        w.write_u32(rx)?;
        w.write_u32(tx)?;
        w.write_u8(count)?;
        w.write_bool(selected)?;
        w.write_bool(sck)?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)?;
        self.wires.snapshot().write(w)
        // `dc` and `res` are not saved: they are levels *other* devices drive,
        // and each restores its own state and drives them again
        // (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ram = r.read_bytes()?.to_vec();
        let generation = r.read_u64()?;
        let mut regs = Registers::new();
        regs.mode = AddrMode::from_code(r.read_u8()?);
        regs.column = r.read_u8()?;
        regs.page = r.read_u8()?;
        regs.column_range = (r.read_u8()?, r.read_u8()?);
        regs.page_range = (r.read_u8()?, r.read_u8()?);
        regs.start_line = r.read_u8()?;
        regs.offset = r.read_u8()?;
        regs.contrast = r.read_u8()?;
        regs.segment_remap = r.read_bool()?;
        regs.com_remap = r.read_bool()?;
        regs.inverse = r.read_bool()?;
        regs.entire_on = r.read_bool()?;
        regs.display_on = r.read_bool()?;
        regs.multiplex = r.read_u8()?;
        regs.charge_pump = r.read_u8()?;
        regs.clock = r.read_u8()?;
        regs.precharge = r.read_u8()?;
        regs.com_pins = r.read_u8()?;
        regs.vcomh = r.read_u8()?;
        regs.dc_dc = r.read_u8()?;
        regs.scrolling = r.read_bool()?;
        for slot in &mut regs.scroll {
            *slot = r.read_u8()?;
        }
        regs.scroll_area = (r.read_u8()?, r.read_u8()?);
        regs.gpio = r.read_u8()?;
        regs.locked = r.read_bool()?;
        // Both fields are always written, so both are always read: a
        // conditional decode would desynchronise the rest of the chunk.
        let has_pending = r.read_bool()?;
        let cmd = r.read_u8()?;
        let wanted = r.read_u8()?;
        let mut args = [0u8; MAX_ARGS];
        for slot in &mut args {
            *slot = r.read_u8()?;
        }
        let args_len = r.read_u8()?;
        let i2c = I2cPhase::from_code(r.read_u8()?);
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
        let bits = SlaveWiresState::read(r)?;

        {
            let mut state = self.shared.state.lock();
            if ram.len() == state.ram.len() {
                state.ram = ram;
            }
            state.generation = generation;
            state.regs = regs;
            state.pending = has_pending.then_some((cmd, wanted));
            state.args = args;
            state.args_len = args_len.min(args.len() as u8);
            state.i2c = i2c;
            state.unlisted = unlisted;
        }
        self.pins.restore(pins);
        self.wires.restore(bits);
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let control = |line: u32| -> SinkPin {
            let pin = Arc::new(ControlSink {
                shared: Arc::clone(&self.shared),
                pins: Arc::clone(&self.pins),
                line,
            });
            // Kept, because a net refers to its sinks weakly.
            self.control.lock().push(Arc::clone(&pin));
            SinkPin {
                sink: pin as Arc<dyn WireSink>,
                line,
            }
        };
        match port {
            pin::RES => Some(control(pin::RES_LINE)),
            // `D/C̅` exists as a pin only on the 4-wire framing; on the 3-wire
            // one it is tied low and the bit travels in the word, and on I²C
            // there is no such pin at all (§8.1, Table 8-1).
            pin::DC if self.shared.interface == Interface::Spi4 => Some(control(pin::DC_LINE)),
            spi_pin::SCK_NAME if self.shared.interface.is_spi() => Some(SinkPin {
                sink: self.pins.sink(spi_pin::SCK),
                line: spi_pin::SCK,
            }),
            spi_pin::MOSI_NAME if self.shared.interface.is_spi() => Some(SinkPin {
                sink: self.pins.sink(spi_pin::MOSI),
                line: spi_pin::MOSI,
            }),
            spi_pin::CS_NAME if self.shared.interface.is_spi() => Some(SinkPin {
                sink: self.pins.sink(spi_pin::CS),
                line: spi_pin::CS,
            }),
            i2c_line::SCL_NAME if self.shared.interface == Interface::I2c => Some(SinkPin {
                sink: self.wires.sink(i2c_line::SCL, sources),
                line: i2c_line::SCL,
            }),
            i2c_line::SDA_NAME if self.shared.interface == Interface::I2c => Some(SinkPin {
                sink: self.wires.sink(i2c_line::SDA, sources),
                line: i2c_line::SDA,
            }),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            i2c_line::SCL_NAME if self.shared.interface == Interface::I2c => {
                self.wires.connect(i2c_line::SCL, source);
            }
            i2c_line::SDA_NAME if self.shared.interface == Interface::I2c => {
                self.wires.connect(i2c_line::SDA, source);
            }
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: alloc::format!(
                        "an SSD1306 on `{}` drives nothing: its SPI interface has no data output \
                         at all (§8.1.3), and only the I²C lines are open drain",
                        self.shared.interface.name()
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        if self.shared.interface == Interface::I2c {
            self.wires.announce();
        }
    }
}

impl Instance for Ssd1306 {}

/// The `solomon.ssd1306` device class.
pub static SSD1306_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Solomon Systech SSD1306/SSD1309/SSD1312 and Sino Wealth SH1106/SH1107 \
              monochrome OLED: page-addressed GDDRAM, SPI and I2C transports",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "ssd1306 (default), ssd1309, sh1106 (132 columns, a two-column offset), \
                      sh1107 or ssd1312",
        },
        PropertySpec {
            name: "interface",
            kind: ValueKind::Str,
            required: false,
            summary: "spi4 (default, a D/C pin), spi3 (nine-bit words), or i2c (§8.1, Table 8-1)",
        },
        PropertySpec {
            name: "mount",
            kind: ValueKind::Str,
            required: false,
            summary: "normal (default, SEG0/COM0 top left) or rotated (the common 180° module); \
                      seg-flip and com-flip cancel half of it each",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "visible pixels across (default 128)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "visible pixels down, a whole number of eight-row pages (default 64)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI or I2C bus to attach to, whichever `interface` says",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select on that SPI bus (default 0)",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "the seven-bit I2C address: 0x3c with SA0 low, 0x3d with it high (§8.1.5)",
        },
        PropertySpec {
            name: "com-base",
            kind: ValueKind::Uint,
            required: false,
            summary: "SH1107 only: the COM pad under the glass's top row, the rows following up the pads",
        },
        PropertySpec {
            name: "seg-flip",
            kind: ValueKind::Bool,
            required: false,
            summary: "the last segment, not SEG0, under the glass's left column (SEG127 on an \
                      SH1107 whatever its width)",
        },
        PropertySpec {
            name: "com-flip",
            kind: ValueKind::Bool,
            required: false,
            summary: "the last driven common, not COM0, along the glass's top row",
        },
    ],
    construct: |props| Ok(Box::new(Ssd1306::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static SSD1306_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(Ssd1306::new(props)?);
        let panel = device.panel();
        Ok(Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
};

/// Add [`SSD1306_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&SSD1306_CLASS)
}

/// Bind [`SSD1306_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ssd1306::new(props)?)))
}

/// Register the snapshot steps that carry an older `solomon.ssd1306` chunk
/// forward.
///
/// v1 -> v2 widens the scroll parameters and the pending-command buffer from
/// six bytes to seven, the seventh zero (a v1 build never stored one), and
/// puts `DCh`'s GPIO at its SSD1309 reset (`10b`, pin low) and the `FDh`
/// lock open after the vertical scroll area. A v1 SSD1309 that was
/// mid-way through a scroll setup resumes waiting for the six or five bytes
/// it was counting, which is what it would have done.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let ram = r.read_bytes()?;
        out.write_bytes(ram)?;
        out.write_u64(r.read_u64()?)?;
        // `mode` to `scrolling`: twenty-three one-byte fields, unchanged.
        out.extend_from_slice(r.take(23)?);
        out.extend_from_slice(r.take(6)?);
        out.write_u8(0)?;
        // `scroll_area`, then the two new registers.
        out.extend_from_slice(r.take(2)?);
        out.write_u8(SSD1309_RESET_GPIO)?;
        out.write_bool(false)?;
        // `pending`, its command and count, then the arguments.
        out.extend_from_slice(r.take(3)?);
        out.extend_from_slice(r.take(6)?);
        out.write_u8(0)?;
        // `args_len` onward — I2C phase, the unlisted count, both front
        // ends — is unchanged.
        let rest = r.take(r.remaining())?;
        out.extend_from_slice(rest);
        Ok(())
    })
}

/// What the validator should know about `solomon.ssd1306`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .prop(PropSchema::new("interface", ValueKind::Str).values(Interface::NAMES))
        .prop(PropSchema::new("mount", ValueKind::Str).values(Mount::NAMES))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, 132))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, 128))
        .prop(PropSchema::new("com-base", ValueKind::Uint).range(0, 127))
        .prop(PropSchema::new("seg-flip", ValueKind::Bool))
        .prop(PropSchema::new("com-flip", ValueKind::Bool))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        // Both I²C lines are open drain, so each is an input *and* an output.
        .port(i2c_line::SCL_NAME, PortDir::InOut)
        .port(i2c_line::SDA_NAME, PortDir::InOut)
        .port(pin::DC, PortDir::In)
        .port(pin::RES, PortDir::In)
}
