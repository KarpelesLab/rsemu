//! The Sitronix ST7789 / ST7789V and ST7735 / ST7735S: a TFT controller with
//! its **own frame memory**, driven over SPI or the 8080-series parallel bus.
//!
//! 240×320 (ST7789) or 132×162 (ST7735) of 18-bit colour, on every 1.3″ to
//! 2.8″ IPS module worth buying. Like [`crate::dev::solomon::ssd1306`] and
//! unlike [`st7272a`](super::st7272a), **the picture is in the controller**:
//! `CASET` and `RASET` set a window, `RAMWR` streams pixels into it, and
//! nothing in guest memory is the screen. [`crate::dev::lcd::panel`] is the
//! seam that follows from that, and the reasoning is written down there rather
//! than twice.
//!
//! # Sources
//!
//! Sitronix **ST7789V** datasheet v1.0, chapters 7 (command list), 8 (command
//! description) and 9 (the serial interface), cited as §; and its MCU parallel
//! interface section (8080-I series, the IM-pin interface table and the
//! data-colour-coding tables for the eight- and sixteen-bit buses), cited by
//! name. The ST7735S
//! datasheet v1.1 for the smaller part's memory geometry. Both use the
//! MIPI DCS command numbering, so one model with a [`Variant`] covers them —
//! which is what issue #25 asks for and what a driver assumes anyway.
//!
//! No emulator was consulted (`ROADMAP.md` §1).
//!
//! # Commands are not counted, they are *addressed*
//!
//! This is the architectural difference from an SSD1306 and it is worth saying
//! plainly, because getting it wrong produces a model that desynchronises where
//! silicon cannot. On this part, **`D/CX` decides**: a byte clocked in with
//! `D/CX` low is a command, one with it high is a parameter of whatever command
//! came last (§9.1). There is no parameter count anywhere in the protocol and
//! there is nothing to stay in sync with. A command that arrives halfway
//! through the previous command's parameters simply *replaces* it, and every
//! parameter register the previous one had already latched keeps its new value
//! — which is exactly what happens on the wire.
//!
//! So `PVGAMCTRL` (`E0h`) with fourteen parameters cannot desynchronise the
//! stream however this model treats its arguments, and
//! `a_panel_tuning_command_with_fourteen_parameters_does_not_desynchronise_the_stream`
//! passes for a *structural* reason rather than because a table has the right
//! number in it. The panel-tuning commands `B0h`-`E0h` are therefore accepted
//! and their parameters discarded, with no count to get wrong — bar the two
//! that time the tearing-effect output and `RAMCTRL`, which are recorded byte
//! by byte the same way.
//!
//! # Frame memory and the write window
//!
//! §8.2.19-§8.2.22. `CASET` and `RASET` set inclusive start and end addresses;
//! `RAMWR` resets the pointer to the top left of that window and then advances
//! it — column first, wrapping to the next row at the column end and to the
//! window's first row at the row end. `WRMEMC` (`3Ch`) continues without
//! resetting, which is how a driver splits one window across several
//! transactions.
//!
//! **`MADCTL` (`36h`) turns the window**, not just the picture (§8.2.29). `MV`
//! exchanges the two axes, `MX` and `MY` reverse them. A driver that wants
//! landscape sets `MV` and then addresses `CASET` 0..319 and `RASET` 0..239 —
//! the window is in the *rotated* frame and the glass underneath it is still
//! physically portrait. That is why the model keeps one physical array and maps
//! each written pixel into it, rather than rotating on the way out:
//!
//! ```text
//!   (cx, cy) window  ──MV──►  (a, b)  ──MX,MY──►  (px, py) frame memory
//! ```
//!
//! `RGB` (bit 3) is applied on the way *out* instead, so `RAMRD` hands back
//! what `RAMWR` put in. The datasheet places the swap in the display data path
//! and does not say whether a read-back sees it; making the memory the
//! authority is the choice that keeps a write-then-read round trip honest, and
//! this sentence is where that choice is recorded.
//!
//! # Colour
//!
//! Frame memory is 18 bits — six per channel — whatever `COLMOD` says, and
//! `COLMOD` decides how an incoming stream is expanded into it (§8.2.33, and
//! §6's data-colour-coding tables):
//!
//! | `COLMOD & 07h` | Stream | Into 18 bits |
//! | --- | --- | --- |
//! | `5` | 16-bit 5-6-5, two bytes MSB first (`RAMCTRL.ENDIAN` below) | green straight through; red and blue gain a sixth bit per `RAMCTRL.EPF` — by default green's low bit |
//! | `6` | 18-bit, three bytes, low two bits ignored | straight through |
//! | `3` | 12-bit 4-4-4, three bytes per **two** pixels | 4→6 by replicating the top two bits |
//!
//! **Only `D2`–`D0` count.** ST7789VW §9.1.32 splits the byte in two: `D6`–`D4`
//! are the *RGB interface* colour format and `D2`–`D0` the *control
//! interface* one — the MCU bus, which is every interface this model has
//! (8080 and both SPI framings). The datasheet's own data-colour-coding
//! headings write the MCU formats as `3Ah = 03h`, `05h`, `06h` (§8.8), so a
//! host that sends `05h` gets 5-6-5 pixels, as it does `55h`. The RGB bits are
//! kept, as storage: `RDDCOLMOD` (`0Ch`, §9.1.7) reads them back with `D7`
//! and `D3` as zero. The ST7735 and ST7735S have only `IFPF[2:0]` there
//! (ST7735S §10.1.29/§10.1.33: `D7`–`D3` don't care, and `RDDCOLMOD` drives
//! them as zero), so on that variant the upper bits are not kept at all.
//!
//! The codes outside the table are a decision. `111` is "16M truncated" on the
//! ST7789 and "not used" on the ST7735; the ST7789's §8.8 gives it no
//! data-colour-coding table of its own, and "truncated" says what it is — eight
//! bits a channel, cut to the six frame memory holds — which is the 18-bit
//! stream's wire shape exactly (three bytes, low two bits ignored). `000`,
//! `001`, `010` and `100` are "no define and invalid" (§9.1.7); this model
//! takes them, too, as three bytes a pixel, the power-on format (`06h` on both
//! parts), rather than inventing a fourth shape. Both are recorded here because
//! the datasheet does not decide them.
//!
//! # `RAMCTRL` (`B0h`), on the ST7789
//!
//! ST7789VW §9.2.1. Two parameter bytes, reset `00h`/`F0h` by power-on, `RESX`
//! and `SWRESET` alike, and three of their fields change how pixels arrive:
//!
//! * **`ENDIAN`** (second byte, bit 3): `0` is the normal MSB-first order,
//!   `1` "Little Endian (LSB first)", and the datasheet's note limits it:
//!   "Little Endian only can be supported in 65K 8-bit and 9-bit interface".
//!   So it swaps the two bytes of a 5-6-5 pixel on `i8080-8` and nowhere
//!   else: the sixteen-bit bus carries a whole pixel per strobe, and the
//!   serial interfaces are neither of the two §8.8 names (§8.8.36 and §8.8.40
//!   are the 3- and 4-line serial interfaces), so on `spi3`/`spi4` the bit is
//!   stored and does nothing. The Trezor Model T's 2.5 releases set it
//!   (issue #150).
//! * **`EPF[1:0]`** (second byte, bits 5:4): how a 5-6-5 pixel becomes the
//!   eighteen bits of frame memory — §9.2.1's figure for the 65K format
//!   (and §8.8.3's "look-up table for 65k color data mapping"). Red and blue
//!   have five bits and get a sixth, low one: `00` a zero, `01` a one, `10`
//!   a copy of that channel's own top bit, and `11` — the reset value — a
//!   copy of **green's** low bit, `G0`, for both. Green passes straight
//!   through. The figure gives the 4K format no mapping, so a 4-4-4 pixel
//!   keeps the top-bits replication below.
//! * **`MDT[1:0]`** (second byte, bits 1:0): how an 18-bit pixel crosses the
//!   sixteen-bit bus, §8.8.11–§8.8.14. `00` (reset) is three strobes per two
//!   pixels, the table above; `01` two strobes a pixel, `R`/`G` then `B`, each
//!   in its byte's top six bits; `10` two strobes, `R G B[5:2]` across
//!   `D[15:0]` then `B[1:0]` on `D[15:14]`; `11` two strobes, `R[5:4]` on
//!   `D[1:0]` then `R[3:0] G B` on `D[15:0]`. §8.8 lists `MDT` for no other
//!   bus, so the eight-bit and serial streams ignore it.
//!
//! `RM` and `DM[1:0]` (first byte) hand the RAM and the display timing to the
//! RGB or VSYNC interface, which this model does not have; `RIM` is that
//! interface's width. They are stored and inert. The ST7735 has no `RAMCTRL`
//! (`B0h` is not in its command list), so there the bytes are discarded with
//! the rest of the panel-tuning block.
//!
//! Expanding those six bits to the eight [`Panel::read_row`] hands out
//! replicates the high bits into the low ones — `0x3f` becomes `0xff` rather
//! than `0xfc`, the same convention
//! [`FbFormat::decode`](crate::dev::lcd::scanout::FbFormat::decode) uses, and
//! the one that keeps white white. `dev/` still names no colour: these are the
//! channel intensities the silicon drives, and what they look like is the
//! host's business.
//!
//! # The 8080 parallel interface
//!
//! `interface = "i8080-8"` or `"i8080-16"` is the part with its IM pins
//! strapped for the 8080-I MCU bus, eight or sixteen data lines. The transport
//! is [`crate::bus::i8080`]: the device publishes a region, `i8080`, that a
//! board maps behind an external-memory chip select, and `dcx-bit` says which
//! bit of the byte offset within that mapping is wired to `D/CX` — 17 for
//! `FMC_A16` on a sixteen-bit STM32 bank. Each access that reaches the region
//! is one `WRX` or `RDX` strobe.
//!
//! A board with no external memory controller wires the **pins** instead:
//! `csx`, `dcx`, `wrx`, `rdx` and `d0`…`d7` (or `d15`), driven from GPIO
//! through [`crate::bus::i8080::Pins`]. Both front ends make the same
//! [`I8080Slave`] calls, so everything below holds for either; `dcx-bit` is
//! then left out, and without it there is no `i8080` region.
//!
//! **Only the transport differs**; the command interpreter is the one the SPI
//! faces feed. `D/CX` low is a command, high a parameter, exactly as on the
//! serial bus. On the eight-bit bus every strobe is one byte of the same
//! stream SPI carries, so pixel assembly is the table above. On the
//! sixteen-bit bus commands and their parameters use `D[7:0]` and the upper
//! lines are ignored, and **pixel data uses all sixteen**, which changes the
//! assembly per `COLMOD` (the datasheet's 16-bit data-colour-coding tables):
//!
//! | `COLMOD & 07h` | Strobes | `D[15:0]` |
//! | --- | --- | --- |
//! | `5` | one per pixel | `RRRRRGGG GGGBBBBB` |
//! | `3` | one per pixel | `xxxxRRRR GGGGBBBB` |
//! | `6`, and the rest | three per **two** pixels at `RAMCTRL.MDT = 00` (the reset; the other three below) | `R1 G1`, `B1 R2`, `G2 B2`, each channel in the top six bits of its byte |
//!
//! Reads go the same way. `RDDID`, `RDDST`, `RDDIM` and `GSCAN` drive one byte
//! per `RDX` strobe on `D[7:0]`, after the dummy read. `RAMRD`/`RDMEMC` drive the
//! dummy read and then, on the eight-bit bus, one 18-bit channel per strobe;
//! on the sixteen-bit bus two channels per strobe, high byte first — the same
//! three-strobes-per-two-pixels shape as an 18-bit write, because §8.2.24
//! makes read data 18 bits whatever `COLMOD` says. A parallel read **counts**:
//! it advances the parameter index, which is how the sixteen-bit bus tells the
//! dummy read (one byte) from the pixel reads after it (two). A read strobe
//! with `D/CX` low reads the undriven bus, all ones, and consumes nothing; the
//! datasheet only defines reads with `D/CX` high.
//!
//! # The glass
//!
//! ST7789VW §8.2.16/§8.2.17 make `INVOFF`/`INVON` the *controller's*
//! complement of the value it drives. What the module shows also depends on
//! the liquid crystal behind it: a twisted-nematic panel is normally white and
//! shows the driven value as it is, while an IPS panel is normally black and
//! shows its complement — which is why an IPS module's init sequence sends
//! `INVON`, and why on one every picture would otherwise come out
//! complemented (issue #151). So `glass = "normally-black"` complements the
//! output once more: `INVON` shows frame memory's true colours and `INVOFF` the
//! complement. `glass = "normally-white"` is the default and is what this model
//! always did. The controller does not know which glass it drives, so `RDDST`
//! and `RDDIM` report its own `INVON` state either way, and `RAMRD` still reads
//! frame memory. Sleep, display-off and partial mode's undriven lines stay
//! black on both: the model's picture of "not driven", not a statement about
//! the glass.
//!
//! # What is modelled, and what is recorded
//!
//! *Modelled* — visible in a picture: the window and its wrap, `MADCTL`,
//! `COLMOD`, `INVON`/`INVOFF` (through the glass's polarity, below),
//! `DISPON`/`DISPOFF`, `SLPIN`/`SLPOUT`,
//! `PTLON`/`PTLAR` partial mode, `VSCRDEF`/`VSCSAD` vertical scroll,
//! `IDMON` idle mode's eight-colour reduction, `RAMCTRL`'s `ENDIAN`, `EPF` and
//! `MDT` on the ST7789, and `SWRESET`.
//!
//! *Recorded and inert*: `GAMSET` and the rest of the `B0h`-`E0h`
//! panel-tuning block (gate, power, gamma — analogue settings with no digital
//! consequence), and `WRDISBV`/`WRCTRLD`/`WRCACE`/`WRCABCMB` (a backlight PWM
//! duty this model has no lamp for). On the ST7789, `PORCTRL` (`B2h`) and
//! `FRCTRL2` (`C6h`) are recorded because they time the tearing-effect
//! output, below; the picture still does not depend on them.
//!
//! # The tearing-effect output
//!
//! Sources: the Sitronix **ST7789VW** datasheet v1.0 (2017/09), which carries
//! the same command set with its own numbering — §8.15 *Tearing Effect*,
//! §9.1.26 `TEOFF`, §9.1.27 `TEON`, §9.1.35 `STE`, §9.2.3 `PORCTRL` and
//! §9.2.18 `FRCTRL2`.
//!
//! The picture has no refresh to model ([`crate::dev::lcd::panel`] says why),
//! but `TE` is an *output*, and a driver that synchronises its `RAMWR` to it
//! waits on its edges. So the pin is opt-in: `te = true` makes the device
//! lazily advanced on its `clock`, which stands for the part's internal
//! oscillator — **10 MHz** in the datasheet's frame-rate formula — and adds a
//! `te` output port. Without it nothing here exists and nothing is scheduled.
//! Only the ST7789 variant has it: the ST7735's frame-rate registers are a
//! different set at different opcodes, and they are not modelled.
//!
//! Two older spellings, from the release that first drove the pin, keep
//! working. A part the board gives a `clock` and says nothing about `te` is
//! taken to mean `te = true` (an explicit `te = false` keeps a clocked part
//! dark). And `clock-hz` names the domain's rate when it is not the
//! oscillator's own 10 MHz: oscillator count `c` then lands on domain tick
//! `⌈c × clock-hz / 10 MHz⌉`, computed from tick 0 every time so no remainder
//! accumulates. At the default the two are the same number. Refused at bind,
//! rather than ignored: `te = true` with no `clock`, `clock-hz` on a part with
//! no `te`, and a `clock` on an ST7735 that does not say `te = false`.
//!
//! One oscillator period is one tick of a 10 MHz clock, and the scan is
//! §9.2.18 note 1's formula taken apart:
//!
//! ```text
//!   frame rate = 10 MHz / ((320 + FPA + BPA) × (250 + RTNA × 16))
//!   one line   = 250 + 16 × RTNA ticks          (FRCTRL2 RTNA[4:0], reset 0Fh)
//!   one frame  = 320 + FPA + BPA lines          (PORCTRL BPA/FPA, reset 0Ch/0Ch)
//! ```
//!
//! which at the reset values is 168 560 ticks, 59.3 Hz — the 60 Hz the
//! datasheet's table rounds it to. The table itself is *characterised* rather
//! than computed (it says 119 Hz for `RTNA = 0`, where the formula gives
//! 116 Hz); this model uses the formula, because a table cannot be extended to
//! porch settings it was not measured at.
//!
//! Each frame begins with its vertical blanking: `FPA + BPA` lines with no
//! panel update, then 320 lines that read frame memory. With `TEON` and
//! `TEM = 0`, `TE` is high for exactly the blanking — §8.15.1's `tvdh`, "the
//! LCD display is not updated from the Frame Memory" — and low for the rest,
//! `tvdl`. At the reset timing that is 1.18 ms high and 15.7 ms low, inside
//! Table 17's minimums of 1000 µs and 13 ms.
//!
//! * `TEON` (`35h`) turns the output on, and "has no effect when tearing
//!   effect output is already on" (§9.1.27): a second `TEON` changes nothing.
//! * `STE` (`44h`) "turns on the display module's Tearing Effect output signal
//!   … when the display module reaches line N", V-blanking only, and "with
//!   N=0 is equivalent to tearing effect line on with TEM=0" (§9.1.35). So
//!   it is modelled as the same pulse moved `N` lines later, line 0 being the
//!   first line of the blanking; a pulse that would run past the end of the
//!   frame is cut there. *Where* line `N` is counted from is inferred from
//!   that equivalence, not stated.
//! * `TEOFF` (`34h`) drops the output at once, and sleep holds it low
//!   (§9.1.27's note: "During Sleep In Mode … Tearing Effect Output pin will be
//!   active Low"), because the oscillator is stopped and nothing is scanned.
//!   `SLPOUT` starts the scan with a frame beginning on that tick.
//! * Every timing change — `TEON`, `STE`, `PORCTRL`, `FRCTRL2` — takes effect
//!   at the **next frame boundary**, which is what §9.1.35's restriction says
//!   for `STE` and the only point at which a new line length is defined for
//!   the others.
//!
//! **Not modelled, and said here:** `TEM = 1`'s horizontal pulses (§8.15.1,
//! "one V-sync and 320 H-sync pulses per field"). The datasheet gives their
//! widths only as microsecond limits at 60 Hz (Table 17's `thdl`/`thdh`), not
//! as a number of oscillator clocks, so there is no width to compute; a
//! `TEM = 1` part pulses on the V-blanking alone. Partial and idle mode's own
//! frame rates (`FRCTRL1`, `B3h`, and `PORCTRL`'s `PSEN` porches) are not
//! modelled either: those modes run at the normal-mode timing. `GSCAN` still
//! answers zero.
//!
//! **Checked against the datasheet**, section by section, with what it leaves
//! open said as such:
//!
//! * *Agrees.* §9.2.18 note 1's formula, with note 3's `FPA = BPA = 0Ch` for
//!   its table; `FRCTRL2`'s reset value `0Fh` and `PORCTRL`'s
//!   `0Ch/0Ch/00h/33h/33h` on power-on, software and hardware reset (§9.2.18,
//!   §9.2.3), `BPA`/`FPA` being seven bits; `TEON` and `TEOFF` each having
//!   "no effect" when the output is already on or off, and both defaulting
//!   off on every reset (§9.1.27, §9.1.26); the pin "active Low" in Sleep In
//!   (§8.15.1's note, §9.1.27's note); `STE` taking effect "on the frame
//!   following the current frame", the output running on as previously
//!   programmed until then (§9.1.35's restriction); `RDDST`'s `TEON` at bit 1
//!   of the fourth parameter and `TEM` at bit 5 of the fifth (§9.1.4); and
//!   the reset timing's `tvdh` 1.176 ms and `tvdl` 15.68 ms against Table 17's
//!   minimums of 1000 µs and 13 ms, "Idle Mode Off (Frame Rate = 60 Hz)".
//! * *Open, and decided here.* §9.2.3 calls `0x01` the minimum `BPA` and
//!   `FPA` and does not say what `0x00` does: this model counts a zero as
//!   zero lines, so both at zero give no pulse. The datasheet fixes no phase
//!   between `SLPOUT` and the scan, and its waveforms are drawn `tvdl` first;
//!   this model opens each frame with its blanking, which is the confirmed
//!   behaviour drivers have been run against. It gives `TEON` no latency;
//!   this model applies it at the next frame, as `STE` is. And it does not
//!   say what an `STE` line past the end of the frame does: here, no pulse.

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
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::machine::realize::{BindCtx, Instance};

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
const CLASS_NAME: &str = "sitronix.st77xx";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// v2 (released) appended a frame clock that ran active lines first; v3
/// replaces that tail with the scan below, which runs the blanking first and
/// knows `STE`'s line; v4 appends the 8080 pin front end; v5 appends
/// `RAMCTRL`. [`migrations`] carries v1 to v4 chunks up.
const STATE_VERSION: u32 = 5;

/// The size of the v2 tail, which [`migrations`] strips off a v2 chunk:
/// `FRCTRL2`, `PORCTRL`'s five bytes, the domain tick, and the frame clock.
const V2_TAIL: usize = 1 + 5 + 8 + 1 + 8 + 8 + 8 + 1 + 1;

// ---------------------------------------------------------------------------
// The command set (§7)
// ---------------------------------------------------------------------------

/// No operation (§8.2.1).
pub const NOP: u8 = 0x00;
/// Software reset (§8.2.2).
pub const SWRESET: u8 = 0x01;
/// Read display identification (§8.2.3).
pub const RDDID: u8 = 0x04;
/// Read display status (§8.2.4).
pub const RDDST: u8 = 0x09;
/// Read display image mode (ST7789VW §9.1.8).
pub const RDDIM: u8 = 0x0d;
/// Sleep in (§8.2.12).
pub const SLPIN: u8 = 0x10;
/// Sleep out (§8.2.13).
pub const SLPOUT: u8 = 0x11;
/// Partial display mode on (§8.2.14).
pub const PTLON: u8 = 0x12;
/// Normal display mode on (§8.2.15).
pub const NORON: u8 = 0x13;
/// Display inversion off (§8.2.16).
pub const INVOFF: u8 = 0x20;
/// Display inversion on (§8.2.17).
pub const INVON: u8 = 0x21;
/// Gamma curve select (§8.2.18).
pub const GAMSET: u8 = 0x26;
/// Display off (§8.2.19).
pub const DISPOFF: u8 = 0x28;
/// Display on (§8.2.20).
pub const DISPON: u8 = 0x29;
/// Column address set (§8.2.21).
pub const CASET: u8 = 0x2a;
/// Row address set (§8.2.22).
pub const RASET: u8 = 0x2b;
/// Memory write (§8.2.23).
pub const RAMWR: u8 = 0x2c;
/// Memory read (§8.2.24).
pub const RAMRD: u8 = 0x2e;
/// Partial area (§8.2.25).
pub const PTLAR: u8 = 0x30;
/// Vertical scrolling definition (§8.2.26).
pub const VSCRDEF: u8 = 0x33;
/// Tearing effect line off (§8.2.27).
pub const TEOFF: u8 = 0x34;
/// Tearing effect line on (§8.2.28).
pub const TEON: u8 = 0x35;
/// Memory data access control (§8.2.29).
pub const MADCTL: u8 = 0x36;
/// Vertical scroll start address of RAM (§8.2.30).
pub const VSCSAD: u8 = 0x37;
/// Idle mode off (§8.2.31).
pub const IDMOFF: u8 = 0x38;
/// Idle mode on (§8.2.32).
pub const IDMON: u8 = 0x39;
/// Interface pixel format (§8.2.33).
pub const COLMOD: u8 = 0x3a;
/// Write memory continue (§8.2.34).
pub const WRMEMC: u8 = 0x3c;
/// Read display pixel format (ST7789VW §9.1.7).
pub const RDDCOLMOD: u8 = 0x0c;
/// Read memory continue (§8.2.35).
pub const RDMEMC: u8 = 0x3e;
/// Set tear scanline (§8.2.36).
pub const STE: u8 = 0x44;
/// Get scanline (§8.2.37).
pub const GSCAN: u8 = 0x45;
/// Write display brightness (§8.2.38).
pub const WRDISBV: u8 = 0x51;
/// Write CTRL display (§8.2.40).
pub const WRCTRLD: u8 = 0x53;
/// Write content adaptive brightness control (§8.2.42).
pub const WRCACE: u8 = 0x55;
/// Write CABC minimum brightness (§8.2.44).
pub const WRCABCMB: u8 = 0x5e;
/// RAM control, ST7789 (ST7789VW §9.2.1): `RM`/`DM` and `EPF`/`ENDIAN`/`RIM`/
/// `MDT`.
pub const RAMCTRL: u8 = 0xb0;
/// Porch setting, ST7789 (ST7789VW §9.2.3): `BPA`, `FPA`, `PSEN`, and the
/// idle and partial porches.
pub const PORCTRL: u8 = 0xb2;
/// Frame rate control in normal mode, ST7789 (ST7789VW §9.2.18): `NLA[2:0]`
/// and `RTNA[4:0]`.
pub const FRCTRL2: u8 = 0xc6;

/// How many lines an ST7789 scans besides its porches: the `320` of
/// ST7789VW §9.2.18 note 1's frame-rate formula.
const ST7789_LINES: u64 = 320;
/// Oscillator clocks in a line at `RTNA = 0`, and how many each step of
/// `RTNA` adds (§9.2.18 note 1: `250 + RTNA[4:0] × 16`).
const LINE_BASE: u64 = 250;
const LINE_STEP: u64 = 16;

/// What the scheduler is told when nothing is pending.
const NO_EVENT: u64 = u64::MAX;

/// The internal oscillator §9.2.18's frame-rate formula is written in, and the
/// default `clock-hz` (ST7789VW datasheet, note 1 to `FRCTRL2`).
pub const OSC_HZ: u64 = 10_000_000;

/// `MADCTL` bit 7: row address order (§8.2.29).
pub const MADCTL_MY: u8 = 1 << 7;
/// `MADCTL` bit 6: column address order.
pub const MADCTL_MX: u8 = 1 << 6;
/// `MADCTL` bit 5: row/column exchange.
pub const MADCTL_MV: u8 = 1 << 5;
/// `MADCTL` bit 4: vertical refresh order. Not observable; recorded.
pub const MADCTL_ML: u8 = 1 << 4;
/// `MADCTL` bit 3: RGB/BGR order.
pub const MADCTL_RGB: u8 = 1 << 3;
/// `MADCTL` bit 2: horizontal refresh order. Not observable; recorded.
pub const MADCTL_MH: u8 = 1 << 2;

/// `COLMOD` 12-bit, 4-4-4 (§8.2.33). The MCU interface reads only the low
/// three bits ([`COLMOD_MCU`]); this is the byte a driver usually sends.
pub const COLMOD_12BIT: u8 = 0x53;
/// `COLMOD` 16-bit, 5-6-5.
pub const COLMOD_16BIT: u8 = 0x55;
/// `COLMOD` 18-bit, 6-6-6.
pub const COLMOD_18BIT: u8 = 0x66;
/// `COLMOD`'s control-interface (MCU) format field, `D2`–`D0` (ST7789VW
/// §9.1.32). `D6`–`D4` are the RGB interface's, which this model has not.
pub const COLMOD_MCU: u8 = 0x07;
/// `COLMOD` after a hardware reset: RGB-interface bits clear, 18-bit on the
/// control interface (ST7789VW §9.1.7's default, `0000-0110`; ST7735S the same).
pub const COLMOD_RESET: u8 = 0x06;

/// The control-interface format codes, `COLMOD & 07h` (ST7789VW §9.1.32).
const MCU_12BIT: u8 = COLMOD_12BIT & COLMOD_MCU;
const MCU_16BIT: u8 = COLMOD_16BIT & COLMOD_MCU;

// ---------------------------------------------------------------------------
// RAMCTRL's second byte (ST7789VW §9.2.1)
/// `ENDIAN`: the two bytes of a 5-6-5 pixel arrive LSB first, on `i8080-8`.
pub const RAMCTRL_ENDIAN: u8 = 1 << 3;
/// `EPF[1:0]`, the 65K-to-18-bit mapping.
pub const RAMCTRL_EPF_SHIFT: u32 = 4;
/// `MDT[1:0]`, the 18-bit transfer on the sixteen-bit bus.
pub const RAMCTRL_MDT: u8 = 0x03;
/// `RAMCTRL` after any reset: `00h`, `F0h` (EPF = 11, MDT = 00, MSB first).
pub const RAMCTRL_RESET: (u8, u8) = (0x00, 0xf0);

// ---------------------------------------------------------------------------
// Variants
// ---------------------------------------------------------------------------

/// Which member of the family this is.
///
/// The difference the model cares about is the size of frame memory; the
/// command set is the same MIPI DCS numbering on all of them, which is why one
/// file covers the lot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[non_exhaustive]
pub enum Variant {
    /// ST7789 / ST7789V: 240 × 320 × 18 bits (§8.7).
    #[default]
    St7789,
    /// ST7735 / ST7735S: 132 × 162 × 18 bits, of which a module shows
    /// 128 × 160 or 80 × 160 through an offset.
    St7735,
}

impl Variant {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Variant> {
        match name {
            "st7789" | "st7789v" => Some(Variant::St7789),
            "st7735" | "st7735s" => Some(Variant::St7735),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::St7789 => "st7789",
            Variant::St7735 => "st7735",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["st7789", "st7789v", "st7735", "st7735s"];

    /// Frame memory, in pixels: `(columns, rows)`.
    #[must_use]
    pub const fn memory(self) -> (u32, u32) {
        match self {
            Variant::St7789 => (240, 320),
            Variant::St7735 => (132, 162),
        }
    }

    /// The default visible glass, in pixels.
    #[must_use]
    pub const fn glass(self) -> (u32, u32) {
        match self {
            Variant::St7789 => (240, 320),
            Variant::St7735 => (128, 160),
        }
    }

    /// The three bytes `RDDID` answers with (§8.2.3).
    ///
    /// The ST7789V's are the datasheet's: manufacturer `85h`, version `85h`,
    /// module/driver `52h`. A board that needs another part's writes the `id`
    /// property.
    #[must_use]
    pub const fn id(self) -> [u8; 3] {
        match self {
            Variant::St7789 => [0x85, 0x85, 0x52],
            Variant::St7735 => [0x7c, 0x89, 0xf0],
        }
    }
}

/// Which interface the board strapped with the IM pins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Interface {
    /// 4-line SPI: eight-bit words and a `D/CX` pin (§9.1).
    #[default]
    Spi4,
    /// 3-line SPI (`SPI_3W`): nine-bit words whose first bit is `D/CX`.
    Spi3,
    /// 8080-I parallel, `D[7:0]`.
    I8080x8,
    /// 8080-I parallel, `D[15:0]`.
    I8080x16,
}

impl Interface {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Interface> {
        match name {
            "spi4" => Some(Interface::Spi4),
            "spi3" => Some(Interface::Spi3),
            "i8080-8" => Some(Interface::I8080x8),
            "i8080-16" => Some(Interface::I8080x16),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Interface::Spi4 => "spi4",
            Interface::Spi3 => "spi3",
            Interface::I8080x8 => "i8080-8",
            Interface::I8080x16 => "i8080-16",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["spi4", "spi3", "i8080-8", "i8080-16"];

    /// The parallel bus width, for the two 8080 interfaces.
    #[must_use]
    pub const fn parallel(self) -> Option<BusWidth> {
        match self {
            Interface::Spi4 | Interface::Spi3 => None,
            Interface::I8080x8 => Some(BusWidth::D8),
            Interface::I8080x16 => Some(BusWidth::D16),
        }
    }
}

/// Which way the liquid crystal under the controller goes when it is not
/// driven: the glass's polarity, a property of the *module* rather than of the
/// controller.
///
/// ST7789VW §8.2.16/§8.2.17 define `INVOFF`/`INVON` as the controller's own
/// complement of the value it drives, and say nothing about what the glass
/// does with that value. A twisted-nematic panel is normally white: drive
/// little and it passes light, which is what the frame-memory value means.
/// An IPS panel is normally black, the other way round, so the module's init
/// sequence sends `INVON` and the complement of a complement is the picture
/// frame memory holds. This model drives a normally-white panel unless told
/// otherwise; [`Glass::NormallyBlack`] complements the output once more.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Glass {
    /// Twisted nematic, normally white: `INVOFF` shows frame memory as it is.
    #[default]
    NormallyWhite,
    /// IPS, normally black: `INVON` shows frame memory as it is, `INVOFF` its
    /// complement.
    NormallyBlack,
}

impl Glass {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Glass> {
        match name {
            "normally-white" => Some(Glass::NormallyWhite),
            "normally-black" => Some(Glass::NormallyBlack),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Glass::NormallyWhite => "normally-white",
            Glass::NormallyBlack => "normally-black",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["normally-white", "normally-black"];
}

/// How the glass is fitted to the board, as the person looking at it sees it.
///
/// Frame memory and `MADCTL` describe the picture in the glass's own
/// coordinates: its first scanned row is the glass's top. A module fitted
/// turned a quarter turn — the Waveshare 1.3″ HAT's, whose driver sends
/// `MADCTL` `MV|MX` to stand its picture up — shows that picture turned. A
/// board property, like [`Glass`]: the controller does not know, and nothing
/// it reports changes. Only the host's view turns; the geometry of a turned
/// mount swaps width and height.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Mount {
    /// The glass as the datasheet draws it.
    #[default]
    Normal,
    /// Turned a quarter turn clockwise: the glass's top edge on the right.
    Clockwise,
    /// Turned half a turn.
    UpsideDown,
    /// Turned a quarter turn anticlockwise: the glass's top edge on the left.
    Anticlockwise,
}

impl Mount {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Mount> {
        match name {
            "normal" => Some(Mount::Normal),
            "clockwise" => Some(Mount::Clockwise),
            "upside-down" => Some(Mount::UpsideDown),
            "anticlockwise" => Some(Mount::Anticlockwise),
            _ => None,
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] =
        &["normal", "clockwise", "upside-down", "anticlockwise"];

    /// Whether the viewer's width is the glass's height.
    const fn turned(self) -> bool {
        matches!(self, Mount::Clockwise | Mount::Anticlockwise)
    }

    /// The glass pixel the viewer sees at `(vx, vy)`, on glass `w` x `h`.
    const fn glass_at(self, vx: u32, vy: u32, w: u32, h: u32) -> (u32, u32) {
        match self {
            Mount::Normal => (vx, vy),
            // Glass `(gx, gy)` lands at viewer `(h-1-gy, gx)`; read it back.
            Mount::Clockwise => (vy, h - 1 - vx),
            Mount::UpsideDown => (w - 1 - vx, h - 1 - vy),
            // Glass `(gx, gy)` lands at viewer `(gy, w-1-gx)`.
            Mount::Anticlockwise => (w - 1 - vy, vx),
        }
    }
}

/// The name of the region the 8080 interfaces publish.
pub const I8080_REGION: &str = "i8080";

/// The pin names a machine description wires, beyond SPI's own.
pub mod pin {
    /// The data/command select, `D/CX`. High is a parameter (§9.1). 4-line
    /// framing only.
    pub const DC: &str = "dc";
    /// The reset input, `RESX`. Active low (§8.1).
    pub const RES: &str = "res";
    /// The tearing-effect output, `TE` (ST7789VW §8.15). Only with `te = true`.
    pub const TE: &str = "te";

    /// Wire line for [`DC`], numbered past the SPI front end's own.
    pub const DC_LINE: u32 = 16;
    /// Wire line for [`RES`].
    pub const RES_LINE: u32 = 17;
}

// ---------------------------------------------------------------------------
// Registers
// ---------------------------------------------------------------------------

/// Everything the command set sets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Registers {
    /// `2Ah`: the inclusive column window.
    pub column: (u16, u16),
    /// `2Bh`: the inclusive row window.
    pub row: (u16, u16),
    /// `36h`, whole.
    pub madctl: u8,
    /// `3Ah`: whole on an ST7789 (only `D2`–`D0` decide the pixel format;
    /// `D6`–`D4` are storage), `IFPF[2:0]` alone on an ST7735.
    pub colmod: u8,
    /// `21h`/`20h`.
    pub inverted: bool,
    /// `29h`/`28h`.
    pub display_on: bool,
    /// `10h`/`11h`. Sleeping is black (§8.2.12).
    pub sleeping: bool,
    /// `12h`/`13h`.
    pub partial: bool,
    /// `39h`/`38h`: eight-colour idle mode (§8.2.32).
    pub idle: bool,
    /// `30h`: the partial area, inclusive.
    pub partial_area: (u16, u16),
    /// `33h`: top fixed, scrolling, bottom fixed.
    pub scroll: (u16, u16, u16),
    /// `37h`: the first row of frame memory shown in the scrolling area.
    pub scroll_start: u16,
    /// `35h`/`34h`, and `35h`'s mode parameter — `Some(0)` after an `44h`,
    /// which turns the output on in its V-blanking mode.
    pub tearing: Option<u8>,
    /// `44h`: the line `TE` rises on, counted from the start of the blanking.
    pub tear_scanline: u16,
    /// `B2h` on an ST7789: back and front porch in normal mode, `(BPA, FPA)`.
    pub porch: (u8, u8),
    /// `C6h` on an ST7789, whole: `NLA[2:0]` and `RTNA[4:0]`.
    pub frame_rate: u8,
    /// `B0h` on an ST7789, both bytes as written (§9.2.1).
    pub ram_control: (u8, u8),
    /// `26h`. Recorded; inert.
    pub gamma_curve: u8,
    /// `51h`. Recorded; inert — there is no backlight here.
    pub brightness: u8,
    /// `53h`. Recorded; inert.
    pub ctrl_display: u8,
}

impl Default for Registers {
    fn default() -> Registers {
        Registers::new()
    }
}

impl Registers {
    /// Every register at the value §8.1's power-on sequence leaves it at.
    #[must_use]
    pub const fn new() -> Registers {
        Registers {
            column: (0, 0),
            row: (0, 0),
            madctl: 0,
            // ST7789VW §9.1.7/§9.1.32: 18-bit on the control interface and
            // the RGB-interface field clear — `RDDCOLMOD` reads `06h` after a
            // power-on or hardware reset. ST7735S §10.1.7 agrees.
            colmod: COLMOD_RESET,
            inverted: false,
            display_on: false,
            // §8.2.12: the part comes up in sleep-in mode.
            sleeping: true,
            partial: false,
            idle: false,
            partial_area: (0, 0),
            scroll: (0, 0, 0),
            scroll_start: 0,
            tearing: None,
            tear_scanline: 0,
            // ST7789VW §9.2.3 and §9.2.18: "0Ch/0Ch/00h/33h/33h" and "0Fh",
            // on power-on, software and hardware reset alike.
            porch: (0x0c, 0x0c),
            frame_rate: 0x0f,
            ram_control: RAMCTRL_RESET,
            gamma_curve: 0x01,
            brightness: 0,
            ctrl_display: 0,
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The ST77xx family as a device.
#[derive(Debug)]
pub struct St77xx {
    shared: Arc<Shared>,
    pins: Arc<SlavePins>,
    /// The `dc` and `res` pins handed out by [`Device::sink`], kept alive
    /// because a net refers to its sinks weakly (`core::device`).
    control: Mutex<Vec<Arc<ControlSink>>>,
    /// The 8080 port, on the two parallel interfaces with a `dcx-bit`.
    i8080: Option<RegionRef>,
    /// The 8080 pins. Present whatever the interface is, so the snapshot has
    /// one layout; only a parallel interface offers them to a board.
    gpio: Arc<I8080Pins>,
}

/// Everything both halves of the device reach.
struct Shared {
    state: Mutex<State>,
    variant: Variant,
    interface: Interface,
    /// The glass's polarity: whether the driven value is complemented once
    /// more on its way to the host. A construction property, so not saved.
    glass: Glass,
    /// How the glass is fitted. A construction property, so not saved.
    mount: Mount,
    /// The glass, read whole for a turned mount, and the generation it was
    /// read at. Derived: never saved, rebuilt when the generation moves.
    turned: Mutex<(u64, Vec<[u8; 3]>)>,
    /// Frame memory, in pixels.
    mem_width: u32,
    mem_height: u32,
    /// The visible glass.
    width: u32,
    height: u32,
    /// Where the glass sits in frame memory.
    col_offset: u32,
    row_offset: u32,
    /// What `RDDID` answers.
    id: [u8; 3],
    /// The `te` property as written: `None` when the machine file is silent,
    /// which [`Instance::bind`] resolves from whether there is a clock.
    te_prop: Option<bool>,
    /// `te = true`, or implied by a clock: the device is lazily advanced and
    /// drives `TE`. Settled by [`Instance::bind`] before anything runs.
    te_enabled: AtomicBool,
    /// The frequency of the clock domain, in hertz: the `clock-hz` property,
    /// [`OSC_HZ`] by default.
    clock_hz: u64,
    /// Whether the machine file wrote `clock-hz`, which means nothing without
    /// `te` and is refused there rather than ignored.
    clock_hz_given: bool,
    /// Whether the command in progress times the scan, so that its
    /// parameters are worth a catch-up. Mirrors `State::cmd`.
    timing_cmd: AtomicBool,
    /// [`State::ticks`], for the scheduler's lock-free question.
    tick: AtomicU64,
    /// The next `TE` edge or frame boundary, or [`NO_EVENT`].
    next_event: AtomicU64,
    /// The `TE` output, connected at realize time.
    te_pin: Mutex<Option<WireSource>>,
    /// The catch-up handle a command syncs through.
    lazy: Mutex<Option<LazyHandle>>,
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// `mem_width × mem_height` pixels, three **six-bit** channels each: frame
    /// memory is 18 bits whatever `COLMOD` says (§8.7).
    ram: Vec<u8>,
    /// How many times the visible picture has been able to change.
    generation: u64,
    /// The command set's registers.
    regs: Registers,
    /// The command the last `D/CX`-low byte named, and how many parameters of
    /// it have arrived. There is no count to reach: see the module docs.
    cmd: u8,
    param: u16,
    /// The write pointer, in window coordinates.
    write: (u16, u16),
    /// The read pointer, ditto.
    read: (u16, u16),
    /// Bytes of a pixel gathered so far, for a format wider than a byte.
    pixel: [u8; 3],
    pixel_len: u8,
    /// What the part is driving on `SDO`, oldest first (§9.1's read frames).
    out: Vec<u8>,
    /// The `D/CX` pin, for the 4-line framing. High is a parameter.
    dc: Level,
    /// The `RESX` pin. Low resets.
    res: Level,
    /// The line `TE` is commanded to rise on, or `None` while it is off: what
    /// `TEON`, `STE` and `TEOFF` set. The scan takes it at the next frame.
    te: Option<u16>,
    /// The panel scan, as far as the `TE` output can see it.
    scan: Scan,
    /// Clock-domain ticks simulated. [`Scan::tick`] counts oscillator clocks;
    /// the two are the same number at the default `clock-hz`. Never rewound:
    /// a reset does not rewind time.
    ticks: u64,
}

/// The panel scan, as `TE` sees it. Only advanced with `te = true`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Scan {
    /// Oscillator clocks simulated.
    tick: u64,
    /// The tick the frame being scanned began on.
    frame_start: u64,
    /// Latched at that frame's start: oscillator clocks per line.
    line: u64,
    /// Latched: lines in the frame, porches included.
    lines: u64,
    /// Latched: the blanking, `FPA + BPA` lines.
    porch: u64,
    /// Latched: [`State::te`] as the frame began.
    te: Option<u16>,
    /// The level the `TE` pin is at.
    level: bool,
}

impl Scan {
    /// How many ticks the frame being scanned lasts.
    const fn frame_len(&self) -> u64 {
        self.line * self.lines
    }

    /// `TE`'s high window in this frame, as offsets from its start.
    fn window(&self) -> Option<(u64, u64)> {
        let n = u64::from(self.te?);
        if n >= self.lines || self.porch == 0 {
            return None;
        }
        let rise = n * self.line;
        Some((rise, (rise + self.porch * self.line).min(self.frame_len())))
    }

    /// The level `TE` has at `tick`, which is inside this frame.
    fn level_at(&self, tick: u64) -> bool {
        let at = tick - self.frame_start;
        self.window()
            .is_some_and(|(rise, fall)| rise <= at && at < fall)
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("variant", &self.variant)
            .field("width", &self.width)
            .field("height", &self.height);
        match self.state.try_lock() {
            // Frame memory is the bulk of the state and never what the reader
            // of a failing test wants first.
            Some(state) => s.field("regs", &state.regs).finish(),
            None => s.field("regs", &"<in use>").finish(),
        }
    }
}

impl St77xx {
    /// Validate `props` and build the controller.
    ///
    /// Properties:
    ///
    /// * `variant` — `st7789`/`st7789v` (the default) or `st7735`/`st7735s`.
    /// * `interface` — `spi4` (the default, a `D/CX` pin) or `spi3`.
    /// * `width`, `height` — the visible glass. The variant's own by default.
    /// * `col-offset`, `row-offset` — where the glass sits in frame memory. A
    ///   240×240 ST7789 module is `0, 0`; a 128×160 ST7735 module is `2, 1`;
    ///   an 80×160 one is `26, 1`.
    /// * `id` — the three bytes `RDDID` answers, as one number. The variant's
    ///   own by default.
    /// * `glass` — `normally-white` (the default, a TN panel) or
    ///   `normally-black` (IPS): see [`Glass`]. `RDDST` and `RDDIM` report
    ///   the controller's own `INVON` either way.
    /// * `bus`, `cs` — the named SPI bus and chip select. SPI interfaces only.
    /// * `dcx-bit` — on the two 8080 interfaces: which bit of the byte offset
    ///   within the `i8080` region's mapping is `D/CX`. Without it there is no
    ///   region, and a board drives the part through its 8080 pins.
    /// * `te` — drive the tearing-effect output (ST7789 only). Makes the device
    ///   lazily advanced, so the machine must give it a `clock`: the part's
    ///   internal oscillator, 10 MHz nominal. Unset, a `clock` implies it.
    /// * `clock-hz` — the rate of that clock domain when it is not the
    ///   oscillator's own [`OSC_HZ`]. Only with `te`.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property; [`Error::Config`] for an
    /// unknown variant, interface or glass, a zero dimension, glass that does not fit
    /// in frame memory at the given offset, an `id` above 24 bits, a chip
    /// select out of range, a `dcx-bit` above [`MAX_DCX_BIT`] or given to an
    /// SPI interface, `te = true` on an ST7735, or a `clock-hz` of zero
    /// or above `u32::MAX`.
    pub fn new(props: &Props) -> Result<St77xx> {
        let mut r = props.reader();
        let variant_name = r.or("variant", String::from("st7789"))?;
        let interface_name = r.or("interface", String::from("spi4"))?;
        let glass_name = r.or("glass", String::from(Glass::NormallyWhite.name()))?;
        let mount_name = r.or("mount", String::from("normal"))?;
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
                "`interface` is `{interface_name}`; §9.1 has {:?}",
                Interface::NAMES
            ))
        })?;
        let glass = Glass::from_name(&glass_name).ok_or_else(|| {
            bad(alloc::format!(
                "`glass` is `{glass_name}`; a panel is one of {:?}",
                Glass::NAMES
            ))
        })?;
        let mount = Mount::from_name(&mount_name).ok_or_else(|| {
            bad(alloc::format!(
                "`mount` is `{mount_name}`; a glass is fitted one of {:?}",
                Mount::NAMES
            ))
        })?;
        let (mem_width, mem_height) = variant.memory();
        let (glass_width, glass_height) = variant.glass();
        let width: u64 = r.or("width", u64::from(glass_width))?;
        let height: u64 = r.or("height", u64::from(glass_height))?;
        let col_offset: u64 = r.or("col-offset", 0)?;
        let row_offset: u64 = r.or("row-offset", 0)?;
        let id: u64 = r.or("id", id_word(variant))?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs: u64 = r.or("cs", 0)?;
        let dcx_bit = r.optional::<u64>("dcx-bit")?;
        let te_prop = r.optional::<bool>("te")?;
        let clock_hz = r.optional::<u64>("clock-hz")?;
        r.finish()?;
        let te_enabled = te_prop == Some(true);
        let clock_hz_given = clock_hz.is_some();
        let clock_hz = clock_hz.unwrap_or(OSC_HZ);
        if clock_hz == 0 || clock_hz > u64::from(u32::MAX) {
            return Err(bad(alloc::format!(
                "`clock-hz` is {clock_hz}; a clock domain runs at 1 Hz to {} Hz",
                u32::MAX
            )));
        }
        if te_enabled && variant != Variant::St7789 {
            return Err(bad(alloc::format!(
                "`te = true` is modelled for the ST7789 only: the {}'s frame-rate registers are \
                 not, and without them there is no frame rate to pulse at",
                variant.name()
            )));
        }

        let dcx_bit = match (interface.parallel(), dcx_bit) {
            (Some(_), Some(bit)) if bit <= u64::from(MAX_DCX_BIT) => Some(bit as u32),
            (Some(_), Some(bit)) => {
                return Err(bad(alloc::format!(
                    "`dcx-bit` is {bit}; an 8080 port decodes D/CX from offset bits 0-{MAX_DCX_BIT}"
                )));
            }
            // No `dcx-bit`: the board drives the pins rather than mapping a
            // port, and there is no region to publish.
            (Some(_), None) => None,
            (None, Some(_)) => {
                return Err(bad(String::from(
                    "`dcx-bit` is for the 8080 interfaces; on SPI, D/CX is the `dc` pin or the \
                     ninth bit",
                )));
            }
            (None, None) => None,
        };
        if interface.parallel().is_some() && bus_name.is_some() {
            return Err(bad(String::from(
                "`bus` names an SPI bus, and an 8080 interface is not on one: map the `i8080` \
                 region into the address space that stands for the parallel bus instead",
            )));
        }

        if width == 0 || height == 0 {
            return Err(bad(alloc::format!(
                "a panel is {width}x{height}; both dimensions must be at least 1"
            )));
        }
        if width + col_offset > u64::from(mem_width) || height + row_offset > u64::from(mem_height)
        {
            return Err(bad(alloc::format!(
                "a {} holds {mem_width}x{mem_height} pixels of frame memory (§8.7) and this glass \
                 is {width}x{height} at ({col_offset}, {row_offset}), which does not fit",
                variant.name()
            )));
        }
        if id > 0x00ff_ffff {
            return Err(bad(alloc::format!(
                "`id` is {id:#x}; `RDDID` answers with three bytes (§8.2.3)"
            )));
        }
        if cs >= MAX_CHIP_SELECTS as u64 {
            return Err(bad(alloc::format!(
                "`cs` is {cs}; an SPI bus routes {MAX_CHIP_SELECTS} chip selects"
            )));
        }

        let pixels = (mem_width as usize) * (mem_height as usize) * 3;
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    ram: alloc::vec![0u8; pixels],
                    generation: 0,
                    regs: reset_registers(mem_width, mem_height),
                    cmd: NOP,
                    param: 0,
                    write: (0, 0),
                    read: (0, 0),
                    pixel: [0; 3],
                    pixel_len: 0,
                    out: Vec::new(),
                    dc: Level::Low,
                    // An unwired `RESX` sits high: a board ties it to its
                    // power-on circuit, and a machine file that did not name
                    // the pin must not hold the part in reset.
                    res: Level::High,
                    te: None,
                    scan: Scan::default(),
                    ticks: 0,
                },
            ),
            variant,
            interface,
            glass,
            mount,
            turned: Mutex::with_rank(LockRank::LEAF, (u64::MAX, Vec::new())),
            mem_width,
            mem_height,
            width: width as u32,
            height: height as u32,
            col_offset: col_offset as u32,
            row_offset: row_offset as u32,
            id: [(id >> 16) as u8, (id >> 8) as u8, id as u8],
            te_prop,
            te_enabled: AtomicBool::new(te_enabled),
            clock_hz,
            clock_hz_given,
            timing_cmd: AtomicBool::new(false),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            te_pin: Mutex::with_rank(LockRank::WIRE, None),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
        });

        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));
        // Opening a bus is allocation into this build's own host-object table;
        // the SPI bus wants its slaves at construction for the reason
        // `st7272a` gives.
        if let Some(name) = bus_name {
            let bus = spi_buses::attach(props, &name)?;
            bus.attach(
                ChipSelect(cs as u8),
                Arc::clone(&shared) as Arc<dyn SpiSlave>,
            )?;
        }

        let i8080 = interface.parallel().zip(dcx_bit).map(|(width, bit)| {
            let port = Port::new(Arc::clone(&shared) as Arc<dyn I8080Slave>, width, bit);
            Arc::new(Region::io(
                "st77xx-i8080",
                port.len(),
                Arc::new(port) as Arc<dyn MemOps>,
            ))
        });

        let gpio = Arc::new(I8080Pins::new(
            Arc::clone(&shared) as Arc<dyn I8080Slave>,
            interface.parallel().unwrap_or(BusWidth::D8),
        ));

        Ok(St77xx {
            shared,
            pins,
            control: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            i8080,
            gpio,
        })
    }

    /// Which part this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.variant
    }

    /// The visible glass, in pixels.
    #[must_use]
    pub fn size(&self) -> (u32, u32) {
        (self.shared.width, self.shared.height)
    }

    /// Frame memory, in pixels.
    #[must_use]
    pub fn memory_size(&self) -> (u32, u32) {
        (self.shared.mem_width, self.shared.mem_height)
    }

    /// The command set's registers, as they stand.
    #[must_use]
    pub fn registers(&self) -> Registers {
        self.shared.state.lock().regs
    }

    /// The command the last `D/CX`-low byte named, and how many parameters have
    /// arrived since.
    ///
    /// A diagnostic, not a register: the part has no count to reach (see the
    /// module docs), and this is here so a test can say that fourteen
    /// parameters were accepted rather than silently swallowed as commands.
    #[must_use]
    pub fn in_progress(&self) -> (u8, u16) {
        let state = self.shared.state.lock();
        (state.cmd, state.param)
    }

    /// One pixel of frame memory, as three **six-bit** channels.
    ///
    /// Frame-memory coordinates, not glass ones, and not window ones: this is
    /// what `MADCTL` maps into.
    #[must_use]
    pub fn memory_pixel(&self, x: u32, y: u32) -> Option<[u8; 3]> {
        if x >= self.shared.mem_width || y >= self.shared.mem_height {
            return None;
        }
        let state = self.shared.state.lock();
        let at = ((y as usize) * self.shared.mem_width as usize + x as usize) * 3;
        Some([state.ram[at], state.ram[at + 1], state.ram[at + 2]])
    }

    /// This part as an 8080 slave, for a test or an embedder that drives the
    /// strobes itself rather than through the `i8080` region.
    #[must_use]
    pub fn i8080_slave(&self) -> Arc<dyn I8080Slave> {
        Arc::clone(&self.shared) as Arc<dyn I8080Slave>
    }

    /// The `i8080` region, on the two parallel interfaces given a `dcx-bit`.
    #[must_use]
    pub fn i8080_region(&self) -> Option<RegionRef> {
        self.i8080.clone()
    }

    /// The 8080 pins, for a test or an embedder that drives them directly.
    /// A board reaches them only on a parallel interface.
    #[must_use]
    pub fn i8080_pins(&self) -> &Arc<I8080Pins> {
        &self.gpio
    }

    /// This part as an SPI slave, for a test or an embedder that owns its bus.
    #[must_use]
    pub fn spi_slave(&self) -> Arc<dyn SpiSlave> {
        Arc::clone(&self.shared) as Arc<dyn SpiSlave>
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

    /// Drive the `D/CX` pin without a wire, for a 4-line test.
    pub fn set_dc(&self, level: Level) {
        self.shared.state.lock().dc = level;
    }

    /// Feed one byte in, as the transport would. `param` is what `D/CX` said.
    pub fn feed(&self, param: bool, byte: u8) {
        self.shared.feed(param, byte);
    }

    /// The next byte the part would drive on `SDO`, consuming it.
    #[must_use]
    pub fn read_byte(&self) -> u8 {
        self.shared.next_out()
    }

    /// The level the `TE` output is at.
    #[must_use]
    pub fn te_level(&self) -> bool {
        self.shared.state.lock().scan.level
    }

    /// [`te_level`](Self::te_level) as a [`Level`]: the spelling of the
    /// release that first drove the pin, kept for the code written against it.
    #[must_use]
    pub fn te(&self) -> Level {
        Level::from_bool(self.te_level())
    }
}

/// The variant's `RDDID` bytes as one number, for the property default.
const fn id_word(variant: Variant) -> u64 {
    let id = variant.id();
    ((id[0] as u64) << 16) | ((id[1] as u64) << 8) | (id[2] as u64)
}

/// The register file §8.1's power-on sequence leaves behind, with the windows
/// covering the whole of frame memory (§8.2.21: `XE` resets to the last column).
fn reset_registers(mem_width: u32, mem_height: u32) -> Registers {
    let mut regs = Registers::new();
    regs.column = (0, (mem_width - 1) as u16);
    regs.row = (0, (mem_height - 1) as u16);
    regs.partial_area = (0, (mem_height - 1) as u16);
    regs.scroll = (0, mem_height as u16, 0);
    regs
}

// ---------------------------------------------------------------------------
// The command interpreter
// ---------------------------------------------------------------------------

impl Shared {
    /// One byte from the transport. `param` is `D/CX`.
    fn feed(&self, param: bool, byte: u8) {
        self.sync_scan(param);
        let mut state = self.state.lock();
        if param {
            self.parameter(&mut state, byte);
        } else {
            self.command(&mut state, byte);
        }
        self.after_command(state);
    }

    /// The next byte to drive on `SDO`, consuming it.
    ///
    /// The queue is **refilled after the pop, never on demand from
    /// [`SpiSlave::peek`]**, and that is load-bearing rather than tidy. The two
    /// SPI link models ask different questions: [`SpiBus::transfer`] takes what
    /// [`SpiSlave::transfer`] returns, while [`SlavePins`] preloads its shift
    /// register from `peek` after every word, because a CPHA-0 controller
    /// samples the first bit on the *leading* edge. `peek` must have no side
    /// effect (`SpiSlave`'s own rule), so the only way both can see the same
    /// byte is for the queue never to be empty while a read is in flight.
    fn next_out(&self) -> u8 {
        let mut state = self.state.lock();
        let byte = if state.out.is_empty() {
            // Nothing to say: an undriven, pulled-up line.
            0xff
        } else {
            state.out.remove(0)
        };
        if state.out.is_empty() {
            self.refill(&mut state);
        }
        byte
    }

    /// A byte arriving with `D/CX` low: a new command (§9.1).
    ///
    /// **It replaces whatever was in progress.** There is no count to finish,
    /// and a parameter register the previous command had already latched keeps
    /// its new value — which is what the silicon does.
    fn command(&self, state: &mut State, cmd: u8) {
        state.cmd = cmd;
        self.timing_cmd.store(
            matches!(cmd, TEON | STE | PORCTRL | FRCTRL2),
            Ordering::Relaxed,
        );
        state.param = 0;
        state.pixel_len = 0;
        state.out.clear();
        let mut visible = true;
        match cmd {
            NOP => visible = false,
            SWRESET => self.software_reset(state, false),
            RDDID => {
                // §9.1: a dummy clock first, then the three bytes.
                state.out.push(0x00);
                state.out.extend_from_slice(&self.id);
                visible = false;
            }
            RDDCOLMOD => {
                // ST7789VW §9.1.7: a dummy, then `0 D6 D5 D4 0 D2 D1 D0` — both
                // fields, `D7` and `D3` as zero. The ST7735 keeps only `D2`–`D0`
                // ([`Shared::parameter`]), so the same mask serves it.
                state.out.push(0x00);
                state.out.push(state.regs.colmod & 0x77);
                visible = false;
            }
            RDDIM => {
                // ST7789VW §9.1.8: a dummy, then `D5` the inversion state and
                // `D2`-`D0` the gamma curve `GAMSET` chose (`01h`, `02h`,
                // `04h`, `08h` are curves 0-3). The controller's own `INVON`,
                // whatever the glass does with it. The scrolling and
                // all-pixels bits name modes this model does not have, and
                // read as zero.
                state.out.push(0x00);
                let mut mode = match state.regs.gamma_curve {
                    0x02 => 1,
                    0x04 => 2,
                    0x08 => 3,
                    _ => 0,
                };
                if state.regs.inverted {
                    mode |= 1 << 5;
                }
                state.out.push(mode);
                visible = false;
            }
            RDDST => {
                state.out.push(0x00);
                let st = self.status(state);
                state.out.extend_from_slice(&st);
                visible = false;
            }
            GSCAN => {
                // §8.2.37: the scanline the part is currently driving. There is
                // no refresh here, so it is always zero, and that is a fact
                // this model states rather than a number it invents.
                state.out.push(0x00);
                state.out.push(0x00);
                state.out.push(0x00);
                visible = false;
            }
            SLPIN => {
                // The oscillator stops and `TE` is held low (§9.1.27's note).
                state.regs.sleeping = true;
                state.scan.level = false;
            }
            SLPOUT => {
                if state.regs.sleeping {
                    // The scan starts, with a frame, on this tick.
                    state.scan.frame_start = state.scan.tick;
                    Shared::latch(state);
                    let level = self.te_on() && state.scan.level_at(state.scan.tick);
                    state.scan.level = level;
                }
                state.regs.sleeping = false;
            }
            PTLON => state.regs.partial = true,
            NORON => state.regs.partial = false,
            INVOFF => state.regs.inverted = false,
            INVON => state.regs.inverted = true,
            DISPOFF => state.regs.display_on = false,
            DISPON => state.regs.display_on = true,
            IDMOFF => state.regs.idle = false,
            IDMON => state.regs.idle = true,
            TEOFF => {
                state.regs.tearing = None;
                // Off at once, not at the frame's end: §9.1.26 gives it no
                // latency, and a pin a driver has turned off must not pulse.
                state.te = None;
                state.scan.te = None;
                state.scan.level = false;
                visible = false;
            }
            RAMWR => {
                // §8.2.23: the pointer goes back to the top left of the window.
                state.write = (state.regs.column.0, state.regs.row.0);
                visible = false;
            }
            WRMEMC => visible = false, // §8.2.34: continue where it left off
            RAMRD => {
                state.read = (state.regs.column.0, state.regs.row.0);
                state.out.push(0x00); // the dummy clock of §9.1
                visible = false;
            }
            RDMEMC => {
                state.out.push(0x00);
                visible = false;
            }
            // Everything else takes parameters and does its work there.
            _ => visible = false,
        }
        if visible {
            state.generation = state.generation.wrapping_add(1);
        }
    }

    /// A byte arriving with `D/CX` high: a parameter of `state.cmd`.
    fn parameter(&self, state: &mut State, byte: u8) {
        let index = state.param;
        state.param = state.param.saturating_add(1);
        match state.cmd {
            RAMWR | WRMEMC => self.write_pixel_byte(state, byte),
            // §8.2.21/§8.2.22: XS[15:8] XS[7:0] XE[15:8] XE[7:0], latched one
            // byte at a time into a sixteen-bit register.
            //
            // **Nothing is clamped and nothing is reordered.** §8.2.21 makes
            // `XS ≤ XE ≤ 00EFh` the host's obligation, not the part's, and the
            // register is sixteen bits wide whatever `MADCTL` says the axis
            // means. A window outside frame memory is the guest's bug, and it
            // shows up as pixels that land nowhere — which is what
            // [`Shared::memory_index`] does with them — rather than as a clamp
            // this model invented and a picture that quietly looks fine.
            CASET | RASET => {
                let window = if state.cmd == CASET {
                    &mut state.regs.column
                } else {
                    &mut state.regs.row
                };
                match index {
                    0 => window.0 = (window.0 & 0x00ff) | (u16::from(byte) << 8),
                    1 => window.0 = (window.0 & 0xff00) | u16::from(byte),
                    2 => window.1 = (window.1 & 0x00ff) | (u16::from(byte) << 8),
                    3 => window.1 = (window.1 & 0xff00) | u16::from(byte),
                    _ => {}
                }
            }
            MADCTL if index == 0 => {
                state.regs.madctl = byte;
                state.generation = state.generation.wrapping_add(1);
            }
            // ST7735S §10.1.29: only `IFPF[2:0]` exists there; the ST7789
            // keeps the RGB-interface field too (ST7789VW §9.1.32).
            COLMOD if index == 0 => {
                state.regs.colmod = match self.variant {
                    Variant::St7735 => byte & COLMOD_MCU,
                    _ => byte,
                };
            }
            // §8.2.25: PSL[15:0], PEL[15:0].
            PTLAR => {
                let area = &mut state.regs.partial_area;
                match index {
                    0 => area.0 = (area.0 & 0x00ff) | (u16::from(byte) << 8),
                    1 => area.0 = (area.0 & 0xff00) | u16::from(byte),
                    2 => area.1 = (area.1 & 0x00ff) | (u16::from(byte) << 8),
                    3 => area.1 = (area.1 & 0xff00) | u16::from(byte),
                    _ => {}
                }
                state.generation = state.generation.wrapping_add(1);
            }
            // §8.2.26: TFA[15:0], VSA[15:0], BFA[15:0].
            VSCRDEF => {
                let s = &mut state.regs.scroll;
                match index {
                    0 => s.0 = (s.0 & 0x00ff) | (u16::from(byte) << 8),
                    1 => s.0 = (s.0 & 0xff00) | u16::from(byte),
                    2 => s.1 = (s.1 & 0x00ff) | (u16::from(byte) << 8),
                    3 => s.1 = (s.1 & 0xff00) | u16::from(byte),
                    4 => s.2 = (s.2 & 0x00ff) | (u16::from(byte) << 8),
                    5 => s.2 = (s.2 & 0xff00) | u16::from(byte),
                    _ => {}
                }
                state.generation = state.generation.wrapping_add(1);
            }
            // §8.2.30: VSP[15:0].
            VSCSAD => {
                let s = &mut state.regs.scroll_start;
                match index {
                    0 => *s = (*s & 0x00ff) | (u16::from(byte) << 8),
                    1 => *s = (*s & 0xff00) | u16::from(byte),
                    _ => {}
                }
                state.generation = state.generation.wrapping_add(1);
            }
            // §9.1.27: "This command has no effect when tearing effect output
            // is already on."
            TEON if index == 0 && state.regs.tearing.is_none() => {
                state.regs.tearing = Some(byte);
                state.te = Some(0);
            }
            STE => {
                let n = &mut state.regs.tear_scanline;
                match index {
                    0 => *n = (*n & 0x00ff) | (u16::from(byte) << 8),
                    1 => {
                        *n = (*n & 0xff00) | u16::from(byte);
                        // §9.1.35: it turns the output on, V-blanking only.
                        state.regs.tearing = Some(0);
                        state.te = Some(state.regs.tear_scanline);
                    }
                    _ => {}
                }
            }
            // §9.2.3: BPA[6:0] then FPA[6:0]; PSEN and the idle and partial
            // porches after them are not modelled.
            PORCTRL if self.variant == Variant::St7789 && index < 2 => {
                let value = byte & 0x7f;
                if index == 0 {
                    state.regs.porch.0 = value;
                } else {
                    state.regs.porch.1 = value;
                }
            }
            FRCTRL2 if self.variant == Variant::St7789 && index == 0 => {
                state.regs.frame_rate = byte;
            }
            // §9.2.1: two bytes, both kept whole; the module docs say which
            // fields act.
            RAMCTRL if self.variant == Variant::St7789 && index < 2 => {
                if index == 0 {
                    state.regs.ram_control.0 = byte;
                } else {
                    state.regs.ram_control.1 = byte;
                }
            }
            GAMSET if index == 0 => state.regs.gamma_curve = byte,
            WRDISBV if index == 0 => state.regs.brightness = byte,
            WRCTRLD if index == 0 => state.regs.ctrl_display = byte,
            // §8.2.42/§8.2.44 and the whole B0h-E0h panel-tuning block: accepted
            // and discarded. There is no count to get wrong — see the module
            // docs — so a fourteen-parameter gamma table costs one line.
            _ => {}
        }
    }

    /// `01h`: everything back to its power-on value except frame memory.
    ///
    /// §8.2.2 says a software reset does not change frame memory, and the
    /// datasheet's own initialisation flow clears the screen afterwards
    /// precisely because of that.
    ///
    /// `hardware` is `RESX` or a machine reset rather than `SWRESET`. The one
    /// register that tells them apart is `COLMOD`: ST7789VW §9.1.7/§9.1.32 and
    /// ST7735S §10.1.7 give it "no change" across a software reset and `06h`
    /// after a hardware one.
    fn software_reset(&self, state: &mut State, hardware: bool) {
        let colmod = state.regs.colmod;
        state.regs = reset_registers(self.mem_width, self.mem_height);
        if !hardware {
            state.regs.colmod = colmod;
        }
        // Back in sleep, with the output off: the scan stops where it is.
        state.te = None;
        state.scan.te = None;
        state.scan.level = false;
        state.write = (0, 0);
        state.read = (0, 0);
        state.pixel_len = 0;
        state.out.clear();
        state.generation = state.generation.wrapping_add(1);
    }

    /// The four bytes `09h` answers with (§8.2.4), as far as this model has
    /// facts for.
    fn status(&self, state: &State) -> [u8; 4] {
        let regs = &state.regs;
        let mut b1 = 0u8;
        // D[31:25] are the MADCTL bits, in the same order.
        b1 |= regs.madctl & (MADCTL_MY | MADCTL_MX | MADCTL_MV | MADCTL_ML | MADCTL_RGB);
        let mut b2 = 0u8;
        if regs.idle {
            b2 |= 1 << 6;
        }
        if regs.partial {
            b2 |= 1 << 5;
        }
        if !regs.sleeping {
            b2 |= 1 << 4;
        }
        let mut b3 = 0u8;
        if regs.inverted {
            b3 |= 1 << 5;
        }
        if regs.display_on {
            b3 |= 1 << 2;
        }
        // ST7789VW §9.1.4: TEON is bit 1 of the fourth parameter, TEM bit 5
        // of the fifth.
        let mut b4 = 0u8;
        if let Some(mode) = regs.tearing {
            b3 |= 1 << 1;
            if mode & 1 != 0 {
                b4 |= 1 << 5;
            }
        }
        [b1, b2, b3, b4]
    }

    /// Refill [`State::out`] from the read window, if a read command is running.
    fn refill(&self, state: &mut State) {
        if state.cmd != RAMRD && state.cmd != RDMEMC {
            return;
        }
        let Some(bytes) = self.read_pixel(state) else {
            return;
        };
        state.out.extend_from_slice(&bytes);
        state.read = self.advance(&state.regs, state.read);
    }

    /// The three bytes the pixel under the read pointer reads as, without
    /// moving the pointer.
    fn read_pixel(&self, state: &State) -> Option<[u8; 3]> {
        let (cx, cy) = state.read;
        let at = self.memory_index(state.regs.madctl, cx, cy)?;
        // §8.2.24: "the read data is 18 bits", whatever `COLMOD` says about
        // writes. Six-bit channels are returned left-aligned in a byte, which
        // is how the parallel pins present them.
        Some([
            state.ram[at] << 2,
            state.ram[at + 1] << 2,
            state.ram[at + 2] << 2,
        ])
    }

    /// The first `N` bytes a run of reads would drive, with no side effect:
    /// the queue as it stands, then what a refill would put behind it.
    /// Undriven lines read as ones, as [`Shared::next_out`] has it.
    fn peek_out<const N: usize>(&self, state: &State) -> [u8; N] {
        let mut out = [0xffu8; N];
        let mut have = 0;
        for (slot, byte) in out.iter_mut().zip(&state.out) {
            *slot = *byte;
            have += 1;
        }
        if have < N
            && (state.cmd == RAMRD || state.cmd == RDMEMC)
            && let Some(pixel) = self.read_pixel(state)
        {
            for (slot, byte) in out[have..].iter_mut().zip(pixel) {
                *slot = byte;
            }
        }
        out
    }

    /// One byte of a pixel stream.
    fn write_pixel_byte(&self, state: &mut State, byte: u8) {
        let want = match state.regs.colmod & COLMOD_MCU {
            MCU_16BIT => 2,
            // 12-bit (two pixels in three), 18-bit, 16M truncated, and the
            // undefined codes (the module docs): three bytes.
            _ => 3,
        };
        state.pixel[state.pixel_len as usize] = byte;
        state.pixel_len += 1;
        if state.pixel_len < want {
            return;
        }
        let bytes = state.pixel;
        state.pixel_len = 0;
        match state.regs.colmod & COLMOD_MCU {
            MCU_16BIT => {
                // §6: RRRRRGGG GGGBBBBB, MSB first — or LSB first on the
                // eight-bit parallel bus when `RAMCTRL.ENDIAN` says so.
                let [first, second] = [bytes[0], bytes[1]];
                let (hi, lo) = if self.little_endian(&state.regs) {
                    (second, first)
                } else {
                    (first, second)
                };
                let v = (u16::from(hi) << 8) | u16::from(lo);
                let pixel = expand565(&state.regs, v);
                self.store(state, pixel);
            }
            MCU_12BIT => {
                // §6: three bytes carry *two* pixels — RRRRGGGG BBBBRRRR
                // GGGGBBBB. 4→6 replicates the top two bits.
                let widen = |v: u8| -> u8 { (v << 2) | (v >> 2) };
                let first = [
                    widen(bytes[0] >> 4),
                    widen(bytes[0] & 0x0f),
                    widen(bytes[1] >> 4),
                ];
                let second = [
                    widen(bytes[1] & 0x0f),
                    widen(bytes[2] >> 4),
                    widen(bytes[2] & 0x0f),
                ];
                self.store(state, first);
                self.store(state, second);
            }
            _ => {
                // §6: three bytes, the low two bits of each ignored.
                self.store(state, [bytes[0] >> 2, bytes[1] >> 2, bytes[2] >> 2]);
            }
        }
    }

    /// One pixel-data strobe on the sixteen-bit parallel bus (the module docs'
    /// table).
    fn write_pixel_word(&self, state: &mut State, data: u16) {
        match state.regs.colmod & COLMOD_MCU {
            MCU_16BIT => {
                // A whole 5-6-5 pixel; a byte half-gathered by an earlier
                // byte strobe is abandoned, as the next pixel boundary would.
                // `ENDIAN` does not reach this bus (§9.2.1's note).
                state.pixel_len = 0;
                let pixel = expand565(&state.regs, data);
                self.store(state, pixel);
            }
            MCU_12BIT => {
                state.pixel_len = 0;
                let widen = |v: u16| -> u8 {
                    let v = (v & 0xf) as u8;
                    (v << 2) | (v >> 2)
                };
                self.store(state, [widen(data >> 8), widen(data >> 4), widen(data)]);
            }
            // 18-bit, per `RAMCTRL.MDT` (§8.8.11–§8.8.14).
            _ => match state.regs.ram_control.1 & RAMCTRL_MDT {
                // Three strobes carry two pixels, each strobe two bytes of the
                // same R, G, B stream the eight-bit bus carries one at a time.
                0 => {
                    self.write_pixel_byte(state, (data >> 8) as u8);
                    self.write_pixel_byte(state, data as u8);
                }
                mdt => {
                    // Two strobes a pixel: hold the first in the gather buffer
                    // (as two bytes, so a snapshot keeps it), finish on the
                    // second.
                    if state.pixel_len < 2 {
                        state.pixel[0] = (data >> 8) as u8;
                        state.pixel[1] = data as u8;
                        state.pixel_len = 2;
                        return;
                    }
                    state.pixel_len = 0;
                    let first = (u16::from(state.pixel[0]) << 8) | u16::from(state.pixel[1]);
                    let six = |v: u16| (v & 0x3f) as u8;
                    let pixel = match mdt {
                        // §8.8.12: R on D[15:10], G on D[7:2]; then B on
                        // D[15:10].
                        1 => [six(first >> 10), six(first >> 2), six(data >> 10)],
                        // §8.8.13: R D[15:10], G D[9:4], B[5:2] D[3:0]; then
                        // B[1:0] on D[15:14].
                        2 => [
                            six(first >> 10),
                            six(first >> 4),
                            (((first & 0xf) << 2) | ((data >> 14) & 0x3)) as u8,
                        ],
                        // §8.8.14: R[5:4] on D[1:0]; then R[3:0] D[15:12],
                        // G D[11:6], B D[5:0].
                        _ => [
                            (((first & 0x3) << 4) | ((data >> 12) & 0xf)) as u8,
                            six(data >> 6),
                            six(data),
                        ],
                    };
                    self.store(state, pixel);
                }
            },
        }
    }

    /// `RAMCTRL.ENDIAN` in force: set, on the one interface §9.2.1's note
    /// lets it reach — the eight-bit parallel bus (the nine-bit one is not
    /// modelled).
    fn little_endian(&self, regs: &Registers) -> bool {
        self.variant == Variant::St7789
            && self.interface == Interface::I8080x8
            && regs.ram_control.1 & RAMCTRL_ENDIAN != 0
    }

    /// Put one pixel at the write pointer and advance it.
    fn store(&self, state: &mut State, pixel: [u8; 3]) {
        let (cx, cy) = state.write;
        if let Some(at) = self.memory_index(state.regs.madctl, cx, cy) {
            state.ram[at] = pixel[0];
            state.ram[at + 1] = pixel[1];
            state.ram[at + 2] = pixel[2];
            state.generation = state.generation.wrapping_add(1);
        }
        state.write = self.advance(&state.regs, (cx, cy));
    }

    /// The next window coordinate after `(cx, cy)` (§8.2.23).
    fn advance(&self, regs: &Registers, at: (u16, u16)) -> (u16, u16) {
        let (cx, cy) = at;
        if cx >= regs.column.1 {
            let cy = if cy >= regs.row.1 { regs.row.0 } else { cy + 1 };
            (regs.column.0, cy)
        } else {
            (cx + 1, cy)
        }
    }

    /// Where window coordinate `(cx, cy)` lands in frame memory, per `MADCTL`
    /// (§8.2.29), as a byte index.
    fn memory_index(&self, madctl: u8, cx: u16, cy: u16) -> Option<usize> {
        // `MV` exchanges the axes *before* the mirrors, which is what makes a
        // landscape driver's `CASET 0..319` address physical rows.
        let (a, b) = if madctl & MADCTL_MV != 0 {
            (u32::from(cy), u32::from(cx))
        } else {
            (u32::from(cx), u32::from(cy))
        };
        if a >= self.mem_width || b >= self.mem_height {
            return None;
        }
        let px = if madctl & MADCTL_MX != 0 {
            self.mem_width - 1 - a
        } else {
            a
        };
        let py = if madctl & MADCTL_MY != 0 {
            self.mem_height - 1 - b
        } else {
            b
        };
        Some(((py as usize) * self.mem_width as usize + px as usize) * 3)
    }
}

// ---------------------------------------------------------------------------
// The picture
// ---------------------------------------------------------------------------

/// Six bits to eight, replicating the high bits into the low ones so that
/// `0x3f` becomes `0xff` rather than `0xfc` — the convention
/// [`FbFormat::decode`](crate::dev::lcd::scanout::FbFormat::decode) uses, and
/// the one that keeps white white.
/// One 5-6-5 pixel into frame memory's eighteen bits, red and blue gaining
/// their sixth bit as `RAMCTRL.EPF` says (ST7789VW §9.2.1's 65K figure): `00`
/// a zero, `01` a one, `10` the channel's own top bit, `11` green's low bit.
/// On an ST7735, which has no `RAMCTRL`, the register stays at its reset `11`.
const fn expand565(regs: &Registers, v: u16) -> [u8; 3] {
    let r = ((v >> 11) & 0x1f) as u8;
    let g = ((v >> 5) & 0x3f) as u8;
    let b = (v & 0x1f) as u8;
    let (lr, lb) = match (regs.ram_control.1 >> RAMCTRL_EPF_SHIFT) & 0x3 {
        0 => (0, 0),
        1 => (1, 1),
        2 => (r >> 4, b >> 4),
        _ => (g & 1, g & 1),
    };
    [(r << 1) | lr, g, (b << 1) | lb]
}

const fn widen6(v: u8) -> u8 {
    (v << 2) | (v >> 4)
}

impl Panel for Shared {
    fn geometry(&self) -> (u32, u32) {
        if self.mount.turned() {
            (self.height, self.width)
        } else {
            (self.width, self.height)
        }
    }

    fn generation(&self) -> u64 {
        self.state.lock().generation
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        if self.mount == Mount::Normal {
            self.read_glass_row(y, dst);
            return;
        }
        let (vw, vh) = self.geometry();
        if y >= vh {
            return;
        }
        let generation = self.generation();
        let (w, h) = (self.width, self.height);
        let stale = {
            let turned = self.turned.lock();
            turned.0 != generation || turned.1.len() != (w * h) as usize
        };
        if stale {
            // Read with the cache's leaf lock released: a glass row takes the
            // device lock, which ranks above it.
            let mut frame = alloc::vec![[0u8; 3]; (w * h) as usize];
            for (gy, row) in frame.chunks_mut(w as usize).enumerate() {
                self.read_glass_row(gy as u32, row);
            }
            *self.turned.lock() = (generation, frame);
        }
        let turned = self.turned.lock();
        for (vx, out) in dst.iter_mut().take(vw as usize).enumerate() {
            let (gx, gy) = self.mount.glass_at(vx as u32, y, w, h);
            *out = turned.1[(gy * w + gx) as usize];
        }
    }
}

impl Shared {
    /// Row `y` of the glass in its own coordinates.
    fn read_glass_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        if y >= self.height {
            return;
        }
        let state = self.state.lock();
        let regs = &state.regs;
        let width = (self.width as usize).min(dst.len());
        let dark = [0u8, 0, 0];

        // §8.2.12 and §8.2.19: sleeping and display-off are both black,
        // whatever frame memory holds.
        if regs.sleeping || !regs.display_on {
            dst[..width].fill(dark);
            return;
        }

        let line = self.row_offset + y;
        // §8.2.14: partial mode drives only the partial area; the rest of the
        // glass is not driven at all.
        if regs.partial {
            let (lo, hi) = regs.partial_area;
            if line < u32::from(lo) || line > u32::from(hi) {
                dst[..width].fill(dark);
                return;
            }
        }
        let source = if regs.partial {
            line
        } else {
            self.scrolled(regs, line)
        };

        for (x, out) in dst[..width].iter_mut().enumerate() {
            let col = self.col_offset + x as u32;
            let at = ((source as usize) * self.mem_width as usize + col as usize) * 3;
            let mut pixel = [state.ram[at], state.ram[at + 1], state.ram[at + 2]];
            // §8.2.32: idle mode drives eight colours — one bit per channel.
            if regs.idle {
                for c in &mut pixel {
                    *c = if *c >= 0x20 { 0x3f } else { 0 };
                }
            }
            // §8.2.17: inversion is a complement of the driven value, and a
            // normally-black glass complements it once more (see [`Glass`]).
            if regs.inverted != (self.glass == Glass::NormallyBlack) {
                for c in &mut pixel {
                    *c = 0x3f - *c;
                }
            }
            // §8.2.29 bit 3: the panel's colour filter order. Applied here
            // rather than on the way in, so `RAMRD` returns what `RAMWR` wrote
            // — see the module docs.
            let (r, b) = if regs.madctl & MADCTL_RGB != 0 {
                (pixel[2], pixel[0])
            } else {
                (pixel[0], pixel[2])
            };
            *out = [widen6(r), widen6(pixel[1]), widen6(b)];
        }
    }
}

impl Shared {
    /// Which frame-memory row a display line shows, through `33h`/`37h`
    /// (§8.2.26, §8.2.30).
    fn scrolled(&self, regs: &Registers, line: u32) -> u32 {
        let (tfa, vsa, bfa) = (
            u32::from(regs.scroll.0),
            u32::from(regs.scroll.1),
            u32::from(regs.scroll.2),
        );
        // §8.2.26: "TFA + VSA + BFA must equal the number of lines". A
        // definition that does not is ignored rather than guessed at.
        if vsa == 0 || tfa + vsa + bfa != self.mem_height {
            return line;
        }
        if line < tfa || line >= tfa + vsa {
            return line;
        }
        let start = u32::from(regs.scroll_start);
        // §8.2.30: VSP is "the line in the frame memory written to the display
        // as the first line of the vertical scroll area", so the first scrolled
        // line shows row `VSP` and the rest follow, wrapping within the area.
        // A `VSP` outside the area — which §8.2.30 calls undefined — is folded
        // into it rather than left to index out of the scroll region.
        let rel = if start >= tfa {
            (start - tfa) % vsa
        } else {
            (vsa - (tfa - start) % vsa) % vsa
        };
        tfa + ((line - tfa + rel) % vsa)
    }
}

// ---------------------------------------------------------------------------
// The SPI face
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        // §9.1: MSB first, sampled on the rising edge of SCL with SCL idling
        // low — mode 0. The 3-line framing is the same with `D/CX` in front.
        // An 8080 part has no serial interface strapped; it answers as the
        // 4-line framing would if a board attached it to SPI anyway.
        let bits = match self.interface {
            Interface::Spi3 => 9,
            Interface::Spi4 | Interface::I8080x8 | Interface::I8080x16 => 8,
        };
        Format::new(Mode::Mode0, bits, BitOrder::MsbFirst)
    }

    fn select(&self, selected: bool) {
        if !selected {
            // §9.1: a read frame ends with CSX, and a part-consumed answer does
            // not carry into the next transaction. The command itself survives:
            // `WRMEMC` after a chip select exists precisely so a driver can
            // split one window across transactions.
            let mut state = self.state.lock();
            state.out.clear();
        }
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let (param, byte) = match self.interface {
            Interface::Spi3 => (mosi & 0x100 != 0, (mosi & 0xff) as u8),
            // Read into a local and released before `feed`, which takes the
            // same lock — it is not re-entrant.
            Interface::Spi4 | Interface::I8080x8 | Interface::I8080x16 => {
                let dc = self.state.lock().dc.is_high();
                (dc, (mosi & 0xff) as u8)
            }
        };
        // Full duplex: the answer is what was already in the shift register
        // when the transfer began, so it is taken *before* this byte lands.
        let out = self.next_out();
        self.feed(param, byte);
        u32::from(out)
    }

    fn peek(&self) -> u32 {
        let state = self.state.lock();
        u32::from(state.out.first().copied().unwrap_or(0xff))
    }
}

// ---------------------------------------------------------------------------
// The scan, and the tearing-effect output (module docs)
// ---------------------------------------------------------------------------

impl Shared {
    /// Take the timing registers and the commanded `TE` line into the frame
    /// that starts now.
    fn latch(state: &mut State) {
        let regs = &state.regs;
        let porch = u64::from(regs.porch.0 & 0x7f) + u64::from(regs.porch.1 & 0x7f);
        state.scan.line = LINE_BASE + LINE_STEP * u64::from(regs.frame_rate & 0x1f);
        state.scan.porch = porch;
        state.scan.lines = ST7789_LINES + porch;
        state.scan.te = state.te;
    }

    /// Whether `te` is on: `te = true`, or a clock with `te` unset.
    fn te_on(&self) -> bool {
        self.te_enabled.load(Ordering::Relaxed)
    }

    /// Whether the scan is running: `te = true` and out of sleep.
    fn scanning(&self, state: &State) -> bool {
        self.te_on() && !state.regs.sleeping
    }

    /// The oscillator count domain tick `tick` falls in:
    /// `⌊tick × 10 MHz / clock-hz⌋`. The identity at the default rate.
    fn osc_at(&self, tick: u64) -> u64 {
        if self.clock_hz == OSC_HZ {
            return tick;
        }
        let osc = u128::from(tick) * u128::from(OSC_HZ) / u128::from(self.clock_hz);
        u64::try_from(osc).unwrap_or(u64::MAX)
    }

    /// The domain tick oscillator count `osc` lands on:
    /// `⌈osc × clock-hz / 10 MHz⌉`, from tick 0 every time so no remainder is
    /// carried from frame to frame. The identity at the default rate.
    fn tick_at(&self, osc: u64) -> u64 {
        if self.clock_hz == OSC_HZ {
            return osc;
        }
        let tick = (u128::from(osc) * u128::from(self.clock_hz)).div_ceil(u128::from(OSC_HZ));
        u64::try_from(tick).unwrap_or(u64::MAX)
    }

    /// The tick the next thing `TE` can see happens on: an edge, or the frame
    /// boundary that latches a change. `None` while nothing can move it.
    fn next_scan_event(&self, state: &State) -> Option<u64> {
        if !self.scanning(state) || (state.scan.te.is_none() && state.te.is_none()) {
            return None;
        }
        let scan = &state.scan;
        let end = scan.frame_start + scan.frame_len();
        let mut next = end;
        if let Some((rise, fall)) = scan.window() {
            for edge in [scan.frame_start + rise, scan.frame_start + fall] {
                if edge > scan.tick && edge < next {
                    next = edge;
                }
            }
        }
        Some(next)
    }

    /// Republish the two numbers the scheduler reads without a lock, both in
    /// domain ticks.
    fn publish_scan(&self, state: &State) {
        self.tick.store(state.ticks, Ordering::Relaxed);
        let next = self.next_scan_event(state).map_or(NO_EVENT, |osc| {
            // Strictly ahead, and one short of the "never" marker.
            self.tick_at(osc)
                .max(state.ticks.saturating_add(1))
                .min(NO_EVENT - 1)
        });
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Move the scan towards `target`, stopping at the first event on the
    /// way. The scan never stands on a frame's end: reaching it starts the
    /// next frame.
    fn step(&self, state: &mut State, target: u64) {
        if !self.scanning(state) {
            state.scan.tick = target;
            state.scan.level = false;
            return;
        }
        let end = state.scan.frame_start + state.scan.frame_len();
        if state.scan.te.is_none() && state.te.is_none() {
            // Nothing to see: whole frames go by in one step, the first one
            // latching whatever timing has changed since.
            if target >= end {
                state.scan.frame_start = end;
                Shared::latch(state);
                let len = state.scan.frame_len();
                state.scan.frame_start += (target - end) / len * len;
            }
            state.scan.tick = target;
            state.scan.level = false;
            return;
        }
        let next = self
            .next_scan_event(state)
            .map_or(target, |t| t.min(target));
        state.scan.tick = next;
        if next == end {
            state.scan.frame_start = end;
            Shared::latch(state);
        }
        state.scan.level = state.scan.level_at(next);
    }

    /// Simulate until domain tick `target`, putting every edge on the pin as
    /// it passes — several inside one tick of a slow domain included.
    fn advance_to(&self, target: u64) {
        let osc_target = self.osc_at(target);
        loop {
            let (level, done) = {
                let mut state = self.state.lock();
                if target <= state.ticks && osc_target <= state.scan.tick {
                    return;
                }
                if osc_target > state.scan.tick {
                    self.step(&mut state, osc_target);
                }
                let done = state.scan.tick >= osc_target;
                let reached = if done {
                    target
                } else {
                    self.tick_at(state.scan.tick).min(target)
                };
                state.ticks = state.ticks.max(reached);
                self.publish_scan(&state);
                (state.scan.level, done)
            };
            self.drive_te(level);
            if done {
                return;
            }
        }
    }

    /// Put `level` on the `TE` pin, if one is connected. No lock held.
    fn drive_te(&self, level: bool) {
        let pin = self.te_pin.lock().clone();
        if let Some(pin) = pin {
            pin.set(Level::from_bool(level));
        }
    }

    /// Bring the scan up to the present before a byte that can change it:
    /// every command, and the parameters of the four that time it.
    fn sync_scan(&self, param: bool) {
        if !self.te_on() || (param && !self.timing_cmd.load(Ordering::Relaxed)) {
            return;
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            // A refusal means catch-up is already running further up the
            // stack; the byte lands where the scan stands.
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    /// What follows a byte with the state lock still held: republish, let
    /// go, and drive the pin a command may have dropped.
    fn after_command(&self, state: crate::core::sync::MutexGuard<'_, State>) {
        if !self.te_on() {
            return;
        }
        self.publish_scan(&state);
        let level = state.scan.level;
        drop(state);
        self.drive_te(level);
    }
}

// ---------------------------------------------------------------------------
// The 8080 face
// ---------------------------------------------------------------------------

impl Shared {
    /// Whether the command in progress reads pixels, which the sixteen-bit
    /// bus drives two bytes at a time.
    const fn reads_pixels(state: &State) -> bool {
        state.cmd == RAMRD || state.cmd == RDMEMC
    }
}

impl I8080Slave for Shared {
    fn write(&self, dcx: bool, data: u16) {
        self.sync_scan(dcx);
        let mut state = self.state.lock();
        if !dcx {
            // Commands are eight bits on `D[7:0]` whatever the bus width.
            self.command(&mut state, data as u8);
        } else if self.interface == Interface::I8080x16
            && (state.cmd == RAMWR || state.cmd == WRMEMC)
        {
            state.param = state.param.saturating_add(1);
            self.write_pixel_word(&mut state, data);
        } else {
            // A parameter, or any byte of the eight-bit bus: `D[7:0]`.
            self.parameter(&mut state, data as u8);
        }
        self.after_command(state);
    }

    fn read(&self, dcx: bool) -> u16 {
        if !dcx {
            // Undefined by the datasheet: nothing drives the bus.
            return 0xffff;
        }
        let two = {
            let mut state = self.state.lock();
            let two = self.interface == Interface::I8080x16
                && Self::reads_pixels(&state)
                && state.param > 0;
            // The parameter index counts read strobes too: it is what tells
            // the dummy read from the data after it.
            state.param = state.param.saturating_add(1);
            two
        };
        // `next_out` takes the lock itself, one byte at a time, and refills
        // behind the pop exactly as the serial bus does.
        let first = self.next_out();
        if two {
            u16::from_be_bytes([first, self.next_out()])
        } else {
            u16::from(first)
        }
    }

    fn peek(&self, dcx: bool) -> u16 {
        if !dcx {
            return 0xffff;
        }
        let state = self.state.lock();
        if self.interface == Interface::I8080x16 && Self::reads_pixels(&state) && state.param > 0 {
            u16::from_be_bytes(self.peek_out::<2>(&state))
        } else {
            u16::from(self.peek_out::<1>(&state)[0])
        }
    }
}

// ---------------------------------------------------------------------------
// The control pins
// ---------------------------------------------------------------------------

/// One of the panel's two control inputs.
struct ControlSink {
    shared: Arc<Shared>,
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
        if self.line == pin::RES_LINE {
            self.shared.sync_scan(false);
        }
        let mut state = self.shared.state.lock();
        match self.line {
            pin::DC_LINE => state.dc = level,
            pin::RES_LINE => {
                let was = state.res;
                state.res = level;
                // §8.1: `RESX` low runs the same initialisation a `SWRESET`
                // does. Modelled on the falling edge, which is when a board's
                // power-on circuit and a driver's GPIO pulse both do it.
                if was.is_high() && level.is_low() {
                    self.shared.software_reset(&mut state, true);
                }
                self.shared.after_command(state);
            }
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for St77xx {
    fn class(&self) -> &'static DeviceClass {
        &ST77XX_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.shared.state.lock();
            self.shared.software_reset(&mut state, true);
            state.cmd = NOP;
            state.param = 0;
            // Frame memory survives, for the reason §8.2.2 gives. The scan's
            // tick is kept: a reset does not rewind a clock domain.
            self.shared.publish_scan(&state);
        }
        self.shared.timing_cmd.store(false, Ordering::Relaxed);
        self.shared.drive_te(false);
        self.pins.reset();
        self.gpio.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock();
        // **The framebuffer is architectural state**: a device-owned picture
        // has no RAM device to be saved with, so it goes here or it is lost
        // (`crate::dev::lcd::panel`).
        w.write_bytes(&state.ram)?;
        w.write_u64(state.generation)?;
        let r = &state.regs;
        w.write_u16(r.column.0)?;
        w.write_u16(r.column.1)?;
        w.write_u16(r.row.0)?;
        w.write_u16(r.row.1)?;
        w.write_u8(r.madctl)?;
        w.write_u8(r.colmod)?;
        w.write_bool(r.inverted)?;
        w.write_bool(r.display_on)?;
        w.write_bool(r.sleeping)?;
        w.write_bool(r.partial)?;
        w.write_bool(r.idle)?;
        w.write_u16(r.partial_area.0)?;
        w.write_u16(r.partial_area.1)?;
        w.write_u16(r.scroll.0)?;
        w.write_u16(r.scroll.1)?;
        w.write_u16(r.scroll.2)?;
        w.write_u16(r.scroll_start)?;
        w.write_bool(r.tearing.is_some())?;
        w.write_u8(r.tearing.unwrap_or(0))?;
        w.write_u16(r.tear_scanline)?;
        w.write_u8(r.gamma_curve)?;
        w.write_u8(r.brightness)?;
        w.write_u8(r.ctrl_display)?;
        // The command in progress and the half-gathered pixel: a snapshot taken
        // between the two bytes of a 5-6-5 pixel has to resume, not restart.
        w.write_u8(state.cmd)?;
        w.write_u16(state.param)?;
        w.write_u16(state.write.0)?;
        w.write_u16(state.write.1)?;
        w.write_u16(state.read.0)?;
        w.write_u16(state.read.1)?;
        for byte in state.pixel {
            w.write_u8(byte)?;
        }
        w.write_u8(state.pixel_len)?;
        w.write_bytes(&state.out)?;
        drop(state);
        let (rx, tx, count, selected, sck, mosi, loaded) = self.pins.snapshot();
        w.write_u32(rx)?;
        w.write_u32(tx)?;
        w.write_u8(count)?;
        w.write_bool(selected)?;
        w.write_bool(sck)?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)?;
        // `dc` and `res` are not saved: they are levels *other* devices drive,
        // and each restores its own state and drives them again
        // (`ROADMAP.md` §4.5).

        // v3: the scan, appended so [`migrations`] can rewrite the tail alone.
        let state = self.shared.state.lock();
        write_scan_tail(
            w,
            (state.regs.porch, state.regs.frame_rate),
            state.te,
            &state.scan,
            state.ticks,
        )?;
        drop(state);
        // v4: the 8080 pins, so [`migrations`] appends them alone.
        self.gpio.save(w)?;
        // v5: RAMCTRL, last for the same reason.
        let (a, b) = self.shared.state.lock().regs.ram_control;
        w.write_u8(a)?;
        w.write_u8(b)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ram = r.read_bytes()?.to_vec();
        let generation = r.read_u64()?;
        let mut regs = Registers::new();
        regs.column = (r.read_u16()?, r.read_u16()?);
        regs.row = (r.read_u16()?, r.read_u16()?);
        regs.madctl = r.read_u8()?;
        regs.colmod = r.read_u8()?;
        regs.inverted = r.read_bool()?;
        regs.display_on = r.read_bool()?;
        regs.sleeping = r.read_bool()?;
        regs.partial = r.read_bool()?;
        regs.idle = r.read_bool()?;
        regs.partial_area = (r.read_u16()?, r.read_u16()?);
        regs.scroll = (r.read_u16()?, r.read_u16()?, r.read_u16()?);
        regs.scroll_start = r.read_u16()?;
        // Both fields are always written, so both are always read: a
        // conditional decode would desynchronise the rest of the chunk.
        let has_te = r.read_bool()?;
        let te = r.read_u8()?;
        regs.tearing = has_te.then_some(te);
        regs.tear_scanline = r.read_u16()?;
        regs.gamma_curve = r.read_u8()?;
        regs.brightness = r.read_u8()?;
        regs.ctrl_display = r.read_u8()?;
        let cmd = r.read_u8()?;
        let param = r.read_u16()?;
        let write = (r.read_u16()?, r.read_u16()?);
        let read = (r.read_u16()?, r.read_u16()?);
        let mut pixel = [0u8; 3];
        for slot in &mut pixel {
            *slot = r.read_u8()?;
        }
        let pixel_len = r.read_u8()?;
        let out = r.read_bytes()?.to_vec();
        let pins = (
            r.read_u32()?,
            r.read_u32()?,
            r.read_u8()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
        );
        regs.porch = (r.read_u8()?, r.read_u8()?);
        regs.frame_rate = r.read_u8()?;
        // As above: every field is always written, so every one is read.
        let has_te = r.read_bool()?;
        let te_line = r.read_u16()?;
        let te = has_te.then_some(te_line);
        let mut scan = Scan {
            tick: r.read_u64()?,
            frame_start: r.read_u64()?,
            line: r.read_u64()?,
            lines: r.read_u64()?,
            porch: r.read_u64()?,
            te: None,
            level: false,
        };
        let has_latched = r.read_bool()?;
        let latched = r.read_u16()?;
        scan.te = has_latched.then_some(latched);
        scan.level = r.read_bool()?;
        let ticks = r.read_u64()?;
        // v4's tail. Re-drives the data lines, so no lock may be held here.
        self.gpio.load(r)?;
        // v5's.
        regs.ram_control = (r.read_u8()?, r.read_u8()?);

        {
            let mut state = self.shared.state.lock();
            if ram.len() == state.ram.len() {
                state.ram = ram;
            }
            state.generation = generation;
            state.regs = regs;
            state.cmd = cmd;
            state.param = param;
            state.write = write;
            state.read = read;
            state.pixel = pixel;
            state.pixel_len = pixel_len.min(3);
            state.out = out;
            state.te = te;
            state.scan = scan;
            state.ticks = ticks;
            if state.scan.line == 0 {
                // A frame never latched: a fresh part, or a chunk carried up
                // from v1 or v2 by [`migrations`], which restarts the scan
                // here. An awake part begins a frame at the restored instant,
                // as `SLPOUT` would have; a sleeping one waits for `SLPOUT`.
                state.scan.tick = self.shared.osc_at(ticks);
                if !state.regs.sleeping {
                    state.scan.frame_start = state.scan.tick;
                    Shared::latch(&mut state);
                    let level = self.shared.te_on() && state.scan.level_at(state.scan.tick);
                    state.scan.level = level;
                }
            }
            self.shared.publish_scan(&state);
        }
        self.shared.timing_cmd.store(
            matches!(cmd, TEON | STE | PORCTRL | FRCTRL2),
            Ordering::Relaxed,
        );
        self.pins.restore(pins);
        // The pin is re-driven by the realize sweep's `announce`.
        Ok(())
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
            spi_pin::SCK_NAME => Some(SinkPin {
                sink: self.pins.sink(spi_pin::SCK),
                line: spi_pin::SCK,
            }),
            spi_pin::MOSI_NAME => Some(SinkPin {
                sink: self.pins.sink(spi_pin::MOSI),
                line: spi_pin::MOSI,
            }),
            spi_pin::CS_NAME => Some(SinkPin {
                sink: self.pins.sink(spi_pin::CS),
                line: spi_pin::CS,
            }),
            pin::RES => Some(control(pin::RES_LINE)),
            // `D/CX` is a pin only on the 4-line framing; on the 3-line one the
            // bit travels in the word and the pin is tied low (§9.1).
            pin::DC if self.shared.interface == Interface::Spi4 => Some(control(pin::DC_LINE)),
            // The 8080 pins, for a board that drives them from GPIO.
            _ if self.shared.interface.parallel().is_some() => self.gpio.port_sink(port),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == pin::TE {
            if !self.shared.te_on() {
                return Err(Error::Config {
                    at: String::from(port),
                    message: String::from(
                        "`te` is driven only with `te = true`, which also needs a `clock`: the \
                         part's internal oscillator, 10 MHz nominal (ST7789VW §9.2.18). A \
                         `clock` with `te` unset implies it",
                    ),
                });
            }
            *self.shared.te_pin.lock() = Some(source);
            let level = self.te_level();
            self.shared.drive_te(level);
            return Ok(());
        }
        if self.shared.interface.parallel().is_some()
            && self.gpio.connect_port(port, source.clone())
        {
            return Ok(());
        }
        if port != spi_pin::MISO_NAME {
            return Err(Error::Config {
                at: String::from(port),
                message: alloc::format!(
                    "an ST77xx drives `{}` — on the real part it is `SDA` shared with `{}` on a \
                     3-line bus, split here because a wire has fixed drivers — `{}`, and on an \
                     8080 interface its data lines `d0`…",
                    spi_pin::MISO_NAME,
                    spi_pin::MOSI_NAME,
                    pin::TE
                ),
            });
        }
        self.pins.connect_miso(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == spi_pin::MISO_NAME {
            self.pins.publish_miso();
        } else if port == pin::TE {
            let level = self.te_level();
            self.shared.drive_te(level);
        } else {
            self.gpio.announce_port(port);
        }
    }

    // -- lazily advanced, with `te = true` (`ROADMAP.md` §4.2) ----------------

    /// Only with `te = true` (or a clock and `te` unset): then `TE`'s edges
    /// are events in the clock domain the board gives the part, and without
    /// it there are none.
    fn is_lazy(&self) -> bool {
        self.shared.te_on()
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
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

    /// Yes. Between events `advance_to` moves the tick and the frame's
    /// position and nothing else; two catch-ups compose, because the tick
    /// and oscillator positions are both computed from tick 0 and whole idle
    /// frames are skipped on the timing latched at their start, which only a
    /// synced command can change; and the next event moves only on a
    /// command, a timing parameter or a `RESX` edge, each of which syncs
    /// through the handle first.
    fn quiet_between_events(&self) -> bool {
        true
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.shared.lazy.lock() = Some(handle);
    }
}

impl Instance for St77xx {
    /// Settle `te` against the clock the board gave, and refuse what cannot
    /// mean anything.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let refuse = |message: &str| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(message),
        };
        let shared = &self.shared;
        let clocked = ctx.domain().is_some();
        let te = shared.te_prop.unwrap_or(clocked);
        if te && shared.variant != Variant::St7789 {
            return Err(refuse(
                "this model times the tearing-effect pin from an ST7789's FRCTRL2 and PORCTRL; an \
                 ST7735 sets its frame rate through other registers, so it takes no clock (or \
                 says `te = false`)",
            ));
        }
        if te && !clocked {
            return Err(refuse(
                "`te = true` needs a `clock`: the part's internal oscillator, 10 MHz nominal \
                 (ST7789VW §9.2.18), which its tearing-effect output is timed by",
            ));
        }
        if shared.clock_hz_given && !te {
            return Err(refuse(
                "`clock-hz` is the rate of the clock domain that times `te`, and this part has \
                 no `te`: give it `clock = …` as well",
            ));
        }
        shared.te_enabled.store(te, Ordering::Relaxed);
        Ok(())
    }
}

/// The v3 tail [`Device::save`] appends and [`migrations`] writes: `PORCTRL`'s
/// `BPA`/`FPA` and `FRCTRL2`, the commanded `TE` line, the scan and the
/// domain tick.
fn write_scan_tail(
    w: &mut impl Sink,
    (porch, frame_rate): ((u8, u8), u8),
    te: Option<u16>,
    scan: &Scan,
    ticks: u64,
) -> Result<()> {
    w.write_u8(porch.0)?;
    w.write_u8(porch.1)?;
    w.write_u8(frame_rate)?;
    w.write_bool(te.is_some())?;
    w.write_u16(te.unwrap_or(0))?;
    w.write_u64(scan.tick)?;
    w.write_u64(scan.frame_start)?;
    w.write_u64(scan.line)?;
    w.write_u64(scan.lines)?;
    w.write_u64(scan.porch)?;
    w.write_bool(scan.te.is_some())?;
    w.write_u16(scan.te.unwrap_or(0))?;
    w.write_bool(scan.level)?;
    w.write_u64(ticks)
}

/// The `sitronix.st77xx` device class.
pub static ST77XX_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Sitronix ST7789/ST7735 TFT controller: its own frame memory, CASET/RASET windowed \
              writes, MADCTL, COLMOD, and on the ST7789 an opt-in TE output timed by \
              PORCTRL/FRCTRL2",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "st7789 (default, 240x320 of frame memory) or st7735 (132x162)",
        },
        PropertySpec {
            name: "interface",
            kind: ValueKind::Str,
            required: false,
            summary: "spi4 (default, a D/CX pin), spi3 (nine-bit words, §9.1), or the 8080 \
                      parallel bus: i8080-8 or i8080-16",
        },
        PropertySpec {
            name: "glass",
            kind: ValueKind::Str,
            required: false,
            summary: "normally-white (default, TN) or normally-black (IPS: INVON shows true \
                      colours, INVOFF the complement). RDDST/RDDIM report the controller's own \
                      INVON either way",
        },
        PropertySpec {
            name: "mount",
            kind: ValueKind::Str,
            required: false,
            summary: "how the glass is fitted, as the viewer sees it: normal (default), \
                      clockwise, upside-down or anticlockwise. Turns the host's view only",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "visible pixels across (the variant's glass by default)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "visible pixels down (the variant's glass by default)",
        },
        PropertySpec {
            name: "col-offset",
            kind: ValueKind::Uint,
            required: false,
            summary: "where the glass starts in frame memory: 2 on a 128x160 ST7735 module",
        },
        PropertySpec {
            name: "row-offset",
            kind: ValueKind::Uint,
            required: false,
            summary: "ditto, down: 1 on a 128x160 ST7735 module",
        },
        PropertySpec {
            name: "id",
            kind: ValueKind::Uint,
            required: false,
            summary: "the three bytes RDDID answers with (§8.2.3; default the variant's)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus to attach to",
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
            summary: "8080 interfaces: which bit of the byte offset within the `i8080` mapping is \
                      D/CX (17 for FMC_A16 on a 16-bit STM32 bank). Without it, no region: the \
                      board drives the csx/dcx/wrx/rdx/d pins from GPIO",
        },
        PropertySpec {
            name: "te",
            kind: ValueKind::Bool,
            required: false,
            summary: "drive the tearing-effect output `te` (ST7789 only): the device is then lazily \
                      advanced and needs a `clock`, its 10 MHz internal oscillator. Unset, a \
                      `clock` implies it",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the frequency of the clock domain that times the `te` pin (default 10 MHz, \
                      the internal oscillator). Only with `te`",
        },
    ],
    construct: |props| Ok(Box::new(St77xx::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static ST77XX_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(St77xx::new(props)?);
        let panel = device.panel();
        Ok(Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
};

/// Add [`ST77XX_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&ST77XX_CLASS)
}

/// Bind [`ST77XX_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(St77xx::new(props)?)))
}

/// What the validator should know about `sitronix.st77xx`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .prop(PropSchema::new("interface", ValueKind::Str).values(Interface::NAMES))
        .prop(PropSchema::new("glass", ValueKind::Str).values(Glass::NAMES))
        .prop(PropSchema::new("mount", ValueKind::Str).values(Mount::NAMES))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, 320))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, 320))
        .prop(PropSchema::new("col-offset", ValueKind::Uint).range(0, 319))
        .prop(PropSchema::new("row-offset", ValueKind::Uint).range(0, 319))
        .prop(PropSchema::new("id", ValueKind::Uint).range(0, 0x00ff_ffff))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .prop(PropSchema::new("dcx-bit", ValueKind::Uint).range(0, u64::from(MAX_DCX_BIT)))
        .prop(PropSchema::new("te", ValueKind::Bool))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .region(I8080_REGION)
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(spi_pin::MISO_NAME, PortDir::Out)
        .port(pin::DC, PortDir::In)
        .port(pin::RES, PortDir::In)
        .port(pin::TE, PortDir::Out)
        // The 8080 pins (`crate::bus::i8080::pins`). The data lines go both
        // ways: written by the host, driven by the part during a read.
        .port(i8080_pin::CSX_NAME, PortDir::In)
        .port(i8080_pin::DCX_NAME, PortDir::In)
        .port(i8080_pin::WRX_NAME, PortDir::In)
        .port(i8080_pin::RDX_NAME, PortDir::In)
        .port_bank(i8080_pin::DATA_PREFIX, PortDir::InOut, 16)
}

/// Add `sitronix.st77xx`'s snapshot upgrade steps to `migrations`.
///
/// * v1 → v2 is the released step: it appends the frame clock of v2 with the
///   reset values of `FRCTRL2` and `PORCTRL`, tick 0 and the clock stopped.
/// * v2 → v3 replaces that tail with v3's. `FRCTRL2`, `BPA`/`FPA` and the
///   domain tick carry over; the commanded `TE` line is `TEON`'s line 0 if
///   `TEON` was in effect, which is all v2 could command; and the scan is
///   left unlatched, so [`Device::load`] starts a frame at the restored tick
///   if the part is awake. v2 ran its frames active lines first, and its
///   position within one has no counterpart to carry.
/// * v3 → v4 appends the 8080 pin front end as one that has seen nothing:
///   `CSX` low, both strobes high, no read in progress. A v3 part had no
///   pins, so there is no edge in flight to lose.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 4, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        // RAMCTRL at its reset value, which is what a guest that never sent
        // `B0h` has; v4 discarded whatever one did send.
        out.write_u8(RAMCTRL_RESET.0)?;
        out.write_u8(RAMCTRL_RESET.1)
    })?;
    migrations.register(CLASS_NAME, 3, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        I8080Pins::save_fresh(out)
    })?;
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        // FRCTRL2 and PORCTRL's five bytes at their reset values.
        out.write_u8(0x0f)?;
        for byte in [0x0c, 0x0c, 0x00, 0x33, 0x33] {
            out.write_u8(byte)?;
        }
        out.write_u64(0)?;
        out.write_bool(false)?;
        out.write_u64(0)?;
        out.write_u64(0)?;
        out.write_u64(0)?;
        out.write_bool(false)?;
        out.write_bool(false)
    })?;
    migrations.register(CLASS_NAME, 2, |r, out| {
        let len = r.remaining();
        let body_len = len.checked_sub(V2_TAIL).ok_or_else(|| {
            Error::State(alloc::format!(
                "`{CLASS_NAME}` v2 chunk is {len} bytes, shorter than its own frame clock"
            ))
        })?;
        let body = r.take(body_len)?;
        // The v1 body, read as far as `TEON`'s flag.
        let mut b = ChunkReader::new(body);
        b.read_bytes()?;
        b.read_u64()?;
        for _ in 0..4 {
            b.read_u16()?;
        }
        b.read_u8()?;
        b.read_u8()?;
        for _ in 0..5 {
            b.read_bool()?;
        }
        for _ in 0..6 {
            b.read_u16()?;
        }
        let teon = b.read_bool()?;
        out.extend_from_slice(body);
        // The v2 tail.
        let frame_rate = r.read_u8()?;
        let mut porch = [0u8; 5];
        for byte in &mut porch {
            *byte = r.read_u8()?;
        }
        let ticks = r.read_u64()?;
        // The frame clock and the level, which v3 restarts rather than maps.
        r.read_bool()?;
        for _ in 0..3 {
            r.read_u64()?;
        }
        r.read_bool()?;
        r.read_bool()?;
        let te = teon.then_some(0);
        let scan = Scan {
            tick: 0,
            frame_start: 0,
            line: 0,
            lines: 0,
            porch: 0,
            te,
            level: false,
        };
        write_scan_tail(
            out,
            ((porch[0] & 0x7f, porch[1] & 0x7f), frame_rate),
            te,
            &scan,
            ticks,
        )
    })
}
