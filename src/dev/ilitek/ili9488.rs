//! The ILITEK ILI9488: a 320×480 TFT controller with its **own frame memory**,
//! on its 3-line serial interface.
//!
//! The controller of the common 3.5″ colour module. Like
//! [`crate::dev::sitronix::st77xx`] and [`crate::dev::solomon::ssd1306`], **the
//! picture is in the controller**: `CASET` and `PASET` set a window, `RAMWR`
//! streams pixels into it, and nothing in guest memory is the screen.
//! [`crate::dev::lcd::panel`] is the seam that follows from that, and the
//! reasoning is written down there rather than again here.
//!
//! # Sources
//!
//! ILITEK **ILI9488** data sheet v1.00 (document ILI9488_IDT_V100_20121128):
//! §4.2, the serial interface (§4.2.1 the write word, §4.2.2 the read, with
//! its Figure 9, §4.2.3 a break), §4.3, a pause, §4.7.1, the 3-line data
//! formats, and §5, the command list, cited as §. A command described without a
//! section number is described from that list and from the sequence a driver
//! for the part issues.
//!
//! No emulator was consulted (`ROADMAP.md` §1).
//!
//! ## Checked against the data sheet
//!
//! After the model was written, its behaviour was read back against v1.00.
//! These agree: the nine-bit word, `D/CX` first and MSB first, taken on `SCL`'s
//! rising edge (§4.2.1); a read shifted out on the falling edges with no
//! dummy for the eight-bit reads `0Ah`-`0Fh` (§4.2.2, Figure 9); `CSX` high
//! initialising the interface and dropping a part-received word (§4.2.1,
//! §4.2.3); a command, a frame-memory stream or a parameter list going on
//! across a `CSX` pause (§4.3); `SWRESET` blanking the display and keeping
//! frame memory (§5.2.2); `RDDPM`'s bits and its reset value `08h` (§5.2.6);
//! `SLPIN`/`SLPOUT` and `DISPOFF`/`DISPON` with their reset states (§5.2.12,
//! §5.2.13, §5.2.20, §5.2.21); `CASET`/`PASET`, their reset windows and their
//! out-of-range data ignored (§5.2.22, §5.2.23); `RAMWR`'s pointer order
//! (§5.2.24) and the counter table of `RAMWRC`/`RAMRDC` (§5.2.35, §5.2.36);
//! `MADCTL`'s `MY`/`MX`/`MV` as the MCU-to-memory direction, `BGR` as the
//! colour-filter selector and `ML`/`MH` as refresh order only (§5.2.30); the
//! 6-6-6 serial format (§4.7.1.2, Figure 103); and frame memory undefined at
//! power-on (§5.2.24).
//!
//! The reads `RDDST` (§5.2.5), `RDDIM` (§5.2.9) and `RDDSM` (§5.2.10), the
//! reserved bits of the `MADCTL` and pixel-format read-backs (§5.2.7, §5.2.8)
//! and the 3-bit format (§4.7.1.1) were added from that reading.
//!
//! ## Where this model and the data sheet differ
//!
//! Each of these is on a path a driver for the part takes and is known to
//! work against the real part, so the model keeps its behaviour and the
//! difference is written down here rather than resolved.
//!
//! * **`COLMOD`'s reset value.** The data sheet gives `06h` (§5.2.8, §5.2.34);
//!   the model resets it to `66h`. Both select 18 bits on this interface, so
//!   pixels decode the same; a pixel-format read before the driver's own
//!   `COLMOD` answers `66h`. (§5.2.8 also says `SWRESET` leaves the register
//!   alone, against §5.2.34's `06h`; the model resets it.)
//! * **The dummy ahead of `RAMRD`/`RAMRDC`.** Figure 104 (§4.7.1) draws nine
//!   dummy clocks between the command and the first pixel on the 3-line
//!   interface; the model shifts eight, a dummy byte, as the parallel tables
//!   of §5.2.25 and §5.2.36 have one dummy parameter.
//! * **16 bits a pixel.** §4.7.1 lists only `DBI` `001` (3 bits) and `110`
//!   (18 bits) for the 3-line interface; the model also takes `101` as 5-6-5
//!   in two bytes.
//! * **The booster bit.** `RDDPM`'s D7 (§5.2.6) and `RDDST`'s D31 (§5.2.5)
//!   report the booster, which `SLPOUT` starts (§5.2.13); the model reads both
//!   as zero.
//! * **A write past the window's end.** §5.2.24 says pixels beyond
//!   `(EC-SC+1)×(EP-SP+1)` are ignored; the model wraps to the window's top
//!   left, which is what the counter table of §5.2.35 and §5.2.36 says the
//!   page counter does.
//! * **Frame memory while asleep.** §5.2.35 and §5.2.36 restrict frame-memory
//!   access in Sleep In; §5.2.12 says the interface and memory still work.
//!   The model reads and writes frame memory while asleep.
//! * **A short `CASET`/`PASET`.** §4.2.3 keeps the parameters that arrived
//!   before a break; the model moves the window only on the fourth.
//! * **The ID reads.** §5.2.48-§5.2.50 give `54h`, `80h` and `66h` for `DAh`,
//!   `DBh` and `DCh` before the module maker programs its own into OTP, and
//!   `RDDID` (§5.2.3) returns those three behind a dummy clock. The model
//!   answers none of them; see below.
//!
//! Not modelled, and not a difference on any path the model takes:
//! `RDDSDR` (`0Fh`, §5.2.11), whose D7 and D6 are *inverted* by each
//! self-diagnosis at sleep-out and so need state this model does not keep, and
//! `RDID4` (`D3h`, §5.3.30, `00h 94h 88h`), whose 3-line read timing Figure 9
//! does not give. Both are dropped like the tuning commands.
//!
//! # Why this is not a variant of `sitronix.st77xx`
//!
//! Both parts number their commands the MIPI DCS way, and the window, the
//! pointer and `MADCTL` below read like the ST77xx's because they are the same
//! idea. There is no shared layer in this tree to build both on, though: the
//! ST77xx's interpreter is private to its file and follows the ST7789V data
//! sheet in everything a model can be wrong about — its `RDDID` and `RDDST`
//! answers, its 12-bit pixel, how it widens five bits to six, partial mode,
//! scrolling, idle mode. None of those is in this file's sources for *this*
//! part, and a variant flag would have claimed them for it. What the two do
//! share is the seam: [`Panel`], [`PanelClass`], the SPI bus and the pin names.
//!
//! # The serial word, and the pins
//!
//! DBI Type C option 1: three lines — `CSX`, `SCL`, `SDA` — and nine bits a
//! word, MSB first, the first of them `D/CX` (§4.2.1). `D/CX` low is a
//! command; high is a parameter of the last command, or pixel data. There is
//! no parameter count anywhere in that, so nothing can desynchronise: a
//! command that arrives part-way through another's parameters replaces it. A
//! bit is taken in on `SCL`'s rising edge, which SPI mode 3 — what
//! [`SpiSlave::format`] answers — and mode 0 both present.
//!
//! `SDA` is one bidirectional line on the part. A wire here has fixed drivers,
//! so it is split the way the other panels split it: `mosi` in, `miso` out,
//! tied together outside the chip by a 3-line controller.
//!
//! **Reads are why this part has its own pins** rather than the ready-made
//! [`SlavePins`](crate::bus::spi::SlavePins). After a read command the
//! controller turns `SDA` around and shifts its answer out on `SCL`'s *falling*
//! edges (§4.2.2), eight bits a byte with no `D/CX` in front — a frame of nine
//! bits in and eight out, which a shifter of one fixed word width cannot
//! describe. A driver reads it the plain way: it takes the clock line as a
//! general-purpose output, the data line as an input, and for each bit drives
//! `SCL` low, drives it high, and samples. So the model keeps one small bit
//! machine — a nine-bit shift register in, a bit queue out — and both
//! transports go through it:
//!
//! * the `sck`, `mosi` and `cs` pins clock it edge by edge, and `miso` carries
//!   what it drives;
//! * a word arriving through an SPI bus ([`SpiSlave::transfer`], the
//!   `transactional` link, where no wire moves) is clocked through the same
//!   machine as nine falling and nine rising edges, and the nine bits `SDA`
//!   showed are the word returned.
//!
//! A board may therefore send its words through an SPI controller and read
//! back by toggling the pins, and the part cannot tell.
//!
//! **While the part answers it does not listen**, and the answer ends when
//! `CSX` rises: the serial interface is initialised while `CSX` is high
//! (§4.2.1). It is the rule that makes a read safe to clock any number of
//! times — bits past the end of a fixed-length answer find `SDA` released,
//! which reads as its pull-up. What the silicon does with a command clocked
//! straight after an answer *without* raising `CSX` is not in the sources;
//! this sentence is where the model's choice — it is not taken — is recorded.
//! `CSX` high also drops a part-received word; the last command stays latched,
//! so a `RAMWRC` stream can be split across selections.
//!
//! # Commands
//!
//! | Code | Name | |
//! | --- | --- | --- |
//! | `01h` | `SWRESET` | modelled: registers to their reset values, frame memory kept (§5.2.2) |
//! | `09h` | `RDDST` | modelled: 32 bits after a dummy clock, from the registers (§5.2.5) |
//! | `0Ah` | read power mode | modelled: one byte — bit 4 sleep-out, bit 3 normal mode, bit 2 display on (§5.2.6) |
//! | `0Bh` | read `MADCTL` | modelled: the register, D1 and D0 as zero (§5.2.7) |
//! | `0Ch` | read pixel format | modelled: the register, D7 and D3 as zero (§5.2.8) |
//! | `0Dh` / `0Eh` | `RDDIM` / `RDDSM` | modelled: `00h`, every mode they report being unmodelled (§5.2.9, §5.2.10) |
//! | `10h` / `11h` | `SLPIN` / `SLPOUT` | modelled: a sleeping panel is dark (§5.2.12, §5.2.13) |
//! | `28h` / `29h` | `DISPOFF` / `DISPON` | modelled: a panel that is off is dark (§5.2.20, §5.2.21) |
//! | `2Ah` / `2Bh` | `CASET` / `PASET` | modelled: the inclusive window, latched on the fourth parameter (§5.2.22, §5.2.23) |
//! | `2Ch` / `3Ch` | `RAMWR` / `RAMWRC` | modelled: write from the window's top left / from where the pointer is (§5.2.24, §5.2.35) |
//! | `2Eh` / `3Eh` | `RAMRD` / `RAMRDC` | modelled: a dummy byte, then pixels (§5.2.25) |
//! | `36h` | `MADCTL` | modelled: `MY`, `MX`, `MV`, `BGR`; the other bits are storage (§5.2.30) |
//! | `3Ah` | `COLMOD` | modelled: 18 bits in three bytes, 16 in two, 3 bits two pixels a byte (§5.2.34, §4.7.1) |
//! | `04h`, `DAh`-`DCh` | ID reads | **not answered** — see below |
//! | `20h` / `21h` | `INVOFF` / `INVON` | modelled on the ILI9486 only (below) |
//! | everything else | | accepted, parameters stored, otherwise dropped |
//!
//! *Everything else* is gamma (`E0h`/`E1h`, fifteen parameters each), power and
//! VCOM control, frame rate, inversion, the display function and interface
//! mode settings, and the adjust controls up to `FFh`. They shape the analogue
//! picture, not frame memory; with no count to keep, dropping their parameters
//! is safe. Scrolling (`33h`/`37h`), partial mode, idle mode and, on the
//! ILI9488, inversion (`20h`/`21h`) would change the picture and are **not
//! modelled**: the model
//! was written without them, and they are dropped like the tuning commands.
//! The data sheet does describe them (§5.2.14-§5.2.19, §5.2.26, §5.2.27,
//! §5.2.31-§5.2.33); adding them would change the picture a driver that sends
//! them sees today, so it is a change of behaviour, not a gap to fill.
//!
//! The ID reads answer the LCD *module's* identification, which belongs to the
//! module maker, who programs it into OTP; the data sheet has only the values
//! from before that is done (§5.2.48-§5.2.50). They are treated as the reads
//! they are — the part stops listening until `CSX` rises — but no byte is
//! invented for them: `SDA` stays released.
//!
//! # Frame memory and the window
//!
//! 320 × 480 pixels of 18 bits, six a channel. `CASET` and `PASET` set an
//! inclusive window; `RAMWR` puts the pointer at its top left and advances it
//! column first, wrapping to the next page at the window's last column and to
//! the first page after the last. Nothing is clamped: a window that reaches
//! outside frame memory is the guest's bug, and its pixels land nowhere.
//!
//! `MADCTL` turns the *window*, not the picture (§5.2.30): `MV` exchanges the
//! two axes, then `MX` and `MY` reverse them, and each pixel is mapped into one
//! physical array as it is written. `BGR` (bit 3) is applied on the way out
//! instead, so `RAMRD` hands back what `RAMWR` put in. What `MX` and `MY`
//! reverse an axis *across* — all of frame memory, or the window — is the
//! `address-order` property, below.
//!
//! `COLMOD` `66h` takes `R[7:2] G[7:2] B[7:2]` in three bytes, the low two
//! bits of each ignored (§5.2.34). A `COLMOD` whose low three bits are `5` is
//! taken as 5-6-5 in two bytes, each five-bit channel into the top of its six
//! bits with a zero below; that widening is this model's and was not checked
//! against the data sheet, which a driver sidesteps by using `66h`. A
//! `COLMOD` whose low three bits are `1` packs two pixels a byte, `- - R G B R
//! G B` (§4.7.1.1), and each one-bit channel is stored as all six bits or none.
//!
//! `RAMRD` reads the window with the same pointer `RAMWR` writes it with:
//! after the dummy byte, three bytes a pixel whatever `COLMOD` says, each
//! channel's six bits in `[7:2]`. That is what lets a driver check its link:
//! fill a small window with a pattern, read it back, and compare with the
//! pattern less its low two bits.
//!
//! # The picture
//!
//! [`Panel::read_row`] hands out the 320 × 480 physical array, six bits widened
//! to eight by replicating the high bits into the low ones — the convention
//! [`FbFormat::decode`](crate::dev::lcd::scanout::FbFormat::decode) uses — and
//! dark while the part sleeps or the display is off. Which way up a module is
//! mounted is not the controller's business: a driver sets `MADCTL` so that
//! what it draws lands upright on its glass, and frame memory is already in
//! glass order.
//!
//! One thing about the module *is* a property, because it changes which
//! channel is which: the `filter` order. A module whose colour filter runs
//! blue-green-red against the controller's source outputs shows the
//! controller's "red" on its blue sub-pixels; its driver either sets `BGR` or
//! sends its pixels blue first. `filter = "bgr"` says so, and it cancels
//! against `MADCTL`'s `BGR` bit.
//!
//! There is no refresh, no clock domain and no scheduler event, for the reason
//! [`crate::dev::lcd::panel`] gives; the frame-rate command is among those
//! dropped, and the tearing-effect output is not modelled.
//!
//! The parameters of the commands this model drops are **kept**, the last
//! sixteen bytes a command was sent at most, for a test or a debugger to read
//! back ([`Ili9488::stored`]): the manufacturer commands an initialisation
//! sends (`F1h`, `F2h`, `F8h`, `F9h` on an ILI9486), its gamma tables, its
//! power and VCOM settings. Nothing the part does depends on them, and
//! `SWRESET` or `RESX` forgets them.
//!
//! # The ILI9486 (`variant = "ili9486"`)
//!
//! ILITEK **ILI9486** data sheet V0.01 (document ILI9486_SPEC_V001), cited as
//! §§ with its own numbers: the sibling part, 320 × 480 and 18 bits a pixel
//! of frame memory like the ILI9488 (§7.6), with the same DCS command set
//! where this model acts on it — `CASET`/`PASET` (§8.2.20, §8.2.21), `RAMWR`
//! and `RAMWRC` with the same counter table (§8.2.22, §8.2.33), `MADCTL`'s
//! `MY`/`MX`/`MV`/`BGR` (§8.2.28), `SLPIN`/`SLPOUT` and `DISPOFF`/`DISPON`
//! (§8.2.12, §8.2.13, §8.2.18, §8.2.19). Where the variant differs:
//!
//! * **`INVON`/`INVOFF` are modelled** (§8.2.16, §8.2.17): "every bit is
//!   inverted from the frame memory to the display", frame memory untouched,
//!   off at every reset. What the glass then shows is the module's business,
//!   the [`Glass`] property, as on [`crate::dev::sitronix::st77xx`]: an IPS
//!   module is normally black, and its initialisation sends `INVON` to show
//!   frame memory as it is. (The ILI9488 keeps dropping both commands, for
//!   the reason given above.)
//! * **`COLMOD` resets to `06h`** (§8.2.32): `DBI` `110`, 18 bits. `101` is
//!   16 bits, 5-6-5 in two bytes on the 8-bit bus (§7.7.3.1); the data sheet's
//!   figure draws the 16-to-18-bit mapping without saying what fills the
//!   sixth bit of red and blue, so the ILI9488's zero is kept. Every other
//!   `DBI` is reserved; the 3-bit format is the ILI9488's and is not taken
//!   here — a reserved value decodes as 18 bits.
//! * **`SWRESET` leaves `MADCTL` alone** (§8.2.28, "SW Reset: No change");
//!   `RESX` clears it.
//! * **No reads.** The command list has them (§8.1) but this model's sources
//!   for their answers are the ILI9488's, so on this variant a read is the
//!   ID reads' kind: the part stops listening until `CSX` rises on the 3-line
//!   interface, and on a `D/CX` interface (below) it is dropped.
//!
//! # The interfaces (`interface`)
//!
//! The IM pins pick one (ILI9486 §7.1.1); this model takes three:
//!
//! * `spi3` — the default: the 3-line serial interface above, nine bits a
//!   word with `D/CX` first.
//! * `spi4` — the 4-line serial interface: eight bits a word, and `D/CX` on a
//!   pin of its own, `dc`, low for a command.
//! * `i8080-8` — the **8-bit 8080 MCU interface** (ILI9486 §7.1.2, §7.7.3):
//!   `DB[7:0]` latched on `WRX`'s rising edge, `D/CX` on its pin. This model
//!   reaches it through a named SPI bus, a byte a frame — what the Kendryte
//!   K210's SPI0 does in octal frame format, its eight data lines the bus and
//!   its clock the write strobe (the Sipeed Maix boards'
//!   [`k210.spi`](crate::dev::k210::spi)). There are no `DB` pins to wire and
//!   no `RDX`: the bus is written, never read.
//!
//! On `spi4` and `i8080-8` a word's `D/CX` is the level the `dc` pin holds
//! when the word arrives, so a board whose `D/CX` is a GPIO moves it between
//! the command byte and its parameters, as firmware does. No read is answered
//! on either: the K210's link carries no data back, and the part's 4-line
//! read timing is not in this model's sources.
//!
//! # How the module is fitted (`mirror`)
//!
//! A module may show frame memory's columns right to left: a property of the
//! module — which end of the glass its source driver starts from — that the
//! controller does not report. `mirror = true` says so and turns only the
//! host's view; the Sipeed Maix Amigo's glass is one (`machines/maix-amigo.machine`
//! has the evidence). Unlike the colour [`Filter`], `MADCTL` has nothing to
//! cancel it against: a driver that wants an upright picture sets `MX`.
//!
//! # `MX` and `MY` within the window (`address-order`)
//!
//! The ILI9486 data sheet puts the address-order bits *in front of* the
//! window: §9.3 ("MCU to memory write/read direction") draws `CASET` and
//! `PASET` going through a "Virtual Physical Pointer Translator", and its table
//! directs the column pointer, with `MX` set, "to (319-Physical Column
//! Pointer)" (`MY`: "479-Physical Page Pointer"; with `MV` the two swap). A
//! window at columns `x..x+w-1` therefore lands at `319-x-w+1..319-x`, its
//! pixels right to left: the whole picture mirrors, position and content
//! alike. §8.2.28 says no more than "these 3 bits control MPU to memory
//! write/read direction". That is `address-order = "frame"`, the default, and
//! what every board here but one gets.
//!
//! `address-order = "window"` is the other reading of "direction": the counter
//! starts at the window's far edge and runs back, and the window itself stays
//! where `CASET`/`PASET` put it — pointer `p` in `[start, end]` lands on
//! `start + end - p`. A full-screen window looks the same either way; only a
//! partial one tells them apart. It exists for the Sipeed Maix Amigo, whose
//! panels do not all behave alike: Krux's Amigo build sets `MX` *and* draws
//! every element at `width - x - w` ("Mirror X Coordinates", on by default),
//! and its troubleshooting guide has owners whose buttons come out "in the
//! wrong order" turn that off. Under the data sheet's reading, with the
//! Amigo's mirrored module, that default would put every element at the
//! mirrored place — and no fitting of the module makes it right, because
//! the data sheet's `MX` mirrors position and pixel order together. Reversing
//! the pixels within an unmoved window, on a mirrored module, is the one
//! model that shows Krux's defaults as Krux's authors and its users see them:
//! text upright, `Esc` left of `Go`. The owners for whom it is wrong have the
//! other kind of panel, the data sheet's. `MY` is taken to behave as `MX`
//! does: Krux mirrors its landscape drawing with `MY` (under `MV`) and the
//! same `width - x - w`.

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{
    BitOrder, ChipSelect, Format, MAX_CHIP_SELECTS, Mode, SpiSlave, buses as spi_buses,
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

/// The class name a machine description writes.
const CLASS_NAME: &str = "ilitek.ili9488";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// 2 appended `INVON` and the stored parameters ([`migrations`]).
const STATE_VERSION: u32 = 2;

/// How many parameter bytes of a dropped command are kept.
const STORED_MAX: usize = 16;

/// Frame memory and the glass, in pixels across.
pub const WIDTH: u32 = 320;
/// Frame memory and the glass, in pixels down.
pub const HEIGHT: u32 = 480;

/// Bits in a serial word: `D/CX`, then a byte (§4.2.1).
const WORD_BITS: u8 = 9;
/// A word with every bit high: what a released `SDA` reads as.
const RELEASED: u32 = (1 << WORD_BITS) - 1;

// ---------------------------------------------------------------------------
// The command set (§5), as far as this model acts on it
// ---------------------------------------------------------------------------

/// Software reset (§5.2.2).
pub const SWRESET: u8 = 0x01;
/// Read display identification. Not answered; see the module docs.
pub const RDDID: u8 = 0x04;
/// Read display status (§5.2.5): 32 bits after one dummy clock.
pub const RDDST: u8 = 0x09;
/// Read display power mode (§5.2.6).
pub const RDDPM: u8 = 0x0a;
/// Read display `MADCTL` (§5.2.7).
pub const RDDMADCTL: u8 = 0x0b;
/// Read display pixel format (§5.2.8).
pub const RDDCOLMOD: u8 = 0x0c;
/// Read display image mode (§5.2.9).
pub const RDDIM: u8 = 0x0d;
/// Read display signal mode (§5.2.10).
pub const RDDSM: u8 = 0x0e;
/// Sleep in.
pub const SLPIN: u8 = 0x10;
/// Sleep out.
pub const SLPOUT: u8 = 0x11;
/// Display inversion off. Modelled on the ILI9486 only (ILI9486 §8.2.16).
pub const INVOFF: u8 = 0x20;
/// Display inversion on. Modelled on the ILI9486 only (ILI9486 §8.2.17).
pub const INVON: u8 = 0x21;
/// Display off.
pub const DISPOFF: u8 = 0x28;
/// Display on.
pub const DISPON: u8 = 0x29;
/// Column address set.
pub const CASET: u8 = 0x2a;
/// Page address set.
pub const PASET: u8 = 0x2b;
/// Memory write.
pub const RAMWR: u8 = 0x2c;
/// Memory read (§5.2.25).
pub const RAMRD: u8 = 0x2e;
/// Memory access control (§5.2.30).
pub const MADCTL: u8 = 0x36;
/// Interface pixel format (§5.2.34).
pub const COLMOD: u8 = 0x3a;
/// Memory write continue.
pub const RAMWRC: u8 = 0x3c;
/// Memory read continue.
pub const RAMRDC: u8 = 0x3e;
/// Read ID1. Not answered, like [`RDDID`].
pub const RDID1: u8 = 0xda;
/// Read ID2. Not answered.
pub const RDID2: u8 = 0xdb;
/// Read ID3. Not answered.
pub const RDID3: u8 = 0xdc;

/// `MADCTL` bit 7: page address order (§5.2.30).
pub const MADCTL_MY: u8 = 1 << 7;
/// `MADCTL` bit 6: column address order.
pub const MADCTL_MX: u8 = 1 << 6;
/// `MADCTL` bit 5: page/column exchange.
pub const MADCTL_MV: u8 = 1 << 5;
/// `MADCTL` bit 3: the colour order of the source outputs.
pub const MADCTL_BGR: u8 = 1 << 3;

/// `COLMOD` 18-bit, 6-6-6 in three bytes: the reset value (§5.2.34).
pub const COLMOD_18BIT: u8 = 0x66;
/// `COLMOD` 16-bit, 5-6-5 in two bytes.
pub const COLMOD_16BIT: u8 = 0x55;
/// `COLMOD` 3-bit, 1-1-1: two pixels a byte (§4.7.1.1). ILI9488 only.
pub const COLMOD_3BIT: u8 = 0x11;
/// The ILI9486's `COLMOD` at every reset: `DBI` `110`, 18 bits (ILI9486
/// §8.2.32).
pub const COLMOD_ILI9486_RESET: u8 = 0x06;

/// The power-mode answer's bit 4: out of sleep.
pub const RDDPM_SLEEP_OUT: u8 = 1 << 4;
/// The power-mode answer's bit 3: normal display mode. Always set — partial
/// mode is not modelled.
pub const RDDPM_NORMAL: u8 = 1 << 3;
/// The power-mode answer's bit 2: display on.
pub const RDDPM_DISPLAY_ON: u8 = 1 << 2;

/// The pin names a machine description wires, beyond SPI's own `sck`, `mosi`,
/// `cs` and `miso`.
pub mod pin {
    /// The reset input, `RESX`. Active low.
    pub const RES: &str = "res";
    /// The data/command select, `D/CX`: low is a command. Only on the `spi4`
    /// and `i8080-8` interfaces.
    pub const DC: &str = "dc";

    /// Wire line for [`DC`], numbered past the SPI pins' own.
    pub const DC_LINE: u32 = 16;
    /// Wire line for [`RES`], numbered past the SPI pins' own.
    pub const RES_LINE: u32 = 17;
}

/// Which part this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Variant {
    /// The ILI9488 (data sheet v1.00).
    #[default]
    Ili9488,
    /// The ILI9486 (data sheet V0.01): see the module docs for what differs.
    Ili9486,
}

impl Variant {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Variant> {
        match name {
            "ili9488" => Some(Variant::Ili9488),
            "ili9486" => Some(Variant::Ili9486),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::Ili9488 => "ili9488",
            Variant::Ili9486 => "ili9486",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["ili9488", "ili9486"];
}

/// Which interface the board strapped with the IM pins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Interface {
    /// 3-line serial: nine-bit words whose first bit is `D/CX`.
    #[default]
    Spi3,
    /// 4-line serial: eight-bit words and a `D/CX` pin.
    Spi4,
    /// The 8-bit 8080 MCU bus, a byte a frame of an SPI bus, and a `D/CX`
    /// pin.
    I8080x8,
}

impl Interface {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Interface> {
        match name {
            "spi3" => Some(Interface::Spi3),
            "spi4" => Some(Interface::Spi4),
            "i8080-8" => Some(Interface::I8080x8),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Interface::Spi3 => "spi3",
            Interface::Spi4 => "spi4",
            Interface::I8080x8 => "i8080-8",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["spi3", "spi4", "i8080-8"];

    /// Whether `D/CX` is a pin rather than a bit of the word.
    #[must_use]
    pub const fn has_dc(self) -> bool {
        !matches!(self, Interface::Spi3)
    }

    /// Bits in a word on this interface.
    const fn word_bits(self) -> u8 {
        if self.has_dc() { 8 } else { WORD_BITS }
    }
}

/// Which way the liquid crystal goes when it is not driven: a property of the
/// module, not of the controller.
///
/// A twisted-nematic module is normally white and shows the driven value as
/// it is; an IPS module is normally black, and its initialisation sends
/// `INVON` so that the complement of a complement is frame memory. Only the
/// ILI9486 models `INVON`, so only it takes `normally-black`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Glass {
    /// Twisted nematic: `INVOFF` shows frame memory as it is.
    #[default]
    NormallyWhite,
    /// IPS: `INVON` shows frame memory as it is, `INVOFF` its complement.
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

/// Which way the glass's colour filter runs against the controller's source
/// outputs. A property of the module, not of the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Filter {
    /// The controller's first channel drives the red sub-pixels.
    #[default]
    Rgb,
    /// The controller's first channel drives the blue sub-pixels.
    Bgr,
}

impl Filter {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Filter> {
        match name {
            "rgb" => Some(Filter::Rgb),
            "bgr" => Some(Filter::Bgr),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Filter::Rgb => "rgb",
            Filter::Bgr => "bgr",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["rgb", "bgr"];
}

/// What `MADCTL`'s address-order bits, `MX` and `MY`, reflect a pointer
/// across. See the module docs, *`MX` and `MY` within the window*.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum AddressOrder {
    /// The data sheet's (ILI9486 §9.3, its table and the "Virtual Physical
    /// Pointer Translator" figure): a mirrored pointer `p` is directed to
    /// `319 - p` or `479 - p`, so the window moves to the far side of frame
    /// memory and its pixels run backwards.
    #[default]
    Frame,
    /// The counter runs from the window's far edge back to its near one, and
    /// the window stays where `CASET`/`PASET` put it: pointer `p` in
    /// `[start, end]` is directed to `start + end - p`.
    Window,
}

impl AddressOrder {
    /// The spelling a machine description writes.
    #[must_use]
    pub fn from_name(name: &str) -> Option<AddressOrder> {
        match name {
            "frame" => Some(AddressOrder::Frame),
            "window" => Some(AddressOrder::Window),
            _ => None,
        }
    }

    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            AddressOrder::Frame => "frame",
            AddressOrder::Window => "window",
        }
    }

    /// Every spelling, for the validator.
    pub const NAMES: &'static [&'static str] = &["frame", "window"];
}

// ---------------------------------------------------------------------------
// Registers
// ---------------------------------------------------------------------------

/// Everything the modelled commands set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Registers {
    /// `2Ah`: the inclusive column window.
    pub column: (u16, u16),
    /// `2Bh`: the inclusive page window.
    pub page: (u16, u16),
    /// `36h`, whole.
    pub madctl: u8,
    /// `3Ah`, whole.
    pub colmod: u8,
    /// `10h`/`11h`. A sleeping panel is dark.
    pub sleeping: bool,
    /// `29h`/`28h`.
    pub display_on: bool,
    /// `21h`/`20h`. Acted on by the ILI9486 only.
    pub inverted: bool,
}

impl Default for Registers {
    fn default() -> Registers {
        Registers::new()
    }
}

impl Registers {
    /// Every register at its ILI9488 reset value (§5.2's reset defaults):
    /// asleep, the display off, the window over the whole of frame memory, 18
    /// bits a pixel.
    #[must_use]
    pub const fn new() -> Registers {
        Registers {
            column: (0, (WIDTH - 1) as u16),
            page: (0, (HEIGHT - 1) as u16),
            madctl: 0,
            colmod: COLMOD_18BIT,
            sleeping: true,
            display_on: false,
            inverted: false,
        }
    }

    /// Every register at `variant`'s reset value. The ILI9486's `COLMOD` is
    /// `06h` (ILI9486 §8.2.32); the rest is the ILI9488's.
    #[must_use]
    pub const fn for_variant(variant: Variant) -> Registers {
        let mut regs = Registers::new();
        if matches!(variant, Variant::Ili9486) {
            regs.colmod = COLMOD_ILI9486_RESET;
        }
        regs
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The ILI9488 as a device.
#[derive(Debug)]
pub struct Ili9488 {
    shared: Arc<Shared>,
    /// The input pins handed out by [`Device::sink`], kept alive because a net
    /// refers to its sinks weakly (`core::device`).
    pins: Mutex<Vec<Arc<PinSink>>>,
}

/// Everything both halves of the device reach.
struct Shared {
    state: Mutex<State>,
    /// The module's colour filter order.
    filter: Filter,
    /// The module's polarity.
    glass: Glass,
    /// The module shows frame memory's columns right to left.
    mirror: bool,
    /// The `miso` output — the part's half of `SDA` — connected at realize
    /// time.
    miso: Mutex<Option<WireSource>>,
}

/// The answer a read command has queued: what the part drives on `SDA`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Answer {
    /// The part has `SDA` and is not listening. Ends when `CSX` rises.
    active: bool,
    /// A memory read: when the queue runs dry, the next pixel refills it.
    streaming: bool,
    /// Queued bits, right-aligned; the next one out is bit `len - 1`.
    bits: u32,
    /// How many bits are still to go: at most 33, the 33rd being the dummy
    /// clock of a [`Answer::word32`], which is not stored in `bits`.
    len: u8,
}

impl Answer {
    /// One byte, and nothing after it.
    fn byte(value: u8) -> Answer {
        Answer {
            active: true,
            streaming: false,
            bits: u32::from(value),
            len: 8,
        }
    }

    /// A 32-bit answer behind one dummy clock, as `RDDST` gives it (§4.2.2,
    /// Figure 9). The dummy is bit 32 of a 33-bit queue: it is not in `bits`,
    /// and [`Answer::shift`] presents it as the released line.
    fn word32(value: u32) -> Answer {
        Answer {
            active: true,
            streaming: false,
            bits: value,
            len: 33,
        }
    }

    /// A memory read: the dummy byte, then pixels for as long as it is clocked
    /// (§5.2.25).
    fn memory() -> Answer {
        Answer {
            active: true,
            streaming: true,
            bits: 0,
            len: 8,
        }
    }

    /// A read this model has no bytes for: the part stops listening and `SDA`
    /// stays released.
    fn silent() -> Answer {
        Answer {
            active: true,
            streaming: false,
            bits: 0,
            len: 0,
        }
    }

    /// The next bit out, or `None` once there is nothing left to say.
    ///
    /// Takes the pointer rather than the state so that [`SpiSlave::peek`] can
    /// run it on copies: nothing here touches frame memory or a register.
    fn shift(
        &mut self,
        ram: &[u8],
        regs: &Registers,
        order: AddressOrder,
        pointer: &mut (u16, u16),
    ) -> Option<bool> {
        if self.len == 0 {
            if !self.streaming {
                return None;
            }
            // Three bytes a pixel, each channel's six bits in `[7:2]`, whatever
            // `COLMOD` says about writes. A pointer outside frame memory reads
            // as nothing lit.
            let pixel = memory_index(regs, order, *pointer)
                .map_or([0u8; 3], |at| [ram[at], ram[at + 1], ram[at + 2]]);
            self.bits = (u32::from(pixel[0]) << 18)
                | (u32::from(pixel[1]) << 10)
                | (u32::from(pixel[2]) << 2);
            self.len = 24;
            *pointer = advance(regs, *pointer);
        }
        self.len -= 1;
        if self.len >= 32 {
            // The dummy clock of a 32-bit answer: nothing driven yet.
            return Some(true);
        }
        Some((self.bits >> self.len) & 1 != 0)
    }
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// 320 × 480 pixels, three **six-bit** channels each, in glass order.
    ram: Vec<u8>,
    /// How many times the visible picture has been able to change.
    generation: u64,
    /// The modelled registers.
    regs: Registers,
    /// The command the last `D/CX`-low word named, and how many parameters of
    /// it have arrived. There is no count to reach: see the module docs.
    cmd: u8,
    param: u16,
    /// The first four parameters of a `CASET` or `PASET` in progress.
    args: [u8; 4],
    /// The memory pointer, in window coordinates. Writes and reads share it.
    pointer: (u16, u16),
    /// Bytes of a pixel gathered so far.
    pixel: [u8; 3],
    pixel_len: u8,
    /// What a read command queued.
    answer: Answer,
    /// The level the part presents on `SDA`. High whenever it is not answering:
    /// the line is released and reads as its pull-up.
    sda: Level,
    /// `CSX` is low.
    selected: bool,
    /// `SCL` as last seen on the pin, for edge detection.
    sck: Level,
    /// The level `SDA`'s input half is being held at.
    mosi: Level,
    /// Bits of the word being received, and how many.
    rx: u16,
    rx_bits: u8,
    /// The `RESX` pin. Low resets.
    res: Level,
    /// The `D/CX` pin, on the interfaces that have one. High is a parameter.
    dc: Level,
    /// The parameters of the commands this model drops, by command: the
    /// first [`STORED_MAX`] bytes of the last time each was sent.
    stored: BTreeMap<u8, Vec<u8>>,
    /// Which part, which interface, and what `MX`/`MY` reflect across:
    /// construction properties, so none is saved.
    variant: Variant,
    interface: Interface,
    order: AddressOrder,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("filter", &self.filter);
        s.field("glass", &self.glass);
        s.field("mirror", &self.mirror);
        match self.state.try_lock() {
            // Frame memory is the bulk of the state and never what the reader
            // of a failing test wants first.
            Some(state) => s.field("regs", &state.regs).finish_non_exhaustive(),
            None => s.field("regs", &"<in use>").finish_non_exhaustive(),
        }
    }
}

impl Ili9488 {
    /// Validate `props` and build the controller.
    ///
    /// Properties:
    ///
    /// * `variant` — `ili9488` (the default) or `ili9486`.
    /// * `interface` — `spi3` (the default), `spi4` or `i8080-8`; the last two
    ///   have a `dc` pin.
    /// * `filter` — `rgb` (the default) or `bgr`: the order of the module's
    ///   colour filter against the controller's source outputs.
    /// * `glass` — `normally-white` (the default) or `normally-black`, the
    ///   latter on an ILI9486 only.
    /// * `mirror` — the module shows frame memory's columns right to left.
    /// * `address-order` — `frame` (the default) or `window`: what `MADCTL`'s
    ///   `MX` and `MY` reflect a pointer across ([`AddressOrder`]).
    /// * `bus`, `cs` — the named SPI bus and chip select, for a board whose
    ///   controller carries whole words rather than driving the pins.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property; [`Error::Config`] for an
    /// unknown variant, interface, filter order, glass or address order, a normally-black
    /// ILI9488, or a chip select out of range.
    pub fn new(props: &Props) -> Result<Ili9488> {
        let mut r = props.reader();
        let variant_name = r.or("variant", String::from(Variant::Ili9488.name()))?;
        let interface_name = r.or("interface", String::from(Interface::Spi3.name()))?;
        let filter_name = r.or("filter", String::from("rgb"))?;
        let glass_name = r.or("glass", String::from(Glass::NormallyWhite.name()))?;
        let mirror = r.or("mirror", false)?;
        let order_name = r.or("address-order", String::from(AddressOrder::Frame.name()))?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs: u64 = r.or("cs", 0)?;
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        let variant = Variant::from_name(&variant_name).ok_or_else(|| {
            bad(alloc::format!(
                "`variant` is `{variant_name}`; this class is one of {:?}",
                Variant::NAMES
            ))
        })?;
        let interface = Interface::from_name(&interface_name).ok_or_else(|| {
            bad(alloc::format!(
                "`interface` is `{interface_name}`; the part is strapped for one of {:?}",
                Interface::NAMES
            ))
        })?;
        let filter = Filter::from_name(&filter_name).ok_or_else(|| {
            bad(alloc::format!(
                "`filter` is `{filter_name}`; a module's colour filter is one of {:?}",
                Filter::NAMES
            ))
        })?;
        let glass = Glass::from_name(&glass_name).ok_or_else(|| {
            bad(alloc::format!(
                "`glass` is `{glass_name}`; a module's glass is one of {:?}",
                Glass::NAMES
            ))
        })?;
        let order = AddressOrder::from_name(&order_name).ok_or_else(|| {
            bad(alloc::format!(
                "`address-order` is `{order_name}`; `MX` and `MY` reflect across one of {:?}",
                AddressOrder::NAMES
            ))
        })?;
        if glass == Glass::NormallyBlack && variant == Variant::Ili9488 {
            return Err(bad(String::from(
                "`glass = \"normally-black\"` needs `INVON`, which this model acts on for the \
                 ILI9486 only; an ILI9488 here would show every picture complemented",
            )));
        }
        if cs >= MAX_CHIP_SELECTS as u64 {
            return Err(bad(alloc::format!(
                "`cs` is {cs}; an SPI bus routes {MAX_CHIP_SELECTS} chip selects"
            )));
        }

        let shared = Arc::new(Shared {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    // The data sheet has frame memory set randomly at power-on;
                    // all zero is one draw of that, and the deterministic one.
                    ram: alloc::vec![0u8; (WIDTH as usize) * (HEIGHT as usize) * 3],
                    generation: 0,
                    regs: Registers::for_variant(variant),
                    cmd: 0,
                    param: 0,
                    args: [0; 4],
                    pointer: (0, 0),
                    pixel: [0; 3],
                    pixel_len: 0,
                    answer: Answer::default(),
                    sda: Level::High,
                    selected: false,
                    // Mode 3 idles high; a mode-0 master's first edge is then
                    // a falling one, which takes nothing in.
                    sck: Level::High,
                    mosi: Level::Low,
                    rx: 0,
                    rx_bits: 0,
                    // An unwired `RESX` sits high: a board ties it to its
                    // power-on circuit, and a machine file that did not name
                    // the pin must not hold the part in reset.
                    res: Level::High,
                    // An unwired `D/CX` reads as a parameter, as a pulled-up
                    // line would; a board always wires it.
                    dc: Level::High,
                    stored: BTreeMap::new(),
                    variant,
                    interface,
                    order,
                },
            ),
            filter,
            glass,
            mirror,
            miso: Mutex::with_rank(LockRank::WIRE, None),
        });

        // Opening a bus is allocation into this build's own host-object table;
        // the SPI bus wants its slaves at construction.
        if let Some(name) = bus_name {
            let bus = spi_buses::attach(props, &name)?;
            bus.attach(
                ChipSelect(cs as u8),
                Arc::clone(&shared) as Arc<dyn SpiSlave>,
            )?;
        }

        Ok(Ili9488 {
            shared,
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        })
    }

    /// The module's colour filter order.
    #[must_use]
    pub fn filter(&self) -> Filter {
        self.shared.filter
    }

    /// Which part this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.state.lock().variant
    }

    /// Which interface it is strapped for.
    #[must_use]
    pub fn interface(&self) -> Interface {
        self.shared.state.lock().interface
    }

    /// The module's polarity.
    #[must_use]
    pub fn glass(&self) -> Glass {
        self.shared.glass
    }

    /// What `MADCTL`'s `MX` and `MY` reflect a pointer across.
    #[must_use]
    pub fn address_order(&self) -> AddressOrder {
        self.shared.state.lock().order
    }

    /// The modelled registers, as they stand.
    #[must_use]
    pub fn registers(&self) -> Registers {
        self.shared.state.lock().regs
    }

    /// The parameters last sent with `cmd`, a command this model drops, up to
    /// the first sixteen; `None` if it has not been sent with any since the
    /// last reset.
    #[must_use]
    pub fn stored(&self, cmd: u8) -> Option<Vec<u8>> {
        self.shared.state.lock().stored.get(&cmd).cloned()
    }

    /// The command the last `D/CX`-low word named, and how many parameters have
    /// arrived since.
    ///
    /// A diagnostic, not a register: the part has no count to reach.
    #[must_use]
    pub fn in_progress(&self) -> (u8, u16) {
        let state = self.shared.state.lock();
        (state.cmd, state.param)
    }

    /// One pixel of frame memory, as three **six-bit** channels in the order
    /// they were written.
    ///
    /// Glass coordinates — what `MADCTL` maps a window into.
    #[must_use]
    pub fn memory_pixel(&self, x: u32, y: u32) -> Option<[u8; 3]> {
        if x >= WIDTH || y >= HEIGHT {
            return None;
        }
        let state = self.shared.state.lock();
        let at = ((y as usize) * (WIDTH as usize) + x as usize) * 3;
        Some([state.ram[at], state.ram[at + 1], state.ram[at + 2]])
    }

    /// The level the part presents on `SDA`: what the `miso` pin carries.
    #[must_use]
    pub fn sda(&self) -> Level {
        self.shared.state.lock().sda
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
}

// ---------------------------------------------------------------------------
// The bit machine and the command interpreter
// ---------------------------------------------------------------------------

/// Where window coordinate `at` lands in frame memory, per `MADCTL` (§5.2.30;
/// ILI9486 §9.3) and the part's [`AddressOrder`], as a byte index.
fn memory_index(regs: &Registers, order: AddressOrder, at: (u16, u16)) -> Option<usize> {
    let madctl = regs.madctl;
    // `MV` exchanges the axes *before* the mirrors, which is what makes a
    // landscape driver's `CASET 0..479` address physical pages. Each physical
    // axis keeps the window its pointer came from, for `AddressOrder::Window`.
    let ((a, a_window), (b, b_window)) = if madctl & MADCTL_MV != 0 {
        ((at.1, regs.page), (at.0, regs.column))
    } else {
        ((at.0, regs.column), (at.1, regs.page))
    };
    let reflect = |p: u16, window: (u16, u16), size: u32| -> Option<u32> {
        let p = u32::from(p);
        match order {
            AddressOrder::Frame => (p < size).then(|| size - 1 - p),
            // A pointer is always inside its window, so this cannot go
            // negative; `checked_sub` keeps a malformed window from wrapping.
            AddressOrder::Window => (u32::from(window.0) + u32::from(window.1)).checked_sub(p),
        }
    };
    let px = if madctl & MADCTL_MX != 0 {
        reflect(a, a_window, WIDTH)?
    } else {
        u32::from(a)
    };
    let py = if madctl & MADCTL_MY != 0 {
        reflect(b, b_window, HEIGHT)?
    } else {
        u32::from(b)
    };
    if px >= WIDTH || py >= HEIGHT {
        return None;
    }
    Some(((py as usize) * (WIDTH as usize) + px as usize) * 3)
}

/// The next window coordinate after `at`: column first, wrapping to the next
/// page at the window's last column and to its first page after the last.
fn advance(regs: &Registers, at: (u16, u16)) -> (u16, u16) {
    let (cx, cy) = at;
    if cx >= regs.column.1 {
        let cy = if cy >= regs.page.1 {
            regs.page.0
        } else {
            cy + 1
        };
        (regs.column.0, cy)
    } else {
        (cx + 1, cy)
    }
}

impl State {
    /// The picture may have changed.
    fn touch(&mut self) {
        self.generation = self.generation.wrapping_add(1);
    }

    /// `SCL` fell: if the part is answering, the next bit goes onto `SDA`
    /// (§4.2.2). Past the end of the answer the line is released.
    fn falling(&mut self) {
        if !self.answer.active {
            return;
        }
        let mut pointer = self.pointer;
        let bit = self
            .answer
            .shift(&self.ram, &self.regs, self.order, &mut pointer);
        self.pointer = pointer;
        self.sda = bit.map_or(Level::High, Level::from_bool);
    }

    /// `SCL` rose with `bit` on `SDA`: one more bit of a word, unless the part
    /// has the line (§4.2.1).
    fn rising(&mut self, bit: bool) {
        if self.answer.active {
            return;
        }
        self.rx = (self.rx << 1) | u16::from(bit);
        self.rx_bits += 1;
        if self.rx_bits < self.interface.word_bits() {
            return;
        }
        let word = self.rx;
        self.rx = 0;
        self.rx_bits = 0;
        let byte = (word & 0xff) as u8;
        let param = if self.interface.has_dc() {
            self.dc.is_high()
        } else {
            word & 0x100 != 0
        };
        self.word(param, byte);
    }

    /// One whole word: a parameter or pixel byte when `param`, a command
    /// otherwise.
    fn word(&mut self, param: bool, byte: u8) {
        if param {
            self.parameter(byte);
        } else {
            self.command(byte);
        }
    }

    /// `SCL` moved on the pin.
    fn clock(&mut self, level: Level) {
        if level == self.sck {
            return;
        }
        self.sck = level;
        if !self.selected {
            return;
        }
        if level.is_low() {
            self.falling();
        } else {
            let bit = self.mosi.as_bool();
            self.rising(bit);
        }
    }

    /// `CSX` moved. `true` is low, selected.
    ///
    /// The serial interface is initialised while `CSX` is high (§4.2.1): a
    /// part-received word and an answer in flight are both dropped. The
    /// command, its parameter count and a part-gathered pixel stay latched.
    fn select(&mut self, selected: bool) {
        if selected == self.selected {
            return;
        }
        self.selected = selected;
        self.rx = 0;
        self.rx_bits = 0;
        self.answer = Answer::default();
        self.sda = Level::High;
    }

    /// A word with `D/CX` low: a new command.
    ///
    /// **It replaces whatever was in progress.** There is no count to finish,
    /// and a register the previous command had already latched keeps its
    /// value.
    fn command(&mut self, cmd: u8) {
        self.cmd = cmd;
        self.param = 0;
        self.pixel_len = 0;
        match cmd {
            SWRESET => self.reset_registers(),
            INVOFF | INVON if self.variant == Variant::Ili9486 => {
                let inverted = cmd == INVON;
                if self.regs.inverted != inverted {
                    self.regs.inverted = inverted;
                    self.touch();
                }
            }
            SLPIN => self.set_power(true, self.regs.display_on),
            SLPOUT => self.set_power(false, self.regs.display_on),
            DISPOFF => self.set_power(self.regs.sleeping, false),
            DISPON => self.set_power(self.regs.sleeping, true),
            // The pointer goes back to the top left of the window.
            RAMWR => self.pointer = (self.regs.column.0, self.regs.page.0),
            RAMRD => {
                self.pointer = (self.regs.column.0, self.regs.page.0);
                self.answer = Answer::memory();
            }
            RAMRDC => self.answer = Answer::memory(),
            RDDPM => {
                let mut mode = RDDPM_NORMAL;
                if !self.regs.sleeping {
                    mode |= RDDPM_SLEEP_OUT;
                }
                if self.regs.display_on {
                    mode |= RDDPM_DISPLAY_ON;
                }
                self.answer = Answer::byte(mode);
            }
            // D1 and D0 read as zero (§5.2.7), whatever was written there.
            RDDMADCTL => self.answer = Answer::byte(self.regs.madctl & 0xfc),
            // `0 DPI[2:0] 0 DBI[2:0]`: bits 7 and 3 read as zero (§5.2.8).
            RDDCOLMOD => self.answer = Answer::byte(self.regs.colmod & 0x77),
            RDDST => self.answer = Answer::word32(self.status()),
            // Vertical scrolling and inversion (§5.2.9), the tearing-effect
            // line and the RGB interface's signals (§5.2.10): none of them is
            // modelled, so every bit is at its reset value, zero.
            RDDIM | RDDSM => self.answer = Answer::byte(0),
            RDDID | RDID1 | RDID2 | RDID3 => self.answer = Answer::silent(),
            // `RAMWRC` continues where the pointer is; everything else takes
            // parameters and does its work there, or is dropped.
            _ => {}
        }
        if self.answer.active {
            if self.interface.has_dc() {
                // No read on a `D/CX` interface (module docs): nothing turns
                // around, and the part keeps listening.
                self.answer = Answer::default();
            } else if self.variant == Variant::Ili9486 {
                // The ILI9486's answers are not in this model's sources: a
                // read with nothing to say, as the ID reads are.
                self.answer = Answer::silent();
            }
        }
    }

    /// Whether this model acts on `cmd`'s parameters rather than storing
    /// them.
    fn acts_on(&self, cmd: u8) -> bool {
        matches!(cmd, RAMWR | RAMWRC | CASET | PASET | MADCTL | COLMOD)
    }

    /// The `RDDST` word (§5.2.5), from the registers this model keeps.
    ///
    /// `MADCTL`'s bits 7..2 are D30..D25 and the `DBI` field is D22..D20 —
    /// `DBI` rather than `DPI`, because the data sheet's reset value
    /// `0061_0000h` has `110` there while `COLMOD`'s `DPI` resets to `000`.
    /// Sleep-out, normal mode and display-on are D17, D16 and D10.
    /// Everything else reports a mode this model does not have (idle,
    /// partial, scrolling, inversion, the tearing-effect line) and is zero;
    /// so is D31, the booster, as [`RDDPM`]'s D7 is.
    fn status(&self) -> u32 {
        let mut status = (u32::from(self.regs.madctl >> 2) & 0x3f) << 25;
        status |= (u32::from(self.regs.colmod) & 0x07) << 20;
        // Normal mode: partial mode is not modelled.
        status |= 1 << 16;
        if !self.regs.sleeping {
            status |= 1 << 17;
        }
        if self.regs.display_on {
            status |= 1 << 10;
        }
        status
    }

    /// A word with `D/CX` high: a parameter of `self.cmd`.
    fn parameter(&mut self, byte: u8) {
        let index = self.param;
        self.param = self.param.saturating_add(1);
        match self.cmd {
            RAMWR | RAMWRC => self.pixel_byte(byte),
            // SC[15:8] SC[7:0] EC[15:8] EC[7:0], and the same for pages. The
            // window moves when the fourth parameter lands; a shorter command
            // leaves it where it was.
            CASET | PASET if index < 4 => {
                self.args[usize::from(index)] = byte;
                if index == 3 {
                    let start = u16::from_be_bytes([self.args[0], self.args[1]]);
                    let end = u16::from_be_bytes([self.args[2], self.args[3]]);
                    if self.cmd == CASET {
                        self.regs.column = (start, end);
                    } else {
                        self.regs.page = (start, end);
                    }
                }
            }
            MADCTL if index == 0 => {
                // Only `BGR` changes a picture already in memory; the address
                // bits change where the *next* write lands.
                if (self.regs.madctl ^ byte) & MADCTL_BGR != 0 {
                    self.touch();
                }
                self.regs.madctl = byte;
            }
            COLMOD if index == 0 => self.regs.colmod = byte,
            // The tuning commands: accepted, stored and otherwise dropped.
            // There is no count to get wrong, so a fifteen-parameter gamma
            // table costs one line.
            cmd if !self.acts_on(cmd) => {
                let stored = self.stored.entry(cmd).or_default();
                if index == 0 {
                    stored.clear();
                }
                if stored.len() < STORED_MAX {
                    stored.push(byte);
                }
            }
            _ => {}
        }
    }

    /// `SLPIN`/`SLPOUT`/`DISPOFF`/`DISPON`.
    fn set_power(&mut self, sleeping: bool, display_on: bool) {
        if (self.regs.sleeping, self.regs.display_on) != (sleeping, display_on) {
            self.regs.sleeping = sleeping;
            self.regs.display_on = display_on;
            self.touch();
        }
    }

    /// The registers back to their reset values; frame memory is left alone
    /// (§5.2.2), which is why an initialisation paints the screen itself.
    fn reset_registers(&mut self) {
        let madctl = self.regs.madctl;
        self.regs = Registers::for_variant(self.variant);
        if self.variant == Variant::Ili9486 {
            // "SW Reset: No change" (ILI9486 §8.2.28).
            self.regs.madctl = madctl;
        }
        self.pointer = (0, 0);
        self.pixel_len = 0;
        self.stored.clear();
        self.touch();
    }

    /// `RESX` low: the registers as [`State::reset_registers`] leaves them, and
    /// nothing in flight.
    fn hardware_reset(&mut self) {
        self.reset_registers();
        // `RESX` clears what `SWRESET` keeps (ILI9486 §8.2.28: `00h`).
        self.regs.madctl = 0;
        self.cmd = 0;
        self.param = 0;
        self.rx = 0;
        self.rx_bits = 0;
        self.answer = Answer::default();
        self.sda = Level::High;
    }

    /// One byte of a pixel stream (§5.2.34).
    fn pixel_byte(&mut self, byte: u8) {
        // `DBI` `001` is reserved on the ILI9486 (§8.2.32) and decodes as 18
        // bits there, as every reserved value does.
        if self.regs.colmod & 0x07 == COLMOD_3BIT & 0x07 && self.variant == Variant::Ili9488 {
            // `- - R G B R G B`: two pixels a byte, the first in bits 5..3
            // (§4.7.1.1, Figure 102). Each one-bit channel lands as all six
            // bits or none — the eight colours — which is this model's
            // reading; the figure shows only which bit is which.
            let full = |bit: u8| if byte & (1 << bit) != 0 { 0x3f } else { 0 };
            self.pixel_len = 0;
            self.store_pixel([full(5), full(4), full(3)]);
            self.store_pixel([full(2), full(1), full(0)]);
            return;
        }
        let sixteen = self.regs.colmod & 0x07 == COLMOD_16BIT & 0x07;
        let want = if sixteen { 2 } else { 3 };
        self.pixel[usize::from(self.pixel_len)] = byte;
        self.pixel_len += 1;
        if self.pixel_len < want {
            return;
        }
        let bytes = self.pixel;
        self.pixel_len = 0;
        let pixel = if sixteen {
            // RRRRRGGG GGGBBBBB, MSB first; five bits into the top of six.
            let v = u16::from_be_bytes([bytes[0], bytes[1]]);
            [
                (((v >> 11) & 0x1f) as u8) << 1,
                ((v >> 5) & 0x3f) as u8,
                ((v & 0x1f) as u8) << 1,
            ]
        } else {
            // Three bytes, the low two bits of each ignored.
            [bytes[0] >> 2, bytes[1] >> 2, bytes[2] >> 2]
        };
        self.store_pixel(pixel);
    }

    /// One whole pixel, six bits a channel, at the pointer; then on.
    fn store_pixel(&mut self, pixel: [u8; 3]) {
        if let Some(at) = memory_index(&self.regs, self.order, self.pointer) {
            self.ram[at..at + 3].copy_from_slice(&pixel);
            self.touch();
        }
        self.pointer = advance(&self.regs, self.pointer);
    }
}

impl Shared {
    /// One of the input pins moved.
    fn pin(&self, line: u32, level: Level) {
        let sda = {
            let mut state = self.state.lock();
            match line {
                spi_pin::SCK => state.clock(level),
                spi_pin::MOSI => state.mosi = level,
                // `CSX` is active low.
                spi_pin::CS => state.select(level.is_low()),
                pin::DC_LINE => state.dc = level,
                pin::RES_LINE => {
                    let was = state.res;
                    state.res = level;
                    // Modelled on the falling edge, which is when a board's
                    // power-on circuit and a driver's pulse both do it.
                    if was.is_high() && level.is_low() {
                        state.hardware_reset();
                    }
                }
                _ => {}
            }
            state.sda
        };
        // Outside the state lock: a wire may reach another device.
        self.publish(sda);
    }

    /// Drive `miso` to what the part presents on `SDA`.
    ///
    /// Called from the pin path only. A word through [`SpiSlave::transfer`]
    /// returns its bits to the caller and moves no wire, as the
    /// `transactional` link promises; the next pin event brings the wire back
    /// in step.
    fn publish(&self, level: Level) {
        let port = self.miso.lock().clone();
        if let Some(port) = port {
            port.set(level);
        }
    }
}

// ---------------------------------------------------------------------------
// The picture
// ---------------------------------------------------------------------------

/// Six bits to eight, replicating the high bits into the low ones so that
/// `0x3f` becomes `0xff` rather than `0xfc`.
const fn widen6(v: u8) -> u8 {
    (v << 2) | (v >> 4)
}

impl Panel for Shared {
    fn geometry(&self) -> (u32, u32) {
        (WIDTH, HEIGHT)
    }

    fn generation(&self) -> u64 {
        self.state.lock().generation
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        if y >= HEIGHT {
            return;
        }
        let state = self.state.lock();
        let width = (WIDTH as usize).min(dst.len());
        // Asleep or off, the glass is dark whatever frame memory holds.
        if state.regs.sleeping || !state.regs.display_on {
            dst[..width].fill([0, 0, 0]);
            return;
        }
        // `MADCTL`'s `BGR` swaps the source outputs; a BGR filter swaps them
        // back.
        let swap = (state.regs.madctl & MADCTL_BGR != 0) != (self.filter == Filter::Bgr);
        // `INVON` complements what is driven; a normally-black glass
        // complements it once more (see [`Glass`]).
        let complement = if (state.regs.inverted && state.variant == Variant::Ili9486)
            != (self.glass == Glass::NormallyBlack)
        {
            0x3f
        } else {
            0
        };
        let row = (y as usize) * (WIDTH as usize) * 3;
        for (x, out) in dst[..width].iter_mut().enumerate() {
            let gx = if self.mirror {
                WIDTH as usize - 1 - x
            } else {
                x
            };
            let at = row + gx * 3;
            let (r, g, b) = (state.ram[at], state.ram[at + 1], state.ram[at + 2]);
            let (r, b) = if swap { (b, r) } else { (r, b) };
            *out = [
                widen6(r ^ complement),
                widen6(g ^ complement),
                widen6(b ^ complement),
            ];
        }
    }
}

// ---------------------------------------------------------------------------
// The SPI face
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        // Nine bits, MSB first (§4.2.1). Mode 3 is what a driver for the part
        // sets its controller to; the part itself takes a bit on the rising
        // edge and changes `SDA` on the falling one, whichever level the clock
        // idles at. A `D/CX` interface takes a byte; the 8080 bus latches on
        // `WRX`'s rising edge (ILI9486 §7.1.2), which mode 0's clock is.
        let interface = self.state.lock().interface;
        if interface.has_dc() {
            Format::new(Mode::Mode0, 8, BitOrder::MsbFirst)
        } else {
            Format::new(Mode::Mode3, WORD_BITS, BitOrder::MsbFirst)
        }
    }

    fn select(&self, selected: bool) {
        self.state.lock().select(selected);
    }

    /// One word, as the nine clocks it is on the wire.
    ///
    /// Each bit is a falling edge, on which an answering part shifts out, and
    /// a rising one, on which a listening part takes `mosi`'s bit in. The word
    /// returned is what `SDA` showed between the two — all ones while the part
    /// is listening. So a read answer comes back as a continuous run of bits
    /// across nine-bit words: one answer byte is the top eight bits of the
    /// word after the command, and the bit below it is the released line.
    ///
    /// On a `D/CX` interface the word is one byte and its `D/CX` is the pin's
    /// level now; nothing is driven back, and the word returned is the
    /// released line.
    fn transfer(&self, mosi: u32) -> u32 {
        let mut state = self.state.lock();
        if state.interface.has_dc() {
            // A byte, and nothing driven back. Words while `CSX` is high never
            // arrive.
            if state.selected {
                let param = state.dc.is_high();
                state.word(param, (mosi & 0xff) as u8);
            }
            return 0xff;
        }
        if !state.selected {
            return RELEASED;
        }
        let mut miso = 0u32;
        for bit in (0..WORD_BITS).rev() {
            state.falling();
            miso = (miso << 1) | u32::from(state.sda.as_bool());
            state.rising((mosi >> bit) & 1 != 0);
        }
        miso
    }

    fn peek(&self) -> u32 {
        let state = self.state.lock();
        if state.interface.has_dc() {
            return 0xff;
        }
        if !state.selected || !state.answer.active {
            return RELEASED;
        }
        // The same nine shifts `transfer` would make, on copies.
        let mut answer = state.answer;
        let mut pointer = state.pointer;
        let mut word = 0u32;
        for _ in 0..WORD_BITS {
            let bit = answer
                .shift(&state.ram, &state.regs, state.order, &mut pointer)
                .unwrap_or(true);
            word = (word << 1) | u32::from(bit);
        }
        word
    }
}

// ---------------------------------------------------------------------------
// The pins
// ---------------------------------------------------------------------------

/// One of the part's inputs: `sck`, `mosi`, `cs` or `res`.
struct PinSink {
    shared: Arc<Shared>,
    line: u32,
}

impl fmt::Debug for PinSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PinSink").field("line", &self.line).finish()
    }
}

impl WireSink for PinSink {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.shared.pin(self.line, level);
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Ili9488 {
    fn class(&self) -> &'static DeviceClass {
        &ILI9488_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let sda = {
            let mut state = self.shared.state.lock();
            state.hardware_reset();
            // Nothing selected, `SCL` idle: the pins as power-on finds them.
            state.selected = false;
            state.sck = Level::High;
            // Frame memory survives, as it does a `SWRESET`.
            state.sda
        };
        self.shared.publish(sda);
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
        w.write_u16(r.page.0)?;
        w.write_u16(r.page.1)?;
        w.write_u8(r.madctl)?;
        w.write_u8(r.colmod)?;
        w.write_bool(r.sleeping)?;
        w.write_bool(r.display_on)?;
        // The command in progress, the half-gathered pixel and the half-shifted
        // answer: a snapshot taken mid-frame has to resume, not restart.
        w.write_u8(state.cmd)?;
        w.write_u16(state.param)?;
        for byte in state.args {
            w.write_u8(byte)?;
        }
        w.write_u16(state.pointer.0)?;
        w.write_u16(state.pointer.1)?;
        for byte in state.pixel {
            w.write_u8(byte)?;
        }
        w.write_u8(state.pixel_len)?;
        w.write_bool(state.answer.active)?;
        w.write_bool(state.answer.streaming)?;
        w.write_u32(state.answer.bits)?;
        w.write_u8(state.answer.len)?;
        w.write_bool(state.sda.as_bool())?;
        // The serial front end, as the SPI pins of every other part save
        // theirs.
        w.write_bool(state.selected)?;
        w.write_bool(state.sck.as_bool())?;
        w.write_bool(state.mosi.as_bool())?;
        w.write_u16(state.rx)?;
        w.write_u8(state.rx_bits)?;
        // Version 2.
        w.write_bool(r.inverted)?;
        w.write_u32(state.stored.len() as u32)?;
        for (cmd, bytes) in &state.stored {
            w.write_u8(*cmd)?;
            w.write_bytes(bytes)?;
        }
        Ok(())
        // `res` and `dc` are not saved: each is a level *another* device
        // drives, and that device restores its own state and drives it again
        // (`ROADMAP.md` §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ram = r.read_bytes()?.to_vec();
        let generation = r.read_u64()?;
        let mut regs = Registers {
            column: (r.read_u16()?, r.read_u16()?),
            page: (r.read_u16()?, r.read_u16()?),
            madctl: r.read_u8()?,
            colmod: r.read_u8()?,
            sleeping: r.read_bool()?,
            display_on: r.read_bool()?,
            inverted: false,
        };
        let cmd = r.read_u8()?;
        let param = r.read_u16()?;
        let mut args = [0u8; 4];
        for slot in &mut args {
            *slot = r.read_u8()?;
        }
        let pointer = (r.read_u16()?, r.read_u16()?);
        let mut pixel = [0u8; 3];
        for slot in &mut pixel {
            *slot = r.read_u8()?;
        }
        let pixel_len = r.read_u8()?;
        let answer = Answer {
            active: r.read_bool()?,
            streaming: r.read_bool()?,
            bits: r.read_u32()?,
            len: r.read_u8()?,
        };
        let sda = Level::from_bool(r.read_bool()?);
        let selected = r.read_bool()?;
        let sck = Level::from_bool(r.read_bool()?);
        let mosi = Level::from_bool(r.read_bool()?);
        let rx = r.read_u16()?;
        let rx_bits = r.read_u8()?;
        regs.inverted = r.read_bool()?;
        let count = r.read_u32()?;
        let mut stored = BTreeMap::new();
        let mut oversized = false;
        for _ in 0..count {
            let cmd = r.read_u8()?;
            let bytes = r.read_bytes()?;
            oversized |= bytes.len() > STORED_MAX;
            stored.insert(cmd, bytes.to_vec());
        }

        let sda = {
            let mut state = self.shared.state.lock();
            // Refused rather than clamped: a chunk these do not hold for was
            // not written by this model, and a clamp would re-save differently.
            if ram.len() != state.ram.len()
                || pixel_len > 2
                || answer.len > 33
                || rx_bits >= state.interface.word_bits()
                || oversized
                || stored.len() != count as usize
            {
                return Err(Error::State(String::from(
                    "ilitek.ili9488: the chunk is not one this model wrote",
                )));
            }
            state.ram = ram;
            state.generation = generation;
            state.regs = regs;
            state.cmd = cmd;
            state.param = param;
            state.args = args;
            state.pointer = pointer;
            state.pixel = pixel;
            state.pixel_len = pixel_len;
            state.answer = answer;
            state.sda = sda;
            state.selected = selected;
            state.sck = sck;
            state.mosi = mosi;
            state.rx = rx;
            state.rx_bits = rx_bits;
            state.stored = stored;
            state.sda
        };
        self.shared.publish(sda);
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let interface = self.shared.state.lock().interface;
        // The 8080 bus has no serial pins, and its `DB` lines are not
        // modelled as wires (module docs): it is reached through a bus.
        let serial = interface != Interface::I8080x8;
        let line = match port {
            spi_pin::SCK_NAME if serial => spi_pin::SCK,
            spi_pin::MOSI_NAME if serial => spi_pin::MOSI,
            spi_pin::CS_NAME => spi_pin::CS,
            pin::RES => pin::RES_LINE,
            pin::DC if interface.has_dc() => pin::DC_LINE,
            _ => return None,
        };
        let pin = Arc::new(PinSink {
            shared: Arc::clone(&self.shared),
            line,
        });
        // Kept, because a net refers to its sinks weakly.
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin as Arc<dyn WireSink>,
            line,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != spi_pin::MISO_NAME {
            return Err(Error::Config {
                at: String::from(port),
                message: alloc::format!(
                    "an ILI9488 drives only `{}` — on the real part it is `SDA`, shared with `{}`, \
                     split here because a wire has fixed drivers",
                    spi_pin::MISO_NAME,
                    spi_pin::MOSI_NAME
                ),
            });
        }
        *self.shared.miso.lock() = Some(source);
        let sda = self.shared.state.lock().sda;
        self.shared.publish(sda);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == spi_pin::MISO_NAME {
            let sda = self.shared.state.lock().sda;
            self.shared.publish(sda);
        }
    }
}

impl Instance for Ili9488 {}

/// The `ilitek.ili9488` device class.
pub static ILI9488_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ILITEK ILI9488/ILI9486 320x480 TFT controller: its own frame memory, CASET/PASET \
              windowed writes, MADCTL, RAMRD, on the 3-line 9-bit serial interface, the 4-line \
              one or the 8-bit 8080 bus with a D/CX pin",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "ili9488 (default) or ili9486",
        },
        PropertySpec {
            name: "interface",
            kind: ValueKind::Str,
            required: false,
            summary: "spi3 (default, nine-bit words), spi4 (bytes and a dc pin) or i8080-8 (the \
                      8-bit MCU bus, a byte an SPI frame, and a dc pin)",
        },
        PropertySpec {
            name: "filter",
            kind: ValueKind::Str,
            required: false,
            summary: "rgb (default) or bgr: the module's colour filter order against the \
                      controller's source outputs",
        },
        PropertySpec {
            name: "glass",
            kind: ValueKind::Str,
            required: false,
            summary: "normally-white (default, TN) or normally-black (IPS; ili9486 only)",
        },
        PropertySpec {
            name: "mirror",
            kind: ValueKind::Bool,
            required: false,
            summary: "the module shows frame memory's columns right to left",
        },
        PropertySpec {
            name: "address-order",
            kind: ValueKind::Str,
            required: false,
            summary: "frame (default, the data sheet's: MX/MY reflect a pointer across frame \
                      memory) or window (they reverse the counter within the window, which \
                      stays where CASET/PASET put it)",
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
    ],
    construct: |props| Ok(Box::new(Ili9488::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static ILI9488_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(Ili9488::new(props)?);
        let panel = device.panel();
        Ok(Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
};

/// Add [`ILI9488_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&ILI9488_CLASS)
}

/// Bind [`ILI9488_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ili9488::new(props)?)))
}

/// What the validator should know about `ilitek.ili9488`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .prop(PropSchema::new("interface", ValueKind::Str).values(Interface::NAMES))
        .prop(PropSchema::new("filter", ValueKind::Str).values(Filter::NAMES))
        .prop(PropSchema::new("glass", ValueKind::Str).values(Glass::NAMES))
        .prop(PropSchema::new("mirror", ValueKind::Bool))
        .prop(PropSchema::new("address-order", ValueKind::Str).values(AddressOrder::NAMES))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(spi_pin::MISO_NAME, PortDir::Out)
        .port(pin::RES, PortDir::In)
        .port(pin::DC, PortDir::In)
}

/// The upgrade steps for `ilitek.ili9488` chunks.
///
/// Version 2 appended `INVON` (off) and the stored parameters of the dropped
/// commands (none): what a version-1 part, which kept neither, had.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_bool(false)?;
        out.write_u32(0)
    })
}

#[cfg(test)]
mod tests;
