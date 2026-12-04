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
//! | everything else | | accepted, parameters dropped |
//!
//! *Everything else* is gamma (`E0h`/`E1h`, fifteen parameters each), power and
//! VCOM control, frame rate, inversion, the display function and interface
//! mode settings, and the adjust controls up to `FFh`. They shape the analogue
//! picture, not frame memory; with no count to keep, dropping their parameters
//! is safe. Scrolling (`33h`/`37h`), partial mode, idle mode and inversion
//! (`20h`/`21h`) would change the picture and are **not modelled**: the model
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
//! instead, so `RAMRD` hands back what `RAMWR` put in.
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

use alloc::boxed::Box;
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
const STATE_VERSION: u32 = 1;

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
/// `COLMOD` 3-bit, 1-1-1: two pixels a byte (§4.7.1.1).
pub const COLMOD_3BIT: u8 = 0x11;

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

    /// Wire line for [`RES`], numbered past the SPI pins' own.
    pub const RES_LINE: u32 = 17;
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
}

impl Default for Registers {
    fn default() -> Registers {
        Registers::new()
    }
}

impl Registers {
    /// Every register at its reset value (§5.2's reset defaults): asleep, the
    /// display off, the window over the whole of frame memory, 18 bits a
    /// pixel.
    #[must_use]
    pub const fn new() -> Registers {
        Registers {
            column: (0, (WIDTH - 1) as u16),
            page: (0, (HEIGHT - 1) as u16),
            madctl: 0,
            colmod: COLMOD_18BIT,
            sleeping: true,
            display_on: false,
        }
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
    fn shift(&mut self, ram: &[u8], regs: &Registers, pointer: &mut (u16, u16)) -> Option<bool> {
        if self.len == 0 {
            if !self.streaming {
                return None;
            }
            // Three bytes a pixel, each channel's six bits in `[7:2]`, whatever
            // `COLMOD` says about writes. A pointer outside frame memory reads
            // as nothing lit.
            let pixel = memory_index(regs.madctl, *pointer)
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
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("filter", &self.filter);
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
    /// * `filter` — `rgb` (the default) or `bgr`: the order of the module's
    ///   colour filter against the controller's source outputs.
    /// * `bus`, `cs` — the named SPI bus and chip select, for a board whose
    ///   controller carries whole words rather than driving the pins.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property; [`Error::Config`] for an
    /// unknown filter order or a chip select out of range.
    pub fn new(props: &Props) -> Result<Ili9488> {
        let mut r = props.reader();
        let filter_name = r.or("filter", String::from("rgb"))?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs: u64 = r.or("cs", 0)?;
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        let filter = Filter::from_name(&filter_name).ok_or_else(|| {
            bad(alloc::format!(
                "`filter` is `{filter_name}`; a module's colour filter is one of {:?}",
                Filter::NAMES
            ))
        })?;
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
                    regs: Registers::new(),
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
                },
            ),
            filter,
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

    /// The modelled registers, as they stand.
    #[must_use]
    pub fn registers(&self) -> Registers {
        self.shared.state.lock().regs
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

/// Where window coordinate `at` lands in frame memory, per `MADCTL` (§5.2.30),
/// as a byte index.
fn memory_index(madctl: u8, at: (u16, u16)) -> Option<usize> {
    // `MV` exchanges the axes *before* the mirrors, which is what makes a
    // landscape driver's `CASET 0..479` address physical pages.
    let (a, b) = if madctl & MADCTL_MV != 0 {
        (u32::from(at.1), u32::from(at.0))
    } else {
        (u32::from(at.0), u32::from(at.1))
    };
    if a >= WIDTH || b >= HEIGHT {
        return None;
    }
    let px = if madctl & MADCTL_MX != 0 {
        WIDTH - 1 - a
    } else {
        a
    };
    let py = if madctl & MADCTL_MY != 0 {
        HEIGHT - 1 - b
    } else {
        b
    };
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
        let bit = self.answer.shift(&self.ram, &self.regs, &mut pointer);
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
        if self.rx_bits < WORD_BITS {
            return;
        }
        let word = self.rx;
        self.rx = 0;
        self.rx_bits = 0;
        let byte = (word & 0xff) as u8;
        if word & 0x100 == 0 {
            self.command(byte);
        } else {
            self.parameter(byte);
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
            // The tuning commands: accepted and dropped. There is no count to
            // get wrong, so a fifteen-parameter gamma table costs one line.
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
        self.regs = Registers::new();
        self.pointer = (0, 0);
        self.pixel_len = 0;
        self.touch();
    }

    /// `RESX` low: the registers as [`State::reset_registers`] leaves them, and
    /// nothing in flight.
    fn hardware_reset(&mut self) {
        self.reset_registers();
        self.cmd = 0;
        self.param = 0;
        self.rx = 0;
        self.rx_bits = 0;
        self.answer = Answer::default();
        self.sda = Level::High;
    }

    /// One byte of a pixel stream (§5.2.34).
    fn pixel_byte(&mut self, byte: u8) {
        if self.regs.colmod & 0x07 == COLMOD_3BIT & 0x07 {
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
        if let Some(at) = memory_index(self.regs.madctl, self.pointer) {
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
        let row = (y as usize) * (WIDTH as usize) * 3;
        for (x, out) in dst[..width].iter_mut().enumerate() {
            let at = row + x * 3;
            let (r, g, b) = (state.ram[at], state.ram[at + 1], state.ram[at + 2]);
            let (r, b) = if swap { (b, r) } else { (r, b) };
            *out = [widen6(r), widen6(g), widen6(b)];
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
        // idles at.
        Format::new(Mode::Mode3, WORD_BITS, BitOrder::MsbFirst)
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
    fn transfer(&self, mosi: u32) -> u32 {
        let mut state = self.state.lock();
        if !state.selected {
            // Words while `CSX` is high never arrive.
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
        if !state.selected || !state.answer.active {
            return RELEASED;
        }
        // The same nine shifts `transfer` would make, on copies.
        let mut answer = state.answer;
        let mut pointer = state.pointer;
        let mut word = 0u32;
        for _ in 0..WORD_BITS {
            let bit = answer
                .shift(&state.ram, &state.regs, &mut pointer)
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
        w.write_u8(state.rx_bits)
        // `res` is not saved: it is a level *another* device drives, and that
        // device restores its own state and drives it again (`ROADMAP.md`
        // §4.5).
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ram = r.read_bytes()?.to_vec();
        let generation = r.read_u64()?;
        let regs = Registers {
            column: (r.read_u16()?, r.read_u16()?),
            page: (r.read_u16()?, r.read_u16()?),
            madctl: r.read_u8()?,
            colmod: r.read_u8()?,
            sleeping: r.read_bool()?,
            display_on: r.read_bool()?,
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

        let sda = {
            let mut state = self.shared.state.lock();
            // Refused rather than clamped: a chunk these do not hold for was
            // not written by this model, and a clamp would re-save differently.
            if ram.len() != state.ram.len()
                || pixel_len > 2
                || answer.len > 33
                || rx_bits >= WORD_BITS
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
            state.sda
        };
        self.shared.publish(sda);
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = match port {
            spi_pin::SCK_NAME => spi_pin::SCK,
            spi_pin::MOSI_NAME => spi_pin::MOSI,
            spi_pin::CS_NAME => spi_pin::CS,
            pin::RES => pin::RES_LINE,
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
    summary: "ILITEK ILI9488 320x480 TFT controller: its own frame memory, CASET/PASET windowed \
              writes, MADCTL, RAMRD, on the 3-line 9-bit serial interface",
    properties: &[
        PropertySpec {
            name: "filter",
            kind: ValueKind::Str,
            required: false,
            summary: "rgb (default) or bgr: the module's colour filter order against the \
                      controller's source outputs",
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
        .prop(PropSchema::new("filter", ValueKind::Str).values(Filter::NAMES))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(spi_pin::MISO_NAME, PortDir::Out)
        .port(pin::RES, PortDir::In)
}

#[cfg(test)]
mod tests {
    use super::*;

    use alloc::string::ToString;
    use core::sync::atomic::{AtomicBool, Ordering};

    use crate::core::props::Value;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::wire::Wire;
    use crate::dev::lcd::panel::read_frame;

    // -----------------------------------------------------------------------
    // Fixtures
    // -----------------------------------------------------------------------

    /// A controller built from `props`, panicking on a bad description.
    fn build(props: &[(&str, Value)]) -> Ili9488 {
        let mut p = Props::new();
        for (name, value) in props {
            p.insert(*name, value.clone());
        }
        Ili9488::new(&p).expect("a valid ILI9488 description")
    }

    /// The default part, with `CSX` low.
    fn tft() -> Ili9488 {
        let dev = build(&[]);
        dev.shared.select(true);
        dev
    }

    /// One word through the SPI face; what `SDA` showed comes back.
    fn word(dev: &Ili9488, w: u32) -> u32 {
        dev.shared.transfer(w)
    }

    /// A command and its parameters, as nine-bit words.
    fn send(dev: &Ili9488, cmd: u8, args: &[u8]) {
        word(dev, u32::from(cmd));
        for a in args {
            word(dev, 0x100 | u32::from(*a));
        }
    }

    /// `SLPOUT` then `DISPON`: the two commands that make anything visible.
    fn wake(dev: &Ili9488) {
        send(dev, SLPOUT, &[]);
        send(dev, DISPON, &[]);
    }

    /// Set the window, in window coordinates.
    fn window(dev: &Ili9488, cols: (u16, u16), pages: (u16, u16)) {
        let four = |w: (u16, u16)| [(w.0 >> 8) as u8, w.0 as u8, (w.1 >> 8) as u8, w.1 as u8];
        send(dev, CASET, &four(cols));
        send(dev, PASET, &four(pages));
    }

    /// What a viewer sees at `(x, y)`.
    fn seen(dev: &Ili9488, x: u32, y: u32) -> [u8; 3] {
        let mut row = alloc::vec![[0u8; 3]; WIDTH as usize];
        dev.shared.read_row(y, &mut row);
        row[x as usize]
    }

    /// FNV-1a over every visible pixel.
    fn frame_hash(dev: &Ili9488) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for row in read_frame(&*dev.shared) {
            for p in row {
                for byte in p {
                    h ^= u64::from(byte);
                    h = h.wrapping_mul(0x0000_0100_0000_01b3);
                }
            }
        }
        h
    }

    /// Everything a snapshot must carry, by value: one lock at a time.
    fn state(dev: &Ili9488) -> State {
        dev.shared.state.lock().clone()
    }

    /// The part's four input pins, as a board's wires reach them.
    struct Pins {
        sck: SinkPin,
        mosi: SinkPin,
        cs: SinkPin,
        res: SinkPin,
    }

    fn pins(dev: &Ili9488) -> Pins {
        let get = |name: &str| Device::sink(dev, name, &[]).expect("the part has this pin");
        Pins {
            sck: get(spi_pin::SCK_NAME),
            mosi: get(spi_pin::MOSI_NAME),
            cs: get(spi_pin::CS_NAME),
            res: get(pin::RES),
        }
    }

    fn drive(pin: &SinkPin, level: Level) {
        pin.sink.set_level(WireId::new(1), pin.line, level);
    }

    /// Clock one nine-bit word in on the pins, mode 3.
    fn clock_word(p: &Pins, w: u16) {
        for bit in (0..9).rev() {
            drive(&p.sck, Level::Low);
            drive(&p.mosi, Level::from_bool((w >> bit) & 1 != 0));
            drive(&p.sck, Level::High);
        }
    }

    /// Read one byte the way a driver bit-bangs it: `SCL` low, `SCL` high,
    /// sample `SDA`.
    fn clock_byte(dev: &Ili9488, p: &Pins) -> u8 {
        let mut v = 0u8;
        for _ in 0..8 {
            drive(&p.sck, Level::Low);
            drive(&p.sck, Level::High);
            v = (v << 1) | u8::from(dev.sda().as_bool());
        }
        v
    }

    // -----------------------------------------------------------------------
    // The window and frame memory
    // -----------------------------------------------------------------------

    #[test]
    fn a_window_fill_lands_where_caset_and_paset_put_it() {
        let dev = tft();
        wake(&dev);
        send(&dev, COLMOD, &[COLMOD_18BIT]);
        window(&dev, (10, 11), (20, 20));
        let before = dev.shared.generation();
        send(&dev, RAMWR, &[0xfc, 0x00, 0x00, 0x00, 0xfc, 0x00]);
        assert_eq!(seen(&dev, 10, 20), [0xff, 0x00, 0x00]);
        assert_eq!(seen(&dev, 11, 20), [0x00, 0xff, 0x00]);
        assert_eq!(seen(&dev, 12, 20), [0, 0, 0]);
        assert_eq!(dev.memory_pixel(10, 20), Some([0x3f, 0, 0]));
        assert_eq!(
            dev.shared.generation(),
            before + 2,
            "one change per pixel written"
        );
    }

    #[test]
    fn ramwr_wraps_at_the_window_edges_and_ramwrc_continues_across_a_deselect() {
        let dev = tft();
        wake(&dev);
        window(&dev, (4, 5), (7, 8));
        // Five pixels into a 2×2 window: the fifth wraps to its top left.
        word(&dev, u32::from(RAMWR));
        for i in 1..=5u8 {
            for _ in 0..3 {
                word(&dev, 0x100 | u32::from(i << 2));
            }
        }
        assert_eq!(dev.memory_pixel(4, 7), Some([5, 5, 5]));
        assert_eq!(dev.memory_pixel(5, 7), Some([2, 2, 2]));
        assert_eq!(dev.memory_pixel(4, 8), Some([3, 3, 3]));
        assert_eq!(dev.memory_pixel(5, 8), Some([4, 4, 4]));

        // `RAMWRC` goes on from where the pointer is — (5, 7) — and `CSX` high
        // in the middle of its stream keeps the command latched.
        send(&dev, RAMWRC, &[0x80, 0x80, 0x80]);
        dev.shared.select(false);
        dev.shared.select(true);
        for _ in 0..3 {
            word(&dev, 0x100 | 0x40);
        }
        assert_eq!(dev.memory_pixel(5, 7), Some([0x20, 0x20, 0x20]));
        assert_eq!(dev.memory_pixel(4, 8), Some([0x10, 0x10, 0x10]));

        // `RAMWR` itself goes back to the top left.
        send(&dev, RAMWR, &[0xfc, 0xfc, 0xfc]);
        assert_eq!(dev.memory_pixel(4, 7), Some([0x3f, 0x3f, 0x3f]));
    }

    #[test]
    fn a_window_outside_frame_memory_writes_nothing_and_is_not_clamped() {
        let dev = tft();
        window(&dev, (318, 321), (0, 0));
        assert_eq!(dev.registers().column, (318, 321));
        let before = dev.shared.generation();
        send(&dev, RAMWR, &[0xfc; 12]);
        assert_eq!(dev.memory_pixel(318, 0), Some([0x3f; 3]));
        assert_eq!(dev.memory_pixel(319, 0), Some([0x3f; 3]));
        // Columns 320 and 321 do not exist; nothing wrapped onto page 1.
        assert_eq!(dev.memory_pixel(0, 1), Some([0; 3]));
        assert_eq!(dev.shared.generation(), before + 2);
    }

    #[test]
    fn a_caset_moves_the_window_on_its_fourth_parameter() {
        let dev = tft();
        send(&dev, CASET, &[0x00, 0x10, 0x00]);
        assert_eq!(
            dev.registers().column,
            (0, 319),
            "three parameters: not yet"
        );
        word(&dev, 0x100 | 0x20);
        assert_eq!(dev.registers().column, (0x10, 0x20));
        // A fifth parameter is dropped.
        word(&dev, 0x100 | 0xff);
        assert_eq!(dev.registers().column, (0x10, 0x20));
        assert_eq!(dev.in_progress(), (CASET, 5));
    }

    #[test]
    fn madctl_mv_swaps_the_axes_and_mx_and_my_mirror_them() {
        // One pixel at window (3, 5) under each orientation.
        let dot = |madctl: u8| -> Ili9488 {
            let dev = tft();
            send(&dev, MADCTL, &[madctl]);
            window(&dev, (3, 3), (5, 5));
            send(&dev, RAMWR, &[0xfc, 0xfc, 0xfc]);
            dev
        };
        let lit = Some([0x3f; 3]);
        assert_eq!(dot(0).memory_pixel(3, 5), lit);
        assert_eq!(dot(MADCTL_MX).memory_pixel(319 - 3, 5), lit);
        assert_eq!(dot(MADCTL_MY).memory_pixel(3, 479 - 5), lit);
        assert_eq!(dot(MADCTL_MV).memory_pixel(5, 3), lit);
        assert_eq!(
            dot(MADCTL_MV | MADCTL_MX | MADCTL_MY).memory_pixel(319 - 5, 479 - 3),
            lit
        );
    }

    #[test]
    fn madctl_my_flips_the_pages_and_a_bgr_filter_swaps_red_and_blue() {
        let dev = build(&[("filter", Value::from("bgr"))]);
        assert_eq!(dev.filter(), Filter::Bgr);
        dev.shared.select(true);
        wake(&dev);
        send(&dev, MADCTL, &[MADCTL_MY]);
        window(&dev, (0, 0), (0, 0));
        send(&dev, RAMWR, &[0xfc, 0x00, 0x00]);
        // The first channel sent drives the blue sub-pixels of this module.
        assert_eq!(seen(&dev, 0, HEIGHT - 1), [0x00, 0x00, 0xff]);
        // Frame memory is unchanged by any of that: it holds what was written.
        assert_eq!(dev.memory_pixel(0, HEIGHT - 1), Some([0x3f, 0, 0]));
    }

    #[test]
    fn the_bgr_bit_swaps_the_output_and_cancels_against_a_bgr_filter() {
        let rgb = tft();
        wake(&rgb);
        window(&rgb, (0, 0), (0, 0));
        send(&rgb, RAMWR, &[0xfc, 0x80, 0x00]);
        assert_eq!(seen(&rgb, 0, 0), [0xff, 0x82, 0x00]);
        let before = rgb.shared.generation();
        send(&rgb, MADCTL, &[MADCTL_BGR]);
        assert_eq!(seen(&rgb, 0, 0), [0x00, 0x82, 0xff]);
        assert_eq!(
            rgb.shared.generation(),
            before + 1,
            "the picture changed without a write"
        );

        let bgr = build(&[("filter", Value::from("bgr"))]);
        bgr.shared.select(true);
        wake(&bgr);
        send(&bgr, MADCTL, &[MADCTL_BGR]);
        window(&bgr, (0, 0), (0, 0));
        send(&bgr, RAMWR, &[0xfc, 0x80, 0x00]);
        assert_eq!(seen(&bgr, 0, 0), [0xff, 0x82, 0x00]);
    }

    #[test]
    fn a_16_bit_colmod_takes_two_bytes_a_pixel() {
        let dev = tft();
        wake(&dev);
        send(&dev, COLMOD, &[COLMOD_16BIT]);
        assert_eq!(dev.registers().colmod, COLMOD_16BIT);
        window(&dev, (0, 1), (0, 0));
        // 5-6-5: all red, then all green and blue.
        send(&dev, RAMWR, &[0xf8, 0x00, 0x07, 0xff]);
        assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0x00, 0x00]));
        assert_eq!(dev.memory_pixel(1, 0), Some([0x00, 0x3f, 0x3e]));
    }

    #[test]
    fn a_sleeping_panel_and_one_that_is_off_are_dark() {
        let dev = tft();
        window(&dev, (0, 0), (0, 0));
        send(&dev, RAMWR, &[0xfc, 0xfc, 0xfc]);
        assert_eq!(seen(&dev, 0, 0), [0, 0, 0], "asleep and off at reset");
        send(&dev, DISPON, &[]);
        assert_eq!(seen(&dev, 0, 0), [0, 0, 0], "still asleep");
        let dark = frame_hash(&dev);
        send(&dev, SLPOUT, &[]);
        assert_eq!(seen(&dev, 0, 0), [0xff, 0xff, 0xff]);
        assert_ne!(frame_hash(&dev), dark);
        send(&dev, DISPOFF, &[]);
        assert_eq!(frame_hash(&dev), dark);
        // Frame memory was there all along.
        assert_eq!(dev.memory_pixel(0, 0), Some([0x3f; 3]));
    }

    #[test]
    fn the_generation_moves_only_when_the_picture_can() {
        let dev = tft();
        let g = || dev.shared.generation();
        let start = g();
        window(&dev, (0, 9), (0, 9));
        send(&dev, COLMOD, &[COLMOD_18BIT]);
        send(&dev, MADCTL, &[MADCTL_MX | MADCTL_MV]);
        send(&dev, 0xe0, &[0; 15]);
        send(&dev, RAMWR, &[0xfc, 0xfc]);
        assert_eq!(g(), start, "no pixel finished and nothing shown changed");
        send(&dev, SLPOUT, &[]);
        assert_eq!(g(), start + 1);
        send(&dev, SLPOUT, &[]);
        assert_eq!(g(), start + 1, "already awake");
        send(&dev, DISPON, &[]);
        assert_eq!(g(), start + 2);
    }

    #[test]
    fn a_tuning_command_with_fifteen_parameters_does_not_desynchronise_the_stream() {
        let dev = tft();
        // Positive gamma: fifteen parameters, several of which are the codes
        // of real commands. Sent as parameters they are parameters.
        send(
            &dev,
            0xe0,
            &[
                0x00, SWRESET, DISPON, SLPOUT, CASET, RAMWR, 0x0a, 0x78, 0x37, 0x47, 0x06, 0x0a,
                0x07, 0x1b, 0x1e,
            ],
        );
        assert_eq!(dev.in_progress(), (0xe0, 15));
        assert_eq!(dev.registers(), Registers::new());
        // And a command cutting a parameter list short simply replaces it.
        send(&dev, 0xf7, &[0xa9, 0x51]);
        send(&dev, SLPOUT, &[]);
        assert!(!dev.registers().sleeping);
    }

    // -----------------------------------------------------------------------
    // The pins, and reads
    // -----------------------------------------------------------------------

    #[test]
    fn words_while_csx_is_high_never_arrive() {
        let dev = build(&[]);
        let p = pins(&dev);
        clock_word(&p, u16::from(SLPOUT));
        assert_eq!(word(&dev, u32::from(DISPON)), RELEASED);
        assert_eq!(dev.registers(), Registers::new(), "CSX is high");

        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(SLPOUT));
        assert!(!dev.registers().sleeping);
        // `CSX` high drops a part-received word: four bits of a `DISPON`…
        for bit in (5..9).rev() {
            drive(&p.sck, Level::Low);
            drive(
                &p.mosi,
                Level::from_bool((u16::from(DISPON) >> bit) & 1 != 0),
            );
            drive(&p.sck, Level::High);
        }
        drive(&p.cs, Level::High);
        drive(&p.cs, Level::Low);
        // …do not become the start of the next word.
        clock_word(&p, u16::from(SLPIN));
        assert!(dev.registers().sleeping);
        assert!(!dev.registers().display_on);
    }

    #[test]
    fn a_mode_0_master_whose_clock_idles_low_reaches_the_same_shift_register() {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.sck, Level::Low);
        drive(&p.cs, Level::Low);
        for bit in (0..9).rev() {
            drive(
                &p.mosi,
                Level::from_bool((u16::from(SLPOUT) >> bit) & 1 != 0),
            );
            drive(&p.sck, Level::High);
            drive(&p.sck, Level::Low);
        }
        assert!(!dev.registers().sleeping);
    }

    #[test]
    fn ramrd_shifts_a_dummy_byte_then_the_pixel_out_on_falling_scl() {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        // A driver's link check: a pattern into a one-pixel window, read back.
        clock_word(&p, u16::from(CASET));
        for b in [0u16, 5, 0, 5] {
            clock_word(&p, 0x100 | b);
        }
        clock_word(&p, u16::from(PASET));
        for b in [0u16, 5, 0, 5] {
            clock_word(&p, 0x100 | b);
        }
        clock_word(&p, u16::from(RAMWR));
        for b in [0x5au16, 0xa5, 0x5a] {
            clock_word(&p, 0x100 | b);
        }
        clock_word(&p, u16::from(RAMRD));
        assert_eq!(
            dev.sda(),
            Level::High,
            "nothing is driven before the first falling edge"
        );
        assert_eq!(clock_byte(&dev, &p), 0, "the dummy byte");
        assert_eq!(
            [
                clock_byte(&dev, &p),
                clock_byte(&dev, &p),
                clock_byte(&dev, &p)
            ],
            [0x58, 0xa4, 0x58],
            "six bits a channel in [7:2]"
        );
        // The window is one pixel, so the stream wraps onto it again.
        assert_eq!(clock_byte(&dev, &p), 0x58);

        // The bit changes on the falling edge and holds across the rising one.
        drive(&p.sck, Level::Low);
        assert_eq!(dev.sda(), Level::High, "A4h's top bit");
        drive(&p.sck, Level::High);
        assert_eq!(dev.sda(), Level::High);
        drive(&p.sck, Level::Low);
        assert_eq!(dev.sda(), Level::Low);
    }

    #[test]
    fn ramrd_reads_through_madctl_and_whatever_colmod_says() {
        let dev = tft();
        send(&dev, MADCTL, &[MADCTL_MY]);
        send(&dev, COLMOD, &[COLMOD_16BIT]);
        window(&dev, (0, 1), (0, 0));
        send(&dev, RAMWR, &[0xf8, 0x00, 0x07, 0xff]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(RAMRD));
        let bytes: Vec<u8> = (0..4).map(|_| clock_byte(&dev, &p)).collect();
        assert_eq!(bytes, [0x00, 0xf8, 0x00, 0x00]);
        assert_eq!(dev.memory_pixel(0, 479), Some([0x3e, 0, 0]));

        // `RAMRDC` goes on from where the pointer is — the second pixel —
        // after a dummy byte of its own.
        drive(&p.cs, Level::High);
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(RAMRDC));
        let bytes: Vec<u8> = (0..4).map(|_| clock_byte(&dev, &p)).collect();
        assert_eq!(bytes, [0x00, 0x00, 0xfc, 0xf8]);
    }

    #[test]
    fn the_read_backs_answer_power_mode_madctl_and_pixel_format() {
        let dev = build(&[]);
        let p = pins(&dev);
        let read = |cmd: u8| -> u8 {
            drive(&p.cs, Level::Low);
            clock_word(&p, u16::from(cmd));
            let v = clock_byte(&dev, &p);
            drive(&p.cs, Level::High);
            v
        };
        assert_eq!(read(RDDPM), RDDPM_NORMAL, "asleep, display off");
        assert_eq!(read(RDDCOLMOD), COLMOD_18BIT);
        assert_eq!(read(RDDMADCTL), 0x00);

        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(SLPOUT));
        clock_word(&p, u16::from(DISPON));
        clock_word(&p, u16::from(MADCTL));
        clock_word(&p, 0x100 | u16::from(MADCTL_MY | MADCTL_BGR));
        clock_word(&p, u16::from(COLMOD));
        clock_word(&p, 0x100 | u16::from(COLMOD_16BIT));
        drive(&p.cs, Level::High);
        assert_eq!(
            read(RDDPM),
            RDDPM_SLEEP_OUT | RDDPM_NORMAL | RDDPM_DISPLAY_ON
        );
        assert_eq!(read(RDDMADCTL), MADCTL_MY | MADCTL_BGR);
        assert_eq!(read(RDDCOLMOD), COLMOD_16BIT);
    }

    #[test]
    fn while_the_part_answers_it_does_not_listen_until_csx_rises() {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(RDDCOLMOD));
        assert_eq!(clock_byte(&dev, &p), COLMOD_18BIT);
        // Past the end of a one-byte answer the line is released…
        assert_eq!(clock_byte(&dev, &p), 0xff);
        // …and a command clocked now is not taken.
        clock_word(&p, u16::from(SLPOUT));
        assert!(dev.registers().sleeping);
        assert_eq!(dev.in_progress(), (RDDCOLMOD, 0));

        drive(&p.cs, Level::High);
        assert_eq!(dev.sda(), Level::High);
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(SLPOUT));
        assert!(!dev.registers().sleeping);
    }

    #[test]
    fn the_id_reads_are_reads_with_nothing_to_say() {
        for cmd in [RDDID, RDID1, RDID2, RDID3] {
            let dev = build(&[]);
            let p = pins(&dev);
            drive(&p.cs, Level::Low);
            clock_word(&p, u16::from(cmd));
            for _ in 0..4 {
                assert_eq!(clock_byte(&dev, &p), 0xff, "SDA stays released");
            }
            // It was a read all the same: the clocks were not taken as words.
            assert_eq!(dev.in_progress(), (cmd, 0));
        }
    }

    /// Clock `n` bits out after a read command, as a driver bit-bangs them.
    fn clock_bits(dev: &Ili9488, p: &Pins, n: u32) -> u64 {
        let mut v = 0u64;
        for _ in 0..n {
            drive(&p.sck, Level::Low);
            drive(&p.sck, Level::High);
            v = (v << 1) | u64::from(dev.sda().as_bool());
        }
        v
    }

    #[test]
    fn rddst_answers_32_bits_behind_a_dummy_clock() {
        let dev = build(&[]);
        let p = pins(&dev);
        let read = |dev: &Ili9488| -> u32 {
            drive(&p.cs, Level::Low);
            clock_word(&p, u16::from(RDDST));
            // One dummy clock, released, then D31..D0 (§4.2.2, Figure 9).
            assert_eq!(clock_bits(dev, &p, 1), 1, "the dummy clock");
            let v = clock_bits(dev, &p, 32) as u32;
            assert_eq!(clock_bits(dev, &p, 8), 0xff, "released after D0");
            drive(&p.cs, Level::High);
            v
        };
        // The data sheet's reset value (§5.2.5).
        assert_eq!(read(&dev), 0x0061_0000);

        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(SLPOUT));
        clock_word(&p, u16::from(DISPON));
        clock_word(&p, u16::from(MADCTL));
        clock_word(&p, 0x100 | u16::from(MADCTL_MY | MADCTL_MV | MADCTL_BGR));
        clock_word(&p, u16::from(COLMOD));
        clock_word(&p, 0x100 | u16::from(COLMOD_16BIT));
        drive(&p.cs, Level::High);
        // MY D30, MV D28, BGR D26; DBI 101 at D22..D20; sleep-out D17,
        // normal mode D16, display on D10.
        assert_eq!(
            read(&dev),
            (1 << 30) | (1 << 28) | (1 << 26) | (0b101 << 20) | (1 << 17) | (1 << 16) | (1 << 10)
        );
    }

    #[test]
    fn rddim_and_rddsm_are_reads_of_unmodelled_modes() {
        for cmd in [RDDIM, RDDSM] {
            let dev = build(&[]);
            let p = pins(&dev);
            drive(&p.cs, Level::Low);
            clock_word(&p, u16::from(cmd));
            assert_eq!(
                clock_byte(&dev, &p),
                0x00,
                "the reset value (§5.2.9, §5.2.10)"
            );
            assert_eq!(clock_byte(&dev, &p), 0xff);
            // A read: the part is not listening.
            clock_word(&p, u16::from(SLPOUT));
            assert!(dev.registers().sleeping);
        }
    }

    #[test]
    fn the_read_backs_give_reserved_bits_as_zero() {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(MADCTL));
        clock_word(&p, 0x1ff);
        clock_word(&p, u16::from(COLMOD));
        clock_word(&p, 0x1ff);
        drive(&p.cs, Level::High);
        // Kept whole, as written…
        assert_eq!(dev.registers().madctl, 0xff);
        assert_eq!(dev.registers().colmod, 0xff);
        // …but D1/D0 of `MADCTL` and D7/D3 of the pixel format read as zero
        // (§5.2.7, §5.2.8).
        for (cmd, want) in [(RDDMADCTL, 0xfc), (RDDCOLMOD, 0x77)] {
            drive(&p.cs, Level::Low);
            clock_word(&p, u16::from(cmd));
            assert_eq!(clock_byte(&dev, &p), want);
            drive(&p.cs, Level::High);
        }
    }

    #[test]
    fn colmod_3bit_packs_two_pixels_a_byte() {
        let dev = tft();
        wake(&dev);
        send(&dev, COLMOD, &[COLMOD_3BIT]);
        window(&dev, (0, 3), (0, 0));
        let before = dev.shared.generation();
        // `- - R G B R G B` (§4.7.1.1): yellow then cyan, then red then blue.
        send(&dev, RAMWR, &[0b00_110_011, 0b00_100_001]);
        assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x3f, 0]));
        assert_eq!(dev.memory_pixel(1, 0), Some([0, 0x3f, 0x3f]));
        assert_eq!(dev.memory_pixel(2, 0), Some([0x3f, 0, 0]));
        assert_eq!(dev.memory_pixel(3, 0), Some([0, 0, 0x3f]));
        assert_eq!(seen(&dev, 0, 0), [0xff, 0xff, 0]);
        assert_eq!(dev.shared.generation(), before + 4);
        // The pointer went on by four: the next byte wraps to the top left.
        send(&dev, RAMWRC, &[0b00_000_111]);
        assert_eq!(dev.memory_pixel(0, 0), Some([0, 0, 0]));
        assert_eq!(dev.memory_pixel(1, 0), Some([0x3f, 0x3f, 0x3f]));
    }

    #[test]
    fn a_word_through_the_spi_bus_is_the_same_nine_clocks() {
        let dev = build(&[]);
        let slave = dev.spi_slave();
        assert_eq!(slave.format().bits, 9);
        assert_eq!(slave.format().mode, Mode::Mode3);
        assert_eq!(slave.format().order, BitOrder::MsbFirst);

        slave.select(true);
        assert_eq!(
            slave.transfer(u32::from(RDDCOLMOD)),
            RELEASED,
            "listening: SDA is released"
        );
        // One answer byte is the top eight bits of the next word, and the bit
        // below it is the released line.
        assert_eq!(slave.transfer(0), (u32::from(COLMOD_18BIT) << 1) | 1);
        assert_eq!(slave.transfer(0), RELEASED);
        slave.select(false);

        // A memory read is a continuous run of bits across the words: eight
        // of dummy and the pixel's first, then nine more, and so on.
        slave.select(true);
        for w in [
            u32::from(CASET),
            0x100,
            0x100,
            0x100,
            0x100,
            u32::from(PASET),
            0x100,
            0x100,
            0x100,
            0x100,
        ] {
            slave.transfer(w);
        }
        slave.transfer(u32::from(RAMWR));
        for b in [0xa4u32, 0x58, 0xfc] {
            slave.transfer(0x100 | b);
        }
        slave.transfer(u32::from(RAMRD));
        let mut bits = 0u64;
        for _ in 0..4 {
            bits = (bits << 9) | u64::from(slave.transfer(0x1ff));
        }
        // 36 bits: the dummy byte, the pixel, and four bits of it again.
        assert_eq!(bits, (0x00a4_58fc << 4) | 0xa);
    }

    #[test]
    fn words_through_a_bus_and_a_read_on_the_pins_share_one_machine() {
        // A board may send through its SPI controller and read back by
        // toggling the lines as general-purpose pins.
        let dev = build(&[]);
        let slave = dev.spi_slave();
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        window(&dev, (70, 77), (70, 77));
        send(&dev, RAMWR, &[0x5a, 0xa5, 0x5a]);
        send(&dev, RAMRD, &[]);
        assert_eq!(clock_byte(&dev, &p), 0x00);
        assert_eq!(
            [
                clock_byte(&dev, &p),
                clock_byte(&dev, &p),
                clock_byte(&dev, &p)
            ],
            [0x58, 0xa4, 0x58]
        );
        drive(&p.cs, Level::High);
        assert_eq!(slave.peek(), RELEASED);
    }

    #[test]
    fn peek_shows_the_next_word_and_shifts_nothing() {
        let dev = tft();
        window(&dev, (0, 0), (0, 0));
        send(&dev, RAMWR, &[0xfc, 0x00, 0xfc]);
        assert_eq!(dev.shared.peek(), RELEASED);
        send(&dev, RAMRD, &[]);
        let before = state(&dev);
        // The dummy byte, then the pixel's first bit.
        assert_eq!(dev.shared.peek(), 0x001);
        assert_eq!(dev.shared.peek(), 0x001);
        assert_eq!(state(&dev), before);
        assert_eq!(word(&dev, 0), 0x001);
        // Seven more bits of red, two of green.
        assert_eq!(dev.shared.peek(), 0b1_1111_0000);
        assert_eq!(word(&dev, 0), 0b1_1111_0000);
    }

    #[test]
    fn the_miso_wire_carries_what_the_part_drives_on_sda() {
        #[derive(Debug)]
        struct Probe(AtomicBool);
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.0.store(level.as_bool(), Ordering::Relaxed);
            }
        }

        let dev = build(&[]);
        let p = pins(&dev);
        let probe = Arc::new(Probe(AtomicBool::new(false)));
        let id = WireId::new(7);
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(spi_pin::MISO_NAME, WireSource::new(wire, id))
            .unwrap();
        assert!(
            dev.connect(spi_pin::MOSI_NAME, {
                let wire = Wire::builder().source(id).build_shared();
                WireSource::new(wire, id)
            })
            .is_err(),
            "the part drives nothing else"
        );
        dev.announce(spi_pin::MISO_NAME);
        assert!(probe.0.load(Ordering::Relaxed), "released: the pull-up");

        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(RDDCOLMOD));
        let mut v = 0u8;
        for _ in 0..8 {
            drive(&p.sck, Level::Low);
            drive(&p.sck, Level::High);
            v = (v << 1) | u8::from(probe.0.load(Ordering::Relaxed));
        }
        assert_eq!(v, COLMOD_18BIT);
        drive(&p.cs, Level::High);
        assert!(probe.0.load(Ordering::Relaxed));
    }

    // -----------------------------------------------------------------------
    // Reset and refusals
    // -----------------------------------------------------------------------

    #[test]
    fn swreset_and_resx_restore_the_registers_and_keep_frame_memory() {
        let paint = |dev: &Ili9488| {
            wake(dev);
            send(dev, COLMOD, &[COLMOD_16BIT]);
            send(dev, MADCTL, &[MADCTL_MX]);
            window(dev, (10, 20), (30, 40));
            send(dev, RAMWR, &[0xff, 0xff]);
            assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));
        };

        let dev = tft();
        paint(&dev);
        send(&dev, SWRESET, &[]);
        assert_eq!(dev.registers(), Registers::new());
        assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));

        // The `RESX` pin does the same on its falling edge, and also ends an
        // answer in flight.
        let dev = tft();
        let p = pins(&dev);
        paint(&dev);
        send(&dev, RAMRD, &[]);
        drive(&p.res, Level::Low);
        assert_eq!(dev.registers(), Registers::new());
        assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));
        drive(&p.res, Level::High);
        send(&dev, SLPOUT, &[]);
        assert!(!dev.registers().sleeping, "listening again");

        // And so does a machine reset.
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(dev.registers(), Registers::new());
        assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));
    }

    #[test]
    fn a_description_that_cannot_be_a_module_is_refused() {
        let bad = |props: &[(&str, Value)]| -> String {
            let mut p = Props::new();
            for (name, value) in props {
                p.insert(*name, value.clone());
            }
            Ili9488::new(&p)
                .expect_err("this description is not a part")
                .to_string()
        };
        assert!(bad(&[("filter", Value::from("grb"))]).contains("filter"));
        assert!(bad(&[("cs", Value::from(8u64))]).contains("chip select"));
        assert!(bad(&[("width", Value::from(240u64))]).contains("width"));
    }

    #[test]
    fn the_class_and_the_schema_name_the_same_properties_and_pins() {
        let schema = schema();
        assert_eq!(ILI9488_CLASS.name, "ilitek.ili9488");
        assert_eq!(ILI9488_PANEL.name, ILI9488_CLASS.name);
        for prop in ILI9488_CLASS.properties {
            assert!(
                schema.props.iter().any(|p| p.name == prop.name),
                "{} is in the class and not the schema",
                prop.name
            );
        }
        let built = (ILI9488_PANEL.construct)(&Props::new()).unwrap();
        assert_eq!(built.panel.geometry(), (WIDTH, HEIGHT));
    }

    // -----------------------------------------------------------------------
    // Snapshots
    // -----------------------------------------------------------------------

    /// Everything a controller would write to a snapshot.
    fn saved(dev: &Ili9488) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("tft", ILI9488_CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w
                .chunk("tft", ILI9488_CLASS.name, ILI9488_CLASS.version)
                .unwrap();
            dev.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    }

    /// Load a controller from what [`saved`] produced.
    fn restore(dev: &Ili9488, bytes: &[u8]) {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load(
                "tft",
                ILI9488_CLASS.name,
                ILI9488_CLASS.version,
                &Migrations::new(),
            )
            .unwrap();
        dev.load(&mut chunk.reader()).unwrap();
    }

    #[test]
    fn a_snapshot_round_trips_the_frame_memory_and_a_write_in_flight() {
        let dev = tft();
        let p = pins(&dev);
        wake(&dev);
        send(&dev, MADCTL, &[MADCTL_MV | MADCTL_BGR]);
        window(&dev, (0, 15), (0, 15));
        word(&dev, u32::from(RAMWR));
        for i in 0..100u8 {
            for b in [i, !i, i.wrapping_mul(7)] {
                word(&dev, 0x100 | u32::from(b));
            }
        }
        // A third of a pixel, and four bits of a word on the pins: both have
        // to resume, not restart.
        word(&dev, 0x100 | 0xff);
        for bit in [true, false, true, true] {
            drive(&p.sck, Level::Low);
            drive(&p.mosi, Level::from_bool(bit));
            drive(&p.sck, Level::High);
        }

        let bytes = saved(&dev);
        let other = build(&[]);
        restore(&other, &bytes);

        // **Frame memory is the point**: this picture has no RAM device to be
        // saved with, so it is in the chunk or it is gone.
        assert_eq!(state(&other), state(&dev));
        assert_eq!(frame_hash(&other), frame_hash(&dev));
        assert_eq!(saved(&other), bytes);

        // The half-received word and the part-written pixel complete
        // identically on both.
        let q = pins(&other);
        for (dev, p) in [(&dev, &p), (&other, &q)] {
            for bit in [true, true, true, true, true] {
                drive(&p.sck, Level::Low);
                drive(&p.mosi, Level::from_bool(bit));
                drive(&p.sck, Level::High);
            }
            word(dev, 0x100 | 0x80);
        }
        assert_eq!(state(&other), state(&dev));
        assert_eq!(frame_hash(&other), frame_hash(&dev));
        assert_eq!(saved(&other), saved(&dev));
    }

    #[test]
    fn a_snapshot_resumes_a_half_shifted_read() {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        window(&dev, (2, 3), (9, 9));
        send(&dev, RAMWR, &[0x5a, 0xa5, 0x5a, 0x10, 0x20, 0x30]);
        send(&dev, RAMRD, &[]);
        assert_eq!(clock_byte(&dev, &p), 0x00);
        assert_eq!(clock_byte(&dev, &p), 0x58);
        // Three bits into the second byte.
        for _ in 0..3 {
            drive(&p.sck, Level::Low);
            drive(&p.sck, Level::High);
        }

        let bytes = saved(&dev);
        let other = build(&[]);
        restore(&other, &bytes);
        assert_eq!(state(&other), state(&dev));
        assert_eq!(saved(&other), bytes);
        assert_eq!(other.sda(), dev.sda());

        let q = pins(&other);
        let rest = |dev: &Ili9488, p: &Pins| -> [u8; 3] {
            let mut five = 0u8;
            for _ in 0..5 {
                drive(&p.sck, Level::Low);
                drive(&p.sck, Level::High);
                five = (five << 1) | u8::from(dev.sda().as_bool());
            }
            [five, clock_byte(dev, p), clock_byte(dev, p)]
        };
        // The low five bits of A4h, the pixel's blue, the next pixel's red.
        assert_eq!(rest(&other, &q), [0x04, 0x58, 0x10]);
        assert_eq!(rest(&dev, &p), [0x04, 0x58, 0x10]);
    }

    #[test]
    fn a_snapshot_resumes_rddst_inside_its_dummy_clock_and_its_word() {
        for before in [0u32, 1, 12] {
            let dev = build(&[]);
            let p = pins(&dev);
            drive(&p.cs, Level::Low);
            send(&dev, SLPOUT, &[]);
            send(&dev, RDDST, &[]);
            let head = clock_bits(&dev, &p, before);

            let bytes = saved(&dev);
            let other = build(&[]);
            restore(&other, &bytes);
            assert_eq!(state(&other), state(&dev));
            assert_eq!(saved(&other), bytes);

            let q = pins(&other);
            let rest = 33 + 8 - before;
            let a = clock_bits(&dev, &p, rest);
            assert_eq!(clock_bits(&other, &q, rest), a);
            let whole = (head << rest) | a;
            assert_eq!(whole, (1 << 40) | (0x0063_0000u64 << 8) | 0xff);
        }
    }

    #[test]
    fn a_chunk_this_model_did_not_write_is_refused() {
        // A chunk of the right shape whose frame memory is the wrong size.
        let mut shape = MachineShape::new();
        shape.add_device("tft", ILI9488_CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w
                .chunk("tft", ILI9488_CLASS.name, ILI9488_CLASS.version)
                .unwrap();
            chunk.write_bytes(&[0u8; 12]).unwrap();
            for _ in 0..64 {
                chunk.write_u8(0).unwrap();
            }
        }
        let bytes = w.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load(
                "tft",
                ILI9488_CLASS.name,
                ILI9488_CLASS.version,
                &Migrations::new(),
            )
            .unwrap();
        let dev = build(&[]);
        let before = state(&dev);
        assert!(dev.load(&mut chunk.reader()).is_err());
        assert_eq!(state(&dev), before, "and nothing was changed");
    }
}
