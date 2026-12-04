//! An UltraChip UC81xx-class e-paper timing controller on SPI: image memory
//! the guest fills through a window, and a glass that changes only when a
//! refresh is asked for.
//!
//! An e-paper panel is the third thing a display can be. It is a smart panel
//! like an [`ssd1306`](crate::dev::solomon::ssd1306) — the picture lives in
//! the controller, not in guest memory — but writing image memory changes
//! nothing anyone can see. The glass is bistable and takes a picture only
//! when the **display refresh** command drives a waveform through it, which
//! takes long enough that every driver waits for it. So this device has two
//! pictures, the memory and the glass, and a clock.
//!
//! # Sources, and what this model is not
//!
//! **No data sheet was consulted for this part.** The model is of the
//! protocol a driver for such a panel speaks: the command sequence it issues,
//! the parameters it sends and the answers it checks. The command numbering
//! is that of the UltraChip UC81xx family of e-paper controllers, which is
//! the whole of the evidence for the name, and why the class is called
//! *UC81xx-class* rather than after one part number. Where a behaviour below
//! is a choice of the model rather than something a driver was seen to depend
//! on, it says so.
//!
//! No emulator and no other driver was consulted (`ROADMAP.md` §1).
//!
//! # Compared with the published data sheets, afterwards
//!
//! The model was later read against four UltraChip data sheets:
//!
//! * **UC8151D** — "UC8151d_B0.6", ES specification, rev. 0.6, 7 April 2017;
//! * **UC8176c** — "UC8176c_A0.1", preliminary, rev. 0.1, 1 April 2015;
//! * **UC8179c** — "UC8179c_C0.6", ES specification, rev. 0.6, 26 November
//!   2019 (cited by section below unless another part is named);
//! * **UC8253c** — "UC8253c_A0.61", rev. 0.61, 25 November 2020.
//!
//! The protocol this model speaks is **not the one those four describe**. It
//! shares their command numbering and their framing rules, and differs from
//! them in what several commands carry. The behaviour stays as it is — it is
//! what the panels this model was built against do — and the differences are
//! written down here so nobody "corrects" one from a data sheet.
//!
//! What agrees:
//!
//! * The numbering of `00h` PSR, `01h` PWR, `02h` POF, `03h` PFS, `04h` PON,
//!   `07h` DSLP, `10h` DTM1, `12h` DRF, `15h` dual SPI, `20h` LUTC, `30h`
//!   PLL, `41h` TSE, `50h` CDI, `60h` TCON, `61h` TRES, `65h` GSST, `70h`
//!   REV, `71h` FLG, `82h` VDCS and `E0h` (UC8179c, *Command Table*).
//!   `26h`, `27h` and `29h` are in none of the four tables.
//! * A command is carried out when chip select rises (*Command Table*,
//!   note 3: "Commands are processed on the 'stop' condition of the
//!   interface"), and surplus parameters are ignored (*Host Interfaces*:
//!   "the chip accepts only defined parameters, and ignores undefined
//!   ones").
//! * Bits are taken MSB first on the rising clock edge (*Host Interfaces*),
//!   which is what mode 0 samples on.
//! * `RST_N` is active low, pulled up, and resets the registers to their
//!   defaults when it goes low (*Pin Description*) — the `res` pin's
//!   behaviour and its high starting level.
//! * Bit 0 of the `71h` answer is set when the part is idle: it is `BUSY_N`
//!   (*(36) Get Status*), and this model never reports itself busy through
//!   it.
//! * 800 × 600, the default image memory, is the UC8179c's default `TRES`
//!   (`0320h` × `0258h`, *Command Table* item 33).
//!
//! Where the model and the data sheets differ:
//!
//! * **Framing.** All four parts tell a command from a parameter with a `DC`
//!   pin (4-wire) or a ninth leading bit (3-wire) (*Host Interfaces*). This
//!   model has neither: the first byte after chip select falls is the
//!   command.
//! * **`10h`.** DTM1 is one-bit pixel data straight away, with no format
//!   byte, into a plane of its own (*(9) Data Start Transmission 1*); `13h`,
//!   DTM2, fills a second plane. Here the first byte is a format, pixels may
//!   be two or four bits into four-bit grey memory, and `13h` is unlisted.
//! * **`12h`.** DRF takes no parameters and refreshes the whole display
//!   (*(11) Display Refresh*); a partial refresh is `90h` PTL with `91h` PTIN
//!   (*(40) Partial Window*). Here `12h` carries a byte and a rectangle, and
//!   a `12h` frame without them is ignored.
//! * **`83h`.** Not in any of the four tables, where an unlisted code is
//!   reserved (*Command Table*, note 1). Here it is the data window.
//! * **`70h`.** The first byte answered is `PROD_REV[23:16]` from OTP on the
//!   UC8179c (*(35) Revision*), `LUT_REV` on the UC8151D and UC8176c, and a
//!   reserved `FFh` on the UC8253c; the fixed chip revision comes later in the
//!   read. Here it is the `revision` property and the bytes after it are 0.
//! * **`71h`.** A busy part *clears* bit 0, `BUSY_N`; bit 7 is unused; bits
//!   1 and 2 are `POF` and `PON` (*(36) Get Status*). Here a refresh *sets*
//!   bit 7, bit 0 stays set, and the power bits are not reported.
//! * **`E0h`.** CCSET, the cascade setting: two write-only bits, `TSFIX` and
//!   `CCEN` (*(46) Cascade Setting*). Here it is a byte that reads back.
//! * **The busy pin.** `BUSY_N` is low while busy on all four parts (*Pin
//!   Description*). The `busy` output here defaults to high while busy;
//!   `busy-active-low = true` gives the data sheets' polarity.
//! * **`07h`.** Deep sleep, left only by `RST_N` falling (*(8) Deep Sleep*,
//!   *Deep Sleep Mode*). Here it is configuration with no effect.
//! * **After reset** the data sheets ignore commands for 1 ms once `RST_N`
//!   rises (*Power Management*, item 3). Here the part answers at once.
//!
//! # Framing
//!
//! There is **no data/command line** in this protocol. A frame is everything
//! between chip select falling and rising: its first byte is the command and
//! the rest are that command's parameters. A command takes effect when chip
//! select rises, except pixel data, which lands in image memory as it
//! arrives.
//!
//! A read is the same frame with the master clocking dummy bytes after the
//! command; the answer is what comes back during those bytes. Nothing in a
//! frame says whether it is a read or a write, so the model does not guess:
//! every frame both answers and stores. That matters for one register — see
//! `E0h` below.
//!
//! Bytes are taken MSB first in SPI mode 0. The clock phase is an assumption
//! of the model and is visible only on a wired link.
//!
//! # Commands
//!
//! | Code | Parameters | What the model does |
//! | --- | --- | --- |
//! | `02h` | — | power off: clears [`Uc81xx::powered`]. Storage only |
//! | `04h` | — | power on: sets it. Storage only |
//! | `10h` | format, then pixels | pixel data into the window of image memory |
//! | `12h` | one byte, then `x y w h` | display refresh: that rectangle of image memory goes to the glass |
//! | `70h` | *read* | revision: the first byte answered is the `revision` property |
//! | `71h` | *read* | status flags: see below |
//! | `83h` | `x y w h` | the data window |
//! | `E0h` | one byte | one byte of storage, answered back on a read |
//! | `00h` `01h` `03h` `07h` `15h` `20h` `26h` `27h` `29h` `30h` `41h` `50h` `60h` `61h` `65h` `82h` | any | configuration (panel and power settings, waveform tables, VCOM, PLL, resolution): accepted, parameters discarded |
//! | anything else | any | ignored and counted ([`Uc81xx::unlisted_commands`]) |
//!
//! Every `x`, `y`, `w` and `h` is a big-endian 16-bit value, in the
//! controller's own orientation.
//!
//! * **`83h`, the data window.** Four values, eight bytes; a shorter frame is
//!   ignored. The window is where the next `10h` writes.
//! * **`10h`, pixel data.** The first parameter is the pixel format: `0` is
//!   one bit a pixel, `1` is two, `3` is four; any other value makes the
//!   frame an unlisted command and its bytes are dropped. Pixels are packed
//!   most significant bits first and fill the window left to right, top to
//!   bottom, starting again at its first pixel with every frame. Pixels past
//!   the end of the window, and pixels of a window that hangs over the edge of
//!   image memory, are dropped. Image memory holds a four-bit grey level per
//!   pixel whatever the format: a narrower pixel is scaled to it, so the
//!   one-bit `1` and the four-bit `Fh` are the same white.
//! * **`12h`, display refresh.** One leading byte the model does not
//!   interpret, then the rectangle: nine parameter bytes, and a shorter frame
//!   is ignored. The rectangle is clipped to image memory.
//! * **`E0h`.** A driver writes a value here when it initialises the panel
//!   and reads it back later to find out whether the panel still holds its
//!   initialisation. The model keeps the byte. Because a frame is both a read
//!   and a write (above), a read that clocks a dummy byte **replaces the
//!   stored value with the dummy** after answering with the old one. That is
//!   a limit of the model, written down rather than papered over.
//! * **The configuration block** has no effect on the image. In particular the
//!   resolution a driver sends with `61h` is not checked against the
//!   `width` and `height` properties.
//!
//! # The refresh, the status flags and `BUSY`
//!
//! `12h` latches its rectangle onto the glass **at the command**: the picture
//! a host sees changes then, and
//! [`Panel::generation`] counts it.
//! The controller is then *busy* for `refresh-ticks` ticks of the device's
//! clock. The waveform itself — the flashing a real panel does on the way to
//! the new picture — is not modelled, so the picture arrives up to one
//! refresh early; what is modelled is that the driver has to wait.
//!
//! While busy:
//!
//! * `71h` answers with bit 7 set. A driver waiting for a refresh polls until
//!   it clears.
//! * the `busy` output is asserted — high, or low with `busy-active-low`. No
//!   driver was seen to use a `BUSY` pin on this protocol; the output is the
//!   same condition as the flag, offered as a wire, and its polarity is a
//!   property because it was not established.
//!
//! Bit 0 of the `71h` answer is always set: a driver polls for it after
//! power-on and at other points where this model has nothing to wait for.
//! A refresh asked for while one is running latches its rectangle and starts
//! the wait again. A reset ends the wait.
//!
//! `refresh-ticks = 0`, the default, makes a refresh instant. The device is
//! then not a runnable and needs no `clock`; with any other value it needs
//! one, and counts the wait on it.
//!
//! # Geometry
//!
//! `width` × `height` is the controller's image memory, in its own
//! orientation — what a driver sends as the resolution. What a host is shown
//! is a **view** of the glass: the rectangle `view-x`, `view-y`,
//! `view-width`, `view-height` of it, turned clockwise by `rotate` degrees.
//! Both are board facts no command can see. A panel mounted on its side wants
//! `rotate`; a glass smaller than the controller's memory, or one only part
//! of which faces the user, wants the view.
//!
//! The picture is handed out as grey intensities, `00h` for level 0 and `FFh`
//! for level 15; `dev/` names no colour (`host::display`). The glass starts
//! white.
//!
//! # Reset
//!
//! The `res` input is active low and acts on its falling edge. It returns the
//! window, the `E0h` byte, the power flag and any frame in progress to their
//! power-on values and ends a refresh. **Image memory and the glass are
//! kept**: the glass because a bistable panel holds its picture with no power
//! at all, image memory as a choice of the model, there being no data sheet
//! to say otherwise.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{
    BitOrder, ChipSelect, Format, MAX_CHIP_SELECTS, Mode, SlavePins, SpiSlave, buses as spi_buses,
    pin as spi_pin,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "ultrachip.uc81xx";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// Power off.
pub const CMD_POWER_OFF: u8 = 0x02;
/// Power on.
pub const CMD_POWER_ON: u8 = 0x04;
/// Pixel data for the window: a format byte, then the pixels.
pub const CMD_DATA: u8 = 0x10;
/// Display refresh: one byte, then the rectangle to put on the glass.
pub const CMD_REFRESH: u8 = 0x12;
/// Read the revision.
pub const CMD_REVISION: u8 = 0x70;
/// Read the status flags.
pub const CMD_FLAGS: u8 = 0x71;
/// Set the data window.
pub const CMD_WINDOW: u8 = 0x83;
/// One byte of storage a driver writes and reads back.
pub const CMD_SCRATCH: u8 = 0xe0;

/// The configuration commands: accepted, with no effect on the image.
const CONFIGURATION: [u8; 16] = [
    0x00, 0x01, 0x03, 0x07, 0x15, 0x20, 0x26, 0x27, 0x29, 0x30, 0x41, 0x50, 0x60, 0x61, 0x65, 0x82,
];

/// [`CMD_DATA`]'s format byte for one bit a pixel.
pub const FORMAT_1BPP: u8 = 0;
/// For two bits a pixel.
pub const FORMAT_2BPP: u8 = 1;
/// For four bits a pixel.
pub const FORMAT_4BPP: u8 = 3;

/// Bit 0 of the status flags: always set in this model.
pub const FLAG_READY: u8 = 1 << 0;
/// Bit 7 of the status flags: a refresh is running.
pub const FLAG_REFRESHING: u8 = 1 << 7;

/// White, as a four-bit grey level. Black is 0.
pub const WHITE: u8 = 0x0f;

/// The default image memory. No data sheet gives this part a size, so the
/// default is only a size: a board states its own.
pub const DEFAULT_WIDTH: u64 = 800;
/// Ditto.
pub const DEFAULT_HEIGHT: u64 = 600;
/// The largest image memory the model allocates, each way.
pub const MAX_SIDE: u64 = 2048;

/// The default answer to [`CMD_REVISION`]: a driver was seen to take the
/// panel as present when the low three bits read 3. Not a data sheet value.
pub const DEFAULT_REVISION: u64 = 0x03;

/// How many parameter bytes are kept: [`CMD_REFRESH`] takes the most.
const ARGS: usize = 9;

/// The pin names a machine description wires, beyond the bus's own.
pub mod pin {
    /// The reset input. Active low.
    pub const RES: &str = "res";
    /// The busy output: asserted while a refresh runs.
    pub const BUSY: &str = "busy";

    /// Wire line for [`RES`]. Numbered past the bus front end's lines.
    pub const RES_LINE: u32 = 16;
}

/// How far the glass is turned, clockwise, between the controller's
/// orientation and what a viewer sees.
///
/// A board fact: which edge of the glass the controller's first line is on
/// is decided by whoever mounted the panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Rotate {
    /// The controller's orientation is the viewer's.
    #[default]
    R0,
    /// A quarter turn clockwise: the controller's X runs down the screen.
    R90,
    /// Upside down.
    R180,
    /// A quarter turn anticlockwise: the controller's Y runs down the screen.
    R270,
}

impl Rotate {
    /// From the `rotate` property's degrees.
    #[must_use]
    pub const fn from_degrees(degrees: u64) -> Option<Rotate> {
        match degrees {
            0 => Some(Rotate::R0),
            90 => Some(Rotate::R90),
            180 => Some(Rotate::R180),
            270 => Some(Rotate::R270),
            _ => None,
        }
    }

    /// Whether the picture's width is the view's height.
    const fn swaps(self) -> bool {
        matches!(self, Rotate::R90 | Rotate::R270)
    }
}

/// The part of the glass a host is shown, in the controller's orientation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct View {
    x: u32,
    y: u32,
    width: u32,
    height: u32,
    rotate: Rotate,
}

impl View {
    /// The picture's size, as a viewer sees it.
    const fn size(&self) -> (u32, u32) {
        if self.rotate.swaps() {
            (self.height, self.width)
        } else {
            (self.width, self.height)
        }
    }

    /// Which pixel of image memory the picture's `(x, y)` is.
    const fn native(&self, x: u32, y: u32) -> (u32, u32) {
        let (vx, vy) = match self.rotate {
            Rotate::R0 => (x, y),
            Rotate::R90 => (y, self.height - 1 - x),
            Rotate::R180 => (self.width - 1 - x, self.height - 1 - y),
            Rotate::R270 => (self.width - 1 - y, x),
        };
        (self.x + vx, self.y + vy)
    }
}

/// Everything the guest can see or change.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// Image memory: one four-bit grey level per pixel, row by row.
    ram: Vec<u8>,
    /// The glass: image memory as of the last refresh of each pixel.
    shown: Vec<u8>,
    /// How many times the glass has been able to change.
    generation: u64,
    /// The data window `(x, y, w, h)`.
    window: (u16, u16, u16, u16),
    /// The [`CMD_SCRATCH`] byte.
    scratch: u8,
    /// Between power on and power off.
    powered: bool,
    /// Device-clock ticks of the running refresh still to go; 0 is idle.
    busy_left: u64,
    /// The command of the frame in progress.
    cmd: Option<u8>,
    /// Its first parameter bytes.
    args: [u8; ARGS],
    /// How many bytes followed the command so far, saturating.
    count: u32,
    /// Bits a pixel of the [`CMD_DATA`] frame in progress; 0 before its format
    /// byte and for a format the model does not know.
    bpp: u8,
    /// The next pixel of the window that frame writes.
    pixel: u64,
    /// The `res` pin. Low resets.
    ///
    /// It starts **high**, not at the low level a fresh net idles at: a board
    /// that does not wire the pin must not hold the part in reset.
    res: Level,
    /// How many frames named a command the model does not list.
    unlisted: u32,
}

/// Everything both halves of the device reach.
struct Shared {
    state: Mutex<State>,
    /// Image memory across.
    width: u32,
    /// Image memory down.
    height: u32,
    view: View,
    /// What [`CMD_REVISION`] answers.
    revision: u8,
    /// How long a refresh keeps the part busy, in device-clock ticks.
    refresh_ticks: u64,
    /// Whether `busy` is low while busy.
    busy_active_low: bool,
    /// The `busy` output, once wired.
    busy: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // The two pictures are the bulk of the state and never what the
        // reader of a failing test wants first.
        f.debug_struct("Shared")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("view", &self.view)
            .finish_non_exhaustive()
    }
}

/// The e-paper controller as a device.
#[derive(Debug)]
pub struct Uc81xx {
    shared: Arc<Shared>,
    /// The SPI bit-level front end, for a wired link.
    pins: Arc<SlavePins>,
    /// The `res` pins handed out by [`Device::sink`], kept alive because a net
    /// refers to its sinks weakly.
    control: Mutex<Vec<Arc<ResetSink>>>,
}

impl Uc81xx {
    /// Validate `props` and build the controller.
    ///
    /// Properties:
    ///
    /// * `width`, `height` — image memory, in the controller's orientation.
    ///   800 × 600 by default.
    /// * `view-x`, `view-y`, `view-width`, `view-height` — the rectangle of
    ///   it a host is shown. The whole of it by default.
    /// * `rotate` — how far that view is turned clockwise for the viewer:
    ///   0 (the default), 90, 180 or 270.
    /// * `refresh-ticks` — how long a refresh keeps the part busy, in ticks
    ///   of the device's clock. 0, the default, is instant and needs no
    ///   clock.
    /// * `busy-active-low` — the `busy` output is low while busy. Off by
    ///   default.
    /// * `revision` — the byte the revision read answers. 3 by default.
    /// * `bus`, `cs` — the named SPI bus and chip select.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or out-of-range property;
    /// [`Error::Config`] for a `rotate` that is not a quarter turn or a view
    /// that does not fit in image memory.
    pub fn new(props: &Props) -> Result<Uc81xx> {
        let mut r = props.reader();
        let width = r.or_range("width", DEFAULT_WIDTH, 1..=MAX_SIDE)?;
        let height = r.or_range("height", DEFAULT_HEIGHT, 1..=MAX_SIDE)?;
        let view_x = r.or_range("view-x", 0u64, 0..=MAX_SIDE)?;
        let view_y = r.or_range("view-y", 0u64, 0..=MAX_SIDE)?;
        let view_width: Option<u64> = r.optional("view-width")?;
        let view_height: Option<u64> = r.optional("view-height")?;
        let degrees: u64 = r.or("rotate", 0)?;
        let refresh_ticks: u64 = r.or("refresh-ticks", 0)?;
        let busy_active_low = r.or("busy-active-low", false)?;
        let revision = r.or_range("revision", DEFAULT_REVISION, 0..=0xff)? as u8;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs = r.or_range("cs", 0u64, 0..=MAX_CHIP_SELECTS as u64 - 1)?;
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        let rotate = Rotate::from_degrees(degrees).ok_or_else(|| {
            bad(alloc::format!(
                "`rotate` is {degrees}; a panel is mounted at 0, 90, 180 or 270 degrees"
            ))
        })?;
        let view_width = view_width.unwrap_or(width.saturating_sub(view_x));
        let view_height = view_height.unwrap_or(height.saturating_sub(view_y));
        if view_width == 0
            || view_height == 0
            // Checked: `view-width` and `view-height` are unbounded `u64`s
            // from a description, and a wrapping sum would let a huge one
            // through (or panic in a debug build).
            || view_x.checked_add(view_width).is_none_or(|end| end > width)
            || view_y.checked_add(view_height).is_none_or(|end| end > height)
        {
            return Err(bad(alloc::format!(
                "the view is {view_width}x{view_height} at ({view_x}, {view_y}), which is not a \
                 part of the {width}x{height} image memory"
            )));
        }

        let pixels = (width * height) as usize;
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    ram: alloc::vec![WHITE; pixels],
                    shown: alloc::vec![WHITE; pixels],
                    generation: 0,
                    window: (0, 0, width as u16, height as u16),
                    scratch: 0,
                    powered: false,
                    busy_left: 0,
                    cmd: None,
                    args: [0; ARGS],
                    count: 0,
                    bpp: 0,
                    pixel: 0,
                    res: Level::High,
                    unlisted: 0,
                },
            ),
            width: width as u32,
            height: height as u32,
            view: View {
                x: view_x as u32,
                y: view_y as u32,
                width: view_width as u32,
                height: view_height as u32,
                rotate,
            },
            revision,
            refresh_ticks,
            busy_active_low,
            busy: Mutex::with_rank(LockRank::LEAF, None),
        });
        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));

        // Opening a bus is allocation into this build's own host-object table
        // and the SPI bus wants its slaves at construction, as every SPI
        // panel here does it: a controller only reaches them when the guest
        // drives a transfer.
        if let Some(name) = bus_name {
            let bus = spi_buses::attach(props, &name)?;
            bus.attach(
                ChipSelect(cs as u8),
                Arc::clone(&shared) as Arc<dyn SpiSlave>,
            )?;
        }

        Ok(Uc81xx {
            shared,
            pins,
            control: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        })
    }

    /// Image memory, in pixels: `(width, height)` in the controller's
    /// orientation.
    #[must_use]
    pub fn size(&self) -> (u32, u32) {
        (self.shared.width, self.shared.height)
    }

    /// The data window `(x, y, w, h)`, as last set.
    #[must_use]
    pub fn window(&self) -> (u16, u16, u16, u16) {
        self.shared.state.lock().window
    }

    /// Whether the last power command was power on.
    #[must_use]
    pub fn powered(&self) -> bool {
        self.shared.state.lock().powered
    }

    /// Whether a refresh is running.
    #[must_use]
    pub fn refreshing(&self) -> bool {
        self.shared.state.lock().busy_left != 0
    }

    /// One pixel of image memory, as a grey level `0..=15`, in the
    /// controller's orientation.
    #[must_use]
    pub fn memory_pixel(&self, x: u32, y: u32) -> Option<u8> {
        let at = self.shared.index(x, y)?;
        self.shared.state.lock().ram.get(at).copied()
    }

    /// One pixel of the glass, on the same terms.
    #[must_use]
    pub fn glass_pixel(&self, x: u32, y: u32) -> Option<u8> {
        let at = self.shared.index(x, y)?;
        self.shared.state.lock().shown.get(at).copied()
    }

    /// How many frames named a command the model does not list.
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

    /// This part as a picture.
    #[must_use]
    pub fn panel(&self) -> Arc<dyn Panel> {
        Arc::clone(&self.shared) as Arc<dyn Panel>
    }

    /// The part's SPI pins, for a controller that drives them directly.
    #[must_use]
    pub fn pins(&self) -> &Arc<SlavePins> {
        &self.pins
    }

    /// Move the device's clock on by `ticks`, ending a refresh that is due.
    fn advance(&self, ticks: u64) {
        let ended = {
            let mut state = self.shared.state.lock();
            if state.busy_left == 0 {
                false
            } else {
                state.busy_left = state.busy_left.saturating_sub(ticks);
                state.busy_left == 0
            }
        };
        if ended {
            self.shared.drive_busy();
        }
    }
}

impl Shared {
    /// Where `(x, y)` is in either picture.
    fn index(&self, x: u32, y: u32) -> Option<usize> {
        (x < self.width && y < self.height).then(|| y as usize * self.width as usize + x as usize)
    }

    /// Put `busy` where the state says. Never called with the state lock
    /// held.
    fn drive_busy(&self) {
        let busy = self.state.lock().busy_left != 0;
        // Bind first: the guard must be gone before the wire reaches its sink.
        let out = self.busy.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(busy != self.busy_active_low));
        }
    }

    /// What byte `n` after the command (counted from 1) answers.
    fn answer(&self, state: &State, cmd: u8, n: u32) -> u8 {
        match (cmd, n) {
            (CMD_REVISION, 1) => self.revision,
            (CMD_FLAGS, 1) => {
                if state.busy_left != 0 {
                    FLAG_READY | FLAG_REFRESHING
                } else {
                    FLAG_READY
                }
            }
            (CMD_SCRATCH, 1) => state.scratch,
            _ => 0x00,
        }
    }

    /// What MISO carries during the next byte of the frame in progress.
    fn next_out(&self, state: &State) -> u8 {
        match state.cmd {
            Some(cmd) => self.answer(state, cmd, state.count.saturating_add(1)),
            // The command byte itself: nothing has been asked yet.
            None => 0x00,
        }
    }

    /// One byte of a frame.
    fn byte(&self, state: &mut State, byte: u8) {
        let Some(cmd) = state.cmd else {
            state.cmd = Some(byte);
            state.args = [0; ARGS];
            state.count = 0;
            state.bpp = 0;
            state.pixel = 0;
            return;
        };
        let at = state.count as usize;
        if at < ARGS {
            state.args[at] = byte;
        }
        state.count = state.count.saturating_add(1);
        if cmd == CMD_DATA {
            if at == 0 {
                state.bpp = match byte {
                    FORMAT_1BPP => 1,
                    FORMAT_2BPP => 2,
                    FORMAT_4BPP => 4,
                    _ => 0,
                };
            } else if state.bpp != 0 {
                self.pixels(state, byte);
            }
        }
    }

    /// One byte of pixel data into the window, most significant bits first.
    fn pixels(&self, state: &mut State, byte: u8) {
        let bpp = u32::from(state.bpp);
        let per_byte = 8 / bpp;
        let max = (1u32 << bpp) - 1;
        let (wx, wy, ww, wh) = state.window;
        let (ww, wh) = (u64::from(ww), u64::from(wh));
        for k in 0..per_byte {
            let i = state.pixel + u64::from(k);
            if i >= ww * wh {
                break;
            }
            let value = (u32::from(byte) >> (8 - bpp * (k + 1))) & max;
            let x = u32::from(wx) + (i % ww) as u32;
            let y = u32::from(wy) + (i / ww) as u32;
            if let Some(at) = self.index(x, y) {
                state.ram[at] = (value * u32::from(WHITE) / max) as u8;
            }
        }
        state.pixel = state.pixel.saturating_add(u64::from(per_byte));
    }

    /// Chip select rose: carry out the frame. Returns whether `busy` may have
    /// changed.
    fn commit(&self, state: &mut State) -> bool {
        let Some(cmd) = state.cmd.take() else {
            return false;
        };
        let args = state.args;
        let count = state.count;
        let be16 = |i: usize| u16::from_be_bytes([args[i], args[i + 1]]);
        match cmd {
            CMD_POWER_OFF => state.powered = false,
            CMD_POWER_ON => state.powered = true,
            CMD_WINDOW if count >= 8 => {
                state.window = (be16(0), be16(2), be16(4), be16(6));
            }
            CMD_REFRESH if count >= 9 => {
                self.refresh(state, be16(1), be16(3), be16(5), be16(7));
                state.busy_left = self.refresh_ticks;
                return true;
            }
            CMD_SCRATCH if count >= 1 => state.scratch = args[0],
            // A format the model does not know.
            CMD_DATA if count >= 1 && state.bpp == 0 => {
                state.unlisted = state.unlisted.saturating_add(1);
            }
            // Too short to act on, or already acted on a byte at a time, or
            // a read.
            CMD_WINDOW | CMD_REFRESH | CMD_SCRATCH | CMD_DATA | CMD_REVISION | CMD_FLAGS => {}
            _ if CONFIGURATION.contains(&cmd) => {}
            _ => state.unlisted = state.unlisted.saturating_add(1),
        }
        false
    }

    /// Put a rectangle of image memory on the glass.
    fn refresh(&self, state: &mut State, x: u16, y: u16, w: u16, h: u16) {
        let (x, y) = (u32::from(x), u32::from(y));
        let x_end = (x + u32::from(w)).min(self.width);
        let y_end = (y + u32::from(h)).min(self.height);
        if x < x_end {
            let width = self.width as usize;
            for row in y..y_end {
                let from = row as usize * width + x as usize;
                let to = row as usize * width + x_end as usize;
                let State { ram, shown, .. } = state;
                shown[from..to].copy_from_slice(&ram[from..to]);
            }
        }
        // Counted even when nothing moved: a refresh is the one moment the
        // glass *can* change, and comparing the two pictures to find out
        // whether it did would cost more than a host redrawing once.
        state.generation = state.generation.wrapping_add(1);
    }

    /// The `res` pin, or a board reset: everything but the two pictures.
    fn hardware_reset(&self, state: &mut State) {
        state.window = (0, 0, self.width as u16, self.height as u16);
        state.scratch = 0;
        state.powered = false;
        state.busy_left = 0;
        state.cmd = None;
        state.args = [0; ARGS];
        state.count = 0;
        state.bpp = 0;
        state.pixel = 0;
    }
}

// ---------------------------------------------------------------------------
// The picture
// ---------------------------------------------------------------------------

impl Panel for Shared {
    fn geometry(&self) -> (u32, u32) {
        self.view.size()
    }

    fn generation(&self) -> u64 {
        self.state.lock().generation
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        let (width, height) = self.view.size();
        if y >= height {
            return;
        }
        let state = self.state.lock();
        for (x, out) in dst.iter_mut().take(width as usize).enumerate() {
            let (nx, ny) = self.view.native(x as u32, y);
            let level = self
                .index(nx, ny)
                .and_then(|at| state.shown.get(at).copied())
                .unwrap_or(WHITE);
            // Sixteen levels onto 0..=255 exactly: 15 × 17 = 255.
            let v = level * 17;
            *out = [v, v, v];
        }
    }
}

// ---------------------------------------------------------------------------
// The SPI face
// ---------------------------------------------------------------------------

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        Format::new(Mode::Mode0, 8, BitOrder::MsbFirst)
    }

    fn select(&self, selected: bool) {
        let busy = {
            let mut state = self.state.lock();
            if selected {
                // A frame starts at its command, whatever came before.
                state.cmd = None;
                false
            } else {
                self.commit(&mut state)
            }
        };
        if busy {
            self.drive_busy();
        }
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let mut state = self.state.lock();
        // Full duplex: the answer is fixed before this byte lands.
        let out = self.next_out(&state);
        self.byte(&mut state, (mosi & 0xff) as u8);
        u32::from(out)
    }

    fn peek(&self) -> u32 {
        let state = self.state.lock();
        u32::from(self.next_out(&state))
    }
}

// ---------------------------------------------------------------------------
// The reset pin
// ---------------------------------------------------------------------------

/// The `res` input.
struct ResetSink {
    shared: Arc<Shared>,
}

impl fmt::Debug for ResetSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ResetSink").finish_non_exhaustive()
    }
}

impl WireSink for ResetSink {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let reset = {
            let mut state = self.shared.state.lock();
            let was = state.res;
            state.res = level;
            // On the falling edge, which is when a board's power-on circuit
            // and a driver's GPIO pulse both do it.
            let falling = was.is_high() && level.is_low();
            if falling {
                self.shared.hardware_reset(&mut state);
            }
            falling
        };
        if reset {
            self.shared.drive_busy();
        }
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Uc81xx {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: the SPI bus wants its slaves earlier, for the
        // reason `new` gives, and `busy` is driven once it is wired
        // (`announce`).
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.shared.state.lock();
            self.shared.hardware_reset(&mut state);
        }
        self.pins.reset();
        self.shared.drive_busy();
    }

    fn is_runnable(&self) -> bool {
        // Only to time a refresh. An instant one needs no clock.
        self.shared.refresh_ticks != 0
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.advance(budget.ticks);
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        {
            let state = self.shared.state.lock();
            // Both pictures are architectural state: neither has a RAM
            // device to be saved with (`crate::dev::lcd::panel`), and the
            // glass is not derivable from image memory — it is image memory
            // as of a refresh that may be long past.
            w.write_bytes(&state.ram)?;
            w.write_bytes(&state.shown)?;
            w.write_u64(state.generation)?;
            w.write_u16(state.window.0)?;
            w.write_u16(state.window.1)?;
            w.write_u16(state.window.2)?;
            w.write_u16(state.window.3)?;
            w.write_u8(state.scratch)?;
            w.write_bool(state.powered)?;
            w.write_u64(state.busy_left)?;
            // The frame in progress, so a snapshot taken part-way through a
            // picture resumes at the pixel it stopped at.
            w.write_bool(state.cmd.is_some())?;
            w.write_u8(state.cmd.unwrap_or(0))?;
            w.write_bytes(&state.args)?;
            w.write_u32(state.count)?;
            w.write_u8(state.bpp)?;
            w.write_u64(state.pixel)?;
            w.write_u32(state.unlisted)?;
        }
        let (rx, tx, count, selected, sck, mosi, loaded) = self.pins.snapshot();
        w.write_u32(rx)?;
        w.write_u32(tx)?;
        w.write_u8(count)?;
        w.write_bool(selected)?;
        w.write_bool(sck)?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)
        // `res` is not saved: it is a level another device drives, and that
        // device restores its own state and drives it again.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let pixels = self.shared.width as usize * self.shared.height as usize;
        // A snapshot is untrusted: a level is four bits whatever the byte
        // says.
        let picture = |bytes: &[u8]| -> Result<Vec<u8>> {
            if bytes.len() != pixels {
                return Err(Error::State(String::from(
                    "a UC81xx snapshot with a different image memory",
                )));
            }
            Ok(bytes.iter().map(|level| level & WHITE).collect())
        };
        let ram = picture(r.read_bytes()?)?;
        let shown = picture(r.read_bytes()?)?;
        let generation = r.read_u64()?;
        let window = (r.read_u16()?, r.read_u16()?, r.read_u16()?, r.read_u16()?);
        let scratch = r.read_u8()?;
        let powered = r.read_bool()?;
        let busy_left = r.read_u64()?;
        // Both fields are always written, so both are always read.
        let has_cmd = r.read_bool()?;
        let cmd = r.read_u8()?;
        let mut args = [0u8; ARGS];
        let saved_args = r.read_bytes()?;
        if saved_args.len() != ARGS {
            return Err(Error::State(String::from(
                "a UC81xx snapshot with a different parameter buffer",
            )));
        }
        args.copy_from_slice(saved_args);
        let count = r.read_u32()?;
        let bpp = match r.read_u8()? {
            bpp @ (1 | 2 | 4) => bpp,
            _ => 0,
        };
        let pixel = r.read_u64()?;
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
            state.ram = ram;
            state.shown = shown;
            state.generation = generation;
            state.window = window;
            state.scratch = scratch;
            state.powered = powered;
            state.busy_left = busy_left;
            state.cmd = has_cmd.then_some(cmd);
            state.args = args;
            state.count = count;
            state.bpp = bpp;
            state.pixel = pixel;
            state.unlisted = unlisted;
        }
        self.pins.restore(pins);
        self.shared.drive_busy();
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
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
            pin::RES => {
                let sink = Arc::new(ResetSink {
                    shared: Arc::clone(&self.shared),
                });
                // Kept, because a net refers to its sinks weakly.
                self.control.lock().push(Arc::clone(&sink));
                Some(SinkPin {
                    sink: sink as Arc<dyn WireSink>,
                    line: pin::RES_LINE,
                })
            }
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            spi_pin::MISO_NAME => self.pins.connect_miso(source),
            pin::BUSY => *self.shared.busy.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: alloc::format!(
                        "an e-paper controller drives two pins, `{}` and `{}`",
                        spi_pin::MISO_NAME,
                        pin::BUSY
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        match port {
            spi_pin::MISO_NAME => self.pins.publish_miso(),
            pin::BUSY => self.shared.drive_busy(),
            _ => {}
        }
    }
}

impl Instance for Uc81xx {}

/// The `ultrachip.uc81xx` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an UltraChip UC81xx-class SPI e-paper controller: windowed grey image memory, and \
              a glass that takes it on a timed refresh",
    properties: &[
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "image memory across, in the controller's orientation (default 800)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "image memory down (default 600)",
        },
        PropertySpec {
            name: "view-x",
            kind: ValueKind::Uint,
            required: false,
            summary: "the first column of image memory a host is shown (default 0)",
        },
        PropertySpec {
            name: "view-y",
            kind: ValueKind::Uint,
            required: false,
            summary: "the first row of image memory a host is shown (default 0)",
        },
        PropertySpec {
            name: "view-width",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many columns a host is shown (default: the rest)",
        },
        PropertySpec {
            name: "view-height",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many rows a host is shown (default: the rest)",
        },
        PropertySpec {
            name: "rotate",
            kind: ValueKind::Uint,
            required: false,
            summary: "degrees clockwise the view is turned for the viewer: 0 (default), 90, 180, 270",
        },
        PropertySpec {
            name: "refresh-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "device-clock ticks a refresh keeps the part busy (default 0: instant, no clock)",
        },
        PropertySpec {
            name: "busy-active-low",
            kind: ValueKind::Bool,
            required: false,
            summary: "the `busy` output is low while a refresh runs (default: high)",
        },
        PropertySpec {
            name: "revision",
            kind: ValueKind::Uint,
            required: false,
            summary: "the byte the revision read (70h) answers (default 3)",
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
    construct: |props| Ok(Box::new(Uc81xx::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static UC81XX_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(Uc81xx::new(props)?);
        let panel = device.panel();
        Ok(Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Uc81xx::new(props)?)))
}

/// What the validator should know about `ultrachip.uc81xx`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, MAX_SIDE))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, MAX_SIDE))
        .prop(PropSchema::new("view-x", ValueKind::Uint).range(0, MAX_SIDE))
        .prop(PropSchema::new("view-y", ValueKind::Uint).range(0, MAX_SIDE))
        .prop(PropSchema::new("view-width", ValueKind::Uint).range(1, MAX_SIDE))
        .prop(PropSchema::new("view-height", ValueKind::Uint).range(1, MAX_SIDE))
        .prop(PropSchema::new("rotate", ValueKind::Uint).range(0, 270))
        .prop(PropSchema::new("refresh-ticks", ValueKind::Uint))
        .prop(PropSchema::new("busy-active-low", ValueKind::Bool))
        .prop(PropSchema::new("revision", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(spi_pin::CS_NAME, PortDir::In)
        .port(spi_pin::MISO_NAME, PortDir::Out)
        .port(pin::RES, PortDir::In)
        .port(pin::BUSY, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::core::props::Value;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::dev::lcd::panel::read_frame;

    /// A controller built from `props`, panicking on a bad description.
    fn build(props: &[(&str, Value)]) -> Uc81xx {
        let mut p = Props::new();
        for (name, value) in props {
            p.insert(*name, value.clone());
        }
        Uc81xx::new(&p).expect("a valid description")
    }

    /// A small one: 16 × 8 of image memory, shown as it is.
    fn small() -> Uc81xx {
        build(&[("width", Value::from(16u64)), ("height", Value::from(8u64))])
    }

    /// One frame: chip select down, the bytes, chip select up. Returns what
    /// came back, byte for byte.
    fn frame(dev: &Uc81xx, bytes: &[u8]) -> Vec<u8> {
        let slave = dev.spi_slave();
        slave.select(true);
        let back = bytes
            .iter()
            .map(|b| slave.transfer(u32::from(*b)) as u8)
            .collect();
        slave.select(false);
        back
    }

    /// Four big-endian 16-bit values.
    fn rect(x: u16, y: u16, w: u16, h: u16) -> [u8; 8] {
        let [x, y, w, h] = [x, y, w, h].map(u16::to_be_bytes);
        [x[0], x[1], y[0], y[1], w[0], w[1], h[0], h[1]]
    }

    fn window(dev: &Uc81xx, x: u16, y: u16, w: u16, h: u16) {
        let mut f = alloc::vec![CMD_WINDOW];
        f.extend(rect(x, y, w, h));
        frame(dev, &f);
    }

    fn data(dev: &Uc81xx, format: u8, pixels: &[u8]) {
        let mut f = alloc::vec![CMD_DATA, format];
        f.extend(pixels);
        frame(dev, &f);
    }

    fn refresh(dev: &Uc81xx, x: u16, y: u16, w: u16, h: u16) {
        let mut f = alloc::vec![CMD_REFRESH, 0x00];
        f.extend(rect(x, y, w, h));
        frame(dev, &f);
    }

    fn flags(dev: &Uc81xx) -> u8 {
        frame(dev, &[CMD_FLAGS, 0x00])[1]
    }

    fn saved(dev: &Uc81xx) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("epd", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("epd", CLASS.name, CLASS.version).unwrap();
            dev.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    }

    fn restore(dev: &Uc81xx, bytes: &[u8]) -> Result<()> {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("epd", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        dev.load(&mut chunk.reader())
    }

    #[test]
    fn the_glass_starts_white_and_the_window_is_all_of_image_memory() {
        let dev = small();
        assert_eq!(dev.size(), (16, 8));
        assert_eq!(dev.window(), (0, 0, 16, 8));
        assert!(!dev.powered());
        let panel = dev.panel();
        assert_eq!(panel.geometry(), (16, 8));
        assert_eq!(panel.generation(), 0);
        for row in read_frame(&*panel) {
            assert!(row.iter().all(|p| *p == [0xff, 0xff, 0xff]));
        }
    }

    #[test]
    fn pixel_data_fills_the_window_and_the_glass_waits_for_a_refresh() {
        let dev = small();
        window(&dev, 4, 2, 4, 2);
        assert_eq!(dev.window(), (4, 2, 4, 2));
        // Eight four-bit pixels: two rows of the window.
        data(&dev, FORMAT_4BPP, &[0x01, 0x23, 0x45, 0x67]);
        for i in 0..4u32 {
            assert_eq!(dev.memory_pixel(4 + i, 2), Some(i as u8));
            assert_eq!(dev.memory_pixel(4 + i, 3), Some(4 + i as u8));
        }
        assert_eq!(dev.memory_pixel(3, 2), Some(WHITE), "left of the window");
        assert_eq!(dev.memory_pixel(8, 2), Some(WHITE), "right of it");
        assert_eq!(dev.glass_pixel(4, 2), Some(WHITE), "nothing shown yet");
        assert_eq!(dev.panel().generation(), 0);

        refresh(&dev, 0, 0, 16, 8);
        assert_eq!(dev.glass_pixel(5, 2), Some(1));
        assert_eq!(dev.panel().generation(), 1);
        let shown = read_frame(&*dev.panel());
        assert_eq!(shown[2][5], [17, 17, 17]);
        assert_eq!(shown[3][7], [7 * 17, 7 * 17, 7 * 17]);
        assert_eq!(shown[0][0], [0xff, 0xff, 0xff]);
    }

    #[test]
    fn one_and_two_bit_pixels_are_scaled_to_the_same_sixteen_levels() {
        let dev = small();
        window(&dev, 0, 0, 8, 1);
        data(&dev, FORMAT_1BPP, &[0b1010_0101]);
        let row: Vec<u8> = (0..8).map(|x| dev.memory_pixel(x, 0).unwrap()).collect();
        assert_eq!(row, [15, 0, 15, 0, 0, 15, 0, 15], "MSB first");

        window(&dev, 0, 1, 4, 1);
        data(&dev, FORMAT_2BPP, &[0b00_01_10_11]);
        let row: Vec<u8> = (0..4).map(|x| dev.memory_pixel(x, 1).unwrap()).collect();
        assert_eq!(row, [0, 5, 10, 15]);
    }

    #[test]
    fn data_past_the_window_or_off_the_edge_of_memory_is_dropped() {
        let dev = small();
        // A window of two pixels, sent four.
        window(&dev, 0, 0, 2, 1);
        data(&dev, FORMAT_4BPP, &[0x00, 0x00]);
        assert_eq!(dev.memory_pixel(1, 0), Some(0));
        assert_eq!(dev.memory_pixel(2, 0), Some(WHITE), "past the window");
        assert_eq!(dev.memory_pixel(0, 1), Some(WHITE), "no wrap to a next row");

        // A window that hangs two columns over the right edge.
        window(&dev, 14, 4, 4, 2);
        data(&dev, FORMAT_4BPP, &[0x12, 0x34, 0x56, 0x78]);
        assert_eq!(dev.memory_pixel(14, 4), Some(1));
        assert_eq!(dev.memory_pixel(15, 4), Some(2));
        assert_eq!(dev.memory_pixel(0, 5), Some(WHITE), "not carried round");
        assert_eq!(dev.memory_pixel(14, 5), Some(5), "the next row lines up");
    }

    #[test]
    fn each_data_frame_starts_again_at_the_first_pixel_of_the_window() {
        let dev = small();
        window(&dev, 0, 0, 4, 1);
        data(&dev, FORMAT_4BPP, &[0x12]);
        data(&dev, FORMAT_4BPP, &[0x34]);
        assert_eq!(dev.memory_pixel(0, 0), Some(3));
        assert_eq!(dev.memory_pixel(1, 0), Some(4));
        assert_eq!(dev.memory_pixel(2, 0), Some(WHITE));
    }

    #[test]
    fn a_refresh_puts_only_its_rectangle_on_the_glass() {
        let dev = small();
        data(&dev, FORMAT_4BPP, &[0x00; 64]);
        refresh(&dev, 2, 1, 3, 2);
        for y in 0..8 {
            for x in 0..16 {
                let inside = (2..5).contains(&x) && (1..3).contains(&y);
                let want = if inside { 0 } else { WHITE };
                assert_eq!(dev.glass_pixel(x, y), Some(want), "({x}, {y})");
            }
        }
        // One that hangs over the edge is clipped rather than refused.
        refresh(&dev, 12, 6, 100, 100);
        assert_eq!(dev.glass_pixel(15, 7), Some(0));
        assert_eq!(dev.glass_pixel(11, 7), Some(WHITE));
    }

    #[test]
    fn a_window_or_a_refresh_with_too_few_parameters_is_ignored() {
        let dev = small();
        frame(&dev, &[CMD_WINDOW, 0, 1, 0, 1, 0, 1, 0]);
        assert_eq!(dev.window(), (0, 0, 16, 8));
        data(&dev, FORMAT_4BPP, &[0x00]);
        frame(&dev, &[CMD_REFRESH, 0, 0, 0, 0, 0, 0, 16, 0]);
        assert_eq!(dev.glass_pixel(0, 0), Some(WHITE));
        assert_eq!(dev.panel().generation(), 0);
        assert_eq!(dev.unlisted_commands(), 0, "short, not unknown");
    }

    #[test]
    fn a_refresh_keeps_the_part_busy_for_its_ticks_and_the_flags_say_so() {
        let dev = build(&[
            ("width", Value::from(16u64)),
            ("height", Value::from(8u64)),
            ("refresh-ticks", Value::from(100u64)),
        ]);
        assert!(dev.is_runnable(), "it needs a clock to count on");
        assert_eq!(flags(&dev), FLAG_READY);
        data(&dev, FORMAT_4BPP, &[0x00]);
        refresh(&dev, 0, 0, 16, 8);
        assert_eq!(dev.glass_pixel(0, 0), Some(0), "latched at the command");
        assert!(dev.refreshing());
        assert_eq!(flags(&dev), FLAG_READY | FLAG_REFRESHING);

        assert_eq!(dev.run(Budget::of(99)), Consumed::new(99));
        assert_eq!(flags(&dev), FLAG_READY | FLAG_REFRESHING);
        dev.run(Budget::of(1));
        assert!(!dev.refreshing());
        assert_eq!(flags(&dev), FLAG_READY);

        // A second refresh during the first starts the wait again.
        refresh(&dev, 0, 0, 1, 1);
        dev.run(Budget::of(60));
        refresh(&dev, 0, 0, 1, 1);
        dev.run(Budget::of(60));
        assert!(dev.refreshing());
        dev.run(Budget::of(40));
        assert!(!dev.refreshing());
    }

    #[test]
    fn a_refresh_is_instant_and_needs_no_clock_by_default() {
        let dev = small();
        assert!(!dev.is_runnable());
        refresh(&dev, 0, 0, 16, 8);
        assert!(!dev.refreshing());
        assert_eq!(flags(&dev), FLAG_READY);
    }

    #[test]
    fn the_revision_read_answers_the_property_in_its_first_byte() {
        let dev = small();
        assert_eq!(frame(&dev, &[CMD_REVISION, 0, 0]), [0x00, 0x03, 0x00]);
        let other = build(&[("revision", Value::from(0x5au64))]);
        assert_eq!(frame(&other, &[CMD_REVISION, 0xff]), [0x00, 0x5a]);
    }

    #[test]
    fn the_scratch_byte_reads_back_and_a_read_stores_its_dummy() {
        let dev = small();
        frame(&dev, &[CMD_SCRATCH, 0x05]);
        // The limit the module docs own up to: the frame is a read and a
        // write at once.
        assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x05]), [0x00, 0x05]);
        assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x00]), [0x00, 0x05]);
        assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x00]), [0x00, 0x00]);
    }

    #[test]
    fn peeking_at_the_answer_changes_nothing() {
        let dev = small();
        let slave = dev.spi_slave();
        slave.select(true);
        assert_eq!(slave.peek(), 0x00, "before the command");
        slave.transfer(u32::from(CMD_REVISION));
        assert_eq!(slave.peek(), 0x03);
        assert_eq!(slave.peek(), 0x03);
        assert_eq!(slave.transfer(0), 0x03);
        assert_eq!(slave.peek(), 0x00);
        slave.select(false);
    }

    #[test]
    fn power_on_and_off_are_remembered_and_configuration_is_accepted() {
        let dev = small();
        frame(&dev, &[CMD_POWER_ON]);
        assert!(dev.powered());
        frame(&dev, &[CMD_POWER_OFF]);
        assert!(!dev.powered());
        for cmd in CONFIGURATION {
            frame(&dev, &[cmd, 0x12, 0x34, 0x56, 0x78]);
        }
        assert_eq!(dev.unlisted_commands(), 0);
        assert_eq!(dev.panel().generation(), 0);
        assert_eq!(dev.window(), (0, 0, 16, 8));
    }

    #[test]
    fn an_unlisted_command_or_pixel_format_is_counted_and_changes_nothing() {
        let dev = small();
        frame(&dev, &[0x99, 1, 2, 3]);
        assert_eq!(dev.unlisted_commands(), 1);
        data(&dev, 2, &[0x00, 0x00]);
        assert_eq!(dev.unlisted_commands(), 2);
        assert_eq!(dev.memory_pixel(0, 0), Some(WHITE));
    }

    #[test]
    fn the_view_is_turned_for_the_viewer() {
        // Image memory 4 × 2, holding 0..=7 row by row.
        let turned = |degrees: u64| {
            let dev = build(&[
                ("width", Value::from(4u64)),
                ("height", Value::from(2u64)),
                ("rotate", Value::from(degrees)),
            ]);
            data(&dev, FORMAT_4BPP, &[0x01, 0x23, 0x45, 0x67]);
            refresh(&dev, 0, 0, 4, 2);
            let panel = dev.panel();
            let rows: Vec<Vec<u8>> = read_frame(&*panel)
                .iter()
                .map(|row| row.iter().map(|p| p[0] / 17).collect())
                .collect();
            (panel.geometry(), rows)
        };
        assert_eq!(
            turned(0),
            (
                (4, 2),
                alloc::vec![alloc::vec![0, 1, 2, 3], alloc::vec![4, 5, 6, 7]]
            )
        );
        // A quarter turn clockwise: the first row of memory is the right
        // hand column, reading down.
        assert_eq!(
            turned(90),
            (
                (2, 4),
                alloc::vec![
                    alloc::vec![4, 0],
                    alloc::vec![5, 1],
                    alloc::vec![6, 2],
                    alloc::vec![7, 3]
                ]
            )
        );
        assert_eq!(
            turned(180),
            (
                (4, 2),
                alloc::vec![alloc::vec![7, 6, 5, 4], alloc::vec![3, 2, 1, 0]]
            )
        );
        assert_eq!(
            turned(270),
            (
                (2, 4),
                alloc::vec![
                    alloc::vec![3, 7],
                    alloc::vec![2, 6],
                    alloc::vec![1, 5],
                    alloc::vec![0, 4]
                ]
            )
        );
    }

    #[test]
    fn the_view_is_a_part_of_the_glass() {
        let dev = build(&[
            ("width", Value::from(8u64)),
            ("height", Value::from(4u64)),
            ("view-x", Value::from(2u64)),
            ("view-y", Value::from(1u64)),
            ("view-width", Value::from(3u64)),
            ("view-height", Value::from(2u64)),
        ]);
        window(&dev, 2, 1, 1, 1);
        data(&dev, FORMAT_4BPP, &[0x00]);
        window(&dev, 0, 0, 1, 1);
        data(&dev, FORMAT_4BPP, &[0x00]);
        refresh(&dev, 0, 0, 8, 4);
        let panel = dev.panel();
        assert_eq!(panel.geometry(), (3, 2));
        let shown = read_frame(&*panel);
        assert_eq!(shown[0][0], [0, 0, 0], "memory (2, 1) is the view's corner");
        assert_eq!(shown[0][1], [0xff, 0xff, 0xff]);
        assert_eq!(shown[1][0], [0xff, 0xff, 0xff]);

        // A row past the bottom leaves the buffer alone.
        let mut row = [[1u8, 2, 3]; 3];
        panel.read_row(2, &mut row);
        assert_eq!(row, [[1, 2, 3]; 3]);
    }

    #[test]
    fn a_bad_description_is_refused() {
        let refused = |props: &[(&str, Value)]| {
            let mut p = Props::new();
            for (name, value) in props {
                p.insert(*name, value.clone());
            }
            Uc81xx::new(&p).is_err()
        };
        assert!(refused(&[("width", Value::from(0u64))]));
        assert!(refused(&[("height", Value::from(MAX_SIDE + 1))]));
        assert!(refused(&[("rotate", Value::from(45u64))]));
        assert!(refused(&[("view-x", Value::from(800u64))]));
        assert!(refused(&[("view-width", Value::from(801u64))]));
        // A sum that wraps in `u64` is refused, not let through or panicked on.
        assert!(refused(&[
            ("view-x", Value::from(1u64)),
            ("view-width", Value::from(u64::MAX)),
        ]));
        assert!(refused(&[("view-height", Value::from(u64::MAX))]));
        assert!(refused(&[("revision", Value::from(0x100u64))]));
        assert!(refused(&[("no-such-property", Value::from(1u64))]));
    }

    #[test]
    fn the_reset_pin_restores_the_registers_and_keeps_both_pictures() {
        let dev = build(&[
            ("width", Value::from(16u64)),
            ("height", Value::from(8u64)),
            ("refresh-ticks", Value::from(100u64)),
        ]);
        frame(&dev, &[CMD_POWER_ON]);
        frame(&dev, &[CMD_SCRATCH, 0x05]);
        window(&dev, 1, 1, 2, 2);
        data(&dev, FORMAT_4BPP, &[0x00, 0x00]);
        refresh(&dev, 0, 0, 16, 8);
        assert!(dev.refreshing());

        let pin = Device::sink(&dev, pin::RES, &[]).expect("the part has a reset pin");
        pin.sink
            .set_level(WireId::new(1), pin::RES_LINE, Level::Low);
        assert_eq!(dev.window(), (0, 0, 16, 8));
        assert!(!dev.powered());
        assert!(!dev.refreshing());
        assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x00]), [0x00, 0x00]);
        assert_eq!(dev.memory_pixel(1, 1), Some(0), "image memory is kept");
        assert_eq!(dev.glass_pixel(2, 2), Some(0), "and so is the glass");

        // Held low, and released: only the falling edge resets.
        frame(&dev, &[CMD_POWER_ON]);
        pin.sink
            .set_level(WireId::new(1), pin::RES_LINE, Level::Low);
        pin.sink
            .set_level(WireId::new(1), pin::RES_LINE, Level::High);
        assert!(dev.powered());
    }

    #[test]
    fn a_snapshot_round_trips_both_pictures_and_a_frame_in_progress() {
        let props = [
            ("width", Value::from(16u64)),
            ("height", Value::from(8u64)),
            ("refresh-ticks", Value::from(100u64)),
        ];
        let dev = build(&props);
        frame(&dev, &[CMD_POWER_ON]);
        frame(&dev, &[CMD_SCRATCH, 0x05]);
        frame(&dev, &[0x99]);
        data(&dev, FORMAT_4BPP, &[0x12; 64]);
        refresh(&dev, 0, 0, 8, 8);
        dev.run(Budget::of(30));
        // Image memory moves on from the glass, and a picture is left half
        // sent with chip select still down.
        window(&dev, 2, 2, 6, 4);
        let slave = dev.spi_slave();
        slave.select(true);
        for byte in [CMD_DATA, FORMAT_2BPP, 0x1b, 0xe4] {
            slave.transfer(u32::from(byte));
        }

        let bytes = saved(&dev);
        let other = build(&props);
        restore(&other, &bytes).unwrap();
        let restored = other.shared.state.lock().clone();
        assert_eq!(restored, *dev.shared.state.lock());
        assert_eq!(read_frame(&*other.panel()), read_frame(&*dev.panel()));
        assert_eq!(saved(&other), bytes);

        // Both finish the picture and the refresh identically.
        for d in [&dev, &other] {
            let slave = d.spi_slave();
            slave.transfer(0x00);
            slave.select(false);
            d.run(Budget::of(69));
            assert!(d.refreshing());
            d.run(Budget::of(1));
            assert!(!d.refreshing());
        }
        assert_eq!(other.memory_pixel(4, 3), Some(0), "pixel 8 of the window");
        assert_eq!(saved(&other), saved(&dev));
    }

    #[test]
    fn a_snapshot_of_another_geometry_is_refused() {
        let bytes = saved(&small());
        let other = build(&[("width", Value::from(8u64)), ("height", Value::from(8u64))]);
        assert!(restore(&other, &bytes).is_err());
    }
}
