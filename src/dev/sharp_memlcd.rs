//! `sharp.memlcd`: a Sharp Memory-in-Pixel LCD — LS013B7DH03, LS018B7DH02 and
//! their family — on its three-wire serial interface.
//!
//! Each pixel of these panels holds its own bit, so the glass *is* the frame
//! memory: a host writes whole lines into it and the picture stays, with no
//! controller RAM and no refresh. Foundation Passport's Founder's Edition
//! draws on an LS018B7DH02. One bit a pixel, `1` white and `0` black, a
//! normally white reflective panel.
//!
//! # The frame on the wire
//!
//! `SCS` is **active high** and data is taken on the rising edge of `SCLK`.
//! Bits are counted here in the order they cross the wire:
//!
//! ```text
//!  header (16):   M0 M1 M2  dummy…  AG0 … AGn      line address, LSB first, from 1
//!  data:          D1 … Dwidth  dummy…              leftmost pixel first
//!  then (16):     dummy…  AG0 … AGn                the next line's address, or
//!                 dummy × 16                         the trailer that ends the frame
//! ```
//!
//! `M0` set is a data update, `M2` set (with `M0` clear) clears every pixel
//! to white, and both clear is display mode, which only carries `M1`. A run of
//! lines is one frame: after each line the next sixteen bits either name
//! another line in the same place the header did, or are all dummy and end
//! the frame (lines count from 1, so address 0 is never a line). A frame ends
//! when `SCS` falls in any case.
//!
//! The layout varies by part, so the `model` property carries it:
//!
//! | `model` | Pixels | Address | Line, in bits |
//! | --- | --- | --- | --- |
//! | `ls013b7dh03` (default) | 128 × 128 | 8 bits after 5 dummies | 128 |
//! | `ls018b7dh02` | 230 × 303 | 9 bits after 4 | 240 (230 and 10 dummies) |
//! | `ls027b7dh01` | 400 × 240 | 8 after 5 | 400 |
//! | `ls044q7dh01` | 320 × 240 | 8 after 5 | 320 |
//! | `ls012b7dd01` | 184 × 38 | 6 after 5 | 192 (184 and 8 dummies) |
//! | `ls013b4dn04` | 96 × 96 | 7 after 5 | 96 |
//! | `custom` | `width` × `height` | 8 after 5 | `width`, rounded up to a byte |
//!
//! # Bit order on an SPI controller
//!
//! The panel's first bit is `M0`, then the low address bit, then the leftmost
//! pixel, so the part is **LSB-first**: a controller set to send its low bit
//! first writes a data update as `0x01`, the line number as is, and pixels
//! with the leftmost in bit 0. A firmware that drives an MSB-first controller
//! and reverses its own bytes (`0x80` for an update, a bit-reversed line
//! number) says so with `bit-order = "msb"`; the bits that reach the glass
//! are the same.
//!
//! # `VCOM`
//!
//! The liquid crystal must see its common electrode's polarity reversed
//! regularly or it degrades. With `extcomin = false` (the default, `EXTMODE`
//! low) `M1` in every frame sets it; with `extcomin = true` (`EXTMODE` high)
//! `M1` is ignored and each rising edge on the `extcomin` pin flips it — at
//! that edge while `SCS` is low, at the fall of `SCS` while it is high
//! (LS013B7DH03 spec, the `EXTCOMIN` timing). Nothing degrades here, but
//! [`MemLcd::vcom_toggles`] counts the reversals, so a test or a host can
//! warn about a firmware that never makes one.
//!
//! # `DISP`
//!
//! The `disp` pin, high to show the memory. Low, the panel shows white and
//! keeps what it holds. A board that does not wire it shows the memory.
//!
//! # Not modelled
//!
//! The degradation itself, the frontlight, timing (`SCS` setup and hold, the
//! clock's limits — every bit lands when the controller sends it), and the
//! LS032B7DD02's extended addressing.
//!
//! # Sources
//!
//! Sharp LS013B7DH03 specification LCP-1112045 (the interface timing chart,
//! pp.16–20: mode bits, LSB-first addresses from 1, data D1 first, dummies;
//! `DISP` and `EXTCOMIN`, pp.8, 12, 19), Sharp LS018B7DH02 specification
//! LD-29604B (pp.26–30 and Table 6-4-1: the 16-bit header with its 9-bit
//! address, the 240-bit data period, the multi-line separator), LS027B7DH01A
//! LCP-1112041, LS044Q7DH01 LCP2111038A, LS012B7DD01 LD-27108A, LS013B4DN02
//! LCY-12T09303B (the sibling the LS013B4DN04 layout is taken from), and the
//! Sharp application notes *Sharp Memory LCD Technology* (2013) and *Sharp
//! Memory LCDs: Theory, Interfacing, and Programming* (2016) for the
//! multi-line frame. No driver of any licence and no emulator source was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{
    BitOrder, ChipSelect, Format, MAX_CHIP_SELECTS, Mode, SlavePins, SpiSlave, buses as spi_buses,
    pin as spi_pin,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink};
use crate::dev::lcd::panel::{Built, Panel, PanelClass};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "sharp.memlcd";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The chip select, active high.
pub const SCS_PIN: &str = "scs";
/// The display enable, high to show the memory.
pub const DISP_PIN: &str = "disp";
/// The external `VCOM` clock, used with `extcomin = true`.
pub const EXTCOMIN_PIN: &str = "extcomin";

/// Line numbers of the three control pins on the shared sink.
const SCS_LINE: u32 = 0;
const DISP_LINE: u32 = 1;
const EXTCOMIN_LINE: u32 = 2;

/// The largest `custom` panel side: an 8-bit address reaches 255 lines.
const MAX_CUSTOM_HEIGHT: u64 = 255;
/// The widest `custom` line.
const MAX_CUSTOM_WIDTH: u64 = 2048;

/// How a part lays out its frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Layout {
    width: u32,
    height: u32,
    /// The wire position of `AG0` within a sixteen-bit header or separator.
    addr_at: u32,
    /// How many address bits.
    addr_bits: u32,
    /// The data period, in bits: the pixels and the dummies padding them.
    line_bits: u32,
}

impl Layout {
    const fn standard(width: u32, height: u32, addr_bits: u32, line_bits: u32) -> Layout {
        Layout {
            width,
            height,
            addr_at: 8,
            addr_bits,
            line_bits,
        }
    }

    fn of_model(model: &str) -> Option<Layout> {
        Some(match model {
            "ls013b7dh03" => Layout::standard(128, 128, 8, 128),
            "ls018b7dh02" => Layout {
                width: 230,
                height: 303,
                addr_at: 7,
                addr_bits: 9,
                line_bits: 240,
            },
            "ls027b7dh01" => Layout::standard(400, 240, 8, 400),
            "ls044q7dh01" => Layout::standard(320, 240, 8, 320),
            "ls012b7dd01" => Layout::standard(184, 38, 6, 192),
            "ls013b4dn04" => Layout::standard(96, 96, 7, 96),
            _ => return None,
        })
    }
}

/// The models the `model` property names.
const MODELS: &[&str] = &[
    "ls013b7dh03",
    "ls018b7dh02",
    "ls027b7dh01",
    "ls044q7dh01",
    "ls012b7dd01",
    "ls013b4dn04",
    "custom",
];

/// Where in a frame the next bit lands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// The sixteen-bit header: mode bits, then the first address.
    Header,
    /// A line's data period.
    Data,
    /// The sixteen bits after a line: the next address, or the trailer.
    Next,
    /// Nothing more this frame means anything.
    Done,
}

impl Phase {
    const fn code(self) -> u8 {
        match self {
            Phase::Header => 0,
            Phase::Data => 1,
            Phase::Next => 2,
            Phase::Done => 3,
        }
    }

    const fn from_code(code: u8) -> Phase {
        match code {
            0 => Phase::Header,
            1 => Phase::Data,
            2 => Phase::Next,
            _ => Phase::Done,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// One byte a pixel, `1` white, row-major.
    memory: Vec<u8>,
    generation: u64,
    selected: bool,
    phase: Phase,
    /// The bits of the header or separator so far, wire order from bit 0.
    bits: u32,
    count: u32,
    /// The line being written, from 0.
    line: u32,
    /// The current `VCOM` polarity.
    vcom: bool,
    /// How many times it has reversed.
    toggles: u64,
    /// An `EXTCOMIN` edge while `SCS` was high, owed at its fall.
    vcom_owed: bool,
    disp: bool,
    extcomin: bool,
    /// The frame in progress is a data update.
    update: bool,
}

impl State {
    fn new(pixels: usize) -> State {
        State {
            memory: vec![1; pixels],
            generation: 0,
            selected: false,
            phase: Phase::Header,
            bits: 0,
            count: 0,
            line: 0,
            vcom: false,
            toggles: 0,
            vcom_owed: false,
            disp: true,
            extcomin: false,
            update: false,
        }
    }

    fn set_vcom(&mut self, vcom: bool) {
        if vcom != self.vcom {
            self.vcom = vcom;
            self.toggles = self.toggles.wrapping_add(1);
        }
    }

    /// The address an assembled header or separator names, as a line index,
    /// if it is one.
    fn address(&self, layout: &Layout) -> Option<u32> {
        let mask = (1u32 << layout.addr_bits) - 1;
        let address = (self.bits >> layout.addr_at) & mask;
        (1..=layout.height).contains(&address).then(|| address - 1)
    }
}

/// What the panel shares between its SPI face, its pins and the picture.
struct Shared {
    layout: Layout,
    order: BitOrder,
    /// `EXTMODE` high: `VCOM` comes from the `extcomin` pin.
    external_vcom: bool,
    state: Mutex<State>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("layout", &self.layout)
            .finish_non_exhaustive()
    }
}

impl Shared {
    /// One bit off the wire.
    fn bit(&self, s: &mut State, bit: bool) {
        let l = &self.layout;
        match s.phase {
            Phase::Header => {
                s.bits |= u32::from(bit) << s.count;
                s.count += 1;
                if s.count == 3 {
                    let (m0, m1, m2) = (s.bits & 1 != 0, s.bits & 2 != 0, s.bits & 4 != 0);
                    if !self.external_vcom {
                        s.set_vcom(m1);
                    }
                    if m2 && !m0 {
                        s.memory.fill(1);
                        s.generation = s.generation.wrapping_add(1);
                    }
                    s.update = m0;
                    if !m0 {
                        s.phase = Phase::Done;
                    }
                } else if s.count == 16 {
                    self.start_line(s);
                }
            }
            Phase::Data => {
                if s.count < l.width {
                    let at = (s.line * l.width + s.count) as usize;
                    s.memory[at] = u8::from(bit);
                }
                s.count += 1;
                if s.count == l.line_bits {
                    s.generation = s.generation.wrapping_add(1);
                    s.phase = Phase::Next;
                    s.bits = 0;
                    s.count = 0;
                }
            }
            Phase::Next => {
                s.bits |= u32::from(bit) << s.count;
                s.count += 1;
                if s.count == 16 {
                    self.start_line(s);
                }
            }
            Phase::Done => {}
        }
    }

    /// Sixteen bits have named a line, or not.
    fn start_line(&self, s: &mut State) {
        match s.address(&self.layout) {
            Some(line) if s.update => {
                s.line = line;
                s.phase = Phase::Data;
            }
            _ => s.phase = Phase::Done,
        }
        s.count = 0;
    }

    /// `SCS` moved.
    fn scs(&self, s: &mut State, high: bool) {
        if high == s.selected {
            return;
        }
        s.selected = high;
        // Either edge starts the next frame from its header.
        s.phase = Phase::Header;
        s.bits = 0;
        s.count = 0;
        s.update = false;
        if !high && s.vcom_owed {
            s.vcom_owed = false;
            let v = !s.vcom;
            s.set_vcom(v);
        }
    }

    fn extcomin(&self, s: &mut State, high: bool) {
        let rising = high && !s.extcomin;
        s.extcomin = high;
        if !rising || !self.external_vcom {
            return;
        }
        if s.selected {
            s.vcom_owed = true;
        } else {
            let v = !s.vcom;
            s.set_vcom(v);
        }
    }
}

impl Panel for Shared {
    fn geometry(&self) -> (u32, u32) {
        (self.layout.width, self.layout.height)
    }

    fn generation(&self) -> u64 {
        self.state.lock().generation
    }

    fn read_row(&self, y: u32, dst: &mut [[u8; 3]]) {
        let (width, height) = (self.layout.width, self.layout.height);
        if y >= height {
            return;
        }
        let s = self.state.lock();
        let row = &s.memory[(y * width) as usize..((y + 1) * width) as usize];
        for (out, &px) in dst.iter_mut().zip(row) {
            let v = if px != 0 || !s.disp { 0xff } else { 0x00 };
            *out = [v, v, v];
        }
    }
}

impl SpiSlave for Shared {
    fn format(&self) -> Format {
        Format::new(Mode::Mode0, 8, self.order)
    }

    fn select(&self, selected: bool) {
        let mut s = self.state.lock();
        self.scs(&mut s, selected);
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let mut s = self.state.lock();
        for i in 0..8 {
            let at = match self.order {
                BitOrder::LsbFirst => i,
                _ => 7 - i,
            };
            self.bit(&mut s, (mosi >> at) & 1 != 0);
        }
        // Nothing drives MISO: there is no MISO.
        0xff
    }

    fn peek(&self) -> u32 {
        0xff
    }
}

/// `scs`, `disp` and `extcomin` as nets see them.
struct ControlPins {
    shared: Arc<Shared>,
    pins: Arc<SlavePins>,
}

impl fmt::Debug for ControlPins {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("ControlPins")
    }
}

impl WireSink for ControlPins {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        match line {
            // The shifter's select is active low: SCS is the other way up.
            SCS_LINE => self
                .pins
                .drive(spi_pin::CS, Level::from_bool(!level.is_high())),
            DISP_LINE => {
                let mut s = self.shared.state.lock();
                if s.disp != level.is_high() {
                    s.disp = level.is_high();
                    s.generation = s.generation.wrapping_add(1);
                }
            }
            EXTCOMIN_LINE => {
                let mut s = self.shared.state.lock();
                self.shared.extcomin(&mut s, level.is_high());
            }
            _ => {}
        }
    }
}

/// A Sharp Memory-in-Pixel LCD.
#[derive(Debug)]
pub struct MemLcd {
    shared: Arc<Shared>,
    pins: Arc<SlavePins>,
    control: Arc<ControlPins>,
}

impl MemLcd {
    /// Validate `props` and build the panel.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or out-of-range property, or a
    /// `custom` model without its size.
    pub fn new(props: &Props) -> Result<MemLcd> {
        let mut r = props.reader();
        let model = r.or_enum("model", "ls013b7dh03", MODELS)?;
        let width: Option<u64> = r.optional("width")?;
        let height: Option<u64> = r.optional("height")?;
        let order = match r.or_enum("bit-order", "lsb", &["lsb", "msb"])? {
            "msb" => BitOrder::MsbFirst,
            _ => BitOrder::LsbFirst,
        };
        let external_vcom = r.or("extcomin", false)?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let cs = r.or_range("cs", 0u64, 0..=MAX_CHIP_SELECTS as u64 - 1)?;
        r.finish()?;

        let layout = match (model, width, height) {
            ("custom", Some(w), Some(h))
                if (1..=MAX_CUSTOM_WIDTH).contains(&w) && (1..=MAX_CUSTOM_HEIGHT).contains(&h) =>
            {
                Layout::standard(w as u32, h as u32, 8, (w as u32).div_ceil(8) * 8)
            }
            ("custom", _, _) => {
                return Err(Error::Property(alloc::format!(
                    "a `custom` memory LCD needs `width` (1 to {MAX_CUSTOM_WIDTH}) and `height` \
                     (1 to {MAX_CUSTOM_HEIGHT}, an 8-bit line address)"
                )));
            }
            (_, None, None) => {
                Layout::of_model(model).unwrap_or(Layout::standard(128, 128, 8, 128))
            }
            _ => {
                return Err(Error::Property(String::from(
                    "`width` and `height` are for `model = \"custom\"`: a named part has its size",
                )));
            }
        };
        let shared = Arc::new(Shared {
            layout,
            order,
            external_vcom,
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State::new((layout.width * layout.height) as usize),
            ),
        });
        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));
        // As every SPI panel here: the bus wants its slaves at construction,
        // and a controller only reaches them when the guest drives a transfer.
        if let Some(name) = bus_name {
            let bus = spi_buses::attach(props, &name)?;
            bus.attach(
                ChipSelect(cs as u8),
                Arc::clone(&shared) as Arc<dyn SpiSlave>,
            )?;
        }
        let control = Arc::new(ControlPins {
            shared: Arc::clone(&shared),
            pins: Arc::clone(&pins),
        });
        Ok(MemLcd {
            shared,
            pins,
            control,
        })
    }

    /// The panel's pixels: `(width, height)`.
    #[must_use]
    pub fn size(&self) -> (u32, u32) {
        (self.shared.layout.width, self.shared.layout.height)
    }

    /// One pixel of memory: `true` white.
    #[must_use]
    pub fn pixel(&self, x: u32, y: u32) -> Option<bool> {
        let (w, h) = self.size();
        (x < w && y < h).then(|| self.shared.state.lock().memory[(y * w + x) as usize] != 0)
    }

    /// The `VCOM` polarity now.
    #[must_use]
    pub fn vcom(&self) -> bool {
        self.shared.state.lock().vcom
    }

    /// How many times `VCOM` has reversed. A firmware that leaves it at zero
    /// would, on glass, slowly burn the picture in.
    #[must_use]
    pub fn vcom_toggles(&self) -> u64 {
        self.shared.state.lock().toggles
    }

    /// This part as an SPI slave, for a test or an embedder with its own bus.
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
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a Sharp Memory-in-Pixel LCD (LS013B7DH03, LS018B7DH02 and family): one bit a \
              pixel, written a line at a time over an active-high-select serial link",
    properties: &[
        PropertySpec {
            name: "model",
            kind: ValueKind::Str,
            required: false,
            summary: "the part, which fixes its size and frame layout (default \"ls013b7dh03\")",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "pixels across, for `model = \"custom\"`",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "lines, for `model = \"custom\"` (at most 255)",
        },
        PropertySpec {
            name: "bit-order",
            kind: ValueKind::Str,
            required: false,
            summary: "\"lsb\" (default): words arrive low bit first, as the panel takes them; \
                      \"msb\": the controller shifts high bit first",
        },
        PropertySpec {
            name: "extcomin",
            kind: ValueKind::Bool,
            required: false,
            summary: "EXTMODE high: VCOM follows the `extcomin` pin, not M1 (default false)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named SPI bus to attach to; a select there is SCS high",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "which chip select on that bus (default 0)",
        },
    ],
    construct: |props| Ok(Box::new(MemLcd::new(props)?)),
};

/// The picture-owning half of the same class, for
/// [`host::display::panel`](crate::host::display::panel).
pub static MEMLCD_PANEL: PanelClass = PanelClass {
    name: CLASS_NAME,
    construct: |props| {
        let device = Arc::new(MemLcd::new(props)?);
        let panel = device.panel();
        Ok(Built {
            instance: device as Arc<dyn Instance>,
            panel,
        })
    },
};

impl Device for MemLcd {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The memory is the glass: a reset of the board that drives it does
        // not clear it, and nothing else in the panel is a register. The
        // frame in progress is abandoned.
        let mut s = self.shared.state.lock();
        s.phase = Phase::Header;
        s.bits = 0;
        s.count = 0;
        s.update = false;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        {
            let s = self.shared.state.lock();
            let mut packed = vec![0u8; s.memory.len().div_ceil(8)];
            for (i, &px) in s.memory.iter().enumerate() {
                packed[i / 8] |= px << (i % 8);
            }
            w.write_bytes(&packed)?;
            w.write_u64(s.generation)?;
            w.write_bool(s.selected)?;
            w.write_u8(s.phase.code())?;
            w.write_u32(s.bits)?;
            w.write_u32(s.count)?;
            w.write_u32(s.line)?;
            w.write_bool(s.vcom)?;
            w.write_u64(s.toggles)?;
            w.write_bool(s.vcom_owed)?;
            w.write_bool(s.disp)?;
            w.write_bool(s.extcomin)?;
            w.write_bool(s.update)?;
        }
        let (rx, tx, count, selected, sck, mosi, loaded) = self.pins.snapshot();
        w.write_u32(rx)?;
        w.write_u32(tx)?;
        w.write_u8(count)?;
        w.write_bool(selected)?;
        w.write_bool(sck)?;
        w.write_bool(mosi)?;
        w.write_bool(loaded)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let l = self.shared.layout;
        let pixels = (l.width * l.height) as usize;
        let packed = r.read_bytes()?;
        if packed.len() != pixels.div_ceil(8) {
            return Err(Error::State(String::from(
                "a memory LCD snapshot of a different size",
            )));
        }
        let mut s = State::new(pixels);
        for (i, px) in s.memory.iter_mut().enumerate() {
            *px = (packed[i / 8] >> (i % 8)) & 1;
        }
        s.generation = r.read_u64()?;
        s.selected = r.read_bool()?;
        s.phase = Phase::from_code(r.read_u8()?);
        s.bits = r.read_u32()? & 0xffff;
        s.count = r.read_u32()?;
        // A snapshot is untrusted: a line or a count past the layout would
        // index outside memory.
        s.line = r.read_u32()?;
        if s.line >= l.height || s.count > l.line_bits.max(16) {
            return Err(Error::State(String::from(
                "a memory LCD snapshot with a frame outside the panel",
            )));
        }
        s.vcom = r.read_bool()?;
        s.toggles = r.read_u64()?;
        s.vcom_owed = r.read_bool()?;
        s.disp = r.read_bool()?;
        s.extcomin = r.read_bool()?;
        s.update = r.read_bool()?;
        let pins = (
            r.read_u32()?,
            r.read_u32()?,
            r.read_u8()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
            r.read_bool()?,
        );
        *self.shared.state.lock() = s;
        self.pins.restore(pins);
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = match port {
            spi_pin::SCK_NAME => {
                return Some(SinkPin {
                    sink: self.pins.sink(spi_pin::SCK),
                    line: spi_pin::SCK,
                });
            }
            spi_pin::MOSI_NAME => {
                return Some(SinkPin {
                    sink: self.pins.sink(spi_pin::MOSI),
                    line: spi_pin::MOSI,
                });
            }
            SCS_PIN => SCS_LINE,
            DISP_PIN => DISP_LINE,
            EXTCOMIN_PIN => EXTCOMIN_LINE,
            _ => return None,
        };
        Some(SinkPin {
            sink: Arc::clone(&self.control) as Arc<dyn WireSink>,
            line,
        })
    }
}

impl Instance for MemLcd {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(MemLcd::new(props)?)))
}

/// What the validator should know about `sharp.memlcd`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("model", ValueKind::Str).values(MODELS))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, MAX_CUSTOM_WIDTH))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, MAX_CUSTOM_HEIGHT))
        .prop(PropSchema::new("bit-order", ValueKind::Str).values(&["lsb", "msb"]))
        .prop(PropSchema::new("extcomin", ValueKind::Bool))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
        .port(spi_pin::SCK_NAME, PortDir::In)
        .port(spi_pin::MOSI_NAME, PortDir::In)
        .port(SCS_PIN, PortDir::In)
        .port(DISP_PIN, PortDir::In)
        .port(EXTCOMIN_PIN, PortDir::In)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::dev::lcd::panel::read_frame;

    fn build(model: &str) -> MemLcd {
        MemLcd::new(&Props::new().with("model", model)).unwrap()
    }

    /// FNV-1a, so a picture or a snapshot is one number.
    fn fnv(bytes: impl IntoIterator<Item = u8>) -> u64 {
        bytes.into_iter().fold(0xcbf2_9ce4_8422_2325, |h, b| {
            (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
        })
    }

    fn frame_hash(d: &MemLcd) -> u64 {
        fnv(read_frame(&*d.panel())
            .into_iter()
            .flatten()
            .map(|[v, _, _]| v))
    }

    /// Send `bits` (wire order) as LSB-first bytes inside one SCS-high
    /// frame, padding the last byte with dummies.
    fn send_bits(d: &MemLcd, bits: &[bool]) {
        let slave = d.spi_slave();
        slave.select(true);
        for chunk in bits.chunks(8) {
            let mut byte = 0u32;
            for (i, &b) in chunk.iter().enumerate() {
                byte |= u32::from(b) << i;
            }
            slave.transfer(byte);
        }
        slave.select(false);
    }

    fn push(bits: &mut Vec<bool>, value: u32, n: u32) {
        for i in 0..n {
            bits.push((value >> i) & 1 != 0);
        }
    }

    /// A data update of `lines` (address from 1, pixels) in `layout`'s shape.
    fn update(layout: &Layout, m1: bool, lines: &[(u32, Vec<bool>)]) -> Vec<bool> {
        let mut bits = Vec::new();
        push(&mut bits, 1 | (u32::from(m1) << 1), 3);
        push(&mut bits, 0, layout.addr_at - 3);
        for (i, (address, pixels)) in lines.iter().enumerate() {
            if i > 0 {
                push(&mut bits, 0, layout.addr_at);
            }
            push(&mut bits, *address, layout.addr_bits);
            push(&mut bits, 0, 16 - layout.addr_at - layout.addr_bits);
            bits.extend(pixels);
            push(&mut bits, 0, layout.line_bits - pixels.len() as u32);
        }
        push(&mut bits, 0, 16);
        bits
    }

    #[test]
    fn a_line_write_in_bytes_reaches_the_glass() {
        let d = build("ls013b7dh03");
        assert_eq!(d.size(), (128, 128));
        let white = frame_hash(&d);
        let slave = d.spi_slave();
        // Update, line 1 (LSB first: the byte is the number), sixteen bytes
        // of pixels with only the leftmost black, then the trailer.
        slave.select(true);
        slave.transfer(0x01);
        slave.transfer(1);
        slave.transfer(0xfe);
        for _ in 1..16 {
            slave.transfer(0xff);
        }
        slave.transfer(0);
        slave.transfer(0);
        slave.select(false);
        assert_eq!(d.pixel(0, 0), Some(false));
        assert_eq!(d.pixel(1, 0), Some(true));
        assert_eq!(d.pixel(0, 1), Some(true));
        assert_ne!(frame_hash(&d), white);
        assert_eq!(read_frame(&*d.panel())[0][0], [0, 0, 0]);
    }

    #[test]
    fn several_lines_in_one_frame_then_a_clear() {
        let d = build("ls013b7dh03");
        let layout = d.shared.layout;
        let white = frame_hash(&d);
        let stripe = |phase: usize| {
            (0..128)
                .map(|x| (x / 4 + phase).is_multiple_of(2))
                .collect()
        };
        let lines: Vec<(u32, Vec<bool>)> = (1..=128).map(|a| (a, stripe(a as usize))).collect();
        let gen0 = d.panel().generation();
        send_bits(&d, &update(&layout, false, &lines));
        assert_eq!(d.panel().generation(), gen0 + 128, "one per line");
        let drawn = frame_hash(&d);
        assert_eq!(
            d.pixel(0, 0),
            Some(false),
            "line 1 is phase 1: x 0..4 black"
        );
        assert_eq!(d.pixel(4, 0), Some(true));
        assert_eq!(d.pixel(0, 1), Some(true), "line 2 is phase 0");
        assert_eq!(
            d.pixel(127, 127),
            Some(false),
            "line 128 is phase 0: x 124.. black"
        );
        // The frame hash of the striped picture, pinned so a change in how
        // lines land is seen.
        assert_eq!(drawn, 0xfbfe_bdc5_52bd_4325, "{drawn:#x}");

        // All clear: M2, then dummies.
        let mut bits = Vec::new();
        push(&mut bits, 0b100, 3);
        push(&mut bits, 0, 13);
        send_bits(&d, &bits);
        assert_eq!(frame_hash(&d), white);
    }

    #[test]
    fn the_ls018b7dh02_takes_nine_bit_addresses_in_its_own_header() {
        let d = build("ls018b7dh02");
        assert_eq!(d.size(), (230, 303));
        let layout = d.shared.layout;
        let black = vec![false; 230];
        send_bits(
            &d,
            &update(&layout, false, &[(303, black.clone()), (256, black)]),
        );
        assert_eq!(
            d.pixel(229, 302),
            Some(false),
            "line 303 needs the ninth bit"
        );
        assert_eq!(d.pixel(0, 255), Some(false));
        assert_eq!(d.pixel(0, 254), Some(true));
        assert_eq!(d.pixel(0, 0), Some(true));
    }

    #[test]
    fn msb_first_words_reach_the_same_pixels() {
        let d = MemLcd::new(&Props::new().with("bit-order", "msb")).unwrap();
        let slave = d.spi_slave();
        slave.select(true);
        slave.transfer(0x80); // update, as an MSB-first controller sends it
        slave.transfer(0x80); // line 1, bit-reversed
        slave.transfer(0x7f); // leftmost pixel black
        for _ in 1..16 {
            slave.transfer(0xff);
        }
        slave.transfer(0);
        slave.transfer(0);
        slave.select(false);
        assert_eq!(d.pixel(0, 0), Some(false));
        assert_eq!(d.pixel(1, 0), Some(true));
    }

    #[test]
    fn vcom_follows_m1_or_extcomin() {
        let d = build("ls013b7dh03");
        let mut display = Vec::new();
        push(&mut display, 0b010, 3);
        push(&mut display, 0, 13);
        send_bits(&d, &display);
        assert!(d.vcom());
        let mut off = Vec::new();
        push(&mut off, 0, 16);
        send_bits(&d, &off);
        assert_eq!(d.vcom_toggles(), 2);

        let e = MemLcd::new(&Props::new().with("extcomin", true)).unwrap();
        send_bits(&e, &display);
        assert_eq!(e.vcom_toggles(), 0, "M1 is ignored under EXTMODE high");
        let pin = e.sink(EXTCOMIN_PIN, &[]).expect("extcomin");
        pin.sink.set_level(WireId::NONE, pin.line, Level::High);
        assert_eq!(e.vcom_toggles(), 1);
        pin.sink.set_level(WireId::NONE, pin.line, Level::Low);
        // While SCS is high, the reversal waits for its fall.
        e.spi_slave().select(true);
        pin.sink.set_level(WireId::NONE, pin.line, Level::High);
        assert_eq!(e.vcom_toggles(), 1);
        e.spi_slave().select(false);
        assert_eq!(e.vcom_toggles(), 2);
    }

    #[test]
    fn disp_low_shows_white_and_keeps_the_memory() {
        let d = build("ls013b7dh03");
        let layout = d.shared.layout;
        send_bits(&d, &update(&layout, false, &[(5, vec![false; 128])]));
        let drawn = frame_hash(&d);
        let disp = d.sink(DISP_PIN, &[]).expect("disp");
        disp.sink.set_level(WireId::NONE, disp.line, Level::Low);
        assert_eq!(read_frame(&*d.panel())[4][0], [0xff; 3]);
        assert_eq!(d.pixel(0, 4), Some(false), "still in memory");
        disp.sink.set_level(WireId::NONE, disp.line, Level::High);
        assert_eq!(frame_hash(&d), drawn);
    }

    #[test]
    fn the_scs_pin_is_active_high_on_the_wired_link() {
        let d = build("ls013b7dh03");
        let scs = d.sink(SCS_PIN, &[]).expect("scs");
        let sck = d.sink(spi_pin::SCK_NAME, &[]).expect("sck");
        let mosi = d.sink(spi_pin::MOSI_NAME, &[]).expect("mosi");
        let layout = d.shared.layout;
        let bits = update(&layout, false, &[(2, vec![false; 128])]);
        scs.sink.set_level(WireId::NONE, scs.line, Level::Low);
        sck.sink.set_level(WireId::NONE, sck.line, Level::Low);
        scs.sink.set_level(WireId::NONE, scs.line, Level::High);
        // The pins frame words LSB-first, eight bits each, so pad to a byte.
        let mut padded = bits.clone();
        padded.resize(bits.len().div_ceil(8) * 8, false);
        for b in padded {
            mosi.sink
                .set_level(WireId::NONE, mosi.line, Level::from_bool(b));
            sck.sink.set_level(WireId::NONE, sck.line, Level::High);
            sck.sink.set_level(WireId::NONE, sck.line, Level::Low);
        }
        scs.sink.set_level(WireId::NONE, scs.line, Level::Low);
        assert_eq!(d.pixel(0, 1), Some(false));
        assert_eq!(d.pixel(0, 0), Some(true));
    }

    #[test]
    fn a_custom_size_needs_both_sides_and_a_named_part_takes_none() {
        let d = MemLcd::new(
            &Props::new()
                .with("model", "custom")
                .with("width", 144u64)
                .with("height", 168u64),
        )
        .unwrap();
        assert_eq!(d.size(), (144, 168));
        assert!(MemLcd::new(&Props::new().with("model", "custom")).is_err());
        assert!(MemLcd::new(&Props::new().with("width", 10u64)).is_err());
        assert!(MemLcd::new(&Props::new().with("model", "ls000")).is_err());
    }

    fn save(d: &MemLcd) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("lcd", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("lcd", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    }

    #[test]
    fn a_snapshot_round_trips_mid_frame() {
        let d = build("ls018b7dh02");
        let layout = d.shared.layout;
        let bits = update(
            &layout,
            true,
            &[(7, vec![false; 230]), (9, vec![false; 230])],
        );
        // Stop part-way through the second line.
        let slave = d.spi_slave();
        slave.select(true);
        let cut = bits.len() - 16 - 120;
        for chunk in bits[..cut].chunks(8) {
            let mut byte = 0u32;
            for (i, &b) in chunk.iter().enumerate() {
                byte |= u32::from(b) << i;
            }
            slave.transfer(byte);
        }
        let bytes = save(&d);
        let back = build("ls018b7dh02");
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("lcd", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.shared.state.lock().clone();
        assert_eq!(restored, *d.shared.state.lock());
        assert_eq!(fnv(save(&back)), fnv(bytes.iter().copied()));
        assert_eq!(frame_hash(&back), frame_hash(&d));
        assert!(back.vcom());
        assert!(
            build("ls013b7dh03")
                .load(
                    &mut reader
                        .load("lcd", CLASS.name, CLASS.version, &Migrations::new())
                        .unwrap()
                        .reader()
                )
                .is_err(),
            "a different panel"
        );
    }
}
