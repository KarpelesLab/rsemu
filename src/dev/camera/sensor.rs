//! `camera.sensor`: one DVP camera sensor, its SCCB register map chosen by
//! `model`.
//!
//! The device is the same for every part — an I²C target (SCCB is I²C's
//! write and read phases without the acknowledge rules a sensor never
//! exercises), two control pins, and a frame source — and a `Spec` per
//! model says what its registers are: how many pages, which register selects
//! one, where the chip ID is, what a soft reset is, and how format, window,
//! orientation, polarity and blanking decode. One file per register map,
//! because OmniVision's and GalaxyCore's differ in everything but intent.
//!
//! # Pins
//!
//! * `pwdn`, active high: the part is powered down, answers no address and
//!   drives no frame. Its registers are kept (both vendors' datasheets
//!   describe power-down as a standby that keeps the register file). Undrawn,
//!   the part is powered.
//! * `resetb`, active low: the register file is held at its defaults and the
//!   part answers nothing. Undrawn, the part is out of reset.
//! * `scl` and `sda` when the I²C is wired rather than named by `bus`.
//!
//! # The SCCB transaction
//!
//! The first byte written after the address sets the register pointer; each
//! further byte written stores at the pointer and advances it; a read returns
//! the register at the pointer and advances it. That covers SCCB's three-phase
//! write and its two-phase write followed by a two-phase read, which is all a
//! driver issues (OmniVision, *SCCB Functional Specification* 2.2, §3.2). A
//! read-only register keeps its value when written. A model's page-select
//! register is in every page and reads back the page.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::dvp::{self, CameraSensor, DvpFrame, DvpPort, DvpTiming};
use super::scene::{self, DEFAULT_SCENE, Scene};
use super::{Image, Model, Render, SharedImage};
use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "camera.sensor";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The power-down input, active high.
pub const PWDN_PIN: &str = "pwdn";
/// The reset input, active low.
pub const RESETB_PIN: &str = "resetb";

const LINE_PWDN: u32 = 0;
const LINE_RESETB: u32 = 1;

// ---------------------------------------------------------------------------
// the per-model description
// ---------------------------------------------------------------------------

/// A sensor's register file: its pages, and which one is selected.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Regs {
    pub(crate) pages: Vec<[u8; 256]>,
    /// The page selected, as the page-select register reads.
    pub(crate) page: u8,
}

impl Regs {
    /// Register `reg` of page `page`.
    pub(crate) fn r(&self, page: usize, reg: u8) -> u8 {
        self.pages.get(page).map_or(0, |p| p[usize::from(reg)])
    }

    /// Bits `hi_mask` of `hi` above all eight of `lo`, on page `page`.
    pub(crate) fn r16(&self, page: usize, hi: u8, hi_mask: u8, lo: u8) -> u32 {
        (u32::from(self.r(page, hi) & hi_mask) << 8) | u32::from(self.r(page, lo))
    }

    /// Bit `bit` of a register.
    pub(crate) fn bit(&self, page: usize, reg: u8, bit: u8) -> bool {
        self.r(page, reg) & (1 << bit) != 0
    }
}

/// What a model's registers say the part is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Decoded {
    pub(crate) render: Render,
    pub(crate) timing: DvpTiming,
    /// Driving frames: not in standby, outputs enabled.
    pub(crate) streaming: bool,
}

/// One model's register map.
pub(crate) struct Spec {
    pub(crate) model: Model,
    /// The seven-bit SCCB address.
    pub(crate) address: u8,
    /// How many pages (banks) of 256 registers.
    pub(crate) pages: usize,
    /// The page-select register and the bits of it that are the page.
    pub(crate) page_select: Option<(u8, u8)>,
    /// Registers from this address up are the system registers every page
    /// shares, kept in page 0 (GalaxyCore's `0xf0`–`0xfe`).
    pub(crate) shared_from: Option<u8>,
    /// The chip ID the part reports, most significant byte first in
    /// [`Spec::id_regs`].
    pub(crate) chip_id: u32,
    /// Where the ID bytes are, as `(page, register)`, most significant first.
    pub(crate) id_regs: &'static [(usize, u8)],
    /// Fill page `page` with its power-on values.
    pub(crate) defaults: fn(page: usize, regs: &mut [u8; 256]),
    /// Whether a register keeps its value when written.
    pub(crate) read_only: fn(page: usize, reg: u8) -> bool,
    /// Whether writing `value` to `reg` on `page` resets the register file.
    pub(crate) soft_reset: fn(page: usize, reg: u8, value: u8) -> bool,
    /// Decode format, window, orientation and timing.
    pub(crate) decode: fn(&Regs) -> Decoded,
}

impl fmt::Debug for Spec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Spec")
            .field("model", &self.model)
            .finish_non_exhaustive()
    }
}

impl Spec {
    /// The page register `reg` really lives in when `page` is selected.
    fn page_of(&self, page: usize, reg: u8) -> usize {
        match self.shared_from {
            Some(from) if reg >= from => 0,
            _ => page,
        }
    }

    fn power_on(&self, chip_id: u32) -> Regs {
        let mut pages = alloc::vec![[0u8; 256]; self.pages];
        for (i, page) in pages.iter_mut().enumerate() {
            (self.defaults)(i, page);
        }
        let n = self.id_regs.len();
        for (k, &(page, reg)) in self.id_regs.iter().enumerate() {
            let shift = 8 * (n - 1 - k);
            pages[page][usize::from(reg)] = (chip_id >> shift) as u8;
        }
        Regs { pages, page: 0 }
    }
}

// ---------------------------------------------------------------------------
// the part
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Regs,
    /// The register pointer.
    ptr: u8,
    /// The next written byte sets the pointer.
    select: bool,
    pwdn: bool,
    resetb_low: bool,
    /// Moves on every register change, for the frame cache.
    generation: u64,
}

/// A converted frame: `(register generation, scene generation, frame)`.
type Cached = (u64, u64, Option<Arc<DvpFrame>>);

/// The register file and the frame source of one sensor.
pub struct Core {
    spec: &'static Spec,
    address: u8,
    chip_id: u32,
    state: Mutex<State>,
    scene: Arc<Scene>,
    /// The last frame converted: `(register generation, scene generation,
    /// frame)`. Derived, never saved.
    cache: Mutex<Option<Cached>>,
}

impl fmt::Debug for Core {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Core")
            .field("model", &self.spec.model)
            .field("address", &self.address)
            .finish_non_exhaustive()
    }
}

impl Core {
    fn new(spec: &'static Spec, address: u8, chip_id: u32, scene: Arc<Scene>) -> Core {
        Core {
            spec,
            address,
            chip_id,
            state: Mutex::with_rank(
                LockRank::DEVICE,
                State {
                    regs: spec.power_on(chip_id),
                    ptr: 0,
                    select: false,
                    pwdn: false,
                    resetb_low: false,
                    generation: 0,
                },
            ),
            scene,
            cache: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    fn reset_registers(&self, s: &mut State) {
        s.regs = self.spec.power_on(self.chip_id);
        s.ptr = 0;
        s.select = false;
        s.generation = s.generation.wrapping_add(1);
    }

    fn write_register(&self, s: &mut State, value: u8) {
        let reg = s.ptr;
        s.ptr = s.ptr.wrapping_add(1);
        s.generation = s.generation.wrapping_add(1);
        let page = self.spec.page_of(usize::from(s.regs.page), reg);
        if (self.spec.soft_reset)(page, reg, value) {
            self.reset_registers(s);
            return;
        }
        if let Some((sel, mask)) = self.spec.page_select
            && reg == sel
        {
            let p = value & mask;
            s.regs.page = if usize::from(p) < self.spec.pages {
                p
            } else {
                0
            };
            return;
        }
        if (self.spec.read_only)(page, reg) || self.spec.id_regs.contains(&(page, reg)) {
            return;
        }
        if let Some(p) = s.regs.pages.get_mut(page) {
            p[usize::from(reg)] = value;
        }
    }

    fn read_register(&self, s: &State, reg: u8) -> u8 {
        if let Some((sel, _)) = self.spec.page_select
            && reg == sel
        {
            return s.regs.page;
        }
        s.regs
            .r(self.spec.page_of(usize::from(s.regs.page), reg), reg)
    }

    /// Register `reg` of page `page`, as a debugger sees it.
    #[must_use]
    pub fn register(&self, page: usize, reg: u8) -> u8 {
        self.state.lock().regs.r(page, reg)
    }

    /// What the part's registers decode to, as `(render, streaming)`.
    #[must_use]
    pub fn output(&self) -> (Render, DvpTiming, bool) {
        let d = (self.spec.decode)(&self.state.lock().regs);
        (d.render, d.timing, d.streaming)
    }

    /// The scene this part looks at.
    #[must_use]
    pub fn scene(&self) -> &Arc<Scene> {
        &self.scene
    }
}

impl CameraSensor for Core {
    fn frame(&self) -> Option<Arc<DvpFrame>> {
        let (decoded, generation, live) = {
            let s = self.state.lock();
            (
                (self.spec.decode)(&s.regs),
                s.generation,
                !s.pwdn && !s.resetb_low,
            )
        };
        if !live || !decoded.streaming {
            return None;
        }
        let (image, scene_gen) = self.scene.snapshot();
        if let Some((g, sg, frame)) = self.cache.lock().as_ref()
            && *g == generation
            && *sg == scene_gen
        {
            return frame.clone();
        }
        let frame = Some(Arc::new(convert(image.as_deref(), &decoded)));
        *self.cache.lock() = Some((generation, scene_gen, frame.clone()));
        frame
    }
}

/// The frame a part decoded as `d` drives with `image` in front of it.
fn convert(image: Option<&Image>, d: &Decoded) -> DvpFrame {
    let r = &d.render;
    let lines = super::render(image, r);
    let jpeg = r.format == super::PixelFormat::Jpeg;
    DvpFrame::new(d.timing, r.format.bus_bits(), lines, jpeg)
        .with_line_samples(r.width * r.format.samples_per_pixel())
}

impl I2cSlave for Core {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut s = self.state.lock();
        if s.pwdn || s.resetb_low || address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        s.select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut s = self.state.lock();
        if s.select {
            s.select = false;
            s.ptr = byte;
        } else {
            self.write_register(&mut s, byte);
        }
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let s = self.state.lock();
        self.read_register(&s, s.ptr)
    }

    fn read_ack(&self, _ack: Ack) {
        let mut s = self.state.lock();
        s.ptr = s.ptr.wrapping_add(1);
    }

    fn stop(&self) {
        self.state.lock().select = false;
    }

    fn peek(&self) -> u8 {
        self.read()
    }
}

/// `pwdn` and `resetb`.
#[derive(Debug)]
struct Pins {
    core: Arc<Core>,
}

impl WireSink for Pins {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        let mut s = self.core.state.lock();
        match line {
            LINE_PWDN => s.pwdn = level.is_high(),
            LINE_RESETB => {
                let low = !level.is_high();
                if low && !s.resetb_low {
                    self.core.reset_registers(&mut s);
                }
                s.resetb_low = low;
            }
            _ => {}
        }
        s.generation = s.generation.wrapping_add(1);
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// A camera sensor on SCCB with a DVP output.
pub struct Sensor {
    core: Arc<Core>,
    wires: Arc<SlaveWires>,
    bus: Option<Arc<I2cBus>>,
    port: Arc<DvpPort>,
    /// The `pwdn`/`resetb` sink, built once and handed out by `sink`.
    ///
    /// **A net holds its sinks weakly** (`core::device`): one built in `sink`
    /// and kept by nobody would be dropped the moment it was handed over, and
    /// the wire would deliver to nothing. The pin tells its two lines apart by
    /// line number, so one object serves both.
    pins: Arc<Pins>,
}

impl fmt::Debug for Sensor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Sensor")
            .field("core", &self.core)
            .finish_non_exhaustive()
    }
}

impl Sensor {
    /// Validate `props` and build the part.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if a named host object is already something else.
    pub fn new(props: &Props) -> Result<Sensor> {
        let mut r = props.reader();
        let model = Model::parse(r.require_str("model")?)?;
        let spec = model.spec();
        let address = r.or_range("address", u64::from(spec.address), 0..=0x7f)? as u8;
        let id_max = (1u64 << (8 * spec.id_regs.len() as u32)) - 1;
        let chip_id = r.or_range("chip-id", u64::from(spec.chip_id), 0..=id_max)? as u32;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let scene_name = r.or_str("scene", DEFAULT_SCENE)?.to_string();
        let port_name = r.or_str("port", dvp::DEFAULT_PORT)?.to_string();
        r.finish()?;

        let scene = scene::attach(props, &scene_name)?;
        let port = dvp::attach(props, &port_name)?;
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let core = Arc::new(Core::new(spec, address, chip_id, scene));
        let wires = Arc::new(SlaveWires::new(Arc::clone(&core) as Arc<dyn I2cSlave>));
        let pins = Arc::new(Pins {
            core: Arc::clone(&core),
        });
        Ok(Sensor {
            core,
            wires,
            bus,
            port,
            pins,
        })
    }

    /// The part: its registers and its frame source.
    #[must_use]
    pub fn core(&self) -> &Arc<Core> {
        &self.core
    }

    /// The model.
    #[must_use]
    pub fn model(&self) -> Model {
        self.core.spec.model
    }

    /// This part as a bus device, for a controller that hands it whole bytes.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.core) as Arc<dyn I2cSlave>
    }

    /// The port this part drives.
    #[must_use]
    pub fn port(&self) -> &Arc<DvpPort> {
        &self.port
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a DVP camera sensor on SCCB — OVM7690, OV7740, OV2640, GC0308, GC0328 or GC2145 \
              by `model` — showing a host-supplied picture",
    properties: &[
        PropertySpec {
            name: "model",
            kind: ValueKind::Str,
            required: true,
            summary: "ovm7690, ov7740, ov2640, gc0308, gc0328 or gc2145",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus it sits on, by name; omit when `scl`/`sda` are wired",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "its seven-bit SCCB address (default: the model's)",
        },
        PropertySpec {
            name: "chip-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "what its ID registers read (default: the model's)",
        },
        PropertySpec {
            name: "scene",
            kind: ValueKind::Str,
            required: false,
            summary: "the host camera scene it looks at (default \"camera\")",
        },
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the DVP port it drives (default \"dvp0\")",
        },
    ],
    construct: |props| Ok(Box::new(Sensor::new(props)?)),
};

impl Device for Sensor {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The outward actions: joining the bus and plugging into the port.
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        self.port
            .plug(Arc::clone(&self.core) as Arc<dyn CameraSensor>);
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.core.state.lock();
            // What the pins say is the board's, not the reset's.
            self.core.reset_registers(&mut s);
        }
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.core.state.lock().clone();
        w.write_seq_len(s.regs.pages.len() as u64)?;
        for page in &s.regs.pages {
            w.write_bytes(page)?;
        }
        w.write_u8(s.regs.page)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        w.write_bool(s.pwdn)?;
        w.write_bool(s.resetb_low)?;
        // The picture in front of the lens is machine state: a rewind must
        // see what the lens saw then.
        match self.core.scene.image() {
            None => w.write_bool(false)?,
            Some(image) => {
                w.write_bool(true)?;
                w.write_bytes(&image.encode())?;
            }
        }
        self.wires.snapshot().write(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let pages = r.read_seq_len(256)?;
        if pages != self.core.spec.pages as u64 {
            return Err(Error::State(alloc::format!(
                "a {} snapshot with {pages} register page(s)",
                self.core.spec.model.name()
            )));
        }
        let mut regs = Regs {
            pages: Vec::new(),
            page: 0,
        };
        for _ in 0..pages {
            let bytes = r.read_bytes()?;
            let page: [u8; 256] = bytes.try_into().map_err(|_| {
                Error::State(String::from("a camera sensor page that is not 256 bytes"))
            })?;
            regs.pages.push(page);
        }
        regs.page = r.read_u8()?;
        let ptr = r.read_u8()?;
        let select = r.read_bool()?;
        let pwdn = r.read_bool()?;
        let resetb_low = r.read_bool()?;
        let image: SharedImage = if r.read_bool()? {
            Some(Arc::new(Image::decode(r.read_bytes()?)?))
        } else {
            None
        };
        let bits = SlaveWiresState::read(r)?;
        {
            let mut s = self.core.state.lock();
            // The ID registers are the properties', not the snapshot's.
            let ids = self.core.spec.power_on(self.core.chip_id);
            for &(page, reg) in self.core.spec.id_regs {
                regs.pages[page][usize::from(reg)] = ids.r(page, reg);
            }
            s.regs = regs;
            s.ptr = ptr;
            s.select = select;
            s.pwdn = pwdn;
            s.resetb_low = resetb_low;
            s.generation = s.generation.wrapping_add(1);
        }
        self.core.scene.set(image);
        self.wires.restore(bits);
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        match port {
            line::SCL_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SCL, sources),
                line: line::SCL,
            }),
            line::SDA_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SDA, sources),
                line: line::SDA,
            }),
            PWDN_PIN | RESETB_PIN => {
                // A net starts low and delivers only a change, so a driver
                // that comes up low — the K210 DVP's `cmos_cfg` reset bit is
                // clear at power-on — says nothing. Asked for this sink, the
                // pin is wired, and the part takes the level the net holds
                // until something moves it: `resetb` low is held in reset,
                // `pwdn` low is powered. Otherwise a restore, whose sweep
                // does deliver the level, would find a different part from
                // the one that was saved.
                if port == RESETB_PIN {
                    let mut s = self.core.state.lock();
                    if !s.resetb_low {
                        self.core.reset_registers(&mut s);
                    }
                    s.resetb_low = true;
                    s.generation = s.generation.wrapping_add(1);
                }
                Some(SinkPin {
                    sink: Arc::clone(&self.pins) as Arc<dyn WireSink>,
                    line: if port == PWDN_PIN {
                        LINE_PWDN
                    } else {
                        LINE_RESETB
                    },
                })
            }
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            line::SCL_NAME => self.wires.connect(line::SCL, source),
            line::SDA_NAME => self.wires.connect(line::SDA, source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: alloc::format!(
                        "a camera sensor drives only `{}`/`{}` when its I2C is wired",
                        line::SCL_NAME,
                        line::SDA_NAME
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.wires.announce();
    }
}

impl Instance for Sensor {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sensor::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("model", ValueKind::Str).values(&super::MODEL_NAMES))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("chip-id", ValueKind::Uint))
        .prop(PropSchema::new("scene", ValueKind::Str))
        .prop(PropSchema::new("port", ValueKind::Str))
        .port(PWDN_PIN, PortDir::In)
        .port(RESETB_PIN, PortDir::In)
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}
