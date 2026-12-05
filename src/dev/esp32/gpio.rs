//! GPIO: the pins as wires both ways, the output and enable latches, pin
//! interrupts, and the GPIO matrix's select registers.
//!
//! # What is modelled (ESP32 TRM v5.9 chapter 6, ESP32-S3 TRM v1.8 chapter 6,
//! "IO MUX and GPIO Matrix")
//!
//! * `GPIO_OUT`/`OUT1` with their write-one-to-set and -clear aliases, and
//!   `GPIO_ENABLE`/`ENABLE1` likewise: pins 0–31 in the first word, 32 and
//!   up in the second (40 pins on the ESP32, 49 on the S3).
//! * Each pin's output wire `out<n>` carries its `GPIO_OUT` bit while the
//!   pin is enabled as an output **and** routed to the GPIO output itself —
//!   `GPIO_FUNCn_OUT_SEL` = 256, "simple GPIO output" (TRM §6.4.3), with
//!   `OUT_INV_SEL` inverting it. A pin enabled with a peripheral signal
//!   selected, or not enabled, drives low: peripheral signals are not routed
//!   through the matrix here (the peripherals that use pins — SPI, I2C,
//!   UART — are modelled at the transaction level, on their buses).
//! * `GPIO_IN`/`IN1` read each pin's input wire `in<n>` if one is connected,
//!   and otherwise read back what the pin drives.
//! * Pin interrupts: `GPIO_PINn_INT_TYPE` (rising, falling, any edge, low
//!   level, high level) sets the pin's bit in `GPIO_STATUS`/`STATUS1`;
//!   `STATUS_W1TS`/`W1TC` set and clear it, and a level type sets it again
//!   while the level holds. `GPIO_PINn_INT_ENA` routes it: on the ESP32 bit 2
//!   of the field is the PRO CPU interrupt and bit 0 the APP CPU's (Register
//!   6.31), on the S3 bit 0 is "CPU interrupt enabled" (Register 6.18), the
//!   matrix choosing the core. `irq` is the PRO (or S3) interrupt source,
//!   `app-irq` the ESP32's APP one; `GPIO_PCPU_INT`/`ACPU_INT` show them.
//!   The NMI and SDIO variants are stored.
//! * `GPIO_STRAP` reads the board's strapping value (`strap` property).
//! * The input select registers, the pad drivers and everything else are
//!   stored.
//!
//! IO_MUX, which picks each pad's function, is not modelled here: the
//! machine files map its window as plain storage, since a pin's behaviour in
//! this model depends only on the GPIO matrix's registers above.

use alloc::boxed::Box;
use alloc::format;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, OutPin, Window, merge, port_index};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.gpio";

const STATE_VERSION: u32 = 1;

/// The register window: the GPIO block up to the sigma-delta registers at
/// `0xf00`, which are a separate block.
pub const WINDOW_LEN: u64 = 0x800;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

const OUT: u32 = 0x04;
const OUT1: u32 = 0x10;
const ENABLE: u32 = 0x20;
const ENABLE1: u32 = 0x2c;
const STRAP: u32 = 0x38;
const IN: u32 = 0x3c;
const IN1: u32 = 0x40;
const STATUS: u32 = 0x44;
const STATUS1: u32 = 0x50;

/// "Simple GPIO output" in `GPIO_FUNCn_OUT_SEL`.
pub const SIMPLE_OUTPUT: u32 = 0x100;

/// Where a chip's registers are.
#[derive(Debug, Clone, Copy)]
struct Layout {
    pins: usize,
    /// `GPIO_PIN0_REG`.
    pin0: u32,
    /// `GPIO_FUNC0_OUT_SEL_CFG_REG`.
    out_sel0: u32,
    /// `GPIO_PCPU_INT_REG`, `GPIO_ACPU_INT_REG` (ESP32 only).
    pcpu_int: u32,
    acpu_int: Option<u32>,
    pcpu_int1: u32,
    acpu_int1: Option<u32>,
}

const fn layout(chip: Chip) -> Layout {
    match chip {
        Chip::Esp32 => Layout {
            pins: 40,
            pin0: 0x88,
            out_sel0: 0x530,
            pcpu_int: 0x68,
            acpu_int: Some(0x60),
            pcpu_int1: 0x7c,
            acpu_int1: Some(0x74),
        },
        Chip::Esp32S3 => Layout {
            pins: 49,
            pin0: 0x74,
            out_sel0: 0x554,
            pcpu_int: 0x5c,
            acpu_int: None,
            pcpu_int1: 0x68,
            acpu_int1: None,
        },
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u32>,
    /// Input levels from wires, one bit per pin.
    net: u64,
    /// Which pins have an input wire.
    wired: u64,
    /// Levels last seen, for edges.
    last: u64,
}

struct Shared {
    chip: Chip,
    lay: Layout,
    strap: u32,
    state: Mutex<State>,
    outs: Vec<OutPin>,
    irq: OutPin,
    app_irq: OutPin,
    pins: Mutex<Vec<Arc<InputPin>>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl State {
    fn reset(chip: Chip, strap: u32) -> State {
        let lay = layout(chip);
        let mut regs = alloc::vec![0u32; WORDS];
        for n in 0..lay.pins as u32 {
            regs[((lay.out_sel0 + 4 * n) / 4) as usize] = SIMPLE_OUTPUT;
        }
        regs[(STRAP / 4) as usize] = strap;
        State {
            regs,
            net: 0,
            wired: 0,
            last: 0,
        }
    }

    fn reg(&self, off: u32) -> u32 {
        self.regs[(off / 4) as usize]
    }

    fn word(&self, lo: u32, hi: u32) -> u64 {
        u64::from(self.reg(lo)) | (u64::from(self.reg(hi)) << 32)
    }

    /// What each pin drives (`None` bits are low).
    fn driven(&self, lay: Layout) -> u64 {
        let out = self.word(OUT, OUT1);
        let en = self.word(ENABLE, ENABLE1);
        let mut v = 0u64;
        for n in 0..lay.pins {
            let sel = self.reg(lay.out_sel0 + 4 * n as u32);
            if en & (1 << n) == 0 || sel & 0x1ff != SIMPLE_OUTPUT {
                continue;
            }
            let bit = (out >> n) & 1 != 0;
            let inv = sel & (1 << 9) != 0;
            if bit != inv {
                v |= 1 << n;
            }
        }
        v
    }

    /// The level each pin reads.
    fn level(&self, lay: Layout) -> u64 {
        (self.net & self.wired) | (self.driven(lay) & !self.wired)
    }

    fn pin_cfg(&self, lay: Layout, n: usize) -> u32 {
        self.reg(lay.pin0 + 4 * n as u32)
    }

    fn status(&self) -> u64 {
        self.word(STATUS, STATUS1)
    }

    fn set_status(&mut self, v: u64) {
        self.regs[(STATUS / 4) as usize] = v as u32;
        self.regs[(STATUS1 / 4) as usize] = (v >> 32) as u32;
    }

    /// Latch edges and levels into `STATUS` against the levels now.
    fn detect(&mut self, lay: Layout) {
        let now = self.level(lay);
        let mut status = self.status();
        for n in 0..lay.pins {
            let (was, is) = ((self.last >> n) & 1 != 0, (now >> n) & 1 != 0);
            let hit = match (self.pin_cfg(lay, n) >> 7) & 7 {
                1 => !was && is,
                2 => was && !is,
                3 => was != is,
                4 => !is,
                5 => is,
                _ => false,
            };
            if hit {
                status |= 1 << n;
            }
        }
        self.set_status(status);
        self.last = now;
    }

    /// `(pro, app)`: the pins whose status is routed to each.
    fn routed(&self, chip: Chip, lay: Layout) -> (u64, u64) {
        let status = self.status();
        let (mut pro, mut app) = (0u64, 0u64);
        for n in 0..lay.pins {
            if status & (1 << n) == 0 {
                continue;
            }
            let ena = (self.pin_cfg(lay, n) >> 13) & 0x1f;
            match chip {
                Chip::Esp32 => {
                    if ena & 0b100 != 0 {
                        pro |= 1 << n;
                    }
                    if ena & 0b001 != 0 {
                        app |= 1 << n;
                    }
                }
                Chip::Esp32S3 => {
                    if ena & 1 != 0 {
                        pro |= 1 << n;
                    }
                }
            }
        }
        (pro, app)
    }
}

impl Shared {
    /// Re-detect, then drive the pins and the interrupt lines. No lock held.
    fn refresh(&self) {
        let (driven, pro, app) = {
            let mut s = self.state.lock();
            s.detect(self.lay);
            let (pro, app) = s.routed(self.chip, self.lay);
            (s.driven(self.lay), pro, app)
        };
        for (n, pin) in self.outs.iter().enumerate() {
            pin.drive(driven & (1 << n) != 0);
        }
        self.irq.drive(pro != 0);
        self.app_irq.drive(app != 0);
    }
}

struct Regs(Arc<Shared>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let sh = &self.0;
        let lay = sh.lay;
        let s = sh.state.lock();
        match offset {
            IN => s.level(lay) as u32,
            IN1 => (s.level(lay) >> 32) as u32,
            o if o == lay.pcpu_int => s.routed(sh.chip, lay).0 as u32,
            o if o == lay.pcpu_int1 => (s.routed(sh.chip, lay).0 >> 32) as u32,
            o if Some(o) == lay.acpu_int => s.routed(sh.chip, lay).1 as u32,
            o if Some(o) == lay.acpu_int1 => (s.routed(sh.chip, lay).1 >> 32) as u32,
            0x08 | 0x0c | 0x14 | 0x18 | 0x24 | 0x28 | 0x30 | 0x34 | 0x48 | 0x4c | 0x54 | 0x58 => 0,
            o => s.reg(o),
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let sh = &self.0;
        {
            let mut s = sh.state.lock();
            let v = value & mask;
            let r = &mut s.regs;
            let idx = |o: u32| (o / 4) as usize;
            match offset {
                // The set/clear aliases: OUT, OUT1, ENABLE, ENABLE1, STATUS,
                // STATUS1 each have one at +4 (set) and +8 (clear).
                0x08 | 0x14 | 0x24 | 0x30 | 0x48 | 0x54 => r[idx(offset - 4)] |= v,
                0x0c | 0x18 | 0x28 | 0x34 | 0x4c | 0x58 => r[idx(offset - 8)] &= !v,
                STRAP | IN | IN1 => {}
                o => r[idx(o)] = merge(r[idx(o)], value, mask),
            }
        }
        sh.refresh();
    }
}

/// One input wire.
struct InputPin {
    shared: alloc::sync::Weak<Shared>,
    n: usize,
    inputs: FanIn,
}

impl fmt::Debug for InputPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InputPin").field("n", &self.n).finish()
    }
}

impl WireSink for InputPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        let Some(sh) = self.shared.upgrade() else {
            return;
        };
        {
            let mut s = sh.state.lock();
            if high {
                s.net |= 1 << self.n;
            } else {
                s.net &= !(1 << self.n);
            }
        }
        sh.refresh();
    }
}

/// The GPIO block.
pub struct Gpio {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl fmt::Debug for Gpio {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Gpio")
            .field("shared", &self.shared)
            .finish_non_exhaustive()
    }
}

impl Gpio {
    /// A GPIO block for `chip` with strapping value `strap`.
    #[must_use]
    pub fn with_chip(chip: Chip, strap: u32) -> Gpio {
        let lay = layout(chip);
        let shared = Arc::new(Shared {
            chip,
            lay,
            strap,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip, strap)),
            outs: (0..lay.pins).map(|_| OutPin::default()).collect(),
            irq: OutPin::default(),
            app_irq: OutPin::default(),
            pins: Mutex::new(Vec::new()),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::new(Regs(Arc::clone(&shared))))) as Arc<dyn MemOps>,
        ));
        Gpio { shared, region }
    }

    /// Build one from properties: `chip` and `strap` (what `GPIO_STRAP`
    /// reads, default `0x13`). The boot mode the strapping pins select is
    /// the mask ROM's to act on, and this board does not run the ROM, so the
    /// value is only reported.
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<Gpio> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        let strap = r.or_range("strap", 0x13u64, 0..=0xffff)? as u32;
        r.finish()?;
        Ok(Gpio::with_chip(chip, strap))
    }

    /// How many pins.
    #[must_use]
    pub fn pins(&self) -> usize {
        self.shared.lay.pins
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        Regs(Arc::clone(&self.shared)).read(offset & !3, true)
    }
}

/// The `esp32.gpio` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 GPIO: pins as wires both ways, output and enable latches, pin interrupts, the matrix's selects",
    properties: &[
        PropertySpec {
            name: "chip",
            kind: ValueKind::Str,
            required: false,
            summary: "the register layout: `esp32` (default) or `esp32s3`",
        },
        PropertySpec {
            name: "strap",
            kind: ValueKind::Uint,
            required: false,
            summary: "what GPIO_STRAP reads (default 0x13)",
        },
    ],
    construct: |props| Ok(Box::new(Gpio::new(props)?)),
};

impl Device for Gpio {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.shared.state.lock();
            let (net, wired) = (s.net, s.wired);
            *s = State::reset(self.shared.chip, self.shared.strap);
            s.net = net;
            s.wired = wired;
            s.last = s.level(self.shared.lay);
        }
        self.shared.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let n = port_index(port, "in", self.shared.lay.pins)?;
        {
            let mut s = self.shared.state.lock();
            s.wired |= 1 << n;
            s.net &= !(1 << n);
            s.last = s.level(self.shared.lay);
        }
        let pin = Arc::new(InputPin {
            shared: Arc::downgrade(&self.shared),
            n,
            inputs: FanIn::new(sources),
        });
        self.shared.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin,
            line: n as u32,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "irq" => self.shared.irq.connect(source),
            "app-irq" => self.shared.app_irq.connect(source),
            _ => match port_index(port, "out", self.shared.lay.pins) {
                Some(n) => self.shared.outs[n].connect(source),
                None => {
                    return Err(super::no_port(
                        CLASS_NAME,
                        port,
                        "`irq`, `app-irq` and `out0`.. one per pin",
                    ));
                }
            },
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        for p in &self.shared.outs {
            p.forget();
        }
        self.shared.irq.forget();
        self.shared.app_irq.forget();
        self.shared.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock().clone();
        for v in &s.regs {
            w.write_u32(*v)?;
        }
        w.write_u64(s.last)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut regs = Vec::with_capacity(WORDS);
        for _ in 0..WORDS {
            regs.push(r.read_u32()?);
        }
        let last = r.read_u64()?;
        if last >> self.shared.lay.pins != 0 {
            return Err(Error::State(format!(
                "{CLASS_NAME}: a level on a pin that does not exist"
            )));
        }
        {
            let mut s = self.shared.state.lock();
            s.regs = regs;
            s.last = last;
        }
        for p in &self.shared.outs {
            p.forget();
        }
        self.shared.irq.forget();
        self.shared.app_irq.forget();
        Ok(())
    }

    fn after_load(&self) {
        // The input wires have been delivered again; edges between the saved
        // levels and theirs are not edges.
        {
            let mut s = self.shared.state.lock();
            s.last = s.level(self.shared.lay);
        }
        self.shared.refresh();
    }
}

impl Instance for Gpio {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpio::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut s = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .prop(PropSchema::new("strap", ValueKind::Uint).range(0, 0xffff))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
        .port("app-irq", PortDir::Out);
    for n in 0..49 {
        s = s
            .port(format!("in{n}"), PortDir::In)
            .port(format!("out{n}"), PortDir::Out);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::wire::{Wire, WireIdAllocator};
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    fn w(g: &Gpio, off: u32, v: u32) {
        Regs(Arc::clone(&g.shared)).write(off, v, !0);
    }

    #[test]
    fn an_enabled_simple_output_drives_its_wire() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let g = Gpio::with_chip(chip, 0x13);
            let p13 = Probe::new();
            let p33 = Probe::new();
            g.connect("out13", probe_wire(&p13)).unwrap();
            g.connect("out33", probe_wire(&p33)).unwrap();
            g.announce("");
            w(&g, OUT + 4, 1 << 13);
            assert!(!p13.high(), "not enabled");
            w(&g, ENABLE + 4, 1 << 13);
            assert!(p13.high());
            assert_eq!(g.peek(IN) & (1 << 13), 1 << 13, "reads back");
            w(&g, OUT + 8, 1 << 13);
            assert!(!p13.high());
            w(&g, ENABLE1 + 4, 1 << 1);
            w(&g, OUT1 + 4, 1 << 1);
            assert!(p33.high());
            // A peripheral signal selected: the GPIO latch no longer drives.
            let lay = layout(chip);
            w(&g, lay.out_sel0 + 4 * 33, 63);
            assert!(!p33.high());
            assert_eq!(g.peek(STRAP), 0x13);
        }
    }

    #[test]
    fn an_input_edge_sets_status_and_raises_the_routed_interrupt() {
        let g = Gpio::with_chip(Chip::Esp32, 0);
        let irq = Probe::new();
        let app = Probe::new();
        g.connect("irq", probe_wire(&irq)).unwrap();
        g.connect("app-irq", probe_wire(&app)).unwrap();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let pin = g.sink("in38", &[id]).unwrap();
        let wire = Wire::builder()
            .source(id)
            .sink(pin.sink, pin.line)
            .build_shared();
        g.announce("");
        let lay = layout(Chip::Esp32);
        // Falling edge, routed to the PRO CPU (INT_ENA bit 2).
        w(&g, lay.pin0 + 4 * 38, (2 << 7) | (0b100 << 13));
        wire.set(id, Level::High);
        assert!(!irq.high());
        wire.set(id, Level::Low);
        assert!(irq.high() && !app.high());
        assert_eq!(g.peek(STATUS1), 1 << 6);
        assert_eq!(g.peek(lay.pcpu_int1), 1 << 6);
        w(&g, STATUS1 + 8, 1 << 6);
        assert!(!irq.high());
        // A high-level type re-asserts while the level holds.
        w(&g, lay.pin0 + 4 * 38, (5 << 7) | (0b001 << 13));
        wire.set(id, Level::High);
        assert!(app.high());
        w(&g, STATUS1 + 8, 1 << 6);
        assert!(app.high(), "the level still holds");
        assert_eq!(g.peek(IN1) & (1 << 6), 1 << 6);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let g = Gpio::with_chip(Chip::Esp32S3, 0x8);
        w(&g, ENABLE + 4, 0xff);
        w(&g, OUT, 0x5a);
        let restored = Gpio::with_chip(Chip::Esp32S3, 0x8);
        snapshot_round_trip(&g, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.peek(OUT), 0x5a);
    }
}
