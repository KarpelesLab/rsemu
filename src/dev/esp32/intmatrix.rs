//! The interrupt matrix: every peripheral interrupt source routed to any of
//! each core's 32 interrupt inputs.
//!
//! # What it does (ESP32 TRM v5.9 chapter 8, ESP32-S3 TRM v1.8 chapter 9)
//!
//! Each source has one map register per core, a 5-bit CPU interrupt number.
//! A source mapped to a *peripheral* interrupt number drives that input of
//! that core; several sources mapped to one number are ORed (§8.3.3: "Any of
//! these peripheral interrupts will trigger CPU Interrupt_P"). The numbers
//! of the core's own interrupts — 6, 7, 11, 15, 16 and 29, the timers, the
//! software and profiling interrupts — are connected to nothing, so mapping a
//! source to one of them is how a source is disabled, and every map register
//! resets to 16 (`*_MAP` default `5'd16`). The status registers show each
//! source's level, three words on the ESP32 (69 sources), four on the S3
//! (99 sources).
//!
//! A source can also be one core's alone: port `pro-src<n>` or `app-src<n>`
//! instead of `src<n>`. The ESP32's GPIO block raises two interrupts behind
//! one source number — `GPIO_INTERRUPT_PRO` reaches the PRO CPU's map
//! register for source 22 and `GPIO_INTERRUPT_APP` the APP CPU's (TRM v5.9
//! Table 8.3-1, and the GPIO pin's `INT_ENA`, Register 6.31) — so a pin
//! enabled for one core interrupts that core only. The status words show
//! the OR of what either core sees.
//!
//! Whether a CPU input is level or edge sensitive is the core's business
//! (its interrupt table, ESP32 TRM Table 8.3-2): the matrix only ORs levels,
//! and the processor latches the rising edge of an edge-type input.
//!
//! The NMI mask a PID controller can raise (§8.3.4) is not modelled; nothing
//! here has a PID controller.
//!
//! # Where it lives
//!
//! On the ESP32 the matrix is part of the DPORT register block
//! ([`super::dport`]): map registers at `0x104` (PRO) and `0x218` (APP),
//! status at `0xec` and `0xf8`. On the S3 it is a block of its own at
//! `0x600c2000`, core 0's registers at offset `0`, core 1's at `0x800`
//! (`interrupt_core0_reg.h`, `interrupt_core1_reg.h`): map registers from
//! `0x000`, status at `0x18c`, a clock gate at `0x19c` and the date at
//! `0x7fc`. [`IntMatrix`] is the routing both share; `esp32s3.intmatrix` is
//! the S3's block.

use alloc::boxed::Box;
use alloc::format;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, OutPin, Window, merge, port_index};
use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::Props;
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::Instance;

/// How many sources the ESP32's matrix has (TRM v5.9 Table 8.3-1).
pub const ESP32_SOURCES: usize = 69;

/// How many sources the S3's has (`interrupt_core0_reg.h`, `*_MAP_REG`
/// from `0x000` to `0x188`).
pub const ESP32S3_SOURCES: usize = 99;

/// The CPU interrupt numbers no source can reach (ESP32 TRM §8.3.3, the
/// "Num_I" list; the S3's Table 9.3-1 has the same internal interrupts).
pub const INTERNAL: u32 = (1 << 6) | (1 << 7) | (1 << 11) | (1 << 15) | (1 << 16) | (1 << 29);

/// What a map register resets to: 16, a timer interrupt, so connected to
/// nothing.
pub const MAP_RESET: u8 = 16;

/// The routing, shared by the ESP32's DPORT and the S3's matrix block.
pub struct IntMatrix {
    sources: usize,
    state: Mutex<Routing>,
    outs: [Vec<OutPin>; 2],
    pins: Mutex<Vec<Arc<SourcePin>>>,
}

/// The guest-visible state.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Routing {
    /// Source levels, one bit each.
    levels: [u32; 4],
    /// Levels of sources that reach one core only (`pro-src<n>`,
    /// `app-src<n>`).
    only: [[u32; 4]; 2],
    /// Each core's map registers.
    map: [Vec<u8>; 2],
}

impl fmt::Debug for IntMatrix {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("IntMatrix");
        s.field("sources", &self.sources);
        if let Some(r) = self.state.try_lock() {
            s.field("levels", &r.levels);
        }
        s.finish_non_exhaustive()
    }
}

impl IntMatrix {
    /// A matrix of `sources` sources, every one disconnected.
    #[must_use]
    pub fn new(sources: usize) -> IntMatrix {
        assert!(sources <= 128);
        IntMatrix {
            sources,
            state: Mutex::with_rank(
                LockRank::DEVICE,
                Routing {
                    levels: [0; 4],
                    only: [[0; 4]; 2],
                    map: [
                        alloc::vec![MAP_RESET; sources],
                        alloc::vec![MAP_RESET; sources],
                    ],
                },
            ),
            outs: [
                (0..32).map(|_| OutPin::default()).collect(),
                (0..32).map(|_| OutPin::default()).collect(),
            ],
            pins: Mutex::new(Vec::new()),
        }
    }

    /// How many sources.
    #[must_use]
    pub fn sources(&self) -> usize {
        self.sources
    }

    /// Each core's 32 input levels as the matrix drives them.
    fn compute(r: &Routing, sources: usize) -> [u32; 2] {
        let mut out = [0u32; 2];
        for n in 0..sources {
            let bit = 1 << (n % 32);
            for (core, word) in out.iter_mut().enumerate() {
                if (r.levels[n / 32] | r.only[core][n / 32]) & bit == 0 {
                    continue;
                }
                let to = u32::from(r.map[core][n] & 31);
                *word |= 1 << to;
            }
        }
        [out[0] & !INTERNAL, out[1] & !INTERNAL]
    }

    /// The levels the outputs should carry now.
    #[must_use]
    pub fn outputs(&self) -> [u32; 2] {
        Self::compute(&self.state.lock(), self.sources)
    }

    /// Drive every output to what the routing says. Never with a lock held.
    pub fn refresh(&self) {
        let levels = self.outputs();
        for (core, word) in levels.iter().enumerate() {
            for (i, pin) in self.outs[core].iter().enumerate() {
                pin.drive(word & (1 << i) != 0);
            }
        }
    }

    /// Set source `n`'s level.
    pub fn set_source(&self, n: usize, high: bool) {
        self.set_level(None, n, high);
    }

    /// Set source `n`'s level as one core sees it alone (`core` 0, the PRO
    /// CPU or core 0, or 1), or as both do.
    pub fn set_level(&self, core: Option<usize>, n: usize, high: bool) {
        if n >= self.sources {
            return;
        }
        {
            let mut r = self.state.lock();
            let bit = 1u32 << (n % 32);
            let word = match core {
                Some(c) if c < 2 => &mut r.only[c][n / 32],
                Some(_) => return,
                None => &mut r.levels[n / 32],
            };
            if high {
                *word |= bit;
            } else {
                *word &= !bit;
            }
        }
        self.refresh();
    }

    /// Whether source `n` is high.
    #[must_use]
    pub fn source(&self, n: usize) -> bool {
        n < self.sources && self.status(n / 32) & (1 << (n % 32)) != 0
    }

    /// Core `core`'s map register for source `n`.
    #[must_use]
    pub fn map(&self, core: usize, n: usize) -> u32 {
        self.state
            .lock()
            .map
            .get(core)
            .and_then(|m| m.get(n))
            .map_or(0, |v| u32::from(*v))
    }

    /// Write core `core`'s map register for source `n`.
    pub fn set_map(&self, core: usize, n: usize, value: u32, mask: u32) {
        {
            let mut r = self.state.lock();
            let Some(slot) = r.map.get_mut(core).and_then(|m| m.get_mut(n)) else {
                return;
            };
            *slot = (merge(u32::from(*slot), value, mask) & 31) as u8;
        }
        self.refresh();
    }

    /// Status word `w`: sources `32w..32w+31`'s levels.
    #[must_use]
    pub fn status(&self, w: usize) -> u32 {
        let r = self.state.lock();
        let shared = r.levels.get(w).copied().unwrap_or(0);
        shared | r.only[0].get(w).copied().unwrap_or(0) | r.only[1].get(w).copied().unwrap_or(0)
    }

    /// Every map register back to 16; the source levels are their drivers'.
    pub fn reset(&self) {
        {
            let mut r = self.state.lock();
            for m in &mut r.map {
                m.fill(MAP_RESET);
            }
        }
        self.refresh();
    }

    /// The sink for port `src<n>`, or `pro-src<n>`/`app-src<n>` for a
    /// source only that core sees.
    pub fn sink(self: &Arc<Self>, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let (core, n) = if let Some(n) = port_index(port, "src", self.sources) {
            (None, n)
        } else if let Some(n) = port_index(port, "pro-src", self.sources) {
            (Some(0), n)
        } else {
            (Some(1), port_index(port, "app-src", self.sources)?)
        };
        let pin = Arc::new(SourcePin {
            matrix: Arc::downgrade(self),
            core,
            n,
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin,
            line: n as u32,
        })
    }

    /// Connect output `pro-int<n>` or `app-int<n>`. `Ok(false)` if `port` is
    /// neither.
    pub fn connect(&self, port: &str, source: WireSource) -> bool {
        let (core, n) = if let Some(n) = port_index(port, "pro-int", 32) {
            (0, n)
        } else if let Some(n) = port_index(port, "app-int", 32) {
            (1, n)
        } else {
            return false;
        };
        self.outs[core][n].connect(source);
        true
    }

    /// Deliver every output again.
    pub fn announce(&self) {
        for core in &self.outs {
            for pin in core {
                pin.forget();
            }
        }
        self.refresh();
    }

    /// Save the map registers.
    ///
    /// # Errors
    ///
    /// If the writer refuses.
    pub fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let r = self.state.lock();
        for m in &r.map {
            w.write_bytes(m)?;
        }
        Ok(())
    }

    /// Restore what [`save`](IntMatrix::save) wrote.
    ///
    /// # Errors
    ///
    /// If the chunk is short or the wrong shape.
    pub fn load(&self, rd: &mut ChunkReader<'_>) -> Result<()> {
        let mut maps = [Vec::new(), Vec::new()];
        for m in &mut maps {
            *m = rd.read_bytes()?.to_vec();
            if m.len() != self.sources {
                return Err(Error::State(format!(
                    "interrupt matrix: {} map registers, expected {}",
                    m.len(),
                    self.sources
                )));
            }
            for v in m.iter_mut() {
                *v &= 31;
            }
        }
        self.state.lock().map = maps;
        self.announce();
        Ok(())
    }

    /// The ports, for a schema.
    pub(crate) fn schema_ports(
        mut schema: crate::machine::validate::ClassSchema,
        sources: usize,
    ) -> crate::machine::validate::ClassSchema {
        use crate::machine::validate::PortDir;
        for n in 0..sources {
            schema = schema
                .port(format!("src{n}"), PortDir::In)
                .port(format!("pro-src{n}"), PortDir::In)
                .port(format!("app-src{n}"), PortDir::In);
        }
        for n in 0..32 {
            schema = schema
                .port(format!("pro-int{n}"), PortDir::Out)
                .port(format!("app-int{n}"), PortDir::Out);
        }
        schema
    }
}

/// One source input.
struct SourcePin {
    matrix: alloc::sync::Weak<IntMatrix>,
    /// The one core this source reaches, or both.
    core: Option<usize>,
    n: usize,
    inputs: FanIn,
}

impl fmt::Debug for SourcePin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SourcePin").field("n", &self.n).finish()
    }
}

impl WireSink for SourcePin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if let Some(m) = self.matrix.upgrade() {
            m.set_level(self.core, self.n, high);
        }
    }
}

// ---------------------------------------------------------------------------
// The S3's block
// ---------------------------------------------------------------------------

/// The class name.
pub const CLASS_NAME: &str = "esp32s3.intmatrix";

const STATE_VERSION: u32 = 1;

/// The block: two 2 KiB halves, one per core.
pub const WINDOW_LEN: u64 = 0x1000;

const S3_STATUS: u32 = 0x18c;
const S3_CLOCK_GATE: u32 = 0x19c;
const S3_DATE: u32 = 0x7fc;
/// `INTERRUPT_CORE0_INTERRUPT_DATE` reset value.
const S3_DATE_VALUE: u32 = 0x0201_2300;

#[derive(Debug)]
struct S3Regs {
    matrix: Arc<IntMatrix>,
    clock_gate: Mutex<[u32; 2]>,
}

impl Block for S3Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let core = (offset / 0x800) as usize;
        let off = offset % 0x800;
        match off {
            o if o < S3_STATUS && ((o / 4) as usize) < self.matrix.sources() => {
                self.matrix.map(core, (o / 4) as usize)
            }
            o @ S3_STATUS..=0x198 => self.matrix.status(((o - S3_STATUS) / 4) as usize),
            S3_CLOCK_GATE => self.clock_gate.lock()[core],
            S3_DATE => S3_DATE_VALUE,
            _ => 0,
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let core = (offset / 0x800) as usize;
        let off = offset % 0x800;
        match off {
            o if o < S3_STATUS && ((o / 4) as usize) < self.matrix.sources() => {
                self.matrix.set_map(core, (o / 4) as usize, value, mask);
            }
            S3_CLOCK_GATE => {
                let mut g = self.clock_gate.lock();
                g[core] = merge(g[core], value, mask) & 1;
            }
            _ => {}
        }
    }
}

/// The ESP32-S3's interrupt matrix block.
pub struct S3IntMatrix {
    regs: Arc<S3Regs>,
    region: RegionRef,
}

impl fmt::Debug for S3IntMatrix {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("S3IntMatrix")
            .field("matrix", &self.regs.matrix)
            .finish_non_exhaustive()
    }
}

impl S3IntMatrix {
    /// A matrix out of reset.
    #[must_use]
    pub fn with_defaults() -> S3IntMatrix {
        let regs = Arc::new(S3Regs {
            matrix: Arc::new(IntMatrix::new(ESP32S3_SOURCES)),
            clock_gate: Mutex::with_rank(LockRank::DEVICE, [1, 1]),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        S3IntMatrix { regs, region }
    }

    /// Build one from properties; it takes none.
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<S3IntMatrix> {
        props.reader().finish()?;
        Ok(S3IntMatrix::with_defaults())
    }

    /// The routing.
    #[must_use]
    pub fn matrix(&self) -> &Arc<IntMatrix> {
        &self.regs.matrix
    }
}

/// The `esp32s3.intmatrix` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 interrupt matrix: 99 peripheral sources routed to each core's 32 interrupt inputs",
    properties: &[],
    construct: |props| Ok(Box::new(S3IntMatrix::new(props)?)),
};

impl Device for S3IntMatrix {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.clock_gate.lock() = [1, 1];
        self.regs.matrix.reset();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        self.regs.matrix.sink(port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if self.regs.matrix.connect(port, source) {
            Ok(())
        } else {
            Err(super::no_port(
                CLASS_NAME,
                port,
                "`pro-int0`..`pro-int31` and `app-int0`..`app-int31`",
            ))
        }
    }

    fn announce(&self, _port: &str) {
        self.regs.matrix.announce();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.regs.matrix.save(w)?;
        let g = *self.regs.clock_gate.lock();
        w.write_u32(g[0])?;
        w.write_u32(g[1])
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.matrix.load(r)?;
        let g = [r.read_u32()? & 1, r.read_u32()? & 1];
        *self.regs.clock_gate.lock() = g;
        Ok(())
    }
}

impl Instance for S3IntMatrix {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(S3IntMatrix::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::ClassSchema;
    let schema = ClassSchema::new(CLASS_NAME).region("").region("regs");
    IntMatrix::schema_ports(schema, ESP32S3_SOURCES)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    #[test]
    fn a_source_reaches_the_input_its_map_names_and_internal_numbers_nothing() {
        let m = S3IntMatrix::with_defaults();
        let probes: Vec<_> = (0..32)
            .map(|n| {
                let p = Probe::new();
                m.connect(&format!("pro-int{n}"), probe_wire(&p)).unwrap();
                p
            })
            .collect();
        let app = Probe::new();
        m.connect("app-int5", probe_wire(&app)).unwrap();
        let mx = m.matrix();
        // UART0 is source 27 on the S3.
        mx.set_source(27, true);
        assert!(probes.iter().all(|p| !p.high()), "16 is internal");
        mx.set_map(0, 27, 3, !0);
        assert!(probes[3].high());
        assert_eq!(mx.status(0), 1 << 27);
        // Two sources ORed onto one input.
        mx.set_map(0, 50, 3, !0);
        mx.set_source(50, true);
        mx.set_source(27, false);
        assert!(probes[3].high());
        mx.set_source(50, false);
        assert!(!probes[3].high());
        // The other core has its own map.
        mx.set_map(1, 50, 5, !0);
        mx.set_source(50, true);
        assert!(app.high());
        // Mapping to an internal number disconnects.
        mx.set_map(1, 50, 29, !0);
        assert!(!app.high());
    }

    #[test]
    fn a_source_one_core_owns_reaches_only_that_core() {
        let m = S3IntMatrix::with_defaults();
        let (pro, app) = (Probe::new(), Probe::new());
        m.connect("pro-int3", probe_wire(&pro)).unwrap();
        m.connect("app-int4", probe_wire(&app)).unwrap();
        let mx = m.matrix();
        // As the ESP32's GPIO interrupt: one source number, both cores
        // mapping it, each core's half driven on its own.
        mx.set_map(0, 22, 3, !0);
        mx.set_map(1, 22, 4, !0);
        mx.set_level(Some(1), 22, true);
        assert!(
            app.high() && !pro.high(),
            "the APP half reaches the APP CPU only"
        );
        assert_eq!(mx.status(0) & (1 << 22), 1 << 22, "status shows either");
        mx.set_level(Some(1), 22, false);
        mx.set_level(Some(0), 22, true);
        assert!(pro.high() && !app.high());
        mx.set_level(Some(0), 22, false);
        assert!(!pro.high() && !app.high());
    }

    #[test]
    fn the_registers_are_where_the_header_puts_them() {
        let m = S3IntMatrix::with_defaults();
        let regs = &m.regs;
        assert_eq!(regs.read(0x000, false), 16);
        assert_eq!(regs.read(0x188, false), 16, "the last source");
        regs.write(0x800 + 4 * 57, 9, !0);
        assert_eq!(m.matrix().map(1, 57), 9);
        assert_eq!(m.matrix().map(0, 57), 16);
        m.matrix().set_source(98, true);
        assert_eq!(regs.read(0x198, false), 1 << 2);
        assert_eq!(regs.read(0x7fc, false), 0x0201_2300);
        assert_eq!(regs.read(0x19c, false), 1);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let m = S3IntMatrix::with_defaults();
        m.matrix().set_map(0, 3, 1, !0);
        m.matrix().set_map(1, 90, 31, !0);
        let restored = S3IntMatrix::with_defaults();
        snapshot_round_trip(&m, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.matrix().map(1, 90), 31);
    }
}
