//! The STM32L4+ **OCTOSPI I/O manager** (OCTOSPIM): which OCTOSPI drives which
//! set of pins.
//!
//! An STM32L4R/L4S has two OCTOSPI controllers and two *ports* — two sets of
//! `CLK`, `NCS`, `DQS` and `IO[7:0]` pins — and between them a matrix that
//! assigns each port's signals to either controller (RM0432 Rev 9 §20.4.2:
//! "Any OCTOSPIM_Pn_NCS can be mapped independently to OCTOSPI1_NCS or
//! OCTOSPI2_NCS", and the same for the clock, `DQS` and the two four-line
//! halves of the data bus). A memory is soldered to a *port*, so the matrix is
//! what decides which controller's frames reach it. "In the default
//! out-of-reset configuration, all the OCTOSPI1 … and OCTOSPI2 … signals are
//! mapped, respectively, on Port 1 and on Port 2" — which is where `PnCR`'s
//! reset values put them.
//!
//! # How it sits on the SPI fabric
//!
//! As a bridge. Each controller is an [`stm32.octospi`](super::octospi) on an
//! SPI bus of its own (`bus1`, `bus2`), and this device is the one slave on
//! chip select 0 of both. A memory sits on chip select 0 of a *port* bus
//! (`port1`, `port2`). A frame a controller starts is forwarded to every port
//! whose chip select and clock the matrix gives that controller, and to no
//! other:
//!
//! ```text
//! object ospi1  "stm32.octospi"  { link = "transactional", bus = "ospi1" }
//! object ospim  "st.octospim"    { bus1 = "ospi1", bus2 = "ospi2",
//!                                  port1 = "ospi-p1", port2 = "ospi-p2" }
//! object psram  "psram.qspi"     { bus = "ospi-p1", cs = 0, size = 8M }
//! ```
//!
//! # What a port needs from a controller
//!
//! A port is driven by OCTOSPI*k* when its `NCSEN` and `CLKEN` are set and
//! `NCSSRC` and `CLKSRC` both name *k*: without its chip select a memory is
//! never selected, and without a clock it shifts nothing. The data lines are
//! then checked per phase, by the width the controller clocked it at: one,
//! two or four lines need `IOLEN` with `IOLSRC` naming *k*'s `IO[3:0]`, and
//! eight need `IOHEN` with `IOHSRC` naming *k*'s `IO[7:4]` as well. A phase
//! whose lines are not connected reaches nothing and reads back as an idle,
//! pulled-up bus — all ones — which is what the memory side would see of it.
//!
//! The matrix can also swap the halves (`IOLSRC = 01` puts a controller's
//! `IO[7:4]` on a port's `IO[3:0]`). That is a board wiring choice with no
//! software-visible meaning beyond "these are the lines", and it is treated as
//! not connected; so are `DQSEN`/`DQSSRC`, because no memory in this tree
//! drives a data strobe.
//!
//! # Registers (RM0432 §20.5, base `0x5006_1C00`)
//!
//! | Offset | Register | Reset value |
//! | --- | --- | --- |
//! | `0x00` | `OCTOSPIM_CR`: `MUXEN` 0, `REQ2ACK_TIME[23:16]` | `0x0000_0000` |
//! | `0x04` | `OCTOSPIM_P1CR` | `0x0301_0111` |
//! | `0x08` | `OCTOSPIM_P2CR` | `0x0705_0333` |
//!
//! `PnCR`: `CLKEN` 0, `CLKSRC` 1, `DQSEN` 4, `DQSSRC` 5, `NCSEN` 8, `NCSSRC` 9,
//! `IOLEN` 16, `IOLSRC[18:17]`, `IOHEN` 24, `IOHSRC[26:25]`.
//!
//! # What is not modelled
//!
//! * **Multiplexed mode.** `MUXEN` and `REQ2ACK_TIME` are stored. RM0432 Table
//!   124 lists "Supports time-multiplexed mode" for the L4P5/L4Q5 only, so on
//!   the L4R/L4S this tree models the bit has nothing to switch.
//! * "The OCTOSPIM configuration can be changed only when all OCTOSPIs … are
//!   disabled" (§20.4.2): a write while a controller is enabled takes effect
//!   here. The manual does not say what it does on the part.
//! * **The clock gate gates the registers, not the matrix.**
//!   `RCC_AHB2ENR.OSPIMEN` (bit 20 on an L4+) makes the block readable and
//!   writable; the pins keep the routing they were given. The manual does
//!   not say what an unclocked matrix routes, and a HAL enables the clock
//!   before it programs it.
//!
//! # Sources
//!
//! ST **RM0432** Rev 9 §20 ("OCTOSPI I/O manager (OCTOSPIM)"): §20.4.2 for the
//! matrix, Table 124 for what the L4R/L4S implements, §20.5.1–§20.5.3 and
//! Table 125 for the registers and their reset values. Offsets checked
//! against `OCTOSPIM_TypeDef` in ST's CMSIS `stm32l4s5xx.h` (cmsis-device-l4
//! v1.7.5, Apache-2.0). No emulator source of any licence was consulted
//! (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{ChipSelect, Format, Lines, SpiBus, SpiSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::WireId;
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.octospim";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes of registers decode: `CR`, `P1CR`, `P2CR`.
pub const REGISTER_BYTES: u64 = 0x0c;

/// How many controllers and how many ports an L4R/L4S has (Figure 86: "The
/// number of ports (n) is 2").
const PORTS: usize = 2;

/// `OCTOSPIM_CR`'s writable bits: `MUXEN` and `REQ2ACK_TIME[7:0]`.
const CR_MASK: u32 = 0x00ff_0001;

/// `OCTOSPIM_PnCR`'s writable bits.
const PCR_MASK: u32 = 0x0707_0333;

/// `PnCR` reset values: "0x0301 0111, 0x0705 0333" (RM0432 §20.5.2) — port 1
/// wholly OCTOSPI1's, port 2 wholly OCTOSPI2's.
const PCR_RESET: [u32; PORTS] = [0x0301_0111, 0x0705_0333];

const PCR_CLKEN: u32 = 1 << 0;
const PCR_CLKSRC: u32 = 1 << 1;
const PCR_NCSEN: u32 = 1 << 8;
const PCR_NCSSRC: u32 = 1 << 9;
const PCR_IOLEN: u32 = 1 << 16;
const PCR_IOLSRC_SHIFT: u32 = 17;
const PCR_IOHEN: u32 = 1 << 24;
const PCR_IOHSRC_SHIFT: u32 = 25;

/// The chip select a controller and a memory meet this device on.
const CS: ChipSelect = ChipSelect(0);

/// Whether `pcr` gives a port's chip select and clock to controller `k`
/// (0 for OCTOSPI1, 1 for OCTOSPI2).
fn drives(pcr: u32, k: usize) -> bool {
    let src = |bit: u32| usize::from(pcr & bit != 0);
    pcr & PCR_NCSEN != 0 && pcr & PCR_CLKEN != 0 && src(PCR_NCSSRC) == k && src(PCR_CLKSRC) == k
}

/// Whether a phase clocked on `lines` by controller `k` reaches the port's
/// data pins under `pcr`. `IOLSRC`/`IOHSRC` encode `00` OCTOSPI1 `IO[3:0]`,
/// `01` its `IO[7:4]`, `10` OCTOSPI2 `IO[3:0]`, `11` its `IO[7:4]`.
fn carries(pcr: u32, k: usize, lines: Lines) -> bool {
    let low = pcr & PCR_IOLEN != 0 && (pcr >> PCR_IOLSRC_SHIFT) & 3 == (k as u32) * 2;
    let high = pcr & PCR_IOHEN != 0 && (pcr >> PCR_IOHSRC_SHIFT) & 3 == (k as u32) * 2 + 1;
    if lines.0 > 4 { low && high } else { low }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cr: u32,
    pcr: [u32; PORTS],
    /// Whether controller `k` holds its chip select — a frame is open on it.
    ///
    /// Saved: [`SpiBus::restore_select`] re-establishes a selection on the
    /// controller's side without telling anybody, so it is this device that
    /// has to put the port it forwarded to back the same way.
    selected: [bool; PORTS],
}

impl Default for State {
    fn default() -> State {
        State {
            cr: 0,
            pcr: PCR_RESET,
            selected: [false; PORTS],
        }
    }
}

/// What the register block and the two bridge inputs share.
struct Shared {
    state: Mutex<State>,
    /// The port buses, where the memories are.
    ports: [Arc<SpiBus>; PORTS],
    /// `RCC_AHB2ENR.OSPIMEN` and `RCC_AHB2RSTR.OSPIMRST`.
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Shared {
    /// The ports controller `k` drives, as the matrix stands now.
    fn routes(&self, k: usize) -> [bool; PORTS] {
        let state = self.state.lock();
        [drives(state.pcr[0], k), drives(state.pcr[1], k)]
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB2RSTR.OSPIMRST`: the matrix back to its reset routing. A
        // frame in flight keeps the selection it has; the controller ends it.
        let mut state = self.state.lock();
        let selected = state.selected;
        *state = State {
            selected,
            ..State::default()
        };
    }
}

// ---------------------------------------------------------------------------
// The registers
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        // Nothing here moves on a read, so a debug read is the same read.
        let value = if self.shared.gate.live() {
            let state = self.shared.state.lock();
            match offset {
                0x00 => state.cr,
                0x04 => state.pcr[0],
                0x08 => state.pcr[1],
                _ => return Err(BusError::BadAccess),
            }
        } else {
            0
        };
        [*a, *b, *c, *d] = value.to_le_bytes();
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write would move a memory from one controller to the
            // other under a running firmware.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            return Ok(());
        }
        let value = u32::from_le_bytes([*a, *b, *c, *d]);
        let mut state = self.shared.state.lock();
        match offset {
            0x00 => state.cr = value & CR_MASK,
            0x04 => state.pcr[0] = value & PCR_MASK,
            0x08 => state.pcr[1] = value & PCR_MASK,
            _ => return Err(BusError::BadAccess),
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The bridge
// ---------------------------------------------------------------------------

/// Controller `k`'s side of the matrix: the slave it finds on its bus.
#[derive(Debug)]
struct Input {
    shared: Weak<Shared>,
    k: usize,
}

impl SpiSlave for Input {
    fn format(&self) -> Format {
        Format::DEFAULT
    }

    fn select(&self, selected: bool) {
        let Some(shared) = self.shared.upgrade() else {
            return;
        };
        let routes = shared.routes(self.k);
        shared.state.lock().selected[self.k] = selected;
        // Outside the lock: a memory's `select` is where it commits a command.
        for (port, routed) in shared.ports.iter().zip(routes) {
            if routed {
                port.select(selected.then_some(CS));
            } else if !selected && port.selected().is_some() {
                // The routing moved under an open frame; still end it.
                port.select(None);
            }
        }
    }

    fn transfer(&self, mosi: u32) -> u32 {
        self.transfer_wide(mosi, Lines::SINGLE)
    }

    fn transfer_wide(&self, mosi: u32, lines: Lines) -> u32 {
        let Some(shared) = self.shared.upgrade() else {
            return u32::MAX;
        };
        let pcr = shared.state.lock().pcr;
        // The lines are pulled up: a port no data line connects reads as
        // ones, and two ports answering at once drive the bus together — the
        // AND of what they put on it.
        let mut miso = u32::MAX;
        for (port, pcr) in shared.ports.iter().zip(pcr) {
            if drives(pcr, self.k) && carries(pcr, self.k, lines) {
                miso &= port.transfer_wide(mosi, lines);
            }
        }
        miso
    }

    fn peek(&self) -> u32 {
        let Some(shared) = self.shared.upgrade() else {
            return u32::MAX;
        };
        let routes = shared.routes(self.k);
        shared
            .ports
            .iter()
            .zip(routes)
            .filter(|(_, routed)| *routed)
            .fold(u32::MAX, |acc, (port, _)| acc & port.peek())
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32L4+ OCTOSPI I/O manager.
#[derive(Debug)]
pub struct Octospim {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The two bridge inputs. Never read: each controller's bus already holds
    /// its input strongly, and this keeps them for as long as the device
    /// lives whatever a bus does. They hold the shared state weakly.
    _inputs: Vec<Arc<Input>>,
}

impl Octospim {
    /// Validate `props` and build the manager.
    ///
    /// `bus1`/`bus2` are the buses OCTOSPI1 and OCTOSPI2 are masters of, where
    /// this device answers on chip select 0; `port1`/`port2` are the buses the
    /// two pin sets are, where a board puts its memories on chip select 0.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property, [`Error::Config`] if a
    /// controller's bus already has something on chip select 0.
    pub fn new(props: &Props) -> Result<Octospim> {
        let mut r = props.reader();
        let names = [
            r.or_str("bus1", "ospi1")?.to_string(),
            r.or_str("bus2", "ospi2")?.to_string(),
            r.or_str("port1", "ospi-p1")?.to_string(),
            r.or_str("port2", "ospi-p2")?.to_string(),
        ];
        r.finish()?;
        if names
            .iter()
            .enumerate()
            .any(|(i, a)| names[..i].contains(a))
        {
            return Err(Error::Config {
                at: CLASS_NAME.to_string(),
                message: format!(
                    "`bus1`, `bus2`, `port1` and `port2` are four different buses, not {names:?}"
                ),
            });
        }
        let [b1, b2, p1, p2] = names;
        let buses_in = [buses::attach(props, &b1)?, buses::attach(props, &b2)?];
        let ports = [buses::attach(props, &p1)?, buses::attach(props, &p2)?];
        Octospim::build(&buses_in, ports)
    }

    /// Build one between buses the caller already holds — the route a test
    /// takes.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if a controller's bus already has a slave on chip
    /// select 0.
    pub fn build(
        controllers: &[Arc<SpiBus>; PORTS],
        ports: [Arc<SpiBus>; PORTS],
    ) -> Result<Octospim> {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            ports,
            gate: ClockGate::new(),
        });
        let mut inputs = Vec::with_capacity(PORTS);
        for (k, bus) in controllers.iter().enumerate() {
            let input = Arc::new(Input {
                shared: Arc::downgrade(&shared),
                k,
            });
            bus.attach(CS, Arc::clone(&input) as Arc<dyn SpiSlave>)?;
            inputs.push(input);
        }
        let region = Arc::new(Region::io(
            "octospim",
            REGISTER_BYTES,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        )) as RegionRef;
        Ok(Octospim {
            shared,
            region,
            _inputs: inputs,
        })
    }

    /// `OCTOSPIM_PnCR` for port `n` (1 or 2), as the matrix stands.
    #[must_use]
    pub fn port_config(&self, n: usize) -> Option<u32> {
        let state = self.shared.state.lock();
        n.checked_sub(1).and_then(|i| state.pcr.get(i).copied())
    }
}

impl Device for Octospim {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: the bridges were attached at construction, where a
        // second slave on chip select 0 is an error the machine file can be
        // told about, and a `map` statement places the registers.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The controllers are reset with the chip and release their chip
        // selects; the matrix goes back to its reset routing.
        *self.shared.state.lock() = State::default();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.shared.state.lock();
        w.write_u32(state.cr)?;
        for pcr in state.pcr {
            w.write_u32(pcr)?;
        }
        for selected in state.selected {
            w.write_bool(selected)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cr = r.read_u32()?;
        let pcr = [r.read_u32()?, r.read_u32()?];
        let selected = [r.read_bool()?, r.read_bool()?];
        if cr & !CR_MASK != 0 || pcr.iter().any(|p| p & !PCR_MASK != 0) {
            return Err(Error::State(format!(
                "snapshot has an OCTOSPIM with reserved bits set: CR {cr:#x}, PCR {pcr:#x?}"
            )));
        }
        *self.shared.state.lock() = State { cr, pcr, selected };
        // The ports a restored open frame was forwarded to, selected again
        // without an edge: the controller restores its own side the same way
        // (`SpiBus::restore_select`), and a memory mid-frame must not see a
        // new command begin.
        for (k, open) in selected.into_iter().enumerate() {
            if open {
                for (port, p) in self.shared.ports.iter().zip(pcr) {
                    if drives(p, k) {
                        port.restore_select(Some(CS));
                    }
                }
            }
        }
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }
}

impl Instance for Octospim {}

/// The `st.octospim` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32L4+ OCTOSPI I/O manager: which OCTOSPI's frames reach which port's memory",
    properties: &[
        PropertySpec {
            name: "bus1",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus OCTOSPI1 masters; this device answers on its chip select 0 \
                      (\"ospi1\")",
        },
        PropertySpec {
            name: "bus2",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus OCTOSPI2 masters (\"ospi2\")",
        },
        PropertySpec {
            name: "port1",
            kind: ValueKind::Str,
            required: false,
            summary: "port 1's pins, as an SPI bus a memory sits on at chip select 0 \
                      (\"ospi-p1\")",
        },
        PropertySpec {
            name: "port2",
            kind: ValueKind::Str,
            required: false,
            summary: "port 2's pins (\"ospi-p2\")",
        },
    ],
    construct: |props| Ok(Box::new(Octospim::new(props)?)),
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Octospim::new(props)?)))
}

/// What the validator should know about `st.octospim`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus1", ValueKind::Str))
        .prop(PropSchema::new("bus2", ValueKind::Str))
        .prop(PropSchema::new("port1", ValueKind::Str))
        .prop(PropSchema::new("port2", ValueKind::Str))
        .region("")
        .region("regs");
    // `RCC_AHB2ENR.OSPIMEN` and `RCC_AHB2RSTR.OSPIMRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
