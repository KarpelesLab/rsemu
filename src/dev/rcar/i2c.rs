//! One R-Car I²C controller, as a master on a named [`I2cBus`].
//!
//! # Register map
//!
//! All accesses are 32-bit. The names are descriptive; the controller's own
//! slave side is present only as storage.
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | slave control | stored |
//! | `0x04` | `MCR`, master control | bit 0 requests a START, bit 1 a STOP (and a NACK for a byte being received), bits 3 and 7 enable; 0 aborts. Bit 5, bus busy, always reads 0 |
//! | `0x08` | slave status | stored |
//! | `0x0c` | `MSR`, master status | below; a write of 0 clears a bit, a 1 leaves it |
//! | `0x10` | slave interrupt enables | stored |
//! | `0x14` | `MIER`, master interrupt enables | same layout as `MSR` |
//! | `0x18` | clock control | stored |
//! | `0x1c` | slave address | stored |
//! | `0x20` | `MAR`, master address | `address << 1 \| R/W̅` |
//! | `0x24` | data | write: the next byte to send; read: the last byte received |
//! | `0x28`–`0x34` | clock extras | stored |
//!
//! `MSR`: bit 0 `MAT` (the address was acknowledged), 1 `MDR` (a byte was
//! received), 2 `MDT` (a byte was sent), 3 `MDE` (ready for the next byte),
//! 4 `MST` (a STOP went out), 5 `MAL` (arbitration lost; never, with one
//! master), 6 `MNR` (the address or a byte was not acknowledged).
//!
//! # The sequence
//!
//! Transactional: nothing is clocked, and each step happens on the register
//! write the guest's driver uses to release it.
//!
//! * A START goes out when `MCR` gains its start request with the bus idle or
//!   held after a message without a STOP, or on the `MSR` write that clears
//!   `MDE` while `MCR` requests one in that state — the driver uses both
//!   orders. It covers the first message and a repeated START alike. The
//!   address either earns `MAT` or `MNR`; neither raises `MDE` or `MDR`.
//! * Writing: the byte in the data register goes out on the `MSR` write that
//!   clears `MDE` (and, straight after the address, `MAT`). An acknowledged
//!   byte raises `MDE`, or — with a STOP requested — sends the STOP and
//!   raises `MST`. A STOP requested with nothing left to send goes out at
//!   once.
//! * Reading: the first byte is clocked on the write that clears `MAT`, each
//!   later one on the write that clears `MDR`. A byte clocked while a STOP is
//!   requested is not acknowledged, and the write that clears its `MDR` sends
//!   the STOP — never in the same status as that byte's `MDR`, which a driver
//!   testing `MST` first would lose.
//! * A refused address or byte raises `MNR` and waits; the driver's STOP
//!   request then sends it and raises `MST`, leaving `MNR` set.
//!
//! The interrupt is the level `MSR & MIER`.
//!
//! # Sources
//!
//! No manual: the behaviour is what the Alphard navi's own kernel images,
//! disassembled as data, require of it — the values its driver writes, the
//! flags its interrupt handler tests and in which order, and the write-0-to-
//! clear reading its fixed masks only make sense under. The bus protocol is
//! UM10204's, through [`crate::bus::i2c`].

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, Transaction, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "rcar.i2c";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// Version 2 added the bus's open transaction
/// ([`I2cBus::restore_transaction`]).
const STATE_VERSION: u32 = 2;

/// How much address space one controller answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x38;

/// The controller's interrupt output.
pub const IRQ_PIN: &str = "irq";

const MCR: u64 = 0x04;
const MSR: u64 = 0x0c;
const MIER: u64 = 0x14;
const MAR: u64 = 0x20;
const DATA: u64 = 0x24;

const MCR_ESG: u32 = 1 << 0;
const MCR_FSB: u32 = 1 << 1;

const MAT: u32 = 1 << 0;
const MDR: u32 = 1 << 1;
const MDT: u32 = 1 << 2;
const MDE: u32 = 1 << 3;
const MST: u32 = 1 << 4;
const MNR: u32 = 1 << 6;
const MSR_MASK: u32 = 0x7f;

/// Where the master is in a transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Phase {
    /// No transaction.
    #[default]
    Idle,
    /// The address was acknowledged; the first byte has not moved.
    AddrDone,
    /// Writing: a byte went out and was acknowledged. Also the bus held
    /// after a message that ended without a STOP.
    TxWait,
    /// Reading: a byte is in the data register.
    RxWait,
    /// The address or a byte was refused; waiting for the STOP request.
    NackWait,
}

impl Phase {
    fn code(self) -> u8 {
        match self {
            Phase::Idle => 0,
            Phase::AddrDone => 1,
            Phase::TxWait => 2,
            Phase::RxWait => 3,
            Phase::NackWait => 4,
        }
    }

    fn from_code(c: u8) -> Option<Phase> {
        Some(match c {
            0 => Phase::Idle,
            1 => Phase::AddrDone,
            2 => Phase::TxWait,
            3 => Phase::RxWait,
            4 => Phase::NackWait,
            _ => return None,
        })
    }
}

/// The guest-visible state.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct State {
    /// Every register as stored, by word index (`0x00`–`0x34`).
    regs: [u32; 14],
    phase: Phase,
    /// The direction of the transaction in progress.
    read: bool,
    /// A byte written to the data register and not yet sent.
    tx_pending: bool,
    /// The last byte received was not acknowledged.
    nack_last: bool,
    /// The last byte received.
    rx: u8,
}

impl State {
    fn reg(&self, offset: u64) -> u32 {
        self.regs[(offset / 4) as usize]
    }

    fn set(&mut self, offset: u64, v: u32) {
        self.regs[(offset / 4) as usize] = v;
    }

    fn mcr(&self) -> u32 {
        self.reg(MCR)
    }

    fn raise(&mut self, bits: u32) {
        let v = self.reg(MSR) | bits;
        self.set(MSR, v);
    }

    fn irq(&self) -> bool {
        self.reg(MSR) & self.reg(MIER) & MSR_MASK != 0
    }
}

/// What a register write asks of the bus, decided under the state lock and
/// carried out after it is released.
enum Step {
    None,
    Start(Address, Direction),
    Send(u8, bool),
    Receive(bool),
    Stop,
    Abort,
}

struct Registers {
    bus: Option<Arc<I2cBus>>,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers").finish_non_exhaustive()
    }
}

impl Registers {
    fn refresh(&self) {
        let irq = self.state.lock().irq();
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(irq));
        }
    }

    /// Decide what an `MSR` write of `v` sets in motion. `MSR` itself has
    /// already been updated.
    fn after_msr(s: &mut State, v: u32) -> Step {
        let mcr = s.mcr();
        let clears_mde = v & MDE == 0;
        if clears_mde && mcr & MCR_ESG != 0 && matches!(s.phase, Phase::Idle | Phase::TxWait) {
            let mar = s.reg(MAR);
            let Some(address) = Address::seven(((mar >> 1) & 0x7f) as u8) else {
                return Step::None;
            };
            return Step::Start(address, Direction::from_bit(mar as u8));
        }
        match s.phase {
            Phase::AddrDone if !s.read && clears_mde && v & MAT == 0 => Self::tx_step(s),
            Phase::TxWait if clears_mde => Self::tx_step(s),
            Phase::AddrDone if s.read && v & MAT == 0 => Step::Receive(mcr & MCR_FSB != 0),
            Phase::RxWait if v & MDR == 0 => {
                if s.nack_last {
                    Step::Stop
                } else {
                    Step::Receive(mcr & MCR_FSB != 0)
                }
            }
            _ => Step::None,
        }
    }

    fn tx_step(s: &mut State) -> Step {
        if s.tx_pending {
            s.tx_pending = false;
            Step::Send(s.reg(DATA) as u8, s.mcr() & MCR_FSB != 0)
        } else if s.mcr() & MCR_FSB != 0 {
            Step::Stop
        } else {
            Step::None
        }
    }

    /// Carry out `step` on the bus, with no lock held, and record what came
    /// of it.
    fn run(&self, step: Step) {
        let bus = self.bus.as_ref();
        match step {
            Step::None => {}
            Step::Start(address, dir) => {
                let ack = bus.map_or(Ack::Nack, |b| b.start(address, dir));
                let mut s = self.state.lock();
                s.read = dir == Direction::Read;
                s.nack_last = false;
                if ack == Ack::Ack {
                    s.raise(MAT);
                    s.phase = Phase::AddrDone;
                } else {
                    s.raise(MNR);
                    s.phase = Phase::NackWait;
                }
            }
            Step::Send(byte, stop) => {
                let ack = bus.map_or(Ack::Nack, |b| b.write(byte));
                if ack == Ack::Ack
                    && stop
                    && let Some(b) = bus
                {
                    b.stop();
                }
                let mut s = self.state.lock();
                if ack != Ack::Ack {
                    s.raise(MNR);
                    s.phase = Phase::NackWait;
                } else if stop {
                    s.raise(MDT | MST);
                    s.phase = Phase::Idle;
                } else {
                    s.raise(MDT | MDE);
                    s.phase = Phase::TxWait;
                }
            }
            Step::Receive(last) => {
                let ack = if last { Ack::Nack } else { Ack::Ack };
                let byte = bus.map_or(0xff, |b| b.read(ack));
                let mut s = self.state.lock();
                s.rx = byte;
                s.nack_last = last;
                s.raise(MDR);
                s.phase = Phase::RxWait;
            }
            Step::Stop => {
                if let Some(b) = bus {
                    b.stop();
                }
                let mut s = self.state.lock();
                s.raise(MST);
                s.phase = Phase::Idle;
                s.nack_last = false;
            }
            Step::Abort => {
                if let Some(b) = bus {
                    b.stop();
                }
            }
        }
    }

    fn write_reg(&self, offset: u64, v: u32) {
        let step = {
            let mut s = self.state.lock();
            match offset {
                MCR => {
                    let rising_esg = s.mcr() & MCR_ESG == 0 && v & MCR_ESG != 0;
                    s.set(MCR, v & 0xff);
                    if rising_esg && matches!(s.phase, Phase::Idle | Phase::TxWait) {
                        let mar = s.reg(MAR);
                        match Address::seven(((mar >> 1) & 0x7f) as u8) {
                            Some(address) => Step::Start(address, Direction::from_bit(mar as u8)),
                            None => Step::None,
                        }
                    } else if v == 0 {
                        let busy = s.phase != Phase::Idle;
                        s.phase = Phase::Idle;
                        s.tx_pending = false;
                        s.nack_last = false;
                        if busy { Step::Abort } else { Step::None }
                    } else if v & MCR_FSB != 0
                        && (s.phase == Phase::NackWait
                            || (s.phase == Phase::TxWait && !s.tx_pending))
                    {
                        Step::Stop
                    } else {
                        Step::None
                    }
                }
                MSR => {
                    let now = s.reg(MSR) & v & MSR_MASK;
                    s.set(MSR, now);
                    Self::after_msr(&mut s, v)
                }
                DATA => {
                    s.set(DATA, v & 0xff);
                    s.tx_pending = true;
                    Step::None
                }
                MIER => {
                    s.set(MIER, v & MSR_MASK);
                    Step::None
                }
                _ if offset < REGISTER_WINDOW_LEN => {
                    s.set(offset, v);
                    Step::None
                }
                _ => Step::None,
            }
        };
        self.run(step);
    }

    fn read_reg(&self, offset: u64) -> u32 {
        let s = self.state.lock();
        match offset {
            // Bit 5 is the bus busy: never, with one master on the bus.
            MCR => s.mcr() & !(1 << 5),
            DATA => u32::from(s.rx),
            _ if offset < REGISTER_WINDOW_LEN => s.reg(offset),
            _ => 0,
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        // Reads have no side effects, so a debugger's is the guest's.
        let v = self.read_reg(offset & !3);
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.write_reg(offset & !3, v);
        self.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// One I²C controller.
#[derive(Debug)]
pub struct I2c {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl I2c {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a malformed or unknown property.
    pub fn new(props: &Props) -> Result<I2c> {
        let mut r = props.reader();
        let bus = r.optional_str("bus")?.map(ToString::to_string);
        r.finish()?;
        let bus = match bus {
            Some(name) => Some(buses::attach(props, &name)?),
            None => None,
        };
        Ok(I2c::with_bus(bus))
    }

    /// A controller mastering `bus`.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>) -> I2c {
        let regs = Arc::new(Registers {
            bus,
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            irq: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            "rcar.i2c",
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        I2c { regs, region }
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.regs.state.lock().irq()
    }
}

/// The `rcar.i2c` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "one R-Car I2C controller: a master on a named I2C bus, interrupt-driven",
    properties: &[PropertySpec {
        name: "bus",
        kind: ValueKind::Str,
        required: false,
        summary: "the I2C bus this controller masters, by name (none: every address is refused)",
    }],
    construct: |props| Ok(Box::new(I2c::new(props)?)),
};

impl Device for I2c {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::default();
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("an I2C controller drives one pin, `irq`"),
            });
        }
        *self.regs.irq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        for v in s.regs {
            w.write_u32(v)?;
        }
        w.write_u8(s.phase.code())?;
        w.write_bool(s.read)?;
        w.write_bool(s.tx_pending)?;
        w.write_bool(s.nack_last)?;
        w.write_u8(s.rx)?;
        // The fabric's routing, which is nobody else's to save: without it a
        // restored machine's next byte goes to no device at all.
        Transaction::save(self.regs.bus.as_ref().and_then(|b| b.transaction()), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut regs = [0u32; 14];
        for v in &mut regs {
            *v = r.read_u32()?;
        }
        let phase = Phase::from_code(r.read_u8()?)
            .ok_or_else(|| Error::State(String::from("an unknown I2C master phase")))?;
        let s = State {
            regs,
            phase,
            read: r.read_bool()?,
            tx_pending: r.read_bool()?,
            nack_last: r.read_bool()?,
            rx: r.read_u8()?,
        };
        let open = Transaction::load(r)?;
        *self.regs.state.lock() = s;
        if let (Some(open), Some(bus)) = (open, self.regs.bus.as_ref()) {
            bus.restore_transaction(open);
        }
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for I2c {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(I2c::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
