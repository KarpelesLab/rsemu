//! One BSC master: the BCM2835's I²C controller. The SoC has three — BSC0 at
//! bus address `0x7E205000`, BSC1 at `0x7E804000` and BSC2 at `0x7E805000`,
//! the last dedicated to HDMI — and each is this class on its own I²C bus.
//!
//! # Register map
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `C` | `I2CEN` (15), `INTR` (10), `INTT` (9), `INTD` (8), `READ` (0); `ST` (7) and `CLEAR` (5:4) act and read zero |
//! | `0x04` | `S` | the flags below; `CLKT`, `ERR` and `DONE` clear on a written 1 |
//! | `0x08` | `DLEN` | the transfer length; reads the bytes remaining while a transfer is active or just done |
//! | `0x0c` | `A` | the seven-bit slave address |
//! | `0x10` | `FIFO` | the sixteen-byte FIFO, shared by both directions |
//! | `0x14` | `DIV` | the clock divider: stored, reset `0x5dc` |
//! | `0x18` | `DEL` | the data delays: stored, reset `0x00300030` |
//! | `0x1c` | `CLKT` | the clock-stretch timeout: stored, reset `0x40` |
//!
//! `S`: `TA` (0) a transfer is active; `DONE` (1) one completed; `TXW` (2) a
//! write is active and needs data; `RXR` (3) a read is active and the FIFO
//! is three-quarters full; `TXD` (4) the FIFO has room; `RXD` (5) it holds a
//! byte; `TXE` (6) it is empty; `RXF` (7) it is full; `ERR` (8) a slave did
//! not acknowledge its address or a byte; `CLKT` (9) a clock stretch timed
//! out. `TXW` and `RXR` are printed with their fractions lost ("needs
//! writing ( full)"); three quarters is this model's reading, as for SPI0.
//!
//! # Transfers
//!
//! The bus is transactional: one call into [`I2cBus`] per START, byte and
//! STOP, with no virtual time between them. Writing `C` with `ST` (and
//! `I2CEN`) addresses `A` in the direction `READ` gives, with `DLEN` bytes to
//! move. A write sends each FIFO byte the moment it is there — so a driver
//! that starts the transfer with an empty FIFO and fills it from its `TXW`
//! interrupt is served byte by byte, and one that fills the FIFO first sees
//! the whole transfer complete as `ST` is written. A read takes bytes from
//! the slave while the FIFO has room, acknowledging all but the last, and
//! stalls with a full FIFO until software reads — §3.2's "all I2C operations
//! will stall until data is removed from the FIFO". When `DLEN` bytes have
//! moved the master sends a STOP, `TA` clears and `DONE` sets.
//!
//! A slave that does not acknowledge its address or a written byte sets
//! `ERR`, and the master sends a STOP and finishes with `DONE`, as the part
//! does. `CLKT` never sets: the transactional bus has no clock to stretch,
//! and the errata (p35) record that the part's own stretching support is
//! incomplete anyway.
//!
//! **Repeated START.** The part issues a repeated START, rather than a STOP
//! and a START, when `ST` is written while a transfer is still active; that
//! is how a register read is done in one transaction (the errata's p35 entry
//! and the surrounding discussion). This model does the same — a `ST` while
//! `TA` is set re-addresses the bus without a STOP — but because a write
//! whose bytes are all in the FIFO completes the instant it starts, a driver
//! that queues the register number first and then starts the read sees a
//! STOP between the two. Every register-pointer device keeps its pointer
//! across a STOP, so the bytes read are the same.
//!
//! Ten-bit addressing (which the part does by a sequence of transfers) is
//! not modelled: `A` holds seven bits.
//!
//! # The interrupt
//!
//! `irq` is a level: `DONE` under `INTD`, `TXW` under `INTT`, `RXR` under
//! `INTR`. All three BSC masters share GPU interrupt 53.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 3 ("BSC"), §3.2 for
//! every register and flag; and the public *BCM2835 datasheet errata*
//! (eLinux.org), entries p34 and p35. The bus protocol itself is NXP's
//! UM10204, through [`crate::bus::i2c`]. No driver, firmware or emulator
//! source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, Transaction, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::core::wire::{Level, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.bsc";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space one master answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x20;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

/// Bytes the FIFO holds (§3.2).
pub const FIFO_DEPTH: usize = 16;

/// Where `RXR` sets (module docs).
const RXR_LEVEL: usize = 12;

const C: u64 = 0x00;
const S: u64 = 0x04;
const DLEN: u64 = 0x08;
const A: u64 = 0x0c;
const FIFO: u64 = 0x10;
const DIV: u64 = 0x14;
const DEL: u64 = 0x18;
const CLKT: u64 = 0x1c;

const C_READ: u32 = 1 << 0;
const C_CLEAR: u32 = 0x3 << 4;
const C_ST: u32 = 1 << 7;
const C_INTD: u32 = 1 << 8;
const C_INTT: u32 = 1 << 9;
const C_INTR: u32 = 1 << 10;
const C_I2CEN: u32 = 1 << 15;
/// The bits of `C` that are stored.
const C_STORED: u32 = C_I2CEN | C_INTR | C_INTT | C_INTD | C_READ;

const S_TA: u32 = 1 << 0;
const S_DONE: u32 = 1 << 1;
const S_TXW: u32 = 1 << 2;
const S_RXR: u32 = 1 << 3;
const S_TXD: u32 = 1 << 4;
const S_RXD: u32 = 1 << 5;
const S_TXE: u32 = 1 << 6;
const S_RXF: u32 = 1 << 7;
const S_ERR: u32 = 1 << 8;
const S_CLKT: u32 = 1 << 9;

/// Everything guest-visible.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    c: u32,
    a: u32,
    dlen: u32,
    div: u32,
    del: u32,
    clkt: u32,
    fifo: VecDeque<u8>,
    /// A transfer is active.
    ta: bool,
    done: bool,
    err: bool,
    /// The active (or last) transfer reads.
    read: bool,
    /// Bytes the active transfer still has to move.
    remaining: u32,
    /// A `ST` was written and the START has not been sent yet.
    start_pending: bool,
}

impl State {
    fn reset() -> State {
        State {
            c: 0,
            a: 0,
            dlen: 0,
            div: 0x5dc,
            del: 0x0030_0030,
            clkt: 0x40,
            fifo: VecDeque::new(),
            ta: false,
            done: false,
            err: false,
            read: false,
            remaining: 0,
            start_pending: false,
        }
    }

    fn txw(&self) -> bool {
        self.ta && !self.read
    }

    fn rxr(&self) -> bool {
        self.ta && self.read && self.fifo.len() >= RXR_LEVEL
    }

    fn status(&self) -> u32 {
        let mut v = 0;
        let flags = [
            (self.ta, S_TA),
            (self.done, S_DONE),
            (self.txw(), S_TXW),
            (self.rxr(), S_RXR),
            (self.fifo.len() < FIFO_DEPTH, S_TXD),
            (!self.fifo.is_empty(), S_RXD),
            (self.fifo.is_empty(), S_TXE),
            (self.fifo.len() >= FIFO_DEPTH, S_RXF),
            (self.err, S_ERR),
        ];
        for (set, bit) in flags {
            if set {
                v |= bit;
            }
        }
        v
    }

    fn irq(&self) -> bool {
        (self.c & C_INTD != 0 && self.done)
            || (self.c & C_INTT != 0 && self.txw())
            || (self.c & C_INTR != 0 && self.rxr())
    }

    /// The next thing the master does on the bus, if it can do anything.
    fn next(&mut self) -> Option<Step> {
        if self.start_pending {
            self.start_pending = false;
            let dir = if self.read {
                Direction::Read
            } else {
                Direction::Write
            };
            return Some(Step::Start(Address::Seven((self.a & 0x7f) as u8), dir));
        }
        if !self.ta {
            return None;
        }
        if self.remaining == 0 {
            return Some(Step::Stop);
        }
        if self.read {
            let ack = if self.remaining == 1 {
                Ack::Nack
            } else {
                Ack::Ack
            };
            (self.fifo.len() < FIFO_DEPTH).then_some(Step::Read(ack))
        } else {
            self.fifo.pop_front().map(Step::Write)
        }
    }
}

/// One bus event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Start(Address, Direction),
    Write(u8),
    /// A read, acknowledged or (for the last byte) not.
    Read(Ack),
    Stop,
}

struct Registers {
    bus: Option<Arc<I2cBus>>,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers")
            .field("bus", &self.bus.is_some())
            .finish_non_exhaustive()
    }
}

impl Registers {
    /// Run the transfer as far as it can go, then drive the interrupt.
    ///
    /// Every bus call is made with the state lock released: a slave may
    /// reach back into the machine (the re-entrancy contract).
    fn pump(&self) {
        loop {
            let Some(step) = self.state.lock().next() else {
                break;
            };
            let bus = self.bus.as_ref();
            match step {
                Step::Start(address, dir) => {
                    let ack = bus.map_or(Ack::Nack, |b| b.start(address, dir));
                    if !ack.is_ack() {
                        let mut s = self.state.lock();
                        s.err = true;
                        s.remaining = 0;
                    }
                }
                Step::Write(byte) => {
                    let ack = bus.map_or(Ack::Nack, |b| b.write(byte));
                    let mut s = self.state.lock();
                    s.remaining = s.remaining.saturating_sub(1);
                    if !ack.is_ack() {
                        s.err = true;
                        s.remaining = 0;
                    }
                }
                Step::Read(ack) => {
                    let byte = bus.map_or(0xff, |b| b.read(ack));
                    let mut s = self.state.lock();
                    s.fifo.push_back(byte);
                    s.remaining = s.remaining.saturating_sub(1);
                }
                Step::Stop => {
                    if let Some(b) = bus {
                        b.stop();
                    }
                    let mut s = self.state.lock();
                    s.ta = false;
                    s.done = true;
                }
            }
        }
        self.refresh();
    }

    fn refresh(&self) {
        let level = self.state.lock().irq();
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(level));
        }
    }

    fn write_c(s: &mut State, v: u32) {
        s.c = v & C_STORED;
        if v & C_CLEAR != 0 {
            // Clearing during a transfer aborts it (§3.2): the bytes go.
            s.fifo.clear();
        }
        if v & C_ST != 0 && v & C_I2CEN != 0 {
            s.read = v & C_READ != 0;
            s.remaining = s.dlen;
            s.ta = true;
            s.done = false;
            s.start_pending = true;
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.is_empty() || dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let lane = offset & 3;
        let debug = attrs.debug || lane != 0;
        let v = {
            let mut s = self.state.lock();
            match offset & !3 {
                C => s.c,
                S => s.status(),
                DLEN => {
                    if s.ta || s.done {
                        s.remaining
                    } else {
                        s.dlen
                    }
                }
                A => s.a,
                FIFO => {
                    let byte = if debug {
                        s.fifo.front().copied()
                    } else {
                        s.fifo.pop_front()
                    };
                    u32::from(byte.unwrap_or(0))
                }
                DIV => s.div,
                DEL => s.del,
                CLKT => s.clkt,
                _ => 0,
            }
        };
        let bytes = (v >> (lane * 8)).to_le_bytes();
        dst.copy_from_slice(&bytes[..dst.len()]);
        if !debug && offset & !3 == FIFO {
            // Room in the FIFO lets a stalled read continue.
            self.pump();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.is_empty() || src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debugger write would start a transfer; it cannot be made
            // harmless.
            return Err(BusError::BadAccess);
        }
        if offset & 3 != 0 {
            return Ok(());
        }
        let mut v = 0u32;
        for (i, b) in src.iter().enumerate() {
            v |= u32::from(*b) << (i * 8);
        }
        {
            let mut s = self.state.lock();
            match offset {
                C => Self::write_c(&mut s, v),
                S => {
                    if v & S_DONE != 0 {
                        s.done = false;
                    }
                    if v & S_ERR != 0 {
                        s.err = false;
                    }
                    // CLKT never sets; a written 1 clears nothing there.
                    let _ = v & S_CLKT;
                }
                DLEN => s.dlen = v & 0xffff,
                A => s.a = v & 0x7f,
                FIFO => {
                    // Writes to a full FIFO are ignored (§3.2).
                    if s.fifo.len() < FIFO_DEPTH {
                        s.fifo.push_back(v as u8);
                    }
                }
                DIV => s.div = v & 0xffff,
                DEL => s.del = v,
                CLKT => s.clkt = v & 0xffff,
                _ => {}
            }
        }
        self.pump();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
            .with_widths(Width::U8, Width::U32)
            .with_natural_alignment(true)
    }
}

/// One BSC master.
#[derive(Debug)]
pub struct Bsc {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Bsc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a malformed or unknown property.
    pub fn new(props: &Props) -> Result<Bsc> {
        let mut r = props.reader();
        let bus = r.optional_str("bus")?.map(ToString::to_string);
        r.finish()?;
        let bus = match bus {
            Some(name) => Some(buses::attach(props, &name)?),
            None => None,
        };
        Ok(Bsc::with_bus(bus))
    }

    /// A master on `bus`.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>) -> Bsc {
        let regs = Arc::new(Registers {
            bus,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            irq: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Bsc { regs, region }
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.regs.state.lock().irq()
    }
}

/// The `bcm2835.bsc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "one BCM2835 BSC master: I2C with a 16-byte FIFO and DONE/TXW/RXR interrupts",
    properties: &[PropertySpec {
        name: "bus",
        kind: ValueKind::Str,
        required: false,
        summary: "the I2C bus this master drives, by name (none: every address is NACKed)",
    }],
    construct: |props| Ok(Box::new(Bsc::new(props)?)),
};

impl Device for Bsc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let was_active = {
            let mut s = self.regs.state.lock();
            let was = s.ta && !s.start_pending;
            *s = State::reset();
            was
        };
        // A reset mid-transfer lets go of the bus.
        if was_active && let Some(bus) = &self.regs.bus {
            bus.stop();
        }
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("a BSC master drives one pin, `irq`"),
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
        for v in [s.c, s.a, s.dlen, s.div, s.del, s.clkt, s.remaining] {
            w.write_u32(v)?;
        }
        let fifo: Vec<u8> = s.fifo.iter().copied().collect();
        w.write_bytes(&fifo)?;
        for b in [s.ta, s.done, s.err, s.read, s.start_pending] {
            w.write_bool(b)?;
        }
        // The fabric's routing, which is nobody else's to save: without it
        // a restored read mid-transfer would go to no device at all.
        Transaction::save(self.regs.bus.as_ref().and_then(|b| b.transaction()), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        s.c = r.read_u32()? & C_STORED;
        s.a = r.read_u32()? & 0x7f;
        s.dlen = r.read_u32()?;
        s.div = r.read_u32()?;
        s.del = r.read_u32()?;
        s.clkt = r.read_u32()?;
        s.remaining = r.read_u32()?;
        let fifo = r.read_bytes()?;
        if fifo.len() > FIFO_DEPTH {
            return Err(Error::State(String::from("a BSC FIFO holds 16 bytes")));
        }
        s.fifo = fifo.iter().copied().collect();
        s.ta = r.read_bool()?;
        s.done = r.read_bool()?;
        s.err = r.read_bool()?;
        s.read = r.read_bool()?;
        s.start_pending = r.read_bool()?;
        let open = Transaction::load(r)?;
        *self.regs.state.lock() = s;
        if let (Some(open), Some(bus)) = (open, self.regs.bus.as_ref()) {
            bus.restore_transaction(open);
        }
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Bsc {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Bsc::new(props)?)))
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
mod tests {
    use super::*;
    use crate::bus::i2c::I2cSlave;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

    /// A target at 0x50: a byte register file whose pointer the first byte
    /// of a write sets, auto-incrementing, keeping it across a STOP.
    #[derive(Debug)]
    struct Target {
        inner: Mutex<(u8, bool, [u8; 256], Vec<&'static str>)>,
    }

    impl Default for Target {
        fn default() -> Target {
            Target {
                inner: Mutex::new((0, false, [0; 256], Vec::new())),
            }
        }
    }

    impl I2cSlave for Target {
        fn address(&self, address: Address, _dir: Direction) -> Ack {
            let mut g = self.inner.lock();
            if address == Address::Seven(0x50) {
                g.1 = true;
                g.3.push("start");
                Ack::Ack
            } else {
                Ack::Nack
            }
        }
        fn write(&self, byte: u8) -> Ack {
            let mut g = self.inner.lock();
            if g.1 {
                g.0 = byte;
                g.1 = false;
            } else {
                let p = g.0;
                g.2[p as usize] = byte;
                g.0 = p.wrapping_add(1);
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let g = self.inner.lock();
            g.2[g.0 as usize]
        }
        fn read_ack(&self, _ack: Ack) {
            let mut g = self.inner.lock();
            g.0 = g.0.wrapping_add(1);
        }
        fn stop(&self) {
            self.inner.lock().3.push("stop");
        }
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    fn master() -> (Bsc, Arc<Target>, Arc<Probe>) {
        let bus = Arc::new(I2cBus::new());
        let t = Arc::new(Target::default());
        bus.attach(Arc::clone(&t) as Arc<dyn I2cSlave>).unwrap();
        let bsc = Bsc::with_bus(Some(bus));
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        bsc.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        (bsc, t, probe)
    }

    fn w(b: &Bsc, off: u64, v: u32) {
        b.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(b: &Bsc, off: u64) -> u32 {
        let mut buf = [0u8; 4];
        b.regs.read(off, &mut buf, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(buf)
    }

    #[test]
    fn registers_come_out_of_reset_with_the_document_values() {
        let (b, _, _) = master();
        assert_eq!(r(&b, S), S_TXD | S_TXE);
        assert_eq!(r(&b, DIV), 0x5dc);
        assert_eq!(r(&b, DEL), 0x0030_0030);
        assert_eq!(r(&b, CLKT), 0x40);
    }

    #[test]
    fn a_write_then_a_read_reach_the_target() {
        let (b, t, _) = master();
        w(&b, A, 0x50);
        // Write 0x10 <- [0xaa, 0xbb]: the register number, then the data.
        w(&b, DLEN, 3);
        for v in [0x10, 0xaa, 0xbb] {
            w(&b, FIFO, v);
        }
        w(&b, C, C_I2CEN | C_ST);
        assert_eq!(r(&b, S) & (S_DONE | S_TA | S_ERR), S_DONE);
        assert_eq!(r(&b, DLEN), 0, "done: nothing remaining");
        assert_eq!(t.inner.lock().2[0x10..0x12], [0xaa, 0xbb]);
        w(&b, S, S_DONE);
        // Point at 0x10, then read two.
        w(&b, DLEN, 1);
        w(&b, FIFO, 0x10);
        w(&b, C, C_I2CEN | C_ST);
        w(&b, DLEN, 2);
        w(&b, C, C_I2CEN | C_ST | C_READ | C_CLEAR);
        assert_ne!(r(&b, S) & S_DONE, 0);
        assert_eq!(r(&b, S) & S_RXD, S_RXD);
        assert_eq!(r(&b, FIFO), 0xaa);
        assert_eq!(r(&b, FIFO), 0xbb);
        assert_eq!(r(&b, S) & S_RXD, 0);
        assert_eq!(
            t.inner.lock().3,
            ["start", "stop", "start", "stop", "start", "stop"]
        );
    }

    #[test]
    fn a_write_waits_for_its_bytes_and_txw_interrupts_until_then() {
        let (b, t, probe) = master();
        w(&b, A, 0x50);
        w(&b, DLEN, 2);
        w(&b, C, C_I2CEN | C_INTT | C_INTD | C_ST);
        assert_eq!(r(&b, S) & (S_TA | S_TXW), S_TA | S_TXW);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1, "TXW");
        assert_eq!(r(&b, DLEN), 2, "active: bytes remaining");
        w(&b, FIFO, 0x20);
        assert_eq!(r(&b, DLEN), 1);
        w(&b, FIFO, 0x77);
        assert_eq!(r(&b, S) & (S_TA | S_DONE), S_DONE);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1, "now DONE");
        w(&b, S, S_DONE);
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
        assert_eq!(t.inner.lock().2[0x20], 0x77, "the pointer, then the data");
    }

    #[test]
    fn a_nack_sets_err_and_finishes() {
        let (b, t, _) = master();
        w(&b, A, 0x51);
        w(&b, DLEN, 1);
        w(&b, FIFO, 0);
        w(&b, C, C_I2CEN | C_ST);
        assert_eq!(r(&b, S) & (S_ERR | S_DONE | S_TA), S_ERR | S_DONE);
        w(&b, S, S_ERR);
        assert_eq!(r(&b, S) & S_ERR, 0);
        assert!(t.inner.lock().3.is_empty(), "nobody answered");
        assert_eq!(r(&b, S) & S_TXE, 0, "the byte was never sent");
    }

    #[test]
    fn a_long_read_stalls_on_a_full_fifo() {
        let (b, t, probe) = master();
        for (i, v) in t.inner.lock().2.iter_mut().enumerate() {
            *v = i as u8;
        }
        w(&b, A, 0x50);
        w(&b, DLEN, 20);
        w(&b, C, C_I2CEN | C_INTR | C_ST | C_READ);
        assert_eq!(r(&b, S) & (S_RXF | S_TA | S_RXR), S_RXF | S_TA | S_RXR);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        let got: Vec<u32> = (0..20).map(|_| r(&b, FIFO)).collect();
        assert_eq!(got, (0..20).collect::<Vec<u32>>());
        assert_eq!(r(&b, S) & (S_TA | S_DONE), S_DONE);
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn st_is_ignored_while_the_controller_is_disabled() {
        let (b, t, _) = master();
        w(&b, A, 0x50);
        w(&b, C, C_ST);
        assert_eq!(r(&b, S) & (S_TA | S_DONE), 0);
        assert!(t.inner.lock().3.is_empty());
        assert_eq!(r(&b, C), 0, "ST reads back as zero");
    }

    #[test]
    fn a_debug_read_of_the_fifo_pops_nothing() {
        let (b, _, _) = master();
        w(&b, FIFO, 0x42);
        let mut buf = [0u8; 4];
        b.regs.read(FIFO, &mut buf, MemAttrs::DEBUG).unwrap();
        assert_eq!(buf[0], 0x42);
        assert_eq!(r(&b, S) & S_RXD, S_RXD);
    }

    fn snapshot(b: &Bsc) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("bsc", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("bsc", CLASS_NAME, STATE_VERSION).unwrap();
            b.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        let (b, _, _) = master();
        w(&b, A, 0x50);
        w(&b, DLEN, 3);
        w(&b, C, C_I2CEN | C_INTD | C_ST);
        w(&b, FIFO, 0x30);
        let bytes = snapshot(&b);
        let (back, t, _) = master();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("bsc", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let want = b.regs.state.lock().clone();
        assert_eq!(*back.regs.state.lock(), want);
        assert_eq!(snapshot(&back), bytes);
        // The open transaction was restored, so the rest reaches the target.
        w(&back, FIFO, 0x01);
        w(&back, FIFO, 0x02);
        assert_eq!(t.inner.lock().2[0..2], [0x01, 0x02]);
        assert!(back.irq_asserted());
    }
}
