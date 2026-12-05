//! The ESP32 and ESP32-S3 UART controllers (UART0–2), on a character port.
//!
//! # What is modelled (ESP32 TRM v5.9 chapter 19 "UART Controller",
//! ESP32-S3 TRM v1.8 chapter 26 "UART Controller")
//!
//! * The 128-byte transmit and receive FIFOs behind `UART_FIFO_REG` (`0x00`):
//!   a write pushes a byte to transmit, a read pops a received one (a debug
//!   read peeks). The same block answers at the ESP32's AHB FIFO alias
//!   (`0x6000_0000` for UART0), which a machine file maps as a second window.
//! * `UART_STATUS_REG`'s FIFO counts (ESP32: `RXFIFO_CNT` 7:0, `TXFIFO_CNT`
//!   23:16; S3: 9:0 and 25:16) with the line-level bits idle.
//! * The interrupt quartet (`INT_RAW` `0x04`, `INT_ST` `0x08`, `INT_ENA`
//!   `0x0c`, `INT_CLR` `0x10`) for `RXFIFO_FULL` (bit 0), `TXFIFO_EMPTY`
//!   (bit 1), `RXFIFO_TOUT` (bit 8) and `TX_DONE` (bit 14), and one `irq`
//!   output, the source the interrupt matrix routes. `RXFIFO_FULL` and
//!   `TXFIFO_EMPTY` are conditions on the FIFO levels against `CONF1`'s
//!   thresholds: clearing one that still holds sets it again, as the TRM's
//!   "triggered when ... less than" describes.
//! * `CONF0`'s `RXFIFO_RST` (bit 17) and `TXFIFO_RST` (bit 18) empty a FIFO
//!   while set.
//! * On the S3, `UART_ID_REG`'s `REG_UPDATE` (bit 31) reads back clear: the
//!   configuration it synchronises takes effect at once.
//! * Every other register is stored with `soc/uart_reg.h`'s reset value.
//!
//! # Time
//!
//! A character takes no virtual time to cross the port: a transmitted byte
//! is offered to the host at once and stays in the FIFO only while the host
//! refuses it, so a guest that floods the console waits on `TXFIFO_CNT` as
//! on the part, and a byte is never lost. The receive FIFO is filled from
//! the host while it has room whenever the scheduler runs the device
//! (`is_runnable`, on the machine's slow pump clock), and the timeout
//! interrupt (`RXFIFO_TOUT`, with `RX_TOUT_EN`) is raised once per burst:
//! by the first pump that finds received bytes waiting and nothing new
//! after one that delivered some. The
//! baud rate (`CLKDIV`) is stored and changes nothing.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, IntBits, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::host::chardev::{CharDevice, ports};
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.uart";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x100;

/// FIFO depth each way (both TRMs: "128 bytes").
pub const FIFO_DEPTH: usize = 128;

const FIFO: u32 = 0x00;
const INT_RAW: u32 = 0x04;
const INT_ST: u32 = 0x08;
const INT_ENA: u32 = 0x0c;
const INT_CLR: u32 = 0x10;
const STATUS: u32 = 0x1c;
const CONF0: u32 = 0x20;
const CONF1: u32 = 0x24;
const ID_S3: u32 = 0x80;

/// `RXFIFO_FULL_INT`.
pub const INT_RXFIFO_FULL: u32 = 1 << 0;
/// `TXFIFO_EMPTY_INT`.
pub const INT_TXFIFO_EMPTY: u32 = 1 << 1;
/// `RXFIFO_TOUT_INT`.
pub const INT_RXFIFO_TOUT: u32 = 1 << 8;
/// `TX_DONE_INT`.
pub const INT_TX_DONE: u32 = 1 << 14;
const RXFIFO_RST: u32 = 1 << 17;
const TXFIFO_RST: u32 = 1 << 18;
const REG_UPDATE: u32 = 1 << 31;

/// Non-zero reset values (`soc/uart_reg.h`, ESP32).
const RESET_ESP32: &[(u32, u32)] = &[
    (0x014, 0x0000_02b6),
    (0x018, 0x0000_1000),
    (0x020, 0x0800_001c),
    (0x024, 0x0000_6060),
    (0x028, 0x000f_ffff),
    (0x02c, 0x000f_ffff),
    (0x038, 0x0000_00f0),
    (0x03c, 0x1311_e000),
    (0x040, 0x00a4_0100),
    (0x048, 0x0018_6a00),
    (0x04c, 0x0018_6a00),
    (0x050, 0x0000_1e00),
    (0x054, 0x0000_032b),
    (0x058, 0x0000_0088),
    (0x068, 0x000f_ffff),
    (0x06c, 0x000f_ffff),
    (0x078, 0x1512_2500),
    (0x07c, 0x0000_0500),
];

/// Non-zero reset values (`soc/uart_reg.h`, ESP32-S3), the FIFO-derived
/// `INT_RAW` and `STATUS` aside.
const RESET_S3: &[(u32, u32)] = &[
    (0x014, 0x0000_02b6),
    (0x018, 0x0000_0008),
    (0x020, 0x1000_001c),
    (0x024, 0x0001_8060),
    (0x028, 0x0000_0fff),
    (0x02c, 0x0000_0fff),
    (0x038, 0x0000_00f0),
    (0x03c, 0x0000_4ce0),
    (0x040, 0x0000_4400),
    (0x044, 0x0000_000a),
    (0x048, 0x0004_0100),
    (0x050, 0x0000_0901),
    (0x054, 0x0000_0901),
    (0x058, 0x0000_000b),
    (0x05c, 0x0000_032b),
    (0x060, 0x0014_0012),
    (0x068, 0x0010_0200),
    (0x070, 0x0000_0fff),
    (0x074, 0x0000_0fff),
    (0x078, 0x0370_1000),
    (0x07c, 0x0200_8270),
    (0x080, 0x4000_0500),
];

const WORDS: usize = (WINDOW_LEN / 4) as usize;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u32>,
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    ints: IntBits,
    /// Whether the last pump delivered a byte (for the timeout).
    fresh: bool,
}

impl State {
    fn reset(chip: Chip) -> State {
        let mut regs = alloc::vec![0u32; WORDS];
        let table = match chip {
            Chip::Esp32 => RESET_ESP32,
            Chip::Esp32S3 => RESET_S3,
        };
        for &(off, v) in table {
            regs[(off / 4) as usize] = v;
        }
        let mut s = State {
            regs,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            ints: IntBits::default(),
            fresh: false,
        };
        s.update(chip);
        s
    }

    fn reg(&self, off: u32) -> u32 {
        self.regs[(off / 4) as usize]
    }

    /// `(rx full threshold, tx empty threshold, timeout enabled)`.
    fn thresholds(&self, chip: Chip) -> (usize, usize, bool) {
        let c1 = self.reg(CONF1);
        match chip {
            Chip::Esp32 => (
                (c1 & 0x7f) as usize,
                ((c1 >> 8) & 0x7f) as usize,
                c1 & (1 << 31) != 0,
            ),
            Chip::Esp32S3 => (
                (c1 & 0x3ff) as usize,
                ((c1 >> 10) & 0x3ff) as usize,
                c1 & (1 << 23) != 0,
            ),
        }
    }

    /// Re-evaluate the level conditions.
    fn update(&mut self, chip: Chip) {
        let (full, empty, _) = self.thresholds(chip);
        if self.rx.len() >= full.max(1) {
            self.ints.raw |= INT_RXFIFO_FULL;
        }
        if self.tx.len() < empty {
            self.ints.raw |= INT_TXFIFO_EMPTY;
        }
        let c0 = self.reg(CONF0);
        if c0 & RXFIFO_RST != 0 {
            self.rx.clear();
        }
        if c0 & TXFIFO_RST != 0 {
            self.tx.clear();
        }
    }

    fn status(&self, chip: Chip) -> u32 {
        let (rx, tx) = (self.rx.len() as u32, self.tx.len() as u32);
        match chip {
            // TXD, RTSN, DTRN idle high; RXD and CTSN idle high.
            Chip::Esp32 => (rx & 0xff) | ((tx & 0xff) << 16) | (1 << 15) | (1 << 14) | (1 << 31),
            Chip::Esp32S3 => (rx & 0x3ff) | ((tx & 0x3ff) << 16) | 0xe000_c000,
        }
    }
}

struct Regs {
    chip: Chip,
    state: Mutex<State>,
    port: Arc<dyn CharDevice>,
    irq: OutPin,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Regs {
    fn drive(&self) {
        let level = self.state.lock().ints.level();
        self.irq.drive(level);
    }

    /// Offer the transmit FIFO to the host; `TX_DONE` when it empties.
    fn flush_tx(&self, s: &mut State) {
        let had = !s.tx.is_empty();
        while let Some(&b) = s.tx.front() {
            if !self.port.write_byte(b) {
                break;
            }
            s.tx.pop_front();
        }
        if had && s.tx.is_empty() {
            s.ints.raw |= INT_TX_DONE;
        }
    }

    /// Fill the receive FIFO from the host; raise the timeout when bytes
    /// wait and none came.
    fn pump(&self) {
        {
            let mut s = self.state.lock();
            self.flush_tx(&mut s);
            let mut got = false;
            while s.rx.len() < FIFO_DEPTH {
                let Some(b) = self.port.read_byte() else {
                    break;
                };
                s.rx.push_back(b);
                got = true;
            }
            let (_, _, tout) = s.thresholds(self.chip);
            if tout && !s.rx.is_empty() && !got && s.fresh {
                s.ints.raw |= INT_RXFIFO_TOUT;
            }
            s.fresh = got;
            s.update(self.chip);
        }
        self.drive();
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        let v = {
            let mut s = self.state.lock();
            match offset {
                FIFO => {
                    let b = if debug {
                        s.rx.front().copied()
                    } else {
                        s.rx.pop_front()
                    };
                    if !debug {
                        s.update(self.chip);
                    }
                    u32::from(b.unwrap_or(0))
                }
                INT_RAW => s.ints.raw,
                INT_ST => s.ints.st(),
                INT_ENA => s.ints.ena,
                INT_CLR => 0,
                STATUS => s.status(self.chip),
                ID_S3 if self.chip == Chip::Esp32S3 => s.reg(ID_S3) & !REG_UPDATE,
                o => s.reg(o),
            }
        };
        if !debug && offset == FIFO {
            self.drive();
        }
        v
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        {
            let mut s = self.state.lock();
            match offset {
                FIFO => {
                    if mask & 0xff != 0 {
                        if s.tx.len() < FIFO_DEPTH {
                            s.tx.push_back(value as u8);
                        }
                        self.flush_tx(&mut s);
                    }
                }
                INT_RAW | INT_ST | STATUS => {}
                INT_ENA => s.ints.ena = merge(s.ints.ena, value, mask),
                INT_CLR => s.ints.raw &= !(value & mask),
                o => {
                    let slot = &mut s.regs[(o / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
            }
            s.update(self.chip);
        }
        self.drive();
    }
}

/// One UART.
pub struct Uart {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Uart {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Uart")
            .field("regs", &self.regs)
            .finish_non_exhaustive()
    }
}

impl Uart {
    /// A UART for `chip` on `port`.
    #[must_use]
    pub fn with_port(chip: Chip, port: Arc<dyn CharDevice>) -> Uart {
        let regs = Arc::new(Regs {
            chip,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip)),
            port,
            irq: OutPin::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Uart { regs, region }
    }

    /// Build one from properties: `chip` and `port` (the character port,
    /// default `"console"`).
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property, or a port name already in use for
    /// something else.
    pub fn new(props: &Props) -> Result<Uart> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        let name = r.or_str("port", "console")?.to_string();
        r.finish()?;
        let port = ports::attach(props, &name)?;
        Ok(Uart::with_port(chip, port as Arc<dyn CharDevice>))
    }

    /// Move bytes between the FIFOs and the host now.
    pub fn pump(&self) {
        self.regs.pump();
    }

    /// The register value a debugger reads.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32.uart` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 UART: 128-byte FIFOs on a character port, the interrupt registers",
    properties: &[
        PropertySpec {
            name: "chip",
            kind: ValueKind::Str,
            required: false,
            summary: "the register layout: `esp32` (default) or `esp32s3`",
        },
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the character port (default `console`)",
        },
    ],
    construct: |props| Ok(Box::new(Uart::new(props)?)),
};

impl Device for Uart {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::reset(self.regs.chip);
        self.regs.drive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "irq" {
            return Err(super::no_port(CLASS_NAME, port, "`irq`"));
        }
        self.regs.irq.connect(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.irq.forget();
        self.regs.drive();
    }

    fn is_runnable(&self) -> bool {
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.regs.pump();
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        for v in &s.regs {
            w.write_u32(*v)?;
        }
        let tx: Vec<u8> = s.tx.iter().copied().collect();
        let rx: Vec<u8> = s.rx.iter().copied().collect();
        w.write_bytes(&tx)?;
        w.write_bytes(&rx)?;
        w.write_u32(s.ints.raw)?;
        w.write_u32(s.ints.ena)?;
        w.write_bool(s.fresh)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset(self.regs.chip);
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        let tx = r.read_bytes()?;
        let rx = r.read_bytes()?;
        if tx.len() > FIFO_DEPTH || rx.len() > FIFO_DEPTH {
            return Err(Error::State(String::from(
                "esp32.uart: a FIFO deeper than 128",
            )));
        }
        s.tx = tx.iter().copied().collect();
        s.rx = rx.iter().copied().collect();
        s.ints.raw = r.read_u32()?;
        s.ints.ena = r.read_u32()?;
        s.fresh = r.read_bool()?;
        *self.regs.state.lock() = s;
        self.regs.irq.forget();
        self.regs.drive();
        Ok(())
    }
}

impl Instance for Uart {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Uart::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .prop(PropSchema::new("port", ValueKind::Str))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};
    use crate::host::chardev::CharPort;

    fn uart(chip: Chip) -> (Uart, Arc<CharPort>, Arc<Probe>) {
        let port = Arc::new(CharPort::new());
        let u = Uart::with_port(chip, Arc::clone(&port) as Arc<dyn CharDevice>);
        let irq = Probe::new();
        u.connect("irq", probe_wire(&irq)).unwrap();
        u.announce("");
        (u, port, irq)
    }

    #[test]
    fn a_byte_written_reaches_the_host_and_one_typed_reaches_the_fifo() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let (u, port, irq) = uart(chip);
            for b in b"hi\n" {
                u.regs.write(FIFO, u32::from(*b), !0);
            }
            assert_eq!(port.drain(), b"hi\n");
            assert_ne!(u.peek(INT_RAW) & INT_TX_DONE, 0);
            assert!(!irq.high(), "nothing enabled");
            port.feed(b"ok");
            u.pump();
            assert_eq!(u.peek(STATUS) & 0xff, 2);
            assert_eq!(u.peek(FIFO), u32::from(b'o'), "a debug read peeks");
            assert_eq!(u.regs.read(FIFO, false), u32::from(b'o'));
            assert_eq!(u.regs.read(FIFO, false), u32::from(b'k'));
            assert_eq!(u.peek(STATUS) & 0xff, 0);
        }
    }

    #[test]
    fn the_rx_full_interrupt_follows_the_threshold_and_the_timeout_a_quiet_pump() {
        let (u, port, irq) = uart(Chip::Esp32);
        // RXFIFO_FULL_THRHD = 2, RX_TOUT_EN.
        u.regs.write(CONF1, (1 << 31) | (0x60 << 8) | 2, !0);
        u.regs.write(INT_ENA, INT_RXFIFO_FULL | INT_RXFIFO_TOUT, !0);
        port.feed(b"a");
        u.pump();
        assert!(!irq.high());
        u.pump();
        assert!(irq.high(), "a quiet pump with a byte waiting is a timeout");
        assert_ne!(u.peek(INT_ST) & INT_RXFIFO_TOUT, 0);
        u.regs.write(INT_CLR, INT_RXFIFO_TOUT, !0);
        assert!(!irq.high());
        port.feed(b"b");
        u.pump();
        assert!(irq.high(), "two bytes reach the threshold");
        u.regs.read(FIFO, false);
        u.regs.read(FIFO, false);
        u.regs.write(INT_CLR, INT_RXFIFO_FULL, !0);
        assert!(!irq.high());
    }

    #[test]
    fn the_s3_register_update_bit_reads_back_clear() {
        let (u, _port, _irq) = uart(Chip::Esp32S3);
        u.regs.write(ID_S3, REG_UPDATE, REG_UPDATE);
        assert_eq!(u.peek(ID_S3) & REG_UPDATE, 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (u, port, _irq) = uart(Chip::Esp32);
        port.feed(b"abc");
        u.pump();
        u.regs.write(INT_ENA, 0x101, !0);
        let (restored, _, _) = uart(Chip::Esp32);
        snapshot_round_trip(&u, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.peek(FIFO), u32::from(b'a'));
    }
}
