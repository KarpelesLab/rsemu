//! The ESP32-S3's USB Serial/JTAG controller (`0x6003_8000`): its serial
//! endpoint, on a character port.
//!
//! # What is modelled (ESP32-S3 TRM v1.8 chapter 33)
//!
//! The controller is a fixed-function USB device presenting a CDC-ACM
//! serial port and a JTAG adapter. The serial half is what firmware uses as
//! a console: bytes written to `USB_SERIAL_JTAG_EP1` (`0x00`) go to the
//! host, and bytes from the host are read from it. `EP1_CONF` (`0x04`) has
//! `WR_DONE` (bit 0, write 1 to flush a packet), `SERIAL_IN_EP_DATA_FREE`
//! (bit 1: the IN buffer can take a byte) and `SERIAL_OUT_EP_DATA_AVAIL`
//! (bit 2: a byte from the host is waiting).
//!
//! Here the USB link is the character port: the host is taken to be
//! attached and polling, so the bytes written since the last `WR_DONE` — a
//! packet, 64 at most — go to the port when `WR_DONE` is written, which
//! completes at once and sets `SERIAL_IN_EMPTY` (bit 3). Bytes the port
//! refuses stay in the packet buffer, and while it is full
//! `SERIAL_IN_EP_DATA_FREE` reads clear. Bytes from the port are taken while
//! the device runs, setting `SERIAL_OUT_RECV_PKT` (bit 2). The interrupt
//! quartet is at `0x08`; `irq` is the matrix's source 96.
//!
//! Not modelled: the JTAG half, USB enumeration and the bus itself (frame
//! numbers, the per-endpoint status registers and the PHY configuration
//! are stored).

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, IntBits, OutPin, Window, merge};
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
pub const CLASS_NAME: &str = "esp32s3.usb-serial-jtag";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x100;

/// The endpoint buffers' size (a full-speed bulk packet).
pub const PACKET: usize = 64;

const WORDS: usize = (WINDOW_LEN / 4) as usize;
const EP1: u32 = 0x00;
const EP1_CONF: u32 = 0x04;
const INT_RAW: u32 = 0x08;
const INT_ST: u32 = 0x0c;
const INT_ENA: u32 = 0x10;
const INT_CLR: u32 = 0x14;
const DATE: u32 = 0x80;
const WR_DONE: u32 = 1 << 0;
const IN_FREE: u32 = 1 << 1;
const OUT_AVAIL: u32 = 1 << 2;
/// `SERIAL_OUT_RECV_PKT_INT`.
pub const INT_OUT_RECV: u32 = 1 << 2;
/// `SERIAL_IN_EMPTY_INT`.
pub const INT_IN_EMPTY: u32 = 1 << 3;

const RESET: &[(u32, u32)] = &[
    (0x018, 0x0000_4200),
    (0x020, 0x0000_0044),
    (0x028, 0x0000_0001),
    (0x02c, 0x0000_0001),
    (0x030, 0x0000_0001),
    (0x034, 0x0000_0001),
    (0x048, 0x0000_0002),
    (DATE, 0x0210_1200),
];

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: Vec<u32>,
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    ints: IntBits,
}

impl State {
    fn reset() -> State {
        let mut regs = alloc::vec![0u32; WORDS];
        for &(off, v) in RESET {
            regs[(off / 4) as usize] = v;
        }
        State {
            regs,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            // SERIAL_IN_EMPTY resets set.
            ints: IntBits {
                raw: INT_IN_EMPTY,
                ena: 0,
            },
        }
    }
}

struct Regs {
    state: Mutex<State>,
    port: Arc<dyn CharDevice>,
    irq: OutPin,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    fn flush(&self, s: &mut State) {
        while let Some(&b) = s.tx.front() {
            if !self.port.write_byte(b) {
                return;
            }
            s.tx.pop_front();
        }
    }

    fn pump(&self) {
        let level = {
            let mut s = self.state.lock();
            self.flush(&mut s);
            let mut got = false;
            while s.rx.len() < PACKET {
                let Some(b) = self.port.read_byte() else {
                    break;
                };
                s.rx.push_back(b);
                got = true;
            }
            if got {
                s.ints.raw |= INT_OUT_RECV;
            }
            s.ints.level()
        };
        self.irq.drive(level);
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        let (v, level) = {
            let mut s = self.state.lock();
            let v = match offset {
                EP1 => {
                    let b = if debug {
                        s.rx.front().copied()
                    } else {
                        s.rx.pop_front()
                    };
                    u32::from(b.unwrap_or(0))
                }
                EP1_CONF => {
                    let free = if s.tx.len() < PACKET { IN_FREE } else { 0 };
                    let avail = if s.rx.is_empty() { 0 } else { OUT_AVAIL };
                    free | avail
                }
                INT_RAW => s.ints.raw,
                INT_ST => s.ints.st(),
                INT_ENA => s.ints.ena,
                INT_CLR => 0,
                o => s.regs[(o / 4) as usize],
            };
            (v, s.ints.level())
        };
        if !debug && offset == EP1 {
            self.irq.drive(level);
        }
        v
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let level = {
            let mut s = self.state.lock();
            match offset {
                EP1 => {
                    if mask & 0xff != 0 && s.tx.len() < PACKET {
                        s.tx.push_back(value as u8);
                    }
                }
                EP1_CONF => {
                    if value & mask & WR_DONE != 0 {
                        self.flush(&mut s);
                        if s.tx.is_empty() {
                            s.ints.raw |= INT_IN_EMPTY;
                        }
                    }
                }
                INT_ENA => s.ints.ena = merge(s.ints.ena, value, mask),
                INT_CLR => s.ints.raw &= !(value & mask),
                INT_RAW | INT_ST | DATE => {}
                o => {
                    let slot = &mut s.regs[(o / 4) as usize];
                    *slot = merge(*slot, value, mask);
                }
            }
            s.ints.level()
        };
        self.irq.drive(level);
    }
}

/// The USB Serial/JTAG controller's serial endpoint.
pub struct UsbSerialJtag {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for UsbSerialJtag {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("UsbSerialJtag").finish_non_exhaustive()
    }
}

impl UsbSerialJtag {
    /// A controller on `port`.
    #[must_use]
    pub fn with_port(port: Arc<dyn CharDevice>) -> UsbSerialJtag {
        let regs = Arc::new(Regs {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            port,
            irq: OutPin::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        UsbSerialJtag { regs, region }
    }

    /// Build one from properties: `port` (default `"usb-serial"`).
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<UsbSerialJtag> {
        let mut r = props.reader();
        let name = r.or_str("port", "usb-serial")?.to_string();
        r.finish()?;
        let port = ports::attach(props, &name)?;
        Ok(UsbSerialJtag::with_port(port as Arc<dyn CharDevice>))
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32s3.usb-serial-jtag` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 USB Serial/JTAG: the CDC-ACM serial endpoint on a character port",
    properties: &[PropertySpec {
        name: "port",
        kind: ValueKind::Str,
        required: false,
        summary: "the character port (default `usb-serial`)",
    }],
    construct: |props| Ok(Box::new(UsbSerialJtag::new(props)?)),
};

impl Device for UsbSerialJtag {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::reset();
        self.regs.irq.drive(false);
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
        let level = self.regs.state.lock().ints.level();
        self.regs.irq.drive(level);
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
        w.write_bytes(&s.tx.iter().copied().collect::<Vec<u8>>())?;
        w.write_bytes(&s.rx.iter().copied().collect::<Vec<u8>>())?;
        w.write_u32(s.ints.raw)?;
        w.write_u32(s.ints.ena)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        let tx = r.read_bytes()?;
        let rx = r.read_bytes()?;
        if tx.len() > PACKET || rx.len() > PACKET {
            return Err(Error::State(String::from(
                "usb-serial-jtag: a buffer deeper than 64",
            )));
        }
        s.tx = tx.iter().copied().collect();
        s.rx = rx.iter().copied().collect();
        s.ints.raw = r.read_u32()?;
        s.ints.ena = r.read_u32()?;
        let level = s.ints.level();
        *self.regs.state.lock() = s;
        self.regs.irq.forget();
        self.regs.irq.drive(level);
        Ok(())
    }
}

impl Instance for UsbSerialJtag {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(UsbSerialJtag::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("port", ValueKind::Str))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::snapshot_round_trip;
    use crate::host::chardev::CharPort;

    #[test]
    fn bytes_cross_both_ways() {
        let port = Arc::new(CharPort::new());
        let u = UsbSerialJtag::with_port(Arc::clone(&port) as Arc<dyn CharDevice>);
        assert_eq!(u.peek(EP1_CONF), IN_FREE);
        for b in b"S3" {
            u.regs.write(EP1, u32::from(*b), !0);
        }
        u.regs.write(EP1_CONF, WR_DONE, !0);
        assert_eq!(port.drain(), b"S3");
        assert_ne!(u.peek(INT_RAW) & INT_IN_EMPTY, 0);
        port.feed(b"k");
        u.regs.pump();
        assert_eq!(u.peek(EP1_CONF) & OUT_AVAIL, OUT_AVAIL);
        assert_ne!(u.peek(INT_RAW) & INT_OUT_RECV, 0);
        assert_eq!(u.regs.read(EP1, false), u32::from(b'k'));
        assert_eq!(u.peek(EP1_CONF) & OUT_AVAIL, 0);
        let restored = UsbSerialJtag::with_port(Arc::new(CharPort::new()) as Arc<dyn CharDevice>);
        snapshot_round_trip(&u, &restored, CLASS_NAME, STATE_VERSION);
    }
}
