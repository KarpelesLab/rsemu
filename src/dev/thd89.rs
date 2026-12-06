//! `tmc.thd89`: a black-box stand-in for a TMC THD89 secure element as the
//! OneKey Pro's bootloader talks to it over I²C.
//!
//! **This is not a model of the chip.** No description of the THD89's host
//! interface or of the applet a wallet runs on it is public: the public
//! versions of Tongxin Microelectronics' Common Criteria security targets
//! for it (certificates 2021-36 and 2023-33 on the CC portal) name its
//! interfaces — ISO 7816, SPI, I²C — and nothing of a command set, and
//! OneKey publishes no protocol document. What is here is
//! what running OneKey's published Pro bootloader 2.8.4 shows of the wire,
//! modelled no further than that run needs, in the manner of the BitBox02
//! board's stand-ins. Every fact below is an observation of that run.
//!
//! # The frame
//!
//! The host writes one frame and reads one frame back, each its own I²C
//! transaction to the element's address:
//!
//! ```text
//! host → SE:  LEN_HI LEN_LO  APDU[LEN]          XOR
//! SE → host:  LEN_HI LEN_LO  DATA… SW1 SW2      XOR
//! ```
//!
//! `LEN` counts the bytes between the length and the check byte, and the
//! check byte is the XOR of every byte before it, the length included. The
//! bootloader's first command to each element is an ISO 7816-4 `GET DATA`
//! (`80 CA 00 00 00`), and it reads the answer in one transaction.
//!
//! # What the stand-in answers
//!
//! * `GET DATA` (`CLA 80`, `INS CA`): one byte, the `state` property, then
//!   `90 00`. The bootloader takes `0x00`, `0x33` and `0x55` and refuses
//!   others ("se get state failed"). With `0x00` — the default — it asks
//!   nothing more and goes on to its USB interface; with `0x33` or `0x55` it
//!   goes on to `00 F5 00 05 …` queries whose answers are not known.
//! * Every other command: `6D 00`, "instruction not supported".
//! * A frame whose check byte does not add up, or whose length does not
//!   match what was written: `67 00`, "wrong length".
//! * A read with no answer waiting reads `0xFF`, an idle bus.
//!
//! # Not modelled
//!
//! Everything the run did not reach: the element's own commands after
//! `GET DATA`, its key pair and the ECDH session the OneKey firmware syncs
//! with it (the MCU pins each element's public key in its OTP area at the
//! factory), the encrypted and MACed exchanges after that, its storage, its
//! random numbers, and its SPI and ISO 7816 interfaces.
//!
//! No OneKey source was read: the firmware is GPL-licensed, and it was run
//! as a published binary only (`CLAUDE.md`, provenance).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{WireId, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "tmc.thd89";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The address the bootloader's first element answers at.
pub const DEFAULT_ADDRESS: u8 = 0x10;

/// The largest frame the stand-in holds, length bytes and check included.
const MAX_FRAME: usize = 512;

/// `90 00`: done.
const SW_OK: [u8; 2] = [0x90, 0x00];
/// `6D 00`: instruction not supported.
const SW_INS: [u8; 2] = [0x6d, 0x00];
/// `67 00`: wrong length.
const SW_LEN: [u8; 2] = [0x67, 0x00];

#[derive(Debug, Clone, Default, PartialEq, Eq)]
struct State {
    /// The frame being written.
    rx: Vec<u8>,
    /// The answer waiting to be read, and how much of it has been.
    tx: Vec<u8>,
    at: usize,
    /// The current transaction is a write.
    writing: bool,
}

/// The element's I²C face, and its state.
struct Element {
    address: u8,
    state_byte: u8,
    state: Mutex<State>,
}

impl fmt::Debug for Element {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Element")
            .field("address", &self.address)
            .field("state", &self.state_byte)
            .finish_non_exhaustive()
    }
}

/// `bytes` framed: the length, the bytes, the XOR of all of it.
fn frame(bytes: &[u8]) -> Vec<u8> {
    let len = bytes.len() as u16;
    let mut out = Vec::with_capacity(bytes.len() + 3);
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(bytes);
    let check = out.iter().fold(0u8, |a, b| a ^ b);
    out.push(check);
    out
}

impl Element {
    /// The answer to a complete written frame.
    fn answer(&self, rx: &[u8]) -> Vec<u8> {
        let well_formed = rx.len() >= 3
            && usize::from(u16::from_be_bytes([rx[0], rx[1]])) == rx.len() - 3
            && rx.iter().fold(0u8, |a, b| a ^ b) == 0;
        if !well_formed {
            return frame(&SW_LEN);
        }
        let apdu = &rx[2..rx.len() - 1];
        match apdu {
            [0x80, 0xca, ..] => frame(&[self.state_byte, SW_OK[0], SW_OK[1]]),
            _ => frame(&SW_INS),
        }
    }
}

impl I2cSlave for Element {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        let mut s = self.state.lock();
        s.writing = dir == Direction::Write;
        if s.writing {
            s.rx.clear();
        }
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut s = self.state.lock();
        if s.rx.len() < MAX_FRAME {
            s.rx.push(byte);
            Ack::Ack
        } else {
            Ack::Nack
        }
    }

    fn read(&self) -> u8 {
        let s = self.state.lock();
        s.tx.get(s.at).copied().unwrap_or(0xff)
    }

    fn read_ack(&self, _ack: Ack) {
        let mut s = self.state.lock();
        s.at = s.at.saturating_add(1);
    }

    fn stop(&self) {
        let mut s = self.state.lock();
        if s.writing && !s.rx.is_empty() {
            let rx = core::mem::take(&mut s.rx);
            s.tx = self.answer(&rx);
            s.at = 0;
        }
        s.writing = false;
    }

    fn peek(&self) -> u8 {
        self.read()
    }
}

/// A THD89 stand-in as a machine-description object.
pub struct Thd89 {
    element: Arc<Element>,
    wires: Arc<SlaveWires>,
    bus: Option<Arc<I2cBus>>,
}

impl fmt::Debug for Thd89 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Thd89")
            .field("element", &self.element)
            .finish_non_exhaustive()
    }
}

impl Thd89 {
    /// Validate `props` and build the stand-in.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a malformed or unknown property.
    pub fn new(props: &Props) -> Result<Thd89> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let state_byte = r.or_range("state", 0u64, 0..=0xff)? as u8;
        r.finish()?;
        let element = Arc::new(Element {
            address,
            state_byte,
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
        });
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let wires = Arc::new(SlaveWires::new(Arc::clone(&element) as Arc<dyn I2cSlave>));
        Ok(Thd89 {
            element,
            wires,
            bus,
        })
    }

    /// This element as a bus device.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.element) as Arc<dyn I2cSlave>
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a black-box stand-in for a TMC THD89 secure element as OneKey's Pro bootloader \
              sees it over I2C: its framing and GET DATA",
    properties: &[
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
            summary: "its seven-bit address (default 0x10)",
        },
        PropertySpec {
            name: "state",
            kind: ValueKind::Uint,
            required: false,
            summary: "the byte GET DATA answers (default 0x00)",
        },
    ],
    construct: |props| Ok(Box::new(Thd89::new(props)?)),
};

impl Device for Thd89 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.element.state.lock() = State::default();
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.element.state.lock().clone();
        w.write_bytes(&s.rx)?;
        w.write_bytes(&s.tx)?;
        w.write_u32(s.at as u32)?;
        w.write_bool(s.writing)?;
        self.wires.snapshot().write(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let rx = r.read_bytes()?.to_vec();
        let tx = r.read_bytes()?.to_vec();
        let at = r.read_u32()? as usize;
        let writing = r.read_bool()?;
        if rx.len() > MAX_FRAME || tx.len() > MAX_FRAME + 3 {
            return Err(Error::State(String::from(
                "a THD89 snapshot holds a frame longer than the stand-in takes",
            )));
        }
        let bits = SlaveWiresState::read(r)?;
        *self.element.state.lock() = State {
            rx,
            tx,
            at,
            writing,
        };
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
                        "a THD89 stand-in has `{}`/`{}` when its I2C is wired",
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

impl Instance for Thd89 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Thd89::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("state", ValueKind::Uint).range(0, 0xff))
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    fn dev(state: u8) -> Thd89 {
        Thd89::new(&Props::new().with("state", crate::core::props::Value::from(u64::from(state))))
            .unwrap()
    }

    fn exchange(d: &Thd89, apdu: &[u8], n: usize) -> Vec<u8> {
        let e = &d.element;
        assert_eq!(e.address(Address::Seven(0x10), Direction::Write), Ack::Ack);
        for b in frame(apdu) {
            e.write(b);
        }
        e.stop();
        e.address(Address::Seven(0x10), Direction::Read);
        let mut out = Vec::new();
        for _ in 0..n {
            out.push(e.read());
            e.read_ack(Ack::Ack);
        }
        e.stop();
        out
    }

    #[test]
    fn get_data_answers_the_state_framed() {
        let d = dev(0x55);
        assert_eq!(
            frame(&[0x80, 0xca, 0, 0, 0]),
            [0, 5, 0x80, 0xca, 0, 0, 0, 0x4f]
        );
        assert_eq!(
            exchange(&d, &[0x80, 0xca, 0, 0, 0], 7),
            [0, 3, 0x55, 0x90, 0x00, 0xc6, 0xff],
            "length, state, 90 00, check, then an idle bus"
        );
    }

    #[test]
    fn anything_else_is_not_supported_and_a_bad_frame_is_refused() {
        let d = dev(0);
        assert_eq!(exchange(&d, &[0x00, 0xf5, 0, 5, 1, 1], 5), frame(&SW_INS));
        // A broken check byte.
        let e = &d.element;
        e.address(Address::Seven(0x10), Direction::Write);
        for b in [0, 1, 0x80, 0x00] {
            e.write(b);
        }
        e.stop();
        e.address(Address::Seven(0x10), Direction::Read);
        let got: Vec<u8> = (0..5)
            .map(|_| {
                let b = e.read();
                e.read_ack(Ack::Ack);
                b
            })
            .collect();
        assert_eq!(got, frame(&SW_LEN));
        assert_eq!(e.address(Address::Seven(0x11), Direction::Write), Ack::Nack);
    }

    #[test]
    fn a_snapshot_round_trips_an_answer_half_read() {
        let saved = dev(0x33);
        let e = &saved.element;
        e.address(Address::Seven(0x10), Direction::Write);
        for b in frame(&[0x80, 0xca, 0, 0, 0]) {
            e.write(b);
        }
        e.stop();
        e.address(Address::Seven(0x10), Direction::Read);
        e.read_ack(Ack::Ack);
        let mut shape = MachineShape::new();
        shape.add_device("se", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("se", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let restored = dev(0x33);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("se", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        let held = saved.element.state.lock().clone();
        assert_eq!(held, *restored.element.state.lock());
        assert_eq!(
            restored.element.read(),
            3,
            "the length's second byte is next"
        );
    }
}
