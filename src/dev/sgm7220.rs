//! An SG Micro SGM7220 USB Type-C configuration-channel controller on I²C:
//! the chip that watches a Type-C connector's CC pins, decides the port's
//! role and orientation, and tells the host about it through a small register
//! file and an interrupt.
//!
//! **Nothing is ever plugged in.** There is no cable or partner model behind
//! the CC pins, so the part stays unattached: `ATTACHED_STATE` reads `00`,
//! no current mode or accessory is detected, and the cable direction keeps its
//! power-on value. What a driver gets is the identity string, the
//! configuration fields it writes reading back, and the soft reset.
//!
//! # Registers
//!
//! Seven-bit address `0x47` with the `ADDR` pin low and `0x67` with it high
//! (pin description, Table 5); the `address` property picks. A write's first
//! byte is the sub-address and every data byte after it goes to the next
//! register up (Programming, write procedure steps 3 to 7). A read starts at
//! the sub-address of the last write, or else one past the last register
//! read, register `0x00` after power-up (read procedure step 3), and moves on
//! after each byte. The pointer is eight bits and wraps from `0xFF` to `0x00`;
//! the data sheet does not say, so the wrap is this model's choice.
//!
//! The names and access types are the data sheet's (Tables 6 and 7): `R`
//! read, `W` write, `S` set by writing 1, `C` cleared by writing 1, `U`
//! updated by the hardware.
//!
//! | Reg | Bits | Name | Access | Here |
//! | --- | --- | --- | --- | --- |
//! | `00`–`07` | 7:0 | `DEVICE_ID` | R | `07` down to `00`: `{00, 54, 55, 53, 42, 33, 32, 30}`, ASCII "TUSB320" read from `06` down; `00` reads `0x30` |
//! | `08` | 7:6 | `CURRENT_MODE_ADVERTISE` | RW | storage |
//! | `08` | 5:4 | `CURRENT_MODE_DETECT` | RU | `00`: nothing attached |
//! | `08` | 3:1 | `ACCESSORY_CONNECTED` | RU | `000`: nothing attached |
//! | `08` | 0 | `ACTIVE_CABLE_DETECTION` | RU | 0 |
//! | `09` | 7:6 | `ATTACHED_STATE` | RU | `00`, not attached |
//! | `09` | 5 | `CABLE_DIR` | RU | 1 (CC2), the power-on value |
//! | `09` | 4 | `INTERRUPT_STATUS` | RCU | write 1 to clear; see below |
//! | `09` | 3 | reserved | R | 0 |
//! | `09` | 2:1 | `DRP_DUTY_CYCLE` | RW | storage |
//! | `09` | 0 | `DISABLE_UFP_ACCESSORY` | RW | storage |
//! | `0A` | 7:6 | `DEBOUNCE` | RW | storage |
//! | `0A` | 5:4 | `MODE_SELECT` | RW | storage, taken only while unattached (always, here) |
//! | `0A` | 3 | `I2C_SOFT_RESET` | RSU | writing 1 is a soft reset; reads 0 |
//! | `0A` | 2:1 | `SOURCE_PREF` | RW | storage |
//! | `0A` | 0 | `DISABLE_TERM` | RW | storage |
//! | `45` | 7:3 | reserved | R | 0 |
//! | `45` | 2 | `DISABLE_RD_RP` | RW | storage |
//! | `45` | 1:0 | reserved | RW | storage |
//! | others | | | | read 0, writes ignored |
//!
//! Every field powers up as the data sheet's default: zero, except
//! `CABLE_DIR`, which is 1. Table 7 gives no default for `45` bits 1:0 ("Do
//! not change default value"); here they power up as 0. The data sheet does
//! not describe the addresses it leaves out; here they read 0 and ignore
//! writes.
//!
//! # The soft reset
//!
//! Writing `I2C_SOFT_RESET` as 1 "resets the digital logic" and the bit
//! clears itself (Table 7). Table 7 names the fields it may affect:
//! `CURRENT_MODE_DETECT`, `ACTIVE_CABLE_DETECTION`, `ACCESSORY_CONNECTED`,
//! `ATTACHED_STATE` and `CABLE_DIR`. Here those go back to their power-on
//! values and the read-write fields are kept. The reset takes effect at once
//! and the bit reads 0 straight after; the part's 6 to 15 ms `tSOFT_RESET`
//! (Electrical Characteristics) is not modelled. The rest of the byte the
//! reset is written in is stored as usual.
//!
//! # The interrupt
//!
//! `int` is the part's `INT_N`, an open-drain active-low output (pin
//! description). The data sheet has the chip pull it low and set
//! `INTERRUPT_STATUS` whenever the hardware changes a register, until the
//! host clears the bit by writing 1 to it (Table 7; Feature Description, I²C
//! mode). Here `int` is low exactly while `INTERRUPT_STATUS` is set. The only
//! hardware update this model makes is the soft reset's, which raises the
//! interrupt if it changed a field; with nothing ever attached it never does,
//! so in practice the pin stays high. The data sheet does not say whether a
//! host write to a read-write field counts as a change; here it does not.
//!
//! # Not modelled
//!
//! The CC state machine itself, VBUS detection, the `PORT`, `EN`, `ID` and
//! `VBUS_DET` pins, GPIO mode (`ADDR` floating), and the `OUT1`–`OUT3`
//! functions of the shared pins. The `MODE_SELECT`, `DEBOUNCE`,
//! `SOURCE_PREF`, `DRP_DUTY_CYCLE`, `DISABLE_TERM` and `DISABLE_RD_RP`
//! settings are kept but have nothing to act on.
//!
//! # Sources
//!
//! SG Micro, *SGM7220 USB Type-C Configuration Channel Logic and Port
//! Control*, data sheet rev. A.3 (August 2021): the pin description (`ADDR`,
//! `INT_N`), the Feature Description, the Programming section with Table 5
//! (addresses) and the read and write procedures, Tables 6 and 7 (the
//! register map), and the Electrical Characteristics (`tSOFT_RESET`).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "sgmicro.sgm7220";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The address with the `ADDR` pin low (Table 5), the default.
pub const DEFAULT_ADDRESS: u8 = 0x47;

/// The address with the `ADDR` pin high (Table 5).
pub const ADDRESS_HIGH: u8 = 0x67;

/// The interrupt output, `INT_N`, active low.
pub const INT_PIN: &str = "int";

/// `DEVICE_ID`, registers `0x00` to `0x07` in address order (Table 7 lists
/// them from `0x07` down).
const DEVICE_ID: [u8; 8] = [0x30, 0x32, 0x33, 0x42, 0x53, 0x55, 0x54, 0x00];

/// Register `0x08`: current modes, accessory and active cable.
const REG_08: u8 = 0x08;
/// Register `0x09`: attachment, direction, interrupt, DRP duty cycle.
const REG_09: u8 = 0x09;
/// Register `0x0A`: debounce, mode, soft reset, source preference.
const REG_0A: u8 = 0x0a;
/// Register `0x45`: `DISABLE_RD_RP`.
const REG_45: u8 = 0x45;

/// `0x08`: `CURRENT_MODE_ADVERTISE`, the host's.
const R08_RW: u8 = 0xc0;
/// `0x08`: `CURRENT_MODE_DETECT`, `ACCESSORY_CONNECTED`,
/// `ACTIVE_CABLE_DETECTION`, the hardware's.
const R08_RU: u8 = 0x3f;
/// `0x09`: `DRP_DUTY_CYCLE` and `DISABLE_UFP_ACCESSORY`.
const R09_RW: u8 = 0x07;
/// `0x09`: `ATTACHED_STATE` and `CABLE_DIR`.
const R09_RU: u8 = 0xe0;
/// `0x09`: `ATTACHED_STATE`.
const ATTACHED_STATE: u8 = 0xc0;
/// `0x09`: `CABLE_DIR`, 1 for CC2.
const CABLE_DIR: u8 = 1 << 5;
/// `0x09`: `INTERRUPT_STATUS`.
const INTERRUPT_STATUS: u8 = 1 << 4;
/// `0x0A`: `MODE_SELECT`.
const MODE_SELECT: u8 = 0x30;
/// `0x0A`: `I2C_SOFT_RESET`.
const I2C_SOFT_RESET: u8 = 1 << 3;
/// `0x0A`: every field but `I2C_SOFT_RESET`.
const R0A_RW: u8 = !I2C_SOFT_RESET;
/// `0x45`: `DISABLE_RD_RP` and the two reserved read-write bits.
const R45_RW: u8 = 0x07;

/// `0x09` at power-on: `CABLE_DIR` set, everything else clear.
const R09_POR: u8 = CABLE_DIR;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    r08: u8,
    r09: u8,
    r0a: u8,
    r45: u8,
    /// Where the next byte read comes from.
    ptr: u8,
    /// Where the next data byte written goes.
    wptr: u8,
    /// The next written byte is the sub-address.
    select: bool,
}

impl State {
    fn new() -> State {
        State {
            r08: 0,
            r09: R09_POR,
            r0a: 0,
            r45: 0,
            ptr: 0,
            wptr: 0,
            select: false,
        }
    }

    fn value(&self, reg: u8) -> u8 {
        match reg {
            0x00..=0x07 => DEVICE_ID[usize::from(reg)],
            REG_08 => self.r08,
            REG_09 => self.r09,
            REG_0A => self.r0a,
            REG_45 => self.r45,
            _ => 0,
        }
    }

    fn write_register(&mut self, byte: u8) {
        let reg = self.wptr;
        match reg {
            REG_08 => self.r08 = (self.r08 & R08_RU) | (byte & R08_RW),
            REG_09 => {
                let mut v = (self.r09 & !R09_RW) | (byte & R09_RW);
                if byte & INTERRUPT_STATUS != 0 {
                    v &= !INTERRUPT_STATUS;
                }
                self.r09 = v;
            }
            REG_0A => {
                let mut v = byte & R0A_RW;
                // MODE_SELECT is taken only in the unattached state (Table 7).
                if self.r09 & ATTACHED_STATE != 0 {
                    v = (v & !MODE_SELECT) | (self.r0a & MODE_SELECT);
                }
                self.r0a = v;
                if byte & I2C_SOFT_RESET != 0 {
                    self.soft_reset();
                }
            }
            REG_45 => self.r45 = byte & R45_RW,
            _ => {}
        }
        self.wptr = reg.wrapping_add(1);
    }

    /// `I2C_SOFT_RESET`: the hardware-updated fields back to power-on. A
    /// change is a hardware update, so it raises the interrupt.
    fn soft_reset(&mut self) {
        let r08 = self.r08 & !R08_RU;
        let r09 = (self.r09 & !R09_RU) | (R09_POR & R09_RU);
        if r08 != self.r08 || r09 != self.r09 {
            self.r08 = r08;
            self.r09 = r09 | INTERRUPT_STATUS;
        }
    }

    /// `int` is low.
    fn asserted(&self) -> bool {
        self.r09 & INTERRUPT_STATUS != 0
    }
}

struct Target {
    address: u8,
    state: Mutex<State>,
    int: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "sgmicro.sgm7220@{:#x}", self.address)
    }
}

impl Target {
    /// Put `int` where the state says. Never called with the state lock held.
    fn drive(&self) {
        let low = self.state.lock().asserted();
        // Bind first: the guard must be gone before the wire reaches its sink.
        let out = self.int.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(!low));
        }
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        self.state.lock().select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        {
            let mut s = self.state.lock();
            if s.select {
                // A read after this starts at the sub-address, however many
                // data bytes follow it.
                s.select = false;
                s.ptr = byte;
                s.wptr = byte;
            } else {
                s.write_register(byte);
            }
        }
        self.drive();
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let s = self.state.lock();
        s.value(s.ptr)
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

/// The Type-C port controller.
#[derive(Debug)]
pub struct Sgm7220 {
    target: Arc<Target>,
    bus: Option<Arc<I2cBus>>,
}

impl Sgm7220 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed, out-of-range or unknown
    /// property.
    pub fn new(props: &Props) -> Result<Sgm7220> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        r.finish()?;
        let bus = buses::attach(props, bus)?;
        Ok(Sgm7220::with_bus(Some(bus), address))
    }

    /// One answering `address` on `bus`, as it powers up.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>, address: u8) -> Sgm7220 {
        Sgm7220 {
            target: Arc::new(Target {
                address,
                state: Mutex::with_rank(LockRank::DEVICE, State::new()),
                int: Mutex::with_rank(LockRank::LEAF, None),
            }),
            bus,
        }
    }

    /// The bus-facing side.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.target) as Arc<dyn I2cSlave>
    }

    /// A register's value, as a read over the bus would return it: a
    /// host-side view with no effect on the register pointer.
    #[must_use]
    pub fn register(&self, reg: u8) -> u8 {
        self.target.state.lock().value(reg)
    }

    /// Whether `int` is asserted (low).
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.target.state.lock().asserted()
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an SG Micro SGM7220 I2C USB Type-C port controller with nothing plugged in",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the I2C bus it sits on, by name",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "its seven-bit address: 0x47 with ADDR low (default), 0x67 with it high",
        },
    ],
    construct: |props| Ok(Box::new(Sgm7220::new(props)?)),
};

impl Device for Sgm7220 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // The chip is on the board's supply and has no reset input but `EN`,
        // which the model does not have: only a cold start powers it up again.
        if kind == ResetKind::Cold {
            *self.target.state.lock() = State::new();
        } else {
            self.target.state.lock().select = false;
        }
        self.target.drive();
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != INT_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("an SGM7220 drives one pin, `int`"),
            });
        }
        *self.target.int.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        // `int` idles high, and a fresh net is low.
        self.target.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.target.state.lock().clone();
        w.write_u8(s.r08)?;
        w.write_u8(s.r09)?;
        w.write_u8(s.r0a)?;
        w.write_u8(s.r45)?;
        w.write_u8(s.ptr)?;
        w.write_u8(s.wptr)?;
        w.write_bool(s.select)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        // Masked as the registers are, so a snapshot cannot hold a value the
        // part could not.
        let s = State {
            r08: r.read_u8()?,
            r09: r.read_u8()? & !0x08,
            r0a: r.read_u8()? & R0A_RW,
            r45: r.read_u8()? & R45_RW,
            ptr: r.read_u8()?,
            wptr: r.read_u8()?,
            select: r.read_bool()?,
        };
        *self.target.state.lock() = s;
        self.target.drive();
        Ok(())
    }
}

impl Instance for Sgm7220 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sgm7220::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .port(INT_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use alloc::vec::Vec;

    const ADDR: Address = Address::Seven(DEFAULT_ADDRESS);

    fn dev() -> Sgm7220 {
        Sgm7220::with_bus(None, DEFAULT_ADDRESS)
    }

    fn write(d: &Sgm7220, reg: u8, data: &[u8]) {
        let t = &d.target;
        assert_eq!(t.address(ADDR, Direction::Write), Ack::Ack);
        t.write(reg);
        for b in data {
            assert_eq!(t.write(*b), Ack::Ack);
        }
        t.stop();
    }

    /// `n` bytes from wherever the pointer is.
    fn read_on(d: &Sgm7220, n: usize) -> Vec<u8> {
        let t = &d.target;
        assert_eq!(t.address(ADDR, Direction::Read), Ack::Ack);
        let out = (0..n)
            .map(|i| {
                let b = t.read();
                t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
                b
            })
            .collect();
        t.stop();
        out
    }

    fn read(d: &Sgm7220, reg: u8, n: usize) -> Vec<u8> {
        let t = &d.target;
        t.address(ADDR, Direction::Write);
        t.write(reg);
        read_on(d, n)
    }

    fn save(d: &Sgm7220) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("typec", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("typec", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    }

    /// FNV-1a, so the round trip is stated as one number.
    fn hash(bytes: &[u8]) -> u64 {
        bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
            (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
        })
    }

    #[test]
    fn it_answers_only_its_own_address() {
        let d = dev();
        assert_eq!(d.target.address(ADDR, Direction::Write), Ack::Ack);
        assert_eq!(
            d.target
                .address(Address::Seven(ADDRESS_HIGH), Direction::Write),
            Ack::Nack
        );
        let d = Sgm7220::with_bus(None, ADDRESS_HIGH);
        assert_eq!(
            d.target
                .address(Address::Seven(ADDRESS_HIGH), Direction::Read),
            Ack::Ack
        );
        assert_eq!(d.target.address(ADDR, Direction::Read), Ack::Nack);
    }

    #[test]
    fn the_identity_reads_back_through_the_auto_increment() {
        let d = dev();
        // Power-up: a read with no write before it starts at 0x00.
        assert_eq!(read_on(&d, 8), b"023BSUT\0");
        // And carries on one past the last register read.
        assert_eq!(read_on(&d, 3), [0x00, 0x20, 0x00]);
        assert_eq!(read(&d, 0x00, 11), b"023BSUT\0\0\x20\0");
        // The identity ignores writes.
        write(&d, 0x00, &[0xff; 8]);
        assert_eq!(read(&d, 0x00, 8), DEVICE_ID);
    }

    #[test]
    fn a_read_after_a_write_starts_at_the_written_sub_address() {
        let d = dev();
        write(&d, 0x08, &[0x80, 0x01, 0x40]);
        assert_eq!(read_on(&d, 3), [0x80, 0x21, 0x40]);
    }

    #[test]
    fn the_fields_honour_their_access_types() {
        let d = dev();
        write(&d, 0x08, &[0xff, 0xff, 0xff]);
        assert_eq!(
            read(&d, 0x08, 3),
            [
                0xc0, // CURRENT_MODE_ADVERTISE only; the RU fields stay 0
                0x27, // CABLE_DIR still 1, ATTACHED_STATE 00, reserved 0, RW bits set; 1 cleared nothing
                0xf7, // everything but the self-clearing soft reset
            ]
        );
        write(&d, 0x45, &[0xff]);
        assert_eq!(
            read(&d, 0x45, 1),
            [0x07],
            "bits 7:3 are reserved, read-only"
        );
        write(&d, 0x09, &[0x00]);
        assert_eq!(read(&d, 0x09, 1), [0x20], "RU fields ignore a 0 too");
        // Unlisted addresses read 0 and ignore writes.
        write(&d, 0x0b, &[0x5a]);
        assert_eq!(read(&d, 0x0b, 1), [0]);
        assert!(!d.interrupting(), "host writes raise nothing");
    }

    #[test]
    fn interrupt_status_is_cleared_by_writing_one() {
        let d = dev();
        d.target.state.lock().r09 |= INTERRUPT_STATUS;
        assert!(d.interrupting());
        write(&d, 0x09, &[0x00]);
        assert!(d.interrupting(), "writing 0 has no effect");
        write(&d, 0x09, &[INTERRUPT_STATUS | 0x02]);
        assert!(!d.interrupting());
        assert_eq!(read(&d, 0x09, 1), [0x22]);
    }

    #[test]
    fn the_soft_reset_clears_itself_and_resets_the_hardware_fields() {
        let d = dev();
        write(&d, 0x08, &[0x40]);
        write(&d, 0x09, &[0x05]);
        // As if a sink had been attached on CC1 with a medium current.
        {
            let mut s = d.target.state.lock();
            s.r08 |= 0x10;
            s.r09 = (s.r09 & !R09_RU) | 0x80;
        }
        write(&d, 0x0a, &[0x48 | 0x02]);
        assert_eq!(read(&d, 0x08, 3), [0x40, 0x35, 0x42]);
        assert!(d.interrupting(), "the reset changed fields");
        // With nothing to reset, nothing changes and nothing is raised.
        write(&d, 0x09, &[0x10 | 0x05]);
        write(&d, 0x0a, &[0x08]);
        assert_eq!(read(&d, 0x08, 3), [0x40, 0x25, 0x00]);
        assert!(!d.interrupting());
    }

    #[test]
    fn mode_select_is_taken_while_unattached() {
        let d = dev();
        for mode in [0x10, 0x20, 0x30, 0x00] {
            write(&d, 0x0a, &[mode]);
            assert_eq!(read(&d, 0x0a, 1), [mode]);
        }
        // Not while attached (a state this model never reaches by itself).
        write(&d, 0x0a, &[0x20]);
        d.target.state.lock().r09 |= 0x40;
        write(&d, 0x0a, &[0x10 | 0xc0]);
        assert_eq!(read(&d, 0x0a, 1), [0x20 | 0xc0]);
    }

    #[test]
    fn only_a_cold_reset_powers_it_up_again() {
        let d = dev();
        write(&d, 0x0a, &[0x31]);
        d.reset(ResetKind::Warm);
        assert_eq!(read(&d, 0x0a, 1), [0x31]);
        d.reset(ResetKind::Cold);
        assert_eq!(read(&d, 0x0a, 1), [0x00]);
    }

    #[test]
    fn a_debug_read_changes_nothing() {
        let d = dev();
        write(&d, 0x09, &[]);
        d.target.state.lock().r09 |= INTERRUPT_STATUS;
        let before = d.target.state.lock().clone();
        let bytes = save(&d);
        assert_eq!(d.target.peek(), 0x30);
        assert_eq!(d.register(0x09), 0x30);
        assert_eq!(*d.target.state.lock(), before);
        assert_eq!(hash(&save(&d)), hash(&bytes));
    }

    #[test]
    fn a_snapshot_round_trips() {
        let d = dev();
        write(&d, 0x08, &[0x80, 0x03, 0x96]);
        write(&d, 0x45, &[0x04]);
        d.target.state.lock().r09 |= INTERRUPT_STATUS;
        read(&d, 0x00, 3);
        // Mid-transfer: the sub-address still to come.
        d.target.address(ADDR, Direction::Write);
        let bytes = save(&d);
        let back = dev();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("typec", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.target.state.lock().clone();
        assert_eq!(restored, *d.target.state.lock());
        assert!(back.interrupting());
        assert_eq!(hash(&save(&back)), hash(&bytes));
    }

    #[test]
    fn the_properties_are_checked() {
        use crate::core::props::Value;
        assert!(Sgm7220::new(&Props::new()).is_err(), "no bus");
        let props = Props::new().with("address", Value::Uint(0x80));
        let mut r = props.reader();
        assert!(
            r.or_range("address", 0x47, 0..=0x7f).is_err(),
            "out of range"
        );
    }
}
