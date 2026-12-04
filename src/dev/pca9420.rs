//! An NXP PCA9420 power-management IC on I²C, as its host sees it: a register
//! file for the charger and the regulators, an `ON` key input, and an
//! active-low interrupt output.
//!
//! The part sits between a small battery and a microcontroller: a linear
//! charger, two buck converters and two LDOs, with a push-button input that
//! can wake the system. A board model needs it for two things: a driver that
//! programs it at start-up must read back what it wrote, and the board's power
//! key reaches the processor only through this chip's interrupt. Nothing is
//! regulated or charged here: there is no battery and no input supply behind
//! the registers.
//!
//! # Registers
//!
//! Seven-bit address `0x61` (data sheet Table 7: `110 0001`, bit 4 an MTP
//! option, so a trimmed part answers at `0x71`; the `address` property covers
//! that). A write's first byte sets the register pointer and each byte after
//! it goes to the register the pointer is at. A read starts where the pointer
//! is. The pointer moves on after every byte, read or written, and wraps from
//! `0xFF` to `0x00` (§9: "auto increment with address wrap-around"; the data
//! sheet does not say where it wraps).
//!
//! The names are the data sheet's (§9.4, Table 8). Every register resets to
//! zero here: see the differences below.
//!
//! | Reg | Name | Here |
//! | --- | --- | --- |
//! | `00` | `DEV_INFO` | read-only, zero |
//! | `01` | `TOP_INT` | read-only, the summary of the flags: bit 3 while any `SUB_INT0` flag is set, bit 2 for `SUB_INT1`, bit 1 for `SUB_INT2` bits 3:2, bit 0 for `SUB_INT2` bits 1:0 |
//! | `02` | `SUB_INT0` | interrupt flags, write one to clear. Bit 5 (`ON_PUSH_INT`) is the `ON` key's and is the only flag this model sets |
//! | `03` | `SUB_INT0_MSK` | a set bit keeps that flag off the `int` pin |
//! | `04`, `06` | `SUB_INT1`, `SUB_INT2` | interrupt flags, write one to clear. Nothing here raises them |
//! | `05`, `07` | `SUB_INT1_MSK`, `SUB_INT2_MSK` | as `SUB_INT0_MSK`, for their flags |
//! | `09`–`0C` | `TOP_CNTL0`–`TOP_CNTL3` | storage |
//! | `10`–`17` | `CHG_CNTL0`–`CHG_CNTL7` | storage: the charger is not run |
//! | `18`–`1B` | `CHG_STATUS_0`–`CHG_STATUS_3` | read-only, zero: no input supply, not charging |
//! | `20` | `REG_STATUS` | read-only, zero |
//! | `21` | `ACT_DISCHARGE_CNTL_1` | storage |
//! | `22`–`31` | `MODECFG_0_0`–`MODECFG_3_3` | storage: the regulators are not run |
//! | other | | storage, read back as written |
//!
//! "Other" takes in `TOP_CNTL4` (`0D`, write-only on the part), `RESET_MONITOR`
//! (`71`, see the differences below) and the numbers the data sheet does not
//! name or marks reserved. A driver may use one of those: it gets a byte of
//! storage and nothing more. A board that knows what its part keeps there can
//! place a value from the host side with [`Pca9420::set_register`], which is
//! also how the status registers are given anything but zero and how a flag
//! this model has no event for is raised.
//!
//! # The `ON` key and the interrupt
//!
//! `on` is the key input, active low: a push-button to ground (§8.4, the pin
//! has an internal pull-up and acts on a falling edge). When it goes from
//! released to held, bit 5 of `SUB_INT0` is latched. Holding the key does not
//! latch it again, and releasing it latches nothing (Table 11 names only the
//! falling edge).
//!
//! `int` is the part's `INTB`, an open-drain output (Table 3). It idles high
//! and is low while any flag in `SUB_INT0`, `SUB_INT1` or `SUB_INT2` is set
//! whose bit in the matching mask is clear. The host acknowledges by writing
//! the flag's bit back (§9.3, the write-and-clear type).
//!
//! What the chip does by itself when the key is held for seconds (the
//! long-press reset of §8.4, `ON_GLT_LONG`) is not modelled.
//!
//! # Sources
//!
//! NXP, PCA9420 "Power management IC for low-power microcontroller
//! applications", product data sheet Rev. 3.1, 13 January 2022: Table 7 (the
//! address), §9 (auto-increment), §9.3 (write-and-clear registers), Table 8
//! (the register map), Tables 10 to 16 (`TOP_INT`, the `SUB_INT` flags and
//! masks), Table 39 (`CHG_STATUS_1`: `IN_PWR_STATUS` 00 is no input supply),
//! §8.4 and Table 3 (the `ON` and `INTB` pins).
//!
//! The behaviour on the paths a driver for the part exercises — one register
//! per transfer, written as `[register, value]` and read as `[register]` then
//! one byte; the `ON` key's flag at `SUB_INT0` bit 5, acknowledged by writing
//! the bit back and enabled by clearing the same bit of `SUB_INT0_MSK`;
//! `CHG_STATUS_1` and `CHG_STATUS_2` polled and read as zero when nothing is
//! plugged in — is confirmed against the real part, and is kept where the data
//! sheet reads differently.
//!
//! # Known differences from the data sheet
//!
//! - **Reset values.** Every register resets to zero; Table 8 gives non-zero
//!   ones for many, among them `DEV_INFO` `0x01`, `SUB_INT0_MSK` `0x3F` (the
//!   `ON` flag masked until a driver unmasks it), the other masks, the
//!   `TOP_CNTL`, `CHG_CNTL` and `MODECFG` registers, `CHG_STATUS_0` `0x10` and
//!   `CHG_STATUS_2` `0x78`.
//! - **`CHG_STATUS_2` reads zero.** Table 40 gives `BAT_DETAIL_STATUS` 111
//!   ("charger is in reset") at reset, and §9.5.24 says the register is only
//!   valid with input power present; the model returns zero, which a driver
//!   polling it with nothing plugged in is confirmed to work with.
//! - **`RESET_MONITOR` (`71`) is plain storage.** Table 76 gives bit 7
//!   (`ON_FILTERED`) as the debounced `ON` pin level, read-only and `1` while
//!   released, and bits 4:0 as write-one-to-clear reset causes, reset value
//!   `0x80`. The model shows the key nowhere in it.
//! - **No debounce.** Table 11 flags `ON_PUSH_INT` for a falling edge longer
//!   than 5 ms, after a 200 µs deglitch (§8.4); the model latches the flag on
//!   the edge itself.
//! - **No software reset or charger lock.** `TOP_CNTL3` bit 2 (`SW_RST`,
//!   Table 20) resets every register on the part and clears itself; here it is
//!   stored. `CHG_CNTL0` bits 7:3 (`CHG_LOCK`, Table 22) gate writes to the
//!   registers "locked by `CHG_LOCK`"; here every `CHG_CNTL` register takes
//!   every write. Either would change what a driver reads back.
//! - **Nothing else the part does by itself:** ship mode, the watchdog, mode
//!   selection, power-good, `SYSRSTn`.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "nxp.pca9420";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The address the part answers at unless told otherwise.
pub const DEFAULT_ADDRESS: u8 = 0x61;

/// The key input, active low.
pub const ON_PIN: &str = "on";
/// The interrupt output, active low.
pub const INT_PIN: &str = "int";

/// `DEV_INFO`: read-only.
pub const DEV_INFO: u8 = 0x00;
/// `TOP_INT`: read-only, the summary of the three `SUB_INT` registers.
pub const TOP_INT: u8 = 0x01;
/// `SUB_INT0`: system interrupt flags, write one to clear.
pub const SUB_INT0: u8 = 0x02;
/// `SUB_INT0_MSK`: a set bit masks the same bit of [`SUB_INT0`].
pub const SUB_INT0_MSK: u8 = 0x03;
/// `SUB_INT1`: charger interrupt flags, write one to clear.
pub const SUB_INT1: u8 = 0x04;
/// `SUB_INT1_MSK`: a set bit masks the same bit of [`SUB_INT1`].
pub const SUB_INT1_MSK: u8 = 0x05;
/// `SUB_INT2`: regulator interrupt flags, write one to clear.
pub const SUB_INT2: u8 = 0x06;
/// `SUB_INT2_MSK`: a set bit masks the same bit of [`SUB_INT2`].
pub const SUB_INT2_MSK: u8 = 0x07;
/// The `ON` key's bit in [`SUB_INT0`] and [`SUB_INT0_MSK`].
pub const INT_ON_KEY: u8 = 1 << 5;
/// `CHG_STATUS_0`: read-only.
pub const CHG_STATUS_0: u8 = 0x18;
/// `CHG_STATUS_1`: read-only.
pub const CHG_STATUS_1: u8 = 0x19;
/// `CHG_STATUS_2`: read-only.
pub const CHG_STATUS_2: u8 = 0x1a;
/// `CHG_STATUS_3`: read-only.
pub const CHG_STATUS_3: u8 = 0x1b;
/// `REG_STATUS`: read-only.
pub const REG_STATUS: u8 = 0x20;

/// `TOP_INT`'s bits (data sheet Table 10): system (`SUB_INT0`), charger
/// (`SUB_INT1`), buck (`SUB_INT2` bits 3:2) and LDO (`SUB_INT2` bits 1:0).
const TOP_SYS: u8 = 1 << 3;
const TOP_CHG: u8 = 1 << 2;
const TOP_SW: u8 = 1 << 1;
const TOP_LDO: u8 = 1 << 0;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: [u8; 256],
    /// The register pointer.
    ptr: u8,
    /// The next written byte selects the register.
    select: bool,
    /// The `ON` key is held.
    pressed: bool,
}

impl State {
    fn new(pressed: bool) -> State {
        State {
            regs: [0; 256],
            ptr: 0,
            select: false,
            pressed,
        }
    }

    fn write_register(&mut self, byte: u8) {
        let reg = self.ptr;
        match reg {
            SUB_INT0 | SUB_INT1 | SUB_INT2 => self.regs[usize::from(reg)] &= !byte,
            DEV_INFO | TOP_INT | CHG_STATUS_0 | CHG_STATUS_1 | CHG_STATUS_2 | CHG_STATUS_3
            | REG_STATUS => {}
            _ => self.regs[usize::from(reg)] = byte,
        }
        self.ptr = reg.wrapping_add(1);
    }

    /// A register as the host reads it: `TOP_INT` is worked out from the
    /// flags, everything else is what is stored.
    fn value(&self, reg: u8) -> u8 {
        if reg != TOP_INT {
            return self.regs[usize::from(reg)];
        }
        let sub2 = self.regs[usize::from(SUB_INT2)];
        let mut top = 0;
        if self.regs[usize::from(SUB_INT0)] != 0 {
            top |= TOP_SYS;
        }
        if self.regs[usize::from(SUB_INT1)] != 0 {
            top |= TOP_CHG;
        }
        if sub2 & 0x0c != 0 {
            top |= TOP_SW;
        }
        if sub2 & 0x03 != 0 {
            top |= TOP_LDO;
        }
        top
    }

    /// The key is `pressed` now. Only the press itself is an event.
    fn key(&mut self, pressed: bool) {
        if pressed && !self.pressed {
            self.regs[usize::from(SUB_INT0)] |= INT_ON_KEY;
        }
        self.pressed = pressed;
    }

    /// Whether an unmasked flag is pending: `int` is low.
    fn asserted(&self) -> bool {
        [
            (SUB_INT0, SUB_INT0_MSK),
            (SUB_INT1, SUB_INT1_MSK),
            (SUB_INT2, SUB_INT2_MSK),
        ]
        .into_iter()
        .any(|(flags, mask)| self.regs[usize::from(flags)] & !self.regs[usize::from(mask)] != 0)
    }
}

struct Target {
    address: u8,
    state: Mutex<State>,
    int: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "nxp.pca9420@{:#x}", self.address)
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

    fn key(&self, pressed: bool) {
        self.state.lock().key(pressed);
        self.drive();
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        // A repeated start into a read keeps the pointer the write set.
        self.state.lock().select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        {
            let mut s = self.state.lock();
            if s.select {
                s.select = false;
                s.ptr = byte;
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
}

/// The `on` pin as a net sees it.
struct OnPin {
    target: Arc<Target>,
}

impl fmt::Debug for OnPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("OnPin")
    }
}

impl WireSink for OnPin {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.target.key(level.is_low());
    }
}

/// The power-management IC.
#[derive(Debug)]
pub struct Pca9420 {
    target: Arc<Target>,
    bus: Option<Arc<I2cBus>>,
    /// The sinks handed to nets, which hold them only weakly.
    pins: Mutex<Vec<Arc<OnPin>>>,
}

impl Pca9420 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property.
    pub fn new(props: &Props) -> Result<Pca9420> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        r.finish()?;
        let bus = buses::attach(props, bus)?;
        Ok(Pca9420::with_bus(Some(bus), address))
    }

    /// One answering `address` on `bus`, the key released.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>, address: u8) -> Pca9420 {
        Pca9420 {
            target: Arc::new(Target {
                address,
                state: Mutex::with_rank(LockRank::DEVICE, State::new(false)),
                int: Mutex::with_rank(LockRank::LEAF, None),
            }),
            bus,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// The bus-facing side.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.target) as Arc<dyn I2cSlave>
    }

    /// Hold (`true`) or release the `ON` key from the host side: what the
    /// `on` pin does when a net drives it.
    pub fn set_on_key(&self, pressed: bool) {
        self.target.key(pressed);
    }

    /// Whether the `ON` key is held.
    #[must_use]
    pub fn on_key(&self) -> bool {
        self.target.state.lock().pressed
    }

    /// Whether `int` is asserted (low).
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.target.state.lock().asserted()
    }

    /// A register's value, as a read over the bus would return it: a
    /// host-side view with no effect on the register pointer.
    #[must_use]
    pub fn register(&self, reg: u8) -> u8 {
        self.target.state.lock().value(reg)
    }

    /// Place `value` in a register from the host side, read-only ones and
    /// interrupt flags included, and put `int` where the result says.
    ///
    /// For a board that gives the status registers a value, raises a flag the
    /// model has no event for, or knows what its part keeps in a register this
    /// model gives no behaviour. `TOP_INT` is worked out from the flags, so a
    /// value placed there is not what a read returns.
    pub fn set_register(&self, reg: u8, value: u8) {
        self.target.state.lock().regs[usize::from(reg)] = value;
        self.target.drive();
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an NXP PCA9420 I2C power-management IC: the register file, the ON key and its interrupt",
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
            summary: "its seven-bit address (default 0x61)",
        },
    ],
    construct: |props| Ok(Box::new(Pca9420::new(props)?)),
};

impl Device for Pca9420 {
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
        {
            let mut s = self.target.state.lock();
            // The key is the board's, not the chip's: a reset with it held
            // leaves it held, and is not a press.
            *s = State::new(s.pressed);
        }
        self.target.drive();
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        if port != ON_PIN {
            return None;
        }
        let pin = Arc::new(OnPin {
            target: Arc::clone(&self.target),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != INT_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("a PCA9420 drives one pin, `int`"),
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
        w.write_bytes(&s.regs)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        w.write_bool(s.pressed)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new(false);
        let regs = r.read_bytes()?;
        if regs.len() != s.regs.len() {
            return Err(Error::State(String::from(
                "a PCA9420 snapshot with a different register file",
            )));
        }
        s.regs.copy_from_slice(regs);
        s.ptr = r.read_u8()?;
        s.select = r.read_bool()?;
        s.pressed = r.read_bool()?;
        *self.target.state.lock() = s;
        self.target.drive();
        Ok(())
    }
}

impl Instance for Pca9420 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pca9420::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .port(ON_PIN, PortDir::In)
        .port(INT_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    fn dev() -> Pca9420 {
        Pca9420::with_bus(None, DEFAULT_ADDRESS)
    }

    fn write(d: &Pca9420, bytes: &[u8]) {
        let t = &d.target;
        assert_eq!(
            t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
            Ack::Ack
        );
        for b in bytes {
            assert_eq!(t.write(*b), Ack::Ack);
        }
        t.stop();
    }

    fn read(d: &Pca9420, reg: u8, n: usize) -> Vec<u8> {
        let t = &d.target;
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
        t.write(reg);
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read);
        let mut out = Vec::new();
        for i in 0..n {
            out.push(t.read());
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
        }
        t.stop();
        out
    }

    #[test]
    fn it_answers_only_at_its_own_address() {
        let d = dev();
        let t = &d.target;
        assert_eq!(t.address(Address::Seven(0x60), Direction::Write), Ack::Nack);
        assert_eq!(t.address(Address::Seven(0x61), Direction::Read), Ack::Ack);
        let moved = Pca9420::with_bus(None, 0x62);
        assert_eq!(
            moved.target.address(Address::Seven(0x61), Direction::Write),
            Ack::Nack
        );
    }

    #[test]
    fn a_driver_reads_back_the_charger_and_regulator_setup_it_wrote() {
        let d = dev();
        for (reg, v) in [
            (0x09, 0x40),
            (0x0c, 0x02),
            (0x10, 0xa8),
            (0x11, 0x3f),
            (0x17, 0x01),
            (0x21, 0x0f),
            (0x22, 0x80),
            (0x31, 0x2c),
        ] {
            assert_eq!(read(&d, reg, 1), [0], "{reg:#04x} resets to zero");
            write(&d, &[reg, v]);
            assert_eq!(read(&d, reg, 1), [v], "{reg:#04x}");
        }
    }

    #[test]
    fn the_pointer_moves_on_after_every_byte_and_wraps() {
        let d = dev();
        write(&d, &[0x23, 0x2c, 0x45, 0x2c]);
        assert_eq!(read(&d, 0x23, 3), [0x2c, 0x45, 0x2c]);
        // 0x00 is DEV_INFO, read-only: the write wraps onto it and is dropped,
        // and a read wraps onto it too.
        write(&d, &[0xff, 0x11, 0x22, 0x33]);
        assert_eq!(d.register(0x00), 0, "0xFF wraps to 0x00");
        assert_eq!(d.register(0x01), 0, "and on to TOP_INT, also read-only");
        assert_eq!(
            d.register(0x02),
            0,
            "and SUB_INT0, which a write only clears"
        );
        d.set_register(DEV_INFO, 0x22);
        assert_eq!(read(&d, 0xff, 2), [0x11, 0x22]);
    }

    #[test]
    fn the_charger_status_reads_zero_and_cannot_be_written() {
        let d = dev();
        write(&d, &[CHG_STATUS_1, 0xff, 0xff, 0xff, 0x5a]);
        assert_eq!(read(&d, CHG_STATUS_1, 4), [0, 0, 0, 0x5a]);
        d.set_register(CHG_STATUS_1, 0xc0);
        assert_eq!(read(&d, CHG_STATUS_1, 1), [0xc0], "the board's to give");
    }

    #[test]
    fn a_press_latches_the_on_flag_and_holds_int_low_until_it_is_written_back() {
        let d = dev();
        assert!(!d.interrupting());
        d.set_on_key(true);
        assert!(d.on_key());
        assert!(d.interrupting());
        assert_eq!(read(&d, SUB_INT0, 1), [INT_ON_KEY]);
        assert!(d.interrupting(), "reading the flag does not acknowledge it");
        write(&d, &[SUB_INT0, !INT_ON_KEY]);
        assert!(d.interrupting(), "other bits written back leave it");
        write(&d, &[SUB_INT0, INT_ON_KEY]);
        assert!(!d.interrupting());
        assert_eq!(read(&d, SUB_INT0, 1), [0]);
    }

    #[test]
    fn holding_and_releasing_the_key_latch_nothing_more() {
        let d = dev();
        d.set_on_key(true);
        write(&d, &[SUB_INT0, INT_ON_KEY]);
        d.set_on_key(true);
        assert!(!d.interrupting(), "still held: not a second press");
        d.set_on_key(false);
        assert!(!d.on_key());
        assert!(!d.interrupting(), "a release is not flagged");
        d.set_on_key(true);
        assert!(d.interrupting(), "the next press is");
    }

    #[test]
    fn a_masked_flag_is_latched_without_the_interrupt() {
        let d = dev();
        write(&d, &[SUB_INT0_MSK, INT_ON_KEY]);
        d.set_on_key(true);
        assert!(!d.interrupting());
        assert_eq!(read(&d, SUB_INT0, 1), [INT_ON_KEY], "pending all the same");
        write(&d, &[SUB_INT0_MSK, 0x00]);
        assert!(d.interrupting(), "unmasking lets it through");
    }

    #[test]
    fn the_on_pin_is_the_key_active_low() {
        let d = dev();
        let pin = d.sink(ON_PIN, &[]).expect("an input pin");
        assert!(d.sink("off", &[]).is_none());
        pin.sink.set_level(WireId::NONE, pin.line, Level::High);
        assert!(!d.on_key());
        assert!(!d.interrupting());
        pin.sink.set_level(WireId::NONE, pin.line, Level::Low);
        assert!(d.on_key(), "pulled to ground");
        assert!(d.interrupting());
        pin.sink.set_level(WireId::NONE, pin.line, Level::High);
        assert!(!d.on_key());
        assert!(d.interrupting(), "until acknowledged");
    }

    #[test]
    fn a_register_given_no_behaviour_is_plain_storage() {
        let d = dev();
        assert_eq!(read(&d, 0x71, 1), [0]);
        d.set_on_key(true);
        assert_eq!(read(&d, 0x71, 1), [0], "the key does not show there");
        write(&d, &[0x71, 0x80]);
        assert_eq!(read(&d, 0x71, 1), [0x80]);
        d.set_register(0x71, 0x01);
        assert_eq!(read(&d, 0x71, 1), [0x01], "unless the board puts it there");
    }

    #[test]
    fn top_int_summarises_the_flags_and_cannot_be_written() {
        let d = dev();
        write(&d, &[TOP_INT, 0xff]);
        assert_eq!(read(&d, TOP_INT, 1), [0]);
        d.set_on_key(true);
        assert_eq!(read(&d, TOP_INT, 1), [TOP_SYS]);
        d.set_register(SUB_INT1, 0x01);
        d.set_register(SUB_INT2, 0x08);
        assert_eq!(read(&d, TOP_INT, 1), [TOP_SYS | TOP_CHG | TOP_SW]);
        d.set_register(SUB_INT2, 0x02);
        assert_eq!(d.register(TOP_INT), TOP_SYS | TOP_CHG | TOP_LDO);
        write(&d, &[SUB_INT0, 0xff, 0xff, 0xff, 0xff, 0xff]);
        assert_eq!(read(&d, TOP_INT, 1), [0], "clear once every flag is");
    }

    #[test]
    fn the_charger_and_regulator_flags_clear_on_write_and_drive_int_unmasked() {
        let d = dev();
        write(&d, &[SUB_INT1, 0x7f]);
        write(&d, &[SUB_INT2, 0x0f]);
        assert_eq!(read(&d, SUB_INT1, 1), [0], "a write only clears");
        assert_eq!(read(&d, SUB_INT2, 1), [0]);
        assert!(!d.interrupting());
        write(&d, &[SUB_INT1_MSK, 0x01]);
        d.set_register(SUB_INT1, 0x01);
        assert!(!d.interrupting(), "masked");
        d.set_register(SUB_INT2, 0x04);
        assert!(d.interrupting(), "SUB_INT2 is unmasked");
        write(&d, &[SUB_INT2, 0x04]);
        assert!(!d.interrupting());
        assert_eq!(
            read(&d, SUB_INT1, 1),
            [0x01],
            "still pending under its mask"
        );
    }

    #[test]
    fn the_read_only_registers_ignore_writes() {
        let d = dev();
        for reg in [DEV_INFO, CHG_STATUS_0, CHG_STATUS_3, REG_STATUS] {
            write(&d, &[reg, 0x5a]);
            assert_eq!(read(&d, reg, 1), [0], "{reg:#04x}");
            d.set_register(reg, 0x5a);
            assert_eq!(read(&d, reg, 1), [0x5a], "{reg:#04x}: the board's to give");
        }
    }

    #[test]
    fn a_reset_clears_the_registers_and_leaves_the_key_as_the_board_holds_it() {
        let d = dev();
        write(&d, &[0x10, 0xa8]);
        d.set_on_key(true);
        d.reset(ResetKind::Cold);
        assert_eq!(d.register(0x10), 0);
        assert!(!d.interrupting(), "the flag is gone");
        assert!(d.on_key(), "still held");
        d.set_on_key(true);
        assert!(!d.interrupting(), "and held is not pressed");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let d = dev();
        write(&d, &[0x10, 0xa8, 0x3f]);
        write(&d, &[SUB_INT0_MSK, 0x1f]);
        d.set_on_key(true);
        // Mid-transfer: the pointer set, the register not yet written.
        d.target
            .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
        let save = |d: &Pca9420| {
            let mut shape = MachineShape::new();
            shape.add_device("pmic", CLASS.name).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut chunk = wr.chunk("pmic", CLASS.name, CLASS.version).unwrap();
                d.save(&mut chunk).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let bytes = save(&d);
        let back = dev();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("pmic", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.target.state.lock().clone();
        assert_eq!(restored, *d.target.state.lock());
        assert!(back.interrupting(), "the pending press came with it");
        assert_eq!(save(&back), bytes);
    }
}
