//! A Texas Instruments BQ2560x single-cell battery charger on I²C, as its
//! host sees it: the register file a driver programs the charge with, and the
//! status and fault bytes it polls.
//!
//! The charger does its work in analogue; what software has of it is twelve
//! registers. This model keeps what the host writes, comes up with the data
//! sheet's power-on values, and reports an input, a charge state and a fault
//! byte that the board fixes with properties. Nothing is charged and no time
//! passes in it: the watchdog and the safety timers do not run.
//!
//! # Registers
//!
//! Seven-bit address `0x6B`. A write's first byte sets the register pointer;
//! every byte after it, read or written, moves the pointer on. A read past
//! the last register returns `0xFF`, and a write there is acknowledged and
//! dropped.
//!
//! | Reg | Power-on | Here |
//! | --- | --- | --- |
//! | `00` | `17` | `EN_HIZ`, `EN_ICHG_MON`, `IINDPM`: storage |
//! | `01` | `1A` | `PFM_DIS`, `OTG_CONFIG`, `CHG_CONFIG`, `SYS_MIN`, `MIN_VBAT_SEL`: storage. `WD_RST` (bit 6) reads 0: it goes back to 0 once the watchdog is reset, which here is at once |
//! | `02` | `A2` | `BOOST_LIM`, `Q1_FULLON`, `ICHG`: storage |
//! | `03` | `22` | `IPRECHG`, `ITERM`: storage |
//! | `04` | `58` | `VREG`, `TOPOFF_TIMER`, `VRECHG`: storage |
//! | `05` | `9F` | `EN_TERM`, `WATCHDOG`, `EN_TIMER`, `CHG_TIMER`, `TREG`, `JEITA_ISET`: storage |
//! | `06` | `66` | `OVP`, `BOOSTV`, `VINDPM`: storage |
//! | `07` | `4C` | `IINDET_EN`, `TMR2X_EN`, `BATFET_DIS`, `JEITA_VSET`, `BATFET_DLY`, `BATFET_RST_EN`, `VDPM_BAT_TRACK`: storage |
//! | `08` | | read-only status: `VBUS_STAT` 7:5 and `CHRG_STAT` 4:3 and `PG_STAT` 2 from the properties; `THERM_STAT` and `VSYS_STAT` read 0 |
//! | `09` | | read-only faults: the `fault` property |
//! | `0A` | `00` | `VBUS_GD` (bit 7) from the `vbus-good` property; `VINDPM_INT_MASK` and `IINDPM_INT_MASK` (bits 1:0) are storage; the status bits between read 0 |
//! | `0B` | | `PN` 6:3 from the `part-number` property; the revision reads 0. Writing `REG_RST` (bit 7) puts every register back to its power-on value, and the bit reads 0 |
//! | `0C` | `00` | only with `reg0c`: plain storage |
//!
//! "Storage" is a byte that reads back as written and does nothing.
//! `IINDET_EN` is one of those: the part clears it when input detection
//! completes, and this model has no detection to complete.
//!
//! # What the board says about the supply
//!
//! With no properties the charger has nothing on its input, is not charging
//! and has no fault: `08`, `09` and `0A` read 0. A board with a supply
//! plugged in sets `vbus-stat` (`1` a USB host, `3` an adapter, `7` OTG),
//! `chrg-stat` (`1` pre-charge, `2` fast charge, `3` done), `power-good` and
//! `vbus-good`. They are fixed for the run.
//!
//! The part latches a fault until the host has read it once; `fault` is a
//! standing condition instead, reported on every read. The data sheet also
//! says register `09` does not take part in multi-byte transfers; here it is
//! read and stepped over like any other.
//!
//! # The family
//!
//! The registers above are the BQ25601's, which answers part number `2`.
//! Its relatives are told apart by that field, and may sit at another
//! address: `part-number` and `address` say which one the board carries.
//! `reg0c` adds a thirteenth register for a part whose map goes one further.
//! It is modelled from a driver for the family that reads and writes `0C`.
//! None of the BQ25600, BQ25600D, BQ25601 or BQ25601D data sheets has a
//! register `0C` (each map ends at `0B`), so what it holds is unknown and it
//! is storage that resets to 0.
//!
//! Those four share the address, the map of `00`–`0B` and the power-on values
//! in the table above; only `PN` tells them apart. The BQ25600 answers `0000`
//! and the BQ25600D `0001` (SLUSCJ4B, Table 8-18). The BQ25601D's table
//! describes `PN` as `0010`, the BQ25601's own value, although its POR
//! column and the `[reset = 00111xxx]` heading of section 9.7.12 still print
//! `0111`; the revision history records the description's change from `0111`
//! to `0010` (SLUSDA2B, Table 9-17 and section 4). `REG05` bit 6, reserved
//! storage on the BQ25601, is `OVPFET_DIS` on the BQ25600; it is storage here
//! either way.
//!
//! # Reset
//!
//! The charger is supplied from the battery and the input, not from its
//! host's rail, so only a cold start brings the power-on values back. Any
//! other reset ends a transfer in progress and leaves the registers alone.
//!
//! # Sources
//!
//! Texas Instruments' BQ25601 data sheet, SLUSCK5A (March 2017, revised
//! March 2023):
//!
//! - section 9.5.1: target address `6BH`, and "a register read beyond REG0B
//!   (0x0B) returns 0xFF";
//! - section 9.5.1.7, Figures 9-18 and 9-19: the multi-write and multi-read,
//!   one register on per byte;
//! - section 9.6, Tables 9-5 to 9-12: the power-on values of `00`–`07` above,
//!   bit by bit from the POR columns. Table 9-6: `WD_RST` is "back to 0 after
//!   watchdog timer reset". Table 9-12: `IINDET_EN` "returns to 0 after input
//!   detection is complete";
//! - Table 9-13: the `VBUS_STAT`, `CHRG_STAT` and `PG_STAT` encodings the
//!   properties take;
//! - Table 9-15: `REG0A`, `VBUS_GD` and the status bits read-only, the two
//!   interrupt masks read/write with POR 0;
//! - Table 9-16: `REG_RST` "resets to 0 after register reset is completed",
//!   and the BQ25601's `PN` is `0010`.
//!
//! The relatives: SLUSCJ4B (BQ25600, BQ25600D; June 2017, revised March 2022)
//! section 8.6, and SLUSDA2B (BQ25601D; July 2018, revised February 2022)
//! section 9.7, whose `[reset = …]` headings give `00`–`07` as the same eight
//! bytes. `0C` is from how a driver for the family uses it, as said above.
//!
//! # Where this differs from the data sheet
//!
//! What follows is left as it is on purpose: the model is confirmed against
//! the part on these paths, and the data sheet is the less certain of the two.
//!
//! - **An undefined register address.** Section 9.5.1.6 says the charger
//!   answers a register address it does not define with a NACK and goes back
//!   to idle. Here every register byte is acknowledged, a read past the last
//!   register returns `0xFF` (as section 9.5.1 itself says) and a write there
//!   is dropped.
//! - **Fault latching and `09` in a burst.** Sections 9.4.5.3 and 9.5.1.7:
//!   `REG09` holds a fault until it has been read, and does not take part in
//!   multi-read or multi-write. Here `fault` is a standing condition and `09`
//!   is stepped through like any other register, as said above. With a fault
//!   that never changes, a latch would read the same on both reads anyway.
//! - **Over-range fields.** Tables 9-7, 9-8 and 9-9 say an `ICHG` above
//!   `110010`, an `IPRECHG` above `1100` and a `VREG` above `11000` are
//!   clamped to that value. The table does not say whether the register then
//!   reads back clamped; here it reads back as written.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "ti.bq2560x";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The BQ25601's target address.
pub const DEFAULT_ADDRESS: u8 = 0x6b;
/// The BQ25601's `PN` field.
pub const DEFAULT_PART_NUMBER: u8 = 0b0010;

const REG_POWER_ON: u8 = 0x01;
const REG_STATUS: u8 = 0x08;
const REG_FAULT: u8 = 0x09;
const REG_MASK: u8 = 0x0a;
const REG_PART: u8 = 0x0b;
const REG_EXTRA: u8 = 0x0c;

/// `REG01`: the watchdog kick, which never reads back as set.
const WD_RST: u8 = 1 << 6;
/// `REG0A`: the two interrupt masks, its only writable bits.
const INT_MASKS: u8 = 0b11;
/// `REG0A`: an input is attached.
const VBUS_GD: u8 = 1 << 7;
/// `REG0B`: put every register back to its power-on value.
const REG_RST: u8 = 1 << 7;
/// `REG08`: the input is good.
const PG_STAT: u8 = 1 << 2;

/// What a read of a register the part does not have returns.
const NO_REGISTER: u8 = 0xff;

/// The register file's size with `reg0c`.
const REGS: usize = 13;

/// The stored registers at power-on. The read-only ones (`08`, `09`, `0B`)
/// keep nothing here.
const POWER_ON: [u8; REGS] = [
    0x17, 0x1a, 0xa2, 0x22, 0x58, 0x9f, 0x66, 0x4c, 0, 0, 0, 0, 0,
];

/// What the board fixes: which part it is and the supply it sees.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Config {
    address: u8,
    /// `PN[3:0]`.
    part_number: u8,
    /// `REG08` as it reads.
    status: u8,
    /// `REG09` as it reads.
    fault: u8,
    vbus_good: bool,
    /// The part has a register `0C`.
    reg0c: bool,
}

impl Config {
    const fn last_register(&self) -> u8 {
        if self.reg0c { REG_EXTRA } else { REG_PART }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// What the host wrote, indexed by register number.
    regs: [u8; REGS],
    ptr: u8,
    /// The next written byte selects the register.
    select: bool,
}

impl State {
    const POWER_ON: State = State {
        regs: POWER_ON,
        ptr: 0,
        select: false,
    };

    fn read(&self, config: &Config) -> u8 {
        match self.ptr {
            REG_STATUS => config.status,
            REG_FAULT => config.fault,
            REG_MASK => {
                self.regs[usize::from(REG_MASK)] | if config.vbus_good { VBUS_GD } else { 0 }
            }
            REG_PART => config.part_number << 3,
            reg if reg <= config.last_register() => self.regs[usize::from(reg)],
            _ => NO_REGISTER,
        }
    }

    fn write(&mut self, config: &Config, v: u8) {
        let reg = self.ptr;
        match reg {
            REG_STATUS | REG_FAULT => {}
            REG_POWER_ON => self.regs[usize::from(reg)] = v & !WD_RST,
            REG_MASK => self.regs[usize::from(reg)] = v & INT_MASKS,
            REG_PART => {
                if v & REG_RST != 0 {
                    self.regs = POWER_ON;
                }
            }
            reg if reg <= config.last_register() => self.regs[usize::from(reg)] = v,
            _ => {}
        }
        self.step();
    }

    fn step(&mut self) {
        // Past the last register there is nothing, all the way to 0xFF, where
        // the eight-bit pointer comes round.
        self.ptr = self.ptr.wrapping_add(1);
    }
}

struct Target {
    config: Config,
    state: Mutex<State>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "ti.bq2560x@{:#x}", self.config.address)
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.config.address) {
            return Ack::Nack;
        }
        self.state.lock().select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut s = self.state.lock();
        if s.select {
            s.select = false;
            s.ptr = byte;
        } else {
            s.write(&self.config, byte);
        }
        Ack::Ack
    }

    fn read(&self) -> u8 {
        self.state.lock().read(&self.config)
    }

    fn read_ack(&self, _ack: Ack) {
        self.state.lock().step();
    }

    fn stop(&self) {
        self.state.lock().select = false;
    }
}

/// The charger.
#[derive(Debug)]
pub struct Bq2560x {
    target: Arc<Target>,
    bus: Option<Arc<I2cBus>>,
}

impl Bq2560x {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed, out-of-range or unknown
    /// property.
    pub fn new(props: &Props) -> Result<Bq2560x> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let part_number = r.or_range("part-number", u64::from(DEFAULT_PART_NUMBER), 0..=0xf)? as u8;
        let vbus_stat = r.or_range("vbus-stat", 0u64, 0..=7)? as u8;
        let chrg_stat = r.or_range("chrg-stat", 0u64, 0..=3)? as u8;
        let power_good = r.or("power-good", false)?;
        let vbus_good = r.or("vbus-good", false)?;
        let fault = r.or_range("fault", 0u64, 0..=0xff)? as u8;
        let reg0c = r.or("reg0c", false)?;
        r.finish()?;
        let bus = buses::attach(props, bus)?;
        Ok(Bq2560x::with_bus(
            Some(bus),
            Config {
                address,
                part_number,
                status: vbus_stat << 5 | chrg_stat << 3 | if power_good { PG_STAT } else { 0 },
                fault,
                vbus_good,
                reg0c,
            },
        ))
    }

    fn with_bus(bus: Option<Arc<I2cBus>>, config: Config) -> Bq2560x {
        Bq2560x {
            target: Arc::new(Target {
                config,
                state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            }),
            bus,
        }
    }

    /// The bus-facing side.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.target) as Arc<dyn I2cSlave>
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a TI BQ2560x I2C battery charger: its register file, with the supply status the board gives it",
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
            summary: "its seven-bit address (default 0x6b, the BQ25601's)",
        },
        PropertySpec {
            name: "part-number",
            kind: ValueKind::Uint,
            required: false,
            summary: "the PN field of register 0x0b, 0-15 (default 2, the BQ25601's)",
        },
        PropertySpec {
            name: "vbus-stat",
            kind: ValueKind::Uint,
            required: false,
            summary: "VBUS_STAT of register 0x08: 0 no input (default), 1 USB host, 3 adapter, 7 OTG",
        },
        PropertySpec {
            name: "chrg-stat",
            kind: ValueKind::Uint,
            required: false,
            summary: "CHRG_STAT of register 0x08: 0 not charging (default), 1 pre-charge, 2 fast charge, 3 done",
        },
        PropertySpec {
            name: "power-good",
            kind: ValueKind::Bool,
            required: false,
            summary: "PG_STAT of register 0x08 (default false)",
        },
        PropertySpec {
            name: "vbus-good",
            kind: ValueKind::Bool,
            required: false,
            summary: "VBUS_GD of register 0x0a: an input is attached (default false)",
        },
        PropertySpec {
            name: "fault",
            kind: ValueKind::Uint,
            required: false,
            summary: "register 0x09, the fault byte, as it reads (default 0: no fault)",
        },
        PropertySpec {
            name: "reg0c",
            kind: ValueKind::Bool,
            required: false,
            summary: "a register 0x0c of plain storage, for a part that has one (default false)",
        },
    ],
    construct: |props| Ok(Box::new(Bq2560x::new(props)?)),
};

impl Device for Bq2560x {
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
        // The charger runs off the battery and the input, not off its host's
        // rail: only a cold start is a power-on for it.
        if kind == ResetKind::Cold {
            *self.target.state.lock() = State::POWER_ON;
        } else {
            self.target.state.lock().select = false;
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.target.state.lock().clone();
        w.write_bytes(&s.regs)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bytes = r.read_bytes()?;
        if bytes.len() != REGS {
            return Err(Error::State(String::from(
                "a BQ2560x snapshot with a different register file",
            )));
        }
        let mut regs = [0u8; REGS];
        regs.copy_from_slice(bytes);
        // What no write can leave behind does not come in by a snapshot.
        regs[usize::from(REG_POWER_ON)] &= !WD_RST;
        regs[usize::from(REG_MASK)] &= INT_MASKS;
        for reg in [REG_STATUS, REG_FAULT, REG_PART] {
            regs[usize::from(reg)] = 0;
        }
        let ptr = r.read_u8()?;
        let select = r.read_bool()?;
        *self.target.state.lock() = State { regs, ptr, select };
        Ok(())
    }
}

impl Instance for Bq2560x {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Bq2560x::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("part-number", ValueKind::Uint).range(0, 0xf))
        .prop(PropSchema::new("vbus-stat", ValueKind::Uint).range(0, 7))
        .prop(PropSchema::new("chrg-stat", ValueKind::Uint).range(0, 3))
        .prop(PropSchema::new("power-good", ValueKind::Bool))
        .prop(PropSchema::new("vbus-good", ValueKind::Bool))
        .prop(PropSchema::new("fault", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("reg0c", ValueKind::Bool))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    const UNPLUGGED: Config = Config {
        address: DEFAULT_ADDRESS,
        part_number: DEFAULT_PART_NUMBER,
        status: 0,
        fault: 0,
        vbus_good: false,
        reg0c: false,
    };

    /// `REG08` with an adapter in, fast charging, power good.
    const ADAPTER_FAST_CHARGE: u8 = 3 << 5 | 2 << 3 | PG_STAT;

    fn charger(config: Config) -> Bq2560x {
        Bq2560x::with_bus(None, config)
    }

    fn write(d: &Bq2560x, bytes: &[u8]) {
        let t = &d.target;
        t.address(Address::Seven(t.config.address), Direction::Write);
        for b in bytes {
            assert_eq!(t.write(*b), Ack::Ack);
        }
        t.stop();
    }

    fn read(d: &Bq2560x, reg: u8, n: usize) -> alloc::vec::Vec<u8> {
        let t = &d.target;
        t.address(Address::Seven(t.config.address), Direction::Write);
        t.write(reg);
        t.address(Address::Seven(t.config.address), Direction::Read);
        let out = (0..n)
            .map(|_| {
                let b = t.read();
                t.read_ack(Ack::Ack);
                b
            })
            .collect();
        t.stop();
        out
    }

    /// Build through the property path, on a bus of its own.
    fn from_props(props: Props) -> Result<Bq2560x> {
        Bq2560x::new(&props.with("bus", "i2c0"))
    }

    #[test]
    fn it_answers_only_at_its_address() {
        let d = charger(UNPLUGGED);
        let t = &d.target;
        assert_eq!(t.address(Address::Seven(0x6b), Direction::Write), Ack::Ack);
        assert_eq!(t.address(Address::Seven(0x6a), Direction::Write), Ack::Nack);
        let moved = charger(Config {
            address: 0x6a,
            ..UNPLUGGED
        });
        assert_eq!(
            moved.target.address(Address::Seven(0x6a), Direction::Read),
            Ack::Ack
        );
    }

    #[test]
    fn it_powers_up_with_the_data_sheets_values() {
        let d = charger(UNPLUGGED);
        assert_eq!(
            read(&d, 0x00, 8),
            [0x17, 0x1a, 0xa2, 0x22, 0x58, 0x9f, 0x66, 0x4c]
        );
    }

    #[test]
    fn unplugged_it_reports_no_input_no_charge_and_no_fault() {
        let d = charger(UNPLUGGED);
        assert_eq!(read(&d, REG_STATUS, 3), [0, 0, 0]);
    }

    #[test]
    fn it_names_its_part_and_the_board_can_name_another() {
        let d = charger(UNPLUGGED);
        assert_eq!((read(&d, REG_PART, 1)[0] >> 3) & 0xf, 2);
        let other = charger(Config {
            part_number: 8,
            ..UNPLUGGED
        });
        assert_eq!(read(&other, REG_PART, 1), [8 << 3]);
    }

    #[test]
    fn a_multi_byte_write_programs_the_registers_in_order() {
        let d = charger(UNPLUGGED);
        write(&d, &[0x02, 0x2a, 0x11, 0x40, 0x80, 0x55, 0x0c]);
        assert_eq!(read(&d, 0x02, 6), [0x2a, 0x11, 0x40, 0x80, 0x55, 0x0c]);
        assert_eq!(read(&d, 0x00, 2), [0x17, 0x1a], "the others kept");
    }

    #[test]
    fn a_read_without_a_register_goes_on_from_the_pointer() {
        let d = charger(UNPLUGGED);
        assert_eq!(read(&d, 0x03, 1), [0x22]);
        let t = &d.target;
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read);
        assert_eq!(t.read(), 0x58, "register 04");
        assert_eq!(t.read(), 0x58, "not moved until the master takes the byte");
        t.stop();
    }

    #[test]
    fn the_status_and_fault_registers_ignore_writes() {
        let d = charger(Config {
            status: ADAPTER_FAST_CHARGE,
            fault: 0x08,
            ..UNPLUGGED
        });
        write(&d, &[REG_STATUS, 0xff, 0xff]);
        assert_eq!(read(&d, REG_STATUS, 2), [ADAPTER_FAST_CHARGE, 0x08]);
        write(&d, &[REG_STATUS, 0x00, 0x00]);
        assert_eq!(read(&d, REG_STATUS, 2), [ADAPTER_FAST_CHARGE, 0x08]);
    }

    #[test]
    fn the_supply_properties_land_in_their_fields() {
        let d = from_props(
            Props::new()
                .with("vbus-stat", 3u64)
                .with("chrg-stat", 2u64)
                .with("power-good", true)
                .with("vbus-good", true)
                .with("fault", 0x80u64),
        )
        .unwrap();
        assert_eq!(
            read(&d, REG_STATUS, 3),
            [3 << 5 | 2 << 3 | 1 << 2, 0x80, 0x80]
        );
    }

    #[test]
    fn the_watchdog_kick_reads_back_as_zero() {
        let d = charger(UNPLUGGED);
        write(&d, &[REG_POWER_ON, 0x1a | WD_RST | 0x20]);
        assert_eq!(read(&d, REG_POWER_ON, 1), [0x3a]);
    }

    #[test]
    fn only_the_interrupt_masks_of_register_0a_are_writable() {
        let d = charger(Config {
            vbus_good: true,
            ..UNPLUGGED
        });
        write(&d, &[REG_MASK, 0x7f]);
        assert_eq!(read(&d, REG_MASK, 1), [VBUS_GD | INT_MASKS]);
        write(&d, &[REG_MASK, 0x00]);
        assert_eq!(read(&d, REG_MASK, 1), [VBUS_GD], "the status bit stays");
    }

    #[test]
    fn reg_rst_brings_back_the_power_on_values_and_reads_zero() {
        let d = charger(Config {
            reg0c: true,
            ..UNPLUGGED
        });
        write(&d, &[0x02, 0x2a]);
        write(&d, &[REG_MASK, 0x03]);
        write(&d, &[REG_EXTRA, 0x99]);
        write(&d, &[REG_PART, 0x40]);
        assert_eq!(read(&d, 0x02, 1), [0x2a], "without the bit: nothing");
        write(&d, &[REG_PART, REG_RST | 0x40]);
        assert_eq!(read(&d, 0x02, 1), [0xa2]);
        assert_eq!(read(&d, REG_MASK, 3), [0x00, 2 << 3, 0x00]);
    }

    #[test]
    fn past_the_last_register_reads_are_ff_and_writes_are_dropped() {
        let d = charger(UNPLUGGED);
        write(&d, &[REG_EXTRA, 0x5a, 0x5a]);
        assert_eq!(read(&d, REG_PART, 3), [2 << 3, 0xff, 0xff]);
        write(&d, &[0xff, 0x01, 0x33]);
        assert_eq!(
            read(&d, 0xff, 2),
            [0xff, 0x33],
            "the pointer comes round to 00"
        );
    }

    #[test]
    fn reg0c_adds_one_register_of_storage() {
        let d = charger(Config {
            reg0c: true,
            ..UNPLUGGED
        });
        assert_eq!(read(&d, REG_EXTRA, 2), [0x00, 0xff]);
        write(&d, &[REG_EXTRA, 0x5a, 0x77]);
        assert_eq!(read(&d, REG_EXTRA, 2), [0x5a, 0xff]);
    }

    #[test]
    fn only_a_cold_reset_is_a_power_on() {
        let d = charger(UNPLUGGED);
        write(&d, &[0x04, 0x60]);
        d.target
            .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
        d.reset(ResetKind::Warm);
        assert!(!d.target.state.lock().select, "the transfer is over");
        assert_eq!(read(&d, 0x04, 1), [0x60], "the charger kept its supply");
        d.reset(ResetKind::Cold);
        assert_eq!(read(&d, 0x04, 1), [0x58]);
    }

    #[test]
    fn bad_properties_are_refused() {
        assert!(Bq2560x::new(&Props::new()).is_err(), "no bus");
        for (name, value) in [
            ("address", 0x80u64),
            ("part-number", 16),
            ("vbus-stat", 8),
            ("chrg-stat", 4),
            ("fault", 0x100),
        ] {
            assert!(
                from_props(Props::new().with(name, value)).is_err(),
                "{name}"
            );
        }
        assert!(from_props(Props::new().with("battery", 50u64)).is_err());
        assert!(from_props(Props::new()).is_ok());
    }

    #[test]
    fn a_snapshot_round_trips() {
        let config = Config {
            reg0c: true,
            ..UNPLUGGED
        };
        let d = charger(config);
        write(&d, &[0x00, 0x3f, 0x3a, 0x91]);
        write(&d, &[REG_MASK, 0x02]);
        write(&d, &[REG_EXTRA, 0x42]);
        // Mid-transfer: addressed for a write, the register not yet named.
        d.target
            .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
        let save = |d: &Bq2560x| {
            let mut shape = MachineShape::new();
            shape.add_device("charger", CLASS.name).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut chunk = wr.chunk("charger", CLASS.name, CLASS.version).unwrap();
                d.save(&mut chunk).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let bytes = save(&d);
        let back = charger(config);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("charger", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.target.state.lock().clone();
        assert_eq!(restored, *d.target.state.lock());
        assert!(restored.select);
        assert_eq!(save(&back), bytes);
    }
}
