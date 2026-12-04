//! An STMicroelectronics STC3115 battery gas gauge on I²C: the chip a
//! battery-powered board asks for its cell's voltage, temperature and state
//! of charge.
//!
//! The model is the chip watching **a battery whose state the machine
//! description gives**. There is no cell model behind it: no discharge, no
//! coulomb counting, no open-circuit-voltage estimation. The battery is four
//! properties, and each conversion puts them in the measurement registers.
//!
//! # Registers
//!
//! Seven-bit address `0x70` (data sheet §7.1, Table 9). A write's first byte
//! sets the register pointer; every byte after it, read or written, moves the
//! pointer on (§7.1, Figures 15 and 16). The pointer is six bits and wraps
//! from `0x3F` to `0x00`. The data sheet's register address is a full byte
//! (Table 10) and it does not say what follows `0x3F`. The wrap is this
//! model's choice. Sixteen-bit registers are little-endian: low byte first
//! (§7.2.2). Register names, addresses and scales are the data sheet's
//! (Table 12).
//!
//! | Reg | Name | Here |
//! | --- | --- | --- |
//! | `00` | `REG_MODE` | `GG_RUN` (bit 4, Table 13) starts and stops the conversions; the other bits are storage |
//! | `01` | `REG_CTRL` | comes up with `PORDET` (bit 4, Table 14) set; writing `PORDET` as 1 is a soft reset; `BATFAIL` (bit 3) never sets; the other bits are storage |
//! | `02`–`03` | `REG_SOC` | the battery's state of charge, 1/512 % a step (Table 12, §7.2.2) |
//! | `04`–`05` | `REG_COUNTER` | the conversions since `GG_RUN` was set, 500 ms a step (Table 12, §6.1.4) |
//! | `06`–`07` | `REG_CURRENT` | the `current` property as given: 5.88 µV a step across the sense resistor (Table 12, §6.1.4) |
//! | `08`–`09` | `REG_VOLTAGE` | the battery's voltage, 2.20 mV a step (§6.1.2, §7.2.2), twelve bits |
//! | `0A` | `REG_TEMPERATURE` | the battery's temperature, 1 °C a step, two's complement (§6.1.3, §7.2.2) |
//! | `0D`–`0E` | `REG_OCV` | the battery's voltage again, 0.55 mV a step (Table 12), fourteen bits |
//! | `0F`–`10` | `REG_CC_CNF` | storage; powers up as 395 (Table 12, §6.2.1) |
//! | `11`–`12` | `REG_VM_CNF` | storage; powers up as 321 (Table 12, §6.2.2) |
//! | `13` | `REG_ALARM_SOC` | storage; powers up as `0x02`, 1 % (Table 12, §6.3) |
//! | `14` | `REG_ALARM_VOLTAGE` | storage; powers up as `0xAA`, 3.00 V (Table 12, §6.3) |
//! | `15` | `REG_CURRENT_THRES` | storage; powers up as `0x0A` (Table 12) |
//! | `16` | `REG_RELAX_COUNT` | storage; powers up as `0x78` (Table 12) |
//! | `17` | `REG_RELAX_MAX` | storage; powers up as `0x78` (Table 12) |
//! | `18` | `REG_ID` | `0x14`, read-only (Table 12) |
//! | `20`–`2F` | RAM | sixteen bytes a driver keeps its own state in: storage (Table 12) |
//! | `30`–`3F` | OCV table | the battery's curve, written by a driver: storage, 0.55 mV a step (Table 12, §6.2.2) |
//! | others | | storage |
//!
//! The twelve- and fourteen-bit widths are not stated in the data sheet. Its
//! voltage input range of 0 to 4.5 V (§6.1.2, Table 4) needs 2046 steps of
//! 2.20 mV and 8182 of 0.55 mV, which fit in them.
//!
//! # Conversions
//!
//! While `GG_RUN` is set the chip converts once every 500 ms: `REG_COUNTER`
//! goes up by one and the measurement registers are written again from the
//! battery. Setting `GG_RUN` clears the counter and leaves the first results
//! in the registers at once, so a driver that reads straight after starting
//! the gauge finds a voltage. With `GG_RUN` clear nothing moves.
//!
//! The device's clock is taken as the part's 32 768 Hz internal time base
//! (Table 4, `FOSC`), so a conversion is 16 384 ticks; give the object a
//! 32 768 Hz oscillator. 500 ms is the current conversion time and the
//! `REG_COUNTER` step (§6.1.4, Table 4 `ADC_time`, Table 12).
//!
//! On the part `REG_SOC` is the chip's own estimate, which a driver seeds by
//! writing `REG_SOC` or `REG_OCV` at start-up. Here it is the battery's,
//! whatever is written: a written value reads back until the next conversion
//! replaces it. The same holds for every measurement register.
//!
//! # Reset
//!
//! A soft reset (`PORDET` written as 1, Table 14) puts every register back to
//! its power-on value, the RAM and the OCV table included, and stops the
//! gauge. Afterwards `PORDET` reads 1, as Table 14 says ("assert the
//! soft-reset and set the POR detection bit"). The chip is on the battery, and
//! its `RSTIO` pin senses the system's reset rather than resetting the chip
//! (Table 1, §6.5). So a machine's warm reset leaves it as it is; only a cold
//! start powers it up again. The data sheet gives the RAM's power-on
//! contents as random (Table 12); here it comes up as zeros, so runs stay
//! deterministic.
//!
//! # The battery
//!
//! | Property | Default | |
//! | --- | --- | --- |
//! | `voltage` | 3950 | millivolts, 0–9000 |
//! | `charge` | 75 | percent, 0–100 |
//! | `temperature` | 25 | degrees Celsius, −128–127 |
//! | `current` | 0 | the sixteen-bit `REG_CURRENT` value, signed, as the register holds it |
//!
//! The defaults are a cell three-quarters full, at rest, at room temperature:
//! a choice, not anything the part specifies. The property ranges are wider
//! than the part measures. It converts 0 to 4.5 V (§6.1.2, Table 4) and
//! −40 to +125 °C (§6.1.3), and its current input is ±40 mV across the sense
//! resistor (Table 4, `Vin_gg`). `current` is the raw register value because
//! its scale in amperes depends on the board's sense resistor (§6.1.4).
//!
//! # Known differences from the data sheet
//!
//! The behaviour below is confirmed against the part, so it stays as it is.
//! Each item records where the data sheet reads differently.
//!
//! - **`REG_MODE` at power-on.** Table 13 gives `VMODE` (bit 0) = 1 and
//!   `ALM_ENA` (bit 3) = 1, so the register should read `0x09`. Here it reads
//!   `0x00`.
//! - **`REG_CTRL` at power-on.** Table 14 has `IO0DATA` (bit 0) reading the
//!   `ALM` pin, which is released at power-on (§6.3) and pulled high on a
//!   board. Here it reads `0x10`, with only `PORDET` set.
//! - **`GG_RST`** (`REG_CTRL` bit 1). Table 14 makes it write-only and
//!   self-clearing, and writing 1 resets the conversion counter. Here it is
//!   stored and reads back as written.
//! - **`BATFAIL`, `ALM_SOC`, `ALM_VOLT`** (`REG_CTRL` bits 3, 5, 6). Table 14
//!   says writing 0 clears them and writing 1 is ignored (stated for
//!   `BATFAIL`; the alarm bits are "cleared by writing 0"). Here they are
//!   stored as written. `GG_VM` (bit 2) is read-only in Table 14 and is
//!   stored here too.
//! - **The other `REG_MODE` bits.** Table 13 makes `CLR_VM_ADJ` and
//!   `CLR_CC_ADJ` (bits 1, 2) clear their adjustment registers and clear
//!   themselves while `GG_RUN` is set. `FORCE_CC` and `FORCE_VM` (bits 5, 6)
//!   set `REG_RELAX_COUNT` to 0 or to `REG_RELAX_MAX` and clear themselves.
//!   Here all four are storage.
//! - **Conversion period.** §6.1.1–§6.1.4 give 500 ms current conversions
//!   in mixed mode only (`VMODE` = 0, Table 8). They give a voltage
//!   conversion every 4 s and a temperature conversion every 16 s in both
//!   modes, and say `REG_CURRENT` is updated once per 4 s cycle. Here every
//!   measurement register is refreshed, and `REG_COUNTER` counted, every
//!   500 ms whatever `VMODE` holds. The data sheet does not say whether the
//!   counter moves in voltage mode, where no current conversions are made.
//! - **Starting the gauge.** Here setting `GG_RUN` clears `REG_COUNTER` and
//!   leaves results at once. The data sheet says standby freezes the
//!   counter (Table 13) and `GG_RST` resets it (Table 14). It does not say
//!   that `GG_RUN` clears it, or when the first conversion follows.
//! - **Power-up measurement.** §6.4 and Figure 10 describe an automatic
//!   voltage measurement and SOC estimate straight after power-up, before
//!   any `GG_RUN`. Here the measurement registers stay 0 until the gauge is
//!   started.
//! - **Soft reset and the RAM.** Table 12's soft-POR column leaves the
//!   sixteen RAM bytes unchanged. Here a soft reset clears them.
//! - **Read-only registers.** Table 12 types `REG_COUNTER`, `REG_CURRENT`,
//!   `REG_VOLTAGE`, `REG_TEMPERATURE`, the four adjustment registers,
//!   `ACC_CC_ADJ`, `ACC_VM_ADJ` and `REG_RELAX_COUNT` as read-only. Here
//!   only `REG_ID` ignores writes, and a written value reads back.
//! - **The alarm.** §6.3 has the chip set `ALM_SOC` or `ALM_VOLT` and pull
//!   `ALM` low when the SOC or the voltage falls below `REG_ALARM_SOC` or
//!   `REG_ALARM_VOLTAGE`. Nothing raises an alarm here.
//!
//! # Sources
//!
//! STMicroelectronics, *STC3115: Gas gauge IC with alarm output for handheld
//! applications*, data sheet DocID023755 Rev 9 (January 2018). It is cited
//! above by section, table and figure.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, Reader, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.stc3115";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The time base: device-clock ticks in one second.
pub const TICKS_PER_SECOND: u64 = 32_768;

/// Device-clock ticks in one conversion: 500 ms.
pub const TICKS_PER_CONVERSION: u64 = TICKS_PER_SECOND / 2;

/// The chip's seven-bit address unless a property says otherwise.
pub const DEFAULT_ADDRESS: u8 = 0x70;

/// The register file: a six-bit pointer.
const REGISTERS: usize = 64;

const REG_MODE: usize = 0x00;
const REG_CTRL: usize = 0x01;
const REG_SOC: usize = 0x02;
const REG_COUNTER: usize = 0x04;
const REG_CURRENT: usize = 0x06;
const REG_VOLTAGE: usize = 0x08;
const REG_TEMPERATURE: usize = 0x0a;
const REG_OCV: usize = 0x0d;
const REG_CC_CNF: usize = 0x0f;
const REG_VM_CNF: usize = 0x11;
const REG_ALARM_SOC: usize = 0x13;
const REG_ALARM_VOLTAGE: usize = 0x14;
const REG_CURRENT_THRES: usize = 0x15;
const REG_RELAX_COUNT: usize = 0x16;
const REG_RELAX_MAX: usize = 0x17;
const REG_ID: usize = 0x18;

/// The configuration registers' power-on and soft-POR values: data sheet
/// DocID023755 Rev 9, Table 12 (and §6.2.1, §6.2.2, §6.3 for the first four).
const CC_CNF_POR: u16 = 395;
const VM_CNF_POR: u16 = 321;
const ALARM_SOC_POR: u8 = 0x02;
const ALARM_VOLTAGE_POR: u8 = 0xaa;
const CURRENT_THRES_POR: u8 = 0x0a;
const RELAX_POR: u8 = 0x78;

/// `REG_MODE`: the gauge runs.
const GG_RUN: u8 = 1 << 4;
/// `REG_CTRL`: a power-on reset was detected; written as 1, a soft reset.
const PORDET: u8 = 1 << 4;
/// What `REG_ID` reads on an STC3115.
const ID: u8 = 0x14;

/// The battery the gauge watches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Battery {
    millivolts: u16,
    percent: u8,
    celsius: i8,
    /// `REG_CURRENT`, as the register holds it.
    current: i16,
}

impl Battery {
    /// Three-quarters full, at rest, at room temperature.
    const DEFAULT: Battery = Battery {
        millivolts: 3950,
        percent: 75,
        celsius: 25,
        current: 0,
    };

    fn from_props(r: &mut Reader<'_>) -> Result<Battery> {
        let d = Battery::DEFAULT;
        Ok(Battery {
            millivolts: r.or_range("voltage", u64::from(d.millivolts), 0..=9000)? as u16,
            percent: r.or_range("charge", u64::from(d.percent), 0..=100)? as u8,
            celsius: r.or_range("temperature", i64::from(d.celsius), -128..=127)? as i8,
            current: r.or_range("current", i64::from(d.current), -32_768..=32_767)? as i16,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: [u8; REGISTERS],
    ptr: u8,
    /// The next written byte selects the register.
    select: bool,
    /// Ticks since the last conversion.
    since: u64,
}

impl State {
    fn new() -> State {
        let mut s = State {
            regs: [0; REGISTERS],
            ptr: 0,
            select: false,
            since: 0,
        };
        s.power_on();
        s
    }

    /// The registers as a power-on or a soft reset leaves them. The pointer
    /// and the transfer in progress belong to the bus and are not touched.
    fn power_on(&mut self) {
        self.regs = [0; REGISTERS];
        self.regs[REG_CTRL] = PORDET;
        self.regs[REG_ID] = ID;
        self.put16(REG_CC_CNF, CC_CNF_POR);
        self.put16(REG_VM_CNF, VM_CNF_POR);
        self.regs[REG_ALARM_SOC] = ALARM_SOC_POR;
        self.regs[REG_ALARM_VOLTAGE] = ALARM_VOLTAGE_POR;
        self.regs[REG_CURRENT_THRES] = CURRENT_THRES_POR;
        self.regs[REG_RELAX_COUNT] = RELAX_POR;
        self.regs[REG_RELAX_MAX] = RELAX_POR;
        self.since = 0;
    }

    fn put16(&mut self, reg: usize, v: u16) {
        self.regs[reg..reg + 2].copy_from_slice(&v.to_le_bytes());
    }

    /// The measurement registers, as a conversion leaves them.
    fn measure(&mut self, b: Battery) {
        let mv = u32::from(b.millivolts);
        self.put16(REG_SOC, u16::from(b.percent) * 512);
        self.put16(REG_CURRENT, b.current as u16);
        // 2.20 mV a step, twelve bits.
        self.put16(REG_VOLTAGE, ((mv * 10 / 22) & 0xfff) as u16);
        self.regs[REG_TEMPERATURE] = b.celsius as u8;
        // 0.55 mV a step, fourteen bits.
        self.put16(REG_OCV, ((mv * 100 / 55) & 0x3fff) as u16);
    }

    fn read(&self) -> u8 {
        self.regs[usize::from(self.ptr)]
    }

    fn write(&mut self, v: u8, battery: Battery) {
        let reg = usize::from(self.ptr);
        match reg {
            REG_ID => {}
            REG_CTRL if v & PORDET != 0 => self.power_on(),
            REG_MODE => {
                let was = self.regs[reg];
                self.regs[reg] = v;
                if v & GG_RUN != 0 && was & GG_RUN == 0 {
                    // The first results are there at once.
                    self.put16(REG_COUNTER, 0);
                    self.since = 0;
                    self.measure(battery);
                }
            }
            _ => self.regs[reg] = v,
        }
        self.step();
    }

    fn step(&mut self) {
        self.ptr = (self.ptr + 1) & 0x3f;
    }

    fn advance(&mut self, ticks: u64, battery: Battery) {
        if self.regs[REG_MODE] & GG_RUN == 0 {
            self.since = 0;
            return;
        }
        self.since += ticks;
        let conversions = self.since / TICKS_PER_CONVERSION;
        if conversions == 0 {
            return;
        }
        self.since %= TICKS_PER_CONVERSION;
        let count = u16::from_le_bytes([self.regs[REG_COUNTER], self.regs[REG_COUNTER + 1]]);
        // The counter is sixteen bits and wraps.
        self.put16(REG_COUNTER, count.wrapping_add(conversions as u16));
        self.measure(battery);
    }
}

struct Target {
    address: u8,
    battery: Battery,
    state: Mutex<State>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "st.stc3115@{:#x}", self.address)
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
        let mut s = self.state.lock();
        if s.select {
            s.select = false;
            s.ptr = byte & 0x3f;
        } else {
            s.write(byte, self.battery);
        }
        Ack::Ack
    }

    fn read(&self) -> u8 {
        self.state.lock().read()
    }

    fn read_ack(&self, _ack: Ack) {
        self.state.lock().step();
    }

    fn stop(&self) {
        self.state.lock().select = false;
    }
}

/// The gas gauge.
#[derive(Debug)]
pub struct Stc3115 {
    target: Arc<Target>,
    bus: Option<Arc<I2cBus>>,
}

impl Stc3115 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed, out-of-range or unknown
    /// property.
    pub fn new(props: &Props) -> Result<Stc3115> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let battery = Battery::from_props(&mut r)?;
        r.finish()?;
        let bus = buses::attach(props, bus)?;
        Ok(Stc3115::with_bus(Some(bus), address, battery))
    }

    fn with_bus(bus: Option<Arc<I2cBus>>, address: u8, battery: Battery) -> Stc3115 {
        Stc3115 {
            target: Arc::new(Target {
                address,
                battery,
                state: Mutex::with_rank(LockRank::DEVICE, State::new()),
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
    summary: "an ST STC3115 I2C battery gas gauge reporting a battery given by properties",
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
            summary: "its seven-bit address (default 0x70)",
        },
        PropertySpec {
            name: "voltage",
            kind: ValueKind::Uint,
            required: false,
            summary: "the battery's voltage in millivolts, 0-9000 (default 3950)",
        },
        PropertySpec {
            name: "charge",
            kind: ValueKind::Uint,
            required: false,
            summary: "the battery's state of charge in percent, 0-100 (default 75)",
        },
        PropertySpec {
            name: "temperature",
            kind: ValueKind::Int,
            required: false,
            summary: "the battery's temperature in degrees Celsius, -128-127 (default 25)",
        },
        PropertySpec {
            name: "current",
            kind: ValueKind::Int,
            required: false,
            summary: "the signed 16-bit value REG_CURRENT reads, unscaled (default 0)",
        },
    ],
    construct: |props| Ok(Box::new(Stc3115::new(props)?)),
};

impl Device for Stc3115 {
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
        // The chip is on the battery and has no reset pin: only a cold start
        // (the first power-up) puts the registers back.
        if kind == ResetKind::Cold {
            *self.target.state.lock() = State::new();
        } else {
            self.target.state.lock().select = false;
        }
    }

    fn is_runnable(&self) -> bool {
        // To count conversions on its time base.
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.target
            .state
            .lock()
            .advance(budget.ticks, self.target.battery);
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // The battery is configuration and is not saved.
        let s = self.target.state.lock().clone();
        w.write_bytes(&s.regs)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        w.write_u64(s.since)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bytes = r.read_bytes()?;
        if bytes.len() != REGISTERS {
            return Err(Error::State(String::from(
                "an STC3115 snapshot with a different register file",
            )));
        }
        let mut regs = [0u8; REGISTERS];
        regs.copy_from_slice(bytes);
        let ptr = r.read_u8()? & 0x3f;
        let select = r.read_bool()?;
        let since = r.read_u64()? % TICKS_PER_CONVERSION;
        *self.target.state.lock() = State {
            regs,
            ptr,
            select,
            since,
        };
        Ok(())
    }
}

impl Instance for Stc3115 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Stc3115::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("voltage", ValueKind::Uint).range(0, 9000))
        .prop(PropSchema::new("charge", ValueKind::Uint).range(0, 100))
        .prop(PropSchema::new("temperature", ValueKind::Int))
        .prop(PropSchema::new("current", ValueKind::Int))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::props::Value;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    const ADDR: Address = Address::Seven(DEFAULT_ADDRESS);

    fn gauge_on(battery: Battery) -> Stc3115 {
        Stc3115::with_bus(None, DEFAULT_ADDRESS, battery)
    }

    fn gauge() -> Stc3115 {
        gauge_on(Battery::DEFAULT)
    }

    fn write(d: &Stc3115, reg: u8, data: &[u8]) {
        let t = &d.target;
        t.address(ADDR, Direction::Write);
        t.write(reg);
        for b in data {
            t.write(*b);
        }
        t.stop();
    }

    fn read(d: &Stc3115, reg: u8, n: usize) -> alloc::vec::Vec<u8> {
        let t = &d.target;
        t.address(ADDR, Direction::Write);
        t.write(reg);
        t.address(ADDR, Direction::Read);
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

    fn run(d: &Stc3115, ticks: u64) {
        d.target.state.lock().advance(ticks, d.target.battery);
    }

    fn word(bytes: &[u8], reg: usize) -> u16 {
        u16::from_le_bytes([bytes[reg], bytes[reg + 1]])
    }

    #[test]
    fn it_answers_only_its_own_address() {
        let d = gauge();
        let t = &d.target;
        assert_eq!(t.address(ADDR, Direction::Write), Ack::Ack);
        assert_eq!(t.address(Address::Seven(0x71), Direction::Write), Ack::Nack);
        let d = Stc3115::with_bus(None, 0x33, Battery::DEFAULT);
        assert_eq!(d.target.address(ADDR, Direction::Read), Ack::Nack);
        assert_eq!(
            d.target.address(Address::Seven(0x33), Direction::Read),
            Ack::Ack
        );
    }

    #[test]
    fn it_powers_up_with_its_identity_and_pordet_set() {
        let d = gauge();
        assert_eq!(read(&d, 0x18, 1), [0x14]);
        assert_eq!(read(&d, 0x01, 1)[0] & 0x18, 0x10, "PORDET, not BATFAIL");
        assert_eq!(read(&d, 0x00, 1), [0], "the gauge is stopped");
    }

    #[test]
    fn the_configuration_registers_power_up_with_the_data_sheet_defaults() {
        // DocID023755 Rev 9, Table 12: REG_CC_CNF 395, REG_VM_CNF 321,
        // REG_ALARM_SOC 0x02, REG_ALARM_VOLTAGE 0xAA, REG_CURRENT_THRES 0x0A,
        // REG_RELAX_COUNT and REG_RELAX_MAX 0x78.
        let d = gauge();
        let r = read(&d, 0x0f, 9);
        assert_eq!(word(&r, 0), 395);
        assert_eq!(word(&r, 2), 321);
        assert_eq!(r[4..], [0x02, 0xaa, 0x0a, 0x78, 0x78]);
        // A driver's configuration replaces them; a cold start brings them back.
        write(&d, 0x0f, &[0x4d, 0x01, 0x41, 0x01, 0x04]);
        assert_eq!(read(&d, 0x0f, 5), [0x4d, 0x01, 0x41, 0x01, 0x04]);
        d.reset(ResetKind::Cold);
        assert_eq!(read(&d, 0x0f, 9), r);
    }

    #[test]
    fn the_identity_cannot_be_written() {
        let d = gauge();
        write(&d, 0x18, &[0xff, 0x5a]);
        assert_eq!(read(&d, 0x18, 2), [0x14, 0x5a], "0x19 is storage");
    }

    #[test]
    fn a_driver_clears_pordet_and_its_ram_and_ocv_table_read_back() {
        let d = gauge();
        write(&d, 0x01, &[0x03]);
        assert_eq!(read(&d, 0x01, 1), [0x03]);
        write(&d, 0x20, &[0xa9, 0x53, 0x01, 0x02]);
        assert_eq!(read(&d, 0x20, 4), [0xa9, 0x53, 0x01, 0x02]);
        let curve: alloc::vec::Vec<u8> = (0x80..0x90).collect();
        write(&d, 0x30, &curve);
        assert_eq!(read(&d, 0x30, 16), curve);
    }

    #[test]
    fn the_pointer_wraps_from_the_last_register_to_the_first() {
        let d = gauge();
        write(&d, 0x3f, &[0x77, 0x08]);
        assert_eq!(read(&d, 0x3f, 2), [0x77, 0x08], "0x3f, then REG_MODE");
        assert_eq!(read(&d, 0x00, 1), [0x08]);
    }

    #[test]
    fn stopped_it_converts_nothing() {
        let d = gauge();
        run(&d, 4 * TICKS_PER_CONVERSION);
        assert_eq!(
            read(&d, 0x00, 15),
            [0, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn starting_the_gauge_leaves_the_first_results_at_once() {
        let d = gauge();
        write(&d, 0x00, &[0x19]);
        let r = read(&d, 0x00, 15);
        assert_eq!(r[0], 0x19);
        assert_eq!(word(&r, REG_COUNTER), 0);
        assert_eq!(word(&r, REG_SOC), 75 * 512);
        assert_ne!(word(&r, REG_VOLTAGE), 0);
    }

    #[test]
    fn running_it_converts_every_half_second_and_reports_the_battery() {
        let d = gauge();
        write(&d, 0x00, &[0x19]);
        run(&d, TICKS_PER_CONVERSION - 1);
        assert_eq!(read(&d, 0x04, 2), [0, 0], "not yet");
        run(&d, 1);
        assert_eq!(read(&d, 0x04, 2), [1, 0]);
        run(&d, 2 * TICKS_PER_CONVERSION + 1);
        // The one-go read a driver does: registers 0 to 14.
        let r = read(&d, 0x00, 15);
        assert_eq!(word(&r, REG_COUNTER), 3);
        assert_eq!(word(&r, REG_SOC), 75 * 512);
        assert_eq!(word(&r, REG_CURRENT), 0);
        // Back to millivolts at the data sheet's LSBs (DocID023755 Rev 9,
        // §7.2.2 and Table 12): 2.20 mV for REG_VOLTAGE, here as the
        // fixed-point 9011 / 4096 = 2.19995, and 0.55 mV for REG_OCV.
        let mv = u32::from(word(&r, REG_VOLTAGE)) * 9011 / 4096;
        assert!((3945..=3950).contains(&mv), "{mv}");
        let ocv = u32::from(word(&r, REG_OCV)) * 55 / 100;
        assert!((3945..=3950).contains(&ocv), "{ocv}");
        assert_eq!(r[REG_TEMPERATURE], 25);
    }

    #[test]
    fn the_battery_properties_reach_the_registers() {
        let d = gauge_on(Battery {
            millivolts: 4200,
            percent: 100,
            celsius: -10,
            current: -300,
        });
        write(&d, 0x00, &[0x10]);
        let r = read(&d, 0x00, 15);
        assert_eq!(word(&r, REG_SOC), 100 * 512);
        assert_eq!(word(&r, REG_CURRENT) as i16, -300);
        assert_eq!(word(&r, REG_VOLTAGE), 1909, "4200 mV / 2.2 mV");
        assert_eq!(r[REG_TEMPERATURE] as i8, -10);
        assert_eq!(word(&r, REG_OCV), 7636, "4200 mV / 0.55 mV");
    }

    #[test]
    fn a_written_state_of_charge_lasts_until_the_next_conversion() {
        let d = gauge();
        write(&d, 0x00, &[0x10]);
        write(&d, 0x02, &[0x00, 0x20]);
        assert_eq!(read(&d, 0x02, 2), [0x00, 0x20]);
        run(&d, TICKS_PER_CONVERSION);
        assert_eq!(word(&read(&d, 0x02, 2), 0), 75 * 512);
    }

    #[test]
    fn stopping_the_gauge_holds_the_counter_and_restarting_clears_it() {
        let d = gauge();
        write(&d, 0x00, &[0x10]);
        run(&d, 2 * TICKS_PER_CONVERSION + 100);
        write(&d, 0x00, &[0x00]);
        run(&d, 5 * TICKS_PER_CONVERSION);
        assert_eq!(read(&d, 0x04, 2), [2, 0], "held");
        write(&d, 0x00, &[0x10]);
        assert_eq!(read(&d, 0x04, 2), [0, 0], "cleared");
        run(&d, TICKS_PER_CONVERSION - 100);
        assert_eq!(read(&d, 0x04, 2), [0, 0], "the part of a period is gone");
    }

    #[test]
    fn the_conversion_counter_wraps_at_sixteen_bits() {
        let d = gauge();
        write(&d, 0x00, &[0x10]);
        run(&d, 0x1_0002 * TICKS_PER_CONVERSION);
        assert_eq!(read(&d, 0x04, 2), [2, 0]);
    }

    #[test]
    fn writing_pordet_is_a_soft_reset() {
        let d = gauge();
        write(&d, 0x01, &[0x03]);
        write(&d, 0x20, &[0xa9, 0x53]);
        write(&d, 0x00, &[0x10]);
        run(&d, 3 * TICKS_PER_CONVERSION);
        write(&d, 0x01, &[0x10]);
        let r = read(&d, 0x00, 0x30);
        let mut fresh = [0u8; 0x30];
        fresh[REG_CTRL] = 0x10;
        fresh[0x0f..0x19]
            .copy_from_slice(&[0x8b, 0x01, 0x41, 0x01, 0x02, 0xaa, 0x0a, 0x78, 0x78, 0x14]);
        assert_eq!(r, fresh);
        run(&d, 3 * TICKS_PER_CONVERSION);
        assert_eq!(read(&d, 0x04, 2), [0, 0], "and the gauge is stopped");
    }

    #[test]
    fn only_a_cold_reset_powers_it_up_again() {
        let d = gauge();
        write(&d, 0x01, &[0x03]);
        write(&d, 0x00, &[0x10]);
        run(&d, TICKS_PER_CONVERSION);
        d.reset(ResetKind::Warm);
        assert_eq!(read(&d, 0x00, 2), [0x10, 0x03]);
        assert_eq!(read(&d, 0x04, 2), [1, 0]);
        d.reset(ResetKind::Cold);
        assert_eq!(read(&d, 0x00, 2), [0x00, 0x10]);
        assert_eq!(read(&d, 0x04, 2), [0, 0]);
    }

    #[test]
    fn the_battery_defaults_and_its_ranges_come_from_the_properties() {
        let parse = |p: Props| {
            let mut r = p.reader();
            let b = Battery::from_props(&mut r)?;
            r.finish()?;
            Ok::<_, Error>(b)
        };
        assert_eq!(parse(Props::new()).unwrap(), Battery::DEFAULT);
        let b = parse(
            Props::new()
                .with("voltage", Value::Uint(3300))
                .with("charge", Value::Uint(5))
                .with("temperature", Value::Int(-20))
                .with("current", Value::Int(-1234)),
        )
        .unwrap();
        assert_eq!(
            b,
            Battery {
                millivolts: 3300,
                percent: 5,
                celsius: -20,
                current: -1234
            }
        );
        assert!(parse(Props::new().with("voltage", Value::Uint(9001))).is_err());
        assert!(parse(Props::new().with("charge", Value::Uint(101))).is_err());
        assert!(parse(Props::new().with("temperature", Value::Int(128))).is_err());
        assert!(parse(Props::new().with("current", Value::Int(40_000))).is_err());
        assert!(Stc3115::new(&Props::new()).is_err(), "no bus");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let d = gauge();
        write(&d, 0x01, &[0x03]);
        write(&d, 0x20, &[0xa9, 0x53, 0x42]);
        write(&d, 0x00, &[0x19]);
        run(&d, 2 * TICKS_PER_CONVERSION + 1234);
        // Mid-transfer: the pointer set, the data still to come.
        d.target.address(ADDR, Direction::Write);
        let save = |d: &Stc3115| {
            let mut shape = MachineShape::new();
            shape.add_device("gauge", CLASS.name).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut chunk = wr.chunk("gauge", CLASS.name, CLASS.version).unwrap();
                d.save(&mut chunk).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let bytes = save(&d);
        let back = gauge();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("gauge", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.target.state.lock().clone();
        assert_eq!(restored, *d.target.state.lock());
        assert_eq!(restored.since, 1234);
        assert_eq!(save(&back), bytes);
    }
}
