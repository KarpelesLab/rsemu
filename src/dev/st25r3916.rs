//! An STMicroelectronics ST25R3916 NFC reader in its I²C mode, as its host
//! sees it with no tag in the field: two register spaces, direct commands,
//! an empty FIFO, the IC identity, and four clear-on-read interrupt registers
//! behind one `irq` pin.
//!
//! The reader is the analogue front end and framing engine of an NFC
//! initiator. Nothing of the 13.56 MHz side is modelled: the field is never
//! on, nothing is transmitted and nothing is received. What is here is what a
//! driver's bring-up needs to conclude that the part is present, that its
//! oscillator runs and that its supply is in range, and then to idle waiting
//! for an interrupt that never comes.
//!
//! # The I²C modes
//!
//! Seven-bit address `0x50`. The first byte of a write transfer is the mode;
//! a read is a write of the mode byte, a repeated start, then the data.
//!
//! | First byte | Mode |
//! | --- | --- |
//! | `00aa_aaaa` | register write at `a`: the data bytes follow |
//! | `01aa_aaaa` | register read at `a`: a repeated start, then the data |
//! | `1000_0000` | FIFO load: the bytes are discarded |
//! | `1001_1111` | FIFO read: the FIFO is empty and reads `0x00` |
//! | `11cc_cccc` | direct command |
//! | `1111_1011` | the next mode byte addresses register space B |
//! | `1111_1100` | the next byte addresses a test register |
//!
//! The byte after `1111_1100` is, by the data sheet, a Register Read or
//! Register Write mode byte (§4.4.17); the model takes its low six bits as the
//! test register address and lets the I²C direction decide the rest.
//!
//! The register address, test registers included, moves on after every byte
//! read or written and wraps from `0x3F` to `0x00` within its space. Space B
//! stays selected until the STOP, across a repeated start (§4.3.4); a mode
//! byte after a write-direction START or repeated start is read afresh.
//!
//! # Registers
//!
//! By the data sheet's register names. A register of type R in Table 17 or 18
//! takes no write, and a space-B address Table 18 does not list reads `0x00`
//! and takes no write (§4.3.3: "If the register on the defined address does
//! not exist or it is a read only register no write is performed"). Every
//! other register not listed below is plain storage that reads back as
//! written, as are all the test registers. The debug [`peek`](I2cSlave::peek)
//! shows the next byte a read would return and clears nothing.
//!
//! | Space | Register | Here |
//! | --- | --- | --- |
//! | A | `0x02` Operation Control | storage; bit 7 `en` runs the oscillator |
//! | A | `0x16`–`0x19` interrupt masks | storage; a set bit keeps its interrupt off the pin |
//! | A | `0x1A`–`0x1D` interrupts | read-only, each cleared by being read |
//! | A | `0x25` A/D Converter Output | read-only: the last measurement |
//! | A | `0x2C` Regulator Voltage Control | storage; bit 7 `reg_s` refuses Adjust Regulators |
//! | A | `0x31` Auxiliary Display | read-only: bit 4 `osc_ok` |
//! | A | `0x3F` IC Identity | read-only: the `identity` property |
//! | B | `0x2C` Regulator Display | read-only: the high nibble is set by Adjust Regulators |
//!
//! **The reset values are not modelled.** Every register but IC Identity
//! reads `0x00` out of reset and after Set Default, where the part has its
//! own defaults; a driver that writes the configuration it wants does not
//! see the difference, one that reads a default back does.
//!
//! # The oscillator
//!
//! Setting `en` starts the oscillator, which is stable at once: `osc_ok`
//! sets and `I_osc` (Main Interrupt bit 7) is raised. Clearing `en` clears
//! `osc_ok`. The start-up time is not modelled.
//!
//! # Interrupts
//!
//! `irq` is active high: it is high while any interrupt bit is set whose mask
//! bit is clear. A masked interrupt is still recorded and still reads. Only
//! two are ever raised, `I_osc` and `I_dct` (Timer and NFC Interrupt bit 7,
//! "direct command terminated").
//!
//! # Direct commands
//!
//! | Command | Here |
//! | --- | --- |
//! | `0xC0`, `0xC1` Set Default | both register spaces to their reset state |
//! | `0xC2`, `0xC3` Stop All Activities | accepted: there is nothing to stop |
//! | `0xCD` Go to Sense | accepted: there is no field to sense |
//! | `0xD6` Adjust Regulators | Regulator Display from `vdd-mv`, then `I_dct`; nothing while `reg_s` is set |
//! | `0xDF` Measure Power Supply | A/D Converter Output from `vdd-mv`, then `I_dct` |
//! | other | accepted, and does nothing |
//!
//! Both measurements finish at once. Measure Power Supply reports the supply
//! at 23.4 mV a step, saturating at `0xFF`. Adjust Regulators reports the
//! regulated voltage, 250 mV under the supply, as 2.4 V plus 0.1 V a step in
//! the high nibble, clamped to `0`–`15`, whatever `vdd-mv` is. That is not
//! Table 92's encoding; see the known differences below.
//!
//! # Sources
//!
//! ST's ST25R3916 data sheet, DS12484 Rev 8 (May 2023): the I²C interface's
//! mode bytes, and the register and direct command names used above. The
//! rest was first modelled from the sequence a driver for the part issues and
//! what it requires back, and has since been checked against that revision.
//! It agrees on:
//!
//! - the mode bytes: Table 11, §4.3.4 and Figures 20 to 26, with `0xFB` and
//!   `0xFC` as the Register Space-B Access and Test Access commands of
//!   Table 13, and the address `0x50` (§4.3.4);
//! - the register map and which registers are read-only: Tables 17 and 18 and
//!   §4.5.1 to §4.5.80;
//! - IC Identity (§4.5.80, Table 117): type `0b00101` is the ST25R3916/7, and
//!   the default `0x2A` carries revision code `0b010`, which the data sheet
//!   calls rev 3.1;
//! - `en` (Operation Control bit 7, Table 21), `osc_ok` (Auxiliary Display
//!   bit 4, Table 98) and `I_osc` (Main Interrupt bit 7, Table 62);
//! - `I_dct` (Timer and NFC Interrupt bit 7, Table 63) after Measure Power
//!   Supply and Adjust Regulators, which Table 13 marks as interrupting on
//!   termination, and none after Set Default (§4.4.1);
//! - the interrupt registers clearing on read, the active-high `irq` pin, a
//!   masked interrupt still recorded, and unmasking a pending one raising the
//!   pin (§4.3.1, Tables 58 to 63); Set Default clearing them (§4.3.1, §4.4.1);
//! - Measure Power Supply's 23.4 mV a step (§4.4.16) of VDD, `mpsv` `0b000`
//!   (Table 90); Adjust Regulators setting VDD_RF 250 mV under the supply
//!   (§4.4.10);
//! - an empty FIFO reading `0x00` (§4.3.1, "FIFO water level and FIFO status
//!   registers").
//!
//! # Known differences from the data sheet
//!
//! Where the data sheet and the model part, the model keeps what the driver
//! it was built against requires:
//!
//! - **Regulator Display encoding.** Table 92 gives the 3.3 V mode codes as
//!   `0b0101` for 2.4 V up to `0b1111` for 3.4 V, 0.1 V a step, with codes
//!   below `0b0101` unused. The model encodes 2.4 V as code `0`: 3.3 V of
//!   supply reports `0x60`, where Table 92 would put 3.05 V between `0xB0`
//!   (3.0 V) and `0xC0` (3.1 V). The 5 V mode column is not modelled at all.
//! - **Set Default and Operation Control.** Table 21's footnote says
//!   Operation Control takes its default "at power-up only", so Set Default
//!   would leave `en`, and the oscillator, running. The model clears it, and
//!   `osc_ok` with it.
//! - **Stop All Activities** clears the interrupt registers and the `irq` line
//!   (§4.4.2). The model leaves them.
//! - **The `en` requirement.** Table 13 accepts Measure Power Supply and
//!   Adjust Regulators only with `en` set; the model runs them whatever `en`
//!   is.
//! - **Measure Power Supply's source.** `mpsv` (Table 90) can select VDD_A,
//!   VDD_D, VDD_RF or VDD_AM; the model always measures `vdd-mv`.
//! - **The other measurements.** Measure Amplitude, Measure Phase, Calibrate
//!   Capacitive Sensor and Measure Capacitance terminate with `I_dct` on the
//!   part (Table 13); the model does nothing for them, as there is no RF or
//!   sensor side to measure.
//! - **Command chaining.** Table 13 and Figure 19 let a host follow a
//!   chainable direct command with another mode byte in the same transfer;
//!   the model ignores the bytes after any command but `0xFB` and `0xFC`.
//! - **A read with no mode byte** returns `0xFF` then a register dump from
//!   `0x01` (§4.3.4, Figure 27). The model's read carries on with the mode of
//!   the write before it.
//! - **Reset values** (above): the part's defaults are in §4.5's register
//!   tables.

use alloc::boxed::Box;
use alloc::format;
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
pub const CLASS_NAME: &str = "st.st25r3916";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output, active high.
pub const IRQ_PIN: &str = "irq";

/// The part's seven-bit address.
pub const DEFAULT_ADDRESS: u8 = 0x50;

/// IC Identity as the model answers it by default: type `0b00101`, the
/// ST25R3916, revision code `0b010` (rev 3.1 in DS12484 Rev 8, Table 117).
pub const DEFAULT_IDENTITY: u8 = 0x2a;

/// The supply the part measures by default, in millivolts.
pub const DEFAULT_VDD_MV: u32 = 3300;

/// Registers in each space.
const SPACE: usize = 64;

/// Operation Control, and its `en` bit.
const REG_OP_CONTROL: usize = 0x02;
const OP_EN: u8 = 0x80;
/// The interrupt mask and interrupt registers, four each.
const REG_IRQ_MASK: usize = 0x16;
const REG_IRQ: usize = 0x1a;
/// `I_osc`, in the 32-bit interrupt word (Main Interrupt bit 7).
const IRQ_OSC: u32 = 0x80;
/// `I_dct`, direct command terminated (Timer and NFC Interrupt bit 7).
const IRQ_DCT: u32 = 0x8000;
/// A/D Converter Output.
const REG_AD_RESULT: usize = 0x25;
/// Auxiliary Display, and its `osc_ok` bit.
const REG_AUX_DISPLAY: usize = 0x31;
const AUX_OSC_OK: u8 = 0x10;
/// IC Identity.
const REG_IDENTITY: usize = 0x3f;
/// Regulator Display, in space B.
const REG_B_REGULATOR_DISPLAY: usize = 0x2c;
/// Regulator Voltage Control, in space A, and its `reg_s` bit.
const REG_REGULATOR_CONTROL: usize = 0x2c;
const REG_S: u8 = 0x80;

/// The space-A registers a host cannot write (DS12484 Rev 8, Table 17 and the
/// register descriptions in §4.5: every one of type R). The four interrupt
/// registers are among them.
const RO_A: [usize; 20] = [
    0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f, 0x20, 0x21, 0x24, 0x25, 0x2d, 0x2e, 0x30, 0x31, 0x35, 0x36,
    0x39, 0x3a, 0x3d, 0x3e,
];
/// The space-B registers a host can write (DS12484 Rev 8, Table 18 less its
/// two display registers, `0x2B` and `0x2C`). The rest of space B is not
/// there: it reads `0x00` and takes no write (§4.3.3, §4.3.4).
const RW_B: [usize; 14] = [
    0x05, 0x06, 0x0b, 0x0c, 0x0d, 0x0f, 0x15, 0x28, 0x29, 0x2a, 0x30, 0x31, 0x32, 0x33,
];

/// Mode byte: the next one addresses space B.
const MODE_SPACE_B: u8 = 0xfb;
/// Mode byte: the next byte addresses a test register.
const MODE_TEST: u8 = 0xfc;

/// Set Default answers to two codes, `0xC0` and `0xC1` (Table 13).
const CMD_SET_DEFAULT: u8 = 0xc1;
const CMD_SET_DEFAULT_ALT: u8 = 0xc0;
const CMD_ADJUST_REGULATORS: u8 = 0xd6;
const CMD_MEASURE_VDD: u8 = 0xdf;

/// What the transfer in progress is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// Waiting for the mode byte.
    Idle,
    /// Register access at `reg` of space A or, with `b`, of space B.
    Reg { b: bool, reg: u8 },
    /// FIFO load or read.
    Fifo,
    /// After a direct command: further bytes are ignored.
    Command,
    /// Test access, waiting for the register address.
    TestSelect,
    /// Test access at `reg`.
    Test { reg: u8 },
}

/// What the part was built as: fixed for its life, never serialized.
#[derive(Debug, Clone, Copy)]
struct Config {
    identity: u8,
    vdd_mv: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// Spaces A and B.
    regs: [[u8; SPACE]; 2],
    /// The test registers.
    test: [u8; SPACE],
    mode: Mode,
    /// The space-B prefix has come in this transfer.
    space_b: bool,
}

impl State {
    fn new(config: Config) -> State {
        let mut s = State {
            regs: [[0; SPACE]; 2],
            test: [0; SPACE],
            mode: Mode::Idle,
            space_b: false,
        };
        s.set_default(config);
        s
    }

    /// Both register spaces to their reset state.
    fn set_default(&mut self, config: Config) {
        self.regs = [[0; SPACE]; 2];
        self.regs[0][REG_IDENTITY] = config.identity;
    }

    fn raise(&mut self, irq: u32) {
        for (i, b) in irq.to_le_bytes().into_iter().enumerate() {
            self.regs[0][REG_IRQ + i] |= b;
        }
    }

    /// The level of `irq`: an interrupt is set that is not masked.
    fn irq(&self) -> bool {
        (0..4).any(|i| self.regs[0][REG_IRQ + i] & !self.regs[0][REG_IRQ_MASK + i] != 0)
    }

    fn write_reg(&mut self, b: bool, reg: usize, v: u8) {
        if b {
            if RW_B.contains(&reg) {
                self.regs[1][reg] = v;
            }
            return;
        }
        match reg {
            // Read-only: "If the register on the defined address does not
            // exist or it is a read only register no write is performed"
            // (§4.3.3, which §4.3.4 refers I²C register writes to).
            REG_IDENTITY => {}
            r if RO_A.contains(&r) => {}
            REG_OP_CONTROL => {
                let was = self.regs[0][reg];
                self.regs[0][reg] = v;
                if v & OP_EN != 0 && was & OP_EN == 0 {
                    self.regs[0][REG_AUX_DISPLAY] |= AUX_OSC_OK;
                    self.raise(IRQ_OSC);
                } else if v & OP_EN == 0 {
                    self.regs[0][REG_AUX_DISPLAY] &= !AUX_OSC_OK;
                }
            }
            _ => self.regs[0][reg] = v,
        }
    }

    fn command(&mut self, cmd: u8, config: Config) {
        match cmd {
            CMD_SET_DEFAULT | CMD_SET_DEFAULT_ALT => self.set_default(config),
            CMD_MEASURE_VDD => {
                // 23.4 mV a step.
                self.regs[0][REG_AD_RESULT] = (config.vdd_mv * 10 / 234).min(255) as u8;
                self.raise(IRQ_DCT);
            }
            // "not accepted if external definition of the regulated voltage
            // is selected" (§4.4.10): no adjustment and no `I_dct`.
            CMD_ADJUST_REGULATORS if self.regs[0][REG_REGULATOR_CONTROL] & REG_S != 0 => {}
            CMD_ADJUST_REGULATORS => {
                // 2.4 V plus 0.1 V a step, 250 mV under the supply.
                let step = (config.vdd_mv.saturating_sub(250 + 2400) / 100).min(15) as u8;
                self.regs[1][REG_B_REGULATOR_DISPLAY] = step << 4;
                self.raise(IRQ_DCT);
            }
            // Stop All Activities, Go to Sense and everything else: with no
            // field and no tag there is nothing to do.
            _ => {}
        }
    }

    fn write(&mut self, byte: u8, config: Config) {
        match self.mode {
            Mode::Idle if byte == MODE_SPACE_B => self.space_b = true,
            Mode::Idle if byte == MODE_TEST => self.mode = Mode::TestSelect,
            Mode::Idle if byte & 0xc0 == 0xc0 => {
                self.command(byte, config);
                self.mode = Mode::Command;
            }
            Mode::Idle if byte & 0x80 != 0 => self.mode = Mode::Fifo,
            Mode::Idle => {
                self.mode = Mode::Reg {
                    b: self.space_b,
                    reg: byte & 0x3f,
                };
            }
            Mode::TestSelect => self.mode = Mode::Test { reg: byte & 0x3f },
            Mode::Test { reg } => {
                self.test[reg as usize] = byte;
                self.mode = Mode::Test {
                    reg: (reg + 1) & 0x3f,
                };
            }
            Mode::Reg { b, reg } => {
                self.write_reg(b, reg as usize, byte);
                self.mode = Mode::Reg {
                    b,
                    reg: (reg + 1) & 0x3f,
                };
            }
            // A FIFO load goes nowhere: nothing is ever transmitted.
            Mode::Fifo | Mode::Command => {}
        }
    }

    fn read(&self) -> u8 {
        match self.mode {
            Mode::Reg { b, reg } => self.regs[usize::from(b)][reg as usize],
            Mode::Test { reg } => self.test[reg as usize],
            // An empty FIFO.
            _ => 0x00,
        }
    }

    /// The byte [`read`](Self::read) gave has gone out.
    fn read_done(&mut self) {
        match self.mode {
            Mode::Reg { b, reg } => {
                if !b && (REG_IRQ..REG_IRQ + 4).contains(&(reg as usize)) {
                    self.regs[0][reg as usize] = 0;
                }
                self.mode = Mode::Reg {
                    b,
                    reg: (reg + 1) & 0x3f,
                };
            }
            // Test registers auto-increment too (§4.4.17).
            Mode::Test { reg } => {
                self.mode = Mode::Test {
                    reg: (reg + 1) & 0x3f,
                };
            }
            _ => {}
        }
    }
}

struct Target {
    address: u8,
    config: Config,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "st.st25r3916@{:#x}", self.address)
    }
}

impl Target {
    /// Put `irq` where the state says. Never called with the state lock held.
    fn drive(&self) {
        let high = self.state.lock().irq();
        // Bind first: the guard must be gone before the wire reaches its sink.
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(high));
        }
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        // A read keeps the mode the write before its repeated start chose.
        // Space B stays selected across a repeated start, "until an I2C Stop
        // Condition is received" (§4.3.4).
        if dir == Direction::Write {
            self.state.lock().mode = Mode::Idle;
        }
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        self.state.lock().write(byte, self.config);
        self.drive();
        Ack::Ack
    }

    fn read(&self) -> u8 {
        self.state.lock().read()
    }

    fn read_ack(&self, _ack: Ack) {
        self.state.lock().read_done();
        self.drive();
    }

    fn stop(&self) {
        self.state.lock().space_b = false;
    }

    fn peek(&self) -> u8 {
        // `read` has no side effect: the clear-on-read and the address
        // increment both wait for `read_ack`.
        self.state.lock().read()
    }
}

/// The reader.
#[derive(Debug)]
pub struct St25r3916 {
    target: Arc<Target>,
    bus: Option<Arc<I2cBus>>,
}

impl St25r3916 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property.
    pub fn new(props: &Props) -> Result<St25r3916> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let identity = r.or_range("identity", u64::from(DEFAULT_IDENTITY), 0..=0xff)? as u8;
        let vdd_mv = r.or_range("vdd-mv", u64::from(DEFAULT_VDD_MV), 0..=6000)? as u32;
        r.finish()?;
        let bus = buses::attach(props, bus)?;
        Ok(St25r3916::build(Some(bus), address, identity, vdd_mv))
    }

    /// One answering `address` on `bus`, with the default identity and supply.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>, address: u8) -> St25r3916 {
        St25r3916::build(bus, address, DEFAULT_IDENTITY, DEFAULT_VDD_MV)
    }

    fn build(bus: Option<Arc<I2cBus>>, address: u8, identity: u8, vdd_mv: u32) -> St25r3916 {
        let config = Config { identity, vdd_mv };
        St25r3916 {
            target: Arc::new(Target {
                address,
                config,
                state: Mutex::with_rank(LockRank::DEVICE, State::new(config)),
                irq: Mutex::with_rank(LockRank::LEAF, None),
            }),
            bus,
        }
    }

    /// The bus-facing side.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.target) as Arc<dyn I2cSlave>
    }

    /// Register `reg` of space A or, with `b`, of space B, as it stands.
    /// Reading it this way clears nothing.
    #[must_use]
    pub fn register(&self, b: bool, reg: u8) -> u8 {
        self.target.state.lock().regs[usize::from(b)][(reg & 0x3f) as usize]
    }

    /// Whether `irq` is asserted (high).
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.target.state.lock().irq()
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an ST ST25R3916 NFC reader on I2C, with no tag in the field",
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
            summary: "its seven-bit address (default 0x50)",
        },
        PropertySpec {
            name: "identity",
            kind: ValueKind::Uint,
            required: false,
            summary: "the IC Identity register, type and revision (default 0x2a)",
        },
        PropertySpec {
            name: "vdd-mv",
            kind: ValueKind::Uint,
            required: false,
            summary: "the supply the part measures, in millivolts (default 3300)",
        },
    ],
    construct: |props| Ok(Box::new(St25r3916::new(props)?)),
};

impl Device for St25r3916 {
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
        *self.target.state.lock() = State::new(self.target.config);
        self.target.drive();
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("the NFC reader drives one pin, `irq`"),
            });
        }
        *self.target.irq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.target.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.target.state.lock().clone();
        w.write_bytes(&s.regs[0])?;
        w.write_bytes(&s.regs[1])?;
        w.write_bytes(&s.test)?;
        let (kind, b, reg) = match s.mode {
            Mode::Idle => (0, false, 0),
            Mode::Reg { b, reg } => (1, b, reg),
            Mode::Fifo => (2, false, 0),
            Mode::Command => (3, false, 0),
            Mode::TestSelect => (4, false, 0),
            Mode::Test { reg } => (5, false, reg),
        };
        w.write_u8(kind)?;
        w.write_bool(b)?;
        w.write_u8(reg)?;
        w.write_bool(s.space_b)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new(self.target.config);
        let mut space = |into: &mut [u8; SPACE]| -> Result<()> {
            let bytes = r.read_bytes()?;
            if bytes.len() != SPACE {
                return Err(Error::State(String::from(
                    "an ST25R3916 snapshot with a different register space",
                )));
            }
            into.copy_from_slice(bytes);
            Ok(())
        };
        space(&mut s.regs[0])?;
        space(&mut s.regs[1])?;
        space(&mut s.test)?;
        let (kind, b, reg) = (r.read_u8()?, r.read_bool()?, r.read_u8()?);
        if usize::from(reg) >= SPACE {
            return Err(Error::State(format!(
                "an ST25R3916 snapshot addressing register {reg:#x}"
            )));
        }
        s.mode = match kind {
            0 => Mode::Idle,
            1 => Mode::Reg { b, reg },
            2 => Mode::Fifo,
            3 => Mode::Command,
            4 => Mode::TestSelect,
            5 => Mode::Test { reg },
            k => {
                return Err(Error::State(format!(
                    "an ST25R3916 snapshot in transfer mode {k}"
                )));
            }
        };
        s.space_b = r.read_bool()?;
        *self.target.state.lock() = s;
        self.target.drive();
        Ok(())
    }
}

impl Instance for St25r3916 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(St25r3916::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("identity", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("vdd-mv", ValueKind::Uint).range(0, 6000))
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::wire::{Resolve, Wire, WireId};
    use alloc::vec::Vec;

    const A: Address = Address::Seven(DEFAULT_ADDRESS);

    fn dev() -> St25r3916 {
        St25r3916::with_bus(None, DEFAULT_ADDRESS)
    }

    /// One write transfer: the mode byte and what follows it.
    fn write(d: &St25r3916, bytes: &[u8]) {
        let t = &d.target;
        assert_eq!(t.address(A, Direction::Write), Ack::Ack);
        for b in bytes {
            assert_eq!(t.write(*b), Ack::Ack);
        }
        t.stop();
    }

    /// Write `mode`, restart, read `n` bytes.
    fn read(d: &St25r3916, mode: &[u8], n: usize) -> Vec<u8> {
        let t = &d.target;
        t.address(A, Direction::Write);
        for b in mode {
            t.write(*b);
        }
        assert_eq!(t.address(A, Direction::Read), Ack::Ack);
        let mut out = Vec::new();
        for i in 0..n {
            out.push(t.read());
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
        }
        t.stop();
        out
    }

    /// The four interrupt registers, read (and so cleared) in one transfer.
    fn interrupts(d: &St25r3916) -> Vec<u8> {
        read(d, &[0x40 | 0x1a], 4)
    }

    #[test]
    fn it_answers_its_own_address_only() {
        let d = dev();
        assert_eq!(
            d.target.address(Address::Seven(0x51), Direction::Write),
            Ack::Nack
        );
        assert_eq!(d.target.address(A, Direction::Read), Ack::Ack);
    }

    #[test]
    fn the_identity_reads_as_an_st25r3916_and_cannot_be_written() {
        let d = dev();
        write(&d, &[0xc1]);
        let id = read(&d, &[0x40 | 0x3f], 1)[0];
        assert_eq!(id, 0x2a);
        assert_eq!(id & 0xf8, 0x28, "type 0b00101");
        write(&d, &[0x3f, 0x00]);
        assert_eq!(read(&d, &[0x40 | 0x3f], 1), [0x2a]);
    }

    #[test]
    fn a_register_write_moves_on_and_space_b_is_apart() {
        let d = dev();
        write(&d, &[0x05, 0x80, 0x10]);
        write(&d, &[0xfb, 0x05, 0x33]);
        assert_eq!(
            (
                d.register(false, 5),
                d.register(false, 6),
                d.register(true, 5)
            ),
            (0x80, 0x10, 0x33)
        );
        assert_eq!(read(&d, &[0x40 | 0x05], 2), [0x80, 0x10]);
        assert_eq!(read(&d, &[0xfb, 0x40 | 0x05], 2), [0x33, 0x00]);
        // The space-B prefix lasts one transfer.
        write(&d, &[0x05, 0x81]);
        assert_eq!((d.register(false, 5), d.register(true, 5)), (0x81, 0x33));
    }

    #[test]
    fn the_register_address_wraps_within_its_space() {
        let d = dev();
        write(&d, &[0x3c, 0x11, 0x77, 0x77, 0xff, 0x22]);
        assert_eq!(d.register(false, 0x3c), 0x11);
        assert_eq!(d.register(false, 0x3d), 0x00, "a display register stays");
        assert_eq!(d.register(false, 0x3f), 0x2a, "the identity stays");
        assert_eq!(d.register(false, 0x00), 0x22);
        assert_eq!(read(&d, &[0x40 | 0x3f], 2), [0x2a, 0x22]);
    }

    #[test]
    fn enabling_the_oscillator_sets_osc_ok_and_raises_i_osc() {
        let d = dev();
        assert!(!d.interrupting());
        write(&d, &[0x02, 0x80]);
        assert!(d.interrupting());
        assert_eq!(d.register(false, 0x31) & 0x10, 0x10);
        assert_eq!(interrupts(&d), [0x80, 0, 0, 0]);
        // Writing `en` again while it is set is not a second start.
        write(&d, &[0x02, 0xc0]);
        assert!(!d.interrupting());
        write(&d, &[0x02, 0x00]);
        assert_eq!(d.register(false, 0x31) & 0x10, 0, "stopped");
        assert!(!d.interrupting());
    }

    #[test]
    fn reading_an_interrupt_register_clears_it_and_drops_the_pin() {
        let d = dev();
        write(&d, &[0x02, 0x80]);
        write(&d, &[0xdf]);
        assert_eq!(d.register(false, 0x1a), 0x80, "a look clears nothing");
        // One register at a time: the pin stays up for the other.
        assert_eq!(read(&d, &[0x40 | 0x1a], 1), [0x80]);
        assert!(d.interrupting(), "I_dct is still pending");
        assert_eq!(read(&d, &[0x40 | 0x1b], 1), [0x80]);
        assert!(!d.interrupting());
        assert_eq!(interrupts(&d), [0, 0, 0, 0]);
        // They cannot be set by writing.
        write(&d, &[0x1a, 0xff, 0xff, 0xff, 0xff]);
        assert_eq!(interrupts(&d), [0, 0, 0, 0]);
    }

    #[test]
    fn a_masked_interrupt_is_recorded_but_kept_off_the_pin() {
        let d = dev();
        write(&d, &[0x16, 0x80]);
        write(&d, &[0x02, 0x80]);
        assert!(!d.interrupting());
        assert_eq!(d.register(false, 0x1a), 0x80);
        // Unmasking a pending interrupt raises the pin.
        write(&d, &[0x16, 0x00]);
        assert!(d.interrupting());
        assert_eq!(interrupts(&d), [0x80, 0, 0, 0]);
    }

    #[test]
    fn the_irq_pin_follows_the_interrupt_state() {
        let d = dev();
        let src = WireId::new(1);
        let wire = Wire::builder().source(src).build_shared();
        assert!(
            d.connect("nope", WireSource::new(Arc::clone(&wire), src))
                .is_err()
        );
        d.connect(IRQ_PIN, WireSource::new(Arc::clone(&wire), src))
            .unwrap();
        d.announce(IRQ_PIN);
        assert_eq!(wire.resolve(Resolve::Or), Level::Low);
        write(&d, &[0x02, 0x80]);
        assert_eq!(wire.resolve(Resolve::Or), Level::High);
        interrupts(&d);
        assert_eq!(wire.resolve(Resolve::Or), Level::Low);
        write(&d, &[0xdf]);
        assert_eq!(wire.resolve(Resolve::Or), Level::High);
        d.reset(ResetKind::Cold);
        assert_eq!(wire.resolve(Resolve::Or), Level::Low);
    }

    #[test]
    fn measure_power_supply_reports_the_supply_and_terminates() {
        let d = dev();
        write(&d, &[0xdf]);
        // 3300 mV at 23.4 mV a step.
        assert_eq!(read(&d, &[0x40 | 0x25], 1), [141]);
        assert_eq!(interrupts(&d), [0, 0x80, 0, 0]);
        write(&d, &[0x25, 0x00]);
        assert_eq!(d.register(false, 0x25), 141, "read-only");

        let five = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 5000);
        write(&five, &[0xdf]);
        assert_eq!(five.register(false, 0x25), 213);
        let over = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 6000);
        write(&over, &[0xdf]);
        assert_eq!(over.register(false, 0x25), 0xff, "saturated");
    }

    #[test]
    fn adjust_regulators_reports_the_regulated_voltage_and_terminates() {
        let d = dev();
        write(&d, &[0xd6]);
        // 3300 - 250 = 3050 mV: 2.4 V plus six steps of 0.1 V.
        assert_eq!(read(&d, &[0xfb, 0x40 | 0x2c], 1), [0x60]);
        assert_eq!(interrupts(&d), [0, 0x80, 0, 0]);

        let low = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 2000);
        write(&low, &[0xd6]);
        assert_eq!(low.register(true, 0x2c), 0x00, "clamped below");
        let high = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 5000);
        write(&high, &[0xd6]);
        assert_eq!(high.register(true, 0x2c), 0xf0, "clamped above");
    }

    #[test]
    fn set_default_returns_both_spaces_to_reset_and_keeps_the_identity() {
        let d = dev();
        write(&d, &[0x02, 0x80]);
        write(&d, &[0x05, 0x44]);
        write(&d, &[0xfb, 0x05, 0x33]);
        write(&d, &[0xd6]);
        assert!(d.interrupting());
        write(&d, &[0xc1]);
        assert!(!d.interrupting());
        for reg in 0..0x3f {
            assert_eq!(d.register(false, reg), 0, "A {reg:#x}");
            assert_eq!(d.register(true, reg), 0, "B {reg:#x}");
        }
        assert_eq!(d.register(false, 0x3f), 0x2a);
    }

    #[test]
    fn other_direct_commands_are_accepted_and_change_nothing() {
        let d = dev();
        write(&d, &[0x05, 0x44]);
        let before = d.target.state.lock().clone();
        // Stop All Activities, Go to Sense, and one the model does not know;
        // bytes after a command are ignored.
        for cmd in [0xc2, 0xcd, 0xc4] {
            write(&d, &[cmd, 0x05, 0x99]);
        }
        let mut after = d.target.state.lock().clone();
        after.mode = before.mode;
        assert_eq!(after, before);
        assert!(!d.interrupting());
    }

    #[test]
    fn the_fifo_takes_a_load_nowhere_and_reads_empty() {
        let d = dev();
        let regs = d.target.state.lock().regs;
        write(&d, &[0x80, 1, 2, 3, 4]);
        assert_eq!(d.target.state.lock().regs, regs);
        assert_eq!(read(&d, &[0x9f], 3), [0, 0, 0]);
    }

    #[test]
    fn the_test_registers_read_back_apart_from_space_a() {
        let d = dev();
        write(&d, &[0xfc, 0x04, 0x10]);
        assert_eq!(read(&d, &[0xfc, 0x04], 1), [0x10]);
        assert_eq!(d.register(false, 0x04), 0);
        assert_eq!(d.register(true, 0x04), 0);
        // Set Default leaves them.
        write(&d, &[0xc1]);
        assert_eq!(read(&d, &[0xfc, 0x04], 1), [0x10]);
    }

    #[test]
    fn the_identity_and_the_supply_are_properties() {
        let d = St25r3916::build(None, 0x51, 0x2b, 5000);
        assert_eq!(d.register(false, 0x3f), 0x2b);
        assert_eq!(
            d.target.address(Address::Seven(0x51), Direction::Write),
            Ack::Ack
        );
        d.reset(ResetKind::Cold);
        assert_eq!(d.register(false, 0x3f), 0x2b, "across a reset");
        assert!(St25r3916::new(&Props::new()).is_err(), "no bus");
    }

    #[test]
    fn a_reset_returns_the_part_to_power_on() {
        let d = dev();
        write(&d, &[0x02, 0x80]);
        write(&d, &[0xfc, 0x04, 0x10]);
        d.reset(ResetKind::Cold);
        assert_eq!(*d.target.state.lock(), State::new(d.target.config));
        assert!(!d.interrupting());
    }

    #[test]
    fn set_default_answers_to_c0_as_well() {
        // DS12484 Rev 8, Table 13: "C0, C1 Set default".
        let d = dev();
        write(&d, &[0x05, 0x44]);
        write(&d, &[0x02, 0x80]);
        write(&d, &[0xc0]);
        assert_eq!(d.register(false, 0x05), 0);
        assert!(!d.interrupting());
        assert_eq!(d.register(false, 0x3f), 0x2a);
    }

    #[test]
    fn display_registers_and_absent_space_b_registers_take_no_write() {
        // §4.3.3: "If the register on the defined address does not exist or
        // it is a read only register no write is performed."
        let d = dev();
        write(&d, &[0x1e, 0xaa, 0xbb, 0xcc, 0xdd]);
        assert_eq!(read(&d, &[0x40 | 0x1e], 4), [0, 0, 0, 0]);
        write(&d, &[0x22, 0x12, 0x34]);
        assert_eq!(read(&d, &[0x40 | 0x22], 2), [0x12, 0x34], "RW");
        // Space B: 0x2B and 0x2C are display registers, 0x00 is not there.
        write(&d, &[0xd6]);
        write(&d, &[0xfb, 0x2b, 0x55, 0x55]);
        write(&d, &[0xfb, 0x00, 0x66]);
        assert_eq!(read(&d, &[0xfb, 0x40 | 0x2b], 2), [0x00, 0x60]);
        assert_eq!(read(&d, &[0xfb, 0x40], 1), [0x00]);
        write(&d, &[0xfb, 0x33, 0x77]);
        assert_eq!(read(&d, &[0xfb, 0x40 | 0x33], 1), [0x77], "RW");
    }

    #[test]
    fn the_test_registers_auto_increment() {
        // §4.4.17: read/write access to test registers "using auto increment".
        let d = dev();
        write(&d, &[0xfc, 0x01, 0x40, 0x07]);
        assert_eq!(read(&d, &[0xfc, 0x41], 2), [0x40, 0x07]);
        write(&d, &[0xfc, 0x3f, 0x11, 0x22]);
        assert_eq!(read(&d, &[0xfc, 0x7f], 2), [0x11, 0x22], "wraps");
    }

    #[test]
    fn space_b_lasts_until_the_stop_not_the_repeated_start() {
        // §4.3.4: "Access to register space-B remains active until an I2C
        // Stop Condition is received."
        let d = dev();
        let t = &d.target;
        t.address(A, Direction::Write);
        t.write(0xfb);
        t.address(A, Direction::Write);
        t.write(0x05);
        t.write(0x5a);
        t.stop();
        assert_eq!((d.register(true, 5), d.register(false, 5)), (0x5a, 0));
        write(&d, &[0x05, 0xa5]);
        assert_eq!((d.register(true, 5), d.register(false, 5)), (0x5a, 0xa5));
    }

    #[test]
    fn adjust_regulators_is_refused_while_reg_s_is_set() {
        // §4.4.10: "not accepted if ... bit reg_s is set to 1".
        let d = dev();
        write(&d, &[0x2c, 0x80]);
        write(&d, &[0xd6]);
        assert_eq!(d.register(true, 0x2c), 0);
        assert!(!d.interrupting());
        write(&d, &[0x2c, 0x00]);
        write(&d, &[0xd6]);
        assert_eq!(d.register(true, 0x2c), 0x60);
        assert!(d.interrupting());
    }

    #[test]
    fn a_debug_peek_shows_the_byte_and_clears_nothing() {
        let d = dev();
        write(&d, &[0x02, 0x80]);
        let t = &d.target;
        t.address(A, Direction::Write);
        t.write(0x40 | 0x1a);
        t.address(A, Direction::Read);
        assert_eq!(t.peek(), 0x80);
        assert_eq!(t.peek(), 0x80, "not advanced");
        assert!(d.interrupting(), "not cleared");
        assert_eq!(t.read(), 0x80);
        t.read_ack(Ack::Nack);
        t.stop();
        assert!(!d.interrupting());
    }

    fn save(d: &St25r3916) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("nfc", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("nfc", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    }

    fn restore(bytes: &[u8]) -> St25r3916 {
        let back = dev();
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("nfc", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        back
    }

    #[test]
    fn a_snapshot_round_trips() {
        let d = dev();
        write(&d, &[0x02, 0x80]);
        write(&d, &[0xdf]);
        write(&d, &[0xd6]);
        write(&d, &[0xfb, 0x05, 0x33]);
        write(&d, &[0xfc, 0x04, 0x10]);
        // Every transfer mode, caught in the middle of the transfer.
        let modes: [&[u8]; 6] = [
            &[],
            &[0xfb, 0x40 | 0x1b],
            &[0x80, 0x01],
            &[0xc2],
            &[0xfc],
            &[0xfc, 0x04],
        ];
        for mode in modes {
            d.target.address(A, Direction::Write);
            for b in mode {
                d.target.write(*b);
            }
            let bytes = save(&d);
            let back = restore(&bytes);
            let restored = back.target.state.lock().clone();
            assert_eq!(restored, *d.target.state.lock());
            assert_eq!(back.interrupting(), d.interrupting());
            assert_eq!(save(&back), bytes);
        }
    }

    #[test]
    fn a_restored_transfer_carries_on_where_it_stopped() {
        let d = dev();
        write(&d, &[0x02, 0x80]);
        d.target.address(A, Direction::Write);
        d.target.write(0x40 | 0x1a);
        let back = restore(&save(&d));
        assert!(back.interrupting());
        assert_eq!(back.target.address(A, Direction::Read), Ack::Ack);
        assert_eq!(back.target.read(), 0x80);
        back.target.read_ack(Ack::Nack);
        assert!(!back.interrupting());
    }
}
