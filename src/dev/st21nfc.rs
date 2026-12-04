//! An NFC controller of STMicroelectronics' ST21NFC / ST54 family on I²C, as
//! its host sees it: an NFC Forum NCI 2.0 controller (NFCC) that exchanges NCI
//! control packets, with an active-low interrupt while a packet waits and a
//! reset input.
//!
//! The model is a controller with **nothing in its field**: it comes out of
//! reset, announces itself, takes the core and RF-management commands a host
//! issues to bring it up and start discovery, and then stays silent, because
//! no tag or reader ever arrives. That is enough for a host's NFC stack to
//! initialise and settle into its idle loop.
//!
//! # Packets
//!
//! Every transfer is an NCI control packet (NCI 2.0 §3.4): three octets of
//! header, then the payload.
//!
//! | Octet | Content |
//! | --- | --- |
//! | 0 | message type in bits 7..5 (1 command, 2 response, 3 notification), the packet boundary flag in bit 4, the group (GID) in bits 3..0 |
//! | 1 | the opcode (OID) in bits 5..0 |
//! | 2 | the payload length |
//!
//! A command is one I²C write, taken at its STOP. A response or notification
//! is read in as many I²C reads as the host likes: the read position is kept
//! from one read to the next, so a host may read the header first and the
//! payload, of the length the header gave, second. The packet is gone once
//! its last octet has been read.
//!
//! # Commands
//!
//! | From the host | Answer |
//! | --- | --- |
//! | `reset` released | `boot-ticks` later, `CORE_RESET_NTF`, trigger 1 (power on) |
//! | `CORE_RESET_CMD` (keep or reset configuration) | `CORE_RESET_RSP`, then `CORE_RESET_NTF`, trigger 2 |
//! | `CORE_INIT_CMD` | `CORE_INIT_RSP`, then `CORE_CONN_CREDITS_NTF`: one credit on connection 1 |
//! | `CORE_SET_CONFIG_CMD` | `CORE_SET_CONFIG_RSP`; the parameters are storage |
//! | `RF_DISCOVER_MAP_CMD` | `RF_DISCOVER_MAP_RSP`; the mappings are storage |
//! | `RF_DISCOVER_CMD` | `RF_DISCOVER_RSP`; discovery runs, and finds nothing |
//! | `RF_DEACTIVATE_CMD` to idle, during discovery | `RF_DEACTIVATE_RSP`; discovery stops, with no notification (§7.3.1) |
//!
//! The commands are taken in the order of the NCI state machine: only
//! `CORE_RESET_CMD` before `CORE_INIT_CMD`, configuration and mapping only
//! when initialised and idle, deactivation only during discovery.
//!
//! `CORE_RESET_NTF` (§4.1) carries the trigger, whether the configuration was
//! reset, NCI version 2.0, the manufacturer `0x02` (STMicroelectronics) and
//! the manufacturer-specific information. `CORE_INIT_RSP` reports one logical
//! connection, 255-octet control and data payloads, no routing table, and the
//! Frame, ISO-DEP and NFC-DEP RF interfaces, none with an extension.
//!
//! # What is not modelled
//!
//! * **RF**. There is no field, no activation and no data exchange.
//! * **The manufacturer-specific information** in `CORE_RESET_NTF` and the
//!   **NFCC features** in `CORE_INIT_RSP`. The first is the
//!   `manufacturer-info` property, 26 zero octets by default; the second is
//!   zero. The length of 26 is what a host driver for the family expects; no
//!   public ST document gives the layout of either.
//! * **Configuration parameters**. Whatever `CORE_SET_CONFIG_CMD` sets is
//!   kept and answered `STATUS_OK`; no parameter is validated or acted on,
//!   and there is no `CORE_GET_CONFIG_CMD`.
//! * **Vendor commands** (the proprietary group, GID `0xF`), data packets,
//!   segmented commands and every command the table lacks. They are **not
//!   answered**: no response is queued, and the command is counted and kept
//!   in [`St21Nfc::last_unanswered`] so a bring-up can see what a host asked
//!   for.
//!
//! The credits notification after `CORE_INIT_RSP`, the 26-octet length and
//! the boot delay are modelled from the sequence a host driver for the family
//! runs, not from a data sheet: such a driver waits for a
//! `CORE_CONN_CREDITS_NTF` before it configures the controller, so the model
//! sends one, for NCI's static HCI connection.
//!
//! # The pins
//!
//! * `irq`, an output, **low while a packet waits to be read**. It idles high
//!   and returns high with the last octet of the last waiting packet.
//! * `reset`, an input: low holds the controller in reset, off the bus, with
//!   everything forgotten; a rising edge starts it. Left unwired, it is taken
//!   as released and the controller starts by itself.
//!
//! While the controller is in reset or starting it does not acknowledge its
//! address. A read with no packet waiting is not acknowledged either and is
//! counted ([`St21Nfc::stray_reads`]); what the part puts on the bus then was
//! not established. At most [`MAX_PENDING`] packets wait: a host that sends
//! commands without reading the answers gets no more answers, which is a
//! bound of the model.
//!
//! # Sources
//!
//! NFC Forum, *NFC Controller Interface (NCI) Technical Specification*,
//! version 2.0: §3.4 for the control packet format, §4.1 for the reset
//! messages, §7.3.1 for deactivation out of discovery. The NFC Forum sells
//! the specification; it was not checked again for these references. The I²C
//! address (`0x08`), the split read, the interrupt polarity and the reset pin
//! are modelled from how a host driver for the family uses the part.
//!
//! ST publishes only data briefs for the family. The full data sheets, which
//! would give the address, the pins and the timing, are not public. What the
//! briefs say agrees with the model:
//!
//! * **NCI 2.0**, the version `CORE_RESET_NTF` reports: ST21NFCD data brief,
//!   DocID030297 Rev 2 (February 2017), §1; ST54J data brief, DB3214 Rev 4
//!   (April 2019), §2; ST54K data brief, DB3731 Rev 2 (May 2021), §2.
//! * **The host talks to the controller over an I²C slave interface**:
//!   DocID030297 Rev 2, page 1 ("I2C slave interface up to 3.4 MHz"); DB3214
//!   Rev 4 and DB3731 Rev 2, page 1 and §2 (an I²C slave interface dedicated to
//!   the controller, the SPI one being the secure element's).
//! * **Manufacturer `0x02`** in `CORE_RESET_NTF`: ST's IC manufacturer code,
//!   as ST's own parts report it, for example ST25DV04K data sheet DS10925 Rev
//!   12, Table 85 (UID byte 6, "IC manufacturing code", `02h`).
//!
//! # Known differences
//!
//! * The later members, the ST54L (data brief DB5049 Rev 2, October 2023, §1)
//!   and the ST21NFCL (DB5294 Rev 1, June 2024, §1), speak **NCI 2.1**. The
//!   model always reports NCI 2.0 (`0x20`), as the ST21NFCD, ST54J and ST54K
//!   do; a host that reads the version back from one of those two parts sees
//!   `0x21` where the model gives `0x20`.

use alloc::boxed::Box;
use alloc::collections::{BTreeMap, VecDeque};
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.st21nfc";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output: low while a packet waits.
pub const IRQ_PIN: &str = "irq";

/// The reset input: low holds the controller in reset.
pub const RESET_PIN: &str = "reset";

/// The seven-bit address the family answers on.
pub const DEFAULT_ADDRESS: u8 = 0x08;

/// Device-clock ticks from the release of `reset` to `CORE_RESET_NTF`, by
/// default: five milliseconds on a 1 kHz clock. An assumption, not a data
/// sheet figure; a host waits for the notification however long it takes.
pub const DEFAULT_BOOT_TICKS: u64 = 5;

/// The length of the manufacturer-specific information by default.
pub const DEFAULT_INFO_LEN: usize = 26;

/// Packets that may wait to be read. A command that arrives with this many
/// waiting is not answered.
pub const MAX_PENDING: usize = 16;

/// A header and the longest payload: no packet is longer.
const MAX_PACKET: usize = 3 + 255;

/// What `CORE_RESET_NTF` carries before the manufacturer-specific
/// information: trigger, configuration status, version, manufacturer, length.
const RESET_NTF_FIXED: usize = 5;

/// Message types (NCI 2.0 §3.4), as the header's top three bits.
const MT_CMD: u8 = 1 << 5;
const MT_RSP: u8 = 2 << 5;
const MT_NTF: u8 = 3 << 5;

/// Group identifiers.
const GID_CORE: u8 = 0;
const GID_RF: u8 = 1;

const STATUS_OK: u8 = 0;

/// Reset triggers in `CORE_RESET_NTF`.
const TRIGGER_POWER_ON: u8 = 0x01;
const TRIGGER_COMMAND: u8 = 0x02;

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Life {
    /// Held in reset: `reset` low.
    InReset,
    /// Out of reset, not initialised (`RFST_IDLE` before `CORE_INIT_CMD`).
    Reset,
    /// Initialised, no discovery (`RFST_IDLE`).
    Idle,
    /// Discovery running (`RFST_DISCOVERY`), nothing in the field.
    Discovery,
}

impl Life {
    fn code(self) -> u8 {
        match self {
            Life::InReset => 0,
            Life::Reset => 1,
            Life::Idle => 2,
            Life::Discovery => 3,
        }
    }

    fn from_code(code: u8) -> Option<Life> {
        Some(match code {
            0 => Life::InReset,
            1 => Life::Reset,
            2 => Life::Idle,
            3 => Life::Discovery,
            _ => return None,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    life: Life,
    /// Ticks left before the power-on `CORE_RESET_NTF`.
    boot: Option<u64>,
    /// Packets waiting to be read, and how much of the first has been.
    out: VecDeque<Vec<u8>>,
    read: usize,
    /// The transfer in progress is a read of the first packet.
    reading: bool,
    /// The write transfer in progress.
    cmd: Option<Vec<u8>>,
    /// `CORE_SET_CONFIG_CMD`'s parameters, by identifier.
    config: BTreeMap<u8, Vec<u8>>,
    /// `RF_DISCOVER_MAP_CMD`'s mappings: (protocol, mode, interface).
    map: Vec<(u8, u8, u8)>,
    /// `RF_DISCOVER_CMD`'s configurations: (technology and mode, frequency).
    discover: Vec<(u8, u8)>,
    answered: u32,
    unanswered: u32,
    last_unanswered: Vec<u8>,
    stray_reads: u32,
}

/// An NCI control packet.
fn packet(mt: u8, gid: u8, oid: u8, payload: &[u8]) -> Vec<u8> {
    let mut p = vec![mt | gid, oid, payload.len() as u8];
    p.extend_from_slice(payload);
    p
}

/// `CORE_RESET_NTF` (NCI 2.0 §4.1): the trigger, the configuration status
/// (0 kept, 1 reset), NCI version 2.0, the manufacturer (`0x02`,
/// STMicroelectronics) and its information.
fn reset_ntf(trigger: u8, config_reset: bool, info: &[u8]) -> Vec<u8> {
    let mut p = vec![
        trigger,
        u8::from(config_reset),
        0x20,
        0x02,
        info.len() as u8,
    ];
    p.extend_from_slice(info);
    packet(MT_NTF, GID_CORE, 0x00, &p)
}

impl State {
    /// The state power or a reset pulse leaves: held, or starting.
    fn fresh(released: bool, boot_ticks: u64) -> State {
        State {
            life: if released { Life::Reset } else { Life::InReset },
            boot: released.then_some(boot_ticks),
            out: VecDeque::new(),
            read: 0,
            reading: false,
            cmd: None,
            config: BTreeMap::new(),
            map: Vec::new(),
            discover: Vec::new(),
            answered: 0,
            unanswered: 0,
            last_unanswered: Vec::new(),
            stray_reads: 0,
        }
    }

    /// A whole write transfer: one command, or something not understood.
    /// Returns the packets it is answered with.
    fn command(&mut self, cmd: &[u8], info: &[u8]) -> Option<Vec<Vec<u8>>> {
        // A command, unsegmented, whose length is the transfer's.
        if cmd.len() < 3 || cmd.len() != 3 + cmd[2] as usize || cmd[0] & 0xf0 != MT_CMD {
            return None;
        }
        let (gid, oid, p) = (cmd[0] & 0x0f, cmd[1] & 0x3f, &cmd[3..]);
        let rsp = |payload: &[u8]| packet(MT_RSP, gid, oid, payload);
        let out = match (self.life, gid, oid) {
            // CORE_RESET_CMD: 0 keeps the configuration, 1 resets it.
            (Life::Reset | Life::Idle | Life::Discovery, GID_CORE, 0x00)
                if matches!(p, [0 | 1]) =>
            {
                let config_reset = p[0] == 1;
                if config_reset {
                    self.config.clear();
                }
                self.map.clear();
                self.discover.clear();
                self.life = Life::Reset;
                vec![
                    rsp(&[STATUS_OK]),
                    reset_ntf(TRIGGER_COMMAND, config_reset, info),
                ]
            }
            // CORE_INIT_CMD (NCI 2.0: two octets of feature enables).
            (Life::Reset, GID_CORE, 0x01) if p.len() == 2 => {
                self.life = Life::Idle;
                #[rustfmt::skip]
                let init = [
                    STATUS_OK,
                    0, 0, 0, 0, // NFCC features: not established
                    1,          // logical connections
                    0, 0,       // routing table size
                    0xff,       // control packet payload size
                    0xff,       // data packet payload size of the static HCI connection
                    0,          // its credits: given by the notification that follows
                    0, 0,       // NFC-V RF frame size
                    3,          // RF interfaces, each with no extension:
                    0x01, 0,    // Frame RF
                    0x02, 0,    // ISO-DEP
                    0x03, 0,    // NFC-DEP
                ];
                // One connection (1, the static HCI connection), one credit.
                vec![rsp(&init), packet(MT_NTF, GID_CORE, 0x06, &[1, 0x01, 1])]
            }
            // CORE_SET_CONFIG_CMD: a count, then (id, length, value) each.
            (Life::Idle, GID_CORE, 0x02) => {
                let mut params = Vec::new();
                let mut rest = p.get(1..)?;
                for _ in 0..*p.first()? {
                    let (&id, &len) = (rest.first()?, rest.get(1)?);
                    let value = rest.get(2..2 + len as usize)?;
                    params.push((id, value.to_vec()));
                    rest = &rest[2 + len as usize..];
                }
                if !rest.is_empty() {
                    return None;
                }
                self.config.extend(params);
                // The status, and no parameter refused.
                vec![rsp(&[STATUS_OK, 0])]
            }
            // RF_DISCOVER_MAP_CMD: a count, then (protocol, mode, interface).
            (Life::Idle, GID_RF, 0x00) if p.len() == 1 + 3 * usize::from(*p.first()?) => {
                self.map = p[1..].chunks(3).map(|m| (m[0], m[1], m[2])).collect();
                vec![rsp(&[STATUS_OK])]
            }
            // RF_DISCOVER_CMD: a count, then (technology and mode, frequency).
            (Life::Idle, GID_RF, 0x03) if p.len() == 1 + 2 * usize::from(*p.first()?) => {
                self.discover = p[1..].chunks(2).map(|c| (c[0], c[1])).collect();
                self.life = Life::Discovery;
                vec![rsp(&[STATUS_OK])]
            }
            // RF_DEACTIVATE_CMD, to idle: out of discovery there is no
            // notification (NCI 2.0 §7.3.1).
            (Life::Discovery, GID_RF, 0x06) if p == [0] => {
                self.life = Life::Idle;
                self.discover.clear();
                vec![rsp(&[STATUS_OK])]
            }
            _ => return None,
        };
        self.answered = self.answered.saturating_add(1);
        Some(out)
    }

    /// The write transfer is over: answer it, or record that it was not.
    fn end_write(&mut self, info: &[u8]) {
        let Some(cmd) = self.cmd.take() else { return };
        // Room for the two packets the longest answer has.
        let answer = if self.out.len() + 2 > MAX_PENDING {
            None
        } else {
            self.command(&cmd, info)
        };
        match answer {
            Some(out) => self.out.extend(out),
            None => {
                self.unanswered = self.unanswered.saturating_add(1);
                self.last_unanswered = cmd;
            }
        }
    }
}

struct Target {
    address: u8,
    boot_ticks: u64,
    /// The manufacturer-specific information of `CORE_RESET_NTF`.
    info: Vec<u8>,
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    /// A snapshot is being loaded: what passes over `reset` is not the saved
    /// machine's yet, and is not acted on.
    loading: Mutex<bool>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "st.st21nfc@{:#x}", self.address)
    }
}

impl Target {
    /// Put `irq` where the state says. Never called with the state lock held.
    fn drive(&self) {
        let waiting = !self.state.lock().out.is_empty();
        // Bind first: the guard must be gone before the wire reaches its sink.
        let out = self.irq.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(!waiting));
        }
    }

    /// The level on `reset`: low holds the controller, a rising edge starts
    /// it. A level it already has changes nothing.
    fn set_reset(&self, high: bool) {
        if *self.loading.lock() {
            return;
        }
        {
            let mut s = self.state.lock();
            if high == (s.life != Life::InReset) {
                return;
            }
            *s = State::fresh(high, self.boot_ticks);
        }
        self.drive();
    }

    /// `ticks` of the device clock pass.
    fn advance(&self, ticks: u64) {
        {
            let mut s = self.state.lock();
            let Some(left) = s.boot else { return };
            if left > ticks {
                s.boot = Some(left - ticks);
                return;
            }
            s.boot = None;
            // Power on: the configuration is the default one.
            let ntf = reset_ntf(TRIGGER_POWER_ON, true, &self.info);
            s.out.push_back(ntf);
        }
        self.drive();
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        let ack = {
            let mut s = self.state.lock();
            if s.life == Life::InReset || s.boot.is_some() {
                return Ack::Nack;
            }
            // A repeated start ends the write before it.
            s.end_write(&self.info);
            match dir {
                Direction::Write => {
                    s.cmd = Some(Vec::new());
                    s.reading = false;
                    Ack::Ack
                }
                Direction::Read => {
                    s.reading = !s.out.is_empty();
                    if s.reading {
                        Ack::Ack
                    } else {
                        s.stray_reads = s.stray_reads.saturating_add(1);
                        Ack::Nack
                    }
                }
            }
        };
        self.drive();
        ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut s = self.state.lock();
        match &mut s.cmd {
            Some(cmd) if cmd.len() < MAX_PACKET => {
                cmd.push(byte);
                Ack::Ack
            }
            _ => Ack::Nack,
        }
    }

    fn read(&self) -> u8 {
        self.peek()
    }

    fn read_ack(&self, _ack: Ack) {
        {
            let mut s = self.state.lock();
            if !s.reading {
                return;
            }
            s.read += 1;
            if s.out.front().is_some_and(|p| s.read >= p.len()) {
                s.out.pop_front();
                s.read = 0;
                s.reading = false;
            }
        }
        self.drive();
    }

    fn stop(&self) {
        {
            let mut s = self.state.lock();
            s.reading = false;
            s.end_write(&self.info);
        }
        self.drive();
    }

    fn peek(&self) -> u8 {
        let s = self.state.lock();
        match s.out.front() {
            Some(p) if s.reading => p.get(s.read).copied().unwrap_or(0xff),
            _ => 0xff,
        }
    }
}

/// The `reset` input.
struct ResetSink {
    target: Arc<Target>,
}

impl fmt::Debug for ResetSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ResetSink").finish_non_exhaustive()
    }
}

impl WireSink for ResetSink {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.target.set_reset(level.is_high());
    }
}

/// Hex digits, with optional spaces, as octets.
fn parse_info(text: &str) -> Result<Vec<u8>> {
    let bad = |why: &str| Error::Property(alloc::format!("st.st21nfc `manufacturer-info`: {why}."));
    let mut digits = text
        .chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| c.to_digit(16));
    let mut out = Vec::new();
    while let Some(hi) = digits.next() {
        let lo = digits
            .next()
            .ok_or_else(|| bad("an odd number of hex digits"))?;
        match (hi, lo) {
            (Some(hi), Some(lo)) => out.push((hi << 4 | lo) as u8),
            _ => return Err(bad("not hex digits")),
        }
    }
    if out.len() > 255 - RESET_NTF_FIXED {
        return Err(bad("longer than a CORE_RESET_NTF can carry (250 octets)"));
    }
    Ok(out)
}

/// The NFC controller.
#[derive(Debug)]
pub struct St21Nfc {
    target: Arc<Target>,
    bus: Option<Arc<I2cBus>>,
    /// The `reset` pin, kept alive here because a net refers to its sinks
    /// weakly.
    reset_pin: Mutex<Option<Arc<ResetSink>>>,
}

impl St21Nfc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property.
    pub fn new(props: &Props) -> Result<St21Nfc> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let boot_ticks: u64 = r.or("boot-ticks", DEFAULT_BOOT_TICKS)?;
        let info = match r.optional_str("manufacturer-info")? {
            Some(text) => parse_info(text)?,
            None => vec![0; DEFAULT_INFO_LEN],
        };
        r.finish()?;
        let bus = buses::attach(props, bus)?;
        Ok(St21Nfc::with_bus(Some(bus), address, boot_ticks, info))
    }

    /// One answering `address` on `bus`, with `reset` unwired: it starts by
    /// itself, and sends its `CORE_RESET_NTF` after `boot_ticks`.
    ///
    /// # Panics
    ///
    /// If `info` is longer than a `CORE_RESET_NTF` can carry (250 octets).
    #[must_use]
    pub fn with_bus(
        bus: Option<Arc<I2cBus>>,
        address: u8,
        boot_ticks: u64,
        info: Vec<u8>,
    ) -> St21Nfc {
        assert!(info.len() <= 255 - RESET_NTF_FIXED);
        St21Nfc {
            target: Arc::new(Target {
                address,
                boot_ticks,
                info,
                state: Mutex::with_rank(LockRank::DEVICE, State::fresh(true, boot_ticks)),
                irq: Mutex::with_rank(LockRank::LEAF, None),
                loading: Mutex::with_rank(LockRank::LEAF, false),
            }),
            bus,
            reset_pin: Mutex::with_rank(LockRank::LEAF, None),
        }
    }

    /// The bus-facing side.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.target) as Arc<dyn I2cSlave>
    }

    /// Where the controller is.
    #[must_use]
    pub fn life(&self) -> Life {
        self.target.state.lock().life
    }

    /// Whether `irq` is asserted (low): a packet waits.
    #[must_use]
    pub fn interrupting(&self) -> bool {
        !self.target.state.lock().out.is_empty()
    }

    /// A configuration parameter as the host set it.
    #[must_use]
    pub fn config(&self, id: u8) -> Option<Vec<u8>> {
        self.target.state.lock().config.get(&id).cloned()
    }

    /// The protocol mappings the host gave: (protocol, mode, interface).
    #[must_use]
    pub fn mappings(&self) -> Vec<(u8, u8, u8)> {
        self.target.state.lock().map.clone()
    }

    /// The discovery the host started: (technology and mode, frequency).
    #[must_use]
    pub fn discovery(&self) -> Vec<(u8, u8)> {
        self.target.state.lock().discover.clone()
    }

    /// Commands answered since the controller left reset.
    #[must_use]
    pub fn answered(&self) -> u32 {
        self.target.state.lock().answered
    }

    /// Writes the controller did not answer since it left reset.
    #[must_use]
    pub fn unanswered(&self) -> u32 {
        self.target.state.lock().unanswered
    }

    /// The last write the controller did not answer, whole.
    #[must_use]
    pub fn last_unanswered(&self) -> Vec<u8> {
        self.target.state.lock().last_unanswered.clone()
    }

    /// Reads the host made with no packet waiting.
    #[must_use]
    pub fn stray_reads(&self) -> u32 {
        self.target.state.lock().stray_reads
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an ST21NFC/ST54-family NFC controller on I2C: NCI 2.0 bring-up, nothing in the field",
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
            summary: "its seven-bit address (default 0x08)",
        },
        PropertySpec {
            name: "boot-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "device-clock ticks from reset released to CORE_RESET_NTF (default 5)",
        },
        PropertySpec {
            name: "manufacturer-info",
            kind: ValueKind::Str,
            required: false,
            summary: "CORE_RESET_NTF's manufacturer-specific octets, in hex (default 26 zero octets)",
        },
    ],
    construct: |props| Ok(Box::new(St21Nfc::new(props)?)),
};

impl Device for St21Nfc {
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
            // `reset` is a wire and keeps its level: held stays held, and a
            // released controller starts over.
            let mut s = self.target.state.lock();
            let released = s.life != Life::InReset;
            *s = State::fresh(released, self.target.boot_ticks);
        }
        self.target.drive();
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        if port != RESET_PIN {
            return None;
        }
        // A wired pin starts where a fresh net does, low, and its driver
        // releases it.
        *self.target.state.lock() = State::fresh(false, self.target.boot_ticks);
        let sink = Arc::new(ResetSink {
            target: Arc::clone(&self.target),
        });
        *self.reset_pin.lock() = Some(Arc::clone(&sink));
        Some(SinkPin {
            sink: sink as Arc<dyn WireSink>,
            line: 0,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from(
                    "the NFC controller drives one pin, `irq`; `reset` is an input",
                ),
            });
        }
        *self.target.irq.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.target.drive();
    }

    fn is_runnable(&self) -> bool {
        // To count the start-up delay on its clock.
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.target.advance(budget.ticks);
        Consumed::new(budget.ticks)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.target.state.lock().clone();
        w.write_u8(s.life.code())?;
        w.write_bool(s.boot.is_some())?;
        w.write_u64(s.boot.unwrap_or(0))?;
        w.write_seq_len(s.out.len() as u64)?;
        for p in &s.out {
            w.write_bytes(p)?;
        }
        w.write_u32(s.read as u32)?;
        w.write_bool(s.reading)?;
        w.write_bool(s.cmd.is_some())?;
        w.write_bytes(s.cmd.as_deref().unwrap_or(&[]))?;
        w.write_seq_len(s.config.len() as u64)?;
        for (&id, value) in &s.config {
            w.write_u8(id)?;
            w.write_bytes(value)?;
        }
        w.write_seq_len(s.map.len() as u64)?;
        for &(protocol, mode, interface) in &s.map {
            w.write_all(&[protocol, mode, interface])?;
        }
        w.write_seq_len(s.discover.len() as u64)?;
        for &(tech, frequency) in &s.discover {
            w.write_all(&[tech, frequency])?;
        }
        w.write_u32(s.answered)?;
        w.write_u32(s.unanswered)?;
        w.write_bytes(&s.last_unanswered)?;
        w.write_u32(s.stray_reads)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bad = |what: &str| Error::State(alloc::format!("an ST21NFC snapshot with {what}"));
        let mut s = State::fresh(false, 0);
        s.life = Life::from_code(r.read_u8()?).ok_or_else(|| bad("an unknown state"))?;
        let booting = r.read_bool()?;
        let left = r.read_u64()?;
        s.boot = booting.then_some(left);
        let n = r.read_seq_len(8)? as usize;
        if n > MAX_PENDING {
            return Err(bad("too many waiting packets"));
        }
        for _ in 0..n {
            let p = r.read_bytes()?;
            if p.len() < 3 || p.len() > MAX_PACKET {
                return Err(bad("a waiting packet of an impossible length"));
            }
            s.out.push_back(p.to_vec());
        }
        s.read = r.read_u32()? as usize;
        if s.read >= s.out.front().map_or(1, Vec::len) {
            return Err(bad("a read position past its packet"));
        }
        s.reading = r.read_bool()?;
        let writing = r.read_bool()?;
        let cmd = r.read_bytes()?;
        if cmd.len() > MAX_PACKET {
            return Err(bad("a command longer than a packet"));
        }
        s.cmd = writing.then(|| cmd.to_vec());
        for _ in 0..r.read_seq_len(9)? {
            let id = r.read_u8()?;
            s.config.insert(id, r.read_bytes()?.to_vec());
        }
        for _ in 0..r.read_seq_len(3)? {
            s.map.push((r.read_u8()?, r.read_u8()?, r.read_u8()?));
        }
        for _ in 0..r.read_seq_len(2)? {
            s.discover.push((r.read_u8()?, r.read_u8()?));
        }
        s.answered = r.read_u32()?;
        s.unanswered = r.read_u32()?;
        s.last_unanswered = r.read_bytes()?.to_vec();
        s.stray_reads = r.read_u32()?;
        // Until the whole machine is back, `reset` may carry a level that is
        // neither the old machine's nor the saved one's.
        *self.target.loading.lock() = true;
        *self.target.state.lock() = s;
        self.target.drive();
        Ok(())
    }

    fn after_load(&self) {
        *self.target.loading.lock() = false;
    }
}

impl Instance for St21Nfc {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(St21Nfc::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("boot-ticks", ValueKind::Uint))
        .prop(PropSchema::new("manufacturer-info", ValueKind::Str))
        .port(IRQ_PIN, PortDir::Out)
        .port(RESET_PIN, PortDir::In)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    const A: Address = Address::Seven(DEFAULT_ADDRESS);

    fn dev() -> St21Nfc {
        St21Nfc::with_bus(
            None,
            DEFAULT_ADDRESS,
            DEFAULT_BOOT_TICKS,
            vec![0; DEFAULT_INFO_LEN],
        )
    }

    /// One whose start-up is over and whose power-on notification was read.
    fn started() -> St21Nfc {
        let d = dev();
        d.target.advance(DEFAULT_BOOT_TICKS);
        assert_eq!(packet_in(&d)[3], TRIGGER_POWER_ON);
        d
    }

    /// One I2C write. Whether every octet was taken.
    fn write(d: &St21Nfc, bytes: &[u8]) -> bool {
        let t = &d.target;
        if t.address(A, Direction::Write) == Ack::Nack {
            return false;
        }
        let ok = bytes.iter().all(|&b| t.write(b) == Ack::Ack);
        t.stop();
        ok
    }

    /// One I2C read of `n` octets.
    fn read(d: &St21Nfc, n: usize) -> Option<Vec<u8>> {
        let t = &d.target;
        if t.address(A, Direction::Read) == Ack::Nack {
            return None;
        }
        let mut out = Vec::new();
        for i in 0..n {
            out.push(t.read());
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
        }
        t.stop();
        Some(out)
    }

    /// A packet as a host reads it: the header, then the payload.
    fn packet_in(d: &St21Nfc) -> Vec<u8> {
        assert!(d.interrupting(), "no packet waiting");
        let mut p = read(d, 3).expect("the header");
        if p[2] != 0 {
            p.extend(read(d, p[2] as usize).expect("the payload"));
        }
        p
    }

    /// Up to initialised and idle.
    fn initialised() -> St21Nfc {
        let d = started();
        assert!(write(&d, &[0x20, 0x00, 0x01, 0x01]));
        packet_in(&d);
        packet_in(&d);
        assert!(write(&d, &[0x20, 0x01, 0x02, 0x00, 0x00]));
        packet_in(&d);
        packet_in(&d);
        assert_eq!(d.life(), Life::Idle);
        d
    }

    /// A copy: two device locks are never held at once.
    fn state_of(d: &St21Nfc) -> State {
        d.target.state.lock().clone()
    }

    fn reset_pin(d: &St21Nfc) -> Arc<dyn WireSink> {
        d.sink(RESET_PIN, &[]).expect("the reset input").sink
    }

    fn save(d: &St21Nfc) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("nfc", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("nfc", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    }

    fn load(d: &St21Nfc, bytes: &[u8]) {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("nfc", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        d.load(&mut chunk.reader()).unwrap();
    }

    #[test]
    fn held_in_reset_it_is_off_the_bus_and_released_it_notifies_its_reset() {
        let d = dev();
        let pin = reset_pin(&d);
        assert_eq!(d.life(), Life::InReset, "a wired pin starts low");
        assert!(!d.interrupting());
        assert!(!write(&d, &[0x20, 0x00, 0x01, 0x01]) && read(&d, 3).is_none());
        d.target.advance(1000);
        assert!(!d.interrupting(), "nothing starts while it is held");
        pin.set_level(WireId(1), 0, Level::High);
        d.target.advance(DEFAULT_BOOT_TICKS - 1);
        assert!(!d.interrupting() && read(&d, 3).is_none(), "still starting");
        d.target.advance(1);
        assert!(d.interrupting());
        let ntf = packet_in(&d);
        // Notification, CORE, RESET; power on, configuration reset, NCI 2.0,
        // STMicroelectronics, 26 octets.
        assert_eq!(ntf[..8], [0x60, 0x00, 31, 0x01, 0x01, 0x20, 0x02, 26]);
        assert_eq!(ntf.len(), 34);
        assert!(
            !d.interrupting(),
            "the line goes back up with the last octet"
        );
        // A pulse on the pin starts it over.
        pin.set_level(WireId(1), 0, Level::Low);
        assert_eq!(d.life(), Life::InReset);
        pin.set_level(WireId(1), 0, Level::High);
        pin.set_level(WireId(1), 0, Level::High);
        d.target.advance(DEFAULT_BOOT_TICKS);
        assert_eq!(packet_in(&d)[3], TRIGGER_POWER_ON);
    }

    #[test]
    fn an_unwired_reset_pin_is_released() {
        let d = dev();
        assert_eq!(d.life(), Life::Reset);
        d.run(Budget::of(DEFAULT_BOOT_TICKS));
        assert_eq!(packet_in(&d)[..4], [0x60, 0x00, 31, 0x01]);
    }

    #[test]
    fn the_bring_up_sequence_of_a_host_driver() {
        let d = started();
        // CORE_RESET_CMD, reset configuration: the response, then the
        // notification with the command as its trigger.
        assert!(write(&d, &[0x20, 0x00, 0x01, 0x01]));
        assert_eq!(packet_in(&d), [0x40, 0x00, 0x01, 0x00]);
        assert!(d.interrupting(), "a second packet waits");
        assert_eq!(packet_in(&d)[..5], [0x60, 0x00, 31, 0x02, 0x01]);
        // CORE_INIT_CMD: the response, then a credit.
        assert!(write(&d, &[0x20, 0x01, 0x02, 0x00, 0x00]));
        let init = packet_in(&d);
        assert_eq!(init[..4], [0x40, 0x01, 20, 0x00]);
        assert_eq!(init[16..], [3, 1, 0, 2, 0, 3, 0], "Frame, ISO-DEP, NFC-DEP");
        assert_eq!(packet_in(&d), [0x60, 0x06, 0x03, 0x01, 0x01, 0x01]);
        assert_eq!(d.life(), Life::Idle);
        // CORE_SET_CONFIG_CMD: one parameter.
        assert!(write(&d, &[0x20, 0x02, 0x04, 0x01, 0x85, 0x01, 0x01]));
        assert_eq!(packet_in(&d), [0x40, 0x02, 0x02, 0x00, 0x00]);
        assert_eq!(d.config(0x85), Some(vec![1]));
        // RF_DISCOVER_MAP_CMD: ISO-DEP and NFC-DEP, listening.
        assert!(write(
            &d,
            &[0x21, 0x00, 0x07, 0x02, 0x04, 0x02, 0x02, 0x05, 0x02, 0x03]
        ));
        assert_eq!(packet_in(&d), [0x41, 0x00, 0x01, 0x00]);
        assert_eq!(d.mappings(), [(4, 2, 2), (5, 2, 3)]);
        // RF_DISCOVER_CMD: listen for NFC-A and NFC-B.
        assert!(write(&d, &[0x21, 0x03, 0x05, 0x02, 0x80, 0x01, 0x81, 0x01]));
        assert_eq!(packet_in(&d), [0x41, 0x03, 0x01, 0x00]);
        assert_eq!(d.life(), Life::Discovery);
        assert_eq!(d.discovery(), [(0x80, 1), (0x81, 1)]);
        // Nothing comes: there is no field.
        d.target.advance(10_000_000);
        assert!(!d.interrupting());
        assert_eq!((d.answered(), d.unanswered(), d.stray_reads()), (5, 0, 0));
        // RF_DEACTIVATE_CMD to idle, and a reset from there.
        assert!(write(&d, &[0x21, 0x06, 0x01, 0x00]));
        assert_eq!(packet_in(&d), [0x41, 0x06, 0x01, 0x00]);
        assert_eq!((d.life(), d.discovery()), (Life::Idle, vec![]));
        assert!(write(&d, &[0x20, 0x00, 0x01, 0x00]));
        assert_eq!(packet_in(&d), [0x40, 0x00, 0x01, 0x00]);
        assert_eq!(packet_in(&d)[3..5], [0x02, 0x00], "configuration kept");
        assert_eq!((d.life(), d.config(0x85)), (Life::Reset, Some(vec![1])));
        // Resetting the configuration forgets it.
        assert!(write(&d, &[0x20, 0x00, 0x01, 0x01]));
        assert_eq!(d.config(0x85), None);
    }

    #[test]
    fn what_it_does_not_understand_is_not_answered() {
        let d = started();
        // Out of order: discovery before initialisation.
        assert!(write(&d, &[0x21, 0x03, 0x03, 0x01, 0x00, 0x01]));
        // A length that is not the transfer's.
        assert!(write(&d, &[0x20, 0x00, 0x02, 0x01]));
        // A vendor command.
        assert!(write(&d, &[0x2f, 0x02, 0x00]));
        assert_eq!(d.last_unanswered(), [0x2f, 0x02, 0x00]);
        // A data packet.
        assert!(write(&d, &[0x00, 0x00, 0x01, 0xaa]));
        // A segmented command.
        assert!(write(&d, &[0x30, 0x00, 0x01, 0x01]));
        assert!(!d.interrupting(), "no response");
        assert_eq!((d.answered(), d.unanswered()), (0, 5));
        // A read with nothing waiting is not acknowledged.
        assert_eq!((read(&d, 3), d.stray_reads()), (None, 1));
        // An over-long write is refused from the first octet too many.
        let long = vec![0x20; MAX_PACKET + 1];
        assert!(!write(&d, &long));
    }

    #[test]
    fn configuration_parameters_are_storage() {
        let d = initialised();
        // Two parameters, one of them empty; then one of them again.
        assert!(write(
            &d,
            &[0x20, 0x02, 0x07, 0x02, 0x00, 0x02, 0x34, 0x12, 0xa0, 0x00]
        ));
        assert_eq!(packet_in(&d), [0x40, 0x02, 0x02, 0x00, 0x00]);
        assert_eq!(d.config(0x00), Some(vec![0x34, 0x12]));
        assert_eq!(d.config(0xa0), Some(vec![]));
        assert!(write(&d, &[0x20, 0x02, 0x04, 0x01, 0x00, 0x01, 0x07]));
        packet_in(&d);
        assert_eq!(d.config(0x00), Some(vec![0x07]));
        // One whose parameters do not add up changes nothing.
        assert!(write(&d, &[0x20, 0x02, 0x04, 0x02, 0x00, 0x01, 0x09]));
        assert!(!d.interrupting());
        assert_eq!((d.config(0x00), d.unanswered()), (Some(vec![0x07]), 1));
    }

    #[test]
    fn a_repeated_start_ends_the_command_and_the_answer_is_read_in_the_same_transfer() {
        let d = started();
        let t = &d.target;
        assert_eq!(t.address(A, Direction::Write), Ack::Ack);
        for b in [0x20, 0x00, 0x01, 0x00] {
            assert_eq!(t.write(b), Ack::Ack);
        }
        assert_eq!(t.address(A, Direction::Read), Ack::Ack);
        assert_eq!(t.read(), 0x40);
        t.stop();
        assert_eq!(d.answered(), 1);
    }

    #[test]
    fn a_peek_does_not_take_the_octet() {
        let d = dev();
        d.target.advance(DEFAULT_BOOT_TICKS);
        let t = &d.target;
        assert_eq!(t.peek(), 0xff, "no read in progress");
        assert_eq!(t.address(A, Direction::Read), Ack::Ack);
        assert_eq!((t.peek(), t.peek(), t.read()), (0x60, 0x60, 0x60));
        t.read_ack(Ack::Ack);
        assert_eq!(t.peek(), 0x00);
    }

    #[test]
    fn a_host_that_does_not_read_gets_no_more_answers() {
        let d = started();
        // Each reset is answered with two packets.
        for _ in 0..MAX_PENDING / 2 {
            assert!(write(&d, &[0x20, 0x00, 0x01, 0x00]));
        }
        assert_eq!((d.answered(), d.unanswered()), (8, 0));
        assert!(write(&d, &[0x20, 0x00, 0x01, 0x00]));
        assert_eq!((d.answered(), d.unanswered()), (8, 1));
        for _ in 0..MAX_PENDING {
            packet_in(&d);
        }
        assert!(!d.interrupting());
    }

    #[test]
    fn a_machine_reset_starts_it_over_and_leaves_a_held_one_held() {
        let d = initialised();
        d.reset(ResetKind::Cold);
        assert_eq!((d.life(), d.answered()), (Life::Reset, 0));
        assert!(read(&d, 3).is_none(), "starting again");
        d.target.advance(DEFAULT_BOOT_TICKS);
        assert_eq!(packet_in(&d)[3], TRIGGER_POWER_ON);
        let pin = reset_pin(&d);
        pin.set_level(WireId(1), 0, Level::Low);
        d.reset(ResetKind::Warm);
        assert_eq!(d.life(), Life::InReset);
    }

    #[test]
    fn the_manufacturer_information_is_a_property() {
        assert_eq!(parse_info("01 02 aB").unwrap(), [0x01, 0x02, 0xab]);
        assert_eq!(parse_info("").unwrap(), []);
        assert!(parse_info("012").is_err(), "half an octet");
        assert!(parse_info("zz").is_err());
        assert!(parse_info(&"00".repeat(251)).is_err(), "too long");
        let d = St21Nfc::with_bus(None, DEFAULT_ADDRESS, 0, vec![0xde, 0xad]);
        d.target.advance(0);
        assert_eq!(
            packet_in(&d),
            [0x60, 0x00, 7, 0x01, 0x01, 0x20, 0x02, 2, 0xde, 0xad]
        );
    }

    #[test]
    fn only_irq_is_driven() {
        let d = dev();
        assert!(d.sink(IRQ_PIN, &[]).is_none());
        assert!(d.sink("other", &[]).is_none());
        assert_eq!(d.life(), Life::Reset, "asking for no pin held nothing");
    }

    #[test]
    fn a_snapshot_round_trips() {
        // Mid-life: discovery running, a parameter set, a response half
        // read, an unanswered command, a stray read, a write in progress.
        let d = initialised();
        assert!(write(&d, &[0x20, 0x02, 0x04, 0x01, 0x85, 0x01, 0x01]));
        packet_in(&d);
        assert!(write(&d, &[0x21, 0x00, 0x04, 0x01, 0x04, 0x02, 0x02]));
        packet_in(&d);
        assert!(read(&d, 1).is_none());
        assert!(write(&d, &[0x2f, 0x02, 0x00]));
        assert!(write(&d, &[0x21, 0x03, 0x03, 0x01, 0x80, 0x01]));
        assert_eq!(read(&d, 3).unwrap(), [0x41, 0x03, 0x01]);
        assert_eq!(d.target.address(A, Direction::Write), Ack::Ack);
        d.target.write(0x21);
        let bytes = save(&d);
        let back = dev();
        load(&back, &bytes);
        back.after_load();
        assert_eq!(state_of(&back), state_of(&d));
        assert_eq!(save(&back), bytes);
        assert!(back.interrupting());
        assert_eq!(read(&back, 1).unwrap(), [0x00], "the rest of the response");

        // And while starting.
        let d = dev();
        d.target.advance(2);
        let bytes = save(&d);
        let back = started();
        load(&back, &bytes);
        back.after_load();
        assert_eq!(state_of(&back), state_of(&d));
        assert_eq!(save(&back), bytes);
        back.target.advance(DEFAULT_BOOT_TICKS - 2);
        assert!(back.interrupting());
    }

    #[test]
    fn levels_that_pass_over_reset_during_a_load_are_not_acted_on() {
        let d = initialised();
        let bytes = save(&d);
        let back = dev();
        let pin = reset_pin(&back);
        load(&back, &bytes);
        pin.set_level(WireId(1), 0, Level::Low);
        pin.set_level(WireId(1), 0, Level::High);
        back.after_load();
        assert_eq!(state_of(&back), state_of(&d));
        pin.set_level(WireId(1), 0, Level::Low);
        assert_eq!(back.life(), Life::InReset, "and acted on again after");
    }

    #[test]
    fn a_corrupt_snapshot_is_refused() {
        let d = started();
        let mut s = d.target.state.lock().clone();
        s.read = 7;
        *d.target.state.lock() = s;
        let bytes = save(&d);
        let back = dev();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("nfc", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        assert!(back.load(&mut chunk.reader()).is_err());
        assert_eq!(back.life(), Life::Reset, "and nothing was changed");
    }
}
