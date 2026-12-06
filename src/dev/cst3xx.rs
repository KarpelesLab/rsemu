//! `hynitron.cst3xx`: a Hynitron CST3xx-class (CST328) five-point capacitive
//! touch controller on I²C.
//!
//! A host addresses it at seven-bit `0x1A` (the datasheet's `0x34`/`0x35`)
//! with **16-bit register addresses**, high byte first, reads a touch report
//! from `0xD000`, switches it between working modes by writing a bare
//! command address, and is told a report is waiting by an edge on `IRQ`.
//!
//! # Registers
//!
//! The first two bytes of a write set the register pointer, high byte first;
//! every byte read after it moves the pointer on by one, so a seven-byte read
//! from `0xD000` returns the first finger, the finger count and the check byte
//! (datasheet §12). A read starting a fresh transaction continues from where
//! the pointer stands. A write of a single byte leaves the pointer at that
//! byte followed by `0x00`.
//!
//! **Normal mode** (`ENUM_MODE_NORMAL`, the mode after power-on and reset):
//!
//! | Address | Here |
//! | --- | --- |
//! | `0xD000` | finger 1: ID in bits 7:4, status in bits 3:0 — `0x06` touch, `0x00` lift |
//! | `0xD001`/`0xD002` | finger 1's X and Y, bits 11:4 |
//! | `0xD003` | finger 1's X bits 3:0 in bits 7:4, Y bits 3:0 in bits 3:0 |
//! | `0xD004` | finger 1's pressure: the `pressure` property while touching, 0 on a lift |
//! | `0xD005` | bit 7 the key report flag (always 0), bits 3:0 how many fingers the report holds |
//! | `0xD006` | fixed `0xAB` |
//! | `0xD007`–`0xD01A` | fingers 2-5, five bytes each, laid out as finger 1 |
//! | other | `0x00` |
//!
//! **Debug-info mode** (`ENUM_MODE_DEBUG_INFO`), four-byte registers with
//! `BYTE0` at the lowest address:
//!
//! | Address | `BYTE3` | `BYTE2` | `BYTE1` | `BYTE0` |
//! | --- | --- | --- | --- | --- |
//! | `0xD1F4` | `KEY_NUM` (0) | `TP_NRX` (`rx-channels`) | — | `TP_NTX` (`tx-channels`) |
//! | `0xD1F8` | `TP_RESY` (`height`) | | `TP_RESX` (`width`) | |
//! | `0xD1FC` | `0xCA` | `0xCA` | `BOOT_TIMER` (0) | |
//! | `0xD204` | `IC_TYPE` (`ic-type`) | | `PROJECT_ID` (`project-id`) | |
//! | `0xD208` | `FW_MAJOR` | `FW_MINOR` | `FW_BUILD` | |
//! | `0xD20C` | `checksum_H` | | `checksum_L` | |
//!
//! `firmware-version` is the `0xD208` word (`FW_MAJOR << 24 | FW_MINOR << 16
//! | FW_BUILD`) and `firmware-checksum` the `0xD20C` one.
//!
//! In any mode other than normal the report reads `0x00`, and outside
//! debug-info mode so do the information registers: the datasheet has the
//! touch data valid only in normal mode, and the version registers under
//! debug-info mode.
//!
//! **Commands** are a write of a register address alone, `0xD1` then the
//! command (datasheet §12, "Mode command register"); the model acts on the
//! address as soon as its second byte arrives:
//!
//! | Command | Here |
//! | --- | --- |
//! | `0xD101` | debug-info mode |
//! | `0xD102` | system reset: normal mode, nothing reported, awake |
//! | `0xD104` | recalibration: nothing to do |
//! | `0xD105` | deep sleep: no more scans until a reset |
//! | `0xD108`, `0xD10A`–`0xD10D`, `0xD119` | the debug and factory modes: the report reads zero |
//! | `0xD109` | normal mode |
//!
//! # Reports
//!
//! While a finger is down, and for two more scans after the last one comes up,
//! the part scans every `report-ms` milliseconds. A scan rewrites the report:
//! each finger that is down, in ID order, with status `0x06`, and each one
//! that has come up since the last scan once more, at the place it left, with
//! status `0x00`; `0xD005` counts both. The scan after a lift report finds
//! nothing and empties the report (`0xD005` = 0). A single tap therefore reads
//! one touch record, then one lift record, then an empty report. The host
//! does not acknowledge a report; a poller simply sees the latest scan.
//!
//! A press shorter than one period is latched until the next scan, as on
//! `goodix.gt911`, so a fast tap is still a tap.
//!
//! # `IRQ`
//!
//! "Touch controller uses IRQ to notify host reading data only valid touching
//! happened, IRQ trigger mode can be configured as rising edge or falling
//! edge" (§10.6). A scan that writes at least one record pulses `IRQ` away
//! from its idle level for half a report period; the empty report after a lift
//! does not. Falling edge (idle high) is the default; `int-rising` picks the
//! other. The pulse width is this model's choice.
//!
//! # Time, host input and determinism
//!
//! As `goodix.gt911`: a **lazily advanced** device whose scans fall on a grid
//! of report periods in its clock domain (`clock-hz`), and whose fingers come
//! from a named host object, [`Panel`], opened through the record/replay seam
//! — [`touch::channel`] is `cst3xx-touch:<name>` and [`touch::sink`] applies a
//! recorded movement, six bytes: finger ID, down, X and Y as little-endian
//! `u16`s in the display's frame. `swap-xy`, `mirror-x` and `mirror-y` say how
//! the panel is mounted.
//!
//! # On a board
//!
//! A board file puts the part on an I²C controller's open-drain pair and
//! wires `int` to the GPIO line the firmware polls or takes an EXTI on, as
//! `machines/stm32f469.machine` does its FT6x06 (the GPIO port is the
//! board's):
//!
//! ```text
//! object touch "hynitron.cst3xx" {
//!   clock  = hse / 8
//!   width  = 480
//!   height = 800
//! }
//! wire i2c1.scl  -> touch.scl
//! wire touch.scl -> i2c1.scl
//! wire i2c1.sda  -> touch.sda
//! wire touch.sda -> i2c1.sda
//! wire touch.int -> gpioe.in3 { pull = "up" }
//! ```
//!
//! # Not modelled
//!
//! The address is the `address` property ("configurable", §10.4). Standby
//! mode's wake-up gestures and the monitor mode's slower scan; the wake-up
//! command out of deep sleep, which the datasheet does not give, so deep
//! sleep lasts until a reset. Touch keys (`KEY_NUM` and the key report flag
//! stay 0), raw, diff and calibration data in the debug modes, and the 300 ms
//! initialisation after power-on and reset (§10.5). A report lands whole at
//! its scan.
//!
//! # Sources
//!
//! Hynitron, *CST328 DataSheet* V2.2: the I²C transfers and default address
//! (§10.4), power-on and reset (§10.5), the interrupt mode (§10.6) and the
//! register description (§12: version information, mode commands and the
//! normal-mode touch information). Which status code a lift carries is not
//! given (only "Touch(0x06) or lift"); `0x00` is this model's choice. No
//! driver of any licence, no firmware source and no emulator source was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireId, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "hynitron.cst3xx";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output.
pub const INT_PIN: &str = "int";

/// The host touch port a panel opens when the machine file names none.
pub const DEFAULT_TOUCH_PORT: &str = "touch";

/// The seven-bit address `0x34`/`0x35` is (datasheet §10.4).
pub const DEFAULT_ADDRESS: u8 = 0x1a;

/// How many fingers a report can hold.
pub const POINTS: usize = 5;

/// The register addresses (datasheet §12).
pub mod reg {
    /// The first byte of the touch report: finger 1's ID and status.
    pub const REPORT: u16 = 0xd000;
    /// The key report flag and finger count.
    pub const FINGERS: u16 = 0xd005;
    /// The fixed `0xAB`.
    pub const CHECK: u16 = 0xd006;
    /// The last byte of the report: finger 5's pressure.
    pub const REPORT_END: u16 = 0xd01a;
    /// `KEY_NUM`, `TP_NRX`, `TP_NTX`.
    pub const CHANNELS: u16 = 0xd1f4;
    /// `TP_RESX`, `TP_RESY`.
    pub const RESOLUTION: u16 = 0xd1f8;
    /// `BOOT_TIMER` and `0xCACA`.
    pub const BOOT: u16 = 0xd1fc;
    /// `PROJECT_ID`, `IC_TYPE`.
    pub const CHIP: u16 = 0xd204;
    /// `FW_BUILD`, `FW_MINOR`, `FW_MAJOR`.
    pub const FIRMWARE: u16 = 0xd208;
    /// The firmware checksum.
    pub const CHECKSUM: u16 = 0xd20c;
}

/// The mode commands: the low byte of a `0xD1xx` address written alone
/// (datasheet §12).
pub mod cmd {
    /// `ENUM_MODE_DEBUG_INFO`.
    pub const DEBUG_INFO: u8 = 0x01;
    /// `System_Reset`.
    pub const SYSTEM_RESET: u8 = 0x02;
    /// `Redo_Calibration`.
    pub const REDO_CALIBRATION: u8 = 0x04;
    /// Deep sleep.
    pub const DEEP_SLEEP: u8 = 0x05;
    /// `ENUM_MODE_DEBUG_POINTS`.
    pub const DEBUG_POINTS: u8 = 0x08;
    /// `ENUM_MODE_NORMAL`.
    pub const NORMAL: u8 = 0x09;
    /// `ENUM_MODE_DEBUG_RAWDATA`.
    pub const DEBUG_RAWDATA: u8 = 0x0a;
    /// `ENUM_MODE_DEBUG_WRITE`.
    pub const DEBUG_WRITE: u8 = 0x0b;
    /// `ENUM_MODE_DEBUG_CALIBRATION`.
    pub const DEBUG_CALIBRATION: u8 = 0x0c;
    /// `ENUM_MODE_DEBUG_DIFF`.
    pub const DEBUG_DIFF: u8 = 0x0d;
    /// `ENUM_MODE_FACTORY`.
    pub const FACTORY: u8 = 0x19;
}

/// The high byte of every command address.
const CMD_PAGE: u8 = 0xd1;
/// How many bytes the report is: `0xD000` to `0xD01A`.
const REPORT_LEN: usize = (reg::REPORT_END - reg::REPORT + 1) as usize;
/// A finger record's status while touching.
const STATUS_TOUCH: u8 = 0x06;
/// A finger record's status on a lift (the datasheet gives none).
const STATUS_LIFT: u8 = 0x00;
/// The largest span a 12-bit coordinate holds.
const MAX_SPAN: u64 = 0x1000;
/// `next_event` when nothing is due.
const NO_EVENT: u64 = u64::MAX;

/// Where finger record `slot` (0 to 4) starts in the report.
fn record_at(slot: usize) -> usize {
    if slot == 0 { 0 } else { 7 + 5 * (slot - 1) }
}

/// What the machine file fixed: never serialized, re-read from properties.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Config {
    address: u8,
    width: u16,
    height: u16,
    swap_xy: bool,
    mirror_x: bool,
    mirror_y: bool,
    clock_hz: u64,
    report_ms: u64,
    int_rising: bool,
    pressure: u8,
    tx_channels: u8,
    rx_channels: u8,
    ic_type: u16,
    project_id: u16,
    firmware_version: u32,
    firmware_checksum: u32,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            address: DEFAULT_ADDRESS,
            width: 480,
            height: 800,
            swap_xy: false,
            mirror_x: false,
            mirror_y: false,
            clock_hz: 1_000_000,
            report_ms: 10,
            int_rising: false,
            pressure: 0x20,
            tx_channels: 10,
            rx_channels: 18,
            ic_type: 0x0328,
            project_id: 0,
            firmware_version: 0x0100_0000,
            firmware_checksum: 0,
        }
    }
}

impl Config {
    /// A display-frame position in the panel's axes, clamped to its span.
    fn transform(&self, x: u16, y: u16) -> (u16, u16) {
        let (x, y) = if self.swap_xy { (y, x) } else { (x, y) };
        let x = x.min(self.width - 1);
        let y = y.min(self.height - 1);
        (
            if self.mirror_x { self.width - 1 - x } else { x },
            if self.mirror_y {
                self.height - 1 - y
            } else {
                y
            },
        )
    }

    /// One report period, in domain ticks.
    fn period(&self) -> u64 {
        (self.clock_hz.saturating_mul(self.report_ms) / 1000).max(1)
    }

    /// The four bytes of the debug-info register at `base`, `BYTE0` first.
    fn info(&self, base: u16) -> [u8; 4] {
        let pair = |lo: u16, hi: u16| {
            let [a, b] = lo.to_le_bytes();
            let [c, d] = hi.to_le_bytes();
            [a, b, c, d]
        };
        match base {
            reg::CHANNELS => [self.tx_channels, 0, self.rx_channels, 0],
            reg::RESOLUTION => pair(self.width, self.height),
            reg::BOOT => [0, 0, 0xca, 0xca],
            reg::CHIP => pair(self.project_id, self.ic_type),
            reg::FIRMWARE => self.firmware_version.to_le_bytes(),
            reg::CHECKSUM => self.firmware_checksum.to_le_bytes(),
            _ => [0; 4],
        }
    }
}

/// One finger, as the host last put it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Contact {
    down: bool,
    /// Panel-frame coordinates: where it is, or where it came up.
    x: u16,
    y: u16,
    /// It went down since the last scan.
    latched: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cfg: Config,
    /// The working mode: the last mode command's low byte.
    mode: u8,
    /// `0xD000`…`0xD01A`, as the last scan wrote it.
    report: [u8; REPORT_LEN],
    /// The register pointer.
    ptr: u16,
    /// How many pointer bytes this write transaction has still to supply.
    select: u8,
    /// Domain ticks simulated.
    ticks: u64,
    contacts: [Contact; POINTS],
    /// Whether each finger was touching in the last report.
    reported: [bool; POINTS],
    /// `IRQ` is high.
    int_high: bool,
    /// The tick a pulse ends on, or 0.
    pulse_until: u64,
    /// The tick of the next scan, or 0 while idle.
    next_scan: u64,
    /// Deep sleep.
    sleeping: bool,
}

/// An empty report: no fingers, the check byte.
fn empty_report() -> [u8; REPORT_LEN] {
    let mut r = [0u8; REPORT_LEN];
    r[usize::from(reg::CHECK - reg::REPORT)] = 0xab;
    r
}

impl State {
    fn new(cfg: Config) -> State {
        let mut s = State {
            cfg,
            mode: cmd::NORMAL,
            report: empty_report(),
            ptr: 0,
            select: 0,
            ticks: 0,
            contacts: [Contact::default(); POINTS],
            reported: [false; POINTS],
            int_high: !cfg.int_rising,
            pulse_until: 0,
            next_scan: 0,
            sleeping: false,
        };
        s.soft_reset();
        s
    }

    /// A reset, by the pin or by `System_Reset`: normal mode, awake, nothing
    /// reported. The fingers stay where the person put them.
    fn soft_reset(&mut self) {
        self.mode = cmd::NORMAL;
        self.report = empty_report();
        self.reported = [false; POINTS];
        for c in &mut self.contacts {
            c.latched = false;
        }
        self.sleeping = false;
        self.pulse_until = 0;
        self.next_scan = 0;
        self.int_high = self.int_idle_high();
        self.wake();
    }

    fn int_idle_high(&self) -> bool {
        !self.cfg.int_rising
    }

    fn finger_count(&self) -> u8 {
        self.report[usize::from(reg::FINGERS - reg::REPORT)] & 0x0f
    }

    fn active(&self) -> bool {
        !self.sleeping
            && (self.finger_count() != 0
                || (0..POINTS)
                    .any(|i| self.contacts[i].down || self.contacts[i].latched || self.reported[i]))
    }

    fn wake(&mut self) {
        if self.next_scan == 0 && self.active() {
            let p = self.cfg.period();
            self.next_scan = (self.ticks / p + 1).saturating_mul(p);
        }
    }

    fn next_event(&self) -> u64 {
        let mut next = NO_EVENT;
        if self.pulse_until != 0 {
            next = next.min(self.pulse_until.max(self.ticks.saturating_add(1)));
        }
        if self.next_scan != 0 {
            next = next.min(self.next_scan.max(self.ticks.saturating_add(1)));
        }
        next
    }

    /// One scan at `self.ticks`.
    fn scan(&mut self) {
        let mut report = empty_report();
        let mut n = 0;
        for id in 0..POINTS {
            let c = &mut self.contacts[id];
            let now = c.down || c.latched;
            c.latched = false;
            if now || self.reported[id] {
                let at = record_at(n);
                let (status, pressure) = if now {
                    (STATUS_TOUCH, self.cfg.pressure)
                } else {
                    (STATUS_LIFT, 0)
                };
                report[at] = ((id as u8) << 4) | status;
                report[at + 1] = (c.x >> 4) as u8;
                report[at + 2] = (c.y >> 4) as u8;
                report[at + 3] = (((c.x & 0x0f) as u8) << 4) | (c.y & 0x0f) as u8;
                report[at + 4] = pressure;
                n += 1;
            }
            self.reported[id] = now;
        }
        report[usize::from(reg::FINGERS - reg::REPORT)] = n as u8;
        self.report = report;
        if n != 0 {
            self.int_high = !self.int_idle_high();
            self.pulse_until = self.ticks + (self.cfg.period() / 2).max(1);
        }
        self.next_scan = if self.active() {
            let p = self.cfg.period();
            (self.ticks / p + 1).saturating_mul(p)
        } else {
            0
        };
    }

    /// What reading `r` gives.
    fn read_register(&self, r: u16) -> u8 {
        match r {
            reg::REPORT..=reg::REPORT_END if self.mode == cmd::NORMAL => {
                self.report[usize::from(r - reg::REPORT)]
            }
            reg::CHANNELS..=0xd20f if self.mode == cmd::DEBUG_INFO => {
                let base = r & !3;
                self.cfg.info(base)[usize::from(r & 3)]
            }
            _ => 0,
        }
    }

    /// The pointer just became `0xD1xx`: act on a mode command.
    fn command(&mut self, code: u8) {
        match code {
            cmd::SYSTEM_RESET => self.soft_reset(),
            cmd::DEEP_SLEEP => {
                self.sleeping = true;
                self.next_scan = 0;
            }
            cmd::DEBUG_INFO
            | cmd::DEBUG_POINTS
            | cmd::NORMAL
            | cmd::DEBUG_RAWDATA
            | cmd::DEBUG_WRITE
            | cmd::DEBUG_CALIBRATION
            | cmd::DEBUG_DIFF
            | cmd::FACTORY => self.mode = code,
            // `Redo_Calibration`, and anything the datasheet does not list.
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// the panel: host object, register file and bus target in one
// ---------------------------------------------------------------------------

/// The touch controller's state, and the host's end of it.
pub struct Panel {
    state: Mutex<State>,
    ticks: AtomicU64,
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
    int: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Panel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Panel")
            .field("ticks", &self.ticks.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Default for Panel {
    fn default() -> Panel {
        Panel::new()
    }
}

impl Panel {
    /// An unconfigured panel: the defaults, nothing touching.
    #[must_use]
    pub fn new() -> Panel {
        Panel {
            state: Mutex::with_rank(LockRank::DEVICE, State::new(Config::default())),
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            int: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    fn configure(&self, cfg: Config) {
        let mut s = self.state.lock();
        s.cfg = cfg;
        s.soft_reset();
        self.publish(&s);
    }

    /// Put finger `id` (0 to 4) at display position `(x, y)`, down or up.
    ///
    /// The device end of the record/replay channel. An `id` past [`POINTS`]
    /// is ignored, and a move with the finger up changes nothing.
    pub fn set(&self, id: usize, down: bool, x: u16, y: u16) {
        if id >= POINTS {
            return;
        }
        self.sync();
        {
            let mut s = self.state.lock();
            let c = s.contacts[id];
            if !down && !c.down {
                return;
            }
            let (x, y) = if down {
                s.cfg.transform(x, y)
            } else {
                (c.x, c.y)
            };
            s.contacts[id] = Contact {
                down,
                x,
                y,
                latched: c.latched || (down && !c.down),
            };
            s.wake();
            self.publish(&s);
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    /// Put finger 0 down, or move it, at display position `(x, y)`.
    pub fn press(&self, x: u16, y: u16) {
        self.set(0, true, x, y);
    }

    /// Lift finger 0 where it is.
    pub fn release(&self) {
        self.set(0, false, 0, 0);
    }

    /// Where finger `id` is in the panel's frame, if it is down.
    #[must_use]
    pub fn contact(&self, id: usize) -> Option<(u16, u16)> {
        let s = self.state.lock();
        let c = s.contacts.get(id)?;
        c.down.then_some((c.x, c.y))
    }

    /// The level `IRQ` is at.
    #[must_use]
    pub fn int_level(&self) -> Level {
        Level::from_bool(self.state.lock().int_high)
    }

    /// One register, without touching the pointer: a debugger's view.
    #[must_use]
    pub fn register(&self, r: u16) -> u8 {
        self.state.lock().read_register(r)
    }

    fn sync(&self) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    fn publish(&self, s: &State) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        self.next_event.store(s.next_event(), Ordering::Relaxed);
    }

    /// Put `IRQ` at `high`. Never called with the state lock held.
    fn drive(&self, high: bool) {
        let out = self.int.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(high));
        }
    }

    /// Run the part until `target` domain ticks have passed in total, one
    /// event at a time with `IRQ` driven after each.
    pub fn advance_to(&self, target: u64) {
        loop {
            let high = {
                let mut s = self.state.lock();
                if target < s.ticks {
                    return;
                }
                let next = s.next_event();
                if next > target {
                    s.ticks = target;
                    self.publish(&s);
                    return;
                }
                s.ticks = next;
                if s.pulse_until != 0 && s.pulse_until <= next {
                    s.pulse_until = 0;
                    s.int_high = s.int_idle_high();
                } else {
                    s.next_scan = 0;
                    s.scan();
                }
                self.publish(&s);
                s.int_high
            };
            self.drive(high);
        }
    }
}

impl I2cSlave for Panel {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut s = self.state.lock();
        if address != Address::Seven(s.cfg.address) {
            return Ack::Nack;
        }
        s.select = if dir == Direction::Write { 2 } else { 0 };
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let high = {
            let mut s = self.state.lock();
            match s.select {
                2 => {
                    s.ptr = u16::from(byte) << 8;
                    s.select = 1;
                    return Ack::Ack;
                }
                1 => {
                    s.ptr |= u16::from(byte);
                    s.select = 0;
                    if s.ptr >> 8 == u16::from(CMD_PAGE) {
                        s.command(byte);
                        self.publish(&s);
                        s.int_high
                    } else {
                        return Ack::Ack;
                    }
                }
                // No register takes a written byte; the pointer still moves.
                _ => {
                    s.ptr = s.ptr.wrapping_add(1);
                    return Ack::Ack;
                }
            }
        };
        self.drive(high);
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let s = self.state.lock();
        s.read_register(s.ptr)
    }

    fn read_ack(&self, _ack: Ack) {
        let mut s = self.state.lock();
        s.ptr = s.ptr.wrapping_add(1);
    }

    fn stop(&self) {
        self.state.lock().select = 0;
    }

    fn peek(&self) -> u8 {
        self.read()
    }
}

// ---------------------------------------------------------------------------
// the record/replay seam
// ---------------------------------------------------------------------------

/// The build's named CST3xx touch ports, the same shape as
/// [`gt911::touch`](crate::dev::gt911::touch) under their own kind.
pub mod touch {
    use super::{POINTS, Panel};
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a CST3xx touch port is filed under.
    pub const KIND: HostKind = HostKind::door("cst3xx-touch", make_sink);

    /// The touch port `name` refers to in `hosts`, creating it on first
    /// mention.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object holds the name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Panel>> {
        hosts.open(KIND, name, Panel::new)
    }

    /// The touch port `name` refers to in the build these properties belong
    /// to; the device side.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Panel>> {
        props.host(KIND, name, Panel::new)
    }

    /// The touch port called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Panel>>> {
        hosts.get(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// How many bytes one recorded movement is: finger ID, down, then X and
    /// Y as little-endian `u16`s in the display's frame.
    pub const RECORD_BYTES: usize = 6;

    /// One movement, encoded for [`channel`].
    #[must_use]
    pub fn movement(id: u8, down: bool, x: u16, y: u16) -> [u8; RECORD_BYTES] {
        let [x0, x1] = x.to_le_bytes();
        let [y0, y1] = y.to_le_bytes();
        [id, u8::from(down), x0, x1, y0, y1]
    }

    /// The record/replay channel the touch port called `name` is touched
    /// through: `cst3xx-touch:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `panel`.
    #[must_use]
    pub fn sink(panel: &Arc<Panel>) -> Arc<dyn InputSink> {
        let panel = Arc::clone(panel);
        Arc::new(FnSink::new("cst3xx-touch", move |payload: &[u8]| {
            let (movements, _partial) = payload.as_chunks::<RECORD_BYTES>();
            for [id, down, x0, x1, y0, y1] in movements {
                let id = usize::from(*id);
                if id < POINTS {
                    panel.set(
                        id,
                        *down != 0,
                        u16::from_le_bytes([*x0, *x1]),
                        u16::from_le_bytes([*y0, *y1]),
                    );
                }
            }
        }))
    }

    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Panel>().ok()?))
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// A CST3xx touch controller.
pub struct Cst3xx {
    panel: Arc<Panel>,
    wires: Arc<SlaveWires>,
    bus: Option<Arc<I2cBus>>,
}

impl fmt::Debug for Cst3xx {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Cst3xx")
            .field("panel", &self.panel)
            .finish_non_exhaustive()
    }
}

impl Cst3xx {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if the touch port is already something else.
    pub fn new(props: &Props) -> Result<Cst3xx> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let width = r.or_range("width", 480u64, 1..=MAX_SPAN)? as u16;
        let height = r.or_range("height", 800u64, 1..=MAX_SPAN)? as u16;
        let swap_xy = r.or("swap-xy", false)?;
        let mirror_x = r.or("mirror-x", false)?;
        let mirror_y = r.or("mirror-y", false)?;
        let clock_hz = r.or_range("clock-hz", 1_000_000u64, 1..=u64::from(u32::MAX))?;
        let report_ms = r.or_range("report-ms", 10u64, 1..=1000)?;
        let int_rising = r.or("int-rising", false)?;
        let pressure = r.or_range("pressure", 0x20u64, 0..=0xff)? as u8;
        let tx_channels = r.or_range("tx-channels", 10u64, 0..=0xff)? as u8;
        let rx_channels = r.or_range("rx-channels", 18u64, 0..=0xff)? as u8;
        let ic_type = r.or_range("ic-type", 0x0328u64, 0..=0xffff)? as u16;
        let project_id = r.or_range("project-id", 0u64, 0..=0xffff)? as u16;
        let firmware_version =
            r.or_range("firmware-version", 0x0100_0000u64, 0..=u64::from(u32::MAX))? as u32;
        let firmware_checksum =
            r.or_range("firmware-checksum", 0u64, 0..=u64::from(u32::MAX))? as u32;
        let port = r.or_str("touch", DEFAULT_TOUCH_PORT)?.to_string();
        r.finish()?;

        let panel = touch::attach(props, &port)?;
        panel.configure(Config {
            address,
            width,
            height,
            swap_xy,
            mirror_x,
            mirror_y,
            clock_hz,
            report_ms,
            int_rising,
            pressure,
            tx_channels,
            rx_channels,
            ic_type,
            project_id,
            firmware_version,
            firmware_checksum,
        });
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let wires = Arc::new(SlaveWires::new(Arc::clone(&panel) as Arc<dyn I2cSlave>));
        Ok(Cst3xx { panel, wires, bus })
    }

    /// The panel this device reads: the host end of the seam.
    #[must_use]
    pub fn panel(&self) -> &Arc<Panel> {
        &self.panel
    }

    /// This part as a bus device, for a controller that hands it whole bytes.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.panel) as Arc<dyn I2cSlave>
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "a Hynitron CST3xx-class (CST328) five-point capacitive touch controller on I2C, \
              fed by a host touch port",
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
            summary: "its seven-bit address (default 0x1a, the datasheet's 0x34/0x35)",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the X span, up to 4096, and TP_RESX (default 480)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "the Y span, up to 4096, and TP_RESY (default 800)",
        },
        PropertySpec {
            name: "swap-xy",
            kind: ValueKind::Bool,
            required: false,
            summary: "the panel's X runs along the display's Y",
        },
        PropertySpec {
            name: "mirror-x",
            kind: ValueKind::Bool,
            required: false,
            summary: "the panel's X runs backwards (applied after swap-xy)",
        },
        PropertySpec {
            name: "mirror-y",
            kind: ValueKind::Bool,
            required: false,
            summary: "the panel's Y runs backwards (applied after swap-xy)",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the frequency of its clock domain, to time the reports (default 1 MHz)",
        },
        PropertySpec {
            name: "report-ms",
            kind: ValueKind::Uint,
            required: false,
            summary: "the scan period while a finger is down, in ms (default 10)",
        },
        PropertySpec {
            name: "int-rising",
            kind: ValueKind::Bool,
            required: false,
            summary: "IRQ idles low and pulses high (default: idles high, pulses low)",
        },
        PropertySpec {
            name: "pressure",
            kind: ValueKind::Uint,
            required: false,
            summary: "the pressure a touching finger reports (default 0x20)",
        },
        PropertySpec {
            name: "tx-channels",
            kind: ValueKind::Uint,
            required: false,
            summary: "TP_NTX at 0xD1F4 (default 10)",
        },
        PropertySpec {
            name: "rx-channels",
            kind: ValueKind::Uint,
            required: false,
            summary: "TP_NRX at 0xD1F6 (default 18)",
        },
        PropertySpec {
            name: "ic-type",
            kind: ValueKind::Uint,
            required: false,
            summary: "IC_TYPE at 0xD206 (default 0x0328)",
        },
        PropertySpec {
            name: "project-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "PROJECT_ID at 0xD204 (default 0)",
        },
        PropertySpec {
            name: "firmware-version",
            kind: ValueKind::Uint,
            required: false,
            summary: "0xD208: FW_MAJOR << 24 | FW_MINOR << 16 | FW_BUILD (default 0x01000000)",
        },
        PropertySpec {
            name: "firmware-checksum",
            kind: ValueKind::Uint,
            required: false,
            summary: "the firmware checksum at 0xD20C (default 0)",
        },
        PropertySpec {
            name: "touch",
            kind: ValueKind::Str,
            required: false,
            summary: "the host touch port fingers arrive through (default \"touch\")",
        },
    ],
    construct: |props| Ok(Box::new(Cst3xx::new(props)?)),
};

impl Device for Cst3xx {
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
        let high = {
            let mut s = self.panel.state.lock();
            s.soft_reset();
            s.ptr = 0;
            s.select = 0;
            self.panel.publish(&s);
            s.int_high
        };
        self.panel.drive(high);
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.panel.state.lock().clone();
        w.write_u8(s.mode)?;
        w.write_all(&s.report)?;
        w.write_u16(s.ptr)?;
        w.write_u8(s.select)?;
        w.write_u64(s.ticks)?;
        for c in &s.contacts {
            w.write_bool(c.down)?;
            w.write_u16(c.x)?;
            w.write_u16(c.y)?;
            w.write_bool(c.latched)?;
        }
        for r in &s.reported {
            w.write_bool(*r)?;
        }
        w.write_bool(s.int_high)?;
        w.write_u64(s.pulse_until)?;
        w.write_u64(s.next_scan)?;
        w.write_bool(s.sleeping)?;
        self.wires.snapshot().write(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mode = r.read_u8()?;
        let mut report = [0u8; REPORT_LEN];
        report.copy_from_slice(r.take(REPORT_LEN)?);
        let ptr = r.read_u16()?;
        let select = r.read_u8()?;
        if select > 2 {
            return Err(Error::State(String::from(
                "a CST3xx snapshot more than two pointer bytes into a write",
            )));
        }
        let ticks = r.read_u64()?;
        let mut contacts = [Contact::default(); POINTS];
        for c in &mut contacts {
            c.down = r.read_bool()?;
            c.x = r.read_u16()?;
            c.y = r.read_u16()?;
            c.latched = r.read_bool()?;
        }
        let mut reported = [false; POINTS];
        for p in &mut reported {
            *p = r.read_bool()?;
        }
        let int_high = r.read_bool()?;
        let pulse_until = r.read_u64()?;
        let next_scan = r.read_u64()?;
        let sleeping = r.read_bool()?;
        let bits = SlaveWiresState::read(r)?;
        let high = {
            let mut s = self.panel.state.lock();
            s.mode = mode;
            s.report = report;
            s.ptr = ptr;
            s.select = select;
            s.ticks = ticks;
            s.contacts = contacts;
            s.reported = reported;
            s.int_high = int_high;
            s.pulse_until = pulse_until;
            s.next_scan = next_scan;
            s.sleeping = sleeping;
            self.panel.publish(&s);
            s.int_high
        };
        self.panel.drive(high);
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
            INT_PIN => *self.panel.int.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: alloc::format!(
                        "a CST3xx has `{INT_PIN}`, and `{}`/`{}` when its I2C is wired",
                        line::SCL_NAME,
                        line::SDA_NAME
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == INT_PIN {
            let high = self.panel.state.lock().int_high;
            self.panel.drive(high);
            return;
        }
        self.wires.announce();
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.panel.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.panel.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.panel.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.panel.lazy.lock() = Some(handle);
    }
}

impl Instance for Cst3xx {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Cst3xx::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let u32_max = u64::from(u32::MAX);
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, MAX_SPAN))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, MAX_SPAN))
        .prop(PropSchema::new("swap-xy", ValueKind::Bool))
        .prop(PropSchema::new("mirror-x", ValueKind::Bool))
        .prop(PropSchema::new("mirror-y", ValueKind::Bool))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u32_max))
        .prop(PropSchema::new("report-ms", ValueKind::Uint).range(1, 1000))
        .prop(PropSchema::new("int-rising", ValueKind::Bool))
        .prop(PropSchema::new("pressure", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("tx-channels", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("rx-channels", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("ic-type", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("project-id", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("firmware-version", ValueKind::Uint).range(0, u32_max))
        .prop(PropSchema::new("firmware-checksum", ValueKind::Uint).range(0, u32_max))
        .prop(PropSchema::new("touch", ValueKind::Str))
        .port(INT_PIN, PortDir::Out)
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}

#[cfg(test)]
mod tests;
