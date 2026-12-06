//! `goodix.gt911`: a Goodix GT911 five-point capacitive touch controller on
//! I²C.
//!
//! The touch controller of many 4"-7" panels — the OneKey Pro's among them. A
//! host addresses it with **16-bit register addresses**, high byte first,
//! reads its identity and its coordinate buffer, and clears the buffer's
//! status byte once it has read a report; the part says a report is waiting
//! by moving `INT`.
//!
//! # Registers
//!
//! The first two bytes of a write set the register pointer, high byte first
//! (programming guide §2.1); every byte after it, read or written, moves the
//! pointer on by one (§2.1, §2.2). A read starting a fresh transaction
//! continues from where the pointer stands.
//!
//! | Address | Name | Here |
//! | --- | --- | --- |
//! | `0x8040` | `Command` | storage; `5` (screen off) stops the scans until a reset — see *Not modelled* |
//! | `0x8041` | `ESD_Check` | storage |
//! | `0x8046` | `Command_Check` | storage |
//! | `0x8047`–`0x80FE` | the configuration | read and written; acted on only once committed |
//! | `0x80FF` | `Config_Chksum` | read and written |
//! | `0x8100` | `Config_Fresh` | writing `1` commits the configuration if its checksum holds |
//! | `0x8140`–`0x8143` | Product ID | `"911\0"` |
//! | `0x8144`/`0x8145` | firmware version | the `firmware-version` property, low byte first |
//! | `0x8146`–`0x8149` | X/Y resolution | the committed `X_Output_Max`/`Y_Output_Max` |
//! | `0x814A` | `Vendor_id` | the `vendor-id` property |
//! | `0x814E` | status | bit 7 buffer status, bits 3:0 the number of points; the host writes it |
//! | `0x814F`–`0x8176` | points 1-5 | eight bytes each: track id, X, Y, size (low byte first), reserved |
//! | other | | reads `0x00`, writes ignored |
//!
//! The configuration (§3.2) is a block the module's maker programs and the
//! host may rewrite: "When modifying any register in the configuration area
//! (0x8047－0x80FE) … it is required to update Config_Chksum (0x80FF) and
//! eventually set Config_Fresh (0x8100) to 1. Otherwise, the modification is
//! invalid" (§4.4). The model keeps the configuration **in force** beside the
//! one the host reads and writes: `Config_Fresh` = 1 with a checksum that
//! makes the bytes from `0x8047` to `0x80FF` sum to zero commits it, and one
//! whose checksum does not hold puts the registers back to what is in force.
//! What the model acts on from it: `X_Output_Max`/`Y_Output_Max` (`0x8048`-
//! `0x804B`, the span a point is clamped to and the resolution `0x8146`
//! reports), `Touch_Number` (`0x804C` bits 3:0, how many points a report
//! holds), `Module_Switch1` bits 1:0 (`0x804D`, the `INT` mechanism) and
//! `Refresh_Rate` bits 3:0 (`0x8056`, a report period of 5 + N ms). Every
//! other byte is storage. The board's configuration is the part's factory
//! one: `Config_Version` `'A'`, the `width` × `height` span, five points,
//! falling-edge `INT`, a 10 ms period, its checksum, and the rest zero.
//!
//! # Reports
//!
//! While a finger is down, and once more after the last one comes up, the
//! part scans every report period. A scan whose buffer the host has cleared
//! (`0x814E` bit 7 = 0) writes a report: the points that are down, in track-id
//! order, each with its track id (the host's finger number), X, Y and the
//! `size` property, and `0x814E` = `0x80 | n`. A lift is a report with one
//! point fewer — a single tap reads `0x81` and then `0x80`. A scan whose
//! buffer the host has **not** cleared writes nothing and only moves `INT`
//! again (§5, step 4: "GT911 will output one INT pulse again instead of
//! update coordinates"), so a host that never clears the status sees one
//! frozen report and a pulse every period.
//!
//! A press shorter than one period is latched until the next scan, as on
//! `focaltech.ft6x06`, so a fast tap is still a tap.
//!
//! # `INT`
//!
//! `Module_Switch1` bits 1:0 pick the mechanism (§3.2, §5, datasheet §8.2):
//!
//! | bits | idle | per report |
//! | --- | --- | --- |
//! | `00` rising edge | low | high for half a period |
//! | `01` falling edge | high | low for half a period |
//! | `10` low level | high | low while the buffer status is set |
//! | `11` high level | low | high while the buffer status is set |
//!
//! The guide has the rising-edge pin "keep outing high level until next
//! cycle"; half a period gives an edge per report however a host samples it,
//! and is this model's choice, as `ft6x06`'s pulse width is.
//!
//! # Time, host input and determinism
//!
//! As `focaltech.ft6x06`: a **lazily advanced** device whose scans fall on a
//! grid of report periods in its clock domain (`clock-hz`), and whose fingers
//! come from a named host object, [`Panel`], opened through the record/replay
//! seam — [`touch::channel`] is `gt911-touch:<name>` and [`touch::sink`]
//! applies a recorded movement, six bytes: track id, down, X and Y as
//! little-endian `u16`s in the display's frame. `swap-xy`, `mirror-x` and
//! `mirror-y` say how the panel is mounted.
//!
//! # Not modelled
//!
//! The address strap (the `RESET`/`INT` sequence that picks `0x14` over `0x5D`
//! at power-on, datasheet "Timing for setting slave address"): the address is
//! the `address` property. Sleep's wake-up by the host driving `INT` high, so
//! screen-off lasts until a reset. Gesture mode, HotKnot, proximity, touch
//! keys (`HaveKey` stays 0), the large-touch flag, green (low-power) mode's
//! slower scan, diff and raw data, and the power-on and initialisation
//! delays. A report lands whole at its scan.
//!
//! # Sources
//!
//! Goodix, *GT911 Programming Guide* (for firmware 1040 and later): the I²C
//! read and write sequences (§2), the register map — real-time commands
//! (§3.1), configuration (§3.2) and coordinates (§3.3, with the `0x814E` and
//! `Module_Switch1` descriptions) — register modification (§4.4) and the
//! coordinate-reading and `INT` sequence (§5). Goodix, *GT911 5-Point
//! Capacitive Touch Controller for Small-Sized MID* datasheet Rev.09: the two
//! I²C addresses, the interrupt mechanism (§8.2). No driver of any licence and
//! no emulator source was consulted (`ROADMAP.md` §1).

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
pub const CLASS_NAME: &str = "goodix.gt911";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output.
pub const INT_PIN: &str = "int";

/// The host touch port a panel opens when the machine file names none.
pub const DEFAULT_TOUCH_PORT: &str = "touch";

/// The seven-bit address `0xBA`/`0xBB` is (datasheet, I²C addressing).
pub const DEFAULT_ADDRESS: u8 = 0x5d;

/// How many points a report can hold.
pub const POINTS: usize = 5;

/// The register addresses (programming guide §3).
pub mod reg {
    /// `Command`.
    pub const COMMAND: u16 = 0x8040;
    /// `Command_Check`, the last real-time command register.
    pub const COMMAND_CHECK: u16 = 0x8046;
    /// `Config_Version`, the first configuration byte.
    pub const CONFIG_VERSION: u16 = 0x8047;
    /// `X_Output_Max`, low byte.
    pub const X_OUTPUT_MAX: u16 = 0x8048;
    /// `Y_Output_Max`, low byte.
    pub const Y_OUTPUT_MAX: u16 = 0x804a;
    /// `Touch_Number`.
    pub const TOUCH_NUMBER: u16 = 0x804c;
    /// `Module_Switch1`.
    pub const MODULE_SWITCH1: u16 = 0x804d;
    /// `Refresh_Rate`.
    pub const REFRESH_RATE: u16 = 0x8056;
    /// `Config_Chksum`.
    pub const CONFIG_CHKSUM: u16 = 0x80ff;
    /// `Config_Fresh`.
    pub const CONFIG_FRESH: u16 = 0x8100;
    /// Product ID, the first of four ASCII bytes.
    pub const PRODUCT_ID: u16 = 0x8140;
    /// The coordinate buffer's status.
    pub const STATUS: u16 = 0x814e;
    /// Point 1's track id; the points are eight bytes apart.
    pub const POINT1: u16 = 0x814f;
}

/// How many bytes the configuration block is: `0x8047` to `0x8100`.
const CONFIG_LEN: usize = (reg::CONFIG_FRESH - reg::CONFIG_VERSION + 1) as usize;
/// How many bytes the coordinate block is: `0x814E` to `0x8177`.
const COORD_LEN: usize = 0x2a;
/// `0x814E` bit 7.
const BUFFER_READY: u8 = 0x80;
/// The largest span a 16-bit coordinate holds.
const MAX_SPAN: u64 = 0x8000;
/// `next_event` when nothing is due.
const NO_EVENT: u64 = u64::MAX;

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
    firmware_version: u16,
    vendor_id: u8,
    size: u16,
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
            firmware_version: 0x1060,
            vendor_id: 0,
            size: 0x20,
        }
    }
}

impl Config {
    /// The configuration block the part leaves the factory with.
    fn factory_block(&self) -> [u8; CONFIG_LEN] {
        let mut b = [0u8; CONFIG_LEN];
        let at = |r: u16| usize::from(r - reg::CONFIG_VERSION);
        b[at(reg::CONFIG_VERSION)] = b'A';
        b[at(reg::X_OUTPUT_MAX)..at(reg::X_OUTPUT_MAX) + 2]
            .copy_from_slice(&self.width.to_le_bytes());
        b[at(reg::Y_OUTPUT_MAX)..at(reg::Y_OUTPUT_MAX) + 2]
            .copy_from_slice(&self.height.to_le_bytes());
        b[at(reg::TOUCH_NUMBER)] = POINTS as u8;
        // Falling-edge `INT`.
        b[at(reg::MODULE_SWITCH1)] = 0x01;
        // 5 + 5 ms.
        b[at(reg::REFRESH_RATE)] = 0x05;
        b[at(reg::CONFIG_CHKSUM)] = checksum(&b);
        b
    }

    /// A display-frame position in the panel's axes, before clamping.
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
}

/// `Config_Chksum` for a block: what makes `0x8047`…`0x80FF` sum to zero
/// ("the checksum value of the bytes from 0x8047 to 0x80FE").
fn checksum(block: &[u8; CONFIG_LEN]) -> u8 {
    let sum = block[..CONFIG_LEN - 2]
        .iter()
        .fold(0u8, |a, b| a.wrapping_add(*b));
    sum.wrapping_neg()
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
    /// `0x8040`…`0x8046`.
    command: [u8; 7],
    /// The configuration block as the host reads and writes it.
    config: [u8; CONFIG_LEN],
    /// The configuration in force.
    active: [u8; CONFIG_LEN],
    /// `0x814E`…`0x8177`.
    coord: [u8; COORD_LEN],
    /// The register pointer.
    ptr: u16,
    /// How many pointer bytes this write transaction has still to supply.
    select: u8,
    /// Domain ticks simulated.
    ticks: u64,
    contacts: [Contact; POINTS],
    /// Whether each point was down in the last report.
    reported: [bool; POINTS],
    /// `INT` is high.
    int_high: bool,
    /// The tick an edge-mode pulse ends on, or 0.
    pulse_until: u64,
    /// The tick of the next scan, or 0 while idle.
    next_scan: u64,
    /// Screen off (`Command` = 5).
    sleeping: bool,
}

impl State {
    fn new(cfg: Config) -> State {
        let mut s = State {
            cfg,
            command: [0; 7],
            config: [0; CONFIG_LEN],
            active: [0; CONFIG_LEN],
            coord: [0; COORD_LEN],
            ptr: 0,
            select: 0,
            ticks: 0,
            contacts: [Contact::default(); POINTS],
            reported: [false; POINTS],
            int_high: false,
            pulse_until: 0,
            next_scan: 0,
            sleeping: false,
        };
        s.reset_registers();
        s
    }

    /// Power-on: the factory configuration in force, nothing to report.
    fn reset_registers(&mut self) {
        self.command = [0; 7];
        self.active = self.cfg.factory_block();
        self.config = self.active;
        self.coord = [0; COORD_LEN];
        self.sleeping = false;
        self.int_high = self.int_idle_high();
    }

    fn active_byte(&self, r: u16) -> u8 {
        self.active[usize::from(r - reg::CONFIG_VERSION)]
    }

    fn active_u16(&self, r: u16) -> u16 {
        u16::from_le_bytes([self.active_byte(r), self.active_byte(r + 1)])
    }

    /// The committed X and Y span, at least one.
    fn span(&self) -> (u16, u16) {
        (
            self.active_u16(reg::X_OUTPUT_MAX).max(1),
            self.active_u16(reg::Y_OUTPUT_MAX).max(1),
        )
    }

    /// `Module_Switch1` bits 1:0.
    fn int_mode(&self) -> u8 {
        self.active_byte(reg::MODULE_SWITCH1) & 0b11
    }

    /// Where `INT` rests: low for rising-edge and high-level, high for the
    /// other two.
    fn int_idle_high(&self) -> bool {
        matches!(self.int_mode(), 0b01 | 0b10)
    }

    /// One report period, in domain ticks: 5 + `Refresh_Rate[3:0]` ms.
    fn period(&self) -> u64 {
        let ms = 5 + u64::from(self.active_byte(reg::REFRESH_RATE) & 0x0f);
        (self.cfg.clock_hz.saturating_mul(ms) / 1000).max(1)
    }

    /// `Touch_Number`, 1 to 5.
    fn max_points(&self) -> usize {
        usize::from(self.active_byte(reg::TOUCH_NUMBER) & 0x0f).clamp(1, POINTS)
    }

    fn active(&self) -> bool {
        !self.sleeping
            && (0..POINTS)
                .any(|i| self.contacts[i].down || self.contacts[i].latched || self.reported[i])
    }

    fn wake(&mut self) {
        if self.next_scan == 0 && self.active() {
            let p = self.period();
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

    /// `INT` for the level mechanisms, from the buffer status.
    fn level_int(&mut self) {
        match self.int_mode() {
            0b10 => self.int_high = self.coord[0] & BUFFER_READY == 0,
            0b11 => self.int_high = self.coord[0] & BUFFER_READY != 0,
            _ => {}
        }
    }

    /// One scan at `self.ticks`.
    fn scan(&mut self) {
        if self.coord[0] & BUFFER_READY == 0 {
            let max = self.max_points();
            let size = self.cfg.size.to_le_bytes();
            let mut n = 0;
            self.coord[1..].fill(0);
            for id in 0..POINTS {
                let c = &mut self.contacts[id];
                let now = c.down || c.latched;
                c.latched = false;
                self.reported[id] = now;
                if now && n < max {
                    let base = 1 + n * 8;
                    let [x0, x1] = c.x.to_le_bytes();
                    let [y0, y1] = c.y.to_le_bytes();
                    self.coord[base..base + 8]
                        .copy_from_slice(&[id as u8, x0, x1, y0, y1, size[0], size[1], 0]);
                    n += 1;
                }
            }
            self.coord[0] = BUFFER_READY | n as u8;
        }
        // Either way the host is told: a fresh report, or the old one again.
        match self.int_mode() {
            0b00 | 0b01 => {
                self.int_high = !self.int_idle_high();
                self.pulse_until = self.ticks + (self.period() / 2).max(1);
            }
            _ => self.level_int(),
        }
        self.next_scan = if self.active() {
            let p = self.period();
            (self.ticks / p + 1).saturating_mul(p)
        } else {
            0
        };
    }

    /// What reading `r` gives.
    fn read_register(&self, r: u16) -> u8 {
        match r {
            reg::COMMAND..=reg::COMMAND_CHECK => self.command[usize::from(r - reg::COMMAND)],
            reg::CONFIG_VERSION..=reg::CONFIG_FRESH => {
                self.config[usize::from(r - reg::CONFIG_VERSION)]
            }
            0x8140..=0x8143 => b"911\0"[usize::from(r - 0x8140)],
            0x8144 | 0x8145 => self.cfg.firmware_version.to_le_bytes()[usize::from(r - 0x8144)],
            0x8146..=0x8149 => {
                let (x, y) = self.span();
                let [x0, x1] = x.to_le_bytes();
                let [y0, y1] = y.to_le_bytes();
                [x0, x1, y0, y1][usize::from(r - 0x8146)]
            }
            0x814a => self.cfg.vendor_id,
            reg::STATUS..=0x8177 => self.coord[usize::from(r - reg::STATUS)],
            _ => 0,
        }
    }

    fn write_register(&mut self, r: u16, byte: u8) {
        match r {
            reg::COMMAND..=reg::COMMAND_CHECK => {
                self.command[usize::from(r - reg::COMMAND)] = byte;
                if r == reg::COMMAND && byte == 5 {
                    self.sleeping = true;
                    self.next_scan = 0;
                }
            }
            reg::CONFIG_FRESH => {
                self.config[CONFIG_LEN - 1] = byte;
                if byte == 1 {
                    if checksum(&self.config) == self.config[CONFIG_LEN - 2] {
                        self.active = self.config;
                    } else {
                        self.config = self.active;
                    }
                    self.int_high = self.int_idle_high();
                    self.level_int();
                }
            }
            reg::CONFIG_VERSION..=reg::CONFIG_CHKSUM => {
                self.config[usize::from(r - reg::CONFIG_VERSION)] = byte;
            }
            reg::STATUS => {
                self.coord[0] = byte;
                self.level_int();
                // A finger still down is reported at the next scan.
                self.wake();
            }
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
        s.reset_registers();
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

    /// The level `INT` is at.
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

    /// Put `INT` at `high`. Never called with the state lock held.
    fn drive(&self, high: bool) {
        let out = self.int.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(high));
        }
    }

    /// Run the part until `target` domain ticks have passed in total, one
    /// event at a time with `INT` driven after each.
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

    /// After a register write: publish, and drive a level `INT` that moved.
    fn after_write(&self, s: &State) -> bool {
        self.publish(s);
        s.int_high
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
                    return Ack::Ack;
                }
                _ => {
                    let r = s.ptr;
                    s.write_register(r, byte);
                    s.ptr = r.wrapping_add(1);
                    self.after_write(&s)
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

/// The build's named GT911 touch ports, the same shape as
/// [`ft6x06::touch`](crate::dev::ft6x06::touch) under their own kind.
pub mod touch {
    use super::{POINTS, Panel};
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a GT911 touch port is filed under.
    pub const KIND: HostKind = HostKind::door("gt911-touch", make_sink);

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

    /// How many bytes one recorded movement is: track id, down, then X and Y
    /// as little-endian `u16`s in the display's frame.
    pub const RECORD_BYTES: usize = 6;

    /// One movement, encoded for [`channel`].
    #[must_use]
    pub fn movement(id: u8, down: bool, x: u16, y: u16) -> [u8; RECORD_BYTES] {
        let [x0, x1] = x.to_le_bytes();
        let [y0, y1] = y.to_le_bytes();
        [id, u8::from(down), x0, x1, y0, y1]
    }

    /// The record/replay channel the touch port called `name` is touched
    /// through: `gt911-touch:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `panel`.
    #[must_use]
    pub fn sink(panel: &Arc<Panel>) -> Arc<dyn InputSink> {
        let panel = Arc::clone(panel);
        Arc::new(FnSink::new("gt911-touch", move |payload: &[u8]| {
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

/// A GT911 touch controller.
pub struct Gt911 {
    panel: Arc<Panel>,
    wires: Arc<SlaveWires>,
    bus: Option<Arc<I2cBus>>,
}

impl fmt::Debug for Gt911 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Gt911")
            .field("panel", &self.panel)
            .finish_non_exhaustive()
    }
}

impl Gt911 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if the touch port is already something else.
    pub fn new(props: &Props) -> Result<Gt911> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let width = r.or_range("width", 480u64, 1..=MAX_SPAN)? as u16;
        let height = r.or_range("height", 800u64, 1..=MAX_SPAN)? as u16;
        let swap_xy = r.or("swap-xy", false)?;
        let mirror_x = r.or("mirror-x", false)?;
        let mirror_y = r.or("mirror-y", false)?;
        let clock_hz = r.or_range("clock-hz", 1_000_000u64, 1..=u64::from(u32::MAX))?;
        let firmware_version = r.or_range("firmware-version", 0x1060u64, 0..=0xffff)? as u16;
        let vendor_id = r.or_range("vendor-id", 0u64, 0..=0xff)? as u8;
        let size = r.or_range("size", 0x20u64, 0..=0xffff)? as u16;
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
            firmware_version,
            vendor_id,
            size,
        });
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let wires = Arc::new(SlaveWires::new(Arc::clone(&panel) as Arc<dyn I2cSlave>));
        Ok(Gt911 { panel, wires, bus })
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
    summary: "a Goodix GT911 five-point capacitive touch controller on I2C, fed by a host \
              touch port",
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
            summary: "its seven-bit address: 0x5d (default, 0xBA/0xBB) or 0x14 (0x28/0x29)",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the factory configuration's X_Output_Max (default 480)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "the factory configuration's Y_Output_Max (default 800)",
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
            summary: "the frequency of its clock domain, to time Refresh_Rate (default 1 MHz)",
        },
        PropertySpec {
            name: "firmware-version",
            kind: ValueKind::Uint,
            required: false,
            summary: "what 0x8144/0x8145 read (default 0x1060)",
        },
        PropertySpec {
            name: "vendor-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "Vendor_id at 0x814A, the module's sensor straps (default 0)",
        },
        PropertySpec {
            name: "size",
            kind: ValueKind::Uint,
            required: false,
            summary: "the size a point reports (default 0x20)",
        },
        PropertySpec {
            name: "touch",
            kind: ValueKind::Str,
            required: false,
            summary: "the host touch port fingers arrive through (default \"touch\")",
        },
    ],
    construct: |props| Ok(Box::new(Gt911::new(props)?)),
};

impl Device for Gt911 {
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
            // Fingers stay where the person put them; what was reported, the
            // committed configuration and screen-off are gone.
            s.reset_registers();
            s.ptr = 0;
            s.select = 0;
            s.reported = [false; POINTS];
            for c in &mut s.contacts {
                c.latched = false;
            }
            s.pulse_until = 0;
            s.next_scan = 0;
            s.wake();
            self.panel.publish(&s);
            s.int_high
        };
        self.panel.drive(high);
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.panel.state.lock().clone();
        w.write_all(&s.command)?;
        w.write_all(&s.config)?;
        w.write_all(&s.active)?;
        w.write_all(&s.coord)?;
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
        let mut command = [0u8; 7];
        command.copy_from_slice(r.take(7)?);
        let mut config = [0u8; CONFIG_LEN];
        config.copy_from_slice(r.take(CONFIG_LEN)?);
        let mut active = [0u8; CONFIG_LEN];
        active.copy_from_slice(r.take(CONFIG_LEN)?);
        let mut coord = [0u8; COORD_LEN];
        coord.copy_from_slice(r.take(COORD_LEN)?);
        let ptr = r.read_u16()?;
        let select = r.read_u8()?;
        if select > 2 {
            return Err(Error::State(String::from(
                "a GT911 snapshot more than two pointer bytes into a write",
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
            s.command = command;
            s.config = config;
            s.active = active;
            s.coord = coord;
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
                        "a GT911 has `{INT_PIN}`, and `{}`/`{}` when its I2C is wired",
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

impl Instance for Gt911 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gt911::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, MAX_SPAN))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, MAX_SPAN))
        .prop(PropSchema::new("swap-xy", ValueKind::Bool))
        .prop(PropSchema::new("mirror-x", ValueKind::Bool))
        .prop(PropSchema::new("mirror-y", ValueKind::Bool))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .prop(PropSchema::new("firmware-version", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("vendor-id", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("size", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("touch", ValueKind::Str))
        .port(INT_PIN, PortDir::Out)
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}

#[cfg(test)]
mod tests;
