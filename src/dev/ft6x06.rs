//! `focaltech.ft6x06`: a FocalTech FT6206/FT6236/FT6336-class self-capacitive
//! touch-panel controller on I²C, reporting up to two touch points.
//!
//! The small-TFT touch controller: a host reads a block of registers at
//! address `0x38` — how many fingers are down, then for each one an event
//! flag, a 12-bit X and Y, a touch ID, a weight and an area — and the part
//! tells it when to read by pulling `/INT` low. The register-compatible FT5x06
//! parts reach five or ten points through the same layout; this model stops at
//! the FT6x06's two.
//!
//! # Registers (working mode)
//!
//! The register pointer is set by the first byte of a write and
//! auto-increments on every byte after it, read or written.
//!
//! | Address | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `DEV_MODE` | storage; bits 6:4 select working (`000b`) or factory (`100b`) mode |
//! | `0x01` | `GEST_ID` | `0x00`, no gesture — see *Not modelled* |
//! | `0x02` | `TD_STATUS` | bits 3:0: the number of points down in the latest report |
//! | `0x03`–`0x08` | `P1_XH` … `P1_MISC` | the first point |
//! | `0x09`–`0x0E` | `P2_XH` … `P2_MISC` | the second point |
//! | `0x80` | `TH_GROUP` | storage |
//! | `0x85` | `TH_DIFF` | storage |
//! | `0x86` | `CTRL` | storage (default `0x01`) |
//! | `0x87` | `TIMEENTERMONITOR` | storage (default `0x0A`) |
//! | `0x88` | `PERIODACTIVE` | the report period while touched — see *Time* |
//! | `0x89` | `PERIODMONITOR` | storage (default `0x28`) |
//! | `0x91`–`0x96` | gesture parameters | storage (defaults `0x0A`, `0x19` ×4, `0x32`) |
//! | `0xA1`/`0xA2` | `LIB_VER_H`/`_L` | the `lib-version` property |
//! | `0xA3` | `CIPHER` | the `chip-id` property: `0x06` FT6206, `0x36` FT6236, `0x64` FT6336… |
//! | `0xA4` | `G_MODE` | `0x00` interrupt polling, `0x01` interrupt trigger (default) |
//! | `0xA5` | `PWR_MODE` | storage |
//! | `0xA6` | `FIRMID` | the `firmware-id` property |
//! | `0xA8` | `FOCALTECH_ID` | the `panel-id` property (default `0x11`) |
//! | `0xAF` | `RELEASE_CODE_ID` | `0x01` |
//! | `0xBC` | `STATE` | storage (default `0x01`) |
//! | other | | reads `0x00`, writes ignored |
//!
//! A point's four coordinate bytes are `XH = flag[7:6] | X[11:8]`,
//! `XL = X[7:0]`, `YH = ID[7:4] | Y[11:8]`, `YL = Y[7:0]`; the event flag is
//! `00b` press down, `01b` lift up, `10b` contact, `11b` no event. An unused
//! slot reads `0xFF` throughout, its reset value, which is flag `11b` and ID
//! `0xF` — "this value is 0x0F when the ID is invalid".
//!
//! # Reports
//!
//! The part scans while a finger is down and writes one report per scan.
//! A point that has just gone down reports *press down*, one still down
//! reports *contact*, and one that has come up reports *lift up* once, at the
//! coordinates it was lifted at, and is then gone. `TD_STATUS` counts the
//! points that are **down**, so a single tap reads `1` with a press-down flag
//! and then `0` with a lift-up flag in `P1`. Points that are down are listed
//! before points lifting, each group in touch-ID order, so a driver that
//! reads `TD_STATUS` slots finds every finger still on the glass.
//!
//! A press is **latched** until the next scan: a tap shorter than one report
//! period still produces its press-down and then its lift-up, rather than
//! falling between two scans and vanishing — what a person sees on a real
//! panel, where a fast tap is still a tap.
//!
//! # `/INT`
//!
//! The `int` output, active low, idling high. In **trigger** mode (`G_MODE =
//! 1`) it pulses low once per report, for half a report period; in
//! **polling** mode (`G_MODE = 0`) it is held low from the first report with
//! a finger down until the report that has none. Both from the application
//! note §1.2: "INT will always be pulled to low level when there is a valid
//! touch point, and be high level when a touch finished", and "whenever an
//! update of valid touch data, CTPM will produce a valid pulse on INT port …
//! the pulse frequency is the touch data updating rate". The pulse width is not
//! given; half a period is this model's choice, wide enough for a firmware
//! that samples the pin level and still an edge per report for one that takes
//! an EXTI.
//!
//! # Time
//!
//! **The scheduler owns it** (`CLAUDE.md`). A *lazily advanced* device
//! (`ROADMAP.md` §4.2), like `atmel.at24c`: it holds its own tick in its clock
//! domain, publishes the tick of its next scan or pulse end, and is walked to
//! it. Scans fall on a grid of whole report periods from tick 0, so where they
//! land depends only on virtual time.
//!
//! `PERIODACTIVE` is read as a **period in milliseconds**. The application
//! note calls both `PERIODACTIVE` and `PERIODMONITOR` "report rate" without a
//! unit; the datasheet (§2.3) gives monitor mode's default scan rate as 25
//! frames a second and the note gives `PERIODMONITOR`'s default as `0x28`,
//! which is 40 ms — so the two are periods in milliseconds, and the active
//! default here is `0x10` (16 ms) for the datasheet's "default scan rate is 60
//! frames per second". The domain's frequency comes from the `clock-hz`
//! property, because a device does not own a frequency (`atmel.at24c` makes
//! the same argument): the period is `clock-hz × PERIODACTIVE / 1000` ticks,
//! integer arithmetic, at least one.
//!
//! # Host input and determinism
//!
//! Where a person's fingers are is a non-deterministic input, so it crosses
//! into the machine through the record/replay seam and nowhere else
//! (`ROADMAP.md` §4.5), the way `keypad.matrix`'s keys do: the controller's
//! state lives in a **named host object**, [`Panel`], opened by name from
//! `new(props)` (the `touch` property, default `"touch"`). [`touch::channel`]
//! is the channel a recorder registers, [`touch::sink`] applies a recorded
//! payload, and a sealed host table wires it up by itself — or refuses a
//! board whose panel the recorder does not know about.
//!
//! Coordinates arrive in the **display's** frame — what a person pointing at
//! the screen means — and the `swap-xy`, `mirror-x` and `mirror-y`
//! properties turn them into the controller's own axes, because a panel is
//! glued on in whatever orientation the board's designer chose. `width` and
//! `height` are the controller's coordinate span after that transform.
//!
//! # Not modelled
//!
//! Gestures (`GEST_ID` stays `0x00`; the FT6x06's own firmware recognises
//! them and its algorithm is not documented), monitor mode and hibernation
//! (`CTRL`, `TIMEENTERMONITOR`, `PERIODMONITOR` and `PWR_MODE` are storage: a
//! touch in monitor mode switches to active "immediately", datasheet §2.3, so
//! only the first report's latency could differ), factory mode's raw data,
//! the 300 ms power-on delay before the first report (datasheet power-on
//! timing, `Tpon`), and the `RSTN` pin. A report is written into the register block
//! whole at its scan, so a burst read that straddles a scan can mix two
//! reports; reading the block in one transaction, as the note's example code
//! does, sees one.
//!
//! # Sources
//!
//! FocalTech, *FT6x06 Self-Capacitive Touch Panel Controller* datasheet,
//! version 0.4 (2013) — operation modes (§2.3), host interface (§2.4), power-on
//! timing — and the *Application Note for FT6x06 CTPM* bound with it: the I²C
//! read and write sequences (§1.1), the two interrupt modes (§1.2), and the
//! working-mode register map and register definitions (§3.1). No driver of any
//! licence and no emulator source was consulted (`ROADMAP.md` §1).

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
pub const CLASS_NAME: &str = "focaltech.ft6x06";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output, active low.
pub const INT_PIN: &str = "int";

/// The host touch port a panel opens when the machine file names none.
pub const DEFAULT_TOUCH_PORT: &str = "touch";

/// The seven-bit address every FT6x06 answers.
pub const DEFAULT_ADDRESS: u8 = 0x38;

/// How many touch points the FT6x06 reports (application note Table 2-1).
pub const POINTS: usize = 2;

/// The register addresses, application note §3.1.
pub mod reg {
    /// `DEV_MODE`.
    pub const DEV_MODE: u8 = 0x00;
    /// `GEST_ID`.
    pub const GEST_ID: u8 = 0x01;
    /// `TD_STATUS`.
    pub const TD_STATUS: u8 = 0x02;
    /// `P1_XH`; the first of six bytes per point.
    pub const P1_XH: u8 = 0x03;
    /// `P2_XH`.
    pub const P2_XH: u8 = 0x09;
    /// `TH_GROUP`.
    pub const TH_GROUP: u8 = 0x80;
    /// `TH_DIFF`.
    pub const TH_DIFF: u8 = 0x85;
    /// `CTRL`.
    pub const CTRL: u8 = 0x86;
    /// `TIMEENTERMONITOR`.
    pub const TIMEENTERMONITOR: u8 = 0x87;
    /// `PERIODACTIVE`.
    pub const PERIODACTIVE: u8 = 0x88;
    /// `PERIODMONITOR`.
    pub const PERIODMONITOR: u8 = 0x89;
    /// `RADIAN_VALUE`, the first gesture parameter.
    pub const RADIAN_VALUE: u8 = 0x91;
    /// `DISTANCE_ZOOM`, the last gesture parameter.
    pub const DISTANCE_ZOOM: u8 = 0x96;
    /// `LIB_VER_H`.
    pub const LIB_VER_H: u8 = 0xa1;
    /// `LIB_VER_L`.
    pub const LIB_VER_L: u8 = 0xa2;
    /// `CIPHER`, the chip ID.
    pub const CIPHER: u8 = 0xa3;
    /// `G_MODE`.
    pub const G_MODE: u8 = 0xa4;
    /// `PWR_MODE`.
    pub const PWR_MODE: u8 = 0xa5;
    /// `FIRMID`.
    pub const FIRMID: u8 = 0xa6;
    /// `FOCALTECH_ID`, the panel vendor ID.
    pub const FOCALTECH_ID: u8 = 0xa8;
    /// `RELEASE_CODE_ID`.
    pub const RELEASE_CODE_ID: u8 = 0xaf;
    /// `STATE`.
    pub const STATE: u8 = 0xbc;
}

/// The event flags in bits 7:6 of `Pn_XH` (application note §3.1.4).
pub mod event {
    /// `00b`: the point has just gone down.
    pub const PRESS_DOWN: u8 = 0b00;
    /// `01b`: the point has just come up.
    pub const LIFT_UP: u8 = 0b01;
    /// `10b`: the point is still down.
    pub const CONTACT: u8 = 0b10;
    /// `11b`: nothing.
    pub const NO_EVENT: u8 = 0b11;
}

/// `PERIODACTIVE`'s default: 16 ms, the datasheet's 60 frames a second.
const DEFAULT_PERIOD_MS: u8 = 0x10;

/// The largest coordinate span a 12-bit position field holds.
const MAX_SPAN: u64 = 4096;

/// `next_event` when nothing is due.
const NO_EVENT: u64 = u64::MAX;

/// Whether the host may write `reg` (the "R/W" rows of §3.1's map).
const fn writable(reg: u8) -> bool {
    matches!(
        reg,
        reg::DEV_MODE
            | reg::TH_GROUP
            | reg::TH_DIFF
            | reg::CTRL
            | reg::TIMEENTERMONITOR
            | reg::PERIODACTIVE
            | reg::PERIODMONITOR
            | reg::RADIAN_VALUE
            ..=reg::DISTANCE_ZOOM | reg::G_MODE | reg::PWR_MODE | reg::STATE
    )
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
    chip_id: u8,
    panel_id: u8,
    firmware_id: u8,
    lib_version: u16,
    weight: u8,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            address: DEFAULT_ADDRESS,
            width: 240,
            height: 320,
            swap_xy: false,
            mirror_x: false,
            mirror_y: false,
            clock_hz: 1_000_000,
            chip_id: 0x06,
            panel_id: 0x11,
            firmware_id: 0x00,
            lib_version: 0x0000,
            weight: 0x20,
        }
    }
}

impl Config {
    /// A display-frame position in the controller's own axes.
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

/// One finger, as the host last put it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Contact {
    down: bool,
    /// Controller-frame coordinates: where it is, or where it came up.
    x: u16,
    y: u16,
    /// It went down since the last scan, so the next scan reports a press
    /// even if it has already come up again.
    latched: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cfg: Config,
    regs: [u8; 256],
    /// The register pointer.
    ptr: u8,
    /// The next written byte selects the register.
    select: bool,
    /// Domain ticks simulated.
    ticks: u64,
    contacts: [Contact; POINTS],
    /// Whether each point was down in the last report.
    reported: [bool; POINTS],
    /// `int` is low.
    int_low: bool,
    /// The tick a trigger-mode pulse ends on, or 0.
    pulse_until: u64,
    /// The tick of the next scan, or 0 while idle.
    next_scan: u64,
}

impl State {
    fn new(cfg: Config) -> State {
        let mut s = State {
            cfg,
            regs: [0; 256],
            ptr: 0,
            select: false,
            ticks: 0,
            contacts: [Contact::default(); POINTS],
            reported: [false; POINTS],
            int_low: false,
            pulse_until: 0,
            next_scan: 0,
        };
        s.reset_registers();
        s
    }

    /// The power-on register file (the "Default Value" column of §3.1).
    fn reset_registers(&mut self) {
        let cfg = self.cfg;
        let r = &mut self.regs;
        r.fill(0);
        r[usize::from(reg::P1_XH)..usize::from(reg::P2_XH) + 6].fill(0xff);
        r[usize::from(reg::CTRL)] = 0x01;
        r[usize::from(reg::TIMEENTERMONITOR)] = 0x0a;
        r[usize::from(reg::PERIODACTIVE)] = DEFAULT_PERIOD_MS;
        r[usize::from(reg::PERIODMONITOR)] = 0x28;
        r[usize::from(reg::RADIAN_VALUE)] = 0x0a;
        r[0x92..=0x95].fill(0x19);
        r[usize::from(reg::DISTANCE_ZOOM)] = 0x32;
        let [hi, lo] = cfg.lib_version.to_be_bytes();
        r[usize::from(reg::LIB_VER_H)] = hi;
        r[usize::from(reg::LIB_VER_L)] = lo;
        r[usize::from(reg::CIPHER)] = cfg.chip_id;
        r[usize::from(reg::G_MODE)] = 0x01;
        r[usize::from(reg::FIRMID)] = cfg.firmware_id;
        r[usize::from(reg::FOCALTECH_ID)] = cfg.panel_id;
        r[usize::from(reg::RELEASE_CODE_ID)] = 0x01;
        r[usize::from(reg::STATE)] = 0x01;
    }

    /// One report period, in domain ticks.
    fn period(&self) -> u64 {
        let ms = u64::from(self.regs[usize::from(reg::PERIODACTIVE)].max(1));
        (self.cfg.clock_hz.saturating_mul(ms) / 1000).max(1)
    }

    /// Whether a scan has anything to say: a finger down, a press not yet
    /// reported, or a lift not yet reported.
    fn active(&self) -> bool {
        (0..POINTS).any(|i| self.contacts[i].down || self.contacts[i].latched || self.reported[i])
    }

    /// Start scanning on the next grid tick, if not already.
    fn wake(&mut self) {
        if self.next_scan == 0 && self.active() {
            let p = self.period();
            self.next_scan = (self.ticks / p + 1).saturating_mul(p);
        }
    }

    /// The tick of the next thing due, or [`NO_EVENT`].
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

    /// One scan at `self.ticks`: write a report and move `int`.
    fn scan(&mut self) {
        let mut down = [(0usize, event::NO_EVENT); POINTS];
        let mut lifting = [(0usize, event::NO_EVENT); POINTS];
        let (mut nd, mut nl) = (0, 0);
        for id in 0..POINTS {
            let c = &mut self.contacts[id];
            let now = c.down || c.latched;
            c.latched = false;
            let was = self.reported[id];
            self.reported[id] = now;
            match (was, now) {
                (false, true) => {
                    down[nd] = (id, event::PRESS_DOWN);
                    nd += 1;
                }
                (true, true) => {
                    down[nd] = (id, event::CONTACT);
                    nd += 1;
                }
                (true, false) => {
                    lifting[nl] = (id, event::LIFT_UP);
                    nl += 1;
                }
                (false, false) => {}
            }
        }
        let weight = self.cfg.weight;
        let mut slot = 0;
        for &(id, flag) in down[..nd].iter().chain(&lifting[..nl]) {
            let c = self.contacts[id];
            let base = usize::from(reg::P1_XH) + slot * 6;
            self.regs[base..base + 6].copy_from_slice(&[
                (flag << 6) | ((c.x >> 8) as u8 & 0x0f),
                c.x as u8,
                ((id as u8) << 4) | ((c.y >> 8) as u8 & 0x0f),
                c.y as u8,
                weight,
                0,
            ]);
            slot += 1;
        }
        for s in slot..POINTS {
            let base = usize::from(reg::P1_XH) + s * 6;
            self.regs[base..base + 6].fill(0xff);
        }
        self.regs[usize::from(reg::GEST_ID)] = 0;
        self.regs[usize::from(reg::TD_STATUS)] = nd as u8;

        if self.regs[usize::from(reg::G_MODE)] == 0 {
            self.int_low = nd > 0;
        } else {
            self.int_low = true;
            self.pulse_until = self.ticks + (self.period() / 2).max(1);
        }

        self.next_scan = if self.active() {
            let p = self.period();
            (self.ticks / p + 1).saturating_mul(p)
        } else {
            0
        };
    }

    fn write_register(&mut self, byte: u8) {
        if writable(self.ptr) {
            self.regs[usize::from(self.ptr)] = byte;
        }
        self.ptr = self.ptr.wrapping_add(1);
    }
}

// ---------------------------------------------------------------------------
// the panel: host object, register file and bus target in one
// ---------------------------------------------------------------------------

/// The touch controller's state, and the host's end of it.
///
/// A named host object (see [`touch`]), so the host and the device meet at
/// it by name before either exists. It is also the part's I²C target: there
/// is one copy of the state and it lives here.
pub struct Panel {
    state: Mutex<State>,
    /// Domain ticks simulated, published for the scheduler's lock-free
    /// question. Mirrors `State::ticks`.
    ticks: AtomicU64,
    /// The next tick something is due on, or [`NO_EVENT`].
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
    /// An unconfigured panel: the FT6206 defaults, nothing touching.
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
    }

    /// Put finger `id` (0 or 1) at display position `(x, y)`, down or up.
    ///
    /// The device end of the record/replay channel — see the [module
    /// docs](self). An `id` past [`POINTS`] is ignored rather than refused:
    /// a recording made against a bigger controller must not abort a replay.
    /// A move with the finger up changes nothing.
    pub fn set(&self, id: usize, down: bool, x: u16, y: u16) {
        if id >= POINTS {
            return;
        }
        // Up to the present first, so the scans before this instant see the
        // finger where it was then. Outside every lock of ours.
        self.sync();
        {
            let mut s = self.state.lock();
            let c = s.contacts[id];
            if !down && !c.down {
                return;
            }
            let (x, y) = s.cfg.transform(x, y);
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
        let (x, y) = {
            let s = self.state.lock();
            (s.contacts[0].x, s.contacts[0].y)
        };
        // Already in the controller's frame: lift without moving it.
        self.lift_raw(0, x, y);
    }

    fn lift_raw(&self, id: usize, x: u16, y: u16) {
        self.sync();
        {
            let mut s = self.state.lock();
            if !s.contacts[id].down {
                return;
            }
            s.contacts[id].down = false;
            s.contacts[id].x = x;
            s.contacts[id].y = y;
            s.wake();
            self.publish(&s);
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    /// Where finger `id` is in the controller's frame, if it is down.
    #[must_use]
    pub fn contact(&self, id: usize) -> Option<(u16, u16)> {
        let s = self.state.lock();
        let c = s.contacts.get(id)?;
        c.down.then_some((c.x, c.y))
    }

    /// Whether `int` is asserted (low).
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.state.lock().int_low
    }

    /// Domain ticks simulated.
    #[must_use]
    pub fn ticks(&self) -> u64 {
        self.ticks.load(Ordering::Relaxed)
    }

    /// One register, without touching the pointer: a debugger's view.
    #[must_use]
    pub fn register(&self, reg: u8) -> u8 {
        self.state.lock().regs[usize::from(reg)]
    }

    fn sync(&self) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            // A refusal is this panel's own catch-up further up the stack;
            // the state is already at that instant.
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    /// Publish what the scheduler may ask for without taking a lock.
    fn publish(&self, s: &State) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        self.next_event.store(s.next_event(), Ordering::Relaxed);
    }

    /// Put `int` at `low`. Never called with the state lock held.
    fn drive(&self, low: bool) {
        // Bind first: the guard must be gone before the wire reaches its sink.
        let out = self.int.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(!low));
        }
    }

    /// Run the part until `target` domain ticks have passed in total.
    ///
    /// One event at a time, with `int` driven after each and the lock
    /// released, so an edge-counting interrupt controller sees every pulse
    /// even when several fall inside one catch-up.
    pub fn advance_to(&self, target: u64) {
        loop {
            let low = {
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
                // A pulse ends before a scan on the same tick starts the next
                // one, so back-to-back reports are still two edges.
                if s.pulse_until != 0 && s.pulse_until <= next {
                    s.pulse_until = 0;
                    s.int_low = false;
                } else {
                    s.scan();
                }
                self.publish(&s);
                s.int_low
            };
            self.drive(low);
        }
    }
}

impl I2cSlave for Panel {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut s = self.state.lock();
        if address != Address::Seven(s.cfg.address) {
            return Ack::Nack;
        }
        s.select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let mut s = self.state.lock();
        if s.select {
            s.select = false;
            s.ptr = byte;
        } else {
            s.write_register(byte);
            // `PERIODACTIVE` may have moved the next scan's grid; the scan
            // already booked stands, and the one after follows the new period.
            self.publish(&s);
        }
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let s = self.state.lock();
        s.regs[usize::from(s.ptr)]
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

// ---------------------------------------------------------------------------
// the record/replay seam
// ---------------------------------------------------------------------------

/// The build's named touch ports.
///
/// The same shape as `keypad::keys`: a *name* travels from the machine file
/// into the device constructor, and the host and the device resolve it
/// against the build's own [`HostObjects`](crate::core::hosts::HostObjects).
///
/// ```text
/// machine file:  object tp "focaltech.ft6x06" { bus = "i2c1", touch = "touch" }
/// device:        touch::attach(props, "touch")  ──┐
/// host:          touch::open(&hosts, "touch")   ──┴─► the same Arc<Panel>
/// ```
pub mod touch {
    use super::{POINTS, Panel};
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a touch port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("touch", make_sink);

    /// The touch port `name` refers to in `hosts`, creating it on first
    /// mention. The host side of the rendezvous.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object already holds
    /// that name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Panel>> {
        hosts.open(KIND, name, Panel::new)
    }

    /// The touch port `name` refers to in the build these properties belong
    /// to. The device side, called from `new(props)`; a `Props` that belongs
    /// to no build gets a private panel.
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

    /// How many bytes one recorded finger movement is: the touch ID, `0` for
    /// up and anything else for down, then X and Y as little-endian `u16`s in
    /// the display's frame.
    ///
    /// A level, like a keypad key's: the payload says where the finger *is*,
    /// and the controller works out press, contact and lift from the change.
    /// A longer payload is several movements, applied in order; a trailing
    /// partial movement is discarded.
    pub const RECORD_BYTES: usize = 6;

    /// One movement, encoded for [`channel`].
    #[must_use]
    pub fn movement(id: u8, down: bool, x: u16, y: u16) -> [u8; RECORD_BYTES] {
        let [x0, x1] = x.to_le_bytes();
        let [y0, y1] = y.to_le_bytes();
        [id, u8::from(down), x0, x1, y0, y1]
    }

    /// The record/replay channel the touch port called `name` is touched
    /// through: `touch:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `panel`.
    ///
    /// No rewind hook: a finger is a level, and the level is part of the
    /// machine snapshot a rewind restores.
    #[must_use]
    pub fn sink(panel: &Arc<Panel>) -> Arc<dyn InputSink> {
        let panel = Arc::clone(panel);
        Arc::new(FnSink::new("touch", move |payload: &[u8]| {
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

    /// [`sink`], reached through the erased handle the host-object table
    /// holds, so a sealed table can wire a panel without being told.
    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Panel>().ok()?))
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An FT6x06 touch controller.
pub struct Ft6x06 {
    panel: Arc<Panel>,
    wires: Arc<SlaveWires>,
    bus: Option<Arc<I2cBus>>,
}

impl fmt::Debug for Ft6x06 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Ft6x06")
            .field("panel", &self.panel)
            .finish_non_exhaustive()
    }
}

impl Ft6x06 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if the touch port is already something else.
    pub fn new(props: &Props) -> Result<Ft6x06> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let width = r.or_range("width", 240u64, 1..=MAX_SPAN)? as u16;
        let height = r.or_range("height", 320u64, 1..=MAX_SPAN)? as u16;
        let swap_xy = r.or("swap-xy", false)?;
        let mirror_x = r.or("mirror-x", false)?;
        let mirror_y = r.or("mirror-y", false)?;
        let clock_hz = r.or_range("clock-hz", 1_000_000u64, 1..=u64::from(u32::MAX))?;
        let chip_id = r.or_range("chip-id", 0x06u64, 0..=0xff)? as u8;
        let panel_id = r.or_range("panel-id", 0x11u64, 0..=0xff)? as u8;
        let firmware_id = r.or_range("firmware-id", 0u64, 0..=0xff)? as u8;
        let lib_version = r.or_range("lib-version", 0u64, 0..=0xffff)? as u16;
        let weight = r.or_range("weight", 0x20u64, 0..=0xff)? as u8;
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
            chip_id,
            panel_id,
            firmware_id,
            lib_version,
            weight,
        });
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        Ok(Ft6x06::with_panel(panel, bus))
    }

    fn with_panel(panel: Arc<Panel>, bus: Option<Arc<I2cBus>>) -> Ft6x06 {
        let wires = Arc::new(SlaveWires::new(Arc::clone(&panel) as Arc<dyn I2cSlave>));
        Ft6x06 { panel, wires, bus }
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
    summary: "a FocalTech FT6x06-class capacitive touch controller on I2C, two points, \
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
            summary: "its seven-bit address (default 0x38)",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the X span it reports, 1 to 4096 (default 240)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "the Y span it reports, 1 to 4096 (default 320)",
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
            summary: "the frequency of its clock domain, to time PERIODACTIVE (default 1 MHz)",
        },
        PropertySpec {
            name: "chip-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "CIPHER: 0x06 FT6206 (default), 0x36 FT6236, 0x64 FT6336",
        },
        PropertySpec {
            name: "panel-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "FOCALTECH_ID, the panel vendor (default 0x11)",
        },
        PropertySpec {
            name: "firmware-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "FIRMID, the firmware version (default 0)",
        },
        PropertySpec {
            name: "lib-version",
            kind: ValueKind::Uint,
            required: false,
            summary: "LIB_VER_H:LIB_VER_L (default 0)",
        },
        PropertySpec {
            name: "weight",
            kind: ValueKind::Uint,
            required: false,
            summary: "the Pn_WEIGHT a finger reports (default 0x20)",
        },
        PropertySpec {
            name: "touch",
            kind: ValueKind::Str,
            required: false,
            summary: "the host touch port fingers arrive through (default \"touch\")",
        },
    ],
    construct: |props| Ok(Box::new(Ft6x06::new(props)?)),
};

impl Device for Ft6x06 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The one outward action: joining the bus.
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.panel.state.lock();
            // Where a person's fingers are is not something a reset changes —
            // `keypad.matrix` makes the same argument — and the tick is not
            // rewound because `Machine::reset` does not rewind clock domains.
            // What was *reported* is gone: the part starts over, so a finger
            // still down reports a fresh press.
            s.reset_registers();
            s.ptr = 0;
            s.select = false;
            s.reported = [false; POINTS];
            for c in &mut s.contacts {
                c.latched = false;
            }
            s.int_low = false;
            s.pulse_until = 0;
            s.next_scan = 0;
            s.wake();
            self.panel.publish(&s);
        }
        self.panel.drive(false);
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.panel.state.lock().clone();
        w.write_bytes(&s.regs)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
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
        w.write_bool(s.int_low)?;
        w.write_u64(s.pulse_until)?;
        w.write_u64(s.next_scan)?;
        self.wires.snapshot().write(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let regs = r.read_bytes()?;
        if regs.len() != 256 {
            return Err(Error::State(String::from(
                "an FT6x06 snapshot with a different register file",
            )));
        }
        let ptr = r.read_u8()?;
        let select = r.read_bool()?;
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
        let int_low = r.read_bool()?;
        let pulse_until = r.read_u64()?;
        let next_scan = r.read_u64()?;
        let bits = SlaveWiresState::read(r)?;
        let low = {
            let mut s = self.panel.state.lock();
            s.regs.copy_from_slice(regs);
            // The identity registers are the properties', not the snapshot's.
            let cfg = s.cfg;
            let [hi, lo] = cfg.lib_version.to_be_bytes();
            s.regs[usize::from(reg::LIB_VER_H)] = hi;
            s.regs[usize::from(reg::LIB_VER_L)] = lo;
            s.regs[usize::from(reg::CIPHER)] = cfg.chip_id;
            s.regs[usize::from(reg::FIRMID)] = cfg.firmware_id;
            s.regs[usize::from(reg::FOCALTECH_ID)] = cfg.panel_id;
            s.ptr = ptr;
            s.select = select;
            s.ticks = ticks;
            s.contacts = contacts;
            s.reported = reported;
            s.int_low = int_low;
            s.pulse_until = pulse_until;
            s.next_scan = next_scan;
            self.panel.publish(&s);
            s.int_low
        };
        self.panel.drive(low);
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
                        "an FT6x06 has `{INT_PIN}`, and `{}`/`{}` when its I2C is wired",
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
            let low = self.panel.state.lock().int_low;
            self.panel.drive(low);
            return;
        }
        self.wires.announce();
    }

    // -- lazily advanced (`ROADMAP.md` §4.2) ---------------------------------

    /// Yes: reports fall on a grid of report periods in virtual time, and
    /// `/INT` pulses on it.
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

impl Instance for Ft6x06 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ft6x06::new(props)?)))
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
        .prop(PropSchema::new("chip-id", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("panel-id", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("firmware-id", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("lib-version", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("weight", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("touch", ValueKind::Str))
        .port(INT_PIN, PortDir::Out)
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireSink};
    use alloc::vec::Vec;

    /// A 1 kHz domain, so a tick is a millisecond and `PERIODACTIVE` is in
    /// ticks.
    fn dev() -> Ft6x06 {
        let props = Props::new().with("clock-hz", 1000u64);
        Ft6x06::new(&props).expect("defaults")
    }

    fn write(d: &Ft6x06, bytes: &[u8]) {
        let t = d.panel();
        assert_eq!(t.address(Address::Seven(0x38), Direction::Write), Ack::Ack);
        for b in bytes {
            t.write(*b);
        }
        t.stop();
    }

    fn read(d: &Ft6x06, reg: u8, n: usize) -> Vec<u8> {
        let t = d.panel();
        t.address(Address::Seven(0x38), Direction::Write);
        t.write(reg);
        t.address(Address::Seven(0x38), Direction::Read);
        let mut out = Vec::new();
        for i in 0..n {
            out.push(t.read());
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
        }
        t.stop();
        out
    }

    /// Counts falling edges on `int`.
    #[derive(Debug, Default)]
    struct Falls {
        count: AtomicU32,
        level: Mutex<Option<Level>>,
    }

    impl WireSink for Falls {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            let mut last = self.level.lock();
            // An undelivered first level is the idle high.
            if last.unwrap_or(Level::High) == Level::High && level == Level::Low {
                self.count.fetch_add(1, Ordering::Relaxed);
            }
            *last = Some(level);
        }
    }

    fn watch(d: &Ft6x06) -> Arc<Falls> {
        let falls = Arc::new(Falls::default());
        let id = WireId(1);
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&falls) as Arc<dyn WireSink>, 0)
            .build_shared();
        d.connect(INT_PIN, WireSource::new(wire, id)).unwrap();
        d.announce(INT_PIN);
        falls
    }

    #[test]
    fn the_identity_registers_read_back() {
        let props = Props::new()
            .with("chip-id", 0x64u64)
            .with("firmware-id", 0x12u64);
        let d = Ft6x06::new(&props).unwrap();
        assert_eq!(read(&d, reg::CIPHER, 1), [0x64]);
        assert_eq!(read(&d, reg::G_MODE, 1), [0x01], "trigger mode by default");
        assert_eq!(read(&d, reg::FIRMID, 1), [0x12]);
        assert_eq!(read(&d, reg::FOCALTECH_ID, 1), [0x11]);
        assert_eq!(read(&d, reg::PERIODMONITOR, 1), [0x28]);
        assert_eq!(
            read(&d, reg::TD_STATUS, 7),
            [0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]
        );
        write(&d, &[reg::CIPHER, 0x99]);
        assert_eq!(read(&d, reg::CIPHER, 1), [0x64], "read-only");
        write(&d, &[reg::TH_GROUP, 0x22]);
        assert_eq!(read(&d, reg::TH_GROUP, 1), [0x22]);
        assert_eq!(
            d.panel().address(Address::Seven(0x39), Direction::Write),
            Ack::Nack
        );
    }

    #[test]
    fn press_and_lift_read_td_status_one_then_zero() {
        let d = dev();
        d.panel().press(100, 200);
        d.advance_to(u64::from(DEFAULT_PERIOD_MS));
        let block = read(&d, reg::TD_STATUS, 7);
        assert_eq!(block[0], 1, "one point down");
        assert_eq!(block[1] >> 6, event::PRESS_DOWN);
        let x = u16::from(block[1] & 0x0f) << 8 | u16::from(block[2]);
        let y = u16::from(block[3] & 0x0f) << 8 | u16::from(block[4]);
        assert_eq!((x, y), (100, 200));
        assert_eq!(block[3] >> 4, 0, "touch ID 0");
        assert_eq!(block[5], 0x20, "the weight");

        d.advance_to(2 * u64::from(DEFAULT_PERIOD_MS));
        assert_eq!(
            read(&d, reg::P1_XH, 1)[0] >> 6,
            event::CONTACT,
            "still down"
        );

        d.panel().release();
        d.advance_to(3 * u64::from(DEFAULT_PERIOD_MS));
        let block = read(&d, reg::TD_STATUS, 7);
        assert_eq!(block[0], 0, "nothing down");
        assert_eq!(block[1] >> 6, event::LIFT_UP);
        let x = u16::from(block[1] & 0x0f) << 8 | u16::from(block[2]);
        assert_eq!(x, 100, "lifted where it was");
        assert_eq!(
            d.next_event_tick(),
            Some(3 * 16 + 8),
            "only the pulse's end"
        );
        d.advance_to(10 * u64::from(DEFAULT_PERIOD_MS));
        assert_eq!(d.next_event_tick(), None, "idle: no scans without a finger");
    }

    #[test]
    fn a_tap_inside_one_period_is_still_a_press_and_a_lift() {
        let d = dev();
        d.advance_to(3);
        d.panel().press(5, 6);
        d.panel().release();
        d.advance_to(16);
        assert_eq!(read(&d, reg::TD_STATUS, 2), [1, event::PRESS_DOWN << 6]);
        d.advance_to(32);
        assert_eq!(read(&d, reg::TD_STATUS, 2), [0, event::LIFT_UP << 6]);
    }

    #[test]
    fn trigger_mode_pulses_once_per_report() {
        let d = dev();
        let falls = watch(&d);
        d.panel().press(1, 1);
        d.advance_to(16 * 5);
        assert_eq!(falls.count.load(Ordering::Relaxed), 5, "one pulse a report");
        d.panel().release();
        d.advance_to(16 * 20);
        assert_eq!(
            falls.count.load(Ordering::Relaxed),
            6,
            "one more for the lift, then quiet"
        );
        assert!(!d.panel().interrupting());

        // Halve the period: twice the pulses.
        write(&d, &[reg::PERIODACTIVE, 8]);
        d.panel().press(1, 1);
        d.advance_to(16 * 20 + 8 * 4);
        assert_eq!(falls.count.load(Ordering::Relaxed), 10);
    }

    #[test]
    fn polling_mode_holds_int_while_touched() {
        let d = dev();
        let falls = watch(&d);
        write(&d, &[reg::G_MODE, 0]);
        d.panel().press(1, 1);
        d.advance_to(16 * 5);
        assert!(d.panel().interrupting());
        assert_eq!(falls.count.load(Ordering::Relaxed), 1, "held, not pulsed");
        d.panel().release();
        d.advance_to(16 * 6);
        assert!(!d.panel().interrupting(), "released at the lift report");
    }

    #[test]
    fn two_fingers_list_the_ones_down_first() {
        let d = dev();
        d.panel().set(0, true, 10, 10);
        d.panel().set(1, true, 20, 20);
        d.advance_to(16);
        let b = read(&d, reg::TD_STATUS, 13);
        assert_eq!(b[0], 2);
        assert_eq!((b[3] >> 4, b[9] >> 4), (0, 1), "IDs in order");
        d.panel().set(0, false, 10, 10);
        d.advance_to(32);
        let b = read(&d, reg::TD_STATUS, 13);
        assert_eq!(b[0], 1);
        assert_eq!(
            (b[1] >> 6, b[3] >> 4),
            (event::CONTACT, 1),
            "the finger still down"
        );
        assert_eq!((b[7] >> 6, b[9] >> 4), (event::LIFT_UP, 0), "then the lift");
        d.advance_to(48);
        let b = read(&d, reg::TD_STATUS, 13);
        assert_eq!(&b[7..13], &[0xff; 6], "an unused slot");
    }

    #[test]
    fn the_mounting_transform_applies_swap_then_mirror() {
        let props = Props::new()
            .with("clock-hz", 1000u64)
            .with("width", 320u64)
            .with("height", 240u64)
            .with("swap-xy", true)
            .with("mirror-x", true);
        let d = Ft6x06::new(&props).unwrap();
        d.panel().press(10, 30);
        assert_eq!(d.panel().contact(0), Some((319 - 30, 10)));
        d.panel().press(1000, 1000);
        assert_eq!(d.panel().contact(0), Some((0, 239)), "clamped to the span");
    }

    #[test]
    fn a_recorded_payload_moves_the_fingers() {
        let d = dev();
        let sink = touch::sink(d.panel());
        let mut payload = Vec::new();
        payload.extend_from_slice(&touch::movement(0, true, 7, 8));
        payload.extend_from_slice(&touch::movement(5, true, 1, 1));
        payload.extend_from_slice(&[1, 1, 0]);
        sink.deliver(&payload);
        assert_eq!(d.panel().contact(0), Some((7, 8)));
        assert_eq!(
            d.panel().contact(1),
            None,
            "partial and unknown are ignored"
        );
    }

    #[test]
    fn a_snapshot_round_trips() {
        let d = dev();
        write(&d, &[reg::PERIODACTIVE, 9]);
        d.panel().press(30, 40);
        d.advance_to(20);
        d.panel().set(1, true, 50, 60);
        let save = |d: &Ft6x06| {
            let mut shape = MachineShape::new();
            shape.add_device("tp", CLASS.name).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut chunk = wr.chunk("tp", CLASS.name, CLASS.version).unwrap();
                d.save(&mut chunk).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let bytes = save(&d);
        let back = dev();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("tp", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.panel.state.lock().clone();
        assert_eq!(restored, *d.panel.state.lock());
        assert_eq!(save(&back), bytes);
        assert_eq!(back.next_event_tick(), d.next_event_tick());
        // And they go on the same way.
        d.advance_to(100);
        back.advance_to(100);
        assert_eq!(save(&back), save(&d));
    }
}
