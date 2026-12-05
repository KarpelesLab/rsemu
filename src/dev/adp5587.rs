//! `adi.adp5587`: an Analog Devices ADP5587 keypad decoder and I/O expander
//! on I²C.
//!
//! The part scans a key matrix of up to eight rows by ten columns by itself
//! and hands its host a queue of debounced *events* — "key 12 went down",
//! "key 12 came up" — with an open-drain `INT` to say the queue is not empty.
//! Any of its eighteen pins a board does not use for the matrix is a
//! general-purpose input or output instead. A firmware that drives a keypad
//! through one has nothing to scan itself: it reads `INT_STAT`, drains the
//! `KEY_EVENT` registers and writes the flag back.
//!
//! # Registers
//!
//! Seven-bit address `0x34` (`ADP5587ACPZ-R7`; the `-1` part answers at `0x30`,
//! which the `address` property covers). The first byte of a write sets the
//! register pointer. Every register resets to zero (data sheet p.15).
//!
//! | Reg | Name | Here |
//! | --- | --- | --- |
//! | `00` | `DEV_ID` | read-only, the `dev-id` property |
//! | `01` | `CFG` | `AUTO_INC`, `GPIEM_CFG`, `OVR_FLOW_M`, `INT_CFG` (stored), and the four interrupt enables |
//! | `02` | `INT_STAT` | `OVR_FLOW_INT`, `K_LCK_INT`, `GPI_INT`, `KE_INT`; write one to clear, and `KE_INT` will not clear while the FIFO holds an event |
//! | `03` | `KEY_LCK_EC_STAT` | `K_LCK_EN` (bit 6) read/write; `LCK2:LCK1` read `11` while it is set; `KEC` the number of events queued |
//! | `04`–`0D` | `KEY_EVENTA`–`J` | a read of **any** of them takes the oldest event out of the FIFO; `0` when it is empty |
//! | `0E`–`10` | `KP_LCK_TMR`, `UNLOCK1`, `UNLOCK2` | storage — see *Not modelled* |
//! | `11`–`13` | `GPIO_INT_STAT1`–`3` | which GPIs have interrupted; cleared by the read |
//! | `14`–`16` | `GPIO_DAT_STAT1`–`3` | the pins' levels: an input's as sensed, an output's as driven |
//! | `17`–`19` | `GPIO_DAT_OUT1`–`3` | the levels an output drives |
//! | `1A`–`1C` | `GPIO_INT_EN1`–`3` | which GPIs may interrupt |
//! | `1D`–`1F` | `KP_GPIO1`–`3` | a set bit gives the pin to the key matrix |
//! | `20`–`22` | `GPI_EM_REG1`–`3` | a set bit sends the GPI's changes to the event FIFO instead |
//! | `23`–`25` | `GPIO_DIR1`–`3` | a set bit makes the pin an output |
//! | `26`–`28` | `GPIO_INT_LVL1`–`3` | a set bit makes high the GPI's active level |
//! | `29`–`2B` | `DEBOUNCE_DIS1`–`3` | storage — see *Not modelled* |
//! | `2C`–`2E` | `GPIO_PULL1`–`3` | a set bit turns the pin's pull-up **off** |
//! | other | | reads `0`, writes ignored |
//!
//! In each bank of three the first register holds `R0`–`R7` in bits 0–7, the
//! second `C0`–`C7`, the third `C8` and `C9` in bits 0–1.
//!
//! A read moves the pointer on after each byte only while `CFG.AUTO_INC` is
//! set; otherwise a burst rereads the same register — which, on a
//! `KEY_EVENT` register, is the way to drain the FIFO. The part does not do
//! burst writes (Table 17), so every byte of a write after the pointer goes
//! to the one register.
//!
//! # Keys and events
//!
//! Key `R`×10 + `C` + 1 is the switch between row `R` and column `C`, so `1`
//! to `80` (Table 9). An event byte is that number with bit 7 set for a press
//! and clear for a release. A key is reported only if both its row and its
//! column are given to the matrix in `KP_GPIO`.
//!
//! **Debounce.** The part samples the matrix every 25 ms and believes a key
//! only once two samples in a row agree (pp.8–9). The model samples on a grid
//! of scan periods from tick 0 of its clock domain and reports a change at
//! the second sample that sees it, so a press lands 25 to 50 ms after it
//! happens and a tap shorter than a scan period can be lost, as on the part.
//! The domain's frequency is the `clock-hz` property, because a device does
//! not own a frequency (`atmel.at24c`, `focaltech.ft6x06`): the period is
//! `clock-hz × 25 / 1000` ticks, at least one. **The scheduler owns the
//! time**: the device is *lazily advanced* (`ROADMAP.md` §4.2), publishing
//! the tick of its next scan, and is idle — no event at all — while no key is
//! moving.
//!
//! **The FIFO** is ten deep. An event that finds it full sets `OVR_FLOW_INT`
//! and is dropped, or — with `CFG.OVR_FLOW_M` set — pushes the oldest event
//! out (Table 17). Every event sets `KE_INT`; a GPI event does too, since it
//! arrives through the same queue.
//!
//! **Lock.** While `K_LCK_EN` is set no key event is recorded, and no GPI
//! event either if `GPIEM_CFG` is set.
//!
//! # `INT`
//!
//! The `int` output, active low (open drain), is low while any flag in
//! `INT_STAT` is set whose enable in `CFG` is set — bit for bit, the low
//! nibbles of the two registers line up (Fig. 13).
//!
//! # GPIOs
//!
//! Pins `r0`…`r7` and `c0`…`c9` are the part's eighteen pins as wires. A pin
//! given to the matrix drives nothing (the matrix is not modelled
//! electrically: keys come from the host, below). Otherwise a pin with its
//! `GPIO_DIR` bit set drives its `GPIO_DAT_OUT` level, and an input presents
//! its pull-up unless `GPIO_PULL` turns it off. An input crossing into its
//! active level (`GPIO_INT_LVL`) queues a press event numbered 97 + pin
//! (`R0` = 97 … `C9` = 114) if its `GPI_EM` bit is set, and a release when it
//! leaves it; otherwise, with its `GPIO_INT_EN` bit set, it sets its
//! `GPIO_INT_STAT` bit and `GPI_INT`.
//!
//! # Host input and determinism
//!
//! Which keys a person holds is a non-deterministic input, so it crosses into
//! the machine through the record/replay seam (`ROADMAP.md` §4.5), the way
//! `keypad.matrix`'s keys and `focaltech.ft6x06`'s fingers do: the part's
//! state lives in a **named host object**, [`Decoder`], opened by name from
//! `new(props)` (the `keys` property, default `"keys"`). [`keys::channel`] is
//! the channel a recorder registers, [`keys::sink`] applies a recorded
//! payload, and a sealed host table wires it up by itself.
//!
//! # Not modelled
//!
//! The lock/unlock sequence and its timers (`KP_LCK_TMR`, `UNLOCK1`,
//! `UNLOCK2`, `K_LCK_INT`, which the issue that asked for this part leaves
//! out); the 275 µs GPI debounce (`DEBOUNCE_DIS` is storage, and a GPI acts on
//! the level at once); `INT_CFG`'s 275 µs deassertion when a flag is cleared
//! with its cause still pending (stored; `INT` simply stays low); the
//! "read twice to clear" of `GPIO_DAT_STAT` (it reads the levels); the scan
//! that the first row going low starts (scans fall on the grid); and the key
//! matrix's electrical side — ghosting, pins driven while scanning.
//!
//! # Sources
//!
//! Analog Devices, *ADP5587 Mobile I/O Expander and QWERTY Keypad Controller*,
//! data sheet Rev. E: the address (p.14, Figs. 16–18), the register map and
//! reset values (Table 15, p.15), `CFG` (Table 17), `INT_STAT` (Table 18),
//! `KEY_LCK_EC_STAT` (Table 19), the event registers and the FIFO (Table 20,
//! p.9), key numbering (Table 9, Tables 12–13), the scan and debounce timing
//! (pp.8–9), the GPIO registers (Tables 24–33) and the interrupt logic
//! (Fig. 13, p.13). No driver of any licence and no emulator source was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Drive, Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;
use crate::machine::validate::port_index;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "adi.adp5587";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The address the `ADP5587ACPZ-R7` answers at.
pub const DEFAULT_ADDRESS: u8 = 0x34;

/// The interrupt output, active low.
pub const INT_PIN: &str = "int";

/// The prefix of the row pins, `r0`…`r7`.
pub const ROW_PORT: &str = "r";

/// The prefix of the column pins, `c0`…`c9`.
pub const COL_PORT: &str = "c";

/// The host key port a part opens when the machine file names none.
pub const DEFAULT_KEYS_PORT: &str = "keys";

/// How many rows the matrix has at most.
pub const ROWS: usize = 8;

/// How many columns.
pub const COLS: usize = 10;

/// How many keys: `ROWS × COLS`, numbered `1..=KEYS`.
pub const KEYS: usize = ROWS * COLS;

/// How many pins: the rows, then the columns.
pub const PINS: usize = ROWS + COLS;

/// The event number of the GPI on pin `R0`; pin `n` is this plus `n`.
pub const GPI_EVENT_BASE: u8 = 97;

/// How deep the event FIFO is.
pub const FIFO_DEPTH: usize = 10;

/// The milliseconds between two scans of the matrix (data sheet p.8).
const SCAN_MS: u64 = 25;

/// `next_event` when nothing is due.
const NO_EVENT: u64 = u64::MAX;

/// The register addresses, Table 15.
pub mod reg {
    /// `DEV_ID`.
    pub const DEV_ID: u8 = 0x00;
    /// `CFG`.
    pub const CFG: u8 = 0x01;
    /// `INT_STAT`.
    pub const INT_STAT: u8 = 0x02;
    /// `KEY_LCK_EC_STAT`.
    pub const KEY_LCK_EC_STAT: u8 = 0x03;
    /// `KEY_EVENTA`, the first of ten.
    pub const KEY_EVENTA: u8 = 0x04;
    /// `KEY_EVENTJ`, the last.
    pub const KEY_EVENTJ: u8 = 0x0d;
    /// `KP_LCK_TMR`.
    pub const KP_LCK_TMR: u8 = 0x0e;
    /// `GPIO_INT_STAT1`.
    pub const GPIO_INT_STAT1: u8 = 0x11;
    /// `GPIO_DAT_STAT1`.
    pub const GPIO_DAT_STAT1: u8 = 0x14;
    /// `GPIO_DAT_OUT1`.
    pub const GPIO_DAT_OUT1: u8 = 0x17;
    /// `GPIO_INT_EN1`.
    pub const GPIO_INT_EN1: u8 = 0x1a;
    /// `KP_GPIO1`.
    pub const KP_GPIO1: u8 = 0x1d;
    /// `GPI_EM_REG1`.
    pub const GPI_EM_REG1: u8 = 0x20;
    /// `GPIO_DIR1`.
    pub const GPIO_DIR1: u8 = 0x23;
    /// `GPIO_INT_LVL1`.
    pub const GPIO_INT_LVL1: u8 = 0x26;
    /// `DEBOUNCE_DIS1`.
    pub const DEBOUNCE_DIS1: u8 = 0x29;
    /// `GPIO_PULL1`.
    pub const GPIO_PULL1: u8 = 0x2c;
    /// The last register.
    pub const LAST: u8 = 0x2e;
}

/// `CFG`'s bits (Table 17).
pub mod cfg {
    /// Burst reads move the pointer on.
    pub const AUTO_INC: u8 = 1 << 7;
    /// GPI events are not queued while the keypad is locked.
    pub const GPIEM_CFG: u8 = 1 << 6;
    /// A full FIFO drops its oldest event for a new one.
    pub const OVR_FLOW_M: u8 = 1 << 5;
    /// `INT` pulses off for 275 µs on a clear with a cause pending (stored).
    pub const INT_CFG: u8 = 1 << 4;
    /// The overflow interrupt is enabled.
    pub const OVR_FLOW_IEN: u8 = 1 << 3;
    /// The keypad-lock interrupt is enabled.
    pub const K_LCK_IM: u8 = 1 << 2;
    /// The GPI interrupt is enabled.
    pub const GPI_IEN: u8 = 1 << 1;
    /// The key-event interrupt is enabled.
    pub const KE_IEN: u8 = 1 << 0;
}

/// `INT_STAT`'s bits (Table 18), which line up with `CFG`'s enables.
pub mod int {
    /// The FIFO overflowed.
    pub const OVR_FLOW_INT: u8 = 1 << 3;
    /// The keypad-lock interrupt.
    pub const K_LCK_INT: u8 = 1 << 2;
    /// A GPI interrupted.
    pub const GPI_INT: u8 = 1 << 1;
    /// An event was queued.
    pub const KE_INT: u8 = 1 << 0;
}

/// `KEY_LCK_EC_STAT`'s lock enable.
const K_LCK_EN: u8 = 1 << 6;
/// `LCK2:LCK1`, read `11` while locked.
const LCK_BITS: u8 = 0b11 << 4;
/// An event byte's press flag.
pub const PRESS: u8 = 1 << 7;

/// How many registers the file holds.
const REGS: usize = reg::LAST as usize + 1;

/// The bit of `pin` in a bank of three registers starting at `base`:
/// `(register, mask)`.
const fn pin_bit(base: u8, pin: usize) -> (usize, u8) {
    if pin < ROWS {
        (base as usize, 1 << pin)
    } else if pin < ROWS + 8 {
        (base as usize + 1, 1 << (pin - ROWS))
    } else {
        (base as usize + 2, 1 << (pin - ROWS - 8))
    }
}

/// Whether `reg` takes a write from the host.
const fn writable(reg: u8) -> bool {
    matches!(reg, 0x01..=0x03 | 0x0e..=0x10 | 0x17..=0x2e)
}

/// The construction-time facts.
#[derive(Debug, Clone, Copy)]
struct Config {
    address: u8,
    dev_id: u8,
    /// Ticks between two scans.
    period: u64,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            address: DEFAULT_ADDRESS,
            dev_id: 0,
            period: SCAN_MS,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: [u8; REGS],
    /// Oldest first.
    fifo: Vec<u8>,
    ptr: u8,
    select: bool,
    /// What the host holds, key number − 1.
    held: [bool; KEYS],
    /// What the last scan saw.
    sample: [bool; KEYS],
    /// What the part has reported.
    debounced: [bool; KEYS],
    /// Each pin's level as sensed, bit per pin. Unwired pins read high.
    inputs: u32,
    /// Each GPI's last active state, bit per pin.
    active: u32,
    ticks: u64,
    /// The tick of the next scan, or [`NO_EVENT`] while no key moves.
    next_scan: u64,
}

impl State {
    fn new() -> State {
        State {
            regs: [0; REGS],
            fifo: Vec::with_capacity(FIFO_DEPTH),
            ptr: 0,
            select: false,
            held: [false; KEYS],
            sample: [false; KEYS],
            debounced: [false; KEYS],
            inputs: (1 << PINS) - 1,
            active: 0,
            ticks: 0,
            next_scan: NO_EVENT,
        }
    }

    fn bit(&self, base: u8, pin: usize) -> bool {
        let (r, m) = pin_bit(base, pin);
        self.regs[r] & m != 0
    }

    fn locked(&self) -> bool {
        self.regs[usize::from(reg::KEY_LCK_EC_STAT)] & K_LCK_EN != 0
    }

    /// Whether `int` is low.
    fn asserted(&self) -> bool {
        self.regs[usize::from(reg::INT_STAT)] & self.regs[usize::from(reg::CFG)] & 0x0f != 0
    }

    /// Queue one event, overflowing as `CFG` says.
    fn push(&mut self, event: u8) {
        let cfg = self.regs[usize::from(reg::CFG)];
        if self.fifo.len() >= FIFO_DEPTH {
            self.regs[usize::from(reg::INT_STAT)] |= int::OVR_FLOW_INT;
            if cfg & cfg::OVR_FLOW_M == 0 {
                return;
            }
            self.fifo.remove(0);
        }
        self.fifo.push(event);
        self.regs[usize::from(reg::INT_STAT)] |= int::KE_INT;
    }

    /// A register as the host reads it, without side effects.
    fn value(&self, r: u8) -> u8 {
        match r {
            reg::KEY_LCK_EC_STAT => {
                let stored = self.regs[usize::from(r)] & K_LCK_EN;
                let lck = if stored != 0 { LCK_BITS } else { 0 };
                stored | lck | self.fifo.len() as u8
            }
            reg::KEY_EVENTA..=reg::KEY_EVENTJ => self.fifo.first().copied().unwrap_or(0),
            0x14..=0x16 => {
                let mut v = 0;
                for pin in 0..PINS {
                    let (rr, m) = pin_bit(reg::GPIO_DAT_STAT1, pin);
                    if rr == usize::from(r) && self.level(pin) {
                        v |= m;
                    }
                }
                v
            }
            _ if usize::from(r) < REGS => self.regs[usize::from(r)],
            _ => 0,
        }
    }

    /// Whether `pin` is an output.
    fn output(&self, pin: usize) -> bool {
        !self.bit(reg::KP_GPIO1, pin) && self.bit(reg::GPIO_DIR1, pin)
    }

    /// The level `pin` is at: an output's as driven, an input's as sensed.
    fn level(&self, pin: usize) -> bool {
        if self.output(pin) {
            self.bit(reg::GPIO_DAT_OUT1, pin)
        } else {
            self.inputs & (1 << pin) != 0
        }
    }

    /// The drive each pin presents.
    fn drive_of(&self, pin: usize) -> Drive {
        if self.bit(reg::KP_GPIO1, pin) {
            Drive::HiZ
        } else if self.bit(reg::GPIO_DIR1, pin) {
            Drive::strong(Level::from_bool(self.bit(reg::GPIO_DAT_OUT1, pin)))
        } else if self.bit(reg::GPIO_PULL1, pin) {
            Drive::HiZ
        } else {
            Drive::WeakHigh
        }
    }

    /// A read by the host: the value, and the FIFO and clear-on-read side
    /// effects.
    fn read(&mut self) -> u8 {
        let r = self.ptr;
        let v = self.value(r);
        match r {
            reg::KEY_EVENTA..=reg::KEY_EVENTJ => {
                if !self.fifo.is_empty() {
                    self.fifo.remove(0);
                }
            }
            0x11..=0x13 => self.regs[usize::from(r)] = 0,
            _ => {}
        }
        v
    }

    fn write(&mut self, byte: u8) {
        let r = self.ptr;
        if !writable(r) {
            return;
        }
        match r {
            reg::INT_STAT => {
                let mut clear = byte & 0x0f;
                // KE_INT stays while an event is queued (Table 18).
                if !self.fifo.is_empty() {
                    clear &= !int::KE_INT;
                }
                self.regs[usize::from(r)] &= !clear;
            }
            reg::KEY_LCK_EC_STAT => self.regs[usize::from(r)] = byte & K_LCK_EN,
            _ => self.regs[usize::from(r)] = byte,
        }
        // A pin that stops being an input stops being an active GPI.
        for pin in 0..PINS {
            if self.output(pin) || self.bit(reg::KP_GPIO1, pin) {
                self.active &= !(1 << pin);
            }
        }
    }

    /// The level sensed on `pin` changed.
    fn sense(&mut self, pin: usize, high: bool) {
        if high {
            self.inputs |= 1 << pin;
        } else {
            self.inputs &= !(1 << pin);
        }
        if self.output(pin) || self.bit(reg::KP_GPIO1, pin) {
            return;
        }
        let active = high == self.bit(reg::GPIO_INT_LVL1, pin);
        let was = self.active & (1 << pin) != 0;
        if active == was {
            return;
        }
        if active {
            self.active |= 1 << pin;
        } else {
            self.active &= !(1 << pin);
        }
        if self.bit(reg::GPI_EM_REG1, pin) {
            let gated = self.locked() && self.regs[usize::from(reg::CFG)] & cfg::GPIEM_CFG != 0;
            if !gated {
                let number = GPI_EVENT_BASE + pin as u8;
                self.push(if active { PRESS | number } else { number });
            }
        } else if active && self.bit(reg::GPIO_INT_EN1, pin) {
            let (r, m) = pin_bit(reg::GPIO_INT_STAT1, pin);
            self.regs[r] |= m;
            self.regs[usize::from(reg::INT_STAT)] |= int::GPI_INT;
        }
    }

    /// Whether a key is still settling, so another scan is owed.
    fn moving(&self) -> bool {
        (0..KEYS).any(|k| self.held[k] != self.debounced[k] || self.sample[k] != self.held[k])
    }

    /// Book the next scan if a key is moving and none is booked.
    fn wake(&mut self, period: u64) {
        if self.next_scan == NO_EVENT && self.moving() {
            self.next_scan = (self.ticks / period + 1).saturating_mul(period);
        }
    }

    /// Whether the key `k` (0-based) is wired into the matrix.
    fn in_matrix(&self, k: usize) -> bool {
        let (row, col) = (k / COLS, k % COLS);
        self.bit(reg::KP_GPIO1, row) && self.bit(reg::KP_GPIO1, ROWS + col)
    }

    /// One scan of the matrix.
    fn scan(&mut self, period: u64) {
        for k in 0..KEYS {
            let now = self.held[k];
            if now == self.sample[k] && now != self.debounced[k] {
                self.debounced[k] = now;
                if self.in_matrix(k) && !self.locked() {
                    let number = k as u8 + 1;
                    self.push(if now { PRESS | number } else { number });
                }
            }
            self.sample[k] = now;
        }
        self.next_scan = if self.moving() {
            self.next_scan.saturating_add(period)
        } else {
            NO_EVENT
        };
    }
}

// ---------------------------------------------------------------------------
// the decoder: host object, register file and bus target in one
// ---------------------------------------------------------------------------

/// The keypad decoder's state, and the host's end of it.
///
/// A named host object (see [`keys`]), so the host and the device meet at it
/// by name before either exists. It is also the part's I²C target: there is
/// one copy of the state and it lives here.
pub struct Decoder {
    cfg: Mutex<Config>,
    state: Mutex<State>,
    /// Domain ticks simulated, for the scheduler's lock-free question.
    ticks: AtomicU64,
    /// The next tick something is due on, or [`NO_EVENT`].
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
    int: Mutex<Option<WireSource>>,
    pins: Mutex<[Option<WireSource>; PINS]>,
}

impl fmt::Debug for Decoder {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Decoder")
            .field("ticks", &self.ticks.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

impl Default for Decoder {
    fn default() -> Decoder {
        Decoder::new()
    }
}

impl Decoder {
    /// A decoder at its defaults, nothing held.
    #[must_use]
    pub fn new() -> Decoder {
        Decoder {
            cfg: Mutex::with_rank(LockRank::LEAF, Config::default()),
            state: Mutex::with_rank(LockRank::DEVICE, State::new()),
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            int: Mutex::with_rank(LockRank::WIRE, None),
            pins: Mutex::with_rank(LockRank::WIRE, [const { None }; PINS]),
        }
    }

    fn config(&self) -> Config {
        *self.cfg.lock()
    }

    /// Hold (`true`) or release key `number`, `1..=80` (row × 10 + column +
    /// 1).
    ///
    /// The device end of the record/replay channel — see the [module
    /// docs](self). A number outside the matrix is ignored rather than
    /// refused: a recording must not abort a replay.
    pub fn set(&self, number: u8, down: bool) {
        let k = usize::from(number);
        if k == 0 || k > KEYS {
            return;
        }
        // Up to the present first, so the scans before this instant see the
        // key where it was then. Outside every lock of ours.
        self.sync();
        let period = self.config().period;
        {
            let mut s = self.state.lock();
            if s.held[k - 1] == down {
                return;
            }
            s.held[k - 1] = down;
            s.wake(period);
            self.publish(&s);
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    /// Hold or release the key at `row`, `col`.
    pub fn press(&self, row: usize, col: usize, down: bool) {
        if row < ROWS && col < COLS {
            self.set((row * COLS + col + 1) as u8, down);
        }
    }

    /// Whether the host holds key `number`.
    #[must_use]
    pub fn held(&self, number: u8) -> bool {
        let k = usize::from(number);
        (1..=KEYS).contains(&k) && self.state.lock().held[k - 1]
    }

    /// The events queued, oldest first.
    #[must_use]
    pub fn events(&self) -> Vec<u8> {
        self.state.lock().fifo.clone()
    }

    /// Whether `int` is asserted (low).
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.state.lock().asserted()
    }

    /// Domain ticks simulated.
    #[must_use]
    pub fn ticks(&self) -> u64 {
        self.ticks.load(Ordering::Relaxed)
    }

    /// One register as a read would return it, without the read's effects:
    /// a debugger's view.
    #[must_use]
    pub fn register(&self, r: u8) -> u8 {
        self.state.lock().value(r)
    }

    fn sync(&self) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            // A refusal is this part's own catch-up further up the stack; the
            // state is already at that instant.
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    fn publish(&self, s: &State) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        self.next_event.store(s.next_scan, Ordering::Relaxed);
    }

    /// Put `int` and every GPIO where the state says. Never called with the
    /// state lock held.
    fn drive(&self) {
        let (low, drives) = {
            let s = self.state.lock();
            let mut drives = [Drive::HiZ; PINS];
            for (pin, d) in drives.iter_mut().enumerate() {
                *d = s.drive_of(pin);
            }
            (s.asserted(), drives)
        };
        // Bind first: the guards must be gone before a wire reaches its sink.
        let out = self.int.lock().clone();
        if let Some(out) = out {
            out.set(Level::from_bool(!low));
        }
        let pins = self.pins.lock().clone();
        for (pin, source) in pins.iter().enumerate() {
            if let Some(source) = source {
                source.drive(drives[pin]);
            }
        }
    }

    /// Run the part until `target` domain ticks have passed in total.
    pub fn advance_to(&self, target: u64) {
        let period = self.config().period;
        loop {
            {
                let mut s = self.state.lock();
                if target < s.ticks {
                    return;
                }
                let next = s.next_scan;
                if next > target {
                    s.ticks = target;
                    self.publish(&s);
                    return;
                }
                s.ticks = next;
                s.scan(period);
                self.publish(&s);
            }
            self.drive();
        }
    }
}

impl I2cSlave for Decoder {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.config().address) {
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
                s.write(byte);
            }
        }
        self.drive();
        Ack::Ack
    }

    fn read(&self) -> u8 {
        self.state.lock().read()
    }

    fn read_ack(&self, _ack: Ack) {
        let mut s = self.state.lock();
        if s.regs[usize::from(reg::CFG)] & cfg::AUTO_INC != 0 {
            s.ptr = s.ptr.wrapping_add(1);
        }
    }

    fn stop(&self) {
        self.state.lock().select = false;
    }

    fn peek(&self) -> u8 {
        let s = self.state.lock();
        s.value(s.ptr)
    }
}

/// The GPIO pins as nets see them; the line is the pin number.
struct PinSink {
    decoder: Arc<Decoder>,
}

impl fmt::Debug for PinSink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("PinSink")
    }
}

impl WireSink for PinSink {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        let pin = line as usize;
        if pin >= PINS {
            return;
        }
        self.decoder.state.lock().sense(pin, level.is_high());
        self.decoder.drive();
    }
}

// ---------------------------------------------------------------------------
// the record/replay seam
// ---------------------------------------------------------------------------

/// The build's named key ports.
///
/// The same shape as `keypad::keys` and `ft6x06::touch`: a *name* travels from
/// the machine file into the device constructor, and the host and the device
/// resolve it against the build's own
/// [`HostObjects`](crate::core::hosts::HostObjects).
///
/// ```text
/// machine file:  object kp "adi.adp5587" { bus = "i2c1", keys = "keys" }
/// device:        keys::attach(props, "keys")  ──┐
/// host:          keys::open(&hosts, "keys")   ──┴─► the same Arc<Decoder>
/// ```
pub mod keys {
    use super::Decoder;
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a key port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("adp5587-keys", make_sink);

    /// The key port `name` refers to in `hosts`, creating it on first
    /// mention. The host side of the rendezvous.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object already holds
    /// that name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Decoder>> {
        hosts.open(KIND, name, Decoder::new)
    }

    /// The key port `name` refers to in the build these properties belong
    /// to. The device side, called from `new(props)`; a `Props` that belongs
    /// to no build gets a private decoder.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Decoder>> {
        props.host(KIND, name, Decoder::new)
    }

    /// The key port called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Decoder>>> {
        hosts.get(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// How many bytes one recorded key movement is: the key number (`1` to
    /// `80`), then `0` for released and anything else for held.
    ///
    /// A level, as `keypad.matrix`'s: the payload says where the key *is*,
    /// and the part's own scan turns that into press and release events. A
    /// longer payload is several movements, applied in order; a trailing odd
    /// byte is discarded.
    pub const RECORD_BYTES: usize = 2;

    /// The record/replay channel the key port called `name` is pressed
    /// through: `adp5587-keys:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `decoder`.
    ///
    /// No rewind hook: a key is a level, and the level is part of the machine
    /// snapshot a rewind restores.
    #[must_use]
    pub fn sink(decoder: &Arc<Decoder>) -> Arc<dyn InputSink> {
        let decoder = Arc::clone(decoder);
        Arc::new(FnSink::new("adp5587-keys", move |payload: &[u8]| {
            let (movements, _odd) = payload.as_chunks::<RECORD_BYTES>();
            for [number, down] in movements {
                decoder.set(*number, *down != 0);
            }
        }))
    }

    /// [`sink`], reached through the erased handle the host-object table
    /// holds, so a sealed table can wire a decoder without being told.
    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Decoder>().ok()?))
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An ADP5587 keypad decoder.
pub struct Adp5587 {
    decoder: Arc<Decoder>,
    bus: Option<Arc<I2cBus>>,
    /// The pin sink handed to nets, which hold it only weakly.
    pin: Arc<PinSink>,
}

impl fmt::Debug for Adp5587 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Adp5587")
            .field("decoder", &self.decoder)
            .finish_non_exhaustive()
    }
}

impl Adp5587 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if the key port is already something else.
    pub fn new(props: &Props) -> Result<Adp5587> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let dev_id = r.or_range("dev-id", 0u64, 0..=0xff)? as u8;
        let clock_hz = r.or_range("clock-hz", 1000u64, 1..=u64::from(u32::MAX))?;
        let port = r.or_str("keys", DEFAULT_KEYS_PORT)?.to_string();
        r.finish()?;

        let decoder = keys::attach(props, &port)?;
        *decoder.cfg.lock() = Config {
            address,
            dev_id,
            period: (clock_hz * SCAN_MS / 1000).max(1),
        };
        {
            let mut s = decoder.state.lock();
            s.regs[usize::from(reg::DEV_ID)] = dev_id;
        }
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        Ok(Adp5587::with_decoder(decoder, bus))
    }

    /// One at its defaults on `bus`, with a private key port: what a test
    /// builds.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>) -> Adp5587 {
        Adp5587::with_decoder(Arc::new(Decoder::new()), bus)
    }

    fn with_decoder(decoder: Arc<Decoder>, bus: Option<Arc<I2cBus>>) -> Adp5587 {
        Adp5587 {
            pin: Arc::new(PinSink {
                decoder: Arc::clone(&decoder),
            }),
            decoder,
            bus,
        }
    }

    /// The decoder this device is: the host end of the seam.
    #[must_use]
    pub fn decoder(&self) -> &Arc<Decoder> {
        &self.decoder
    }

    /// This part as a bus device.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.decoder) as Arc<dyn I2cSlave>
    }

    /// The pin number a port names: `r0`…`r7` are 0–7, `c0`…`c9` 8–17.
    fn pin_of(port: &str) -> Option<usize> {
        if let Some(i) = port_index(port, ROW_PORT, ROWS as u32) {
            return Some(i as usize);
        }
        port_index(port, COL_PORT, COLS as u32).map(|i| ROWS + i as usize)
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an Analog Devices ADP5587 I2C keypad decoder and I/O expander: an 8x10 matrix \
              fed by a host key port, a debounced event FIFO, INT and 18 GPIOs",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus it sits on, by name",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "its seven-bit address (default 0x34; the -1 part is 0x30)",
        },
        PropertySpec {
            name: "dev-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "what DEV_ID reads (default 0: the data sheet prints only `0000 XXXX`)",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the frequency of its clock domain, to time the 25 ms scan (default 1 kHz)",
        },
        PropertySpec {
            name: "keys",
            kind: ValueKind::Str,
            required: false,
            summary: "the host key port presses arrive through (default \"keys\")",
        },
    ],
    construct: |props| Ok(Box::new(Adp5587::new(props)?)),
};

impl Device for Adp5587 {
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
        let dev_id = self.decoder.config().dev_id;
        {
            let mut s = self.decoder.state.lock();
            // The keys are the person's and the pins' levels the board's; the
            // tick is not rewound because a reset does not rewind a domain.
            // What the part had seen is gone, and a key still held is not
            // reported again: after a reset no pin belongs to the matrix.
            let mut fresh = State::new();
            fresh.regs[usize::from(reg::DEV_ID)] = dev_id;
            fresh.held = s.held;
            fresh.sample = s.held;
            fresh.debounced = s.held;
            fresh.inputs = s.inputs;
            fresh.ticks = s.ticks;
            *s = fresh;
            self.decoder.publish(&s);
        }
        self.decoder.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.decoder.state.lock().clone();
        w.write_bytes(&s.regs)?;
        w.write_bytes(&s.fifo)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        for keys in [&s.held, &s.sample, &s.debounced] {
            w.write_bytes(&pack(keys))?;
        }
        w.write_u32(s.inputs)?;
        w.write_u32(s.active)?;
        w.write_u64(s.ticks)?;
        w.write_u64(s.next_scan)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bad = |what: &str| Error::State(alloc::format!("an ADP5587 snapshot with {what}"));
        let mut s = State::new();
        let regs = r.read_bytes()?;
        if regs.len() != REGS {
            return Err(bad("a different register file"));
        }
        s.regs.copy_from_slice(regs);
        // The identity is the property's, not the snapshot's.
        s.regs[usize::from(reg::DEV_ID)] = self.decoder.config().dev_id;
        let fifo = r.read_bytes()?;
        if fifo.len() > FIFO_DEPTH {
            return Err(bad("more events than the FIFO holds"));
        }
        s.fifo = fifo.to_vec();
        s.ptr = r.read_u8()?;
        s.select = r.read_bool()?;
        for keys in [&mut s.held, &mut s.sample, &mut s.debounced] {
            let packed = r.read_bytes()?;
            if packed.len() != KEYS / 8 {
                return Err(bad("a different key matrix"));
            }
            unpack(packed, keys);
        }
        s.inputs = r.read_u32()? & ((1 << PINS) - 1);
        s.active = r.read_u32()? & ((1 << PINS) - 1);
        s.ticks = r.read_u64()?;
        s.next_scan = r.read_u64()?;
        {
            let mut st = self.decoder.state.lock();
            *st = s;
            self.decoder.publish(&st);
        }
        self.decoder.drive();
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let pin = Adp5587::pin_of(port)?;
        Some(SinkPin {
            sink: Arc::clone(&self.pin) as Arc<dyn WireSink>,
            line: pin as u32,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == INT_PIN {
            *self.decoder.int.lock() = Some(source);
            return Ok(());
        }
        match Adp5587::pin_of(port) {
            Some(pin) => {
                self.decoder.pins.lock()[pin] = Some(source);
                Ok(())
            }
            None => Err(Error::Config {
                at: port.to_string(),
                message: String::from(
                    "an ADP5587 drives `int` and its GPIOs `r0`-`r7` and `c0`-`c9`",
                ),
            }),
        }
    }

    fn announce(&self, _port: &str) {
        // `int` idles high and an input presents its pull-up; a fresh net is
        // low.
        self.decoder.drive();
    }

    // -- lazily advanced (`ROADMAP.md` §4.2) ---------------------------------

    /// Yes: the matrix is scanned on a 25 ms grid in virtual time.
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.decoder.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.decoder.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.decoder.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.decoder.lazy.lock() = Some(handle);
    }
}

impl Instance for Adp5587 {}

/// Pack a key set into bytes, key 1 in bit 0 of byte 0.
fn pack(keys: &[bool; KEYS]) -> [u8; KEYS / 8] {
    let mut out = [0u8; KEYS / 8];
    for (k, &on) in keys.iter().enumerate() {
        if on {
            out[k / 8] |= 1 << (k % 8);
        }
    }
    out
}

fn unpack(bytes: &[u8], keys: &mut [bool; KEYS]) {
    for (k, key) in keys.iter_mut().enumerate() {
        *key = bytes[k / 8] & (1 << (k % 8)) != 0;
    }
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Adp5587::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("dev-id", ValueKind::Uint).range(0, 0xff))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .prop(PropSchema::new("keys", ValueKind::Str))
        .port(INT_PIN, PortDir::Out);
    for row in 0..ROWS {
        schema = schema.port(alloc::format!("{ROW_PORT}{row}"), PortDir::InOut);
    }
    for col in 0..COLS {
        schema = schema.port(alloc::format!("{COL_PORT}{col}"), PortDir::InOut);
    }
    schema
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    fn dev() -> Adp5587 {
        Adp5587::with_bus(None)
    }

    fn write(d: &Adp5587, bytes: &[u8]) {
        let t = &d.decoder;
        assert_eq!(
            t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
            Ack::Ack
        );
        for b in bytes {
            assert_eq!(t.write(*b), Ack::Ack);
        }
        t.stop();
    }

    fn read(d: &Adp5587, r: u8, n: usize) -> Vec<u8> {
        let t = &d.decoder;
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
        t.write(r);
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read);
        let mut out = Vec::new();
        for i in 0..n {
            out.push(t.read());
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
        }
        t.stop();
        out
    }

    /// The whole matrix for the keypad, and key events on `INT`.
    fn keypad(d: &Adp5587) {
        write(d, &[reg::KP_GPIO1, 0xff]);
        write(d, &[reg::KP_GPIO1 + 1, 0xff]);
        write(d, &[reg::KP_GPIO1 + 2, 0x03]);
        write(d, &[reg::CFG, cfg::KE_IEN | cfg::OVR_FLOW_IEN]);
    }

    /// A net that records what the part drives on `int`.
    #[derive(Debug, Default)]
    struct Probe(Mutex<Vec<Level>>);
    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.lock().push(level);
        }
    }

    #[test]
    fn it_answers_at_its_address_and_resets_to_zero() {
        let d = dev();
        assert_eq!(
            d.decoder.address(Address::Seven(0x30), Direction::Write),
            Ack::Nack
        );
        assert_eq!(read(&d, reg::DEV_ID, 1), [0]);
        assert_eq!(read(&d, reg::CFG, 1), [0]);
        assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [0]);
        write(&d, &[reg::DEV_ID, 0x55]);
        assert_eq!(read(&d, reg::DEV_ID, 1), [0], "read-only");
    }

    #[test]
    fn a_press_and_release_through_the_host_port_queue_two_events_and_int() {
        let hosts = crate::core::hosts::HostObjects::new();
        let decoder = keys::open(&hosts, "keys").unwrap();
        let d = Adp5587::with_decoder(Arc::clone(&decoder), None);
        keypad(&d);
        let probe = Arc::new(Probe::default());
        let id = WireId(1);
        let wire = crate::core::wire::Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        d.connect(INT_PIN, WireSource::new(wire, id)).unwrap();
        d.announce(INT_PIN);
        assert!(!d.decoder.interrupting());

        // R1 C1 is key 12, through the recorded-input path.
        let sink = keys::sink(&decoder);
        sink.deliver(&[12, 1]);
        assert!(decoder.held(12));
        assert_eq!(d.next_event_tick(), Some(25), "the first scan is booked");
        d.advance_to(25);
        assert!(!d.decoder.interrupting(), "one sample is not a press");
        d.advance_to(50);
        assert!(d.decoder.interrupting(), "two are");
        assert_eq!(probe.0.lock().last(), Some(&Level::Low));
        assert_eq!(read(&d, reg::INT_STAT, 1), [int::KE_INT]);
        assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [1]);
        assert_eq!(d.next_event_tick(), None, "settled: nothing more to scan");

        sink.deliver(&[12, 0]);
        d.advance_to(100);
        assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [2]);
        // KE_INT will not clear while events wait.
        write(&d, &[reg::INT_STAT, int::KE_INT]);
        assert!(d.decoder.interrupting());
        // Every KEY_EVENT register pops the oldest; without AUTO_INC a burst
        // rereads one register and so drains the FIFO.
        assert_eq!(read(&d, reg::KEY_EVENTA, 3), [PRESS | 12, 12, 0]);
        assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [0]);
        write(&d, &[reg::INT_STAT, int::KE_INT]);
        assert!(!d.decoder.interrupting());
        assert_eq!(probe.0.lock().last(), Some(&Level::High));
    }

    #[test]
    fn a_tap_shorter_than_a_scan_is_lost_and_a_key_outside_the_matrix_is_silent() {
        let d = dev();
        keypad(&d);
        d.decoder.press(0, 0, true);
        d.advance_to(10);
        d.decoder.press(0, 0, false);
        d.advance_to(200);
        assert!(d.decoder.events().is_empty());

        write(&d, &[reg::KP_GPIO1 + 2, 0x00]);
        d.decoder.press(0, 9, true);
        d.advance_to(300);
        assert!(d.decoder.events().is_empty(), "C9 is a GPIO now");
        d.decoder.press(7, 8, true);
        d.decoder.press(7, 7, true);
        d.advance_to(400);
        assert_eq!(d.decoder.events(), [PRESS | 78]);
    }

    #[test]
    fn a_full_fifo_overflows_by_dropping_the_new_or_the_old() {
        let d = dev();
        keypad(&d);
        for k in 1..=12 {
            d.decoder.set(k, true);
        }
        d.advance_to(50);
        let events = d.decoder.events();
        assert_eq!(events.len(), FIFO_DEPTH);
        assert_eq!(events[0], PRESS | 1);
        assert_eq!(events[9], PRESS | 10, "11 and 12 were dropped");
        assert_eq!(
            read(&d, reg::INT_STAT, 1),
            [int::KE_INT | int::OVR_FLOW_INT]
        );

        let d = dev();
        keypad(&d);
        write(&d, &[reg::CFG, cfg::OVR_FLOW_M | cfg::KE_IEN]);
        for k in 1..=12 {
            d.decoder.set(k, true);
        }
        d.advance_to(50);
        let events = d.decoder.events();
        assert_eq!(events[0], PRESS | 3, "the oldest two made room");
        assert_eq!(events[9], PRESS | 12);
    }

    #[test]
    fn auto_inc_walks_the_registers_and_lock_holds_the_events_back() {
        let d = dev();
        keypad(&d);
        write(&d, &[reg::CFG, cfg::AUTO_INC | cfg::KE_IEN]);
        assert_eq!(read(&d, reg::KP_GPIO1, 3), [0xff, 0xff, 0x03]);
        write(&d, &[reg::KEY_LCK_EC_STAT, 0xff]);
        assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [K_LCK_EN | LCK_BITS]);
        d.decoder.set(5, true);
        d.advance_to(100);
        assert!(d.decoder.events().is_empty(), "locked");
        write(&d, &[reg::KEY_LCK_EC_STAT, 0]);
        d.decoder.set(6, true);
        d.advance_to(200);
        assert_eq!(d.decoder.events(), [PRESS | 6]);
    }

    #[test]
    fn gpio_outputs_drive_and_inputs_interrupt_or_queue_events() {
        let d = dev();
        // R0 an output driving high.
        write(&d, &[reg::GPIO_DIR1, 0x01]);
        write(&d, &[reg::GPIO_DAT_OUT1, 0x01]);
        assert_eq!(d.decoder.state.lock().drive_of(0), Drive::High);
        assert_eq!(read(&d, reg::GPIO_DAT_STAT1, 1)[0] & 1, 1);
        // R1 an input with its pull-up; unwired it reads high.
        assert_eq!(d.decoder.state.lock().drive_of(1), Drive::WeakHigh);
        assert_eq!(read(&d, reg::GPIO_DAT_STAT1, 1)[0] & 2, 2);

        // R1 active low, interrupting.
        write(&d, &[reg::GPIO_INT_EN1, 0x02]);
        write(&d, &[reg::CFG, cfg::GPI_IEN | cfg::KE_IEN]);
        let pin = d.sink("r1", &[]).expect("a pin");
        pin.sink.set_level(WireId::NONE, pin.line, Level::Low);
        assert!(d.decoder.interrupting());
        assert_eq!(read(&d, reg::GPIO_INT_STAT1, 1), [0x02]);
        assert_eq!(read(&d, reg::GPIO_INT_STAT1, 1), [0], "cleared by the read");
        write(&d, &[reg::INT_STAT, int::GPI_INT]);
        assert!(!d.decoder.interrupting());

        // C9 into the FIFO, active high.
        write(&d, &[reg::GPI_EM_REG1 + 2, 0x02]);
        write(&d, &[reg::GPIO_INT_LVL1 + 2, 0x02]);
        let c9 = d.sink("c9", &[]).expect("a pin");
        c9.sink.set_level(WireId::NONE, c9.line, Level::Low);
        c9.sink.set_level(WireId::NONE, c9.line, Level::High);
        c9.sink.set_level(WireId::NONE, c9.line, Level::Low);
        assert_eq!(d.decoder.events(), [PRESS | 114, 114]);
        assert!(d.sink("c10", &[]).is_none());
        assert!(d.sink("r8", &[]).is_none());
    }

    #[test]
    fn a_debug_read_does_not_pop_the_fifo() {
        let d = dev();
        keypad(&d);
        d.decoder.set(1, true);
        d.advance_to(50);
        write(&d, &[reg::KEY_EVENTA]);
        assert_eq!(d.decoder.peek(), PRESS | 1);
        assert_eq!(d.decoder.register(reg::KEY_EVENTJ), PRESS | 1);
        assert_eq!(d.decoder.events().len(), 1);
    }

    fn save(d: &Adp5587) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("kp", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("kp", CLASS.name, CLASS.version).unwrap();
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
    fn a_snapshot_round_trips() {
        let d = dev();
        keypad(&d);
        d.decoder.set(12, true);
        d.decoder.set(33, true);
        d.advance_to(50);
        d.decoder.set(33, false);
        d.advance_to(60);
        let bytes = save(&d);
        let back = dev();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("kp", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let restored = back.decoder.state.lock().clone();
        assert_eq!(restored, *d.decoder.state.lock());
        assert_eq!(hash(&save(&back)), hash(&bytes));
        // And both go on to the same release.
        d.advance_to(100);
        back.advance_to(100);
        assert_eq!(back.decoder.events(), d.decoder.events());
        assert_eq!(back.decoder.events().last(), Some(&33));
    }

    #[test]
    fn a_reset_clears_the_part_and_keeps_the_held_keys_unreported() {
        let d = dev();
        keypad(&d);
        d.decoder.set(1, true);
        d.advance_to(50);
        d.reset(ResetKind::Cold);
        assert!(d.decoder.events().is_empty());
        assert!(d.decoder.held(1));
        keypad(&d);
        d.advance_to(200);
        assert!(d.decoder.events().is_empty(), "held is not pressed");
    }
}
