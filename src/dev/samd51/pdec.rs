//! The SAM D5x position decoder (`samd51.pdec`; DS60001507N §53).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `MODE` (3:2), `RUNSTDBY`, `CONF` (10:8), `ALOCK`, `SWAP`, `PEREN`, `PINEN` (18:16), `PINVEN` (22:20), `ANGULAR` (26:24), `MAXCMP` (31:28) |
//! | `0x04`, `0x05` | `CTRLBCLR`, `CTRLBSET`: `LUPD` (1), `CMD` (7:5) — retrigger, update, read sync, start, stop |
//! | `0x06` | `EVCTRL`: `EVACT`, `EVINV`, `EVEI`, and the event outputs `OVFEO`…`MCEO1` |
//! | `0x08`…`0x0a` | `INTENCLR`, `INTENSET`, `INTFLAG`: `OVF`, `ERR`, `DIR`, `VLC`, `MC0`, `MC1` |
//! | `0x0c` | `STATUS`: `QERR`, `IDXERR`, `MPERR`, `WINERR`, `HERR`, `STOP`, `DIR`, the buffer-valid bits |
//! | `0x0f`, `0x10` | `DBGCTRL`, `SYNCBUSY` (zero) |
//! | `0x14`, `0x15`, `0x18`, `0x19` | `PRESC`, `FILTER`, `PRESCBUF`, `FILTERBUF` |
//! | `0x1c` | `COUNT` (16 bits) |
//! | `0x20`, `0x24`, `0x30`, `0x34` | `CC0`, `CC1`, `CCBUF0`, `CCBUF1` |
//!
//! # Inputs
//!
//! Three signals, each a pin or an event (§53.6.2.4): with `PINENx` the
//! input `qdix` — the pins carrying `PDEC/QDI[x]` on function G, through the
//! PORT — inverted by `PINVENx`; otherwise, with `EVEIx`, the input `evx`
//! (event users `PDEC_EVU_0`…`2`, 52–54), inverted by `EVINVx`. `SWAP`
//! exchanges signals 0 and 1 outside `COUNTER` mode.
//!
//! # QDEC mode (§53.6.2.6)
//!
//! Decoding runs between a `START` and a `STOP` command (`STATUS.STOP`, set
//! at reset). `COUNT` is an angular counter of `ANGULAR + 9` bits under a
//! revolution counter in the bits above it; with `PEREN` the angular
//! counter's top is `CC0`'s angular part instead of all ones.
//!
//! * `X4` (and `X4S`, and `AUTOC`): signals 0 and 1 are phases A and B, and
//!   each step of the Gray sequence A-then-B counts up, B-then-A down; both
//!   phases changing at once is a quadrature error (`QERR`).
//! * `X2` (and `X2S`): each edge of signal 0 counts, up while signal 1 is
//!   low and down while it is high.
//! * The index is signal 2: it is *valid* when it and the phases (`X4`) or
//!   the count input (`X2`) are all low. In `X4`/`X2` a valid index resets
//!   the angular counter counting up (reloads it counting down) and steps
//!   the revolution counter. In the secure configurations the first index
//!   after `START` resets the angular counter, and from then on an index
//!   anywhere but at the angular counter's wrap, or a wrap with no index
//!   since the last one, is an index error (`IDXERR`).
//! * The angular counter's wrap steps the revolution counter, whose own wrap
//!   — or, with no revolution bits, the angular wrap — is `OVF`.
//! * A change of direction is reported on the *second* step that confirms it
//!   (`DIR` flag and `STATUS.DIR`; the `DIR` event is a level), and every
//!   other step is a velocity event (`VLC`).
//! * `MC0` is the angular counter reaching `CC0`'s angular part (without
//!   `PEREN`), `MC1` `COUNT` reaching `CC1`.
//!
//! # HALL mode (§53.6.3.1)
//!
//! The three signals are phases A, B and C, the code `C B A`. On each change:
//! a code of 0 or 7 is a Hall error (`HERR`); `MC0` is the code equal to
//! `CC0[2:0]`; the window counter, `COUNT[15:8]`, which counts prescaled
//! clocks since the last change and saturates, is checked against
//! `CC0[15:8]`…`CC1[15:8]` (`WINERR`) and cleared; the direction is the
//! order of the 120° sequence 1-3-2-6-4-5 and is confirmed and reported as
//! in QDEC mode.
//!
//! # COUNTER mode (§53.6.3.2)
//!
//! `COUNT` counts up on the prescaled `GCLK_PDEC` (`PRESC`: 1 to 1/1024) to
//! its top — `CC0` with `PEREN`, else `0xFFFF` — and wraps to zero with
//! `OVF`; `MCx` is `COUNT` reaching `CCx`. `EVACT` `COUNT` counts rising
//! edges of signal 0 instead of the clock; `RETRIGGER` waits for signal 0's
//! rising edge to start, and restarts from zero on each one after.
//!
//! # Buffers, commands, events
//!
//! `PRESCBUF`, `FILTERBUF` and `CCBUFx` set their valid bits and are copied
//! on the UPDATE condition — a signal change in QDEC and HALL mode, a wrap or
//! retrigger in COUNTER mode, or the `UPDATE` command — unless `LUPD` is set;
//! `ALOCK` sets `LUPD` after each update (§53.6.3.3). Commands act at once.
//! The event outputs `ev-ovf`, `ev-err`, `ev-dir`, `ev-vlc`, `ev-mc0` and
//! `ev-mc1` (generators 97–102) pulse, except `ev-dir`, which is the
//! direction level. Interrupt lines: `other` (`OVF`, `ERR`, `DIR`, `VLC`),
//! `mc0`, `mc1` (NVIC 115–117).
//!
//! # Not modelled
//!
//! The input filter (`FILTER` is storage: no minimum pulse width), missing
//! pulse auto-correction (`AUTOC` decodes as `X4` and `MPERR` never sets),
//! and HALL mode's delay counter (`COUNT[7:0]`). Counting in QDEC and HALL
//! mode needs no clock; COUNTER mode and the HALL window counter run on the
//! block's `clock`, `GCLK_PDEC`.
//!
//! Sources: the DS chapter above; offsets and reset values from the SAMD51
//! DFP's `component/pdec.h`, the interrupt, generator and user numbers from
//! `samd51j20a.h` and §31, the pins from `pio/samd51j20a.h` (Apache-2.0, ©
//! Microchip Technology Inc.). No emulator source of any licence was
//! consulted.

use alloc::string::String;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.pdec";
const STATE_VERSION: u32 = 1;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const ALOCK: u32 = 1 << 11;
const SWAP: u32 = 1 << 14;
const PEREN: u32 = 1 << 15;
const CTRLA_MASK: u32 = 0xf777_cf4f;
const EVCTRL_MASK: u32 = 0x3fff;
const LUPD: u32 = 1 << 1;

const MODE_QDEC: u32 = 0;
const MODE_HALL: u32 = 1;
const MODE_COUNTER: u32 = 2;

const CONF_X2: u32 = 2;
const CONF_X2S: u32 = 3;
const CONF_X4S: u32 = 1;

const EVACT_RETRIGGER: u32 = 1;
const EVACT_COUNT: u32 = 2;

const CMD_RETRIGGER: u32 = 1;
const CMD_UPDATE: u32 = 2;
const CMD_START: u32 = 4;
const CMD_STOP: u32 = 5;

const OVF: u32 = 1 << 0;
const ERR: u32 = 1 << 1;
const DIR: u32 = 1 << 2;
const VLC: u32 = 1 << 3;
const MC0: u32 = 1 << 4;
const MC1: u32 = 1 << 5;
const INT_MASK: u32 = 0x3f;

const QERR: u32 = 1 << 0;
const IDXERR: u32 = 1 << 1;
const WINERR: u32 = 1 << 4;
const HERR: u32 = 1 << 5;
const STOP: u32 = 1 << 6;
const S_DIR: u32 = 1 << 7;
const PRESCBUFV: u32 = 1 << 8;
const FILTERBUFV: u32 = 1 << 9;
const CCBUFV0: u32 = 1 << 12;
const STATUS_RESET: u32 = STOP;
/// The `STATUS` bits a written one clears.
const STATUS_W1C: u32 = 0x3337;

/// The input lines: the pins, then the events.
const L_QDI: u32 = 0;
const L_EV: u32 = 3;

/// The outputs: the event generators, in `EVCTRL`'s bit order.
const OUTPUTS: [&str; 6] = ["ev-ovf", "ev-err", "ev-dir", "ev-vlc", "ev-mc0", "ev-mc1"];
const O_DIR: u32 = 2;

/// The 120° Hall sequence, forward (§53.6.3.1).
const HALL_ORDER: [u32; 6] = [1, 3, 2, 6, 4, 5];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    evctrl: u32,
    ints: Ints,
    status: u32,
    dbgctrl: u32,
    presc: u32,
    filter: u32,
    prescbuf: u32,
    filterbuf: u32,
    count: u32,
    cc: [u32; 2],
    ccbuf: [u32; 2],
    /// The six input lines' levels.
    inputs: u32,
    /// The three decoded signals as last seen.
    sig: u32,
    /// HALL mode: the code before the last change.
    hall_prev: u32,
    /// A direction change seen once and waiting for its confirmation.
    pending_dir: bool,
    /// Secure configurations: the first index has synchronised the angular
    /// counter.
    synced: bool,
    /// Secure configurations: an index is due (the angular counter wrapped).
    index_due: bool,
    /// COUNTER mode: waiting for a retrigger to start.
    waiting: bool,
    /// Clocks of `GCLK_PDEC` since the last prescaled count.
    sub: u64,
    tick: u64,
}

impl State {
    fn fresh(tick: u64, inputs: u32) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            evctrl: 0,
            ints: Ints::default(),
            status: STATUS_RESET,
            dbgctrl: 0,
            presc: 0,
            filter: 0,
            prescbuf: 0,
            filterbuf: 0,
            count: 0,
            cc: [0; 2],
            ccbuf: [0; 2],
            inputs,
            sig: 0,
            hall_prev: 0,
            pending_dir: false,
            synced: false,
            index_due: false,
            waiting: false,
            sub: 0,
            tick,
        }
    }

    fn enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    fn mode(&self) -> u32 {
        self.ctrla >> 2 & 3
    }

    fn conf(&self) -> u32 {
        self.ctrla >> 8 & 7
    }

    fn evact(&self) -> u32 {
        self.evctrl & 3
    }

    fn divider(&self) -> u64 {
        1 << self.presc.min(10)
    }

    /// Signal `i` from its pin or its event (§53.6.2.4), before `SWAP`.
    fn raw_signal(&self, i: u32) -> bool {
        if self.ctrla >> (16 + i) & 1 != 0 {
            (self.inputs >> (L_QDI + i) & 1 != 0) ^ (self.ctrla >> (20 + i) & 1 != 0)
        } else if self.evctrl >> (5 + i) & 1 != 0 {
            (self.inputs >> (L_EV + i) & 1 != 0) ^ (self.evctrl >> (2 + i) & 1 != 0)
        } else {
            false
        }
    }

    /// The three control-logic signals, bit *i* for signal *i*.
    fn signals(&self) -> u32 {
        let (mut s0, mut s1) = (self.raw_signal(0), self.raw_signal(1));
        if self.mode() != MODE_COUNTER && self.ctrla & SWAP != 0 {
            core::mem::swap(&mut s0, &mut s1);
        }
        u32::from(s0) | u32::from(s1) << 1 | u32::from(self.raw_signal(2)) << 2
    }

    fn angular_bits(&self) -> u32 {
        (self.ctrla >> 24 & 7) + 9
    }

    fn angular_mask(&self) -> u32 {
        (1 << self.angular_bits()) - 1
    }

    fn angular_top(&self) -> u32 {
        if self.ctrla & PEREN != 0 {
            self.cc[0] & self.angular_mask()
        } else {
            self.angular_mask()
        }
    }

    fn counter_top(&self) -> u32 {
        if self.ctrla & PEREN != 0 {
            self.cc[0] & 0xffff
        } else {
            0xffff
        }
    }

    /// Raise interrupt flags and queue their event pulses.
    fn raise(&mut self, flags: u32, events: &mut u32) {
        self.ints.flag |= flags;
        *events |= flags & (self.evctrl >> 8);
    }

    /// The UPDATE condition (§53.6.3.3).
    fn update(&mut self) {
        if self.ctrlb & LUPD != 0 {
            return;
        }
        self.force_update();
        if self.ctrla & ALOCK != 0 {
            self.ctrlb |= LUPD;
        }
    }

    fn force_update(&mut self) {
        if self.status & PRESCBUFV != 0 {
            self.presc = self.prescbuf;
        }
        if self.status & FILTERBUFV != 0 {
            self.filter = self.filterbuf;
        }
        for i in 0..2 {
            if self.status & CCBUFV0 << i != 0 {
                self.cc[i] = self.ccbuf[i];
            }
        }
        self.status &= !(PRESCBUFV | FILTERBUFV | CCBUFV0 | CCBUFV0 << 1);
    }

    /// A direction step in QDEC or HALL mode: `down` is the step's
    /// direction. Reports a change on its second step, a velocity event on
    /// every other.
    fn direction(&mut self, down: bool, events: &mut u32) {
        let current = self.status & S_DIR != 0;
        if down != current {
            if self.pending_dir {
                self.pending_dir = false;
                self.status = self.status & !S_DIR | if down { S_DIR } else { 0 };
                self.raise(DIR, events);
            } else {
                self.pending_dir = true;
            }
        } else {
            self.pending_dir = false;
            self.raise(VLC, events);
        }
    }

    /// One angular step in QDEC mode.
    fn step(&mut self, down: bool, events: &mut u32) {
        let mask = self.angular_mask();
        let top = self.angular_top();
        let bits = self.angular_bits();
        let mut ang = self.count & mask;
        let mut rev = self.count >> bits;
        let rev_mask = (1u32 << (16 - bits)) - 1;
        let mut wrapped = false;
        if down {
            if ang == 0 {
                ang = top;
                wrapped = true;
                rev = rev.wrapping_sub(1) & rev_mask;
                if rev == rev_mask {
                    self.raise(OVF, events);
                }
            } else {
                ang -= 1;
            }
        } else if ang >= top {
            ang = 0;
            wrapped = true;
            rev = (rev + 1) & rev_mask;
            if rev == 0 {
                self.raise(OVF, events);
            }
        } else {
            ang += 1;
        }
        self.count = (rev << bits | ang) & 0xffff;
        if wrapped && self.secure() {
            if self.synced && self.index_due {
                self.index_error(events);
            }
            self.index_due = self.synced;
        }
        self.direction(down, events);
        self.compare(events);
    }

    fn secure(&self) -> bool {
        matches!(self.conf(), CONF_X4S | CONF_X2S)
    }

    fn index_error(&mut self, events: &mut u32) {
        self.status |= IDXERR;
        self.raise(ERR, events);
    }

    /// A valid index in QDEC mode.
    fn index(&mut self, events: &mut u32) {
        let mask = self.angular_mask();
        let bits = self.angular_bits();
        if self.secure() {
            if !self.synced {
                self.synced = true;
                self.count &= !mask;
            } else if self.count & mask != 0 || !self.index_due {
                self.index_error(events);
            }
            self.index_due = false;
            return;
        }
        let rev_mask = (1u32 << (16 - bits)) - 1;
        let rev = self.count >> bits;
        let down = self.status & S_DIR != 0;
        self.count = if down {
            (rev.wrapping_sub(1) & rev_mask) << bits | self.angular_top()
        } else {
            ((rev + 1) & rev_mask) << bits
        } & 0xffff;
        self.compare(events);
    }

    /// The compare channels after `COUNT` moved.
    fn compare(&mut self, events: &mut u32) {
        match self.mode() {
            MODE_QDEC => {
                let mask = self.angular_mask();
                if self.ctrla & PEREN == 0 && self.count & mask == self.cc[0] & mask {
                    self.raise(MC0, events);
                }
                if self.count == self.cc[1] & 0xffff {
                    self.raise(MC1, events);
                }
            }
            MODE_COUNTER => {
                for i in 0..2 {
                    if self.count == self.cc[i] & 0xffff {
                        self.raise(MC0 << i, events);
                    }
                }
            }
            _ => {}
        }
    }

    /// The signals changed: decode them (QDEC and HALL) or count (COUNTER).
    fn signals_changed(&mut self, events: &mut u32) {
        let new = self.signals();
        let old = self.sig;
        self.sig = new;
        if !self.enabled() || old == new {
            return;
        }
        match self.mode() {
            MODE_QDEC if self.status & STOP == 0 => self.qdec(old, new, events),
            MODE_HALL if self.status & STOP == 0 => self.hall(new, events),
            MODE_COUNTER => {
                let rose = new & 1 != 0 && old & 1 == 0;
                if rose {
                    match self.evact() {
                        EVACT_COUNT => self.count_one(events),
                        EVACT_RETRIGGER => self.retrigger(),
                        _ => {}
                    }
                }
            }
            _ => {}
        }
    }

    fn qdec(&mut self, old: u32, new: u32, events: &mut u32) {
        let x2 = matches!(self.conf(), CONF_X2 | CONF_X2S);
        if x2 {
            if (old ^ new) & 1 != 0 {
                let down = new & 2 != 0;
                self.step(down, events);
            }
        } else if (old ^ new) & 3 != 0 {
            let pos = |s: u32| match s & 3 {
                0 => 0,
                1 => 1,
                3 => 2,
                _ => 3,
            };
            match (pos(new) + 4 - pos(old)) % 4 {
                1 => self.step(false, events),
                3 => self.step(true, events),
                _ => {
                    self.status |= QERR;
                    self.raise(ERR, events);
                }
            }
        }
        // The index is valid with every other input low; act on its
        // arrival.
        let valid = |s: u32| if x2 { s & 5 == 0 } else { s & 7 == 0 };
        if valid(new) && !valid(old) {
            self.index(events);
        }
        self.update();
    }

    fn hall(&mut self, code: u32, events: &mut u32) {
        let elapsed = self.window();
        if code == 0 || code == 7 {
            self.status |= HERR;
            self.raise(ERR, events);
        } else {
            if code == self.cc[0] & 7 {
                self.raise(MC0, events);
            }
            let (lo, hi) = (self.cc[0] >> 8 & 0xff, self.cc[1] >> 8 & 0xff);
            if elapsed < lo || elapsed > hi {
                self.status |= WINERR;
                self.raise(ERR, events);
            }
            let old = self.hall_prev;
            if let (Some(a), Some(b)) = (
                HALL_ORDER.iter().position(|&c| c == old),
                HALL_ORDER.iter().position(|&c| c == code),
            ) {
                if b == (a + 1) % 6 {
                    self.direction(false, events);
                } else if a == (b + 1) % 6 {
                    self.direction(true, events);
                }
            }
        }
        // The window counter starts again.
        self.count &= 0xff;
        self.hall_prev = code;
        self.update();
    }

    /// HALL mode: the window counter, `COUNT[15:8]`.
    fn window(&self) -> u32 {
        self.count >> 8 & 0xff
    }

    /// COUNTER mode: one count.
    fn count_one(&mut self, events: &mut u32) {
        if self.count >= self.counter_top() {
            self.count = 0;
            self.raise(OVF, events);
            self.update();
        } else {
            self.count = (self.count + 1) & 0xffff;
        }
        self.compare(events);
    }

    fn retrigger(&mut self) {
        self.count = 0;
        self.sub = 0;
        self.waiting = false;
        self.update();
    }

    /// Whether COUNTER mode counts the clock now.
    fn counting_clock(&self) -> bool {
        self.enabled() && self.mode() == MODE_COUNTER && self.evact() != EVACT_COUNT && !self.waiting
    }

    /// Whether HALL mode's window counter runs.
    fn windowing(&self) -> bool {
        self.enabled() && self.mode() == MODE_HALL && self.status & STOP == 0 && self.window() < 0xff
    }

    fn command(&mut self, cmd: u32, events: &mut u32) {
        match cmd {
            CMD_RETRIGGER => {
                if self.mode() == MODE_COUNTER {
                    self.retrigger();
                } else {
                    self.count = 0;
                }
            }
            CMD_UPDATE => self.force_update(),
            CMD_START => {
                self.status &= !STOP;
                self.synced = false;
                self.index_due = false;
                self.sig = self.signals();
                self.hall_prev = self.sig;
            }
            CMD_STOP => self.status |= STOP,
            _ => {}
        }
        let _ = events;
    }
}

/// A SAM D5x PDEC.
#[derive(Debug)]
pub struct Pdec {
    state: Mutex<State>,
    /// Which outputs are wired: configuration, refreshed by `announce`.
    listen: AtomicU32,
}

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00..=0x03 => (0, 0x00, 4),
        0x04 => (1, 0x04, 1),
        0x05 => (2, 0x05, 1),
        0x06..=0x07 => (3, 0x06, 2),
        0x08 => (4, 0x08, 1),
        0x09 => (5, 0x09, 1),
        0x0a => (6, 0x0a, 1),
        0x0c..=0x0d => (7, 0x0c, 2),
        0x0f => (8, 0x0f, 1),
        0x10..=0x13 => (9, 0x10, 4),
        0x14 => (10, 0x14, 1),
        0x15 => (11, 0x15, 1),
        0x18 => (12, 0x18, 1),
        0x19 => (13, 0x19, 1),
        0x1c..=0x1f => (14, 0x1c, 4),
        0x20..=0x23 => (15, 0x20, 4),
        0x24..=0x27 => (16, 0x24, 4),
        0x30..=0x33 => (17, 0x30, 4),
        0x34..=0x37 => (18, 0x34, 4),
        _ => return None,
    })
}

impl Pdec {
    /// `COUNT` as it stands, for a test or a host.
    #[must_use]
    pub fn count(&self) -> u32 {
        self.state.lock().count
    }

    fn emit(&self, s: &State, ctx: &mut Ctx<'_>, events: u32) {
        for (bit, line) in [(OVF, 0), (ERR, 1), (VLC, 3), (MC0, 4), (MC1, 5)] {
            if events & bit != 0 {
                ctx.pulse(line);
            }
        }
        // DIR is a level: the direction, while DIREO.
        let dir = s.evctrl & DIR << 8 != 0 && s.status & S_DIR != 0;
        ctx.drive(O_DIR, Level::from_bool(dir));
    }

    /// Ticks to the next clocked count that raises something worth an
    /// event, if any.
    fn next_crossing(&self, s: &State) -> Option<u64> {
        if !s.counting_clock() {
            return None;
        }
        let listened = self.listen.load(Ordering::Relaxed);
        let wanted = s.ints.en | (s.evctrl >> 8 & listened_flags(listened));
        if wanted & (OVF | MC0 | MC1) == 0 {
            return None;
        }
        let top = s.counter_top();
        let mut targets = alloc::vec::Vec::new();
        if wanted & OVF != 0 {
            targets.push(top + 1);
        }
        for (i, cc) in s.cc.iter().enumerate() {
            if wanted & MC0 << i != 0 && cc & 0xffff <= top {
                targets.push(cc & 0xffff);
            }
        }
        // Counts until each target is reached, the wrap after `top` coming
        // back round to the small ones.
        let counts = targets
            .iter()
            .map(|&t| {
                if t > s.count {
                    u64::from(t - s.count)
                } else {
                    u64::from(top + 1 - s.count + t)
                }
            })
            .min()?;
        let div = s.divider();
        Some(s.tick + counts * div - s.sub.min(div - 1))
    }
}

/// The flags whose event outputs are wired.
fn listened_flags(listen: u32) -> u32 {
    let mut flags = 0;
    for (bit, line) in [(OVF, 0), (ERR, 1), (VLC, 3), (MC0, 4), (MC1, 5)] {
        if listen >> line & 1 != 0 {
            flags |= bit;
        }
    }
    flags
}

impl Peripheral for Pdec {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["other", "mc0", "mc1"]
    }

    fn irq(&self) -> u32 {
        let p = self.state.lock().ints.pending();
        u32::from(p & (OVF | ERR | DIR | VLC) != 0) | u32::from(p & MC0 != 0) << 1 | u32::from(p & MC1 != 0) << 2
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG, STATUS, PRESC, FILTER and their buffers, CCx and CCBUFx
        // carry no PAC write protection (§53.8).
        periph::exempt_ranges(offset, &[(0x0a, 0x0b), (0x0c, 0x0e), (0x14, 0x16), (0x18, 0x1a), (0x20, 0x28), (0x30, 0x38)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            0 => s.ctrla,
            1 | 2 => s.ctrlb,
            3 => s.evctrl,
            4 | 5 => s.ints.en,
            6 => s.ints.flag,
            7 => {
                let mut v = s.status;
                match s.mode() {
                    MODE_COUNTER => v &= !(STOP | S_DIR | QERR | IDXERR | WINERR | HERR | FILTERBUFV),
                    MODE_HALL => v &= !(QERR | IDXERR),
                    _ => v &= !(WINERR | HERR),
                }
                v
            }
            8 => s.dbgctrl,
            10 => s.presc,
            11 => s.filter,
            12 => s.prescbuf,
            13 => s.filterbuf,
            14 => s.count,
            15 | 16 => s.cc[(id - 15) as usize],
            17 | 18 => s.ccbuf[(id - 17) as usize],
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let mut events = 0;
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0 => {
                if v & SWRST != 0 {
                    let (tick, inputs, dbg) = (s.tick, s.inputs, s.dbgctrl);
                    *s = State::fresh(tick, inputs);
                    s.dbgctrl = dbg;
                    return;
                }
                let was = s.enabled();
                let writable = if was { ENABLE } else { CTRLA_MASK & !SWRST };
                s.ctrla = merge(s.ctrla, v, m & writable);
                if s.enabled() && !was {
                    s.sig = s.signals();
                    s.hall_prev = s.sig;
                    s.sub = 0;
                    s.waiting = s.mode() == MODE_COUNTER && s.evact() == EVACT_RETRIGGER;
                }
            }
            1 => {
                s.ctrlb &= !(v & LUPD);
            }
            2 => {
                s.ctrlb |= v & LUPD;
                s.command(v >> 5 & 7, &mut events);
            }
            3 => {
                if !s.enabled() {
                    s.evctrl = merge(s.evctrl, v, m) & EVCTRL_MASK;
                }
            }
            4 => s.ints.clear_enable(v),
            5 => s.ints.set_enable(v, INT_MASK),
            6 => s.ints.ack(v),
            7 => s.status &= !(v & STATUS_W1C),
            8 => s.dbgctrl = v & 1,
            10 => {
                s.presc = v & 0xf;
                s.sub = 0;
            }
            11 => s.filter = v & 0xff,
            12 => {
                s.prescbuf = v & 0xf;
                s.status |= PRESCBUFV;
            }
            13 => {
                s.filterbuf = v & 0xff;
                s.status |= FILTERBUFV;
            }
            14 => {
                s.count = merge(s.count, v, m) & 0xffff;
                s.sub = 0;
            }
            15 | 16 => {
                let i = (id - 15) as usize;
                s.cc[i] = merge(s.cc[i], v, m) & 0xffff;
            }
            17 | 18 => {
                let i = (id - 17) as usize;
                s.ccbuf[i] = merge(s.ccbuf[i], v, m) & 0xffff;
                s.status |= CCBUFV0 << i;
            }
            _ => {}
        });
        self.emit(&s, ctx, events);
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        use crate::machine::validate::port_index;
        if let Some(n) = port_index(port, "qdi", 3) {
            return Some(L_QDI + n);
        }
        port_index(port, "ev", 3).map(|n| L_EV + n)
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let mut s = self.state.lock();
        s.inputs = s.inputs & !(1 << line) | u32::from(level.is_high()) << line;
        let mut events = 0;
        s.signals_changed(&mut events);
        self.emit(&s, ctx, events);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let listen = (0..OUTPUTS.len() as u32)
            .filter(|&l| ctx.connected(l))
            .fold(0, |m, l| m | 1 << l);
        self.listen.store(listen, Ordering::Relaxed);
        for line in 0..OUTPUTS.len() as u32 {
            ctx.drive(line, Level::Low);
        }
        let s = self.state.lock();
        self.emit(&s, ctx, 0);
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        self.next_crossing(&s).map(|t| t.max(s.tick + 1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        let stop = self.next_crossing(&s).map_or(to, |t| t.max(s.tick + 1).min(to));
        let elapsed = stop - s.tick;
        s.tick = stop;
        let mut events = 0;
        if s.counting_clock() {
            let div = s.divider();
            let total = s.sub + elapsed;
            let counts = total / div;
            s.sub = total % div;
            let top = u64::from(s.counter_top());
            // All but the last count in bulk: only the flags matter for the
            // ones nobody asked to be woken for.
            if counts > 0 {
                let period = top + 1;
                let before = u64::from(s.count);
                let after = before + counts - 1;
                if after > top {
                    s.raise(OVF, &mut events);
                    s.update();
                }
                for i in 0..2 {
                    let cc = u64::from(s.cc[i] & 0xffff);
                    if cc <= top {
                        let first = if cc > before { cc - before } else { period - before + cc };
                        if first < counts {
                            s.raise(MC0 << i, &mut events);
                        }
                    }
                }
                s.count = ((before + counts - 1) % period) as u32;
                // The last count, through the one path that raises what it
                // reaches — so a wake at a crossing lands exactly on it.
                let mut last = 0;
                s.count_one(&mut last);
                events |= last;
            }
        } else if s.windowing() {
            let div = s.divider();
            let total = s.sub + elapsed;
            let counts = total / div;
            s.sub = total % div;
            let w = (u64::from(s.window()) + counts).min(0xff) as u32;
            s.count = s.count & 0xff | w << 8;
        }
        self.emit(&s, ctx, events);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick, s.inputs);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.ctrla, s.ctrlb, s.evctrl] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        for v in [
            s.status, s.dbgctrl, s.presc, s.filter, s.prescbuf, s.filterbuf, s.count, s.cc[0], s.cc[1],
            s.ccbuf[0], s.ccbuf[1], s.inputs, s.sig, s.hall_prev,
        ] {
            w.write_u32(v)?;
        }
        for b in [s.pending_dir, s.synced, s.index_due, s.waiting] {
            w.write_bool(b)?;
        }
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0, 0);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.ctrlb = r.read_u32()? & LUPD;
        s.evctrl = r.read_u32()? & EVCTRL_MASK;
        s.ints = Ints::load(r, INT_MASK)?;
        s.status = r.read_u32()? & 0x33f7;
        s.dbgctrl = r.read_u32()? & 1;
        s.presc = r.read_u32()? & 0xf;
        s.filter = r.read_u32()? & 0xff;
        s.prescbuf = r.read_u32()? & 0xf;
        s.filterbuf = r.read_u32()? & 0xff;
        s.count = r.read_u32()? & 0xffff;
        for v in s.cc.iter_mut().chain(s.ccbuf.iter_mut()) {
            *v = r.read_u32()? & 0xffff;
        }
        s.inputs = r.read_u32()? & 0x3f;
        s.sig = r.read_u32()? & 7;
        s.hall_prev = r.read_u32()? & 7;
        s.pending_dir = r.read_bool()?;
        s.synced = r.read_bool()?;
        s.index_due = r.read_bool()?;
        s.waiting = r.read_bool()?;
        s.sub = r.read_u64()?;
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.pdec` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x PDEC: quadrature, Hall and counter decoding from pins or events",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Pdec>> {
    periph::build(props, |_, _| {
        Ok(Pdec {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, 0)),
            listen: AtomicU32::new(0),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &["other", "mc0", "mc1"])
        .port("ev-ovf", PortDir::Out)
        .port("ev-err", PortDir::Out)
        .port("ev-dir", PortDir::Out)
        .port("ev-vlc", PortDir::Out)
        .port_bank(String::from("ev-mc"), PortDir::Out, 2)
        .port_bank(String::from("qdi"), PortDir::In, 3)
        .port_bank(String::from("ev"), PortDir::In, 3)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn pdec() -> Block<Pdec> {
        build(&Props::new()).unwrap()
    }

    fn set(p: &Block<Pdec>, line: u32, high: bool) {
        p.shared()
            .run(|d, ctx| d.set_input(ctx, line, Level::from_bool(high)));
    }

    /// Drive phases A and B through `steps` of the Gray sequence (up when
    /// `up`), starting from both low.
    fn quadrature(p: &Block<Pdec>, steps: usize, up: bool) {
        let seq: [(bool, bool); 4] = [(true, false), (true, true), (false, true), (false, false)];
        let inputs = p.peripheral().state.lock().inputs;
        let (mut a, mut b) = (inputs & 1 != 0, inputs & 2 != 0);
        for _ in 0..steps {
            let i = seq.iter().position(|&s| s == (a, b)).unwrap();
            let next = if up { seq[(i + 1) % 4] } else { seq[(i + 3) % 4] };
            if next.0 != a {
                set(p, L_QDI, next.0);
            }
            if next.1 != b {
                set(p, L_QDI + 1, next.1);
            }
            (a, b) = next;
        }
    }

    /// QDEC X4 on pins 0 and 1, pin 2 the index held high, 9-bit angular.
    fn qdec(p: &Block<Pdec>) {
        set(p, L_QDI + 2, true);
        p.poke(0x00, 7 << 16 | ENABLE);
        p.poke_n(0x05, 1, CMD_START << 5);
    }

    #[test]
    fn x4_counts_four_per_cycle_and_reports_direction() {
        let p = pdec();
        qdec(&p);
        p.poke_n(0x09, 1, INT_MASK);
        quadrature(&p, 8, true);
        assert_eq!(p.peripheral().count(), 8);
        assert_eq!(p.peek_n(0x0a, 1) & VLC, VLC);
        p.poke_n(0x0a, 1, 0xff);
        quadrature(&p, 1, false);
        assert_eq!(p.peripheral().count(), 7);
        assert_eq!(p.peek_n(0x0a, 1) & DIR, 0, "one step back is not yet a change");
        quadrature(&p, 1, false);
        assert_eq!(p.peripheral().count(), 6);
        assert_eq!(p.peek_n(0x0a, 1) & DIR, DIR, "the second confirms it");
        assert_eq!(p.peek_n(0x0c, 2) & S_DIR, S_DIR);
        // Both phases at once is a quadrature error.
        set(&p, L_QDI, true);
        p.shared().run(|d, ctx| {
            let mut s = d.state.lock();
            s.inputs ^= 3;
            let mut ev = 0;
            s.signals_changed(&mut ev);
            d.emit(&s, ctx, ev);
        });
        assert_eq!(p.peek_n(0x0c, 2) & QERR, QERR);
    }

    #[test]
    fn the_angular_counter_wraps_into_the_revolution_counter() {
        let p = pdec();
        // PEREN with CC0 = 7: an 8-count wheel.
        p.poke(0x20, 7);
        set(&p, L_QDI + 2, true);
        p.poke(0x00, PEREN | 7 << 16 | ENABLE);
        p.poke_n(0x05, 1, CMD_START << 5);
        quadrature(&p, 8, true);
        assert_eq!(p.peripheral().count(), 1 << 9, "one revolution, angle zero");
        quadrature(&p, 9, false);
        assert_eq!(p.peripheral().count() & 0x1ff, 7, "back across the wrap");
    }

    #[test]
    fn counter_mode_counts_the_prescaled_clock_and_overflows_at_cc0() {
        let p = pdec();
        p.poke(0x20, 9);
        p.poke_n(0x14, 1, 1); // DIV2
        p.poke_n(0x09, 1, OVF);
        p.poke(0x00, PEREN | MODE_COUNTER << 2 | ENABLE);
        periph::run_for(&p, 10);
        assert_eq!(p.peripheral().count(), 5);
        assert_eq!(p.peek_n(0x0a, 1) & OVF, 0);
        periph::run_for(&p, 10);
        assert_eq!(p.peek_n(0x0a, 1) & OVF, OVF, "ten counts: 0..=9 and round");
        assert_eq!(p.peripheral().count(), 0);
    }

    #[test]
    fn counter_mode_can_count_events() {
        let p = pdec();
        p.poke_n(0x06, 2, 1 << 5 | EVACT_COUNT);
        p.poke(0x00, MODE_COUNTER << 2 | ENABLE);
        for _ in 0..3 {
            set(&p, L_EV, true);
            set(&p, L_EV, false);
        }
        periph::run_for(&p, 100);
        assert_eq!(p.peripheral().count(), 3);
    }

    #[test]
    fn hall_codes_check_and_match() {
        let p = pdec();
        p.poke(0x20, 0xff00 | 3); // window from 0xff (never met), MC0 on 3
        p.poke(0x24, 0xff00);
        p.poke(0x00, 7 << 16 | MODE_HALL << 2 | ENABLE);
        set(&p, L_QDI, true); // code 1
        p.poke_n(0x05, 1, CMD_START << 5);
        set(&p, L_QDI + 1, true); // code 3
        assert_eq!(p.peek_n(0x0a, 1) & MC0, MC0);
        assert_eq!(p.peek_n(0x0c, 2) & WINERR, WINERR, "too soon for the window");
        set(&p, L_QDI + 2, true); // code 7: invalid
        assert_eq!(p.peek_n(0x0c, 2) & HERR, HERR);
    }

    #[test]
    fn buffers_wait_for_update_and_lupd() {
        let p = pdec();
        p.poke(0x30, 0x1234);
        assert_eq!(p.peek_n(0x0c, 2) & CCBUFV0, CCBUFV0);
        p.poke_n(0x05, 1, LUPD | CMD_UPDATE << 5);
        assert_eq!(p.peek(0x20), 0x1234, "a forced update ignores LUPD");
        assert_eq!(p.peek_n(0x0c, 2) & CCBUFV0, 0);
    }

    #[test]
    fn a_snapshot_round_trips_and_debug_reads_change_nothing() {
        let a = pdec();
        qdec(&a);
        quadrature(&a, 5, true);
        let flags = a.peek_n(0x0a, 1);
        assert_eq!(a.debug_peek_n(0x0a, 1), flags);
        let b = pdec();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().count(), 5);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek_n(0x0c, 2), STATUS_RESET);
    }
}
