//! The SAM D5x basic timer/counter (`samd51.tc`; DS60001507N §48).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `MODE` (3:2), `PRESCALER` (10:8), `CAPTENx` (17:16), `COPENx` (21:20), `CAPTMODEx` (26:24, 29:27) |
//! | `0x04`, `0x05` | `CTRLBCLR`, `CTRLBSET`: `DIR` (0), `LUPD` (1), `ONESHOT` (2), `CMD` (7:5) |
//! | `0x06` | `EVCTRL`: `EVACT` (2:0), `TCINV` (4), `TCEI` (5), `OVFEO` (8), `MCEOx` (13:12) |
//! | `0x08`, `0x09`, `0x0a` | `INTENCLR`, `INTENSET`, `INTFLAG`: `OVF` (0), `ERR` (1), `MC0` (4), `MC1` (5) |
//! | `0x0b` | `STATUS`: `STOP` (0), `SLAVE` (1), `PERBUFV` (3), `CCBUFV0/1` (5:4) |
//! | `0x0c`, `0x0d`, `0x0f` | `WAVE` (`WAVEGEN`), `DRVCTRL` (`INVENx`), `DBGCTRL` |
//! | `0x10` | `SYNCBUSY`: always zero |
//! | `0x14` | `COUNT`: 8, 16 or 32 bits as `MODE` says |
//! | `0x1b`, `0x2f` | `PER`, `PERBUF` (8-bit mode only) |
//! | `0x1c`…, `0x30`… | `CC0`, `CC1`, `CCBUF0`, `CCBUF1`, packed at the mode's width |
//!
//! # Counting (§48.6.2)
//!
//! The counter runs on `GCLK_TCx`, the object's `clock` (a generic-clock
//! channel a `samd51.clocks` re-rates), divided by `PRESCALER` (1, 2, 4, 8,
//! 16, 64, 256 or 1024). Counting up it goes from zero to `TOP` and, at the
//! next count, back to zero with `INTFLAG.OVF`; counting down (`DIR`) from
//! `TOP` to zero and back to `TOP`, likewise (`counter.rs`
//! is the arithmetic, shared with the TCC). `TOP` is `CC0` in the match
//! modes (`MFRQ`, `MPWM`), `PER` in 8-bit mode, and the counter's maximum
//! otherwise. `MCx` is set whenever the counter reaches `CCx`. With
//! `ONESHOT` the counter stops at the overflow, setting `STATUS.STOP`.
//!
//! `CCBUFx` and `PERBUF` are copied into `CCx` and `PER` at each overflow
//! unless `LUPD` is set, and at the `UPDATE` command (§48.6.2.7). The other
//! commands: `RETRIGGER` restarts from zero (or `TOP` counting down) — or,
//! stopped, resumes from `COUNT`; `STOP` stops, clearing the counter and the
//! waveforms; and `READSYNC` is not needed, as `COUNT` always reads the
//! counter.
//!
//! # Waveforms (§48.6.2.6.1)
//!
//! The outputs `wo0` and `wo1` are `WO[0]` and `WO[1]`, which a board wires
//! to the PORT's peripheral-function inputs for the pins that carry them:
//!
//! | `WAVEGEN` | `WO[0]` | `WO[1]` |
//! | --- | --- | --- |
//! | `NFRQ` | toggles at each `CC0` match | toggles at each `CC1` match |
//! | `MFRQ` | toggles at each overflow | toggles at each `CC1` match |
//! | `NPWM` | high from the wrap to the `CC0` match counting up; from the `CC0` match to ZERO counting down | the same with `CC1` |
//! | `MPWM` | a one-count low pulse at each overflow | as `NPWM`, with `CC1` |
//!
//! `DRVCTRL.INVENx` inverts an output; a stopped or disabled counter, or a
//! channel in capture, drives zero (inverted, if `INVENx` says so). An edge
//! is an event of the lazy scheduler — at its exact tick — only while the
//! output is wired, so an unwired TC costs nothing more than before.
//!
//! # Events (§48.6.6)
//!
//! `ev-ovf`, `ev-mc0` and `ev-mc1` are the event generators `TCn_OVF` and
//! `TCn_MCx`: with `EVCTRL.OVFEO`/`MCEOx` set, each overflow, compare match
//! or capture pulses its output (see [`evsys`](super::evsys) for how events
//! travel). Like an edge, an event output is scheduled only while it is
//! wired. The input `evu` is the event user `TCn_EVU`; with `TCEI` set,
//! `EVACT` picks what an event does — its rising edge, or its falling edge
//! with `TCINV`:
//!
//! | `EVACT` | Action |
//! | --- | --- |
//! | `OFF` | capture channels capture `COUNT` |
//! | `RETRIGGER` | restart (and capture); enabling the TC does not start it |
//! | `COUNT` | count one, instead of the clock (and capture) |
//! | `START` | start a stopped counter (and capture); enabling the TC does not start it |
//! | `STAMP` | capture `COUNT` |
//! | `PPW` | the active edge captures the period into `CC0` and restarts; the other edge the pulse width into `CC1` |
//! | `PWP` | the same into `CC1` and `CC0` |
//! | `PW` | the inactive edge captures into `CC0`, clears and stops; the active edge restarts |
//!
//! A capture (`CTRLA.CAPTENx`) stores `COUNT` in `CCx` and sets `MCx`, or
//! sets `ERR` and stores nothing while `MCx` is still set (§48.6.2.8);
//! `CAPTMODEx` `CAPTMIN`/`CAPTMAX` keep the smallest or largest value,
//! raising `MCx` when a capture does not improve on it (§48.6.3.3–4). The
//! `CCBUFx` capture FIFO is not modelled: a capture lands in `CCx` at once.
//!
//! # Not modelled
//!
//! The 32-bit mode (`COUNT32`) counts 32 bits in this instance, but the
//! odd-numbered partner it borrows on the part is not told it is a client.
//! # Capture from the pins (§48.6.2.8)
//!
//! With `CTRLA.COPENx` a capture channel takes its trigger from its own pin,
//! `WO[x]`, instead of the event: the inputs `pin0` and `pin1`, which a
//! board wires from the PORT's `muxe_*` outputs (the pad's level while the
//! pin is on function E). A rising edge captures, or a falling one with
//! `DRVCTRL.INVENx`, in the plain capture and time-stamp event actions only,
//! as note 1 says; an event no longer captures into such a channel.
//!
//! The overflow value `STAMP` captures is not modelled.
//!
//! # DMA requests (§48.6.4)
//!
//! `dma-ovf`, `dma-mc0` and `dma-mc1` are `TCn_DMAC_ID_OVF` and `_MCx`. The
//! overflow request is set at each update condition — overflow, underflow,
//! and a retrigger by command or event — and a match request at each compare
//! match or capture; each is
//! "cleared by hardware on DMA acknowledge", so each is a pulse here, which
//! the DMAC latches until an action on that trigger takes it. A capture
//! channel's request is cleared when `CCx` is read on the part — the read the
//! DMA transfer itself makes — so the pulse serves it too. Like the event
//! outputs, a request is scheduled only while its output is wired.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/tc.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::counter::{Edge, Slope};
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.tc";
const STATE_VERSION: u32 = 3;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
/// `CTRLA` bits that may change while enabled.
const CTRLA_LIVE: u32 = SWRST | ENABLE;
const CTRLA_MASK: u32 = 0x1b33_0fff;

const DIR: u32 = 1 << 0;
const LUPD: u32 = 1 << 1;
const ONESHOT: u32 = 1 << 2;

const OVF: u32 = 1 << 0;
const ERR: u32 = 1 << 1;
/// Not a flag: a retrigger, which is an update condition for the overflow
/// DMA request (§48.6.4) though it raises no `OVF`.
const RETRIG: u32 = 1 << 8;
/// `CTRLA.COPEN0`.
const COPEN0: u32 = 1 << 20;
const MC0: u32 = 1 << 4;
const INT_MASK: u32 = 0x33;

const STOP: u32 = 1 << 0;
const PERBUFV: u32 = 1 << 3;
const CCBUFV0: u32 = 1 << 4;

const CMD_RETRIGGER: u32 = 1;
const CMD_STOP: u32 = 2;
const CMD_UPDATE: u32 = 3;

const EVCTRL_MASK: u32 = 0x3137;
const TCINV: u32 = 1 << 4;
const TCEI: u32 = 1 << 5;
const OVFEO: u32 = 1 << 8;
const MCEO0: u32 = 1 << 12;

const EVACT_RETRIGGER: u32 = 1;
const EVACT_COUNT: u32 = 2;
const EVACT_START: u32 = 3;
const EVACT_STAMP: u32 = 4;
const EVACT_PPW: u32 = 5;
const EVACT_PWP: u32 = 6;
const EVACT_PW: u32 = 7;

const WAVE_NFRQ: u32 = 0;
const WAVE_MFRQ: u32 = 1;
const WAVE_NPWM: u32 = 2;

/// The outputs besides `irq`, by line.
const OUTPUTS: [&str; 8] = ["ev-ovf", "ev-mc0", "ev-mc1", "wo0", "wo1", "dma-ovf", "dma-mc0", "dma-mc1"];
const L_EV_OVF: u32 = 0;
const L_EV_MC0: u32 = 1;
const L_WO0: u32 = 3;
const L_DMA_OVF: u32 = 5;
const L_DMA_MC0: u32 = 6;
/// The listened-to lines that make a waveform edge an event.
const LISTEN_WO: u32 = 0b11 << L_WO0;

// Register identifiers for the layout.
const R_CTRLA: u32 = 0;
const R_CTRLBCLR: u32 = 1;
const R_CTRLBSET: u32 = 2;
const R_EVCTRL: u32 = 3;
const R_INTENCLR: u32 = 4;
const R_INTENSET: u32 = 5;
const R_INTFLAG: u32 = 6;
const R_STATUS: u32 = 7;
const R_WAVE: u32 = 8;
const R_DRVCTRL: u32 = 9;
const R_DBGCTRL: u32 = 10;
const R_SYNCBUSY: u32 = 11;
const R_COUNT: u32 = 12;
const R_PER: u32 = 13;
const R_CC0: u32 = 14;
const R_CC1: u32 = 15;
const R_PERBUF: u32 = 16;
const R_CCBUF0: u32 = 17;
const R_CCBUF1: u32 = 18;

/// The prescaler's divisors.
const PRESCALE: [u64; 8] = [1, 2, 4, 8, 16, 64, 256, 1024];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    evctrl: u32,
    ints: Ints,
    status: u32,
    wave: u32,
    drvctrl: u32,
    dbgctrl: u32,
    count: u32,
    per: u32,
    cc: [u32; 2],
    perbuf: u32,
    ccbuf: [u32; 2],
    /// The `NFRQ`/`MFRQ` waveform levels, bit *x* for `WO[x]`.
    toggle: u32,
    /// The event input's level.
    ev_in: bool,
    /// The `pin0`/`pin1` levels: `WO[x]`'s pad.
    pin_in: u32,
    /// Clock ticks since the counter last moved.
    sub: u64,
    tick: u64,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            evctrl: 0,
            ints: Ints::default(),
            status: STOP,
            wave: 0,
            drvctrl: 0,
            dbgctrl: 0,
            count: 0,
            per: 0xff,
            cc: [0; 2],
            perbuf: 0xff,
            ccbuf: [0; 2],
            toggle: 0,
            ev_in: false,
            pin_in: 0,
            sub: 0,
            tick,
        }
    }

    /// The counter's width in bytes: `MODE` 0 is 16 bits, 1 is 8, 2 is 32.
    fn width(&self) -> u32 {
        match self.ctrla >> 2 & 3 {
            1 => 1,
            2 => 4,
            _ => 2,
        }
    }

    fn max(&self) -> u32 {
        match self.width() {
            1 => 0xff,
            2 => 0xffff,
            _ => u32::MAX,
        }
    }

    fn top(&self) -> u32 {
        if self.wave & 1 != 0 {
            // MFRQ and MPWM.
            self.cc[0]
        } else if self.width() == 1 {
            self.per
        } else {
            self.max()
        }
    }

    fn slope(&self) -> Slope {
        Slope {
            top: u64::from(self.top()),
            max: u64::from(self.max()),
            dual: false,
        }
    }

    fn evact(&self) -> u32 {
        self.evctrl & 7
    }

    fn events_on(&self) -> bool {
        self.evctrl & TCEI != 0
    }

    fn counting(&self) -> bool {
        self.ctrla & ENABLE != 0 && self.status & STOP == 0
    }

    /// Counting on the clock: `EVACT = COUNT` counts events instead.
    fn clocked(&self) -> bool {
        self.counting() && !(self.events_on() && self.evact() == EVACT_COUNT)
    }

    fn period(&self) -> u64 {
        PRESCALE[(self.ctrla >> 8 & 7) as usize]
    }

    fn down(&self) -> bool {
        self.ctrlb & DIR != 0
    }

    fn capture(&self, i: usize) -> bool {
        self.ctrla >> (16 + i) & 1 != 0
    }

    /// The value a restart counts from.
    fn bottom(&self) -> u32 {
        if self.down() { self.top() } else { 0 }
    }

    /// The overflow: update the buffers, reload counting down, stop if
    /// one-shot. The counter already stands at ZERO or TOP.
    fn wrap(&mut self) {
        self.ints.flag |= OVF;
        if self.ctrlb & LUPD == 0 {
            self.update();
        }
        if self.down() {
            self.count = self.top();
        }
        if self.wave & 3 == WAVE_MFRQ {
            self.toggle ^= 1;
        }
        if self.ctrlb & ONESHOT != 0 {
            self.status |= STOP;
            self.toggle = 0;
        }
    }

    /// Copy the valid buffers into their registers.
    fn update(&mut self) {
        for i in 0..2 {
            if self.status & (CCBUFV0 << i) != 0 {
                self.cc[i] = self.ccbuf[i];
                self.status &= !(CCBUFV0 << i);
            }
        }
        if self.status & PERBUFV != 0 {
            self.per = self.perbuf;
            self.status &= !PERBUFV;
        }
    }

    /// Move the counter on by `n` counts, setting every flag they pass;
    /// the events (`OVF`, `MCx` bits) that happen on the last count.
    fn run(&mut self, mut n: u64) -> u32 {
        let mut last = 0;
        while n > 0 && self.counting() {
            let slope = self.slope();
            let (c, down) = (u64::from(self.count), self.down());
            let d = n.min(slope.edge(c, down));
            let mut ev = 0;
            for i in 0..2 {
                if self.capture(i) {
                    continue;
                }
                if let Some(k) = slope.dist(c, down, u64::from(self.cc[i]))
                    && k <= d
                {
                    self.ints.flag |= MC0 << i;
                    let wave = self.wave & 3;
                    if wave == WAVE_NFRQ || (wave == WAVE_MFRQ && i == 1) {
                        self.toggle ^= 1 << i;
                    }
                    if k == d {
                        ev |= MC0 << i;
                    }
                }
            }
            let (to, _, edge) = slope.go(c, down, d);
            self.count = to as u32;
            n -= d;
            if edge == Edge::Wrap {
                ev |= OVF;
                self.wrap();
                // Whole pairs of periods at once: the buffers have been
                // applied, so every period from here is the same, and an
                // even number leaves each toggled output where it was.
                let cycle = 2 * self.slope().cycle();
                if n > cycle && self.counting() {
                    let skip = n / cycle * cycle;
                    n -= skip;
                    self.ints.flag |= OVF;
                    for i in 0..2 {
                        if !self.capture(i) && self.cc[i] <= self.top() {
                            self.ints.flag |= MC0 << i;
                        }
                    }
                }
            }
            if n == 0 {
                last = ev;
            }
        }
        last
    }

    /// The events a counter run raises that something is waiting for: an
    /// enabled interrupt whose flag is clear, or an event output that is on
    /// and wired (`listen`).
    fn watched(&self, listen: u32) -> u32 {
        let mut w = self.ints.en & !self.ints.flag & (OVF | MC0 | MC0 << 1);
        if self.evctrl & OVFEO != 0 && listen >> L_EV_OVF & 1 != 0 {
            w |= OVF;
        }
        if listen >> L_DMA_OVF & 1 != 0 {
            w |= OVF;
        }
        for i in 0..2 {
            if self.evctrl & (MCEO0 << i) != 0 && listen >> (L_EV_MC0 + i as u32) & 1 != 0 {
                w |= MC0 << i;
            }
            if listen >> (L_DMA_MC0 + i as u32) & 1 != 0 {
                w |= MC0 << i;
            }
        }
        w
    }

    /// Counts to the next count anything waits for, if anything does: the
    /// next watched event, or with a waveform output wired, the next count
    /// its level can change on. Never past the next wrap.
    fn counts_to_point(&self, listen: u32) -> Option<u64> {
        let watch = self.watched(listen);
        let wave = listen & LISTEN_WO != 0;
        if watch == 0 && !wave {
            return None;
        }
        let slope = self.slope();
        let (c, down) = (u64::from(self.count), self.down());
        let mut best = slope.edge(c, down);
        let mut take = |v: u64| {
            if let Some(d) = slope.dist(c, down, v) {
                best = best.min(d);
            }
        };
        for (i, &cc) in self.cc.iter().enumerate() {
            if wave || watch & (MC0 << i) != 0 {
                take(u64::from(cc));
            }
        }
        if wave {
            let top = u64::from(self.top());
            for v in [0, 1, top.saturating_sub(1), top] {
                take(v);
            }
        }
        Some(best)
    }

    fn pwm(&self, cc: u32) -> bool {
        if self.down() {
            self.count != 0 && self.count <= cc
        } else {
            self.count < cc
        }
    }

    /// `WO[x]`'s level.
    fn wo(&self, x: usize) -> bool {
        let wave = if !self.counting() || self.capture(x) {
            false
        } else {
            match self.wave & 3 {
                WAVE_NFRQ | WAVE_MFRQ => self.toggle >> x & 1 != 0,
                WAVE_NPWM => self.pwm(self.cc[x]),
                _ if x == 0 => self.count != if self.down() { self.top() } else { 0 },
                _ => self.pwm(self.cc[1]),
            }
        };
        wave ^ (self.drvctrl >> x & 1 != 0)
    }

    fn retrigger(&mut self) -> u32 {
        if self.status & STOP == 0 {
            self.count = self.bottom();
        }
        self.status &= !STOP;
        self.sub = 0;
        RETRIG
    }

    /// Run command `cmd`; the update condition it raised, if any.
    fn command(&mut self, cmd: u32) -> u32 {
        match cmd {
            CMD_RETRIGGER => return self.retrigger(),
            CMD_STOP => {
                self.status |= STOP;
                self.count = self.bottom();
                self.toggle = 0;
            }
            CMD_UPDATE => self.update(),
            _ => {}
        }
        0
    }

    /// Whether channel `i` captures from its pin (`CAPTENx` and `COPENx`).
    fn pin_capture(&self, i: usize) -> bool {
        self.capture(i) && self.ctrla & (COPEN0 << i) != 0
    }

    /// Pin `WO[i]` went to `level`; the `MCx` it raised. A capture channel
    /// on its pin captures on the rising edge, or the falling one with
    /// `DRVCTRL.INVENx`, and only where the event action is the plain
    /// capture or the time stamp ("Capture on I/Os is only possible in
    /// 'Event' and 'Time-Stamp' capture action modes", §48.6.2.8).
    fn pin(&mut self, i: usize, level: bool) -> u32 {
        let was = self.pin_in >> i & 1 != 0;
        self.pin_in = self.pin_in & !(1 << i) | u32::from(level) << i;
        if was == level || !self.pin_capture(i) || self.ctrla & ENABLE == 0 {
            return 0;
        }
        if self.events_on() && !matches!(self.evact(), 0 | EVACT_STAMP) {
            return 0;
        }
        let active = level != (self.drvctrl >> i & 1 != 0);
        if active { self.capture_into(i, self.count) } else { 0 }
    }

    /// Capture `v` into channel `i`, if it captures; the `MCx` event bit if
    /// it did.
    fn capture_into(&mut self, i: usize, v: u32) -> u32 {
        if !self.capture(i) {
            return 0;
        }
        self.capture_value(i, v)
    }

    /// Capture `v` into channel `i` from an event: not a channel that
    /// captures from its pin, the two sources being "mutually exclusive"
    /// (§48.6.2.8, note 3).
    fn capture_event(&mut self, i: usize, v: u32) -> u32 {
        if self.pin_capture(i) { 0 } else { self.capture_into(i, v) }
    }

    fn capture_value(&mut self, i: usize, v: u32) -> u32 {
        let flag = MC0 << i;
        match self.ctrla >> (24 + 3 * i) & 3 {
            1 | 2 => {
                // CAPTMIN, CAPTMAX: keep the extreme, flag when it holds.
                let min = self.ctrla >> (24 + 3 * i) & 3 == 1;
                let cc = self.cc[i];
                if (min && cc == 0) || (!min && cc == self.top()) {
                    return 0;
                }
                if (min && v < cc) || (!min && v > cc) {
                    self.cc[i] = v;
                    0
                } else {
                    self.ints.flag |= flag;
                    flag
                }
            }
            _ => {
                if self.ints.flag & flag != 0 {
                    self.ints.flag |= ERR;
                    0
                } else {
                    self.cc[i] = v;
                    self.ints.flag |= flag;
                    flag
                }
            }
        }
    }

    /// The event input went to `level`; the events (`OVF`, `MCx`) it
    /// caused.
    fn event(&mut self, level: bool) -> u32 {
        let was = self.ev_in;
        self.ev_in = level;
        if was == level || !self.events_on() || self.ctrla & ENABLE == 0 {
            return 0;
        }
        let active = level != (self.evctrl & TCINV != 0);
        let count = self.count;
        let mut ev = 0;
        match self.evact() {
            EVACT_STAMP if active => {
                ev |= self.capture_event(0, count) | self.capture_event(1, count);
            }
            EVACT_PPW | EVACT_PWP => {
                let (period, width) = if self.evact() == EVACT_PPW { (0, 1) } else { (1, 0) };
                if active {
                    ev |= self.capture_event(period, count);
                    self.count = self.bottom();
                    self.status &= !STOP;
                    self.sub = 0;
                } else {
                    ev |= self.capture_event(width, count);
                }
            }
            EVACT_PW => {
                if active {
                    self.status &= !STOP;
                    self.sub = 0;
                } else {
                    ev |= self.capture_event(0, count);
                    self.count = self.bottom();
                    self.status |= STOP;
                }
            }
            act @ (0..=EVACT_START) if active => {
                ev |= self.capture_event(0, count) | self.capture_event(1, count);
                match act {
                    EVACT_RETRIGGER => {
                        self.count = self.bottom();
                        self.status &= !STOP;
                        self.sub = 0;
                        ev |= RETRIG;
                    }
                    EVACT_COUNT => ev |= self.run(1),
                    EVACT_START if self.status & STOP != 0 => {
                        self.status &= !STOP;
                        self.sub = 0;
                    }
                    _ => {}
                }
            }
            _ => {}
        }
        ev
    }
}

/// A SAM D5x TC.
#[derive(Debug)]
pub struct Tc {
    state: Mutex<State>,
    /// Which of [`OUTPUTS`] are wired: derived from the machine, never saved.
    listen: AtomicU32,
    /// The DMA request lines pulsed, for a test.
    #[cfg(test)]
    pulses: Mutex<alloc::vec::Vec<u32>>,
}

impl Tc {
    /// The counter, for a test.
    #[must_use]
    pub fn count(&self) -> u32 {
        self.state.lock().count
    }

    fn listen(&self) -> u32 {
        self.listen.load(Ordering::Relaxed)
    }

    /// Note a DMA request pulse, for a test.
    #[cfg_attr(not(test), allow(clippy::unused_self))]
    fn pulsed(&self, line: u32) {
        #[cfg(test)]
        self.pulses.lock().push(line);
        let _ = line;
    }

    /// Pulse the event outputs `ev` names that are on, and drive the
    /// waveform outputs.
    fn emit(&self, s: &State, ctx: &mut Ctx<'_>, ev: u32) {
        if ev & OVF != 0 && s.evctrl & OVFEO != 0 {
            ctx.pulse(L_EV_OVF);
        }
        for i in 0..2 {
            if ev & (MC0 << i) != 0 && s.evctrl & (MCEO0 << i) != 0 {
                ctx.pulse(L_EV_MC0 + i);
            }
        }
        // The DMA requests (§48.6.4): set at the update condition and at
        // each match or capture, cleared by the DMAC's acknowledge — a pulse
        // the DMAC latches until an action takes it.
        let listen = self.listen();
        if ev & (OVF | RETRIG) != 0 && listen >> L_DMA_OVF & 1 != 0 {
            self.pulsed(L_DMA_OVF);
            ctx.pulse(L_DMA_OVF);
        }
        for i in 0..2 {
            if ev & (MC0 << i) != 0 && listen >> (L_DMA_MC0 + i) & 1 != 0 {
                self.pulsed(L_DMA_MC0 + i);
                ctx.pulse(L_DMA_MC0 + i);
            }
        }
        for x in 0..2 {
            if listen >> (L_WO0 + x) & 1 != 0 {
                ctx.drive(L_WO0 + x, Level::from_bool(s.wo(x as usize)));
            }
        }
    }
}

fn layout(width: u32) -> impl Fn(u32) -> Option<periph::Place> {
    move |at| {
        let fixed = match at {
            0x00..=0x03 => Some((R_CTRLA, 0x00, 4)),
            0x04 => Some((R_CTRLBCLR, 0x04, 1)),
            0x05 => Some((R_CTRLBSET, 0x05, 1)),
            0x06 | 0x07 => Some((R_EVCTRL, 0x06, 2)),
            0x08 => Some((R_INTENCLR, 0x08, 1)),
            0x09 => Some((R_INTENSET, 0x09, 1)),
            0x0a => Some((R_INTFLAG, 0x0a, 1)),
            0x0b => Some((R_STATUS, 0x0b, 1)),
            0x0c => Some((R_WAVE, 0x0c, 1)),
            0x0d => Some((R_DRVCTRL, 0x0d, 1)),
            0x0f => Some((R_DBGCTRL, 0x0f, 1)),
            0x10..=0x13 => Some((R_SYNCBUSY, 0x10, 4)),
            _ => None,
        };
        if fixed.is_some() {
            return fixed;
        }
        let w = width;
        let within = |base: u32| (base..base + w).contains(&at);
        if within(0x14) {
            Some((R_COUNT, 0x14, w))
        } else if w == 1 && at == 0x1b {
            Some((R_PER, 0x1b, 1))
        } else if within(0x1c) {
            Some((R_CC0, 0x1c, w))
        } else if within(0x1c + w) {
            Some((R_CC1, 0x1c + w, w))
        } else if w == 1 && at == 0x2f {
            Some((R_PERBUF, 0x2f, 1))
        } else if within(0x30) {
            Some((R_CCBUF0, 0x30, w))
        } else if within(0x30 + w) {
            Some((R_CCBUF1, 0x30 + w, w))
        } else {
            None
        }
    }
}

impl Peripheral for Tc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG, STATUS, COUNT, PER, CCx, PERBUF and CCBUFx in every
        // counter width (§48.5.8).
        periph::exempt_ranges(offset, &[(0x0a, 0x0c), (0x14, 0x38)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout(s.width()), |id| match id {
            R_CTRLA => s.ctrla,
            R_CTRLBCLR | R_CTRLBSET => s.ctrlb,
            R_EVCTRL => s.evctrl,
            R_INTENCLR | R_INTENSET => s.ints.en,
            R_INTFLAG => s.ints.flag,
            R_STATUS => s.status,
            R_WAVE => s.wave,
            R_DRVCTRL => s.drvctrl,
            R_DBGCTRL => s.dbgctrl,
            R_COUNT => s.count,
            R_PER => s.per,
            R_CC0 => s.cc[0],
            R_CC1 => s.cc[1],
            R_PERBUF => s.perbuf,
            R_CCBUF0 => s.ccbuf[0],
            R_CCBUF1 => s.ccbuf[1],
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let width = s.width();
        let max = s.max();
        let mut ev = 0;
        write_regs(offset, value, mask, layout(width), |id, v, m| match id {
            R_CTRLA => {
                if v & m & SWRST != 0 {
                    let (tick, dbg, ev_in, pin_in) = (s.tick, s.dbgctrl, s.ev_in, s.pin_in);
                    *s = State::fresh(tick);
                    s.dbgctrl = dbg;
                    s.ev_in = ev_in;
                    s.pin_in = pin_in;
                    return;
                }
                let was = s.ctrla & ENABLE != 0;
                let writable = if was { CTRLA_LIVE } else { CTRLA_MASK };
                s.ctrla = merge(s.ctrla, v, m & writable) & CTRLA_MASK & !SWRST;
                let now = s.ctrla & ENABLE != 0;
                if now && !was {
                    // A retrigger or start action waits for its event
                    // (§48.6.2.5.2, §48.6.2.5.4).
                    let waits = s.events_on() && matches!(s.evact(), EVACT_RETRIGGER | EVACT_START);
                    if !waits {
                        s.status &= !STOP;
                    }
                    s.sub = 0;
                    s.toggle = 0;
                } else if was && !now {
                    s.status |= STOP;
                }
            }
            R_CTRLBCLR => {
                s.ctrlb &= !(v & 7);
                ev |= s.command(v >> 5 & 7);
            }
            R_CTRLBSET => {
                s.ctrlb |= v & 7;
                ev |= s.command(v >> 5 & 7);
            }
            R_EVCTRL => s.evctrl = merge(s.evctrl, v, m) & EVCTRL_MASK,
            R_INTENCLR => s.ints.clear_enable(v),
            R_INTENSET => s.ints.set_enable(v, INT_MASK),
            R_INTFLAG => s.ints.ack(v),
            // STOP and SLAVE are read-only; the buffer-valid bits clear on
            // a written one.
            R_STATUS => s.status &= !(v & 0x38),
            R_WAVE => s.wave = v & 3,
            R_DRVCTRL => s.drvctrl = v & 3,
            R_DBGCTRL => s.dbgctrl = v & 1,
            R_COUNT => {
                s.count = merge(s.count, v, m) & max;
                s.sub = 0;
            }
            R_PER => s.per = v & 0xff,
            R_CC0 | R_CC1 => {
                let i = (id - R_CC0) as usize;
                s.cc[i] = merge(s.cc[i], v, m) & max;
            }
            R_PERBUF => {
                s.perbuf = v & 0xff;
                s.status |= PERBUFV;
            }
            R_CCBUF0 | R_CCBUF1 => {
                let i = (id - R_CCBUF0) as usize;
                s.ccbuf[i] = merge(s.ccbuf[i], v, m) & max;
                s.status |= CCBUFV0 << i;
            }
            _ => {}
        });
        self.emit(&s, ctx, ev);
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        match port {
            "evu" => Some(0),
            "pin0" => Some(1),
            "pin1" => Some(2),
            _ => None,
        }
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let mut s = self.state.lock();
        let ev = match line {
            0 => s.event(level.is_high()),
            pin => s.pin((pin - 1) as usize, level.is_high()),
        };
        self.emit(&s, ctx, ev);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let listen = (0..OUTPUTS.len() as u32)
            .filter(|&l| ctx.connected(l))
            .fold(0, |m, l| m | 1 << l);
        self.listen.store(listen, Ordering::Relaxed);
        for line in (L_EV_OVF..L_WO0).chain(L_DMA_OVF..L_DMA_MC0 + 2) {
            ctx.drive(line, Level::Low);
        }
        let s = self.state.lock();
        self.emit(&s, ctx, 0);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let (ev_in, pin_in) = (s.ev_in, s.pin_in);
        *s = State::fresh(s.tick);
        s.ev_in = ev_in;
        s.pin_in = pin_in;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.ctrla, s.ctrlb, s.evctrl] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        for v in [
            s.status, s.wave, s.drvctrl, s.dbgctrl, s.count, s.per, s.cc[0], s.cc[1], s.perbuf,
            s.ccbuf[0], s.ccbuf[1], s.toggle,
        ] {
            w.write_u32(v)?;
        }
        w.write_bool(s.ev_in)?;
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)?;
        w.write_u32(s.pin_in)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.ctrlb = r.read_u32()? & 7;
        s.evctrl = r.read_u32()? & EVCTRL_MASK;
        s.ints = Ints::load(r, INT_MASK)?;
        s.status = r.read_u32()? & 0x3b;
        s.wave = r.read_u32()? & 3;
        s.drvctrl = r.read_u32()? & 3;
        s.dbgctrl = r.read_u32()? & 1;
        let max = s.max();
        s.count = r.read_u32()? & max;
        s.per = r.read_u32()? & 0xff;
        s.cc = [r.read_u32()? & max, r.read_u32()? & max];
        s.perbuf = r.read_u32()? & 0xff;
        s.ccbuf = [r.read_u32()? & max, r.read_u32()? & max];
        s.toggle = r.read_u32()? & 3;
        s.ev_in = r.read_bool()?;
        s.sub = r.read_u64()?;
        s.tick = r.read_u64()?;
        s.pin_in = r.read_u32()? & 3;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        if !s.clocked() {
            return None;
        }
        let counts = s.counts_to_point(self.listen())?;
        let ticks = counts.checked_mul(s.period())?.checked_sub(s.sub)?;
        s.tick.checked_add(ticks.max(1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if !s.clocked() {
            s.tick = to;
            return;
        }
        let period = s.period();
        let total = s.sub + (to - s.tick);
        let counts = total / period;
        // Stop at the first count something waits for, so that its event
        // or edge goes out at its own tick.
        if let Some(d) = s.counts_to_point(self.listen())
            && d <= counts
        {
            s.tick += d * period - s.sub;
            s.sub = 0;
            let ev = s.run(d);
            self.emit(&s, ctx, ev);
            return;
        }
        s.sub = total % period;
        s.tick = to;
        s.run(counts);
        if !s.counting() {
            s.sub = 0;
        }
        self.emit(&s, ctx, 0);
    }
}

/// The `samd51.tc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x TC: an 8-, 16- or 32-bit counter on its generic clock, prescaler, \
              compare matches, capture, waveform outputs, events, one-shot and double buffering",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Tc>> {
    periph::build(props, |_, _| {
        Ok(Tc {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
            listen: AtomicU32::new(0),
            #[cfg(test)]
            pulses: Mutex::with_rank(LockRank::WIRE, alloc::vec::Vec::new()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .port("ev-ovf", PortDir::Out)
        .port_bank(alloc::string::String::from("ev-mc"), PortDir::Out, 2)
        .port_bank(alloc::string::String::from("wo"), PortDir::Out, 2)
        .port("dma-ovf", PortDir::Out)
        .port_bank(alloc::string::String::from("dma-mc"), PortDir::Out, 2)
        .port("evu", PortDir::In)
        .port_bank(alloc::string::String::from("pin"), PortDir::In, 2)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn tc() -> Block<Tc> {
        build(&Props::new()).unwrap()
    }

    /// As if every output were wired.
    fn listen_all(t: &Block<Tc>) {
        t.peripheral().listen.store(0x1f, Ordering::Relaxed);
        t.shared().reschedule();
    }

    #[test]
    fn match_frequency_mode_overflows_every_cc0_plus_one_counts() {
        let t = tc();
        // COUNT16, MFRQ, CC0 = 99, prescaler /4, OVF interrupt.
        t.poke_n(0x0c, 1, 1);
        t.poke_n(0x1c, 2, 99);
        t.poke_n(0x09, 1, OVF);
        t.poke(0x00, 2 << 8 | ENABLE);
        assert_eq!(t.next_event_tick(), Some(400));
        periph::run_for(&t, 399);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.peek_n(0x14, 2), 99);
        periph::run_for(&t, 1);
        assert_eq!(t.irq(), 1);
        assert_eq!(t.peek_n(0x14, 2), 0);
        t.poke_n(0x0a, 1, OVF);
        assert_eq!(t.irq(), 0);
        assert_eq!(t.next_event_tick(), Some(800));
    }

    #[test]
    fn a_compare_match_sets_its_flag_and_a_long_run_sets_both() {
        const MC1: u32 = 1 << 5;
        let t = tc();
        t.poke_n(0x1e, 2, 10); // CC1
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        assert_eq!(t.peek_n(0x0a, 1), MC1);
        periph::run_for(&t, 0x2_0000);
        assert_eq!(t.peek_n(0x0a, 1), MC1 | OVF | MC0);
    }

    #[test]
    fn one_shot_stops_at_the_overflow_and_retrigger_restarts() {
        let t = tc();
        // COUNT8, PER = 9, one-shot.
        t.poke(0x00, 1 << 2);
        t.poke_n(0x1b, 1, 9);
        t.poke_n(0x05, 1, ONESHOT);
        t.poke(0x00, 1 << 2 | ENABLE);
        periph::run_for(&t, 100);
        assert_eq!(t.peek_n(0x0b, 1) & STOP, STOP);
        assert_eq!(t.peek_n(0x14, 1), 0);
        assert_eq!(t.peek_n(0x0a, 1) & OVF, OVF);
        t.poke_n(0x05, 1, CMD_RETRIGGER << 5);
        periph::run_for(&t, 5);
        assert_eq!(t.peek_n(0x14, 1), 5);
    }

    #[test]
    fn counting_down_reloads_top_and_buffers_apply_at_the_overflow() {
        let t = tc();
        t.poke_n(0x0c, 1, 1); // MFRQ
        t.poke_n(0x1c, 2, 4);
        t.poke_n(0x05, 1, DIR);
        t.poke(0x14, 4);
        t.poke(0x00, ENABLE);
        t.poke_n(0x30, 2, 7); // CCBUF0
        periph::run_for(&t, 4);
        assert_eq!(t.peek_n(0x14, 2), 0);
        assert_eq!(t.peek_n(0x1c, 2), 4, "not yet");
        periph::run_for(&t, 1);
        assert_eq!(t.peek_n(0x0a, 1) & OVF, OVF);
        assert_eq!(t.peek_n(0x1c, 2), 7, "CCBUF0 applied at the underflow");
        assert_eq!(t.peek_n(0x14, 2), 7, "reloaded with the new TOP");
    }

    #[test]
    fn mode_and_prescaler_are_enable_protected() {
        let t = tc();
        t.poke(0x00, ENABLE);
        t.poke(0x00, ENABLE | 1 << 2 | 7 << 8);
        assert_eq!(t.peek(0x00), ENABLE);
        t.poke(0x00, SWRST);
        assert_eq!(t.peek(0x00), 0);
        assert_eq!(t.peek_n(0x0b, 1), STOP);
    }

    #[test]
    fn npwm_waveform_edges_are_events_while_listened() {
        let t = tc();
        // COUNT8, PER = 9, NPWM, CC1 = 3: WO[1] high for 3 counts of 10.
        t.poke(0x00, 1 << 2);
        t.poke_n(0x1b, 1, 9);
        t.poke_n(0x0c, 1, WAVE_NPWM);
        t.poke_n(0x1d, 1, 3);
        t.poke(0x00, 1 << 2 | ENABLE);
        assert_eq!(t.next_event_tick(), None, "nothing listens");
        listen_all(&t);
        let mut highs = 0;
        for _ in 0..100 {
            let next = t.next_event_tick().unwrap();
            assert!(next > t.current_tick());
            let before = t.peripheral().state.lock().wo(1);
            let from = t.current_tick();
            t.advance_to(next);
            if before {
                highs += t.current_tick() - from;
            }
        }
        let elapsed = t.current_tick();
        assert_eq!(highs * 10 / elapsed, 3, "a 30% duty cycle");
    }

    #[test]
    fn nfrq_toggles_at_each_match() {
        let t = tc();
        t.poke_n(0x1c, 2, 5); // CC0
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 5);
        assert!(t.peripheral().state.lock().wo(0));
        periph::run_for(&t, 0x1_0000);
        assert!(!t.peripheral().state.lock().wo(0), "toggled again a period later");
        t.poke_n(0x0d, 1, 1); // INVEN0
        assert!(t.peripheral().state.lock().wo(0));
    }

    #[test]
    fn count_events_count_instead_of_the_clock() {
        let t = tc();
        t.poke_n(0x06, 2, TCEI | EVACT_COUNT);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 1000);
        assert_eq!(t.peek_n(0x14, 2), 0);
        for _ in 0..3 {
            t.shared().input(|p, ctx| {
                p.set_input(ctx, 0, Level::High);
                p.set_input(ctx, 0, Level::Low);
            });
        }
        assert_eq!(t.peek_n(0x14, 2), 3);
    }

    #[test]
    fn ppw_captures_period_and_width() {
        let t = tc();
        // CAPTEN0 | CAPTEN1, PPW.
        t.poke_n(0x06, 2, TCEI | EVACT_PPW);
        t.poke(0x00, 3 << 16 | ENABLE);
        let edge = |high| t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::from_bool(high)));
        edge(true);
        t.poke_n(0x0a, 1, INT_MASK); // the first capture is no period
        periph::run_for(&t, 30);
        edge(false);
        periph::run_for(&t, 70);
        edge(true);
        assert_eq!(t.peek_n(0x1c, 2), 100, "the period in CC0");
        assert_eq!(t.peek_n(0x1e, 2), 30, "the pulse width in CC1");
        assert_eq!(t.peek_n(0x0a, 1) & (MC0 | MC0 << 1), MC0 | MC0 << 1);
        edge(false);
        assert_eq!(t.peek_n(0x0a, 1) & ERR, ERR, "MC1 still set: an overrun");
    }

    #[test]
    fn a_retrigger_raises_the_overflow_dma_request() {
        let t = tc();
        t.peripheral().listen.store(1 << L_DMA_OVF, Ordering::Relaxed);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        t.peripheral().pulses.lock().clear();
        t.poke_n(0x05, 1, 1 << 5); // CMD = RETRIGGER
        assert_eq!(*t.peripheral().pulses.lock(), [L_DMA_OVF]);
    }

    /// Drive `pinx` (input `1 + x`) to `level`.
    fn pin(t: &Block<Tc>, x: u32, level: bool) {
        t.shared().input(|p, ctx| p.set_input(ctx, 1 + x, Level::from_bool(level)));
    }

    #[test]
    fn a_channel_captures_from_its_pin() {
        let t = tc();
        // Channel 0 captures from its pin on the rising edge, channel 1 on
        // the falling one (INVEN1).
        t.poke_n(0x0d, 1, 2);
        t.poke(0x00, COPEN0 | COPEN0 << 1 | 3 << 16 | ENABLE);
        periph::run_for(&t, 25);
        pin(&t, 0, true);
        assert_eq!(t.peek_n(0x1c, 2), 25);
        assert_eq!(t.peek_n(0x0a, 1) & MC0, MC0);
        pin(&t, 1, true);
        assert_eq!(t.peek_n(0x0a, 1) & MC0 << 1, 0, "a rising edge, inverted");
        periph::run_for(&t, 5);
        pin(&t, 1, false);
        assert_eq!(t.peek_n(0x1e, 2), 30);
        // An event no longer captures into a pin channel.
        t.poke_n(0x0a, 1, 0x33);
        t.poke_n(0x06, 2, TCEI | EVACT_STAMP);
        t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::High));
        assert_eq!(t.peek_n(0x0a, 1) & (MC0 | MC0 << 1), 0);
    }

    #[test]
    fn retrigger_action_waits_for_its_event() {
        let t = tc();
        t.poke_n(0x06, 2, TCEI | EVACT_RETRIGGER);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 50);
        assert_eq!(t.peek_n(0x14, 2), 0);
        t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::High));
        periph::run_for(&t, 50);
        assert_eq!(t.peek_n(0x14, 2), 50);
    }

    #[test]
    fn a_debug_read_has_no_side_effect() {
        let t = tc();
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 7);
        assert_eq!(t.debug_peek_n(0x14, 2), 7);
        assert_eq!(t.current_tick(), 7);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = tc();
        a.poke_n(0x0c, 1, WAVE_NFRQ);
        a.poke(0x00, 3 << 8 | ENABLE);
        periph::run_for(&a, 1234);
        let b = tc();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().count(), a.peripheral().count());
    }
}
