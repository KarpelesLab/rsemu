//! The SAM D5x real-time counter (`samd51.rtc`; DS60001507N §21).
//!
//! | Offset | Mode 0 (COUNT32) | Mode 1 (COUNT16) | Mode 2 (CLOCK) |
//! | --- | --- | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `MODE` (3:2), `MATCHCLR` (7), `PRESCALER` (11:8) | the same, no `MATCHCLR` | the same, `CLKREP` (6) |
//! | `0x02`, `0x04` | `CTRLB`, `EVCTRL` | | |
//! | `0x08`, `0x0a`, `0x0c` | `INTENCLR`, `INTENSET`, `INTFLAG`: `PER0-7`, `CMP0-1`, `OVF` (15) | `PER2-7`, `CMP0-3`, `OVF` | `PER0-7`, `ALARM0-1`, `OVF` |
//! | `0x0e`, `0x10`, `0x14` | `DBGCTRL`, `SYNCBUSY` (always zero), `FREQCORR` | | |
//! | `0x18` | `COUNT` (32) | `COUNT` (16), `PER` at `0x1c` | `CLOCK`: seconds, minutes, hours, day, month, year |
//! | `0x20`… | `COMP0`, `COMP1` (32) | `COMP0`…`COMP3` (16) | `ALARM0`, `MASK0` (`0x24`), `ALARM1`, `MASK1` (`0x2c`) |
//! | `0x40`…`0x4c` | `GP0`…`GP3` | | |
//! | `0x60`, `0x64`, `0x68` | `TAMPCTRL`, `TIMESTAMP`, `TAMPID` | | |
//! | `0x80`…`0x9c` | `BKUP0`…`BKUP7` | | |
//!
//! # Time
//!
//! The object's `clock` is the 32.768 kHz oscillator; `CLK_RTC_OSC` is that,
//! or a 32nd of it while the `osc1k` input is high — `samd51.clocks`' `rtc1k`
//! output, which follows `OSC32KCTRL.RTCCTRL` choosing a 1.024 kHz source.
//! The counter advances on `CLK_RTC_OSC / 2^(PRESCALER − 1)` (§21.6.2.1;
//! `PRESCALER` 0, `OFF`, counts every cycle as `DIV1` does — §21.8.1's
//! table gives both as `GCLK_RTC/1`), and periodic flag *n* rises every
//! `2^(n+3)` cycles of `CLK_RTC_OSC` whenever the prescaler is not off
//! (§21.6.8.1).
//!
//! * **Mode 0**: 32 bits, `OVF` at the wrap; `CMPn` is set on the count after
//!   the counter equals `COMPn`, and with `MATCHCLR` that count clears it,
//!   setting `OVF` with `CMP0` (§21.6.2.3).
//! * **Mode 1**: 16 bits up to `PER`, then zero with `OVF`; `CMP0-3` as in
//!   mode 0 (§21.6.2.4).
//! * **Mode 2**: one count is one second of a clock/calendar — seconds,
//!   minutes, hours (24-hour, or 12-hour with the PM bit under `CLKREP`),
//!   day, month and a six-bit year whose reference is a leap year, so a year
//!   divisible by four is one (§21.6.2.5). `ALARMn` matches the fields
//!   `MASKn.SEL` selects; `MATCHCLR` clears the clock on `ALARM0`. `OVF` is
//!   the wrap after 23:59:59 on 31 December of year 63.
//!
//! The block is advanced lazily: a flag whose interrupt is enabled is an
//! event, everything else is caught up when read.
//!
//! # Events (§21.6.6)
//!
//! The outputs `ev-per0`…`ev-per7`, `ev-cmp0`…`ev-cmp3` (`ALARM0`/`1` in
//! mode 2), `ev-tamper` and `ev-ovf` are the event generators `RTC_PERx`,
//! `RTC_CMPx`, `RTC_TAMPER` and `RTC_OVF`: with the matching `EVCTRL` bit
//! set — `PEREOx`, `CMPEOx`, `TAMPEREO`, `OVFEO`, at the `INTFLAG` bit's
//! position — each time the flag's condition occurs the output pulses, at
//! the exact `CLK_RTC_OSC` cycle, scheduled only while it is wired. Tamper
//! detection is not modelled, so `ev-tamper` never pulses, and the tamper
//! event input (`TAMPEVEI`) has nothing to act on.
//!
//! The backup and general-purpose registers keep their values across a warm
//! reset — they are on the backup supply — and clear at power-on. Frequency
//! correction (`FREQCORR`), tamper detection and the timestamp are storage; `COUNTSYNC` and `CLOCKSYNC` change nothing, as every
//! read is current.
//!
//! Sources: the DS section above; offsets from the SAMD51 DFP's
//! `component/rtc.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::PortDir;

const CLASS_NAME: &str = "samd51.rtc";
const STATE_VERSION: u32 = 1;

/// The event outputs, by line; line *l* is `INTFLAG` bit [`EV_BITS`]`[l]`.
const OUTPUTS: [&str; 14] = [
    "ev-per0", "ev-per1", "ev-per2", "ev-per3", "ev-per4", "ev-per5", "ev-per6", "ev-per7",
    "ev-cmp0", "ev-cmp1", "ev-cmp2", "ev-cmp3", "ev-tamper", "ev-ovf",
];
const EV_BITS: [u32; 14] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 14, 15];

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CLKREP: u32 = 1 << 6;
const MATCHCLR: u32 = 1 << 7;
/// `CTRLA` bits writable while enabled.
const CTRLA_LIVE: u32 = ENABLE | 1 << 15 | 1 << 14;

const OVF: u32 = 1 << 15;
const CMP0: u32 = 1 << 8;

const MODE0: u32 = 0;
const MODE1: u32 = 1;
const MODE2: u32 = 2;

/// Ticks of the 32.768 kHz clock in one cycle of a 1.024 kHz source.
const DIV_1K: u64 = 32;

// Register identifiers.
const R_CTRLA: u32 = 0;
const R_CTRLB: u32 = 1;
const R_EVCTRL: u32 = 2;
const R_INTENCLR: u32 = 3;
const R_INTENSET: u32 = 4;
const R_INTFLAG: u32 = 5;
const R_DBGCTRL: u32 = 6;
const R_SYNCBUSY: u32 = 7;
const R_FREQCORR: u32 = 8;
const R_COUNT: u32 = 9;
const R_PER: u32 = 10;
const R_COMP: u32 = 11; // ..14
const R_ALARM: u32 = 15; // 15, 16
const R_MASK: u32 = 17; // 17, 18
const R_GP: u32 = 19; // ..22
const R_TAMPCTRL: u32 = 23;
const R_TIMESTAMP: u32 = 24;
const R_TAMPID: u32 = 25;
const R_BKUP: u32 = 26; // ..33

fn layout(mode: u32) -> impl Fn(u32) -> Option<periph::Place> {
    move |at| {
        Some(match at {
            0x00 | 0x01 => (R_CTRLA, 0x00, 2),
            0x02 | 0x03 => (R_CTRLB, 0x02, 2),
            0x04..=0x07 => (R_EVCTRL, 0x04, 4),
            0x08 | 0x09 => (R_INTENCLR, 0x08, 2),
            0x0a | 0x0b => (R_INTENSET, 0x0a, 2),
            0x0c | 0x0d => (R_INTFLAG, 0x0c, 2),
            0x0e => (R_DBGCTRL, 0x0e, 1),
            0x10..=0x13 => (R_SYNCBUSY, 0x10, 4),
            0x14 => (R_FREQCORR, 0x14, 1),
            0x18 | 0x19 if mode == MODE1 => (R_COUNT, 0x18, 2),
            0x18..=0x1b if mode != MODE1 => (R_COUNT, 0x18, 4),
            0x1c | 0x1d if mode == MODE1 => (R_PER, 0x1c, 2),
            0x20..=0x27 if mode == MODE1 => {
                let n = (at - 0x20) / 2;
                (R_COMP + n, 0x20 + 2 * n, 2)
            }
            0x20..=0x27 if mode == MODE0 => {
                let n = (at - 0x20) / 4;
                (R_COMP + n, 0x20 + 4 * n, 4)
            }
            0x20..=0x23 | 0x28..=0x2b if mode == MODE2 => {
                let n = (at - 0x20) / 8;
                (R_ALARM + n, 0x20 + 8 * n, 4)
            }
            0x24 | 0x2c if mode == MODE2 => {
                let n = (at - 0x24) / 8;
                (R_MASK + n, at, 1)
            }
            0x40..=0x4f => {
                let n = (at - 0x40) / 4;
                (R_GP + n, 0x40 + 4 * n, 4)
            }
            0x60..=0x63 => (R_TAMPCTRL, 0x60, 4),
            0x64..=0x67 => (R_TIMESTAMP, 0x64, 4),
            0x68..=0x6b => (R_TAMPID, 0x68, 4),
            0x80..=0x9f => {
                let n = (at - 0x80) / 4;
                (R_BKUP + n, 0x80 + 4 * n, 4)
            }
            _ => return None,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    evctrl: u32,
    inten: u32,
    flag: u32,
    dbgctrl: u32,
    freqcorr: u32,
    count: u32,
    per: u32,
    comp: [u32; 4],
    alarm: [u32; 2],
    mask: [u32; 2],
    gp: [u32; 4],
    tampctrl: u32,
    tampid: u32,
    bkup: [u32; 8],
    /// `CLK_RTC_OSC` is the 1.024 kHz source.
    osc1k: bool,
    /// Cycles of `CLK_RTC_OSC` since the counter was enabled.
    osc: u64,
    /// Clock ticks since the last whole `CLK_RTC_OSC` cycle.
    sub: u64,
    tick: u64,
    /// The flags raised by the run under way, whether or not they were
    /// already set: what its event outputs pulse for. Never saved.
    seen: u32,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            evctrl: 0,
            inten: 0,
            flag: 0,
            dbgctrl: 0,
            freqcorr: 0,
            count: 0,
            per: 0,
            comp: [0; 4],
            alarm: [0; 2],
            mask: [0; 2],
            gp: [0; 4],
            tampctrl: 0,
            tampid: 0,
            bkup: [0; 8],
            osc1k: false,
            osc: 0,
            sub: 0,
            tick,
            seen: 0,
        }
    }

    /// Raise `flags`.
    fn raise(&mut self, flags: u32) {
        self.flag |= flags;
        self.seen |= flags;
    }

    /// The flags something waits for: enabled interrupts whose flag is
    /// clear, and event outputs that are on and wired (`listen`, by line).
    fn watched(&self, listen: u32) -> u32 {
        let eo = (0..EV_BITS.len())
            .filter(|&l| listen >> l & 1 != 0)
            .fold(0, |m, l| m | 1 << EV_BITS[l]);
        (self.inten & !self.flag) | (self.evctrl & eo & 0xcfff)
    }

    /// The `CLK_RTC_OSC` cycle the next flag `armed` names is raised at.
    fn next_osc(&self, armed: u32) -> Option<u64> {
        let mut best: Option<u64> = None;
        if let Some(counts) = self.counts_to_event(armed) {
            let div = self.div();
            best = Some((self.osc / div + counts) * div);
        }
        let armed_per = armed & self.per_mask();
        for n in 0..8 {
            if armed_per >> n & 1 != 0 {
                let period = 1u64 << (n + 3);
                let target = (self.osc / period + 1) * period;
                best = Some(best.map_or(target, |b| b.min(target)));
            }
        }
        best
    }

    fn mode(&self) -> u32 {
        self.ctrla >> 2 & 3
    }

    fn running(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    /// `CLK_RTC_OSC` cycles per count.
    fn div(&self) -> u64 {
        1 << ((self.ctrla >> 8 & 0xf).clamp(1, 11) - 1)
    }

    fn ticks_per_osc(&self) -> u64 {
        if self.osc1k { DIV_1K } else { 1 }
    }

    /// The flags `PERn` can raise in this mode.
    fn per_mask(&self) -> u32 {
        // "Periodic events and interrupts are not available when the
        // prescaler is off" (§21.8.1, `PRESCALER`).
        if self.ctrla >> 8 & 0xf == 0 {
            0
        } else if self.mode() == MODE1 {
            0xfc
        } else {
            0xff
        }
    }

    /// Counts from here until the counter does something an enabled, clear
    /// flag cares about; `None` if nothing does.
    fn counts_to_event(&self, armed: u32) -> Option<u64> {
        let armed = armed & 0xff00;
        if armed == 0 {
            return None;
        }
        let c = u64::from(self.count);
        match self.mode() {
            MODE2 => Some(1),
            MODE1 => {
                let top = u64::from(self.per & 0xffff);
                let mut best: Option<u64> = None;
                let mut take = |d: u64| best = Some(best.map_or(d, |b| b.min(d)));
                let wrap = if c <= top { top - c + 1 } else { 0x1_0000 - c };
                if armed & OVF != 0 {
                    take(wrap);
                }
                for (n, comp) in self.comp.iter().enumerate() {
                    if armed & (CMP0 << n) != 0 {
                        let v = u64::from(comp & 0xffff);
                        // The flag rises on the count after the match.
                        take(if v >= c { v - c + 1 } else { wrap + v + 1 });
                    }
                }
                best
            }
            _ => {
                let mut best: Option<u64> = None;
                let mut take = |d: u64| best = Some(best.map_or(d, |b| b.min(d)));
                let top = if self.ctrla & MATCHCLR != 0 {
                    u64::from(self.comp[0])
                } else {
                    u64::from(u32::MAX)
                };
                let wrap = if c <= top { top - c + 1 } else { (1u64 << 32) - c };
                if armed & OVF != 0 {
                    take(wrap);
                }
                for (n, comp) in self.comp.iter().take(2).enumerate() {
                    if armed & (CMP0 << n) != 0 {
                        let v = u64::from(*comp);
                        take(if v >= c { v - c + 1 } else { wrap + v + 1 });
                    }
                }
                best
            }
        }
    }

    /// One count.
    fn step(&mut self) {
        match self.mode() {
            MODE2 => {
                let next = calendar_next(self.count, self.ctrla & CLKREP != 0);
                let wrapped = next.is_none();
                self.count = next.unwrap_or(0x0021_0000);
                if wrapped {
                    self.raise(OVF);
                }
                for n in 0..2 {
                    if alarm_match(self.count, self.alarm[n], self.mask[n]) {
                        self.raise(CMP0 << n);
                        if n == 0 && self.ctrla & MATCHCLR != 0 {
                            self.count = 0x0021_0000;
                        }
                    }
                }
            }
            MODE1 => {
                let c = self.count & 0xffff;
                for n in 0..4 {
                    if c == self.comp[n] & 0xffff {
                        self.raise(CMP0 << n);
                    }
                }
                if c == self.per & 0xffff {
                    self.count = 0;
                    self.raise(OVF);
                } else {
                    self.count = (c + 1) & 0xffff;
                }
            }
            _ => {
                let c = self.count;
                for n in 0..2 {
                    if c == self.comp[n] {
                        self.raise(CMP0 << n);
                    }
                }
                if self.ctrla & MATCHCLR != 0 && c == self.comp[0] {
                    self.count = 0;
                    self.raise(OVF);
                } else {
                    let (next, wrapped) = c.overflowing_add(1);
                    self.count = next;
                    if wrapped {
                        self.raise(OVF);
                    }
                }
            }
        }
    }

    /// Move on by `cycles` cycles of `CLK_RTC_OSC`.
    fn run(&mut self, cycles: u64) {
        if cycles == 0 {
            return;
        }
        let from = self.osc;
        let to = from + cycles;
        self.osc = to;
        // The periodic flags.
        for n in 0..8 {
            let period = 1u64 << (n + 3);
            if to / period > from / period {
                self.raise((1 << n) & self.per_mask());
            }
        }
        let div = self.div();
        let mut counts = to / div - from / div;
        // Whole periods of a free-running counter in modes 0 and 1 need not
        // be stepped one by one; the calendar is stepped by the second.
        if self.mode() != MODE2 && counts > 0x2_0000 {
            let period = match self.mode() {
                MODE1 => u64::from(self.per & 0xffff) + 1,
                _ if self.ctrla & MATCHCLR != 0 => u64::from(self.comp[0]) + 1,
                _ => 1 << 32,
            };
            if counts > 2 * period {
                let skip = (counts / period - 1) * period;
                counts -= skip;
                self.raise(OVF);
                let slots = if self.mode() == MODE1 { 4 } else { 2 };
                for n in 0..slots {
                    if u64::from(self.comp[n]) < period {
                        self.raise(CMP0 << n);
                    }
                }
            }
        }
        for _ in 0..counts {
            self.step();
        }
    }
}

/// The calendar one second on from `clock`, or `None` past the last second
/// of year 63.
fn calendar_next(clock: u32, twelve_hour: bool) -> Option<u32> {
    let sec = clock & 0x3f;
    let min = clock >> 6 & 0x3f;
    let mut hour = clock >> 12 & 0x1f;
    let day = clock >> 17 & 0x1f;
    let month = clock >> 22 & 0xf;
    let year = clock >> 26 & 0x3f;
    let pack = |s: u32, mi: u32, h: u32, d: u32, mo: u32, y: u32| {
        s | mi << 6 | h << 12 | d << 17 | mo << 22 | y << 26
    };
    if sec < 59 {
        return Some(pack(sec + 1, min, hour, day, month, year));
    }
    if min < 59 {
        return Some(pack(0, min + 1, hour, day, month, year));
    }
    // The hour, in the representation CLKREP picks: 0–23, or 1–12 with the
    // PM bit (4) set from noon.
    let next_day;
    if twelve_hour {
        let pm = hour & 0x10 != 0;
        let h = hour & 0xf;
        match (h, pm) {
            (11, false) => {
                hour = 12 | 0x10;
                next_day = false;
            }
            (11, true) => {
                hour = 12;
                next_day = true;
            }
            (12, p) => {
                hour = 1 | if p { 0x10 } else { 0 };
                next_day = false;
            }
            (h, p) => {
                hour = (h + 1) | if p { 0x10 } else { 0 };
                next_day = false;
            }
        }
    } else if hour < 23 {
        hour += 1;
        next_day = false;
    } else {
        hour = 0;
        next_day = true;
    }
    if !next_day {
        return Some(pack(0, 0, hour, day, month, year));
    }
    let days = match month {
        2 if year.is_multiple_of(4) => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    };
    if day < days {
        return Some(pack(0, 0, hour, day + 1, month, year));
    }
    if month < 12 {
        return Some(pack(0, 0, hour, 1, month + 1, year));
    }
    if year < 63 {
        return Some(pack(0, 0, hour, 1, 1, year + 1));
    }
    None
}

/// Whether `clock` matches `alarm` on the fields `mask.SEL` names.
fn alarm_match(clock: u32, alarm: u32, mask: u32) -> bool {
    let bits = match mask & 7 {
        0 => return false,
        1 => 0x3f,
        2 => 0xfff,
        3 => 0x1_ffff,
        4 => 0x3f_ffff,
        5 => 0x3ff_ffff,
        _ => u32::MAX,
    };
    clock & bits == alarm & bits
}

/// A SAM D5x RTC.
#[derive(Debug)]
pub struct Rtc {
    state: Mutex<State>,
    /// Which of [`OUTPUTS`] are wired: derived from the machine, never saved.
    listen: AtomicU32,
}

impl Rtc {
    fn listen(&self) -> u32 {
        self.listen.load(Ordering::Relaxed)
    }

    /// Pulse the event outputs for the flags `seen` names that are on.
    fn emit(s: &State, ctx: &mut Ctx<'_>, seen: u32) {
        for (line, bit) in EV_BITS.iter().enumerate() {
            if seen >> bit & 1 != 0 && s.evctrl >> bit & 1 != 0 {
                ctx.pulse(line as u32);
            }
        }
    }

    /// `COUNT` (or `CLOCK`), for a test.
    #[must_use]
    pub fn count(&self) -> u32 {
        self.state.lock().count
    }
}

impl Peripheral for Rtc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG (§21.5.8).
        periph::exempt_ranges(offset, &[(0x0c, 0x0e)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout(s.mode()), |id| match id {
            R_CTRLA => s.ctrla,
            R_CTRLB => s.ctrlb,
            R_EVCTRL => s.evctrl,
            R_INTENCLR | R_INTENSET => s.inten,
            R_INTFLAG => s.flag,
            R_DBGCTRL => s.dbgctrl,
            R_FREQCORR => s.freqcorr,
            R_COUNT => s.count,
            R_PER => s.per,
            R_TAMPCTRL => s.tampctrl,
            R_TAMPID => s.tampid,
            i if (R_COMP..R_COMP + 4).contains(&i) => s.comp[(i - R_COMP) as usize],
            i if (R_ALARM..R_ALARM + 2).contains(&i) => s.alarm[(i - R_ALARM) as usize],
            i if (R_MASK..R_MASK + 2).contains(&i) => s.mask[(i - R_MASK) as usize],
            i if (R_GP..R_GP + 4).contains(&i) => s.gp[(i - R_GP) as usize],
            i if (R_BKUP..R_BKUP + 8).contains(&i) => s.bkup[(i - R_BKUP) as usize],
            _ => 0,
        })
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let mode = s.mode();
        let enabled = s.ctrla & ENABLE != 0;
        write_regs(offset, value, mask, layout(mode), |id, v, m| match id {
            R_CTRLA => {
                if v & SWRST != 0 {
                    // Everything but DBGCTRL and the backup domain.
                    let (tick, dbg, bkup, gp, osc1k) = (s.tick, s.dbgctrl, s.bkup, s.gp, s.osc1k);
                    *s = State::fresh(tick);
                    s.dbgctrl = dbg;
                    s.bkup = bkup;
                    s.gp = gp;
                    s.osc1k = osc1k;
                    return;
                }
                let writable = if enabled { CTRLA_LIVE } else { 0xffff };
                s.ctrla = merge(s.ctrla, v, m & writable) & 0xffce;
                if s.ctrla & ENABLE != 0 && !enabled {
                    s.osc = 0;
                    s.sub = 0;
                }
            }
            R_CTRLB if !enabled => s.ctrlb = merge(s.ctrlb, v, m) & 0x77f3,
            R_EVCTRL if !enabled => s.evctrl = merge(s.evctrl, v, m),
            R_INTENCLR => s.inten &= !v,
            R_INTENSET => s.inten |= v & 0xcfff,
            R_INTFLAG => s.flag &= !v,
            R_DBGCTRL => s.dbgctrl = v & 1,
            R_FREQCORR => s.freqcorr = v & 0xff,
            R_COUNT => {
                s.count = merge(s.count, v, m);
                if mode == MODE1 {
                    s.count &= 0xffff;
                }
            }
            R_PER => s.per = merge(s.per, v, m) & 0xffff,
            R_TAMPCTRL if !enabled => s.tampctrl = merge(s.tampctrl, v, m),
            R_TAMPID => s.tampid &= !v,
            i if (R_COMP..R_COMP + 4).contains(&i) => {
                let n = (i - R_COMP) as usize;
                s.comp[n] = merge(s.comp[n], v, m);
            }
            i if (R_ALARM..R_ALARM + 2).contains(&i) => {
                let n = (i - R_ALARM) as usize;
                s.alarm[n] = merge(s.alarm[n], v, m);
            }
            i if (R_MASK..R_MASK + 2).contains(&i) => s.mask[(i - R_MASK) as usize] = v & 7,
            i if (R_GP..R_GP + 4).contains(&i) => {
                let n = (i - R_GP) as usize;
                s.gp[n] = merge(s.gp[n], v, m);
            }
            i if (R_BKUP..R_BKUP + 8).contains(&i) => {
                let n = (i - R_BKUP) as usize;
                s.bkup[n] = merge(s.bkup[n], v, m);
            }
            _ => {}
        });
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        u32::from(s.flag & s.inten != 0)
    }

    fn input(&self, port: &str) -> Option<u32> {
        (port == "osc1k").then_some(0)
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let listen = (0..OUTPUTS.len() as u32)
            .filter(|&l| ctx.connected(l))
            .fold(0, |m, l| m | 1 << l);
        self.listen.store(listen, Ordering::Relaxed);
        for line in 0..OUTPUTS.len() as u32 {
            ctx.drive(line, Level::Low);
        }
    }

    fn set_input(&self, _ctx: &mut Ctx<'_>, _line: u32, level: Level) {
        let mut s = self.state.lock();
        if s.osc1k != level.is_high() {
            s.osc1k = level.is_high();
            s.sub = 0;
        }
    }

    fn reset(&self, kind: ResetKind) {
        let mut s = self.state.lock();
        let (tick, bkup, gp, osc1k) = (s.tick, s.bkup, s.gp, s.osc1k);
        *s = State::fresh(tick);
        s.osc1k = osc1k;
        if !kind.is_power_on() {
            s.bkup = bkup;
            s.gp = gp;
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.ctrla, s.ctrlb, s.evctrl, s.inten, s.flag, s.dbgctrl, s.freqcorr, s.count, s.per,
            s.tampctrl, s.tampid,
        ] {
            w.write_u32(v)?;
        }
        for v in s.comp.iter().chain(&s.alarm).chain(&s.mask).chain(&s.gp).chain(&s.bkup) {
            w.write_u32(*v)?;
        }
        w.write_bool(s.osc1k)?;
        w.write_u64(s.osc)?;
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()? & 0xffce;
        s.ctrlb = r.read_u32()? & 0x77f3;
        s.evctrl = r.read_u32()?;
        s.inten = r.read_u32()? & 0xcfff;
        s.flag = r.read_u32()? & 0xcfff;
        s.dbgctrl = r.read_u32()? & 1;
        s.freqcorr = r.read_u32()? & 0xff;
        s.count = r.read_u32()?;
        s.per = r.read_u32()? & 0xffff;
        s.tampctrl = r.read_u32()?;
        s.tampid = r.read_u32()?;
        let mut s2 = s;
        for v in s2
            .comp
            .iter_mut()
            .chain(s2.alarm.iter_mut())
            .chain(s2.mask.iter_mut())
            .chain(s2.gp.iter_mut())
            .chain(s2.bkup.iter_mut())
        {
            *v = r.read_u32()?;
        }
        s = s2;
        s.osc1k = r.read_bool()?;
        s.osc = r.read_u64()?;
        s.sub = r.read_u64()?;
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        if !s.running() {
            return None;
        }
        let tpo = s.ticks_per_osc();
        let cycles = s.next_osc(s.watched(self.listen()))? - s.osc;
        let ticks = cycles.checked_mul(tpo)?.checked_sub(s.sub)?;
        s.tick.checked_add(ticks.max(1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if !s.running() {
            s.tick = to;
            return;
        }
        let tpo = s.ticks_per_osc();
        let total = s.sub + (to - s.tick);
        let cycles = total / tpo;
        s.seen = 0;
        // An event output goes out at its own cycle: stop there.
        if let Some(at) = s.next_osc(s.watched(self.listen())) {
            let d = at - s.osc;
            if d <= cycles {
                s.tick += d * tpo - s.sub;
                s.sub = 0;
                s.run(d);
                let seen = s.seen;
                Rtc::emit(&s, ctx, seen);
                return;
            }
        }
        s.sub = total % tpo;
        s.tick = to;
        s.run(cycles);
    }
}

/// The `samd51.rtc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x RTC: 32-bit and 16-bit counters with compares and a clock/calendar with alarms",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Rtc>> {
    periph::build(props, |_, _| {
        Ok(Rtc {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
            listen: AtomicU32::new(0),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .port("osc1k", PortDir::In)
        .port_bank(alloc::string::String::from("ev-per"), PortDir::Out, 8)
        .port_bank(alloc::string::String::from("ev-cmp"), PortDir::Out, 4)
        .port("ev-tamper", PortDir::Out)
        .port("ev-ovf", PortDir::Out)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn rtc() -> Block<Rtc> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn mode0_compare_with_matchclr_is_a_periodic_interrupt() {
        let r = rtc();
        // DIV1 (PRESCALER 1), MATCHCLR, COMP0 = 9: a count of ten.
        r.poke(0x20, 9);
        r.poke(0x24, 0x1000);
        r.poke_n(0x0a, 2, CMP0);
        r.poke_n(0x00, 2, 1 << 8 | MATCHCLR | ENABLE);
        assert_eq!(r.next_event_tick(), Some(10));
        periph::run_for(&r, 9);
        assert_eq!(r.irq(), 0);
        periph::run_for(&r, 1);
        assert_eq!(r.irq(), 1);
        assert_eq!(r.peek_n(0x0c, 2), CMP0 | OVF | 0x01, "and PER0, at eight cycles");
        assert_eq!(r.peek(0x18), 0);
    }

    #[test]
    fn prescaler_off_counts_every_cycle_with_no_periodic_flags() {
        let r = rtc();
        // PRESCALER 0 (OFF) is GCLK_RTC/1 as DIV1 is (§21.8.1); only the
        // periodic flags go.
        r.poke(0x20, 31);
        r.poke_n(0x0a, 2, CMP0 | 0xff);
        r.poke_n(0x00, 2, MATCHCLR | ENABLE);
        periph::run_for(&r, 32);
        let flags = r.peek_n(0x0c, 2);
        assert_eq!(flags & (CMP0 | OVF), CMP0 | OVF, "the match came at 32 cycles");
        assert_eq!(flags & 0xff, 0, "and no PERn");
    }

    #[test]
    fn a_1k_source_slows_the_count_by_32() {
        let r = rtc();
        r.shared().run(|p, ctx| p.set_input(ctx, 0, Level::High));
        // DIV1024 of 1.024 kHz: one count a second.
        r.poke_n(0x00, 2, 11 << 8 | ENABLE);
        periph::run_for(&r, 32_768 * 3);
        assert_eq!(r.peek(0x18), 3);
    }

    #[test]
    fn mode1_wraps_at_per() {
        let r = rtc();
        r.poke_n(0x00, 2, MODE1 << 2);
        r.poke_n(0x1c, 2, 4);
        r.poke_n(0x0a, 2, OVF);
        r.poke_n(0x00, 2, MODE1 << 2 | 1 << 8 | ENABLE);
        periph::run_for(&r, 5);
        assert_eq!(r.irq(), 1);
        assert_eq!(r.peek_n(0x18, 2), 0);
    }

    #[test]
    fn mode2_runs_a_calendar_with_an_alarm() {
        let r = rtc();
        r.poke_n(0x00, 2, MODE2 << 2);
        // 28 Feb year 4 (a leap year), 23:59:58.
        let clock = 58 | 59 << 6 | 23 << 12 | 28 << 17 | 2 << 22 | 4 << 26;
        r.poke(0x18, clock);
        // Alarm on 00:00:00 of the day (MASK SEL = HHMMSS).
        r.poke(0x20, 0);
        r.poke_n(0x24, 1, 3);
        r.poke_n(0x0a, 2, CMP0);
        r.poke_n(0x00, 2, MODE2 << 2 | 1 << 8 | ENABLE);
        periph::run_for(&r, 2);
        let now = r.peek(0x18);
        assert_eq!(now >> 17 & 0x1f, 29, "the 29th of February");
        assert_eq!(now & 0x1_ffff, 0, "midnight");
        assert_eq!(r.irq(), 1, "the alarm");
    }

    #[test]
    fn a_wired_period_event_is_scheduled_at_its_cycle() {
        let r = rtc();
        // PER2 every 32 cycles, PEREO2 on, nothing enabled to interrupt.
        r.poke_n(0x04, 4, 1 << 2);
        r.poke_n(0x00, 2, 1 << 8 | ENABLE);
        assert_eq!(r.next_event_tick(), None, "not wired");
        r.peripheral().listen.store(1 << 2, Ordering::Relaxed);
        r.shared().reschedule();
        assert_eq!(r.next_event_tick(), Some(32));
        r.advance_to(32);
        assert_eq!(r.next_event_tick(), Some(64), "every period, flag set or not");
    }

    #[test]
    fn the_backup_registers_survive_a_warm_reset() {
        let r = rtc();
        r.poke(0x80, 0x1234);
        r.reset(ResetKind::Warm);
        assert_eq!(r.peek(0x80), 0x1234);
        r.reset(ResetKind::Cold);
        assert_eq!(r.peek(0x80), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = rtc();
        a.poke(0x84, 7);
        a.poke_n(0x00, 2, 3 << 8 | ENABLE);
        periph::run_for(&a, 1000);
        let b = rtc();
        periph::round_trip(&a, &b);
        assert_eq!(b.peripheral().count(), a.peripheral().count());
    }
}
