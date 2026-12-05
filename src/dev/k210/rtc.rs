//! The K210's real-time clock, `k210.rtc` (`0x50460000`).
//!
//! A counter of its clock that advances a calendar once a second, with an
//! alarm and a periodic "tick" interrupt.
//!
//! | Offset | Register | Fields |
//! | --- | --- | --- |
//! | `0x00` | `date` | week 2:0 (0 = Sunday), day 12:8, month 19:16, year 31:20 |
//! | `0x04` | `time` | second 15:10, minute 21:16, hour 28:24 |
//! | `0x08` | `alarm_date` | as `date` |
//! | `0x0c` | `alarm_time` | as `time` |
//! | `0x10` | `initial_count` | the counts in one second |
//! | `0x14` | `current_count` | the counter |
//! | `0x18` | `interrupt_ctrl` | tick enable 0, alarm enable 1, tick mode 3:2, alarm compare mask 31:24 |
//! | `0x1c` | `register_ctrl` | read enable 0, write enable 1, timer mask 20:13, alarm mask 28:21, initial count mask 29, interrupt register mask 30 |
//! | `0x28` | `extended` | century 4:0, leap year 5 |
//!
//! The masks are one byte in the SDK's `rtc_mask_t` order: bit 1 second,
//! 2 minute, 3 hour, 4 week, 5 day, 6 month, 7 year.
//!
//! # Counting
//!
//! **One tick of this device's clock domain is one count**; the machine
//! file puts the block on the 26 MHz crystal, which is what the SDK's
//! `rtc_init` programs into `initial_count`
//! (`sysctl_clock_get_freq(SYSCTL_CLOCK_IN0)`) before it sets
//! `current_count` to 1. `[?]` The counter counts up; the count after it
//! equals `initial_count` puts it back to 1 and advances the calendar a
//! second, so a second is `initial_count` counts. With `initial_count` zero
//! the calendar stands still. Nothing in the SDK reads which way it counts.
//!
//! The clock runs in what `rtc.h` calls *running* mode — read enable set,
//! write enable clear. `[?]` In *pause* (both clear) and *setting* (write
//! enable only) it stands still, which is the reading of the mode names the
//! SDK's `rtc_timer_set_mode` gives; registers read the same in every mode.
//!
//! The calendar is the Gregorian one: months of their lengths, February of 29
//! days in a year divisible by 4 and not by 100 unless by 400, the year
//! taken as `century · 100 + year`; the year rolls from 99 into the next
//! century, and the weekday advances with the day. `extended.leap_year`
//! reads what the calendar computes. `[?]` Writes to it are ignored: the
//! SDK's `rtc_timer_set_tm` writes `extended` from an uninitialised struct,
//! so a hardware leap flag taken from the write would be noise.
//!
//! # Writing
//!
//! `[?]` Every register but `register_ctrl` takes a write only while write
//! enable is set — the SDK brackets every write with *setting* mode — and
//! then only the fields its mask in `register_ctrl` lets through: the timer
//! mask for `date`, `time` and `extended` (whose century goes with the
//! year bit), the alarm mask for the alarm registers, the initial count mask
//! for both counts, the interrupt register mask for `interrupt_ctrl`. That is
//! how the SDK's `rtc_protect_set(0)` ("everyone can write time") reads.
//!
//! # The interrupt
//!
//! `irq` (PLIC 20) is **pulsed** — driven high and low again — at the second
//! boundary on which
//!
//! * the tick interrupt is enabled and its mode's boundary falls: every
//!   second (mode 0), minute (1), hour (2) or day (3); or
//! * the alarm interrupt is enabled, its compare mask names at least one
//!   field, and every field it names equals the alarm's.
//!
//! `[?]` The block has no interrupt status or clear register and the SDK's
//! handler acknowledges nothing at the block, so the request must be an edge
//! the PLIC gateway latches; a level would re-raise on every completion.
//!
//! While either interrupt is enabled the next second boundary is the block's
//! next event; otherwise catch-up advances the calendar arithmetically and
//! nothing is scheduled.
//!
//! # Time comes from a property
//!
//! The calendar at power-on is `start`, a count of seconds since
//! 1970-01-01 00:00:00 UTC (default `1546300800`, 2019-01-01 00:00:00, a
//! Tuesday) — never the host clock, so a run is deterministic. A warm reset
//! puts every register back but the calendar. `[?]` What the silicon's
//! registers hold at power-on is not documented.
//!
//! # Sources
//!
//! * The Kendryte K210 datasheet, for the block's existence, address and
//!   interrupt.
//! * The Kendryte standalone SDK (Copyright 2018 Canaan Inc., Apache-2.0):
//!   `lib/drivers/include/rtc.h` for the register and field layout, `rtc.c`
//!   for the mode, write-enable and initialisation sequences.
//!   No SDK code is reproduced.
//!
//! No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

use super::timer::{get_lane, put_lane, split};

const CLASS_NAME: &str = "k210.rtc";
const STATE_VERSION: u32 = 1;

/// How much address space the window covers.
pub const WINDOW_LEN: u64 = 0x1_0000;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

/// The calendar at power-on when the machine file does not say:
/// 2019-01-01 00:00:00 UTC.
pub const DEFAULT_START: u64 = 1_546_300_800;
/// The latest `start` the century field can hold: 3199-12-31 23:59:59 UTC.
pub const MAX_START: u64 = 38_815_027_199;

const DATE: u64 = 0x00;
const TIME: u64 = 0x04;
const ALARM_DATE: u64 = 0x08;
const ALARM_TIME: u64 = 0x0c;
const INITIAL_COUNT: u64 = 0x10;
const CURRENT_COUNT: u64 = 0x14;
const INTERRUPT_CTRL: u64 = 0x18;
const REGISTER_CTRL: u64 = 0x1c;
const EXTENDED: u64 = 0x28;

/// `rtc_mask_t` bits.
const M_SECOND: u32 = 1 << 1;
const M_MINUTE: u32 = 1 << 2;
const M_HOUR: u32 = 1 << 3;
const M_WEEK: u32 = 1 << 4;
const M_DAY: u32 = 1 << 5;
const M_MONTH: u32 = 1 << 6;
const M_YEAR: u32 = 1 << 7;

/// The fields of `date` and `time`, with the mask bit that guards each.
const DATE_FIELDS: [(u32, u32); 4] = [
    (0x0000_0007, M_WEEK),
    (0x0000_1f00, M_DAY),
    (0x000f_0000, M_MONTH),
    (0xfff0_0000, M_YEAR),
];
const TIME_FIELDS: [(u32, u32); 3] = [
    (0x0000_fc00, M_SECOND),
    (0x003f_0000, M_MINUTE),
    (0x1f00_0000, M_HOUR),
];

const IC_TICK_ENABLE: u32 = 1 << 0;
const IC_ALARM_ENABLE: u32 = 1 << 1;
const IC_BITS: u32 = 0xff00_000f;
const RC_READ_ENABLE: u32 = 1 << 0;
const RC_WRITE_ENABLE: u32 = 1 << 1;
const RC_INITIAL_COUNT_MASK: u32 = 1 << 29;
const RC_INTERRUPT_REGISTER_MASK: u32 = 1 << 30;
const RC_BITS: u32 = 0x7fff_e003;

const NO_EVENT: u64 = u64::MAX;

/// A calendar, decoded from `date`, `time` and `extended`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Calendar {
    second: u32,
    minute: u32,
    hour: u32,
    week: u32,
    day: u32,
    month: u32,
    year: u32,
    century: u32,
}

fn is_leap(full_year: u32) -> bool {
    (full_year.is_multiple_of(4) && !full_year.is_multiple_of(100)) || full_year.is_multiple_of(400)
}

fn days_in_month(full_year: u32, month: u32) -> u32 {
    match month {
        4 | 6 | 9 | 11 => 30,
        2 if is_leap(full_year) => 29,
        2 => 28,
        // `[?]` A month out of range is taken as 31 days long.
        _ => 31,
    }
}

impl Calendar {
    fn decode(date: u32, time: u32, century: u32) -> Calendar {
        Calendar {
            second: (time >> 10) & 0x3f,
            minute: (time >> 16) & 0x3f,
            hour: (time >> 24) & 0x1f,
            week: date & 0x7,
            day: (date >> 8) & 0x1f,
            month: (date >> 16) & 0xf,
            year: date >> 20,
            century: century & 0x1f,
        }
    }

    fn date(&self) -> u32 {
        (self.year << 20) | (self.month << 16) | (self.day << 8) | self.week
    }

    fn time(&self) -> u32 {
        (self.hour << 24) | (self.minute << 16) | (self.second << 10)
    }

    fn full_year(&self) -> u32 {
        self.century * 100 + self.year
    }

    fn next_month(&mut self) {
        self.month += 1;
        if self.month > 12 {
            self.month = 1;
            self.year += 1;
            if self.year >= 100 {
                self.year = 0;
                self.century = (self.century + 1) & 0x1f;
            }
        }
    }

    fn add_days(&mut self, mut days: u64) {
        self.week = ((u64::from(self.week) + days) % 7) as u32;
        while days > 0 {
            let remaining =
                u64::from(days_in_month(self.full_year(), self.month).saturating_sub(self.day));
            if days <= remaining {
                self.day += days as u32;
                return;
            }
            days -= remaining + 1;
            self.day = 1;
            self.next_month();
        }
    }

    fn add_seconds(&mut self, seconds: u64) {
        let of_day =
            u64::from(self.hour) * 3600 + u64::from(self.minute) * 60 + u64::from(self.second);
        let total = of_day + seconds;
        let rem = total % 86_400;
        self.hour = (rem / 3600) as u32;
        self.minute = (rem / 60 % 60) as u32;
        self.second = (rem % 60) as u32;
        self.add_days(total / 86_400);
    }

    /// The calendar `seconds` after the Unix epoch.
    fn from_unix(seconds: u64) -> Calendar {
        let mut cal = Calendar {
            second: 0,
            minute: 0,
            hour: 0,
            // 1970-01-01 was a Thursday.
            week: 4,
            day: 1,
            month: 1,
            year: 70,
            century: 19,
        };
        cal.add_seconds(seconds);
        cal
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    date: u32,
    time: u32,
    alarm_date: u32,
    alarm_time: u32,
    initial: u32,
    current: u32,
    int_ctrl: u32,
    reg_ctrl: u32,
    century: u32,
    tick: u64,
}

impl State {
    fn power_on(start: u64) -> State {
        let cal = Calendar::from_unix(start);
        State {
            date: cal.date(),
            time: cal.time(),
            alarm_date: 0,
            alarm_time: 0,
            initial: 0,
            current: 0,
            int_ctrl: 0,
            reg_ctrl: 0,
            century: cal.century,
            tick: 0,
        }
    }

    fn calendar(&self) -> Calendar {
        Calendar::decode(self.date, self.time, self.century)
    }

    fn set_calendar(&mut self, cal: &Calendar) {
        self.date = cal.date();
        self.time = cal.time();
        self.century = cal.century;
    }

    fn running(&self) -> bool {
        self.reg_ctrl & (RC_READ_ENABLE | RC_WRITE_ENABLE) == RC_READ_ENABLE
    }

    fn interrupts(&self) -> bool {
        self.int_ctrl & (IC_TICK_ENABLE | IC_ALARM_ENABLE) != 0
    }

    /// Counts until the next second boundary, if the calendar moves.
    fn until_second(&self) -> Option<u64> {
        if !self.running() || self.initial == 0 {
            return None;
        }
        Some(if self.current >= self.initial {
            1
        } else {
            u64::from(self.initial - self.current) + 1
        })
    }

    /// Whether the second just reached raises the interrupt.
    fn fires(&self, cal: &Calendar) -> bool {
        let tick = self.int_ctrl & IC_TICK_ENABLE != 0
            && match (self.int_ctrl >> 2) & 3 {
                0 => true,
                1 => cal.second == 0,
                2 => cal.second == 0 && cal.minute == 0,
                _ => cal.second == 0 && cal.minute == 0 && cal.hour == 0,
            };
        let mask = self.int_ctrl >> 24;
        let alarm = self.int_ctrl & IC_ALARM_ENABLE != 0 && mask & 0xfe != 0 && {
            let want = Calendar::decode(self.alarm_date, self.alarm_time, cal.century);
            [
                (M_SECOND, cal.second == want.second),
                (M_MINUTE, cal.minute == want.minute),
                (M_HOUR, cal.hour == want.hour),
                (M_WEEK, cal.week == want.week),
                (M_DAY, cal.day == want.day),
                (M_MONTH, cal.month == want.month),
                (M_YEAR, cal.year == want.year),
            ]
            .iter()
            .all(|&(bit, equal)| mask & bit == 0 || equal)
        };
        tick || alarm
    }

    /// Count `elapsed` ticks; whether the interrupt fired.
    fn count(&mut self, mut elapsed: u64) -> bool {
        let Some(first) = self.until_second() else {
            return false;
        };
        if elapsed < first {
            self.current += elapsed as u32;
            return false;
        }
        elapsed -= first;
        let per = u64::from(self.initial);
        let seconds = 1 + elapsed / per;
        self.current = 1 + (elapsed % per) as u32;
        let mut cal = self.calendar();
        let mut fired = false;
        if self.interrupts() {
            // Bounded by the events: at most a second or two.
            for _ in 0..seconds {
                cal.add_seconds(1);
                fired |= self.fires(&cal);
            }
        } else {
            cal.add_seconds(seconds);
        }
        self.set_calendar(&cal);
        fired
    }

    fn timer_mask(&self) -> u32 {
        (self.reg_ctrl >> 13) & 0xff
    }

    fn alarm_mask(&self) -> u32 {
        (self.reg_ctrl >> 21) & 0xff
    }
}

/// `old` with the fields of `value` that `mask` lets through.
fn masked(old: u32, value: u32, fields: &[(u32, u32)], mask: u32) -> u32 {
    fields.iter().fold(old, |acc, &(bits, guard)| {
        if mask & guard != 0 {
            (acc & !bits) | (value & bits)
        } else {
            acc
        }
    })
}

struct Registers {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = match state.until_second() {
            Some(until) if state.interrupts() => state.tick.saturating_add(until),
            _ => NO_EVENT,
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Pulse `irq`. Called with **no lock held**.
    fn pulse(&self) {
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::High);
            irq.set(Level::Low);
        }
    }

    fn advance_to(&self, tick: u64) {
        let fired = {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            state.tick = tick;
            let fired = state.count(elapsed);
            self.republish(&state);
            fired
        };
        if fired {
            self.pulse();
        }
    }

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn reader(&self, attrs: MemAttrs) -> u64 {
        match self.lazy.handle() {
            Some(handle) if !attrs.debug => handle.reader_tick(attrs.requester.0),
            _ => 0,
        }
    }

    /// Read one register for a processor at tick `at`. No read has a side
    /// effect.
    fn read_register(&self, offset: u64, at: u64) -> u32 {
        let state = self.state.lock();
        match offset {
            DATE => state.date,
            TIME => state.time,
            ALARM_DATE => state.alarm_date,
            ALARM_TIME => state.alarm_time,
            INITIAL_COUNT => state.initial,
            CURRENT_COUNT => {
                // Where the reader stands; the calendar stays with the
                // block, which reaches the next second on its own event.
                let mut seen = *state;
                seen.int_ctrl = 0;
                seen.count(at.saturating_sub(state.tick));
                seen.current
            }
            INTERRUPT_CTRL => state.int_ctrl,
            REGISTER_CTRL => state.reg_ctrl,
            EXTENDED => state.century | (u32::from(is_leap(state.calendar().full_year())) << 5),
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        let writable = state.reg_ctrl & RC_WRITE_ENABLE != 0;
        let counts = writable && state.reg_ctrl & RC_INITIAL_COUNT_MASK != 0;
        let timer = if writable { state.timer_mask() } else { 0 };
        let alarm = if writable { state.alarm_mask() } else { 0 };
        match offset {
            DATE => state.date = masked(state.date, value, &DATE_FIELDS, timer),
            TIME => state.time = masked(state.time, value, &TIME_FIELDS, timer),
            ALARM_DATE => state.alarm_date = masked(state.alarm_date, value, &DATE_FIELDS, alarm),
            ALARM_TIME => state.alarm_time = masked(state.alarm_time, value, &TIME_FIELDS, alarm),
            INITIAL_COUNT if counts => state.initial = value,
            CURRENT_COUNT if counts => state.current = value,
            INTERRUPT_CTRL if writable && state.reg_ctrl & RC_INTERRUPT_REGISTER_MASK != 0 => {
                state.int_ctrl = value & IC_BITS;
            }
            REGISTER_CTRL => state.reg_ctrl = value & RC_BITS,
            EXTENDED if timer & M_YEAR != 0 => state.century = value & 0x1f,
            _ => {}
        }
        self.republish(&state);
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let (word, lane) = split(offset, dst.len())?;
        self.sync(attrs);
        let at = self.reader(attrs);
        let value = self.read_register(word, at);
        self.settle();
        put_lane(dst, value, lane);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let (word, lane) = split(offset, src.len())?;
        if attrs.debug {
            // A debug write would move the calendar or arm the alarm.
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        let value = if src.len() == 4 {
            get_lane(src, 0, 0)
        } else {
            get_lane(src, self.read_register(word, 0), lane)
        };
        self.write_register(word, value);
        self.settle();
        Ok(())
    }
}

/// The K210 real-time clock.
#[derive(Debug)]
pub struct Rtc {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Rtc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a `start` past [`MAX_START`] or a property
    /// this class does not know.
    pub fn new(props: &Props) -> Result<Rtc> {
        let mut r = props.reader();
        let start = r.or_range("start", DEFAULT_START, 0..=MAX_START)?;
        r.finish()?;
        Ok(Rtc::with_start(start))
    }

    /// Build one whose calendar starts `start` seconds after
    /// 1970-01-01 00:00:00 UTC.
    #[must_use]
    pub fn with_start(start: u64) -> Rtc {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on(start)),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
        });
        let region = Arc::new(Region::io(
            "k210.rtc",
            WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Rtc { regs, region }
    }
}

impl Device for Rtc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let mut state = self.regs.state.lock();
        let mut next = State::power_on(0);
        next.date = state.date;
        next.time = state.time;
        next.century = state.century;
        next.tick = state.tick;
        *state = next;
        self.regs.republish(&state);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for word in [
            s.date,
            s.time,
            s.alarm_date,
            s.alarm_time,
            s.initial,
            s.current,
            s.int_ctrl,
            s.reg_ctrl,
            s.century,
        ] {
            w.write_u32(word)?;
        }
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::power_on(0);
        s.date = r.read_u32()?;
        s.time = r.read_u32()?;
        s.alarm_date = r.read_u32()?;
        s.alarm_time = r.read_u32()?;
        s.initial = r.read_u32()?;
        s.current = r.read_u32()?;
        s.int_ctrl = r.read_u32()? & IC_BITS;
        s.reg_ctrl = r.read_u32()? & RC_BITS;
        s.century = r.read_u32()? & 0x1f;
        s.tick = r.read_u64()?;
        let mut held = self.regs.state.lock();
        *held = s;
        self.regs.republish(&held);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("the K210 RTC drives {IRQ_PIN}"),
            });
        }
        source.set(Level::Low);
        *self.regs.irq.lock() = Some(source);
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn quiet_between_events(&self) -> bool {
        // With an interrupt enabled every second is an event; without one,
        // catch-up only moves the calendar.
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        handle.read_at_readers();
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Rtc {}

/// The `k210.rtc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "K210 real-time clock: a calendar advanced once per initial_count ticks, alarm and tick interrupts",
    properties: &[PropertySpec {
        name: "start",
        kind: ValueKind::Uint,
        required: false,
        summary: "the calendar at power-on, in seconds since 1970-01-01 00:00:00 UTC (default 2019-01-01)",
    }],
    construct: |props| Ok(Box::new(Rtc::new(props)?)),
};

/// Add this module's classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this module's classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Rtc::new(props)?)))
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .prop(PropSchema::new("start", ValueKind::Uint).range(0, MAX_START))
            .port(IRQ_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::super::timer::probe::watch;
    use super::*;

    const HZ: u32 = 26_000_000;

    fn read(dev: &Rtc, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        dev.regs.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn write(dev: &Rtc, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(dev: &Rtc, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `rtc_timer_set_mode`: read-modify-write of the two enables.
    fn set_mode(dev: &Rtc, read_enable: bool, write_enable: bool) {
        let rc = read(dev, REGISTER_CTRL) & !3;
        write(
            dev,
            REGISTER_CTRL,
            rc | u32::from(read_enable) | (u32::from(write_enable) << 1),
        );
    }

    fn setting(dev: &Rtc, offset: u64, value: u32) {
        set_mode(dev, false, true);
        write(dev, offset, value);
        set_mode(dev, true, false);
    }

    /// `rtc_init`: unprotect, the crystal's frequency, count 1, running.
    fn sdk_init(dev: &Rtc) {
        let rc = read(dev, REGISTER_CTRL);
        write(
            dev,
            REGISTER_CTRL,
            rc | (0xfe << 13) | (0xfe << 21) | (3 << 29),
        );
        setting(dev, INITIAL_COUNT, HZ);
        setting(dev, CURRENT_COUNT, 1);
        set_mode(dev, true, false);
    }

    /// `rtc_timer_set`, field packing as `rtc_timer_set_tm` does it.
    fn sdk_set(dev: &Rtc, ymd: (u32, u32, u32), hms: (u32, u32, u32), week: u32) {
        let (y, mo, d) = ymd;
        let (h, mi, s) = hms;
        set_mode(dev, false, true);
        write(dev, DATE, ((y % 100) << 20) | (mo << 16) | (d << 8) | week);
        write(dev, TIME, (h << 24) | (mi << 16) | (s << 10));
        // Garbage in `leap_year`, as the SDK's uninitialised struct has.
        write(dev, EXTENDED, (y / 100) | 0xffff_ffe0);
        set_mode(dev, true, false);
    }

    fn now(dev: &Rtc) -> Calendar {
        let s = dev.regs.state.lock();
        s.calendar()
    }

    #[test]
    fn the_start_property_sets_the_calendar() {
        let dev = Rtc::new(&Props::new()).unwrap();
        let cal = now(&dev);
        assert_eq!(cal.full_year(), 2019);
        assert_eq!((cal.month, cal.day, cal.week), (1, 1, 2), "a Tuesday");
        assert_eq!((cal.hour, cal.minute, cal.second), (0, 0, 0));
        // 2000-02-29 12:34:56, a Tuesday.
        let dev = Rtc::new(&Props::new().with("start", 951_827_696u64)).unwrap();
        let cal = now(&dev);
        assert_eq!(
            (cal.full_year(), cal.month, cal.day, cal.week),
            (2000, 2, 29, 2)
        );
        assert_eq!((cal.hour, cal.minute, cal.second), (12, 34, 56));
        assert_eq!(read(&dev, EXTENDED), 20 | (1 << 5));
        assert!(Rtc::new(&Props::new().with("start", MAX_START + 1)).is_err());
        let last = Calendar::from_unix(MAX_START);
        assert_eq!((last.full_year(), last.month, last.day), (3199, 12, 31));
        assert_eq!((last.hour, last.minute, last.second), (23, 59, 59));
    }

    #[test]
    fn a_paused_clock_stands_still_and_writes_need_the_enable() {
        let dev = Rtc::with_start(0);
        write(&dev, INITIAL_COUNT, 5);
        assert_eq!(read(&dev, INITIAL_COUNT), 0, "no write enable");
        run(&dev, 100_000);
        assert_eq!(now(&dev), Calendar::from_unix(0));
        // Enabled but masked: the timer mask lets only the seconds through.
        write(&dev, REGISTER_CTRL, RC_WRITE_ENABLE | (M_SECOND << 13));
        write(&dev, TIME, (5 << 24) | (6 << 16) | (7 << 10));
        assert_eq!(read(&dev, TIME), 7 << 10);
        write(&dev, INITIAL_COUNT, 5);
        assert_eq!(read(&dev, INITIAL_COUNT), 0, "the initial count mask");
    }

    #[test]
    fn a_second_rolls_over_a_leap_day_into_march() {
        let dev = Rtc::with_start(0);
        sdk_init(&dev);
        sdk_set(&dev, (2024, 2, 28), (23, 59, 59), 3);
        assert_eq!(
            read(&dev, EXTENDED),
            20 | (1 << 5),
            "leap computed, not written"
        );
        // `initial_count` counts from 1: the second ends on the 26 millionth.
        run(&dev, u64::from(HZ) - 1);
        assert_eq!(now(&dev).second, 59);
        assert_eq!(read(&dev, CURRENT_COUNT), HZ);
        run(&dev, 1);
        let cal = now(&dev);
        assert_eq!((cal.month, cal.day, cal.week), (2, 29, 4));
        assert_eq!((cal.hour, cal.minute, cal.second), (0, 0, 0));
        assert_eq!(read(&dev, CURRENT_COUNT), 1);
        run(&dev, u64::from(HZ) * 86_400);
        let cal = now(&dev);
        assert_eq!((cal.month, cal.day, cal.week), (3, 1, 5));

        // Not a leap year: 2100-02-28 → 03-01; and the century rolls.
        sdk_set(&dev, (2100, 2, 28), (23, 59, 59), 0);
        run(&dev, u64::from(HZ));
        let cal = now(&dev);
        assert_eq!((cal.full_year(), cal.month, cal.day), (2100, 3, 1));
        sdk_set(&dev, (2099, 12, 31), (23, 59, 59), 4);
        run(&dev, u64::from(HZ));
        let cal = now(&dev);
        assert_eq!(
            (cal.full_year(), cal.month, cal.day, cal.week),
            (2100, 1, 1, 5)
        );
        assert_eq!(read(&dev, EXTENDED), 21);
        // A thirty-day month.
        sdk_set(&dev, (2023, 4, 30), (23, 59, 59), 0);
        run(&dev, u64::from(HZ));
        assert_eq!((now(&dev).month, now(&dev).day), (5, 1));
    }

    #[test]
    fn many_days_at_once_agree_with_one_second_at_a_time() {
        // 2020-02-20, twenty days across a leap day.
        const FROM: u64 = 1_582_156_800;
        const SPAN: u64 = 20 * 86_400 + 12_345;
        let mut bulk = Calendar::from_unix(FROM);
        let mut step = bulk;
        bulk.add_seconds(SPAN);
        for _ in 0..SPAN {
            step.add_seconds(1);
        }
        assert_eq!(bulk, step);
        assert_eq!(bulk, Calendar::from_unix(FROM + SPAN));
        assert_eq!((bulk.month, bulk.day, bulk.week), (3, 11, 3));
    }

    #[test]
    fn the_alarm_and_the_tick_interrupt() {
        let dev = Rtc::with_start(0);
        let (_w, irq) = watch(&dev, IRQ_PIN);
        sdk_init(&dev);
        sdk_set(&dev, (2024, 6, 1), (8, 0, 55), 6);
        // `rtc_alarm_set(2024, 6, 1, 8, 0, 58)` with every field compared.
        set_mode(&dev, false, true);
        write(&dev, ALARM_DATE, (24 << 20) | (6 << 16) | (1 << 8) | 6);
        write(&dev, ALARM_TIME, (8 << 24) | (58 << 10));
        let mask = M_SECOND | M_MINUTE | M_HOUR | M_DAY | M_MONTH | M_YEAR;
        write(&dev, INTERRUPT_CTRL, (mask << 24) | IC_ALARM_ENABLE);
        set_mode(&dev, true, false);
        assert_eq!(read(&dev, ALARM_TIME), (8 << 24) | (58 << 10));
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(Device::current_tick(&dev) + u64::from(HZ))
        );
        run(&dev, 2 * u64::from(HZ));
        assert_eq!(irq.rises(), 0);
        run(&dev, u64::from(HZ) - 1);
        assert_eq!(irq.rises(), 0, "one count short");
        run(&dev, 1);
        assert_eq!(irq.rises(), 1, "at 08:00:58");
        assert!(!irq.is_high(), "a pulse");
        run(&dev, u64::from(HZ));
        assert_eq!(irq.rises(), 1);

        // The tick interrupt, minute mode: at 08:01:00 only.
        setting(&dev, INTERRUPT_CTRL, IC_TICK_ENABLE | (1 << 2));
        run(&dev, u64::from(HZ));
        assert_eq!(irq.rises(), 2, "08:01:00");
        run(&dev, 59 * u64::from(HZ));
        assert_eq!(irq.rises(), 2);
        run(&dev, u64::from(HZ));
        assert_eq!(irq.rises(), 3, "08:02:00");

        // No interrupt enabled: no events.
        setting(&dev, INTERRUPT_CTRL, 0);
        assert_eq!(Device::next_event_tick(&dev), None);
    }

    #[test]
    fn debug_access() {
        let dev = Rtc::with_start(0);
        sdk_init(&dev);
        let mut b = [0u8; 4];
        dev.regs
            .read(CURRENT_COUNT, &mut b, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(u32::from_le_bytes(b), 1);
        assert!(dev.regs.write(DATE, &[0; 4], MemAttrs::DEBUG).is_err());
        // A byte write to the enables, as a bit-field store may compile.
        dev.regs
            .write(REGISTER_CTRL, &[2], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, REGISTER_CTRL) & 3, 2);
        assert_eq!(read(&dev, REGISTER_CTRL) >> 29, 3, "the rest kept");
    }

    #[test]
    fn a_snapshot_mid_second_reaches_the_alarm_at_the_same_tick() {
        let saved = Rtc::with_start(0);
        sdk_init(&saved);
        sdk_set(&saved, (2030, 1, 1), (0, 0, 0), 2);
        setting(&saved, ALARM_TIME, 3 << 10);
        setting(&saved, INTERRUPT_CTRL, (M_SECOND << 24) | IC_ALARM_ENABLE);
        run(&saved, 2 * u64::from(HZ) + 12_345);

        let restored = Rtc::with_start(0);
        let (_w, irq) = watch(&restored, IRQ_PIN);
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        run(&restored, u64::from(HZ) - 12_346);
        assert_eq!(irq.rises(), 0);
        run(&restored, 1);
        assert_eq!(irq.rises(), 1);
        assert_eq!(now(&restored).second, 3);
    }

    #[test]
    fn a_warm_reset_keeps_the_calendar() {
        let dev = Rtc::with_start(DEFAULT_START);
        sdk_init(&dev);
        run(&dev, 5 * u64::from(HZ));
        let cal = now(&dev);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(now(&dev), cal);
        assert_eq!(read(&dev, REGISTER_CTRL), 0);
        assert_eq!(read(&dev, INITIAL_COUNT), 0);
    }

    #[test]
    fn the_class_is_registrable_and_agrees_with_its_schema() {
        let mut reg = crate::core::Registry::new();
        register(&mut reg).unwrap();
        let dev = reg.create(CLASS_NAME, &Props::new()).unwrap();
        assert!(dev.is_lazy());
        let schema = &schemas()[0];
        assert_eq!(
            schema.port_named(IRQ_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
    }
}
