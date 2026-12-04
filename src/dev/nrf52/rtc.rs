//! The nRF52 real-time counter (`nrf.rtc`; nRF52832 PS v1.4 §25, nRF52840
//! PS v1.7 §6.22).
//!
//! A 24-bit counter of the 32.768 kHz LFCLK divided by `PRESCALER + 1`, with
//! three (RTC0) or four (RTC1, RTC2) compare registers.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x000`…`0x00c` | `TASKS_START`, `STOP`, `CLEAR`, `TRIGOVRFLW` (counter to `0xfffff0`) |
//! | `0x100`, `0x104`, `0x140 + 4n` | `EVENTS_TICK`, `OVRFLW`, `COMPARE[n]` |
//! | `0x304`, `0x308` | `INTENSET`, `INTENCLR` |
//! | `0x340`, `0x344`, `0x348` | `EVTEN`, `EVTENSET`, `EVTENCLR` |
//! | `0x504`, `0x508` | `COUNTER`, `PRESCALER` (12 bits) |
//! | `0x540 + 4n` | `CC[n]` (24 bits) |
//!
//! # Event control
//!
//! `EVTEN` decides which events reach the PPI ("Enable or disable event
//! routing"); `INTEN` which raise the interrupt. The PS's reason for `EVTEN`
//! is power: an event nobody listens to does not wake the 16 MHz clock. This
//! model sets `EVENTS_COMPARE[n]` and `EVENTS_OVRFLW` whatever the two
//! registers say — firmware that polls a compare flag finds it — but
//! generates `TICK` only while it is enabled in either, because an
//! unconditional tick would be 32768 events a second that nothing reads.
//!
//! `COMPARE[n]` is generated when the counter becomes `CC[n]`. The PS's
//! caveat that a `CC` written within two ticks of the counter may be missed is
//! not modelled: the compare is exact.
//!
//! # Time base
//!
//! One tick of the object's clock domain is one LFCLK cycle (`clock = lfclk`,
//! a 32768 Hz oscillator). The counter is lazily advanced, its next compare,
//! overflow or tick is its next event, and the prescaler's phase is kept.
//!
//! Sources: the PS sections above; offsets from `nrf52.svd` (nrfx v4.7.1,
//! BSD-3-Clause, © Nordic Semiconductor ASA). No emulator source of any
//! licence was consulted.

use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral, event_bit};
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "nrf.rtc";
const STATE_VERSION: u32 = 1;

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const CLEAR: u32 = 0x008;
const TRIGOVRFLW: u32 = 0x00c;
const TICK: u32 = 0x100;
const OVRFLW: u32 = 0x104;
const COMPARE: u32 = 0x140;
const EVTEN: u32 = 0x340;
const EVTENSET: u32 = 0x344;
const EVTENCLR: u32 = 0x348;
const COUNTER: u32 = 0x504;
const PRESCALER: u32 = 0x508;
const CC: u32 = 0x540;

const MASK: u32 = 0x00ff_ffff;
/// The bits `EVTEN` has: `TICK`, `OVRFLW`, `COMPARE0`–`3`.
const EVTEN_MASK: u32 = 0b11 | 0xf << 16;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    running: bool,
    counter: u32,
    prescaler: u32,
    cc: [u32; 4],
    evten: u32,
    /// Whether `TICK` is enabled in `INTEN` or `EVTEN`, as last told.
    ticking: bool,
    sub: u64,
    tick: u64,
}

impl State {
    const RESET: State = State {
        running: false,
        counter: 0,
        prescaler: 0,
        cc: [0; 4],
        evten: 0,
        ticking: false,
        sub: 0,
        tick: 0,
    };

    fn period(&self) -> u64 {
        u64::from(self.prescaler) + 1
    }

    /// Counts from here to the next count anything happens on.
    fn counts_to_next(&self, ccs: usize) -> u64 {
        if self.ticking {
            return 1;
        }
        let overflow = u64::from(MASK - self.counter) + 1;
        (0..ccs)
            .map(|i| match self.cc[i].wrapping_sub(self.counter) & MASK {
                0 => u64::from(MASK) + 1,
                d => u64::from(d),
            })
            .fold(overflow, u64::min)
    }

    /// Move on `n` counts, which [`State::to_next`] says are quiet but the
    /// last, and fire what the last one does.
    fn bump(&mut self, n: u64, ccs: usize, ctx: &mut Ctx<'_>) {
        let next = u64::from(self.counter) + n;
        self.counter = (next as u32) & MASK;
        if self.ticking {
            ctx.fire(TICK);
        }
        if next > u64::from(MASK) {
            ctx.fire(OVRFLW);
        }
        for i in 0..ccs {
            if self.cc[i] == self.counter {
                ctx.fire(COMPARE + 4 * i as u32);
            }
        }
    }
}

/// An nRF52 RTC.
#[derive(Debug)]
pub struct Rtc {
    ccs: usize,
    state: Mutex<State>,
}

impl Rtc {
    fn new(ccs: usize) -> Rtc {
        Rtc {
            ccs,
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        }
    }

    fn retick(&self, s: &mut State, inten: u32) {
        s.ticking = (s.evten | inten) & 1 != 0;
    }
}

impl Peripheral for Rtc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, _ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        match offset {
            START => s.running = true,
            STOP => s.running = false,
            CLEAR => {
                s.counter = 0;
                s.sub = 0;
            }
            TRIGOVRFLW => s.counter = 0x00ff_fff0,
            _ => {}
        }
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            EVTEN | EVTENSET | EVTENCLR => s.evten,
            COUNTER => s.counter,
            PRESCALER => s.prescaler,
            _ if (CC..CC + 4 * self.ccs as u32).contains(&offset) => s.cc[((offset - CC) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        let inten = ctx.inten();
        let mut s = self.state.lock();
        match offset {
            EVTEN => s.evten = value & EVTEN_MASK,
            EVTENSET => s.evten |= value & EVTEN_MASK,
            EVTENCLR => s.evten &= !value,
            // "Must be written when RTC is stopped"; a running write is
            // taken, as the counter's next increment would take it.
            PRESCALER => s.prescaler = value & 0xfff,
            _ if (CC..CC + 4 * self.ccs as u32).contains(&offset) => {
                s.cc[((offset - CC) / 4) as usize] = value & MASK;
            }
            _ => {}
        }
        self.retick(&mut s, inten);
    }

    fn inten_changed(&self, inten: u32) {
        let mut s = self.state.lock();
        self.retick(&mut s, inten);
    }

    fn routes(&self, offset: u32) -> bool {
        self.state.lock().evten & (1 << event_bit(offset)) != 0
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let tick = s.tick;
        *s = State::RESET;
        s.tick = tick;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_bool(s.running)?;
        w.write_u32(s.counter)?;
        w.write_u32(s.prescaler)?;
        for cc in s.cc {
            w.write_u32(cc)?;
        }
        w.write_u32(s.evten)?;
        w.write_bool(s.ticking)?;
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        s.running = r.read_bool()?;
        s.counter = r.read_u32()? & MASK;
        s.prescaler = r.read_u32()? & 0xfff;
        for cc in &mut s.cc {
            *cc = r.read_u32()? & MASK;
        }
        s.evten = r.read_u32()? & EVTEN_MASK;
        s.ticking = r.read_bool()?;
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
        if !s.running {
            return None;
        }
        let ticks = s.counts_to_next(self.ccs) * s.period() - s.sub;
        Some(s.tick + ticks.max(1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if !s.running {
            s.tick = to;
            return;
        }
        let period = s.period();
        let total = s.sub + (to - s.tick);
        let counts = total / period;
        let first = s.counts_to_next(self.ccs);
        if counts >= first {
            s.tick += first * period - s.sub;
            s.sub = 0;
            s.bump(first, self.ccs, ctx);
        } else {
            s.counter = (s.counter + counts as u32) & MASK;
            s.sub = total - counts * period;
            s.tick = to;
        }
    }
}

/// The `nrf.rtc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 RTC: a 24-bit counter of the prescaled 32.768 kHz clock with 3 or 4 compares, TICK, OVRFLW and EVTEN",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "cc",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many CC registers: 3 (RTC0) or 4 (RTC1, RTC2; the default)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Rtc>> {
    periph::build(props, |r, _| {
        let ccs = r.or_range("cc", 4u64, 3..=4)? as usize;
        Ok(Rtc::new(ccs))
    })
}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If the name is taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(build(props)?)))
}

/// What the validator should know about `nrf.rtc`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![periph::schema(CLASS_NAME).prop(PropSchema::new("cc", ValueKind::Uint).range(3, 4))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn rtc() -> Block<Rtc> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn compare_fires_on_the_prescaled_count() {
        let r = rtc();
        r.poke(PRESCALER, 327);
        r.poke(CC + 4, 10);
        r.poke(0x304, 1 << 17);
        r.poke(START, 1);
        assert_eq!(r.next_event_tick(), Some(3280));
        run_for(&r, 3279);
        assert_eq!(r.peek(COUNTER), 9);
        assert_eq!(r.peek(COMPARE + 4), 0);
        run_for(&r, 1);
        assert_eq!(r.peek(COMPARE + 4), 1);
        assert!(r.shared().common().irq());
        assert_eq!(r.peek(TICK), 0, "TICK is not generated unless enabled");
    }

    #[test]
    fn tick_and_overflow() {
        let r = rtc();
        r.poke(EVTENSET, 1);
        r.poke(START, 1);
        r.poke(TRIGOVRFLW, 1);
        run_for(&r, 15);
        assert_eq!(r.peek(TICK), 1);
        assert_eq!(r.peek(OVRFLW), 0);
        run_for(&r, 1);
        assert_eq!(r.peek(OVRFLW), 1);
        assert_eq!(r.peek(COUNTER), 0);
        r.poke(STOP, 1);
        run_for(&r, 100);
        assert_eq!(r.peek(COUNTER), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = rtc();
        a.poke(PRESCALER, 3);
        a.poke(CC + 8, 99);
        a.poke(EVTENSET, 1 << 18);
        a.poke(START, 1);
        run_for(&a, 17);
        let b = rtc();
        periph::round_trip(&a, &b);
        assert_eq!(a.next_event_tick(), b.next_event_tick());
    }
}
