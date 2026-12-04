//! The nRF52 TIMER (`nrf.timer`; nRF52832 PS v1.4 §24, nRF52840 PS v1.7
//! §6.30).
//!
//! A counter of the 16 MHz peripheral clock divided by `2^PRESCALER`, in Timer
//! mode, or of `TASKS_COUNT`, in Counter mode, with four or six compare
//! registers. `CC[n]` doubles as the capture register `TASKS_CAPTURE[n]`
//! writes. The width is `BITMODE`'s: 16, 8, 24 or 32 bits.
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x000`…`0x010` | `TASKS_START`, `STOP`, `COUNT`, `CLEAR`, `SHUTDOWN` |
//! | `0x040 + 4n` | `TASKS_CAPTURE[n]` |
//! | `0x140 + 4n` | `EVENTS_COMPARE[n]` |
//! | `0x200` | `SHORTS`: bit *n* `COMPAREn_CLEAR`, bit *8+n* `COMPAREn_STOP` |
//! | `0x504`, `0x508`, `0x510` | `MODE`, `BITMODE`, `PRESCALER` (reset 4) |
//! | `0x540 + 4n` | `CC[n]` |
//!
//! `COMPARE[n]` is generated when the counter *becomes* `CC[n]` — on an
//! increment, never on `CLEAR` or a write to `CC` — so with the
//! `COMPAREn_CLEAR` shortcut the period is `CC[n]` counts.
//!
//! # Time base
//!
//! One tick of the object's clock domain is one cycle of the 16 MHz `PCLK16M`
//! (`clock = hfclk / 4` on a board whose CPU runs at 64 MHz). The block is
//! advanced lazily: an armed compare is its next event, and nothing polls.
//! The prescaler's phase is kept (`sub`), so a timer started mid-way through a
//! prescaled count reaches its compare on the same tick as the hardware.
//!
//! Low-power counter mode (`MODE` = 2) is Counter mode here: the difference is
//! in current, not behaviour. `TASKS_SHUTDOWN`, deprecated, stops the timer.
//!
//! Sources: the PS sections above; offsets and reset values from `nrf52.svd`
//! (nrfx v4.7.1, BSD-3-Clause, © Nordic Semiconductor ASA). No emulator source
//! of any licence was consulted.

use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "nrf.timer";
const STATE_VERSION: u32 = 1;

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const COUNT: u32 = 0x008;
const CLEAR: u32 = 0x00c;
const SHUTDOWN: u32 = 0x010;
const CAPTURE: u32 = 0x040;
const COMPARE: u32 = 0x140;
const MODE: u32 = 0x504;
const BITMODE: u32 = 0x508;
const PRESCALER: u32 = 0x510;
const CC: u32 = 0x540;

/// The most compare registers an instance has (TIMER3 and TIMER4).
pub const MAX_CC: usize = 6;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    running: bool,
    mode: u32,
    bitmode: u32,
    prescaler: u32,
    cc: [u32; MAX_CC],
    counter: u32,
    /// Clock ticks since the counter last moved, in Timer mode.
    sub: u64,
    tick: u64,
}

impl State {
    const RESET: State = State {
        running: false,
        mode: 0,
        bitmode: 0,
        prescaler: 4,
        cc: [0; MAX_CC],
        counter: 0,
        sub: 0,
        tick: 0,
    };

    fn mask(&self) -> u32 {
        match self.bitmode & 3 {
            0 => 0xffff,
            1 => 0xff,
            2 => 0xff_ffff,
            _ => 0xffff_ffff,
        }
    }

    fn timing(&self) -> bool {
        self.running && self.mode == 0
    }

    /// Clock ticks per count.
    fn period(&self) -> u64 {
        1 << self.prescaler
    }

    /// Counts from here to the nearest compare, never zero.
    fn counts_to_compare(&self, ccs: usize) -> u64 {
        let mask = self.mask();
        (0..ccs)
            .map(|i| match self.cc[i].wrapping_sub(self.counter) & mask {
                0 => u64::from(mask) + 1,
                d => u64::from(d),
            })
            .min()
            .unwrap_or(u64::MAX)
    }

    /// Move the counter on by `n` counts.
    fn bump(&mut self, n: u64) {
        self.counter = (u64::from(self.counter).wrapping_add(n) as u32) & self.mask();
    }

    /// Fire every compare the counter now equals.
    fn matches(&self, ccs: usize, ctx: &mut Ctx<'_>) {
        for i in 0..ccs {
            if self.cc[i] & self.mask() == self.counter {
                ctx.fire(COMPARE + 4 * i as u32);
            }
        }
    }
}

/// An nRF52 TIMER.
#[derive(Debug)]
pub struct Timer {
    ccs: usize,
    state: Mutex<State>,
}

impl Timer {
    fn new(ccs: usize) -> Timer {
        Timer {
            ccs,
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        }
    }

    /// The counter, for a test.
    #[must_use]
    pub fn counter(&self) -> u32 {
        self.state.lock().counter
    }
}

impl Peripheral for Timer {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        match offset {
            START => s.running = true,
            STOP | SHUTDOWN => s.running = false,
            COUNT => {
                if s.running && s.mode != 0 {
                    s.bump(1);
                    s.matches(self.ccs, ctx);
                }
            }
            CLEAR => {
                s.counter = 0;
                s.sub = 0;
            }
            _ if (CAPTURE..CAPTURE + 4 * self.ccs as u32).contains(&offset) => {
                let i = ((offset - CAPTURE) / 4) as usize;
                s.cc[i] = s.counter;
            }
            _ => {}
        }
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            MODE => s.mode,
            BITMODE => s.bitmode,
            PRESCALER => s.prescaler,
            _ if (CC..CC + 4 * self.ccs as u32).contains(&offset) => s.cc[((offset - CC) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        let mut s = self.state.lock();
        match offset {
            MODE => s.mode = value & 3,
            BITMODE => {
                s.bitmode = value & 3;
                s.counter &= s.mask();
            }
            // Four bits; values above 9 behave as 9.
            PRESCALER => s.prescaler = (value & 0xf).min(9),
            _ if (CC..CC + 4 * self.ccs as u32).contains(&offset) => {
                s.cc[((offset - CC) / 4) as usize] = value;
            }
            _ => {}
        }
    }

    fn short(&self, bit: u32) -> Option<(u32, u32)> {
        let n = self.ccs as u32;
        match bit {
            b if b < n => Some((COMPARE + 4 * b, CLEAR)),
            b if (8..8 + n).contains(&b) => Some((COMPARE + 4 * (b - 8), STOP)),
            _ => None,
        }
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
        w.write_u32(s.mode)?;
        w.write_u32(s.bitmode)?;
        w.write_u32(s.prescaler)?;
        for cc in s.cc {
            w.write_u32(cc)?;
        }
        w.write_u32(s.counter)?;
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::RESET;
        s.running = r.read_bool()?;
        s.mode = r.read_u32()? & 3;
        s.bitmode = r.read_u32()? & 3;
        s.prescaler = r.read_u32()?.min(9);
        for cc in &mut s.cc {
            *cc = r.read_u32()?;
        }
        s.counter = r.read_u32()? & s.mask();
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
        if !s.timing() {
            return None;
        }
        let counts = s.counts_to_compare(self.ccs);
        let ticks = counts.checked_mul(s.period())?.checked_sub(s.sub)?;
        s.tick.checked_add(ticks.max(1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        if !s.timing() {
            s.tick = to;
            return;
        }
        let period = s.period();
        let total = s.sub + (to - s.tick);
        let counts = total / period;
        let first = s.counts_to_compare(self.ccs);
        if counts >= first {
            // Stop on the compare, so its shortcut and its PPI tasks land
            // before the counter moves on.
            let used = first * period - s.sub;
            s.tick += used;
            s.sub = 0;
            s.bump(first);
            s.matches(self.ccs, ctx);
        } else {
            s.bump(counts);
            s.sub = total - counts * period;
            s.tick = to;
        }
    }
}

/// The `nrf.timer` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 TIMER: a prescaled 16 MHz counter or a task counter, 8 to 32 bits, with 4 or 6 compare/capture registers",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "cc",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many CC registers: 4 (TIMER0-2, the default) or 6 (TIMER3-4)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Timer>> {
    periph::build(props, |r, _| {
        let ccs = r.or_range("cc", 4u64, 4..=6)? as usize;
        Ok(Timer::new(ccs))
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

/// What the validator should know about `nrf.timer`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![periph::schema(CLASS_NAME).prop(PropSchema::new("cc", ValueKind::Uint).range(4, 6))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;
    use crate::dev::nrf52::periph::run_for;

    fn timer() -> Block<Timer> {
        build(&Props::new()).unwrap()
    }

    #[test]
    fn compare_with_the_clear_shortcut_has_a_period_of_cc() {
        let t = timer();
        t.poke(PRESCALER, 0);
        t.poke(BITMODE, 3);
        t.poke(CC, 100);
        t.poke(0x200, 1); // COMPARE0_CLEAR
        t.poke(START, 1);
        assert_eq!(t.next_event_tick(), Some(100));
        run_for(&t, 99);
        assert_eq!(t.peek(COMPARE), 0);
        run_for(&t, 1);
        assert_eq!(t.peek(COMPARE), 1);
        assert_eq!(t.peripheral().counter(), 0, "cleared by the shortcut");
        t.poke(COMPARE, 0);
        run_for(&t, 100);
        assert_eq!(t.peek(COMPARE), 1, "the next period is CC counts too");
    }

    #[test]
    fn the_prescaler_divides_and_capture_reads_the_counter() {
        let t = timer();
        // Reset prescaler 4: 1 MHz.
        t.poke(START, 1);
        run_for(&t, 16 * 10 + 7);
        t.poke(CAPTURE + 4, 1);
        assert_eq!(t.peek(CC + 4), 10);
        t.poke(CC + 8, 12);
        assert_eq!(t.next_event_tick(), Some(16 * 12));
        t.poke(STOP, 1);
        assert_eq!(t.next_event_tick(), None);
        run_for(&t, 1000);
        t.poke(CAPTURE, 1);
        assert_eq!(t.peek(CC), 10);
    }

    #[test]
    fn counter_mode_counts_tasks_and_the_stop_shortcut_stops() {
        let t = timer();
        t.poke(MODE, 1);
        t.poke(CC + 12, 3);
        t.poke(0x200, 1 << 11); // COMPARE3_STOP
        t.poke(0x304, 1 << 19);
        t.poke(START, 1);
        for _ in 0..3 {
            t.poke(COUNT, 1);
        }
        assert_eq!(t.peek(COMPARE + 12), 1);
        assert!(t.shared().common().irq());
        t.poke(COUNT, 1);
        assert_eq!(t.peripheral().counter(), 3, "stopped by the shortcut");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = timer();
        a.poke(PRESCALER, 2);
        a.poke(CC + 4, 77);
        a.poke(0x304, 1 << 17);
        a.poke(START, 1);
        run_for(&a, 123);
        let b = timer();
        periph::round_trip(&a, &b);
        assert_eq!(a.next_event_tick(), b.next_event_tick());
    }
}
