//! The SAM D5x frequency meter (`samd51.freqm`; DS60001507N §30).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST` (0), `ENABLE` (1) |
//! | `0x01` | `CTRLB`: `START` (0), write-only |
//! | `0x02` | `CFGA`: `REFNUM` (7:0), enable-protected |
//! | `0x08`, `0x09`, `0x0a` | `INTENCLR`, `INTENSET`, `INTFLAG`: `DONE` (0) |
//! | `0x0b` | `STATUS`: `BUSY` (0), `OVF` (1, write one to clear) |
//! | `0x0c` | `SYNCBUSY`: always zero |
//! | `0x10` | `VALUE`: `VALUE` (23:0) |
//!
//! # A measurement (§30.6.2.3)
//!
//! `CTRLB.START`, with the meter enabled, sets `STATUS.BUSY` and counts the
//! periods of `GCLK_FREQM_MSR` (generic clock channel 5) for `REFNUM`
//! periods of `GCLK_FREQM_REF` (channel 6). The object's `clock` is the
//! reference channel's domain, so the measurement ends `REFNUM` ticks of it
//! later: `BUSY` falls, `INTFLAG.DONE` rises (it is set on `BUSY`'s falling
//! edge, §30.8.6) and `VALUE` holds the count.
//!
//! The count is exact rather than sampled: both channels' rates are the
//! exact rationals `samd51.clocks` computes, which this block asks for
//! through the `clocks` link, and the count is
//!
//! ```text
//! VALUE = ⌊REFNUM × f_MSR / f_REF⌋
//! ```
//!
//! taken at the start — the number of whole measured periods inside the
//! window, with the measured clock's phase at the window's start taken as
//! aligned (the part may count one more or one fewer, depending on where the
//! two clocks' edges fall). A count past 24 bits keeps its low 24 and sets
//! the sticky `STATUS.OVF` (§30.8.7). A measured channel that is not running
//! counts zero; a reference channel that is not running never ends the
//! window, so `BUSY` stays set, as it would on the part, until a disable or
//! a reset. `REFNUM` zero is a configuration the DS forbids ("must be a
//! non-zero number"); here it measures nothing and ends at once with zero.
//!
//! A write of zero to `CTRLA.ENABLE` abandons a measurement in flight.
//!
//! The interrupt line is the DFP's `FREQM_IRQn` (28). There are no events
//! and no DMA (§30.5.4, §30.5.6).
//!
//! # Write protection
//!
//! Given `pac` and `perid` (11, `ID_FREQM`), every register but `CTRLB`,
//! `INTFLAG` and `STATUS` is guarded by the PAC (§30.5.8).
//!
//! Sources: the DS chapter above; offsets, reset values, the interrupt
//! number and the generic clock channels (`FREQM_GCLK_ID_MSR` 5,
//! `FREQM_GCLK_ID_REF` 6) from the SAMD51 DFP's `component/freqm.h`,
//! `instance/freqm.h` and `samd51j20a.h` (Apache-2.0, © Microchip Technology
//! Inc.). No emulator source of any licence was consulted.

use alloc::string::{String, ToString};
use alloc::sync::Weak;

use crate::core::clock::Rational;
use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::clocks::{CLOCKS_PORT, Clocks};
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, Shared, merge, read_regs, write_regs};
use crate::machine::realize::BindCtx;
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "samd51.freqm";
const STATE_VERSION: u32 = 1;

/// The generic clock channel measured (`FREQM_GCLK_ID_MSR`).
pub const MSR_CHANNEL: usize = 5;
/// The generic clock channel measured against (`FREQM_GCLK_ID_REF`).
pub const REF_CHANNEL: usize = 6;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const START: u32 = 1 << 0;
const DONE: u32 = 1 << 0;
const BUSY: u32 = 1 << 0;
const OVF: u32 = 1 << 1;

const R_CTRLA: u32 = 0;
const R_CTRLB: u32 = 1;
const R_CFGA: u32 = 2;
const R_INTENCLR: u32 = 3;
const R_INTENSET: u32 = 4;
const R_INTFLAG: u32 = 5;
const R_STATUS: u32 = 6;
const R_SYNCBUSY: u32 = 7;
const R_VALUE: u32 = 8;

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00 => (R_CTRLA, 0x00, 1),
        0x01 => (R_CTRLB, 0x01, 1),
        0x02 | 0x03 => (R_CFGA, 0x02, 2),
        0x08 => (R_INTENCLR, 0x08, 1),
        0x09 => (R_INTENSET, 0x09, 1),
        0x0a => (R_INTFLAG, 0x0a, 1),
        0x0b => (R_STATUS, 0x0b, 1),
        0x0c..=0x0f => (R_SYNCBUSY, 0x0c, 4),
        0x10..=0x13 => (R_VALUE, 0x10, 4),
        _ => return None,
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    cfga: u32,
    ints: Ints,
    status: u32,
    value: u32,
    /// The count the measurement under way will leave in `VALUE`, and
    /// whether it overflowed.
    count: u32,
    overflow: bool,
    /// The tick the measurement under way ends at; `None` for one that
    /// never will (the reference is stopped) or when none is running.
    due: Option<u64>,
    tick: u64,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            cfga: 0,
            ints: Ints::default(),
            status: 0,
            value: 0,
            count: 0,
            overflow: false,
            due: None,
            tick,
        }
    }
}

/// Where the rates come from.
#[derive(Debug)]
enum Rates {
    /// No `clocks` link: every channel reads as stopped.
    None,
    /// The board's `samd51.clocks`, through [`CLOCKS_PORT`].
    Linked(Weak<Shared<Clocks>>),
    /// Fixed rates, for a test: (measured, reference).
    #[cfg(test)]
    Fixed(Rational, Rational),
}

/// A SAM D5x FREQM.
#[derive(Debug)]
pub struct Freqm {
    /// The `clocks` property: the object to ask for the rates.
    clocks: Option<String>,
    rates: Mutex<Rates>,
    state: Mutex<State>,
}

impl Freqm {
    /// The rates of the measured and the reference channels, zero for one
    /// that is stopped. Called with no lock of the state held.
    fn channel_rates(&self) -> (Rational, Rational) {
        let zero = Rational::integer(0);
        let shared = match &*self.rates.lock() {
            Rates::None => return (zero, zero),
            Rates::Linked(w) => w.upgrade(),
            #[cfg(test)]
            Rates::Fixed(m, r) => return (*m, *r),
        };
        match shared {
            Some(c) => {
                let r = c.p.rates();
                (r.pch[MSR_CHANNEL], r.pch[REF_CHANNEL])
            }
            None => (zero, zero),
        }
    }

    /// Begin a measurement of `refnum` reference periods at `rates`.
    fn start(s: &mut State, rates: (Rational, Rational)) {
        let refnum = u128::from(s.cfga & 0xff);
        let (msr, rf) = rates;
        s.status |= BUSY;
        if refnum == 0 {
            s.count = 0;
            s.overflow = false;
            s.due = Some(s.tick + 1);
            return;
        }
        if rf.is_zero() {
            // No reference edge ever comes: the window never closes.
            s.due = None;
            return;
        }
        let count = if msr.is_zero() {
            0
        } else {
            refnum * u128::from(msr.num()) * u128::from(rf.den())
                / (u128::from(msr.den()) * u128::from(rf.num()))
        };
        s.overflow = count > 0xff_ffff;
        s.count = (count & 0xff_ffff) as u32;
        s.due = Some(s.tick + (refnum as u64));
    }

    /// The measurement under way has ended.
    fn finish(s: &mut State) {
        s.status &= !BUSY;
        s.value = s.count;
        if s.overflow {
            s.status |= OVF;
        }
        s.ints.flag |= DONE;
        s.due = None;
    }

    #[cfg(test)]
    fn fix_rates(&self, msr: Rational, rf: Rational) {
        *self.rates.lock() = Rates::Fixed(msr, rf);
    }
}

impl Peripheral for Freqm {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // CTRLB, INTFLAG and STATUS (§30.5.8).
        periph::exempt_ranges(offset, &[(0x01, 0x02), (0x0a, 0x0c)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            R_CTRLA => s.ctrla,
            R_CFGA => s.cfga,
            R_INTENCLR | R_INTENSET => s.ints.en,
            R_INTFLAG => s.ints.flag,
            R_STATUS => s.status,
            R_VALUE => s.value,
            // CTRLB is write-only; SYNCBUSY never busy.
            _ => 0,
        })
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        // A start needs the rates, which must be asked for without the
        // state's lock held.
        let starting = offset == 0x00 && mask & 0xff00 != 0 && value >> 8 & START != 0;
        let rates = if starting {
            Some(self.channel_rates())
        } else {
            None
        };
        let mut s = self.state.lock();
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            R_CTRLA => {
                if v & SWRST != 0 {
                    *s = State::fresh(s.tick);
                    return;
                }
                s.ctrla = merge(s.ctrla, v, m) & ENABLE;
                if s.ctrla & ENABLE == 0 {
                    s.status &= !BUSY;
                    s.due = None;
                }
            }
            R_CTRLB => {
                if v & START != 0
                    && s.ctrla & ENABLE != 0
                    && let Some(rates) = rates
                {
                    Freqm::start(&mut s, rates);
                }
            }
            R_CFGA => {
                if s.ctrla & ENABLE == 0 {
                    s.cfga = merge(s.cfga, v, m) & 0xff;
                }
            }
            R_INTENCLR => s.ints.clear_enable(v),
            R_INTENSET => s.ints.set_enable(v, DONE),
            R_INTFLAG => s.ints.ack(v),
            R_STATUS => s.status &= !(v & OVF),
            _ => {}
        });
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        s.due.map(|d| d.max(s.tick + 1))
    }

    fn advance(&self, _ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        match s.due {
            Some(due) if due <= to => {
                s.tick = due.max(s.tick + 1);
                Freqm::finish(&mut s);
            }
            _ => s.tick = to,
        }
    }

    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.clocks {
            let clocks = ctx.export_as::<Shared<Clocks>>(path, CLOCKS_PORT)?;
            *self.rates.lock() = Rates::Linked(alloc::sync::Arc::downgrade(&clocks));
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.ctrla, s.cfga, s.status, s.value, s.count] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        w.write_bool(s.overflow)?;
        w.write_bool(s.due.is_some())?;
        w.write_u64(s.due.unwrap_or(0))?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()? & ENABLE;
        s.cfga = r.read_u32()? & 0xff;
        s.status = r.read_u32()? & (BUSY | OVF);
        s.value = r.read_u32()? & 0xff_ffff;
        s.count = r.read_u32()? & 0xff_ffff;
        s.ints = Ints::load(r, DONE)?;
        s.overflow = r.read_bool()?;
        let due = r.read_bool()?;
        let at = r.read_u64()?;
        s.due = due.then_some(at);
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.freqm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x FREQM: one generic clock counted against another, exactly",
    properties: &[PropertySpec {
        name: "clocks",
        kind: ValueKind::Link,
        required: false,
        summary: "the samd51.clocks whose channel 5 is measured against its channel 6",
    }],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Freqm>> {
    periph::build(props, |r, _| {
        let clocks = r.optional_link("clocks")?.map(|l| l.as_str().to_string());
        Ok(Freqm {
            clocks,
            rates: Mutex::with_rank(LockRank::WIRE, Rates::None),
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN]).prop(PropSchema::new("clocks", ValueKind::Link))
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn freqm(msr: u64, rf: u64) -> Block<Freqm> {
        let f = build(&Props::new()).unwrap();
        f.peripheral()
            .fix_rates(Rational::integer(msr), Rational::integer(rf));
        f
    }

    #[test]
    fn a_measurement_counts_the_ratio_over_refnum_periods() {
        // 48 MHz against 32.768 kHz for 100 periods.
        let f = freqm(48_000_000, 32_768);
        f.poke_n(0x02, 2, 100);
        f.poke_n(0x09, 1, DONE);
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x01, 1, START);
        assert_eq!(f.peek_n(0x0b, 1) & BUSY, BUSY);
        periph::run_for(&f, 99);
        assert_eq!(f.peek_n(0x0b, 1) & BUSY, BUSY, "not before 100 periods");
        assert_eq!(f.peripheral().irq(), 0);
        periph::run_for(&f, 1);
        assert_eq!(f.peek_n(0x0b, 1), 0);
        assert_eq!(f.peek_n(0x0a, 1), DONE);
        assert_eq!(f.peripheral().irq(), 1);
        // 100 × 48e6 / 32768 = 146484.375.
        assert_eq!(f.peek(0x10), 146_484);
        f.poke_n(0x0a, 1, DONE);
        assert_eq!(f.peripheral().irq(), 0);
    }

    #[test]
    fn a_count_past_24_bits_sets_ovf() {
        let f = freqm(120_000_000, 1_000);
        f.poke_n(0x02, 2, 255);
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x01, 1, START);
        periph::run_for(&f, 255);
        // 255 × 120000 = 30.6e6, past 2^24.
        assert_eq!(f.peek_n(0x0b, 1), OVF);
        assert_eq!(f.peek(0x10), 30_600_000 & 0xff_ffff);
        f.poke_n(0x0b, 1, OVF);
        assert_eq!(f.peek_n(0x0b, 1), 0);
    }

    #[test]
    fn a_stopped_reference_never_ends_and_a_disable_abandons() {
        let f = freqm(48_000_000, 0);
        f.poke_n(0x02, 2, 4);
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x01, 1, START);
        periph::run_for(&f, 1_000);
        assert_eq!(f.peek_n(0x0b, 1), BUSY);
        f.poke_n(0x00, 1, 0);
        assert_eq!(f.peek_n(0x0b, 1), 0);
        assert_eq!(f.peek_n(0x0a, 1), 0);
    }

    #[test]
    fn cfga_is_enable_protected_and_start_needs_enable() {
        let f = freqm(1_000, 10);
        f.poke_n(0x02, 2, 7);
        f.poke_n(0x01, 1, START);
        assert_eq!(f.peek_n(0x0b, 1), 0, "a start while disabled does nothing");
        f.poke_n(0x00, 1, ENABLE);
        f.poke_n(0x02, 2, 9);
        assert_eq!(f.peek_n(0x02, 2), 7);
    }

    #[test]
    fn reads_have_no_side_effects_and_a_snapshot_round_trips() {
        let a = freqm(48_000_000, 1_000_000);
        a.poke_n(0x02, 2, 10);
        a.poke_n(0x00, 1, ENABLE);
        a.poke_n(0x01, 1, START);
        for off in (0..0x14).step_by(4) {
            let _ = a.peek(off);
        }
        assert_eq!(a.peek_n(0x0b, 1), BUSY);
        let b = freqm(48_000_000, 1_000_000);
        periph::round_trip(&a, &b);
        periph::run_for(&b, 10);
        assert_eq!(b.peek(0x10), 480);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek(0x10), 0);
    }
}
