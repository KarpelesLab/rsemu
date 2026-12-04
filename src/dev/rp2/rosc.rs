//! The RP2350 ring oscillator (`ROSC`, datasheet §8.3).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CTRL` | `ENABLE` (only `0xd1e` disables) and `FREQ_RANGE`; reads `0x00fabaa0` at power-on |
//! | `0x04`, `0x08` | `FREQA`, `FREQB` | drive strengths behind a `0x9696` password. Storage |
//! | `0x0c` | `RANDOM` | the randomiser's LFSR seed. Storage |
//! | `0x10` | `DORMANT` | `"coma"` stops the oscillator until `wake`; `"wake"` otherwise |
//! | `0x14` | `DIV` | `0xaa00 + div`: the output divider |
//! | `0x18` | `PHASE` | storage |
//! | `0x1c` | `STATUS` | `STABLE`, `DIV_RUNNING`, `ENABLED`, write-one-to-clear `BADWRITE` |
//! | `0x20` | `RANDOMBIT` | one pseudo-random bit a read |
//! | `0x24` | `COUNT` | a down-counter at the output frequency |
//!
//! # The frequency, and why it is a round number
//!
//! A ring oscillator has no frequency worth the name: the datasheet gives
//! "a nominal 11 MHz" at boot inside a guaranteed 4.6–19.6 MHz. The clock
//! model wants every rate to be an exact ratio of the board's one declared
//! crystal (`docs/techniques/clock-control.md`, "It does not reparent"), so
//! this block runs at exactly its nominal figure:
//!
//! * the **ring** is the `hz` property, 88 MHz by default — the 11 MHz of
//!   §8.3.1 times the divider's reset value of 8 (§8.3.2, §8.3.7);
//! * `CTRL.FREQ_RANGE` scales it by the factors §8.3.5 gives as approximate:
//!   `MEDIUM` × 4/3, `HIGH` × 2, `TOOHIGH` × 4;
//! * `DIV` divides it by 1–256.
//!
//! So the part powers on at 11 MHz, and after the A3/A4 boot ROM has written
//! `DIV = 2` and `CLK_REF_DIV = 4` it gives a 44 MHz `clk_sys` and an 11 MHz
//! `clk_ref`, which is the arrangement §8.3.1's note describes. The output is
//! published in hertz for `rp.clocks` ([`clksrc`]);
//! `rosc_clksrc` and `rosc_clksrc_ph` are the same clock.
//!
//! `DIV`'s reset value is taken as 8. The register table still says "resets
//! to div=32", which is the RP2040's text; §8.3.2 ("the divider's reset value
//! has been decreased from 16 to 8"), §8.3.7 and the boot ROM's "quadruples
//! … by reducing DIV to 2" agree with each other and not with it.
//!
//! # What else is modelled
//!
//! * `CTRL` reads `0x00fabaa0` out of reset, which is what the boot ROM
//!   compares it with before speeding the oscillator up. An enable field
//!   holding anything but `DISABLE` leaves it running.
//! * `STATUS.STABLE`, `ENABLED` and `DIV_RUNNING` are set while enabled: the
//!   ROSC starts in about a microsecond and that is not modelled.
//! * `STATUS.BADWRITE` sets on a write that leaves a field without one of
//!   its valid codes or passwords.
//! * **`RANDOMBIT`** steps a xorshift generator seeded from the `seed`
//!   property on every read and returns one bit of it. It is deterministic,
//!   which the hardware is not; a debug read peeks at the last bit.
//! * **`COUNT`** counts down at the output frequency and reads its current
//!   value. This device is advanced on access, on a clock domain whose rate
//!   is the `reference` property (the crystal: `clock = xtal`); the
//!   conversion between the two is integer arithmetic with the remainder
//!   carried.
//!
//! # What is not
//!
//! * `DORMANT` stops the oscillator until its `wake` input is high, as in
//!   [`xosc`](crate::dev::rp2::xosc) and with the same wiring — except that
//!   a ring oscillator has no start-up delay: it is `STABLE` again at once.
//! * **Disabling the ROSC stops nothing that runs from it**: its published
//!   rate goes to zero, and a clock domain whose source has stopped keeps the
//!   rate it had (the clock-control seam does not gate).
//! * `FREQA`/`FREQB` drive strengths and the frequency randomiser — which on
//!   the part raises the frequency by up to 22% — change nothing. `PHASE` is
//!   storage.
//!
//! Sources: the RP2350 datasheet §8.3 and §8.1.2.2; pico-sdk
//! `hardware/regs/rosc.h` (BSD-3-Clause); the boot ROM's use of `CTRL` and
//! `DIV` as recorded in `NOTES-bootrom.md` §1.3 step 2b.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::clock::Rational;
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::clksrc::{self, ClockSource, STOPPED};
use crate::dev::rp2::xosc::{
    DEFAULT_HZ as DEFAULT_REFERENCE, DORMANT_COMA, DORMANT_WAKE, WAKE_PIN,
};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "rp.rosc";
const STATE_VERSION: u32 = 1;

/// The nominal ring frequency in the `LOW` range: 11 MHz × the reset `DIV`.
pub const DEFAULT_HZ: u64 = 88_000_000;

const CTRL: u64 = 0x00;
const FREQA: u64 = 0x04;
const FREQB: u64 = 0x08;
const RANDOM: u64 = 0x0c;
const DORMANT: u64 = 0x10;
const DIV: u64 = 0x14;
const PHASE: u64 = 0x18;
const STATUS: u64 = 0x1c;
const RANDOMBIT: u64 = 0x20;
const COUNT: u64 = 0x24;

const CTRL_MASK: u32 = 0x00ff_ffff;
const ENABLE_ON: u32 = 0xfab;
const ENABLE_OFF: u32 = 0xd1e;
const RANGE_LOW: u32 = 0xfa4;
const RANGE_MEDIUM: u32 = 0xfa5;
const RANGE_HIGH: u32 = 0xfa7;
const RANGE_TOOHIGH: u32 = 0xfa6;

const FREQA_MASK: u32 = 0xffff_77ff;
const FREQB_MASK: u32 = 0xffff_7777;
const FREQ_PASSWD: u32 = 0x9696;

const DIV_MASK: u32 = 0xffff;
const DIV_PASS: u32 = 0xaa00;

const PHASE_MASK: u32 = 0xfff;
const PHASE_PASSWD: u32 = 0xaa;

const STATUS_STABLE: u32 = 1 << 31;
const STATUS_BADWRITE: u32 = 1 << 24;
const STATUS_DIV_RUNNING: u32 = 1 << 16;
const STATUS_ENABLED: u32 = 1 << 12;

const COUNT_MASK: u32 = 0xffff;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrl: u32,
    freqa: u32,
    freqb: u32,
    random: u32,
    dormant: u32,
    div: u32,
    phase: u32,
    badwrite: bool,
    /// The `RANDOMBIT` generator, never zero.
    prng: u32,
    /// The bit `RANDOMBIT` last returned.
    bit: u32,
    count: u32,
    /// What is left of an output cycle after the last advance, in units of
    /// `1 / (rate.den × reference)` of one.
    count_rem: u64,
    tick: u64,
}

impl State {
    fn power_on(seed: u64) -> State {
        // Fold the seed and keep the generator off zero, where xorshift
        // stays for ever.
        let folded = (seed ^ (seed >> 32)) as u32 ^ 0x9e37_79b9;
        State {
            ctrl: (ENABLE_ON << 12) | 0xaa0,
            freqa: 0x88,
            freqb: 0,
            random: 0x3f04_b16d,
            dormant: DORMANT_WAKE,
            div: DIV_PASS | 8,
            phase: 8,
            badwrite: false,
            prng: if folded == 0 { 1 } else { folded },
            bit: 1,
            count: 0,
            count_rem: 0,
            tick: 0,
        }
    }

    fn enabled(&self) -> bool {
        self.ctrl >> 12 != ENABLE_OFF
    }

    fn divisor(&self) -> u64 {
        match self.div & 0xff {
            _ if self.div & 0xff00 != DIV_PASS => 256,
            0 => 256,
            div => u64::from(div),
        }
    }

    /// Stopped by `DORMANT`: the register holds `"coma"` until a wake.
    fn asleep(&self) -> bool {
        self.dormant == DORMANT_COMA
    }

    /// The output in hertz for a ring of `ring` Hz in the `LOW` range.
    fn rate(&self, ring: u64) -> Rational {
        if !self.enabled() || self.asleep() {
            return STOPPED;
        }
        let (mul, div) = match self.ctrl & 0xfff {
            RANGE_MEDIUM => (4, 3),
            RANGE_HIGH => (2, 1),
            RANGE_TOOHIGH => (4, 1),
            _ => (1, 1),
        };
        match ring.checked_mul(mul) {
            Some(scaled) => clksrc::ratio(scaled, div * self.divisor()),
            None => STOPPED,
        }
    }

    fn status(&self) -> u32 {
        (if self.asleep() {
            0
        } else if self.enabled() {
            STATUS_STABLE | STATUS_DIV_RUNNING | STATUS_ENABLED
        } else {
            0
        }) | (if self.badwrite { STATUS_BADWRITE } else { 0 })
    }

    /// Step the generator and latch a bit: xorshift32, Marsaglia's 13/17/5.
    fn next_bit(&mut self) -> u32 {
        let mut x = self.prng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.prng = x;
        self.bit = (x >> 16) & 1;
        self.bit
    }

    /// Let `elapsed` ticks of a `reference` Hz domain pass at output `rate`.
    fn run(&mut self, elapsed: u64, rate: Rational, reference: u64) {
        if self.count == 0 || rate.is_zero() || reference == 0 {
            self.count_rem = 0;
            return;
        }
        let den = u128::from(rate.den()) * u128::from(reference);
        let total = u128::from(elapsed) * u128::from(rate.num()) + u128::from(self.count_rem);
        let cycles = total / den;
        if cycles >= u128::from(self.count) {
            self.count = 0;
            self.count_rem = 0;
        } else {
            // `cycles` is below a 16-bit count and the remainder below `den`,
            // which is at most `u64 × u64` only for a rate no board has; a
            // remainder that does not fit is dropped rather than wrapped.
            self.count -= cycles as u32;
            self.count_rem = u64::try_from(total % den).unwrap_or(0);
        }
    }
}

#[derive(Debug)]
struct Registers {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    state: Mutex<State>,
    hz: u64,
    reference: u64,
    seed: u64,
    source: Arc<ClockSource>,
    /// The lock-free half of the lazy contract. Nothing here is an event:
    /// `COUNT` running down is seen only by whoever reads it.
    tick: AtomicU64,
    lazy: LazyLink,
    /// Every `RANDOMBIT` the guest has taken, published as
    /// [`ExportId::ENTROPY_METER`] — a draw a bit, a delivered byte every
    /// eighth. pico-sdk's `pico_rand` seeds from it. Observation only: never
    /// read here, never saved, untouched by reset.
    meter: Arc<EntropyMeter>,
}

impl Registers {
    /// Catch the device up before answering an access. No lock held.
    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    /// Publish the output. No lock held on entry.
    fn refresh(&self) {
        let (rate, asleep) = {
            let state = self.state.lock();
            (state.rate(self.hz), state.asleep())
        };
        self.source.publish(rate);
        self.source.set_dormant(asleep);
    }

    /// The `wake` input is high: leave the DORMANT state.
    fn wake(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        {
            let mut state = self.state.lock();
            if !state.asleep() {
                return;
            }
            state.dormant = DORMANT_WAKE;
        }
        self.refresh();
    }

    fn advance_to(&self, tick: u64) {
        let mut state = self.state.lock();
        if tick <= state.tick {
            return;
        }
        let elapsed = tick - state.tick;
        state.tick = tick;
        let rate = state.rate(self.hz);
        state.run(elapsed, rate, self.reference);
        self.tick.store(tick, Ordering::Relaxed);
    }

    fn write(&self, offset: u64, wdata: u32, op: AliasOp) {
        {
            let mut state = self.state.lock();
            match offset {
                CTRL => {
                    state.ctrl = op.apply(state.ctrl, wdata) & CTRL_MASK;
                    let enable_ok = matches!(state.ctrl >> 12, ENABLE_ON | ENABLE_OFF);
                    let range_ok = matches!(
                        state.ctrl & 0xfff,
                        RANGE_LOW | RANGE_MEDIUM | RANGE_HIGH | RANGE_TOOHIGH
                    );
                    state.badwrite |= !(enable_ok && range_ok);
                }
                FREQA => {
                    state.freqa = op.apply(state.freqa, wdata) & FREQA_MASK;
                    state.badwrite |= state.freqa >> 16 != FREQ_PASSWD;
                }
                FREQB => {
                    state.freqb = op.apply(state.freqb, wdata) & FREQB_MASK;
                    state.badwrite |= state.freqb >> 16 != FREQ_PASSWD;
                }
                RANDOM => state.random = op.apply(state.random, wdata),
                DORMANT => {
                    let value = op.apply(state.dormant, wdata);
                    if value == DORMANT_COMA && self.strobes.high(0) {
                        // A wake source is already asserted: the ring never
                        // stops.
                        state.dormant = DORMANT_WAKE;
                    } else if matches!(value, DORMANT_COMA | DORMANT_WAKE) {
                        state.dormant = value;
                    } else {
                        state.dormant = DORMANT_WAKE;
                        state.badwrite = true;
                    }
                }
                DIV => {
                    state.div = op.apply(state.div, wdata) & DIV_MASK;
                    state.badwrite |= state.div & 0xff00 != DIV_PASS;
                }
                PHASE => {
                    state.phase = op.apply(state.phase, wdata) & PHASE_MASK;
                    state.badwrite |= state.phase >> 4 != PHASE_PASSWD;
                }
                STATUS => {
                    // `BADWRITE` is write-one-to-clear, through any alias.
                    if wdata & STATUS_BADWRITE != 0 {
                        state.badwrite = false;
                    }
                }
                COUNT => {
                    let value = op.apply(state.count, wdata) & COUNT_MASK;
                    if value != 0 {
                        state.count = value;
                        state.count_rem = 0;
                    }
                }
                _ => {}
            }
        }
        self.refresh();
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        self.sync(attrs);
        let value = {
            let mut state = self.state.lock();
            match offset {
                CTRL => state.ctrl,
                FREQA => state.freqa,
                FREQB => state.freqb,
                RANDOM => state.random,
                DORMANT => state.dormant,
                DIV => state.div,
                PHASE => state.phase,
                STATUS => state.status(),
                // A stopped oscillator's output does not move, and a
                // debugger's look at it must not move it either.
                RANDOMBIT if attrs.debug || !state.enabled() => state.bit,
                RANDOMBIT => {
                    self.meter.deliver_bit();
                    state.next_bit()
                }
                COUNT => state.count,
                _ => 0,
            }
        };
        self.lazy.settle(None);
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        self.sync(attrs);
        self.write(offset, wdata, op);
        self.lazy.settle(None);
        Ok(())
    }
}

/// The RP2350 ring oscillator.
#[derive(Debug)]
pub struct Rosc {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Rosc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// is of the wrong kind, or is one this class does not know.
    pub fn new(props: &Props) -> Result<Rosc> {
        let mut r = props.reader();
        let hz = r.or("hz", DEFAULT_HZ)?;
        let reference = r.or("reference", DEFAULT_REFERENCE)?;
        let seed = r.or("seed", 0u64)?;
        r.finish()?;
        Ok(Rosc::with_config(hz, reference, seed))
    }

    /// Build one directly — the route a test takes. `hz` is the ring in the
    /// `LOW` range, `reference` the rate of the clock domain it will be on.
    #[must_use]
    pub fn with_config(hz: u64, reference: u64, seed: u64) -> Rosc {
        let state = State::power_on(seed);
        let regs = Arc::new(Registers {
            strobes: Strobes::new(),
            source: ClockSource::new(state.rate(hz)),
            state: Mutex::with_rank(LockRank::DEVICE, state),
            hz,
            reference,
            seed,
            tick: AtomicU64::new(0),
            lazy: LazyLink::new(),
            meter: Arc::new(EntropyMeter::new()),
        });
        let region = Arc::new(Region::io(
            "rosc",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Rosc { regs, region }
    }

    /// The output this oscillator publishes, in hertz.
    #[must_use]
    pub fn source(&self) -> Arc<ClockSource> {
        Arc::clone(&self.regs.source)
    }
}

impl Default for Rosc {
    fn default() -> Rosc {
        Rosc::with_config(DEFAULT_HZ, DEFAULT_REFERENCE, 0)
    }
}

impl Strobed for Registers {
    /// Input 0 is `wake`. Input 1 is `restart` — the block's stage of the
    /// power-on state machine restarted: what a warm reset does to it.
    fn strobe(&self, which: u32) {
        if which == 0 {
            self.wake();
            return;
        }
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        {
            let mut state = self.state.lock();
            let tick = state.tick;
            *state = State::power_on(self.seed);
            state.tick = tick;
        }
        self.refresh();
    }
}

impl Device for Rosc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            let tick = state.tick;
            *state = State::power_on(self.regs.seed);
            state.tick = tick;
        }
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.ctrl)?;
        w.write_u32(state.freqa)?;
        w.write_u32(state.freqb)?;
        w.write_u32(state.random)?;
        w.write_u32(state.dormant)?;
        w.write_u32(state.div)?;
        w.write_u32(state.phase)?;
        w.write_bool(state.badwrite)?;
        w.write_u32(state.prng)?;
        w.write_u32(state.bit)?;
        w.write_u32(state.count)?;
        w.write_u64(state.count_rem)?;
        w.write_u64(state.tick)
        // The published output is derived.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let state = State {
            ctrl: r.read_u32()? & CTRL_MASK,
            freqa: r.read_u32()? & FREQA_MASK,
            freqb: r.read_u32()? & FREQB_MASK,
            random: r.read_u32()?,
            dormant: r.read_u32()?,
            div: r.read_u32()? & DIV_MASK,
            phase: r.read_u32()? & PHASE_MASK,
            badwrite: r.read_bool()?,
            prng: r.read_u32()?.max(1),
            bit: r.read_u32()? & 1,
            count: r.read_u32()? & COUNT_MASK,
            count_rem: r.read_u64()?,
            tick: r.read_u64()?,
        };
        *self.regs.state.lock() = state;
        self.regs.tick.store(state.tick, Ordering::Relaxed);
        self.regs.refresh();
        Ok(())
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        let which = match port {
            WAKE_PIN => 0,
            RESTART_PIN => 1,
            _ => return None,
        };
        Some(self.regs.strobes.sink(&self.regs, which, sources))
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        match which {
            ExportId::CLOCK_TREE => Some(Export::Opaque(Arc::clone(&self.regs.source) as Arc<_>)),
            _ => self.regs.meter.answer(which),
        }
    }

    fn is_lazy(&self) -> bool {
        // `COUNT` takes time, and the guest's poll is what has to see it.
        true
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // `COUNT` keeps its remainder, so two catch-ups count what one does,
        // and the oscillator publishes nothing a catch-up changes.
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        None
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Rosc {}

/// The `rp.rosc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 ring oscillator at its nominal frequency: range and divider, RANDOMBIT, \
              COUNT, and the rate rp.clocks reads",
    properties: &[
        PropertySpec {
            name: "hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the ring's frequency in the LOW range, before DIV, in Hz (default \
                      88000000: the nominal 11 MHz at the reset divider of 8)",
        },
        PropertySpec {
            name: "reference",
            kind: ValueKind::Uint,
            required: false,
            summary: "the rate of this object's clock domain, in Hz (default 12000000); COUNT \
                      is timed against it",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "seeds the RANDOMBIT generator (default 0)",
        },
    ],
    construct: |props| Ok(Box::new(Rosc::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Rosc::new(props)?)))
}

/// What the validator should know about `rp.rosc`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)
            .port(WAKE_PIN, crate::machine::validate::PortDir::In)
            .prop(PropSchema::new("hz", ValueKind::Uint))
            .prop(PropSchema::new("reference", ValueKind::Uint))
            .prop(PropSchema::new("seed", ValueKind::Uint))
            .region("")
            .region("regs"),
    ]
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn read(dev: &Rosc, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Rosc, offset: u64, value: u32, op: AliasOp) {
        dev.regs
            .write_reg(offset, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &Rosc, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// What the A4 boot ROM does to this block on the way in (step 2b):
    /// compare `CTRL` with its reset value, then `DIV = 0x0fabaa02`.
    pub(crate) fn boot_rom_speed_up(dev: &Rosc) {
        assert_eq!(read(dev, CTRL), 0x00fa_baa0, "the ROM skips the speed-up");
        write(dev, DIV, 0x0fab_aa02, AliasOp::Write);
    }

    #[test]
    fn power_on_is_the_nominal_eleven_megahertz() {
        let rosc = Rosc::default();
        assert_eq!(read(&rosc, CTRL), 0x00fa_baa0);
        assert_eq!(read(&rosc, FREQA), 0x88);
        assert_eq!(read(&rosc, RANDOM), 0x3f04_b16d);
        assert_eq!(read(&rosc, DORMANT), DORMANT_WAKE);
        assert_eq!(read(&rosc, PHASE), 8);
        assert_eq!(
            read(&rosc, STATUS),
            STATUS_STABLE | STATUS_DIV_RUNNING | STATUS_ENABLED
        );
        assert_eq!(rosc.source().rate(), Rational::integer(11_000_000));
    }

    #[test]
    fn the_boot_rom_divider_quadruples_it() {
        let rosc = Rosc::default();
        boot_rom_speed_up(&rosc);
        assert_eq!(read(&rosc, DIV), 0xaa02);
        assert_eq!(read(&rosc, STATUS) & STATUS_BADWRITE, 0);
        assert_eq!(rosc.source().rate(), Rational::integer(44_000_000));
    }

    #[test]
    fn range_divider_and_enable_set_the_rate() {
        let rosc = Rosc::default();
        write(&rosc, CTRL, (ENABLE_ON << 12) | RANGE_MEDIUM, AliasOp::Write);
        assert_eq!(
            rosc.source().rate(),
            Rational::new(44_000_000, 3).unwrap()
        );
        write(&rosc, CTRL, (ENABLE_ON << 12) | RANGE_HIGH, AliasOp::Write);
        assert_eq!(rosc.source().rate(), Rational::integer(22_000_000));
        // div = 0 is 256, and so is anything without the password.
        write(&rosc, DIV, DIV_PASS, AliasOp::Write);
        assert_eq!(rosc.source().rate(), Rational::integer(687_500));
        assert_eq!(read(&rosc, STATUS) & STATUS_BADWRITE, 0);
        write(&rosc, DIV, 4, AliasOp::Write);
        assert_eq!(rosc.source().rate(), Rational::integer(687_500));
        assert_ne!(read(&rosc, STATUS) & STATUS_BADWRITE, 0);
        write(&rosc, STATUS, STATUS_BADWRITE, AliasOp::Clear);
        assert_eq!(read(&rosc, STATUS) & STATUS_BADWRITE, 0);
        // Only DISABLE disables.
        write(&rosc, CTRL, (0x123 << 12) | RANGE_LOW, AliasOp::Write);
        assert_ne!(read(&rosc, STATUS) & STATUS_ENABLED, 0);
        write(&rosc, CTRL, (ENABLE_OFF << 12) | RANGE_LOW, AliasOp::Write);
        assert_eq!(read(&rosc, STATUS) & !STATUS_BADWRITE, 0);
        assert!(rosc.source().rate().is_zero());
    }

    #[test]
    fn count_runs_down_at_the_output_frequency() {
        // 11 MHz against 12 MHz ticks: 12 ticks are 11 cycles.
        let rosc = Rosc::default();
        write(&rosc, COUNT, 110, AliasOp::Write);
        tick(&rosc, 12);
        assert_eq!(read(&rosc, COUNT), 99);
        // One tick at a time loses nothing to rounding.
        for _ in 0..12 {
            tick(&rosc, 1);
        }
        assert_eq!(read(&rosc, COUNT), 88);
        tick(&rosc, 95);
        assert_eq!(read(&rosc, COUNT), 1);
        tick(&rosc, 1);
        assert_eq!(read(&rosc, COUNT), 0);
        tick(&rosc, 1000);
        assert_eq!(read(&rosc, COUNT), 0);
    }

    #[test]
    fn randombit_is_a_function_of_the_seed() {
        let bits = |seed: u64| -> u64 {
            let rosc = Rosc::with_config(DEFAULT_HZ, DEFAULT_REFERENCE, seed);
            (0..64).fold(0, |acc, _| (acc << 1) | u64::from(read(&rosc, RANDOMBIT)))
        };
        let a = bits(1);
        assert_eq!(a, bits(1));
        assert_ne!(a, bits(2));
        assert!(a.count_ones() > 16 && a.count_ones() < 48, "{a:#x}");
    }

    #[test]
    fn randombit_meters_a_draw_a_bit_and_a_byte_every_eight() {
        let rosc = Rosc::with_config(DEFAULT_HZ, DEFAULT_REFERENCE, 1);
        let meter = Device::export(&rosc, ExportId::ENTROPY_METER)
            .and_then(|e| EntropyMeter::from_export(&e))
            .expect("the ring oscillator publishes a meter");
        for _ in 0..4 {
            rosc.regs.read_reg(RANDOMBIT, MemAttrs::DEBUG).unwrap();
        }
        read(&rosc, COUNT);
        assert_eq!(meter.draws(), 0, "a debug look and another register draw nothing");
        for _ in 0..20 {
            read(&rosc, RANDOMBIT);
        }
        assert_eq!((meter.draws(), meter.delivered(), meter.internal()), (20, 2, 0));
        assert!(Device::export(&rosc, ExportId::CLOCK_TREE).is_some(), "still its clock");
    }

    #[test]
    fn a_debug_read_changes_nothing() {
        let rosc = Rosc::default();
        read(&rosc, RANDOMBIT);
        let before = *rosc.regs.state.lock();
        for offset in (0..=COUNT).step_by(4) {
            rosc.regs.read_reg(offset, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(before, *rosc.regs.state.lock());
        assert_eq!(
            rosc.regs.read_reg(RANDOMBIT, MemAttrs::DEBUG).unwrap(),
            before.bit
        );
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Rosc::with_config(DEFAULT_HZ, DEFAULT_REFERENCE, 7);
        boot_rom_speed_up(&saved);
        write(&saved, FREQA, 0x9696_0011, AliasOp::Write);
        write(&saved, RANDOM, 0x1234_5678, AliasOp::Write);
        write(&saved, COUNT, 0x8000, AliasOp::Write);
        tick(&saved, 7);
        read(&saved, RANDOMBIT);
        let restored = Rosc::with_config(DEFAULT_HZ, DEFAULT_REFERENCE, 99);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::power_on(7));
        assert_eq!(restored.source().rate(), Rational::integer(44_000_000));
        assert_eq!(Device::current_tick(&restored), 7);
        assert_eq!(read(&saved, RANDOMBIT), read(&restored, RANDOMBIT));
    }

    #[test]
    fn a_reset_restores_power_on_values() {
        let rosc = Rosc::default();
        boot_rom_speed_up(&rosc);
        Device::reset(&rosc, ResetKind::Cold);
        assert_eq!(read(&rosc, CTRL), 0x00fa_baa0);
        assert_eq!(rosc.source().rate(), Rational::integer(11_000_000));
    }
}
