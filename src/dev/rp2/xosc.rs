//! The RP2350 crystal oscillator (`XOSC`, datasheet §8.2).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CTRL` | `ENABLE` (`0xfab` on, `0xd1e` off) and `FREQ_RANGE` (`0xaa0`–`0xaa3`), both magic-coded |
//! | `0x04` | `STATUS` | `STABLE`, `ENABLED`, the range in use, write-one-to-clear `BADWRITE` |
//! | `0x08` | `DORMANT` | `"coma"` stops the oscillator until `wake`; `"wake"` otherwise |
//! | `0x0c` | `STARTUP` | `DELAY` in units of 256 crystal cycles, and `X4` |
//! | `0x10` | `COUNT` | a down-counter at the crystal frequency |
//!
//! # What is modelled
//!
//! * **The magic codes.** `CTRL` reads back what was written; a field that
//!   holds no valid code leaves the setting in use where it was and sets
//!   `STATUS.BADWRITE`, as the register description says. The setting in use
//!   is what `STATUS.ENABLED` and `STATUS.FREQ_RANGE` show. pico-sdk's
//!   `xosc_init` depends on the read-back: it writes the range alone and then
//!   ORs the enable code in through the SET alias.
//! * **The startup delay.** `STATUS.STABLE` sets `STARTUP.DELAY × 256` (× 4
//!   with `X4`) crystal cycles after the oscillator is enabled, and clears the
//!   moment it is disabled — `xosc_init` spins on the first and
//!   `xosc_disable` on the second. A delay of zero is one cycle. `STARTUP`
//!   powers on as zero: the datasheet leaves its reset value undefined and
//!   the boot ROM's USB path enables the oscillator without writing it.
//! * **`COUNT`**: a write of a non-zero value starts a countdown of that many
//!   crystal cycles (at least 4, §8.2.8); it reads 1 while running and 0 once
//!   done, which is all the hardware shows. It counts only while the
//!   oscillator is enabled.
//! * **The output**, published in hertz for `rp.clocks`
//!   ([`clksrc`](crate::dev::rp2::clksrc)): the `hz` property once `STABLE`,
//!   nothing before.
//!
//! # Time
//!
//! This device is advanced on access and **must be given the crystal as its
//! clock domain** — `clock = xtal` where `osc xtal = 12000000 Hz` — because
//! one tick of its domain is taken to be one crystal cycle. `hz` has to agree
//! with that `osc`.
//!
//! # `DORMANT`
//!
//! Writing `"coma"` stops the oscillator (§6.5.3): its output is gone,
//! `STABLE` reads 0 and the source says it is dormant
//! ([`ClockSource::dormant`]), from which [`rp.clocks`](super::clocks) works
//! out whether the processors' clock has stopped. It stays that way until
//! the `wake` input is high — the GPIO banks' dormant-wake interrupts and
//! the always-on timer's alarm, in the machine file:
//!
//! ```text
//! wire io_bank0.dormant_wake -> xosc.wake
//! wire powman.alarm          -> xosc.wake
//! ```
//!
//! Waking writes `"wake"` back into the register and restarts the
//! oscillator as enabling it does: `STABLE` returns after the `STARTUP`
//! delay — six milliseconds under pico-sdk — and the source goes on saying
//! it is dormant until then, so a chip clocked by it resumes when the
//! crystal is running, which is where pico-sdk's `xosc_dormant` picks up. A request made while `wake` is already high — a level
//! interrupt that is already asserted — wakes at once: the oscillator
//! restarts without ever having been seen stopped for longer than its
//! start-up.
//!
//! # What is not
//!
//! * `FREQ_RANGE` is a setting and nothing more.
//! * The two register-clock cycles `COUNT` loses to synchronisation.
//!
//! Sources: the RP2350 datasheet §8.2; pico-sdk `hardware/regs/xosc.h` and
//! `hardware_xosc/xosc.c` (BSD-3-Clause).

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::clock::Rational;
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::clksrc::{ClockSource, STOPPED};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "rp.xosc";
const STATE_VERSION: u32 = 1;

/// The crystal every RP2350 reference design fits.
pub const DEFAULT_HZ: u64 = 12_000_000;

const CTRL: u64 = 0x00;
const STATUS: u64 = 0x04;
const DORMANT: u64 = 0x08;
const STARTUP: u64 = 0x0c;
const COUNT: u64 = 0x10;

const CTRL_MASK: u32 = 0x00ff_ffff;
const ENABLE_ON: u32 = 0xfab;
const ENABLE_OFF: u32 = 0xd1e;
/// `FREQ_RANGE` codes are this plus the range number, 0 to 3.
const RANGE_BASE: u32 = 0xaa0;

const STATUS_STABLE: u32 = 1 << 31;
const STATUS_BADWRITE: u32 = 1 << 24;
const STATUS_ENABLED: u32 = 1 << 12;

/// The input that ends the DORMANT state while it is high: a GPIO bank's
/// dormant-wake interrupt, the always-on timer's alarm.
pub const WAKE_PIN: &str = "wake";

pub(crate) const DORMANT_COMA: u32 = 0x636f_6d61;
pub(crate) const DORMANT_WAKE: u32 = 0x7761_6b65;

const STARTUP_MASK: u32 = 0x0010_3fff;
const STARTUP_X4: u32 = 1 << 20;
const STARTUP_DELAY: u32 = 0x3fff;

const COUNT_MASK: u32 = 0xffff;
/// §8.2.8: "count values < 4 will be treated as count value = 4".
const COUNT_MIN: u32 = 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `CTRL` as written.
    ctrl: u32,
    /// The enable setting in use.
    enabled: bool,
    /// The range setting in use, 0 to 3.
    range: u32,
    stable: bool,
    badwrite: bool,
    dormant: u32,
    startup: u32,
    /// Crystal cycles until `STABLE`, while enabled and not yet stable.
    startup_left: u64,
    /// Crystal cycles `COUNT` has left.
    count: u32,
    /// The tick this device has been advanced to.
    tick: u64,
}

impl State {
    const POWER_ON: State = State {
        ctrl: 0,
        enabled: false,
        range: 0,
        stable: false,
        badwrite: false,
        dormant: DORMANT_WAKE,
        startup: 0,
        startup_left: 0,
        count: 0,
        tick: 0,
    };

    /// Stopped by `DORMANT`: the register holds `"coma"` until a wake.
    fn asleep(&self) -> bool {
        self.dormant == DORMANT_COMA
    }

    /// Leave the DORMANT state: the oscillator starts again from cold.
    fn wake(&mut self) {
        if !self.asleep() {
            return;
        }
        self.dormant = DORMANT_WAKE;
        if self.enabled {
            self.stable = false;
            self.startup_left = self.startup_ticks();
        }
    }

    fn status(&self) -> u32 {
        (if self.stable { STATUS_STABLE } else { 0 })
            | (if self.badwrite { STATUS_BADWRITE } else { 0 })
            | (if self.enabled { STATUS_ENABLED } else { 0 })
            | self.range
    }

    fn startup_ticks(&self) -> u64 {
        let delay = u64::from(self.startup & STARTUP_DELAY) * 256;
        let delay = if self.startup & STARTUP_X4 != 0 {
            delay * 4
        } else {
            delay
        };
        delay.max(1)
    }

    /// Decode a freshly written `CTRL` into the settings in use.
    fn apply_ctrl(&mut self) {
        match self.ctrl >> 12 {
            ENABLE_ON => {
                if !self.enabled {
                    self.enabled = true;
                    self.stable = false;
                    self.startup_left = self.startup_ticks();
                }
            }
            ENABLE_OFF => {
                self.enabled = false;
                self.stable = false;
                self.startup_left = 0;
            }
            _ => self.badwrite = true,
        }
        match (self.ctrl & 0xfff).checked_sub(RANGE_BASE) {
            Some(range @ 0..=3) => self.range = range,
            _ => self.badwrite = true,
        }
    }

    /// Let `elapsed` crystal cycles pass.
    fn run(&mut self, elapsed: u64) {
        if !self.enabled || self.asleep() {
            return;
        }
        if !self.stable {
            if self.startup_left <= elapsed {
                self.startup_left = 0;
                self.stable = true;
            } else {
                self.startup_left -= elapsed;
            }
        }
        self.count = self
            .count
            .saturating_sub(u32::try_from(elapsed).unwrap_or(u32::MAX));
    }
}

#[derive(Debug)]
struct Registers {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    state: Mutex<State>,
    hz: u64,
    source: Arc<ClockSource>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
}

impl Registers {
    /// Catch the device up before answering an access. No lock held.
    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    /// Republish what the lock-free lazy surface reads. The one event is
    /// `STABLE`: `rp.clocks` has to hear of it whether or not anybody polls.
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = if state.enabled && !state.stable {
            state.tick.saturating_add(state.startup_left)
        } else {
            u64::MAX
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Publish the output. No lock held on entry.
    fn refresh(&self) {
        let state = *self.state.lock();
        self.source.publish(if state.enabled && state.stable {
            Rational::integer(self.hz)
        } else {
            STOPPED
        });
        // Dormant, or on its way back from it: the crystal has no output
        // until it is stable again, and a chip whose only clock that is
        // stays stopped through the start-up delay.
        self.source
            .set_dormant(state.asleep() || (state.enabled && !state.stable));
    }

    /// The `wake` input is high: leave the DORMANT state.
    fn wake(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        {
            let mut state = self.state.lock();
            if !state.asleep() {
                return;
            }
            state.wake();
            self.republish(&state);
        }
        self.refresh();
        // The restart's end is an event the scheduler has not heard of.
        if let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }

    fn advance_to(&self, tick: u64) {
        {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            let elapsed = tick - state.tick;
            state.tick = tick;
            state.run(elapsed);
            self.republish(&state);
        }
        self.refresh();
    }

    fn write(&self, offset: u64, wdata: u32, op: AliasOp) {
        {
            let mut state = self.state.lock();
            match offset {
                CTRL => {
                    state.ctrl = op.apply(state.ctrl, wdata) & CTRL_MASK;
                    state.apply_ctrl();
                }
                STATUS => {
                    // `BADWRITE` is write-one-to-clear, through any alias.
                    if wdata & STATUS_BADWRITE != 0 {
                        state.badwrite = false;
                    }
                }
                DORMANT => match op.apply(state.dormant, wdata) {
                    DORMANT_COMA => {
                        state.dormant = DORMANT_COMA;
                        state.stable = false;
                        // A wake source that is already asserted: the
                        // oscillator goes straight into its restart.
                        if self.strobes.high(0) {
                            state.wake();
                        }
                    }
                    DORMANT_WAKE => state.wake(),
                    _ => {
                        state.wake();
                        state.badwrite = true;
                    }
                },
                STARTUP => state.startup = op.apply(state.startup, wdata) & STARTUP_MASK,
                COUNT => {
                    let value = op.apply(state.count, wdata) & COUNT_MASK;
                    if value != 0 {
                        state.count = value.max(COUNT_MIN);
                    }
                }
                _ => {}
            }
            self.republish(&state);
        }
        self.refresh();
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        self.sync(attrs);
        let state = *self.state.lock();
        let value = match offset {
            CTRL => state.ctrl,
            STATUS => state.status(),
            DORMANT => state.dormant,
            STARTUP => state.startup,
            COUNT => u32::from(state.count != 0),
            _ => 0,
        };
        self.lazy.settle(self.next_event_tick());
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        self.sync(attrs);
        self.write(offset, wdata, op);
        self.lazy.settle(self.next_event_tick());
        Ok(())
    }
}

/// The RP2350 crystal oscillator.
#[derive(Debug)]
pub struct Xosc {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Xosc {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// is of the wrong kind, or is one this class does not know.
    pub fn new(props: &Props) -> Result<Xosc> {
        let mut r = props.reader();
        let hz = r.or("hz", DEFAULT_HZ)?;
        r.finish()?;
        Ok(Xosc::with_hz(hz))
    }

    /// Build one around a crystal of `hz` — the route a test takes.
    #[must_use]
    pub fn with_hz(hz: u64) -> Xosc {
        let regs = Arc::new(Registers {
            strobes: Strobes::new(),
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            hz,
            source: ClockSource::new(STOPPED),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
            lazy: LazyLink::new(),
        });
        let region = Arc::new(Region::io(
            "xosc",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Xosc { regs, region }
    }

    /// The output this oscillator publishes, in hertz.
    #[must_use]
    pub fn source(&self) -> Arc<ClockSource> {
        Arc::clone(&self.regs.source)
    }
}

impl Default for Xosc {
    fn default() -> Xosc {
        Xosc::with_hz(DEFAULT_HZ)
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
            *state = State::POWER_ON;
            state.tick = tick;
            self.republish(&state);
        }
        self.refresh();
    }
}

impl Device for Xosc {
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
            *state = State::POWER_ON;
            state.tick = tick;
            self.regs.republish(&state);
        }
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.ctrl)?;
        w.write_bool(state.enabled)?;
        w.write_u32(state.range)?;
        w.write_bool(state.stable)?;
        w.write_bool(state.badwrite)?;
        w.write_u32(state.dormant)?;
        w.write_u32(state.startup)?;
        w.write_u64(state.startup_left)?;
        w.write_u32(state.count)?;
        w.write_u64(state.tick)
        // The published output is derived.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let state = State {
            ctrl: r.read_u32()? & CTRL_MASK,
            enabled: r.read_bool()?,
            range: r.read_u32()? & 3,
            stable: r.read_bool()?,
            badwrite: r.read_bool()?,
            dormant: r.read_u32()?,
            startup: r.read_u32()? & STARTUP_MASK,
            startup_left: r.read_u64()?,
            count: r.read_u32()? & COUNT_MASK,
            tick: r.read_u64()?,
        };
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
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
        (which == ExportId::CLOCK_TREE)
            .then(|| Export::Opaque(Arc::clone(&self.regs.source) as Arc<_>))
    }

    fn is_lazy(&self) -> bool {
        // The startup delay and `COUNT` both take time, and the guest's poll
        // is what has to see them end.
        true
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // The startup delay and `COUNT` end at events; a catch-up between
        // them republishes the same clock, which changes nothing.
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
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Xosc {}

/// The `rp.xosc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 crystal oscillator: the enable and range codes, a STABLE that follows the \
              startup delay, COUNT, and the rate rp.clocks reads",
    properties: &[PropertySpec {
        name: "hz",
        kind: ValueKind::Uint,
        required: false,
        summary: "the crystal, in Hz (default 12000000); it must be the rate of this object's \
                  clock domain",
    }],
    construct: |props| Ok(Box::new(Xosc::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Xosc::new(props)?)))
}

/// What the validator should know about `rp.xosc`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)
            .port(WAKE_PIN, crate::machine::validate::PortDir::In)
            .prop(PropSchema::new("hz", ValueKind::Uint))
            .region("")
            .region("regs"),
    ]
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn read(dev: &Xosc, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Xosc, offset: u64, value: u32, op: AliasOp) {
        dev.regs
            .write_reg(offset, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &Xosc, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// pico-sdk's `STARTUP_DELAY` for a 12 MHz crystal with the default
    /// `PICO_XOSC_STARTUP_DELAY_MULTIPLIER` of 6, which a Pico 2 keeps.
    const SDK_STARTUP: u32 = ((12_000 + 128) / 256) * 6;

    /// pico-sdk's `xosc_init`, register for register, asserting its wait
    /// loop ends when the startup delay has run and not before.
    pub(crate) fn sdk_xosc_init(dev: &Xosc) {
        write(dev, CTRL, RANGE_BASE, AliasOp::Write);
        write(dev, STARTUP, SDK_STARTUP, AliasOp::Write);
        write(dev, CTRL, ENABLE_ON << 12, AliasOp::Set);
        assert_eq!(read(dev, CTRL), 0x00fa_baa0);
        assert_eq!(read(dev, STATUS) & STATUS_STABLE, 0);
        assert_ne!(read(dev, STATUS) & STATUS_ENABLED, 0);
        let delay = u64::from(SDK_STARTUP) * 256;
        assert_eq!(
            Device::next_event_tick(dev),
            Some(Device::current_tick(dev) + delay)
        );
        tick(dev, delay - 1);
        assert_eq!(read(dev, STATUS) & STATUS_STABLE, 0);
        assert!(dev.source().rate().is_zero());
        tick(dev, 1);
        assert_ne!(
            read(dev, STATUS) & STATUS_STABLE,
            0,
            "`xosc_init` spins on STATUS.STABLE"
        );
        assert_eq!(Device::next_event_tick(dev), None);
    }

    #[test]
    fn the_sdk_sequence_becomes_stable_after_the_startup_delay() {
        let xosc = Xosc::default();
        assert_eq!(read(&xosc, STATUS), 0);
        sdk_xosc_init(&xosc);
        assert_eq!(xosc.source().rate(), Rational::integer(12_000_000));
        // `xosc_disable`: rewrite the enable field, wait for STABLE to go.
        let ctrl = (read(&xosc, CTRL) & 0xfff) | (ENABLE_OFF << 12);
        write(&xosc, CTRL, ctrl, AliasOp::Write);
        assert_eq!(read(&xosc, STATUS) & (STATUS_STABLE | STATUS_ENABLED), 0);
        assert!(xosc.source().rate().is_zero());
    }

    /// The boot ROM's USB path (NOTES-bootrom §8): `XOSC.CTRL = 0xfab000`
    /// with `STARTUP` never written, then poll `STABLE`.
    pub(crate) fn boot_rom_xosc_enable(dev: &Xosc) {
        write(dev, CTRL, 0x00fa_b000, AliasOp::Write);
        assert_eq!(read(dev, STATUS) & STATUS_STABLE, 0);
        tick(dev, 1);
        assert_ne!(read(dev, STATUS) & STATUS_STABLE, 0);
    }

    /// pico-sdk's `xosc_dormant`: write `"coma"`, then spin on `STABLE`.
    #[test]
    fn dormant_stops_the_crystal_until_wake_and_then_it_starts_up_again() {
        use crate::core::wire::Level;

        let xosc = Xosc::default();
        sdk_xosc_init(&xosc);
        let id = crate::core::wire::WireId::new(7);
        let wake = Device::sink(&xosc, WAKE_PIN, &[id]).expect("the wake input");

        write(&xosc, DORMANT, DORMANT_COMA, AliasOp::Write);
        assert_eq!(read(&xosc, DORMANT), DORMANT_COMA);
        assert_eq!(read(&xosc, STATUS) & STATUS_STABLE, 0);
        assert!(xosc.source().rate().is_zero());
        assert!(xosc.source().dormant());
        // For as long as nothing wakes it.
        tick(&xosc, 10_000_000);
        assert_eq!(read(&xosc, STATUS) & STATUS_STABLE, 0);

        // A wake restarts it as enabling does: stable after `STARTUP`.
        wake.sink.set_level(id, wake.line, Level::High);
        assert_eq!(read(&xosc, DORMANT), DORMANT_WAKE);
        assert_eq!(read(&xosc, STATUS) & STATUS_STABLE, 0, "not yet");
        assert!(xosc.source().dormant(), "nor is there a clock yet");
        let startup = u64::from(read(&xosc, STARTUP) & STARTUP_DELAY) * 256;
        tick(&xosc, startup - 1);
        assert_eq!(read(&xosc, STATUS) & STATUS_STABLE, 0, "one cycle short");
        tick(&xosc, 1);
        assert_ne!(read(&xosc, STATUS) & STATUS_STABLE, 0);
        assert_eq!(xosc.source().rate(), Rational::integer(12_000_000));
        assert!(!xosc.source().dormant());

        // With the wake source still asserted — a level interrupt — the
        // crystal goes straight into its restart: the register never reads
        // dormant, and the clock is back a start-up later.
        write(&xosc, DORMANT, DORMANT_COMA, AliasOp::Write);
        assert_eq!(read(&xosc, DORMANT), DORMANT_WAKE);
        tick(&xosc, startup);
        assert_ne!(read(&xosc, STATUS) & STATUS_STABLE, 0);
        assert!(!xosc.source().dormant());

        // And once it is released, dormant is dormant again.
        wake.sink.set_level(id, wake.line, Level::Low);
        write(&xosc, DORMANT, DORMANT_COMA, AliasOp::Write);
        assert!(xosc.source().dormant());
    }

    #[test]
    fn the_boot_rom_enable_with_no_startup_written_is_stable_a_cycle_later() {
        let xosc = Xosc::default();
        boot_rom_xosc_enable(&xosc);
        assert_eq!(xosc.source().rate(), Rational::integer(12_000_000));
    }

    #[test]
    fn an_invalid_code_keeps_the_setting_and_flags_a_bad_write() {
        let xosc = Xosc::default();
        write(&xosc, CTRL, (ENABLE_ON << 12) | (RANGE_BASE + 2), AliasOp::Write);
        assert_eq!(read(&xosc, STATUS), STATUS_ENABLED | 2);
        write(&xosc, CTRL, 0x0012_3456, AliasOp::Write);
        assert_eq!(read(&xosc, CTRL), 0x0012_3456);
        assert_eq!(read(&xosc, STATUS), STATUS_ENABLED | STATUS_BADWRITE | 2);
        // Write-one-to-clear, as `hw_clear_bits` would do it and as a plain
        // write would.
        write(&xosc, STATUS, STATUS_BADWRITE, AliasOp::Clear);
        assert_eq!(read(&xosc, STATUS), STATUS_ENABLED | 2);
        write(&xosc, DORMANT, 0x1234, AliasOp::Write);
        assert_eq!(read(&xosc, DORMANT), DORMANT_WAKE);
        write(&xosc, STATUS, STATUS_BADWRITE, AliasOp::Write);
        assert_eq!(read(&xosc, STATUS), STATUS_ENABLED | 2);
        write(&xosc, DORMANT, DORMANT_COMA, AliasOp::Write);
        assert_eq!(read(&xosc, DORMANT), DORMANT_COMA);
    }

    #[test]
    fn count_reads_one_until_it_has_run_down() {
        let xosc = Xosc::default();
        sdk_xosc_init(&xosc);
        write(&xosc, COUNT, 100, AliasOp::Write);
        tick(&xosc, 99);
        assert_eq!(read(&xosc, COUNT), 1);
        tick(&xosc, 1);
        assert_eq!(read(&xosc, COUNT), 0);
        // Fewer than four is four.
        write(&xosc, COUNT, 1, AliasOp::Write);
        tick(&xosc, 3);
        assert_eq!(read(&xosc, COUNT), 1);
        tick(&xosc, 1);
        assert_eq!(read(&xosc, COUNT), 0);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Xosc::default();
        write(&saved, CTRL, RANGE_BASE + 1, AliasOp::Write);
        write(&saved, STARTUP, 47, AliasOp::Write);
        write(&saved, CTRL, ENABLE_ON << 12, AliasOp::Set);
        write(&saved, COUNT, 0x4000, AliasOp::Write);
        tick(&saved, 1000);
        let restored = Xosc::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        assert_eq!(
            Device::next_event_tick(&saved),
            Device::next_event_tick(&restored)
        );
        // Both finish starting up at the same tick.
        tick(&restored, 47 * 256 - 1000);
        assert_ne!(read(&restored, STATUS) & STATUS_STABLE, 0);
        assert_eq!(restored.source().rate(), Rational::integer(12_000_000));
    }

    #[test]
    fn a_reset_restores_power_on_values_and_keeps_the_tick() {
        let xosc = Xosc::default();
        sdk_xosc_init(&xosc);
        let tick = Device::current_tick(&xosc);
        Device::reset(&xosc, ResetKind::Cold);
        let state = *xosc.regs.state.lock();
        assert_eq!(
            state,
            State {
                tick,
                ..State::POWER_ON
            }
        );
        assert!(xosc.source().rate().is_zero());
    }

    #[test]
    fn a_debug_read_changes_nothing() {
        let xosc = Xosc::default();
        sdk_xosc_init(&xosc);
        let before = *xosc.regs.state.lock();
        for offset in [CTRL, STATUS, DORMANT, STARTUP, COUNT] {
            xosc.regs.read_reg(offset, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(before, *xosc.regs.state.lock());
    }
}
