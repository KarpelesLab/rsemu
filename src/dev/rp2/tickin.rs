//! The tick input: how a TICKS generator's `ENABLE` reaches its consumer.
//!
//! An RP2350 tick is "similar to a clock, although it does not drive the clock
//! input of any register" (datasheet §8.5.1): a periodic strobe that
//! [`rp.ticks`](super::ticks) makes by dividing `clk_ref`, and that a system
//! timer or the watchdog counts. Two things can happen to it, and the
//! framework has a different seam for each:
//!
//! | | |
//! | --- | --- |
//! | its **rate** changes (`CYCLES`) | `rp.ticks` re-rates the consumer's clock domain through [`ClockControl`](crate::core::clock::ClockControl) |
//! | it **stops** (`ENABLE` = 0) | re-rating does not gate (`docs/techniques/clock-control.md`) and no device can reach `ClockForest::set_gated`, so the generator drives a wire and the consumer counts only while it is high |
//!
//! This module is the consumer's end of that wire: an `enable` input pin and
//! the level behind it.
//!
//! ```text
//! wire ticks.timer0 -> timer0.enable
//! ```
//!
//! # An unwired pin is a running tick
//!
//! The rule [`st` peripherals](crate::dev::stm32) follow for their clock
//! gates, for the same reason: a board that drew the wire has said the tick is
//! the TICKS block's to give, and a board that drew none does not model one.
//! So [`TickInput::running`] answers *true* until a wire exists.
//!
//! # The level changes between two ticks
//!
//! A consumer is lazily advanced, so when the level moves it may be standing
//! some ticks behind. [`Ticked::before_tick_change`] is where it catches up
//! under the old level, and [`Ticked::after_tick_change`] where it republishes
//! its next event under the new one.
//!
//! The level is in the consumer's snapshot, so a restored timer does not
//! depend on `rp.ticks` having been loaded first.

use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::device::SinkPin;
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink};

/// The name of the tick-enable input.
pub const ENABLE_PIN: &str = "enable";

/// A consumer's tick input: whether a wire exists, and its level.
#[derive(Debug)]
pub struct TickInput {
    /// Whether a board drew the wire. Topology, not state.
    wired: AtomicBool,
    /// The level the generator last drove.
    high: AtomicBool,
    /// The pins built for this input; a net holds its sinks weakly.
    pins: Mutex<Vec<Arc<TickPin>>>,
}

impl Default for TickInput {
    fn default() -> TickInput {
        TickInput::new()
    }
}

impl TickInput {
    /// An input nothing drives: running.
    #[must_use]
    pub fn new() -> TickInput {
        TickInput {
            wired: AtomicBool::new(false),
            high: AtomicBool::new(false),
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// Whether the tick is arriving: the wire is high, or there is no wire.
    #[must_use]
    #[inline]
    pub fn running(&self) -> bool {
        !self.wired.load(Ordering::Relaxed) || self.high.load(Ordering::Relaxed)
    }

    /// The stored level, for a snapshot.
    #[must_use]
    pub fn level(&self) -> bool {
        self.high.load(Ordering::Relaxed)
    }

    /// Put back a level a snapshot held. Does not make the pin wired.
    pub fn restore(&self, high: bool) {
        self.high.store(high, Ordering::Relaxed);
    }
}

/// A device that counts a tick.
///
/// Implemented on the shared inner struct, the one behind the `Arc` the
/// device's region holds.
pub trait Ticked: Send + Sync {
    /// The input this device keeps.
    fn tick_input(&self) -> &TickInput;

    /// The level is about to change: catch up under the old one. Called with
    /// no lock held.
    fn before_tick_change(&self);

    /// The level has changed: republish the next event. Called with no lock
    /// held.
    fn after_tick_change(&self);
}

/// Drive `owner`'s tick input to `high`, as a wire would.
///
/// Driving it at all is what makes the pin load-bearing, so a test with no
/// `rp.ticks` calls this.
pub fn drive(owner: &dyn Ticked, high: bool) {
    let input = owner.tick_input();
    if input.wired.load(Ordering::Relaxed) && input.high.load(Ordering::Relaxed) == high {
        return;
    }
    // Catch up first: an input nobody had driven was running until now.
    owner.before_tick_change();
    input.wired.store(true, Ordering::Relaxed);
    input.high.store(high, Ordering::Relaxed);
    owner.after_tick_change();
}

/// The `enable` input, as something a wire can drive.
///
/// Holds its device weakly: the device owns the pin through its
/// [`TickInput`].
#[derive(Debug)]
pub struct TickPin {
    owner: Weak<dyn Ticked>,
    inputs: FanIn,
}

impl WireSink for TickPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if let Some(owner) = self.owner.upgrade() {
            drive(&*owner, high);
        }
    }
}

/// The sink for `enable`, or `None` for any other port name.
#[must_use]
pub fn sink<T>(owner: &Arc<T>, port: &str, sources: &[WireId]) -> Option<SinkPin>
where
    T: Ticked + 'static,
{
    if port != ENABLE_PIN {
        return None;
    }
    // Drawing the wire is the assertion that a generator owns this tick, and
    // a generator's `ENABLE` resets low.
    drive(&**owner, false);
    let pin = Arc::new(TickPin {
        owner: Arc::downgrade(owner) as Weak<dyn Ticked>,
        inputs: FanIn::new(sources),
    });
    owner.tick_input().pins.lock().push(Arc::clone(&pin));
    Some(SinkPin { sink: pin, line: 0 })
}

/// What the tests of this family watch an output pin with.
#[cfg(test)]
pub(crate) mod probe {
    use super::*;
    use crate::core::device::Device;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireIdAllocator, WireSource};

    /// Records a line's level and counts its rising edges.
    #[derive(Debug, Default)]
    pub(crate) struct Probe {
        high: AtomicBool,
        rises: AtomicU32,
    }

    impl Probe {
        pub(crate) fn is_high(&self) -> bool {
            self.high.load(Ordering::Relaxed)
        }

        pub(crate) fn rises(&self) -> u32 {
            self.rises.load(Ordering::Relaxed)
        }
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            if !self.high.swap(level.is_high(), Ordering::Relaxed) && level.is_high() {
                self.rises.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    /// Connect a probe to output `port` of `dev`. Keep the wire alive.
    pub(crate) fn watch(dev: &dyn Device, port: &str) -> (Arc<Wire>, Arc<Probe>) {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let sink = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(port, WireSource::new(Arc::clone(&wire), id))
            .expect("the port exists");
        (wire, sink)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::AtomicU32;

    #[derive(Debug, Default)]
    struct Toy {
        input: TickInput,
        before: AtomicU32,
        after: AtomicU32,
    }

    impl Ticked for Toy {
        fn tick_input(&self) -> &TickInput {
            &self.input
        }
        fn before_tick_change(&self) {
            self.before.fetch_add(1, Ordering::Relaxed);
        }
        fn after_tick_change(&self) {
            self.after.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn an_unwired_input_runs_and_a_wired_one_follows_the_wire() {
        let toy = Arc::new(Toy::default());
        assert!(toy.input.running());
        assert!(sink(&toy, "clock", &[]).is_none());

        let ids = crate::core::wire::WireIdAllocator::new();
        let id = ids.alloc();
        let pin = sink(&toy, ENABLE_PIN, &[id]).expect("enable");
        assert!(!toy.input.running(), "a drawn wire starts low");
        assert_eq!(toy.before.load(Ordering::Relaxed), 1);

        pin.sink.set_level(id, pin.line, Level::High);
        assert!(toy.input.running());
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(toy.after.load(Ordering::Relaxed), 2, "no edge, no call");
        pin.sink.set_level(id, pin.line, Level::Low);
        assert!(!toy.input.running());
        assert_eq!(toy.before.load(Ordering::Relaxed), 3);
    }
}
