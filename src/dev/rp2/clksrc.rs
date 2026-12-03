//! How the RP2350's clock blocks tell each other what they are producing.
//!
//! Four blocks make the clock tree: `XOSC` and `ROSC` oscillate, the two PLLs
//! multiply the crystal, and `CLOCKS` muxes and divides all of them into
//! `clk_ref`, `clk_sys` and the rest. The muxes are in one block and the
//! numbers they need are in three others, so each producer publishes a
//! [`ClockSource`] as its [`ExportId::CLOCK_TREE`](crate::core::device::ExportId::CLOCK_TREE)
//! and `rp.clocks` is given the producers' names in the machine file and
//! takes the handles at bind time.
//!
//! A source is **wiring plus derived state**: the figure in it is recomputed
//! from the producer's registers on every write, reset and snapshot load, and
//! is never serialized.
//!
//! # What the figure means
//!
//! | Publisher | [`ClockSource::rate`] is |
//! | --- | --- |
//! | `rp.xosc`, `rp.rosc` | the output frequency in hertz, zero while stopped |
//! | `rp.pll` | the output as a **multiple of the PLL's reference input**, zero while it has no output |
//!
//! A PLL does not know what crystal it is fed from, and does not need to:
//! `FBDIV / (REFDIV × POSTDIV1 × POSTDIV2)` is the whole of what it
//! contributes. `rp.clocks` multiplies it by the crystal's rate, which is
//! what makes a PLL's output stop when the crystal does.
//!
//! # Locking
//!
//! [`ClockSource::publish`] takes the source's own leaf lock, releases it and
//! then calls the listener, so a producer must call it with **no lock of its
//! own held**: the listener is `rp.clocks`, which takes its state lock to
//! recompute the tree.

use alloc::format;
use alloc::string::ToString;
use alloc::sync::{Arc, Weak};
use core::fmt;

use crate::core::clock::Rational;
use crate::core::error::{Error, Result};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::wire::{Level, WireSource};

/// Told when a [`ClockSource`] it listens to changes.
pub trait SourceListener: Send + Sync {
    /// A source's figure moved. Called with no lock held.
    fn source_changed(&self);
}

/// One producer's current output, shared between it and `rp.clocks`.
pub struct ClockSource {
    rate: Mutex<Rational>,
    /// Stopped by the producer's `DORMANT` register.
    dormant: AtomicBool,
    listener: Mutex<Option<Weak<dyn SourceListener>>>,
}

impl fmt::Debug for ClockSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ClockSource")
            .field("rate", &self.rate())
            .finish_non_exhaustive()
    }
}

impl ClockSource {
    /// A source producing `rate`.
    #[must_use]
    pub fn new(rate: Rational) -> Arc<ClockSource> {
        Arc::new(ClockSource {
            rate: Mutex::with_rank(LockRank::LEAF, rate),
            dormant: AtomicBool::new(false),
            listener: Mutex::with_rank(LockRank::LEAF, None),
        })
    }

    /// The published figure: hertz for an oscillator, a multiplier for a PLL.
    /// Zero while the producer has no output.
    #[must_use]
    pub fn rate(&self) -> Rational {
        *self.rate.lock()
    }

    /// Replace the figure and tell the listener if it moved.
    ///
    /// The producer calls this with none of its own locks held.
    pub fn publish(&self, rate: Rational) {
        {
            let mut held = self.rate.lock();
            if *held == rate {
                return;
            }
            *held = rate;
        }
        let listener = self.listener.lock().clone();
        if let Some(listener) = listener.and_then(|l| l.upgrade()) {
            listener.source_changed();
        }
    }

    /// Say whether the producer is an oscillator stopped by its `DORMANT`
    /// register (or starting up again after it), and tell the listener if
    /// that changed. A dormant source's
    /// rate is zero; what this adds is *why*, which is what tells a chip in
    /// the DORMANT state from one whose firmware selected a clock it had
    /// not started.
    pub fn set_dormant(&self, dormant: bool) {
        if self.dormant.swap(dormant, Ordering::Relaxed) == dormant {
            return;
        }
        let listener = self.listener.lock().clone();
        if let Some(listener) = listener.and_then(|l| l.upgrade()) {
            listener.source_changed();
        }
    }

    /// Whether the producer is dormant.
    #[must_use]
    pub fn dormant(&self) -> bool {
        self.dormant.load(Ordering::Relaxed)
    }

    /// Name who is told about a change. One listener: the last call wins.
    pub fn listen(&self, listener: Weak<dyn SourceListener>) {
        *self.listener.lock() = Some(listener);
    }
}

/// The zero rate: a stopped source.
pub(crate) const STOPPED: Rational = Rational::integer(0);

/// `num / den` as a rate, or stopped if it cannot be formed.
pub(crate) fn ratio(num: u64, den: u64) -> Rational {
    Rational::new(num, den).unwrap_or(STOPPED)
}

/// The `irq` output every one of these blocks names its interrupt.
pub const IRQ_PIN: &str = "irq";

/// A block's `irq` output: the wire once a board connects it, and the one
/// way to drive it. Wiring, never serialized.
pub(crate) struct IrqOut(Mutex<Option<WireSource>>);

impl fmt::Debug for IrqOut {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("IrqOut")
    }
}

impl IrqOut {
    pub(crate) fn new() -> IrqOut {
        IrqOut(Mutex::with_rank(LockRank::WIRE, None))
    }

    /// [`Device::connect`](crate::core::device::Device::connect) for a block
    /// whose only output is `irq`.
    pub(crate) fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("this block drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.0.lock() = Some(source);
        Ok(())
    }

    /// Drive the line. Called with **no lock held**.
    pub(crate) fn drive(&self, asserted: bool) {
        let source = self.0.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(asserted));
        }
    }
}

#[cfg(test)]
pub(crate) mod testing {
    //! A probe on an `irq` output, for the blocks' tests.

    use alloc::sync::Arc;

    use crate::core::device::Device;
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink, WireSource};

    #[derive(Debug, Default)]
    pub(crate) struct Probe {
        high: AtomicU32,
    }

    impl Probe {
        pub(crate) fn is_high(&self) -> bool {
            self.high.load(Ordering::Relaxed) != 0
        }
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.high
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    pub(crate) fn watch_irq(dev: &dyn Device) -> (Arc<Wire>, Arc<Probe>) {
        watch(dev, super::IRQ_PIN)
    }

    /// A probe on any output of `dev`.
    pub(crate) fn watch(dev: &dyn Device, port: &str) -> (Arc<Wire>, Arc<Probe>) {
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let sink = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(port, WireSource::new(Arc::clone(&wire), id))
            .unwrap();
        (wire, sink)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::{AtomicU32, Ordering};

    #[derive(Default)]
    struct Count(AtomicU32);

    impl SourceListener for Count {
        fn source_changed(&self) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn a_listener_hears_a_change_and_not_a_repeat() {
        let source = ClockSource::new(STOPPED);
        let count = Arc::new(Count::default());
        let weak: Weak<dyn SourceListener> = Arc::downgrade(&count) as Weak<dyn SourceListener>;
        source.listen(weak);
        source.publish(Rational::integer(12_000_000));
        source.publish(Rational::integer(12_000_000));
        assert_eq!(count.0.load(Ordering::Relaxed), 1);
        assert_eq!(source.rate(), Rational::integer(12_000_000));
        source.publish(STOPPED);
        assert_eq!(count.0.load(Ordering::Relaxed), 2);
    }
}
