//! The reset input: how a `RESETS.RESET` bit reaches the block it names.
//!
//! [`rp.resets`](super::resets) drives one level output per bit of `RESET`.
//! This module is the other end of that wire — the `reset` input pin a
//! resettable block grows, the "held in reset" flag behind it, and the one
//! rule for what an access to a held block does.
//!
//! ```text
//! wire resets.uart1 -> uart1.reset
//! ```
//!
//! # What the line does
//!
//! `reset` is a level, not a pulse (datasheet §7.5: "components are held in
//! reset at power-up. To use the component, software must deassert the
//! reset").
//!
//! | | |
//! | --- | --- |
//! | the rising edge | the block's registers return to their reset values, through [`Resettable::line_reset`] |
//! | while it is high | a read returns zero and a write is dropped — neither faults |
//! | the falling edge | nothing: the block is where the rising edge left it, and now it answers |
//!
//! The middle row is the model's choice of the conservative documented
//! behaviour. The datasheet's RESETS chapter does not say what the bus sees
//! of a block held in reset; erratum RP2350-E23 does, for one of them: "The
//! SYSINFO block is erroneously left in reset when entering BOOTSEL mode, and
//! thus this register is read as zero". The boot ROM writes a block it knows
//! may be in reset and expects no fault (`varm_boot_path.c`, step 11: "If the
//! pads registers are already in reset (e.g. first boot) then this operation
//! should be harmless"). It is also what [`st` peripherals](crate::dev::stm32)
//! do behind `RCC_xxRSTR`. [`Aliased`](super::alias::Aliased) applies it for
//! every block that says it is held
//! ([`RegBlock::held_in_reset`](super::alias::RegBlock::held_in_reset)), so a
//! block's own register code never sees the access.
//!
//! # What the line does not reset
//!
//! Only the block. Each class's module documentation lists what it spares,
//! and the rule they share is that the line reaches *register* state and
//! nothing that belongs to something else: a wire's level as another device
//! drives it, a host attachment (a UART's character port, a bus binding), the
//! pins' external levels, and the device's cursor in its clock domain — which
//! is this model's bookkeeping, not the chip's.
//!
//! # An unwired pin is a block out of reset
//!
//! A board that drew the wire has said the line is the reset controller's to
//! give; a board that drew none does not model one, and its blocks answer
//! from the first access. So [`ResetInput::held`] is *false* until a wire
//! exists — every machine and test written before this module is unchanged —
//! and *true* from the moment one is drawn, because every bit of `RESET`
//! resets to one.
//!
//! # Why the level is not in any snapshot
//!
//! It is a level a sibling drives, and `RESETS.RESET` — which *is* saved —
//! says what it is. A restored machine delivers every wire's level again
//! once all devices, the clocks and the scheduler are back
//! (`Machine::load_with`), so the flag agrees with `RESET` before anything
//! runs, whichever order the chunks loaded in. A rising edge delivered then
//! resets a block that was already held when the snapshot was taken, which
//! changes nothing; a falling edge does nothing at all. `rp.resets`
//! deliberately does not drive its pins from its own `load`, so no block is
//! reset half-way through a restore. Keeping the flag out of the chunks also
//! means adopting the pin moves no class's snapshot encoding.

use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::device::SinkPin;
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink};
use crate::machine::validate::{ClassSchema, PortDir};

/// The name of the reset input.
pub const RESET_PIN: &str = "reset";

/// A block's reset input: the level `rp.resets` last drove.
#[derive(Debug)]
pub struct ResetInput {
    /// Whether the line is high: the block is held in reset.
    held: AtomicBool,
    /// The pins built for this input; a net holds its sinks weakly.
    pins: Mutex<Vec<Arc<ResetPin>>>,
}

impl Default for ResetInput {
    fn default() -> ResetInput {
        ResetInput::new()
    }
}

impl ResetInput {
    /// An input nothing drives: not held.
    #[must_use]
    pub fn new() -> ResetInput {
        ResetInput {
            held: AtomicBool::new(false),
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// Whether the block is held in reset: a wire exists and is high.
    #[must_use]
    #[inline]
    pub fn held(&self) -> bool {
        self.held.load(Ordering::Relaxed)
    }
}

/// A block with a reset line.
///
/// Implemented on the shared inner struct, the one behind the `Arc` the
/// device's region holds. Every method is called with **no lock held**.
pub trait Resettable: Send + Sync {
    /// The input this block keeps.
    fn reset_input(&self) -> &ResetInput;

    /// The line is about to move: a block whose *advance* depends on the
    /// level (a counter that stands still while held) catches up under the
    /// old one. The default does nothing.
    fn before_reset_change(&self) {}

    /// The line went high: put the registers back to their reset values and
    /// drop every output they drive. [`ResetInput::held`] is already true.
    fn line_reset(&self);

    /// The line went low. [`ResetInput::held`] is already false. The default
    /// does nothing: the block is as [`Resettable::line_reset`] left it.
    fn line_released(&self) {}
}

/// Drive `owner`'s reset input to `high`, as a wire would — the route a test
/// with no `rp.resets` takes.
pub fn drive(owner: &dyn Resettable, high: bool) {
    let input = owner.reset_input();
    if input.held.load(Ordering::Relaxed) == high {
        return;
    }
    owner.before_reset_change();
    input.held.store(high, Ordering::Relaxed);
    if high {
        owner.line_reset();
    } else {
        owner.line_released();
    }
}

/// The `reset` input, as something a wire can drive.
///
/// Holds its device weakly: the device owns the pin through its
/// [`ResetInput`].
#[derive(Debug)]
pub struct ResetPin {
    owner: Weak<dyn Resettable>,
    inputs: FanIn,
}

impl WireSink for ResetPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if let Some(owner) = self.owner.upgrade() {
            drive(&*owner, high);
        }
    }
}

/// The sink for `reset`, or `None` for any other port name.
///
/// A device's [`Device::sink`](crate::core::device::Device::sink) offers this
/// first and falls through to its own pins.
#[must_use]
pub fn sink<T>(owner: &Arc<T>, port: &str, sources: &[WireId]) -> Option<SinkPin>
where
    T: Resettable + 'static,
{
    if port != RESET_PIN {
        return None;
    }
    // Drawing the wire is the assertion that a reset controller owns this
    // line, and every bit of `RESETS.RESET` resets to one.
    drive(&**owner, true);
    let pin = Arc::new(ResetPin {
        owner: Arc::downgrade(owner) as Weak<dyn Resettable>,
        inputs: FanIn::new(sources),
    });
    owner.reset_input().pins.lock().push(Arc::clone(&pin));
    Some(SinkPin { sink: pin, line: 0 })
}

/// Declare the `reset` input on a class schema.
#[must_use]
pub fn port(schema: ClassSchema) -> ClassSchema {
    schema.port(RESET_PIN, PortDir::In)
}

/// What the tests of this family pulse a block's reset with.
#[cfg(test)]
pub(crate) mod testkit {
    use super::*;
    use crate::core::device::Device;
    use crate::core::space::{MemAttrs, MemOps, RegionKind};

    /// The device's register block as the bus reaches it, held-in-reset rule
    /// included.
    fn bus(dev: &dyn Device) -> Arc<dyn MemOps> {
        let region = dev.region("").expect("a register region");
        match region.kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            _ => unreachable!("a register block is an I/O region"),
        }
    }

    /// A bus read of the word at `offset`.
    pub(crate) fn rd(dev: &dyn Device, offset: u64) -> u32 {
        let mut word = [0u8; 4];
        bus(dev)
            .read(offset, &mut word, MemAttrs::DEFAULT)
            .expect("a word read is legal");
        u32::from_le_bytes(word)
    }

    /// A bus write of the word at `offset`.
    pub(crate) fn wr(dev: &dyn Device, offset: u64, value: u32) {
        bus(dev)
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
    }

    /// Every register of `dev` reads what the same register of `fresh` — a
    /// device of the same class that has done nothing — reads. Debug reads,
    /// so nothing is popped or latched by the comparison.
    pub(crate) fn assert_reset_registers(dev: &dyn Device, fresh: &dyn Device) {
        let (a, b) = (bus(dev), bus(fresh));
        for offset in (0..crate::dev::rp2::alias::ALIAS_BYTES).step_by(4) {
            let (mut x, mut y) = ([0u8; 4], [0u8; 4]);
            a.read(offset, &mut x, MemAttrs::DEBUG)
                .expect("a debug read");
            b.read(offset, &mut y, MemAttrs::DEBUG)
                .expect("a debug read");
            assert_eq!(
                u32::from_le_bytes(x),
                u32::from_le_bytes(y),
                "register {offset:#x} is not at its reset value"
            );
        }
    }

    /// Draw a `reset` wire into `dev` and return the pin with the id that
    /// drives it. The block is held from here on.
    pub(crate) fn wire(dev: &dyn Device) -> (SinkPin, WireId) {
        let id = WireId::new(0x5e7);
        let pin = dev
            .sink(RESET_PIN, &[id])
            .expect("the class has a `reset` input");
        (pin, id)
    }

    /// Set the line.
    pub(crate) fn set(pin: &(SinkPin, WireId), high: bool) {
        pin.0
            .sink
            .set_level(pin.1, pin.0.line, Level::from_bool(high));
    }

    /// Draw the wire and release it: a block out of reset, with a line.
    pub(crate) fn released(dev: &dyn Device) -> (SinkPin, WireId) {
        let pin = wire(dev);
        set(&pin, false);
        pin
    }

    /// Assert and release the line: what `reset_block` then
    /// `unreset_block_wait` do.
    pub(crate) fn pulse(pin: &(SinkPin, WireId)) {
        set(pin, true);
        set(pin, false);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::AtomicU32;

    #[derive(Debug, Default)]
    struct Toy {
        input: ResetInput,
        before: AtomicU32,
        resets: AtomicU32,
        releases: AtomicU32,
    }

    impl Resettable for Toy {
        fn reset_input(&self) -> &ResetInput {
            &self.input
        }
        fn before_reset_change(&self) {
            self.before.fetch_add(1, Ordering::Relaxed);
        }
        fn line_reset(&self) {
            assert!(self.input.held(), "the flag is set before the reset");
            self.resets.fetch_add(1, Ordering::Relaxed);
        }
        fn line_released(&self) {
            assert!(!self.input.held());
            self.releases.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn an_unwired_input_is_out_of_reset_and_a_drawn_wire_starts_held() {
        let toy = Arc::new(Toy::default());
        assert!(!toy.input.held());
        assert!(sink(&toy, "enable", &[]).is_none());

        let id = WireId::new(7);
        let pin = sink(&toy, RESET_PIN, &[id]).expect("reset");
        assert!(toy.input.held(), "every RESET bit resets to one");
        assert_eq!(toy.resets.load(Ordering::Relaxed), 1);

        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(toy.resets.load(Ordering::Relaxed), 1, "no edge, no call");
        pin.sink.set_level(id, pin.line, Level::Low);
        assert!(!toy.input.held());
        assert_eq!(toy.releases.load(Ordering::Relaxed), 1);
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(toy.resets.load(Ordering::Relaxed), 2);
        assert_eq!(toy.before.load(Ordering::Relaxed), 3, "once per edge");
    }

    #[test]
    fn a_pin_does_not_keep_its_device_alive() {
        let toy = Arc::new(Toy::default());
        let weak = Arc::downgrade(&toy);
        let _ = sink(&toy, RESET_PIN, &[WireId::new(1)]);
        drop(toy);
        assert!(weak.upgrade().is_none(), "the pair is not a cycle");
    }
}
