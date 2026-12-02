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
//! # The level is in the block's snapshot
//!
//! `held` is the last level this input saw, and the input acts on *edges*:
//! that makes it state of the block, like the `last` of any edge detector,
//! and every class with the pin writes it first in its chunk
//! ([`ResetInput::save`]) and reads it back before anything else
//! ([`ResetInput::load`]).
//!
//! It was not always. The level is also derivable — `RESETS.RESET` is saved,
//! and a restored machine delivers every wire's level again once all devices
//! are back (`Machine::load_with`) — and for a while the flag was left to
//! that delivery, on the argument that an edge delivered then "changes
//! nothing". It does. A machine that has been running and is rewound to a
//! snapshot in which a block was still held sees its line *rise* at the end
//! of the load, and [`Resettable::line_reset`] then resets a block whose
//! saved state had just been restored: a PIO block's dividers restart at the
//! tick of the reset, so the restored block's were re-phased to the instant
//! of the *load*, and the machine's state hash was no longer the saved one.
//! Nor could `load` itself rely on the flag — a timer decides whether it is
//! counting from it — because the delivery comes after every `load` has run.
//! With the flag restored by the block, the delivery finds the level it
//! already has and [`drive`] does nothing.

use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::core::device::SinkPin;
use crate::core::error::Result;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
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

    /// Write the level to the owning block's snapshot chunk.
    ///
    /// # Errors
    ///
    /// Whatever the writer reports.
    pub fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_bool(self.held())
    }

    /// Take the level from the owning block's snapshot chunk — **silently**:
    /// no [`Resettable`] method runs, because the block's state is the
    /// chunk's and not something an edge should now change. Called before
    /// the block restores anything that depends on [`ResetInput::held`].
    ///
    /// # Errors
    ///
    /// Whatever the reader reports.
    pub fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.held.store(r.read_bool()?, Ordering::Relaxed);
        Ok(())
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

// ---------------------------------------------------------------------------
// Strobes: the reset tree above `RESETS`
// ---------------------------------------------------------------------------

/// The name of the input a power-on state machine stage restarts a block
/// through.
pub const RESTART_PIN: &str = "restart";

/// A block with pulsed inputs: the lines of the reset tree *above* the
/// `RESETS` controller.
///
/// The watchdog firing, a stage of the power-on state machine restarting
/// ([`rp.psm`](super::psm)), a chip-level reset from POWMAN and a core's
/// `SYSRESETREQ` are all events, not levels: the datasheet's sequencer
/// (§7.4) asserts a stage's reset and releases it again by itself, with no
/// software in between to see the block held. So these inputs are **edge**
/// inputs. A rising edge calls [`Strobed::strobe`] with the number the block
/// gave the pin; nothing happens on the falling edge and nothing is held.
///
/// That also makes them stateless, where [`ResetInput`] is not. A strobe
/// line idles low and is back low before the access that pulsed it returns,
/// so a snapshot never finds one high, the levels a restored machine
/// re-delivers are all low, and a pin that starts out low sees no edge in
/// them — which is the hazard `ResetInput` keeps its level in the snapshot
/// to avoid.
///
/// Implemented on the shared inner struct, the one behind the `Arc` the
/// device's region holds. Called with **no lock of the driver's held**; the
/// block takes its own.
pub trait Strobed: Send + Sync {
    /// Input `which` rose.
    fn strobe(&self, which: u32);

    /// Input `which` fell. Nothing, for an input that is a pulse; a block
    /// with a *level* among these inputs — a wake request, a stopped clock —
    /// acts here and on [`Strobed::strobe`], and asks [`Strobes::high`] for
    /// the level in between. Such a level is its driver's state and is
    /// delivered again after a restore, so the block keeps none of it.
    fn released(&self, _which: u32) {}
}

/// The pins built for a block's strobe inputs; a net holds its sinks weakly,
/// so the block keeps them alive here.
#[derive(Debug)]
pub struct Strobes {
    pins: Mutex<Vec<Arc<StrobePin>>>,
}

impl Default for Strobes {
    fn default() -> Strobes {
        Strobes::new()
    }
}

impl Strobes {
    /// No pins yet.
    #[must_use]
    pub fn new() -> Strobes {
        Strobes {
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// Build input `which` of `owner` as something a wire can drive.
    #[must_use]
    pub fn sink<T>(&self, owner: &Arc<T>, which: u32, sources: &[WireId]) -> SinkPin
    where
        T: Strobed + 'static,
    {
        let pin = Arc::new(StrobePin {
            owner: Arc::downgrade(owner) as Weak<dyn Strobed>,
            which,
            inputs: FanIn::new(sources),
            high: AtomicBool::new(false),
        });
        self.pins.lock().push(Arc::clone(&pin));
        SinkPin { sink: pin, line: 0 }
    }

    /// Whether input `which` is high now: any wire into it.
    #[must_use]
    pub fn high(&self, which: u32) -> bool {
        self.pins
            .lock()
            .iter()
            .any(|pin| pin.which == which && pin.high.load(Ordering::Relaxed))
    }
}

/// One strobe input. Holds its device weakly: the device owns the pin
/// through its [`Strobes`].
#[derive(Debug)]
pub struct StrobePin {
    owner: Weak<dyn Strobed>,
    which: u32,
    inputs: FanIn,
    /// The resolved level last seen, so that only an edge acts.
    high: AtomicBool,
}

impl WireSink for StrobePin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        if self.high.swap(high, Ordering::Relaxed) == high {
            return;
        }
        if let Some(owner) = self.owner.upgrade() {
            if high {
                owner.strobe(self.which);
            } else {
                owner.released(self.which);
            }
        }
    }
}

/// Pulse an output: high, then low. Called with **no lock held**.
pub fn pulse(out: &crate::core::wire::WireSource) {
    out.set(Level::High);
    out.set(Level::Low);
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

    /// Pulse the strobe input `port` of `dev`: high, then low.
    pub(crate) fn strobe(dev: &dyn Device, port: &str) {
        let id = WireId::new(0x57b);
        let pin = dev
            .sink(port, &[id])
            .unwrap_or_else(|| panic!("no `{port}` input"));
        pin.sink.set_level(id, pin.line, Level::High);
        pin.sink.set_level(id, pin.line, Level::Low);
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

    /// One chunk of `dev`'s state, as a machine's snapshot holds it.
    fn chunk(dev: &dyn crate::core::device::Device) -> Vec<u8> {
        use crate::core::state::{MachineShape, StateReader, StateWriter};
        let class = dev.class();
        let mut shape = MachineShape::new();
        shape.add_device("dev", class.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
            dev.save(&mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        reader.load_raw("dev").unwrap().2.to_vec()
    }

    /// Restoring the flag is not an edge, and makes the level the machine
    /// then delivers again not one either.
    #[test]
    fn a_restored_level_is_taken_silently_and_its_redelivery_is_no_edge() {
        use crate::core::state::{MachineShape, StateReader, StateWriter};
        let save = |toy: &Toy| {
            let mut shape = MachineShape::new();
            shape.add_device("toy", "toy").unwrap();
            let mut w = StateWriter::new(shape);
            toy.input
                .save(&mut w.chunk("toy", "toy", 1).unwrap())
                .unwrap();
            w.to_vec().unwrap()
        };
        let load = |toy: &Toy, bytes: &[u8]| {
            let reader = StateReader::new(bytes).unwrap();
            let chunk = reader
                .load("toy", "toy", 1, &crate::core::state::Migrations::new())
                .unwrap();
            toy.input.load(&mut chunk.reader()).unwrap();
        };
        let id = WireId::new(7);
        let calls = |toy: &Toy| {
            (
                toy.before.load(Ordering::Relaxed),
                toy.resets.load(Ordering::Relaxed),
                toy.releases.load(Ordering::Relaxed),
            )
        };

        // Held when saved; released, in the machine that loads it.
        let held = Arc::new(Toy::default());
        let _ = sink(&held, RESET_PIN, &[id]).expect("reset");
        let toy = Arc::new(Toy::default());
        let pin = sink(&toy, RESET_PIN, &[id]).expect("reset");
        pin.sink.set_level(id, pin.line, Level::Low);
        let before = calls(&toy);
        load(&toy, &save(&held));
        assert!(toy.input.held());
        assert_eq!(calls(&toy), before, "the state is the chunk's: no reset");
        // `Machine::load` delivers the saved level to every sink.
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(calls(&toy), before, "and that finds nothing to do");

        // And the other way about.
        let released = Arc::new(Toy::default());
        let other = sink(&released, RESET_PIN, &[id]).expect("reset");
        other.sink.set_level(id, other.line, Level::Low);
        load(&toy, &save(&released));
        assert!(!toy.input.held());
        pin.sink.set_level(id, pin.line, Level::Low);
        assert_eq!(calls(&toy), before);
        // A real edge afterwards is one.
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(toy.resets.load(Ordering::Relaxed), before.1 + 1);
    }

    /// Every class with the pin, as the registry builds it: a block saved
    /// while held restores as held into one that had been released — it
    /// answers nothing, and the level a machine then delivers changes
    /// nothing — and a block saved released restores as released into one
    /// that was held, with its registers.
    ///
    /// Each class has a round-trip test of its own, and each of them loads
    /// into a block standing where the saved one stood: unwired, or released
    /// alike. So none of them could see that the level was not in the chunk
    /// and was left to the wires to say, which a block that restarts
    /// something at its reset then took for a reset at the instant of the
    /// load (`rp.pio`'s dividers).
    #[test]
    fn every_class_with_the_pin_restores_whether_it_is_held() {
        use crate::core::props::Props;
        let mut registry = crate::core::Registry::new();
        crate::dev::rp2::register(&mut registry).unwrap();
        let classes: [(&str, Props); 22] = [
            ("rp.adc", Props::new()),
            ("rp.dma", Props::new()),
            ("rp.i2c", Props::new().with("bus", "i2c")),
            ("rp.pads", Props::new()),
            ("rp.pio", Props::new()),
            ("rp.pll", Props::new()),
            ("rp.pwm", Props::new()),
            ("rp.sha256", Props::new()),
            ("rp.spi", Props::new().with("bus", "spi")),
            ("rp.syscfg", Props::new()),
            ("rp.psm", Props::new()),
            ("rp.accessctrl", Props::new()),
            ("rp.busctrl", Props::new()),
            ("rp.tbman", Props::new()),
            ("rp.glitch-detector", Props::new()),
            ("rp.sysinfo", Props::new()),
            ("rp.timer", Props::new()),
            ("rp.trng", Props::new()),
            ("rp.uart", Props::new()),
            ("rp.usb", Props::new().with("bus", "usb")),
            ("rp.io-bank0", Props::new()),
            ("rp.io-qspi", Props::new()),
        ];
        let mut without = Vec::new();
        for (class, props) in &classes {
            let build = || {
                registry
                    .create(class, props)
                    .unwrap_or_else(|e| panic!("{class}: {e}"))
            };
            if build().sink(RESET_PIN, &[WireId::new(1)]).is_none() {
                without.push(*class);
                continue;
            }

            // Held, into released.
            let held = build();
            let _line = testkit::wire(&*held);
            let restored = build();
            let line = testkit::released(&*restored);
            crate::dev::rp2::round_trip(&*held, &*restored);
            assert_eq!(chunk(&*restored), chunk(&*held), "{class}: as saved");
            // What `Machine::load` does next: the saved level, to every sink.
            testkit::set(&line, true);
            assert_eq!(chunk(&*restored), chunk(&*held), "{class}: no reset");
            for offset in (0..0x40).step_by(4) {
                assert_eq!(testkit::rd(&*restored, offset), 0, "{class}: held");
            }

            // Released, into held.
            let released = build();
            let _line = testkit::released(&*released);
            let restored = build();
            let line = testkit::wire(&*restored);
            crate::dev::rp2::round_trip(&*released, &*restored);
            assert_eq!(chunk(&*restored), chunk(&*released), "{class}: as saved");
            testkit::set(&line, false);
            assert_eq!(chunk(&*restored), chunk(&*released), "{class}");
            testkit::assert_reset_registers(&*restored, &*released);
        }
        // The three that share `sysctl`'s code and have no bit in `RESETS`.
        assert_eq!(without, ["rp.psm", "rp.accessctrl", "rp.glitch-detector"]);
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
