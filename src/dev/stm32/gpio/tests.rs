use super::*;

#[test]
fn a_mode_mask_names_exactly_the_pins_in_that_mode() {
    // `pin_levels` picks sixteen pins' sources with these masks where it
    // used to ask `State::mode` pin by pin; the two have to agree for
    // every `MODER`, so walk a generator over a few thousand of them.
    let mut state = State::reset(&ResetValues::default());
    let mut moder = 0xa800_0000u32;
    for _ in 0..4096 {
        state.moder = moder;
        for mode in 0..4 {
            let want = (0..PINS)
                .filter(|n| state.mode(*n) == mode)
                .fold(0, |mask, n| mask | 1 << n);
            assert_eq!(mode_mask(moder, mode), want, "{moder:#010x} mode {mode}");
        }
        moder = moder.wrapping_mul(0x9e37_79b9).wrapping_add(0x7f4a_7c15);
    }
}
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Pull, Wire, WireIdAllocator};

/// A port with every register at zero — the reset state of `GPIOC`
/// upwards.
fn port() -> Gpio {
    Gpio::with_reset(ResetValues::default())
}

fn peek(gpio: &Gpio, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    gpio.regs
        .read(offset, &mut word, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn peek_debug(gpio: &Gpio, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    gpio.regs
        .read(offset, &mut word, MemAttrs::DEBUG)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn poke(gpio: &Gpio, offset: u64, value: u32) {
    gpio.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// Make pin `n` a push-pull output.
fn as_output(gpio: &Gpio, n: u32) {
    let moder = peek(gpio, 0x00) | (MODE_OUTPUT << (n * 2));
    poke(gpio, 0x00, moder);
}

#[test]
fn bsrr_sets_and_resets_without_a_read_modify_write() {
    let gpio = port();
    as_output(&gpio, 5);
    as_output(&gpio, 7);
    as_output(&gpio, 9);
    // A write of `1 << n` sets pin n...
    poke(&gpio, 0x18, 1 << 5);
    assert_eq!(peek(&gpio, 0x14), 1 << 5, "ODR");
    // ...and `1 << (n + 16)` clears it, leaving every other pin alone.
    poke(&gpio, 0x18, 1 << 7);
    poke(&gpio, 0x18, 1 << (5 + 16));
    assert_eq!(peek(&gpio, 0x14), 1 << 7);
    // "If both BSx and BRx are set, the BSx bit has priority" — RM0090
    // §8.4.7. Reset first, then set, is what produces that.
    poke(&gpio, 0x18, (1 << 9) | (1 << (9 + 16)));
    assert_eq!(peek(&gpio, 0x14), (1 << 7) | (1 << 9));
    // And it reads as zero: "these bits are write-only".
    assert_eq!(peek(&gpio, 0x18), 0);
}

#[test]
fn moder_decides_which_of_the_three_drives_a_pin() {
    let gpio = port();
    // Input: the pin is whatever the outside world has it at, and `ODR`
    // does not reach it.
    poke(&gpio, 0x14, 0xffff);
    gpio.set_external(3, true);
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3, "IDR follows the pad");
    gpio.set_external(3, false);
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 0, "not ODR");

    // Output: `ODR` drives it, and the outside world does not.
    as_output(&gpio, 3);
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3);
    gpio.set_external(3, false);
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3, "the port wins");

    // Alternate function: the peripheral drives it. This is how a USART
    // gets its transmit pin, and why firmware that forgets `MODER` sees
    // nothing come out.
    poke(&gpio, 0x00, MODE_ALTERNATE << (3 * 2));
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 0);
    gpio.set_alternate(3, true);
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3);

    // Analogue drives nothing either.
    poke(&gpio, 0x00, 0b11 << (3 * 2));
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 0);
}

#[test]
fn a_pin_output_reaches_a_wire() {
    #[derive(Debug, Default)]
    struct Probe {
        level: crate::core::sync::AtomicU32,
    }
    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level.store(
                u32::from(level.is_high()),
                crate::core::sync::Ordering::Relaxed,
            );
        }
    }

    let gpio = port();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(&gpio, "p13", WireSource::new(wire, id)).expect("a port drives p13");
    assert!(
        Device::connect(&gpio, "p16", dummy_source()).is_err(),
        "a port is sixteen pins wide"
    );

    let level = || probe.level.load(crate::core::sync::Ordering::Relaxed);
    as_output(&gpio, 13);
    poke(&gpio, 0x18, 1 << 13);
    assert_eq!(level(), 1);
    poke(&gpio, 0x18, 1 << (13 + 16));
    assert_eq!(level(), 0);
}

/// A pin an embedder holds presents that level on its own wire, pull
/// resistor or not.
///
/// The wire is what a board runs to the `SYSCFG` mux ahead of the EXTI.
/// An input with its pull-up on used to present the resistor alone, so a
/// line the outside world pulled low stayed high there while `IDR` read
/// low, and the falling edge an interrupt line exists to make never
/// reached the EXTI.
#[test]
fn a_pin_held_from_outside_overrules_its_pull_on_the_wire() {
    #[derive(Debug, Default)]
    struct Probe {
        level: crate::core::sync::AtomicU32,
    }
    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level.store(
                u32::from(level.is_high()),
                crate::core::sync::Ordering::Relaxed,
            );
        }
    }

    let gpio = port();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(&gpio, "p11", WireSource::new(wire, id)).expect("a port drives p11");
    let level = || probe.level.load(crate::core::sync::Ordering::Relaxed);

    // Input (the reset mode of this fixture), pull-up on pin 11.
    poke(&gpio, 0x00, 0);
    poke(&gpio, 0x0c, 0b01 << (11 * 2));
    assert_eq!(level(), 1, "nobody holds the pin: the resistor has it");

    gpio.set_external(11, false);
    assert_eq!(peek(&gpio, 0x10) & (1 << 11), 0, "IDR reads the hand");
    assert_eq!(level(), 0, "and so does the wire");
    gpio.set_external(11, true);
    assert_eq!(level(), 1);
    gpio.set_external(11, false);
    assert_eq!(level(), 0);

    // The port driving the pin itself still wins.
    as_output(&gpio, 11);
    poke(&gpio, 0x18, 1 << 11);
    assert_eq!(level(), 1, "an output stage overrules the hand");
    // An analogue pin presents nothing.
    poke(&gpio, 0x18, 1 << (11 + 16));
    poke(&gpio, 0x00, 0b11 << (11 * 2));
    gpio.set_external(11, true);
    assert_eq!(level(), 0, "the analogue switch is open");
}

#[test]
fn an_input_pin_reaches_idr_and_survives_the_handover() {
    let gpio = port();
    let src = WireId::new(1);
    let pin = Device::sink(&gpio, "in9", &[src]).expect("in9");
    assert_eq!(pin.line, 9);
    // A net holds its sinks weakly, so the port has to own this one.
    let weak = Arc::downgrade(&pin.sink);
    drop(pin);
    let alive = weak.upgrade().expect("the port still owns the pin");
    alive.set_level(src, 0, Level::High);
    assert_eq!(peek(&gpio, 0x10), 1 << 9);

    let af = Device::sink(&gpio, "af9", &[src]).expect("af9");
    af.sink.set_level(src, 0, Level::High);
    // Still an input pin, so the alternate function is not selected and
    // changes nothing about what `IDR` reads.
    assert_eq!(peek(&gpio, 0x10), 1 << 9);
    assert!(Device::sink(&gpio, "in16", &[src]).is_none());
    assert!(
        Device::sink(&gpio, "p0", &[src]).is_none(),
        "p0 is an output"
    );
}

#[test]
fn the_lock_needs_its_whole_key_sequence() {
    let gpio = port();
    // Two writes and a read is not the sequence, so nothing locks.
    poke(&gpio, 0x1c, LCKK | 0x0001);
    poke(&gpio, 0x1c, 0x0001);
    assert_eq!(peek(&gpio, 0x1c) & LCKK, 0, "not committed yet");
    poke(&gpio, 0x00, 0xffff_ffff);
    assert_eq!(peek(&gpio, 0x00), 0xffff_ffff, "still writable");

    // The whole sequence: set, clear, set, read.
    poke(&gpio, 0x00, 0);
    poke(&gpio, 0x1c, LCKK | 0x0003);
    poke(&gpio, 0x1c, 0x0003);
    poke(&gpio, 0x1c, LCKK | 0x0003);
    assert_eq!(peek(&gpio, 0x1c) & LCKK, LCKK, "committed by the read");

    // Pins 0 and 1 are frozen; everything above them is not.
    poke(&gpio, 0x00, 0xffff_ffff);
    assert_eq!(
        peek(&gpio, 0x00),
        0xffff_fff0,
        "the locked pins kept their MODER bits"
    );
    poke(&gpio, 0x04, 0xffff);
    assert_eq!(peek(&gpio, 0x04), 0xfffc);
    poke(&gpio, 0x20, 0xffff_ffff);
    assert_eq!(peek(&gpio, 0x20), 0xffff_ff00);
    // `ODR` is not a configuration register and is never locked.
    poke(&gpio, 0x14, 0xffff);
    assert_eq!(peek(&gpio, 0x14), 0xffff);

    // "This register is used to lock the configuration of the port bits
    // when a correct write sequence is applied… until the next MCU reset."
    Device::reset(&gpio, ResetKind::Cold);
    poke(&gpio, 0x00, 0xffff_ffff);
    assert_eq!(peek(&gpio, 0x00), 0xffff_ffff);
}

#[test]
fn a_debug_access_changes_nothing() {
    let gpio = port();
    // Invariant 5. `LCKR`'s commit is the port's one read side effect, and
    // a debug read must not perform it.
    poke(&gpio, 0x1c, LCKK | 0x0001);
    poke(&gpio, 0x1c, 0x0001);
    poke(&gpio, 0x1c, LCKK | 0x0001);
    assert_eq!(peek_debug(&gpio, 0x1c) & LCKK, 0, "not committed by a peek");
    assert_eq!(peek(&gpio, 0x1c) & LCKK, LCKK, "committed by a real read");

    // A debug write to `BSRR` would move a pin and one to `LCKR` would
    // advance the sequence, so it is refused rather than guessed at.
    let gpio = port();
    assert_eq!(
        gpio.regs.write(0x18, &1u32.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert_eq!(peek(&gpio, 0x14), 0);
}

#[test]
fn a_reset_restores_the_ports_own_values_and_not_its_neighbours() {
    // `GPIOA` comes up with PA13–PA15 in alternate function for the debug
    // port; every port above B comes up all-input (RM0090 §8.4.1).
    let porta = Gpio::with_reset(ResetValues {
        moder: 0xa800_0000,
        ospeedr: 0,
        pupdr: 0x6400_0000,
    });
    assert_eq!(peek(&porta, 0x00), 0xa800_0000);
    assert_eq!(peek(&porta, 0x0c), 0x6400_0000);
    poke(&porta, 0x00, 0);
    Device::reset(&porta, ResetKind::Warm);
    assert_eq!(peek(&porta, 0x00), 0xa800_0000);
}

#[test]
fn a_reset_does_not_invent_a_level_for_an_input_pin() {
    let gpio = port();
    gpio.set_external(4, true);
    Device::reset(&gpio, ResetKind::Cold);
    assert_eq!(
        peek(&gpio, 0x10) & (1 << 4),
        1 << 4,
        "whatever is driving a pin is still driving it"
    );
}

// -- the clock gate ----------------------------------------------------

#[test]
fn a_port_whose_clock_is_disabled_reads_as_zero_and_keeps_its_pins() {
    // GitHub issue #14, and what `gate` exists for: with this port's
    // `RCC_AHB1ENR` bit clear the block is not readable — every register
    // answers zero — and a write to it is not effective, which is the
    // firmware bug that looks like a port that will not configure.
    let gpio = port();
    let (wire, _other) = pin_on_a_resolved_net(&gpio, 5, Pull::Down);
    as_output(&gpio, 5);
    poke(&gpio, 0x18, 1 << 5);
    assert_eq!(wire.resolve_net(), Level::High);

    let id = WireId::new(1);
    let pin = Device::sink(&gpio, gate::ENABLE_PIN, &[id]).expect("a port has `enable`");
    // Drawing the wire is the assertion that the clock is RCC's to give,
    // and an `xxENR` bit resets low.
    assert_eq!(peek(&gpio, 0x00), 0, "the whole block reads as zero");
    assert_eq!(peek(&gpio, 0x14), 0, "ODR");
    assert_eq!(peek(&gpio, 0x10), 0, "IDR: nothing samples the pins now");
    assert_eq!(peek_debug(&gpio, 0x14), 0, "and so does a debug read");
    // The pad is a wire and not a register: it holds what the port was
    // driving when the clock went away.
    assert_eq!(wire.resolve_net(), Level::High, "the pad did not move");
    poke(&gpio, 0x18, 1 << (5 + 16));
    assert_eq!(
        wire.resolve_net(),
        Level::High,
        "and the write that would have moved it was not effective"
    );

    pin.sink.set_level(id, 0, Level::High);
    // The registers kept their values across the gating: removing a clock
    // is not a reset, and `GPIOxRST` is the pin that resets.
    assert_eq!(peek(&gpio, 0x14), 1 << 5);
    assert_eq!(peek(&gpio, 0x00), MODE_OUTPUT << (5 * 2));
    poke(&gpio, 0x18, 1 << (5 + 16));
    assert_eq!(wire.resolve_net(), Level::Low, "and the clock is back");
}

#[test]
fn a_gated_port_still_lets_its_alternate_function_through() {
    // The `af{n}` input is the *other* peripheral's output crossing the
    // pad mux, and that peripheral has a gate of its own. A port whose
    // `GPIOxEN` is clear holds the configuration it was given, so the
    // alternate function keeps reaching the pin — which is what makes
    // clock-gating an already-configured port the harmless saving
    // firmware takes it for.
    let gpio = port();
    let (wire, _other) = pin_on_a_resolved_net(&gpio, 3, Pull::Down);
    poke(&gpio, 0x00, MODE_ALTERNATE << (3 * 2));
    let _enable = Device::sink(&gpio, gate::ENABLE_PIN, &[WireId::new(1)]);
    let src = WireId::new(2);
    let af = Device::sink(&gpio, "af3", &[src]).expect("af3");
    af.sink.set_level(src, 0, Level::High);
    assert_eq!(wire.resolve_net(), Level::High, "the mux is not clocked");
    assert_eq!(
        peek(&gpio, 0x10),
        0,
        "though `IDR` cannot be read to see it"
    );
}

#[test]
fn an_unwired_enable_leaves_the_port_clocked() {
    // Every board written before the gate existed draws no `enable` wire,
    // and none of them may go deaf because this landed.
    let gpio = port();
    as_output(&gpio, 1);
    poke(&gpio, 0x18, 1 << 1);
    assert_eq!(peek(&gpio, 0x14), 1 << 1);
}

#[test]
fn the_reset_pin_puts_the_register_file_back_and_lets_go_of_the_pins() {
    // This port's `RCC_AHB1RSTR` bit, as a level: the block is deaf while
    // it stands and comes back at its reset values when it is let go.
    let gpio = port();
    let (wire, _other) = pin_on_a_resolved_net(&gpio, 8, Pull::Down);
    as_output(&gpio, 8);
    poke(&gpio, 0x18, 1 << 8);
    assert_eq!(wire.resolve_net(), Level::High);

    let id = WireId::new(2);
    let pin = Device::sink(&gpio, gate::RESET_PIN, &[id]).expect("a port has `reset`");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(peek(&gpio, 0x14), 0, "held in reset, the block is deaf");
    assert_eq!(
        wire.resolve_net(),
        Level::Low,
        "a port reset to all-input has let go of its pins"
    );
    poke(&gpio, 0x18, 1 << 8);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(peek(&gpio, 0x14), 0, "and what it kept is the reset value");
    assert_eq!(peek(&gpio, 0x00), 0, "MODER included");
}

#[test]
fn only_a_full_word_is_a_legal_access() {
    let gpio = port();
    let mut byte = [0u8; 1];
    assert_eq!(
        gpio.regs.read(0x14, &mut byte, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        gpio.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little)
    );
}

#[test]
fn the_alternate_function_nibble_reads_back() {
    let gpio = port();
    // AF7 on PA2 is USART2_TX on an STM32F407 (DS8626 Table 9).
    poke(&gpio, 0x20, 7 << (2 * 4));
    assert_eq!(gpio.alternate_function(2), 7);
    poke(&gpio, 0x24, 0xb << (5 * 4));
    assert_eq!(gpio.alternate_function(13), 0xb);
    assert_eq!(gpio.alternate_function(0), 0);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = port();
    as_output(&saved, 12);
    poke(&saved, 0x18, 1 << 12);
    poke(&saved, 0x04, 0x00f0);
    poke(&saved, 0x20, 0x0765_4321);
    poke(&saved, 0x1c, LCKK | 0x0001);
    poke(&saved, 0x1c, 0x0001);
    poke(&saved, 0x1c, LCKK | 0x0001);
    assert_eq!(peek(&saved, 0x1c) & LCKK, LCKK);

    let mut shape = MachineShape::new();
    shape.add_device("gpio", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = port();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let before: Vec<u32> = (0..10).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..10).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    // And the lock came across as a lock, not as a register value.
    poke(&restored, 0x00, 0xffff_ffff);
    assert_eq!(peek(&restored, 0x00), 0xffff_fffc);
}

fn u5_port() -> Gpio {
    Gpio::with_variant(ResetValues::default(), Variant::U5)
}

#[test]
fn the_u5_brr_clears_pins_and_reads_zero() {
    let gpio = u5_port();
    assert_eq!(gpio.region.len(), REGISTER_BYTES_U5);
    poke(&gpio, 0x14, 0x00ff);
    poke(&gpio, 0x28, 0x0f0f_0011);
    assert_eq!(peek(&gpio, 0x14), 0x00ee, "only the low half is a pin mask");
    assert_eq!(peek(&gpio, 0x28), 0, "write-only");
}

#[test]
fn the_u5_hslvr_and_seccfgr_store_and_survive_the_lock() {
    let gpio = u5_port();
    assert_eq!(peek(&gpio, 0x30), 0xffff, "every pin secure out of reset");
    assert_eq!(peek(&gpio, 0x2c), 0);
    poke(&gpio, 0x1c, LCKK | 0xffff);
    poke(&gpio, 0x1c, 0xffff);
    poke(&gpio, 0x1c, LCKK | 0xffff);
    assert_eq!(peek(&gpio, 0x1c) & LCKK, LCKK);
    poke(&gpio, 0x2c, 0x1_8001);
    poke(&gpio, 0x30, 0x00f0);
    assert_eq!(peek(&gpio, 0x2c), 0x8001);
    assert_eq!(peek(&gpio, 0x30), 0x00f0);
    Device::reset(&gpio, ResetKind::Cold);
    assert_eq!(peek(&gpio, 0x2c), 0);
    assert_eq!(peek(&gpio, 0x30), 0xffff);
}

#[test]
fn an_f4_port_does_not_decode_the_u5_registers() {
    let gpio = port();
    assert_eq!(gpio.region.len(), REGISTER_BYTES);
    let props = Props::new().with("variant", Value::from("u5"));
    assert_eq!(Gpio::new(&props).unwrap().variant(), Variant::U5);
    assert!(Gpio::new(&Props::new().with("variant", Value::from("f7"))).is_err());
}

#[test]
fn a_wb_port_has_brr_and_nothing_after_it() {
    // GPIOA of a WB55, with RM0434's reset values.
    let gpio = Gpio::new(
        &Props::new()
            .with("variant", Value::from("wb"))
            .with("moder-reset", Value::from(0xabff_ffffu64))
            .with("ospeedr-reset", Value::from(0x0c00_0000u64))
            .with("pupdr-reset", Value::from(0x6400_0000u64)),
    )
    .unwrap();
    assert_eq!(gpio.variant(), Variant::Wb);
    assert_eq!(gpio.region.len(), REGISTER_BYTES_WB);
    assert_eq!(peek(&gpio, 0x00), 0xabff_ffff);
    assert_eq!(peek(&gpio, 0x0c), 0x6400_0000);
    poke(&gpio, 0x14, 0x00ff);
    poke(&gpio, 0x28, 0x0003);
    assert_eq!(peek(&gpio, 0x14), 0x00fc, "BRR clears");
    assert_eq!(peek(&gpio, 0x28), 0, "write-only");
    // The snapshot is the f4's shape: BRR has no state.
    let mut shape = MachineShape::new();
    shape.add_device("gpio", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&gpio, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Gpio::with_variant(ResetValues::default(), Variant::Wb);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    for offset in (0..0x28).step_by(4) {
        assert_eq!(peek(&gpio, offset), peek(&restored, offset), "{offset:#x}");
    }
}

#[test]
fn an_l4_port_has_brr_and_ascr_and_its_snapshot_round_trips() {
    // `GPIO_TypeDef` in `stm32l476xx.h`: BRR at 0x28, ASCR at 0x2C.
    let saved = Gpio::new(&Props::new().with("variant", Value::from("l4"))).unwrap();
    assert_eq!(saved.variant(), Variant::L4);
    assert_eq!(saved.region.len(), REGISTER_BYTES_L4);
    poke(&saved, 0x14, 0x00ff);
    poke(&saved, 0x28, 0x0003);
    assert_eq!(peek(&saved, 0x14), 0x00fc, "BRR clears");
    assert_eq!(peek(&saved, 0x28), 0, "write-only");
    assert_eq!(peek(&saved, 0x2c), 0, "ASCR resets to zero");
    // The lock does not freeze it, and only sixteen bits exist.
    poke(&saved, 0x1c, LCKK | 0xffff);
    poke(&saved, 0x1c, 0xffff);
    poke(&saved, 0x1c, LCKK | 0xffff);
    assert_eq!(peek(&saved, 0x1c) & LCKK, LCKK);
    poke(&saved, 0x2c, 0x1_8021);
    assert_eq!(peek(&saved, 0x2c), 0x8021);
    // A WB port has nothing there.
    let wb = Gpio::with_variant(ResetValues::default(), Variant::Wb);
    poke(&wb, 0x2c, 0xffff);
    assert_eq!(peek(&wb, 0x2c), 0);

    let mut shape = MachineShape::new();
    shape.add_device("gpio", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Gpio::with_variant(ResetValues::default(), Variant::L4);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let before: Vec<u32> = (0..12).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..12).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    assert_eq!(after[11], 0x8021);
    // A cold reset puts it back.
    Device::reset(&restored, ResetKind::Cold);
    assert_eq!(peek(&restored, 0x2c), 0);
}

#[test]
fn a_u5_snapshot_round_trips_to_identical_state() {
    let saved = u5_port();
    poke(&saved, 0x2c, 0x0102);
    poke(&saved, 0x30, 0x0a0a);
    poke(&saved, 0x14, 0x0300);

    let mut shape = MachineShape::new();
    shape.add_device("gpio", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gpio", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = u5_port();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gpio", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let before: Vec<u32> = (0..13).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..13).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    assert_eq!(after[11], 0x0102);
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("moder-reset", Value::from(0xa800_0000u64));
    assert_eq!(peek(&Gpio::new(&props).unwrap(), 0x00), 0xa800_0000);
    let props = Props::new().with("moder_reset", Value::from(0u64));
    assert!(Gpio::new(&props).is_err());
}

#[test]
fn the_class_is_registrable_and_constructs_through_the_registry() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
}

#[test]
fn the_schema_and_the_device_agree_about_pins_and_regions() {
    let gpio = port();
    let schema = schema();
    let src = WireId::new(1);
    for n in [0u32, 15] {
        assert!(schema.port_named(&format!("p{n}")).is_some());
        assert!(schema.port_named(&format!("in{n}")).is_some());
        assert!(schema.port_named(&format!("af{n}")).is_some());
        assert!(Device::sink(&gpio, &format!("in{n}"), &[src]).is_some());
        assert!(Device::sink(&gpio, &format!("af{n}"), &[src]).is_some());
    }
    assert!(schema.port_named("p16").is_none());
    // And the two the clock gate brings.
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema.port_named(pin).is_some());
        assert!(Device::sink(&gpio, pin, &[src]).is_some());
    }
    assert!(Device::region(&gpio, "").is_some());
    assert!(Device::region(&gpio, "regs").is_some());
    assert!(Device::region(&gpio, "pins").is_none());
}

/// A wire with one source, so a pin has something to drive.
fn dummy_source() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}

// -- OTYPER, PUPDR and a net that resolves itself ----------------------

/// A pin on a net that resolves itself, plus one other open-drain driver on
/// the same net — the keypad column arrangement, in miniature.
///
/// The port drives and senses through `p{n}` alone, which is what one pin of
/// real silicon is.
fn pin_on_a_resolved_net(gpio: &Gpio, n: u32, pull: Pull) -> (Arc<Wire>, WireSource) {
    let ids = WireIdAllocator::new();
    let port_id = ids.alloc();
    let other_id = ids.alloc();
    let wire = Wire::builder()
        .sources(&[port_id, other_id])
        .resolved(pull)
        .build_shared();
    Device::connect(
        gpio,
        &format!("p{n}"),
        WireSource::new(Arc::clone(&wire), port_id),
    )
    .expect("a port drives its pins");
    (Arc::clone(&wire), WireSource::new(wire, other_id))
}

/// Set pin `n`'s two `PUPDR` bits.
fn set_pull(gpio: &Gpio, n: u32, bits: u32) {
    let pupdr = (peek(gpio, 0x0c) & !(0b11 << (n * 2))) | (bits << (n * 2));
    poke(gpio, 0x0c, pupdr);
}

/// Make pin `n`'s output stage open-drain.
fn as_open_drain(gpio: &Gpio, n: u32) {
    poke(gpio, 0x04, peek(gpio, 0x04) | (1 << n));
}

#[test]
fn an_input_with_a_pull_up_reads_high_when_nothing_drives_it() {
    // The defect this whole change exists for: before `PUPDR` was
    // load-bearing, a row pin configured input-with-pull-up read *low* with
    // nothing on the other end, so scanning firmware saw every key held.
    let gpio = port();
    let (_wire, other) = pin_on_a_resolved_net(&gpio, 4, Pull::None);
    set_pull(&gpio, 4, PUPD_UP);
    assert_eq!(
        peek(&gpio, 0x10) & (1 << 4),
        1 << 4,
        "IDR, through the pull-up"
    );
    // A switch to ground wins over the resistor, and letting go restores it.
    other.drive(Drive::Low);
    assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0);
    other.release();
    assert_eq!(peek(&gpio, 0x10) & (1 << 4), 1 << 4);
    // Pull-down, and the whole thing is upside down.
    set_pull(&gpio, 4, PUPD_DOWN);
    assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0);
    // No resistor at all: nothing holds the pin, and the net says so.
    set_pull(&gpio, 4, 0);
    assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0);
}

#[test]
fn an_unwired_pin_reads_its_pull_resistor() {
    // #159. RM0090 §8.3.1 ("input pull-up", "input pull-down") and
    // §8.3.10/Figure 26: with nothing outside on the pin, the pad's own
    // resistor decides what IDR reads. Every register file has the same
    // pad.
    for variant in ["f4", "l4", "u5", "wb"] {
        let gpio = Gpio::new(&Props::new().with("variant", variant)).expect("a port");
        let idr = |n: u32| (peek(&gpio, 0x10) >> n) & 1;
        // Inputs (MODER 00), nothing wired to any pin.
        poke(&gpio, 0x00, 0);
        set_pull(&gpio, 2, PUPD_UP);
        set_pull(&gpio, 3, PUPD_DOWN);
        assert_eq!(idr(2), 1, "{variant}: input pull-up reads one");
        assert_eq!(idr(3), 0, "{variant}: input pull-down reads zero");
        assert_eq!(idr(5), 0, "{variant}: no pull reads zero, as before");
        assert_eq!(peek_debug(&gpio, 0x10) & (1 << 2), 1 << 2, "{variant}");

        // An open-drain output that let go of a one: the resistor again.
        as_output(&gpio, 3);
        as_open_drain(&gpio, 3);
        poke(&gpio, 0x18, 1 << 3);
        assert_eq!(idr(3), 0, "{variant}: released, pulled down");
        set_pull(&gpio, 3, PUPD_UP);
        assert_eq!(idr(3), 1, "{variant}: released, pulled up");
        set_pull(&gpio, 3, 0);
        assert_eq!(idr(3), 1, "{variant}: released, no pull: as before");
        set_pull(&gpio, 3, PUPD_DOWN);
        poke(&gpio, 0x18, 1 << (3 + 16));
        assert_eq!(idr(3), 0, "{variant}: the N-MOS holds it low");
        // A push-pull one overrules the resistor.
        poke(&gpio, 0x04, 0);
        poke(&gpio, 0x18, 1 << 3);
        assert_eq!(idr(3), 1, "{variant}: push-pull");

        // Analogue still reads zero, pull or not.
        poke(
            &gpio,
            0x00,
            (MODE_OUTPUT << (3 * 2)) | (MODE_ANALOG << (2 * 2)),
        );
        assert_eq!(idr(2), 0, "{variant}: analogue");
        poke(&gpio, 0x00, 0);

        // An embedder's hand on the pin overrules the resistor.
        gpio.set_external(2, false);
        assert_eq!(idr(2), 0, "{variant}: held low");
        gpio.set_external(2, true);
        assert_eq!(idr(2), 1, "{variant}: held high");

        // A pin with `in{n}` wired reads that wire, exactly as before,
        // pull-up or not.
        set_pull(&gpio, 6, PUPD_UP);
        assert_eq!(idr(6), 1);
        let src = WireId::new(1);
        let pin = Device::sink(&gpio, "in6", &[src]).expect("in6");
        assert_eq!(idr(6), 0, "{variant}: in6 is low and is the driver");
        pin.sink.set_level(src, 6, Level::High);
        assert_eq!(idr(6), 1);
        pin.sink.set_level(src, 6, Level::Low);
        assert_eq!(idr(6), 0);
    }
}

#[test]
fn an_open_drain_output_lets_go_of_a_one_and_senses_the_line() {
    // RM0090 §8.3.10: with `OTYPER` set, "0 in the Output register
    // activates the N-MOS whereas a 1 in the Output register leaves the
    // port in Hi-Z". That is what makes a wired-AND bus, and what makes a
    // keypad row scan work.
    let gpio = port();
    let (wire, other) = pin_on_a_resolved_net(&gpio, 2, Pull::Up);
    as_output(&gpio, 2);
    as_open_drain(&gpio, 2);
    poke(&gpio, 0x18, 1 << 2);
    assert_eq!(
        wire.resolve_net(),
        Level::High,
        "the stage let go; the pull-up holds"
    );
    assert_eq!(peek(&gpio, 0x10) & (1 << 2), 1 << 2);
    // Somebody else pulling the line down is visible in IDR *even though*
    // this port is an output with a one in ODR. That read is the whole
    // point of an open-drain pin and was impossible before.
    other.drive(Drive::Low);
    assert_eq!(peek(&gpio, 0x10) & (1 << 2), 0);
    assert_eq!(
        peek(&gpio, 0x14) & (1 << 2),
        1 << 2,
        "ODR still reads back the one"
    );
    other.release();
    assert_eq!(peek(&gpio, 0x10) & (1 << 2), 1 << 2);
    // A zero in ODR turns the N-MOS on, and now the port holds the line.
    poke(&gpio, 0x18, 1 << (2 + 16));
    assert_eq!(wire.resolve_net(), Level::Low);
    assert_eq!(peek(&gpio, 0x10) & (1 << 2), 0);
    assert_eq!(wire.contention(), 0, "nobody ever fought for it");
}

#[test]
fn a_push_pull_output_still_drives_both_rails() {
    let gpio = port();
    let (wire, _other) = pin_on_a_resolved_net(&gpio, 7, Pull::Down);
    as_output(&gpio, 7);
    set_pull(&gpio, 7, PUPD_DOWN);
    poke(&gpio, 0x18, 1 << 7);
    assert_eq!(
        wire.resolve_net(),
        Level::High,
        "a push-pull stage overrules every resistor beside it"
    );
    poke(&gpio, 0x18, 1 << (7 + 16));
    assert_eq!(wire.resolve_net(), Level::Low);
}

#[test]
fn analogue_mode_disconnects_the_trigger_and_both_resistors() {
    // §8.3.12: in analogue mode the Schmitt trigger is deactivated, the
    // pull resistors are disabled, and "read access to the input data
    // register gets the value 0".
    let gpio = port();
    let (wire, other) = pin_on_a_resolved_net(&gpio, 11, Pull::Up);
    poke(&gpio, 0x00, 0b11 << (11 * 2));
    set_pull(&gpio, 11, PUPD_UP);
    assert_eq!(
        wire.drive_of(wire.sources()[0]),
        Some(Drive::HiZ),
        "the resistor is disconnected too"
    );
    other.drive(Drive::High);
    assert_eq!(
        peek(&gpio, 0x10) & (1 << 11),
        0,
        "IDR reads zero regardless"
    );
}

#[test]
fn a_pin_on_an_ordinary_net_keeps_the_rule_it_always_had() {
    // Every board in the tree predates tri-state and wires `p{n}` to a
    // per-sink net. Nothing about those may move.
    let gpio = port();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let wire = Wire::builder().source(id).build_shared();
    Device::connect(&gpio, "p5", WireSource::new(Arc::clone(&wire), id)).expect("p5");
    as_output(&gpio, 5);
    set_pull(&gpio, 5, PUPD_DOWN);
    poke(&gpio, 0x18, 1 << 5);
    assert_eq!(
        peek(&gpio, 0x10) & (1 << 5),
        1 << 5,
        "IDR follows ODR, as it did before the net could resolve anything"
    );
    assert_eq!(wire.level_of(id), Some(Level::High));
    // And an input pin still follows `in{n}`.
    let gpio = port();
    let src = WireId::new(1);
    let pin = Device::sink(&gpio, "in3", &[src]).expect("in3");
    pin.sink.set_level(src, 3, Level::High);
    assert_eq!(peek(&gpio, 0x10) & (1 << 3), 1 << 3);
}

// -- #116: an `in{n}` edge reaches whatever taps `p{n}` ----------------

/// A sink that remembers the last level and counts rising edges, as the
/// `SYSCFG` mux and the EXTI behind it would.
#[derive(Debug, Default)]
struct EdgeProbe {
    level: crate::core::sync::AtomicU32,
    rises: crate::core::sync::AtomicU32,
}

impl WireSink for EdgeProbe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let high = u32::from(level.is_high());
        let was = self.level.swap(high, crate::core::sync::Ordering::Relaxed);
        if was == 0 && high == 1 {
            self.rises
                .fetch_add(1, crate::core::sync::Ordering::Relaxed);
        }
    }
}

impl EdgeProbe {
    fn level(&self) -> u32 {
        self.level.load(crate::core::sync::Ordering::Relaxed)
    }
    fn rises(&self) -> u32 {
        self.rises.load(crate::core::sync::Ordering::Relaxed)
    }
}

/// `p{n}` on an ordinary net with a probe on it (the mux), and `in{n}`
/// on a net of its own driven by `src` — the two-net arrangement of
/// `wire tp.int -> gpioc.in4` beside `wire gpioc.p4 -> syscfg.pc4`.
fn two_nets(gpio: &Gpio, n: u32) -> (WireSource, Arc<EdgeProbe>) {
    let ids = WireIdAllocator::new();
    let src_id = ids.alloc();
    let port_id = ids.alloc();
    let pin = Device::sink(gpio, &format!("in{n}"), &[src_id]).expect("in{n}");
    let into = Wire::builder()
        .source(src_id)
        .sink(pin.sink, pin.line)
        .build_shared();
    let probe = Arc::new(EdgeProbe::default());
    let out = Wire::builder()
        .source(port_id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(gpio, &format!("p{n}"), WireSource::new(out, port_id)).expect("p{n}");
    (WireSource::new(into, src_id), probe)
}

#[test]
fn an_input_pin_presents_what_idr_reads_from_in_n() {
    // RM0090 §8.3, Figure 26: one Schmitt trigger feeds IDR and the EXTI
    // input, so the mux on `p4` has to see the edge IDR sees.
    let gpio = port();
    let (src, probe) = two_nets(&gpio, 4);
    set_pull(&gpio, 4, PUPD_UP);
    let idr = || (peek(&gpio, 0x10) >> 4) & 1;
    assert_eq!((idr(), probe.level()), (0, 0), "in4 is low; so is p4");

    src.raise();
    assert_eq!((idr(), probe.level()), (1, 1), "the edge reaches both");
    assert_eq!(probe.rises(), 1, "once");
    src.raise();
    assert_eq!(probe.rises(), 1, "a level held is no edge");
    src.lower();
    assert_eq!((idr(), probe.level()), (0, 0));
    src.raise();
    assert_eq!(probe.rises(), 2);

    // An output: IDR reads ODR, and so does the wire; in4 reaches neither.
    as_output(&gpio, 4);
    poke(&gpio, 0x18, 1 << (4 + 16));
    assert_eq!((idr(), probe.level()), (0, 0), "the port drives the pin");
    src.lower();
    src.raise();
    assert_eq!((idr(), probe.level()), (0, 0));
    assert_eq!(probe.rises(), 2, "no edge crossed an output pin");

    // Back to input, with in4 high: the pin takes it straight away.
    poke(&gpio, 0x00, 0);
    assert_eq!((idr(), probe.level()), (1, 1));

    // Analogue: IDR reads zero and the pad presents nothing.
    poke(&gpio, 0x00, MODE_ANALOG << (4 * 2));
    assert_eq!((idr(), probe.level()), (0, 0));
}

#[test]
fn an_edge_carried_by_the_wire_and_the_embedder_is_one_edge() {
    // Both routes to the pad write the one `external` bit, so the same
    // edge arriving by both is one edge on `p{n}`, not two.
    let gpio = port();
    let (src, probe) = two_nets(&gpio, 9);
    src.raise();
    gpio.set_external(9, true);
    assert_eq!((probe.level(), probe.rises()), (1, 1));
    gpio.set_external(9, false);
    src.lower();
    assert_eq!(probe.level(), 0);
    src.raise();
    gpio.set_external(9, true);
    assert_eq!((probe.level(), probe.rises()), (1, 2));
}

#[test]
fn a_pin_whose_in_and_p_share_a_net_does_not_latch_its_own_level() {
    // `p4` and `in4` on one per-sink net beside another driver: the pin
    // presenting what it reads back from that net would hold the net at
    // whatever it last saw, so it presents its resistor as before.
    let gpio = port();
    let ids = WireIdAllocator::new();
    let port_id = ids.alloc();
    let other_id = ids.alloc();
    let pin = Device::sink(&gpio, "in4", &[port_id, other_id]).expect("in4");
    let wire = Wire::builder()
        .sources(&[port_id, other_id])
        .sink(pin.sink, pin.line)
        .build_shared();
    Device::connect(&gpio, "p4", WireSource::new(Arc::clone(&wire), port_id)).expect("p4");
    let other = WireSource::new(Arc::clone(&wire), other_id);
    other.raise();
    assert_eq!(peek(&gpio, 0x10) & (1 << 4), 1 << 4);
    other.lower();
    assert_eq!(peek(&gpio, 0x10) & (1 << 4), 0, "the pin let go with it");
    assert_eq!(wire.level_of(port_id), Some(Level::Low));
}

#[test]
fn a_pin_on_a_resolved_net_does_not_follow_a_separate_in_n() {
    // IDR reads the resolved net there, not `in{n}`, so `p{n}` presenting
    // `in{n}` would drive the net to a level IDR never read.
    let gpio = port();
    let (wire, _other) = pin_on_a_resolved_net(&gpio, 6, Pull::Up);
    let src = WireId::new(100);
    let pin = Device::sink(&gpio, "in6", &[src]).expect("in6");
    pin.sink.set_level(src, 6, Level::Low);
    assert_eq!(wire.resolve_net(), Level::High, "the pull-up holds it");
    assert_eq!(peek(&gpio, 0x10) & (1 << 6), 1 << 6);
}
