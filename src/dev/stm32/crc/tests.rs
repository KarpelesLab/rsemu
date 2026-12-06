use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::Level;
use alloc::vec::Vec;

/// The check string every CRC catalogue uses, and the one the arithmetic
/// below is exercised with.
const CHECK: &[u8] = b"123456789";

fn f4() -> Crc {
    Crc::build(Variant::F4)
}

fn v2() -> Crc {
    Crc::build(Variant::V2)
}

fn read(d: &Crc, offset: u64, len: usize) -> core::result::Result<u32, BusError> {
    let mut buf = [0u8; 4];
    d.regs.read(offset, &mut buf[..len], MemAttrs::DEFAULT)?;
    Ok(u32::from_le_bytes(buf))
}

fn peek(d: &Crc, offset: u64) -> u32 {
    read(d, offset, 4).expect("a word read is legal")
}

fn write(d: &Crc, offset: u64, value: u32, len: usize) -> MemResult {
    d.regs
        .write(offset, &value.to_le_bytes()[..len], MemAttrs::DEFAULT)
}

fn poke(d: &Crc, offset: u64, value: u32) {
    write(d, offset, value, 4).expect("a word write is legal");
}

/// Write one byte to `DR`.
fn poke_byte(d: &Crc, value: u8) {
    write(d, 0x00, u32::from(value), 1).expect("a byte write to DR");
}

/// Program `CR` and reset the accumulator in one write.
fn configure(d: &Crc, polysize: u32, rev_in: u32, rev_out: bool) {
    let mut cr = CR_RESET | (polysize << CR_POLYSIZE_SHIFT) | (rev_in << CR_REV_IN_SHIFT);
    if rev_out {
        cr |= CR_REV_OUT;
    }
    poke(d, 0x08, cr);
}

#[test]
fn a_single_zero_word_after_reset_gives_c704dd7b() {
    // The shift register of the module documentation, run over
    // `0x04C11DB7` from `0xFFFFFFFF` for thirty-two zero bits.
    let d = f4();
    poke(&d, 0x08, CR_RESET);
    poke(&d, 0x00, 0);
    assert_eq!(peek(&d, 0x00), 0xc704_dd7b);
    // And without the reset first, because that is the state it comes up
    // in anyway.
    let d = f4();
    poke(&d, 0x00, 0);
    assert_eq!(peek(&d, 0x00), 0xc704_dd7b);
}

#[test]
fn the_fixed_block_has_no_pol_and_no_init_to_read() {
    let d = f4();
    assert_eq!(d.variant().register_bytes(), F4_BYTES);
    assert_eq!(read(&d, 0x10, 4), Err(BusError::BadAccess), "no INIT");
    assert_eq!(read(&d, 0x14, 4), Err(BusError::BadAccess), "no POL");
    assert_eq!(d.width(), 32);
    // `CR` is one self-clearing bit, so it never reads anything back.
    poke(&d, 0x08, CR_RESET);
    assert_eq!(peek(&d, 0x08), 0);
}

#[test]
fn the_f4_variant_ignores_writes_to_pol_and_init_and_rejects_narrow_dr_writes() {
    let d = f4();
    // The addresses do not decode, so a write to them is a bus fault the
    // guest can see rather than a silent no-op that leaves firmware
    // believing it reprogrammed a polynomial it cannot.
    assert_eq!(write(&d, 0x10, 0x1234_5678, 4), Err(BusError::BadAccess));
    assert_eq!(write(&d, 0x14, 0x0000_1021, 4), Err(BusError::BadAccess));
    // The arithmetic is the one it is wired with.
    poke(&d, 0x08, CR_RESET);
    poke(&d, 0x00, 0);
    assert_eq!(peek(&d, 0x00), 0xc704_dd7b);

    // "Only 32-bit data can be written." A byte write is refused rather
    // than folded in as an eight-bit unit, because answering it would give
    // a checksum that is quietly wrong.
    assert_eq!(write(&d, 0x00, 0x31, 1), Err(BusError::BadAccess));
    assert_eq!(write(&d, 0x00, 0x3231, 2), Err(BusError::BadAccess));
    assert_eq!(read(&d, 0x00, 1), Err(BusError::BadAccess));
    // The whole v2 register window is outside this block's aperture.
    assert_eq!(d.variant().register_bytes(), F4_BYTES);
}

#[test]
fn the_check_string_with_byte_reversal_in_and_out_matches_the_reflected_crc32() {
    // REV_IN = byte and REV_OUT together turn the manual's MSB-first
    // shift register into the reflected form; the final exclusive-or is
    // firmware's, not the hardware's.
    let d = v2();
    configure(&d, 0, 1, true);
    for byte in CHECK {
        poke_byte(&d, *byte);
    }
    assert_eq!(peek(&d, 0x00) ^ 0xffff_ffff, 0xcbf4_3926);
}

#[test]
fn the_same_bytes_as_two_words_and_one_byte_give_the_same_result_as_nine_bytes() {
    // The unit is a bit stream: how the guest chose to chop it up cannot
    // change the answer, only how many writes it took.
    for (rev_in, rev_out) in [(0u32, false), (1, true)] {
        let bytes = v2();
        configure(&bytes, 0, rev_in, rev_out);
        for byte in CHECK {
            poke_byte(&bytes, *byte);
        }

        let mixed = v2();
        configure(&mixed, 0, rev_in, rev_out);
        // Big-endian packing, because the register is fed most significant
        // bit first and that is the order the bytes arrive in.
        poke(&mixed, 0x00, u32::from_be_bytes(*b"1234"));
        poke(&mixed, 0x00, u32::from_be_bytes(*b"5678"));
        poke_byte(&mixed, b'9');

        assert_eq!(
            peek(&bytes, 0x00),
            peek(&mixed, 0x00),
            "rev_in {rev_in}, rev_out {rev_out}"
        );
    }
    // And the unreversed answer is what the shift register gives.
    let d = v2();
    configure(&d, 0, 0, false);
    for byte in CHECK {
        poke_byte(&d, *byte);
    }
    assert_eq!(peek(&d, 0x00), 0x0376_e6e7);
}

#[test]
fn a_halfword_write_feeds_two_bytes() {
    let d = v2();
    configure(&d, 0, 0, false);
    write(&d, 0x00, 0x1234, 2).expect("a half-word write to DR");
    write(&d, 0x00, 0x5678, 2).expect("a half-word write to DR");
    assert_eq!(peek(&d, 0x00), 0xdf8a_8a2b);
    // The same four bytes as one word are the same bit stream.
    let word = v2();
    configure(&word, 0, 0, false);
    poke(&word, 0x00, 0x1234_5678);
    assert_eq!(peek(&word, 0x00), peek(&d, 0x00));
}

#[test]
fn polysize_16_with_pol_0x1021_and_init_0xffff_matches_ccitt() {
    let d = v2();
    poke(&d, 0x14, 0x1021);
    poke(&d, 0x10, 0xffff);
    configure(&d, 1, 0, false);
    assert_eq!(d.width(), 16);
    for byte in CHECK {
        poke_byte(&d, *byte);
    }
    assert_eq!(peek(&d, 0x00), 0x29b1);
    assert_eq!(peek(&d, 0x00) >> 16, 0, "the register is sixteen bits wide");
}

#[test]
fn polysize_8_with_pol_0x07_from_zero_is_an_eight_bit_register() {
    let d = v2();
    poke(&d, 0x14, 0x07);
    poke(&d, 0x10, 0x00);
    configure(&d, 2, 0, false);
    assert_eq!(d.width(), 8);
    for byte in CHECK {
        poke_byte(&d, *byte);
    }
    assert_eq!(peek(&d, 0x00), 0xf4);
}

#[test]
fn polysize_7_masks_the_accumulator_to_seven_bits() {
    // A seven-bit shift register fed eight-bit units, which is the case
    // the bit-at-a-time formulation exists for.
    let d = v2();
    poke(&d, 0x14, 0x09);
    poke(&d, 0x10, 0x00);
    configure(&d, 3, 0, false);
    assert_eq!(d.width(), 7);
    for byte in CHECK {
        poke_byte(&d, *byte);
        assert_eq!(peek(&d, 0x00) & !0x7f, 0, "never wider than seven bits");
    }
    assert_eq!(peek(&d, 0x00), 0x75);
}

#[test]
fn rev_out_reverses_the_polynomial_s_width_and_not_always_thirty_two() {
    let plain = v2();
    poke(&plain, 0x14, 0x1021);
    poke(&plain, 0x10, 0xffff);
    configure(&plain, 1, 0, false);

    let reversed = v2();
    poke(&reversed, 0x14, 0x1021);
    poke(&reversed, 0x10, 0xffff);
    configure(&reversed, 1, 0, true);

    for byte in CHECK {
        poke_byte(&plain, *byte);
        poke_byte(&reversed, *byte);
    }
    assert_eq!(peek(&plain, 0x00), 0x29b1);
    assert_eq!(peek(&reversed, 0x00), 0x8d94, "0x29b1 reversed in sixteen");
    // Reversing thirty-two bits instead would have put it in the high
    // half, which is the reading this model does not take.
    assert_eq!(peek(&reversed, 0x00) >> 16, 0);
}

#[test]
fn rev_in_reverses_within_the_unit_it_names() {
    // Each granularity is a different bit stream, so each is a different
    // answer, and a byte write has only one byte to reverse whichever of
    // the three is selected.
    let mut answers = Vec::new();
    for rev_in in [0u32, 1, 2, 3] {
        let d = v2();
        configure(&d, 0, rev_in, false);
        poke(&d, 0x00, 0x1234_5678);
        answers.push(peek(&d, 0x00));
    }
    assert_eq!(answers[3], 0xb41e_490a, "whole-word reversal");
    assert_eq!(answers[2], 0x2cfc_7ddb, "half-word reversal");
    for (i, a) in answers.iter().enumerate() {
        for b in &answers[i + 1..] {
            assert_ne!(a, b, "the four settings are four bit streams");
        }
    }

    // A word reversal of a byte write reverses the byte: there is nothing
    // else in the unit to reverse.
    let word = v2();
    configure(&word, 0, 3, false);
    poke_byte(&word, 0x31);
    let byte = v2();
    configure(&byte, 0, 1, false);
    poke_byte(&byte, 0x31);
    assert_eq!(peek(&word, 0x00), peek(&byte, 0x00));
}

#[test]
fn reset_reloads_init_not_all_ones_when_init_is_programmed() {
    let d = v2();
    poke(&d, 0x10, 0x1234_5678);
    poke(&d, 0x08, CR_RESET);
    assert_eq!(peek(&d, 0x00), 0x1234_5678, "the accumulator is INIT");
    poke(&d, 0x00, 0);
    assert_ne!(peek(&d, 0x00), 0xc704_dd7b, "a different starting point");

    // Writing INIT does not itself reload — the manual makes RESET the
    // thing that does — so a firmware that forgets the reset keeps
    // accumulating.
    let d = v2();
    poke(&d, 0x00, 0);
    let after_one_word = peek(&d, 0x00);
    poke(&d, 0x10, 0x0000_0000);
    assert_eq!(peek(&d, 0x00), after_one_word);
    poke(&d, 0x08, CR_RESET);
    assert_eq!(peek(&d, 0x00), 0);
}

#[test]
fn reset_reloads_under_the_polysize_the_same_write_asks_for() {
    let d = v2();
    poke(&d, 0x10, 0xffff_ffff);
    configure(&d, 1, 0, false);
    assert_eq!(peek(&d, 0x00), 0xffff, "INIT masked to sixteen bits");
    configure(&d, 3, 0, false);
    assert_eq!(peek(&d, 0x00), 0x7f, "and to seven");
}

#[test]
fn idr_is_an_independent_scratch_byte() {
    for d in [f4(), v2()] {
        poke(&d, 0x08, CR_RESET);
        write(&d, 0x04, 0xa5, 1).expect("a byte write to IDR");
        assert_eq!(read(&d, 0x04, 1).unwrap() & 0xff, 0xa5);
        assert_eq!(peek(&d, 0x04), 0xa5, "eight bits, zero-extended");
        // The CRC does not touch it and it does not touch the CRC.
        poke(&d, 0x00, 0);
        assert_eq!(peek(&d, 0x04), 0xa5);
        assert_eq!(peek(&d, 0x00), 0xc704_dd7b);
        // A reset of the unit does not clear it either — it is scratch for
        // the *application*, not part of the calculation.
        poke(&d, 0x08, CR_RESET);
        assert_eq!(peek(&d, 0x04), 0xa5);
        // …but a reset of the chip does.
        Device::reset(&d, ResetKind::Cold);
        assert_eq!(peek(&d, 0x04), 0);
    }
}

#[test]
fn the_u5_idr_is_a_whole_word_and_round_trips() {
    let d = Crc::build(Variant::U5);
    poke(&d, 0x04, 0xdead_beef);
    assert_eq!(peek(&d, 0x04), 0xdead_beef);
    let v = v2();
    poke(&v, 0x04, 0xdead_beef);
    assert_eq!(peek(&v, 0x04), 0xef, "eight bits on a v2");
    // Otherwise it is the v2 block: the same CRC-32 check value.
    poke(&d, 0x08, CR_RESET);
    for byte in CHECK {
        poke_byte(&d, *byte);
    }
    let u5_crc = peek(&d, 0x00);
    poke(&v, 0x08, CR_RESET);
    for byte in CHECK {
        poke_byte(&v, *byte);
    }
    assert_eq!(u5_crc, peek(&v, 0x00));

    let mut shape = MachineShape::new();
    shape.add_device("crc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("crc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&d, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Crc::build(Variant::U5);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("crc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    for offset in [0x00, 0x04, 0x08, 0x10, 0x14] {
        assert_eq!(peek(&restored, offset), peek(&d, offset), "{offset:#x}");
    }
    let chunk = reader
        .load("crc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&v2(), &mut chunk.reader()).is_err());
    assert_eq!(
        Crc::new(&Props::new().with("variant", Value::from("u5")))
            .unwrap()
            .variant(),
        Variant::U5
    );
}

#[test]
fn a_debug_write_is_refused_and_a_debug_read_is_free() {
    let d = v2();
    assert_eq!(
        d.regs.write(0x00, &0u32.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert_eq!(d.value(), DEFAULT_INIT, "nothing was folded in");
    poke(&d, 0x00, 0);
    let mut word = [0u8; 4];
    d.regs
        .read(0x00, &mut word, MemAttrs::DEBUG)
        .expect("reading DR is free");
    assert_eq!(u32::from_le_bytes(word), 0xc704_dd7b);
    assert_eq!(d.value(), 0xc704_dd7b, "and it did not advance the unit");
}

#[test]
fn an_offset_outside_the_block_is_a_fault() {
    let d = v2();
    assert_eq!(read(&d, 0x18, 4), Err(BusError::BadAccess));
    assert_eq!(read(&d, 0x0c, 4), Err(BusError::BadAccess), "a hole");
    let d = f4();
    assert_eq!(read(&d, 0x10, 4), Err(BusError::BadAccess), "no INIT here");
    assert_eq!(
        d.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    );
}

#[test]
fn a_reset_returns_the_unit_to_the_fixed_parameters() {
    let d = v2();
    poke(&d, 0x14, 0x1021);
    poke(&d, 0x10, 0x0000);
    configure(&d, 1, 3, true);
    poke_byte(&d, 0x31);
    Device::reset(&d, ResetKind::Warm);
    assert_eq!(peek(&d, 0x14), DEFAULT_POLYNOMIAL);
    assert_eq!(peek(&d, 0x10), DEFAULT_INIT);
    assert_eq!(peek(&d, 0x08), 0);
    assert_eq!(peek(&d, 0x00), DEFAULT_INIT);
    assert_eq!(d.width(), 32);
}

#[test]
fn a_block_whose_clock_is_disabled_reads_as_zero_and_keeps_its_accumulator() {
    // GitHub issue #14, and what `gate` exists for: with
    // `RCC_AHB1ENR.CRCEN` clear the block is not readable — every register
    // answers zero — and a write to it is not effective, so nothing is
    // folded into the checksum.
    let d = v2();
    write(&d, 0x04, 0xa5, 1).expect("a byte write to IDR");
    for byte in CHECK {
        poke_byte(&d, *byte);
    }
    let accumulated = peek(&d, 0x00);

    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("a CRC unit has `enable`");
    // Drawing the wire is the assertion that the clock is RCC's to give,
    // and an `xxENR` bit resets low.
    assert_eq!(peek(&d, 0x00), 0, "the whole block reads as zero");
    assert_eq!(peek(&d, 0x04), 0, "IDR included");
    assert_eq!(peek(&d, 0x14), 0);
    let mut word = [0u8; 4];
    d.regs
        .read(0x00, &mut word, MemAttrs::DEBUG)
        .expect("a debug read of a gated block is answered");
    assert_eq!(u32::from_le_bytes(word), 0, "and so does a debug read");

    // Neither the byte nor the `CR.RESET` reaches the unit.
    poke_byte(&d, b'?');
    poke(&d, 0x08, CR_RESET);

    pin.sink.set_level(id, 0, Level::High);
    // The accumulator kept its value across the gating: removing a clock
    // is not a reset, and `CRCRST` is the pin that resets.
    assert_eq!(peek(&d, 0x00), accumulated, "the write was not effective");
    assert_eq!(peek(&d, 0x04), 0xa5, "and IDR is where it was");
    // And now the clock is running again.
    poke(&d, 0x08, CR_RESET);
    assert_eq!(peek(&d, 0x00), DEFAULT_INIT);
}

#[test]
fn an_unwired_enable_leaves_the_unit_clocked() {
    // Every board written before the gate existed draws no `enable` wire,
    // and none of them may go deaf because this landed.
    let d = f4();
    poke(&d, 0x00, 0);
    assert_eq!(peek(&d, 0x00), 0xc704_dd7b);
}

#[test]
fn the_reset_pin_puts_the_register_file_back() {
    // `RCC_AHB1RSTR.CRCRST`, as a level: the block is deaf while it stands
    // and comes back at its reset values when it is let go.
    let d = v2();
    poke(&d, 0x10, 0x1234_5678);
    poke(&d, 0x14, 0x1021);
    poke(&d, 0x08, CR_RESET);
    assert_eq!(peek(&d, 0x00), 0x1234_5678);

    let id = WireId::new(2);
    let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("a CRC unit has `reset`");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(peek(&d, 0x10), 0, "held in reset, the block is deaf");
    poke(&d, 0x10, 0xffff_0000);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(
        peek(&d, 0x10),
        DEFAULT_INIT,
        "and what it kept is the reset value"
    );
    assert_eq!(peek(&d, 0x14), DEFAULT_POLYNOMIAL);
    assert_eq!(peek(&d, 0x00), DEFAULT_INIT, "the accumulator with it");
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = v2();
    poke(&saved, 0x14, 0x1021);
    poke(&saved, 0x10, 0xabcd);
    configure(&saved, 1, 2, true);
    write(&saved, 0x04, 0x5a, 1).unwrap();
    for byte in CHECK {
        poke_byte(&saved, *byte);
    }

    let mut shape = MachineShape::new();
    shape.add_device("crc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("crc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = v2();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("crc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let offsets = [0x00, 0x04, 0x08, 0x10, 0x14];
    let before: Vec<u32> = offsets.iter().map(|o| peek(&saved, *o)).collect();
    let after: Vec<u32> = offsets.iter().map(|o| peek(&restored, *o)).collect();
    assert_eq!(before, after);

    // And the calculation carries on from the same place, which the
    // register values alone do not prove: `DR` reads the accumulator
    // through `REV_OUT`, so two different accumulators could read alike.
    poke_byte(&saved, b'x');
    poke_byte(&restored, b'x');
    assert_eq!(peek(&saved, 0x00), peek(&restored, 0x00));
}

#[test]
fn a_snapshot_of_the_other_variant_is_refused() {
    let saved = v2();
    let mut shape = MachineShape::new();
    shape.add_device("crc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("crc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("crc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&f4(), &mut chunk.reader()).is_err());
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("variant", Value::from("v2"));
    assert_eq!(Crc::new(&props).unwrap().variant(), Variant::V2);
    assert_eq!(Crc::new(&Props::new()).unwrap().variant(), Variant::F4);
    assert!(Crc::new(&Props::new().with("variant", Value::from("l4"))).is_err());
    assert!(Crc::new(&Props::new().with("polynomial", Value::from(7u64))).is_err());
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
fn the_schema_and_the_device_agree_about_regions_and_pins() {
    let d = v2();
    let schema = schema();
    // The gate's two, and no others: this block has no interrupt and no
    // data path that is a wire.
    assert_eq!(schema.ports.len(), 2);
    let id = WireId::new(1);
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema.port_named(pin).is_some());
        assert!(Device::sink(&d, pin, &[id]).is_some());
    }
    assert!(Device::sink(&d, "irq", &[id]).is_none());
    assert!(Device::region(&d, "").is_some());
    assert!(Device::region(&d, "regs").is_some());
    assert!(Device::region(&d, "dr").is_none());
}
