use super::*;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicBool, Ordering};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use alloc::vec;

const ADC2: u64 = 0x100;
const ADC3: u64 = 0x200;
const CSR: u64 = 0x300;
const CCR: u64 = 0x308;
const CDR: u64 = 0x30c;

/// A block with 1.95 V on ADC1 and ADC2's channel 14 and 0.3 V on ADC3's
/// channel 6, at the default 3.0 V supply.
fn adc() -> Adc123 {
    let mut ch14 = vec![0; 15];
    ch14[14] = 1950;
    Adc123::build(Config {
        channels: [ch14.clone(), ch14, vec![0, 0, 0, 0, 0, 0, 300]],
        ..Config::default()
    })
}

fn read(d: &Adc123, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(buf)
}

fn peek(d: &Adc123, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read is legal");
    u32::from_le_bytes(buf)
}

fn write(d: &Adc123, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// The enable sequence, on the ADC whose file starts at `base`.
fn enable(d: &Adc123, base: u64) {
    write(d, base + R_CR, 0);
    write(d, base + R_CR, CR_ADVREGEN);
    write(d, base + R_CR, CR_ADVREGEN | CR_ADCAL);
    write(d, base + R_CR, CR_ADVREGEN | CR_ADEN);
}

/// `SQR1` for a sequence of the given channels (up to four).
fn sqr1(channels: &[u32]) -> u32 {
    let mut value = channels.len() as u32 - 1;
    for (n, channel) in channels.iter().enumerate() {
        value |= channel << (SQ_STRIDE * (n as u32 + 1));
    }
    value
}

/// One single conversion of `channel`, polled the way a driver does.
fn convert(d: &Adc123, base: u64, channel: u32) -> u32 {
    write(d, base + R_SQR1, sqr1(&[channel]));
    write(d, base + R_CR, CR_ADVREGEN | CR_ADSTART);
    assert_ne!(read(d, base + R_ISR) & ISR_EOC, 0, "EOC");
    read(d, base + R_DR)
}

#[derive(Debug, Default)]
struct Probe {
    high: AtomicBool,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high.store(level.is_high(), Ordering::Relaxed);
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.high.load(Ordering::Relaxed)
    }
}

fn watch(d: &Adc123) -> Vec<Arc<Probe>> {
    let ids = WireIdAllocator::new();
    PINS.iter()
        .map(|pin| {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(d, pin, WireSource::new(wire, id)).expect("an ADC output");
            probe
        })
        .collect()
}

// -----------------------------------------------------------------------
// The register face
// -----------------------------------------------------------------------

#[test]
fn reset_values_are_the_manuals_on_all_three_adcs() {
    let d = adc();
    for base in [0, ADC2, ADC3] {
        assert_eq!(read(&d, base + R_CR), 0x2000_0000, "deep power-down");
        assert_eq!(read(&d, base + R_CFGR), 0x8000_0000, "JQDIS");
        assert_eq!(read(&d, base + R_TR1), 0x0fff_0000);
        assert_eq!(read(&d, base + R_TR2), 0x00ff_0000);
        assert_eq!(read(&d, base + R_TR3), 0x00ff_0000);
        for offset in [
            R_ISR, R_IER, R_CFGR2, R_SMPR1, R_SMPR2, R_SQR1, R_SQR2, R_SQR3, R_SQR4, R_DR, R_JSQR,
            R_OFR1, R_OFR4, R_JDR1, R_JDR4, R_AWD2CR, R_AWD3CR, R_DIFSEL, R_CALFACT,
        ] {
            assert_eq!(read(&d, base + offset), 0, "{offset:#x}");
        }
    }
    for offset in [CSR, CCR, CDR] {
        assert_eq!(read(&d, offset), 0);
    }
}

#[test]
fn the_holes_between_registers_are_refused() {
    let d = adc();
    let mut buf = [0u8; 4];
    for offset in [
        0x1c, 0x2c, 0x44, 0x48, 0x50, 0x70, 0x90, 0xa8, 0xb8, 0x304, 0x310,
    ] {
        assert!(
            d.regs.read(offset, &mut buf, MemAttrs::DEFAULT).is_err(),
            "{offset:#x}"
        );
        assert!(
            d.regs.write(offset, &buf, MemAttrs::DEFAULT).is_err(),
            "{offset:#x}"
        );
    }
    assert!(d.regs.read(0x400, &mut buf, MemAttrs::DEFAULT).is_err());
}

#[test]
fn configuration_registers_read_back_as_written() {
    let d = adc();
    for (n, offset) in [
        R_CFGR, R_CFGR2, R_SMPR1, R_SMPR2, R_TR1, R_TR2, R_TR3, R_SQR1, R_SQR2, R_SQR3, R_SQR4,
        R_JSQR, R_OFR1, R_OFR2, R_OFR3, R_OFR4, R_AWD2CR, R_AWD3CR, R_DIFSEL,
    ]
    .into_iter()
    .enumerate()
    {
        let value = 0x1234_5600 | n as u32;
        write(&d, ADC2 + offset, value);
        assert_eq!(read(&d, ADC2 + offset), value, "{offset:#x}");
        assert_ne!(read(&d, offset), value, "ADC1's is its own");
    }
    write(&d, CCR, 0x01c0_0000);
    assert_eq!(read(&d, CCR), 0x01c0_0000);
    // The data registers and the common status are read-only.
    for offset in [R_DR, R_JDR1, CSR, CDR] {
        write(&d, offset, 0xffff_ffff);
        assert_eq!(read(&d, offset), 0, "{offset:#x}");
    }
    write(&d, R_CALFACT, 0xffff_ffff);
    assert_eq!(read(&d, R_CALFACT), 0x007f_007f, "two seven-bit factors");
}

#[test]
fn byte_and_halfword_accesses_are_refused() {
    let c = adc().regs.constraints();
    for width in [Width::U8, Width::U16] {
        for offset in [R_ISR, R_CR, R_DR, CCR] {
            assert!(c.check(offset, width, MemAttrs::DEFAULT).is_err());
        }
    }
    assert!(c.check(R_CR, Width::U32, MemAttrs::DEFAULT).is_ok());
}

// -----------------------------------------------------------------------
// Enable and calibration
// -----------------------------------------------------------------------

#[test]
fn the_enable_sequence_finishes_at_each_write() {
    let d = adc();
    // Out of deep power-down, then the regulator: both stored.
    write(&d, R_CR, 0);
    assert_eq!(read(&d, R_CR), 0);
    write(&d, R_CR, CR_ADVREGEN);
    assert_eq!(read(&d, R_CR), CR_ADVREGEN);
    // The calibration is over by the driver's first poll of `ADCAL`.
    write(&d, R_CR, CR_ADVREGEN | CR_ADCAL);
    assert_eq!(read(&d, R_CR), CR_ADVREGEN, "ADCAL reads back clear");
    assert_eq!(read(&d, R_CALFACT), 0x20, "the single-ended factor");
    // And the ADC is ready by its first poll of `ADRDY`.
    assert_eq!(read(&d, R_ISR), 0);
    write(&d, R_CR, CR_ADVREGEN | CR_ADEN);
    assert_eq!(read(&d, R_CR), CR_ADVREGEN | CR_ADEN);
    assert_eq!(read(&d, R_ISR), ISR_ADRDY);
    // `ADDIS` switches it off and reads back clear; `ADRDY` is the
    // guest's to clear.
    write(&d, R_CR, CR_ADVREGEN | CR_ADDIS);
    assert_eq!(read(&d, R_CR), CR_ADVREGEN);
    write(&d, R_ISR, ISR_ADRDY);
    assert_eq!(read(&d, R_ISR), 0);
}

#[test]
fn a_differential_calibration_fills_the_other_factor() {
    let d = adc();
    write(&d, R_CALFACT, 0x0011_0055);
    write(&d, R_CR, CR_ADVREGEN | CR_ADCALDIF | CR_ADCAL);
    assert_eq!(read(&d, R_CALFACT), 0x0020_0055, "CALFACT_D only");
    assert_eq!(read(&d, R_CR), CR_ADVREGEN | CR_ADCALDIF);
    write(&d, R_CR, CR_ADVREGEN | CR_ADCAL);
    assert_eq!(read(&d, R_CALFACT), 0x0020_0020, "then CALFACT_S");
}

#[test]
fn a_disabled_adc_ignores_adstart_and_the_injected_commands_do_nothing() {
    let d = adc();
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    assert_eq!(read(&d, R_CR), CR_ADVREGEN);
    assert_eq!(read(&d, R_ISR), 0, "no conversion");
    enable(&d, 0);
    // `JADSTART` and `JADSTP`, bits 3 and 5.
    write(&d, R_CR, CR_ADVREGEN | (1 << 3) | (1 << 5));
    assert_eq!(read(&d, R_CR), CR_ADVREGEN | CR_ADEN);
    assert_eq!(read(&d, R_ISR), ISR_ADRDY);
    assert_eq!(read(&d, R_JDR1), 0);
}

// -----------------------------------------------------------------------
// Conversions
// -----------------------------------------------------------------------

#[test]
fn a_single_conversion_sets_eoc_and_eos_and_reading_dr_clears_eoc() {
    let d = adc();
    enable(&d, 0);
    write(&d, R_SQR1, sqr1(&[14]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    assert_eq!(
        read(&d, R_ISR),
        ISR_ADRDY | ISR_EOSMP | ISR_EOC | ISR_EOS,
        "done at the write"
    );
    assert_eq!(
        read(&d, R_CR),
        CR_ADVREGEN | CR_ADEN,
        "ADSTART cleared itself at the end of the sequence"
    );
    // 1950 mV against 3000 mV, twelve bits.
    assert_eq!(read(&d, R_DR), 2662);
    assert_eq!(read(&d, R_ISR), ISR_ADRDY | ISR_EOSMP | ISR_EOS);
    assert_eq!(read(&d, R_DR), 2662, "the result stays in DR");
    // The flags are write-one-to-clear, and a zero clears nothing.
    write(&d, R_ISR, 0);
    assert_eq!(read(&d, R_ISR), ISR_ADRDY | ISR_EOSMP | ISR_EOS);
    write(&d, R_ISR, ISR_EOSMP | ISR_EOS);
    assert_eq!(read(&d, R_ISR), ISR_ADRDY);
}

#[test]
fn a_channel_reads_its_millivolts_against_vdda() {
    let d = adc();
    enable(&d, 0);
    enable(&d, ADC2);
    enable(&d, ADC3);
    assert_eq!(convert(&d, 0, 14), 2662);
    assert_eq!(convert(&d, ADC2, 14), 2662, "ADC2 has a list of its own");
    assert_eq!(convert(&d, ADC3, 6), 410, "300 mV");
    assert_eq!(convert(&d, 0, 3), 0, "a listed channel at 0 mV");

    // The same pin on a 3.3 V supply reads lower, and a level above the
    // supply saturates.
    let d = Adc123::build(Config {
        vdda_mv: 3300,
        channels: [vec![0, 1950, 5000], Vec::new(), Vec::new()],
        ..Config::default()
    });
    enable(&d, 0);
    assert_eq!(convert(&d, 0, 1), 2420);
    assert_eq!(convert(&d, 0, 2), 4095);
}

#[test]
fn a_channel_no_list_covers_reads_mid_scale_or_default_mv() {
    let d = adc();
    enable(&d, 0);
    enable(&d, ADC3);
    assert_eq!(convert(&d, 0, 15), 0x800, "past the end of adc1-mv");
    assert_eq!(convert(&d, ADC3, 31), 0x800);

    let d = Adc123::build(Config {
        default_mv: Some(750),
        ..Config::default()
    });
    enable(&d, ADC2);
    assert_eq!(convert(&d, ADC2, 9), 1024, "a quarter of 3000 mV");
}

#[test]
fn adc1_channel_0_is_vrefint_while_vrefen_is_set() {
    let d = adc();
    enable(&d, 0);
    enable(&d, ADC2);
    assert_eq!(convert(&d, 0, 0), 0, "the buffer is off");
    write(&d, CCR, CCR_VREFEN);
    // 1.212 V at 3.0 V: the calibration word `st.devinfo` places.
    assert_eq!(convert(&d, 0, 0), 0x676);
    // ADC2's channel 0 is an ordinary one.
    assert_eq!(convert(&d, ADC2, 0), 0);

    // On another supply the reference reads what lets firmware compute
    // that supply back: 3000 mV × 0x676 / 1504 = 3299 mV.
    let d = Adc123::build(Config {
        vdda_mv: 3300,
        ..Config::default()
    });
    enable(&d, 0);
    write(&d, CCR, CCR_VREFEN);
    assert_eq!(convert(&d, 0, 0), 1504);
}

/// A block whose ADC1 and ADC3 have a sensor level on channel 17 and a
/// battery on channel 18, and whose ADC2 has DAC levels in the same places.
fn with_sensors() -> Adc123 {
    let mut levels = alloc::vec![0u32; 19];
    levels[17] = 750; // the sensor's VTS
    levels[18] = 3000; // the battery itself, before the bridge
    let mut dac = alloc::vec![0u32; 19];
    dac[17] = 1500;
    dac[18] = 2250;
    let d = Adc123::build(Config {
        channels: [levels.clone(), dac, levels],
        ..Config::default()
    });
    enable(&d, 0);
    enable(&d, ADC2);
    enable(&d, ADC3);
    d
}

#[test]
fn the_temperature_sensor_is_connected_only_while_ch17sel_is_set() {
    let d = with_sensors();
    assert_eq!(convert(&d, 0, 17), 0, "the switch is open");
    assert_eq!(convert(&d, ADC3, 17), 0);
    // The other two enables do not close this one.
    write(&d, CCR, CCR_VREFEN | CCR_CH18SEL);
    assert_eq!(convert(&d, 0, 17), 0);
    write(&d, CCR, CCR_CH17SEL);
    assert_eq!(convert(&d, 0, 17), 1024, "750 mV at 3000");
    assert_eq!(convert(&d, ADC3, 17), 1024);
    write(&d, CCR, 0);
    assert_eq!(convert(&d, 0, 17), 0, "and open again");
}

#[test]
fn vbat_is_connected_only_while_ch18sel_is_set_and_through_a_divide_by_three() {
    let d = with_sensors();
    assert_eq!(convert(&d, 0, 18), 0, "the bridge is off");
    assert_eq!(convert(&d, ADC3, 18), 0);
    write(&d, CCR, CCR_VREFEN | CCR_CH17SEL);
    assert_eq!(convert(&d, 0, 18), 0);
    write(&d, CCR, CCR_CH18SEL);
    // 3000 mV of battery is 1000 mV at the converter: a third of scale.
    assert_eq!(convert(&d, 0, 18), 1365);
    assert_eq!(convert(&d, ADC3, 18), 1365);
    write(&d, CCR, 0);
    assert_eq!(convert(&d, ADC3, 18), 0);

    // A battery above VDDA is what the bridge is for: 3.6 V on a 3.0 V
    // supply still converts, as 1.2 V.
    let mut levels = alloc::vec![0u32; 19];
    levels[18] = 3600;
    let d = Adc123::build(Config {
        channels: [levels, Vec::new(), Vec::new()],
        ..Config::default()
    });
    enable(&d, 0);
    write(&d, CCR, CCR_CH18SEL);
    assert_eq!(convert(&d, 0, 18), 1638);
}

#[test]
fn adc2_channels_17_and_18_ignore_the_sensor_enables() {
    // They are DAC1's internal outputs, not the sensor and the battery.
    let d = with_sensors();
    assert_eq!(convert(&d, ADC2, 17), 2048);
    assert_eq!(convert(&d, ADC2, 18), 3071);
    write(&d, CCR, CCR_CH17SEL | CCR_CH18SEL);
    assert_eq!(convert(&d, ADC2, 17), 2048);
    assert_eq!(convert(&d, ADC2, 18), 3071, "and no bridge");
}

#[test]
fn the_oversampler_sums_shifts_and_truncates() {
    let d = adc();
    enable(&d, 0);
    let rovse = |ovsr: u32, ovss: u32| {
        CFGR2_ROVSE | (ovsr << CFGR2_OVSR_SHIFT) | (ovss << CFGR2_OVSS_SHIFT)
    };
    // Sixteen conversions shifted back by four: the same twelve bits.
    write(&d, R_CFGR2, rovse(3, 4));
    assert_eq!(convert(&d, 0, 14), 2662);
    // Sixteen conversions unshifted: sixteen bits of result.
    write(&d, R_CFGR2, rovse(3, 0));
    assert_eq!(convert(&d, 0, 14), 2662 * 16);
    // 256 conversions unshifted overflow `DR` and are cut, not clamped.
    write(&d, R_CFGR2, rovse(7, 0));
    assert_eq!(convert(&d, 0, 14), (2662 * 256) & 0xffff);
    // With `ROVSE` clear the ratio and shift mean nothing.
    write(&d, R_CFGR2, rovse(7, 3) & !CFGR2_ROVSE);
    assert_eq!(convert(&d, 0, 14), 2662);
}

/// `CFGR` with `RES` = `res` and `ALIGN` as given.
fn cfgr(res: u32, left: bool) -> u32 {
    CFGR_RESET | (res << CFGR_RES_SHIFT) | if left { CFGR_ALIGN } else { 0 }
}

#[test]
fn resolution_and_alignment_follow_figures_96_and_98() {
    // 1.95 V of 3.0 V is 0xA66 at twelve bits.
    let d = adc();
    enable(&d, 0);
    for (res, right, left) in [
        (0, 0x0a66, 0xa660),
        (1, 0x0299, 0xa640),
        (2, 0x00a6, 0xa600),
        // Six bits left-align on the byte (Figure 98).
        (3, 0x0029, 0x00a4),
    ] {
        write(&d, R_CFGR, cfgr(res, false));
        assert_eq!(convert(&d, 0, 14), right, "RES {res}, right");
        write(&d, R_CFGR, cfgr(res, true));
        assert_eq!(convert(&d, 0, 14), left, "RES {res}, left");
    }
    // The oversampler sums the reduced values and ignores `ALIGN`
    // (§18.4.30): four ten-bit 0x299s, unshifted.
    write(&d, R_CFGR, cfgr(1, true));
    write(&d, R_CFGR2, CFGR2_ROVSE | (1 << CFGR2_OVSR_SHIFT));
    assert_eq!(convert(&d, 0, 14), 0x299 * 4);
}

#[test]
fn an_offset_is_subtracted_signed_and_placed_as_figures_97_and_99_draw() {
    let d = adc();
    enable(&d, 0);
    let ofr = |channel: u32, offset: u32| OFR_EN | (channel << OFR_CH_SHIFT) | offset;
    // An offset for another channel, or one not enabled, does nothing.
    write(&d, R_OFR1, ofr(5, 0x100));
    write(&d, R_OFR2, (14 << OFR_CH_SHIFT) | 0x100);
    assert_eq!(convert(&d, 0, 14), 0x0a66);
    // The lowest enabled `OFRy` for the channel wins (§18.7.17).
    write(&d, R_OFR3, ofr(14, 0x100));
    write(&d, R_OFR4, ofr(14, 0x200));
    assert_eq!(convert(&d, 0, 14), 0x0966);
    // Past zero the result is negative, sign-extended to sixteen bits.
    write(&d, R_OFR3, ofr(14, 0xb00));
    assert_eq!(convert(&d, 0, 14), 0xff66, "-0x9A, right-aligned");
    write(&d, R_CFGR, cfgr(0, true));
    assert_eq!(convert(&d, 0, 14), 0xfb30, "-0x9A, the sign in bit 15");
    // Eight bits: (0xA60 - 0x100) >> 4.
    write(&d, R_OFR3, ofr(14, 0x100));
    write(&d, R_CFGR, cfgr(2, false));
    assert_eq!(convert(&d, 0, 14), 0x0096);
    write(&d, R_CFGR, cfgr(2, true));
    assert_eq!(convert(&d, 0, 14), 0x4b00);
    // Six bits: (0xA40 - 0xB00) >> 6 is -3.
    write(&d, R_OFR3, ofr(14, 0xb00));
    write(&d, R_CFGR, cfgr(3, false));
    assert_eq!(convert(&d, 0, 14), 0xfffd);
    write(&d, R_CFGR, cfgr(3, true));
    assert_eq!(convert(&d, 0, 14), 0xfffa);
    // The oversampler ignores offsets (§18.4.26): one 0x29, doubled.
    write(&d, R_CFGR2, CFGR2_ROVSE);
    assert_eq!(convert(&d, 0, 14), 0x29 * 2);
}

#[test]
fn writing_deeppwd_clears_advregen() {
    let d = adc();
    write(&d, R_CR, CR_ADVREGEN);
    assert_eq!(read(&d, R_CR), CR_ADVREGEN);
    // RM0351 §18.4.6: back into deep power-down, regulator off.
    write(&d, R_CR, CR_DEEPPWD | CR_ADVREGEN);
    assert_eq!(read(&d, R_CR), CR_DEEPPWD);
    write(&d, R_CR, CR_ADVREGEN);
    assert_eq!(read(&d, R_CR), CR_ADVREGEN, "and out of it again");
}

#[test]
fn a_sequence_delivers_one_conversion_per_dr_read_and_eos_with_the_last() {
    let d = Adc123::build(Config {
        channels: [
            vec![0, 100, 200, 300, 400, 500, 600],
            Vec::new(),
            Vec::new(),
        ],
        ..Config::default()
    });
    enable(&d, 0);
    // Six conversions: SQ1–SQ4 in SQR1, SQ5 and SQ6 in SQR2.
    write(&d, R_SQR1, (sqr1(&[6, 5, 4, 3]) & !SQR1_L_MASK) | 5);
    write(&d, R_SQR2, 2 | (1 << SQ_STRIDE));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    let code = |mv: u32| d.config().code(mv);
    for (n, mv) in [600, 500, 400, 300, 200, 100].into_iter().enumerate() {
        let isr = read(&d, R_ISR);
        assert_ne!(isr & ISR_EOC, 0, "conversion {n}");
        assert_eq!(isr & ISR_EOS != 0, n == 5, "EOS with the last only");
        assert_eq!(
            read(&d, R_CR) & CR_ADSTART != 0,
            n != 5,
            "ADSTART until then"
        );
        assert_eq!(read(&d, R_DR), code(mv), "conversion {n}");
    }
    assert_eq!(read(&d, R_ISR) & ISR_EOC, 0, "and nothing after it");
}

#[test]
fn the_sequencer_fields_reach_sq16() {
    let mut adc = Adc::reset();
    adc.sqr = [
        sqr1(&[1, 2, 3, 4]) | 15,
        5 | (6 << 6) | (7 << 12) | (8 << 18) | (9 << 24),
        10 | (11 << 6) | (12 << 12) | (13 << 18) | (14 << 24),
        15 | (16 << 6),
    ];
    assert_eq!(adc.last_rank(), 15);
    for rank in 0..16 {
        assert_eq!(adc.channel(rank), rank + 1, "SQ{}", rank + 1);
    }
}

#[test]
fn continuous_mode_converts_again_on_each_dr_read_until_adstp() {
    let d = adc();
    enable(&d, 0);
    write(&d, R_CFGR, CFGR_CONT);
    write(&d, R_SQR1, sqr1(&[14, 3]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    for _ in 0..3 {
        assert_ne!(read(&d, R_ISR) & ISR_EOC, 0);
        assert_eq!(read(&d, R_DR), 2662, "channel 14");
        assert_ne!(read(&d, R_ISR) & (ISR_EOC | ISR_EOS), 0);
        assert_eq!(read(&d, R_DR), 0, "channel 3, and around again");
        assert_ne!(read(&d, R_CR) & CR_ADSTART, 0, "still running");
    }
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTP);
    assert_eq!(
        read(&d, R_CR),
        CR_ADVREGEN | CR_ADEN,
        "both read back clear"
    );
    write(&d, R_ISR, ISR_EOC | ISR_EOS);
    read(&d, R_DR);
    assert_eq!(read(&d, R_ISR) & ISR_EOC, 0, "stopped: no new conversion");
}

#[test]
fn adstart_during_a_sequence_does_not_restart_it() {
    let d = adc();
    enable(&d, 0);
    write(&d, R_SQR1, sqr1(&[14, 3]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    assert_eq!(read(&d, R_DR), 2662);
    assert_eq!(read(&d, R_DR), 0, "the second rank, not the first again");
}

// -----------------------------------------------------------------------
// The common status and the interrupts
// -----------------------------------------------------------------------

#[test]
fn csr_mirrors_adc1_and_adc2() {
    let d = adc();
    enable(&d, 0);
    assert_eq!(read(&d, CSR), ISR_ADRDY);
    enable(&d, ADC2);
    write(&d, ADC2 + R_SQR1, sqr1(&[14]));
    write(&d, ADC2 + R_CR, CR_ADVREGEN | CR_ADSTART);
    assert_eq!(
        read(&d, CSR),
        ISR_ADRDY | ((ISR_ADRDY | ISR_EOSMP | ISR_EOC | ISR_EOS) << 16)
    );
    // ADC3 is not in it.
    let before = read(&d, CSR);
    enable(&d, ADC3);
    assert_eq!(read(&d, CSR), before);
}

#[test]
fn each_adc_has_an_interrupt_that_follows_isr_and_ier() {
    let d = adc();
    let probes = watch(&d);
    enable(&d, 0);
    enable(&d, ADC3);
    assert!(!probes[0].high(), "ADRDY is set but not enabled");
    write(&d, R_IER, ISR_EOC);
    write(&d, ADC3 + R_IER, 0xffff_ffff);
    assert_eq!(read(&d, ADC3 + R_IER), 0x7ff, "eleven enables");
    assert!(probes[2].high(), "ADC3's ADRDY, now enabled");
    assert!(!probes[0].high() && !probes[1].high());

    write(&d, R_SQR1, sqr1(&[14]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    assert!(probes[0].high(), "end of conversion");
    assert_eq!(d.irq_level(0), Level::High);
    read(&d, R_DR);
    assert!(!probes[0].high(), "taking the result drops it");

    write(&d, ADC3 + R_ISR, ISR_ADRDY);
    assert!(!probes[2].high());
    assert_eq!(d.irq_level(1), Level::Low);
}

#[test]
fn the_outputs_are_three_and_the_gate_adds_two_inputs() {
    let d = adc();
    let id = WireId::new(9);
    let dummy = || WireSource::new(Wire::builder().source(id).build_shared(), id);
    assert!(Device::connect(&d, "irq", dummy()).is_err());
    for pin in PINS {
        assert_eq!(schema().port_named(pin).map(|p| p.dir), Some(PortDir::Out));
        assert!(Device::sink(&d, pin, &[id]).is_none(), "an output");
    }
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema().port_named(pin).is_some());
        assert!(Device::sink(&d, pin, &[id]).is_some());
    }
}

// -----------------------------------------------------------------------
// `MemAttrs::debug`
// -----------------------------------------------------------------------

#[test]
fn a_debug_read_of_dr_neither_clears_eoc_nor_advances_the_sequence() {
    let d = adc();
    enable(&d, 0);
    write(&d, R_SQR1, sqr1(&[14, 3]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    let before = *d.regs.state.lock();
    for _ in 0..10 {
        assert_eq!(peek(&d, R_DR), 2662);
        assert_ne!(peek(&d, R_ISR) & ISR_EOC, 0);
    }
    assert_eq!(
        *d.regs.state.lock(),
        before,
        "a memory window moved nothing"
    );
    // The guest then gets the result the debugger was looking at, and
    // the next rank after it.
    assert_eq!(read(&d, R_DR), 2662);
    assert_eq!(read(&d, R_DR), 0);
}

#[test]
fn a_debug_write_is_refused() {
    let d = adc();
    enable(&d, 0);
    let start = (CR_ADVREGEN | CR_ADSTART).to_le_bytes();
    assert!(d.regs.write(R_CR, &start, MemAttrs::DEBUG).is_err());
    assert!(d.regs.write(R_ISR, &[0xff; 4], MemAttrs::DEBUG).is_err());
    assert_eq!(read(&d, R_ISR), ISR_ADRDY, "nothing started or cleared");
}

// -----------------------------------------------------------------------
// The clock gate and reset
// -----------------------------------------------------------------------

#[test]
fn a_gated_block_reads_zero_converts_nothing_and_drops_writes() {
    let d = adc();
    enable(&d, 0);
    write(&d, R_SQR1, sqr1(&[14]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    let before = *d.regs.state.lock();
    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("`enable`");
    assert_eq!(read(&d, R_CR), 0);
    assert_eq!(read(&d, R_DR), 0);
    write(&d, R_ISR, ISR_MASK);
    write(&d, ADC2 + R_CR, CR_ADEN);
    assert_eq!(*d.regs.state.lock(), before, "nothing reached the block");
    pin.sink.set_level(id, 0, Level::High);
    assert_ne!(read(&d, R_ISR) & ISR_EOC, 0, "the result was kept");
    assert_eq!(read(&d, R_DR), 2662);
}

#[test]
fn the_reset_pin_and_device_reset_restore_the_reset_values() {
    let d = adc();
    let probes = watch(&d);
    enable(&d, 0);
    write(&d, R_IER, ISR_ADRDY);
    write(&d, CCR, CCR_VREFEN);
    assert!(probes[0].high());
    let id = WireId::new(2);
    let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("`reset`");
    pin.sink.set_level(id, 0, Level::High);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(*d.regs.state.lock(), State::reset());
    assert!(!probes[0].high());

    enable(&d, ADC3);
    write(&d, ADC3 + R_SQR1, sqr1(&[6]));
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(*d.regs.state.lock(), State::reset());
    // What is on the pins is not the block's to reset.
    enable(&d, ADC3);
    assert_eq!(convert(&d, ADC3, 6), 410);
}

// -----------------------------------------------------------------------
// Snapshots and properties
// -----------------------------------------------------------------------

fn snapshot(d: &Adc123) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("adc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("adc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(d: &Adc123, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("adc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(d, &mut chunk.reader())
}

#[test]
fn a_snapshot_round_trips_to_an_identical_state() {
    let saved = adc();
    enable(&saved, 0);
    enable(&saved, ADC3);
    write(&saved, CCR, CCR_VREFEN | 0x0001_0000);
    write(&saved, R_IER, ISR_EOC);
    write(&saved, R_CFGR, CFGR_CONT);
    write(&saved, R_CFGR2, CFGR2_ROVSE | (1 << CFGR2_OVSR_SHIFT));
    write(&saved, R_SQR1, sqr1(&[14, 0, 3]));
    write(&saved, R_SQR3, 0x0123_4567);
    write(&saved, R_CR, CR_ADVREGEN | CR_ADSTART);
    read(&saved, R_DR);
    for (n, offset) in [
        R_SMPR1, R_SMPR2, R_TR1, R_TR2, R_TR3, R_JSQR, R_OFR1, R_OFR2, R_OFR3, R_OFR4, R_AWD2CR,
        R_AWD3CR, R_DIFSEL,
    ]
    .into_iter()
    .enumerate()
    {
        write(&saved, ADC2 + offset, 0xa5a5_0000 | n as u32);
    }
    write(&saved, ADC3 + R_CALFACT, 0x0012_0034);
    let bytes = snapshot(&saved);

    let restored = adc();
    let probes = watch(&restored);
    restore(&restored, &bytes).unwrap();
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    assert_eq!(after.adc[0].rank, 1, "mid-sequence");
    assert!(probes[0].high(), "the pending EOC survives and is driven");
    assert_eq!(snapshot(&restored), bytes, "the state hash");
    // And the sequence goes on from where it was: rank 2, then around.
    assert_eq!(read(&restored, R_DR), read(&saved, R_DR));
    assert_eq!(read(&restored, R_DR), read(&saved, R_DR));
    assert_eq!(snapshot(&restored), snapshot(&saved));
}

#[test]
fn a_snapshot_no_write_could_produce_is_refused() {
    let d = adc();
    let mut shape = MachineShape::new();
    shape.add_device("adc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("adc", CLASS_NAME, STATE_VERSION).unwrap();
        // `ISR` with a flag the register does not have.
        chunk.write_u32(1 << 11).unwrap();
        for _ in 1..(3 * 25 + 1) {
            chunk.write_u32(0).unwrap();
        }
    }
    let bytes = w.to_vec().unwrap();
    assert!(restore(&d, &bytes).is_err());
    assert_eq!(*d.regs.state.lock(), State::reset(), "and left untouched");
}

#[test]
fn the_adcs_property_leaves_the_upper_files_out() {
    let d = Adc123::new(&Props::new().with("adcs", 1u64)).unwrap();
    let mut buf = [0u8; 4];
    assert_eq!(read(&d, R_CR), CR_RESET);
    for base in [ADC2, ADC3] {
        assert!(
            d.regs
                .read(base + R_CR, &mut buf, MemAttrs::DEFAULT)
                .is_err()
        );
        assert!(d.regs.write(base + R_CR, &buf, MemAttrs::DEFAULT).is_err());
    }
    enable(&d, 0);
    assert_eq!(read(&d, CSR), ISR_ADRDY, "the common block is still there");
}

#[test]
fn the_class_takes_its_levels_from_properties() {
    let list = |mv: &[u64]| Value::List(mv.iter().map(|v| Value::Uint(*v)).collect());
    let d = Adc123::new(
        &Props::new()
            .with("vdda-mv", 3300u64)
            .with("vrefint-mv", 1200u64)
            .with("default-mv", 100u64)
            .with("adc1-mv", list(&[0, 1650]))
            .with("adc3-mv", list(&[3300])),
    )
    .unwrap();
    assert_eq!(
        *d.config(),
        Config {
            adcs: 3,
            vdda_mv: 3300,
            vrefint_mv: 1200,
            default_mv: Some(100),
            channels: [vec![0, 1650], Vec::new(), vec![3300]],
            ..Config::default()
        }
    );
    enable(&d, 0);
    enable(&d, ADC3);
    assert_eq!(convert(&d, 0, 1), 0x800);
    assert_eq!(convert(&d, ADC3, 0), 4095);
    assert_eq!(convert(&d, ADC3, 1), 124, "default-mv");

    assert_eq!(
        *Adc123::new(&Props::new()).unwrap().config(),
        Config::default()
    );
    assert!(Adc123::new(&Props::new().with("clock", 80_000_000u64)).is_ok());
}

#[test]
fn properties_out_of_range_are_refused() {
    let list = |mv: &[u64]| Value::List(mv.iter().map(|v| Value::Uint(*v)).collect());
    for props in [
        Props::new().with("adcs", 0u64),
        Props::new().with("adcs", 4u64),
        Props::new().with("vdda-mv", 0u64),
        Props::new().with("vdda-mv", 1_000_000u64),
        Props::new().with("default-mv", 1_000_000u64),
        Props::new().with("adc1-mv", list(&[1_000_000])),
        Props::new().with("adc1-mv", list(&[0; 33])),
        Props::new().with("adc1-mv", 5u64),
        Props::new().with("adc1-mv", Value::List(vec![Value::Bool(true)])),
        Props::new().with("adcs", 2u64).with("adc3-mv", list(&[1])),
        Props::new().with("channels", 19u64),
    ] {
        assert!(Adc123::new(&props).is_err(), "{props:?}");
    }
}

// -----------------------------------------------------------------------
// The H7 (RM0433 §25)
// -----------------------------------------------------------------------

const H7_CR_ADCAL_LIN: u32 = CR_ADCAL | H7_CR_ADCALLIN;

fn list(mv: &[(usize, u64)]) -> Value {
    let len = mv.iter().map(|(n, _)| n + 1).max().unwrap_or(0);
    let mut out = vec![Value::Uint(0); len];
    for (n, v) in mv {
        out[*n] = Value::Uint(*v);
    }
    Value::List(out)
}

/// An H7 ADC1/ADC2 block, 1.65 V on ADC1's channel 5 and 0.825 V on
/// ADC2's channel 3, at the default 3.3 V supply.
fn h7() -> Adc123 {
    Adc123::new(
        &Props::new()
            .with("variant", "h7")
            .with("adcs", 2u64)
            .with("adc1-mv", list(&[(5, 1650)]))
            .with("adc2-mv", list(&[(3, 825)])),
    )
    .unwrap()
}

/// The H7's ADC3, placed apart with its own common block.
fn h7_adc3() -> Adc123 {
    Adc123::new(
        &Props::new()
            .with("variant", "h7")
            .with("first", 3u64)
            .with("adc3-mv", list(&[(4, 3300), (17, 3000), (18, 620)])),
    )
    .unwrap()
}

/// RM0433 §25.4.6–§25.4.9 as ST's HAL runs it: leave deep power-down,
/// start the regulator and wait for `LDORDY`, calibrate with linearity,
/// enable and wait for `ADRDY`.
fn h7_enable(d: &Adc123, base: u64) {
    write(d, base + R_CR, 0);
    write(d, base + R_CR, CR_ADVREGEN | H7_CR_BOOST);
    assert_ne!(read(d, base + R_ISR) & H7_ISR_LDORDY, 0, "LDORDY");
    write(d, base + R_CR, CR_ADVREGEN | H7_CR_BOOST | H7_CR_ADCAL_LIN);
    assert_eq!(read(d, base + R_CR) & CR_ADCAL, 0, "ADCAL is over");
    // `SET_BIT(CR, ADEN)`: a read-modify-write, as every driver does.
    write(d, base + R_CR, read(d, base + R_CR) | CR_ADEN);
    assert_ne!(read(d, base + R_ISR) & ISR_ADRDY, 0, "ADRDY");
}

fn h7_convert(d: &Adc123, base: u64, channel: u32) -> u32 {
    write(d, base + R_SQR1, sqr1(&[channel]));
    write(d, base + R_CR, CR_ADVREGEN | CR_ADSTART);
    assert_ne!(read(d, base + R_ISR) & ISR_EOC, 0, "EOC");
    read(d, base + R_DR)
}

#[test]
fn h7_reset_values_are_rm0433s() {
    let d = h7();
    for base in [0, ADC2] {
        assert_eq!(read(&d, base + R_CR), 0x2000_0000, "deep power-down");
        assert_eq!(read(&d, base + R_CFGR), 0x8000_0000, "JQDIS");
        for offset in [H7_HTR1, H7_HTR2, H7_HTR3] {
            assert_eq!(read(&d, base + offset), 0x03ff_ffff, "{offset:#x}");
        }
        for offset in [
            R_ISR,
            R_IER,
            R_CFGR2,
            R_SMPR1,
            R_SMPR2,
            H7_PCSEL,
            H7_LTR1,
            H7_LTR2,
            H7_LTR3,
            R_SQR1,
            R_SQR4,
            R_DR,
            R_JSQR,
            R_OFR1,
            R_OFR4,
            R_JDR1,
            R_AWD2CR,
            R_AWD3CR,
            H7_DIFSEL,
            H7_CALFACT,
            H7_CALFACT2,
        ] {
            assert_eq!(read(&d, base + offset), 0, "{offset:#x}");
        }
    }
    for offset in [CSR, CCR, CDR, CSR + H7_C_CDR2] {
        assert_eq!(read(&d, offset), 0);
    }
    let mut buf = [0u8; 4];
    for offset in [0x28, 0x2c, 0x44, 0xa8, 0xac, 0xcc, 0x304, 0x314, ADC3] {
        assert!(
            d.regs.read(offset, &mut buf, MemAttrs::DEFAULT).is_err(),
            "{offset:#x}"
        );
    }
    assert_eq!(d.config().variant, Variant::H7);
    assert_eq!(d.config().vdda_mv, 3300, "VREFINT_CAL's supply");
}

#[test]
fn h7_registers_read_back_as_written() {
    let d = h7();
    for (offset, value) in [
        (H7_PCSEL, 0x000f_ffff),
        (H7_LTR1, 0x0123_4567),
        (H7_HTR2, 0x0000_1234),
        (H7_LTR3, 0x0000_0042),
        (H7_DIFSEL, 0x0000_0300),
        (R_CFGR2, 0xf3ff_7fe3),
    ] {
        write(&d, ADC2 + offset, value);
        assert_eq!(read(&d, ADC2 + offset), value, "{offset:#x}");
    }
    write(&d, H7_CALFACT, u32::MAX);
    assert_eq!(read(&d, H7_CALFACT), 0x07ff_07ff);
    write(&d, H7_CALFACT2, u32::MAX);
    assert_eq!(read(&d, H7_CALFACT2), 0x3fff_ffff);
    // `LDORDY` is the hardware's, not the guest's to clear.
    write(&d, R_CR, CR_ADVREGEN);
    write(&d, R_ISR, u32::MAX);
    assert_eq!(read(&d, R_ISR), H7_ISR_LDORDY);
    write(&d, R_CR, CR_DEEPPWD);
    assert_eq!(read(&d, R_ISR), 0, "the regulator is off");
    assert_eq!(read(&d, R_CR), CR_DEEPPWD);
}

#[test]
fn h7_calibration_fills_both_factors_and_the_linearity_words() {
    let d = h7();
    h7_enable(&d, 0);
    let cr = read(&d, R_CR);
    assert_eq!(cr & H7_CR_LINCALRDY, H7_CR_LINCALRDY, "all six words ready");
    assert_eq!(cr & H7_CR_BOOST, H7_CR_BOOST, "BOOST[1:0] kept");
    assert_eq!(read(&d, H7_CALFACT), CALFACT_VALUE);
    // A guest clearing LINCALRDYW1 to read the first word sees it clear.
    write(&d, R_CR, (cr & !CR_ADEN) & !(1 << 22));
    assert_eq!(read(&d, R_CR) & H7_CR_LINCALRDY, 0x3e << 22);
    write(&d, R_CR, CR_ADVREGEN | CR_ADCALDIF | CR_ADCAL);
    assert_eq!(read(&d, H7_CALFACT), CALFACT_VALUE | (CALFACT_VALUE << 16));
}

#[test]
fn h7_converts_sixteen_bits_and_res_narrows_it() {
    let d = h7();
    h7_enable(&d, 0);
    h7_enable(&d, ADC2);
    // 1.65 V of 3.3 V is half of 0xFFFF, rounded.
    assert_eq!(h7_convert(&d, 0, 5), 0x8000);
    assert_eq!(h7_convert(&d, ADC2, 3), 0x4000);
    // A channel no list covers is mid-scale, whatever the ADC.
    assert_eq!(h7_convert(&d, 0, 19), 0x8000, "ADC1 has no VREFINT");
    for (res, value) in [
        (0b001, 0x2000),
        (0b101, 0x2000),
        (0b010, 0x0800),
        (0b110, 0x0800),
        (0b011, 0x0200),
        (0b100, 0x0080),
        (0b111, 0x0080),
    ] {
        write(&d, R_CFGR, CFGR_RESET | (res << H7_CFGR_RES_SHIFT));
        assert_eq!(h7_convert(&d, 0, 5), value, "RES {res:#05b}");
    }
}

#[test]
fn h7_offset_lshift_and_oversampling() {
    let d = h7();
    h7_enable(&d, 0);
    // An offset is enabled by a non-zero OFFSET and is signed.
    write(&d, R_OFR2, (5 << OFR_CH_SHIFT) | 0x9000);
    assert_eq!(h7_convert(&d, 0, 5), (-0x1000i32).cast_unsigned());
    write(&d, R_OFR2, H7_OFR_SSATE | (5 << OFR_CH_SHIFT) | 0x0001);
    // OFFSET zero: OFR1 is disabled even though it names the channel.
    write(&d, R_OFR1, 5 << OFR_CH_SHIFT);
    assert_eq!(h7_convert(&d, 0, 5), 0x7fff, "saturated to sixteen bits");
    write(&d, R_OFR2, 0);
    // LSHIFT moves the result left.
    write(&d, R_CFGR2, 4 << H7_CFGR2_LSHIFT_SHIFT);
    assert_eq!(h7_convert(&d, 0, 5), 0x8_0000);
    // 16x oversampling, shifted right by four: the conversion again.
    write(
        &d,
        R_CFGR2,
        CFGR2_ROVSE | (15 << H7_CFGR2_OSVR_SHIFT) | (4 << CFGR2_OVSS_SHIFT),
    );
    assert_eq!(h7_convert(&d, 0, 5), 0x8000);
    write(&d, R_CFGR2, CFGR2_ROVSE | (1023 << H7_CFGR2_OSVR_SHIFT));
    assert_eq!(h7_convert(&d, 0, 5), 0x8000 * 1024, "a 26-bit DR");
}

#[test]
fn h7_adc3_internal_channels_follow_ccr() {
    let d = h7_adc3();
    h7_enable(&d, 0);
    for channel in [17, 18, 19] {
        assert_eq!(h7_convert(&d, 0, channel), 0, "channel {channel} is open");
    }
    write(&d, CCR, CCR_VREFEN | H7_CCR_TSEN | H7_CCR_VBATEN);
    // VREFINT's 1212 mV, VSENSE's 620 mV, and 3.0 V of VBAT through /4.
    assert_eq!(h7_convert(&d, 0, 19), 24069);
    assert_eq!(h7_convert(&d, 0, 18), 12313);
    assert_eq!(h7_convert(&d, 0, 17), 14894);
    assert_eq!(h7_convert(&d, 0, 4), 0xffff, "a pad at full scale");
    assert_eq!(read(&d, CSR) & ISR_ADRDY, ISR_ADRDY, "its own CSR");
}

#[test]
fn h7_adc3_is_a_block_of_its_own() {
    let d = h7_adc3();
    assert_eq!(d.config().first, 2);
    assert_eq!(d.config().adcs, 1);
    let mut buf = [0u8; 4];
    assert!(
        d.regs
            .read(ADC2 + R_CR, &mut buf, MemAttrs::DEFAULT)
            .is_err()
    );
    let id = WireId::new(9);
    let dummy = || WireSource::new(Wire::builder().source(id).build_shared(), id);
    assert!(Device::connect(&d, ADC3_IRQ_PIN, dummy()).is_ok());
    assert!(Device::connect(&d, ADC3_DMA_PIN, dummy()).is_ok());
    assert!(Device::connect(&d, ADC1_IRQ_PIN, dummy()).is_err());
    assert!(Device::connect(&d, ADC2_DMA_PIN, dummy()).is_err());
    for props in [
        Props::new()
            .with("variant", "h7")
            .with("first", 3u64)
            .with("adcs", 2u64),
        Props::new()
            .with("variant", "h7")
            .with("first", 3u64)
            .with("adc1-mv", list(&[(1, 1)])),
        Props::new().with("first", 3u64),
        Props::new().with("variant", "f4"),
        Props::new().with("variant", "h7").with("first", 0u64),
    ] {
        assert!(Adc123::new(&props).is_err(), "{props:?}");
    }
    assert_eq!(
        Adc123::new(&Props::new().with("variant", "h7").with("first", 2u64))
            .unwrap()
            .config()
            .adcs,
        2,
        "ADC2 and ADC3"
    );
}

#[test]
fn h7_dmngt_raises_a_dma_request_while_dr_holds_a_result() {
    let d = h7();
    let ids = WireIdAllocator::new();
    let probes: Vec<Arc<Probe>> = DMA_PINS[..2]
        .iter()
        .map(|pin| {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(&d, pin, WireSource::new(wire, id)).expect("a DMA output");
            probe
        })
        .collect();
    h7_enable(&d, 0);
    // DMNGT = 00: DR only.
    write(&d, R_SQR1, sqr1(&[5]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    assert!(!probes[0].high());
    assert_eq!(d.dma_level(0), Level::Low);
    read(&d, R_DR);
    // DMNGT = 11, circular: a two-rank sequence asks once per result.
    write(&d, R_CFGR, CFGR_RESET | 0b11);
    write(&d, R_SQR1, sqr1(&[5, 3]));
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    assert!(probes[0].high(), "the first result");
    assert_eq!(peek(&d, R_DR), 0x8000);
    assert!(probes[0].high(), "a debug read takes nothing");
    assert_eq!(read(&d, R_DR), 0x8000);
    assert!(probes[0].high(), "the second result");
    read(&d, R_DR);
    assert!(!probes[0].high(), "the sequence is over");
    assert!(!probes[1].high(), "ADC2 asked for nothing");
    // DMNGT = 10 (DFSDM) is not a DMA request.
    write(&d, R_CFGR, CFGR_RESET | 0b10);
    write(&d, R_CR, CR_ADVREGEN | CR_ADSTART);
    assert!(!probes[0].high());

    // The L4 block has no DMA output.
    let id = WireId::new(9);
    let dummy = WireSource::new(Wire::builder().source(id).build_shared(), id);
    assert!(Device::connect(&adc(), ADC1_DMA_PIN, dummy).is_err());
}

#[test]
fn h7_a_snapshot_round_trips_to_an_identical_state() {
    let saved = h7();
    h7_enable(&saved, 0);
    write(&saved, CCR, CCR_VREFEN | 0x0003_0000);
    write(&saved, R_CFGR, CFGR_RESET | CFGR_CONT | 0b01);
    write(&saved, R_SQR1, sqr1(&[5, 3, 19]));
    write(&saved, R_CR, CR_ADVREGEN | CR_ADSTART);
    read(&saved, R_DR);
    for (n, offset) in [
        H7_PCSEL, H7_LTR1, H7_HTR1, H7_LTR2, H7_HTR2, H7_LTR3, H7_HTR3,
    ]
    .into_iter()
    .enumerate()
    {
        write(&saved, ADC2 + offset, 0x0015_0000 | n as u32);
    }
    write(&saved, ADC2 + H7_CALFACT2, 0x1234_5678);
    let bytes = snapshot(&saved);

    let restored = h7();
    restore(&restored, &bytes).unwrap();
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    assert_eq!(snapshot(&restored), bytes, "the state hash");
    assert_eq!(read(&restored, R_DR), read(&saved, R_DR));
    assert_eq!(snapshot(&restored), snapshot(&saved));

    // An L4 snapshot is not an H7 one: it is five words a file short.
    let l4 = snapshot(&adc());
    assert_eq!(bytes.len(), l4.len() + 3 * 5 * 4);
    assert!(restore(&h7(), &l4).is_err());
}
