//! Tests for the RP2350 HSTX.

use super::*;

use crate::core::space::MemOps;
use crate::dev::rp2::tickin::probe::watch;

const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

const CMD_RAW: u32 = 0 << 12;
const CMD_RAW_REPEAT: u32 = 1 << 12;
const CMD_TMDS: u32 = 2 << 12;
const CMD_TMDS_REPEAT: u32 = 3 << 12;
const CMD_NOP: u32 = 0xf << 12;

/// `CSR` with the shifter fields set.
fn csr(n_shifts: u32, shift: u32, clkdiv: u32, clkphase: u32) -> u32 {
    (clkdiv << 28) | (clkphase << 24) | (n_shifts << 16) | (shift << 8)
}

fn rc(dev: &Hstx, offset: u64) -> u32 {
    Ctrl(Arc::clone(&dev.core))
        .read_reg(offset, MemAttrs::DEFAULT)
        .unwrap()
}

fn wc(dev: &Hstx, offset: u64, value: u32) {
    Aliased(Arc::new(Ctrl(Arc::clone(&dev.core))))
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn rf(dev: &Hstx, offset: u64) -> u32 {
    Fifo(Arc::clone(&dev.core))
        .read_reg(offset, MemAttrs::DEFAULT)
        .unwrap()
}

fn wf(dev: &Hstx, offset: u64, value: u32) {
    Aliased(Arc::new(Fifo(Arc::clone(&dev.core))))
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn push(dev: &Hstx, word: u32) {
    wf(dev, FIFO, word);
}

fn run(dev: &Hstx, ticks: u64) {
    let now = Device::current_tick(dev);
    Device::advance_to(dev, now + ticks);
}

fn state(dev: &Hstx) -> State {
    dev.core.enter().state
}

fn outputs(dev: &Hstx, half: u32) -> u8 {
    state(dev).outputs(half, 0)
}

/// Collects the stream.
#[derive(Debug)]
struct Tape {
    runs: Mutex<Vec<Run>>,
    stops: AtomicU64,
}

impl Tape {
    fn on(dev: &Hstx) -> Arc<Tape> {
        let tape = Arc::new(Tape {
            runs: Mutex::with_rank(LockRank::LEAF, Vec::new()),
            stops: AtomicU64::new(0),
        });
        dev.hub().attach(Arc::downgrade(&tape) as Weak<dyn StreamSink>);
        tape
    }

    fn take(&self) -> Vec<Run> {
        core::mem::take(&mut *self.runs.lock())
    }

    /// The stream as one word per load.
    fn words(&self) -> Vec<u32> {
        let mut words = Vec::new();
        for run in self.take() {
            for _ in 0..run.loads {
                words.push(run.word);
            }
        }
        words
    }
}

impl StreamSink for Tape {
    fn stream(&self, _layout: &Layout, runs: &[Run]) {
        let mut tape = self.runs.lock();
        for run in runs {
            match tape.last_mut() {
                Some(last) if last.word == run.word => last.loads += run.loads,
                _ => tape.push(*run),
            }
        }
    }

    fn stopped(&self) {
        self.stops.fetch_add(1, Ordering::Relaxed);
    }
}

// -- the TMDS encoder --------------------------------------------------------

/// DVI 1.0 Figure 3-5, written out bit by bit as the flowchart reads, to
/// check the encoder against.
fn reference(d: u8, cnt: &mut i32) -> u16 {
    let bit = |v: u16, i: u32| (v >> i) & 1;
    let d = u16::from(d);
    let n1d = d.count_ones();
    let mut q_m = bit(d, 0);
    if n1d > 4 || (n1d == 4 && bit(d, 0) == 0) {
        for i in 1..8 {
            q_m |= (1 ^ bit(q_m, i - 1) ^ bit(d, i)) << i;
        }
    } else {
        for i in 1..8 {
            q_m |= (bit(q_m, i - 1) ^ bit(d, i)) << i;
        }
        q_m |= 1 << 8;
    }
    let n1 = (q_m & 0xff).count_ones() as i32;
    let n0 = 8 - n1;
    let q8 = bit(q_m, 8);
    let mut q_out;
    if *cnt == 0 || n1 == n0 {
        q_out = ((q8 ^ 1) << 9) | (q8 << 8);
        q_out |= if q8 == 1 { q_m & 0xff } else { !q_m & 0xff };
        *cnt += if q8 == 0 { n0 - n1 } else { n1 - n0 };
    } else if (*cnt > 0 && n1 > n0) || (*cnt < 0 && n0 > n1) {
        q_out = (1 << 9) | (q8 << 8) | (!q_m & 0xff);
        *cnt += 2 * i32::from(q8) + (n0 - n1);
    } else {
        q_out = (q8 << 8) | (q_m & 0xff);
        *cnt += -2 * i32::from(q8 ^ 1) + (n1 - n0);
    }
    q_out
}

#[test]
fn the_encoder_is_the_dvi_algorithm_for_every_byte_and_disparity() {
    // Every disparity a stream can reach, found by walking them.
    let mut seen = alloc::collections::BTreeSet::new();
    let mut todo = vec![0i32];
    while let Some(start) = todo.pop() {
        if !seen.insert(start) {
            continue;
        }
        for d in 0..=255u8 {
            let mut want_cnt = start;
            let want = reference(d, &mut want_cnt);
            let mut cnt = start as i8;
            let got = tmds_encode(d, &mut cnt);
            assert_eq!(got, want, "byte {d:#04x} at disparity {start}");
            assert_eq!(i32::from(cnt), want_cnt, "byte {d:#04x} at disparity {start}");
            assert_eq!(tmds_decode(got), Tmds::Data(d), "{d:#04x} decodes back");
            // Transition-minimised: at most four transitions in the nine
            // bits the first stage produces.
            let q_m = if got & 0x200 != 0 { got ^ 0xff } else { got } & 0x1ff;
            assert!(((q_m ^ (q_m >> 1)) & 0xff).count_ones() <= 4 + 1);
            todo.push(want_cnt);
        }
    }
    // DC-balanced: the disparity stays inside a small window.
    assert!(seen.iter().all(|c| (-10..=10).contains(c)), "{seen:?}");
}

#[test]
fn the_encoder_gives_the_well_known_characters() {
    let mut cnt = 0;
    assert_eq!(tmds_encode(0x00, &mut cnt), 0x100);
    assert_eq!(cnt, -8);
    assert_eq!(tmds_encode(0x00, &mut cnt), 0x3ff);
    assert_eq!(cnt, 2, "black alternates between two characters");
    assert_eq!(tmds_encode(0x00, &mut cnt), 0x100);
    let mut cnt = 0;
    assert_eq!(tmds_encode(0xff, &mut cnt), 0x200);
    assert_eq!(cnt, -8);
    assert_eq!(tmds_encode(0xff, &mut cnt), 0x0ff);
    assert_eq!(cnt, -2);
}

#[test]
fn the_control_characters_decode_as_control() {
    for (c, symbol) in TMDS_CONTROL.into_iter().enumerate() {
        assert_eq!(tmds_decode(symbol), Tmds::Control(c as u8));
        // No data character is a control character.
        for d in 0..=255u8 {
            for start in [-8i8, -2, 0, 2, 8] {
                let mut cnt = start;
                assert_ne!(tmds_encode(d, &mut cnt), symbol);
            }
        }
    }
}

// -- registers ---------------------------------------------------------------

#[test]
fn registers_reset_to_the_datasheet_values_and_mask_writes() {
    let dev = Hstx::default();
    assert_eq!(rc(&dev, CSR), 0x1005_0600);
    assert_eq!(rc(&dev, EXPAND_SHIFT), 0x0100_0100);
    assert_eq!(rc(&dev, EXPAND_TMDS), 0);
    for n in 0..8 {
        assert_eq!(rc(&dev, BIT0 + 4 * n), 0);
        wc(&dev, BIT0 + 4 * n, u32::MAX);
        assert_eq!(rc(&dev, BIT0 + 4 * n), 0x0003_1f1f);
    }
    wc(&dev, CSR, !CSR_EN);
    assert_eq!(rc(&dev, CSR), 0xff1f_1f72);
    wc(&dev, EXPAND_SHIFT, u32::MAX);
    assert_eq!(rc(&dev, EXPAND_SHIFT), 0x1f1f_1f1f);
    wc(&dev, EXPAND_TMDS, u32::MAX);
    assert_eq!(rc(&dev, EXPAND_TMDS), 0x00ff_ffff);
    // The atomic aliases.
    wc(&dev, CLR + BIT0, BIT_INV);
    assert_eq!(rc(&dev, BIT0), 0x0002_1f1f);
    wc(&dev, SET + BIT0, BIT_INV);
    assert_eq!(rc(&dev, BIT0), 0x0003_1f1f);
    assert_eq!(rc(&dev, 0x2c), 0, "a hole reads zero");
}

#[test]
fn the_fifo_holds_eight_words_and_flags_a_ninth() {
    let dev = Hstx::default();
    assert_eq!(rf(&dev, STAT), STAT_EMPTY);
    for n in 0..8 {
        assert_eq!(rf(&dev, STAT) & 0xff, n);
        push(&dev, n);
    }
    assert_eq!(rf(&dev, STAT), STAT_FULL | 8);
    push(&dev, 99);
    assert_eq!(rf(&dev, STAT), STAT_WOF | STAT_FULL | 8);
    assert_eq!(state(&dev).fifo, [0, 1, 2, 3, 4, 5, 6, 7], "the ninth is dropped");
    // `hw_clear_bits(&hstx_fifo_hw->stat, WOF)` and a plain write both clear.
    wf(&dev, CLR + STAT, STAT_WOF);
    assert_eq!(rf(&dev, STAT), STAT_FULL | 8);
    push(&dev, 99);
    wf(&dev, STAT, STAT_WOF);
    assert_eq!(rf(&dev, STAT), STAT_FULL | 8);
    assert_eq!(rf(&dev, FIFO), 0, "the data register is write-only");
    // Disabled, nothing is popped however long it waits.
    run(&dev, 1000);
    assert_eq!(rf(&dev, STAT), STAT_FULL | 8);
}

// -- the shifter and the crossbar -------------------------------------------

/// What output 0 shows over `cycles` cycles, a half cycle per bit, first in
/// bit 0.
fn sample(dev: &Hstx, cycles: u32) -> u64 {
    let mut bits = 0u64;
    for k in 0..cycles {
        run(dev, 1);
        bits |= u64::from(outputs(dev, 0) & 1) << (2 * k);
        bits |= u64::from(outputs(dev, 1) & 1) << (2 * k + 1);
    }
    bits
}

/// Every second bit of `bits`: one per cycle, for a pin that is not DDR.
fn per_cycle(bits: u64) -> u32 {
    (0..32).fold(0, |v, k| v | ((((bits >> (2 * k)) & 1) as u32) << k))
}

#[test]
fn the_datasheet_one_pin_examples_shift_as_described() {
    // §12.11.3.1, in order.
    let word = 0xc3a5_0ff1u32;

    // N_SHIFTS = 32, SHIFT = 1, SEL_P = SEL_N = 0: one bit a cycle, LSB first.
    let dev = Hstx::default();
    wc(&dev, CSR, csr(0, 1, 1, 0) | CSR_EN);
    push(&dev, word);
    assert_eq!(per_cycle(sample(&dev, 32)), word);

    // N_SHIFTS = 32, SHIFT = 31, SEL_P = SEL_N = 31: MSB first.
    let dev = Hstx::default();
    wc(&dev, BIT0, 31 | (31 << 8));
    wc(&dev, CSR, csr(0, 31, 1, 0) | CSR_EN);
    push(&dev, word);
    assert_eq!(per_cycle(sample(&dev, 32)), word.reverse_bits());

    // N_SHIFTS = 16, SHIFT = 2, SEL_P = 0, SEL_N = 1: two bits a cycle, LSB
    // first.
    let dev = Hstx::default();
    wc(&dev, BIT0, 1 << 8);
    wc(&dev, CSR, csr(16, 2, 1, 0) | CSR_EN);
    push(&dev, word);
    assert_eq!(sample(&dev, 16), u64::from(word));

    // N_SHIFTS = 16, SHIFT = 30, SEL_P = 31, SEL_N = 30: two a cycle, MSB
    // first.
    let dev = Hstx::default();
    wc(&dev, BIT0, 31 | (30 << 8));
    wc(&dev, CSR, csr(16, 30, 1, 0) | CSR_EN);
    push(&dev, word);
    assert_eq!(sample(&dev, 16), u64::from(word.reverse_bits()));

    // N_SHIFTS = 8, SHIFT = 4, SEL_P = SEL_N = 0: bits 0, 4, 8 … 28.
    let dev = Hstx::default();
    wc(&dev, CSR, csr(8, 4, 1, 0) | CSR_EN);
    push(&dev, word);
    let want = (0..8).fold(0, |v, k| v | (((word >> (4 * k)) & 1) << k));
    assert_eq!(per_cycle(sample(&dev, 8)), want);

    // N_SHIFTS = 32, SHIFT = 4: the same eight cycles, four times over.
    let dev = Hstx::default();
    wc(&dev, CSR, csr(0, 4, 1, 0) | CSR_EN);
    push(&dev, word);
    let got = per_cycle(sample(&dev, 32));
    assert_eq!(got, want * 0x0101_0101);
    assert_eq!(state(&dev).sh_left, 1, "on its last cycle");
    run(&dev, 1);
    assert_eq!(state(&dev).sh_left, 0, "and then empty, nothing having followed");
}

#[test]
fn the_layout_says_what_each_output_sends_for_a_load() {
    // The TMDS crossbar of §12.11.3.2: three lanes of ten bits, a pair each.
    let dev = Hstx::default();
    for lane in 0..3u32 {
        let sel = (lane * 10) | ((lane * 10 + 1) << 8);
        wc(&dev, BIT0 + 8 * u64::from(lane), sel);
        wc(&dev, BIT0 + 8 * u64::from(lane) + 4, sel | BIT_INV);
    }
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    let layout = state(&dev).layout();
    assert_eq!((layout.shifts(), layout.shift()), (5, 2));
    let word = 0x354 | (0x0ab << 10) | (0x155 << 20);
    assert_eq!(layout.serial(0, word), 0x354);
    assert_eq!(layout.serial(1, word), 0x354 ^ 0x3ff);
    assert_eq!(layout.serial(2, word), 0x0ab);
    assert_eq!(layout.serial(4, word), 0x155);
    // And it is what the pins do.
    push(&dev, word);
    assert_eq!(sample(&dev, 5), 0x354);
}

#[test]
fn inversion_and_an_empty_register() {
    let dev = Hstx::default();
    wc(&dev, BIT0 + 4, BIT_INV);
    assert_eq!(outputs(&dev, 0) & 3, 0b10, "disabled: zero, inverted on output 1");
    wc(&dev, CSR, csr(4, 1, 1, 0) | CSR_EN);
    push(&dev, 0b0111);
    run(&dev, 3);
    assert_eq!(outputs(&dev, 0) & 3, 0b01);
    run(&dev, 1);
    assert_eq!(outputs(&dev, 0) & 3, 0b10);
    // Empty: it holds where it stopped.
    run(&dev, 10);
    assert_eq!(state(&dev).sh_left, 0);
    assert_eq!(outputs(&dev, 0) & 3, 0b10);
    // EN low flushes it.
    push(&dev, u32::MAX);
    run(&dev, 2);
    assert_eq!(outputs(&dev, 0) & 3, 0b01);
    wc(&dev, CLR + CSR, CSR_EN);
    assert_eq!(outputs(&dev, 0) & 3, 0b10);
    assert_eq!(state(&dev).sh_left, 0);
}

// -- the clock generator -----------------------------------------------------

/// The generated clock on output 0 over `cycles` cycles, a half cycle a bit.
fn clock_wave(clkdiv: u32, clkphase: u32, cycles: u32) -> (bool, u64) {
    let dev = Hstx::default();
    wc(&dev, BIT0, BIT_CLK);
    wc(&dev, CSR, csr(0, 0, clkdiv, clkphase) | CSR_EN);
    let rest = outputs(&dev, 0) & 1 != 0;
    push(&dev, 0);
    push(&dev, 0);
    (rest, sample(&dev, cycles))
}

#[test]
fn the_clock_generator_follows_the_csr_description() {
    // CLKDIV = 2, CLKPHASE = 1: initially low, the first rising edge half a
    // cycle after the first data, the first falling edge at one and a half.
    let (rest, wave) = clock_wave(2, 1, 4);
    assert!(!rest);
    assert_eq!(wave, 0b0110_0110);
    // CLKPHASE = 0: low for the first half period, high for the second.
    let (rest, wave) = clock_wave(2, 0, 4);
    assert!(!rest);
    assert_eq!(wave, 0b1100_1100);
    // §12.11.4.1: SDR, rising edge mid-bit, and its falling twin, which
    // rests high.
    assert_eq!(clock_wave(1, 1, 3), (true, 0b01_01_01));
    assert_eq!(clock_wave(1, 0, 3), (false, 0b10_10_10));
    // An odd period changes level in the middle of a cycle: five cycles are
    // ten halves, five low and five high.
    let (_, wave) = clock_wave(5, 0, 10);
    assert_eq!(wave, 0b11111_00000_11111_00000);
    // CLKDIV = 0 is sixteen cycles.
    let (_, wave) = clock_wave(0, 0, 32);
    assert_eq!(wave, 0xffff_0000_ffff_0000);
}

#[test]
fn the_clock_stops_with_the_shift_register() {
    let dev = Hstx::default();
    wc(&dev, BIT0, BIT_CLK);
    wc(&dev, CSR, csr(2, 0, 4, 0) | CSR_EN);
    push(&dev, 0);
    run(&dev, 2);
    let phase = state(&dev).clk_phase;
    run(&dev, 50);
    assert_eq!(state(&dev).clk_phase, phase, "nothing shifted, nothing counted");
    push(&dev, 0);
    run(&dev, 2);
    assert_eq!(state(&dev).clk_phase, (phase + 4) % 8);
    wc(&dev, CLR + CSR, CSR_EN);
    assert_eq!(state(&dev).clk_phase, 0, "back to CLKPHASE at rest");
}

// -- the command expander ----------------------------------------------------

/// An enabled block with the expander on, shifting each word for `n` cycles.
fn expander(n_shifts: u32) -> (Hstx, Arc<Tape>) {
    let dev = Hstx::default();
    let tape = Tape::on(&dev);
    wc(&dev, CSR, csr(n_shifts, 2, 5, 0) | CSR_EXPAND_EN | CSR_EN);
    (dev, tape)
}

#[test]
fn raw_passes_words_and_raw_repeat_repeats_one() {
    let (dev, tape) = expander(5);
    push(&dev, CMD_RAW | 2);
    push(&dev, 0x1111_1111);
    push(&dev, 0x2222_2222);
    push(&dev, CMD_RAW_REPEAT | 700);
    push(&dev, 0x3333_3333);
    push(&dev, CMD_NOP);
    push(&dev, CMD_RAW | 1);
    push(&dev, 0x4444_4444);
    run(&dev, 5 * 703 + 20);
    assert_eq!(
        tape.take(),
        [
            Run { word: 0x1111_1111, loads: 1 },
            Run { word: 0x2222_2222, loads: 1 },
            Run { word: 0x3333_3333, loads: 700 },
            Run { word: 0x4444_4444, loads: 1 },
        ]
    );
    assert_eq!(rf(&dev, STAT), STAT_EMPTY);
    assert!(!state(&dev).x_cmd, "waiting for a command");
}

#[test]
fn the_shift_banks_rotate_and_refill() {
    let (dev, tape) = expander(5);
    // RAW: two words to the output per FIFO word, eight bits apart; TMDS
    // would use the other bank.
    wc(&dev, EXPAND_SHIFT, (2 << 8) | 8 | (3 << 24) | (4 << 16));
    push(&dev, CMD_RAW | 4);
    push(&dev, 0xaabb_ccdd);
    push(&dev, 0x1122_3344);
    // RAW_REPEAT ignores the count and keeps rotating.
    push(&dev, CMD_RAW_REPEAT | 5);
    push(&dev, 0x0000_00f1);
    run(&dev, 100);
    assert_eq!(
        tape.words(),
        [
            0xaabb_ccdd,
            0xddaa_bbcc,
            0x1122_3344,
            0x4411_2233,
            0x0000_00f1,
            0xf100_0000,
            0x00f1_0000,
            0x0000_f100,
            0x0000_00f1,
        ]
    );
}

#[test]
fn a_command_that_ends_inside_a_word_discards_the_rest() {
    let (dev, tape) = expander(5);
    wc(&dev, EXPAND_SHIFT, (4 << 8) | 8);
    push(&dev, CMD_RAW | 2);
    push(&dev, 0x0403_0201);
    push(&dev, CMD_RAW | 1);
    push(&dev, 0x0000_0077);
    run(&dev, 100);
    assert_eq!(tape.words(), [0x0403_0201, 0x0104_0302, 0x77]);
}

#[test]
fn tmds_encodes_three_lanes_as_the_dvi_example_configures_them() {
    let (dev, tape) = expander(5);
    // pico-examples' dvi_out_hstx_encoder: RGB332, four pixels a word.
    wc(
        &dev,
        EXPAND_TMDS,
        (2 << 21) | (2 << 13) | (29 << 8) | (1 << 5) | 26,
    );
    wc(&dev, EXPAND_SHIFT, (4 << 24) | (8 << 16) | (1 << 8));
    let pixels = [0xe0u8, 0x1c, 0x03, 0xff, 0x00, 0x92, 0x4a, 0x25];
    push(&dev, CMD_TMDS | 8);
    push(&dev, u32::from_le_bytes([pixels[0], pixels[1], pixels[2], pixels[3]]));
    push(&dev, u32::from_le_bytes([pixels[4], pixels[5], pixels[6], pixels[7]]));
    run(&dev, 100);
    let words = tape.words();
    assert_eq!(words.len(), 8);
    for (word, pixel) in words.iter().zip(pixels) {
        assert_eq!(word >> 30, 0);
        let lane = |n: u32| match tmds_decode((word >> (10 * n)) as u16) {
            Tmds::Data(d) => d,
            other => panic!("lane {n} of {word:#x} is {other:?}"),
        };
        // Lane 2 is the top three bits, lane 1 the middle three, lane 0 the
        // bottom two — each left-justified in its byte.
        assert_eq!(lane(2), pixel & 0xe0, "pixel {pixel:#04x}");
        assert_eq!(lane(1), (pixel << 3) & 0xe0, "pixel {pixel:#04x}");
        assert_eq!(lane(0), (pixel << 6) & 0xc0, "pixel {pixel:#04x}");
    }
    // The disparity ran on from character to character, per lane.
    let mut cnt = [0i8; 3];
    for (word, pixel) in words.iter().zip(pixels) {
        let bytes = [(pixel << 6) & 0xc0, (pixel << 3) & 0xe0, pixel & 0xe0];
        for lane in 0..3 {
            let want = tmds_encode(bytes[lane], &mut cnt[lane]);
            assert_eq!((word >> (10 * lane)) & 0x3ff, u32::from(want));
        }
    }
    assert_eq!(state(&dev).disparity, cnt);
}

#[test]
fn tmds_repeat_keeps_balancing_one_pixel() {
    let (dev, tape) = expander(5);
    wc(&dev, EXPAND_TMDS, (7 << 21) | (7 << 13) | (7 << 5));
    push(&dev, CMD_TMDS_REPEAT | 6);
    push(&dev, 0x0000_0010);
    run(&dev, 100);
    let words = tape.words();
    assert_eq!(words.len(), 6);
    let mut cnt = 0i8;
    for word in words {
        let want = u32::from(tmds_encode(0x10, &mut cnt));
        assert_eq!(word, want | (want << 10) | (want << 20));
    }
}

#[test]
fn a_command_costs_a_cycle_and_a_nop_another() {
    // N_SHIFTS = 1: every cycle wants a word, so every cycle the expander
    // spends popping something else is a cycle with the register empty.
    let (dev, tape) = expander(1);
    push(&dev, CMD_RAW | 1);
    push(&dev, 0xa);
    push(&dev, CMD_NOP);
    push(&dev, CMD_RAW | 1);
    push(&dev, 0xb);
    // Cycle 1 pops the command, 2 the data, 3 loads it (and pops the NOP),
    // 4 pops the command, 5 the data, 6 loads it.
    let mut loaded = Vec::new();
    for cycle in 1..=8 {
        run(&dev, 1);
        if !tape.take().is_empty() {
            loaded.push(cycle);
        }
    }
    assert_eq!(loaded, [3, 6]);

    // With N_SHIFTS = 5 the same stream has no gap: the next word is ready
    // before the last has been shifted out.
    let (dev, tape) = expander(5);
    push(&dev, CMD_RAW | 1);
    push(&dev, 0xa);
    push(&dev, CMD_NOP);
    push(&dev, CMD_RAW | 1);
    push(&dev, 0xb);
    let mut loaded = Vec::new();
    for cycle in 1..=12 {
        run(&dev, 1);
        if !tape.take().is_empty() {
            loaded.push(cycle);
        }
    }
    assert_eq!(loaded, [3, 8]);
}

#[test]
fn a_count_of_zero_never_ends() {
    let (dev, tape) = expander(5);
    push(&dev, CMD_RAW_REPEAT);
    push(&dev, 0x5a5a_5a5a);
    push(&dev, CMD_RAW | 1);
    run(&dev, 5 * 1_000_000 + 2);
    assert_eq!(tape.take(), [Run { word: 0x5a5a_5a5a, loads: 1_000_000 }]);
    assert_eq!(rf(&dev, STAT) & 0xff, 1, "what follows is never popped");
    assert_eq!(Device::next_event_tick(&dev), None);
}

#[test]
fn disabling_resets_the_expander_and_tells_the_consumer() {
    let (dev, tape) = expander(5);
    push(&dev, CMD_TMDS_REPEAT | 100);
    push(&dev, 0xff);
    run(&dev, 30);
    assert!(state(&dev).x_cmd);
    wc(&dev, CSR, 0);
    assert_eq!(tape.stops.load(Ordering::Relaxed), 1);
    let s = state(&dev);
    assert!(!s.x_cmd && !s.x_valid && s.disparity == [0; 3] && s.sh_left == 0);
    // Enabled again, the first word is taken as a command.
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EXPAND_EN | CSR_EN);
    push(&dev, CMD_RAW | 1);
    push(&dev, 0x77);
    tape.take();
    run(&dev, 10);
    assert_eq!(tape.words(), [0x77]);
}

// -- laziness ----------------------------------------------------------------

/// A small generator for streams, so a test's input is fixed and arbitrary.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> u32 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 33) as u32
    }
}

/// Feed `dev` a stream of commands from `seed`, advancing `step(i)` cycles
/// at a time and topping the FIFO up at every stop the way a DMA channel
/// would at a request. Returns the words loaded and the state at each stop.
fn drive(seed: u64, total: u64, step: impl Fn(u64) -> u64) -> (Vec<u32>, Vec<State>) {
    let dev = Hstx::with_dreq_level(7);
    let tape = Tape::on(&dev);
    let mut rng = Lcg(seed);
    wc(&dev, EXPAND_TMDS, rng.next());
    wc(&dev, EXPAND_SHIFT, rng.next());
    let n = 1 + rng.next() % 6;
    wc(&dev, CSR, csr(n, rng.next() % 32, 1 + rng.next() % 15, 0) | CSR_EXPAND_EN | CSR_EN);
    // The stream is decided up front, so that both runs get the same one.
    let mut stream = Vec::new();
    while stream.len() < 4096 {
        let op = [CMD_RAW, CMD_RAW_REPEAT, CMD_TMDS, CMD_TMDS_REPEAT, CMD_NOP, 7 << 12]
            [(rng.next() % 6) as usize];
        stream.push(op | (1 + rng.next() % 40));
        for _ in 0..rng.next() % 3 {
            stream.push(rng.next());
        }
    }
    let mut next = 0;
    let mut states = Vec::new();
    let mut at = 0u64;
    let mut i = 0;
    while at < total {
        // Whole multiples of 64 cycles are where both runs stop and are fed.
        if at.is_multiple_of(64) {
            while state(&dev).level < 8 && next < stream.len() {
                push(&dev, stream[next]);
                next += 1;
            }
            states.push(state(&dev));
        }
        let to = (at + step(i)).min((at / 64 + 1) * 64);
        Device::advance_to(&dev, to);
        at = to;
        i += 1;
    }
    (tape.words(), states)
}

#[test]
fn a_catch_up_in_one_step_is_the_same_as_cycle_by_cycle() {
    for seed in 1..=40u64 {
        let (words, states) = drive(seed, 6400, |_| 1);
        assert!(words.len() > 100, "seed {seed}: the stream moved");
        for (name, step) in [
            ("whole", (|_| 64) as fn(u64) -> u64),
            ("odd", |i| 1 + (i * 7) % 13),
        ] {
            let (w, s) = drive(seed, 6400, step);
            assert_eq!(w, words, "seed {seed}, {name} steps: the words");
            assert_eq!(s, states, "seed {seed}, {name} steps: the states");
        }
    }
}

#[test]
fn the_fifo_drains_at_the_rate_the_stream_consumes_it() {
    let dev = Hstx::default();
    // No expander: one word every N_SHIFTS = 5 cycles.
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    for n in 0..8 {
        push(&dev, n);
    }
    run(&dev, 1);
    assert_eq!(rf(&dev, STAT) & 0xff, 7, "the first word is taken at once");
    run(&dev, 4);
    assert_eq!(rf(&dev, STAT) & 0xff, 7);
    run(&dev, 1);
    assert_eq!(rf(&dev, STAT) & 0xff, 6);
    run(&dev, 5 * 5);
    assert_eq!(rf(&dev, STAT) & 0xff, 1);
    run(&dev, 1000);
    assert_eq!(rf(&dev, STAT), STAT_EMPTY);
}

#[test]
fn the_request_has_hysteresis_and_its_rise_is_the_event() {
    let dev = Hstx::default();
    let (_w, dreq) = watch(&dev, DREQ_PIN);
    assert!(dreq.is_high(), "an empty FIFO wants words");
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    for n in 0..7 {
        push(&dev, n);
        assert!(dreq.is_high(), "up until full");
    }
    assert_eq!(Device::next_event_tick(&dev), None, "requesting: nothing to wait for");
    push(&dev, 7);
    assert!(!dreq.is_high());
    // Pops at cycles 1, 6, 11, 16: the fourth leaves four words.
    assert_eq!(Device::next_event_tick(&dev), Some(16));
    run(&dev, 15);
    assert!(!dreq.is_high());
    assert_eq!(rf(&dev, STAT) & 0xff, 5);
    run(&dev, 1);
    assert!(dreq.is_high());
    assert_eq!(rf(&dev, STAT) & 0xff, 4);
    assert_eq!(Device::next_event_tick(&dev), None);
    // A DMA channel now fills it; the request falls only at full.
    for n in 0..3 {
        push(&dev, n);
        assert!(dreq.is_high());
    }
    push(&dev, 3);
    assert!(!dreq.is_high());
    assert_eq!(Device::next_event_tick(&dev), Some(16 + 20));

    // `dreq-level = 7` is "not full": every pop is an event.
    let dev = Hstx::new(&Props::new().with("dreq-level", 7u64)).unwrap();
    let (_w, dreq) = watch(&dev, DREQ_PIN);
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    for n in 0..8 {
        push(&dev, n);
    }
    assert!(!dreq.is_high());
    assert_eq!(Device::next_event_tick(&dev), Some(1));
    run(&dev, 1);
    assert!(dreq.is_high());
    push(&dev, 8);
    assert_eq!(Device::next_event_tick(&dev), Some(6));
}

#[test]
fn an_adopted_run_ahead_loads_each_word_once() {
    let dev = Hstx::default();
    let tape = Tape::on(&dev);
    let (_w, _dreq) = watch(&dev, DREQ_PIN);
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    for n in 0..8 {
        push(&dev, n);
    }
    // Short of the event, at it, and past it.
    run(&dev, 7);
    assert_eq!(tape.words(), [0, 1]);
    run(&dev, 9);
    assert_eq!(tape.words(), [2, 3]);
    for n in 8..12 {
        push(&dev, n);
    }
    run(&dev, 100);
    assert_eq!(tape.words(), [4, 5, 6, 7, 8, 9, 10, 11]);
}

// -- snapshots and resets ----------------------------------------------------

#[test]
fn a_snapshot_round_trips_mid_stream() {
    let (dev, _tape) = expander(5);
    let (_w, _dreq) = watch(&dev, DREQ_PIN);
    wc(&dev, BIT0 + 8, BIT_CLK | BIT_INV);
    wc(&dev, EXPAND_TMDS, 0x00e0_e0e0);
    wc(&dev, EXPAND_SHIFT, (4 << 24) | (8 << 16) | (1 << 8));
    push(&dev, CMD_RAW_REPEAT | 3);
    push(&dev, 0xdead_beef);
    push(&dev, CMD_TMDS | 9);
    for n in 0..5 {
        push(&dev, 0x0102_0304 * n);
    }
    push(&dev, 1);
    run(&dev, 33);
    wf(&dev, FIFO, 2);
    let restored = Hstx::default();
    let (_w2, dreq) = watch(&restored, DREQ_PIN);
    crate::dev::rp2::round_trip(&dev, &restored);
    assert_eq!(state(&restored), state(&dev));
    assert_eq!(dreq.is_high(), state(&dev).requesting);
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&dev)
    );
    // And they go on identically.
    run(&dev, 200);
    run(&restored, 200);
    assert_eq!(state(&restored), state(&dev));
}

#[test]
fn the_resets_line_restores_the_registers_and_empties_the_fifo() {
    use crate::dev::rp2::resetin::testkit as line;

    let dev = Hstx::default();
    let tape = Tape::on(&dev);
    let (_w, dreq) = watch(&dev, DREQ_PIN);
    let pin = line::released(&dev);
    wc(&dev, BIT0, BIT_CLK);
    wc(&dev, EXPAND_TMDS, 0x1234);
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    for n in 0..9 {
        push(&dev, n);
    }
    assert!(!dreq.is_high());
    run(&dev, 3);

    let stops = tape.stops.load(Ordering::Relaxed);
    line::set(&pin, true);
    assert!(dreq.is_high(), "an empty FIFO again");
    assert_eq!(tape.stops.load(Ordering::Relaxed), stops + 1);
    assert_eq!(rc(&dev, CSR), CSR_RESET, "read past the hold: the register is reset");
    assert_eq!(line::rd(&dev, CSR), 0, "a held block reads zero");
    line::wr(&dev, CSR, CSR_EN);
    line::set(&pin, false);
    let fresh = State::power_on();
    let now = state(&dev);
    assert_eq!(State { tick: 0, ..now }, fresh);
    assert_eq!(rf(&dev, STAT), STAT_EMPTY);
}

// -- the pins ----------------------------------------------------------------

#[test]
fn the_outputs_are_on_gpio_12_to_19_under_function_0() {
    use crate::dev::rp2::pins::PinBank;
    use crate::dev::rp2::pins::testkit::mux;

    let bank = PinBank::bank0(30);
    let dev = Hstx::default();
    assert!(dev.attach(&bank, None));
    assert!(!dev.attach(&bank, None));
    for pin in 12..20 {
        mux(&bank, pin, FUNCSEL_HSTX);
    }
    // Disabled: every output is its INV bit.
    wc(&dev, BIT0 + 4, BIT_INV);
    assert_eq!((bank.inputs(MemAttrs::DEFAULT) >> 12) & 0xff, 0b10);
    // The DVI clock pair and one data pair.
    wc(&dev, BIT0 + 8, BIT_CLK);
    wc(&dev, BIT0 + 12, BIT_CLK | BIT_INV);
    wc(&dev, BIT0, 1 << 8);
    wc(&dev, BIT0 + 4, (1 << 8) | BIT_INV);
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    let rest = (bank.inputs(MemAttrs::DEFAULT) >> 12) & 0xff;
    assert_eq!(rest, 0b1010, "clock low, data zero, each with its inverse");
    // A pin nobody observes is evaluated when it is read: with the bank and
    // the block on no clock, that is where the block stands.
    push(&dev, 0b11_0000_0001);
    run(&dev, 1);
    assert_eq!((bank.inputs(MemAttrs::DEFAULT) >> 12) & 0xf, 0b1001);
    run(&dev, 3);
    // Bits 6 and 7; the clock is in its second half from two and a half
    // cycles in.
    assert_eq!((bank.inputs(MemAttrs::DEFAULT) >> 12) & 0xf, 0b0110);
    run(&dev, 1);
    assert_eq!((bank.inputs(MemAttrs::DEFAULT) >> 12) & 0xf, 0b0101);
    // A pin on another function does not show it.
    mux(&bank, 12, 5);
    assert_eq!((bank.inputs(MemAttrs::DEFAULT) >> 12) & 1, 0);
}

#[test]
fn a_restored_stream_is_still_what_a_read_of_its_pins_asks() {
    use crate::dev::rp2::pins::PinBank;
    use crate::dev::rp2::pins::testkit::mux;

    let board = || {
        let bank = PinBank::bank0(30);
        let dev = Hstx::default();
        assert!(dev.attach(&bank, None));
        for pin in 12..20 {
            mux(&bank, pin, FUNCSEL_HSTX);
        }
        (bank, dev)
    };
    let (bank, dev) = board();
    wc(&dev, BIT0, 1 << 8);
    wc(&dev, BIT0 + 4, (1 << 8) | BIT_INV);
    wc(&dev, CSR, csr(5, 2, 5, 0) | CSR_EN);
    // A machine built from power-on, where the block is off, then made the
    // one that was saved: whether the outputs are a waveform is derived,
    // and nobody writes a register to say so again.
    let (other, restored) = board();
    crate::dev::rp2::round_trip(&dev, &restored);
    for dev in [&dev, &restored] {
        push(dev, 0b11_0000_0001);
        run(dev, 1);
    }
    let pins = |bank: &PinBank| (bank.inputs(MemAttrs::DEFAULT) >> 12) & 0b11;
    assert_eq!(pins(&bank), 0b01);
    assert_eq!(pins(&other), pins(&bank), "the restored stream is asked");
}
