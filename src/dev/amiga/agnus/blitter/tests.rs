use super::*;
use alloc::collections::BTreeMap;

/// Chip RAM as a sparse map, recording the order of writes.
#[derive(Default)]
struct Ram {
    words: BTreeMap<u32, u16>,
    writes: alloc::vec::Vec<u32>,
}

impl Memory for Ram {
    fn read(&mut self, addr: u32) -> u16 {
        *self.words.get(&(addr & !1)).unwrap_or(&0)
    }
    fn write(&mut self, addr: u32, value: u16) {
        self.words.insert(addr & !1, value);
        self.writes.push(addr & !1);
    }
}

#[test]
fn the_minterm_table_matches_the_manuals_common_functions() {
    let (a, b, c) = (0xf0f0u16, 0xcccc, 0xaaaa);
    assert_eq!(minterm(0xf0, a, b, c), a, "D = A");
    assert_eq!(minterm(0xcc, a, b, c), b, "D = B");
    assert_eq!(minterm(0xaa, a, b, c), c, "D = C");
    assert_eq!(minterm(0x0f, a, b, c), !a);
    assert_eq!(minterm(0xfc, a, b, c), a | b, "D = A + B");
    assert_eq!(minterm(0xca, a, b, c), (a & b) | (!a & c), "cookie cut");
    assert_eq!(minterm(0x80, a, b, c), a & b & c);
    // "AC + B = ... BLTCON0 bit positions of 6, 4, 7, 3, and 2"
    let lf = (1 << 6) | (1 << 4) | (1 << 7) | (1 << 3) | (1 << 2);
    assert_eq!(minterm(lf, a, b, c), (a & !c) | b);
}

#[test]
fn the_manuals_fill_examples() {
    // "00100100-00011000 filled with inclusive fill, yields
    // 00111100-00011000; with exclusive fill ... 00011100-00001000", and
    // with FCI set "11100111-11111111" and "11100011-11110111".
    let pattern = 0b0010_0100_0001_1000;
    assert_eq!(fill(pattern, &mut false, false), 0b0011_1100_0001_1000);
    assert_eq!(fill(pattern, &mut false, true), 0b0001_1100_0000_1000);
    assert_eq!(fill(pattern, &mut true, false), 0b1110_0111_1111_1111);
    assert_eq!(fill(pattern, &mut true, true), 0b1110_0011_1111_0111);
}

#[test]
fn a_shift_carries_the_previous_word_in() {
    // Chapter 6's three-word, four-bit example.
    assert_eq!(
        shift(0x1234, 0x0000, 4, false),
        0x0123,
        "zeros for the first"
    );
    assert_eq!(
        shift(0x5678, 0x1234, 4, false),
        0x4567,
        "then the low nibble"
    );
    assert_eq!(
        shift(0x1234, 0xabcd, 4, true),
        0x234a,
        "left when descending"
    );
    assert_eq!(shift(0x1234, 0xabcd, 0, true), 0x1234);
}

#[test]
fn the_speed_table() {
    let mut b = Blitter::new();
    b.con0 = USEA | USED;
    assert_eq!(b.cost(), 2, "A and D: four ticks");
    b.con0 = USEB | USED;
    assert_eq!(b.cost(), 3, "B and D: six");
    b.con0 = USEB | USEC | USED;
    assert_eq!(b.cost(), 4, "B, C and D: eight");
    b.con1 = LINE;
    assert_eq!(b.cost(), 4, "a line pixel: eight");
}

#[test]
fn a_cheaper_bltcon0_written_mid_word_does_not_run_the_countdown_below_zero() {
    // A B+C+D blit is four counts a word. Three counts into its last word
    // the processor rewrites `BLTCON0` to an A+D blit, two counts a word:
    // the word is now overdue, and it lands on the very next count.
    let mut ram = Ram::default();
    let mut b = Blitter::new();
    b.con0 = USEB | USEC | USED | 0xcc;
    b.start_bltsize((1 << 6) | 1);
    for _ in 0..3 {
        assert!(!b.tick(&mut ram));
    }
    assert_eq!(b.ticks_to_finish(), 1);
    b.con0 = USEA | USED | 0xf0;
    assert_eq!(
        b.ticks_to_finish(),
        1,
        "overdue is the next count, not a wrap"
    );
    assert!(b.tick(&mut ram), "and the next count does finish it");

    // The same rewrite with words still to come: the overdue word on the
    // next count, the rest at the new rate.
    let mut b = Blitter::new();
    b.con0 = USEB | USEC | USED | 0xcc;
    b.start_bltsize((1 << 6) | 3);
    for _ in 0..3 {
        b.tick(&mut ram);
    }
    b.con0 = USEA | USED | 0xf0;
    let expect = b.ticks_to_finish();
    assert_eq!(expect, 1 + 2 * 2);
    let mut n = 0;
    while b.busy {
        b.tick(&mut ram);
        n += 1;
    }
    assert_eq!(n, expect, "the forecast is the count it finishes on");
}

#[test]
fn a_copy_moves_a_rectangle_and_adds_the_modulo_per_row() {
    let mut ram = Ram::default();
    for i in 0..6 {
        ram.words.insert(0x100 + i * 2, 0x1111 * (i as u16 + 1));
    }
    let mut b = Blitter::new();
    b.con0 = USEA | USED | 0xf0;
    b.afwm = 0xffff;
    b.alwm = 0xffff;
    b.ptr[A] = 0x100;
    b.ptr[D] = 0x200;
    b.modulo[A] = 2;
    b.modulo[D] = 0;
    b.start_bltsize((2 << 6) | 2);
    assert!(b.busy && b.zero);
    b.run_to_completion(&mut ram);
    assert!(!b.busy);
    assert!(!b.zero);
    // Row 0 is words 0,1; the modulo skips word 2; row 1 is words 3,4.
    assert_eq!(ram.words[&0x200], 0x1111);
    assert_eq!(ram.words[&0x202], 0x2222);
    assert_eq!(ram.words[&0x204], 0x4444);
    assert_eq!(ram.words[&0x206], 0x5555);
    assert_eq!(b.ptr[A], 0x10c, "last address plus increment and modulo");
    assert_eq!(b.ptr[D], 0x208);
}

#[test]
fn the_pipeline_lets_a_one_word_overlap_copy_ascend() {
    // "This allows you to shift a bitmap up to one word to the right using
    // ascending mode ... even though normally parts of the destination
    // would be overwritten before they were fetched."
    let mut ram = Ram::default();
    for i in 0..4u32 {
        ram.words.insert(i * 2, 0x1000 + i as u16);
    }
    let mut b = Blitter::new();
    b.con0 = USEA | USED | 0xf0;
    b.afwm = 0xffff;
    b.alwm = 0xffff;
    b.ptr[A] = 0;
    b.ptr[D] = 2;
    b.start_bltsize((1 << 6) | 3);
    b.run_to_completion(&mut ram);
    assert_eq!(
        [ram.words[&0], ram.words[&2], ram.words[&4], ram.words[&6]],
        [0x1000, 0x1000, 0x1001, 0x1002]
    );
}

#[test]
fn a_zero_result_leaves_bzero_set_and_d_disabled_still_counts() {
    let mut ram = Ram::default();
    ram.words.insert(0, 0xff00);
    ram.words.insert(0x10, 0x00ff);
    let mut b = Blitter::new();
    b.con0 = USEA | USEC | 0x80 | 0x40; // AB with B preloaded ones => AC-ish
    b.data[B] = 0xffff;
    b.con0 = USEA | USEC | 0xa0; // D = AC
    b.afwm = 0xffff;
    b.alwm = 0xffff;
    b.ptr[A] = 0;
    b.ptr[C] = 0x10;
    b.start_bltsize((1 << 6) | 1);
    b.run_to_completion(&mut ram);
    assert!(b.zero, "no overlap, so the zero flag stays true");
    assert!(ram.writes.is_empty(), "D disabled writes nothing");
}

#[test]
fn descending_fill_crosses_words_right_to_left() {
    // Two words, one outline bit in each: bit 0 of the left word and bit 15
    // of the right... filled from the right edge, the fill runs from the
    // right word's bit 12 to the left word's bit 3.
    let mut ram = Ram::default();
    ram.words.insert(0x40, 0x0008); // left word: bit 3
    ram.words.insert(0x42, 0x1000); // right word: bit 12
    let mut b = Blitter::new();
    b.con0 = USEA | USED | 0xf0;
    b.con1 = DESC | IFE;
    b.afwm = 0xffff;
    b.alwm = 0xffff;
    b.ptr[A] = 0x42;
    b.ptr[D] = 0x42;
    b.start_bltsize((1 << 6) | 2);
    b.run_to_completion(&mut ram);
    assert_eq!(ram.words[&0x42], 0xf000, "from bit 12 leftwards");
    assert_eq!(ram.words[&0x40], 0x000f, "to bit 3");
}

/// Draw a line the way chapter 6's register summary sets one up.
fn line(ram: &mut Ram, x1: i32, y1: i32, x2: i32, y2: i32, onedot: bool) -> Blitter {
    const WIDTH_BYTES: u16 = 8; // a 64-pixel-wide plane at address 0
    let (adx, ady) = ((x2 - x1).abs(), (y2 - y1).abs());
    let (dx, dy) = (adx.max(ady), adx.min(ady));
    let x_major = adx >= ady;
    let right = x2 >= x1;
    let down = y2 >= y1;
    let (sud, sul, aul) = if x_major {
        (true, !down, !right)
    } else {
        (false, !right, !down)
    };
    let mut b = Blitter::new();
    let accum = 4 * dy - 2 * dx;
    b.data[A] = 0x8000;
    b.data[B] = 0xffff;
    b.afwm = 0xffff;
    b.alwm = 0xffff;
    b.modulo[A] = (4 * (dy - dx)) as u16;
    b.modulo[B] = (4 * dy) as u16;
    b.modulo[C] = WIDTH_BYTES;
    b.modulo[D] = WIDTH_BYTES;
    b.ptr[A] = accum as u16 as u32;
    let word = (y1 as u32) * u32::from(WIDTH_BYTES) + ((x1 as u32) / 16) * 2;
    b.ptr[C] = word;
    b.ptr[D] = word;
    b.con0 = (((x1 % 16) as u16) << 12) | USEA | USEC | USED | 0xca;
    b.con1 = LINE
        | if sud { SUD } else { 0 }
        | if sul { SUL } else { 0 }
        | if aul { AUL } else { 0 }
        | if accum < 0 { SIGN } else { 0 }
        | if onedot { SING } else { 0 };
    b.start_bltsize((((dx + 1) as u16) << 6) | 2);
    b.run_to_completion(ram);
    b
}

#[test]
fn a_line_steps_its_destination_by_bltcmod_whatever_bltdmod_holds() {
    // The register state Kickstart 3.1 leaves behind: an area fill set
    // `BLTDMOD` to -4, and the line that follows loads `BLTCMOD` only. A
    // vertical line of eight pixels down a 2-byte-wide plane starting at
    // $100 must stay in $100..$10E and never touch the words above it.
    let mut ram = Ram::default();
    let mut b = Blitter::new();
    b.data[A] = 0x8000;
    b.data[B] = 0xffff;
    b.afwm = 0xffff;
    b.alwm = 0xffff;
    b.modulo[A] = (-28i16) as u16; // 4 * (dy - dx), dy = 0, dx = 7
    b.modulo[B] = 0;
    b.modulo[C] = 2;
    b.modulo[D] = (-4i16) as u16; // left over from the fill
    b.ptr[A] = (-14i16) as u16 as u32; // 4 * dy - 2 * dx
    b.ptr[C] = 0x100;
    b.ptr[D] = 0x100;
    b.con0 = USEA | USEC | USED | 0xca;
    b.con1 = LINE | SIGN; // octant 6: y major, down
    b.start_bltsize((8 << 6) | 2);
    b.run_to_completion(&mut ram);
    assert!(
        ram.writes.iter().all(|&a| (0x100..0x110).contains(&a)),
        "every dot in the line's own rows: {:x?}",
        ram.writes
    );
    assert_eq!(ram.writes.len(), 8);
    assert_eq!(b.ptr[C], b.ptr[D], "D walked with C");
}

fn pixel(ram: &Ram, x: u32, y: u32) -> bool {
    let word = ram.words.get(&(y * 8 + (x / 16) * 2)).copied().unwrap_or(0);
    word & (0x8000 >> (x % 16)) != 0
}

#[test]
fn a_line_in_every_octant_hits_both_ends_and_one_pixel_per_major_step() {
    let ends = [
        (10, 10, 40, 20),
        (10, 10, 20, 40),
        (40, 10, 10, 20),
        (20, 10, 10, 40),
        (40, 20, 10, 10),
        (20, 40, 10, 10),
        (10, 20, 40, 10),
        (10, 40, 20, 10),
        (5, 30, 60, 30),
        (33, 2, 33, 45),
    ];
    for (x1, y1, x2, y2) in ends {
        let mut ram = Ram::default();
        let b = line(&mut ram, x1, y1, x2, y2, false);
        assert!(
            pixel(&ram, x1 as u32, y1 as u32),
            "start of {x1},{y1}->{x2},{y2}"
        );
        assert!(
            pixel(&ram, x2 as u32, y2 as u32),
            "end of {x1},{y1}->{x2},{y2}"
        );
        let count: u32 = ram.words.values().map(|w| w.count_ones()).sum();
        let length = (x2 - x1).abs().max((y2 - y1).abs()) as u32 + 1;
        assert_eq!(count, length, "{x1},{y1}->{x2},{y2}");
        assert!(!b.busy && !b.zero);
    }
}

#[test]
fn onedot_leaves_one_bit_per_row() {
    let mut ram = Ram::default();
    line(&mut ram, 2, 5, 50, 15, true);
    for y in 5..=15u32 {
        let row: u32 = (0..64).filter(|&x| pixel(&ram, x, y)).count() as u32;
        assert_eq!(row, 1, "row {y}");
    }
}
