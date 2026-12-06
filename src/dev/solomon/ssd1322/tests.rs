//! Tests for the SSD1322, against the Rev 1.2 datasheet section each cites.

use super::*;

use crate::bus::i8080::pin as p;
use crate::bus::spi::exchange;
use crate::core::props::Value;
use crate::core::space::{MemAttrs, RegionKind};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::dev::lcd::panel::read_frame;

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

fn build(props: &[(&str, Value)]) -> Ssd1322 {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    Ssd1322::new(&p).expect("a valid SSD1322 description")
}

/// The default part: a 256×64 module on the 8080 bus.
fn oled() -> Ssd1322 {
    build(&[])
}

/// A command and its parameters, the parameters with `D/C#` high (Table 9-1).
fn send(dev: &Ssd1322, cmd: u8, args: &[u8]) {
    dev.feed(false, cmd);
    for a in args {
        dev.feed(true, *a);
    }
}

fn data(dev: &Ssd1322, bytes: &[u8]) {
    for b in bytes {
        dev.feed(true, *b);
    }
}

/// The level a viewer sees at `(x, y)`, as an intensity.
fn shown(dev: &Ssd1322, x: u32, y: u32) -> u8 {
    let (width, _) = dev.size();
    let mut row = alloc::vec![[0u8; 3]; width as usize];
    dev.shared.read_row(y, &mut row);
    row[x as usize][0]
}

/// FNV-1a over every visible pixel.
fn frame_hash(dev: &Ssd1322) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for row in read_frame(&*dev.shared) {
        for pixel in row {
            for byte in pixel {
                h ^= u64::from(byte);
                h = h.wrapping_mul(0x0000_0100_0000_01b3);
            }
        }
    }
    h
}

/// The bring-up a left-to-right 256×64 module wants: unlock, the window over
/// the glass, nibble re-map so the first byte's high nibble is the leftmost
/// pixel, dual COM, 64 MUX, full contrast, display on.
fn init(dev: &Ssd1322) {
    send(dev, cmd::LOCK, &[0x12]);
    send(dev, cmd::DISPLAY_OFF, &[]);
    send(dev, cmd::CLOCK, &[0x91]);
    send(dev, cmd::MUX, &[0x3f]);
    send(dev, cmd::OFFSET, &[0x00]);
    send(dev, cmd::START_LINE, &[0x00]);
    send(dev, cmd::REMAP, &[REMAP_NIBBLE, 0x11]);
    send(dev, cmd::FUNCTION, &[0x01]);
    send(dev, cmd::ENHANCE_A, &[0xa0, 0xfd]);
    send(dev, cmd::CONTRAST, &[0xff]);
    send(dev, cmd::MASTER_CURRENT, &[0x0f]);
    send(dev, cmd::LINEAR_GRAY, &[]);
    send(dev, cmd::PHASE, &[0xe2]);
    send(dev, cmd::ENHANCE_B, &[0x82, 0x20]);
    send(dev, cmd::PRECHARGE_V, &[0x1f]);
    send(dev, cmd::PRECHARGE2, &[0x08]);
    send(dev, cmd::VCOMH, &[0x07]);
    send(dev, cmd::NORMAL, &[]);
    send(dev, cmd::DISPLAY_ON, &[]);
}

/// The window over the whole glass and `5Ch`.
fn window(dev: &Ssd1322) {
    send(dev, cmd::SET_COLUMN, &[0x1c, 0x5b]);
    send(dev, cmd::SET_ROW, &[0x00, 0x3f]);
    send(dev, cmd::WRITE_RAM, &[]);
}

/// A gradient: column `x` at level `x / 16`, so the sixteen levels run across.
fn fill_gradient(dev: &Ssd1322) {
    window(dev);
    for _y in 0..64 {
        for x in (0..256u32).step_by(2) {
            let a = (x / 16) as u8;
            let b = ((x + 1) / 16) as u8;
            dev.feed(true, (a << 4) | b);
        }
    }
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

#[test]
fn a_256_wide_module_starts_at_column_1ch() {
    let dev = oled();
    assert_eq!(dev.size(), (256, 64));
    assert_eq!(dev.col_offset(), 0x1c);
    assert_eq!(dev.interface(), Interface::I8080);
    assert!(dev.i8080_region().is_none(), "no dcx-bit, no region");
    assert!(dev.sink("wrx", &[]).is_some());
    assert!(dev.sink("d7", &[]).is_some());
    assert!(dev.sink("d8", &[]).is_none(), "an eight-bit bus");
    assert!(dev.sink("sck", &[]).is_none());
}

fn bad(props: &[(&str, Value)]) -> bool {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    Ssd1322::new(&p).is_err()
}

#[test]
fn bad_descriptions_are_refused() {
    assert!(bad(&[("interface", Value::from("i6800"))]));
    assert!(bad(&[("width", Value::from(0u64))]));
    assert!(bad(&[("height", Value::from(129u64))]));
    assert!(
        bad(&[("col-offset", Value::from(0x5bu64))]),
        "256 past SEG479"
    );
    assert!(bad(&[("dcx-bit", Value::from(40u64))]));
    assert!(bad(&[
        ("interface", Value::from("spi4")),
        ("dcx-bit", Value::from(0u64))
    ]));
    assert!(bad(&[("bus", Value::from("spi0"))]), "an 8080 part on SPI");
    assert!(!bad(&[
        ("width", Value::from(480u64)),
        ("col-offset", Value::from(0u64))
    ]));
}

#[test]
fn reset_values_are_table_9_1s() {
    let regs = oled().registers();
    assert_eq!(regs.column, (0, 119));
    assert_eq!(regs.row, (0, 127));
    assert_eq!(regs.mode, cmd::NORMAL);
    assert!(!regs.display_on, "§8.2: display is OFF");
    assert_eq!(regs.mux, 127);
    assert_eq!(regs.contrast, 0x7f);
    assert_eq!(regs.master_current, 0x0f);
    assert_eq!(regs.clock, 0x50);
    // Figure 8-13: 0, 0, 8, 16 … 104, 112.
    assert_eq!(regs.gray[..4], [0, 0, 8, 16]);
    assert_eq!(regs.gray[14..], [104, 112]);
}

// ---------------------------------------------------------------------------
// The command stream
// ---------------------------------------------------------------------------

#[test]
fn parameters_arrive_with_dc_high_and_a_command_abandons_them() {
    let dev = oled();
    send(&dev, cmd::CONTRAST, &[0x42]);
    assert_eq!(dev.registers().contrast, 0x42);
    // `15h` wants two; a command after one drops it, and the dropped
    // parameter does not leak into the next command.
    dev.feed(false, cmd::SET_COLUMN);
    dev.feed(true, 0x10);
    send(&dev, cmd::MASTER_CURRENT, &[0x07]);
    assert_eq!(dev.registers().column, (0, 119));
    assert_eq!(dev.registers().master_current, 0x07);
    // `B8h` takes fifteen; every one is a parameter, not a pixel.
    window(&dev);
    send(&dev, cmd::GRAY_TABLE, &[1; 15]);
    assert_eq!(dev.pixel(0, 0x1c * 4), Some(0));
    assert_eq!(dev.unlisted_commands(), 0);
    send(&dev, 0x42, &[]);
    assert_eq!(dev.unlisted_commands(), 1);
}

#[test]
fn data_outside_a_write_ram_is_dropped() {
    let dev = oled();
    send(&dev, cmd::SET_COLUMN, &[0, 0]);
    data(&dev, &[0xff, 0xff]);
    assert_eq!(dev.pixel(0, 0), Some(0), "no 5Ch yet");
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0xff]);
    assert_eq!(dev.pixel(0, 3), Some(0x0f));
    // Any command ends the access (§10.1.3).
    send(&dev, cmd::NORMAL, &[]);
    data(&dev, &[0x11]);
    assert_eq!(dev.pixel(0, 1), Some(0));
}

#[test]
fn the_nibbles_land_where_figure_10_5_puts_them() {
    // A[2] = 0: 1st byte [7:4] SEG3, [3:0] SEG2; 2nd [7:4] SEG1, [3:0] SEG0.
    let dev = oled();
    send(&dev, cmd::SET_COLUMN, &[0, 0]);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0x32, 0x10]);
    let segs: alloc::vec::Vec<u8> = (0..4).map(|s| dev.pixel(0, s).unwrap()).collect();
    assert_eq!(segs, [0, 1, 2, 3]);
    // A[2] = 1: 1st byte [7:4] SEG0, [3:0] SEG1; 2nd [7:4] SEG2, [3:0] SEG3.
    send(&dev, cmd::REMAP, &[REMAP_NIBBLE, 0x01]);
    // The column wrapped the row pointer on to row 1; put it back.
    send(&dev, cmd::SET_ROW, &[0, 0]);
    send(&dev, cmd::SET_COLUMN, &[1, 1]);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0x45, 0x67]);
    let segs: alloc::vec::Vec<u8> = (4..8).map(|s| dev.pixel(0, s).unwrap()).collect();
    assert_eq!(segs, [4, 5, 6, 7]);
}

#[test]
fn the_pointer_moves_per_column_and_wraps_its_window() {
    // §10.1.5's example: columns 1..118, rows 2..126, horizontal increment.
    let dev = oled();
    send(&dev, cmd::SET_COLUMN, &[1, 118]);
    send(&dev, cmd::SET_ROW, &[2, 126]);
    assert_eq!(dev.pointer(), (1, 2));
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0]);
    assert_eq!(dev.pointer(), (1, 2), "two bytes to a column");
    data(&dev, &[0]);
    assert_eq!(dev.pointer(), (2, 2));
    data(&dev, &[0; 2 * 117]);
    assert_eq!(dev.pointer(), (1, 3), "past column 118, back to 1 and down");
    send(&dev, cmd::SET_ROW, &[126, 126]);
    send(&dev, cmd::SET_COLUMN, &[118, 118]);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0, 0]);
    assert_eq!(dev.pointer(), (118, 126), "both ends: back to the start");

    // Vertical increment (Figure 10-4): down a column, then across.
    let dev = oled();
    send(&dev, cmd::REMAP, &[REMAP_VERTICAL, 0x01]);
    send(&dev, cmd::SET_COLUMN, &[5, 6]);
    send(&dev, cmd::SET_ROW, &[10, 11]);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0xaa, 0xaa]);
    assert_eq!(dev.pointer(), (5, 11));
    data(&dev, &[0xbb, 0xbb]);
    assert_eq!(dev.pointer(), (6, 10));
    assert_eq!(dev.pixel(11, 5 * 4), Some(0x0b));
}

// ---------------------------------------------------------------------------
// The picture
// ---------------------------------------------------------------------------

#[test]
fn a_gradient_fills_the_glass_through_the_greyscale_table() {
    let dev = oled();
    init(&dev);
    fill_gradient(&dev);
    // Full contrast and scale: GS15 is 255, GS1 is never driven (pulse 0),
    // and in between the linear table's eight DCLKs a level.
    assert_eq!(shown(&dev, 0, 0), 0);
    assert_eq!(shown(&dev, 16, 10), 0, "GS1 has no current drive phase");
    assert_eq!(shown(&dev, 32, 20), (255 * 8 / 112) as u8);
    assert_eq!(shown(&dev, 255, 63), 255);
    // The window covered the glass and nothing else.
    assert_eq!(dev.pixel(0, 0x1c * 4 - 1), Some(0));
    assert_eq!(dev.pixel(0, 0x1c * 4 + 255), Some(15));
    assert_eq!(dev.pixel(64, 0x1c * 4 + 255), Some(0));
    assert_eq!(frame_hash(&dev), 0xd665_2c1a_90a1_0b25);
}

#[test]
fn contrast_and_master_current_scale_a_lit_pixel() {
    let dev = oled();
    init(&dev);
    fill_gradient(&dev);
    send(&dev, cmd::CONTRAST, &[0x7f]);
    assert_eq!(shown(&dev, 255, 0), 127, "the SSD1306's convention");
    send(&dev, cmd::MASTER_CURRENT, &[0x07]);
    assert_eq!(shown(&dev, 255, 0), 63);
}

#[test]
fn a_loaded_table_waits_for_00h() {
    let dev = oled();
    init(&dev);
    fill_gradient(&dev);
    let mut table = [0u8; 15];
    for (i, slot) in table.iter_mut().enumerate() {
        *slot = (i as u8 + 1) * 4;
    }
    send(&dev, cmd::GRAY_TABLE, &table);
    assert_eq!(dev.registers().gray, LINEAR_TABLE, "staged, not in effect");
    assert_eq!(shown(&dev, 255, 0), 255);
    send(&dev, cmd::ENABLE_GRAY, &[]);
    assert_eq!(dev.registers().gray[15], 60);
    assert_eq!(shown(&dev, 255, 0), (255 * 60 / 112) as u8);
    send(&dev, cmd::LINEAR_GRAY, &[]);
    assert_eq!(dev.registers().gray, LINEAR_TABLE);
}

#[test]
fn display_modes_follow_table_9_1() {
    let dev = oled();
    init(&dev);
    fill_gradient(&dev);
    send(&dev, cmd::ALL_OFF, &[]);
    assert_eq!(shown(&dev, 255, 0), 0);
    send(&dev, cmd::ALL_ON, &[]);
    assert_eq!(shown(&dev, 0, 0), 255);
    send(&dev, cmd::INVERSE, &[]);
    assert_eq!(shown(&dev, 0, 0), 255, "GS0 shows as GS15");
    assert_eq!(shown(&dev, 255, 0), 0);
    send(&dev, cmd::NORMAL, &[]);
    assert_eq!(shown(&dev, 255, 0), 255);
    send(&dev, cmd::DISPLAY_OFF, &[]);
    assert_eq!(shown(&dev, 255, 0), 0, "§10.1.13: SEGs at VSS");
}

#[test]
fn column_remap_mirrors_the_scan_and_not_the_ram() {
    let dev = build(&[
        ("width", Value::from(480u64)),
        ("col-offset", Value::from(0u64)),
        // RAM row 0 on the top line, with `A[4] = 0`.
        ("com0-at", Value::from("top")),
    ]);
    init(&dev);
    send(&dev, cmd::SET_COLUMN, &[0, 0]);
    send(&dev, cmd::SET_ROW, &[0, 0]);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0xf0, 0x00]); // SEG0 lit, under the nibble re-map
    assert_eq!(shown(&dev, 0, 0), 255);
    send(&dev, cmd::REMAP, &[REMAP_NIBBLE | REMAP_COLUMN, 0x11]);
    assert_eq!(shown(&dev, 0, 0), 0);
    assert_eq!(
        shown(&dev, 479, 0),
        255,
        "RAM column 0 now drives SEG476-479"
    );
    assert_eq!(dev.pixel(0, 0), Some(15), "and RAM did not move");
}

#[test]
fn start_line_offset_and_mux_follow_figures_10_8_and_10_9() {
    // Figure 10-8 draws COM0 as the first line, and 128 rows want single-COM
    // glass and `B[4] = 0`.
    let dev = build(&[
        ("height", Value::from(128u64)),
        ("com0-at", Value::from("top")),
    ]);
    init(&dev);
    send(&dev, cmd::REMAP, &[REMAP_NIBBLE, 0x01]);
    send(&dev, cmd::MUX, &[127]);
    // A table whose fifteen lit levels are all distinct and non-zero, and one
    // lit pixel at the left of every RAM row r at level `tag(r)`, so a row
    // can be identified by what it shows.
    let table: [u8; 15] = core::array::from_fn(|i| (i as u8 + 1) * 7);
    send(&dev, cmd::GRAY_TABLE, &table);
    send(&dev, cmd::ENABLE_GRAY, &[]);
    let tag = |r: u32| (r % 15) as u8 + 1;
    send(&dev, cmd::SET_COLUMN, &[0x1c, 0x1c]);
    send(&dev, cmd::SET_ROW, &[0, 127]);
    send(&dev, cmd::WRITE_RAM, &[]);
    for r in 0..128 {
        data(&dev, &[tag(r) << 4, 0]);
    }
    let row_of = |y: u32| -> Option<u8> {
        let s = shown(&dev, 0, y);
        (s != 0).then(|| {
            (1..16u8)
                .find(|l| Shared::intensity(&dev.registers(), *l) == s)
                .expect("a level the table produces")
        })
    };
    // 128 MUX, start line 40: COM0 shows ROW40, COM88 wraps to ROW0.
    send(&dev, cmd::START_LINE, &[40]);
    assert_eq!(row_of(0), Some(tag(40)));
    assert_eq!(row_of(88), Some(tag(0)));
    assert_eq!(row_of(127), Some(tag(39)));
    // 90 MUX, start line 40: COM89 shows ROW1, COM90 on are blank.
    send(&dev, cmd::MUX, &[89]);
    assert_eq!(row_of(89), Some(tag(1)));
    assert_eq!(row_of(90), None);
    // 90 MUX, offset 40: COM0 ROW40, COM49 ROW89, COM50-87 blank, COM88 ROW0.
    send(&dev, cmd::START_LINE, &[0]);
    send(&dev, cmd::OFFSET, &[40]);
    assert_eq!(row_of(0), Some(tag(40)));
    assert_eq!(row_of(49), Some(tag(89)));
    assert_eq!(row_of(50), None);
    assert_eq!(row_of(87), None);
    assert_eq!(row_of(88), Some(tag(0)));
    assert_eq!(row_of(127), Some(tag(39)));
}

#[test]
fn com_remap_scans_from_the_last_enabled_line() {
    // Figure 10-7's glass as drawn: COM0's row is the bottom one.
    let dev = oled();
    init(&dev);
    send(&dev, cmd::SET_COLUMN, &[0x1c, 0x1c]);
    send(&dev, cmd::SET_ROW, &[0, 0]);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0xf0, 0x00]);
    assert_eq!(shown(&dev, 0, 63), 255, "ROW0 on COM0, nearest the die");
    send(&dev, cmd::REMAP, &[REMAP_NIBBLE | REMAP_COM, 0x11]);
    assert_eq!(shown(&dev, 0, 63), 0);
    assert_eq!(shown(&dev, 0, 0), 255, "64 MUX: ROW0 on COM63");
}

/// Mark every RAM row `r` with its own number in the glass's first eight
/// pixels: pixel `i` lit at `GS15` when bit `i` of `r` is set, and pixel 7
/// always, so a blank row is told from row 0. Written under `A[2] = 1`.
fn number_rows(dev: &Ssd1322) {
    let col = dev.col_offset() as u8;
    send(dev, cmd::SET_COLUMN, &[col, col + 1]);
    send(dev, cmd::SET_ROW, &[0, 127]);
    send(dev, cmd::WRITE_RAM, &[]);
    for r in 0..128u8 {
        let px = |i: u8| -> u8 { if i == 7 || r & (1 << i) != 0 { 15 } else { 0 } };
        for pair in 0..4u8 {
            data(dev, &[(px(2 * pair) << 4) | px(2 * pair + 1)]);
        }
    }
}

/// The RAM row picture row `y` shows, by its number; `None` when blank. Two
/// rows on one glass row read as the bitwise OR of their numbers.
fn row_at(dev: &Ssd1322, y: u32) -> Option<u32> {
    if shown(dev, 7, y) == 0 {
        return None;
    }
    Some(
        (0..7)
            .filter(|i| shown(dev, *i, y) != 0)
            .map(|i| 1 << i)
            .sum(),
    )
}

/// Every picture row's RAM row, top to bottom.
fn rows(dev: &Ssd1322) -> alloc::vec::Vec<Option<u32>> {
    (0..dev.size().1).map(|y| row_at(dev, y)).collect()
}

#[test]
fn keepkeys_a0_14_11_puts_ram_row_0_at_the_top() {
    // The bootloader's and firmware's bring-up, byte for byte (issue #178).
    let dev = oled();
    for (c, args) in [
        (0xfd, &[0x12][..]),
        (0xae, &[]),
        (0xb3, &[0x91]),
        (0xca, &[0x3f]),
        (0xa2, &[0x00]),
        (0xa1, &[0x00]),
        (0x75, &[0x00, 0x3f]),
        (0x15, &[0x1c, 0x5b]),
        (0xa0, &[0x14, 0x11]),
        (0xb5, &[0x00]),
        (0xab, &[0x01]),
        (0xb4, &[0xa0, 0xfd]),
        (0xc1, &[0xff]),
        (0xc7, &[0x0f]),
        (0xb9, &[]),
        (0xb1, &[0xe2]),
        (0xd1, &[0x82, 0x20]),
        (0xbb, &[0x1f]),
        (0xb6, &[0x08]),
        (0xbe, &[0x07]),
        (0xa6, &[]),
        (0xaf, &[]),
    ] {
        send(&dev, c, args);
    }
    assert_eq!(dev.com_layout(), ComLayout::Dual);
    assert_eq!(dev.com0_at(), Com0At::Bottom);
    // The firmware streams the frame from row 0 down.
    number_rows(&dev);
    let upright: alloc::vec::Vec<_> = (0..64).map(Some).collect();
    assert_eq!(rows(&dev), upright, "RAM row y on picture row y");
}

#[test]
fn com_scan_direction_a4_reverses_the_enabled_lines() {
    let flipped: fn(u32) -> u32 = |y| 63 - y;
    let straight: fn(u32) -> u32 = |y| y;
    for (at, a4, expect) in [
        ("bottom", false, flipped),
        ("bottom", true, straight),
        ("top", false, straight),
        ("top", true, flipped),
    ] {
        let dev = build(&[("com0-at", Value::from(at))]);
        init(&dev);
        number_rows(&dev);
        let a = REMAP_NIBBLE | if a4 { REMAP_COM } else { 0 };
        send(&dev, cmd::REMAP, &[a, 0x11]);
        let want: alloc::vec::Vec<_> = (0..64).map(|y| Some(expect(y))).collect();
        assert_eq!(rows(&dev), want, "com0-at {at}, A[4] = {a4}");
    }
}

/// 128 rows of the given layout, COM0's row at the top so that picture row
/// `y` is glass row `g`, at 128 MUX with `A0h a b`.
fn tall(layout: &str, a: u8, b: u8, mux: u8) -> Ssd1322 {
    let dev = build(&[
        ("height", Value::from(128u64)),
        ("com-layout", Value::from(layout)),
        ("com0-at", Value::from("top")),
    ]);
    init(&dev);
    send(&dev, cmd::MUX, &[mux]);
    number_rows(&dev);
    send(&dev, cmd::REMAP, &[a, b]);
    dev
}

#[test]
fn odd_even_split_a5_relabels_the_banks_per_figure_10_6() {
    // Case 1 glass, case 1 setting: ROWg on COMg.
    let dev = tall("sequential", REMAP_NIBBLE, 0x01, 127);
    assert_eq!(
        rows(&dev),
        (0..128).map(Some).collect::<alloc::vec::Vec<_>>()
    );
    // Case 2 glass, case 2 setting: the same.
    let dev = tall("odd-even", REMAP_NIBBLE | REMAP_COM_SPLIT, 0x01, 127);
    assert_eq!(
        rows(&dev),
        (0..128).map(Some).collect::<alloc::vec::Vec<_>>()
    );
    // Case 2 glass without the split: the right bank is COM0-63, the left
    // COM64-127, and the glass alternates between them.
    let dev = tall("odd-even", REMAP_NIBBLE, 0x01, 127);
    let r = rows(&dev);
    assert_eq!(r[..4], [Some(0), Some(64), Some(1), Some(65)]);
    assert_eq!(r[126..], [Some(63), Some(127)]);
    // Case 1 glass with it: the right bank carries the even lines.
    let dev = tall("sequential", REMAP_NIBBLE | REMAP_COM_SPLIT, 0x01, 127);
    let r = rows(&dev);
    assert_eq!(r[..3], [Some(0), Some(2), Some(4)]);
    assert_eq!(r[63..66], [Some(126), Some(1), Some(3)]);
    assert_eq!(r[127], Some(127));
    // The split and the scan direction compose: COM[N-1] first.
    let dev = tall(
        "odd-even",
        REMAP_NIBBLE | REMAP_COM_SPLIT | REMAP_COM,
        0x01,
        127,
    );
    assert_eq!(
        rows(&dev),
        (0..128).rev().map(Some).collect::<alloc::vec::Vec<_>>()
    );
}

#[test]
fn dual_com_b4_drives_the_left_bank_with_the_right_banks_lines() {
    // B[4] is the *second* byte's bit 4; the first byte's is A[4].
    let dev = tall("sequential", REMAP_NIBBLE, REMAP_DUAL_COM | 0x01, 63);
    assert_eq!(dev.registers().remap, (REMAP_NIBBLE, 0x11));
    let r = rows(&dev);
    // Left pad j now carries COMj, so the upper half repeats the lower.
    assert_eq!(r[..64], r[64..]);
    assert_eq!(r[64], Some(0));
    // Without it, at 64 MUX, the left bank's COM64-127 are not scanned.
    let dev = tall("sequential", REMAP_NIBBLE | REMAP_COM, 0x01, 63);
    let r = rows(&dev);
    assert_eq!(r[0], Some(63), "A[4]: COM0 shows the last line");
    assert!(r[64..].iter().all(Option::is_none));

    // Figure 10-7's glass: at 64 MUX the left bank adds nothing either way.
    for b in [0x01, 0x11] {
        let dev = oled();
        init(&dev);
        number_rows(&dev);
        send(&dev, cmd::REMAP, &[REMAP_NIBBLE | REMAP_COM, b]);
        assert_eq!(
            rows(&dev),
            (0..64).map(Some).collect::<alloc::vec::Vec<_>>()
        );
    }
    // At 128 MUX without B[4], glass row g is also on COM(64 + g), a line
    // that is now scanned. Blank RAM row 1 and row 1 of the glass still shows
    // RAM row 65 through its left pad; with B[4] both pads carry COM1.
    let dev = build(&[("com0-at", Value::from("top"))]);
    init(&dev);
    send(&dev, cmd::MUX, &[127]);
    number_rows(&dev);
    send(&dev, cmd::SET_COLUMN, &[0x1c, 0x1d]);
    send(&dev, cmd::SET_ROW, &[1, 1]);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0; 4]);
    send(&dev, cmd::REMAP, &[REMAP_NIBBLE, 0x01]);
    assert_eq!(row_at(&dev, 1), Some(65));
    send(&dev, cmd::REMAP, &[REMAP_NIBBLE, 0x11]);
    assert_eq!(row_at(&dev, 1), None);
}

#[test]
fn the_glass_properties_are_validated() {
    assert!(bad(&[("com-layout", Value::from("interleaved"))]));
    assert!(bad(&[("com0-at", Value::from("left"))]));
    assert!(
        bad(&[
            ("height", Value::from(65u64)),
            ("com-layout", Value::from("dual"))
        ]),
        "Figure 10-7: 64 rows at most"
    );
    let tall = build(&[("height", Value::from(128u64))]);
    assert_eq!(tall.com_layout(), ComLayout::Sequential);
    assert_eq!(oled().com_layout(), ComLayout::Dual);
}

// ---------------------------------------------------------------------------
// Transports
// ---------------------------------------------------------------------------

/// The `i8080` region's behaviour, on a part with `dcx-bit = 16`.
fn port(dev: &Ssd1322) -> Arc<dyn MemOps> {
    match dev.i8080_region().expect("a mapped part").kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("an I/O region, not {other:?}"),
    }
}

const DATA: u64 = 1 << 16;

#[test]
fn reads_over_8080_are_a_dummy_then_ram_through_the_same_remap() {
    let dev = build(&[("dcx-bit", Value::from(16u64))]);
    let ops = port(&dev);
    let put = |at: u64, b: u8| ops.write(at, &[b], MemAttrs::DEFAULT).unwrap();
    for (at, b) in [
        (0, cmd::REMAP),
        (DATA, REMAP_NIBBLE),
        (DATA, 0x11),
        (0, cmd::SET_COLUMN),
        (DATA, 0x1c),
        (DATA, 0x1d),
        (0, cmd::SET_ROW),
        (DATA, 0),
        (DATA, 0),
        (0, cmd::WRITE_RAM),
        (DATA, 0x12),
        (DATA, 0x34),
        (DATA, 0x56),
        (DATA, 0x78),
        (0, cmd::SET_COLUMN),
        (DATA, 0x1c),
        (DATA, 0x1d),
        (0, cmd::READ_RAM),
    ] {
        put(at, b);
    }
    let ops = port(&dev);
    let get = |at: u64, attrs: MemAttrs| {
        let mut b = [0u8];
        ops.read(at, &mut b, attrs).unwrap();
        b[0]
    };
    // A debugger sees the latch and moves nothing.
    assert_eq!(get(DATA, MemAttrs::DEBUG), 0);
    assert_eq!(get(DATA, MemAttrs::DEBUG), 0);
    // Figure 8-4: the dummy, then the data in write order.
    let read: alloc::vec::Vec<u8> = (0..5).map(|_| get(DATA, MemAttrs::DEFAULT)).collect();
    assert_eq!(read, [0x00, 0x12, 0x34, 0x56, 0x78]);
    // Status, with no bits defined, reads zero and consumes nothing.
    assert_eq!(get(0, MemAttrs::DEFAULT), 0);
    // Without the nibble re-map the same RAM reads back in the other order.
    put_cmd(&ops, cmd::REMAP, &[0x00, 0x11]);
    put_cmd(&ops, cmd::SET_COLUMN, &[0x1c, 0x1c]);
    put_cmd(&ops, cmd::READ_RAM, &[]);
    let read: alloc::vec::Vec<u8> = (0..3).map(|_| get(DATA, MemAttrs::DEFAULT)).collect();
    assert_eq!(read[1..], [0x43, 0x21]);
}

fn put_cmd(ops: &Arc<dyn MemOps>, c: u8, args: &[u8]) {
    ops.write(0, &[c], MemAttrs::DEFAULT).unwrap();
    for a in args {
        ops.write(DATA, &[*a], MemAttrs::DEFAULT).unwrap();
    }
}

/// One `WRX` strobe on the pins.
fn strobe(dev: &Ssd1322, dcx: bool, byte: u8) {
    let pins = dev.i8080_pins();
    let host = WireId(1);
    for n in 0..8 {
        pins.drive(host, p::D0 + n, Level::from_bool(byte & (1 << n) != 0));
    }
    pins.drive(host, p::DCX, Level::from_bool(dcx));
    pins.drive(host, p::WRX, Level::Low);
    pins.drive(host, p::WRX, Level::High);
}

#[test]
fn the_8080_pins_and_the_port_feed_the_same_interpreter() {
    let a = oled();
    let b = build(&[("dcx-bit", Value::from(16u64))]);
    let ops = port(&b);
    for (dcx, byte) in [
        (false, cmd::SET_COLUMN),
        (true, 0x1c),
        (true, 0x1c),
        (false, cmd::WRITE_RAM),
        (true, 0xab),
        (true, 0xcd),
    ] {
        strobe(&a, dcx, byte);
        ops.write(if dcx { DATA } else { 0 }, &[byte], MemAttrs::DEFAULT)
            .unwrap();
    }
    let at = 0x1c * 4;
    let segs = |d: &Ssd1322| -> alloc::vec::Vec<u8> {
        (at..at + 4).map(|s| d.pixel(0, s).unwrap()).collect()
    };
    assert_eq!(segs(&a), [0xd, 0xc, 0xb, 0xa]);
    assert_eq!(segs(&a), segs(&b));

    // And a read on the pins drives the data lines. The write wrapped the
    // row pointer on, so both addresses are set again.
    strobe(&a, false, cmd::SET_ROW);
    strobe(&a, true, 0);
    strobe(&a, true, 0);
    strobe(&a, false, cmd::SET_COLUMN);
    strobe(&a, true, 0x1c);
    strobe(&a, true, 0x1c);
    strobe(&a, false, cmd::READ_RAM);
    let pins = a.i8080_pins();
    let mut got = alloc::vec::Vec::new();
    for _ in 0..3 {
        pins.drive(WireId(1), p::DCX, Level::High);
        pins.drive(WireId(1), p::RDX, Level::Low);
        got.push(pins.driving());
        pins.drive(WireId(1), p::RDX, Level::High);
    }
    assert_eq!(got, [Some(0), Some(0xab), Some(0xcd)]);
}

#[test]
fn both_spi_framings_land_in_the_same_ram() {
    let four = build(&[("interface", Value::from("spi4"))]);
    let three = build(&[("interface", Value::from("spi3"))]);
    let s4 = four.spi_slave();
    let s3 = three.spi_slave();
    for (dc, byte) in [
        (false, cmd::SET_COLUMN),
        (true, 3),
        (true, 3),
        (false, cmd::WRITE_RAM),
        (true, 0x9a),
        (true, 0xbc),
    ] {
        four.set_dc(Level::from_bool(dc));
        assert_eq!(
            exchange(&*s4, u32::from(byte)),
            0xff,
            "write-only: MISO floats"
        );
        exchange(&*s3, (u32::from(dc) << 8) | u32::from(byte));
    }
    for seg in 12..16 {
        assert_eq!(four.pixel(0, seg), three.pixel(0, seg));
    }
    assert_eq!(four.pixel(0, 15), Some(0x9));
    assert!(four.sink("dc", &[]).is_some());
    assert!(three.sink("dc", &[]).is_none(), "tied low on 3-wire");
    assert!(four.sink("wrx", &[]).is_none());
}

#[test]
fn the_command_lock_refuses_everything_but_fdh() {
    let dev = oled();
    send(&dev, cmd::SET_COLUMN, &[0, 0]);
    send(&dev, cmd::WRITE_RAM, &[]);
    send(&dev, cmd::LOCK, &[0x16]);
    assert!(dev.registers().locked);
    send(&dev, cmd::CONTRAST, &[0x00]);
    assert_eq!(dev.registers().contrast, 0x7f);
    send(&dev, cmd::WRITE_RAM, &[]);
    data(&dev, &[0xff, 0xff]);
    assert_eq!(dev.pixel(0, 0), Some(0), "no memory access while locked");
    send(&dev, cmd::LOCK, &[0x12]);
    send(&dev, cmd::CONTRAST, &[0x00]);
    assert_eq!(dev.registers().contrast, 0x00);
}

#[test]
fn res_low_resets_the_registers_and_keeps_gddram() {
    let dev = oled();
    init(&dev);
    fill_gradient(&dev);
    let res = dev.sink("res", &[]).expect("a pin");
    res.sink.set_level(WireId(1), res.line, Level::Low);
    assert_eq!(dev.registers(), Registers::new());
    assert_eq!(dev.pixel(63, 0x1c * 4 + 255), Some(15));
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

fn saved(dev: &Ssd1322) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("oled", SSD1322_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("oled", SSD1322_CLASS.name, SSD1322_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Ssd1322, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load(
            "oled",
            SSD1322_CLASS.name,
            SSD1322_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    let mut r = chunk.reader();
    dev.load(&mut r).unwrap();
    r.end().unwrap();
}

#[test]
fn a_snapshot_round_trips_gddram_and_resumes_mid_command_and_mid_column() {
    let dev = oled();
    init(&dev);
    fill_gradient(&dev);
    send(&dev, cmd::GRAY_TABLE, &[3; 15]);
    window(&dev);
    data(&dev, &[0x77]); // half a column
    dev.feed(false, cmd::SET_ROW);
    dev.feed(true, 5); // and half a command

    let bytes = saved(&dev);
    let other = oled();
    restore(&other, &bytes);
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(frame_hash(&other), frame_hash(&dev));
    assert_eq!(saved(&other), saved(&dev), "an identical state");

    // The half-finished command completes the same way on both.
    for d in [&dev, &other] {
        d.feed(true, 9);
        send(d, cmd::WRITE_RAM, &[]);
        data(d, &[0x12, 0x34]);
    }
    assert_eq!(other.registers().row, (5, 9));
    assert_eq!(saved(&other), saved(&dev));
}
