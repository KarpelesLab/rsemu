//! Tests for the SSD1306 family, against the datasheet section each one cites.

use super::*;

use alloc::string::ToString;

use crate::bus::spi::exchange;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::dev::lcd::panel::read_frame;

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

/// A controller built from `props`, panicking on a bad description.
fn build(props: &[(&str, Value)]) -> Ssd1306 {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    Ssd1306::new(&p).expect("a valid SSD1306 description")
}

/// The default part: a 128×64 SSD1306 on 4-wire SPI, glass the die's way up.
fn oled() -> Ssd1306 {
    build(&[])
}

/// One command byte, straight into the interpreter every transport shares.
fn cmd(dev: &Ssd1306, byte: u8) {
    dev.feed(false, byte);
}

/// One data byte.
fn data(dev: &Ssd1306, byte: u8) {
    dev.feed(true, byte);
}

/// Whether the pixel at `(x, y)` is lit, as a viewer sees it.
fn lit(dev: &Ssd1306, x: u32, y: u32) -> bool {
    let (width, _) = dev.shared.geometry();
    let mut row = alloc::vec![[0u8; 3]; width as usize];
    dev.shared.read_row(y, &mut row);
    row[x as usize] != [0, 0, 0]
}

/// FNV-1a over every visible pixel: the frame hash `ROADMAP.md` §12 compares.
fn frame_hash(dev: &Ssd1306) -> u64 {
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

/// The initialisation sequence every driver for a 128×64 module ships, and the
/// one issue #24 quotes: §10.1 in order, ending with the display on.
const INIT: &[u8] = &[
    0xae, // display off (§10.1.18)
    0xd5, 0x80, // clock divide / oscillator (§10.1.16)
    0xa8, 0x3f, // multiplex ratio 64 (§10.1.16)
    0xd3, 0x00, // display offset 0 (§10.1.20)
    0x40, // display start line 0 (§10.1.14)
    0x8d, 0x14, // charge pump on (§10.1.9)
    0x20, 0x00, // horizontal addressing (§10.1.3)
    0xa1, // segment remap (§10.1.11)
    0xc8, // COM scan remapped (§10.1.17)
    0xda, 0x12, // COM pins (§10.1.22)
    0x81, 0xcf, // contrast (§10.1.7)
    0xd9, 0xf1, // pre-charge (§10.1.21)
    0xdb, 0x40, // VCOMH deselect (§10.1.23)
    0xa4, // resume to RAM content (§10.1.12)
    0xa6, // normal, not inverse (§10.1.13)
    0xaf, // display on (§10.1.18)
];

/// The frame the tests paint: a one-pixel checkerboard, lit where `x + y` is
/// even. A byte is one column of one page with `D0` at the top (§8.7), so an
/// even column is `01010101` and an odd one `10101010`.
fn checkerboard_byte(index: usize) -> u8 {
    if (index % 128).is_multiple_of(2) {
        0x55
    } else {
        0xaa
    }
}

// ---------------------------------------------------------------------------
// The whole path
// ---------------------------------------------------------------------------

#[test]
fn the_init_sequence_and_a_full_frame_light_the_expected_pixels() {
    // The module the sequence is written for: `A1h`/`C8h` are in it because the
    // glass is bonded 180° to the die, not because the picture wants mirroring.
    let dev = build(&[("mount", Value::from("rotated"))]);
    for byte in INIT {
        cmd(&dev, *byte);
    }
    assert!(dev.registers().display_on);
    assert_eq!(dev.registers().mode, AddrMode::Horizontal);
    assert_eq!(dev.registers().contrast, 0xcf);
    assert_eq!(
        dev.unlisted_commands(),
        0,
        "every byte of INIT is a command"
    );

    let frame: alloc::vec::Vec<u8> = (0..1024).map(checkerboard_byte).collect();
    for byte in &frame {
        data(&dev, *byte);
    }

    // Exactly the claim issue #24 makes: the byte at `(y / 8) * 128 + x` of the
    // stream, bit `y % 8`, is the pixel at `(x, y)`.
    for y in 0..64u32 {
        for x in 0..128u32 {
            let byte = frame[(y as usize / 8) * 128 + x as usize];
            let want = (byte >> (y % 8)) & 1 != 0;
            assert_eq!(lit(&dev, x, y), want, "pixel ({x}, {y})");
        }
    }
    // And it really is the checkerboard, not a uniform field dressed up as one.
    assert!(lit(&dev, 0, 0));
    assert!(!lit(&dev, 1, 0));
    assert!(!lit(&dev, 0, 1));
    assert!(lit(&dev, 127, 63));
}

#[test]
fn a_frame_hash_of_the_checkerboard_is_stable_across_two_runs() {
    let paint = || {
        let dev = build(&[("mount", Value::from("rotated"))]);
        for byte in INIT {
            cmd(&dev, *byte);
        }
        for i in 0..1024 {
            data(&dev, checkerboard_byte(i));
        }
        dev
    };
    let first = paint();
    let second = paint();
    assert_eq!(frame_hash(&first), frame_hash(&second));
    // Two captures of the same panel agree too: `read_row` has no side effect,
    // which is the `MemAttrs::debug` rule applied to a picture.
    assert_eq!(frame_hash(&first), frame_hash(&first));
    assert_eq!(first.shared.generation(), second.shared.generation());
    // A capture must not move the generation, or a host that draws on change
    // draws forever.
    let before = first.shared.generation();
    let _ = frame_hash(&first);
    assert_eq!(first.shared.generation(), before);
}

// ---------------------------------------------------------------------------
// Addressing (§10.1.3)
// ---------------------------------------------------------------------------

#[test]
fn page_mode_wraps_the_column_within_the_page_and_does_not_advance_the_page() {
    let dev = oled();
    // Page mode is the reset default (§10.1.3: "Page addressing mode (RESET)"),
    // so this only sets the pointer: page 3, column 126.
    cmd(&dev, 0xb3);
    cmd(&dev, 0x0e); // lower nibble: column 0x_E
    cmd(&dev, 0x17); // higher nibble: column 0x7E = 126
    assert_eq!(dev.registers().page, 3);
    assert_eq!(dev.registers().column, 126);

    data(&dev, 0x11);
    data(&dev, 0x22);
    // §10.1.1: at the end of RAM the column resets to 0 and **the page address
    // is not changed**. That is the whole difference from horizontal mode.
    data(&dev, 0x33);
    assert_eq!(dev.registers().page, 3, "page mode never advances the page");
    assert_eq!(dev.registers().column, 1);
    assert_eq!(dev.gddram(3, 126), Some(0x11));
    assert_eq!(dev.gddram(3, 127), Some(0x22));
    assert_eq!(dev.gddram(3, 0), Some(0x33));
    assert_eq!(dev.gddram(4, 0), Some(0x00), "and page 4 is untouched");
}

#[test]
fn horizontal_mode_wraps_from_the_last_column_to_the_next_page_within_the_ranges() {
    let dev = oled();
    cmd(&dev, 0x20);
    cmd(&dev, 0x00); // horizontal
    cmd(&dev, 0x21);
    cmd(&dev, 4); // column 4..6
    cmd(&dev, 6);
    cmd(&dev, 0x22);
    cmd(&dev, 1); // page 1..2
    cmd(&dev, 2);
    // §10.1.4/§10.1.5: setting a range also resets the pointer to its start.
    assert_eq!(dev.registers().column, 4);
    assert_eq!(dev.registers().page, 1);

    // Six bytes exactly fill the window: three columns by two pages.
    for i in 0..6u8 {
        data(&dev, 0xa0 + i);
    }
    assert_eq!(dev.gddram(1, 4), Some(0xa0));
    assert_eq!(dev.gddram(1, 5), Some(0xa1));
    assert_eq!(dev.gddram(1, 6), Some(0xa2));
    // Column wrapped to the start of the window and the page advanced.
    assert_eq!(dev.gddram(2, 4), Some(0xa3));
    assert_eq!(dev.gddram(2, 6), Some(0xa5));
    // And at the end of the page range, back to the first page of it: the
    // seventh byte overwrites the first.
    assert_eq!(dev.registers().page, 1);
    assert_eq!(dev.registers().column, 4);
    data(&dev, 0xa6);
    assert_eq!(dev.gddram(1, 4), Some(0xa6));
    assert_eq!(
        dev.gddram(0, 4),
        Some(0x00),
        "outside the window, untouched"
    );
    assert_eq!(dev.gddram(1, 7), Some(0x00));
}

#[test]
fn vertical_mode_advances_the_page_first() {
    let dev = oled();
    cmd(&dev, 0x20);
    cmd(&dev, 0x01); // vertical
    cmd(&dev, 0x21);
    cmd(&dev, 10);
    cmd(&dev, 11);
    cmd(&dev, 0x22);
    cmd(&dev, 0);
    cmd(&dev, 1);

    for i in 0..4u8 {
        data(&dev, 0xb0 + i);
    }
    // Page first: (0,10), (1,10), then the column moves.
    assert_eq!(dev.gddram(0, 10), Some(0xb0));
    assert_eq!(dev.gddram(1, 10), Some(0xb1));
    assert_eq!(dev.gddram(0, 11), Some(0xb2));
    assert_eq!(dev.gddram(1, 11), Some(0xb3));
    // And at the end of both ranges, back to the start of the window.
    assert_eq!(dev.registers().page, 0);
    assert_eq!(dev.registers().column, 10);
    data(&dev, 0xb4);
    assert_eq!(
        dev.gddram(0, 10),
        Some(0xb4),
        "the fifth byte rewrote (0, 10)"
    );
}

// ---------------------------------------------------------------------------
// Output mapping
// ---------------------------------------------------------------------------

/// Put one lit dot at RAM `(page, column)`, bit `bit`.
fn dot(dev: &Ssd1306, page: u8, column: u8, bit: u8) {
    cmd(dev, 0xb0 | (page & 7));
    cmd(dev, column & 0x0f);
    cmd(dev, 0x10 | (column >> 4));
    data(dev, 1 << bit);
}

#[test]
fn segment_remap_mirrors_x_and_com_scan_direction_mirrors_y() {
    let dev = oled();
    cmd(&dev, 0xaf); // §10.1.18: the panel is off out of reset
    dot(&dev, 0, 3, 2); // RAM row 2, RAM column 3

    // §10.1.11 `A0h` and §10.1.17 `C0h` are both the reset state: the die's own
    // order, column 0 on SEG0 and COM0 scanned first.
    assert!(lit(&dev, 3, 2));

    cmd(&dev, 0xa1); // column 127 is SEG0
    assert!(!lit(&dev, 3, 2));
    assert!(lit(&dev, 124, 2), "127 - 3");

    cmd(&dev, 0xc8); // scan from COM[N-1]
    assert!(lit(&dev, 124, 61), "63 - 2");

    cmd(&dev, 0xa0);
    assert!(lit(&dev, 3, 61), "back to the unmirrored column");
    cmd(&dev, 0xc0);
    assert!(lit(&dev, 3, 2));

    // The same two commands on a rotated module cancel the bonding instead —
    // which is why every real initialisation sequence contains both.
    let module = build(&[("mount", Value::from("rotated"))]);
    cmd(&module, 0xaf);
    cmd(&module, 0xa1);
    cmd(&module, 0xc8);
    dot(&module, 0, 3, 2);
    assert!(
        lit(&module, 3, 2),
        "a rotated module with A1h/C8h is upright"
    );
}

#[test]
fn seg_flip_and_com_flip_each_reverse_one_axis_and_both_are_rotated() {
    let draw = |props: &[(&str, Value)]| {
        let dev = build(props);
        cmd(&dev, 0xaf);
        dot(&dev, 0, 3, 2); // RAM row 2, RAM column 3
        dev
    };
    let yes = Value::from(true);
    let seg = draw(&[("seg-flip", yes.clone())]);
    assert!(lit(&seg, 124, 2), "the last segment under the left column");
    let com = draw(&[("com-flip", yes.clone())]);
    assert!(lit(&com, 3, 61), "the last common along the top row");

    // Both flips are the rotated mount, and a flip cancels its half of one.
    let both = draw(&[("seg-flip", yes.clone()), ("com-flip", yes.clone())]);
    let rotated = draw(&[("mount", Value::from("rotated"))]);
    assert_eq!(frame_hash(&both), frame_hash(&rotated));
    let rotated_com = draw(&[("mount", Value::from("rotated")), ("com-flip", yes.clone())]);
    assert_eq!(frame_hash(&rotated_com), frame_hash(&seg));
    let rotated_seg = draw(&[("mount", Value::from("rotated")), ("seg-flip", yes.clone())]);
    assert_eq!(frame_hash(&rotated_seg), frame_hash(&com));
    let unturned = draw(&[
        ("mount", Value::from("rotated")),
        ("seg-flip", yes.clone()),
        ("com-flip", yes),
    ]);
    assert_eq!(frame_hash(&unturned), frame_hash(&draw(&[])));

    // On an SH1106 the flip mirrors the visible window, SEG2..SEG129, as the
    // rotated mount does: RAM column 5 is visible column 3 unflipped.
    let sh1106 = build(&[
        ("variant", Value::from("sh1106")),
        ("seg-flip", Value::from(true)),
    ]);
    cmd(&sh1106, 0xaf);
    dot(&sh1106, 0, 5, 2);
    assert!(lit(&sh1106, 124, 2));
}

#[test]
fn display_start_line_scrolls_the_output_without_touching_ram() {
    let dev = oled();
    cmd(&dev, 0xaf);
    dot(&dev, 0, 0, 0); // RAM row 0
    let ram = dev.contents();

    assert!(lit(&dev, 0, 0));
    // §10.1.14: `40h + n` starts the row counter at RAM row n, so the picture
    // moves *up* by n and wraps within 64 rows.
    cmd(&dev, 0x40 | 1);
    assert!(!lit(&dev, 0, 0));
    assert!(lit(&dev, 0, 63), "RAM row 0 is now the last scanned row");
    cmd(&dev, 0x40 | 63);
    assert!(lit(&dev, 0, 1));

    // §10.1.20: the offset shifts by COM, i.e. the other way.
    cmd(&dev, 0x40);
    cmd(&dev, 0xd3);
    cmd(&dev, 5);
    assert!(lit(&dev, 0, 5), "the picture moved down by five COM lines");

    assert_eq!(dev.contents(), ram, "and GDDRAM never moved");
}

#[test]
fn inverse_mode_and_entire_display_on_change_the_output_not_the_ram() {
    let dev = oled();
    cmd(&dev, 0xaf);
    dot(&dev, 0, 0, 0);
    let ram = dev.contents();
    assert!(lit(&dev, 0, 0));
    assert!(!lit(&dev, 1, 0));

    cmd(&dev, 0xa7); // §10.1.13: inverse
    assert!(!lit(&dev, 0, 0));
    assert!(lit(&dev, 1, 0));
    cmd(&dev, 0xa6);
    assert!(lit(&dev, 0, 0));

    // §10.1.12: "Entire display ON … Output ignores RAM content", so there is
    // nothing left for `A7h` to invert and `A5h` wins outright.
    cmd(&dev, 0xa5);
    assert!(lit(&dev, 0, 0));
    assert!(lit(&dev, 99, 40));
    cmd(&dev, 0xa7);
    assert!(lit(&dev, 99, 40), "A5h ignores RAM, and A7h inverts RAM");
    cmd(&dev, 0xa4);
    assert!(
        lit(&dev, 99, 40),
        "A4h hands it back, and A7h is still inverse"
    );
    cmd(&dev, 0xa6);
    assert!(!lit(&dev, 99, 40), "and now the picture is RAM again");

    assert_eq!(dev.contents(), ram, "none of it touched a byte of GDDRAM");
}

#[test]
fn display_off_is_black_and_on_restores_the_frame() {
    let dev = oled();
    cmd(&dev, 0xaf);
    for i in 0..1024 {
        // Page mode: one page at a time, so this does not depend on `20h`.
        if i % 128 == 0 {
            cmd(&dev, 0xb0 | (i / 128) as u8);
            cmd(&dev, 0x00);
            cmd(&dev, 0x10);
        }
        data(&dev, checkerboard_byte(i));
    }
    let painted = frame_hash(&dev);
    let ram = dev.contents();

    cmd(&dev, 0xae); // §10.1.18: display off
    for y in 0..64 {
        for x in 0..128 {
            assert!(!lit(&dev, x, y), "({x}, {y}) is lit with the display off");
        }
    }
    assert_eq!(dev.contents(), ram, "and GDDRAM survived");

    cmd(&dev, 0xaf);
    assert_eq!(frame_hash(&dev), painted, "the same picture came back");
}

#[test]
fn the_multiplex_ratio_blanks_the_rows_past_it() {
    let dev = oled();
    cmd(&dev, 0xaf);
    dot(&dev, 4, 0, 0); // RAM row 32
    assert!(lit(&dev, 0, 32));

    // §10.1.16: a 128×32 module drives 32 COM lines. Rows past them are not
    // driven at all.
    cmd(&dev, 0xa8);
    cmd(&dev, 31);
    assert!(!lit(&dev, 0, 32));
    assert_eq!(dev.registers().multiplex, 31);

    // "Invalid entries are ignored": the datasheet's range is 16 to 64 lines.
    cmd(&dev, 0xa8);
    cmd(&dev, 3);
    assert_eq!(
        dev.registers().multiplex,
        31,
        "a ratio below 16MUX is ignored"
    );
}

#[test]
fn contrast_scales_a_lit_dot_and_leaves_an_unlit_one_alone() {
    let dev = oled();
    cmd(&dev, 0xaf);
    dot(&dev, 0, 0, 0);
    let mut row = alloc::vec![[0u8; 3]; 128];
    dev.shared.read_row(0, &mut row);
    // §10.1.7: the reset contrast is 7Fh, and it is a segment *drive current*.
    assert_eq!(row[0], [0x7f, 0x7f, 0x7f]);
    assert_eq!(row[1], [0, 0, 0]);

    cmd(&dev, 0x81);
    cmd(&dev, 0xcf);
    dev.shared.read_row(0, &mut row);
    assert_eq!(row[0], [0xcf, 0xcf, 0xcf]);
    assert_eq!(
        row[1],
        [0, 0, 0],
        "an unlit dot draws no current either way"
    );
}

// ---------------------------------------------------------------------------
// The SH1106
// ---------------------------------------------------------------------------

#[test]
fn the_sh1106_shifts_the_visible_window_two_columns() {
    let sh = build(&[("variant", Value::from("sh1106"))]);
    cmd(&sh, 0xaf);
    // 132 columns of RAM, and the 128-dot glass hangs off SEG2..SEG129.
    assert_eq!(sh.variant().ram_columns(), 132);
    assert_eq!(sh.variant().column_offset(), 2);

    dot(&sh, 0, 4, 0);
    // RAM column 4 shows at x = 2, because the glass starts at SEG2. A driver
    // written for an SSD1306 is two pixels out on every column, which is the
    // single most reported bug in this family.
    assert!(lit(&sh, 2, 0));
    assert!(!lit(&sh, 4, 0));

    // And the two columns the glass does not reach hold bytes nobody sees.
    dot(&sh, 0, 0, 0);
    dot(&sh, 0, 1, 0);
    assert_eq!(sh.gddram(0, 0), Some(1));
    assert_eq!(sh.gddram(0, 1), Some(1));
    for x in 0..128 {
        let want = x == 2;
        assert_eq!(lit(&sh, x, 0), want, "column {x} of row 0");
    }
    // 132 columns of RAM exist even though 128 pixels do.
    assert_eq!(sh.gddram(0, 131), Some(0));
    assert_eq!(sh.gddram(0, 132), None);

    let ssd = oled();
    cmd(&ssd, 0xaf);
    dot(&ssd, 0, 0, 0);
    assert!(lit(&ssd, 0, 0), "on an SSD1306 column 0 is the left edge");

    // The SH1106 has no addressing-mode commands at all; `20h` is not in its
    // table, so it is counted rather than obeyed.
    cmd(&sh, 0x20);
    assert_eq!(sh.registers().mode, AddrMode::Page);
    assert!(sh.unlisted_commands() >= 1);
}

// ---------------------------------------------------------------------------
// Transports
// ---------------------------------------------------------------------------

#[test]
fn the_four_wire_spi_transport_reads_the_dc_pin_and_frames_eight_bits() {
    let dev = build(&[("interface", Value::from("spi4"))]);
    let slave = dev.spi_slave();
    assert_eq!(slave.format().bits, 8);
    assert_eq!(slave.format().mode, Mode::Mode0);
    assert_eq!(slave.format().order, BitOrder::MsbFirst);

    dev.set_dc(Level::Low);
    exchange(&*slave, 0xaf); // display on, as a command
    assert!(dev.registers().display_on);

    dev.set_dc(Level::High);
    exchange(&*slave, 0x5a); // the same byte value, now as data
    assert_eq!(dev.gddram(0, 0), Some(0x5a));
    assert_eq!(dev.unlisted_commands(), 0);
}

#[test]
fn the_three_wire_spi_transport_carries_dc_in_the_ninth_bit() {
    let dev = build(&[("interface", Value::from("spi3"))]);
    let slave = dev.spi_slave();
    // §8.1.4: nine bits, the first of them D/C̅.
    assert_eq!(slave.format().bits, 9);

    exchange(&*slave, 0xaf); // bit 8 clear: a command
    assert!(dev.registers().display_on);
    exchange(&*slave, 0x100 | 0x5a); // bit 8 set: data
    assert_eq!(dev.gddram(0, 0), Some(0x5a));
    // And the pin is irrelevant here, which is why the board needs no wire.
    dev.set_dc(Level::High);
    exchange(&*slave, 0xa5);
    assert!(dev.registers().entire_on);
}

#[test]
fn the_i2c_transport_with_control_bytes_lands_in_the_same_ram() {
    let dev = build(&[
        ("interface", Value::from("i2c")),
        ("mount", Value::from("rotated")),
    ]);
    let slave = dev.i2c_slave();
    assert_eq!(dev.address(), Address::Seven(0x3c));

    // §8.1.5.1: the slave address, then a control byte with `Co` clear and
    // `D/C̅` clear — every byte until the STOP is a command.
    assert_eq!(
        slave.address(Address::Seven(0x3c), Direction::Write),
        Ack::Ack
    );
    assert_eq!(slave.write(0x00), Ack::Ack);
    for byte in INIT {
        assert_eq!(slave.write(*byte), Ack::Ack);
    }
    slave.stop();

    // And a whole frame behind one `40h`, which is how every I²C driver does it.
    assert_eq!(
        slave.address(Address::Seven(0x3c), Direction::Write),
        Ack::Ack
    );
    assert_eq!(slave.write(0x40), Ack::Ack);
    for i in 0..1024 {
        assert_eq!(slave.write(checkerboard_byte(i)), Ack::Ack);
    }
    slave.stop();

    // The identical picture the SPI path produced, from the identical bytes.
    let spi = build(&[("mount", Value::from("rotated"))]);
    for byte in INIT {
        cmd(&spi, *byte);
    }
    for i in 0..1024 {
        data(&spi, checkerboard_byte(i));
    }
    assert_eq!(dev.contents(), spi.contents());
    assert_eq!(frame_hash(&dev), frame_hash(&spi));
}

#[test]
fn the_i2c_co_bit_takes_exactly_one_byte_before_another_control_byte() {
    let dev = build(&[("interface", Value::from("i2c"))]);
    let slave = dev.i2c_slave();
    slave.address(Address::Seven(0x3c), Direction::Write);
    // §8.1.5.1: `Co = 1` means "one byte of this type, then another control
    // byte". A stream that got this wrong would read the next control byte as
    // a pixel.
    slave.write(CONTROL_CO); // Co, command
    slave.write(0xaf);
    slave.write(CONTROL_CO | CONTROL_DC); // Co, data
    slave.write(0x3c);
    slave.write(0x00); // back to a command stream
    slave.write(0xa5);
    slave.stop();

    assert!(dev.registers().display_on);
    assert!(dev.registers().entire_on);
    assert_eq!(dev.gddram(0, 0), Some(0x3c));
    assert_eq!(dev.unlisted_commands(), 0);
}

#[test]
fn the_i2c_face_answers_only_its_own_address_and_refuses_a_read() {
    let dev = build(&[
        ("interface", Value::from("i2c")),
        ("address", Value::from(u64::from(I2C_ADDRESS_SA0_HIGH))),
    ]);
    let slave = dev.i2c_slave();
    assert_eq!(
        slave.address(Address::Seven(I2C_ADDRESS_SA0_LOW), Direction::Write),
        Ack::Nack,
        "SA0 is high on this board"
    );
    assert_eq!(
        slave.address(Address::Seven(I2C_ADDRESS_SA0_HIGH), Direction::Write),
        Ack::Ack
    );
    // §8.1.5.2 describes no read sequence and the part cannot drive SDA with
    // GDDRAM, so answering one would be invention.
    assert_eq!(
        slave.address(Address::Seven(I2C_ADDRESS_SA0_HIGH), Direction::Read),
        Ack::Nack
    );
    // A byte arriving with no address phase is refused rather than written.
    slave.stop();
    assert_eq!(slave.write(0x40), Ack::Nack);
}

// ---------------------------------------------------------------------------
// Framing the command stream
// ---------------------------------------------------------------------------

#[test]
fn a_scroll_setup_with_six_parameters_does_not_desynchronise_the_stream() {
    let dev = oled();
    cmd(&dev, 0xaf);
    // §10.2.1: `26h` takes A..F — six bytes, three of them dummies. A model
    // that took five would read `FFh` as a command and the picture after it
    // would be garbage rather than merely wrong.
    for byte in [0x26, 0x00, 0x00, 0x00, 0x07, 0x00, 0xff] {
        cmd(&dev, byte);
    }
    cmd(&dev, 0x2f); // activate
    assert!(dev.registers().scrolling);
    assert_eq!(
        dev.unlisted_commands(),
        0,
        "no parameter was read as a command"
    );

    // §10.2.4: `29h` takes five.
    for byte in [0x29, 0x00, 0x00, 0x00, 0x07, 0x01] {
        cmd(&dev, byte);
    }
    cmd(&dev, 0x2e);
    assert!(!dev.registers().scrolling);
    assert_eq!(dev.unlisted_commands(), 0);

    // And the stream is still in sync: a data byte lands where it should.
    dot(&dev, 2, 9, 3);
    assert_eq!(dev.gddram(2, 9), Some(1 << 3));
    assert_eq!(dev.unlisted_commands(), 0);
}

#[test]
fn a_command_the_datasheet_does_not_list_is_counted_and_ignored() {
    let dev = oled();
    cmd(&dev, 0xe3); // §10.1.24: NOP is listed and does nothing
    assert_eq!(dev.unlisted_commands(), 0);
    cmd(&dev, 0xfe);
    cmd(&dev, 0x34);
    assert_eq!(dev.unlisted_commands(), 2);
    assert_eq!(dev.registers(), Registers::new(), "and nothing else moved");
}

#[test]
fn the_reset_pin_restores_every_register_and_keeps_gddram() {
    let dev = oled();
    cmd(&dev, 0xaf);
    cmd(&dev, 0x81);
    cmd(&dev, 0x10);
    dot(&dev, 1, 1, 1);
    let ram = dev.contents();

    let sink = Device::sink(&dev, pin::RES, &[]).expect("the part has a RES pin");
    assert_eq!(sink.line, pin::RES_LINE);
    sink.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::Low);

    // §8.5 leaves the display off and every register at its default.
    assert_eq!(dev.registers(), Registers::new());
    assert!(!dev.registers().display_on);
    // But GDDRAM survives: the initialisation sequence every driver ships
    // clears the screen itself, precisely because reset does not.
    assert_eq!(dev.contents(), ram);
}

// ---------------------------------------------------------------------------
// Descriptions this model refuses
// ---------------------------------------------------------------------------

#[test]
fn a_description_that_cannot_be_a_module_is_refused() {
    let bad = |props: &[(&str, Value)]| -> String {
        let mut p = Props::new();
        for (name, value) in props {
            p.insert(*name, value.clone());
        }
        Ssd1306::new(&p)
            .expect_err("this description is not a part")
            .to_string()
    };
    assert!(bad(&[("variant", Value::from("ssd1331"))]).contains("variant"));
    assert!(bad(&[("interface", Value::from("spi5"))]).contains("interface"));
    assert!(bad(&[("mount", Value::from("sideways"))]).contains("mount"));
    // GDDRAM is eight-row pages, so a panel is a whole number of them.
    assert!(bad(&[("height", Value::from(60u64))]).contains("pages"));
    assert!(bad(&[("height", Value::from(96u64))]).contains("row counter"));
    // 132 columns, of which a 128-dot glass shows 128 from SEG2.
    assert!(
        bad(&[
            ("variant", Value::from("sh1106")),
            ("width", Value::from(132u64)),
        ])
        .contains("GDDRAM")
    );
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

/// Everything a controller would write to a snapshot.
fn saved(dev: &Ssd1306) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("oled", SSD1306_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("oled", SSD1306_CLASS.name, SSD1306_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

/// Load a controller from what [`saved`] produced.
fn restore(dev: &Ssd1306, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load(
            "oled",
            SSD1306_CLASS.name,
            SSD1306_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    dev.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_snapshot_round_trips_the_framebuffer_and_the_registers() {
    let dev = build(&[("mount", Value::from("rotated"))]);
    for byte in INIT {
        cmd(&dev, *byte);
    }
    for i in 0..1024 {
        data(&dev, checkerboard_byte(i));
    }
    cmd(&dev, 0xd3);
    cmd(&dev, 7);
    // A command halfway through its parameters: a snapshot taken here has to
    // resume rather than read the contrast byte as a command.
    cmd(&dev, 0x81);

    let bytes = saved(&dev);
    let other = build(&[("mount", Value::from("rotated"))]);
    restore(&other, &bytes);

    // **The framebuffer is the point.** `lcd.scanout` saves six registers and
    // no pixels because its pixels belong to the RAM device; this one has no
    // such owner, so the picture is in the chunk or it is gone.
    assert_eq!(other.contents(), dev.contents());
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(other.shared.generation(), dev.shared.generation());
    assert_eq!(frame_hash(&other), frame_hash(&dev));

    // And the half-finished command lands on the restored copy exactly as it
    // does on the original.
    cmd(&dev, 0x2a);
    cmd(&other, 0x2a);
    assert_eq!(other.registers().contrast, 0x2a);
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(frame_hash(&other), frame_hash(&dev));

    // And their chunks are byte-identical, which is the "identical state hash"
    // `CLAUDE.md` asks for without a machine to take one from.
    assert_eq!(saved(&other), saved(&dev));
}

#[test]
fn a_snapshot_of_an_i2c_panel_resumes_mid_transaction() {
    let dev = build(&[("interface", Value::from("i2c"))]);
    let slave = dev.i2c_slave();
    slave.address(Address::Seven(0x3c), Direction::Write);
    slave.write(0x40); // a data stream is open

    let bytes = saved(&dev);
    let other = build(&[("interface", Value::from("i2c"))]);
    restore(&other, &bytes);

    // The restored panel is still inside the data stream: the next byte is a
    // pixel, not a control byte.
    other.i2c_slave().write(0x81);
    assert_eq!(other.gddram(0, 0), Some(0x81));
    assert_eq!(other.registers().contrast, RESET_CONTRAST);
}

// ---------------------------------------------------------------------------
// The SH1107
// ---------------------------------------------------------------------------

/// A 128-wide, 64-high SH1107 module bonded as the BitBox02's is: the glass's
/// top row on COM96, SEG127 under its left column.
fn sh1107() -> Ssd1306 {
    build(&[
        ("variant", Value::from("sh1107")),
        ("width", Value::from(128u64)),
        ("height", Value::from(64u64)),
        ("com-base", Value::from(96u64)),
        ("seg-flip", Value::from(true)),
    ])
}

/// What the BitBox02's firmware sends (its `sh1107_configure`, Apache-2.0):
/// vertical addressing, segment remap, normal scan, 64 lines, offset 96.
const SH1107_INIT: &[u8] = &[
    0xae, 0x81, 0xff, 0x21, 0xa1, 0xc0, 0xa6, 0xa8, 0x3f, 0xd3, 0x60, 0xd5, 0xf0, 0xd9, 0x22, 0xdb,
    0x35, 0xad, 0x8a, 0xa4, 0xaf,
];

/// A picture with no symmetry to hide a flip: pixel (x, y) lit when
/// `(x * 3 + y * 5) % 7 == 0`.
fn sh1107_pixel(x: u32, y: u32) -> bool {
    (x * 3 + y * 5).is_multiple_of(7)
}

/// Send it as the BitBox02 does: one column (glass row) at a time, sixteen
/// bytes of page down it, `x = 8 · byte + bit`.
fn sh1107_frame(dev: &Ssd1306) {
    for y in 0..64u32 {
        cmd(dev, (y & 0x0f) as u8);
        cmd(dev, 0x10 | (y >> 4) as u8);
        for byte in 0..16u32 {
            let mut b = 0u8;
            for bit in 0..8u32 {
                if sh1107_pixel(8 * byte + bit, y) {
                    b |= 1 << bit;
                }
            }
            data(dev, b);
        }
    }
}

#[test]
fn an_sh1107_puts_its_columns_on_the_commons_and_its_pages_on_the_segments() {
    let dev = sh1107();
    for byte in SH1107_INIT {
        cmd(&dev, *byte);
    }
    sh1107_frame(&dev);
    for y in 0..64 {
        for x in 0..128 {
            assert_eq!(lit(&dev, x, y), sh1107_pixel(x, y), "({x}, {y})");
        }
    }
    // Vertical addressing wrapped the page and kept the column (SH1107 §3):
    // the last column written is 63, page back to 0.
    assert_eq!((dev.registers().column, dev.registers().page), (63, 0));
    assert_eq!(dev.unlisted_commands(), 0);
}

#[test]
fn the_bitbox02_mirror_turns_the_sh1107_picture_half_round() {
    let dev = sh1107();
    for byte in SH1107_INIT {
        cmd(&dev, *byte);
    }
    sh1107_frame(&dev);
    // Its `sh1107_mirror(true)`: segment remap off, scan reversed, offset 32.
    for byte in [0xa0, 0xc8, 0xd3, 0x20] {
        cmd(&dev, byte);
    }
    for y in 0..64 {
        for x in 0..128 {
            assert_eq!(lit(&dev, x, y), sh1107_pixel(127 - x, 63 - y), "({x}, {y})");
        }
    }
}

#[test]
fn an_sh1107_com_flip_turns_the_rows_before_com_base_places_them() {
    let dev = build(&[
        ("variant", Value::from("sh1107")),
        ("width", Value::from(128u64)),
        ("height", Value::from(64u64)),
        ("com-base", Value::from(96u64)),
        ("seg-flip", Value::from(true)),
        ("com-flip", Value::from(true)),
    ]);
    for byte in SH1107_INIT {
        cmd(&dev, *byte);
    }
    sh1107_frame(&dev);
    for y in 0..64 {
        for x in 0..128 {
            assert_eq!(lit(&dev, x, y), sh1107_pixel(x, 63 - y), "({x}, {y})");
        }
    }
}

#[test]
fn the_sh1107_start_line_is_dch_and_its_page_mode_has_sixteen_pages() {
    let dev = sh1107();
    // 40h is not an SH1107 command; DCh with a parameter is the start line.
    cmd(&dev, 0x40);
    assert_eq!(dev.unlisted_commands(), 1);
    cmd(&dev, 0xdc);
    cmd(&dev, 0x05);
    assert_eq!(dev.registers().start_line, 5);
    // Page addressing (the reset mode): page 15 exists, and the column wraps
    // within it.
    cmd(&dev, 0xbf);
    cmd(&dev, 0x0f);
    cmd(&dev, 0x17);
    data(&dev, 0xa5);
    assert_eq!(dev.gddram(15, 127), Some(0xa5));
    assert_eq!((dev.registers().column, dev.registers().page), (0, 15));
    // The reset values are the SH1107's own.
    let regs = sh1107().registers();
    assert_eq!(
        (regs.contrast, regs.multiplex, regs.vcomh),
        (0x80, 0x7f, 0x35)
    );
}

#[test]
fn an_sh1107_snapshot_round_trips() {
    let dev = sh1107();
    for byte in SH1107_INIT {
        cmd(&dev, *byte);
    }
    sh1107_frame(&dev);
    cmd(&dev, 0xdc);
    let other = sh1107();
    restore(&other, &saved(&dev));
    assert_eq!(other.contents(), dev.contents());
    assert_eq!(frame_hash(&other), frame_hash(&dev));
    cmd(&dev, 0x07);
    cmd(&other, 0x07);
    assert_eq!(other.registers().start_line, 7);
    assert_eq!(saved(&other), saved(&dev));
}

#[test]
fn sh1107_only_properties_are_refused_elsewhere() {
    let mut p = Props::new();
    p.insert("com-base", Value::from(96u64));
    assert!(Ssd1306::new(&p).is_err());
    // The flips describe any glass (issue #208).
    for variant in Variant::NAMES {
        for flip in ["seg-flip", "com-flip"] {
            let mut p = Props::new();
            p.insert("variant", Value::from(*variant));
            p.insert(flip, Value::from(true));
            assert!(Ssd1306::new(&p).is_ok(), "{variant} with {flip}");
        }
    }
    let mut p = Props::new();
    p.insert("variant", Value::from("sh1107"));
    p.insert("height", Value::from(129u64));
    assert!(Ssd1306::new(&p).is_err());
}

// ---------------------------------------------------------------------------
// The SSD1309
// ---------------------------------------------------------------------------

/// A 128×64 SSD1309 on 4-wire SPI.
fn ssd1309() -> Ssd1306 {
    build(&[("variant", Value::from("ssd1309"))])
}

#[test]
fn an_ssd1309_takes_seven_bytes_for_29h_and_keeps_its_start_line() {
    // Issue #200: the Coldcard Mk5 bootloader's list. SSD1309 §10.24 takes
    // A..G; read with the SSD1306's five, `00h` and `7Fh` would run as
    // commands and `7Fh` is start line 63.
    let dev = ssd1309();
    for byte in [0x2e, 0x29, 0x01, 0x07, 0x05, 0x07, 0x01, 0x00, 0x7f] {
        cmd(&dev, byte);
    }
    for byte in [0xa3, 0x00, 0x00, 0x2f] {
        cmd(&dev, byte);
    }
    let regs = dev.registers();
    assert_eq!(regs.start_line, 0);
    assert_eq!(regs.scroll, [0x01, 0x07, 0x05, 0x07, 0x01, 0x00, 0x7f]);
    assert_eq!(regs.scroll_area, (0, 0));
    assert!(regs.scrolling);
    assert_eq!(dev.unlisted_commands(), 0);
}

#[test]
fn an_ssd1309_takes_seven_bytes_for_26h() {
    // SSD1309 §10.23: A dummy, B start page, C interval, D end page, E dummy,
    // F start column, G end column.
    let dev = ssd1309();
    for byte in [0x26, 0x00, 0x02, 0x07, 0x05, 0x00, 0x08, 0x78] {
        cmd(&dev, byte);
    }
    let regs = dev.registers();
    assert_eq!(regs.scroll, [0x00, 0x02, 0x07, 0x05, 0x00, 0x08, 0x78]);
    assert_eq!(regs.start_line, 0);
    assert_eq!(
        regs.column, 0,
        "no byte of the seven ran as a column address"
    );
    assert_eq!(dev.unlisted_commands(), 0);
    // And the stream is still in sync.
    dot(&dev, 3, 17, 5);
    assert_eq!(dev.gddram(3, 17), Some(1 << 5));
}

#[test]
fn the_ssd1306_still_counts_six_and_five() {
    // The same seven-byte `29h` on an SSD1306 is five parameters and two
    // commands: the SSD1306 Rev 1.1 table, which this model keeps.
    let dev = oled();
    for byte in [0x29, 0x01, 0x07, 0x05, 0x07, 0x01, 0x00, 0x7f] {
        cmd(&dev, byte);
    }
    assert_eq!(dev.registers().start_line, 63);
}

#[test]
fn an_ssd1309_has_no_charge_pump_and_takes_8dh_with_its_byte() {
    let dev = ssd1309();
    cmd(&dev, 0x8d);
    cmd(&dev, 0x14);
    assert_eq!(dev.unlisted_commands(), 1);
    let regs = dev.registers();
    assert_eq!(regs.column, 0, "`14h` was not run as a column address");
    assert_eq!(regs.charge_pump, Registers::new().charge_pump);
    assert_eq!(regs.clock, 0x70, "SSD1309 Table 9-5's reset clock");
    assert_eq!(regs.vcomh, 0x34, "SSD1309 Table 9-5's reset VCOMH");
}

#[test]
fn an_ssd1309_gpio_is_recorded() {
    let dev = ssd1309();
    assert_eq!(dev.registers().gpio, 0x02);
    cmd(&dev, 0xdc);
    cmd(&dev, 0x03);
    assert_eq!(dev.registers().gpio, 0x03);
    assert_eq!(dev.unlisted_commands(), 0);
}

#[test]
fn an_ssd1309_command_lock_ignores_everything_but_fdh() {
    let dev = ssd1309();
    cmd(&dev, 0xfd);
    cmd(&dev, 0x16); // SSD1309 §10.22: lock
    assert!(dev.registers().locked);
    // Neither commands nor memory reach the part.
    cmd(&dev, 0xaf);
    cmd(&dev, 0x81);
    cmd(&dev, 0x10);
    data(&dev, 0xff);
    assert!(!dev.registers().display_on);
    assert_eq!(dev.registers().contrast, RESET_CONTRAST);
    assert_eq!(dev.gddram(0, 0), Some(0));
    // `FDh 12h` unlocks, and the part answers again.
    cmd(&dev, 0xfd);
    cmd(&dev, 0x12);
    assert!(!dev.registers().locked);
    cmd(&dev, 0xaf);
    data(&dev, 0x81);
    assert!(dev.registers().display_on);
    assert_eq!(dev.gddram(0, 0), Some(0x81));
    // The SSD1306 has no `FDh`: on it the pair is an unlisted byte and a
    // column address.
    let plain = oled();
    cmd(&plain, 0xfd);
    cmd(&plain, 0x16);
    assert!(!plain.registers().locked);
    assert_eq!(plain.unlisted_commands(), 1);
}

#[test]
fn an_ssd1309_content_scroll_moves_the_ram_window_one_column() {
    let dev = ssd1309();
    // Page 2, columns 8, 9 and 120; page 6 column 9 outside the window.
    for (page, column) in [(2u8, 8u8), (2, 9), (2, 120), (6, 9)] {
        cmd(&dev, 0xb0 | page);
        cmd(&dev, column & 0x0f);
        cmd(&dev, 0x10 | (column >> 4));
        data(&dev, column);
    }
    // SSD1309 Table 10-4: `2Dh`, left, pages 2..5, columns 8..120.
    for byte in [0x2d, 0x00, 0x02, 0x01, 0x05, 0x00, 0x08, 0x78] {
        cmd(&dev, byte);
    }
    assert_eq!(dev.gddram(2, 8), Some(9));
    assert_eq!(dev.gddram(2, 119), Some(120));
    assert_eq!(
        dev.gddram(2, 120),
        Some(8),
        "the column that left comes back"
    );
    assert_eq!(dev.gddram(6, 9), Some(9), "outside the window, untouched");
    // `2Ch` puts it back.
    for byte in [0x2c, 0x00, 0x02, 0x01, 0x05, 0x00, 0x08, 0x78] {
        cmd(&dev, byte);
    }
    assert_eq!(dev.gddram(2, 8), Some(8));
    assert_eq!(dev.gddram(2, 9), Some(9));
    assert_eq!(dev.gddram(2, 120), Some(120));
    assert_eq!(dev.unlisted_commands(), 0);
}

#[test]
fn an_ssd1309_snapshot_round_trips_mid_scroll_setup() {
    let dev = ssd1309();
    for byte in INIT {
        cmd(&dev, *byte);
    }
    for i in 0..1024 {
        data(&dev, checkerboard_byte(i));
    }
    for byte in [0xdc, 0x01, 0x29, 0x01, 0x07, 0x05, 0x07, 0x01, 0x00] {
        cmd(&dev, byte);
    }
    let other = ssd1309();
    restore(&other, &saved(&dev));
    assert_eq!(other.registers(), dev.registers());
    // The seventh byte lands as `G` on both.
    cmd(&dev, 0x7f);
    cmd(&other, 0x7f);
    assert_eq!(other.registers().scroll[6], 0x7f);
    assert_eq!(other.registers().start_line, 0);
    assert_eq!(saved(&other), saved(&dev));
}

#[test]
fn a_v1_chunk_migrates_to_the_seven_byte_layout() {
    let dev = oled();
    for byte in INIT {
        cmd(&dev, *byte);
    }
    data(&dev, 0x5a);
    cmd(&dev, 0x26);
    cmd(&dev, 0x00); // one parameter of six in flight
    let bytes = saved(&dev);
    let reader = StateReader::new(&bytes).unwrap();
    let (_, version, v2) = reader.load_raw("oled").unwrap();
    assert_eq!(version, 2);

    // A v1 chunk is this one without the seventh scroll byte, the GPIO and
    // lock registers, and the seventh argument byte — all at the values the
    // migration fills in, so the round trip must be exact.
    let ram_len = 8 + dev.contents().len();
    let scroll7 = ram_len + 8 + 23 + 6;
    let new_regs = scroll7 + 1 + 2;
    let arg7 = new_regs + 2 + 3 + 6;
    let mut v1 = v2.to_vec();
    v1.remove(arg7);
    v1.drain(new_regs..new_regs + 2);
    v1.remove(scroll7);

    let mut table = Migrations::new();
    migrations(&mut table).unwrap();
    let up = table
        .upgrade(CLASS_NAME, 1, 2, alloc::borrow::Cow::Borrowed(&v1))
        .unwrap();
    assert_eq!(&*up, v2);

    let other = oled();
    other
        .load(&mut crate::core::state::ChunkReader::new(&up))
        .unwrap();
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(other.contents(), dev.contents());
}

// ---------------------------------------------------------------------------
// The SSD1312
// ---------------------------------------------------------------------------

/// A 128×64 SSD1312 on 4-wire SPI, as the BitBox02 Nova wires it.
fn ssd1312() -> Ssd1306 {
    build(&[
        ("variant", Value::from("ssd1312")),
        ("interface", Value::from("spi4")),
    ])
}

/// The BitBox02 Nova's initialisation, as issue #202 quotes it from the
/// firmware's `ssd1312.c`, up to the frame.
const SSD1312_INIT: &[u8] = &[
    0x00, 0x10, 0xae, // column 0, display off
    0x81, 0xff, // contrast
    0x20, 0x02, // page addressing (SSD1312 §2.1.3)
    0xa0, // segment remap off
    0xc8, // COM scan remapped
    0xa6, // normal
    0xa8, 0x3f, // 64 MUX
    0xd5, 0xf0, // clock
    0xd9, 0x22, // pre-charge
    0xdb, 0x35, // VCOMH
    0xad, 0x40, // IREF select (SSD1312 §2.1.12)
    0xa4, // follow RAM
];

/// Send `bytes` over the SPI face with `D/C̅` at `dc`, a byte per exchange.
fn spi_send(dev: &Ssd1306, dc: Level, bytes: &[u8]) {
    let slave = dev.spi_slave();
    dev.set_dc(dc);
    for byte in bytes {
        exchange(&*slave, u32::from(*byte));
    }
}

/// One frame the Nova's way: per page, `B0h+p`, `00h`, `10h`, 128 bytes.
fn ssd1312_frame(dev: &Ssd1306, frame: &[u8]) {
    for page in 0..8u8 {
        spi_send(dev, Level::Low, &[0xb0 + page, 0x00, 0x10]);
        let at = usize::from(page) * 128;
        spi_send(dev, Level::High, &frame[at..at + 128]);
    }
}

/// A frame no symmetry hides: each byte different by page and column.
fn ssd1312_pattern() -> alloc::vec::Vec<u8> {
    (0..1024usize)
        .map(|i| ((i % 128) as u8).wrapping_mul(7) ^ ((i / 128) as u8).wrapping_mul(0x31))
        .collect()
}

#[test]
fn the_nova_init_and_a_page_frame_over_spi_land_in_the_framebuffer() {
    let dev = ssd1312();
    spi_send(&dev, Level::Low, SSD1312_INIT);
    let frame = ssd1312_pattern();
    ssd1312_frame(&dev, &frame);
    spi_send(&dev, Level::Low, &[0xaf]);

    assert_eq!(
        dev.unlisted_commands(),
        0,
        "every byte of the init is listed"
    );
    let regs = dev.registers();
    assert_eq!(regs.mode, AddrMode::Page);
    assert_eq!(regs.dc_dc, 0x40);
    assert_eq!(regs.contrast, 0xff);
    assert!(regs.display_on);
    assert_eq!(dev.contents(), frame, "GDDRAM is the frame, page by page");

    // `A0h`: RAM column x on SEG x. `C8h`: the scan runs COM63 to COM0, so
    // RAM row r is on the glass's row 63 - r (SSD1312 Table 2-2, (a)).
    for y in 0..64u32 {
        for x in 0..128u32 {
            let r = 63 - y;
            let byte = frame[(r as usize / 8) * 128 + x as usize];
            assert_eq!(lit(&dev, x, y), (byte >> (r % 8)) & 1 != 0, "({x}, {y})");
        }
    }
}

#[test]
fn the_ssd1312_mirrors_a1_c0_against_a0_c8_half_round() {
    // The Nova's two orientations: `A0h`+`C8h` and `A1h`+`C0h` are the
    // same picture turned 180°.
    let frame = ssd1312_pattern();
    let draw = |remap: &[u8]| {
        let dev = ssd1312();
        spi_send(&dev, Level::Low, SSD1312_INIT);
        spi_send(&dev, Level::Low, remap);
        ssd1312_frame(&dev, &frame);
        spi_send(&dev, Level::Low, &[0xaf]);
        dev
    };
    let a = draw(&[0xa0, 0xc8]);
    let b = draw(&[0xa1, 0xc0]);
    assert_ne!(frame_hash(&a), frame_hash(&b));
    for y in 0..64u32 {
        for x in 0..128u32 {
            assert_eq!(lit(&a, x, y), lit(&b, 127 - x, 63 - y), "({x}, {y})");
        }
    }
}

#[test]
fn the_ssd1312_com_page_mode_is_the_vertical_walk() {
    // SSD1312 §2.1.5's example: pages 1..5, rows 2..97, COM-page H-mode.
    let dev = ssd1312();
    for byte in [0x20, 0x01, 0x21, 2, 97, 0x22, 1, 5] {
        cmd(&dev, byte);
    }
    assert_eq!(dev.registers().mode, AddrMode::Vertical);
    for i in 0..6u8 {
        data(&dev, 0x10 + i);
    }
    // Five pages down row 2, then row 3 from page 1.
    for page in 1..=5u32 {
        assert_eq!(dev.gddram(page, 2), Some(0x10 + page as u8 - 1));
    }
    assert_eq!(dev.gddram(1, 3), Some(0x15));
    // The reset page end is 15 for SEG-page mode's sake; this mode stops at
    // page 7 all the same.
    let dev = ssd1312();
    for byte in [0x20, 0x01, 0x21, 0, 127] {
        cmd(&dev, byte);
    }
    for i in 0..9u8 {
        data(&dev, i + 1);
    }
    assert_eq!(dev.gddram(7, 0), Some(8));
    assert_eq!(dev.gddram(0, 1), Some(9));
}

#[test]
fn the_ssd1312_seg_page_mode_writes_eight_segments_of_one_common() {
    let dev = ssd1312();
    // SEG-page H-mode, commons 4..5, SEG-pages 2..3 (SSD1312 Figure 2-6).
    for byte in [0x20, 0x09, 0x21, 4, 5, 0x22, 2, 3] {
        cmd(&dev, byte);
    }
    assert_eq!(dev.registers().mode, AddrMode::SegPage);
    // COM4, SEG16..23: D0 is SEG16.
    data(&dev, 0b0000_0101);
    // RAM row 4 is page 0 bit 4; segments 16 and 18 are RAM columns 16, 18.
    assert_eq!(dev.gddram(0, 16), Some(1 << 4));
    assert_eq!(dev.gddram(0, 17), Some(0));
    assert_eq!(dev.gddram(0, 18), Some(1 << 4));
    // Next is COM5, then the end of the line range steps to SEG-page 3 at
    // COM4, and the end of both wraps to the start.
    data(&dev, 0x01);
    assert_eq!(dev.gddram(0, 16), Some((1 << 4) | (1 << 5)));
    data(&dev, 0x80);
    assert_eq!(dev.gddram(0, 31), Some(1 << 4));
    data(&dev, 0x00);
    assert_eq!(dev.registers().column, 4);
    assert_eq!(dev.registers().page, 2);
    // Writing a zero clears just its bit.
    data(&dev, 0x00);
    assert_eq!(dev.gddram(0, 16), Some(1 << 5));
    assert_eq!(dev.gddram(0, 18), Some(0));
    // And it is the same picture the display path reads.
    cmd(&dev, 0xaf);
    assert!(lit(&dev, 16, 5));
    assert!(!lit(&dev, 16, 4));
}

#[test]
fn the_ssd1312_command_table_differs_where_its_data_sheet_says() {
    let dev = ssd1312();
    // `20h 00h`, the SSD1306's horizontal mode, is invalid here and changes
    // nothing.
    cmd(&dev, 0x20);
    cmd(&dev, 0x00);
    assert_eq!(dev.registers().mode, AddrMode::Page);
    assert_eq!(dev.unlisted_commands(), 0);
    // No scroll commands: `26h` is one unlisted byte and what follows it is
    // a command of its own.
    cmd(&dev, 0x26);
    cmd(&dev, 0x45);
    assert_eq!(dev.unlisted_commands(), 1);
    assert_eq!(dev.registers().start_line, 5);
    cmd(&dev, 0x2f);
    assert!(!dev.registers().scrolling);
    assert_eq!(dev.unlisted_commands(), 2);
    // Three column bits: `17h` is the top of the range, `18h` is unlisted.
    cmd(&dev, 0x17);
    cmd(&dev, 0x0f);
    assert_eq!(dev.registers().column, 0x7f);
    cmd(&dev, 0x18);
    assert_eq!(dev.unlisted_commands(), 3);
    assert_eq!(dev.registers().column, 0x7f);
    // `8Dh` is still the pump, `ADh` the IREF select, `FDh` the lock.
    for byte in [0x8d, 0x92, 0xad, 0x50] {
        cmd(&dev, byte);
    }
    assert_eq!(dev.registers().charge_pump, 0x92);
    assert_eq!(dev.registers().dc_dc, 0x50);
    cmd(&dev, 0xfd);
    cmd(&dev, 0x16);
    cmd(&dev, 0xaf);
    assert!(!dev.registers().display_on, "locked");
    cmd(&dev, 0xfd);
    cmd(&dev, 0x12);
    cmd(&dev, 0xaf);
    assert!(dev.registers().display_on);
    assert_eq!(dev.unlisted_commands(), 3);
}

/// A letter `F` in the Nova's 128x64: what reads wrong mirrored either way.
/// `(x, y)` is the firmware's own pixel address, `y = 0` the top row.
fn nova_glyph(x: u32, y: u32) -> bool {
    let stem = (8..16).contains(&x) && (8..56).contains(&y);
    let top = (8..72).contains(&x) && (8..16).contains(&y);
    let middle = (8..48).contains(&x) && (28..36).contains(&y);
    stem || top || middle
}

/// [`nova_glyph`] as page bytes, the firmware's `ssd1312_set_pixel` layout:
/// page `y / 8`, bit `y % 8` (D0 the top row), column `x`.
fn nova_frame() -> alloc::vec::Vec<u8> {
    let mut frame = alloc::vec![0u8; 1024];
    for y in 0..64u32 {
        for x in 0..128u32 {
            if nova_glyph(x, y) {
                frame[(y / 8) as usize * 128 + x as usize] |= 1 << (y % 8);
            }
        }
    }
    frame
}

/// The Nova's init, `remap`, the glyph and display on, on glass `props`.
fn nova(props: &[(&str, Value)], remap: &[u8]) -> Ssd1306 {
    let mut all = alloc::vec![
        ("variant", Value::from("ssd1312")),
        ("interface", Value::from("spi4")),
    ];
    all.extend(props.iter().cloned());
    let dev = build(&all);
    spi_send(&dev, Level::Low, SSD1312_INIT);
    spi_send(&dev, Level::Low, remap);
    ssd1312_frame(&dev, &nova_frame());
    spi_send(&dev, Level::Low, &[0xaf]);
    dev
}

/// Every pixel of `dev` against the glyph seen through `at`.
fn assert_glyph(dev: &Ssd1306, at: impl Fn(u32, u32) -> (u32, u32), what: &str) {
    for y in 0..64u32 {
        for x in 0..128u32 {
            let (gx, gy) = at(x, y);
            assert_eq!(lit(dev, x, y), nova_glyph(gx, gy), "{what}: ({x}, {y})");
        }
    }
}

#[test]
fn the_nova_glass_with_com_flip_shows_its_a0_c8_frames_upright() {
    // Issue #208: BitBox02 firmware 9.29.0 (`src/ui/oled/ssd1312.c`,
    // Apache-2.0) is right way up with `A0h`+`C8h` and upside down,
    // `ssd1312_mirror(true)`, with `A1h`+`C0h`.
    let nova_glass = [("com-flip", Value::from(true))];
    let upright = nova(&nova_glass, &[0xa0, 0xc8]);
    assert_glyph(&upright, |x, y| (x, y), "A0h+C8h on the Nova's glass");
    let mirror = nova(&nova_glass, &[0xa1, 0xc0]);
    assert_glyph(&mirror, |x, y| (127 - x, 63 - y), "A1h+C0h is half round");

    // What the issue saw without the property, which is why the glass is
    // reversed in its commons against the plain die and in its segments
    // against the rotated module.
    let normal = nova(&[], &[0xa0, 0xc8]);
    assert_glyph(&normal, |x, y| (x, 63 - y), "normal: vertically flipped");
    let rotated = nova(&[("mount", Value::from("rotated"))], &[0xa0, 0xc8]);
    assert_glyph(&rotated, |x, y| (127 - x, y), "rotated: mirrored");
    let rotated_seg = nova(
        &[
            ("mount", Value::from("rotated")),
            ("seg-flip", Value::from(true)),
        ],
        &[0xa0, 0xc8],
    );
    assert_eq!(frame_hash(&rotated_seg), frame_hash(&upright));
}

#[test]
fn an_ssd1312_snapshot_round_trips_its_seg_page_mode() {
    let dev = ssd1312();
    for byte in [0x20, 0x09, 0x21, 0, 63] {
        cmd(&dev, byte);
    }
    data(&dev, 0xa5);
    let other = ssd1312();
    restore(&other, &saved(&dev));
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(other.registers().mode, AddrMode::SegPage);
    data(&dev, 0x3c);
    data(&other, 0x3c);
    assert_eq!(other.contents(), dev.contents());
    assert_eq!(saved(&other), saved(&dev));
}
