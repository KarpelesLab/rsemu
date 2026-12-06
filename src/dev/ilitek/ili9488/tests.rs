use super::*;

use alloc::string::ToString;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::Wire;
use crate::dev::lcd::panel::read_frame;

// -----------------------------------------------------------------------
// Fixtures
// -----------------------------------------------------------------------

/// A controller built from `props`, panicking on a bad description.
fn build(props: &[(&str, Value)]) -> Ili9488 {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    Ili9488::new(&p).expect("a valid ILI9488 description")
}

/// The default part, with `CSX` low.
fn tft() -> Ili9488 {
    let dev = build(&[]);
    dev.shared.select(true);
    dev
}

/// One word through the SPI face; what `SDA` showed comes back.
fn word(dev: &Ili9488, w: u32) -> u32 {
    dev.shared.transfer(w)
}

/// A command and its parameters, as nine-bit words.
fn send(dev: &Ili9488, cmd: u8, args: &[u8]) {
    word(dev, u32::from(cmd));
    for a in args {
        word(dev, 0x100 | u32::from(*a));
    }
}

/// `SLPOUT` then `DISPON`: the two commands that make anything visible.
fn wake(dev: &Ili9488) {
    send(dev, SLPOUT, &[]);
    send(dev, DISPON, &[]);
}

/// Set the window, in window coordinates.
fn window(dev: &Ili9488, cols: (u16, u16), pages: (u16, u16)) {
    let four = |w: (u16, u16)| [(w.0 >> 8) as u8, w.0 as u8, (w.1 >> 8) as u8, w.1 as u8];
    send(dev, CASET, &four(cols));
    send(dev, PASET, &four(pages));
}

/// What a viewer sees at `(x, y)`.
fn seen(dev: &Ili9488, x: u32, y: u32) -> [u8; 3] {
    let mut row = alloc::vec![[0u8; 3]; WIDTH as usize];
    dev.shared.read_row(y, &mut row);
    row[x as usize]
}

/// FNV-1a over every visible pixel.
fn frame_hash(dev: &Ili9488) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for row in read_frame(&*dev.shared) {
        for p in row {
            for byte in p {
                h ^= u64::from(byte);
                h = h.wrapping_mul(0x0000_0100_0000_01b3);
            }
        }
    }
    h
}

/// Everything a snapshot must carry, by value: one lock at a time.
fn state(dev: &Ili9488) -> State {
    dev.shared.state.lock().clone()
}

/// The part's four input pins, as a board's wires reach them.
struct Pins {
    sck: SinkPin,
    mosi: SinkPin,
    cs: SinkPin,
    res: SinkPin,
}

fn pins(dev: &Ili9488) -> Pins {
    let get = |name: &str| Device::sink(dev, name, &[]).expect("the part has this pin");
    Pins {
        sck: get(spi_pin::SCK_NAME),
        mosi: get(spi_pin::MOSI_NAME),
        cs: get(spi_pin::CS_NAME),
        res: get(pin::RES),
    }
}

fn drive(pin: &SinkPin, level: Level) {
    pin.sink.set_level(WireId::new(1), pin.line, level);
}

/// Clock one nine-bit word in on the pins, mode 3.
fn clock_word(p: &Pins, w: u16) {
    for bit in (0..9).rev() {
        drive(&p.sck, Level::Low);
        drive(&p.mosi, Level::from_bool((w >> bit) & 1 != 0));
        drive(&p.sck, Level::High);
    }
}

/// Read one byte the way a driver bit-bangs it: `SCL` low, `SCL` high,
/// sample `SDA`.
fn clock_byte(dev: &Ili9488, p: &Pins) -> u8 {
    let mut v = 0u8;
    for _ in 0..8 {
        drive(&p.sck, Level::Low);
        drive(&p.sck, Level::High);
        v = (v << 1) | u8::from(dev.sda().as_bool());
    }
    v
}

// -----------------------------------------------------------------------
// The window and frame memory
// -----------------------------------------------------------------------

#[test]
fn a_window_fill_lands_where_caset_and_paset_put_it() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_18BIT]);
    window(&dev, (10, 11), (20, 20));
    let before = dev.shared.generation();
    send(&dev, RAMWR, &[0xfc, 0x00, 0x00, 0x00, 0xfc, 0x00]);
    assert_eq!(seen(&dev, 10, 20), [0xff, 0x00, 0x00]);
    assert_eq!(seen(&dev, 11, 20), [0x00, 0xff, 0x00]);
    assert_eq!(seen(&dev, 12, 20), [0, 0, 0]);
    assert_eq!(dev.memory_pixel(10, 20), Some([0x3f, 0, 0]));
    assert_eq!(
        dev.shared.generation(),
        before + 2,
        "one change per pixel written"
    );
}

#[test]
fn ramwr_wraps_at_the_window_edges_and_ramwrc_continues_across_a_deselect() {
    let dev = tft();
    wake(&dev);
    window(&dev, (4, 5), (7, 8));
    // Five pixels into a 2×2 window: the fifth wraps to its top left.
    word(&dev, u32::from(RAMWR));
    for i in 1..=5u8 {
        for _ in 0..3 {
            word(&dev, 0x100 | u32::from(i << 2));
        }
    }
    assert_eq!(dev.memory_pixel(4, 7), Some([5, 5, 5]));
    assert_eq!(dev.memory_pixel(5, 7), Some([2, 2, 2]));
    assert_eq!(dev.memory_pixel(4, 8), Some([3, 3, 3]));
    assert_eq!(dev.memory_pixel(5, 8), Some([4, 4, 4]));

    // `RAMWRC` goes on from where the pointer is — (5, 7) — and `CSX` high
    // in the middle of its stream keeps the command latched.
    send(&dev, RAMWRC, &[0x80, 0x80, 0x80]);
    dev.shared.select(false);
    dev.shared.select(true);
    for _ in 0..3 {
        word(&dev, 0x100 | 0x40);
    }
    assert_eq!(dev.memory_pixel(5, 7), Some([0x20, 0x20, 0x20]));
    assert_eq!(dev.memory_pixel(4, 8), Some([0x10, 0x10, 0x10]));

    // `RAMWR` itself goes back to the top left.
    send(&dev, RAMWR, &[0xfc, 0xfc, 0xfc]);
    assert_eq!(dev.memory_pixel(4, 7), Some([0x3f, 0x3f, 0x3f]));
}

#[test]
fn a_window_outside_frame_memory_writes_nothing_and_is_not_clamped() {
    let dev = tft();
    window(&dev, (318, 321), (0, 0));
    assert_eq!(dev.registers().column, (318, 321));
    let before = dev.shared.generation();
    send(&dev, RAMWR, &[0xfc; 12]);
    assert_eq!(dev.memory_pixel(318, 0), Some([0x3f; 3]));
    assert_eq!(dev.memory_pixel(319, 0), Some([0x3f; 3]));
    // Columns 320 and 321 do not exist; nothing wrapped onto page 1.
    assert_eq!(dev.memory_pixel(0, 1), Some([0; 3]));
    assert_eq!(dev.shared.generation(), before + 2);
}

#[test]
fn a_caset_moves_the_window_on_its_fourth_parameter() {
    let dev = tft();
    send(&dev, CASET, &[0x00, 0x10, 0x00]);
    assert_eq!(
        dev.registers().column,
        (0, 319),
        "three parameters: not yet"
    );
    word(&dev, 0x100 | 0x20);
    assert_eq!(dev.registers().column, (0x10, 0x20));
    // A fifth parameter is dropped.
    word(&dev, 0x100 | 0xff);
    assert_eq!(dev.registers().column, (0x10, 0x20));
    assert_eq!(dev.in_progress(), (CASET, 5));
}

#[test]
fn madctl_mv_swaps_the_axes_and_mx_and_my_mirror_them() {
    // One pixel at window (3, 5) under each orientation.
    let dot = |madctl: u8| -> Ili9488 {
        let dev = tft();
        send(&dev, MADCTL, &[madctl]);
        window(&dev, (3, 3), (5, 5));
        send(&dev, RAMWR, &[0xfc, 0xfc, 0xfc]);
        dev
    };
    let lit = Some([0x3f; 3]);
    assert_eq!(dot(0).memory_pixel(3, 5), lit);
    assert_eq!(dot(MADCTL_MX).memory_pixel(319 - 3, 5), lit);
    assert_eq!(dot(MADCTL_MY).memory_pixel(3, 479 - 5), lit);
    assert_eq!(dot(MADCTL_MV).memory_pixel(5, 3), lit);
    assert_eq!(
        dot(MADCTL_MV | MADCTL_MX | MADCTL_MY).memory_pixel(319 - 5, 479 - 3),
        lit
    );
}

#[test]
fn madctl_my_flips_the_pages_and_a_bgr_filter_swaps_red_and_blue() {
    let dev = build(&[("filter", Value::from("bgr"))]);
    assert_eq!(dev.filter(), Filter::Bgr);
    dev.shared.select(true);
    wake(&dev);
    send(&dev, MADCTL, &[MADCTL_MY]);
    window(&dev, (0, 0), (0, 0));
    send(&dev, RAMWR, &[0xfc, 0x00, 0x00]);
    // The first channel sent drives the blue sub-pixels of this module.
    assert_eq!(seen(&dev, 0, HEIGHT - 1), [0x00, 0x00, 0xff]);
    // Frame memory is unchanged by any of that: it holds what was written.
    assert_eq!(dev.memory_pixel(0, HEIGHT - 1), Some([0x3f, 0, 0]));
}

#[test]
fn the_bgr_bit_swaps_the_output_and_cancels_against_a_bgr_filter() {
    let rgb = tft();
    wake(&rgb);
    window(&rgb, (0, 0), (0, 0));
    send(&rgb, RAMWR, &[0xfc, 0x80, 0x00]);
    assert_eq!(seen(&rgb, 0, 0), [0xff, 0x82, 0x00]);
    let before = rgb.shared.generation();
    send(&rgb, MADCTL, &[MADCTL_BGR]);
    assert_eq!(seen(&rgb, 0, 0), [0x00, 0x82, 0xff]);
    assert_eq!(
        rgb.shared.generation(),
        before + 1,
        "the picture changed without a write"
    );

    let bgr = build(&[("filter", Value::from("bgr"))]);
    bgr.shared.select(true);
    wake(&bgr);
    send(&bgr, MADCTL, &[MADCTL_BGR]);
    window(&bgr, (0, 0), (0, 0));
    send(&bgr, RAMWR, &[0xfc, 0x80, 0x00]);
    assert_eq!(seen(&bgr, 0, 0), [0xff, 0x82, 0x00]);
}

#[test]
fn a_16_bit_colmod_takes_two_bytes_a_pixel() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    assert_eq!(dev.registers().colmod, COLMOD_16BIT);
    window(&dev, (0, 1), (0, 0));
    // 5-6-5: all red, then all green and blue.
    send(&dev, RAMWR, &[0xf8, 0x00, 0x07, 0xff]);
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0x00, 0x00]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0x00, 0x3f, 0x3e]));
}

#[test]
fn a_sleeping_panel_and_one_that_is_off_are_dark() {
    let dev = tft();
    window(&dev, (0, 0), (0, 0));
    send(&dev, RAMWR, &[0xfc, 0xfc, 0xfc]);
    assert_eq!(seen(&dev, 0, 0), [0, 0, 0], "asleep and off at reset");
    send(&dev, DISPON, &[]);
    assert_eq!(seen(&dev, 0, 0), [0, 0, 0], "still asleep");
    let dark = frame_hash(&dev);
    send(&dev, SLPOUT, &[]);
    assert_eq!(seen(&dev, 0, 0), [0xff, 0xff, 0xff]);
    assert_ne!(frame_hash(&dev), dark);
    send(&dev, DISPOFF, &[]);
    assert_eq!(frame_hash(&dev), dark);
    // Frame memory was there all along.
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f; 3]));
}

#[test]
fn the_generation_moves_only_when_the_picture_can() {
    let dev = tft();
    let g = || dev.shared.generation();
    let start = g();
    window(&dev, (0, 9), (0, 9));
    send(&dev, COLMOD, &[COLMOD_18BIT]);
    send(&dev, MADCTL, &[MADCTL_MX | MADCTL_MV]);
    send(&dev, 0xe0, &[0; 15]);
    send(&dev, RAMWR, &[0xfc, 0xfc]);
    assert_eq!(g(), start, "no pixel finished and nothing shown changed");
    send(&dev, SLPOUT, &[]);
    assert_eq!(g(), start + 1);
    send(&dev, SLPOUT, &[]);
    assert_eq!(g(), start + 1, "already awake");
    send(&dev, DISPON, &[]);
    assert_eq!(g(), start + 2);
}

#[test]
fn a_tuning_command_with_fifteen_parameters_does_not_desynchronise_the_stream() {
    let dev = tft();
    // Positive gamma: fifteen parameters, several of which are the codes
    // of real commands. Sent as parameters they are parameters.
    send(
        &dev,
        0xe0,
        &[
            0x00, SWRESET, DISPON, SLPOUT, CASET, RAMWR, 0x0a, 0x78, 0x37, 0x47, 0x06, 0x0a, 0x07,
            0x1b, 0x1e,
        ],
    );
    assert_eq!(dev.in_progress(), (0xe0, 15));
    assert_eq!(dev.registers(), Registers::new());
    // And a command cutting a parameter list short simply replaces it.
    send(&dev, 0xf7, &[0xa9, 0x51]);
    send(&dev, SLPOUT, &[]);
    assert!(!dev.registers().sleeping);
}

// -----------------------------------------------------------------------
// The pins, and reads
// -----------------------------------------------------------------------

#[test]
fn words_while_csx_is_high_never_arrive() {
    let dev = build(&[]);
    let p = pins(&dev);
    clock_word(&p, u16::from(SLPOUT));
    assert_eq!(word(&dev, u32::from(DISPON)), RELEASED);
    assert_eq!(dev.registers(), Registers::new(), "CSX is high");

    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(SLPOUT));
    assert!(!dev.registers().sleeping);
    // `CSX` high drops a part-received word: four bits of a `DISPON`…
    for bit in (5..9).rev() {
        drive(&p.sck, Level::Low);
        drive(
            &p.mosi,
            Level::from_bool((u16::from(DISPON) >> bit) & 1 != 0),
        );
        drive(&p.sck, Level::High);
    }
    drive(&p.cs, Level::High);
    drive(&p.cs, Level::Low);
    // …do not become the start of the next word.
    clock_word(&p, u16::from(SLPIN));
    assert!(dev.registers().sleeping);
    assert!(!dev.registers().display_on);
}

#[test]
fn a_mode_0_master_whose_clock_idles_low_reaches_the_same_shift_register() {
    let dev = build(&[]);
    let p = pins(&dev);
    drive(&p.sck, Level::Low);
    drive(&p.cs, Level::Low);
    for bit in (0..9).rev() {
        drive(
            &p.mosi,
            Level::from_bool((u16::from(SLPOUT) >> bit) & 1 != 0),
        );
        drive(&p.sck, Level::High);
        drive(&p.sck, Level::Low);
    }
    assert!(!dev.registers().sleeping);
}

#[test]
fn ramrd_shifts_a_dummy_byte_then_the_pixel_out_on_falling_scl() {
    let dev = build(&[]);
    let p = pins(&dev);
    drive(&p.cs, Level::Low);
    // A driver's link check: a pattern into a one-pixel window, read back.
    clock_word(&p, u16::from(CASET));
    for b in [0u16, 5, 0, 5] {
        clock_word(&p, 0x100 | b);
    }
    clock_word(&p, u16::from(PASET));
    for b in [0u16, 5, 0, 5] {
        clock_word(&p, 0x100 | b);
    }
    clock_word(&p, u16::from(RAMWR));
    for b in [0x5au16, 0xa5, 0x5a] {
        clock_word(&p, 0x100 | b);
    }
    clock_word(&p, u16::from(RAMRD));
    assert_eq!(
        dev.sda(),
        Level::High,
        "nothing is driven before the first falling edge"
    );
    assert_eq!(clock_byte(&dev, &p), 0, "the dummy byte");
    assert_eq!(
        [
            clock_byte(&dev, &p),
            clock_byte(&dev, &p),
            clock_byte(&dev, &p)
        ],
        [0x58, 0xa4, 0x58],
        "six bits a channel in [7:2]"
    );
    // The window is one pixel, so the stream wraps onto it again.
    assert_eq!(clock_byte(&dev, &p), 0x58);

    // The bit changes on the falling edge and holds across the rising one.
    drive(&p.sck, Level::Low);
    assert_eq!(dev.sda(), Level::High, "A4h's top bit");
    drive(&p.sck, Level::High);
    assert_eq!(dev.sda(), Level::High);
    drive(&p.sck, Level::Low);
    assert_eq!(dev.sda(), Level::Low);
}

#[test]
fn ramrd_reads_through_madctl_and_whatever_colmod_says() {
    let dev = tft();
    send(&dev, MADCTL, &[MADCTL_MY]);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (0, 1), (0, 0));
    send(&dev, RAMWR, &[0xf8, 0x00, 0x07, 0xff]);
    let p = pins(&dev);
    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(RAMRD));
    let bytes: Vec<u8> = (0..4).map(|_| clock_byte(&dev, &p)).collect();
    assert_eq!(bytes, [0x00, 0xf8, 0x00, 0x00]);
    assert_eq!(dev.memory_pixel(0, 479), Some([0x3e, 0, 0]));

    // `RAMRDC` goes on from where the pointer is — the second pixel —
    // after a dummy byte of its own.
    drive(&p.cs, Level::High);
    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(RAMRDC));
    let bytes: Vec<u8> = (0..4).map(|_| clock_byte(&dev, &p)).collect();
    assert_eq!(bytes, [0x00, 0x00, 0xfc, 0xf8]);
}

#[test]
fn the_read_backs_answer_power_mode_madctl_and_pixel_format() {
    let dev = build(&[]);
    let p = pins(&dev);
    let read = |cmd: u8| -> u8 {
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(cmd));
        let v = clock_byte(&dev, &p);
        drive(&p.cs, Level::High);
        v
    };
    assert_eq!(read(RDDPM), RDDPM_NORMAL, "asleep, display off");
    assert_eq!(read(RDDCOLMOD), COLMOD_18BIT);
    assert_eq!(read(RDDMADCTL), 0x00);

    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(SLPOUT));
    clock_word(&p, u16::from(DISPON));
    clock_word(&p, u16::from(MADCTL));
    clock_word(&p, 0x100 | u16::from(MADCTL_MY | MADCTL_BGR));
    clock_word(&p, u16::from(COLMOD));
    clock_word(&p, 0x100 | u16::from(COLMOD_16BIT));
    drive(&p.cs, Level::High);
    assert_eq!(
        read(RDDPM),
        RDDPM_SLEEP_OUT | RDDPM_NORMAL | RDDPM_DISPLAY_ON
    );
    assert_eq!(read(RDDMADCTL), MADCTL_MY | MADCTL_BGR);
    assert_eq!(read(RDDCOLMOD), COLMOD_16BIT);
}

#[test]
fn while_the_part_answers_it_does_not_listen_until_csx_rises() {
    let dev = build(&[]);
    let p = pins(&dev);
    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(RDDCOLMOD));
    assert_eq!(clock_byte(&dev, &p), COLMOD_18BIT);
    // Past the end of a one-byte answer the line is released…
    assert_eq!(clock_byte(&dev, &p), 0xff);
    // …and a command clocked now is not taken.
    clock_word(&p, u16::from(SLPOUT));
    assert!(dev.registers().sleeping);
    assert_eq!(dev.in_progress(), (RDDCOLMOD, 0));

    drive(&p.cs, Level::High);
    assert_eq!(dev.sda(), Level::High);
    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(SLPOUT));
    assert!(!dev.registers().sleeping);
}

#[test]
fn the_id_reads_are_reads_with_nothing_to_say() {
    for cmd in [RDDID, RDID1, RDID2, RDID3] {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(cmd));
        for _ in 0..4 {
            assert_eq!(clock_byte(&dev, &p), 0xff, "SDA stays released");
        }
        // It was a read all the same: the clocks were not taken as words.
        assert_eq!(dev.in_progress(), (cmd, 0));
    }
}

/// Clock `n` bits out after a read command, as a driver bit-bangs them.
fn clock_bits(dev: &Ili9488, p: &Pins, n: u32) -> u64 {
    let mut v = 0u64;
    for _ in 0..n {
        drive(&p.sck, Level::Low);
        drive(&p.sck, Level::High);
        v = (v << 1) | u64::from(dev.sda().as_bool());
    }
    v
}

#[test]
fn rddst_answers_32_bits_behind_a_dummy_clock() {
    let dev = build(&[]);
    let p = pins(&dev);
    let read = |dev: &Ili9488| -> u32 {
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(RDDST));
        // One dummy clock, released, then D31..D0 (§4.2.2, Figure 9).
        assert_eq!(clock_bits(dev, &p, 1), 1, "the dummy clock");
        let v = clock_bits(dev, &p, 32) as u32;
        assert_eq!(clock_bits(dev, &p, 8), 0xff, "released after D0");
        drive(&p.cs, Level::High);
        v
    };
    // The data sheet's reset value (§5.2.5).
    assert_eq!(read(&dev), 0x0061_0000);

    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(SLPOUT));
    clock_word(&p, u16::from(DISPON));
    clock_word(&p, u16::from(MADCTL));
    clock_word(&p, 0x100 | u16::from(MADCTL_MY | MADCTL_MV | MADCTL_BGR));
    clock_word(&p, u16::from(COLMOD));
    clock_word(&p, 0x100 | u16::from(COLMOD_16BIT));
    drive(&p.cs, Level::High);
    // MY D30, MV D28, BGR D26; DBI 101 at D22..D20; sleep-out D17,
    // normal mode D16, display on D10.
    assert_eq!(
        read(&dev),
        (1 << 30) | (1 << 28) | (1 << 26) | (0b101 << 20) | (1 << 17) | (1 << 16) | (1 << 10)
    );
}

#[test]
fn rddim_and_rddsm_are_reads_of_unmodelled_modes() {
    for cmd in [RDDIM, RDDSM] {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(cmd));
        assert_eq!(
            clock_byte(&dev, &p),
            0x00,
            "the reset value (§5.2.9, §5.2.10)"
        );
        assert_eq!(clock_byte(&dev, &p), 0xff);
        // A read: the part is not listening.
        clock_word(&p, u16::from(SLPOUT));
        assert!(dev.registers().sleeping);
    }
}

#[test]
fn the_read_backs_give_reserved_bits_as_zero() {
    let dev = build(&[]);
    let p = pins(&dev);
    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(MADCTL));
    clock_word(&p, 0x1ff);
    clock_word(&p, u16::from(COLMOD));
    clock_word(&p, 0x1ff);
    drive(&p.cs, Level::High);
    // Kept whole, as written…
    assert_eq!(dev.registers().madctl, 0xff);
    assert_eq!(dev.registers().colmod, 0xff);
    // …but D1/D0 of `MADCTL` and D7/D3 of the pixel format read as zero
    // (§5.2.7, §5.2.8).
    for (cmd, want) in [(RDDMADCTL, 0xfc), (RDDCOLMOD, 0x77)] {
        drive(&p.cs, Level::Low);
        clock_word(&p, u16::from(cmd));
        assert_eq!(clock_byte(&dev, &p), want);
        drive(&p.cs, Level::High);
    }
}

#[test]
fn colmod_3bit_packs_two_pixels_a_byte() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_3BIT]);
    window(&dev, (0, 3), (0, 0));
    let before = dev.shared.generation();
    // `- - R G B R G B` (§4.7.1.1): yellow then cyan, then red then blue.
    send(&dev, RAMWR, &[0b00_110_011, 0b00_100_001]);
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x3f, 0]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0, 0x3f, 0x3f]));
    assert_eq!(dev.memory_pixel(2, 0), Some([0x3f, 0, 0]));
    assert_eq!(dev.memory_pixel(3, 0), Some([0, 0, 0x3f]));
    assert_eq!(seen(&dev, 0, 0), [0xff, 0xff, 0]);
    assert_eq!(dev.shared.generation(), before + 4);
    // The pointer went on by four: the next byte wraps to the top left.
    send(&dev, RAMWRC, &[0b00_000_111]);
    assert_eq!(dev.memory_pixel(0, 0), Some([0, 0, 0]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0x3f, 0x3f, 0x3f]));
}

#[test]
fn a_word_through_the_spi_bus_is_the_same_nine_clocks() {
    let dev = build(&[]);
    let slave = dev.spi_slave();
    assert_eq!(slave.format().bits, 9);
    assert_eq!(slave.format().mode, Mode::Mode3);
    assert_eq!(slave.format().order, BitOrder::MsbFirst);

    slave.select(true);
    assert_eq!(
        slave.transfer(u32::from(RDDCOLMOD)),
        RELEASED,
        "listening: SDA is released"
    );
    // One answer byte is the top eight bits of the next word, and the bit
    // below it is the released line.
    assert_eq!(slave.transfer(0), (u32::from(COLMOD_18BIT) << 1) | 1);
    assert_eq!(slave.transfer(0), RELEASED);
    slave.select(false);

    // A memory read is a continuous run of bits across the words: eight
    // of dummy and the pixel's first, then nine more, and so on.
    slave.select(true);
    for w in [
        u32::from(CASET),
        0x100,
        0x100,
        0x100,
        0x100,
        u32::from(PASET),
        0x100,
        0x100,
        0x100,
        0x100,
    ] {
        slave.transfer(w);
    }
    slave.transfer(u32::from(RAMWR));
    for b in [0xa4u32, 0x58, 0xfc] {
        slave.transfer(0x100 | b);
    }
    slave.transfer(u32::from(RAMRD));
    let mut bits = 0u64;
    for _ in 0..4 {
        bits = (bits << 9) | u64::from(slave.transfer(0x1ff));
    }
    // 36 bits: the dummy byte, the pixel, and four bits of it again.
    assert_eq!(bits, (0x00a4_58fc << 4) | 0xa);
}

#[test]
fn words_through_a_bus_and_a_read_on_the_pins_share_one_machine() {
    // A board may send through its SPI controller and read back by
    // toggling the lines as general-purpose pins.
    let dev = build(&[]);
    let slave = dev.spi_slave();
    let p = pins(&dev);
    drive(&p.cs, Level::Low);
    window(&dev, (70, 77), (70, 77));
    send(&dev, RAMWR, &[0x5a, 0xa5, 0x5a]);
    send(&dev, RAMRD, &[]);
    assert_eq!(clock_byte(&dev, &p), 0x00);
    assert_eq!(
        [
            clock_byte(&dev, &p),
            clock_byte(&dev, &p),
            clock_byte(&dev, &p)
        ],
        [0x58, 0xa4, 0x58]
    );
    drive(&p.cs, Level::High);
    assert_eq!(slave.peek(), RELEASED);
}

#[test]
fn peek_shows_the_next_word_and_shifts_nothing() {
    let dev = tft();
    window(&dev, (0, 0), (0, 0));
    send(&dev, RAMWR, &[0xfc, 0x00, 0xfc]);
    assert_eq!(dev.shared.peek(), RELEASED);
    send(&dev, RAMRD, &[]);
    let before = state(&dev);
    // The dummy byte, then the pixel's first bit.
    assert_eq!(dev.shared.peek(), 0x001);
    assert_eq!(dev.shared.peek(), 0x001);
    assert_eq!(state(&dev), before);
    assert_eq!(word(&dev, 0), 0x001);
    // Seven more bits of red, two of green.
    assert_eq!(dev.shared.peek(), 0b1_1111_0000);
    assert_eq!(word(&dev, 0), 0b1_1111_0000);
}

#[test]
fn the_miso_wire_carries_what_the_part_drives_on_sda() {
    #[derive(Debug)]
    struct Probe(AtomicBool);
    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.store(level.as_bool(), Ordering::Relaxed);
        }
    }

    let dev = build(&[]);
    let p = pins(&dev);
    let probe = Arc::new(Probe(AtomicBool::new(false)));
    let id = WireId::new(7);
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    dev.connect(spi_pin::MISO_NAME, WireSource::new(wire, id))
        .unwrap();
    assert!(
        dev.connect(spi_pin::MOSI_NAME, {
            let wire = Wire::builder().source(id).build_shared();
            WireSource::new(wire, id)
        })
        .is_err(),
        "the part drives nothing else"
    );
    dev.announce(spi_pin::MISO_NAME);
    assert!(probe.0.load(Ordering::Relaxed), "released: the pull-up");

    drive(&p.cs, Level::Low);
    clock_word(&p, u16::from(RDDCOLMOD));
    let mut v = 0u8;
    for _ in 0..8 {
        drive(&p.sck, Level::Low);
        drive(&p.sck, Level::High);
        v = (v << 1) | u8::from(probe.0.load(Ordering::Relaxed));
    }
    assert_eq!(v, COLMOD_18BIT);
    drive(&p.cs, Level::High);
    assert!(probe.0.load(Ordering::Relaxed));
}

// -----------------------------------------------------------------------
// Reset and refusals
// -----------------------------------------------------------------------

#[test]
fn swreset_and_resx_restore_the_registers_and_keep_frame_memory() {
    let paint = |dev: &Ili9488| {
        wake(dev);
        send(dev, COLMOD, &[COLMOD_16BIT]);
        send(dev, MADCTL, &[MADCTL_MX]);
        window(dev, (10, 20), (30, 40));
        send(dev, RAMWR, &[0xff, 0xff]);
        assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));
    };

    let dev = tft();
    paint(&dev);
    send(&dev, SWRESET, &[]);
    assert_eq!(dev.registers(), Registers::new());
    assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));

    // The `RESX` pin does the same on its falling edge, and also ends an
    // answer in flight.
    let dev = tft();
    let p = pins(&dev);
    paint(&dev);
    send(&dev, RAMRD, &[]);
    drive(&p.res, Level::Low);
    assert_eq!(dev.registers(), Registers::new());
    assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));
    drive(&p.res, Level::High);
    send(&dev, SLPOUT, &[]);
    assert!(!dev.registers().sleeping, "listening again");

    // And so does a machine reset.
    Device::reset(&dev, ResetKind::Cold);
    assert_eq!(dev.registers(), Registers::new());
    assert_eq!(dev.memory_pixel(319 - 10, 30), Some([0x3e, 0x3f, 0x3e]));
}

#[test]
fn a_description_that_cannot_be_a_module_is_refused() {
    let bad = |props: &[(&str, Value)]| -> String {
        let mut p = Props::new();
        for (name, value) in props {
            p.insert(*name, value.clone());
        }
        Ili9488::new(&p)
            .expect_err("this description is not a part")
            .to_string()
    };
    assert!(bad(&[("filter", Value::from("grb"))]).contains("filter"));
    assert!(bad(&[("cs", Value::from(8u64))]).contains("chip select"));
    assert!(bad(&[("width", Value::from(240u64))]).contains("width"));
}

#[test]
fn the_class_and_the_schema_name_the_same_properties_and_pins() {
    let schema = schema();
    assert_eq!(ILI9488_CLASS.name, "ilitek.ili9488");
    assert_eq!(ILI9488_PANEL.name, ILI9488_CLASS.name);
    for prop in ILI9488_CLASS.properties {
        assert!(
            schema.props.iter().any(|p| p.name == prop.name),
            "{} is in the class and not the schema",
            prop.name
        );
    }
    let built = (ILI9488_PANEL.construct)(&Props::new()).unwrap();
    assert_eq!(built.panel.geometry(), (WIDTH, HEIGHT));
}

// -----------------------------------------------------------------------
// Snapshots
// -----------------------------------------------------------------------

/// Everything a controller would write to a snapshot.
fn saved(dev: &Ili9488) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("tft", ILI9488_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("tft", ILI9488_CLASS.name, ILI9488_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

/// Load a controller from what [`saved`] produced.
fn restore(dev: &Ili9488, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load(
            "tft",
            ILI9488_CLASS.name,
            ILI9488_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    dev.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_snapshot_round_trips_the_frame_memory_and_a_write_in_flight() {
    let dev = tft();
    let p = pins(&dev);
    wake(&dev);
    send(&dev, MADCTL, &[MADCTL_MV | MADCTL_BGR]);
    window(&dev, (0, 15), (0, 15));
    word(&dev, u32::from(RAMWR));
    for i in 0..100u8 {
        for b in [i, !i, i.wrapping_mul(7)] {
            word(&dev, 0x100 | u32::from(b));
        }
    }
    // A third of a pixel, and four bits of a word on the pins: both have
    // to resume, not restart.
    word(&dev, 0x100 | 0xff);
    for bit in [true, false, true, true] {
        drive(&p.sck, Level::Low);
        drive(&p.mosi, Level::from_bool(bit));
        drive(&p.sck, Level::High);
    }

    let bytes = saved(&dev);
    let other = build(&[]);
    restore(&other, &bytes);

    // **Frame memory is the point**: this picture has no RAM device to be
    // saved with, so it is in the chunk or it is gone.
    assert_eq!(state(&other), state(&dev));
    assert_eq!(frame_hash(&other), frame_hash(&dev));
    assert_eq!(saved(&other), bytes);

    // The half-received word and the part-written pixel complete
    // identically on both.
    let q = pins(&other);
    for (dev, p) in [(&dev, &p), (&other, &q)] {
        for bit in [true, true, true, true, true] {
            drive(&p.sck, Level::Low);
            drive(&p.mosi, Level::from_bool(bit));
            drive(&p.sck, Level::High);
        }
        word(dev, 0x100 | 0x80);
    }
    assert_eq!(state(&other), state(&dev));
    assert_eq!(frame_hash(&other), frame_hash(&dev));
    assert_eq!(saved(&other), saved(&dev));
}

#[test]
fn a_snapshot_resumes_a_half_shifted_read() {
    let dev = build(&[]);
    let p = pins(&dev);
    drive(&p.cs, Level::Low);
    window(&dev, (2, 3), (9, 9));
    send(&dev, RAMWR, &[0x5a, 0xa5, 0x5a, 0x10, 0x20, 0x30]);
    send(&dev, RAMRD, &[]);
    assert_eq!(clock_byte(&dev, &p), 0x00);
    assert_eq!(clock_byte(&dev, &p), 0x58);
    // Three bits into the second byte.
    for _ in 0..3 {
        drive(&p.sck, Level::Low);
        drive(&p.sck, Level::High);
    }

    let bytes = saved(&dev);
    let other = build(&[]);
    restore(&other, &bytes);
    assert_eq!(state(&other), state(&dev));
    assert_eq!(saved(&other), bytes);
    assert_eq!(other.sda(), dev.sda());

    let q = pins(&other);
    let rest = |dev: &Ili9488, p: &Pins| -> [u8; 3] {
        let mut five = 0u8;
        for _ in 0..5 {
            drive(&p.sck, Level::Low);
            drive(&p.sck, Level::High);
            five = (five << 1) | u8::from(dev.sda().as_bool());
        }
        [five, clock_byte(dev, p), clock_byte(dev, p)]
    };
    // The low five bits of A4h, the pixel's blue, the next pixel's red.
    assert_eq!(rest(&other, &q), [0x04, 0x58, 0x10]);
    assert_eq!(rest(&dev, &p), [0x04, 0x58, 0x10]);
}

#[test]
fn a_snapshot_resumes_rddst_inside_its_dummy_clock_and_its_word() {
    for before in [0u32, 1, 12] {
        let dev = build(&[]);
        let p = pins(&dev);
        drive(&p.cs, Level::Low);
        send(&dev, SLPOUT, &[]);
        send(&dev, RDDST, &[]);
        let head = clock_bits(&dev, &p, before);

        let bytes = saved(&dev);
        let other = build(&[]);
        restore(&other, &bytes);
        assert_eq!(state(&other), state(&dev));
        assert_eq!(saved(&other), bytes);

        let q = pins(&other);
        let rest = 33 + 8 - before;
        let a = clock_bits(&dev, &p, rest);
        assert_eq!(clock_bits(&other, &q, rest), a);
        let whole = (head << rest) | a;
        assert_eq!(whole, (1 << 40) | (0x0063_0000u64 << 8) | 0xff);
    }
}

#[test]
fn a_chunk_this_model_did_not_write_is_refused() {
    // A chunk of the right shape whose frame memory is the wrong size.
    let mut shape = MachineShape::new();
    shape.add_device("tft", ILI9488_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("tft", ILI9488_CLASS.name, ILI9488_CLASS.version)
            .unwrap();
        chunk.write_bytes(&[0u8; 12]).unwrap();
        for _ in 0..64 {
            chunk.write_u8(0).unwrap();
        }
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "tft",
            ILI9488_CLASS.name,
            ILI9488_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    let dev = build(&[]);
    let before = state(&dev);
    assert!(dev.load(&mut chunk.reader()).is_err());
    assert_eq!(state(&dev), before, "and nothing was changed");
}
