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
    assert!(bad(&[("address-order", Value::from("page"))]).contains("address-order"));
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

// -----------------------------------------------------------------------
// The ILI9486, and the interfaces with a D/CX pin
// -----------------------------------------------------------------------

/// An ILI9486 on the 8-bit 8080 bus, `CSX` low, with `extra` properties.
fn amigo(extra: &[(&str, Value)]) -> (Ili9488, SinkPin) {
    let mut props = alloc::vec![
        ("variant", Value::from("ili9486")),
        ("interface", Value::from("i8080-8")),
    ];
    props.extend_from_slice(extra);
    let dev = build(&props);
    let dc = Device::sink(&dev, pin::DC, &[]).expect("a D/CX interface has the pin");
    dev.shared.select(true);
    (dev, dc)
}

/// A command and its parameters on a `D/CX` interface: the pin low for the
/// command byte, high for the rest, as firmware moves a GPIO.
fn send8(dev: &Ili9488, dc: &SinkPin, cmd: u8, args: &[u8]) {
    drive(dc, Level::Low);
    assert_eq!(
        dev.shared.transfer(u32::from(cmd)),
        0xff,
        "nothing is driven back"
    );
    drive(dc, Level::High);
    for a in args {
        dev.shared.transfer(u32::from(*a));
    }
}

fn window8(dev: &Ili9488, dc: &SinkPin, cols: (u16, u16), pages: (u16, u16)) {
    let four = |w: (u16, u16)| [(w.0 >> 8) as u8, w.0 as u8, (w.1 >> 8) as u8, w.1 as u8];
    send8(dev, dc, CASET, &four(cols));
    send8(dev, dc, PASET, &four(pages));
}

/// MaixPy's ILI9486 initialisation (`lcd_init_sequence_for_ili9486` in the
/// Sipeed MaixPy-v1 `lcd_mcu.c`, Apache-2.0, Copyright 2018 Canaan Inc.), and
/// the common tail its MCU-LCD driver sends after it: the bytes a Maix
/// Amigo's panel sees at boot.
fn maixpy_init(dev: &Ili9488, dc: &SinkPin, invert: bool) {
    send8(dev, dc, SWRESET, &[]);
    send8(dev, dc, 0xf1, &[0x36, 0x04, 0x00, 0x3c, 0x0f, 0x8f]);
    send8(
        dev,
        dc,
        0xf2,
        &[0x18, 0xa3, 0x12, 0x02, 0xb2, 0x12, 0xff, 0x10, 0x00],
    );
    send8(dev, dc, 0xf8, &[0x21, 0x04]);
    send8(dev, dc, 0xf9, &[0x00, 0x08]);
    send8(dev, dc, MADCTL, &[0x28]);
    send8(dev, dc, 0xb4, &[0x00]);
    send8(dev, dc, 0xc1, &[0x41]);
    send8(dev, dc, 0xc5, &[0x00, 0x18]);
    send8(
        dev,
        dc,
        0xe0,
        &[
            0x0f, 0x1f, 0x1c, 0x0c, 0x0f, 0x08, 0x48, 0x98, 0x37, 0x0a, 0x13, 0x04, 0x11, 0x0d,
            0x00,
        ],
    );
    send8(
        dev,
        dc,
        0xe1,
        &[
            0x0f, 0x32, 0x2e, 0x0b, 0x0d, 0x05, 0x47, 0x75, 0x37, 0x06, 0x10, 0x03, 0x24, 0x20,
            0x00,
        ],
    );
    send8(dev, dc, COLMOD, &[0x55]);
    send8(dev, dc, SLPOUT, &[]);
    send8(dev, dc, COLMOD, &[0x55]);
    send8(dev, dc, MADCTL, &[0x28]);
    if invert {
        send8(dev, dc, INVON, &[]);
    }
    send8(dev, dc, 0x13, &[]);
    send8(dev, dc, DISPON, &[]);
}

#[test]
fn the_ili9486_resets_to_18_bits_and_keeps_madctl_across_swreset() {
    let (dev, dc) = amigo(&[]);
    assert_eq!(dev.variant(), Variant::Ili9486);
    assert_eq!(dev.interface(), Interface::I8080x8);
    // ILI9486 §8.2.32: `06h`, 18 bits.
    assert_eq!(dev.registers().colmod, COLMOD_ILI9486_RESET);
    send8(&dev, &dc, SLPOUT, &[]);
    send8(&dev, &dc, DISPON, &[]);
    window8(&dev, &dc, (0, 0), (0, 0));
    send8(&dev, &dc, RAMWR, &[0xfc, 0x80, 0x04]);
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x20, 0x01]));

    send8(&dev, &dc, MADCTL, &[MADCTL_MV | MADCTL_BGR]);
    send8(&dev, &dc, INVON, &[]);
    send8(&dev, &dc, 0xf8, &[0x21, 0x04]);
    send8(&dev, &dc, SWRESET, &[]);
    let regs = dev.registers();
    // §8.2.28: "SW Reset: No change"; the rest back to its reset value.
    assert_eq!(regs.madctl, MADCTL_MV | MADCTL_BGR);
    assert!(!regs.inverted && regs.sleeping && !regs.display_on);
    assert_eq!(regs.colmod, COLMOD_ILI9486_RESET);
    assert_eq!(dev.stored(0xf8), None, "a reset forgets the tuning");

    // `RESX` clears it (§8.2.28's HW reset: `00h`).
    let res = Device::sink(&dev, pin::RES, &[]).unwrap();
    drive(&res, Level::Low);
    drive(&res, Level::High);
    assert_eq!(dev.registers().madctl, 0);
    // Frame memory survives both.
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x20, 0x01]));
}

#[test]
fn maixpys_init_sequence_stores_the_tuning_and_lands_a_landscape_window() {
    let (dev, dc) = amigo(&[("filter", Value::from("bgr"))]);
    maixpy_init(&dev, &dc, true);
    let regs = dev.registers();
    assert_eq!(regs.madctl, 0x28);
    assert_eq!(regs.colmod, 0x55);
    assert!(!regs.sleeping && regs.display_on && regs.inverted);
    // The manufacturer commands: stored, whole.
    assert_eq!(
        dev.stored(0xf1).as_deref(),
        Some(&[0x36, 0x04, 0x00, 0x3c, 0x0f, 0x8f][..])
    );
    assert_eq!(dev.stored(0xf2).map(|v| v.len()), Some(9));
    assert_eq!(dev.stored(0xf8).as_deref(), Some(&[0x21, 0x04][..]));
    assert_eq!(dev.stored(0xf9).as_deref(), Some(&[0x00, 0x08][..]));
    assert_eq!(dev.stored(0xb4).as_deref(), Some(&[0x00][..]));
    assert_eq!(dev.stored(0xc1).as_deref(), Some(&[0x41][..]));
    assert_eq!(dev.stored(0xc5).as_deref(), Some(&[0x00, 0x18][..]));
    assert_eq!(dev.stored(0xe0).map(|v| v[7]), Some(0x98));
    assert_eq!(dev.stored(0xe1).map(|v| v.len()), Some(15));
    // Nothing for the commands it acts on, or ones that take none.
    assert_eq!(dev.stored(MADCTL), None);
    assert_eq!(dev.stored(0x13), None);

    // MaixPy's landscape window (`dir = 40`: `MV`, and `BGR` for the
    // module's filter): 480 columns by 320 pages.
    window8(&dev, &dc, (0, 479), (0, 319));
    // Red at the top left of the landscape picture, then blue: RGB 5-6-5,
    // most significant byte first.
    send8(&dev, &dc, RAMWR, &[0xf8, 0x00, 0x00, 0x1f]);
    // `MV` puts window column x on frame-memory page x.
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    assert_eq!(dev.memory_pixel(0, 1), Some([0, 0, 0x3e]));
    // `BGR` against a BGR filter cancels; `INVON` against a normally-white
    // glass shows the complement.
    assert_eq!(seen(&dev, 0, 0), [widen6(0x3e ^ 0x3f), 0xff, 0xff]);
}

#[test]
fn a_ramwr_window_wraps_and_ramwrc_continues_on_the_8080_bus() {
    let (dev, dc) = amigo(&[]);
    send8(&dev, &dc, COLMOD, &[COLMOD_16BIT]);
    window8(&dev, &dc, (10, 11), (20, 21));
    let px = |n: u8| [n << 3, 0];
    let mut bytes = Vec::new();
    for n in 1..=3u8 {
        bytes.extend_from_slice(&px(n));
    }
    send8(&dev, &dc, RAMWR, &bytes);
    // Column first, then the next page.
    assert_eq!(dev.memory_pixel(10, 20), Some([2, 0, 0]));
    assert_eq!(dev.memory_pixel(11, 20), Some([4, 0, 0]));
    assert_eq!(dev.memory_pixel(10, 21), Some([6, 0, 0]));
    // `RAMWRC` picks up at the pointer, then wraps to the window's top left
    // (§8.2.33's counter table).
    send8(&dev, &dc, RAMWRC, &[px(4)[0], px(4)[1], px(5)[0], px(5)[1]]);
    assert_eq!(dev.memory_pixel(11, 21), Some([8, 0, 0]));
    assert_eq!(dev.memory_pixel(10, 20), Some([10, 0, 0]));
    // A write while `CSX` is high never arrives.
    dev.shared.select(false);
    drive(&dc, Level::Low);
    assert_eq!(dev.shared.transfer(u32::from(RAMWR)), 0xff);
    drive(&dc, Level::High);
    dev.shared.transfer(0xff);
    dev.shared.transfer(0xff);
    assert_eq!(dev.memory_pixel(10, 20), Some([10, 0, 0]));
}

#[test]
fn madctl_turns_the_window_on_the_ili9486() {
    let (dev, dc) = amigo(&[]);
    let one = |madctl: u8, at: (u16, u16)| {
        send8(&dev, &dc, MADCTL, &[madctl]);
        window8(&dev, &dc, (at.0, at.0), (at.1, at.1));
        send8(&dev, &dc, RAMWR, &[0xfc, 0xfc, 0xfc]);
    };
    one(0, (1, 2));
    assert_eq!(dev.memory_pixel(1, 2), Some([0x3f; 3]));
    one(MADCTL_MX, (1, 3));
    assert_eq!(dev.memory_pixel(WIDTH - 2, 3), Some([0x3f; 3]));
    one(MADCTL_MY, (1, 4));
    assert_eq!(dev.memory_pixel(1, HEIGHT - 5), Some([0x3f; 3]));
    // `MV`: a landscape column 470 is a physical page.
    one(MADCTL_MV, (470, 5));
    assert_eq!(dev.memory_pixel(5, 470), Some([0x3f; 3]));
    one(MADCTL_MV | MADCTL_MX | MADCTL_MY, (470, 6));
    assert_eq!(dev.memory_pixel(WIDTH - 7, HEIGHT - 471), Some([0x3f; 3]));
}

#[test]
fn invon_complements_the_picture_and_a_normally_black_glass_takes_it_back() {
    let paint = |dev: &Ili9488, dc: &SinkPin| {
        send8(dev, dc, SLPOUT, &[]);
        send8(dev, dc, DISPON, &[]);
        window8(dev, dc, (0, 0), (0, 0));
        send8(dev, dc, RAMWR, &[0x40, 0x80, 0xc0]);
    };
    let (tn, dc) = amigo(&[]);
    paint(&tn, &dc);
    let plain = [widen6(0x10), widen6(0x20), widen6(0x30)];
    let inverse = [widen6(0x2f), widen6(0x1f), widen6(0x0f)];
    assert_eq!(seen(&tn, 0, 0), plain);
    let before = tn.shared.generation();
    send8(&tn, &dc, INVON, &[]);
    assert_eq!(seen(&tn, 0, 0), inverse);
    assert!(tn.shared.generation() > before, "the picture changed");
    let before = tn.shared.generation();
    send8(&tn, &dc, INVON, &[]);
    assert_eq!(tn.shared.generation(), before, "no effect when already on");
    send8(&tn, &dc, INVOFF, &[]);
    assert_eq!(seen(&tn, 0, 0), plain);
    // Frame memory is never touched.
    assert_eq!(tn.memory_pixel(0, 0), Some([0x10, 0x20, 0x30]));

    let (ips, dc) = amigo(&[("glass", Value::from("normally-black"))]);
    paint(&ips, &dc);
    assert_eq!(seen(&ips, 0, 0), inverse);
    send8(&ips, &dc, INVON, &[]);
    assert_eq!(seen(&ips, 0, 0), plain);

    // The ILI9488 keeps dropping both.
    let dev = tft();
    wake(&dev);
    window(&dev, (0, 0), (0, 0));
    send(&dev, RAMWR, &[0x40, 0x80, 0xc0]);
    send(&dev, INVON, &[]);
    assert!(!dev.registers().inverted);
    assert_eq!(seen(&dev, 0, 0), plain);
}

#[test]
fn a_mirrored_module_shows_the_columns_right_to_left() {
    let (dev, dc) = amigo(&[("mirror", Value::from(true))]);
    send8(&dev, &dc, SLPOUT, &[]);
    send8(&dev, &dc, DISPON, &[]);
    // `MX` is what a driver sends to stand the picture up: column 0 lands on
    // the glass's last, which the viewer sees on the left.
    send8(&dev, &dc, MADCTL, &[MADCTL_MX]);
    window8(&dev, &dc, (0, 0), (7, 7));
    send8(&dev, &dc, RAMWR, &[0xfc, 0, 0]);
    assert_eq!(dev.memory_pixel(WIDTH - 1, 7), Some([0x3f, 0, 0]));
    assert_eq!(seen(&dev, 0, 7), [0xff, 0, 0]);
}

/// Three pixels — red, green, blue — into window columns `x..x+2` of page
/// 9 under `madctl`: an asymmetric row whose position and order both show.
fn rgb_row(dev: &Ili9488, madctl: u8, x: u16) {
    send(dev, MADCTL, &[madctl]);
    window(dev, (x, x + 2), (9, 9));
    send(dev, RAMWR, &[0xfc, 0, 0, 0, 0xfc, 0, 0, 0, 0xfc]);
}

const R: Option<[u8; 3]> = Some([0x3f, 0, 0]);
const G: Option<[u8; 3]> = Some([0, 0x3f, 0]);
const B: Option<[u8; 3]> = Some([0, 0, 0x3f]);

#[test]
fn by_the_data_sheet_mx_moves_the_window_and_reverses_its_pixels() {
    // ILI9486 §9.3: with `MX`, column pointer p goes to 319 - p.
    let dev = tft();
    assert_eq!(dev.address_order(), AddressOrder::Frame);
    rgb_row(&dev, MADCTL_MX, 10);
    let row: Vec<_> = (307..=309).map(|x| dev.memory_pixel(x, 9)).collect();
    assert_eq!(row, [B, G, R]);
    assert_eq!(
        dev.memory_pixel(10, 9),
        Some([0; 3]),
        "nothing where it was addressed"
    );
}

#[test]
fn a_window_address_order_reverses_the_pixels_and_keeps_the_window() {
    let dev = build(&[("address-order", Value::from("window"))]);
    dev.shared.select(true);
    assert_eq!(dev.address_order(), AddressOrder::Window);
    rgb_row(&dev, MADCTL_MX, 10);
    let row: Vec<_> = (10..=12).map(|x| dev.memory_pixel(x, 9)).collect();
    assert_eq!(row, [B, G, R]);
    assert_eq!(dev.memory_pixel(309, 9), Some([0; 3]));
    // Without `MX` the two orders agree.
    rgb_row(&dev, 0, 20);
    let row: Vec<_> = (20..=22).map(|x| dev.memory_pixel(x, 9)).collect();
    assert_eq!(row, [R, G, B]);
    // `MY` reverses the pages within the window, and under `MV` each
    // reflects the window of the pointer that addresses its axis.
    send(&dev, MADCTL, &[MADCTL_MY]);
    window(&dev, (3, 3), (40, 42));
    send(&dev, RAMWR, &[0xfc, 0, 0, 0, 0xfc, 0, 0, 0, 0xfc]);
    let col: Vec<_> = (40..=42).map(|y| dev.memory_pixel(3, y)).collect();
    assert_eq!(col, [B, G, R]);
    send(&dev, MADCTL, &[MADCTL_MV | MADCTL_MX]);
    // Landscape: window columns 100..102 are frame-memory pages, window page
    // 50 a frame-memory column, and `MX` reflects that column across the
    // one-page window — onto itself.
    window(&dev, (100, 102), (50, 50));
    send(&dev, RAMWR, &[0xfc, 0, 0, 0, 0xfc, 0, 0, 0, 0xfc]);
    let col: Vec<_> = (100..=102).map(|y| dev.memory_pixel(50, y)).collect();
    assert_eq!(col, [R, G, B]);
    // A full-screen window is the same picture under either order.
    let full = |order: &str| {
        let dev = build(&[("address-order", Value::from(order))]);
        dev.shared.select(true);
        wake(&dev);
        send(&dev, MADCTL, &[MADCTL_MX | MADCTL_MY]);
        window(&dev, (0, 319), (0, 479));
        send(&dev, RAMWR, &[0xfc, 0, 0, 0, 0xfc, 0, 0, 0, 0xfc]);
        frame_hash(&dev)
    };
    assert_eq!(full("frame"), full("window"));
}

#[test]
fn on_the_amigo_krux_mirrored_drawing_lands_upright_where_it_was_meant() {
    // Krux's "Mirror X Coordinates": a three-pixel element meant for x = 10
    // is addressed at 320 - 10 - 3 with `MX` set, on a mirrored module.
    let glass_row = |order: &str| -> Vec<[u8; 3]> {
        let (dev, dc) = amigo(&[
            ("mirror", Value::from(true)),
            ("address-order", Value::from(order)),
        ]);
        send8(&dev, &dc, SLPOUT, &[]);
        send8(&dev, &dc, DISPON, &[]);
        send8(&dev, &dc, MADCTL, &[MADCTL_MX]);
        window8(&dev, &dc, (307, 309), (9, 9));
        send8(&dev, &dc, RAMWR, &[0xfc, 0, 0, 0, 0xfc, 0, 0, 0, 0xfc]);
        (0..WIDTH).map(|x| seen(&dev, x, 9)).collect()
    };
    let (r, g, b) = ([0xff, 0, 0], [0, 0xff, 0], [0, 0, 0xff]);
    // The board's panel: where it was meant, red first.
    let row = glass_row("window");
    assert_eq!(row[10..13], [r, g, b]);
    assert_eq!(row[307], [0; 3]);
    // The data sheet's: upright, but at the mirrored place — the picture
    // Krux's guide tells those owners to fix by turning the setting off.
    let row = glass_row("frame");
    assert_eq!(row[307..310], [r, g, b]);
    assert_eq!(row[10], [0; 3]);
}

#[test]
fn the_4_line_interface_clocks_bytes_whose_dcx_is_the_pin() {
    let dev = build(&[
        ("variant", Value::from("ili9486")),
        ("interface", Value::from("spi4")),
    ]);
    let p = pins(&dev);
    let dc = Device::sink(&dev, pin::DC, &[]).unwrap();
    drive(&p.cs, Level::Low);
    let byte = |b: u8| {
        for bit in (0..8).rev() {
            drive(&p.sck, Level::Low);
            drive(&p.mosi, Level::from_bool((b >> bit) & 1 != 0));
            drive(&p.sck, Level::High);
        }
    };
    drive(&dc, Level::Low);
    byte(COLMOD);
    drive(&dc, Level::High);
    byte(0x55);
    assert_eq!(dev.registers().colmod, 0x55);
    drive(&dc, Level::Low);
    byte(SLPOUT);
    assert!(!dev.registers().sleeping);
}

#[test]
fn reads_on_a_dcx_interface_are_dropped_and_the_part_keeps_listening() {
    let (dev, dc) = amigo(&[]);
    send8(&dev, &dc, RDDPM, &[]);
    assert_eq!(dev.shared.peek(), 0xff);
    // Still listening: the next command lands.
    send8(&dev, &dc, SLPOUT, &[]);
    assert!(!dev.registers().sleeping);

    // On the 3-line interface the ILI9486's reads have nothing to say, like
    // the ILI9488's ID reads: the part stops listening until `CSX` rises.
    let dev = build(&[("variant", Value::from("ili9486"))]);
    dev.shared.select(true);
    send(&dev, RDDPM, &[]);
    assert_eq!(word(&dev, 0x100 | 0xff), RELEASED);
    send(&dev, SLPOUT, &[]);
    assert!(dev.registers().sleeping, "not listening");
    dev.shared.select(false);
    dev.shared.select(true);
    send(&dev, SLPOUT, &[]);
    assert!(!dev.registers().sleeping);
}

#[test]
fn the_dcx_pin_and_the_serial_pins_follow_the_interface() {
    let serial = build(&[]);
    assert!(Device::sink(&serial, pin::DC, &[]).is_none());
    let parallel = build(&[("interface", Value::from("i8080-8"))]);
    assert!(Device::sink(&parallel, pin::DC, &[]).is_some());
    assert!(Device::sink(&parallel, spi_pin::SCK_NAME, &[]).is_none());
    assert!(Device::sink(&parallel, spi_pin::CS_NAME, &[]).is_some());

    let bad = |props: &[(&str, Value)]| -> String {
        let mut p = Props::new();
        for (name, value) in props {
            p.insert(*name, value.clone());
        }
        Ili9488::new(&p)
            .expect_err("this description is not a part")
            .to_string()
    };
    assert!(bad(&[("variant", Value::from("ili9341"))]).contains("variant"));
    assert!(bad(&[("interface", Value::from("i8080-16"))]).contains("interface"));
    assert!(bad(&[("glass", Value::from("transflective"))]).contains("glass"));
    // A normally-black ILI9488 would show every picture complemented.
    assert!(bad(&[("glass", Value::from("normally-black"))]).contains("INVON"));
}

#[test]
fn an_ili9486_snapshot_round_trips_inversion_and_the_stored_parameters() {
    let (dev, dc) = amigo(&[("glass", Value::from("normally-black"))]);
    maixpy_init(&dev, &dc, true);
    window8(&dev, &dc, (0, 479), (0, 319));
    send8(&dev, &dc, RAMWR, &[0x12, 0x34, 0x56]);

    let bytes = saved(&dev);
    let (other, _dc) = amigo(&[("glass", Value::from("normally-black"))]);
    restore(&other, &bytes);
    assert_eq!(state(&other), state(&dev));
    assert_eq!(frame_hash(&other), frame_hash(&dev));
    assert_eq!(saved(&other), bytes);
    assert!(other.registers().inverted);
    assert_eq!(other.stored(0xf8), dev.stored(0xf8));
}

#[test]
fn a_version_1_chunk_migrates_with_inversion_off_and_nothing_stored() {
    let dev = tft();
    wake(&dev);
    window(&dev, (3, 3), (4, 4));
    send(&dev, RAMWR, &[0x40, 0x80, 0xc0]);
    // The version-1 body is the version-2 one less its five-byte tail:
    // `INVON` and a zero count.
    let v2 = saved(&dev);
    let reader = StateReader::new(&v2).unwrap();
    let (_, _, body) = reader.load_raw("tft").unwrap();
    let v1_body = &body[..body.len() - 5];
    let mut shape = MachineShape::new();
    shape.add_device("tft", ILI9488_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    w.raw_chunk("tft", ILI9488_CLASS.name, 1, v1_body).unwrap();
    let v1 = w.to_vec().unwrap();

    let mut steps = Migrations::new();
    migrations(&mut steps).unwrap();
    let reader = StateReader::new(&v1).unwrap();
    let chunk = reader
        .load("tft", ILI9488_CLASS.name, ILI9488_CLASS.version, &steps)
        .unwrap();
    let other = build(&[]);
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(state(&other), state(&dev));
}
