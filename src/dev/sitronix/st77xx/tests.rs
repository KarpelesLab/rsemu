//! Tests for the ST77xx family, against the datasheet section each one cites.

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
fn build(props: &[(&str, Value)]) -> St77xx {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    St77xx::new(&p).expect("a valid ST77xx description")
}

/// The default part: a 240×320 ST7789 on the 4-line framing.
fn tft() -> St77xx {
    build(&[])
}

/// One command byte: `D/CX` low.
fn cmd(dev: &St77xx, byte: u8) {
    dev.feed(false, byte);
}

/// One parameter byte: `D/CX` high.
fn arg(dev: &St77xx, byte: u8) {
    dev.feed(true, byte);
}

/// A command and its parameters.
fn send(dev: &St77xx, byte: u8, args: &[u8]) {
    cmd(dev, byte);
    for a in args {
        arg(dev, *a);
    }
}

/// `SLPOUT` then `DISPON`: the two commands that make anything visible at all
/// (§8.2.13, §8.2.20).
fn wake(dev: &St77xx) {
    cmd(dev, SLPOUT);
    cmd(dev, DISPON);
}

/// Set the write window, in window coordinates (§8.2.21, §8.2.22).
fn window(dev: &St77xx, cols: (u16, u16), rows: (u16, u16)) {
    send(
        dev,
        CASET,
        &[
            (cols.0 >> 8) as u8,
            cols.0 as u8,
            (cols.1 >> 8) as u8,
            cols.1 as u8,
        ],
    );
    send(
        dev,
        RASET,
        &[
            (rows.0 >> 8) as u8,
            rows.0 as u8,
            (rows.1 >> 8) as u8,
            rows.1 as u8,
        ],
    );
}

/// One 5-6-5 pixel as the two bytes §6 puts on the wire, MSB first.
fn rgb565(r: u8, g: u8, b: u8) -> [u8; 2] {
    let v = (u16::from(r & 0x1f) << 11) | (u16::from(g & 0x3f) << 5) | u16::from(b & 0x1f);
    [(v >> 8) as u8, v as u8]
}

/// What a viewer sees at `(x, y)`.
fn pixel(dev: &St77xx, x: u32, y: u32) -> [u8; 3] {
    let (width, _) = dev.shared.geometry();
    let mut row = alloc::vec![[0u8; 3]; width as usize];
    dev.shared.read_row(y, &mut row);
    row[x as usize]
}

/// FNV-1a over every visible pixel: the frame hash `ROADMAP.md` §12 compares.
fn frame_hash(dev: &St77xx) -> u64 {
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

/// Six bits out, as [`widen6`] produces them.
fn seen(r: u8, g: u8, b: u8) -> [u8; 3] {
    [widen6(r), widen6(g), widen6(b)]
}

// ---------------------------------------------------------------------------
// The window
// ---------------------------------------------------------------------------

#[test]
fn a_ten_pixel_ramwr_lands_in_the_caset_raset_window() {
    let dev = tft();
    wake(&dev);
    window(&dev, (10, 19), (5, 5));
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    assert_eq!(dev.registers().column, (10, 19));
    assert_eq!(dev.registers().row, (5, 5));

    cmd(&dev, RAMWR);
    for i in 0..10u8 {
        let bytes = rgb565(i + 1, 0x20, 0x1f - i);
        arg(&dev, bytes[0]);
        arg(&dev, bytes[1]);
    }

    for i in 0..10u32 {
        let r = (i as u8) + 1;
        let b = 0x1f - i as u8;
        // `RAMCTRL.EPF` resets to `11`: red and blue take green's low bit
        // as their sixth, here 0; green is already six bits (§9.2.1).
        let want = [r << 1, 0x20, b << 1];
        assert_eq!(
            dev.memory_pixel(10 + i, 5),
            Some(want),
            "column {} of row 5",
            10 + i
        );
        assert_eq!(pixel(&dev, 10 + i, 5), seen(want[0], want[1], want[2]));
    }
    // And nothing outside the window moved.
    assert_eq!(dev.memory_pixel(9, 5), Some([0, 0, 0]));
    assert_eq!(dev.memory_pixel(20, 5), Some([0, 0, 0]));
    assert_eq!(dev.memory_pixel(10, 4), Some([0, 0, 0]));
    assert_eq!(dev.memory_pixel(10, 6), Some([0, 0, 0]));
}

#[test]
fn ramwr_wraps_to_the_next_row_at_the_window_edge_and_to_the_window_start_at_the_end() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (4, 6), (2, 3)); // three columns by two rows: six pixels
    cmd(&dev, RAMWR);

    let white = rgb565(0x1f, 0x3f, 0x1f);
    for _ in 0..6 {
        arg(&dev, white[0]);
        arg(&dev, white[1]);
    }
    for y in 2..=3 {
        for x in 4..=6 {
            assert_eq!(
                dev.memory_pixel(x, y),
                Some([0x3f, 0x3f, 0x3f]),
                "({x},{y})"
            );
        }
    }
    // §8.2.23: at the end of the window the pointer goes back to its *start*,
    // not to the next row of frame memory.
    assert_eq!(dev.memory_pixel(4, 4), Some([0, 0, 0]));
    assert_eq!(dev.memory_pixel(7, 2), Some([0, 0, 0]));

    // A seventh pixel overwrites the first.
    let red = rgb565(0x1f, 0, 0);
    arg(&dev, red[0]);
    arg(&dev, red[1]);
    assert_eq!(dev.memory_pixel(4, 2), Some([0x3e, 0, 0]));

    // §8.2.34: `WRMEMC` continues where the pointer is, `RAMWR` rewinds it.
    cmd(&dev, WRMEMC);
    arg(&dev, red[0]);
    arg(&dev, red[1]);
    assert_eq!(
        dev.memory_pixel(5, 2),
        Some([0x3e, 0, 0]),
        "WRMEMC continued"
    );
    cmd(&dev, RAMWR);
    let green = rgb565(0, 0x3f, 0);
    arg(&dev, green[0]);
    arg(&dev, green[1]);
    assert_eq!(dev.memory_pixel(4, 2), Some([1, 0x3f, 1]), "RAMWR rewound");
}

// ---------------------------------------------------------------------------
// MADCTL
// ---------------------------------------------------------------------------

/// Put one white pixel at window coordinate `(cx, cy)` with `madctl` in force.
fn dot(dev: &St77xx, madctl: u8, cx: u16, cy: u16) {
    send(dev, MADCTL, &[madctl]);
    window(dev, (cx, cx), (cy, cy));
    cmd(dev, RAMWR);
    let white = rgb565(0x1f, 0x3f, 0x1f);
    arg(dev, white[0]);
    arg(dev, white[1]);
}

#[test]
fn madctl_mv_swaps_the_axes_and_mx_my_mirror_them() {
    let white = [0x3f, 0x3f, 0x3f];

    // §8.2.29 with every bit clear: the window is frame memory, unturned.
    let plain = tft();
    wake(&plain);
    send(&plain, COLMOD, &[COLMOD_16BIT]);
    dot(&plain, 0, 3, 7);
    assert_eq!(plain.memory_pixel(3, 7), Some(white));

    // `MX` reverses the column order: window column 3 is physical column 236.
    let mx = tft();
    wake(&mx);
    send(&mx, COLMOD, &[COLMOD_16BIT]);
    dot(&mx, MADCTL_MX, 3, 7);
    assert_eq!(mx.memory_pixel(240 - 1 - 3, 7), Some(white));

    // `MY` reverses the row order.
    let my = tft();
    wake(&my);
    send(&my, COLMOD, &[COLMOD_16BIT]);
    dot(&my, MADCTL_MY, 3, 7);
    assert_eq!(my.memory_pixel(3, 320 - 1 - 7), Some(white));

    // `MV` exchanges them, which is what makes a landscape driver's
    // `CASET 0..319` address physical *rows*. Written at window (300, 100) —
    // a column address no unturned 240-wide part could accept at all.
    let mv = tft();
    wake(&mv);
    send(&mv, COLMOD, &[COLMOD_16BIT]);
    dot(&mv, MADCTL_MV, 300, 100);
    assert_eq!(mv.memory_pixel(100, 300), Some(white));

    // The same window without `MV` addresses nothing: §8.2.21 makes
    // `XS ≤ XE ≤ 00EFh` the *host's* obligation, so the register keeps the
    // sixteen bits it was given and the pixels land nowhere rather than being
    // folded back into the picture by a clamp this model invented.
    let narrow = tft();
    wake(&narrow);
    send(&narrow, COLMOD, &[COLMOD_16BIT]);
    dot(&narrow, 0, 300, 100);
    assert_eq!(narrow.registers().column, (300, 300));
    assert_eq!(narrow.memory_pixel(100, 300), Some([0, 0, 0]));
    assert_eq!(narrow.memory_pixel(239, 100), Some([0, 0, 0]));
}

#[test]
fn the_rgb_bit_swaps_red_and_blue_on_output() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (0, 0), (0, 0));
    cmd(&dev, RAMWR);
    let red = rgb565(0x1f, 0, 0);
    arg(&dev, red[0]);
    arg(&dev, red[1]);
    assert_eq!(pixel(&dev, 0, 0), seen(0x3e, 0, 0));

    // §8.2.29 bit 3 is the panel's colour filter order. Applied on the way out,
    // so frame memory — and therefore `RAMRD` — still says red.
    send(&dev, MADCTL, &[MADCTL_RGB]);
    assert_eq!(pixel(&dev, 0, 0), seen(0, 0, 0x3e));
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0, 0]));
}

// ---------------------------------------------------------------------------
// COLMOD
// ---------------------------------------------------------------------------

#[test]
fn an_18_bit_pixel_stream_packs_three_bytes_per_pixel() {
    let dev = tft();
    wake(&dev);
    // §8.2.33 `66h`, and §6: three bytes, the low two bits of each ignored.
    send(&dev, COLMOD, &[COLMOD_18BIT]);
    window(&dev, (0, 1), (0, 0));
    cmd(&dev, RAMWR);
    for byte in [0xfc, 0x80, 0x04, 0x03, 0x7f, 0xff] {
        arg(&dev, byte);
    }
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x20, 0x01]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0x00, 0x1f, 0x3f]));
    assert_eq!(pixel(&dev, 0, 0), seen(0x3f, 0x20, 0x01));
}

#[test]
fn a_12_bit_stream_carries_two_pixels_in_three_bytes() {
    let dev = tft();
    wake(&dev);
    // §8.2.33 `53h`, and §6: RRRRGGGG BBBBRRRR GGGGBBBB.
    send(&dev, COLMOD, &[COLMOD_12BIT]);
    window(&dev, (0, 1), (0, 0));
    cmd(&dev, RAMWR);
    for byte in [0xf0, 0x0f, 0x00] {
        arg(&dev, byte);
    }
    // 4→6 replicates the top two bits, so `Fh` is `3Fh` and `0h` is `00h`.
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x00, 0x00]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0x3f, 0x00, 0x00]));
}

/// Two 5-6-5 pixels, red then blue, after `COLMOD = colmod`, fed through the
/// command interpreter one byte at a time.
fn two_565_pixels(dev: &St77xx, colmod: u8) {
    wake(dev);
    send(dev, COLMOD, &[colmod]);
    window(dev, (0, 1), (0, 0));
    cmd(dev, RAMWR);
    for byte in rgb565(0x1f, 0, 0).into_iter().chain(rgb565(0, 0, 0x1f)) {
        arg(dev, byte);
    }
}

#[test]
fn colmod_05h_is_16_bit_on_both_spi_framings() {
    // ST7789VW §9.1.32: D2-D0 are the control-interface format, and SPI is a
    // control interface; §8.8's headings write it `3Ah = 05h`. The Trezor
    // Safe 5 sends exactly that.
    let four = build(&[("interface", Value::from("spi4"))]);
    let slave = four.spi_slave();
    four.set_dc(Level::Low);
    exchange(&*slave, u32::from(SLPOUT));
    exchange(&*slave, u32::from(COLMOD));
    four.set_dc(Level::High);
    exchange(&*slave, 0x05);
    four.set_dc(Level::Low);
    exchange(&*slave, u32::from(RAMWR));
    four.set_dc(Level::High);
    for byte in rgb565(0x1f, 0, 0).into_iter().chain(rgb565(0, 0, 0x1f)) {
        exchange(&*slave, u32::from(byte));
    }
    assert_eq!(four.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    assert_eq!(four.memory_pixel(1, 0), Some([0, 0, 0x3e]));
    assert_eq!(four.in_progress(), (RAMWR, 4), "two bytes a pixel");

    let three = build(&[("interface", Value::from("spi3"))]);
    let slave = three.spi_slave();
    exchange(&*slave, u32::from(COLMOD));
    exchange(&*slave, 0x100 | 0x05);
    exchange(&*slave, u32::from(RAMWR));
    for byte in rgb565(0, 0x3f, 0)
        .into_iter()
        .chain(rgb565(0x1f, 0x3f, 0x1f))
    {
        exchange(&*slave, 0x100 | u32::from(byte));
    }
    assert_eq!(three.memory_pixel(0, 0), Some([1, 0x3f, 1]));
    assert_eq!(three.memory_pixel(1, 0), Some([0x3f, 0x3f, 0x3f]));
}

#[test]
fn only_d2_d0_pick_the_pixel_format() {
    // The RGB-interface field is storage: `05h`, `55h`, `35h` and `D5h` are all
    // 16-bit on the MCU interface…
    for colmod in [0x05, 0x55, 0x35, 0xd5] {
        let dev = tft();
        two_565_pixels(&dev, colmod);
        assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0, 0]), "{colmod:#04x}");
        assert_eq!(dev.memory_pixel(1, 0), Some([0, 0, 0x3e]), "{colmod:#04x}");
    }
    // …and `56h` (RGB 16-bit, MCU 18-bit) is three bytes a pixel.
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[0x56]);
    window(&dev, (0, 1), (0, 0));
    cmd(&dev, RAMWR);
    for byte in [0xfc, 0x80, 0x04] {
        arg(&dev, byte);
    }
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x20, 0x01]));
    assert_eq!(dev.in_progress(), (RAMWR, 3));
}

#[test]
fn the_12_18_and_truncated_codes_and_the_undefined_ones() {
    // `03h`: 4-4-4, two pixels in three bytes.
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[0x03]);
    window(&dev, (0, 1), (0, 0));
    cmd(&dev, RAMWR);
    for byte in [0xf0, 0x0f, 0x00] {
        arg(&dev, byte);
    }
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x00, 0x00]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0x3f, 0x00, 0x00]));
    // `06h` (18-bit), `07h` (16M truncated: eight bits a channel cut to six)
    // and the undefined `00h`/`01h`/`02h`/`04h`: three bytes, low two bits
    // dropped — the module docs record why the last five are decided so.
    for colmod in [0x06, 0x07, 0x00, 0x01, 0x02, 0x04, 0x60] {
        let dev = tft();
        wake(&dev);
        send(&dev, COLMOD, &[colmod]);
        window(&dev, (0, 1), (0, 0));
        cmd(&dev, RAMWR);
        for byte in [0xfc, 0x80, 0x07, 0x03, 0x7f, 0xff] {
            arg(&dev, byte);
        }
        assert_eq!(
            dev.memory_pixel(0, 0),
            Some([0x3f, 0x20, 0x01]),
            "{colmod:#04x}"
        );
        assert_eq!(
            dev.memory_pixel(1, 0),
            Some([0x00, 0x1f, 0x3f]),
            "{colmod:#04x}"
        );
    }
}

/// `RDDCOLMOD`'s answer after the dummy clock (ST7789VW §9.1.7).
fn rddcolmod(dev: &St77xx) -> u8 {
    cmd(dev, RDDCOLMOD);
    assert_eq!(dev.read_byte(), 0x00, "the dummy clock");
    dev.read_byte()
}

#[test]
fn rddcolmod_reads_back_both_fields() {
    let dev = tft();
    // §9.1.7: `0000-0110` after a power-on.
    assert_eq!(rddcolmod(&dev), COLMOD_RESET);
    // Both fields read back, `D7` and `D3` as zero.
    send(&dev, COLMOD, &[0x53]);
    assert_eq!(rddcolmod(&dev), 0x53);
    send(&dev, COLMOD, &[0xff]);
    assert_eq!(rddcolmod(&dev), 0x77);
    send(&dev, COLMOD, &[0x65]);
    assert_eq!(rddcolmod(&dev), 0x65);
    // §9.1.32's default table: "no change" across `SWRESET`…
    cmd(&dev, SWRESET);
    assert_eq!(rddcolmod(&dev), 0x65);
    // …and `06h` again after `RESX`, or a machine reset.
    let sink = Device::sink(&dev, pin::RES, &[]).expect("the part has a RESX pin");
    sink.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::High);
    sink.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::Low);
    assert_eq!(rddcolmod(&dev), COLMOD_RESET);
    send(&dev, COLMOD, &[0x55]);
    Device::reset(&dev, ResetKind::Cold);
    assert_eq!(rddcolmod(&dev), COLMOD_RESET);

    // The ST7735S has only `IFPF[2:0]` (§10.1.29), and `RDDCOLMOD` drives the
    // rest as zero (§10.1.7). Its 16-bit code is the same `5`.
    let small = build(&[("variant", Value::from("st7735"))]);
    assert_eq!(rddcolmod(&small), COLMOD_RESET);
    send(&small, COLMOD, &[0x55]);
    assert_eq!(rddcolmod(&small), 0x05);
    assert_eq!(small.registers().colmod, 0x05);
    let small = build(&[("variant", Value::from("st7735"))]);
    two_565_pixels(&small, 0x05);
    assert_eq!(small.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    assert_eq!(small.memory_pixel(1, 0), Some([0, 0, 0x3e]));
}

// ---------------------------------------------------------------------------
// Output modes
// ---------------------------------------------------------------------------

#[test]
fn invon_inverts_output_without_changing_memory_and_ramrd_proves_it() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (0, 0), (0, 0));
    cmd(&dev, RAMWR);
    let red = rgb565(0x1f, 0, 0);
    arg(&dev, red[0]);
    arg(&dev, red[1]);
    assert_eq!(pixel(&dev, 0, 0), seen(0x3e, 0, 0));

    cmd(&dev, INVON); // §8.2.17
    assert!(dev.registers().inverted);
    assert_eq!(pixel(&dev, 0, 0), seen(1, 0x3f, 0x3f));

    // §8.2.24: `RAMRD` reads *frame memory*, which inversion never touched.
    // Eighteen bits whatever `COLMOD` said about writes, left-aligned in a
    // byte, after one dummy clock (§9.1).
    window(&dev, (0, 0), (0, 0));
    cmd(&dev, RAMRD);
    assert_eq!(dev.read_byte(), 0x00, "the dummy byte of §9.1");
    assert_eq!(dev.read_byte(), 0x3e << 2);
    assert_eq!(dev.read_byte(), 0x00);
    assert_eq!(dev.read_byte(), 0x00);

    cmd(&dev, INVOFF);
    assert_eq!(pixel(&dev, 0, 0), seen(0x3e, 0, 0));
}

/// A part with one red pixel at the origin, awake, on the given glass.
fn red_dot(glass: Option<&str>) -> St77xx {
    let dev = match glass {
        Some(g) => build(&[("glass", Value::from(g))]),
        None => tft(),
    };
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (0, 0), (0, 0));
    cmd(&dev, RAMWR);
    let red = rgb565(0x1f, 0, 0);
    arg(&dev, red[0]);
    arg(&dev, red[1]);
    dev
}

/// `RDDST`'s third byte and `RDDIM`'s one, after their dummies.
fn inversion_reports(dev: &St77xx) -> (u8, u8) {
    cmd(dev, RDDST);
    assert_eq!(dev.read_byte(), 0x00, "the dummy byte of §9.1");
    let _ = dev.read_byte();
    let _ = dev.read_byte();
    let st = dev.read_byte();
    cmd(dev, RDDIM);
    assert_eq!(dev.read_byte(), 0x00, "the dummy byte of §9.1");
    (st, dev.read_byte())
}

#[test]
fn normally_black_glass_shows_true_colours_under_invon_and_the_complement_under_invoff() {
    // Issue #151: an IPS module sends INVON so its normally-black glass shows
    // the picture; INVOFF then shows the complement (§8.2.16/§8.2.17).
    let dev = red_dot(Some("normally-black"));
    assert_eq!(pixel(&dev, 0, 0), seen(1, 0x3f, 0x3f), "INVOFF");
    cmd(&dev, INVON);
    assert_eq!(pixel(&dev, 0, 0), seen(0x3e, 0, 0), "INVON");
    cmd(&dev, INVOFF);
    assert_eq!(pixel(&dev, 0, 0), seen(1, 0x3f, 0x3f), "INVOFF again");

    // Normally white, written or by default, is what the model always did.
    for white in [red_dot(Some("normally-white")), red_dot(None)] {
        assert_eq!(pixel(&white, 0, 0), seen(0x3e, 0, 0), "INVOFF");
        cmd(&white, INVON);
        assert_eq!(pixel(&white, 0, 0), seen(1, 0x3f, 0x3f), "INVON");
    }

    // The glass changes nothing but the picture: frame memory is the same,
    // and a normally-black INVON frame is a normally-white INVOFF one.
    let black = red_dot(Some("normally-black"));
    let white = red_dot(None);
    cmd(&black, INVON);
    assert_eq!(black.memory_pixel(0, 0), white.memory_pixel(0, 0));
    assert_eq!(frame_hash(&black), frame_hash(&white));
}

#[test]
fn rddst_and_rddim_report_the_controllers_inversion_whatever_the_glass() {
    for glass in [None, Some("normally-white"), Some("normally-black")] {
        let dev = red_dot(glass);
        let (st, im) = inversion_reports(&dev);
        assert_eq!(st & (1 << 5), 0, "RDDST, INVOFF, {glass:?}");
        // ST7789VW §9.1.8: the reset gamma curve is GC0.
        assert_eq!(im, 0x00, "RDDIM, INVOFF, {glass:?}");
        cmd(&dev, INVON);
        let (st, im) = inversion_reports(&dev);
        assert_eq!(st & (1 << 5), 1 << 5, "RDDST, INVON, {glass:?}");
        assert_eq!(im, 1 << 5, "RDDIM, INVON, {glass:?}");
        send(&dev, GAMSET, &[0x08]);
        let (_, im) = inversion_reports(&dev);
        assert_eq!(im, (1 << 5) | 3, "RDDIM, INVON and GC3, {glass:?}");
    }
}

#[test]
fn a_turned_mount_turns_the_view_and_nothing_else() {
    // A 4x2 glass with the dot at its top-left corner (glass 0,0).
    let at = |mount: &str| {
        let dev = build(&[
            ("width", Value::from(4u64)),
            ("height", Value::from(2u64)),
            ("mount", Value::from(mount)),
        ]);
        wake(&dev);
        send(&dev, COLMOD, &[COLMOD_16BIT]);
        window(&dev, (0, 0), (0, 0));
        cmd(&dev, RAMWR);
        let red = rgb565(0x1f, 0, 0);
        arg(&dev, red[0]);
        arg(&dev, red[1]);
        let (w, h) = dev.shared.geometry();
        let lit: Vec<(u32, u32)> = (0..h)
            .flat_map(|y| (0..w).map(move |x| (x, y)))
            .filter(|(x, y)| pixel(&dev, *x, *y) != [0, 0, 0])
            .collect();
        ((w, h), lit, dev.memory_pixel(0, 0))
    };
    let (geometry, lit, memory) = at("normal");
    assert_eq!((geometry, lit), ((4, 2), alloc::vec![(0, 0)]));
    // A quarter turn clockwise puts the glass's top edge on the right.
    let (g, lit, m) = at("clockwise");
    assert_eq!((g, lit, m), ((2, 4), alloc::vec![(1, 0)], memory));
    let (g, lit, _) = at("upside-down");
    assert_eq!((g, lit), ((4, 2), alloc::vec![(3, 1)]));
    // Anticlockwise: the top edge on the left, so its left end at the bottom.
    let (g, lit, _) = at("anticlockwise");
    assert_eq!((g, lit), ((2, 4), alloc::vec![(0, 3)]));
    let mut p = Props::new();
    p.insert("mount", Value::from("sideways"));
    assert!(St77xx::new(&p).is_err());
}

#[test]
fn an_unknown_glass_is_refused() {
    let mut p = Props::new();
    p.insert("glass", Value::from("transflective"));
    let err = St77xx::new(&p).expect_err("not a polarity");
    assert!(err.to_string().contains("glass"), "{err}");
}

#[test]
fn sleep_in_and_display_off_are_black_and_the_frame_hash_says_so() {
    let dev = build(&[("height", Value::from(16u64))]);
    // §8.2.12: the part comes up sleeping, and §8.2.19 with the display off.
    assert!(dev.registers().sleeping);
    assert!(!dev.registers().display_on);
    let black = frame_hash(&dev);

    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (0, 239), (0, 15));
    cmd(&dev, RAMWR);
    let white = rgb565(0x1f, 0x3f, 0x1f);
    for _ in 0..240 * 16 {
        arg(&dev, white[0]);
        arg(&dev, white[1]);
    }
    let painted = frame_hash(&dev);
    assert_ne!(painted, black, "and the picture really did arrive");

    cmd(&dev, DISPOFF);
    assert_eq!(frame_hash(&dev), black);
    cmd(&dev, DISPON);
    assert_eq!(frame_hash(&dev), painted);

    cmd(&dev, SLPIN);
    assert_eq!(frame_hash(&dev), black, "sleeping is black too");
    cmd(&dev, SLPOUT);
    assert_eq!(frame_hash(&dev), painted, "and frame memory survived both");
}

#[test]
fn partial_mode_drives_only_the_partial_area() {
    let dev = build(&[("height", Value::from(32u64))]);
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (0, 0), (0, 31));
    cmd(&dev, RAMWR);
    let white = rgb565(0x1f, 0x3f, 0x1f);
    for _ in 0..32 {
        arg(&dev, white[0]);
        arg(&dev, white[1]);
    }
    assert_eq!(pixel(&dev, 0, 0), seen(0x3f, 0x3f, 0x3f));

    // §8.2.25: PSL 8, PEL 15. §8.2.14: only those lines are driven.
    send(&dev, PTLAR, &[0, 8, 0, 15]);
    cmd(&dev, PTLON);
    assert_eq!(pixel(&dev, 0, 7), [0, 0, 0]);
    assert_eq!(pixel(&dev, 0, 8), seen(0x3f, 0x3f, 0x3f));
    assert_eq!(pixel(&dev, 0, 15), seen(0x3f, 0x3f, 0x3f));
    assert_eq!(pixel(&dev, 0, 16), [0, 0, 0]);

    cmd(&dev, NORON); // §8.2.15
    assert_eq!(pixel(&dev, 0, 7), seen(0x3f, 0x3f, 0x3f));
}

#[test]
fn vertical_scroll_moves_the_scroll_area_and_leaves_the_fixed_areas() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_18BIT]);
    // One pixel per row, its red channel the row number, so a moved row is
    // identifiable rather than merely different.
    window(&dev, (0, 0), (0, 319));
    cmd(&dev, RAMWR);
    for y in 0..320u32 {
        arg(&dev, ((y % 64) << 2) as u8);
        arg(&dev, 0);
        arg(&dev, 0);
    }
    let row_of = |y: u32| -> u8 { pixel(&dev, 0, y)[0] >> 2 };
    assert_eq!(row_of(0), 0);
    assert_eq!(row_of(100), (100u32 % 64) as u8);

    // §8.2.26: TFA 8, VSA 304, BFA 8 — and they must add up to 320.
    send(&dev, VSCRDEF, &[0, 8, 1, 0x30, 0, 8]);
    assert_eq!(dev.registers().scroll, (8, 304, 8));
    // §8.2.30: the scroll area's first line shows frame-memory row VSP.
    send(&dev, VSCSAD, &[0, 40]);

    // The fixed areas did not move.
    assert_eq!(row_of(0), 0);
    assert_eq!(row_of(7), 7);
    assert_eq!(row_of(312), (312u32 % 64) as u8);
    assert_eq!(row_of(319), (319u32 % 64) as u8);
    // The scroll area starts at row 40 and wraps within [8, 312).
    assert_eq!(row_of(8), 40);
    assert_eq!(row_of(9), 41);
    // The last scrolled line wraps: 8 + ((311 - 8) + (40 - 8)) mod 304 = 39.
    assert_eq!(row_of(311), 39);

    // A definition whose three areas do not add up is ignored rather than
    // guessed at (§8.2.26).
    send(&dev, VSCRDEF, &[0, 8, 0, 8, 0, 8]);
    assert_eq!(row_of(8), 8);
}

#[test]
fn a_240x240_module_shows_rows_0_to_239_or_80_to_319_per_madctl_my() {
    // The 240×240 module everybody buys: the glass covers the top 240 of the
    // part's 320 gate lines, and §8.2.29's `MY` reverses the scan over all 320.
    let dev = build(&[("height", Value::from(240u64))]);
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    assert_eq!(dev.size(), (240, 240));
    assert_eq!(dev.memory_size(), (240, 320));

    // With `MY` clear, window rows 0..239 are the visible ones.
    dot(&dev, 0, 0, 0);
    assert_eq!(pixel(&dev, 0, 0), seen(0x3f, 0x3f, 0x3f));
    dot(&dev, 0, 0, 239);
    assert_eq!(pixel(&dev, 0, 239), seen(0x3f, 0x3f, 0x3f));

    let flipped = build(&[("height", Value::from(240u64))]);
    wake(&flipped);
    send(&flipped, COLMOD, &[COLMOD_16BIT]);
    // With `MY` set, window row 0 lands on frame-memory row 319, which no
    // gate line reaches — which is exactly the "my 180° rotation shows
    // nothing" every driver hits, and why they add 80 to the row address.
    dot(&flipped, MADCTL_MY, 0, 0);
    assert_eq!(pixel(&flipped, 0, 0), [0, 0, 0]);
    assert_eq!(pixel(&flipped, 0, 239), [0, 0, 0]);
    // Rows 80..319 are the visible band instead.
    dot(&flipped, MADCTL_MY, 0, 319);
    assert_eq!(pixel(&flipped, 0, 0), seen(0x3f, 0x3f, 0x3f));
    dot(&flipped, MADCTL_MY, 0, 80);
    assert_eq!(pixel(&flipped, 0, 239), seen(0x3f, 0x3f, 0x3f));
}

// ---------------------------------------------------------------------------
// Framing the command stream
// ---------------------------------------------------------------------------

#[test]
fn a_panel_tuning_command_with_fourteen_parameters_does_not_desynchronise_the_stream() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    window(&dev, (0, 0), (0, 0));

    // `PVGAMCTRL` (E0h) with its fourteen parameters. **There is no count to
    // get wrong**: `D/CX` is what distinguishes a command from a parameter
    // (§9.1), so `RAMWR` is recognised whatever this one's arity is. The module
    // docs argue why issue #25's advice to "keep the parameter counts right"
    // does not apply to this part.
    send(
        &dev,
        0xe0,
        &[
            0xd0, 0x04, 0x0d, 0x11, 0x13, 0x2b, 0x3f, 0x54, 0x4c, 0x18, 0x0d, 0x0b, 0x1f, 0x23,
        ],
    );
    assert_eq!(dev.in_progress(), (0xe0, 14), "all fourteen were accepted");

    cmd(&dev, RAMWR);
    let red = rgb565(0x1f, 0, 0);
    arg(&dev, red[0]);
    arg(&dev, red[1]);
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0, 0]));

    // And the other half of the same property: a command arriving part-way
    // through another's parameters simply replaces it, keeping whatever the
    // first had already latched. `CASET` gets two of its four bytes here, so
    // its start address moved and its end address did not.
    window(&dev, (0, 100), (0, 0));
    send(&dev, CASET, &[0, 5]);
    cmd(&dev, DISPON);
    assert_eq!(dev.registers().column, (5, 100));
}

#[test]
fn rddid_answers_the_variants_bytes_after_a_dummy_clock() {
    let dev = tft();
    // §8.2.3, and §9.1's read frame: one dummy clock, then three bytes.
    cmd(&dev, RDDID);
    assert_eq!(dev.read_byte(), 0x00);
    assert_eq!(dev.read_byte(), 0x85);
    assert_eq!(dev.read_byte(), 0x85);
    assert_eq!(dev.read_byte(), 0x52);
    assert_eq!(dev.read_byte(), 0xff, "and nothing after it");

    // A board may say otherwise.
    let other = build(&[("id", Value::from(0x0012_3456u64))]);
    cmd(&other, RDDID);
    assert_eq!(other.read_byte(), 0x00);
    assert_eq!(other.read_byte(), 0x12);
    assert_eq!(other.read_byte(), 0x34);
    assert_eq!(other.read_byte(), 0x56);

    // §8.2.4: `RDDST` reflects sleep, inversion and display-on.
    wake(&dev);
    cmd(&dev, INVON);
    cmd(&dev, RDDST);
    assert_eq!(dev.read_byte(), 0x00);
    let _madctl = dev.read_byte();
    assert_eq!(dev.read_byte() & (1 << 4), 1 << 4, "awake");
    let third = dev.read_byte();
    assert_eq!(third & (1 << 5), 1 << 5, "inverted");
    assert_eq!(third & (1 << 2), 1 << 2, "display on");
}

// ---------------------------------------------------------------------------
// Transports
// ---------------------------------------------------------------------------

#[test]
fn the_four_wire_framing_reads_the_dc_pin_and_answers_in_the_next_word() {
    let dev = build(&[("interface", Value::from("spi4"))]);
    let slave = dev.spi_slave();
    assert_eq!(slave.format().bits, 8);
    assert_eq!(slave.format().mode, Mode::Mode0);
    assert_eq!(slave.format().order, BitOrder::MsbFirst);

    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(RDDID));
    // Full duplex: the answer is what was in the shift register when the
    // transfer began, so the dummy comes back on the *next* word (§9.1).
    dev.set_dc(Level::High);
    assert_eq!(exchange(&*slave, 0xff), 0x00);
    assert_eq!(exchange(&*slave, 0xff), 0x85);
    assert_eq!(exchange(&*slave, 0xff), 0x85);
    assert_eq!(exchange(&*slave, 0xff), 0x52);

    // And a write goes the other way through the same pin.
    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(SLPOUT));
    assert!(!dev.registers().sleeping);
}

#[test]
fn the_three_wire_framing_carries_dc_in_the_ninth_bit() {
    let dev = build(&[("interface", Value::from("spi3"))]);
    let slave = dev.spi_slave();
    // §9.1's `SPI_3W`: nine bits, the first of them `D/CX`.
    assert_eq!(slave.format().bits, 9);

    exchange(&*slave, u32::from(SLPOUT));
    assert!(!dev.registers().sleeping);
    exchange(&*slave, u32::from(COLMOD));
    exchange(&*slave, 0x100 | u32::from(COLMOD_16BIT));
    assert_eq!(dev.registers().colmod, COLMOD_16BIT);
    // The pin is irrelevant here, which is why a board needs no wire for it.
    dev.set_dc(Level::High);
    exchange(&*slave, u32::from(DISPON));
    assert!(dev.registers().display_on);
}

// ---------------------------------------------------------------------------
// Reset and refusals
// ---------------------------------------------------------------------------

#[test]
fn a_software_reset_restores_the_registers_and_keeps_frame_memory() {
    let dev = tft();
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    send(&dev, MADCTL, &[MADCTL_MV | MADCTL_MX]);
    window(&dev, (10, 20), (30, 40));
    cmd(&dev, RAMWR);
    let white = rgb565(0x1f, 0x3f, 0x1f);
    arg(&dev, white[0]);
    arg(&dev, white[1]);
    let before = dev.memory_pixel(240 - 1 - 30, 10).expect("inside memory");
    assert_eq!(before, [0x3f, 0x3f, 0x3f]);

    cmd(&dev, SWRESET);
    // §8.2.2 leaves the part asleep with the display off and the windows over
    // the whole of frame memory…
    assert!(dev.registers().sleeping);
    assert!(!dev.registers().display_on);
    assert_eq!(dev.registers().column, (0, 239));
    assert_eq!(dev.registers().row, (0, 319));
    assert_eq!(dev.registers().madctl, 0);
    // …and does not clear frame memory, which is why every initialisation flow
    // paints the screen itself.
    assert_eq!(dev.memory_pixel(240 - 1 - 30, 10), Some(before));

    // The `RESX` pin does the same, on its falling edge (§8.1).
    wake(&dev);
    let sink = Device::sink(&dev, pin::RES, &[]).expect("the part has a RESX pin");
    assert_eq!(sink.line, pin::RES_LINE);
    sink.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::Low);
    assert!(dev.registers().sleeping);
    assert_eq!(dev.memory_pixel(240 - 1 - 30, 10), Some(before));
}

#[test]
fn a_description_that_cannot_be_a_module_is_refused() {
    let bad = |props: &[(&str, Value)]| -> String {
        let mut p = Props::new();
        for (name, value) in props {
            p.insert(*name, value.clone());
        }
        St77xx::new(&p)
            .expect_err("this description is not a part")
            .to_string()
    };
    assert!(bad(&[("variant", Value::from("st7796"))]).contains("variant"));
    assert!(bad(&[("interface", Value::from("i2c"))]).contains("interface"));
    // 240×320 of frame memory, so a 240×240 glass 100 rows down does not fit.
    assert!(
        bad(&[
            ("height", Value::from(240u64)),
            ("row-offset", Value::from(100u64)),
        ])
        .contains("frame memory")
    );
    assert!(bad(&[("id", Value::from(0x0100_0000u64))]).contains("three bytes"));
    // An ST7735 is 132×162, and its module is 128×160 two columns in.
    let small = build(&[
        ("variant", Value::from("st7735s")),
        ("col-offset", Value::from(2u64)),
        ("row-offset", Value::from(1u64)),
    ]);
    assert_eq!(small.memory_size(), (132, 162));
    assert_eq!(small.size(), (128, 160));
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

/// Everything a controller would write to a snapshot.
fn saved(dev: &St77xx) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("tft", ST77XX_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("tft", ST77XX_CLASS.name, ST77XX_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

/// Load a controller from what [`saved`] produced.
fn restore(dev: &St77xx, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load(
            "tft",
            ST77XX_CLASS.name,
            ST77XX_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    dev.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_snapshot_round_trips_the_frame_memory_and_the_registers() {
    let dev = build(&[("height", Value::from(16u64))]);
    wake(&dev);
    send(&dev, COLMOD, &[COLMOD_16BIT]);
    send(&dev, MADCTL, &[MADCTL_MV]);
    window(&dev, (0, 15), (0, 15));
    cmd(&dev, RAMWR);
    for i in 0..100u8 {
        let bytes = rgb565(i & 0x1f, i & 0x3f, (!i) & 0x1f);
        arg(&dev, bytes[0]);
        arg(&dev, bytes[1]);
    }
    // Half a pixel: a snapshot taken between the two bytes of a 5-6-5 pixel
    // has to resume, not restart.
    arg(&dev, 0xff);

    let bytes = saved(&dev);
    let other = build(&[("height", Value::from(16u64))]);
    restore(&other, &bytes);

    // **Frame memory is the point.** `lcd.scanout` saves six registers and no
    // pixels because its pixels belong to the RAM device; this one has no such
    // owner, so the picture is in the chunk or it is gone.
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(frame_hash(&other), frame_hash(&dev));
    for y in 0..16 {
        for x in 0..16 {
            assert_eq!(other.memory_pixel(x, y), dev.memory_pixel(x, y));
        }
    }

    // The half-written pixel completes identically on both.
    arg(&dev, 0xff);
    arg(&other, 0xff);
    assert_eq!(frame_hash(&other), frame_hash(&dev));
    assert_eq!(saved(&other), saved(&dev));
}

#[test]
fn a_snapshot_resumes_a_half_consumed_read() {
    let dev = tft();
    cmd(&dev, RDDID);
    assert_eq!(dev.read_byte(), 0x00);

    let bytes = saved(&dev);
    let other = tft();
    restore(&other, &bytes);

    // The restored part is still holding the two remaining identifier bytes.
    assert_eq!(other.read_byte(), 0x85);
    assert_eq!(other.read_byte(), 0x85);
    assert_eq!(other.read_byte(), 0x52);
}

// ---------------------------------------------------------------------------
// The 8080 parallel interface
// ---------------------------------------------------------------------------

use crate::core::space::{MemAttrs, RegionKind};

/// `D/CX` on `FMC_A16` of a sixteen-bit STM32 bank: byte-offset bit 17.
const DCX: u64 = 1 << 17;

/// A part strapped for the 8080 bus, `bits` wide: `D/CX` at bit 17 on the
/// sixteen-bit bus and bit 16 on the eight-bit one, as `FMC_A16` lands.
fn parallel(bits: u32) -> St77xx {
    let interface = if bits == 16 { "i8080-16" } else { "i8080-8" };
    let dcx_bit = if bits == 16 { 17u64 } else { 16 };
    build(&[
        ("interface", Value::from(interface)),
        ("dcx-bit", Value::from(dcx_bit)),
    ])
}

/// The data address for `dev`'s width.
fn data_at(dev: &St77xx) -> u64 {
    if dev.shared.interface == Interface::I8080x16 {
        DCX
    } else {
        DCX >> 1
    }
}

/// The `i8080` region's behaviour.
fn port_ops(dev: &St77xx) -> Arc<dyn MemOps> {
    let region = dev.i8080_region().expect("an 8080 part has a port");
    match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("the port is an I/O region, not {other:?}"),
    }
}

/// One store through the `i8080` region, as the FMC would forward it.
fn store(dev: &St77xx, offset: u64, bytes: &[u8]) {
    port_ops(dev)
        .write(offset, bytes, MemAttrs::DEFAULT)
        .unwrap();
}

/// One load through the `i8080` region.
fn load(dev: &St77xx, offset: u64, len: usize, attrs: MemAttrs) -> u64 {
    let mut buf = [0u8; 8];
    port_ops(dev).read(offset, &mut buf[..len], attrs).unwrap();
    u64::from_le_bytes(buf)
}

/// A command strobe at the command address, eight bits on `D[7:0]`.
fn pcmd(dev: &St77xx, byte: u8) {
    if dev.shared.interface == Interface::I8080x16 {
        store(dev, 0, &u16::from(byte).to_le_bytes());
    } else {
        store(dev, 0, &[byte]);
    }
}

/// A parameter strobe at the data address.
fn parg(dev: &St77xx, byte: u8) {
    if dev.shared.interface == Interface::I8080x16 {
        store(dev, data_at(dev), &u16::from(byte).to_le_bytes());
    } else {
        store(dev, data_at(dev), &[byte]);
    }
}

fn psend(dev: &St77xx, c: u8, args: &[u8]) {
    pcmd(dev, c);
    for a in args {
        parg(dev, *a);
    }
}

/// `SLPOUT`, `DISPON`, `COLMOD` and a window, all over the parallel bus.
fn pinit(dev: &St77xx, colmod: u8, cols: (u16, u16), rows: (u16, u16)) {
    pcmd(dev, SLPOUT);
    pcmd(dev, DISPON);
    psend(dev, COLMOD, &[colmod]);
    let c = [
        (cols.0 >> 8) as u8,
        cols.0 as u8,
        (cols.1 >> 8) as u8,
        cols.1 as u8,
    ];
    let r = [
        (rows.0 >> 8) as u8,
        rows.0 as u8,
        (rows.1 >> 8) as u8,
        rows.1 as u8,
    ];
    psend(dev, CASET, &c);
    psend(dev, RASET, &r);
}

#[test]
fn the_dcx_address_bit_selects_command_or_parameter() {
    let dev = parallel(16);
    // A16 low: a command. A16 high: its parameter.
    store(&dev, 0, &u16::from(MADCTL).to_le_bytes());
    assert_eq!(dev.in_progress(), (MADCTL, 0));
    store(&dev, DCX, &u16::from(MADCTL_MV).to_le_bytes());
    assert_eq!(dev.registers().madctl, MADCTL_MV);
    assert_eq!(dev.in_progress(), (MADCTL, 1));
    // The lines below D/CX are not decoded; a board mirrors the port across
    // the chip select for the lines above it.
    assert_eq!(dev.i8080_region().unwrap().len(), 2 * DCX);
    store(&dev, 0x2, &u16::from(INVON).to_le_bytes());
    assert!(dev.registers().inverted);
}

#[test]
fn sixteen_bit_ramwr_is_one_strobe_per_rgb565_pixel() {
    let dev = parallel(16);
    pinit(&dev, COLMOD_16BIT, (0, 3), (0, 0));
    pcmd(&dev, RAMWR);
    let pixels = [(0x1f, 0, 0), (0, 0x3f, 0), (0, 0, 0x1f), (0x10, 0x20, 0x08)];
    for (i, (r, g, b)) in pixels.into_iter().enumerate() {
        let word = u16::from_be_bytes(rgb565(r, g, b));
        store(&dev, DCX, &word.to_le_bytes());
        assert_eq!(
            dev.in_progress(),
            (RAMWR, i as u16 + 1),
            "one strobe, one pixel"
        );
    }
    assert_eq!(pixel(&dev, 0, 0), seen(0x3e, 0, 0));
    // Green's low bit fills red's and blue's sixth (`EPF = 11`, §9.2.1).
    assert_eq!(pixel(&dev, 1, 0), seen(1, 0x3f, 1));
    assert_eq!(pixel(&dev, 2, 0), seen(0, 0, 0x3e));
    assert_eq!(pixel(&dev, 3, 0), seen(0x20, 0x20, 0x10));
}

#[test]
fn eight_bit_ramwr_needs_two_strobes_per_rgb565_pixel() {
    let dev = parallel(8);
    pinit(&dev, COLMOD_16BIT, (0, 1), (0, 0));
    pcmd(&dev, RAMWR);
    let [hi, lo] = rgb565(0x1f, 0x3f, 0);
    parg(&dev, hi);
    assert_eq!(
        dev.memory_pixel(0, 0),
        Some([0, 0, 0]),
        "half a pixel is nothing yet"
    );
    parg(&dev, lo);
    assert_eq!(pixel(&dev, 0, 0), seen(0x3f, 0x3f, 1));
    // A halfword store on the eight-bit bus is two strobes, lowest address
    // first, so the high byte of the pixel goes at the lower address.
    let [hi, lo] = rgb565(0, 0, 0x1f);
    store(&dev, data_at(&dev), &[hi, lo]);
    assert_eq!(pixel(&dev, 1, 0), seen(0, 0, 0x3e));
}

#[test]
fn sixteen_bit_12_and_18_bit_pixels_assemble_per_colmod() {
    let dev = parallel(16);
    // 4-4-4: one strobe per pixel, D[11:0].
    pinit(&dev, COLMOD_12BIT, (0, 1), (0, 0));
    pcmd(&dev, RAMWR);
    store(&dev, DCX, &0x0f80u16.to_le_bytes());
    store(&dev, DCX, &0x001fu16.to_le_bytes());
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x22, 0]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0, 0x04, 0x3f]));

    // 6-6-6: three strobes, two pixels — R1 G1, B1 R2, G2 B2.
    psend(&dev, COLMOD, &[COLMOD_18BIT]);
    pcmd(&dev, RAMWR);
    for word in [0xfc00u16, 0x00fc, 0x8004] {
        store(&dev, DCX, &word.to_le_bytes());
    }
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0, 0]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0x3f, 0x20, 0x01]));
}

#[test]
fn colmod_05h_is_16_bit_on_both_8080_buses() {
    // ST7789VW §9.1.32 / §8.8.3 and §8.8.10: `3Ah = 05h` is the 16-bit format
    // on the eight- and sixteen-bit MCU buses — what the Trezor Safe 5 sends.
    let dev = parallel(16);
    pinit(&dev, 0x05, (0, 1), (0, 0));
    pcmd(&dev, RAMWR);
    for (r, g, b) in [(0x1f, 0, 0), (0, 0, 0x1f)] {
        let word = u16::from_be_bytes(rgb565(r, g, b));
        store(&dev, DCX, &word.to_le_bytes());
    }
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0, 0, 0x3e]));
    assert_eq!(dev.in_progress(), (RAMWR, 2), "one strobe a pixel");

    let dev = parallel(8);
    pinit(&dev, 0x05, (0, 1), (0, 0));
    pcmd(&dev, RAMWR);
    for byte in rgb565(0x1f, 0, 0).into_iter().chain(rgb565(0, 0, 0x1f)) {
        parg(&dev, byte);
    }
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    assert_eq!(dev.memory_pixel(1, 0), Some([0, 0, 0x3e]));

    // `03h` on the sixteen-bit bus is 4-4-4, one strobe a pixel.
    let dev = parallel(16);
    pinit(&dev, 0x03, (0, 0), (0, 0));
    pcmd(&dev, RAMWR);
    store(&dev, DCX, &0x0f80u16.to_le_bytes());
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3f, 0x22, 0]));
}

#[test]
fn rddcolmod_reads_back_over_the_parallel_bus() {
    for bits in [8u32, 16] {
        let dev = parallel(bits);
        psend(&dev, COLMOD, &[0x65]);
        pcmd(&dev, RDDCOLMOD);
        let len = (bits / 8) as usize;
        let at = data_at(&dev);
        // A debugger read moves nothing.
        assert_eq!(load(&dev, at, len, MemAttrs::DEBUG), 0x00);
        assert_eq!(load(&dev, at, len, MemAttrs::DEBUG), 0x00);
        assert_eq!(load(&dev, at, len, MemAttrs::DEFAULT), 0x00, "dummy");
        assert_eq!(
            load(&dev, at, len, MemAttrs::DEFAULT),
            0x65,
            "{bits}-bit bus"
        );
    }
}

#[test]
fn rddid_reads_back_over_the_parallel_bus() {
    for bits in [8u32, 16] {
        let dev = parallel(bits);
        pcmd(&dev, RDDID);
        let len = (bits / 8) as usize;
        let at = data_at(&dev);
        // The debugger first: it sees the dummy and moves nothing.
        assert_eq!(load(&dev, at, len, MemAttrs::DEBUG), 0x00);
        assert_eq!(load(&dev, at, len, MemAttrs::DEBUG), 0x00);
        // Dummy read, then ID1..ID3 on D[7:0].
        let read: alloc::vec::Vec<u64> = (0..4)
            .map(|_| load(&dev, at, len, MemAttrs::DEFAULT))
            .collect();
        assert_eq!(read, [0x00, 0x85, 0x85, 0x52], "{bits}-bit bus");
    }
}

/// One strobe on the 8080 pins, as GPIO firmware makes it: data and `D/CX`
/// first, then a `WRX` pulse.
fn gpio_write(dev: &St77xx, dcx: bool, byte: u8) {
    use crate::bus::i8080::pin as p;
    let pins = dev.i8080_pins();
    let host = WireId(1);
    for n in 0..8 {
        pins.drive(host, p::D0 + n, Level::from_bool(byte & (1 << n) != 0));
    }
    pins.drive(host, p::DCX, Level::from_bool(dcx));
    pins.drive(host, p::WRX, Level::Low);
    pins.drive(host, p::WRX, Level::High);
}

/// One `RDX` pulse with `D/CX` high; what the part drove while it was low.
fn gpio_read(dev: &St77xx) -> Option<u16> {
    use crate::bus::i8080::pin as p;
    let pins = dev.i8080_pins();
    let host = WireId(1);
    pins.drive(host, p::DCX, Level::High);
    pins.drive(host, p::RDX, Level::Low);
    let value = pins.driving();
    pins.drive(host, p::RDX, Level::High);
    value
}

#[test]
fn the_pins_front_end_reaches_the_same_command_interpreter() {
    let dev = build(&[("interface", Value::from("i8080-8"))]);
    gpio_write(&dev, false, RDDID);
    let read: alloc::vec::Vec<Option<u16>> = (0..4).map(|_| gpio_read(&dev)).collect();
    assert_eq!(read, [Some(0x00), Some(0x85), Some(0x85), Some(0x52)]);
    assert_eq!(dev.i8080_pins().driving(), None, "released after RDX rises");

    gpio_write(&dev, false, SLPOUT);
    gpio_write(&dev, false, COLMOD);
    gpio_write(&dev, true, COLMOD_16BIT);
    gpio_write(&dev, false, CASET);
    for b in [0, 0, 0, 0] {
        gpio_write(&dev, true, b);
    }
    gpio_write(&dev, false, RASET);
    for b in [0, 0, 0, 0] {
        gpio_write(&dev, true, b);
    }
    gpio_write(&dev, false, RAMWR);
    gpio_write(&dev, true, 0xf8);
    gpio_write(&dev, true, 0x00);
    assert_eq!(dev.memory_pixel(0, 0), Some([0x3e, 0, 0]));
}

#[test]
fn ramrd_over_sixteen_bits_is_a_dummy_then_two_channels_per_strobe() {
    let dev = parallel(16);
    pinit(&dev, COLMOD_16BIT, (0, 1), (0, 0));
    pcmd(&dev, RAMWR);
    store(
        &dev,
        DCX,
        &u16::from_be_bytes(rgb565(0x1f, 0, 0)).to_le_bytes(),
    );
    store(
        &dev,
        DCX,
        &u16::from_be_bytes(rgb565(0, 0x3f, 0x1f)).to_le_bytes(),
    );

    pcmd(&dev, RAMRD);
    assert_eq!(
        load(&dev, DCX, 2, MemAttrs::DEFAULT),
        0x00,
        "the dummy read"
    );
    // A debug read sees the next strobe's value and consumes nothing.
    assert_eq!(load(&dev, DCX, 2, MemAttrs::DEBUG), 0xf800);
    // R1 G1, B1 R2, G2 B2 — channels left-aligned in their byte (§8.2.24).
    // Red is `3Eh` and the second pixel's red `01h`: `EPF = 11` took green's
    // low bit for both (§9.2.1).
    assert_eq!(load(&dev, DCX, 2, MemAttrs::DEFAULT), 0xf800);
    assert_eq!(load(&dev, DCX, 2, MemAttrs::DEBUG), 0x0004);
    assert_eq!(load(&dev, DCX, 2, MemAttrs::DEFAULT), 0x0004);
    assert_eq!(load(&dev, DCX, 2, MemAttrs::DEBUG), 0xfcfc);
    assert_eq!(load(&dev, DCX, 2, MemAttrs::DEFAULT), 0xfcfc);
    // A read with D/CX low is the undriven bus, and takes nothing.
    assert_eq!(load(&dev, 0, 2, MemAttrs::DEFAULT), 0xffff);
}

#[test]
fn a_dcx_bit_is_for_a_parallel_part_and_without_one_there_is_no_region() {
    let mut p = Props::new();
    p.insert("interface", Value::from("i8080-16"));
    let pinned = St77xx::new(&p).expect("an 8080 part on pins needs no dcx-bit");
    assert!(pinned.i8080_region().is_none());
    assert!(pinned.region(I8080_REGION).is_none());
    assert!(pinned.sink("wrx", &[]).is_some());
    assert!(pinned.sink("d15", &[]).is_some());
    p.insert("dcx-bit", Value::from(40u64));
    assert!(St77xx::new(&p).is_err(), "beyond any address line");
    p.insert("dcx-bit", Value::from(17u64));
    p.insert("bus", Value::from("spi0"));
    assert!(St77xx::new(&p).is_err(), "an 8080 part on an SPI bus");

    let spi = build(&[]);
    assert!(spi.i8080_region().is_none());
    assert!(spi.region(I8080_REGION).is_none());
    assert!(
        spi.sink("wrx", &[]).is_none(),
        "an SPI part has no 8080 pins"
    );
    let narrow = build(&[("interface", Value::from("i8080-8"))]);
    assert!(narrow.sink("d7", &[]).is_some());
    assert!(narrow.sink("d8", &[]).is_none(), "eight data lines");
    let mut p = Props::new();
    p.insert("dcx-bit", Value::from(17u64));
    assert!(St77xx::new(&p).is_err(), "dcx-bit on an SPI part");
}

#[test]
fn a_snapshot_resumes_a_half_18_bit_pair_and_a_parallel_pixel_read() {
    let dev = parallel(16);
    pinit(&dev, COLMOD_18BIT, (0, 1), (0, 0));
    pcmd(&dev, RAMWR);
    store(&dev, DCX, &0xfc00u16.to_le_bytes());
    store(&dev, DCX, &0x00fcu16.to_le_bytes());
    let other = parallel(16);
    restore(&other, &saved(&dev));
    // The third strobe of the pair completes the second pixel on both.
    store(&dev, DCX, &0x8004u16.to_le_bytes());
    store(&other, DCX, &0x8004u16.to_le_bytes());
    assert_eq!(saved(&other), saved(&dev));

    pcmd(&dev, RAMRD);
    let _dummy = load(&dev, DCX, 2, MemAttrs::DEFAULT);
    let restored = parallel(16);
    restore(&restored, &saved(&dev));
    assert_eq!(
        load(&restored, DCX, 2, MemAttrs::DEFAULT),
        load(&dev, DCX, 2, MemAttrs::DEFAULT),
        "past the dummy on both: two channels per strobe"
    );
    assert_eq!(saved(&restored), saved(&dev));
}

// ---------------------------------------------------------------------------
// The tearing-effect output (ST7789VW §8.15, §9.1.27, §9.1.35, §9.2.18)
// ---------------------------------------------------------------------------

/// An ST7789 with `te = true`, awake.
fn te_part() -> St77xx {
    let dev = build(&[("te", Value::Bool(true))]);
    cmd(&dev, SLPOUT);
    dev
}

/// Every `TE` edge up to `until`, as `(tick, level)`, stepping the device
/// from event to event the way the scheduler does.
fn edges(dev: &St77xx, until: u64) -> alloc::vec::Vec<(u64, bool)> {
    let mut out = alloc::vec::Vec::new();
    let mut level = dev.te_level();
    loop {
        let at = match Device::next_event_tick(dev) {
            Some(t) if t <= until => t,
            _ => {
                Device::advance_to(dev, until);
                if dev.te_level() != level {
                    out.push((until, dev.te_level()));
                }
                return out;
            }
        };
        assert!(at > Device::current_tick(dev), "an event in the future");
        Device::advance_to(dev, at);
        if dev.te_level() != level {
            level = dev.te_level();
            out.push((at, level));
        }
    }
}

/// The reset timing: `RTNA = 0Fh` is 490 clocks a line, `BPA = FPA = 0Ch`
/// is 24 lines of blanking in a 344-line frame (§9.2.18 note 1).
const LINE: u64 = 250 + 16 * 0x0f;
const PORCH: u64 = 0x0c + 0x0c;
const FRAME: u64 = LINE * (320 + PORCH);

#[test]
fn without_te_the_part_is_not_scheduled_and_has_no_pin() {
    let dev = tft();
    assert!(!dev.is_lazy());
    assert_eq!(Device::next_event_tick(&dev), None);
    let ids = crate::core::wire::WireIdAllocator::new();
    let id = ids.alloc();
    let wire = crate::core::wire::Wire::builder().source(id).build_shared();
    assert!(dev.connect(pin::TE, WireSource::new(wire, id)).is_err());
}

#[test]
fn te_is_an_st7789_thing() {
    let mut p = Props::new();
    p.insert("variant", Value::from("st7735"));
    p.insert("te", Value::Bool(true));
    assert!(St77xx::new(&p).is_err());
}

#[test]
fn te_stays_low_until_teon_and_then_pulses_on_the_next_frame() {
    let dev = te_part();
    assert!(dev.is_lazy());
    // Awake and scanning, with the output off: nothing to schedule.
    assert_eq!(Device::next_event_tick(&dev), None);
    assert!(edges(&dev, 3 * FRAME + 123).is_empty());
    assert!(!dev.te_level());

    // `TEON` part-way through a frame takes effect at its end.
    let now = Device::current_tick(&dev);
    let frame_end = now - now % FRAME + FRAME;
    send(&dev, TEON, &[0x00]);
    assert!(!dev.te_level(), "not mid-frame");
    let seen = edges(&dev, frame_end + 2 * FRAME - 1);
    assert_eq!(
        seen,
        alloc::vec![
            (frame_end, true),
            (frame_end + PORCH * LINE, false),
            (frame_end + FRAME, true),
            (frame_end + FRAME + PORCH * LINE, false),
        ],
        "high for the blanking, low for the 320 lines that follow it"
    );
    // RDDST says so (§9.1.4: TEON is bit 1 of the fourth parameter).
    cmd(&dev, RDDST);
    let st: alloc::vec::Vec<u8> = (0..5).map(|_| dev.read_byte()).collect();
    assert_eq!(st[3] & 0x02, 0x02);
}

#[test]
fn the_period_is_the_datasheet_formula_of_frctrl2_and_porctrl() {
    for (rtna, bpa, fpa) in [
        (0x0fu8, 0x0cu8, 0x0cu8),
        (0x00, 0x0c, 0x0c),
        (0x1f, 0x08, 0x10),
    ] {
        let dev = te_part();
        send(&dev, FRCTRL2, &[rtna]);
        send(&dev, PORCTRL, &[bpa, fpa, 0x00, 0x33, 0x33]);
        send(&dev, TEON, &[0x00]);
        let line = 250 + 16 * u64::from(rtna);
        let porch = u64::from(bpa) + u64::from(fpa);
        let frame = line * (320 + porch);
        // Two frames to let the new timing latch, then four to measure.
        let seen = edges(&dev, 6 * frame + 2 * FRAME);
        let rises: alloc::vec::Vec<u64> = seen.iter().filter(|e| e.1).map(|e| e.0).collect();
        assert!(rises.len() >= 4, "{rtna:#x}: {seen:?}");
        for pair in rises[1..].windows(2) {
            assert_eq!(pair[1] - pair[0], frame, "RTNA {rtna:#x}: one frame apart");
        }
        let widths: alloc::vec::Vec<u64> = seen
            .windows(2)
            .filter(|w| w[0].1 && !w[1].1)
            .map(|w| w[1].0 - w[0].0)
            .collect();
        assert!(widths.iter().skip(1).all(|&w| w == porch * line));
    }
    // And the reset timing is 59.3 Hz at the nominal 10 MHz: the datasheet's
    // "60".
    assert_eq!(10_000_000 / FRAME, 59);
}

#[test]
fn teoff_drops_the_pin_at_once_and_stops_the_pulses() {
    let dev = te_part();
    send(&dev, TEON, &[0x00]);
    let first = edges(&dev, FRAME + 10);
    assert_eq!(first.last(), Some(&(FRAME, true)), "{first:?}");
    assert!(dev.te_level());
    cmd(&dev, TEOFF);
    assert!(!dev.te_level(), "off mid-pulse");
    assert_eq!(Device::next_event_tick(&dev), None);
    assert!(edges(&dev, 5 * FRAME).is_empty());
}

#[test]
fn a_second_teon_changes_nothing_and_sleep_holds_te_low() {
    let dev = te_part();
    send(&dev, TEON, &[0x00]);
    send(&dev, TEON, &[0x01]);
    assert_eq!(dev.registers().tearing, Some(0), "§9.1.27's restriction");
    let _ = edges(&dev, FRAME + 1);
    assert!(dev.te_level());
    cmd(&dev, SLPIN);
    assert!(!dev.te_level());
    assert!(
        edges(&dev, 4 * FRAME).is_empty(),
        "the oscillator is stopped"
    );
    // Out of sleep a frame starts at once, and `TE` is still on.
    let now = Device::current_tick(&dev);
    cmd(&dev, SLPOUT);
    assert!(dev.te_level(), "the new frame opens with its blanking");
    let seen = edges(&dev, now + FRAME + 1);
    assert_eq!(
        seen,
        alloc::vec![(now + PORCH * LINE, false), (now + FRAME, true)]
    );
}

#[test]
fn ste_moves_the_pulse_n_lines_into_the_frame() {
    let dev = te_part();
    send(&dev, STE, &[0x00, 100]);
    assert_eq!(dev.registers().tearing, Some(0), "STE turns the output on");
    let seen = edges(&dev, 2 * FRAME);
    assert_eq!(
        seen,
        alloc::vec![
            (FRAME + 100 * LINE, true),
            (FRAME + (100 + PORCH) * LINE, false),
        ]
    );
}

#[test]
fn the_te_pin_carries_the_level() {
    #[derive(Debug, Default)]
    struct Probe(crate::core::sync::AtomicBool);
    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.store(level.is_high(), Ordering::Relaxed);
        }
    }
    let dev = te_part();
    let ids = crate::core::wire::WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = crate::core::wire::Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    dev.connect(pin::TE, WireSource::new(wire, id))
        .expect("te = true has the pin");
    send(&dev, TEON, &[0x00]);
    Device::advance_to(&dev, FRAME + 1);
    assert!(probe.0.load(Ordering::Relaxed));
    Device::advance_to(&dev, FRAME + PORCH * LINE);
    assert!(!probe.0.load(Ordering::Relaxed));
}

#[test]
fn a_snapshot_mid_pulse_resumes_on_the_same_edges() {
    let dev = te_part();
    send(&dev, FRCTRL2, &[0x05]);
    send(&dev, TEON, &[0x00]);
    let line = 250 + 16 * 5;
    // Inside the second frame's blanking, so the pin is high and the new
    // timing has latched.
    let _ = edges(&dev, FRAME + line * (320 + PORCH) + 3 * line);
    assert!(dev.te_level());
    let bytes = saved(&dev);

    let other = build(&[("te", Value::Bool(true))]);
    restore(&other, &bytes);
    assert_eq!(saved(&other), bytes);
    assert!(other.te_level());
    assert_eq!(Device::current_tick(&other), Device::current_tick(&dev));
    assert_eq!(
        Device::next_event_tick(&other),
        Device::next_event_tick(&dev)
    );
    let until = Device::current_tick(&dev) + 3 * line * (320 + PORCH);
    assert_eq!(edges(&other, until), edges(&dev, until));
    assert_eq!(saved(&other), saved(&dev));
}

// ---------------------------------------------------------------------------
// A clocked part: the older spellings, other domain rates, and snapshots from
// the releases before this scan
// ---------------------------------------------------------------------------

/// Every level `te` was driven to, with the domain tick it was driven at.
#[derive(Debug)]
struct TeLog {
    shared: Arc<Shared>,
    edges: Mutex<alloc::vec::Vec<(u64, Level)>>,
}

impl WireSink for TeLog {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        // Driven after the tick is published and the lock released, so the
        // published tick is the edge's own.
        let at = self.shared.tick.load(Ordering::Relaxed);
        self.edges.lock().push((at, level));
    }
}

impl TeLog {
    /// The ticks `te` rose at.
    fn rises(&self) -> alloc::vec::Vec<u64> {
        self.edges
            .lock()
            .iter()
            .filter(|(_, l)| l.is_high())
            .map(|(t, _)| *t)
            .collect()
    }
}

/// A part as a board with a clock domain and no `te` property has it — what
/// `bind` settles `te` to — with `te` wired to a log.
fn clocked(props: &[(&str, Value)]) -> (St77xx, Arc<TeLog>) {
    let dev = build(props);
    dev.shared.te_enabled.store(true, Ordering::Relaxed);
    let log = Arc::new(TeLog {
        shared: Arc::clone(&dev.shared),
        edges: Mutex::new(alloc::vec::Vec::new()),
    });
    let id = WireId(1);
    let wire = crate::core::wire::Wire::builder()
        .source(id)
        .sink(Arc::clone(&log) as Arc<dyn WireSink>, 0)
        .build_shared();
    dev.connect(pin::TE, WireSource::new(wire, id)).unwrap();
    (dev, log)
}

/// `SLPOUT`, `TEON 00` and `FRCTRL2 rtna`: what a driver sends to get TE.
fn start_te(dev: &St77xx, rtna: u8) {
    cmd(dev, SLPOUT);
    send(dev, TEON, &[0x00]);
    send(dev, FRCTRL2, &[rtna]);
}

#[test]
fn te_rises_sixty_times_a_second_at_frctrl2_0fh() {
    // The default domain is the internal oscillator: a tick is 100 ns.
    let (dev, log) = clocked(&[]);
    start_te(&dev, 0x0f);
    dev.advance_to(OSC_HZ);
    let rises = log.rises();
    assert!(
        (59..=61).contains(&rises.len()),
        "60 ± 1 rises in a virtual second, got {}",
        rises.len()
    );
    assert_eq!(rises[0], FRAME, "TEON is taken at the next frame");
    assert_eq!(dev.te(), Level::from_bool(dev.te_level()), "the alias");
}

#[test]
fn a_reset_stops_the_scan_and_drops_te() {
    let (dev, log) = clocked(&[]);
    start_te(&dev, 0x0f);
    dev.advance_to(FRAME + 1);
    assert_eq!(dev.te(), Level::High);
    cmd(&dev, SWRESET);
    assert_eq!(dev.te(), Level::Low);
    assert_eq!(dev.registers().frame_rate, 0x0f);
    assert_eq!(dev.next_event_tick(), None);
    assert_eq!(log.edges.lock().last().map(|e| e.1), Some(Level::Low));
}

#[test]
fn edges_on_a_fast_domain_land_on_the_exact_ratio_without_drift() {
    // An STM32F427's 168 MHz HCLK: 16.8 ticks per oscillator clock.
    let (dev, log) = clocked(&[("clock-hz", Value::from(168_000_000u64))]);
    start_te(&dev, 0x0f);
    dev.advance_to(10 * 168_000_000);
    let rises = log.rises();
    for (k, &at) in rises.iter().enumerate() {
        let osc = (k as u64 + 1) * FRAME;
        assert_eq!(at, (osc * 168).div_ceil(10), "rise {k}");
    }
    assert!((592..=594).contains(&rises.len()), "{}", rises.len());
    assert_eq!(dev.current_tick(), 10 * 168_000_000);
}

#[test]
fn a_slow_domain_still_sees_every_edge() {
    // 1 kHz: a pulse is about a tick wide, and every edge is still delivered.
    let (dev, log) = clocked(&[("clock-hz", Value::from(1000u64))]);
    start_te(&dev, 0x0f);
    dev.advance_to(1000);
    assert!(
        (58..=60).contains(&log.rises().len()),
        "{}",
        log.rises().len()
    );
    let edges = log.edges.lock().clone();
    for pair in edges.windows(2) {
        assert_ne!(pair[0].1, pair[1].1, "rise and fall alternate");
        assert!(pair[0].0 <= pair[1].0);
    }
    assert_eq!(dev.current_tick(), 1000);
}

#[test]
fn no_clock_means_no_scan_and_no_te() {
    let dev = tft();
    assert!(!dev.is_lazy(), "never registered with the scheduler");
    start_te(&dev, 0x0f);
    assert_eq!(dev.next_event_tick(), None);
    assert_eq!(dev.te(), Level::Low);
    assert_eq!(dev.registers().tearing, Some(0x00), "still recorded");
}

#[test]
fn clock_hz_out_of_range_is_refused() {
    let mut p = Props::new();
    p.insert("clock-hz", Value::from(0u64));
    assert!(St77xx::new(&p).is_err());
}

#[test]
fn an_st7735_discards_what_would_be_an_st7789s_frame_rate() {
    let dev = build(&[("variant", Value::from("st7735"))]);
    send(&dev, FRCTRL2, &[0x1f]);
    send(&dev, PORCTRL, &[1, 2, 3]);
    assert_eq!(dev.registers().frame_rate, 0x0f);
    assert_eq!(dev.registers().porch, Registers::new().porch);
}

/// The size of the v3 tail [`write_scan_tail`] appends.
const V3_TAIL: usize = 1 + 1 + 1 + 1 + 2 + 5 * 8 + 1 + 2 + 1 + 8;

/// `dev`'s current chunk, whole.
fn body(dev: &St77xx) -> alloc::vec::Vec<u8> {
    let bytes = saved(dev);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tft", ST77XX_CLASS.name, STATE_VERSION, &Migrations::new())
        .unwrap();
    let mut r = chunk.reader();
    r.take(r.remaining()).unwrap().to_vec()
}

/// `dev`'s chunk with its v5 tail, `RAMCTRL`'s two bytes, cut off: the v4
/// body.
fn v4_body(dev: &St77xx) -> alloc::vec::Vec<u8> {
    let all = body(dev);
    all[..all.len() - 2].to_vec()
}

/// `dev`'s chunk with its v4 tail cut off: the v3 body.
fn v3_body(dev: &St77xx) -> alloc::vec::Vec<u8> {
    let all = v4_body(dev);
    all[..all.len() - I8080Pins::SAVED_LEN].to_vec()
}

/// `dev`'s chunk with its v3 and v4 tails cut off: the v1 body.
fn v1_body(dev: &St77xx) -> alloc::vec::Vec<u8> {
    let all = v3_body(dev);
    all[..all.len() - V3_TAIL].to_vec()
}

#[test]
fn a_v3_snapshot_loads_with_pins_that_have_seen_nothing() {
    let dev = parallel(8);
    pinit(&dev, COLMOD_16BIT, (0, 1), (0, 0));
    let other = build(&[("interface", Value::from("i8080-8"))]);
    load_old(&other, 3, &v3_body(&dev));
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(other.i8080_pins().driving(), None);
    let fresh = build(&[("interface", Value::from("i8080-8"))]);
    assert_eq!(v4_body(&other)[..], v4_body(&dev)[..], "and it saves as v4");
    assert_eq!(
        v4_body(&other)[v4_body(&other).len() - I8080Pins::SAVED_LEN..],
        v4_body(&fresh)[v4_body(&fresh).len() - I8080Pins::SAVED_LEN..]
    );
}

/// A snapshot holding `body` as a chunk of `version`, loaded into `into`
/// through the class's own migrations.
fn load_old(into: &St77xx, version: u32, body: &[u8]) {
    let mut shape = MachineShape::new();
    shape.add_device("tft", ST77XX_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("tft", ST77XX_CLASS.name, version).unwrap();
        chunk.write_all(body).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let mut table = Migrations::new();
    migrations(&mut table).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tft", ST77XX_CLASS.name, STATE_VERSION, &table)
        .unwrap();
    into.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_v1_snapshot_loads_and_an_awake_part_starts_its_scan() {
    let dev = tft();
    wake(&dev);
    send(&dev, TEON, &[0x00]);
    let (other, _log) = clocked(&[]);
    load_old(&other, 1, &v1_body(&dev));
    assert_eq!(other.registers(), dev.registers());
    // Awake with TEON: a frame starts at the restored tick, blanking first.
    assert_eq!(other.te(), Level::High);
    assert_eq!(other.next_event_tick(), Some(PORCH * LINE));
    let again = build(&[]);
    again.shared.te_enabled.store(true, Ordering::Relaxed);
    restore(&again, &saved(&other));
    assert_eq!(saved(&again), saved(&other), "and it saves as v3");
}

#[test]
fn a_v2_snapshot_keeps_its_rate_its_tick_and_teon() {
    let dev = tft();
    wake(&dev);
    send(&dev, TEON, &[0x00]);
    let mut body = v1_body(&dev);
    // v2's tail: FRCTRL2, PORCTRL's five bytes, the domain tick, then a
    // frame clock (running, anchor, rise, fall, blank) and the level.
    let tick = 5_000_000u64;
    body.write_u8(0x05).unwrap();
    for byte in [0x10, 0x08, 0x00, 0x33, 0x33] {
        body.write_u8(byte).unwrap();
    }
    body.write_u64(tick).unwrap();
    body.write_bool(true).unwrap();
    body.write_u64(1234).unwrap();
    body.write_u64(99_000).unwrap();
    body.write_u64(99_500).unwrap();
    body.write_bool(false).unwrap();
    body.write_bool(false).unwrap();

    let (other, log) = clocked(&[]);
    load_old(&other, 2, &body);
    let regs = other.registers();
    assert_eq!(regs.frame_rate, 0x05);
    assert_eq!(regs.porch, (0x10, 0x08));
    assert_eq!(regs.tearing, Some(0x00));
    assert_eq!(other.current_tick(), tick);
    // The scan restarts at the restored tick with its blanking.
    let line = 250 + 16 * 5;
    assert_eq!(other.te(), Level::High);
    assert_eq!(other.next_event_tick(), Some(tick + 0x18 * line));
    other.advance_to(tick + 2 * line * (320 + 0x18));
    assert_eq!(log.rises().last(), Some(&(tick + 2 * line * (320 + 0x18))));
}

#[test]
fn a_v2_chunk_too_short_for_its_tail_is_refused() {
    let mut shape = MachineShape::new();
    shape.add_device("tft", ST77XX_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("tft", ST77XX_CLASS.name, 2).unwrap();
        chunk.write_all(&[0u8; 8]).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let mut table = Migrations::new();
    migrations(&mut table).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    assert!(
        reader
            .load("tft", ST77XX_CLASS.name, STATE_VERSION, &table)
            .is_err()
    );
}

// ---------------------------------------------------------------------------
// Pinned to the ST7789VW datasheet's own words (module docs, "Checked
// against the datasheet")
// ---------------------------------------------------------------------------

#[test]
fn ste_while_on_runs_the_old_pulse_to_the_end_of_the_frame() {
    // §9.1.35's restriction: "if the tear effect (TE) output is already on,
    // the TE output shall continue to operate as programmed by the previous
    // tearing effect line on or set tear scanline command until the end of
    // the frame".
    let dev = te_part();
    send(&dev, TEON, &[0x00]);
    let _ = edges(&dev, FRAME + 1);
    assert!(dev.te_level(), "TEON's pulse, from the second frame");
    send(&dev, STE, &[0x00, 100]);
    let seen = edges(&dev, 3 * FRAME);
    assert_eq!(
        seen,
        alloc::vec![
            (FRAME + PORCH * LINE, false),
            (2 * FRAME + 100 * LINE, true),
            (2 * FRAME + (100 + PORCH) * LINE, false),
        ]
    );
}

#[test]
fn every_reset_restores_porctrl_frctrl2_and_te_off() {
    // §9.2.3 and §9.2.18: 0Ch/0Ch and 0Fh on power-on, S/W and H/W reset;
    // §9.1.26/§9.1.27: TE off on all three.
    let dev = te_part();
    send(&dev, PORCTRL, &[0x7f, 0x7f]);
    send(&dev, FRCTRL2, &[0x1f]);
    send(&dev, TEON, &[0x01]);
    cmd(&dev, SWRESET);
    let regs = dev.registers();
    assert_eq!(regs.porch, (0x0c, 0x0c));
    assert_eq!(regs.frame_rate, 0x0f);
    assert_eq!(regs.tearing, None);
    // TEOFF when already off has no effect (§9.1.26's restriction).
    cmd(&dev, TEOFF);
    assert_eq!(dev.registers(), regs);
}

#[test]
fn porctrl_keeps_seven_bits_of_bpa_and_fpa() {
    // §9.2.3: BPA[6:0] and FPA[6:0], D7 being 0.
    let dev = te_part();
    send(&dev, PORCTRL, &[0xff, 0x8c]);
    assert_eq!(dev.registers().porch, (0x7f, 0x0c));
}

// ---------------------------------------------------------------------------
// RAMCTRL (ST7789VW §9.2.1)
// ---------------------------------------------------------------------------

/// A red, a green and a blue 5-6-5 pixel after `RAMCTRL = 00h, ramctrl` and
/// `COLMOD = 05h`, each pixel as its two bytes MSB first or, with
/// `lsb_first`, LSB first, one byte a strobe through `cmd_fn`/`arg_fn`.
/// Returns the frame hash.
fn rgb_through(
    dev: &St77xx,
    ramctrl: u8,
    lsb_first: bool,
    cmd_fn: &dyn Fn(&St77xx, u8),
    arg_fn: &dyn Fn(&St77xx, u8),
) -> u64 {
    let send = |c: u8, args: &[u8]| {
        cmd_fn(dev, c);
        for a in args {
            arg_fn(dev, *a);
        }
    };
    send(SLPOUT, &[]);
    send(DISPON, &[]);
    send(RAMCTRL, &[0x00, ramctrl]);
    send(COLMOD, &[0x05]);
    send(CASET, &[0, 0, 0, 2]);
    send(RASET, &[0, 0, 0, 0]);
    send(RAMWR, &[]);
    for (r, g, b) in [(0x1f, 0, 0), (0, 0x3f, 0), (0, 0, 0x1f)] {
        let [hi, lo] = rgb565(r, g, b);
        let (first, second) = if lsb_first { (lo, hi) } else { (hi, lo) };
        arg_fn(dev, first);
        arg_fn(dev, second);
    }
    frame_hash(dev)
}

/// A command byte on the 4-line SPI framing: `D/CX` low.
fn spi_cmd(dev: &St77xx, byte: u8) {
    dev.set_dc(Level::Low);
    exchange(&*dev.spi_slave(), u32::from(byte));
}

/// A parameter byte on the 4-line SPI framing: `D/CX` high.
fn spi_arg(dev: &St77xx, byte: u8) {
    dev.set_dc(Level::High);
    exchange(&*dev.spi_slave(), u32::from(byte));
}

#[test]
fn ramctrl_resets_to_00h_f0h_and_an_st7735_has_none() {
    let dev = tft();
    assert_eq!(dev.registers().ram_control, RAMCTRL_RESET);
    send(&dev, RAMCTRL, &[0x11, 0xc9]);
    assert_eq!(dev.registers().ram_control, (0x11, 0xc9));
    // §9.2.1's default table: `00h/F0h` after a software reset too.
    cmd(&dev, SWRESET);
    assert_eq!(dev.registers().ram_control, RAMCTRL_RESET);
    // `B0h` is not an ST7735 command; its bytes go with the tuning block.
    let small = build(&[("variant", Value::from("st7735"))]);
    send(&small, RAMCTRL, &[0x11, 0xf8]);
    assert_eq!(small.registers().ram_control, RAMCTRL_RESET);
}

#[test]
fn endian_swaps_a_565_pixels_bytes_on_the_eight_bit_bus() {
    // §9.2.1: ENDIAN = 1 is "Little Endian (LSB first)", supported "in 65K
    // 8-bit and 9-bit interface". The Trezor Model T 2.5's set-up (#150).
    let normal = parallel(8);
    let msb = rgb_through(&normal, 0xf0, false, &pcmd, &parg);
    assert_eq!(normal.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    assert_eq!(normal.memory_pixel(1, 0), Some([1, 0x3f, 1]));
    assert_eq!(normal.memory_pixel(2, 0), Some([0, 0, 0x3e]));

    // ENDIAN set, the bytes sent LSB first: the same picture.
    let little = parallel(8);
    let lsb = rgb_through(&little, 0xf0 | RAMCTRL_ENDIAN, true, &pcmd, &parg);
    assert_eq!(little.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    assert_eq!(little.memory_pixel(1, 0), Some([1, 0x3f, 1]));
    assert_eq!(little.memory_pixel(2, 0), Some([0, 0, 0x3e]));
    assert_eq!(lsb, msb);

    // LSB-first bytes with ENDIAN clear: the colours #150 saw. Red's `F8 00`
    // sent as `00 F8` reads as 0x00F8 — green 07h, blue 18h.
    let wrong = parallel(8);
    let swapped = rgb_through(&wrong, 0xf0, true, &pcmd, &parg);
    assert_ne!(swapped, msb);
    assert_eq!(wrong.memory_pixel(0, 0), Some([0x01, 0x07, 0x31]));

    // And MSB-first bytes with ENDIAN set are the same swap the other way.
    let other = parallel(8);
    assert_ne!(
        rgb_through(&other, 0xf0 | RAMCTRL_ENDIAN, false, &pcmd, &parg),
        msb
    );
}

#[test]
fn endian_does_not_reach_the_sixteen_bit_bus_or_spi() {
    // A whole pixel per strobe has no byte order to choose…
    let words = |dev: &St77xx| {
        pinit(dev, 0x05, (0, 1), (0, 0));
        pcmd(dev, RAMWR);
        for (r, g, b) in [(0x1f, 0, 0), (0, 0, 0x1f)] {
            let word = u16::from_be_bytes(rgb565(r, g, b));
            store(dev, DCX, &word.to_le_bytes());
        }
        frame_hash(dev)
    };
    let clear = parallel(16);
    let set = parallel(16);
    psend(&set, RAMCTRL, &[0x00, 0xf0 | RAMCTRL_ENDIAN]);
    assert_eq!(words(&set), words(&clear));
    assert_eq!(set.memory_pixel(0, 0), Some([0x3e, 0, 0]));

    // …and §9.2.1's note names the 8- and 9-bit parallel interfaces only;
    // §8.8.36/§8.8.40's serial interfaces stay MSB first.
    let spi = || build(&[("interface", Value::from("spi4"))]);
    let a = spi();
    let msb = rgb_through(&a, 0xf0, false, &spi_cmd, &spi_arg);
    let b = spi();
    let with_endian = rgb_through(&b, 0xf0 | RAMCTRL_ENDIAN, false, &spi_cmd, &spi_arg);
    assert_eq!(with_endian, msb);
    assert_eq!(b.memory_pixel(0, 0), Some([0x3e, 0, 0]));
    // LSB-first bytes on SPI are wrong whatever ENDIAN says.
    let c = spi();
    assert_ne!(
        rgb_through(&c, 0xf0 | RAMCTRL_ENDIAN, true, &spi_cmd, &spi_arg),
        msb
    );
}

#[test]
fn epf_picks_red_and_blues_sixth_bit() {
    // §9.2.1's 65K figure, on R = 10001b, G = 000001b, B = 10000b.
    let cases: [([u8; 2], u8, [u8; 3]); 6] = [
        (rgb565(0x11, 0x01, 0x10), 0b00, [0x22, 0x01, 0x20]), // a zero
        (rgb565(0x11, 0x01, 0x10), 0b01, [0x23, 0x01, 0x21]), // a one
        (rgb565(0x11, 0x01, 0x10), 0b10, [0x23, 0x01, 0x21]), // own MSB
        (rgb565(0x11, 0x01, 0x10), 0b11, [0x23, 0x01, 0x21]), // green's LSB
        // Where the last two part: MSBs set, green's LSB clear.
        (rgb565(0x10, 0x02, 0x10), 0b10, [0x21, 0x02, 0x21]),
        (rgb565(0x10, 0x02, 0x10), 0b11, [0x20, 0x02, 0x20]),
    ];
    for (pixel, epf, want) in cases {
        let dev = tft();
        wake(&dev);
        send(&dev, RAMCTRL, &[0x00, 0xc0 | (epf << RAMCTRL_EPF_SHIFT)]);
        send(&dev, COLMOD, &[COLMOD_16BIT]);
        window(&dev, (0, 0), (0, 0));
        send(&dev, RAMWR, &pixel);
        assert_eq!(dev.memory_pixel(0, 0), Some(want), "EPF = {epf:02b}");
    }
}

#[test]
fn mdt_picks_the_18_bit_transfer_on_the_sixteen_bit_bus() {
    // The same two pixels, (3Fh, 15h, 2Ah) and (01h, 3Eh, 20h), in each of
    // §8.8.11–§8.8.14's layouts.
    let want = [[0x3f, 0x15, 0x2a], [0x01, 0x3e, 0x20]];
    let cases: [(u8, &[u16]); 4] = [
        // MDT 00: R1 G1, B1 R2, G2 B2, each in its byte's top six bits.
        (0, &[0xfc54, 0xa804, 0xf880]),
        // MDT 01: R G, then B — two strobes a pixel.
        (1, &[0xfc54, 0xa800, 0x04f8, 0x8000]),
        // MDT 10: R G B[5:2] across D15..0, then B[1:0] on D15..14.
        (2, &[0xfd5a, 0x8000, 0x07e8, 0x0000]),
        // MDT 11: R[5:4] on D1..0, then R[3:0] G B.
        (3, &[0x0003, 0xf56a, 0x0000, 0x1fa0]),
    ];
    for (mdt, strobes) in cases {
        let dev = parallel(16);
        psend(&dev, RAMCTRL, &[0x00, 0xf0 | mdt]);
        pinit(&dev, COLMOD_18BIT, (0, 1), (0, 0));
        pcmd(&dev, RAMWR);
        for w in strobes {
            store(&dev, DCX, &w.to_le_bytes());
        }
        assert_eq!(dev.memory_pixel(0, 0), Some(want[0]), "MDT = {mdt:02b}");
        assert_eq!(dev.memory_pixel(1, 0), Some(want[1]), "MDT = {mdt:02b}");
    }
    // The eight-bit bus has no MDT: three bytes a pixel whatever it says.
    let dev = parallel(8);
    psend(&dev, RAMCTRL, &[0x00, 0xf1]);
    pinit(&dev, COLMOD_18BIT, (0, 0), (0, 0));
    psend(&dev, RAMWR, &[0xfc, 0x54, 0xa8]);
    assert_eq!(dev.memory_pixel(0, 0), Some(want[0]));
}

#[test]
fn a_snapshot_between_mdt_strobes_resumes_the_pixel() {
    let dev = parallel(16);
    psend(&dev, RAMCTRL, &[0x00, 0xf2]);
    pinit(&dev, COLMOD_18BIT, (0, 0), (0, 0));
    pcmd(&dev, RAMWR);
    store(&dev, DCX, &0xfd5au16.to_le_bytes());
    let other = parallel(16);
    restore(&other, &saved(&dev));
    assert_eq!(other.registers(), dev.registers());
    store(&other, DCX, &0x8000u16.to_le_bytes());
    assert_eq!(other.memory_pixel(0, 0), Some([0x3f, 0x15, 0x2a]));
}

#[test]
fn a_v4_snapshot_loads_with_ramctrl_at_its_reset_value() {
    let dev = parallel(8);
    pinit(&dev, COLMOD_16BIT, (0, 1), (0, 0));
    let other = build(&[("interface", Value::from("i8080-8"))]);
    send(&other, RAMCTRL, &[0x11, 0xf8]);
    load_old(&other, 4, &v4_body(&dev));
    assert_eq!(other.registers(), dev.registers());
    assert_eq!(other.registers().ram_control, RAMCTRL_RESET);
    assert_eq!(body(&other), body(&dev), "and it saves as v5");
}
