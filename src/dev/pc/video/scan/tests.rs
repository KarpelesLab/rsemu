use alloc::sync::Arc;

use super::super::vga::{
    EXT_BASE, EXT_BPP, EXT_CONTROL, EXT_CONTROL_LINEAR, EXT_HEIGHT, EXT_KEY, EXT_PITCH, EXT_WIDTH,
};
use super::*;
use crate::core::space::{MemAttrs, MemOps};
use crate::dev::pc::video::{Video, VramWindow, test_port};
use crate::host::display::{PixelFormat, Scanout};

/// A VGA with four planes and nothing more.
fn device() -> Video {
    Video::vga(PLANAR_LEN, 0)
}

fn port_write(video: &Video, offset: u64, value: u8) {
    test_port(video)
        .write(offset, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

fn seq(video: &Video, index: u8, value: u8) {
    port_write(video, 0x4, index);
    port_write(video, 0x5, value);
}

fn gc(video: &Video, index: u8, value: u8) {
    port_write(video, 0xe, index);
    port_write(video, 0xf, value);
}

fn crtc(video: &Video, index: u8, value: u8) {
    let port = crate::dev::pc::video::test_crtc_port(video);
    port.write(0, &[index], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
    port.write(1, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// One attribute controller register, through the flip-flop at 0x3c0, and
/// the palette address source set again afterwards so the screen comes
/// back on.
fn attr(video: &Video, index: u8, value: u8) {
    // A read of the status register puts the flip-flop back in its index
    // state, which is how a guest resynchronises it and how this helper
    // knows the write below is an index.
    let mut byte = [0u8; 1];
    crate::dev::pc::video::test_status_port(video)
        .read(0, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    port_write(video, 0x0, index);
    port_write(video, 0x0, value);
    port_write(video, 0x0, 0x20);
}

fn poke(video: &Video, offset: u64, value: u8) {
    VramWindow {
        shared: Arc::clone(&video.shared),
    }
    .write(offset, &[value], MemAttrs::DEFAULT)
    .expect("a byte write is legal");
}

/// A read through the window, which is also how a guest loads the latches
/// before a masked write — without it the bits outside the bit mask come
/// from whatever the latches last held.
fn peek(video: &Video, offset: u64) -> u8 {
    let mut byte = [0u8; 1];
    VramWindow {
        shared: Arc::clone(&video.shared),
    }
    .read(offset, &mut byte, MemAttrs::DEFAULT)
    .expect("a byte read is legal");
    byte[0]
}

fn captured(video: &Video) -> Surface {
    let scanout = video.scanout();
    let mut surface = Surface::for_scanout(&scanout);
    scanout.capture(&mut surface);
    surface
}

/// The DAC entry a colour index reaches, as the host sees it.
fn rgb(video: &Video, index: u8) -> [u8; 3] {
    let state = video.shared.state.lock();
    let entry = state.vga.dac[usize::from(index)];
    [expand6(entry[0]), expand6(entry[1]), expand6(entry[2])]
}

/// A small planar mode whose numbers come from the registers and nowhere
/// else: 80 dots by 8 lines, ten bytes to a line.
fn tiny_planar(video: &Video) {
    crtc(video, 0x11, 0x00); // unprotect 00h-07h
    crtc(video, 0x00, 20); // horizontal total: 25 character clocks
    crtc(video, 0x01, 9); // ten displayed: 80 dots
    crtc(video, 0x06, 8); // vertical total: ten lines
    crtc(video, 0x07, 0x00);
    crtc(video, 0x09, 0x00); // one scan line a row, no doubling
    crtc(video, 0x12, 7); // eight displayed lines
    crtc(video, 0x13, 5); // ten bytes a line
    crtc(video, 0x14, 0x00); // byte mode
    crtc(video, 0x17, 0xe3);
    crtc(video, 0x18, 0xff);
    seq(video, 1, 0x01); // eight dots a character clock
    seq(video, 2, 0x0f);
    seq(video, 4, 0x06); // no odd/even, no chain 4
    gc(video, 5, 0x00); // write mode 0, planar shift
    gc(video, 6, 0x05); // graphics, the 64 KiB map at A0000
    for i in 0..16 {
        attr(video, i, i);
    }
    attr(video, 0x10, 0x01); // graphics
    attr(video, 0x12, 0x0f);
    attr(video, 0x13, 0x00);
}

#[test]
fn the_vga_models_text_page_is_the_picture_the_6845_model_draws() {
    // The text console is what every existing pc-at test looks at, so the
    // VGA model has to draw it identically: same glyphs, same colours,
    // same 720x400, same cursor.
    let old = Video::default_device();
    let text = b"rsemu 0.1 -- PC video";
    for (i, byte) in text.iter().enumerate() {
        old.vram().write_u8(i as u64 * 2, *byte).unwrap();
        old.vram().write_u8(i as u64 * 2 + 1, 0x0f).unwrap();
    }
    for (i, byte) in [0xc9u8, 0xcd, 0xcd, 0xbb].iter().enumerate() {
        old.vram().write_u8((80 + i as u64) * 2, *byte).unwrap();
        old.vram().write_u8((80 + i as u64) * 2 + 1, 0x1e).unwrap();
    }

    let new = device();
    for (i, byte) in text.iter().enumerate() {
        poke(&new, 0x18000 + i as u64 * 2, *byte);
        poke(&new, 0x18001 + i as u64 * 2, 0x0f);
    }
    for (i, byte) in [0xc9u8, 0xcd, 0xcd, 0xbb].iter().enumerate() {
        poke(&new, 0x18000 + (80 + i as u64) * 2, *byte);
        poke(&new, 0x18001 + (80 + i as u64) * 2, 0x1e);
    }

    let before = captured(&old);
    let after = captured(&new);
    assert_eq!((after.width(), after.height()), (720, 400));
    assert_eq!(
        after.hash(),
        before.hash(),
        "the VGA model's text mode is not bit for bit the 6845 model's"
    );
}

#[test]
fn a_planar_mode_draws_four_bit_pixels_from_four_planes() {
    let video = device();
    tiny_planar(&video);
    // Write mode 2 unpacks a colour into the planes; the bit mask picks
    // which pixel of the byte it lands in.
    gc(&video, 5, 0x02);
    gc(&video, 8, 0x80);
    let _ = peek(&video, 0);
    poke(&video, 0, 0x09); // pixel 0 of line 0: colour 9
    gc(&video, 8, 0x01);
    let _ = peek(&video, 0); // the latches hold what pixel 0 just became
    poke(&video, 0, 0x04); // pixel 7: colour 4
    gc(&video, 8, 0xff);
    poke(&video, 10, 0x0f); // the whole first byte of line 1: colour 15

    let surface = captured(&video);
    assert_eq!(
        (surface.width(), surface.height()),
        (80, 8),
        "the geometry is the registers': ten character clocks of eight dots \
             by eight scan lines"
    );
    assert_eq!(surface.get(0, 0), Some(rgb(&video, 9)));
    assert_eq!(surface.get(1, 0), Some(rgb(&video, 0)));
    assert_eq!(surface.get(7, 0), Some(rgb(&video, 4)));
    for x in 0..8 {
        assert_eq!(surface.get(x, 1), Some(rgb(&video, 15)), "line 1, dot {x}");
    }
    assert_eq!(surface.get(8, 1), Some(rgb(&video, 0)));

    // The colour plane enable masks a plane out of the pixel, which is
    // what a mode 0Dh-style two-plane mode uses it for.
    attr(&video, 0x12, 0x07);
    let masked = captured(&video);
    assert_eq!(masked.get(0, 0), Some(rgb(&video, 1)), "plane 3 is ignored");
}

#[test]
fn the_offset_register_and_the_start_address_move_the_picture() {
    let video = device();
    tiny_planar(&video);
    gc(&video, 5, 0x02);
    gc(&video, 8, 0xff);
    // One byte of colour 15 at the start of each of the first three lines.
    for line in 0..3u64 {
        poke(&video, line * 10, 0x0f);
    }
    let surface = captured(&video);
    for line in 0..3 {
        assert_eq!(surface.get(0, line), Some(rgb(&video, 15)));
    }
    // Start one line in and the picture scrolls up by exactly the offset.
    crtc(&video, 0x0c, 0);
    crtc(&video, 0x0d, 10);
    let scrolled = captured(&video);
    assert_eq!(scrolled.get(0, 0), Some(rgb(&video, 15)));
    assert_eq!(scrolled.get(0, 2), Some(rgb(&video, 0)), "line 3 was blank");
}

#[test]
fn the_line_compare_splits_the_screen_at_the_scan_line_it_names() {
    let video = device();
    tiny_planar(&video);
    gc(&video, 5, 0x02);
    gc(&video, 8, 0xff);
    poke(&video, 0, 0x0f); // colour 15 on the first line of memory
    poke(&video, 40, 0x09); // colour 9 on the fifth
    crtc(&video, 0x0c, 0);
    crtc(&video, 0x0d, 40); // start four lines in: the picture begins at 9
    crtc(&video, 0x18, 4); // and the split at line 4 goes back to 0
    let surface = captured(&video);
    assert_eq!(surface.get(0, 0), Some(rgb(&video, 9)));
    assert_eq!(
        surface.get(0, 4),
        Some(rgb(&video, 15)),
        "the bottom half starts at address 0 again"
    );
}

#[test]
fn horizontal_panning_shifts_the_line_left_by_whole_dots() {
    let video = device();
    tiny_planar(&video);
    gc(&video, 5, 0x02);
    gc(&video, 8, 0x80);
    poke(&video, 0, 0x0f); // one lit pixel at dot 0
    assert_eq!(captured(&video).get(0, 0), Some(rgb(&video, 15)));
    attr(&video, 0x13, 3);
    let panned = captured(&video);
    assert_eq!(panned.get(0, 0), Some(rgb(&video, 0)));
    assert_eq!(
        panned.get(80 - 3, 0),
        Some(rgb(&video, 0)),
        "and the line has shifted three dots left"
    );
}

#[test]
fn a_chained_256_colour_mode_is_four_pixels_a_character_clock() {
    let video = device();
    tiny_planar(&video);
    // What a 256-colour mode adds to the planar one: chain 4, double-word
    // addresses, the 256-colour shift and the attribute controller's
    // 8-bit sampling, which makes every pixel two dots wide.
    seq(&video, 4, 0x0e);
    crtc(&video, 0x14, 0x40);
    gc(&video, 5, 0x40);
    attr(&video, 0x10, 0x41);
    for (i, colour) in [0x20u8, 0x21, 0x22, 0x23, 0x24].iter().enumerate() {
        poke(&video, i as u64, *colour);
    }
    let surface = captured(&video);
    assert_eq!((surface.width(), surface.height()), (80, 8));
    for (i, colour) in [0x20u8, 0x21, 0x22, 0x23, 0x24].iter().enumerate() {
        let x = i as u32 * 2;
        assert_eq!(surface.get(x, 0), Some(rgb(&video, *colour)), "pixel {i}");
        assert_eq!(
            surface.get(x + 1, 0),
            Some(rgb(&video, *colour)),
            "pixel {i} is two dots wide"
        );
    }
}

#[test]
fn an_unchained_256_colour_mode_reads_one_pixel_from_each_plane() {
    let video = device();
    tiny_planar(&video);
    // Mode X: the same shift arrangement with chain 4 off and byte
    // addresses, so one plane offset carries four pixels and the map mask
    // picks which of them a write reaches.
    gc(&video, 5, 0x40);
    attr(&video, 0x10, 0x41);
    seq(&video, 2, 0x04); // plane 2 only: pixel 2 of the group
    poke(&video, 0, 0x36);
    seq(&video, 2, 0x01);
    poke(&video, 0, 0x12);
    let surface = captured(&video);
    assert_eq!(surface.get(0, 0), Some(rgb(&video, 0x12)), "plane 0");
    assert_eq!(surface.get(2, 0), Some(rgb(&video, 0x00)), "plane 1");
    assert_eq!(surface.get(4, 0), Some(rgb(&video, 0x36)), "plane 2");
}

#[test]
fn scan_doubling_and_the_maximum_scan_line_repeat_a_line() {
    let video = device();
    tiny_planar(&video);
    gc(&video, 5, 0x02);
    gc(&video, 8, 0xff);
    poke(&video, 0, 0x0f);
    poke(&video, 10, 0x09);
    // Two scan lines a row (09h bits 4-0), so each memory line is drawn
    // twice and eight displayed lines show four of them.
    crtc(&video, 0x09, 0x01);
    let surface = captured(&video);
    assert_eq!(surface.get(0, 0), Some(rgb(&video, 15)));
    assert_eq!(surface.get(0, 1), Some(rgb(&video, 15)));
    assert_eq!(surface.get(0, 2), Some(rgb(&video, 9)));
    assert_eq!(surface.get(0, 3), Some(rgb(&video, 9)));

    // The scan-doubling bit does the same thing by halving the row scan
    // counter's clock instead.
    crtc(&video, 0x09, 0x80);
    let doubled = captured(&video);
    assert_eq!(doubled.get(0, 1), Some(rgb(&video, 15)));
    assert_eq!(doubled.get(0, 2), Some(rgb(&video, 9)));
}

#[test]
fn the_linear_mode_reads_video_memory_as_packed_pixels() {
    let video = Video::vga(PLANAR_LEN, 0);
    let ext = |index: u8, value: u8| seq(&video, EXT_BASE + index, value);
    seq(&video, EXT_BASE, EXT_KEY);
    ext(EXT_WIDTH as u8, 4);
    ext(EXT_WIDTH as u8 + 1, 0);
    ext(EXT_HEIGHT as u8, 2);
    ext(EXT_HEIGHT as u8 + 1, 0);
    ext(EXT_BPP as u8, 32);
    ext(EXT_PITCH as u8, 16);
    ext(EXT_PITCH as u8 + 1, 0);
    ext(EXT_CONTROL as u8, EXT_CONTROL_LINEAR);

    // Blue, green, red, pad — the order a little-endian 0x00RRGGBB word
    // sits in memory in.
    for (i, byte) in [0x10u8, 0x20, 0x30, 0x00].iter().enumerate() {
        video.vram().write_u8(i as u64, *byte).unwrap();
    }
    // The second line, through the pitch.
    for (i, byte) in [0x01u8, 0x02, 0x03, 0x00].iter().enumerate() {
        video.vram().write_u8(16 + i as u64, *byte).unwrap();
    }
    let surface = captured(&video);
    assert_eq!((surface.width(), surface.height()), (4, 2));
    assert_eq!(surface.get(0, 0), Some([0x30, 0x20, 0x10]));
    assert_eq!(surface.get(0, 1), Some([0x03, 0x02, 0x01]));
    assert_eq!(surface.get(1, 0), Some([0, 0, 0]));

    // Eight bits a pixel is an index into the DAC, which is what makes the
    // VBE palette calls the VGA's own DAC ports.
    ext(EXT_BPP as u8, 8);
    ext(EXT_PITCH as u8, 4);
    video.vram().write_u8(0, 0x09).unwrap();
    assert_eq!(captured(&video).get(0, 0), Some(rgb(&video, 0x09)));

    // 5:6:5 sits in two bytes, low byte first.
    ext(EXT_BPP as u8, 16);
    ext(EXT_PITCH as u8, 8);
    video.vram().write_u8(0, 0x00).unwrap();
    video.vram().write_u8(1, 0xf8).unwrap();
    assert_eq!(captured(&video).get(0, 0), Some([0xff, 0x00, 0x00]));
}

#[test]
fn a_linear_geometry_larger_than_any_screen_is_refused_rather_than_allocated() {
    let video = Video::vga(PLANAR_LEN, 0);
    seq(&video, EXT_BASE, EXT_KEY);
    seq(&video, EXT_BASE + EXT_WIDTH as u8, 0xff);
    seq(&video, EXT_BASE + EXT_WIDTH as u8 + 1, 0xff);
    seq(&video, EXT_BASE + EXT_HEIGHT as u8, 0xff);
    seq(&video, EXT_BASE + EXT_HEIGHT as u8 + 1, 0xff);
    seq(&video, EXT_BASE + EXT_BPP as u8, 32);
    seq(&video, EXT_BASE + EXT_CONTROL as u8, EXT_CONTROL_LINEAR);
    let info = video.scanout().info();
    assert_eq!((info.width, info.height), (0, 0));
    assert_eq!(info.preferred_format, PixelFormat::RGBA8888);
}
