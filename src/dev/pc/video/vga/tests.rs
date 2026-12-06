use alloc::sync::Arc;

use super::*;
use crate::core::space::{MemAttrs, MemOps};
use crate::dev::pc::video::{Video, VramWindow, test_port};

/// A VGA with the smallest memory it can have: the four planes.
fn device() -> Video {
    Video::vga(PLANAR_LEN, 0)
}

fn window(video: &Video) -> VramWindow {
    VramWindow {
        shared: Arc::clone(&video.shared),
    }
}

/// Write one byte of the register file at 0x3c0-0x3cf.
fn port_write(video: &Video, offset: u64, value: u8) {
    test_port(video)
        .write(offset, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// Write one sequencer register, through the ports a guest uses.
fn seq(video: &Video, index: u8, value: u8) {
    port_write(video, 0x4, index);
    port_write(video, 0x5, value);
}

/// Write one graphics controller register.
fn gc(video: &Video, index: u8, value: u8) {
    port_write(video, 0xe, index);
    port_write(video, 0xf, value);
}

/// Write one byte through the A0000 window, as a processor does.
fn poke(video: &Video, offset: u64, value: u8) {
    window(video)
        .write(offset, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// Read one byte through the window.
fn peek(video: &Video, offset: u64) -> u8 {
    let mut byte = [0u8; 1];
    window(video)
        .read(offset, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

/// Read one byte the way a debugger does.
fn peek_debug(video: &Video, offset: u64) -> u8 {
    let mut byte = [0u8; 1];
    window(video)
        .read(offset, &mut byte, MemAttrs::DEBUG)
        .expect("a byte read is legal");
    byte[0]
}

/// Byte `offset` of plane `which`, straight out of memory.
fn plane(video: &Video, which: usize, offset: u64) -> u8 {
    video
        .vram()
        .read_u8(offset * 4 + which as u64)
        .expect("inside video memory")
}

/// The four bytes at `offset`.
fn planes_at(video: &Video, offset: u64) -> [u8; 4] {
    [
        plane(video, 0, offset),
        plane(video, 1, offset),
        plane(video, 2, offset),
        plane(video, 3, offset),
    ]
}

/// Put `bytes` into the four planes at `offset` without going through the
/// pipeline, so a test can set up what a read or a logical operation is
/// about to see.
fn put_planes(video: &Video, offset: u64, bytes: [u8; 4]) {
    for (p, byte) in bytes.iter().enumerate() {
        video
            .vram()
            .write_u8(offset * 4 + p as u64, *byte)
            .expect("inside video memory");
    }
}

/// The addressing a 16-colour graphics mode sets up: the 64 KiB map at
/// A0000, no odd/even, no chain 4, every plane writable.
fn planar_mode(video: &Video) {
    seq(video, 4, 0x06);
    seq(video, 2, 0x0f);
    gc(video, 6, 0x05);
    gc(video, 5, 0x00);
}

#[test]
fn the_map_mask_decides_which_planes_a_write_reaches() {
    let video = device();
    planar_mode(&video);
    seq(&video, 2, 0b0101);
    poke(&video, 0, 0xff);
    assert_eq!(
        planes_at(&video, 0),
        [0xff, 0x00, 0xff, 0x00],
        "planes 0 and 2 only"
    );
}

#[test]
fn write_mode_0_rotates_the_data_and_honours_set_reset() {
    let video = device();
    planar_mode(&video);
    // Rotate right by four: 0x12 becomes 0x21.
    gc(&video, 3, 0x04);
    poke(&video, 0, 0x12);
    assert_eq!(plane(&video, 0, 0), 0x21);
    gc(&video, 3, 0x00);

    // Set/reset supplies planes 0 and 1 while the host byte supplies 2 and
    // 3: "a 1 bit in the Enable Set/Reset field will cause the
    // corresponding bit plane to be replaced by the bit value in the
    // corresponding Set/Reset field location, replicated 8 times".
    gc(&video, 0, 0b0001);
    gc(&video, 1, 0b0011);
    poke(&video, 1, 0x5a);
    assert_eq!(plane(&video, 0, 1), 0xff, "set/reset bit 0 is set");
    assert_eq!(plane(&video, 1, 1), 0x00, "set/reset bit 1 is clear");
    assert_eq!(plane(&video, 2, 1), 0x5a, "the host byte");
    assert_eq!(plane(&video, 3, 1), 0x5a);
}

#[test]
fn the_logical_operation_combines_the_data_with_the_latches() {
    for (function, expect) in [(0u8, 0x0f), (1, 0x0c), (2, 0xff), (3, 0xf3)] {
        let video = device();
        planar_mode(&video);
        put_planes(&video, 0, [0xfc; 4]);
        // A read loads the latches; the write below combines with them.
        let _ = peek(&video, 0);
        gc(&video, 3, function << 3);
        poke(&video, 0, 0x0f);
        assert_eq!(
            plane(&video, 0, 0),
            expect,
            "function {function}: 0x0f against a latched 0xfc"
        );
    }
}

#[test]
fn the_bit_mask_selects_between_the_result_and_the_latch() {
    let video = device();
    planar_mode(&video);
    put_planes(&video, 0, [0xaa; 4]);
    let _ = peek(&video, 0);
    gc(&video, 8, 0x0f);
    poke(&video, 0, 0xff);
    assert_eq!(
        plane(&video, 0, 0),
        0xaf,
        "the low nibble from the write, the high one from the latch"
    );
}

#[test]
fn write_mode_1_copies_the_latches_and_ignores_the_host_byte() {
    let video = device();
    planar_mode(&video);
    put_planes(&video, 0, [0x11, 0x22, 0x33, 0x44]);
    let _ = peek(&video, 0);
    gc(&video, 5, 0x01);
    // A bit mask and a set/reset that write mode 1 must ignore.
    gc(&video, 8, 0x0f);
    gc(&video, 0, 0x0f);
    gc(&video, 1, 0x0f);
    poke(&video, 8, 0x00);
    assert_eq!(planes_at(&video, 8), [0x11, 0x22, 0x33, 0x44]);
}

#[test]
fn write_mode_2_unpacks_a_pixel_value_across_the_planes() {
    let video = device();
    planar_mode(&video);
    gc(&video, 5, 0x02);
    gc(&video, 8, 0x80);
    // Colour 9 is planes 0 and 3; the bit mask leaves the rest of the byte
    // as the latch, which is zero here.
    poke(&video, 4, 0x09);
    assert_eq!(
        planes_at(&video, 4),
        [0x80, 0x00, 0x00, 0x80],
        "one pixel of colour 9"
    );
}

#[test]
fn write_mode_3_ands_the_host_byte_into_the_bit_mask() {
    let video = device();
    planar_mode(&video);
    put_planes(&video, 0, [0xff; 4]);
    let _ = peek(&video, 0);
    gc(&video, 5, 0x03);
    gc(&video, 0, 0b0010);
    gc(&video, 8, 0xf0);
    // The rotated host byte AND the bit mask is the effective mask: 0x30.
    poke(&video, 0, 0x3c);
    assert_eq!(
        plane(&video, 0, 0),
        0xcf,
        "plane 0's set/reset bit is clear"
    );
    assert_eq!(plane(&video, 1, 0), 0xff, "and plane 1's is set");
    // Write mode 3 expands set/reset whatever the enable register says
    // (FreeVGA: "as if the Enable Set/Reset field were set to 1111b").
    assert_eq!(plane(&video, 2, 0), 0xcf);
}

#[test]
fn a_read_loads_the_latches_and_a_debug_read_does_not() {
    let video = device();
    planar_mode(&video);
    put_planes(&video, 2, [0xde, 0xad, 0xbe, 0xef]);
    assert_eq!(peek_debug(&video, 2), 0xde, "read map select 0");
    assert_eq!(
        video.shared.state.lock().latch,
        [0, 0, 0, 0],
        "a debugger's read must not change what the guest's next write combines with"
    );
    assert_eq!(peek(&video, 2), 0xde);
    assert_eq!(video.shared.state.lock().latch, [0xde, 0xad, 0xbe, 0xef]);
}

#[test]
fn read_map_select_picks_the_plane_a_read_mode_0_read_returns() {
    let video = device();
    planar_mode(&video);
    put_planes(&video, 3, [0x10, 0x20, 0x30, 0x40]);
    for (select, expect) in [(0u8, 0x10), (1, 0x20), (2, 0x30), (3, 0x40)] {
        gc(&video, 4, select);
        assert_eq!(peek(&video, 3), expect);
    }
}

#[test]
fn read_mode_1_compares_the_planes_the_colour_dont_care_names() {
    let video = device();
    planar_mode(&video);
    // Pixels 0-3 are colour 5, pixels 4-7 are colour 1.
    put_planes(&video, 0, [0xff, 0x00, 0xf0, 0x00]);
    gc(&video, 5, 0x08);
    gc(&video, 2, 0x05);
    gc(&video, 7, 0x0f);
    assert_eq!(peek(&video, 0), 0xf0, "only the first four pixels are 5");
    gc(&video, 2, 0x01);
    assert_eq!(peek(&video, 0), 0x0f, "and the last four are 1");
    // Ignore plane 2 and both halves match the reference colour 1.
    gc(&video, 7, 0x0b);
    assert_eq!(peek(&video, 0), 0xff);
}

#[test]
fn odd_even_addressing_splits_a_text_page_between_two_planes() {
    let video = device();
    // The state the adapter comes up in: the B8000 map, chained odd/even,
    // planes 0 and 1 writable.
    poke(&video, 0x18000, b'A');
    poke(&video, 0x18001, 0x1f);
    assert_eq!(plane(&video, 0, 0), b'A', "the code in plane 0");
    assert_eq!(plane(&video, 1, 0), 0x1f, "the attribute in plane 1");
    assert_eq!(plane(&video, 0, 1), 0x00, "and nothing at the odd offset");

    // And a read comes back the same way round, because the graphics
    // controller's odd/even read bit is set too.
    assert_eq!(peek(&video, 0x18000), b'A');
    assert_eq!(peek(&video, 0x18001), 0x1f);

    // The map mask cannot reach planes 1 and 3 through an even address.
    seq(&video, 2, 0x0f);
    poke(&video, 0x18002, 0x55);
    assert_eq!(plane(&video, 2, 2), 0x55, "even addresses reach 0 and 2");
    assert_eq!(plane(&video, 1, 2), 0x00);
    assert_eq!(plane(&video, 3, 2), 0x00);
}

#[test]
fn chain_4_puts_four_consecutive_bytes_in_four_planes() {
    let video = device();
    // What mode 13h sets: chain 4, the 64 KiB map at A0000.
    seq(&video, 4, 0x0e);
    seq(&video, 2, 0x0f);
    gc(&video, 6, 0x05);
    gc(&video, 5, 0x40);
    for (i, byte) in [0x10u8, 0x11, 0x12, 0x13, 0x14].iter().enumerate() {
        poke(&video, i as u64, *byte);
    }
    assert_eq!(
        planes_at(&video, 0),
        [0x10, 0x11, 0x12, 0x13],
        "the first four bytes, one a plane, at plane offset 0"
    );
    assert_eq!(plane(&video, 0, 4), 0x14, "and the fifth at offset 4");
    assert_eq!(
        plane(&video, 0, 1),
        0x00,
        "offsets 1-3 of a plane are unused, which is why mode 13h reaches \
             a quarter of the memory"
    );
    // A read takes the same route.
    for (i, byte) in [0x10u8, 0x11, 0x12, 0x13, 0x14].iter().enumerate() {
        assert_eq!(peek(&video, i as u64), *byte);
    }
}

#[test]
fn the_memory_map_select_decides_which_addresses_are_decoded() {
    for (select, inside, outside) in [
        (0x00u8, 0x00000u64, None),
        (0x04, 0x00000, Some(0x10000)),
        (0x08, 0x10000, Some(0x00000)),
        (0x0c, 0x18000, Some(0x10000)),
    ] {
        let video = device();
        planar_mode(&video);
        gc(&video, 6, select | 0x01);
        poke(&video, inside, 0x5a);
        assert_eq!(peek(&video, inside), 0x5a, "map select {select:#04x}");
        if let Some(outside) = outside {
            poke(&video, outside, 0xa5);
            assert_eq!(
                peek(&video, outside),
                0xff,
                "map select {select:#04x} does not decode {outside:#07x}"
            );
        }
    }
}

#[test]
fn a_128k_map_takes_its_odd_even_address_bit_from_bit_16() {
    let video = device();
    // Chained odd/even over the whole 128 KiB window: the second 64 KiB is
    // the other half of each plane, which is what the map is for.
    gc(&video, 6, 0x03);
    poke(&video, 0x00000, b'a');
    poke(&video, 0x10000, b'b');
    assert_eq!(plane(&video, 0, 0), b'a');
    assert_eq!(plane(&video, 0, 1), b'b');
}

#[test]
fn display_memory_does_not_answer_while_ram_enable_is_clear() {
    let video = device();
    planar_mode(&video);
    poke(&video, 0, 0x5a);
    // Miscellaneous output bit 1 is the RAM enable (FreeVGA, *Miscellaneous
    // Output Register*).
    port_write(&video, 0x2, MODE3_MISC & !0x02);
    assert_eq!(peek(&video, 0), 0xff);
    poke(&video, 0, 0xa5);
    assert_eq!(plane(&video, 0, 0), 0x5a, "and the write was ignored");
}

#[test]
fn the_extension_registers_are_locked_until_the_key_is_written() {
    let video = device();
    seq(&video, EXT_BASE + EXT_CONTROL as u8, 0x01);
    assert!(
        !video.shared.state.lock().linear_enabled(),
        "a locked register file ignores writes"
    );
    seq(&video, EXT_BASE, EXT_KEY);
    seq(&video, EXT_BASE + EXT_CONTROL as u8, 0x01);
    assert!(video.shared.state.lock().linear_enabled());
    seq(&video, EXT_BASE, 0x00);
    assert!(
        video.shared.state.lock().linear_enabled(),
        "locking the file does not undo what it holds"
    );
}
