use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// Offsets within the CRTC window.
const ADDRESS: u64 = 0;
const DATA: u64 = 1;

fn device() -> Video {
    Video::default_device()
}

fn port(video: &Video, window: Window) -> Port {
    Port {
        shared: Arc::clone(&video.shared),
        window,
        len: match window {
            Window::Crtc | Window::CrtcColour | Window::CrtcMono => CRTC_WINDOW_LEN,
            Window::Status => STATUS_WINDOW_LEN,
            Window::Mode => MODE_WINDOW_LEN,
            Window::Vga => VGA_WINDOW_LEN,
        },
    }
}

fn peek(video: &Video, window: Window, offset: u64) -> u8 {
    let mut byte = [0u8; 1];
    port(video, window)
        .read(offset, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn peek_debug(video: &Video, window: Window, offset: u64) -> u8 {
    let mut byte = [0u8; 1];
    port(video, window)
        .read(offset, &mut byte, MemAttrs::DEBUG)
        .expect("a byte read is legal");
    byte[0]
}

fn poke(video: &Video, window: Window, offset: u64, value: u8) {
    port(video, window)
        .write(offset, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

fn crtc(video: &Video, index: u8, value: u8) {
    poke(video, Window::Crtc, ADDRESS, index);
    poke(video, Window::Crtc, DATA, value);
}

/// Write `text` at `address` (in characters) with attribute `attr`.
fn write_text(video: &Video, address: u64, text: &str, attr: u8) {
    write_bytes(video, address, text.as_bytes(), attr);
}

/// The same, for code points a `str` cannot hold: the buffer takes bytes,
/// and 0xdb is a block rather than half of a two-byte UTF-8 sequence.
fn write_bytes(video: &Video, address: u64, codes: &[u8], attr: u8) {
    for (i, byte) in codes.iter().enumerate() {
        let offset = (address + i as u64) * 2;
        video.vram().write_u8(offset, *byte).unwrap();
        video.vram().write_u8(offset + 1, attr).unwrap();
    }
}

/// Hide the cursor, for a test comparing two pictures that would otherwise
/// differ only by where it sits.
fn hide_cursor(video: &Video) {
    crtc(video, 10, 0x20);
}

fn captured(video: &Video) -> Surface {
    let scanout = video.scanout();
    let mut surface = Surface::for_scanout(&scanout);
    scanout.capture(&mut surface);
    surface
}

#[test]
fn the_address_register_selects_which_register_a_write_lands_in() {
    let video = device();
    crtc(&video, 12, 0x11);
    crtc(&video, 13, 0x22);
    let state = video.shared.state.lock();
    assert_eq!(state.crtc[12], 0x11);
    assert_eq!(state.crtc[13], 0x22);
    // And nothing else moved.
    assert_eq!(state.crtc[14], CRTC_DEFAULTS[14]);
}

#[test]
fn registers_12_to_17_read_back_and_0_to_11_do_not() {
    let video = device();
    // R0-R11 are write-only on the 6845.
    crtc(&video, 0, 0x5a);
    poke(&video, Window::Crtc, ADDRESS, 0);
    assert_eq!(peek(&video, Window::Crtc, DATA), 0);
    assert_eq!(video.shared.state.lock().crtc[0], 0x5a, "but it was stored");

    for (index, value) in [(12u8, 0x0a), (13, 0xbc), (14, 0x01), (15, 0x23)] {
        crtc(&video, index, value);
        poke(&video, Window::Crtc, ADDRESS, index);
        assert_eq!(
            peek(&video, Window::Crtc, DATA),
            value & CRTC_WRITE_MASK[index as usize]
        );
    }

    // The light pen latches read as zero: nothing here ever loads them.
    poke(&video, Window::Crtc, ADDRESS, 16);
    assert_eq!(peek(&video, Window::Crtc, DATA), 0);
    poke(&video, Window::Crtc, DATA, 0xff);
    assert_eq!(
        peek(&video, Window::Crtc, DATA),
        0,
        "and a write is refused"
    );

    // Above 17 there is no register at all.
    poke(&video, Window::Crtc, ADDRESS, 20);
    assert_eq!(peek(&video, Window::Crtc, DATA), 0);
    // The index itself reads back, which firmware relies on.
    assert_eq!(peek(&video, Window::Crtc, ADDRESS), 20);
}

#[test]
fn moving_the_start_address_scrolls_the_picture() {
    let video = device();
    // Two lines of text, one screen row apart. The cursor is hidden so the
    // two pictures below differ only by what scrolled.
    hide_cursor(&video);
    write_text(&video, 0, "TOP", 0x07);
    write_text(&video, 80, "NEXT", 0x07);
    let first = captured(&video);

    // Scrolling by one row is a start address of one line of characters —
    // which is the only thing DOS does to scroll.
    crtc(&video, 12, 0);
    crtc(&video, 13, 80);
    let scrolled = captured(&video);
    assert_ne!(first.hash(), scrolled.hash(), "the picture moved");

    // What was on row 1 is now on row 0: compare against a picture drawn
    // with "NEXT" at the top and nothing else.
    let reference = device();
    hide_cursor(&reference);
    write_text(&reference, 0, "NEXT", 0x07);
    let expect = captured(&reference);
    for y in 0..16u32 {
        for x in 0..(4 * 9) as u32 {
            assert_eq!(scrolled.get(x, y), expect.get(x, y), "at {x},{y}");
        }
    }
}

#[test]
fn the_cursor_sits_where_r14_and_r15_name_it() {
    let video = device();
    // A cursor on the last two rasters of the cell at column 3, row 1. The
    // cursor takes the *cell's* foreground colour, so the cell needs one.
    let address = 80 + 3;
    write_bytes(&video, address, b" ", 0x07);
    crtc(&video, 14, (address >> 8) as u8);
    crtc(&video, 15, (address & 0xff) as u8);
    crtc(&video, 10, 14);
    crtc(&video, 11, 15);
    let surface = captured(&video);

    let x = 3 * 9 + 1;
    let top = 16;
    assert_eq!(
        surface.get(x, top + 14),
        Some([0xaa, 0xaa, 0xaa]),
        "the cursor's first raster is lit in the foreground colour"
    );
    assert_eq!(surface.get(x, top + 15), Some([0xaa, 0xaa, 0xaa]));
    assert_eq!(
        surface.get(x, top + 13),
        Some([0, 0, 0]),
        "and the raster above it is not"
    );

    // R10 bit 5 with bit 6 clear is "cursor non-display".
    crtc(&video, 10, 14 | 0x20);
    let hidden = captured(&video);
    assert_eq!(hidden.get(x, top + 14), Some([0, 0, 0]));
    assert_eq!(hidden.get(x, top + 15), Some([0, 0, 0]));
}

#[test]
fn the_retrace_bit_follows_the_clock_and_a_debug_read_does_not_advance_it() {
    let video = device();
    let chars = 100u64;
    // Vertical sync begins at row 25, so raster line 400.
    let vsync_start = 400 * chars;

    assert_eq!(peek(&video, Window::Status, 0) & STATUS_VSYNC, 0);
    video.advance_to(chars * 10);
    assert_eq!(
        peek(&video, Window::Status, 0) & STATUS_VSYNC,
        0,
        "line 10 is displayed"
    );
    assert_eq!(
        peek(&video, Window::Status, 0) & STATUS_DISPLAY_ENABLE,
        0,
        "and the beam is inside the displayed columns"
    );

    video.advance_to(chars * 10 + 90);
    assert_eq!(
        peek(&video, Window::Status, 0) & STATUS_DISPLAY_ENABLE,
        STATUS_DISPLAY_ENABLE,
        "past column 80 is horizontal blanking"
    );

    video.advance_to(vsync_start + 5);
    assert_eq!(
        peek(&video, Window::Status, 0) & STATUS_VSYNC,
        STATUS_VSYNC,
        "inside the sixteen-line sync pulse"
    );
    video.advance_to(vsync_start + VSYNC_LINES * chars + 1);
    assert_eq!(
        peek(&video, Window::Status, 0) & STATUS_VSYNC,
        0,
        "and out the other side"
    );

    // A debug read advances nothing and consumes nothing.
    let before = video.ticks();
    let _ = peek_debug(&video, Window::Status, 0);
    assert_eq!(video.ticks(), before);
}

#[test]
fn a_debug_read_of_the_status_register_leaves_the_flip_flop_alone() {
    let video = device();
    // Put the attribute controller in its data state.
    poke(&video, Window::Vga, 0x0, 0x00);
    assert!(video.shared.state.lock().vga.attr_data_next);
    let _ = peek_debug(&video, Window::Status, 0);
    assert!(
        video.shared.state.lock().vga.attr_data_next,
        "a debugger must not resynchronise the guest's flip-flop"
    );
    let _ = peek(&video, Window::Status, 0);
    assert!(!video.shared.state.lock().vga.attr_data_next);
}

#[test]
fn the_attribute_flip_flop_alternates_between_index_and_data() {
    let video = device();
    // Index, then data.
    poke(&video, Window::Vga, 0x0, 0x02);
    poke(&video, Window::Vga, 0x0, 0x3f);
    assert_eq!(peek(&video, Window::Vga, 0x1), 0x3f);
    assert_eq!(peek(&video, Window::Vga, 0x0), 0x02, "the index reads back");

    // A status read resets it, so the next write is an index again.
    let _ = peek(&video, Window::Status, 0);
    poke(&video, Window::Vga, 0x0, 0x03);
    poke(&video, Window::Vga, 0x0, 0x11);
    assert_eq!(peek(&video, Window::Vga, 0x1), 0x11);
    assert_eq!(
        video.shared.state.lock().vga.attr[2],
        0x3f,
        "and the earlier register kept its value"
    );
}

#[test]
fn the_dac_round_trips_every_entry_and_auto_increments() {
    let video = device();
    poke(&video, Window::Vga, 0x8, 0);
    for i in 0..DAC_ENTRIES {
        poke(&video, Window::Vga, 0x9, (i % 64) as u8);
        poke(&video, Window::Vga, 0x9, ((i + 1) % 64) as u8);
        poke(&video, Window::Vga, 0x9, ((i + 2) % 64) as u8);
    }
    // Writing 768 bytes wrapped the index right back round.
    assert_eq!(video.shared.state.lock().vga.dac_write, 0);

    poke(&video, Window::Vga, 0x7, 0);
    assert_eq!(peek(&video, Window::Vga, 0x7), 3, "the DAC is in read mode");
    for i in 0..DAC_ENTRIES {
        assert_eq!(peek(&video, Window::Vga, 0x9), (i % 64) as u8);
        assert_eq!(peek(&video, Window::Vga, 0x9), ((i + 1) % 64) as u8);
        assert_eq!(peek(&video, Window::Vga, 0x9), ((i + 2) % 64) as u8);
    }
    poke(&video, Window::Vga, 0x8, 0x10);
    assert_eq!(peek(&video, Window::Vga, 0x8), 0x10);
    assert_eq!(peek(&video, Window::Vga, 0x7), 0, "and back to write mode");

    // Only six bits per component survive.
    poke(&video, Window::Vga, 0x8, 5);
    poke(&video, Window::Vga, 0x9, 0xff);
    assert_eq!(video.shared.state.lock().vga.dac[5][0], 0x3f);
}

#[test]
fn misc_output_bit_0_chooses_which_crtc_window_answers() {
    let video = device();
    // The colour pair is selected out of reset.
    poke(&video, Window::CrtcColour, ADDRESS, 12);
    assert_eq!(peek(&video, Window::CrtcColour, ADDRESS), 12);
    assert_eq!(
        peek(&video, Window::CrtcMono, ADDRESS),
        0xff,
        "the monochrome pair is not decoded"
    );
    poke(&video, Window::CrtcMono, ADDRESS, 3);
    assert_eq!(peek(&video, Window::CrtcColour, ADDRESS), 12, "and inert");

    // Clear bit 0 and the two swap over.
    poke(&video, Window::Vga, 0x2, 0x66);
    assert_eq!(peek(&video, Window::Vga, 0xc), 0x66, "0x3cc reads it back");
    assert_eq!(peek(&video, Window::CrtcColour, ADDRESS), 0xff);
    poke(&video, Window::CrtcMono, ADDRESS, 7);
    assert_eq!(peek(&video, Window::CrtcMono, ADDRESS), 7);
    // The undecoded window is what a board with one adapter maps, and it
    // answers either way.
    assert_eq!(peek(&video, Window::Crtc, ADDRESS), 7);
}

#[test]
fn an_attributes_colours_land_in_the_right_pixels() {
    let video = device();
    hide_cursor(&video);
    // A space on a blue background with a white foreground: every pixel of
    // the cell is background, because a space has no lit dots.
    // Then a full block (0xdb), which is every pixel foreground, and an
    // asterisk, whose eighth and ninth columns are both blank.
    write_bytes(&video, 0, b" ", 0x1f);
    write_bytes(&video, 1, &[0xdb], 0x4e);
    write_bytes(&video, 2, b"*", 0x21);
    let surface = captured(&video);

    assert_eq!(surface.get(0, 0), Some([0x00, 0x00, 0xaa]), "blue ground");
    assert_eq!(
        surface.get(9, 5),
        Some([0xff, 0xff, 0x55]),
        "yellow on the block's first column"
    );
    // 0xdb is inside the box-drawing range, so the ninth column repeats the
    // eighth: that is what makes a frame's strokes meet.
    assert_eq!(surface.get(9 + 8, 5), Some([0xff, 0xff, 0x55]));
    // Outside that range the ninth column is background — here green.
    assert_eq!(surface.get(18 + 8, 5), Some([0x00, 0xaa, 0x00]));
    assert_eq!(
        surface.get(18 + 3, 5),
        Some([0x00, 0x00, 0xaa]),
        "the glyph"
    );
}

#[test]
fn a_palette_change_is_visible_in_what_capture_produces() {
    let video = device();
    hide_cursor(&video);
    write_bytes(&video, 0, &[0xdb], 0x0f);
    assert_eq!(captured(&video).get(0, 0), Some([0xff, 0xff, 0xff]));

    // Reprogram DAC entry 15 — which is what colour 15 reaches through the
    // identity palette — to full red.
    poke(&video, Window::Vga, 0x8, 15);
    poke(&video, Window::Vga, 0x9, 0x3f);
    poke(&video, Window::Vga, 0x9, 0x00);
    poke(&video, Window::Vga, 0x9, 0x00);
    assert_eq!(captured(&video).get(0, 0), Some([0xff, 0x00, 0x00]));

    // And the attribute controller's palette redirects colour 15 somewhere
    // else again: entry 1 is blue. Selecting a palette register clears the
    // palette address source, which blanks the screen — that is what the
    // bit is for, and firmware sets it again when it has finished.
    poke(&video, Window::Vga, 0x0, 0x0f);
    poke(&video, Window::Vga, 0x0, 0x01);
    assert_eq!(
        captured(&video).get(0, 0),
        Some([0x00, 0x00, 0x00]),
        "blanked while the palette is being programmed"
    );
    poke(&video, Window::Vga, 0x0, 0x20);
    assert_eq!(captured(&video).get(0, 0), Some([0x00, 0x00, 0xaa]));
}

#[test]
fn capturing_a_known_string_gives_a_stable_hash() {
    // The rendering regression: if a glyph, the layout or the colour chain
    // changes, this number changes with it (`ROADMAP.md` §12).
    let video = device();
    write_text(&video, 0, "rsemu 0.1 -- PC video", 0x0f);
    write_bytes(&video, 80, &[0xc9, 0xcd, 0xcd, 0xbb], 0x1e);
    let surface = captured(&video);
    assert_eq!(surface.width(), 720);
    assert_eq!(surface.height(), 400);
    assert_eq!(surface.hash(), 0xe736_85eb_ec2d_b0dd);
}

#[test]
fn the_frame_period_comes_from_the_registers_and_the_clock() {
    let video = device();
    let scanout = video.scanout();
    // 100 characters x 449 lines x 9 dots at 28.322 MHz.
    let expect = 100 * 449 * 9 * 1_000_000_000 / DOT_CLOCK_28MHZ;
    assert_eq!(scanout.frame_period_ns(), expect);

    // A shorter frame is a shorter period, exactly.
    crtc(&video, 4, 25);
    let lines = 26 * 16 + 1;
    assert_eq!(
        scanout.frame_period_ns(),
        100 * lines * 9 * 1_000_000_000 / DOT_CLOCK_28MHZ
    );

    // The clock select bits move it too, and so does an eight-dot cell.
    poke(&video, Window::Vga, 0x2, 0x63);
    assert_eq!(
        scanout.frame_period_ns(),
        100 * lines * 9 * 1_000_000_000 / DOT_CLOCK_25MHZ
    );
    poke(&video, Window::Vga, 0x4, 1);
    poke(&video, Window::Vga, 0x5, 0x01);
    assert_eq!(
        scanout.frame_period_ns(),
        100 * lines * 8 * 1_000_000_000 / DOT_CLOCK_25MHZ
    );
    assert_eq!(scanout.info().width, 640, "and the picture narrows");

    // A machine file that names its own crystal overrides the bits.
    let fixed = Video::with_dot_clock(DOT_CLOCK_25MHZ);
    assert_eq!(
        fixed.scanout().frame_period_ns(),
        100 * 449 * 9 * 1_000_000_000 / DOT_CLOCK_25MHZ
    );
}

#[test]
fn frames_advance_with_the_clock_and_bound_the_next_event() {
    let video = device();
    let per = 100 * 449;
    assert_eq!(video.frames(), 0);
    assert_eq!(video.scanout().frame_counter(), 0);
    video.advance_to(per * 3 + 7);
    assert_eq!(video.frames(), 3);
    // The next thing to happen is the start of the sync pulse.
    let next = Device::next_event_tick(&video).expect("a sync edge");
    assert!(next > video.ticks() && next <= per * 4);
    assert!(Device::is_lazy(&video));
}

#[test]
fn a_reset_restarts_the_frame_where_the_clock_actually_is() {
    // A warm reset of a running board. The CRTC comes back with its
    // power-on timing and no frames counted, but its cursor in its own
    // clock domain does not go back to zero — a reset line does not move
    // the dot clock's crystal, and the counter is not architectural state
    // but this device's position in a domain the rest of the machine is
    // still using. `pc.apic` says the same thing about the same counter.
    let video = device();
    let per = 100 * 449;
    video.advance_to(per * 3 + 7);
    assert_eq!(video.frames(), 3);

    video.reset(ResetKind::Warm);
    assert_eq!(video.frames(), 0, "frames are counted since the reset");
    assert_eq!(
        Device::current_tick(&video),
        per * 3 + 7,
        "but the beam is where the clock domain is"
    );

    // And the frame restarts here rather than three frames ago: one more
    // frame's worth of ticks completes exactly one frame. With the cursor
    // left at zero this catch-up would have counted every frame since the
    // machine booted, and put the retrace flag at whatever phase the
    // arithmetic happened to land on.
    video.advance_to(per * 4 + 6);
    assert_eq!(video.frames(), 0, "one tick short of the first full frame");
    video.advance_to(per * 4 + 7);
    assert_eq!(video.frames(), 1);
}

#[test]
fn a_snapshot_round_trip_is_byte_identical() {
    let saved = device();
    crtc(&saved, 12, 0x01);
    crtc(&saved, 13, 0x40);
    crtc(&saved, 9, 7);
    poke(&saved, Window::Mode, 0, 0x2d);
    poke(&saved, Window::Mode, 1, 0x3a);
    poke(&saved, Window::Vga, 0x2, 0x63);
    poke(&saved, Window::Vga, 0x0, 0x05);
    poke(&saved, Window::Vga, 0x0, 0x2a);
    poke(&saved, Window::Vga, 0x8, 3);
    poke(&saved, Window::Vga, 0x9, 0x11);
    poke(&saved, Window::Vga, 0x9, 0x22);
    poke(&saved, Window::Vga, 0xe, 4);
    poke(&saved, Window::Vga, 0xf, 0x0f);
    // The character buffer is architectural state too, and it is the one
    // piece of it a byte-identical comparison of two save images cannot
    // catch on its own: state that is in neither image agrees with itself.
    // So it is written here and read back below.
    saved.vram().write_u8(0, b'r').unwrap();
    saved.vram().write_u8(1, 0x0f).unwrap();
    saved.vram().write_u8(VRAM_LEN - 1, 0xa5).unwrap();
    saved.advance_to(123_456);

    let image = |video: &Video| {
        let mut shape = MachineShape::new();
        shape.add_device("vga", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("vga", CLASS.name, CLASS.version).unwrap();
            video.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };

    let bytes = image(&saved);
    let restored = device();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("vga", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(image(&restored), bytes, "the two save images agree");
    assert_eq!(restored.ticks(), 123_456);
    assert_eq!(restored.frames(), saved.frames());
    assert_eq!(restored.status(), saved.status());
    assert_eq!(restored.vram().read_u8(0).unwrap(), b'r');
    assert_eq!(restored.vram().read_u8(1).unwrap(), 0x0f);
    assert_eq!(restored.vram().read_u8(VRAM_LEN - 1).unwrap(), 0xa5);
}

#[test]
fn a_vga_snapshot_carries_the_planes_the_latches_and_the_extension_file() {
    // The VGA model's state is the 6845 model's plus three things a
    // restore has to bring back: the four planes, the graphics
    // controller's latches — which decide what the *next* write combines
    // with — and the extension registers, which decide what is on the
    // screen at all.
    let image = |video: &Video| {
        let mut shape = MachineShape::new();
        shape.add_device("vga", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("vga", CLASS.name, CLASS.version).unwrap();
            video.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };

    let saved = Video::vga(PLANAR_LEN, 0);
    {
        let mut state = saved.shared.state.lock();
        state.latch = [0xde, 0xad, 0xbe, 0xef];
        state.ext[vga::EXT_LOCK] = 1;
        state.ext[vga::EXT_WIDTH] = 0x80;
        state.ext[vga::EXT_BPP] = 32;
        state.ext[vga::EXT_CONTROL] = vga::EXT_CONTROL_LINEAR;
    }
    saved.vram().write_u8(0, b'V').unwrap();
    saved.vram().write_u8(PLANAR_LEN - 1, 0xa5).unwrap();
    crtc(&saved, 0x18, 0x5a);
    saved.advance_to(9_999);

    let bytes = image(&saved);
    let restored = Video::vga(PLANAR_LEN, 0);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("vga", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(image(&restored), bytes, "the two save images agree");
    assert_eq!(restored.vram().read_u8(0).unwrap(), b'V');
    assert_eq!(restored.vram().read_u8(PLANAR_LEN - 1).unwrap(), 0xa5);
    {
        let state = restored.shared.state.lock();
        assert_eq!(state.latch, [0xde, 0xad, 0xbe, 0xef]);
        assert_eq!(state.crtc[0x18], 0x5a);
        assert!(state.linear_enabled());
    }

    // A snapshot of the other model does not load here: the register file
    // it describes is a different one.
    let other = device();
    let mut shape = MachineShape::new();
    shape.add_device("vga", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("vga", CLASS.name, CLASS.version).unwrap();
        other.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("vga", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    assert!(restored.load(&mut chunk.reader()).is_err());
}

#[test]
fn the_vga_model_comes_up_in_the_text_mode_and_the_other_one_does_not_know_it() {
    let video = Video::vga(PLANAR_LEN, 0);
    assert!(video.is_vga());
    let scanout = video.scanout();
    let info = scanout.info();
    assert_eq!((info.width, info.height), (720, 400), "mode 03h");
    // 100 character clocks by 449 lines, the 70 Hz timing every VGA comes
    // up in, in ticks of the 28.322 MHz crystal over nine.
    assert_eq!(
        scanout.frame_period_ns(),
        100 * 449 * 9 * 1_000_000_000 / DOT_CLOCK_28MHZ
    );
    assert_eq!(
        video.region("window").expect("the A0000 window").len(),
        WINDOW_LEN
    );
    assert_eq!(
        video.region("lfb").expect("the linear aperture").len(),
        PLANAR_LEN
    );
    assert!(video.region("vram").is_none(), "that is the 6845 model's");

    // And the 6845 model has neither of the VGA's regions.
    let old = device();
    assert!(!old.is_vga());
    assert!(old.region("window").is_none());
    assert!(old.region("lfb").is_none());
}

#[test]
fn a_vga_model_property_set_is_checked() {
    assert!(Video::new(&Props::new().with("model", "vga")).is_ok());
    assert!(Video::new(&Props::new().with("model", "ega")).is_err());
    assert!(
        Video::new(
            &Props::new()
                .with("model", "vga")
                .with("vram-size", 1024u64 * 1024)
        )
        .is_ok()
    );
    assert!(
        Video::new(
            &Props::new()
                .with("model", "vga")
                .with("vram-size", 1000u64 * 1000)
        )
        .is_err(),
        "not a whole number of 256 KiB"
    );
    assert!(
        Video::new(&Props::new().with("vram-size", 1024u64 * 1024)).is_err(),
        "the 6845 model has a fixed 32 KiB character buffer"
    );
}

#[test]
fn a_dac_sub_index_out_of_range_is_diagnosed_rather_than_panicked() {
    // The two sub-indices select one of three components and are used as an
    // array index unchecked on the 0x3c9 path, so a snapshot is the one
    // place they can arrive out of range (§4.5: a diagnosis, not a crash).
    let image = |video: &Video| {
        let mut shape = MachineShape::new();
        shape.add_device("vga", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("vga", CLASS.name, CLASS.version).unwrap();
            video.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };

    // Locate `dac_write_sub` without hard-coding an offset that the next
    // field added to this chunk would silently invalidate: it is the first
    // byte that moves when one DAC component is written.
    let plain = image(&device());
    let stepped = device();
    poke(&stepped, Window::Vga, 0x9, 0x2a);
    let at = plain
        .iter()
        .zip(image(&stepped).iter())
        .position(|(a, b)| a != b)
        .expect("writing a component moves the sub-index");

    let mut bytes = plain;
    bytes[at] = 7;
    let restored = device();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("vga", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    assert!(
        restored.load(&mut chunk.reader()).is_err(),
        "a DAC sub-index of 7 was accepted, and indexes an array of {DAC_COMPONENTS}"
    );
}

#[test]
fn a_debug_write_is_refused_and_so_is_an_access_wider_than_the_bus() {
    let video = device();
    assert!(
        port(&video, Window::Crtc)
            .write(ADDRESS, &[0], MemAttrs::DEBUG)
            .is_err()
    );
    // Wider than sixteen bits is not a cycle this bus carries.
    assert!(
        port(&video, Window::Vga)
            .write(0, &[0u8; 4], MemAttrs::DEFAULT)
            .is_err()
    );
    // Nor is a sixteen-bit one that runs off the end of the window: the
    // CRTC pair is two bytes, and the second half of a word access at the
    // data register is somebody else's address.
    assert!(
        port(&video, Window::Crtc)
            .write(DATA, &[0u8; 2], MemAttrs::DEFAULT)
            .is_err()
    );
}

#[test]
fn one_word_write_latches_the_index_and_the_datum() {
    // The idiom every VGA reference gives and every video BIOS emits:
    // `mov dx,3d4h; mov ax,(datum<<8)|index; out dx,ax`. Little-endian, so
    // the index is the low byte and is latched first — which is the whole
    // reason the pair is laid out this way.
    let video = device();
    port(&video, Window::Crtc)
        .write(ADDRESS, &[0x0c, 0x12], MemAttrs::DEFAULT)
        .expect("a word write to the index register is a VGA's own idiom");
    assert_eq!(
        video.shared.state.lock().crtc[0x0c],
        0x12,
        "R12, the start address high byte"
    );
    // And it reads back the same way: index in the low byte, datum in the
    // high one.
    let mut both = [0u8; 2];
    port(&video, Window::Crtc)
        .read(ADDRESS, &mut both, MemAttrs::DEFAULT)
        .expect("and a word read of the pair");
    assert_eq!(both, [0x0c, 0x12]);
}

#[test]
fn the_regions_a_machine_file_maps_all_exist() {
    let video = device();
    for name in [
        "",
        "crtc",
        "crtc-colour",
        "crtc-mono",
        "status",
        "mode",
        "vga",
        "vram",
    ] {
        assert!(video.region(name).is_some(), "region {name}");
    }
    assert!(video.region("nonsense").is_none());
    assert_eq!(video.region("vram").expect("vram").len(), VRAM_LEN);
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    assert!(Video::new(&Props::new().with("dot-clock", 25_175_000u64)).is_ok());
    assert!(Video::new(&Props::new().with("dotclock", 1u64)).is_err());
}

#[test]
fn a_code_point_with_no_glyph_is_visibly_missing() {
    // A control code is blank, an unmapped printable one is a box: the
    // difference between "nothing here" and "we cannot draw this".
    assert_eq!(glyph(0x01), &FONT_BLANK);
    assert_eq!(glyph(0xf0), &FONT_MISSING);
    assert_eq!(glyph(b'A'), &FONT_ASCII[(b'A' - FONT_FIRST) as usize]);
    // The box-drawing set a DOS installer frames its dialogues with.
    for code in [
        0xb3u8, 0xba, 0xc4, 0xcd, 0xda, 0xbf, 0xc0, 0xd9, 0xc9, 0xbb, 0xc8, 0xbc,
    ] {
        assert_ne!(glyph(code), &FONT_MISSING, "no glyph for {code:#04x}");
    }
}
