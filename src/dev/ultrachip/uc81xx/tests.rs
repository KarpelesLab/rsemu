use super::*;

use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::dev::lcd::panel::read_frame;

/// A controller built from `props`, panicking on a bad description.
fn build(props: &[(&str, Value)]) -> Uc81xx {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    Uc81xx::new(&p).expect("a valid description")
}

/// A small one: 16 × 8 of image memory, shown as it is.
fn small() -> Uc81xx {
    build(&[("width", Value::from(16u64)), ("height", Value::from(8u64))])
}

/// One frame: chip select down, the bytes, chip select up. Returns what
/// came back, byte for byte.
fn frame(dev: &Uc81xx, bytes: &[u8]) -> Vec<u8> {
    let slave = dev.spi_slave();
    slave.select(true);
    let back = bytes
        .iter()
        .map(|b| slave.transfer(u32::from(*b)) as u8)
        .collect();
    slave.select(false);
    back
}

/// Four big-endian 16-bit values.
fn rect(x: u16, y: u16, w: u16, h: u16) -> [u8; 8] {
    let [x, y, w, h] = [x, y, w, h].map(u16::to_be_bytes);
    [x[0], x[1], y[0], y[1], w[0], w[1], h[0], h[1]]
}

fn window(dev: &Uc81xx, x: u16, y: u16, w: u16, h: u16) {
    let mut f = alloc::vec![CMD_WINDOW];
    f.extend(rect(x, y, w, h));
    frame(dev, &f);
}

fn data(dev: &Uc81xx, format: u8, pixels: &[u8]) {
    let mut f = alloc::vec![CMD_DATA, format];
    f.extend(pixels);
    frame(dev, &f);
}

fn refresh(dev: &Uc81xx, x: u16, y: u16, w: u16, h: u16) {
    let mut f = alloc::vec![CMD_REFRESH, 0x00];
    f.extend(rect(x, y, w, h));
    frame(dev, &f);
}

fn flags(dev: &Uc81xx) -> u8 {
    frame(dev, &[CMD_FLAGS, 0x00])[1]
}

fn saved(dev: &Uc81xx) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("epd", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("epd", CLASS.name, CLASS.version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Uc81xx, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("epd", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    dev.load(&mut chunk.reader())
}

#[test]
fn the_glass_starts_white_and_the_window_is_all_of_image_memory() {
    let dev = small();
    assert_eq!(dev.size(), (16, 8));
    assert_eq!(dev.window(), (0, 0, 16, 8));
    assert!(!dev.powered());
    let panel = dev.panel();
    assert_eq!(panel.geometry(), (16, 8));
    assert_eq!(panel.generation(), 0);
    for row in read_frame(&*panel) {
        assert!(row.iter().all(|p| *p == [0xff, 0xff, 0xff]));
    }
}

#[test]
fn pixel_data_fills_the_window_and_the_glass_waits_for_a_refresh() {
    let dev = small();
    window(&dev, 4, 2, 4, 2);
    assert_eq!(dev.window(), (4, 2, 4, 2));
    // Eight four-bit pixels: two rows of the window.
    data(&dev, FORMAT_4BPP, &[0x01, 0x23, 0x45, 0x67]);
    for i in 0..4u32 {
        assert_eq!(dev.memory_pixel(4 + i, 2), Some(i as u8));
        assert_eq!(dev.memory_pixel(4 + i, 3), Some(4 + i as u8));
    }
    assert_eq!(dev.memory_pixel(3, 2), Some(WHITE), "left of the window");
    assert_eq!(dev.memory_pixel(8, 2), Some(WHITE), "right of it");
    assert_eq!(dev.glass_pixel(4, 2), Some(WHITE), "nothing shown yet");
    assert_eq!(dev.panel().generation(), 0);

    refresh(&dev, 0, 0, 16, 8);
    assert_eq!(dev.glass_pixel(5, 2), Some(1));
    assert_eq!(dev.panel().generation(), 1);
    let shown = read_frame(&*dev.panel());
    assert_eq!(shown[2][5], [17, 17, 17]);
    assert_eq!(shown[3][7], [7 * 17, 7 * 17, 7 * 17]);
    assert_eq!(shown[0][0], [0xff, 0xff, 0xff]);
}

#[test]
fn one_and_two_bit_pixels_are_scaled_to_the_same_sixteen_levels() {
    let dev = small();
    window(&dev, 0, 0, 8, 1);
    data(&dev, FORMAT_1BPP, &[0b1010_0101]);
    let row: Vec<u8> = (0..8).map(|x| dev.memory_pixel(x, 0).unwrap()).collect();
    assert_eq!(row, [15, 0, 15, 0, 0, 15, 0, 15], "MSB first");

    window(&dev, 0, 1, 4, 1);
    data(&dev, FORMAT_2BPP, &[0b00_01_10_11]);
    let row: Vec<u8> = (0..4).map(|x| dev.memory_pixel(x, 1).unwrap()).collect();
    assert_eq!(row, [0, 5, 10, 15]);
}

#[test]
fn data_past_the_window_or_off_the_edge_of_memory_is_dropped() {
    let dev = small();
    // A window of two pixels, sent four.
    window(&dev, 0, 0, 2, 1);
    data(&dev, FORMAT_4BPP, &[0x00, 0x00]);
    assert_eq!(dev.memory_pixel(1, 0), Some(0));
    assert_eq!(dev.memory_pixel(2, 0), Some(WHITE), "past the window");
    assert_eq!(dev.memory_pixel(0, 1), Some(WHITE), "no wrap to a next row");

    // A window that hangs two columns over the right edge.
    window(&dev, 14, 4, 4, 2);
    data(&dev, FORMAT_4BPP, &[0x12, 0x34, 0x56, 0x78]);
    assert_eq!(dev.memory_pixel(14, 4), Some(1));
    assert_eq!(dev.memory_pixel(15, 4), Some(2));
    assert_eq!(dev.memory_pixel(0, 5), Some(WHITE), "not carried round");
    assert_eq!(dev.memory_pixel(14, 5), Some(5), "the next row lines up");
}

#[test]
fn each_data_frame_starts_again_at_the_first_pixel_of_the_window() {
    let dev = small();
    window(&dev, 0, 0, 4, 1);
    data(&dev, FORMAT_4BPP, &[0x12]);
    data(&dev, FORMAT_4BPP, &[0x34]);
    assert_eq!(dev.memory_pixel(0, 0), Some(3));
    assert_eq!(dev.memory_pixel(1, 0), Some(4));
    assert_eq!(dev.memory_pixel(2, 0), Some(WHITE));
}

#[test]
fn a_refresh_puts_only_its_rectangle_on_the_glass() {
    let dev = small();
    data(&dev, FORMAT_4BPP, &[0x00; 64]);
    refresh(&dev, 2, 1, 3, 2);
    for y in 0..8 {
        for x in 0..16 {
            let inside = (2..5).contains(&x) && (1..3).contains(&y);
            let want = if inside { 0 } else { WHITE };
            assert_eq!(dev.glass_pixel(x, y), Some(want), "({x}, {y})");
        }
    }
    // One that hangs over the edge is clipped rather than refused.
    refresh(&dev, 12, 6, 100, 100);
    assert_eq!(dev.glass_pixel(15, 7), Some(0));
    assert_eq!(dev.glass_pixel(11, 7), Some(WHITE));
}

#[test]
fn a_window_or_a_refresh_with_too_few_parameters_is_ignored() {
    let dev = small();
    frame(&dev, &[CMD_WINDOW, 0, 1, 0, 1, 0, 1, 0]);
    assert_eq!(dev.window(), (0, 0, 16, 8));
    data(&dev, FORMAT_4BPP, &[0x00]);
    frame(&dev, &[CMD_REFRESH, 0, 0, 0, 0, 0, 0, 16, 0]);
    assert_eq!(dev.glass_pixel(0, 0), Some(WHITE));
    assert_eq!(dev.panel().generation(), 0);
    assert_eq!(dev.unlisted_commands(), 0, "short, not unknown");
}

#[test]
fn a_refresh_keeps_the_part_busy_for_its_ticks_and_the_flags_say_so() {
    let dev = build(&[
        ("width", Value::from(16u64)),
        ("height", Value::from(8u64)),
        ("refresh-ticks", Value::from(100u64)),
    ]);
    assert!(dev.is_runnable(), "it needs a clock to count on");
    assert_eq!(flags(&dev), FLAG_READY);
    data(&dev, FORMAT_4BPP, &[0x00]);
    refresh(&dev, 0, 0, 16, 8);
    assert_eq!(dev.glass_pixel(0, 0), Some(0), "latched at the command");
    assert!(dev.refreshing());
    assert_eq!(flags(&dev), FLAG_READY | FLAG_REFRESHING);

    assert_eq!(dev.run(Budget::of(99)), Consumed::new(99));
    assert_eq!(flags(&dev), FLAG_READY | FLAG_REFRESHING);
    dev.run(Budget::of(1));
    assert!(!dev.refreshing());
    assert_eq!(flags(&dev), FLAG_READY);

    // A second refresh during the first starts the wait again.
    refresh(&dev, 0, 0, 1, 1);
    dev.run(Budget::of(60));
    refresh(&dev, 0, 0, 1, 1);
    dev.run(Budget::of(60));
    assert!(dev.refreshing());
    dev.run(Budget::of(40));
    assert!(!dev.refreshing());
}

#[test]
fn a_refresh_is_instant_and_needs_no_clock_by_default() {
    let dev = small();
    assert!(!dev.is_runnable());
    refresh(&dev, 0, 0, 16, 8);
    assert!(!dev.refreshing());
    assert_eq!(flags(&dev), FLAG_READY);
}

#[test]
fn the_revision_read_answers_the_property_in_its_first_byte() {
    let dev = small();
    assert_eq!(frame(&dev, &[CMD_REVISION, 0, 0]), [0x00, 0x03, 0x00]);
    let other = build(&[("revision", Value::from(0x5au64))]);
    assert_eq!(frame(&other, &[CMD_REVISION, 0xff]), [0x00, 0x5a]);
}

#[test]
fn the_scratch_byte_reads_back_and_a_read_stores_its_dummy() {
    let dev = small();
    frame(&dev, &[CMD_SCRATCH, 0x05]);
    // The limit the module docs own up to: the frame is a read and a
    // write at once.
    assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x05]), [0x00, 0x05]);
    assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x00]), [0x00, 0x05]);
    assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x00]), [0x00, 0x00]);
}

#[test]
fn peeking_at_the_answer_changes_nothing() {
    let dev = small();
    let slave = dev.spi_slave();
    slave.select(true);
    assert_eq!(slave.peek(), 0x00, "before the command");
    slave.transfer(u32::from(CMD_REVISION));
    assert_eq!(slave.peek(), 0x03);
    assert_eq!(slave.peek(), 0x03);
    assert_eq!(slave.transfer(0), 0x03);
    assert_eq!(slave.peek(), 0x00);
    slave.select(false);
}

#[test]
fn power_on_and_off_are_remembered_and_configuration_is_accepted() {
    let dev = small();
    frame(&dev, &[CMD_POWER_ON]);
    assert!(dev.powered());
    frame(&dev, &[CMD_POWER_OFF]);
    assert!(!dev.powered());
    for cmd in CONFIGURATION {
        frame(&dev, &[cmd, 0x12, 0x34, 0x56, 0x78]);
    }
    assert_eq!(dev.unlisted_commands(), 0);
    assert_eq!(dev.panel().generation(), 0);
    assert_eq!(dev.window(), (0, 0, 16, 8));
}

#[test]
fn an_unlisted_command_or_pixel_format_is_counted_and_changes_nothing() {
    let dev = small();
    frame(&dev, &[0x99, 1, 2, 3]);
    assert_eq!(dev.unlisted_commands(), 1);
    data(&dev, 2, &[0x00, 0x00]);
    assert_eq!(dev.unlisted_commands(), 2);
    assert_eq!(dev.memory_pixel(0, 0), Some(WHITE));
}

#[test]
fn the_view_is_turned_for_the_viewer() {
    // Image memory 4 × 2, holding 0..=7 row by row.
    let turned = |degrees: u64| {
        let dev = build(&[
            ("width", Value::from(4u64)),
            ("height", Value::from(2u64)),
            ("rotate", Value::from(degrees)),
        ]);
        data(&dev, FORMAT_4BPP, &[0x01, 0x23, 0x45, 0x67]);
        refresh(&dev, 0, 0, 4, 2);
        let panel = dev.panel();
        let rows: Vec<Vec<u8>> = read_frame(&*panel)
            .iter()
            .map(|row| row.iter().map(|p| p[0] / 17).collect())
            .collect();
        (panel.geometry(), rows)
    };
    assert_eq!(
        turned(0),
        (
            (4, 2),
            alloc::vec![alloc::vec![0, 1, 2, 3], alloc::vec![4, 5, 6, 7]]
        )
    );
    // A quarter turn clockwise: the first row of memory is the right
    // hand column, reading down.
    assert_eq!(
        turned(90),
        (
            (2, 4),
            alloc::vec![
                alloc::vec![4, 0],
                alloc::vec![5, 1],
                alloc::vec![6, 2],
                alloc::vec![7, 3]
            ]
        )
    );
    assert_eq!(
        turned(180),
        (
            (4, 2),
            alloc::vec![alloc::vec![7, 6, 5, 4], alloc::vec![3, 2, 1, 0]]
        )
    );
    assert_eq!(
        turned(270),
        (
            (2, 4),
            alloc::vec![
                alloc::vec![3, 7],
                alloc::vec![2, 6],
                alloc::vec![1, 5],
                alloc::vec![0, 4]
            ]
        )
    );
}

#[test]
fn the_view_is_a_part_of_the_glass() {
    let dev = build(&[
        ("width", Value::from(8u64)),
        ("height", Value::from(4u64)),
        ("view-x", Value::from(2u64)),
        ("view-y", Value::from(1u64)),
        ("view-width", Value::from(3u64)),
        ("view-height", Value::from(2u64)),
    ]);
    window(&dev, 2, 1, 1, 1);
    data(&dev, FORMAT_4BPP, &[0x00]);
    window(&dev, 0, 0, 1, 1);
    data(&dev, FORMAT_4BPP, &[0x00]);
    refresh(&dev, 0, 0, 8, 4);
    let panel = dev.panel();
    assert_eq!(panel.geometry(), (3, 2));
    let shown = read_frame(&*panel);
    assert_eq!(shown[0][0], [0, 0, 0], "memory (2, 1) is the view's corner");
    assert_eq!(shown[0][1], [0xff, 0xff, 0xff]);
    assert_eq!(shown[1][0], [0xff, 0xff, 0xff]);

    // A row past the bottom leaves the buffer alone.
    let mut row = [[1u8, 2, 3]; 3];
    panel.read_row(2, &mut row);
    assert_eq!(row, [[1, 2, 3]; 3]);
}

#[test]
fn a_bad_description_is_refused() {
    let refused = |props: &[(&str, Value)]| {
        let mut p = Props::new();
        for (name, value) in props {
            p.insert(*name, value.clone());
        }
        Uc81xx::new(&p).is_err()
    };
    assert!(refused(&[("width", Value::from(0u64))]));
    assert!(refused(&[("height", Value::from(MAX_SIDE + 1))]));
    assert!(refused(&[("rotate", Value::from(45u64))]));
    assert!(refused(&[("view-x", Value::from(800u64))]));
    assert!(refused(&[("view-width", Value::from(801u64))]));
    // A sum that wraps in `u64` is refused, not let through or panicked on.
    assert!(refused(&[
        ("view-x", Value::from(1u64)),
        ("view-width", Value::from(u64::MAX)),
    ]));
    assert!(refused(&[("view-height", Value::from(u64::MAX))]));
    assert!(refused(&[("revision", Value::from(0x100u64))]));
    assert!(refused(&[("no-such-property", Value::from(1u64))]));
}

#[test]
fn the_reset_pin_restores_the_registers_and_keeps_both_pictures() {
    let dev = build(&[
        ("width", Value::from(16u64)),
        ("height", Value::from(8u64)),
        ("refresh-ticks", Value::from(100u64)),
    ]);
    frame(&dev, &[CMD_POWER_ON]);
    frame(&dev, &[CMD_SCRATCH, 0x05]);
    window(&dev, 1, 1, 2, 2);
    data(&dev, FORMAT_4BPP, &[0x00, 0x00]);
    refresh(&dev, 0, 0, 16, 8);
    assert!(dev.refreshing());

    let pin = Device::sink(&dev, pin::RES, &[]).expect("the part has a reset pin");
    pin.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::Low);
    assert_eq!(dev.window(), (0, 0, 16, 8));
    assert!(!dev.powered());
    assert!(!dev.refreshing());
    assert_eq!(frame(&dev, &[CMD_SCRATCH, 0x00]), [0x00, 0x00]);
    assert_eq!(dev.memory_pixel(1, 1), Some(0), "image memory is kept");
    assert_eq!(dev.glass_pixel(2, 2), Some(0), "and so is the glass");

    // Held low, and released: only the falling edge resets.
    frame(&dev, &[CMD_POWER_ON]);
    pin.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::Low);
    pin.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::High);
    assert!(dev.powered());
}

#[test]
fn a_snapshot_round_trips_both_pictures_and_a_frame_in_progress() {
    let props = [
        ("width", Value::from(16u64)),
        ("height", Value::from(8u64)),
        ("refresh-ticks", Value::from(100u64)),
    ];
    let dev = build(&props);
    frame(&dev, &[CMD_POWER_ON]);
    frame(&dev, &[CMD_SCRATCH, 0x05]);
    frame(&dev, &[0x99]);
    data(&dev, FORMAT_4BPP, &[0x12; 64]);
    refresh(&dev, 0, 0, 8, 8);
    dev.run(Budget::of(30));
    // Image memory moves on from the glass, and a picture is left half
    // sent with chip select still down.
    window(&dev, 2, 2, 6, 4);
    let slave = dev.spi_slave();
    slave.select(true);
    for byte in [CMD_DATA, FORMAT_2BPP, 0x1b, 0xe4] {
        slave.transfer(u32::from(byte));
    }

    let bytes = saved(&dev);
    let other = build(&props);
    restore(&other, &bytes).unwrap();
    let restored = other.shared.state.lock().clone();
    assert_eq!(restored, *dev.shared.state.lock());
    assert_eq!(read_frame(&*other.panel()), read_frame(&*dev.panel()));
    assert_eq!(saved(&other), bytes);

    // Both finish the picture and the refresh identically.
    for d in [&dev, &other] {
        let slave = d.spi_slave();
        slave.transfer(0x00);
        slave.select(false);
        d.run(Budget::of(69));
        assert!(d.refreshing());
        d.run(Budget::of(1));
        assert!(!d.refreshing());
    }
    assert_eq!(other.memory_pixel(4, 3), Some(0), "pixel 8 of the window");
    assert_eq!(saved(&other), saved(&dev));
}

#[test]
fn a_snapshot_of_another_geometry_is_refused() {
    let bytes = saved(&small());
    let other = build(&[("width", Value::from(8u64)), ("height", Value::from(8u64))]);
    assert!(restore(&other, &bytes).is_err());
}
