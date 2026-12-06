use super::*;

use alloc::string::ToString;

use crate::bus::spi::exchange;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};
use crate::dev::lcd::panel::read_frame;

// -----------------------------------------------------------------------
// Fixtures
// -----------------------------------------------------------------------

fn props(list: &[(&str, Value)]) -> Props {
    let mut p = Props::new();
    for (name, value) in list {
        p.insert(*name, value.clone());
    }
    p
}

/// A controller built from `list`, panicking on a bad description.
fn build(list: &[(&str, Value)]) -> Ssd16xx {
    Ssd16xx::new(&props(list)).expect("a valid SSD16xx description")
}

/// The default part: 400 sources by 300 gates, never busy.
fn panel() -> Ssd16xx {
    build(&[])
}

/// One command and its parameters, the way a driver frames them: the
/// opcode with `D/C̅` low, the rest with it high.
fn cmd(dev: &Ssd16xx, opcode: u8, params: &[u8]) {
    let slave = dev.spi_slave();
    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(opcode));
    dev.set_dc(Level::High);
    for byte in params {
        exchange(&*slave, u32::from(*byte));
    }
    dev.set_dc(Level::Low);
}

/// A read command, and the `count` words the part answers.
fn read(dev: &Ssd16xx, opcode: u8, count: usize) -> Vec<u8> {
    let slave = dev.spi_slave();
    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(opcode));
    dev.set_dc(Level::High);
    let out = (0..count).map(|_| exchange(&*slave, 0) as u8).collect();
    dev.set_dc(Level::Low);
    out
}

/// Point the window and the counters at X bytes `x`, gate lines `y`.
fn window(dev: &Ssd16xx, x: (u8, u8), y: (u16, u16)) {
    let [y0l, y0h] = y.0.to_le_bytes();
    let [y1l, y1h] = y.1.to_le_bytes();
    cmd(dev, op::X_WINDOW, &[x.0, x.1]);
    cmd(dev, op::Y_WINDOW, &[y0l, y0h, y1l, y1h]);
    cmd(dev, op::X_COUNTER, &[x.0]);
    cmd(dev, op::Y_COUNTER, &[y0l, y0h]);
}

/// Whether the pixel at `(x, y)` of the picture is white.
fn white(dev: &Ssd16xx, x: u32, y: u32) -> bool {
    let (width, _) = dev.shared.geometry();
    let mut row = alloc::vec![[7u8; 3]; width as usize];
    dev.shared.read_row(y, &mut row);
    row[x as usize] == [255; 3]
}

/// How many pixels of the picture are white.
fn whites(dev: &Ssd16xx) -> usize {
    read_frame(&*dev.shared)
        .iter()
        .flatten()
        .filter(|pixel| **pixel == [255; 3])
        .count()
}

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
    edges: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
        self.edges.fetch_add(1, Ordering::Relaxed);
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }
}

/// A panel whose updates take `ticks`, with a probe on its `busy` pin.
fn timed(ticks: u64) -> (Ssd16xx, Arc<Probe>) {
    let dev = build(&[("refresh-ticks", Value::from(ticks))]);
    let id = WireIdAllocator::new().alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    dev.connect(pin::BUSY, WireSource::new(wire, id))
        .expect("the part drives busy");
    (dev, probe)
}

fn saved(dev: &Ssd16xx) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("epd", SSD16XX_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("epd", SSD16XX_CLASS.name, SSD16XX_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Ssd16xx, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load(
            "epd",
            SSD16XX_CLASS.name,
            SSD16XX_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    dev.load(&mut chunk.reader())
}

// -----------------------------------------------------------------------
// Display RAM
// -----------------------------------------------------------------------

#[test]
fn a_windowed_write_lands_at_the_counters_and_wraps_inside_the_window() {
    let dev = panel();
    // Two lines of three bytes at X bytes 2..=4, gate lines 10..=11.
    cmd(&dev, op::DATA_ENTRY, &[0x03]);
    window(&dev, (2, 4), (10, 11));
    cmd(
        &dev,
        op::WRITE_RAM,
        &[0x80, 0x00, 0x01, 0xff, 0x00, 0x00, 0x11],
    );

    let ram = dev.ram(0);
    let line = 50;
    assert_eq!(&ram[10 * line + 2..10 * line + 5], [0x11, 0x00, 0x01]);
    assert_eq!(&ram[11 * line + 2..11 * line + 5], [0xff, 0x00, 0x00]);
    // The seventh byte wrapped to the window's origin and nothing landed
    // outside the window.
    assert_eq!(ram.iter().filter(|b| **b != 0).count(), 3);
    assert_eq!((dev.registers().x, dev.registers().y), (3, 10));
    assert_eq!(dev.ram(1), alloc::vec![0; 50 * 300], "the second RAM");
    assert_eq!(dev.unlisted_commands(), Vec::<u8>::new());
}

#[test]
fn the_entry_mode_runs_either_counter_down() {
    let dev = panel();
    // Y down: a window written end-first is the same span.
    cmd(&dev, op::DATA_ENTRY, &[0x01]);
    cmd(&dev, op::X_WINDOW, &[0, 0]);
    cmd(&dev, op::Y_WINDOW, &[5, 0, 4, 0]);
    cmd(&dev, op::X_COUNTER, &[0]);
    cmd(&dev, op::Y_COUNTER, &[5, 0]);
    cmd(&dev, op::WRITE_RAM2, &[0xaa, 0x55, 0x33]);
    let ram = dev.ram(1);
    assert_eq!((ram[5 * 50], ram[4 * 50]), (0x33, 0x55));
    assert_eq!(dev.ram(0), alloc::vec![0; 50 * 300]);

    // X down, Y up.
    cmd(&dev, op::DATA_ENTRY, &[0x02]);
    cmd(&dev, op::X_WINDOW, &[6, 7]);
    cmd(&dev, op::Y_WINDOW, &[0, 0, 1, 0]);
    cmd(&dev, op::X_COUNTER, &[7]);
    cmd(&dev, op::Y_COUNTER, &[0, 0]);
    cmd(&dev, op::WRITE_RAM, &[1, 2, 3, 4]);
    let ram = dev.ram(0);
    assert_eq!(&ram[6..8], [2, 1]);
    assert_eq!(&ram[50 + 6..50 + 8], [4, 3]);
}

#[test]
fn a_sixteen_bit_y_address_reaches_past_gate_255() {
    let dev = panel();
    window(&dev, (0, 49), (0, 299));
    cmd(&dev, op::Y_COUNTER, &[0x2b, 0x01]); // 299
    cmd(&dev, op::X_COUNTER, &[49]);
    cmd(&dev, op::WRITE_RAM, &[0x5a, 0xa5]);
    let ram = dev.ram(0);
    assert_eq!(ram[299 * 50 + 49], 0x5a);
    assert_eq!(ram[0], 0xa5, "and wrapped to the window's origin");
}

#[test]
fn an_address_outside_the_ram_stores_nothing_and_reads_undriven() {
    let dev = panel();
    cmd(&dev, op::X_WINDOW, &[0, 200]);
    cmd(&dev, op::X_COUNTER, &[50]);
    cmd(&dev, op::WRITE_RAM, &[0xff]);
    assert_eq!(dev.ram(0), alloc::vec![0; 50 * 300]);
    cmd(&dev, op::X_COUNTER, &[50]);
    assert_eq!(read(&dev, op::READ_RAM, 2), [0x00, 0xff]);
}

#[test]
fn a_ram_read_answers_a_dummy_word_first_and_reads_the_selected_ram() {
    let dev = panel();
    window(&dev, (2, 4), (10, 11));
    cmd(&dev, op::WRITE_RAM, &[0x80, 0x00, 0x01]);
    window(&dev, (2, 4), (10, 11));
    cmd(&dev, op::WRITE_RAM2, &[0x12, 0x34, 0x56]);

    window(&dev, (2, 4), (10, 11));
    cmd(&dev, op::READ_OPTION, &[0x00]);
    assert_eq!(read(&dev, op::READ_RAM, 4), [0x00, 0x80, 0x00, 0x01]);
    assert_eq!(dev.registers().x, 2, "three bytes read, the counter on");
    assert_eq!(dev.registers().y, 11);

    window(&dev, (2, 4), (10, 11));
    cmd(&dev, op::READ_OPTION, &[0x01]);
    assert_eq!(read(&dev, op::READ_RAM, 3), [0x00, 0x12, 0x34]);
}

#[test]
fn peeking_at_a_read_moves_nothing_and_matches_the_next_word() {
    let dev = panel();
    window(&dev, (0, 1), (0, 0));
    cmd(&dev, op::WRITE_RAM, &[0xc3, 0x3c]);
    window(&dev, (0, 1), (0, 0));
    let slave = dev.spi_slave();
    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(op::READ_RAM));
    // With `D/C̅` still low — a wired master has not raised it yet — the
    // shift register is already loaded with the read's first word.
    assert_eq!(slave.peek(), 0x00);
    dev.set_dc(Level::High);
    for want in [0x00u32, 0xc3, 0x3c] {
        assert_eq!(slave.peek(), want);
        assert_eq!(slave.peek(), want, "a peek has no side effect");
        assert_eq!(exchange(&*slave, 0), want);
    }
    // Outside a read there is nothing on the line.
    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(op::WRITE_RAM));
    assert_eq!(slave.peek(), 0xff);
}

#[test]
fn the_pattern_fill_paints_the_whole_black_and_white_ram() {
    let dev = panel();
    cmd(&dev, op::FILL, &[0xe6]);
    assert_eq!(dev.ram(0), alloc::vec![0xff; 50 * 300]);
    assert_eq!(dev.ram(1), alloc::vec![0x00; 50 * 300]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 400 * 300);
    cmd(&dev, op::FILL, &[0x66]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 0);
    assert_eq!(dev.unlisted_commands(), Vec::<u8>::new());

    // A finer pattern is not known: recorded, and nothing filled.
    cmd(&dev, op::FILL, &[0xe0]);
    assert_eq!(dev.ram(0), alloc::vec![0x00; 50 * 300]);
    assert_eq!(dev.unlisted_commands(), [op::FILL]);
}

#[test]
fn a_regular_pattern_fill_paints_a_checkerboard_of_its_steps() {
    let dev = panel();
    // 8 gate lines by 16 sources, the first step black.
    cmd(&dev, op::FILL, &[0x01]);
    let ram = dev.ram(0);
    assert_eq!(&ram[..5], [0x00, 0x00, 0xff, 0xff, 0x00]);
    assert_eq!(&ram[7 * 50..7 * 50 + 3], [0x00, 0x00, 0xff]);
    assert_eq!(&ram[8 * 50..8 * 50 + 3], [0xff, 0xff, 0x00]);
    assert_eq!(&ram[16 * 50..16 * 50 + 3], [0x00, 0x00, 0xff]);
    // 128 lines by 8 sources, the first step white.
    cmd(&dev, op::FILL, &[0xc0]);
    let ram = dev.ram(0);
    assert_eq!(&ram[127 * 50..127 * 50 + 2], [0xff, 0x00]);
    assert_eq!(&ram[128 * 50..128 * 50 + 2], [0x00, 0xff]);
    assert_eq!(dev.ram(1), alloc::vec![0; 50 * 300], "the second RAM");
    assert_eq!(dev.unlisted_commands(), Vec::<u8>::new());
}

#[test]
fn the_second_ram_has_its_own_pattern_fill() {
    let dev = panel();
    cmd(&dev, op::FILL2, &[0xe6]);
    assert_eq!(dev.ram(1), alloc::vec![0xff; 50 * 300]);
    assert_eq!(dev.ram(0), alloc::vec![0x00; 50 * 300]);
    cmd(&dev, op::FILL2, &[0x00]);
    assert_eq!(&dev.ram(1)[..2], [0x00, 0xff]);
    // A variant-specific step size is not interpreted.
    cmd(&dev, op::FILL2, &[0x77]);
    assert_eq!(&dev.ram(1)[..2], [0x00, 0xff]);
    assert_eq!(dev.unlisted_commands(), [op::FILL2]);
}

#[test]
fn the_y_first_entry_mode_steps_down_the_window_before_across_it() {
    let dev = panel();
    cmd(&dev, op::DATA_ENTRY, &[0x07]);
    window(&dev, (2, 3), (10, 11));
    cmd(&dev, op::WRITE_RAM, &[1, 2, 3, 4, 5]);
    let ram = dev.ram(0);
    assert_eq!((ram[10 * 50 + 2], ram[11 * 50 + 2]), (5, 2));
    assert_eq!((ram[10 * 50 + 3], ram[11 * 50 + 3]), (3, 4));
    assert_eq!((dev.registers().x, dev.registers().y), (2, 11));

    // Both counters down, Y first.
    cmd(&dev, op::DATA_ENTRY, &[0x04]);
    cmd(&dev, op::X_COUNTER, &[3]);
    cmd(&dev, op::Y_COUNTER, &[11, 0]);
    cmd(&dev, op::WRITE_RAM, &[6, 7, 8]);
    let ram = dev.ram(0);
    assert_eq!(
        (ram[11 * 50 + 3], ram[10 * 50 + 3], ram[11 * 50 + 2]),
        (6, 7, 8)
    );
}

// -----------------------------------------------------------------------
// The update and the glass
// -----------------------------------------------------------------------

#[test]
fn the_update_reads_the_ram_through_its_black_and_white_option() {
    let dev = panel();
    cmd(&dev, op::FILL, &[0xe6]);
    // The red-RAM nibble leaves a black-and-white glass alone.
    cmd(&dev, op::UPDATE_CONTROL, &[0x40, 0x00]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 400 * 300);
    // Bypassed as zeros: black.
    cmd(&dev, op::UPDATE_CONTROL, &[0x04, 0x00]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 0);
    // Inverted.
    window(&dev, (0, 0), (0, 0));
    cmd(&dev, op::WRITE_RAM, &[0x0f]);
    cmd(&dev, op::UPDATE_CONTROL, &[0x08, 0x00]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 4);
    assert_eq!(dev.ram(0)[0], 0x0f, "the RAM itself is untouched");
    // A reset returns the option to normal.
    cmd(&dev, op::SW_RESET, &[]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 400 * 300 - 4);
}

#[test]
fn the_update_sequence_resets_to_every_stage_and_a_nop_is_known() {
    let dev = panel();
    assert_eq!(dev.registers().update_sequence, 0xff);
    cmd(&dev, op::UPDATE_SEQUENCE, &[0xc7]);
    cmd(&dev, op::SW_RESET, &[]);
    assert_eq!(dev.registers().update_sequence, 0xff);

    // A NOP ends a RAM write, and is no unlisted command.
    window(&dev, (0, 49), (0, 299));
    let slave = dev.spi_slave();
    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(op::WRITE_RAM));
    dev.set_dc(Level::High);
    exchange(&*slave, 0xaa);
    dev.set_dc(Level::Low);
    exchange(&*slave, u32::from(op::NOP));
    dev.set_dc(Level::High);
    exchange(&*slave, 0x55);
    assert_eq!(&dev.ram(0)[..2], [0xaa, 0x00]);
    assert_eq!(dev.unlisted_commands(), Vec::<u8>::new());
}

#[test]
fn display_ram_reaches_the_glass_only_on_an_update() {
    let dev = panel();
    window(&dev, (2, 4), (10, 11));
    cmd(&dev, op::WRITE_RAM, &[0x80, 0x00, 0x01, 0xff, 0x00, 0x00]);
    assert_eq!(dev.updates(), 0);
    assert_eq!(dev.shared.generation(), 0);
    assert_eq!(whites(&dev), 0, "nothing on the glass before an update");

    cmd(&dev, op::UPDATE_SEQUENCE, &[0xcf]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(dev.registers().update_sequence, 0xcf);
    assert_eq!(dev.shared.generation(), 1);
    assert_eq!(dev.shared.geometry(), (400, 300));
    // X byte 2 bit 7 is source 16; byte 4 bit 0 is source 39.
    assert!(white(&dev, 16, 10) && !white(&dev, 17, 10) && white(&dev, 39, 10));
    assert!((16..24).all(|x| white(&dev, x, 11)) && !white(&dev, 24, 11));
    assert_eq!(whites(&dev), 10);

    // More RAM writes leave the glass and its generation alone.
    cmd(&dev, op::FILL, &[0xe6]);
    assert_eq!(whites(&dev), 10);
    assert_eq!(dev.shared.generation(), 1);
    assert_eq!(dev.glass().iter().filter(|b| **b != 0).count(), 3);
}

#[test]
fn the_second_ram_never_reaches_the_glass() {
    let dev = panel();
    window(&dev, (0, 49), (0, 299));
    cmd(&dev, op::WRITE_RAM2, &[0xff; 64]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 0);
}

#[test]
fn a_transposed_interleaved_panel_turns_the_picture() {
    let dev = build(&[
        ("mount", Value::from("transposed")),
        ("gate-order", Value::from("interleaved")),
    ]);
    assert_eq!(dev.shared.geometry(), (300, 400));
    window(&dev, (2, 4), (10, 11));
    cmd(&dev, op::WRITE_RAM, &[0x80, 0x00, 0x01, 0xff, 0x00, 0x00]);
    cmd(&dev, op::ACTIVATE, &[]);
    // Gate 10 is even: column 300 - 1 - 5. Gate 11 is odd: column 5.
    // X byte 2 bit 7 is source 16, which is now row 16.
    assert!(white(&dev, 294, 16) && !white(&dev, 294, 17) && white(&dev, 294, 39));
    assert!((16..24).all(|y| white(&dev, 5, y)) && !white(&dev, 5, 24));
    assert_eq!(whites(&dev), 10);
}

#[test]
fn an_interleaved_gate_order_visits_every_gate_once() {
    for gates in [1u32, 2, 7, 300] {
        let mut seen = alloc::vec![false; gates as usize];
        for at in 0..gates {
            let gate = GateOrder::Interleaved.gate(at, gates) as usize;
            assert!(!core::mem::replace(&mut seen[gate], true));
        }
    }
    // Odd lines forward, then even lines backward.
    let order: Vec<u32> = (0..6)
        .map(|at| GateOrder::Interleaved.gate(at, 6))
        .collect();
    assert_eq!(order, [1, 3, 5, 4, 2, 0]);
}

#[test]
fn a_short_row_buffer_is_filled_as_far_as_it_goes_and_a_row_past_the_end_is_left() {
    let dev = panel();
    cmd(&dev, op::FILL, &[0xe6]);
    cmd(&dev, op::ACTIVATE, &[]);
    let mut row = [[7u8; 3]; 4];
    dev.shared.read_row(0, &mut row);
    assert_eq!(row, [[255; 3]; 4]);
    let mut row = [[7u8; 3]; 4];
    dev.shared.read_row(300, &mut row);
    assert_eq!(row, [[7; 3]; 4]);
}

// -----------------------------------------------------------------------
// BUSY and time
// -----------------------------------------------------------------------

#[test]
fn an_update_holds_busy_high_for_the_refresh_time() {
    let (dev, probe) = timed(100);
    assert!(dev.is_runnable(), "it counts the wait on its clock");
    assert!(!probe.high());
    assert_eq!(read(&dev, op::STATUS, 1), [0x00]);

    cmd(&dev, op::FILL, &[0xe6]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert!(probe.high(), "the pin rises with the command");
    assert!(dev.busy());
    assert_eq!(whites(&dev), 400 * 300, "the frame is latched at once");
    assert_eq!(read(&dev, op::STATUS, 1), [STATUS_BUSY]);

    dev.run(Budget::of(99));
    assert!(probe.high());
    dev.run(Budget::of(1));
    assert!(!probe.high());
    assert_eq!(read(&dev, op::STATUS, 1), [0x00]);
    assert_eq!(probe.edges.load(Ordering::Relaxed), 2);

    // Idle time does not bank against the next update.
    dev.run(Budget::of(1000));
    cmd(&dev, op::ACTIVATE, &[]);
    dev.run(Budget::of(50));
    assert!(probe.high());
    // A second activation mid-refresh restarts the wait.
    cmd(&dev, op::ACTIVATE, &[]);
    dev.run(Budget::of(99));
    assert!(probe.high());
    dev.run(Budget::of(1));
    assert!(!probe.high());
}

#[test]
fn a_panel_with_no_refresh_time_is_never_busy_and_asks_for_no_clock() {
    let (dev, probe) = timed(0);
    assert!(!dev.is_runnable());
    cmd(&dev, op::ACTIVATE, &[]);
    assert!(!dev.busy() && !probe.high());
    assert_eq!(probe.edges.load(Ordering::Relaxed), 0);
    assert_eq!(read(&dev, op::STATUS, 1), [0x00]);
    assert_eq!(dev.updates(), 1);
}

// -----------------------------------------------------------------------
// Registers and storage
// -----------------------------------------------------------------------

#[test]
fn the_temperature_register_reads_back_and_survives_a_reset() {
    let dev = panel();
    cmd(&dev, op::TEMP_WRITE, &[10]);
    assert_eq!(read(&dev, op::TEMP_READ, 2), [10, 10]);
    cmd(&dev, op::SW_RESET, &[]);
    assert_eq!(dev.temperature(), 10);
    assert_eq!(read(&dev, op::TEMP_READ, 1), [10]);
}

#[test]
fn the_identification_reads_zeros() {
    let dev = panel();
    assert_eq!(read(&dev, op::READ_ID, 11), [0; 11]);
    assert_eq!(dev.unlisted_commands(), Vec::<u8>::new());
}

#[test]
fn the_setup_commands_are_stored_and_change_nothing() {
    let dev = panel();
    let before = dev.registers();
    cmd(&dev, op::DRIVER_OUTPUT, &[0x2b, 0x01, 0x00]);
    cmd(&dev, op::SOFT_START, &[1, 2, 3, 4, 5]);
    cmd(&dev, op::TEMP_SENSOR, &[0x80]);
    cmd(&dev, op::UPDATE_CONTROL, &[0x40, 0x00]);
    cmd(&dev, op::SETUP_37, &[9; 12]);
    cmd(&dev, op::BORDER, &[0x05]);
    cmd(&dev, op::SETUP_3F, &[0x22]);
    let regs = dev.registers();
    assert_eq!(regs.kept(op::DRIVER_OUTPUT), Some(&[0x2b, 0x01, 0x00][..]));
    assert_eq!(regs.kept(op::SOFT_START), Some(&[1, 2, 3, 4, 5][..]));
    assert_eq!(
        regs.kept(op::SETUP_37),
        Some(&[9; 8][..]),
        "the first eight"
    );
    assert_eq!(regs.kept(op::BORDER), Some(&[0x05][..]));
    assert_eq!(regs.kept(op::DATA_ENTRY), None);
    assert_eq!(
        Registers {
            setup: before.setup,
            ..regs
        },
        before
    );
    assert_eq!(dev.unlisted_commands(), Vec::<u8>::new());

    // Sent again, a command's parameters start again.
    cmd(&dev, op::DRIVER_OUTPUT, &[0x7f]);
    assert_eq!(dev.registers().kept(op::DRIVER_OUTPUT), Some(&[0x7f][..]));
}

#[test]
fn a_command_the_model_does_not_know_is_recorded_and_ignored() {
    let dev = panel();
    let before = (dev.registers(), dev.ram(0));
    cmd(&dev, 0x10, &[0x01]);
    cmd(&dev, 0x03, &[1, 2, 3]);
    cmd(&dev, 0x10, &[0x00]);
    assert_eq!(dev.unlisted_commands(), [0x03, 0x10]);
    assert_eq!((dev.registers(), dev.ram(0)), before);
    // And the part still answers.
    cmd(&dev, op::TEMP_WRITE, &[3]);
    assert_eq!(read(&dev, op::TEMP_READ, 1), [3]);
}

#[test]
fn a_data_word_with_no_command_in_progress_is_ignored() {
    let dev = panel();
    dev.set_dc(Level::High);
    assert_eq!(exchange(&*dev.spi_slave(), 0x55), 0xff);
    assert_eq!(dev.ram(0), alloc::vec![0; 50 * 300]);
}

// -----------------------------------------------------------------------
// Reset
// -----------------------------------------------------------------------

/// A panel with every register off its default and a picture in both
/// RAMs and on the glass.
fn disturbed(dev: &Ssd16xx) {
    cmd(dev, op::DATA_ENTRY, &[0x01]);
    window(dev, (2, 4), (11, 10));
    cmd(dev, op::WRITE_RAM, &[0x81, 0x42]);
    cmd(dev, op::WRITE_RAM2, &[0x24]);
    cmd(dev, op::READ_OPTION, &[0x01]);
    cmd(dev, op::UPDATE_SEQUENCE, &[0xf7]);
    cmd(dev, op::BORDER, &[0x05]);
    cmd(dev, op::ACTIVATE, &[]);
}

#[test]
fn a_software_reset_restores_the_registers_and_keeps_both_rams_and_the_glass() {
    let dev = panel();
    disturbed(&dev);
    assert_ne!(dev.registers(), Registers::new(50, 300));
    let (ram, ram2, glass) = (dev.ram(0), dev.ram(1), dev.glass());
    assert!(glass.iter().any(|b| *b != 0));

    cmd(&dev, op::SW_RESET, &[]);
    let regs = dev.registers();
    assert_eq!(regs, Registers::new(50, 300));
    assert_eq!(
        (regs.entry, regs.x_window, regs.y_window),
        (3, (0, 49), (0, 299))
    );
    assert_eq!((dev.ram(0), dev.ram(1), dev.glass()), (ram, ram2, glass));
    assert_eq!(dev.updates(), 1);
}

#[test]
fn the_reset_pin_resets_on_its_falling_edge_and_the_bus_is_ignored_while_it_is_low() {
    let (dev, probe) = timed(100);
    disturbed(&dev);
    assert!(probe.high());
    let glass = dev.glass();
    // A RAM write is open when the pin falls.
    cmd(&dev, op::WRITE_RAM, &[]);

    let res = Device::sink(&dev, pin::RES, &[]).expect("the part has a reset pin");
    assert_eq!(res.line, pin::RES_LINE);
    res.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::Low);
    assert_eq!(dev.registers(), Registers::new(50, 300));
    assert_eq!(dev.glass(), glass);
    assert!(!probe.high(), "the update's wait is over");

    // Held in reset, the part hears nothing and drives nothing.
    dev.set_dc(Level::High);
    assert_eq!(exchange(&*dev.spi_slave(), 0xff), 0xff, "no open write");
    cmd(&dev, op::DATA_ENTRY, &[0x00]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(read(&dev, op::READ_ID, 1), [0xff]);
    assert_eq!(dev.spi_slave().peek(), 0xff);
    assert_eq!(dev.registers(), Registers::new(50, 300));
    assert_eq!(dev.updates(), 1);

    res.sink
        .set_level(WireId::new(1), pin::RES_LINE, Level::High);
    cmd(&dev, op::DATA_ENTRY, &[0x00]);
    assert_eq!(dev.registers().entry, 0x00);
    assert_eq!(read(&dev, op::READ_ID, 1), [0x00]);
}

#[test]
fn a_board_reset_keeps_the_picture_and_drops_busy() {
    let (dev, probe) = timed(100);
    disturbed(&dev);
    let (ram, glass) = (dev.ram(0), dev.glass());
    Device::reset(&dev, ResetKind::Cold);
    assert_eq!(dev.registers(), Registers::new(50, 300));
    assert_eq!((dev.ram(0), dev.glass()), (ram, glass));
    assert!(!dev.busy() && !probe.high());
}

// -----------------------------------------------------------------------
// The pins
// -----------------------------------------------------------------------

#[test]
fn the_dc_pin_decides_whether_a_word_is_a_command() {
    let dev = panel();
    let slave = dev.spi_slave();
    assert_eq!(slave.format().bits, 8);
    assert_eq!(slave.format().mode, Mode::Mode0);
    assert_eq!(slave.format().order, BitOrder::MsbFirst);

    let dc = Device::sink(&dev, pin::DC, &[]).expect("the part has a D/C pin");
    dc.sink.set_level(WireId::new(1), pin::DC_LINE, Level::Low);
    exchange(&*slave, u32::from(op::WRITE_RAM));
    dc.sink.set_level(WireId::new(1), pin::DC_LINE, Level::High);
    // The same byte value, now as data.
    exchange(&*slave, u32::from(op::WRITE_RAM));
    assert_eq!(dev.ram(0)[0], op::WRITE_RAM);
    assert_eq!(dev.registers().x, 1);
}

#[test]
fn a_frame_clocked_bit_by_bit_through_the_pins_reads_back_on_miso() {
    let dev = panel();
    let pins = Arc::clone(dev.pins());
    // One word, Mode 0, most significant bit first; MISO is sampled on
    // the rising edge.
    let word = |out: u8| -> u8 {
        let mut back = 0u8;
        for bit in (0..8).rev() {
            pins.drive(spi_pin::MOSI, Level::from_bool(out >> bit & 1 != 0));
            back = back << 1 | u8::from(pins.miso_level().is_high());
            pins.drive(spi_pin::SCK, Level::High);
            pins.drive(spi_pin::SCK, Level::Low);
        }
        back
    };
    pins.drive(spi_pin::SCK, Level::Low);
    pins.drive(spi_pin::CS, Level::Low);
    dev.set_dc(Level::Low);
    word(op::WRITE_RAM);
    dev.set_dc(Level::High);
    word(0xa7);
    word(0x19);
    dev.set_dc(Level::Low);
    word(op::X_COUNTER);
    dev.set_dc(Level::High);
    word(0);
    dev.set_dc(Level::Low);
    word(op::READ_RAM);
    dev.set_dc(Level::High);
    assert_eq!([word(0), word(0), word(0)], [0x00, 0xa7, 0x19]);
    pins.drive(spi_pin::CS, Level::High);
}

#[test]
fn the_part_drives_busy_and_miso_and_refuses_any_other_output() {
    let dev = panel();
    let id = WireIdAllocator::new().alloc();
    let wire = || Wire::builder().source(id).build_shared();
    assert!(dev.connect(pin::BUSY, WireSource::new(wire(), id)).is_ok());
    assert!(
        dev.connect(spi_pin::MISO_NAME, WireSource::new(wire(), id))
            .is_ok()
    );
    let err = dev
        .connect(pin::DC, WireSource::new(wire(), id))
        .expect_err("dc is an input");
    assert!(err.to_string().contains("busy"));
    assert!(Device::sink(&dev, pin::BUSY, &[]).is_none());
    for input in [spi_pin::SCK_NAME, spi_pin::MOSI_NAME, spi_pin::CS_NAME] {
        assert!(Device::sink(&dev, input, &[]).is_some());
    }
}

// -----------------------------------------------------------------------
// Descriptions
// -----------------------------------------------------------------------

#[test]
fn a_description_that_cannot_be_a_panel_is_refused() {
    let bad = |list: &[(&str, Value)]| -> String {
        Ssd16xx::new(&props(list))
            .expect_err("this description is not a part")
            .to_string()
    };
    assert!(bad(&[("sources", Value::from(396u64))]).contains("bytes"));
    assert!(bad(&[("sources", Value::from(0u64))]).contains("sources"));
    assert!(bad(&[("sources", Value::from(4096u64))]).contains("sources"));
    assert!(bad(&[("gates", Value::from(0u64))]).contains("gates"));
    assert!(bad(&[("mount", Value::from("sideways"))]).contains("mount"));
    assert!(bad(&[("gate-order", Value::from("random"))]).contains("gate-order"));
    assert!(bad(&[("cs", Value::from(99u64))]).contains("cs"));
    assert!(bad(&[("width", Value::from(400u64))]).contains("width"));
}

#[test]
fn the_geometry_follows_the_properties() {
    let dev = build(&[
        ("sources", Value::from(128u64)),
        ("gates", Value::from(296u64)),
    ]);
    assert_eq!(dev.panel_size(), (128, 296));
    assert_eq!(dev.shared.geometry(), (128, 296));
    assert_eq!(dev.ram(0).len(), 16 * 296);
    assert_eq!(dev.registers().x_window, (0, 15));
    assert_eq!(dev.registers().y_window, (0, 295));
    cmd(&dev, op::FILL, &[0xe6]);
    cmd(&dev, op::ACTIVATE, &[]);
    assert_eq!(whites(&dev), 128 * 296);
}

#[test]
fn the_class_builds_from_a_description_and_joins_its_bus() {
    let p = props(&[("bus", Value::from("spi0")), ("cs", Value::from(1u64))]);
    let dev = (SSD16XX_CLASS.construct)(&p).expect("the class builds");
    assert_eq!(dev.class().name, "solomon.ssd16xx");
    assert_eq!(SSD16XX_CLASS.version, STATE_VERSION);
    let built = (SSD16XX_PANEL.construct)(&p).expect("the panel half builds");
    assert_eq!(built.panel.geometry(), (400, 300));
    let s = schema();
    for name in ["sck", "mosi", "cs", "miso", "dc", "res", "busy"] {
        assert!(s.port_named(name).is_some(), "{name}");
    }
    for spec in SSD16XX_CLASS.properties {
        assert!(!spec.required, "{}", spec.name);
    }
}

// -----------------------------------------------------------------------
// Snapshots
// -----------------------------------------------------------------------

#[test]
fn a_snapshot_round_trips_both_rams_the_glass_and_an_update_in_progress() {
    let list = [
        ("refresh-ticks", Value::from(100u64)),
        ("mount", Value::from("transposed")),
    ];
    let dev = build(&list);
    disturbed(&dev);
    cmd(&dev, op::TEMP_WRITE, &[10]);
    cmd(&dev, op::FILL, &[0xe6]);
    cmd(&dev, 0x10, &[0x01]);
    dev.advance(40);
    // A RAM write halfway through its line: a snapshot taken here has to
    // resume it.
    window(&dev, (0, 3), (20, 21));
    dev.set_dc(Level::Low);
    exchange(&*dev.spi_slave(), u32::from(op::WRITE_RAM));
    dev.set_dc(Level::High);
    exchange(&*dev.spi_slave(), 0x0f);

    let bytes = saved(&dev);
    let other = build(&list);
    restore(&other, &bytes).unwrap();
    let original = dev.shared.core.lock().state.clone();
    assert_eq!(other.shared.core.lock().state, original);
    assert_eq!(other.glass(), dev.glass());
    assert_eq!(read_frame(&*other.shared), read_frame(&*dev.shared));
    assert_eq!(other.shared.generation(), dev.shared.generation());
    assert_eq!(saved(&other), bytes);

    // The open write and the update's wait both carry on.
    other.set_dc(Level::High);
    for d in [&dev, &other] {
        exchange(&*d.spi_slave(), 0xf0);
        d.advance(59);
        assert!(d.busy());
        d.advance(1);
        assert!(!d.busy());
    }
    assert_eq!(other.ram(0)[20 * 50 + 1], 0xf0);
    assert_eq!(saved(&other), saved(&dev));
}

#[test]
fn a_snapshot_of_another_panel_is_refused() {
    let small = build(&[("gates", Value::from(100u64))]);
    let err = restore(&panel(), &saved(&small)).expect_err("a different RAM");
    assert!(err.to_string().contains("RAM"));
}

#[test]
fn loading_a_snapshot_puts_busy_back_on_the_pin() {
    let (dev, _) = timed(100);
    cmd(&dev, op::ACTIVATE, &[]);
    let (other, probe) = timed(100);
    assert!(!probe.high());
    restore(&other, &saved(&dev)).unwrap();
    assert!(probe.high());
}
