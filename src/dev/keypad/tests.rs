use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Pull, Wire, WireIdAllocator};

/// A keypad and the nets around it: one wire per conductor, each with a
/// pull-up, each carrying an external driver the test can move.
struct Board {
    keypad: Keypad,
    /// The external driver of each conductor — the MCU's pin.
    outside: Vec<WireSource>,
    /// The nets, so a test can ask what a conductor is actually at.
    nets: Vec<Arc<Wire>>,
    rows: usize,
}

impl Board {
    fn new(rows: usize, cols: usize, diodes: bool) -> Board {
        Board::with_props(
            Props::new()
                .with("rows", rows as u64)
                .with("cols", cols as u64)
                .with("diodes", diodes),
        )
    }

    fn with_props(props: Props) -> Board {
        let keypad = Keypad::new(&props).expect("a well-formed keypad");
        let (rows, cols) = (keypad.keys.rows(), keypad.keys.cols());
        let ids = WireIdAllocator::new();
        let mut outside = Vec::new();
        let mut nets = Vec::new();
        for line in 0..rows + cols {
            let port = if line < rows {
                format!("{ROW_PORT}{line}")
            } else {
                format!("{COL_PORT}{}", line - rows)
            };
            // Two sources: the keypad's contact and the scan driving the
            // line, on a net with the board's pull-up. Exactly what a
            // `wire … { pull = "up" }` statement builds.
            let (mine, theirs) = (ids.alloc(), ids.alloc());
            let sink = keypad
                .sink(&port, &[mine, theirs])
                .expect("every conductor is an input");
            assert_eq!(sink.line, line as u32, "the pin knows which conductor");
            let wire = Wire::builder()
                .sources(&[mine, theirs])
                .sink_weak(Arc::downgrade(&sink.sink), sink.line)
                .resolved(Pull::Up)
                .build_shared();
            keypad
                .connect(&port, WireSource::new(Arc::clone(&wire), mine))
                .expect("every conductor is an output too");
            outside.push(WireSource::new(Arc::clone(&wire), theirs));
            nets.push(wire);
        }
        // The realize sweep.
        keypad.announce(ROW_PORT);
        Board {
            keypad,
            outside,
            nets,
            rows,
        }
    }

    /// Drive row `r`, as a scan does: low to select it, Hi-Z to let the
    /// pull-up have it.
    fn drive_row(&self, r: usize, drive: Drive) {
        self.outside[Keys::row_line(r)].drive(drive);
    }

    /// The same for a column, for the symmetric scan.
    fn drive_col(&self, c: usize, drive: Drive) {
        self.outside[Keys::col_line(self.rows, c)].drive(drive);
    }

    fn row(&self, r: usize) -> Level {
        self.nets[Keys::row_line(r)].resolve_net()
    }

    fn col(&self, c: usize) -> Level {
        self.nets[Keys::col_line(self.rows, c)].resolve_net()
    }

    fn press(&self, r: usize, c: usize, down: bool) {
        let index = self
            .keypad
            .keys
            .index_at(r, c)
            .expect("a key of this matrix");
        self.keypad.keys.set(index, down);
    }

    /// The device's own snapshot, byte for byte.
    fn image(&self) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("pad", CLASS_NAME).expect("a fresh shape");
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w
                .chunk("pad", CLASS_NAME, STATE_VERSION)
                .expect("the only chunk");
            Device::save(&self.keypad, &mut chunk).expect("a keypad saves");
        }
        w.to_vec().expect("a complete image")
    }
}

/// FNV-1a, so "the same state hash" is a hash rather than a memcmp.
fn hash(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in bytes {
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x100_0000_01b3);
    }
    h
}

#[test]
fn a_pressed_key_pulls_its_column_low_only_while_its_row_is_driven_low() {
    let board = Board::new(4, 3, false);
    board.press(1, 2, true);

    board.drive_row(1, Drive::Low);
    assert_eq!(board.col(2), Level::Low, "row 1 is low and (1,2) is held");
    assert_eq!(board.col(0), Level::High, "nothing joins row 1 to col 0");
    assert_eq!(board.col(1), Level::High, "nor to col 1");

    board.drive_row(1, Drive::HiZ);
    board.drive_row(0, Drive::Low);
    assert_eq!(
        board.col(2),
        Level::High,
        "the key is on row 1, and row 1 is no longer selected"
    );
    assert_eq!(board.col(0), Level::High);
    assert_eq!(board.col(1), Level::High);
}

#[test]
fn nothing_pressed_reads_all_columns_high_through_the_pull_ups() {
    let board = Board::new(4, 3, false);
    for r in 0..4 {
        board.drive_row(r, Drive::Low);
        for c in 0..3 {
            assert_eq!(board.col(c), Level::High, "row {r}, col {c}");
        }
        board.drive_row(r, Drive::HiZ);
    }
}

#[test]
fn two_keys_in_one_column_are_both_readable_in_their_own_row_scan() {
    let board = Board::new(4, 3, false);
    board.press(0, 1, true);
    board.press(2, 1, true);

    board.drive_row(0, Drive::Low);
    assert_eq!(board.col(1), Level::Low, "(0,1) is held");
    board.drive_row(0, Drive::HiZ);

    board.drive_row(1, Drive::Low);
    assert_eq!(board.col(1), Level::High, "nothing is held on row 1");
    board.drive_row(1, Drive::HiZ);

    board.drive_row(2, Drive::Low);
    assert_eq!(board.col(1), Level::Low, "(2,1) is held");
    board.drive_row(2, Drive::HiZ);
}

#[test]
fn three_corners_of_a_rectangle_ghost_the_fourth_without_diodes_and_not_with_them() {
    for diodes in [false, true] {
        let board = Board::new(4, 3, diodes);
        board.press(0, 0, true);
        board.press(0, 1, true);
        board.press(1, 0, true);

        board.drive_row(1, Drive::Low);
        assert_eq!(board.col(0), Level::Low, "(1,0) is really held");
        assert_eq!(
            board.col(1).is_low(),
            !diodes,
            "the fourth corner is a ghost exactly when there are no diodes"
        );
    }
}

#[test]
fn a_column_scan_reads_the_rows_the_same_way_round() {
    // The matrix is symmetric without diodes: a firmware may drive a column
    // and read the rows.
    let board = Board::new(4, 3, false);
    board.press(2, 1, true);

    board.drive_col(1, Drive::Low);
    assert_eq!(board.row(2), Level::Low, "(2,1) shorts col 1 to row 2");
    assert_eq!(board.row(0), Level::High);
    assert_eq!(board.row(3), Level::High);
}

#[test]
fn a_diode_stops_a_column_from_pulling_a_row_down() {
    let board = Board::new(4, 3, true);
    board.press(2, 1, true);
    board.drive_col(1, Drive::Low);
    assert_eq!(
        board.row(2),
        Level::High,
        "current flows row to column only, so a column scan reads nothing"
    );
}

#[test]
fn releasing_a_key_lets_the_pull_up_have_the_column_back() {
    let board = Board::new(4, 3, false);
    board.drive_row(1, Drive::Low);
    board.press(1, 2, true);
    assert_eq!(board.col(2), Level::Low);
    board.press(1, 2, false);
    assert_eq!(board.col(2), Level::High, "the contact opened");
}

#[test]
fn the_device_never_drives_a_conductor_high() {
    let board = Board::new(2, 2, false);
    board.press(0, 0, true);
    board.drive_row(0, Drive::Low);
    let driving = board.keypad.keys.state.lock().driving.clone();
    for (line, drive) in driving.iter().enumerate() {
        assert!(
            matches!(drive, Drive::Low | Drive::HiZ),
            "line {line} is a switch contact, not an output stage: {drive:?}"
        );
    }
}

#[test]
fn a_key_can_be_named_by_a_layout_and_pressed_by_name() {
    let board = Board::with_props(
        Props::new()
            .with("rows", 2u64)
            .with("cols", 2u64)
            .with("layout", "1,2,ok,cancel"),
    );
    assert_eq!(board.keypad.keys.index_of("ok"), Some(2));
    assert_eq!(board.keypad.keys.name_of(3).as_deref(), Some("cancel"));
    board.drive_row(1, Drive::Low);
    assert!(board.keypad.keys.press("ok", true), "`ok` is a key");
    assert_eq!(board.col(0), Level::Low, "`ok` is the key at (1,0)");
    assert!(!board.keypad.keys.press("nope", true), "and `nope` is not");
}

#[test]
fn without_a_layout_a_key_is_named_by_its_coordinates() {
    let board = Board::new(4, 3, false);
    assert_eq!(board.keypad.keys.name_of(5).as_deref(), Some("1,2"));
    assert_eq!(board.keypad.keys.index_of("1,2"), Some(5));
    assert_eq!(board.keypad.keys.index_of("9,9"), None);
}

#[test]
fn a_layout_of_the_wrong_length_or_with_a_repeat_is_refused() {
    let short = Props::new()
        .with("rows", 2u64)
        .with("cols", 2u64)
        .with("layout", "a,b,c");
    assert!(Keypad::new(&short).is_err(), "three names, four keys");
    let repeat = Props::new()
        .with("rows", 2u64)
        .with("cols", 2u64)
        .with("layout", "a,b,a,c");
    assert!(Keypad::new(&repeat).is_err(), "`a` picks out two keys");
}

#[test]
fn the_whole_held_state_travels_as_a_bitmap() {
    let board = Board::new(4, 3, false);
    board.set_mask_for_test();
    assert!(board.keypad.keys.pressed(0));
    assert!(board.keypad.keys.pressed(11));
    assert!(!board.keypad.keys.pressed(1));
    assert_eq!(board.keypad.keys.get(), alloc::vec![0x01, 0x08]);
}

impl Board {
    fn set_mask_for_test(&self) {
        // Bit 0 and bit 11 of a twelve-key matrix.
        self.keypad.keys.set_mask(&[0x01, 0x08]);
    }
}

#[test]
fn a_bouncing_press_toggles_the_column_before_settling() {
    let board = Board::with_props(
        Props::new()
            .with("rows", 2u64)
            .with("cols", 2u64)
            .with("bounce", 3u64)
            .with("bounce-time", 10u64),
    );
    assert!(board.keypad.is_lazy(), "a bouncing keypad takes time");
    board.drive_row(0, Drive::Low);
    board.press(0, 1, true);

    // The first make is real, and the chatter follows it.
    assert_eq!(board.col(1), Level::Low, "the contact closed");
    assert_eq!(board.keypad.next_event_tick(), Some(10));

    board.keypad.advance_to(10);
    assert_eq!(board.col(1), Level::High, "and bounced open");
    board.keypad.advance_to(20);
    assert_eq!(board.col(1), Level::Low, "and shut again");
    board.keypad.advance_to(30);
    assert_eq!(
        board.col(1),
        Level::Low,
        "and settled where it was asked to"
    );
    assert_eq!(
        board.keypad.next_event_tick(),
        None,
        "with nothing left in flight"
    );
    assert_eq!(board.keypad.current_tick(), 30);
    assert_eq!(
        board.keypad.keys.get(),
        board.keypad.keys.contacts(),
        "a settled contact is where the host put it"
    );
}

#[test]
fn a_clean_keypad_takes_no_time_and_needs_no_clock() {
    let board = Board::new(2, 2, false);
    assert!(
        !board.keypad.is_lazy(),
        "with `bounce = 0` there is nothing to schedule, so the realizer asks for no clock"
    );
    assert_eq!(board.keypad.next_event_tick(), None);
}

#[test]
fn bounce_without_an_interval_is_refused() {
    let props = Props::new()
        .with("rows", 2u64)
        .with("cols", 2u64)
        .with("bounce", 4u64);
    assert!(
        Keypad::new(&props).is_err(),
        "every transition at one tick is one transition"
    );
}

#[test]
fn a_geometry_outside_the_limits_is_refused() {
    for props in [
        Props::new().with("rows", 0u64).with("cols", 3u64),
        Props::new().with("rows", 17u64).with("cols", 3u64),
        Props::new().with("rows", 3u64).with("cols", 17u64),
        Props::new().with("cols", 3u64),
    ] {
        assert!(Keypad::new(&props).is_err(), "{props:?}");
    }
}

#[test]
fn a_snapshot_round_trip_reaches_an_identical_state_hash() {
    let saved = Board::with_props(
        Props::new()
            .with("rows", 4u64)
            .with("cols", 3u64)
            .with("bounce", 3u64)
            .with("bounce-time", 10u64),
    );
    saved.drive_row(1, Drive::Low);
    saved.press(1, 2, true);
    saved.press(0, 0, true);
    saved.keypad.advance_to(10);
    let first = saved.image();

    let restored = Board::with_props(
        Props::new()
            .with("rows", 4u64)
            .with("cols", 3u64)
            .with("bounce", 3u64)
            .with("bounce-time", 10u64),
    );
    restored.drive_row(1, Drive::Low);
    let reader = StateReader::new(&first).expect("a well-formed image");
    let chunk = reader
        .load("pad", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("the keypad's own chunk");
    Device::load(&restored.keypad, &mut chunk.reader()).expect("a keypad loads");

    assert_eq!(
        hash(&restored.image()),
        hash(&first),
        "the same keypad, bit for bit"
    );
    // And it is a live keypad, not just the same bytes: the restored
    // bounce runs out where the saved one would have.
    restored.keypad.advance_to(20);
    restored.keypad.advance_to(30);
    assert_eq!(restored.col(2), Level::Low, "(1,2) settled held");
    assert_eq!(restored.keypad.next_event_tick(), None);
}

#[test]
fn a_reset_settles_a_bouncing_contact_without_lifting_a_thumb() {
    let board = Board::with_props(
        Props::new()
            .with("rows", 2u64)
            .with("cols", 2u64)
            .with("bounce", 5u64)
            .with("bounce-time", 4u64),
    );
    board.drive_row(0, Drive::Low);
    board.press(0, 1, true);
    board.keypad.advance_to(4);
    assert_eq!(board.col(1), Level::High, "mid-bounce");

    board.keypad.reset(ResetKind::Cold);
    assert!(board.keypad.keys.pressed(1), "the key is still held");
    assert_eq!(board.col(1), Level::Low, "and the contact settled closed");
    assert_eq!(board.keypad.next_event_tick(), None);
}

#[test]
fn two_devices_may_share_one_host_keypad_only_if_they_agree_about_it() {
    let hosts = Arc::new(crate::core::hosts::HostObjects::new());
    let props = |cols: u64| {
        Props::new()
            .with("rows", 4u64)
            .with("cols", cols)
            .with_hosts(Arc::clone(&hosts))
    };
    let first = Keypad::new(&props(3)).expect("the first opens it");
    assert!(Keypad::new(&props(3)).is_ok(), "the second agrees");
    assert!(
        Keypad::new(&props(4)).is_err(),
        "and the third describes a different keypad"
    );
    drop(first);
}

#[test]
fn a_recorded_movement_is_two_bytes_and_lands_on_the_matrix() {
    use crate::core::record::InputSink;
    let keys = Arc::new(Keys::new());
    keys.configure(&Geometry {
        rows: 4,
        cols: 3,
        diodes: false,
        bounce: 0,
        bounce_ticks: 0,
        names: Vec::new(),
    })
    .expect("a fresh keypad");
    let sink: Arc<dyn InputSink> = keys::sink(&keys);

    assert_eq!(keys::RECORD_BYTES, 2);
    sink.deliver(&[5, 1, 0, 1]);
    assert!(
        keys.pressed(5) && keys.pressed(0),
        "two movements, in order"
    );
    sink.deliver(&[5, 0]);
    assert!(!keys.pressed(5) && keys.pressed(0), "and one release");
    // Untrusted input: a recording made against a bigger keypad must not
    // abort the replay.
    sink.deliver(&[200, 1]);
    sink.deliver(&[7]);
    assert_eq!(keys.get(), alloc::vec![0x01, 0x00]);
}
