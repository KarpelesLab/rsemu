use super::*;

/// Raise the latch line and drop it again, spanning a put cycle.
///
/// What every read routine does — `LDA #1 / STA $4016 / LDA #0 / STA
/// $4016` puts several cycles between the two writes — so the pads are
/// sampled. The one-cycle pulse that does *not* sample them has its own
/// test.
fn strobe(p: &NesPorts) {
    p.shared.write_strobe(1, 10);
    p.shared.write_strobe(0, 14);
}
use crate::core::space::AddressSpace;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// A device on a pad port of its own.
///
/// Nothing here needs a unique name any more: a pad built this way is
/// private to the caller, and one built from `Props` belongs to whichever
/// build's host objects the `Props` was read against.
fn ports(name: &str) -> NesPorts {
    NesPorts::with_pad(Arc::new(Pad::new()), String::from(name))
}

/// Strobe high then low, then read eight bits out of port 1.
fn sequence(p: &NesPorts) -> u8 {
    strobe(p);
    let mut out = 0u8;
    for _ in 0..8 {
        out = (out << 1) | (p.shared.read_port(0, 0x40, true) & 1);
    }
    out
}

#[test]
fn the_shift_register_reports_the_buttons_a_first() {
    let p = ports("test-order");
    p.pad().set(0, buttons::START | buttons::RIGHT);
    // Read back in the order the hardware shifts: the byte reassembles
    // exactly as it was handed in, which is the whole contract of the bit
    // order in `buttons`.
    assert_eq!(sequence(&p), buttons::START | buttons::RIGHT);

    p.pad().set(0, buttons::A);
    assert_eq!(sequence(&p), buttons::A);
    p.pad().set(0, buttons::NONE);
    assert_eq!(sequence(&p), 0);
}

#[test]
fn an_official_pad_reads_one_after_the_eighth_read() {
    let p = ports("test-ninth");
    p.pad().set(0, buttons::NONE);
    strobe(&p);
    for _ in 0..8 {
        assert_eq!(p.shared.read_port(0, 0x40, true) & 1, 0);
    }
    // The 4021's serial input is tied high on an NES pad, so everything
    // after the eighth clock is a 1. Software counts pads with this.
    for _ in 0..4 {
        assert_eq!(p.shared.read_port(0, 0x40, true) & 1, 1);
    }
}

#[test]
fn a_high_strobe_reloads_forever() {
    let p = ports("test-strobe");
    p.pad().set(0, buttons::A);
    p.shared.write_strobe(1, 10);
    // Latched continuously: every read is A, and nothing shifts past it.
    for _ in 0..16 {
        assert_eq!(p.shared.read_port(0, 0x40, true) & 1, 1);
    }
    // Release the strobe and what was latched is the state at the falling
    // edge, not the state at the rising one.
    p.pad().set(0, buttons::NONE);
    p.shared.write_strobe(0, 14);
    assert_eq!(
        p.shared.read_port(0, 0x40, true) & 1,
        0,
        "A was released first"
    );
}

#[test]
fn the_upper_bits_are_open_bus() {
    let p = ports("test-openbus");
    p.pad().set(0, buttons::A);
    strobe(&p);
    // Bits 7-5 come from the CPU's own bus, and for a read of $4016 that
    // is the high byte of the address.
    assert_eq!(p.shared.read_port(0, 0x40, true), 0x40 | 1);
}

#[test]
fn the_two_ports_are_independent() {
    let p = ports("test-two");
    p.pad().set(0, buttons::A);
    p.pad().set(1, buttons::RIGHT);
    strobe(&p);
    // Port 1 shifts A out first; port 2's A is clear and its Right is last.
    assert_eq!(p.shared.read_port(0, 0x40, true) & 1, 1);
    assert_eq!(p.shared.read_port(1, 0x40, true) & 1, 0);
    for _ in 0..6 {
        let _ = p.shared.read_port(1, 0x40, true);
    }
    assert_eq!(
        p.shared.read_port(1, 0x40, true) & 1,
        1,
        "Right, the eighth bit"
    );
}

#[test]
fn a_debug_read_does_not_clock_the_controller() {
    let p = ports("test-debug");
    p.pad().set(0, buttons::A);
    strobe(&p);
    for _ in 0..8 {
        assert_eq!(p.shared.read_port(0, 0x40, false), 0x40 | 1, "still A");
    }
    // And the guest's own first read still gets the first bit.
    assert_eq!(p.shared.read_port(0, 0x40, true) & 1, 1);
}

#[test]
fn a_debug_read_with_the_strobe_high_leaves_the_shift_registers_alone() {
    // While the latch line is high the registers are transparent, and the
    // read path models that by reloading them from the pads. A monitor
    // read went through the same reload, so looking at `$4016` wrote the
    // host's live buttons into device state: the snapshot changed, and a
    // guest that then dropped the strobe in the window where the falling
    // edge does not latch read the monitor's sample rather than its own.
    let p = ports("test-debug-strobe");
    p.pad().set(0, 0);
    p.shared.write_strobe(1, 10);
    assert_eq!(p.shared.read_port(0, 0x40, true) & 1, 0, "nothing held");
    let before = p.shared.regs.lock().shift;

    p.pad().set(0, buttons::A);
    assert_eq!(
        p.shared.read_port(0, 0x40, false),
        0x40 | 1,
        "the monitor sees what a guest read would return right now"
    );
    assert_eq!(
        p.shared.regs.lock().shift,
        before,
        "and has not touched the registers to see it"
    );
}

#[test]
fn the_ports_answer_through_an_address_space() {
    let p = ports("test-space");
    p.pad().set(0, buttons::SELECT);
    let space = AddressSpace::new("cpu", 16);
    {
        let mut topo = space.topology();
        topo.map(p.region(PORT1).expect("port1"), 0x4016)
            .expect("maps");
        topo.map(p.region(PORT2).expect("port2"), 0x4017)
            .expect("maps");
    }
    let wr = |v: u64| {
        space
            .write(0x4016, Width::U8, v, MemAttrs::DEFAULT)
            .expect("writable")
    };
    let rd = || {
        space
            .read(0x4016, Width::U8, MemAttrs::DEFAULT)
            .expect("readable") as u8
    };
    wr(1);
    wr(0);
    let mut out = 0u8;
    for _ in 0..8 {
        out = (out << 1) | (rd() & 1);
    }
    assert_eq!(out, buttons::SELECT);

    // A debug read of the same port disturbs nothing.
    let before = space
        .read(0x4016, Width::U8, MemAttrs::DEBUG)
        .expect("readable");
    assert_eq!(
        space
            .read(0x4016, Width::U8, MemAttrs::DEBUG)
            .expect("readable"),
        before
    );

    // The empty region name gets nothing: there is no "the" port.
    assert!(p.region("").is_none());
}

#[test]
fn state_round_trips() {
    let p = ports("test-state");
    p.pad().set(0, buttons::B | buttons::DOWN);
    strobe(&p);
    let _ = p.shared.read_port(0, 0x40, true);

    let mut shape = MachineShape::new();
    shape.add_device("ports", CLASS_NAME).expect("unique path");
    let mut writer = StateWriter::new(shape);
    let mut chunk = writer
        .chunk("ports", CLASS_NAME, STATE_VERSION)
        .expect("one chunk");
    p.save(&mut chunk).expect("saves");
    let bytes = writer.to_vec().expect("encodes");

    let other = ports("test-state-2");
    let reader = StateReader::new(&bytes).expect("decodes");
    let chunk = reader
        .load("ports", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("finds the chunk");
    other.load(&mut chunk.reader()).expect("loads");
    // Copied out one at a time: two `DEVICE`-ranked locks held together is
    // a lock-order violation, and `core::sync` says so in debug builds.
    let restored = *other.shared.regs.lock();
    let original = *p.shared.regs.lock();
    assert_eq!(restored, original);

    // And it keeps shifting from where the original stood.
    for _ in 0..7 {
        assert_eq!(
            other.shared.read_port(0, 0x40, true) & 1,
            p.shared.read_port(0, 0x40, true) & 1
        );
    }
}

#[test]
fn a_reset_clears_the_latch_but_not_the_players_thumb() {
    let p = ports("test-reset");
    p.pad().set(0, buttons::A);
    p.shared.write_strobe(1, 10);
    p.reset(ResetKind::Cold);
    assert!(!p.shared.regs.lock().strobe);
    assert_eq!(p.pad().get(0), buttons::A, "the host still holds A");
    assert_eq!(sequence(&p), buttons::A);
}

#[test]
fn the_pad_table_hands_the_same_port_to_both_ends() {
    let hosts = Arc::new(crate::core::HostObjects::new());
    let device = NesPorts::new(
        &Props::new()
            .with("pads", "player1")
            .with_hosts(Arc::clone(&hosts)),
    )
    .expect("constructs");
    assert_eq!(device.pad_name(), "player1");

    let host = pads::open(&hosts, "player1").expect("the device opened it");
    host.set(0, buttons::UP);
    assert_eq!(sequence(&device), buttons::UP);
    assert_eq!(pads::names(&hosts), ["player1"]);
    assert!(pads::get(&hosts, "player1").unwrap().is_some());
}

#[test]
fn two_builds_naming_one_pad_port_get_two_pads() {
    // What the process-wide table this replaced could not do: `player1` in
    // two machines is two sets of buttons.
    let left = Arc::new(crate::core::HostObjects::new());
    let right = Arc::new(crate::core::HostObjects::new());
    let make = |hosts: &Arc<crate::core::HostObjects>| {
        NesPorts::new(
            &Props::new()
                .with("pads", "player1")
                .with_hosts(Arc::clone(hosts)),
        )
        .expect("constructs")
    };
    let a = make(&left);
    let b = make(&right);
    assert!(!Arc::ptr_eq(a.pad(), b.pad()));

    pads::open(&left, "player1").unwrap().set(0, buttons::UP);
    assert_eq!(sequence(&a), buttons::UP);
    assert_eq!(sequence(&b), buttons::NONE, "the other machine's pad");
}

#[test]
fn a_device_built_outside_a_build_gets_a_private_pad() {
    // No host objects on these properties, so there is nothing to meet:
    // the honest answer is a pad nobody else holds, not a shared one.
    let a = NesPorts::new(&Props::new().with("pads", "player1")).expect("constructs");
    let b = NesPorts::new(&Props::new().with("pads", "player1")).expect("constructs");
    assert!(!Arc::ptr_eq(a.pad(), b.pad()));
}

#[test]
fn an_unknown_property_is_refused() {
    let e = NesPorts::new(&Props::new().with("padz", "x")).expect_err("typo");
    assert!(alloc::format!("{e}").contains("padz"), "{e}");
}

#[test]
fn a_one_cycle_strobe_reaches_the_pads_only_across_a_put() {
    // The console drives OUT0 on put cycles only, so a pulse raised on a
    // get and dropped on the next put is seen and one raised on a put and
    // dropped on the next get is not. `DEC $4016` writes twice on
    // consecutive cycles, which is how AccuracyCoin tells them apart.
    for (raise, expected) in [(9u64, true), (10, false)] {
        let p = NesPorts::with_pad_phase(Arc::new(Pad::new()), String::from("t"), 0);
        // Something in the shift registers to be overwritten, and a button
        // held so a latch is visible.
        p.shared.regs.lock().shift = [0x00, 0x00];
        p.pad().set(0, buttons::A);
        p.shared.write_strobe(1, raise);
        p.shared.write_strobe(0, raise + 1);
        assert_eq!(
            p.shared.regs.lock().shift[0] != 0,
            expected,
            "raised on cycle {raise}, which is a {}",
            if is_get(raise, 0) { "get" } else { "put" }
        );
    }
}

#[test]
fn a_strobe_held_across_more_than_one_cycle_always_reaches_the_pads() {
    let p = NesPorts::with_pad_phase(Arc::new(Pad::new()), String::from("t2"), 0);
    p.shared.regs.lock().shift = [0x00, 0x00];
    p.pad().set(0, buttons::A);
    // Either phase: two consecutive cycles contain a put whichever it is.
    p.shared.write_strobe(1, 9);
    p.shared.write_strobe(0, 11);
    assert_ne!(p.shared.regs.lock().shift[0], 0);
}
