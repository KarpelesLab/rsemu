use super::*;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::host::chardev::CharPort;
use alloc::string::ToString;
use alloc::vec::Vec;

/// A PIA with the far end of its port in hand, running flat out.
fn wired() -> (Pia, Arc<CharPort>) {
    let port = Arc::new(CharPort::new());
    let pia = Pia::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        false,
    );
    (pia, port)
}

/// Read a register the way the address space would.
fn peek(pia: &Pia, index: u64) -> u8 {
    let mut byte = [0u8; 1];
    pia.regs
        .read(index, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn peek_debug(pia: &Pia, index: u64) -> u8 {
    let mut byte = [0u8; 1];
    pia.regs
        .read(index, &mut byte, MemAttrs::DEBUG)
        .expect("a byte read is legal");
    byte[0]
}

fn poke(pia: &Pia, index: u64, value: u8) {
    pia.regs
        .write(index, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// Do what the Apple 1's monitor does at reset: DDRB, then both control
/// registers.
fn initialise(pia: &Pia) {
    poke(pia, 2, 0x7f);
    poke(pia, 1, 0xa7);
    poke(pia, 3, 0xa7);
}

#[test]
fn before_the_control_registers_are_set_the_data_addresses_are_the_ddrs() {
    // The case a model without DDRs gets wrong: `$7F` to `$D012` at reset
    // sets the data directions and must not print a character.
    let (pia, port) = wired();
    poke(&pia, 2, 0x7f);
    assert!(port.drain().is_empty(), "$7F was taken for a character");
    assert_eq!(peek(&pia, 2), 0x7f, "reads back as DDRB");
    poke(&pia, 3, 0xa7);
    // Bits 6-7 belong to the hardware, so $A7 reads back as $27 until a
    // flag is set.
    assert_eq!(peek(&pia, 3), 0x27, "CRB, less the read-only flag bits");
    // Now $D012 is the port, and PB7 is an input reading DA — idle.
    assert_eq!(peek(&pia, 2) & PB_BUSY, 0);
}

#[test]
fn a_character_written_to_the_display_reaches_the_port() {
    let (pia, port) = wired();
    initialise(&pia);
    poke(&pia, 2, 0xc1); // 'A' with bit 7 set, as an Apple 1 sends it
    // PB7 is an input pin, so only PB0-PB6 reach the video section.
    assert_eq!(port.drain(), b"A".to_vec());
    assert!(
        !pia.display_busy(),
        "unpaced: gone before the store returns"
    );
    // Bits 0-6 read back from the output register.
    assert_eq!(peek(&pia, 2), 0x41);
}

#[test]
fn the_display_stays_busy_until_a_clock_tick_releases_the_character() {
    let port = Arc::new(CharPort::new());
    let pia = Pia::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        true,
    );
    initialise(&pia);
    poke(&pia, 2, 0xc8); // 'H'
    assert!(pia.display_busy());
    assert_eq!(peek(&pia, 2) & PB_BUSY, PB_BUSY, "software sees DA set");
    assert!(
        port.drain().is_empty(),
        "the video section has not taken it"
    );

    // One tick of the display's clock domain is one character time.
    let consumed = pia.run(Budget {
        until: crate::core::clock::GlobalTime::from_nanos(0),
        ticks: 1,
    });
    assert_eq!(consumed.ticks, 1, "the domain must advance");
    assert_eq!(port.drain(), b"H".to_vec());
    assert!(!pia.display_busy());
    assert_eq!(peek(&pia, 2) & PB_BUSY, 0);
}

#[test]
fn a_key_sets_the_control_flag_and_reading_the_data_clears_it() {
    let (pia, port) = wired();
    initialise(&pia);
    assert_eq!(peek(&pia, 1) & CR_IRQ1, 0, "no key yet");

    port.feed(b"a");
    assert_eq!(peek(&pia, 1) & CR_IRQ1, CR_IRQ1, "bit 7 of $D011");
    // Upper case, with PA7 strapped high: 'a' arrives as $C1.
    assert_eq!(peek(&pia, 0), 0xc1);
    assert_eq!(peek(&pia, 1) & CR_IRQ1, 0, "reading $D010 cleared it");
}

#[test]
fn the_keyboard_is_the_upper_case_one_the_apple_1_had() {
    assert_eq!(keyboard_code(b'a'), 0xc1);
    assert_eq!(keyboard_code(b'A'), 0xc1);
    assert_eq!(keyboard_code(b'\r'), 0x8d);
    assert_eq!(keyboard_code(b'\n'), 0x8d, "either line ending is Return");
    assert_eq!(keyboard_code(0x7f), 0xdf, "delete is rub out");
    assert_eq!(keyboard_code(0x08), 0xdf, "and so is backspace");
    assert_eq!(keyboard_code(b'.'), 0xae);
    // Bit 7 is strapped, so it is set whatever arrived.
    assert_eq!(keyboard_code(0xff) & PA_STRAP, PA_STRAP);
}

#[test]
fn a_debug_access_changes_nothing() {
    // Invariant 5: a debugger read must not pop a FIFO or clear a flag.
    let (pia, port) = wired();
    initialise(&pia);
    port.feed(b"Z");
    // A debug read of $D011 does not even poll the port...
    assert_eq!(peek_debug(&pia, 1) & CR_IRQ1, 0);
    // ...and once the key is latched, a debug read of $D010 leaves it.
    assert_eq!(peek(&pia, 1) & CR_IRQ1, CR_IRQ1);
    assert_eq!(peek_debug(&pia, 0), 0xda);
    assert_eq!(peek(&pia, 1) & CR_IRQ1, CR_IRQ1, "still waiting");
    assert_eq!(peek(&pia, 0), 0xda);
    assert_eq!(peek(&pia, 1) & CR_IRQ1, 0);

    // A debug write is refused rather than guessed at.
    assert_eq!(
        pia.regs.write(2, &[0xc1], MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert!(port.drain().is_empty());
}

#[test]
fn only_byte_accesses_are_accepted() {
    let (pia, _port) = wired();
    assert_eq!(
        pia.regs.read(0, &mut [0u8; 2], MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        pia.regs.write(0, &[0, 0], MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(pia.regs.constraints().min, Width::U8);
    assert_eq!(pia.regs.constraints().max, Width::U8);
}

#[test]
fn a_port_that_will_not_take_the_byte_keeps_the_guest_waiting() {
    // Back pressure as the hardware would deliver it: DA stays set, so a
    // guest polling PB7 spins rather than losing the character.
    let port = Arc::new(CharPort::new());
    let pia = Pia::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        true,
    );
    initialise(&pia);
    port.write(&alloc::vec![b'x'; crate::host::chardev::PORT_CAPACITY]);
    poke(&pia, 2, 0xc1);
    pia.run(Budget {
        until: crate::core::clock::GlobalTime::from_nanos(0),
        ticks: 1,
    });
    assert!(pia.display_busy(), "still holding it");
    let _ = port.drain();
    pia.run(Budget {
        until: crate::core::clock::GlobalTime::from_nanos(0),
        ticks: 1,
    });
    assert!(!pia.display_busy());
    assert_eq!(port.drain(), b"A".to_vec(), "and nothing was lost");
}

#[test]
fn a_reset_clears_every_register() {
    let (pia, _port) = wired();
    initialise(&pia);
    pia.reset(ResetKind::Cold);
    assert_eq!(peek(&pia, 1), 0);
    assert_eq!(peek(&pia, 3), 0);
    // And bit 2 of the control registers is clear again, so $D012 is DDRB.
    assert_eq!(peek(&pia, 2), 0);
}

#[test]
fn properties_are_checked() {
    assert!(Pia::new(&Props::new()).is_ok(), "everything has a default");
    let pia = Pia::new(&Props::new().with("port", "test.pia.props")).expect("a name");
    assert_eq!(pia.port_name(), "test.pia.props");
    assert!(pia.is_paced());

    let pia = Pia::new(&Props::new().with("paced", Value::Bool(false))).expect("unpaced");
    assert!(!pia.is_paced());
    assert!(!pia.is_runnable(), "nothing to schedule");

    let err = Pia::new(&Props::new().with("prot", "console"))
        .expect_err("a typo")
        .to_string();
    assert!(err.contains("prot") && err.contains("port"), "{err}");
}

#[test]
fn the_whole_register_block_is_the_region() {
    let (pia, _port) = wired();
    let region = pia.region("").expect("the default region");
    assert_eq!(region.len(), REGISTER_COUNT);
    assert!(pia.region("regs").is_some());
    assert!(pia.region("keyboard").is_none());
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let (saved, port) = wired();
    initialise(&saved);
    port.feed(b"Q");
    assert!(saved.key_waiting());

    let mut shape = MachineShape::new();
    shape.add_device("pia", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("pia", CLASS_NAME, STATE_VERSION).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let (restored, _other) = wired();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pia", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    // Every guest-visible register, read the way the guest would.
    let before: Vec<u8> = (0..4).map(|i| peek_debug(&saved, i)).collect();
    let after: Vec<u8> = (0..4).map(|i| peek_debug(&restored, i)).collect();
    assert_eq!(before, after);
    assert_eq!(restored.regs.state.lock().key, 0xd1);
}

#[test]
fn the_class_is_registrable_and_describes_itself() {
    let mut registry = crate::core::Registry::new();
    register(&mut registry).expect("a fresh registry");
    let class = registry.get(CLASS_NAME).expect("registered");
    assert_eq!(class.version, STATE_VERSION);
    assert_eq!(class.properties.len(), 2);
    let device = (class.construct)(&Props::new().with("port", "test.pia.registry"))
        .expect("defaults are enough");
    assert_eq!(device.class().name, CLASS_NAME);
}
