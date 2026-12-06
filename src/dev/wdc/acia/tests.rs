use super::*;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::host::chardev::CharPort;
use alloc::string::ToString;
use alloc::vec::Vec;

/// An ACIA with the far end of its port in hand, running flat out.
fn wired() -> (Acia, Arc<CharPort>) {
    let port = Arc::new(CharPort::new());
    let acia = Acia::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        false,
        false,
    );
    (acia, port)
}

fn peek(acia: &Acia, index: u64) -> u8 {
    let mut byte = [0u8; 1];
    acia.regs
        .read(index, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn peek_debug(acia: &Acia, index: u64) -> u8 {
    let mut byte = [0u8; 1];
    acia.regs
        .read(index, &mut byte, MemAttrs::DEBUG)
        .expect("a byte read is legal");
    byte[0]
}

fn poke(acia: &Acia, index: u64, value: u8) {
    acia.regs
        .write(index, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// What RSMON writes at reset: 8-N-1 at 19200, no interrupts.
fn initialise(acia: &Acia) {
    poke(acia, 3, 0x1f);
    poke(acia, 2, 0x0b);
}

#[test]
fn the_reset_state_is_the_data_sheets() {
    // Data sheet page 15: command and control cleared, status cleared but
    // for the transmitter-empty bit, which is set.
    let (acia, _port) = wired();
    initialise(&acia);
    acia.reset(ResetKind::Cold);
    assert_eq!(peek(&acia, 2), 0x00, "command");
    assert_eq!(peek(&acia, 3), 0x00, "control");
    assert_eq!(peek(&acia, 1), ST_TDRE, "status is TDRE and nothing else");
}

#[test]
fn a_byte_written_to_the_data_register_reaches_the_port() {
    let (acia, port) = wired();
    initialise(&acia);
    poke(&acia, 0, b'A');
    assert_eq!(port.drain(), b"A".to_vec());
    assert_eq!(peek(&acia, 1) & ST_TDRE, ST_TDRE, "unpaced: already gone");
}

#[test]
fn a_byte_from_the_port_sets_rdrf_and_reading_the_data_clears_it() {
    let (acia, port) = wired();
    initialise(&acia);
    assert_eq!(peek(&acia, 1) & ST_RDRF, 0, "nothing waiting");

    port.feed(b"Q");
    assert_eq!(peek(&acia, 1) & ST_RDRF, ST_RDRF);
    assert_eq!(peek(&acia, 0), b'Q');
    assert_eq!(peek(&acia, 1) & ST_RDRF, 0, "reading the data cleared it");
}

#[test]
fn a_byte_the_receiver_has_no_room_for_waits_rather_than_being_lost() {
    // The chip would call this an overrun and drop the older byte. Under a
    // queue-backed port there is nothing to drop: the second byte is still
    // on the host's side and arrives in order. See the module docs.
    let (acia, port) = wired();
    initialise(&acia);
    port.feed(b"AB");
    assert_eq!(peek(&acia, 1) & (ST_RDRF | ST_OVRN), ST_RDRF);
    assert_eq!(
        peek(&acia, 1) & (ST_RDRF | ST_OVRN),
        ST_RDRF,
        "polling again must not report an overrun it invented"
    );
    assert_eq!(peek(&acia, 0), b'A', "the older byte, in order");
    assert_eq!(peek(&acia, 1) & ST_RDRF, ST_RDRF, "and then the newer");
    assert_eq!(peek(&acia, 0), b'B');
    assert_eq!(peek(&acia, 1) & (ST_RDRF | ST_OVRN), 0);
}

#[test]
fn the_erratum_is_a_property_and_the_default_is_the_correct_behaviour() {
    // Paced, so the transmitter really is busy for a while.
    let port = Arc::new(CharPort::new());
    let correct = Acia::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        true,
        false,
    );
    initialise(&correct);
    poke(&correct, 0, b'X');
    assert_eq!(
        peek(&correct, 1) & ST_TDRE,
        0,
        "the default models the 6551 contract: TDRE is clear while busy"
    );
    assert!(port.drain().is_empty(), "and the byte has not gone yet");

    let broken = Acia::with_port(
        Arc::new(CharPort::new()) as Arc<dyn CharDevice>,
        "test".to_string(),
        true,
        true,
    );
    initialise(&broken);
    poke(&broken, 0, b'X');
    assert_eq!(
        peek(&broken, 1) & ST_TDRE,
        ST_TDRE,
        "erratum = true: TDRE is set even though the transmitter is full"
    );
    assert!(broken.has_erratum());
}

#[test]
fn the_transmitter_holds_the_byte_until_a_clock_tick_releases_it() {
    let port = Arc::new(CharPort::new());
    let acia = Acia::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        true,
        false,
    );
    initialise(&acia);
    poke(&acia, 0, b'H');
    assert!(port.drain().is_empty(), "one character time has not passed");

    let consumed = acia.run(Budget {
        until: crate::core::clock::GlobalTime::from_nanos(0),
        ticks: 1,
    });
    assert_eq!(consumed.ticks, 1, "the domain must advance");
    assert_eq!(port.drain(), b"H".to_vec());
    assert_eq!(acia.status() & ST_TDRE, ST_TDRE);
    assert!(acia.is_paced());
}

#[test]
fn a_port_that_will_not_take_the_byte_keeps_the_guest_waiting() {
    // Back pressure as the hardware would deliver it: TDRE stays clear, so
    // a guest polling it spins rather than losing the character.
    let (acia, port) = wired();
    initialise(&acia);
    port.write(&alloc::vec![b'x'; crate::host::chardev::PORT_CAPACITY]);
    poke(&acia, 0, b'A');
    assert_eq!(acia.status() & ST_TDRE, 0, "still holding it");
    let _ = port.drain();
    acia.regs.transmit();
    assert_eq!(acia.status() & ST_TDRE, ST_TDRE);
    assert_eq!(port.drain(), b"A".to_vec(), "and nothing was lost");
}

#[test]
fn a_programmed_reset_clears_five_command_bits_and_not_the_control() {
    // Table 1's note, which is the one place the programmed reset differs
    // from RESB: the control register survives it.
    let (acia, _port) = wired();
    poke(&acia, 3, 0x1f);
    poke(&acia, 2, 0xff);

    poke(&acia, 1, 0x00); // the data is a don't-care
    assert_eq!(peek(&acia, 2), 0xe0, "bits 7-5 survive, 4-0 are cleared");
    assert_eq!(peek(&acia, 3), 0x1f, "the control register is unchanged");
    assert_eq!(peek(&acia, 1) & ST_OVRN, 0);
}

#[test]
fn the_control_register_is_read_back_and_decoded() {
    let (acia, _port) = wired();
    // $1F: 19200 baud, baud-rate generator, 8 bits, one stop bit — what
    // Ben Eater's board and RSMON both program.
    poke(&acia, 3, 0x1f);
    assert_eq!(peek(&acia, 3), 0x1f);
    assert_eq!(acia.baud(), 19_200);
    assert_eq!(acia.word_length(), 8);
    // Code 0 is the crystal over sixteen: 1.8432 MHz / 16.
    poke(&acia, 3, 0x10);
    assert_eq!(acia.baud(), 115_200);
    // Word length 11 is five bits.
    poke(&acia, 3, 0x70);
    assert_eq!(acia.word_length(), 5);
}

#[test]
fn the_interrupt_follows_the_command_register() {
    let (acia, port) = wired();
    acia.connect_irq(dummy_source());

    // DTR clear disables every interrupt, which is the reset state.
    poke(&acia, 2, 0x00);
    port.feed(b"a");
    let _ = peek(&acia, 1);
    assert_eq!(acia.irq_level(), Level::Low, "DTR = 0 disables them all");
    let _ = peek(&acia, 0);

    // DTR set and IRD clear: the receiver interrupt is enabled.
    poke(&acia, 2, CMD_DTR);
    port.feed(b"b");
    assert_eq!(peek(&acia, 1) & ST_IRQ, ST_IRQ, "bit 7 with the flag");
    assert_eq!(
        acia.irq_level(),
        Level::Low,
        "and reading the status cleared it"
    );

    // RSMON's own $0B has IRD set, so nothing interrupts.
    let _ = peek(&acia, 0);
    poke(&acia, 2, 0x0b);
    port.feed(b"c");
    assert_eq!(peek(&acia, 1) & ST_IRQ, 0);
    assert_eq!(acia.irq_level(), Level::Low);
}

#[test]
fn a_debug_access_changes_nothing() {
    // Invariant 5: a debugger read must not pop a FIFO or clear a flag.
    let (acia, port) = wired();
    initialise(&acia);
    port.feed(b"Z");
    // A debug read of the status does not even poll the port...
    assert_eq!(peek_debug(&acia, 1) & ST_RDRF, 0);
    // ...and once the byte is latched, a debug read of the data leaves it.
    assert_eq!(peek(&acia, 1) & ST_RDRF, ST_RDRF);
    assert_eq!(peek_debug(&acia, 0), b'Z');
    assert_eq!(peek(&acia, 1) & ST_RDRF, ST_RDRF, "still waiting");
    assert_eq!(peek(&acia, 0), b'Z');
    assert_eq!(peek(&acia, 1) & ST_RDRF, 0);

    // A debug write is refused rather than guessed at.
    assert_eq!(
        acia.regs.write(0, b"!", MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert!(port.drain().is_empty());
}

#[test]
fn only_byte_accesses_are_accepted() {
    let (acia, _port) = wired();
    assert_eq!(
        acia.regs.read(0, &mut [0u8; 2], MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        acia.regs.write(0, &[0, 0], MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(acia.regs.constraints().min, Width::U8);
    assert_eq!(acia.regs.constraints().max, Width::U8);
}

#[test]
fn the_whole_register_block_is_the_region() {
    let (acia, _port) = wired();
    let region = acia.region("").expect("the default region");
    assert_eq!(region.len(), REGISTER_COUNT);
    assert!(acia.region("regs").is_some());
    assert!(acia.region("data").is_none());
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let (saved, port) = wired();
    initialise(&saved);
    port.feed(b"S");
    assert_eq!(peek(&saved, 1) & ST_RDRF, ST_RDRF);

    let mut shape = MachineShape::new();
    shape.add_device("acia", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("acia", CLASS_NAME, STATE_VERSION).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let (restored, _other) = wired();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("acia", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    let before: Vec<u8> = (0..4).map(|i| peek_debug(&saved, i)).collect();
    let after: Vec<u8> = (0..4).map(|i| peek_debug(&restored, i)).collect();
    assert_eq!(before, after);
    assert_eq!(peek(&restored, 0), b'S', "the latched byte came across");
}

#[test]
fn properties_are_checked() {
    assert!(Acia::new(&Props::new()).is_ok(), "everything has a default");
    let acia = Acia::new(&Props::new().with("port", "test.acia.props")).expect("a name");
    assert_eq!(acia.port_name(), "test.acia.props");
    assert!(acia.is_paced());
    assert!(!acia.has_erratum());

    let acia = Acia::new(&Props::new().with("paced", Value::Bool(false))).expect("unpaced");
    assert!(!acia.is_paced());
    assert!(!acia.is_runnable(), "nothing to schedule");

    let err = Acia::new(&Props::new().with("prot", "console"))
        .expect_err("a typo")
        .to_string();
    assert!(err.contains("prot") && err.contains("port"), "{err}");
}

#[test]
fn the_class_is_registrable_and_describes_itself() {
    let mut registry = crate::core::Registry::new();
    register(&mut registry).expect("a fresh registry");
    let class = registry.get(CLASS_NAME).expect("registered");
    assert_eq!(class.version, STATE_VERSION);
    assert_eq!(class.properties.len(), 3);
    let device = (class.construct)(&Props::new().with("port", "test.acia.registry"))
        .expect("defaults are enough");
    assert_eq!(device.class().name, CLASS_NAME);
    // It drives one pin and no other.
    assert!(device.connect("cts", dummy_source()).is_err());
}

/// A wire with one source, so the pin has something to drive.
fn dummy_source() -> WireSource {
    use crate::core::wire::{Wire, WireId};
    let src = WireId::new(1);
    WireSource::new(Wire::builder().source(src).build_shared(), src)
}
