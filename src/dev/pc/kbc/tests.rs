use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use crate::host::chardev::CharPort;
use alloc::vec::Vec;

fn wired() -> (Kbc8042, Arc<CharPort>) {
    let port = Arc::new(CharPort::new());
    let kbc = Kbc8042::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        String::from("test"),
    );
    (kbc, port)
}

/// Read the data port, 0x60.
fn data(k: &Kbc8042) -> u8 {
    k.shared.read_data(false)
}

/// Read the data port after letting one byte-time pass.
///
/// A read does not refill the output buffer in the same access that emptied
/// it — that gap is what gives IRQ1 its falling edge — so a test expecting a
/// *second* byte has to let the chip's own tick move it, which is what
/// firmware polling OBF is doing while it waits.
fn next_data(k: &Kbc8042) -> u8 {
    k.pump();
    data(k)
}

/// Write the data port.
fn poke_data(k: &Kbc8042, value: u8) {
    k.shared.write_data(value);
}

/// Read the status register, 0x64.
fn status(k: &Kbc8042) -> u8 {
    k.shared.read_status()
}

/// Write the command port.
fn command(k: &Kbc8042, value: u8) {
    k.shared.write_command(value);
}

/// Set the controller command byte the way firmware does.
fn set_command_byte(k: &Kbc8042, value: u8) {
    command(k, 0x60);
    poke_data(k, value);
}

/// A pin that remembers its level and counts every transition, so a pulse
/// is distinguishable from a line that merely ended up back where it was.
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
        self.level.load(Ordering::Relaxed) == 1
    }

    fn edges(&self) -> u32 {
        self.edges.load(Ordering::Relaxed)
    }
}

/// A device with all four outputs probed, in the order they are named.
fn with_pins() -> (Kbc8042, Arc<CharPort>, Vec<Arc<Probe>>) {
    let (kbc, port) = wired();
    let ids = WireIdAllocator::new();
    let mut probes = Vec::new();
    for pin in ["irq1", "irq12", "a20", "reset"] {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        kbc.connect(pin, WireSource::new(wire, id))
            .expect("an 8042 drives all four");
        // What `Machine::sweep` does after realize (§4.3): a source
        // announces the level it drives, or a net that idles high — A20 —
        // comes up disagreeing with the chip holding it there.
        <Kbc8042 as crate::core::device::Device>::announce(&kbc, pin);
        probes.push(probe);
    }
    (kbc, port, probes)
}

#[test]
fn the_self_test_answers_0x55_and_sets_the_system_flag() {
    let (kbc, _port) = wired();
    assert_eq!(status(&kbc) & ST_SYS, 0, "not yet");
    command(&kbc, 0xaa);
    assert_eq!(status(&kbc) & ST_OBF, ST_OBF);
    assert_eq!(status(&kbc) & ST_SYS, ST_SYS);
    assert_eq!(status(&kbc) & ST_A2, ST_A2, "the last write was 0x64");
    assert_eq!(data(&kbc), SELF_TEST_OK);
    assert_eq!(status(&kbc) & ST_OBF, 0, "and the read emptied it");
}

#[test]
fn the_command_byte_round_trips_through_controller_ram() {
    let (kbc, _port) = wired();
    set_command_byte(&kbc, CB_KBD_INT | CB_TRANSLATE);
    assert_eq!(status(&kbc) & ST_A2, 0, "the last write was 0x60");
    command(&kbc, 0x20);
    assert_eq!(data(&kbc), CB_KBD_INT | CB_TRANSLATE);

    // And so does a scratch byte, which is what the other 31 are for.
    command(&kbc, 0x60 | 0x17);
    poke_data(&kbc, 0x5a);
    command(&kbc, 0x20 | 0x17);
    assert_eq!(data(&kbc), 0x5a);
}

#[test]
fn a_scan_code_from_the_host_fills_the_buffer_and_raises_irq1() {
    let (kbc, port, probes) = with_pins();
    set_command_byte(&kbc, CB_KBD_INT);
    port.feed(&[0x1c]);
    kbc.pump();

    assert_eq!(status(&kbc) & ST_OBF, ST_OBF);
    assert_eq!(status(&kbc) & ST_AUX_OBF, 0, "it came from the keyboard");
    assert!(probes[0].high(), "IRQ1");
    assert!(!probes[1].high(), "and not IRQ12");

    let mut byte = [0u8; 1];
    DataPort(Arc::clone(&kbc.shared))
        .read(0, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    assert_eq!(byte[0], 0x1c, "untranslated, since bit 6 is clear");
    assert_eq!(status(&kbc) & ST_OBF, 0);
    assert!(!probes[0].high(), "and the read dropped the interrupt");
}

#[test]
fn a_second_scan_code_gets_its_own_irq1_edge() {
    let (kbc, port, probes) = with_pins();
    set_command_byte(&kbc, CB_KBD_INT);
    port.feed(&[0x1c, 0x32]);
    kbc.pump();
    assert!(probes[0].high(), "the first byte raised IRQ1");
    let edges = probes[0].edges();

    // The guest takes it, and the line must *fall*. An 8259A input in edge
    // mode latches a transition rather than a level (8259A data sheet,
    // edge-triggered mode), so a controller that refilled its output buffer
    // in the same access that emptied it would announce the first keystroke
    // and then nothing at all, however many codes were waiting behind it.
    let mut byte = [0u8; 1];
    DataPort(Arc::clone(&kbc.shared))
        .read(0, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    assert_eq!(byte[0], 0x1c);
    assert!(!probes[0].high(), "IRQ1 fell when the buffer emptied");
    assert_eq!(status(&kbc) & ST_OBF, 0, "and the buffer really is empty");

    // One byte-time later — one tick of this chip's own clock domain, which
    // is what the scheduler gives it — the next code is there and the line
    // rises again. That rise is the second edge.
    kbc.pump();
    assert!(probes[0].high(), "and rose again for the second byte");
    assert_eq!(
        probes[0].edges(),
        edges + 2,
        "a fall and a rise, not a line held high across both bytes"
    );
    assert_eq!(data(&kbc), 0x32);
}

#[test]
fn a_scan_code_raises_nothing_while_the_interrupt_is_disabled() {
    let (kbc, port, probes) = with_pins();
    port.feed(&[0x1c]);
    kbc.pump();
    assert_eq!(status(&kbc) & ST_OBF, ST_OBF, "the byte is still there");
    assert!(!probes[0].high(), "but nothing asked for an interrupt");
}

#[test]
fn a_debug_read_of_the_data_port_pops_nothing() {
    let (kbc, port, probes) = with_pins();
    set_command_byte(&kbc, CB_KBD_INT);
    port.feed(&[0x2a]);
    kbc.pump();

    let ops = DataPort(Arc::clone(&kbc.shared));
    let mut byte = [0u8; 1];
    ops.read(0, &mut byte, MemAttrs::DEBUG)
        .expect("a debug read is legal");
    assert_eq!(byte[0], 0x2a);
    assert_eq!(status(&kbc) & ST_OBF, ST_OBF, "still full");
    assert!(probes[0].high(), "and still interrupting");
    assert_eq!(data(&kbc), 0x2a, "the guest gets the same byte");

    // A debug *write* cannot be made harmless, so it is refused outright.
    assert!(ops.write(0, &[0xff], MemAttrs::DEBUG).is_err());
    let cmd = CommandPort(Arc::clone(&kbc.shared));
    assert!(cmd.write(0, &[0xaa], MemAttrs::DEBUG).is_err());
    // Reading the status register has no side effect, so it is allowed.
    assert!(cmd.read(0, &mut byte, MemAttrs::DEBUG).is_ok());
}

#[test]
fn writing_the_output_port_drives_the_a20_gate() {
    let (kbc, _port, probes) = with_pins();
    let a20 = &probes[2];
    // Open out of reset, because P2 comes up high and because a shut gate
    // would put the reset vector somewhere no AT decodes. Firmware shuts
    // it during POST; the hardware does not hand it over shut.
    assert!(a20.high(), "open out of reset, as on a real AT");
    assert!(kbc.a20_enabled());

    command(&kbc, 0xd1);
    poke_data(&kbc, OP_RESET);
    assert!(!a20.high(), "and firmware can shut it");
    assert!(!kbc.a20_enabled());

    command(&kbc, 0xd1);
    poke_data(&kbc, OP_RESET | OP_A20);
    assert!(a20.high());
    assert!(kbc.a20_enabled());

    // And a read of the output port reports what was written, plus the
    // buffer-full signal the chip recomputes.
    command(&kbc, 0xd0);
    assert_eq!(data(&kbc) & OP_A20, OP_A20);

    command(&kbc, 0xd1);
    poke_data(&kbc, OP_RESET);
    assert!(!a20.high());
    assert!(!kbc.a20_enabled());
}

#[test]
fn command_0xfe_pulses_the_reset_line() {
    let (kbc, _port, probes) = with_pins();
    let reset = &probes[3];
    let before = reset.edges();
    assert!(!reset.high());

    command(&kbc, 0xfe);
    assert!(reset.edges() > before, "the line moved");
    assert!(!reset.high(), "and came back: a pulse, not a level");

    // The other route to the same pin: the reset line is active low, so
    // writing the output port with bit 0 *clear* is a reset too.
    let before = reset.edges();
    command(&kbc, 0xd1);
    poke_data(&kbc, 0x00);
    assert!(reset.edges() > before);

    // A pulse command that does not name line 0 leaves it alone.
    let before = reset.edges();
    command(&kbc, 0xff);
    assert_eq!(reset.edges(), before);
}

#[test]
fn the_keyboard_acknowledges_what_it_knows_and_refuses_what_it_does_not() {
    let (kbc, _port) = wired();
    poke_data(&kbc, 0xf4);
    assert_eq!(data(&kbc), KB_ACK, "enable scanning");

    poke_data(&kbc, 0x99);
    assert_eq!(data(&kbc), KB_RESEND, "and a command it never heard of");

    // A command with a parameter acknowledges both halves.
    poke_data(&kbc, 0xed);
    assert_eq!(data(&kbc), KB_ACK);
    poke_data(&kbc, 0x07);
    assert_eq!(data(&kbc), KB_ACK);

    // Identify is the two-byte reply firmware uses to tell a keyboard from
    // a mouse.
    poke_data(&kbc, 0xf2);
    assert_eq!(data(&kbc), KB_ACK);
    assert_eq!(next_data(&kbc), KB_ID_HIGH);
    assert_eq!(next_data(&kbc), KB_ID_LOW);
}

#[test]
fn a_keyboard_reset_acknowledges_and_then_passes_its_self_test() {
    let (kbc, _port) = wired();
    poke_data(&kbc, 0xff);
    assert_eq!(data(&kbc), KB_ACK);
    assert_eq!(next_data(&kbc), KB_BAT_OK);
    kbc.pump();
    assert_eq!(status(&kbc) & ST_OBF, 0, "and nothing follows");
}

#[test]
fn translation_happens_only_when_the_command_byte_asks_for_it() {
    let (kbc, port) = wired();
    // Set 2's `A` is 0x1C; set 1's is 0x1E.
    port.feed(&[0x1c]);
    kbc.pump();
    assert_eq!(data(&kbc), 0x1c, "untranslated");

    set_command_byte(&kbc, CB_TRANSLATE);
    port.feed(&[0x1c]);
    kbc.pump();
    assert_eq!(data(&kbc), 0x1e, "translated");
}

#[test]
fn a_set_2_break_sequence_becomes_one_set_1_byte() {
    let (kbc, port) = wired();
    set_command_byte(&kbc, CB_TRANSLATE);
    // 0xF0 0x1C: the `A` key coming up.
    port.feed(&[0xf0, 0x1c]);
    kbc.pump();
    assert_eq!(data(&kbc), 0x1e | 0x80, "one byte, with bit 7 set");
    assert_eq!(status(&kbc) & ST_OBF, 0, "the prefix was consumed");

    // The extended prefix passes through, and a break after it still folds
    // into the code rather than into the prefix.
    port.feed(&[0xe0, 0xf0, 0x14]);
    kbc.pump();
    assert_eq!(data(&kbc), 0xe0);
    assert_eq!(next_data(&kbc), 0x1d | 0x80, "right control, coming up");

    // Without translation the guest sees the set-2 stream verbatim.
    set_command_byte(&kbc, 0);
    port.feed(&[0xf0, 0x1c]);
    kbc.pump();
    assert_eq!(data(&kbc), 0xf0);
    assert_eq!(next_data(&kbc), 0x1c);
}

#[test]
fn disabling_the_keyboard_clock_stops_scan_codes_at_the_keyboard() {
    let (kbc, port) = wired();
    command(&kbc, 0xad);
    assert_eq!(status(&kbc) & ST_INH, ST_INH, "and it says so");
    port.feed(&[0x1c]);
    kbc.pump();
    assert_eq!(status(&kbc) & ST_OBF, 0, "nothing reached the buffer");

    // Re-enabling releases it: the byte was waiting, not thrown away.
    command(&kbc, 0xae);
    kbc.pump();
    assert_eq!(status(&kbc) & ST_OBF, ST_OBF);
    assert_eq!(data(&kbc), 0x1c);
}

#[test]
fn a_byte_can_be_injected_from_either_side_and_lands_on_its_own_interrupt() {
    let (kbc, _port, probes) = with_pins();
    set_command_byte(&kbc, CB_KBD_INT | CB_AUX_INT);

    command(&kbc, 0xd2);
    poke_data(&kbc, 0x5a);
    assert!(probes[0].high(), "0xD2 is the keyboard's side");
    assert_eq!(status(&kbc) & ST_AUX_OBF, 0);
    assert_eq!(data(&kbc), 0x5a);

    command(&kbc, 0xd3);
    poke_data(&kbc, 0x5b);
    assert_eq!(status(&kbc) & ST_AUX_OBF, ST_AUX_OBF, "0xD3 is the mouse's");
    assert!(probes[1].high(), "IRQ12");
    assert!(!probes[0].high());
    assert_eq!(data(&kbc), 0x5b);
}

#[test]
fn the_interface_tests_and_the_input_port_answer_what_firmware_expects() {
    let (kbc, _port) = wired();
    command(&kbc, 0xab);
    assert_eq!(data(&kbc), 0x00, "keyboard interface: no error");
    command(&kbc, 0xa9);
    assert_eq!(data(&kbc), 0x00, "auxiliary interface: no error");
    command(&kbc, 0xc0);
    assert_eq!(data(&kbc), INPUT_PORT);
    command(&kbc, 0xe0);
    assert_eq!(data(&kbc), TEST_INPUTS);

    // The poll commands put half the input port in the status register
    // instead, and leave the output buffer alone.
    command(&kbc, 0xc2);
    assert_eq!(status(&kbc) & 0xf0, INPUT_PORT & 0xf0);
    command(&kbc, 0xc1);
    assert_eq!(status(&kbc) & 0xf0, (INPUT_PORT & 0x0f) << 4);
    command(&kbc, 0xaa);
    assert_eq!(status(&kbc) & 0xf0, 0, "and any command ends the poll");
}

#[test]
fn an_access_that_is_not_a_single_byte_is_refused() {
    let (kbc, _port) = wired();
    let data_ops = DataPort(Arc::clone(&kbc.shared));
    let cmd_ops = CommandPort(Arc::clone(&kbc.shared));
    assert!(data_ops.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
    assert!(data_ops.write(0, &[0u8; 4], MemAttrs::DEFAULT).is_err());
    assert!(cmd_ops.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
    assert!(cmd_ops.write(0, &[0u8; 4], MemAttrs::DEFAULT).is_err());
}

#[test]
fn the_two_ports_are_separate_regions_and_the_empty_name_is_the_data_port() {
    let (kbc, _port) = wired();
    assert!(kbc.region("").is_some());
    assert!(kbc.region("data").is_some());
    assert!(kbc.region("cmd").is_some());
    assert!(kbc.region("regs").is_none(), "there is no combined block");
    assert_eq!(kbc.region("").unwrap().len(), REGISTER_WINDOW_LEN);

    // The empty name and "data" are the same region, which is what makes
    // `map iobus 0x60 = kbc` mean the data port.
    let same = Arc::ptr_eq(&kbc.region("").unwrap(), &kbc.region("data").unwrap());
    assert!(same);
}

#[test]
fn a_pin_this_chip_does_not_drive_is_a_configuration_error() {
    let (kbc, _port) = wired();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let wire = Wire::builder().source(id).build_shared();
    assert!(kbc.connect("irq", WireSource::new(wire, id)).is_err());
}

#[test]
fn a_snapshot_round_trips_every_bit_of_architectural_state() {
    let (saved, port) = wired();
    // Mutate as much as there is: the command byte, a scratch RAM byte, the
    // output port, the keyboard's settings, and a half-finished command
    // with a scan code stuck behind a disabled clock.
    set_command_byte(&saved, CB_KBD_INT | CB_TRANSLATE);
    command(&saved, 0x60 | 0x05);
    poke_data(&saved, 0xc3);
    command(&saved, 0xd1);
    poke_data(&saved, OP_RESET | OP_A20);
    poke_data(&saved, 0xf3);
    poke_data(&saved, 0x20);
    poke_data(&saved, 0xed);
    command(&saved, 0xad);
    port.feed(&[0x1c, 0xf0]);
    saved.pump();
    command(&saved, 0xd4);

    let image = |dev: &Kbc8042| {
        let mut shape = MachineShape::new();
        shape.add_device("kbc", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("kbc", CLASS.name, CLASS.version).unwrap();
            dev.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };

    let first = image(&saved);
    let (restored, _other) = wired();
    let reader = StateReader::new(&first).unwrap();
    let chunk = reader
        .load("kbc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(image(&restored), first, "the two images are identical");
    assert!(restored.a20_enabled(), "and A20 came back open");

    // And the restored chip behaves: the buffer still holds the reply the
    // keyboard had already handed over, the acknowledges behind it are
    // still queued, and releasing the clock delivers the scan code that was
    // stuck behind them, translated as the command byte says.
    assert!(
        restored.irq1_asserted(),
        "and the interrupt came back with it"
    );
    command(&restored, 0xae);
    restored.pump();
    assert_eq!(data(&restored), KB_ACK, "an acknowledge the keyboard owed");
    for _ in 0..2 {
        assert_eq!(
            next_data(&restored),
            KB_ACK,
            "an acknowledge the keyboard owed"
        );
    }
    assert_eq!(next_data(&restored), 0x1e);
    restored.pump();
    assert_eq!(
        status(&restored) & ST_OBF,
        0,
        "and the trailing break prefix is still waiting for its code"
    );
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    let kbc = Kbc8042::new(&Props::new()).expect("no properties is legal");
    assert_eq!(kbc.port_name(), DEFAULT_PORT);
    let named =
        Kbc8042::new(&Props::new().with("port", "test.kbc.props")).expect("a port name is legal");
    assert_eq!(named.port_name(), "test.kbc.props");
    assert!(Kbc8042::new(&Props::new().with("prot", "x")).is_err());
}

#[test]
fn the_translation_table_is_the_documented_one() {
    // A handful of well-known entries, as a guard against a transcription
    // slip in 135 hand-entered numbers.
    for (set2, set1) in [
        (0x76u8, 0x01u8), // escape
        (0x16, 0x02),     // 1
        (0x1c, 0x1e),     // A
        (0x5a, 0x1c),     // enter
        (0x29, 0x39),     // space
        (0x66, 0x0e),     // backspace
        (0x12, 0x2a),     // left shift
        (0x14, 0x1d),     // left control
        (0x11, 0x38),     // left alt
        (0x58, 0x3a),     // caps lock
        (0x05, 0x3b),     // F1
        (0x83, 0x41),     // F7, the one reply byte translation changes
    ] {
        assert_eq!(TRANSLATE[set2 as usize], set1, "set 2 {set2:#04x}");
    }
    // Everything above the table's range is the identity, which is what
    // lets a keyboard's replies survive a translating controller.
    for byte in [KB_ACK, KB_BAT_OK, KB_RESEND, KB_ID_HIGH, SET2_EXTEND] {
        assert_eq!(TRANSLATE[byte as usize], byte);
    }
}
