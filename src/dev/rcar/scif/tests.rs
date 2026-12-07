use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use crate::host::chardev::CharPort;
use alloc::vec::Vec;

fn wired(variant: Variant) -> (Scif, Arc<CharPort>) {
    let port = Arc::new(CharPort::new());
    let scif = Scif::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        variant,
        66_666_666,
    );
    (scif, port)
}

fn read(s: &Scif, offset: u64, len: usize) -> u32 {
    let mut buf = [0u8; 4];
    s.regs
        .read(offset, &mut buf[..len], MemAttrs::DEFAULT)
        .expect("a register read is legal");
    u32::from_le_bytes(buf)
}

fn write(s: &Scif, offset: u64, len: usize, value: u32) {
    s.regs
        .write(offset, &value.to_le_bytes()[..len], MemAttrs::DEFAULT)
        .expect("a register write is legal");
}

fn fsr(s: &Scif) -> u16 {
    read(s, SCFSR, 2) as u16
}

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

fn with_irq(variant: Variant) -> (Scif, Arc<CharPort>, Arc<Probe>) {
    let (scif, port) = wired(variant);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    scif.connect("irq", WireSource::new(wire, id))
        .expect("a SCIF drives irq");
    (scif, port, probe)
}

fn level(p: &Probe) -> u32 {
    p.level.load(Ordering::Relaxed)
}

#[test]
fn registers_come_out_of_reset_with_the_manual_values() {
    let (s, _port) = wired(Variant::Scif);
    assert_eq!(read(&s, SCSMR, 2), 0);
    assert_eq!(read(&s, SCBRR, 1), 0xff);
    assert_eq!(read(&s, SCSCR, 2), 0);
    assert_eq!(read(&s, SCFSR, 2), 0x0060, "TEND and TDFE");
    assert_eq!(read(&s, SCFCR, 2), 0);
    assert_eq!(read(&s, SCFDR, 2), 0);
    assert_eq!(read(&s, SCLSR, 2), 0);
    assert_eq!(read(&s, 0x80, 4), 0, "a reserved offset reads zero");
    write(&s, 0x80, 4, 0xdead_beef);
    assert_eq!(read(&s, 0x80, 4), 0, "and ignores writes");
    assert_eq!(read(&s, HSSRR, 2), 0, "no HSSRR on a plain SCIF");
}

#[test]
fn hello_reaches_the_host() {
    let (s, port) = wired(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_TE));
    for &b in b"hello" {
        assert_ne!(fsr(&s) & FSR_TDFE, 0, "room in the FIFO");
        write(&s, SCFTDR, 1, u32::from(b));
    }
    assert_eq!(port.drain(), b"hello".to_vec());
    assert_eq!(fsr(&s) & FSR_TEND, 0, "the last stop bit is still going");
    s.pump();
    assert_ne!(fsr(&s) & FSR_TEND, 0, "and the transmitter is idle again");
    assert_eq!(read(&s, SCFDR, 2) >> 8, 0);
}

#[test]
fn bytes_wait_for_te_and_for_a_host_that_takes_them() {
    let (s, port) = wired(Variant::Scif);
    write(&s, SCFTDR, 1, u32::from(b'x'));
    assert!(port.drain().is_empty(), "TE is clear");
    assert_eq!(read(&s, SCFDR, 2) >> 8, 1);
    assert_eq!(fsr(&s) & FSR_TEND, 0, "writing SCFTDR cleared TEND");

    while port.writable() {
        port.write(b".");
    }
    write(&s, SCSCR, 2, u32::from(SCR_TE));
    write(&s, SCFTDR, 1, u32::from(b'y'));
    assert_eq!(read(&s, SCFDR, 2) >> 8, 2, "the host refused both");
    let _ = port.drain();
    s.pump();
    assert_eq!(port.drain(), b"xy".to_vec(), "and nothing was lost");
    s.pump();
    assert_ne!(fsr(&s) & FSR_TEND, 0);
}

#[test]
fn a_driver_that_acks_tend_after_filling_still_gets_the_end_interrupt() {
    // The navi kernel's sequence: fill SCFTDR, read SCFSR and write it
    // back with TEND and TDFE cleared, enable TEIE, wait for TEND.
    let (s, port, probe) = with_irq(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_TE));
    for &b in b"0123456789" {
        write(&s, SCFTDR, 1, u32::from(b));
    }
    let seen = read(&s, SCFSR, 2);
    assert_eq!(seen & u32::from(FSR_TEND), 0, "nothing has finished yet");
    write(&s, SCFSR, 2, seen & !u32::from(FSR_TEND | FSR_TDFE));
    write(&s, SCSCR, 2, u32::from(SCR_TE | SCR_TEIE));
    assert_eq!(level(&probe), 0, "no end yet");
    s.pump();
    assert_eq!(port.drain(), b"0123456789".to_vec());
    assert_eq!(level(&probe), 1, "the transmit-end interrupt arrives");
}

#[test]
fn a_received_byte_raises_the_interrupt_with_rie() {
    let (s, port, probe) = with_irq(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_RE));
    port.feed(b"k");
    s.pump();
    assert_ne!(fsr(&s) & FSR_RDF, 0, "trigger level 1 is reached");
    assert_eq!(read(&s, SCFDR, 2) & 0x1f, 1);
    assert_eq!(level(&probe), 0, "not enabled yet");

    write(&s, SCSCR, 2, u32::from(SCR_RE | SCR_RIE));
    assert_eq!(level(&probe), 1);
    // The driver's handler: read the data, then clear RDF and DR.
    let _ = fsr(&s);
    assert_eq!(read(&s, SCFRDR, 1), u32::from(b'k'));
    write(&s, SCFSR, 2, u32::from(!(FSR_RDF | FSR_DR)));
    assert_eq!(fsr(&s) & (FSR_RDF | FSR_DR), 0);
    assert_eq!(level(&probe), 0);
}

#[test]
fn rdf_cannot_be_cleared_while_the_fifo_is_at_the_trigger() {
    let (s, port) = wired(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_RE));
    port.feed(b"ab");
    s.pump();
    let _ = fsr(&s);
    write(&s, SCFSR, 2, u32::from(!FSR_RDF));
    assert_ne!(fsr(&s) & FSR_RDF, 0, "two bytes are still at trigger 1");
}

#[test]
fn a_flag_not_read_as_one_is_not_cleared_by_writing_zero() {
    let (s, _port) = wired(Variant::Scif);
    // TEND is set out of reset, but the guest has not read SCFSR.
    write(&s, SCFSR, 2, 0);
    assert_ne!(fsr(&s) & FSR_TEND, 0);
    // Having read it, the same write now clears it.
    write(&s, SCFSR, 2, 0);
    assert_eq!(fsr(&s) & FSR_TEND, 0);
    // TDFE stays: the empty FIFO is at or below the trigger.
    assert_ne!(fsr(&s) & FSR_TDFE, 0);
}

#[test]
fn the_below_trigger_bytes_set_dr() {
    let (s, port) = wired(Variant::Scif);
    // RTRG = 01: trigger at 4 bytes.
    write(&s, SCFCR, 2, 1 << 6);
    write(&s, SCSCR, 2, u32::from(SCR_RE));
    port.feed(b"ab");
    s.pump();
    let f = fsr(&s);
    assert_eq!(f & FSR_RDF, 0);
    assert_ne!(f & FSR_DR, 0);
    write(&s, SCFSR, 2, u32::from(!FSR_DR));
    assert_ne!(fsr(&s) & FSR_DR, 0, "data is still there");
    let _ = read(&s, SCFRDR, 1);
    let _ = read(&s, SCFRDR, 1);
    write(&s, SCFSR, 2, u32::from(!FSR_DR));
    assert_eq!(fsr(&s) & FSR_DR, 0);
}

#[test]
fn fifo_reset_bits_empty_the_fifos() {
    let (s, port) = wired(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_RE));
    port.feed(b"abc");
    s.pump();
    write(&s, SCFTDR, 1, u32::from(b'z'));
    assert_eq!(read(&s, SCFDR, 2), (1 << 8) | 3);
    write(&s, SCFCR, 2, u32::from(FCR_RFRST | FCR_TFRST));
    assert_eq!(read(&s, SCFDR, 2), 0);
    // Held in reset: a byte written now is lost, and nothing is received.
    write(&s, SCFTDR, 1, u32::from(b'q'));
    port.feed(b"d");
    s.pump();
    assert_eq!(read(&s, SCFDR, 2), 0);
    write(&s, SCFCR, 2, 0);
    s.pump();
    assert_eq!(read(&s, SCFDR, 2), 1, "released, the receiver takes 'd'");
    write(&s, SCSCR, 2, u32::from(SCR_TE | SCR_RE));
    assert!(port.drain().is_empty(), "'z' and 'q' never went");
}

#[test]
fn a_debug_read_pops_nothing_and_arms_no_clear() {
    let (s, port) = wired(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_RE));
    port.feed(b"k");
    s.pump();
    let mut b = [0u8; 1];
    s.regs.read(SCFRDR, &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(b[0], b'k');
    assert_eq!(read(&s, SCFDR, 2) & 0x1f, 1, "still there");

    // A debugger reading SCFSR must not make the guest's next 0 a clear.
    let (t, _p) = wired(Variant::Scif);
    let mut h = [0u8; 2];
    t.regs.read(SCFSR, &mut h, MemAttrs::DEBUG).unwrap();
    write(&t, SCFSR, 2, 0);
    assert_ne!(fsr(&t) & FSR_TEND, 0);

    assert!(s.regs.write(SCFTDR, b"x", MemAttrs::DEBUG).is_err());
}

#[test]
fn byte_and_halfword_accesses_reach_their_lanes() {
    let (s, _port) = wired(Variant::Scif);
    write(&s, SCSCR, 1, 0x30);
    assert_eq!(read(&s, SCSCR, 2), 0x30);
    assert_eq!(read(&s, SCSCR, 4), 0x30);
    // A byte write to the high half of SCFSR cannot clear the flags.
    let _ = fsr(&s);
    write(&s, SCFSR + 1, 1, 0);
    assert_ne!(fsr(&s) & FSR_TEND, 0);
    // A byte read of the high half of SCBRR's slot reads zero.
    assert_eq!(read(&s, SCBRR + 1, 1), 0);
    assert!(s.regs.read(0, &mut [0u8; 8], MemAttrs::DEFAULT).is_err());
}

#[test]
fn transmit_interrupt_follows_tdfe_and_tie() {
    let (s, _port, probe) = with_irq(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_TIE));
    assert_eq!(level(&probe), 1, "the empty FIFO asks for data");
    write(&s, SCSCR, 2, 0);
    assert_eq!(level(&probe), 0);
}

#[test]
fn a_quiet_line_after_bytes_times_out() {
    let (s, port, probe) = with_irq(Variant::Scif);
    write(&s, SCSCR, 2, u32::from(SCR_RE | SCR_TOIE));
    s.regs.tick();
    assert_eq!(read(&s, SCLSR, 2), 0, "nothing heard, nothing to time out");
    port.feed(b"ack");
    s.pump();
    s.regs.tick();
    assert_eq!(read(&s, SCLSR, 2), 0, "bytes arrived during this slice");
    s.regs.tick();
    assert_eq!(
        read(&s, SCLSR, 2),
        u32::from(LSR_TO),
        "a quiet slice after them"
    );
    assert_eq!(level(&probe), 1, "TOIE enables it");
    write(&s, SCLSR, 2, 0);
    assert_eq!(read(&s, SCLSR, 2), 0, "read 1, write 0");
    assert_eq!(level(&probe), 0);
    s.regs.tick();
    assert_eq!(read(&s, SCLSR, 2), 0, "once per burst");
    port.feed(b"x");
    s.pump();
    write(&s, SCFCR, 2, u32::from(FCR_RFRST));
    s.regs.tick();
    s.regs.tick();
    assert_eq!(read(&s, SCLSR, 2), 0, "a receiver reset forgets it");
}

#[test]
fn loopback_overruns_into_orer() {
    let (s, port, probe) = with_irq(Variant::Scif);
    write(&s, SCFCR, 2, u32::from(FCR_LOOP));
    write(&s, SCSCR, 2, u32::from(SCR_TE | SCR_RE | SCR_REIE));
    for _ in 0..=16 {
        write(&s, SCFTDR, 1, u32::from(b'L'));
    }
    assert!(port.drain().is_empty(), "nothing reaches the host");
    assert_eq!(read(&s, SCFDR, 2) & 0x1f, 16);
    assert_eq!(read(&s, SCLSR, 2), u32::from(LSR_ORER));
    assert_eq!(level(&probe), 1, "REIE alone enables the overrun");
    write(&s, SCLSR, 2, 0);
    assert_eq!(read(&s, SCLSR, 2), 0);
}

#[test]
fn hscif_has_deep_fifos_and_wide_counts() {
    let (s, port) = wired(Variant::Hscif);
    write(&s, SCSCR, 2, u32::from(SCR_RE));
    let bytes: Vec<u8> = (0..200u32).map(|i| i as u8).collect();
    port.feed(&bytes);
    s.pump();
    assert_eq!(read(&s, SCFDR, 2), 128, "receive count in bits 7:0");
    write(&s, HSSRR, 2, 0x8007);
    assert_eq!(read(&s, HSSRR, 2), 0x8007);
    // 8 samples, n = 0, N = 0: 66.67 MHz / (8 * 2 * 1).
    write(&s, SCBRR, 1, 0);
    assert_eq!(s.baud_rate(), Some(66_666_666 / 16));
}

#[test]
fn baud_rate_follows_the_manual_formula() {
    let (s, _port) = wired(Variant::Scif);
    // Pφ = 66.67 MHz, n = 0, N = 17: 66_666_666 / (32 * 18) = 115740.
    write(&s, SCBRR, 1, 17);
    assert_eq!(s.baud_rate(), Some(115_740));
}

fn snapshot(s: &Scif) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("scif", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("scif", CLASS.name, CLASS.version).unwrap();
        s.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_v2_chunk_loads_into_this_build_and_the_port_runs_on() {
    let (saved, port) = wired(Variant::Scif);
    write(&saved, SCSCR, 2, u32::from(SCR_TE | SCR_RE));
    port.feed(b"in");
    saved.pump();
    let v4 = snapshot(&saved);
    // v3 is v4 without the trailing in-flight bytes — an empty sequence
    // here, so its eight-byte length and nothing else — and v2 is v3
    // without the `tx_draining` byte before that.
    let reader = StateReader::new(&v4).unwrap();
    let (class, version, data) = reader.load_raw("scif").unwrap();
    assert_eq!(
        version, 4,
        "this test knows how to undo v4 and nothing else"
    );
    assert_eq!(data[data.len() - 8..], [0u8; 8], "no bytes in flight");
    let mut w = StateWriter::new(reader.shape().clone());
    w.raw_chunk("scif", class, 2, &data[..data.len() - 9])
        .unwrap();
    let v2 = w.to_vec().unwrap();

    let (restored, other) = wired(Variant::Scif);
    let reader = StateReader::new(&v2).unwrap();
    let chunk = reader
        .load("scif", CLASS.name, CLASS.version, &{
            let mut m = crate::core::state::Migrations::new();
            crate::dev::rcar::scif::migrations(&mut m).expect("the component's migrations");
            m
        })
        .unwrap();
    assert!(chunk.migrated(), "the chain ran");
    restored.load(&mut chunk.reader()).unwrap();
    let want = saved.regs.state.lock().clone();
    assert_eq!(*restored.regs.state.lock(), want);
    assert_eq!(read(&restored, SCFRDR, 1), u32::from(b'i'));
    write(&restored, SCFTDR, 1, u32::from(b'o'));
    restored.pump();
    assert_eq!(other.drain(), b"o".to_vec(), "and it transmits");
    assert_ne!(fsr(&restored) & FSR_TEND, 0);
}

/// A channel on end `a` of a link, and the link.
fn linked() -> (Scif, Arc<crate::bus::uart::UartLink>) {
    let link = Arc::new(crate::bus::uart::UartLink::new());
    let scif = Scif::with_link(
        link.end(crate::bus::uart::Side::A),
        "link:test".to_string(),
        Variant::Scif,
        66_666_666,
    );
    (scif, link)
}

#[test]
fn bytes_on_a_link_the_channel_has_not_taken_survive_a_snapshot() {
    use crate::bus::uart::Side;

    // The peer has sent a frame and the receiver is off, so nothing has
    // pumped it into the FIFO: the bytes are on the board's own wire, in
    // nobody's chunk but this one. A restored machine has a fresh link,
    // and they used to be gone.
    let (saved, link) = linked();
    let peer = link.end(Side::B);
    assert_eq!(peer.write(b"\x02frame\x03"), 7);
    saved.pump();
    assert_eq!(
        link.in_flight(Side::A),
        b"\x02frame\x03",
        "still on the wire"
    );
    let bytes = snapshot(&saved);

    let (restored, fresh) = linked();
    assert!(fresh.in_flight(Side::A).is_empty());
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("scif", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(
        fresh.in_flight(Side::A),
        b"\x02frame\x03",
        "the bytes in flight were not restored"
    );
    assert_eq!(snapshot(&restored), bytes, "identical state bytes");

    // And the restored channel receives them once its receiver is on.
    write(&restored, SCSCR, 2, u32::from(SCR_RE));
    restored.pump();
    assert_eq!(read(&restored, SCFRDR, 1), 0x02);
    assert_eq!(read(&restored, SCFRDR, 1), u32::from(b'f'));
}

#[test]
fn a_v3_chunk_loads_with_an_idle_line() {
    // v3 is v4 without the in-flight bytes. Upgrading adds none: a v3
    // snapshot never had them, and inventing some would be worse.
    let (saved, link) = linked();
    link.end(crate::bus::uart::Side::B).write(b"lost");
    let v4 = snapshot(&saved);
    let reader = StateReader::new(&v4).unwrap();
    let (class, version, data) = reader.load_raw("scif").unwrap();
    assert_eq!(version, 4);
    // The sequence is its eight-byte length and then the four bytes.
    let mut w = StateWriter::new(reader.shape().clone());
    w.raw_chunk("scif", class, 3, &data[..data.len() - 12])
        .unwrap();
    let v3 = w.to_vec().unwrap();

    let (restored, fresh) = linked();
    let reader = StateReader::new(&v3).unwrap();
    let chunk = reader
        .load("scif", CLASS.name, CLASS.version, &{
            let mut m = crate::core::state::Migrations::new();
            crate::dev::rcar::scif::migrations(&mut m).expect("the component's migrations");
            m
        })
        .unwrap();
    assert!(chunk.migrated(), "the chain ran");
    restored.load(&mut chunk.reader()).unwrap();
    assert!(fresh.in_flight(crate::bus::uart::Side::A).is_empty());
    let want = saved.regs.state.lock().clone();
    assert_eq!(*restored.regs.state.lock(), want);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let (saved, port) = wired(Variant::Scif);
    write(&saved, SCSCR, 2, u32::from(SCR_RE | SCR_RIE));
    write(&saved, SCBRR, 1, 17);
    write(&saved, SCSMR, 2, 0x01);
    write(&saved, SCFCR, 2, 1 << 6);
    port.feed(b"abc");
    saved.pump();
    write(&saved, SCFTDR, 1, u32::from(b'q'));
    let _ = fsr(&saved);
    let bytes = snapshot(&saved);

    let (restored, _other) = wired(Variant::Scif);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("scif", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    let want = saved.regs.state.lock().clone();
    assert_eq!(*restored.regs.state.lock(), want);
    assert_eq!(snapshot(&restored), bytes, "identical state bytes");
    assert!(restored.irq_asserted());
    assert_eq!(read(&restored, SCFRDR, 1), u32::from(b'a'));
}

#[test]
fn a_board_realizes_it_and_the_scheduler_pumps_it() {
    use crate::core::clock::GlobalTime;
    use crate::core::value::Width;

    let mut options = crate::machine::BuildOptions::new();
    options.classes.insert(schema());
    for s in crate::machine::builtin::schemas() {
        options.classes.insert(s);
    }
    bind(&mut options.bindings).expect("nothing else claims rcar.scif");
    crate::machine::builtin::bind(&mut options.bindings).expect("ram");
    let mut registry = crate::core::Registry::new();
    register(&mut registry).expect("nothing else claims rcar.scif");
    crate::machine::builtin::register(&mut registry).expect("ram");

    let text = concat!(
        "machine \"m\" {\n",
        "  osc xtal = 14745600 Hz\n",
        "  space mem { width = 32 }\n",
        "  object sram \"ram\" { size = 4K }\n",
        "  object scif0 \"rcar.scif\" { clock = xtal / 1280, port = console, clock-hz = 66666666 }\n",
        "  map mem 0x20000000 size 4K = sram\n",
        "  map mem 0xffe40000 size 0x100 = scif0\n",
        "}\n"
    );
    let mut machine =
        crate::machine::build("t.machine", text, &registry, &options).expect("the board builds");
    let port = ports::get(&options.realize.hosts, "console")
        .expect("a port table")
        .expect("the SCIF opened its port");
    let space = Arc::clone(machine.space("mem").expect("mem"));
    let base = 0xffe4_0000u64;
    space
        .write(
            base + SCSCR,
            Width::U16,
            u64::from(SCR_TE | SCR_RE),
            MemAttrs::DEFAULT,
        )
        .expect("SCSCR");
    for &b in b"hi" {
        space
            .write(base + SCFTDR, Width::U8, u64::from(b), MemAttrs::DEFAULT)
            .expect("SCFTDR");
    }
    assert_eq!(port.drain(), b"hi".to_vec());

    port.feed(b"k");
    machine
        .run_for(GlobalTime::from_nanos(1_000_000))
        .expect("the machine runs");
    let fdr = space
        .read(base + SCFDR, Width::U16, MemAttrs::DEFAULT)
        .expect("SCFDR");
    assert_eq!(fdr & 0x1f, 1, "the scheduler's pump filled the FIFO");
    let byte = space
        .read(base + SCFRDR, Width::U8, MemAttrs::DEFAULT)
        .expect("SCFRDR");
    assert_eq!(byte, u64::from(b'k'));
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    let s = Scif::new(&Props::new().with("variant", "hscif")).expect("hscif is legal");
    assert_eq!(s.variant(), Variant::Hscif);
    assert_eq!(s.port_name(), DEFAULT_PORT);
    assert_eq!(s.baud_rate(), None, "no clock given");
    assert!(Scif::new(&Props::new().with("variant", "scifa")).is_err());
    assert!(Scif::new(&Props::new().with("prot", "x")).is_err());
}
