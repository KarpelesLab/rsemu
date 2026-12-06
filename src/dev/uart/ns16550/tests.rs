use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use crate::host::chardev::CharPort;

fn wired() -> (Uart16550, Arc<CharPort>) {
    let port = Arc::new(CharPort::new());
    let uart = Uart16550::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        DEFAULT_FREQUENCY_HZ,
    );
    (uart, port)
}

fn peek(u: &Uart16550, index: u64) -> u8 {
    let mut byte = [0u8; 1];
    u.regs
        .read(index, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn poke(u: &Uart16550, index: u64, value: u8) {
    u.regs
        .write(index, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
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

fn with_irq() -> (Uart16550, Arc<CharPort>, Arc<Probe>) {
    let (uart, port) = wired();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    uart.connect("irq", WireSource::new(wire, id))
        .expect("a 16550 drives irq");
    (uart, port, probe)
}

#[test]
fn a_byte_written_to_thr_reaches_the_host() {
    let (uart, port) = wired();
    poke(&uart, 0, b'A');
    assert_eq!(port.drain(), b"A".to_vec());
    assert_eq!(peek(&uart, 5) & (LSR_THRE | LSR_TEMT), LSR_THRE | LSR_TEMT);
}

#[test]
fn a_byte_fed_by_the_host_is_read_from_rbr_once() {
    let (uart, port) = wired();
    port.feed(b"hi");
    uart.pump();
    assert_eq!(peek(&uart, 5) & LSR_DR, LSR_DR);
    assert_eq!(peek(&uart, 0), b'h');
    assert_eq!(peek(&uart, 0), b'i');
    assert_eq!(peek(&uart, 5) & LSR_DR, 0);
    assert_eq!(peek(&uart, 0), 0, "an empty FIFO reads as zero");
}

#[test]
fn the_registers_repeat_because_only_three_address_lines_are_decoded() {
    let (uart, _port) = wired();
    poke(&uart, 7, 0x5a);
    assert_eq!(peek(&uart, 7), 0x5a);
    assert_eq!(peek(&uart, 0x0f), 0x5a, "offset 15 is offset 7");
    assert_eq!(peek(&uart, 0xff), 0x5a);
}

#[test]
fn the_scratch_register_is_how_software_finds_the_chip() {
    let (uart, _port) = wired();
    for probe in [0x00u8, 0xa5, 0xff] {
        poke(&uart, 7, probe);
        assert_eq!(peek(&uart, 7), probe);
    }
}

#[test]
fn dlab_swaps_the_first_two_registers_for_the_divisor() {
    let (uart, port) = wired();
    poke(&uart, 3, LCR_DLAB);
    poke(&uart, 0, 0x0c);
    poke(&uart, 1, 0x01);
    assert_eq!(peek(&uart, 0), 0x0c);
    assert_eq!(peek(&uart, 1), 0x01);
    assert!(port.drain().is_empty(), "and nothing was transmitted");

    // Clearing DLAB gives the data and enable registers back.
    poke(&uart, 3, 0x03);
    poke(&uart, 0, b'X');
    assert_eq!(port.drain(), b"X".to_vec());
}

#[test]
fn received_data_raises_the_interrupt_and_reading_it_clears_it() {
    let (uart, port, probe) = with_irq();
    port.feed(b"z");
    uart.pump();
    assert_eq!(probe.level.load(Ordering::Relaxed), 0, "not enabled yet");

    poke(&uart, 1, IER_ERBFI);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    assert_eq!(peek(&uart, 2) & 0x0f, IIR_RDA);
    assert_eq!(peek(&uart, 0), b'z');
    assert_eq!(probe.level.load(Ordering::Relaxed), 0);
    assert_eq!(peek(&uart, 2) & 0x0f, IIR_NONE);
}

#[test]
fn enabling_the_transmit_interrupt_with_an_empty_holding_register_raises_one() {
    // The case a naive edge model gets wrong, and the reason a driver can
    // start a transmission at all.
    let (uart, _port, probe) = with_irq();
    poke(&uart, 1, IER_ETBEI);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    assert_eq!(peek(&uart, 2) & 0x0f, IIR_THRE);
    // And reading IIR is the acknowledgement.
    assert_eq!(probe.level.load(Ordering::Relaxed), 0);
    // Writing a byte arms it again, because the byte leaves immediately.
    poke(&uart, 0, b'q');
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
}

#[test]
fn line_status_beats_received_data_beats_transmitter_empty() {
    let (uart, port, _probe) = with_irq();
    poke(&uart, 1, IER_ERBFI | IER_ETBEI | IER_ELSI);
    port.feed(b"x");
    uart.pump();
    assert_eq!(peek(&uart, 2) & 0x0f, IIR_RDA, "data beats THRE");

    // Overrun the FIFO to raise a line status condition. Through
    // loopback, because bytes the host is still holding are not bytes the
    // receiver has lost: the port pushes back rather than overrunning.
    poke(&uart, 4, MCR_LOOP);
    for _ in 0..=FIFO_DEPTH {
        poke(&uart, 0, b'y');
    }
    assert_eq!(peek(&uart, 2) & 0x0f, IIR_RLS, "and line status beats both");
    assert_eq!(peek(&uart, 5) & LSR_OE, LSR_OE);
    assert_eq!(peek(&uart, 5) & LSR_OE, 0, "reading LSR clears it");
}

#[test]
fn a_host_that_will_not_take_a_byte_stalls_the_transmitter() {
    // Back pressure arrives as the hardware would deliver it, rather than
    // as a dropped character.
    let (uart, port) = wired();
    // Fill the port so nothing more fits.
    while port.writable() {
        port.write(b".");
    }
    poke(&uart, 0, b'A');
    assert_eq!(peek(&uart, 5) & LSR_THRE, 0, "the holding register is full");
    let _ = port.drain();
    uart.pump();
    assert_eq!(peek(&uart, 5) & LSR_THRE, LSR_THRE);
    assert_eq!(port.drain(), b"A".to_vec(), "and the byte was not lost");
}

#[test]
fn loopback_ties_the_transmitter_to_the_receiver() {
    let (uart, port) = wired();
    poke(&uart, 4, MCR_LOOP);
    poke(&uart, 0, b'L');
    assert!(port.drain().is_empty(), "nothing reaches the host");
    assert_eq!(peek(&uart, 5) & LSR_DR, LSR_DR);
    assert_eq!(peek(&uart, 0), b'L');
}

#[test]
fn loopback_crosses_the_modem_outputs_onto_the_inputs_the_data_sheet_names() {
    // PC16550D §8.6.8: in loopback MSR bit 4 (CTS) "is equivalent to RTS
    // in the MCR" (bit 1), bit 5 (DSR) to DTR (bit 0), bit 6 (RI) to
    // OUT 1 (bit 2) and bit 7 (DCD) to OUT 2 (bit 3).
    let (uart, _port) = wired();
    for (mcr, msr, what) in [
        (0x01, 0x20, "DTR appears as DSR"),
        (0x02, 0x10, "RTS appears as CTS"),
        (0x04, 0x40, "OUT1 appears as RI"),
        (0x08, 0x80, "OUT2 appears as DCD"),
        // What a driver's presence test writes — OUT2 and RTS — and the
        // DCD and CTS it expects back.
        (0x0a, 0x90, "OUT2|RTS appears as DCD|CTS"),
    ] {
        poke(&uart, 4, MCR_LOOP | mcr);
        assert_eq!(peek(&uart, 6) & 0xf0, msr, "{what}");
    }
    poke(&uart, 4, 0x0f);
    assert_eq!(peek(&uart, 6), 0, "out of loopback nothing is attached");
}

#[test]
fn the_fifo_control_register_reports_a_16550a() {
    let (uart, _port) = wired();
    assert_eq!(peek(&uart, 2) & IIR_FIFO_ENABLED, 0, "FIFOs start off");
    poke(&uart, 2, 0x01);
    assert_eq!(peek(&uart, 2) & IIR_FIFO_ENABLED, IIR_FIFO_ENABLED);
}

#[test]
fn clearing_the_receive_fifo_discards_what_was_in_it() {
    let (uart, port) = wired();
    port.feed(b"abc");
    uart.pump();
    poke(&uart, 2, 0x01 | 0x02);
    assert_eq!(peek(&uart, 5) & LSR_DR, 0);
}

#[test]
fn a_debug_read_pops_nothing_and_a_debug_write_is_refused() {
    let (uart, port) = wired();
    port.feed(b"k");
    uart.pump();
    let mut byte = [0u8; 1];
    uart.regs.read(0, &mut byte, MemAttrs::DEBUG).unwrap();
    assert_eq!(byte[0], b'k');
    assert_eq!(peek(&uart, 5) & LSR_DR, LSR_DR, "still there");
    assert_eq!(peek(&uart, 0), b'k');

    assert!(uart.regs.write(0, b"x", MemAttrs::DEBUG).is_err());
    assert!(port.drain().is_empty());
}

#[test]
fn an_access_that_is_not_a_single_byte_is_refused() {
    let (uart, _port) = wired();
    assert!(uart.regs.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
    assert!(uart.regs.write(0, &[0u8; 4], MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_snapshot_round_trips_the_register_file_and_the_fifo() {
    let (saved, port) = wired();
    port.feed(b"abc");
    saved.pump();
    poke(&saved, 3, LCR_DLAB);
    poke(&saved, 0, 0x0c);
    poke(&saved, 3, 0x1b);
    poke(&saved, 1, IER_ERBFI);
    poke(&saved, 7, 0x77);

    let mut shape = MachineShape::new();
    shape.add_device("uart", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("uart", CLASS.name, CLASS.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let (restored, _other) = wired();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("uart", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(peek(&restored, 3), 0x1b);
    assert_eq!(peek(&restored, 7), 0x77);
    assert_eq!(peek(&restored, 1), IER_ERBFI);
    assert_eq!(peek(&restored, 0), b'a', "and the FIFO came back");
    assert!(restored.irq_asserted());
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    let uart = Uart16550::new(&Props::new().with("frequency", 1_843_200u64))
        .expect("a frequency is legal");
    assert_eq!(uart.frequency_hz(), 1_843_200);
    assert_eq!(uart.port_name(), DEFAULT_PORT);
    assert!(Uart16550::new(&Props::new().with("prot", "x")).is_err());
}
