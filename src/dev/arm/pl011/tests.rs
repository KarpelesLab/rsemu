use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use crate::host::chardev::CharPort;

fn wired() -> (Pl011, Arc<CharPort>) {
    let port = Arc::new(CharPort::new());
    let uart = Pl011::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        DEFAULT_CLOCK_HZ,
    );
    (uart, port)
}

fn peek(u: &Pl011, offset: u64) -> u32 {
    let mut bytes = [0u8; 4];
    u.regs
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(bytes)
}

fn poke(u: &Pl011, offset: u64, value: u32) {
    u.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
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

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }
}

fn with_irq() -> (Pl011, Arc<CharPort>, Arc<Probe>) {
    let (uart, port) = wired();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    uart.connect("irq", WireSource::new(wire, id))
        .expect("a PL011 drives irq");
    (uart, port, probe)
}

#[test]
fn the_reserved_bits_of_uartcr_read_zero() {
    let (uart, _port) = wired();
    poke(&uart, 0x030, 0xffff_ffff);
    assert_eq!(
        peek(&uart, 0x030),
        0xff87,
        "bits 6:3 are reserved (TRM §3.3.8)"
    );
}

#[test]
fn a_written_byte_reaches_the_host() {
    let (uart, port) = wired();
    poke(&uart, 0x000, u32::from(b'A'));
    assert_eq!(port.drain(), b"A".to_vec());
    // And the transmit FIFO is empty again, which UARTFR must say.
    assert_ne!(peek(&uart, 0x018) & FR_TXFE, 0);
    assert_eq!(peek(&uart, 0x018) & FR_BUSY, 0);
}

#[test]
fn a_host_byte_arrives_in_the_receive_fifo() {
    let (uart, port) = wired();
    poke(&uart, 0x02c, LCRH_FEN);
    port.feed(b"hi");
    assert_ne!(peek(&uart, 0x018) & FR_RXFE, 0, "nothing has been pumped");
    uart.pump();
    assert_eq!(peek(&uart, 0x018) & FR_RXFE, 0, "RXFE with two bytes in");
    assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'h'));
    assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'i'));
    assert_ne!(peek(&uart, 0x018) & FR_RXFE, 0, "the FIFO should be empty");
}

#[test]
fn a_debug_read_of_the_data_register_does_not_pop_the_fifo() {
    // `ROADMAP.md` §15, invariant 5: a debugger's read must not be a
    // guest's read.
    let (uart, port) = wired();
    port.feed(b"x");
    uart.pump();
    let mut bytes = [0u8; 4];
    uart.regs
        .read(0x000, &mut bytes, MemAttrs::DEBUG)
        .expect("a debug read is legal");
    assert_eq!(bytes[0], b'x');
    assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'x'), "still there");
}

#[test]
fn a_debug_write_is_refused_rather_than_performed() {
    let (uart, port) = wired();
    assert!(
        uart.regs
            .write(0x000, &1u32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    assert!(port.drain().is_empty(), "nothing may reach the console");
}

#[test]
fn the_receive_interrupt_follows_the_fifo_rather_than_being_latched() {
    let (uart, port, probe) = with_irq();
    poke(&uart, 0x02c, LCRH_FEN);
    poke(&uart, 0x038, INT_RX | INT_RT);
    assert!(!probe.high());
    port.feed(b"a");
    uart.pump();
    // One byte is below the half-full trigger, so this is the *timeout*
    // interrupt and nothing else — the bit a naive model leaves out.
    assert!(probe.high(), "RTIS must assert with data in the FIFO");
    assert_eq!(peek(&uart, 0x03c) & INT_RX, 0, "not yet at the trigger");
    assert_ne!(peek(&uart, 0x03c) & INT_RT, 0);
    // Writing UARTICR does not clear it: the FIFO still has the byte.
    poke(&uart, 0x044, INT_MASK);
    assert!(probe.high(), "the byte is still in the FIFO");
    assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'a'));
    assert!(!probe.high(), "draining the FIFO is what clears it");
}

#[test]
fn timed_the_receive_interrupt_latches_at_its_level() {
    let (uart, _port, probe) = with_irq();
    uart.set_timed(true);
    uart.set_fifo_depth(FIFO_DEPTH_R1P5);
    poke(&uart, 0x02c, LCRH_FEN);
    // RXIFLSEL = 0b001: a quarter of 32, eight.
    poke(&uart, 0x034, 1 << 3);
    poke(&uart, 0x038, INT_RX);
    for byte in 0..7 {
        uart.receive_framed(byte, false, false);
    }
    assert!(!probe.high(), "seven is below the level");
    uart.receive_framed(7, false, false);
    assert!(probe.high(), "eight reaches it");
    // Cleared by hand, it stays clear with the FIFO standing at eight.
    poke(&uart, 0x044, INT_RX);
    assert!(!probe.high());
    uart.receive_framed(8, false, false);
    assert!(
        probe.high(),
        "a character at or above the level sets it again"
    );
    // Reading down below the level clears it.
    let _ = peek(&uart, 0x000);
    assert!(probe.high(), "eight left");
    let _ = peek(&uart, 0x000);
    assert!(!probe.high(), "seven");
}

#[test]
fn the_masked_status_register_is_the_raw_one_and_the_mask() {
    let (uart, port) = wired();
    poke(&uart, 0x02c, LCRH_FEN);
    port.feed(b"a");
    uart.pump();
    assert_ne!(peek(&uart, 0x03c) & INT_RT, 0, "raw");
    assert_eq!(peek(&uart, 0x040) & INT_RT, 0, "masked off");
    poke(&uart, 0x038, INT_RT);
    assert_ne!(peek(&uart, 0x040) & INT_RT, 0, "masked in");
}

#[test]
fn an_overrun_is_reported_and_cleared_through_the_error_registers() {
    // Loopback, because that is the only way this model can overrun at
    // all: bytes from the *host* stay in the character port until the
    // receive FIFO has room, which is back pressure rather than data loss
    // and is the same choice the transmit side makes. A byte the chip
    // generated itself has nowhere to wait.
    let (uart, _) = wired();
    poke(&uart, 0x02c, LCRH_FEN);
    poke(&uart, 0x030, CR_UARTEN | CR_TXE | CR_RXE | CR_LBE);
    for _ in 0..FIFO_DEPTH + 4 {
        poke(&uart, 0x000, u32::from(b'x'));
    }
    assert_ne!(peek(&uart, 0x03c) & INT_OE, 0, "the FIFO overflowed");
    assert_ne!(peek(&uart, 0x004) & 0x8, 0, "UARTRSR reports OE");
    poke(&uart, 0x004, 0);
    assert_eq!(peek(&uart, 0x004), 0, "any write to UARTECR clears it");
    poke(&uart, 0x044, INT_OE);
    assert_eq!(peek(&uart, 0x03c) & INT_OE, 0, "UARTICR clears the raw bit");
}

#[test]
fn loopback_puts_a_transmitted_byte_in_this_chips_own_receiver() {
    let (uart, port) = wired();
    poke(&uart, 0x02c, LCRH_FEN);
    poke(&uart, 0x030, CR_UARTEN | CR_TXE | CR_RXE | CR_LBE);
    poke(&uart, 0x000, u32::from(b'L'));
    assert!(port.drain().is_empty(), "loopback must not reach the host");
    assert_eq!(peek(&uart, 0x000) & 0xff, u32::from(b'L'));
}

#[test]
fn the_identification_registers_are_what_an_amba_bus_looks_for() {
    // A driver never binds without these, and the failure looks like a
    // console that is in the device tree and silent.
    let (uart, _) = wired();
    let mut periph = 0u32;
    for (i, at) in (0xfe0..0xff0).step_by(4).enumerate() {
        periph |= (peek(&uart, at) & 0xff) << (i * 8);
    }
    assert_eq!(periph, 0x0014_1011, "PL011, designer Arm, revision 2");
    let mut pcell = 0u32;
    for (i, at) in (0xff0..0x1000).step_by(4).enumerate() {
        pcell |= (peek(&uart, at) & 0xff) << (i * 8);
    }
    assert_eq!(pcell, 0xb105_f00d, "the PrimeCell constant");
}

/// A backend that refuses every byte until it is told not to — which is
/// what a full pipe or an undrained terminal looks like to a device.
#[derive(Debug, Default)]
struct Blocked {
    open: AtomicU32,
    taken: Mutex<alloc::vec::Vec<u8>>,
}

impl CharDevice for Blocked {
    fn read(&self, _dst: &mut [u8]) -> usize {
        0
    }

    fn write(&self, src: &[u8]) -> usize {
        if self.open.load(Ordering::Relaxed) == 0 || src.is_empty() {
            return 0;
        }
        self.taken.lock().push(src[0]);
        1
    }

    fn writable(&self) -> bool {
        self.open.load(Ordering::Relaxed) != 0
    }
}

#[test]
fn back_pressure_leaves_the_bytes_in_the_transmit_fifo() {
    // The point of modelling it at all: a guest that writes faster than
    // the host drains must *wait*, not have its output dropped.
    let host = Arc::new(Blocked::default());
    let uart = Pl011::with_port(
        Arc::clone(&host) as Arc<dyn CharDevice>,
        "test".to_string(),
        DEFAULT_CLOCK_HZ,
    );
    poke(&uart, 0x02c, LCRH_FEN);
    for byte in b"0123456789abcdefXY" {
        poke(&uart, 0x000, u32::from(*byte));
    }
    assert_ne!(peek(&uart, 0x018) & FR_TXFF, 0, "the FIFO must fill up");
    assert!(host.taken.lock().is_empty(), "the host took nothing");
    host.open.store(1, Ordering::Relaxed);
    uart.pump();
    assert_eq!(
        &*host.taken.lock(),
        b"0123456789abcdef",
        "sixteen fitted; the last two were refused at the FIFO, not lost by the host"
    );
    assert_ne!(peek(&uart, 0x018) & FR_TXFE, 0);
}

/// Everything `save` writes, as bytes — the state hash, in the only form
/// this crate has one.
fn snapshot(u: &Pl011) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("uart", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("uart", CLASS.name, CLASS.version).unwrap();
        u.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn state_round_trips_to_an_identical_hash() {
    let (uart, port) = wired();
    poke(&uart, 0x02c, LCRH_FEN);
    poke(&uart, 0x038, INT_RX);
    poke(&uart, 0x024, 0x1234);
    port.feed(b"abc");
    uart.pump();
    let bytes = snapshot(&uart);

    let (restored, _other) = wired();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("uart", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(snapshot(&uart), snapshot(&restored), "the state hash");
    assert_eq!(peek(&restored, 0x024), 0x1234, "and the divisor came back");
    assert_eq!(
        peek(&restored, 0x000) & 0xff,
        u32::from(b'a'),
        "the FIFO too"
    );
}
