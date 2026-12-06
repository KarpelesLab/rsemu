use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};
use crate::host::chardev::CharPort;

fn uart(chip: Chip) -> (Uart, Arc<CharPort>, Arc<Probe>) {
    let port = Arc::new(CharPort::new());
    let u = Uart::with_port(chip, Arc::clone(&port) as Arc<dyn CharDevice>);
    let irq = Probe::new();
    u.connect("irq", probe_wire(&irq)).unwrap();
    u.announce("");
    (u, port, irq)
}

#[test]
fn a_byte_written_reaches_the_host_and_one_typed_reaches_the_fifo() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let (u, port, irq) = uart(chip);
        for b in b"hi\n" {
            u.regs.write(FIFO, u32::from(*b), !0);
        }
        assert_eq!(port.drain(), b"hi\n");
        assert_ne!(u.peek(INT_RAW) & INT_TX_DONE, 0);
        assert!(!irq.high(), "nothing enabled");
        port.feed(b"ok");
        u.pump();
        assert_eq!(u.peek(STATUS) & 0xff, 2);
        assert_eq!(u.peek(FIFO), u32::from(b'o'), "a debug read peeks");
        assert_eq!(u.regs.read(FIFO, false), u32::from(b'o'));
        assert_eq!(u.regs.read(FIFO, false), u32::from(b'k'));
        assert_eq!(u.peek(STATUS) & 0xff, 0);
    }
}

#[test]
fn the_rx_full_interrupt_follows_the_threshold_and_the_timeout_a_quiet_pump() {
    let (u, port, irq) = uart(Chip::Esp32);
    // RXFIFO_FULL_THRHD = 2, RX_TOUT_EN.
    u.regs.write(CONF1, (1 << 31) | (0x60 << 8) | 2, !0);
    u.regs.write(INT_ENA, INT_RXFIFO_FULL | INT_RXFIFO_TOUT, !0);
    port.feed(b"a");
    u.pump();
    assert!(!irq.high());
    u.pump();
    assert!(irq.high(), "a quiet pump with a byte waiting is a timeout");
    assert_ne!(u.peek(INT_ST) & INT_RXFIFO_TOUT, 0);
    u.regs.write(INT_CLR, INT_RXFIFO_TOUT, !0);
    assert!(!irq.high());
    port.feed(b"b");
    u.pump();
    assert!(irq.high(), "two bytes reach the threshold");
    u.regs.read(FIFO, false);
    u.regs.read(FIFO, false);
    u.regs.write(INT_CLR, INT_RXFIFO_FULL, !0);
    assert!(!irq.high());
}

#[test]
fn the_s3_register_update_bit_reads_back_clear() {
    let (u, _port, _irq) = uart(Chip::Esp32S3);
    u.regs.write(ID_S3, REG_UPDATE, REG_UPDATE);
    assert_eq!(u.peek(ID_S3) & REG_UPDATE, 0);
}

#[test]
fn a_snapshot_round_trips() {
    let (u, port, _irq) = uart(Chip::Esp32);
    port.feed(b"abc");
    u.pump();
    u.regs.write(INT_ENA, 0x101, !0);
    let (restored, _, _) = uart(Chip::Esp32);
    snapshot_round_trip(&u, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.peek(FIFO), u32::from(b'a'));
}
