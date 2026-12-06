use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn w(c: &Can, off: u64, bytes: &[u8]) {
    Registers(Arc::clone(&c.shared))
        .write(off, bytes, MemAttrs::DEFAULT)
        .unwrap();
}

fn r16(c: &Can, off: u64) -> u16 {
    let mut b = [0u8; 2];
    Registers(Arc::clone(&c.shared))
        .read(off, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    u16::from_le_bytes(b)
}

fn r8(c: &Can, off: u64) -> u8 {
    let mut b = [0u8; 1];
    Registers(Arc::clone(&c.shared))
        .read(off, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    b[0]
}

#[test]
fn the_start_up_handshake_completes() {
    // The driver's sequence: reset mode, wait for STR bit 8; operating
    // mode, wait for bits 9:8 clear.
    let c = Can::default();
    let ctlr = r16(&c, CTLR);
    w(&c, CTLR, &((ctlr & 0xf8ff) | 0x0300).to_le_bytes());
    assert_ne!(r16(&c, STR) & 0x100, 0, "in reset");
    let ctlr = r16(&c, CTLR);
    w(&c, CTLR, &(ctlr & 0xfcff).to_le_bytes());
    assert_eq!(r16(&c, STR) & 0x300, 0, "operating");
    w(&c, CTLR, &0x0200u16.to_le_bytes());
    assert_eq!(r16(&c, STR), 0x200, "halted");
}

#[test]
fn status_is_not_writable() {
    let c = Can::default();
    w(&c, STR, &[0xff, 0xff]);
    assert_eq!(r16(&c, STR), 0);
}

#[test]
fn a_transmission_completes_and_interrupts_when_enabled() {
    let c = Can::default();
    w(&c, IER, &[ISR_SENT]);
    w(&c, MCTL + 32, &[0]);
    assert!(!c.shared.state.lock().irq());
    w(&c, MCTL + 32, &[MCTL_TRMREQ]);
    assert_eq!(r8(&c, MCTL + 32), MCTL_SENTDATA, "sent, request gone");
    assert!(c.shared.state.lock().irq());
    // The handler writes back what it did not handle.
    let isr = r8(&c, ISR);
    w(&c, ISR, &[isr & !ISR_SENT]);
    assert_eq!(r8(&c, ISR), 0);
    assert!(!c.shared.state.lock().irq());
}

#[test]
fn the_rest_is_storage() {
    let c = Can::default();
    w(&c, 0x844, &0x1234_5678u32.to_le_bytes());
    let mut b = [0u8; 4];
    Registers(Arc::clone(&c.shared))
        .read(0x844, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(u32::from_le_bytes(b), 0x1234_5678);
}

#[test]
fn a_snapshot_round_trips() {
    let c = Can::default();
    w(&c, CTLR, &0x0300u16.to_le_bytes());
    w(&c, IER, &[0x11]);
    w(&c, MCTL + 3, &[MCTL_TRMREQ]);
    let save = |c: &Can| {
        let mut shape = MachineShape::new();
        shape.add_device("can", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("can", CLASS.name, CLASS.version).unwrap();
            c.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&c);
    let back = Can::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("can", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = c.shared.state.lock().clone();
    assert_eq!(*back.shared.state.lock(), want);
    assert_eq!(save(&back), bytes);
}
