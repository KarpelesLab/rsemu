use super::*;
use crate::bus::i2c::I2cSlave;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// A target at 0x50: a byte register file with an auto-incrementing
/// pointer, the first byte of a write setting it.
#[derive(Debug)]
struct Target {
    inner: Mutex<(u8, bool, [u8; 256])>,
}

impl Default for Target {
    fn default() -> Target {
        Target {
            inner: Mutex::new((0, false, [0; 256])),
        }
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, _dir: Direction) -> Ack {
        let mut g = self.inner.lock();
        g.1 = true;
        if address == Address::Seven(0x50) {
            Ack::Ack
        } else {
            Ack::Nack
        }
    }
    fn write(&self, byte: u8) -> Ack {
        let mut g = self.inner.lock();
        if g.1 {
            g.0 = byte;
            g.1 = false;
        } else {
            let p = g.0;
            g.2[p as usize] = byte;
            g.0 = p.wrapping_add(1);
        }
        Ack::Ack
    }
    fn read(&self) -> u8 {
        let g = self.inner.lock();
        g.2[g.0 as usize]
    }
    fn read_ack(&self, _ack: Ack) {
        let mut g = self.inner.lock();
        g.0 = g.0.wrapping_add(1);
    }
    fn stop(&self) {}
}

fn controller() -> (I2c, Arc<Target>) {
    let bus = Arc::new(I2cBus::new());
    let t = Arc::new(Target::default());
    bus.attach(Arc::clone(&t) as Arc<dyn I2cSlave>).unwrap();
    (I2c::with_bus(Some(bus)), t)
}

fn w(c: &I2c, off: u64, v: u32) {
    c.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(c: &I2c, off: u64) -> u32 {
    let mut b = [0u8; 4];
    c.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

/// The navi driver's interrupt handler, for a single message ending in
/// a STOP: returns the bytes read and every status bit it saw.
fn driver(c: &I2c, addr: u8, read: bool, out: &[u8], len: usize) -> (alloc::vec::Vec<u8>, u32) {
    let mut buf = alloc::vec::Vec::new();
    let mut remaining = len;
    let mut index = 0;
    w(c, MAR, u32::from(addr << 1) | u32::from(read));
    if !read {
        w(c, DATA, u32::from(out[0]));
        remaining -= 1;
        index = 1;
    }
    w(c, MSR, 0x0a);
    w(c, MCR, 0x89);
    w(c, MSR, 0x75);
    w(c, MIER, if read { 0x73 } else { 0x79 });
    let mut nack = false;
    let mut seen = 0;
    for _ in 0..100 {
        if !c.irq_asserted() {
            break;
        }
        let mut st = r(c, MSR) & 0x7f;
        seen |= st;
        if st & MNR != 0 {
            w(c, MCR, 0x8a);
            w(c, MIER, 0x10);
            st &= 0x7e;
            nack = true;
        }
        if st & MST != 0 {
            w(c, MSR, st & !MST);
            break;
        }
        if nack {
            continue;
        }
        if !read {
            if st & MAT != 0 {
                w(c, MCR, 0x88);
                if remaining == 0 {
                    w(c, MCR, 0x8a);
                }
                w(c, MSR, st & !0x0d);
                st = r(c, MSR);
            }
            if st & MDE != 0 {
                if remaining > 0 {
                    w(c, DATA, u32::from(out[index]));
                    index += 1;
                    remaining -= 1;
                    w(c, MSR, 0x77);
                } else {
                    w(c, MCR, 0x8a);
                    w(c, MSR, 0x77);
                }
            }
        } else {
            if st & MAT != 0 {
                w(c, MCR, 0x88);
                if remaining <= 1 {
                    w(c, MCR, 0x8a);
                }
                w(c, MSR, 0x70);
                st = r(c, MSR);
            }
            if st & MDR != 0 {
                if remaining > 0 {
                    buf.push(r(c, DATA) as u8);
                    remaining -= 1;
                    if remaining <= 1 {
                        w(c, MCR, 0x8a);
                    }
                }
                w(c, MSR, 0x7d);
            }
        }
    }
    let status = seen;
    w(c, MCR, 0);
    w(c, MSR, 0);
    w(c, MIER, 0);
    (buf, status)
}

#[test]
fn a_write_then_a_read_round_trip_through_the_target() {
    let (c, t) = controller();
    let (_, st) = driver(&c, 0x50, false, &[0x10, 0xaa, 0xbb, 0xcc], 4);
    assert_ne!(st & MST, 0);
    assert_eq!(st & MNR, 0);
    assert_eq!(&t.inner.lock().2[0x10..0x13], &[0xaa, 0xbb, 0xcc]);
    // Point back at 0x10 and read three.
    driver(&c, 0x50, false, &[0x10], 1);
    let (got, st) = driver(&c, 0x50, true, &[], 3);
    assert_eq!(got, [0xaa, 0xbb, 0xcc]);
    assert_ne!(st & MST, 0);
    assert!(!c.irq_asserted(), "nothing raised after the cleanup");
}

#[test]
fn a_single_byte_read_is_not_acknowledged_and_still_stops() {
    let (c, t) = controller();
    t.inner.lock().2[0] = 0x5a;
    let (got, st) = driver(&c, 0x50, true, &[], 1);
    assert_eq!(got, [0x5a]);
    assert_ne!(st & MST, 0);
}

#[test]
fn an_absent_address_is_refused_and_the_stop_still_goes_out() {
    let (c, _) = controller();
    let (_, st) = driver(&c, 0x23, false, &[0x00], 1);
    assert_ne!(st & MNR, 0, "MNR stays set");
    assert_ne!(st & MST, 0);
}

#[test]
fn a_start_request_alone_sends_the_start() {
    // The order the driver uses for some messages: no MSR write between
    // the start request and enabling interrupts.
    let (c, t) = controller();
    w(&c, MAR, 0x50 << 1);
    w(&c, DATA, 0x07);
    w(&c, MSR, 0x0a);
    w(&c, MCR, 0x89);
    assert_ne!(r(&c, MSR) & MAT, 0, "the address went out");
    w(&c, MCR, 0x88);
    w(&c, MIER, 0x79);
    assert!(c.irq_asserted());
    w(&c, MCR, 0x8a);
    w(&c, MSR, r(&c, MSR) & !0x0d);
    assert_ne!(r(&c, MSR) & MST, 0, "the byte, then the STOP");
    assert_eq!(t.inner.lock().0, 0x07, "the byte set the pointer");
}

#[test]
fn the_bus_never_reads_busy() {
    let (c, _) = controller();
    w(&c, MCR, 0xff);
    assert_eq!(r(&c, MCR) & (1 << 5), 0);
}

#[test]
fn status_bits_clear_by_writing_zero() {
    let (c, _) = controller();
    c.regs.state.lock().set(MSR, 0x7f);
    w(&c, MSR, 0x75);
    assert_eq!(r(&c, MSR), 0x75);
}

#[test]
fn a_snapshot_round_trips() {
    let (c, _) = controller();
    w(&c, MAR, 0x50 << 1);
    w(&c, DATA, 0x42);
    w(&c, MSR, 0x0a);
    w(&c, MCR, 0x89);
    w(&c, MSR, 0x75);
    w(&c, MIER, 0x79);
    let save = |c: &I2c| {
        let mut shape = MachineShape::new();
        shape.add_device("i2c", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("i2c", CLASS.name, CLASS.version).unwrap();
            c.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&c);
    let (back, _) = controller();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("i2c", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = c.regs.state.lock().clone();
    assert_eq!(*back.regs.state.lock(), want);
    assert_eq!(save(&back), bytes);
    // The message is part-way through, so the fabric has a transfer open
    // — and the fabric is not a device. The controller carries its
    // routing, or the restored machine's next byte reaches nobody.
    let open = c.regs.bus.as_ref().unwrap().transaction();
    assert!(open.is_some(), "the START went out and 0x50 answered");
    assert_eq!(back.regs.bus.as_ref().unwrap().transaction(), open);
    assert_eq!(back.regs.bus.as_ref().unwrap().write(0x99), Ack::Ack);
}
