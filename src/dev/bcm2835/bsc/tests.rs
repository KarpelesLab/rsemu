use super::*;
use crate::bus::i2c::I2cSlave;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

/// A target at 0x50: a byte register file whose pointer the first byte
/// of a write sets, auto-incrementing, keeping it across a STOP.
#[derive(Debug)]
struct Target {
    inner: Mutex<(u8, bool, [u8; 256], Vec<&'static str>)>,
}

impl Default for Target {
    fn default() -> Target {
        Target {
            inner: Mutex::new((0, false, [0; 256], Vec::new())),
        }
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, _dir: Direction) -> Ack {
        let mut g = self.inner.lock();
        if address == Address::Seven(0x50) {
            g.1 = true;
            g.3.push("start");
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
    fn stop(&self) {
        self.inner.lock().3.push("stop");
    }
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

fn master() -> (Bsc, Arc<Target>, Arc<Probe>) {
    let bus = Arc::new(I2cBus::new());
    let t = Arc::new(Target::default());
    bus.attach(Arc::clone(&t) as Arc<dyn I2cSlave>).unwrap();
    let bsc = Bsc::with_bus(Some(bus));
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    bsc.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
    (bsc, t, probe)
}

fn w(b: &Bsc, off: u64, v: u32) {
    b.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(b: &Bsc, off: u64) -> u32 {
    let mut buf = [0u8; 4];
    b.regs.read(off, &mut buf, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(buf)
}

#[test]
fn registers_come_out_of_reset_with_the_document_values() {
    let (b, _, _) = master();
    assert_eq!(r(&b, S), S_TXD | S_TXE);
    assert_eq!(r(&b, DIV), 0x5dc);
    assert_eq!(r(&b, DEL), 0x0030_0030);
    assert_eq!(r(&b, CLKT), 0x40);
}

#[test]
fn a_write_then_a_read_reach_the_target() {
    let (b, t, _) = master();
    w(&b, A, 0x50);
    // Write 0x10 <- [0xaa, 0xbb]: the register number, then the data.
    w(&b, DLEN, 3);
    for v in [0x10, 0xaa, 0xbb] {
        w(&b, FIFO, v);
    }
    w(&b, C, C_I2CEN | C_ST);
    assert_eq!(r(&b, S) & (S_DONE | S_TA | S_ERR), S_DONE);
    assert_eq!(r(&b, DLEN), 0, "done: nothing remaining");
    assert_eq!(t.inner.lock().2[0x10..0x12], [0xaa, 0xbb]);
    w(&b, S, S_DONE);
    // Point at 0x10, then read two.
    w(&b, DLEN, 1);
    w(&b, FIFO, 0x10);
    w(&b, C, C_I2CEN | C_ST);
    w(&b, DLEN, 2);
    w(&b, C, C_I2CEN | C_ST | C_READ | C_CLEAR);
    assert_ne!(r(&b, S) & S_DONE, 0);
    assert_eq!(r(&b, S) & S_RXD, S_RXD);
    assert_eq!(r(&b, FIFO), 0xaa);
    assert_eq!(r(&b, FIFO), 0xbb);
    assert_eq!(r(&b, S) & S_RXD, 0);
    assert_eq!(
        t.inner.lock().3,
        ["start", "stop", "start", "stop", "start", "stop"]
    );
}

#[test]
fn a_write_waits_for_its_bytes_and_txw_interrupts_until_then() {
    let (b, t, probe) = master();
    w(&b, A, 0x50);
    w(&b, DLEN, 2);
    w(&b, C, C_I2CEN | C_INTT | C_INTD | C_ST);
    assert_eq!(r(&b, S) & (S_TA | S_TXW), S_TA | S_TXW);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1, "TXW");
    assert_eq!(r(&b, DLEN), 2, "active: bytes remaining");
    w(&b, FIFO, 0x20);
    assert_eq!(r(&b, DLEN), 1);
    w(&b, FIFO, 0x77);
    assert_eq!(r(&b, S) & (S_TA | S_DONE), S_DONE);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1, "now DONE");
    w(&b, S, S_DONE);
    assert_eq!(probe.level.load(Ordering::Relaxed), 0);
    assert_eq!(t.inner.lock().2[0x20], 0x77, "the pointer, then the data");
}

#[test]
fn a_nack_sets_err_and_finishes() {
    let (b, t, _) = master();
    w(&b, A, 0x51);
    w(&b, DLEN, 1);
    w(&b, FIFO, 0);
    w(&b, C, C_I2CEN | C_ST);
    assert_eq!(r(&b, S) & (S_ERR | S_DONE | S_TA), S_ERR | S_DONE);
    w(&b, S, S_ERR);
    assert_eq!(r(&b, S) & S_ERR, 0);
    assert!(t.inner.lock().3.is_empty(), "nobody answered");
    assert_eq!(r(&b, S) & S_TXE, 0, "the byte was never sent");
}

#[test]
fn a_long_read_stalls_on_a_full_fifo() {
    let (b, t, probe) = master();
    for (i, v) in t.inner.lock().2.iter_mut().enumerate() {
        *v = i as u8;
    }
    w(&b, A, 0x50);
    w(&b, DLEN, 20);
    w(&b, C, C_I2CEN | C_INTR | C_ST | C_READ);
    assert_eq!(r(&b, S) & (S_RXF | S_TA | S_RXR), S_RXF | S_TA | S_RXR);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    let got: Vec<u32> = (0..20).map(|_| r(&b, FIFO)).collect();
    assert_eq!(got, (0..20).collect::<Vec<u32>>());
    assert_eq!(r(&b, S) & (S_TA | S_DONE), S_DONE);
    assert_eq!(probe.level.load(Ordering::Relaxed), 0);
}

#[test]
fn st_is_ignored_while_the_controller_is_disabled() {
    let (b, t, _) = master();
    w(&b, A, 0x50);
    w(&b, C, C_ST);
    assert_eq!(r(&b, S) & (S_TA | S_DONE), 0);
    assert!(t.inner.lock().3.is_empty());
    assert_eq!(r(&b, C), 0, "ST reads back as zero");
}

#[test]
fn a_debug_read_of_the_fifo_pops_nothing() {
    let (b, _, _) = master();
    w(&b, FIFO, 0x42);
    let mut buf = [0u8; 4];
    b.regs.read(FIFO, &mut buf, MemAttrs::DEBUG).unwrap();
    assert_eq!(buf[0], 0x42);
    assert_eq!(r(&b, S) & S_RXD, S_RXD);
}

fn snapshot(b: &Bsc) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("bsc", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut c = wr.chunk("bsc", CLASS_NAME, STATE_VERSION).unwrap();
        b.save(&mut c).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_mid_transfer() {
    let (b, _, _) = master();
    w(&b, A, 0x50);
    w(&b, DLEN, 3);
    w(&b, C, C_I2CEN | C_INTD | C_ST);
    w(&b, FIFO, 0x30);
    let bytes = snapshot(&b);
    let (back, t, _) = master();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("bsc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = b.regs.state.lock().clone();
    assert_eq!(*back.regs.state.lock(), want);
    assert_eq!(snapshot(&back), bytes);
    // The open transaction was restored, so the rest reaches the target.
    w(&back, FIFO, 0x01);
    w(&back, FIFO, 0x02);
    assert_eq!(t.inner.lock().2[0..2], [0x01, 0x02]);
    assert!(back.irq_asserted());
}
