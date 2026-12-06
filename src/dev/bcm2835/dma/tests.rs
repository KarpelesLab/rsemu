use super::*;
use crate::core::space::{RamStore, RegionKind};

/// 64 KiB of RAM at physical zero, and a DMA mastering it.
fn board() -> (Dma, Arc<AddressSpace>, Arc<RamStore>) {
    let ram = Arc::new(RamStore::new(0x1_0000));
    let space = Arc::new(AddressSpace::new("mem", 32));
    space
        .topology()
        .map(Region::ram("ram", Arc::clone(&ram)), 0)
        .unwrap();
    let d = Dma::create();
    d.attach_space(&space);
    (d, space, ram)
}

fn ops(region: &RegionRef) -> &Arc<dyn MemOps> {
    let RegionKind::Io(ops) = region.kind() else {
        unreachable!()
    };
    ops
}

fn w(d: &Dma, off: u64, v: u32) {
    ops(&d.regs)
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(d: &Dma, off: u64) -> u32 {
    let mut b = [0u8; 4];
    ops(&d.regs).read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

/// Write a control block at physical `at`.
fn cb(ram: &RamStore, at: u64, words: [u32; 6]) {
    for (i, v) in words.iter().enumerate() {
        ram.write_at(at + 4 * i as u64, &v.to_le_bytes()).unwrap();
    }
}

/// Start channel `n` on the block at bus address `bus`.
fn start(d: &Dma, n: u64, bus: u32) {
    w(d, n * 0x100 + CONBLK_AD, bus);
    w(d, n * 0x100 + CS, CS_ACTIVE);
}

#[test]
fn bus_addresses_reach_the_arm_physical_map() {
    assert_eq!(bus_to_phys(0x7e20_1000), 0x2020_1000, "the PL011");
    assert_eq!(bus_to_phys(0xc000_1234), 0x0000_1234, "uncached SDRAM");
    assert_eq!(bus_to_phys(0x4000_1234), 0x0000_1234);
    assert_eq!(bus_to_phys(0x8000_1234), 0x0000_1234);
    assert_eq!(bus_to_phys(0x0000_1234), 0x0000_1234);
}

#[test]
fn a_chain_copies_linear_then_2d_and_interrupts_at_its_end() {
    let (d, _space, ram) = board();
    ram.write_at(0x1000, b"0123456789abcdef").unwrap();
    // Block 1 (bus 0xc0000100): 10 bytes, linear, both addresses
    // incrementing, into 0x2000; then block 2.
    cb(
        &ram,
        0x100,
        [
            TI_SRC_INC | TI_DEST_INC,
            0xc000_1000,
            0xc000_2000,
            10,
            0,
            0xc000_0120,
        ],
    );
    // Block 2: 2D, three rows of 4 bytes, the source stepping 4 between
    // rows (so rows start 8 apart), the destination packed; INTEN.
    cb(
        &ram,
        0x120,
        [
            TI_SRC_INC | TI_DEST_INC | TI_TDMODE | TI_INTEN,
            0xc000_1000,
            0xc000_3000,
            (3 << 16) | 4,
            4,
            0,
        ],
    );
    start(&d, 0, 0xc000_0100);
    let mut out = [0u8; 12];
    ram.read_at(0x2000, &mut out[..10]).unwrap();
    assert_eq!(&out[..10], b"0123456789");
    ram.read_at(0x3000, &mut out).unwrap();
    assert_eq!(&out[..4], b"0123");
    assert_eq!(&out[4..8], b"89ab");
    assert_eq!(&out[8..12], &[0; 4], "the third row reads past the text");
    let cs = r(&d, CS);
    assert_eq!(cs & CS_ACTIVE, 0, "a zero NEXTCONBK stops the channel");
    assert_ne!(cs & CS_END, 0);
    assert_ne!(cs & CS_INT, 0);
    assert!(d.irq_asserted(0));
    assert_eq!(r(&d, INT_STATUS), 1);
    assert_eq!(r(&d, TXFR_LEN), 0);
    w(&d, CS, CS_INT | CS_END);
    assert!(!d.irq_asserted(0));
    assert_eq!(r(&d, CS) & (CS_INT | CS_END), 0);
}

#[test]
fn a_paced_transfer_stops_with_its_request_and_resumes() {
    let (d, _space, ram) = board();
    ram.write_at(0x1000, &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12])
        .unwrap();
    // Into a "FIFO" at 0x4000 (not incrementing), paced on DREQ 6.
    cb(
        &ram,
        0x100,
        [
            TI_SRC_INC | TI_DEST_DREQ | (6 << TI_PERMAP_SHIFT) | TI_INTEN,
            0xc000_1000,
            0xc000_4000,
            12,
            0,
            0,
        ],
    );
    d.set_dreq(6, false);
    start(&d, 1, 0xc000_0100);
    let cs = r(&d, 0x100 + CS);
    assert_ne!(cs & CS_ACTIVE, 0);
    assert_ne!(cs & CS_DREQ_STOPS_DMA, 0, "waiting on its request");
    assert_eq!(cs & CS_DREQ, 0);
    assert_eq!(r(&d, 0x100 + TXFR_LEN), 12, "nothing moved");
    d.set_dreq(6, true);
    d.kick();
    assert_eq!(r(&d, 0x100 + TXFR_LEN), 0);
    let mut fifo = [0u8; 4];
    ram.read_at(0x4000, &mut fifo).unwrap();
    assert_eq!(fifo, [9, 10, 11, 12], "the last word written");
    assert!(d.irq_asserted(1));
}

#[test]
fn a_request_that_drops_mid_transfer_stops_it_at_that_beat() {
    // A sink that drops DREQ 7 once it has taken two words.
    #[derive(Debug)]
    struct Fifo {
        taken: AtomicU32,
        dma: Weak<Dma>,
    }
    impl MemOps for Fifo {
        fn read(&self, _o: u64, dst: &mut [u8], _a: MemAttrs) -> MemResult {
            dst.fill(0);
            Ok(())
        }
        fn write(&self, _o: u64, _src: &[u8], _a: MemAttrs) -> MemResult {
            if self.taken.fetch_add(1, Ordering::AcqRel) + 1 == 2
                && let Some(d) = self.dma.upgrade()
            {
                d.set_dreq(7, false);
            }
            Ok(())
        }
    }
    let (d, space, ram) = board();
    let d = Arc::new(d);
    let fifo = Arc::new(Fifo {
        taken: AtomicU32::new(0),
        dma: Arc::downgrade(&d),
    });
    space
        .topology()
        .map(
            Region::io("fifo", 4, Arc::clone(&fifo) as Arc<dyn MemOps>),
            0x2020_4004,
        )
        .unwrap();
    cb(
        &ram,
        0x100,
        [
            TI_SRC_INC | TI_DEST_DREQ | (7 << TI_PERMAP_SHIFT),
            0xc000_1000,
            0x7e20_4004,
            16,
            0,
            0,
        ],
    );
    d.set_dreq(7, true);
    start(&d, 2, 0xc000_0100);
    assert_eq!(fifo.taken.load(Ordering::Acquire), 2);
    assert_eq!(r(&d, 0x200 + TXFR_LEN), 8, "two words left");
    d.set_dreq(7, true);
    d.kick();
    assert_eq!(fifo.taken.load(Ordering::Acquire), 4);
    assert_eq!(r(&d, 0x200 + CS) & CS_ACTIVE, 0);
}

#[test]
fn a_cyclic_chain_is_bounded_per_kick_and_keeps_going() {
    let (d, _space, ram) = board();
    // One block that links to itself.
    cb(
        &ram,
        0x100,
        [
            TI_SRC_INC | TI_DEST_INC,
            0xc000_1000,
            0xc000_2000,
            4,
            0,
            0xc000_0100,
        ],
    );
    start(&d, 0, 0xc000_0100);
    assert_ne!(r(&d, CS) & CS_ACTIVE, 0, "a ring never ends");
    assert!(!d.run_idle());
    d.kick();
    assert_ne!(r(&d, CS) & CS_ACTIVE, 0);
    // Stop it: abort with NEXTCONBK cleared.
    w(&d, NEXTCONBK, 0);
    w(&d, CS, CS_ABORT);
    assert_eq!(r(&d, CS) & CS_ACTIVE, 0);
    assert!(d.run_idle());
}

#[test]
fn a_faulting_fetch_flags_a_read_error() {
    let (d, _space, _ram) = board();
    start(&d, 3, 0xc010_0000); // past the RAM
    let cs = r(&d, 0x300 + CS);
    assert_eq!(cs & CS_ACTIVE, 0);
    assert_ne!(cs & CS_ERROR, 0);
    assert_ne!(cs & CS_INT, 0);
    assert_eq!(r(&d, 0x300 + DEBUG) & DEBUG_READ_ERROR, DEBUG_READ_ERROR);
    w(&d, 0x300 + DEBUG, DEBUG_READ_ERROR);
    assert_eq!(r(&d, 0x300 + CS) & CS_ERROR, 0);
}

#[test]
fn lite_channels_say_so_and_ignore_2d() {
    let (d, _space, ram) = board();
    assert_ne!(r(&d, 0x700 + DEBUG) & DEBUG_LITE, 0);
    assert_eq!(r(&d, DEBUG) & DEBUG_LITE, 0);
    assert_eq!(r(&d, DEBUG) & (7 << 25), DEBUG_VERSION);
    ram.write_at(0x1000, b"abcdefgh").unwrap();
    // TDMODE is ignored: a linear 8-byte copy whatever YLENGTH says.
    cb(
        &ram,
        0x100,
        [
            TI_SRC_INC | TI_DEST_INC | TI_TDMODE,
            0xc000_1000,
            0xc000_2000,
            (5 << 16) | 8,
            0,
            0,
        ],
    );
    start(&d, 8, 0xc000_0100);
    let mut out = [0u8; 8];
    ram.read_at(0x2000, &mut out).unwrap();
    assert_eq!(&out, b"abcdefgh");
}

#[test]
fn a_disabled_channel_holds_until_enabled() {
    let (d, _space, ram) = board();
    ram.write_at(0x1000, b"zz").unwrap();
    cb(
        &ram,
        0x100,
        [TI_SRC_INC | TI_DEST_INC, 0xc000_1000, 0xc000_2000, 2, 0, 0],
    );
    assert_eq!(r(&d, ENABLE), ENABLE_MASK);
    w(&d, ENABLE, ENABLE_MASK & !(1 << 4));
    start(&d, 4, 0xc000_0100);
    assert_eq!(r(&d, 0x400 + CONBLK_AD), 0xc000_0100);
    assert_ne!(r(&d, 0x400 + CS) & CS_ACTIVE, 0);
    w(&d, ENABLE, ENABLE_MASK);
    assert_eq!(r(&d, 0x400 + CS) & CS_ACTIVE, 0);
    let mut out = [0u8; 2];
    ram.read_at(0x2000, &mut out).unwrap();
    assert_eq!(&out, b"zz");
}

#[test]
fn channel_15_has_its_own_window() {
    let (d, _space, ram) = board();
    ram.write_at(0x1000, b"15").unwrap();
    cb(
        &ram,
        0x100,
        [
            TI_SRC_INC | TI_DEST_INC | TI_INTEN,
            0xc000_1000,
            0xc000_2000,
            2,
            0,
            0,
        ],
    );
    let ch15 = ops(&d.ch15);
    ch15.write(CONBLK_AD, &0xc000_0100u32.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
    ch15.write(CS, &CS_ACTIVE.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(r(&d, INT_STATUS), 1 << 15);
    let mut out = [0u8; 2];
    ram.read_at(0x2000, &mut out).unwrap();
    assert_eq!(&out, b"15");
}

#[test]
fn a_debug_access_cannot_write() {
    let (d, _space, _ram) = board();
    assert!(
        ops(&d.regs)
            .write(CS, &1u32.to_le_bytes(), MemAttrs::DEFAULT.with_debug(true))
            .is_err()
    );
}

fn snapshot(d: &Dma) -> Vec<u8> {
    use crate::core::state::{MachineShape, StateWriter};
    let mut shape = MachineShape::new();
    shape.add_device("dma", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut c = wr.chunk("dma", CLASS_NAME, STATE_VERSION).unwrap();
        d.save(&mut c).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_mid_transfer() {
    use crate::core::state::{Migrations, StateReader};
    let (d, _space, ram) = board();
    ram.write_at(0x1000, &[7; 8]).unwrap();
    cb(
        &ram,
        0x100,
        [
            TI_SRC_INC | TI_DEST_DREQ | (6 << TI_PERMAP_SHIFT),
            0xc000_1000,
            0xc000_4000,
            8,
            0,
            0,
        ],
    );
    d.set_dreq(6, false);
    start(&d, 5, 0xc000_0100);
    let bytes = snapshot(&d);
    let (other, _space2, ram2) = board();
    ram2.write_at(0x1000, &[7; 8]).unwrap();
    other.set_dreq(6, false);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dma", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&other), bytes);
    other.set_dreq(6, true);
    other.kick();
    assert_eq!(r(&other, 0x500 + TXFR_LEN), 0, "it carries on after a load");
}
