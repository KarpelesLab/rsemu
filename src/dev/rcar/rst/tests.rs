use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireId, WireSink};

#[derive(Debug, Default)]
struct Probe(Mutex<Vec<bool>>);

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.0.lock().push(level.is_high());
    }
}

fn w(ops: &dyn MemOps, off: u64, v: u32) {
    ops.write(off, &v.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
}

fn r(ops: &dyn MemOps, off: u64) -> u32 {
    let mut b = [0u8; 4];
    ops.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

fn rig() -> (Rst, Vec<Arc<Probe>>) {
    let rst = Rst::default();
    let mut probes = Vec::new();
    for n in 1..=3 {
        let probe = Arc::new(Probe::default());
        let src = WireId(n);
        let wire = Wire::builder()
            .source(src)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        rst.connect(&format!("hold{n}"), WireSource::new(wire, src))
            .unwrap();
        probes.push(probe);
    }
    (rst, probes)
}

#[test]
fn only_core_zero_is_out_of_reset_at_power_on() {
    let (rst, probes) = rig();
    rst.announce("");
    let control = Control(Arc::clone(&rst.shared));
    assert_eq!(r(&control, 0), CTRL_RESET);
    for p in &probes {
        assert_eq!(p.0.lock().last(), Some(&true), "secondaries held");
    }
}

#[test]
fn both_bits_release_a_core_and_clearing_either_holds_it() {
    let (rst, probes) = rig();
    let control = Control(Arc::clone(&rst.shared));
    // The kernel's sequence for core 2: clear its bits, power it, set them.
    let v = r(&control, 0);
    w(&control, 0, v & !(0x1100 << 2));
    w(&control, 0, v | (0x1100 << 2));
    assert_eq!(probes[1].0.lock().last(), Some(&false), "core 2 released");
    assert_eq!(probes[0].0.lock().last(), Some(&true), "core 1 still held");
    w(&control, 0, (v | (0x1100 << 2)) & !(1 << 14));
    assert_eq!(
        probes[1].0.lock().last(),
        Some(&true),
        "one bit is not enough"
    );
}

#[test]
fn the_boot_address_reaches_every_core_and_zero_means_the_vector() {
    let rst = Rst::default();
    let cells: Vec<_> = (0..3).map(|_| Arc::new(AtomicU64::new(0))).collect();
    rst.attach_cells(cells.clone());
    assert!(
        cells
            .iter()
            .all(|c| c.load(Ordering::Acquire) == NO_ADDRESS)
    );
    let bar = BootAddress(Arc::clone(&rst.shared));
    w(&bar, 0, 0x62f8_6000);
    assert!(
        cells
            .iter()
            .all(|c| c.load(Ordering::Acquire) == 0x62f8_6000)
    );
    assert_eq!(r(&bar, 0), 0x62f8_6000);
    w(&bar, 0, 0);
    assert!(
        cells
            .iter()
            .all(|c| c.load(Ordering::Acquire) == NO_ADDRESS)
    );
}

#[test]
fn a_snapshot_round_trips() {
    let rst = Rst::default();
    let control = Control(Arc::clone(&rst.shared));
    w(&control, 0, 0x3300);
    w(&control, 0xfb0, 0xc5ac_ce55);
    w(&BootAddress(Arc::clone(&rst.shared)), 0, 0x8000_d000);
    let save = |rst: &Rst| {
        let mut shape = MachineShape::new();
        shape.add_device("rst", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("rst", CLASS.name, CLASS.version).unwrap();
            rst.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&rst);
    let back = Rst::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rst", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = rst.shared.state.lock().clone();
    assert_eq!(*back.shared.state.lock(), want);
    assert_eq!(save(&back), bytes);
}
