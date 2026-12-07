use super::*;

#[test]
fn the_65816_map_reads_its_own_snapshot() {
    use crate::core::device::Device;
    use crate::core::state::{MachineShape, Migrations, Source, StateReader, StateWriter};
    use crate::cpu::w65c816::{CLASS, Regs, W65c816};
    use alloc::vec::Vec;

    assert_eq!(W65C816.packet_len(), 18);
    assert!(W65C816.check());
    let cpu = W65c816::new();
    cpu.set_regs(Regs {
        a: 0x1122,
        x: 0x3344,
        y: 0x5566,
        s: 0x7788,
        d: 0x99aa,
        pc: 0xbbcc,
        pbr: 0xdd,
        dbr: 0xee,
        p: 0x0f,
        e: false,
    });
    let mut shape = MachineShape::new();
    shape.add_device("cpu", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    cpu.save(&mut w.chunk("cpu", CLASS.name, CLASS.version).unwrap())
        .unwrap();
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("cpu", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    let mut rd = chunk.reader();
    let n = rd.remaining();
    let raw = rd.take(n).unwrap();
    let reg = |i: usize| {
        let r = &W65C816.regs[i];
        let bytes = match W65C816.read_computed(raw, i) {
            Some(v) => v.expect("readable"),
            None => raw[r.offset..r.offset + r.bytes].to_vec(),
        };
        let mut v = 0u64;
        for (k, b) in bytes.iter().enumerate() {
            v |= u64::from(*b) << (8 * k);
        }
        v
    };
    assert_eq!(
        (0..10).map(reg).collect::<Vec<_>>(),
        [
            0x1122, 0x3344, 0x5566, 0x7788, 0x99aa, 0xddbbcc, 0xdd, 0xee, 0x0f, 0
        ]
    );
    let mut patched = raw.to_vec();
    assert_eq!(
        W65C816.write_computed(&mut patched, 5, &[0x34, 0x12, 0x7e, 0]),
        Some(true)
    );
    assert_eq!(&patched[10..13], &[0x34, 0x12, 0x7e]);
    assert_eq!(
        W65C816.write_computed(&mut patched, 5, &[0, 0, 0, 1]),
        Some(false),
        "no 65C816 address has a fourth byte"
    );
}
