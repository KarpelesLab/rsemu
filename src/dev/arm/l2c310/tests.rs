use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn h1() -> L2c310 {
    L2c310::new(
        &Props::new()
            .with("size", 1024u64 * 1024)
            .with("ways", 16u64),
    )
    .unwrap()
}

fn read(l2: &L2c310, offset: u64) -> u32 {
    let mut b = [0u8; 4];
    l2.regs.read(offset, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

fn write(l2: &L2c310, offset: u64, value: u32) -> MemResult {
    l2.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
}

#[test]
fn identification_describes_the_configured_cache() {
    let l2 = h1();
    assert_eq!(read(&l2, 0x000), 0x4100_00c6, "Arm, L2C-310, r3p1");
    // 1 MiB in 16 ways is 64 KiB a way: way-size code 0b011, 16-way.
    assert_eq!(read(&l2, 0x104), 0x0200_0000 | (0b011 << 17) | (1 << 16));
    let ty = read(&l2, 0x004);
    assert_eq!((ty >> 25) & 0xf, CTYPE);
    assert_eq!((ty >> 20) & 7, 0b011, "Dsize way size");
    assert_eq!((ty >> 18) & 1, 1, "Dsize 16-way");
    assert_eq!((ty >> 8) & 7, 0b011, "Isize way size");
    assert_eq!((ty >> 6) & 1, 1, "Isize 16-way");
    assert_eq!(ty & (1 << 24), 0, "unified");

    let small = L2c310::new(
        &Props::new()
            .with("size", 256u64 * 1024)
            .with("ways", 8u64)
            .with("revision", "r3p2"),
    )
    .unwrap();
    assert_eq!(read(&small, 0x000), 0x4100_00c8);
    assert_eq!(read(&small, 0x104), 0x0200_0000 | (0b010 << 17), "32K ways");
}

#[test]
fn a_configuration_the_registers_cannot_describe_is_refused() {
    let bad = |props: Props| L2c310::new(&props).is_err();
    assert!(bad(Props::new().with("size", 3u64 * 1024 * 1024)));
    assert!(bad(Props::new().with("ways", 12u64)));
    assert!(bad(Props::new().with("revision", "r4p0")));
    assert!(
        bad(Props::new().with("aux", 0x0202_0000u64)),
        "a 16K-way aux"
    );
    let aux = L2c310::new(&Props::new().with("aux", 0x3207_0000u64)).unwrap();
    assert_eq!(
        read(&aux, 0x104),
        0x3207_0000,
        "an agreeing aux is taken whole"
    );
    assert_eq!(
        read(&aux, 0xf60),
        0x3000_0000,
        "and its prefetch enables alias"
    );
}

#[test]
fn a_way_maintenance_operation_is_complete_when_polled() {
    let l2 = h1();
    for op in [0x77c, 0x7bc, 0x7fc] {
        write(&l2, op, 0xffff).unwrap();
        assert_eq!(read(&l2, op), 0, "{op:#x}: no way still in progress");
    }
    for op in [0x730, 0x770, 0x7b0, 0x7b8, 0x7f0, 0x7f8] {
        write(&l2, op, 0x8000_0000).unwrap();
        assert_eq!(read(&l2, op) & 1, 0, "{op:#x}: not in progress");
    }
}

#[test]
fn the_configuration_registers_are_locked_while_the_cache_is_on() {
    let l2 = h1();
    write(&l2, 0x108, 0x111).unwrap();
    write(&l2, 0x100, 1).unwrap();
    assert_eq!(read(&l2, 0x100), 1);
    assert!(write(&l2, 0x104, 0).is_err(), "SLVERR");
    assert!(write(&l2, 0x108, 0x222).is_err());
    assert_eq!(read(&l2, 0x108), 0x111);
    write(&l2, 0x100, 0).unwrap();
    write(&l2, 0x104, 0xffff_ffff).unwrap();
    assert_eq!(read(&l2, 0x104), AUX_MASK);
}

#[test]
fn stored_registers_read_back_and_write_only_ones_read_zero() {
    let l2 = h1();
    write(&l2, 0x900, 0xffff_ffff).unwrap();
    assert_eq!(read(&l2, 0x900), 0xffff, "sixteen ways");
    write(&l2, 0x93c, 0x1234).unwrap();
    assert_eq!(read(&l2, 0x93c), 0x1234, "master 7's instruction lockdown");
    write(&l2, 0xf60, 0xffff_ffff).unwrap();
    assert_eq!(read(&l2, 0xf60), PREFETCH_MASK);
    assert_eq!(read(&l2, 0x104) & PREFETCH_ENABLES, PREFETCH_ENABLES);
    write(&l2, 0xf80, 3).unwrap();
    assert_eq!(read(&l2, 0xf80), 3);
    write(&l2, 0xf40, 0xff).unwrap();
    assert_eq!(read(&l2, 0xf40), 7);
    write(&l2, 0x214, 0xffff).unwrap();
    assert_eq!(read(&l2, 0x214), 0x1ff);
    assert_eq!(read(&l2, 0x218), 0, "nothing raw to mask");
    write(&l2, 0x210, 55).unwrap();
    write(&l2, 0x200, 0b011).unwrap();
    assert_eq!(read(&l2, 0x210), 0, "counter 0 reset");
    assert_eq!(read(&l2, 0x200), 1, "reset bits read zero");
    assert_eq!(read(&l2, 0x220), 0);
    assert_eq!(read(&l2, 0x954), 0);
    assert!(
        l2.regs
            .write(
                0x100,
                &1u32.to_le_bytes(),
                MemAttrs {
                    debug: true,
                    ..MemAttrs::DEFAULT
                }
            )
            .is_err(),
        "a debugger cannot enable the cache"
    );
    assert_eq!(read(&l2, 0x100), 0);
}

fn snapshot(l2: &L2c310) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("l2", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("l2", CLASS.name, CLASS.version).unwrap();
        l2.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn state_round_trips_to_an_identical_hash() {
    let l2 = h1();
    write(&l2, 0x104, 0x7207_0000).unwrap();
    write(&l2, 0x908, 0xf0).unwrap();
    write(&l2, 0xf60, 0x0000_0007).unwrap();
    write(&l2, 0x100, 1).unwrap();
    let bytes = snapshot(&l2);
    let restored = h1();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("l2", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&l2), snapshot(&restored));
    assert_eq!(read(&restored, 0x100), 1);
    restored.reset(ResetKind::Cold);
    assert_eq!(read(&restored, 0x104), read(&h1(), 0x104), "reset value");
}
