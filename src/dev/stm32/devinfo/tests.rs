use super::*;
use crate::core::props::Value;

/// The U5 layout, as `machines/stm32u575.machine` writes it.
fn u5(seed: u64) -> Devinfo {
    let props = Props::new()
        .with("size", Value::Size(0x2a4))
        .with("flash-kb", Value::Uint(2048))
        .with("flash-size-offset", Value::Uint(0x2a0))
        .with("uid-offset", Value::Uint(0x200))
        .with("package-offset", Value::Uint(0))
        .with("package", Value::Uint(0x11))
        .with("seed", Value::Uint(seed));
    Devinfo::new(&props).expect("a valid U5 block")
}

fn read(d: &Devinfo, offset: u64, len: usize) -> u64 {
    let mut buf = [0u8; 8];
    d.contents
        .read(offset, &mut buf[..len], MemAttrs::DEFAULT)
        .expect("the block answers");
    u64::from_le_bytes(buf)
}

#[test]
fn the_flash_size_and_package_words_are_where_the_family_puts_them() {
    let d = u5(1);
    // `FLASH_SIZE` in the HAL is a halfword load from FLASHSIZE_BASE.
    assert_eq!(read(&d, 0x2a0, 2), 2048);
    assert_eq!(read(&d, 0, 2), 0x11);
    assert_eq!(read(&d, 0x100, 4), 0, "everything else reads zero");
}

#[test]
fn an_l4_block_carries_vrefint_cal_where_the_ll_driver_reads_it() {
    let props = Props::new()
        .with("size", Value::Size(0xe2))
        .with("flash-kb", Value::Uint(1024))
        .with("flash-size-offset", Value::Uint(0xe0))
        .with("vrefint-cal-offset", Value::Uint(0xaa));
    let d = Devinfo::new(&props).expect("a valid L4 block");
    // `*VREFINT_CAL_ADDR`, a halfword at 0x1FFF75AA.
    assert_eq!(read(&d, 0xaa, 2), 0x0676);
    let props = props.with("vrefint-cal", Value::Uint(0x0680));
    assert_eq!(read(&Devinfo::new(&props).unwrap(), 0xaa, 2), 0x0680);
    let none = Props::new().with("size", Value::Size(0xe2));
    assert_eq!(
        read(&Devinfo::new(&none).unwrap(), 0xaa, 2),
        0,
        "absent unless placed"
    );
}

#[test]
fn writes_change_nothing_and_a_field_outside_the_block_is_refused() {
    let d = u5(1);
    d.contents
        .write(0x2a0, &[0, 0], MemAttrs::DEFAULT)
        .expect("system memory takes the store");
    assert_eq!(read(&d, 0x2a0, 2), 2048);
    let props = Props::new()
        .with("size", Value::Size(0x10))
        .with("uid-offset", Value::Uint(0x8));
    assert!(Devinfo::new(&props).is_err(), "a UID that runs off the end");
}

#[test]
fn the_unique_id_comes_from_the_seed_and_the_path_and_nothing_else() {
    let draw = |seed: u64, path: &str| {
        let mut uid = [0u8; 12];
        Stream::new(derive_seed(seed, path)).fill(&mut uid);
        uid
    };
    // What realize writes, without a whole machine around it.
    let d = u5(7);
    let at = d.uid_offset.expect("a U5 block has a UID");
    d.contents.bytes.lock()[at..at + 12].copy_from_slice(&draw(7, "devinfo"));
    assert_eq!(d.uid(), Some(draw(7, "devinfo")));
    assert_eq!(draw(7, "devinfo"), draw(7, "devinfo"), "two runs, one ID");
    assert_ne!(
        draw(7, "devinfo"),
        draw(8, "devinfo"),
        "another seed, another ID"
    );
    assert_ne!(draw(7, "a"), draw(7, "b"), "two instances, two IDs");
}

#[test]
fn a_wb_block_has_uid64_with_st_s_company_id() {
    let props = Props::new()
        .with("size", Value::Size(0xe2))
        .with("flash-kb", Value::Uint(1024))
        .with("flash-size-offset", Value::Uint(0xe0))
        .with("uid-offset", Value::Uint(0x90))
        .with("uid64-offset", Value::Uint(0x80))
        .with("package-offset", Value::Uint(0))
        .with("package", Value::Uint(0x13));
    let d = Devinfo::new(&props).expect("a WB55RG block");
    assert_eq!(read(&d, 0xe0, 2), 1024);
    assert_eq!(read(&d, 0, 2), 0x13, "VFQFPN68");
    // `0x1FFF7584`: ST company ID 0x0080E1, device ID 0x26.
    assert_eq!(read(&d, 0x84, 4), 0x0080_e126);
    assert_eq!(
        d.uid64().map(|u| u[4..].to_vec()),
        Some(alloc::vec![0x26, 0xe1, 0x80, 0])
    );
    let props = Props::new()
        .with("size", Value::Size(0x88))
        .with("uid64-offset", Value::Uint(0x80))
        .with("uid64-device", Value::Uint(0x27));
    let d = Devinfo::new(&props).unwrap();
    assert_eq!(read(&d, 0x84, 4), 0x0080_e127, "rev X");
    let props = Props::new()
        .with("size", Value::Size(0x84))
        .with("uid64-offset", Value::Uint(0x80));
    assert!(
        Devinfo::new(&props).is_err(),
        "a UID64 that runs off the end"
    );
}

#[test]
fn the_snapshot_round_trips_as_an_empty_chunk() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let saved = u5(1);
    let mut shape = MachineShape::new();
    shape.add_device("devinfo", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("devinfo", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = u5(1);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("devinfo", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    // Nothing in the block changes, so the identical state is its contents.
    for offset in [0x0, 0x200, 0x204, 0x208, 0x2a0] {
        assert_eq!(read(&saved, offset, 4), read(&restored, offset, 4));
    }
}
