use super::*;
use crate::core::props::Value;

fn flash() -> FlashF0 {
    FlashF0::new(&Props::new().with("size", Value::from(32u64 * 1024))).unwrap()
}

fn reg(f: &FlashF0, off: u64, v: u32) {
    Regs(Arc::clone(&f.shared))
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn prog(f: &FlashF0, off: u64, v: u16) {
    Program(Arc::clone(&f.shared))
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

#[test]
fn unlock_program_erase() {
    let f = flash();
    prog(&f, 0x400, 0x1234);
    assert_eq!(f.bytes()[0x400], 0xff, "PG is off");
    reg(&f, 0x04, KEY1);
    reg(&f, 0x04, KEY2);
    reg(&f, 0x10, CR_PG);
    prog(&f, 0x400, 0x1234);
    assert_eq!(&f.bytes()[0x400..0x402], &[0x34, 0x12]);
    prog(&f, 0x400, 0x5678);
    assert_ne!(f.shared.state.lock().sr & SR_PGERR, 0);
    reg(&f, 0x10, CR_PER);
    reg(&f, 0x14, 0x0800_0410);
    reg(&f, 0x10, CR_PER | CR_STRT);
    assert_eq!(&f.bytes()[0x400..0x402], &[0xff, 0xff]);
    reg(&f, 0x10, CR_LOCK);
    reg(&f, 0x10, CR_PG);
    assert_eq!(f.shared.state.lock().cr & CR_PG, 0);
}

fn round_trip(saved: &dyn Device, restored: &dyn Device) {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let class = saved.class();
    let mut shape = MachineShape::new();
    shape.add_device("dev", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dev", class.name, class.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_byte_store_is_a_pgerr_and_mass_erase_clears_all() {
    let f = flash();
    reg(&f, 0x04, KEY1);
    reg(&f, 0x04, KEY2);
    reg(&f, 0x10, CR_PG);
    Program(Arc::clone(&f.shared))
        .write(0x10, &[0x12], MemAttrs::DEFAULT)
        .unwrap();
    assert_ne!(f.shared.state.lock().sr & SR_PGERR, 0);
    assert_eq!(f.bytes()[0x10], 0xff);
    prog(&f, 0x7ffe, 0x0000);
    reg(&f, 0x0c, SR_PGERR | SR_EOP);
    assert_eq!(f.shared.state.lock().sr, 0);
    reg(&f, 0x10, CR_MER);
    reg(&f, 0x10, CR_MER | CR_STRT);
    assert!(f.bytes().iter().all(|b| *b == 0xff));
}

#[test]
fn a_wrong_key_locks_until_reset() {
    let f = flash();
    reg(&f, 0x04, KEY2);
    reg(&f, 0x04, KEY1);
    reg(&f, 0x04, KEY2);
    assert_ne!(f.shared.state.lock().cr & CR_LOCK, 0);
    f.reset(ResetKind::Cold);
    reg(&f, 0x04, KEY1);
    reg(&f, 0x04, KEY2);
    assert_eq!(f.shared.state.lock().cr & CR_LOCK, 0);
}

#[test]
fn a_debug_write_pokes_the_array_without_unlocking() {
    let f = flash();
    Program(Arc::clone(&f.shared))
        .write(0x20, &[1, 2, 3], MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(&f.bytes()[0x20..0x23], &[1, 2, 3]);
    assert_eq!(f.shared.state.lock().sr, 0);
}

#[test]
fn a_size_that_is_not_whole_pages_is_refused() {
    assert!(FlashF0::new(&Props::new().with("size", Value::from(1500u64))).is_err());
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = flash();
    reg(&saved, 0x04, KEY1);
    reg(&saved, 0x04, KEY2);
    reg(&saved, 0x10, CR_PG);
    prog(&saved, 0x100, 0xbeef);
    reg(&saved, 0x14, 0x0800_0400);
    let restored = flash();
    round_trip(&saved, &restored);
    assert_eq!(saved.bytes(), restored.bytes());
    let before = *saved.shared.state.lock();
    let after = *restored.shared.state.lock();
    assert_eq!(before, after);
}
