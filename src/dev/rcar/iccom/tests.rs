use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn w(m: &Iccom, off: u64, v: u32) {
    Registers(Arc::clone(&m.shared))
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(m: &Iccom, off: u64) -> u32 {
    let mut b = [0u8; 4];
    Registers(Arc::clone(&m.shared))
        .read(off, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    u32::from_le_bytes(b)
}

fn levels(m: &Iccom) -> (bool, bool) {
    let s = m.shared.state.lock();
    (s.word(EICR) != 0, s.word(IICR) != 0)
}

#[test]
fn the_boot_handshake() {
    // The ARM presets IICR before releasing the SH; the SH clears it,
    // then rings EICR with "booted"; the ARM sees it and clears it.
    let m = Iccom::default();
    w(&m, EICR, 0);
    w(&m, IICR, 0x50);
    assert_eq!(levels(&m), (false, true), "the SH would see a request");
    w(&m, IICR, 0);
    w(&m, 0x04, 0);
    w(&m, EICR, 0x07);
    assert_eq!(levels(&m), (true, false));
    assert_ne!(r(&m, EICR) & 4, 0, "what the ARM polls for");
    w(&m, EICR, 0);
    assert_eq!(levels(&m), (false, false));
}

#[test]
fn a_refused_segment_keeps_the_doorbell_up() {
    let m = Iccom::default();
    w(&m, IICR, 0x33);
    w(&m, IICR, 0x100);
    assert_eq!(r(&m, IICR), 0x100);
    assert!(levels(&m).1, "non-zero is still a level");
}

#[test]
fn the_rest_of_the_page_is_storage() {
    let m = Iccom::default();
    w(&m, 0x20, 2);
    w(&m, 0x60, 0xdead_beef);
    assert_eq!((r(&m, 0x20), r(&m, 0x60)), (2, 0xdead_beef));
    assert_eq!(levels(&m), (false, false));
}

#[test]
fn a_snapshot_round_trips() {
    let m = Iccom::default();
    w(&m, EICR, 0x07);
    w(&m, 0x28, 1);
    let save = |m: &Iccom| {
        let mut shape = MachineShape::new();
        shape.add_device("iccom", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("iccom", CLASS.name, CLASS.version).unwrap();
            m.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&m);
    let back = Iccom::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("iccom", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.shared.state.lock().clone();
    assert_eq!(restored, *m.shared.state.lock());
    assert_eq!(save(&back), bytes);
}
