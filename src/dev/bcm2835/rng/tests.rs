use super::*;

fn w(g: &Rng, off: u64, v: u32) {
    g.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(g: &Rng, off: u64, debug: bool) -> u32 {
    let attrs = MemAttrs {
        debug,
        ..MemAttrs::DEFAULT
    };
    let mut b = [0u8; 4];
    g.regs.read(off, &mut b, attrs).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn disabled_it_deals_nothing_and_enabled_it_reports_words() {
    let g = Rng::with_seed(7);
    assert_eq!(r(&g, STATUS, false) >> 24, 0);
    assert_eq!(r(&g, DATA, false), 0);
    w(&g, STATUS, 0x40000);
    w(&g, CTRL, 1);
    assert_eq!(r(&g, STATUS, false), (AVAILABLE << 24) | 0x40000);
}

#[test]
fn the_words_are_reproducible_and_debug_reads_consume_none() {
    let a = Rng::with_seed(7);
    let b = Rng::with_seed(7);
    a.seed_from_path("rng");
    b.seed_from_path("rng");
    w(&a, CTRL, 1);
    w(&b, CTRL, 1);
    let peek = r(&a, DATA, true);
    assert_eq!(r(&a, DATA, true), peek, "a debug read takes nothing");
    let words_a: alloc::vec::Vec<u32> = (0..4).map(|_| r(&a, DATA, false)).collect();
    let words_b: alloc::vec::Vec<u32> = (0..4).map(|_| r(&b, DATA, false)).collect();
    assert_eq!(words_a[0], peek, "the guest gets the word the debugger saw");
    assert_eq!(words_a, words_b);
    assert_ne!(words_a[0], words_a[1]);
    assert_eq!(a.entropy_meter().delivered(), 16);
    let other = Rng::with_seed(7);
    other.seed_from_path("rng2");
    w(&other, CTRL, 1);
    assert_ne!(r(&other, DATA, false), words_a[0], "the path is mixed in");
}

#[test]
fn a_reset_deals_the_same_words_again() {
    let g = Rng::with_seed(3);
    w(&g, CTRL, 1);
    let first = r(&g, DATA, false);
    let _ = r(&g, DATA, false);
    g.reset(ResetKind::Warm);
    w(&g, CTRL, 1);
    assert_eq!(r(&g, DATA, false), first);
}

#[test]
fn state_round_trips() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let save = |d: &Rng| {
        let mut shape = MachineShape::new();
        shape.add_device("rng", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut ch = wr.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
            d.save(&mut ch).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let g = Rng::with_seed(9);
    w(&g, CTRL, 1);
    w(&g, FF_THRESHOLD, 2);
    let _ = r(&g, DATA, false);
    let bytes = save(&g);
    let other = Rng::with_seed(9);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rng", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert_eq!(r(&other, DATA, false), r(&g, DATA, false));
}
