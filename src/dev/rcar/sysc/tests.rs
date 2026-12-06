use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn w(s: &Sysc, off: u64, v: u32) {
    s.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(s: &Sysc, off: u64) -> u32 {
    let mut b = [0u8; 4];
    s.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn the_sgx_handshake_completes() {
    // The driver's sequence: mask its bit, wait for ready, request,
    // check the error register, wait for completion, clear it.
    let s = Sysc::default();
    w(&s, 0x0c, 1 << 20);
    w(&s, 0x10, r(&s, 0x10) | 1 << 20);
    assert_eq!(r(&s, SYSCSR) & 0b10, 0b10, "ready for a power-on");
    w(&s, 0xcc, 1);
    assert_eq!(r(&s, 0xd4) & 1, 0, "no error");
    assert_ne!(r(&s, SYSCISR) & 1 << 20, 0, "complete");
    assert!(s.powered(2, 0));
    assert_eq!(r(&s, 0xc0), 0x10, "what the framebuffer driver waits for");
    w(&s, SYSCISCR, 1 << 20);
    assert_eq!(r(&s, SYSCISR), 0, "cleared");
    assert_eq!(r(&s, 0x10), 1 << 20, "the mask is plain storage");
}

#[test]
fn each_domain_completes_on_its_own_bit() {
    let s = Sysc::default();
    for (n, want) in [
        (0u64, 1u32 << 1),
        (1, 1 << 16),
        (2, 1 << 20),
        (3, 1 << 21),
        (4, 1 << 24),
    ] {
        w(&s, SYSCISCR, !0);
        w(
            &s,
            DOMAIN_BASE + n * DOMAIN_STRIDE + PWRONCR,
            if n == 0 { 2 } else { 1 },
        );
        assert_eq!(r(&s, SYSCISR), want, "domain {n}");
    }
}

#[test]
fn power_off_clears_the_status() {
    let s = Sysc::default();
    w(&s, 0x10c, 1);
    assert!(s.powered(3, 0));
    w(&s, 0x104, 1);
    assert!(!s.powered(3, 0));
    assert_eq!(r(&s, 0x100), 0x01);
    assert_ne!(r(&s, SYSCISR) & 1 << 21, 0, "an off request completes too");
}

#[test]
fn the_rest_of_the_window_is_storage() {
    let s = Sysc::default();
    w(&s, 0x800, 0x1234_5678);
    assert_eq!(r(&s, 0x800), 0x1234_5678);
    w(&s, 0xc0, 0xffff);
    assert_eq!(r(&s, 0xc0), 0, "status is not writable");
}

#[test]
fn a_snapshot_round_trips() {
    let s = Sysc::default();
    w(&s, 0xcc, 1);
    w(&s, 0x0c, 0x55);
    let save = |s: &Sysc| {
        let mut shape = MachineShape::new();
        shape.add_device("sysc", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("sysc", CLASS.name, CLASS.version).unwrap();
            s.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&s);
    let back = Sysc::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("sysc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = s.regs.state.lock().clone();
    assert_eq!(*back.regs.state.lock(), want);
    assert_eq!(save(&back), bytes);
}
