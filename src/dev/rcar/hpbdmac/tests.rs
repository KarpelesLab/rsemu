use super::*;
use crate::core::space::RamStore;

fn board() -> (HpbDmac, Arc<AddressSpace>, Arc<RamStore>) {
    let ram = Arc::new(RamStore::new(0x1_0000));
    let space = Arc::new(AddressSpace::new("mem", 32));
    {
        let mut t = space.topology();
        t.map(Region::ram("ram", Arc::clone(&ram)), 0).unwrap();
    }
    let d = HpbDmac::create();
    d.attach_space(&space);
    (d, space, ram)
}

fn w(d: &HpbDmac, common: bool, off: u64, v: u32) {
    let region = if common { &d.common } else { &d.channels };
    let crate::core::space::RegionKind::Io(ops) = region.kind() else {
        unreachable!()
    };
    ops.write(off, &v.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
}

fn r(d: &HpbDmac, common: bool, off: u64) -> u32 {
    let region = if common { &d.common } else { &d.channels };
    let crate::core::space::RegionKind::Io(ops) = region.kind() else {
        unreachable!()
    };
    let mut b = [0u8; 4];
    ops.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn an_unpaced_channel_copies_and_raises_its_status() {
    let (d, _space, ram) = board();
    ram.write_at(0x100, b"hello").unwrap();
    let ch = 6 * STRIDE;
    w(&d, false, ch + DCR, DCR_DOUBLE | DCR_SAR_INC | DCR_DAR_INC);
    assert_eq!(
        r(&d, false, ch + DSTSR) & DSTSR_SET0_NEXT,
        0,
        "fill set 1 first"
    );
    w(&d, false, ch + 0x0c, 0x100);
    w(&d, false, ch + 0x10, 0x200);
    w(&d, false, ch + 0x14, 5);
    w(&d, true, DINTMR0, 1 << 6);
    w(&d, false, ch + DCMDR, 1);
    let mut out = [0u8; 5];
    ram.read_at(0x200, &mut out).unwrap();
    assert_eq!(&out, b"hello");
    assert_eq!(r(&d, true, DINTSR0), 1 << 6);
    assert_eq!(r(&d, false, ch + DTCSR), 0);
    assert_ne!(
        r(&d, false, ch + DSTSR) & DSTSR_SET0_NEXT,
        0,
        "set 0 is next"
    );
    w(&d, true, DINTCR0, 1 << 6);
    assert_eq!(r(&d, true, DINTSR0), 0);
}

#[test]
fn a_paced_channel_waits_for_its_request() {
    let (d, _space, ram) = board();
    ram.write_at(0x100, &[1, 2, 3]).unwrap();
    d.shared.wired[3].store(true, Ordering::Release);
    let ch = 3 * STRIDE;
    w(&d, false, ch + DCR, DCR_DOUBLE | DCR_SAR_INC);
    w(&d, false, ch + 0x0c, 0x100);
    w(&d, false, ch + 0x10, 0x300);
    w(&d, false, ch + 0x14, 3);
    w(&d, false, ch + DCMDR, 1);
    assert_eq!(
        r(&d, false, ch + DTCSR),
        3,
        "nothing moves without a request"
    );
    assert_ne!(r(&d, false, ch + DSTSR) & DSTSR_BUSY, 0);
    let pin = DreqPin(Arc::clone(&d.shared));
    pin.set_level(WireId(0), 3, Level::High);
    assert_eq!(
        r(&d, false, ch + DTCSR),
        3,
        "a rising request is served at the next slot"
    );
    d.shared.run();
    assert_eq!(r(&d, false, ch + DTCSR), 0);
    assert_eq!(
        ram.read_u8(0x300).unwrap(),
        3,
        "a fixed destination sees the last byte"
    );
}

#[test]
fn a_finished_channel_shows_in_its_mirror_word() {
    let (d, _space, _ram) = board();
    let ch = 7 * STRIDE;
    w(&d, false, ch + DCR, DCR_DOUBLE);
    w(&d, false, ch + 0x14, 1);
    w(&d, true, DINTMR0, 1 << 7);
    w(&d, false, ch + DCMDR, 1);
    let crate::core::space::RegionKind::Io(ops) = d.status.kind() else {
        unreachable!()
    };
    let mut b = [0u8; 4];
    ops.read(0x104, &mut b, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(b), 0x80, "channel 7 is bit 7 of 0x104");
    w(&d, true, DINTMR0, 0);
    ops.read(0x104, &mut b, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(b), 0, "and only while enabled");
}

#[test]
fn stopping_leaves_the_remainder_in_dtcsr() {
    let (d, _space, _ram) = board();
    d.shared.wired[0].store(true, Ordering::Release);
    w(&d, false, DCR, DCR_DOUBLE);
    w(&d, false, 0x14, 10);
    w(&d, false, DCMDR, 1);
    w(&d, false, DSTPR, 1);
    assert_eq!(r(&d, false, DTCSR), 10);
    assert_eq!(r(&d, false, DSTSR) & DSTSR_BUSY, 0);
}

#[test]
fn a_single_buffered_channel_reuses_set_0_in_its_unit() {
    let (d, _space, ram) = board();
    ram.write_at(0x100, &[1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
    let ch = 39 * STRIDE;
    w(&d, false, ch + DCR, DCR_DAR_INC | 1);
    for dst in [0x200, 0x300] {
        w(&d, false, ch, 0x100);
        w(&d, false, ch + 0x04, dst);
        w(&d, false, ch + 0x08, 2);
        w(&d, false, ch + DCMDR, 1);
        let mut out = [0u8; 4];
        ram.read_at(u64::from(dst), &mut out).unwrap();
        assert_eq!(out, [1, 2, 1, 2], "two 16-bit units from a fixed source");
        assert_ne!(r(&d, false, ch + DSTSR) & DSTSR_SET0_NEXT, 0);
    }
}
