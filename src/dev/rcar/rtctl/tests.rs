use super::*;

fn ctl() -> RtCtl {
    let mut p = Props::new();
    p.insert(
        "processor",
        crate::core::props::Value::Link(crate::core::props::Link::new("sh").unwrap()),
    );
    RtCtl::new(&p).unwrap()
}

fn w(c: &RtCtl, off: u64, v: u32) {
    Registers(Arc::clone(&c.shared))
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(c: &RtCtl, off: u64) -> u32 {
    let mut b = [0u8; 4];
    Registers(Arc::clone(&c.shared))
        .read(off, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn the_kernel_starts_the_core() {
    let c = ctl();
    let cell = Arc::new(AtomicU64::new(0));
    c.attach_cell(Arc::clone(&cell));
    assert!(c.shared.state.lock().held(), "held out of reset");
    w(&c, BOOT_ADDRESS, 0x16e0_0000);
    w(&c, CONTROL, 3);
    assert!(c.shared.state.lock().held());
    assert_eq!(cell.load(Ordering::Acquire), 0xb6e0_0000, "P2, uncached");
    w(&c, CONTROL, 2);
    assert!(!c.shared.state.lock().held(), "released");
    assert_eq!(r(&c, CONTROL), 2, "bit 1 is kept");
}

#[test]
fn the_boot_address_reads_back_as_the_arm_sees_it() {
    let c = ctl();
    w(&c, BOOT_ADDRESS, 0x16e0_0000);
    assert_eq!(r(&c, BOOT_ADDRESS) + 0xb00, 0x96e0_0b00, "the image header");
    w(&c, 0x800, 0x55);
    assert_eq!(r(&c, 0x800), 0x55, "storage");
}
