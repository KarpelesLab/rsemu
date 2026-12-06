use super::pack as pack_request;
use super::*;

fn intc() -> (ShIntc, Arc<AtomicU64>) {
    let mut p = Props::new();
    p.insert(
        "processor",
        crate::core::props::Value::Link(crate::core::props::Link::new("sh").unwrap()),
    );
    let i = ShIntc::new(&p).unwrap();
    let cell = Arc::new(AtomicU64::new(0));
    i.attach_cell(Arc::clone(&cell));
    (i, cell)
}

fn window(i: &ShIntc, at: u64) -> (Window, u64) {
    let base = if at < MASKS_LEN { 0 } else { ENABLES_BASE };
    let w = Window {
        shared: Arc::clone(&i.shared),
        base,
    };
    (w, at - base)
}

fn w(i: &ShIntc, at: u64, v: u32) {
    let (win, off) = window(i, at);
    win.write(off, &v.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
}

fn input(i: &ShIntc, port: &str, high: bool) {
    let pin = i.sink(port, &[]).unwrap();
    pin.sink
        .set_level(WireId(0), pin.line, Level::from_bool(high));
}

#[test]
fn the_mailbox_interrupts_once_unmasked() {
    let (i, cell) = intc();
    input(&i, "iccom", true);
    assert_eq!(cell.load(Ordering::Acquire), 0, "masked out of reset");
    w(&i, MASK_CLEAR, 1 << 23);
    assert_eq!(cell.load(Ordering::Acquire), pack_request(8, 0x6c0));
    input(&i, "iccom", false);
    assert_eq!(cell.load(Ordering::Acquire), 0, "the handler cleared it");
}

#[test]
fn a_timer_channel_needs_its_enable_too() {
    let (i, cell) = intc();
    input(&i, "tmu1", true);
    w(&i, MASK_CLEAR, 1 << 2);
    assert_eq!(cell.load(Ordering::Acquire), 0, "not enabled");
    w(&i, ENABLE_SET, 0x4000);
    assert_eq!(cell.load(Ordering::Acquire), pack_request(14, 0x520));
    // The tick outranks the mailbox.
    w(&i, MASK_CLEAR, 1 << 23);
    input(&i, "iccom", true);
    assert_eq!(cell.load(Ordering::Acquire), pack_request(14, 0x520));
    w(&i, MASK_SET, 1 << 2);
    assert_eq!(cell.load(Ordering::Acquire), pack_request(8, 0x6c0));
}

#[cfg(feature = "cpu-sh4a")]
#[test]
fn requests_pack_as_the_core_unpacks_them() {
    assert_eq!(pack(14, 0x520), crate::cpu::sh4a::pack_request(14, 0x520));
}

#[test]
fn the_rest_is_storage() {
    let (i, _) = intc();
    w(&i, 0x34, 0x1414);
    let mut b = [0u8; 4];
    let (win, off) = window(&i, 0x34);
    win.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u32::from_le_bytes(b), 0x1414);
}
