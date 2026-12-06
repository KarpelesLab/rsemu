use super::*;
use crate::core::space::{RamStore, Region};
use crate::core::value::Width;

fn space_with_ram(len: u64) -> Arc<AddressSpace> {
    let space = AddressSpace::new("mem", 64);
    let ram = Arc::new(RamStore::new(len));
    space
        .topology()
        .map(Region::ram("ram", ram), DEFAULT_ADDR)
        .expect("a fresh space");
    Arc::new(space)
}

fn peek(space: &AddressSpace, addr: u64) -> u8 {
    space
        .read(addr, Width::U8, MemAttrs::DEBUG)
        .expect("mapped") as u8
}

#[test]
fn the_image_lands_where_it_was_aimed() {
    let space = space_with_ram(0x1000);
    let loader = Loader::from_image(&b"\x01\x02\x03"[..], DEFAULT_ADDR, None);
    loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect("three bytes fit");
    assert_eq!(peek(&space, DEFAULT_ADDR), 1);
    assert_eq!(peek(&space, DEFAULT_ADDR + 2), 3);
    assert_eq!(loader.len(), 3);
}

#[test]
fn an_image_that_does_not_fit_says_where_and_how_big() {
    let space = space_with_ram(0x100);
    let loader = Loader::from_image(alloc::vec![0xaau8; 0x400], DEFAULT_ADDR, None);
    let e = loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect_err("1 KiB into 256 bytes")
        .to_string();
    assert!(e.contains("1024"), "{e}");
    assert!(e.contains("80000000"), "{e}");
}

#[test]
fn an_empty_image_loads_nothing_and_is_not_an_error() {
    let space = space_with_ram(0x100);
    let loader = Loader::from_image(&[][..], DEFAULT_ADDR, None);
    assert!(loader.is_empty());
    loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect("nothing to do");
    assert_eq!(peek(&space, DEFAULT_ADDR), 0);
}

#[test]
fn a_reset_writes_the_image_in_again() {
    // The whole reason the load happens at reset: a cold reset zeroes RAM,
    // and a machine that came back up with no firmware would be a puzzle.
    let space = space_with_ram(0x1000);
    let loader = Loader::from_image(&b"\xde\xad"[..], DEFAULT_ADDR, None);
    loader.binding.lock().space = Some(Arc::clone(&space));
    space
        .write(DEFAULT_ADDR, Width::U8, 0, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(peek(&space, DEFAULT_ADDR), 0);
    loader.reset(ResetKind::Cold);
    assert_eq!(peek(&space, DEFAULT_ADDR), 0xde);
    assert_eq!(loader.loads(), 1);
    assert_eq!(loader.last_error(), None);
}

#[test]
fn a_loader_with_no_space_yet_resets_without_complaint() {
    // Reset runs on every device, including one whose machine failed to
    // bind it; it must not panic.
    let loader = Loader::from_image(&b"x"[..], DEFAULT_ADDR, None);
    loader.reset(ResetKind::Cold);
    assert_eq!(loader.loads(), 0);
}

#[test]
fn a_media_slot_is_required() {
    let e = Loader::new(&Props::new())
        .expect_err("no image")
        .to_string();
    assert!(e.contains("image") && e.contains("media"), "{e}");
}
