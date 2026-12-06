use super::*;
use crate::core::space::{RamStore, Region};
use crate::core::value::Width;
use alloc::vec::Vec;

fn space_with_ram(len: u64) -> Arc<AddressSpace> {
    let space = AddressSpace::new("mem", 64);
    let ram = Arc::new(RamStore::new(len));
    space
        .topology()
        .map(Region::ram("ram", ram), 0x4000_0000)
        .expect("a fresh space");
    Arc::new(space)
}

fn peek(space: &AddressSpace, addr: u64) -> u8 {
    space
        .read(addr, Width::U8, MemAttrs::DEBUG)
        .expect("mapped") as u8
}

/// A minimal `Image`: the header, and nothing else.
fn image(text_offset: u64, image_size: u64, flags: u64) -> Vec<u8> {
    let mut out = alloc::vec![0u8; HEADER_LEN];
    out[0x08..0x10].copy_from_slice(&text_offset.to_le_bytes());
    out[0x10..0x18].copy_from_slice(&image_size.to_le_bytes());
    out[0x18..0x20].copy_from_slice(&flags.to_le_bytes());
    out[0x38..0x3c].copy_from_slice(&IMAGE_MAGIC.to_le_bytes());
    out
}

#[test]
fn the_image_lands_where_it_was_aimed() {
    let space = space_with_ram(0x1000);
    let loader = Loader::from_image(&b"\x01\x02\x03"[..], 0x4000_0000, None);
    loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect("three bytes fit");
    assert_eq!(peek(&space, 0x4000_0000), 1);
    assert_eq!(peek(&space, 0x4000_0002), 3);
    assert_eq!(loader.len(), 3);
}

#[test]
fn a_header_that_is_not_an_image_says_so_and_says_what_to_do() {
    let e = ImageHeader::parse(&[0u8; HEADER_LEN])
        .expect_err("no magic")
        .to_string();
    assert!(e.contains("ARM"), "{e}");
    assert!(e.contains("bzImage"), "the other format people try: {e}");
}

#[test]
fn a_kernel_that_declares_no_size_gets_the_conventional_offset() {
    // `image_size == 0` is an old kernel, and its `text_offset` field
    // cannot be trusted: 0x80000 is what every loader assumes instead.
    let header = ImageHeader::parse(&image(0xdead_beef, 0, 0)).expect("an Image");
    assert_eq!(header.text_offset, DEFAULT_TEXT_OFFSET);
    assert_eq!(header.image_size, 0);
}

#[test]
fn a_big_endian_kernel_is_refused_rather_than_run_backwards() {
    let e = ImageHeader::parse(&image(0x80000, 0x1000, 1))
        .expect_err("bit 0 of flags")
        .to_string();
    assert!(e.contains("big-endian"), "{e}");
}

#[test]
fn a_header_that_wants_a_different_address_is_a_build_failure_naming_both() {
    // The check that stops a kernel being entered at the wrong
    // instruction: the boot ROM jumps where the machine file says.
    let header = ImageHeader::parse(&image(0x80000, 0x1000, 0)).expect("an Image");
    assert!(header.wants(0x4008_0000), "512 KiB past a 2 MiB boundary");
    assert!(header.wants(0x4028_0000), "and past the next one");
    assert!(!header.wants(0x4000_0000), "the base itself is not it");
}

#[test]
fn an_image_that_does_not_fit_says_where_and_how_big() {
    let space = space_with_ram(0x100);
    let loader = Loader::from_image(alloc::vec![0xaau8; 0x400], 0x4000_0000, None);
    let e = loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect_err("1 KiB into 256 bytes")
        .to_string();
    assert!(e.contains("1024"), "{e}");
    assert!(e.contains("40000000"), "{e}");
}

#[test]
fn an_empty_image_loads_nothing_and_is_not_an_error() {
    let space = space_with_ram(0x100);
    let loader = Loader::from_image(&[][..], 0x4000_0000, None);
    assert!(loader.is_empty());
    loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect("nothing to do");
    assert_eq!(peek(&space, 0x4000_0000), 0);
}

#[test]
fn a_reset_writes_the_image_in_again() {
    // The whole reason the load happens at reset: a cold reset zeroes RAM,
    // and a machine that came back up with no kernel would be a puzzle.
    let space = space_with_ram(0x1000);
    let loader = Loader::from_image(&b"\xde\xad"[..], 0x4000_0000, None);
    loader.binding.lock().space = Some(Arc::clone(&space));
    space
        .write(0x4000_0000, Width::U8, 0, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(peek(&space, 0x4000_0000), 0);
    loader.reset(ResetKind::Cold);
    assert_eq!(peek(&space, 0x4000_0000), 0xde);
    assert_eq!(loader.loads(), 1);
    assert_eq!(loader.last_error(), None);
}

#[test]
fn a_media_slot_is_required() {
    let e = Loader::new(&Props::new())
        .expect_err("no image")
        .to_string();
    assert!(e.contains("image") && e.contains("media"), "{e}");
}
