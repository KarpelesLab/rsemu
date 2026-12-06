use super::*;
use alloc::string::ToString;
use alloc::vec::Vec;

/// A socket's worth of bytes, for a test that wants to know what is where.
fn socket_bytes(rom: &FirmwareRom) -> Vec<u8> {
    let mut out = alloc::vec![0u8; rom.len() as usize];
    rom.store.read_at(0, &mut out).expect("the whole socket");
    out
}
use crate::core::space::{AddressSpace, MemAttrs};
use crate::core::value::Width;

#[test]
fn a_full_image_fills_the_socket() {
    let image: Vec<u8> = (0..256u32).map(|i| i as u8).collect();
    let rom = FirmwareRom::from_image(&image, 256, Align::Top).expect("it fits exactly");
    assert_eq!(socket_bytes(&rom), image);
    assert_eq!(rom.image_len(), 256);
}

#[test]
fn a_short_image_lands_at_the_top_where_the_reset_vector_is() {
    // The property the whole class turns on: an x86 fetches from the top
    // of the socket, so a 16-byte image in a 64-byte socket must end at
    // offset 63 and not at offset 15.
    let image = [0xeau8; 16];
    let rom = FirmwareRom::from_image(&image, 64, Align::Top).expect("it fits");
    let bytes = socket_bytes(&rom);
    assert_eq!(&bytes[..48], &[ERASED; 48], "the unprogrammed half");
    assert_eq!(&bytes[48..], &image, "the image, ending at the top");
}

#[test]
fn a_bottom_aligned_image_starts_where_an_option_rom_scan_looks() {
    // A video BIOS is found by a scan for `0x55 0xaa` from the bottom of
    // its window; top-aligning one would hide the signature.
    let image = [0x55u8, 0xaa, 0x4c];
    let rom = FirmwareRom::from_image(&image, 64, Align::Bottom).expect("it fits");
    let bytes = socket_bytes(&rom);
    assert_eq!(&bytes[..3], &image, "the signature is at the bottom");
    assert_eq!(&bytes[3..], &[ERASED; 61], "the rest is unprogrammed");
}

#[test]
fn an_image_larger_than_the_socket_is_refused_by_name() {
    let e = FirmwareRom::from_image(&[0u8; 128], 64, Align::Top)
        .expect_err("128 bytes do not fit in 64")
        .to_string();
    assert!(e.contains("image"), "{e}");
    assert!(e.contains("64"), "{e}");
}

#[test]
fn an_implausible_socket_is_refused_by_name() {
    let e = FirmwareRom::from_image(&[], 1 << 40, Align::Top)
        .expect_err("a terabyte of ROM")
        .to_string();
    assert!(e.contains("size"), "{e}");
}

#[test]
fn a_write_to_rom_is_ignored_rather_than_faulted() {
    // Firmware probing for shadow RAM writes to its own address range and
    // reads it back. On a board with no shadow control the write does
    // nothing and the read still returns the ROM — a bus fault here would
    // send that probe down a path no real machine takes.
    let rom = FirmwareRom::from_image(&[0x55, 0xaa], 2, Align::Top).expect("it fits");
    let space = AddressSpace::new("mem", 20);
    space
        .topology()
        .map(rom.region("").expect("the socket's region"), 0)
        .expect("nothing else is mapped");
    space
        .write(0, Width::U8, 0x00, MemAttrs::DEFAULT)
        .expect("a write to ROM is swallowed, not refused");
    assert_eq!(
        space.read(0, Width::U8, MemAttrs::DEFAULT),
        Ok(0x55),
        "the ROM is unchanged"
    );
}

#[test]
fn the_class_constructs_from_properties() {
    let mut props = Props::new();
    props.insert(
        "image",
        crate::core::props::Media::new("bios", alloc::vec![0x90u8; 4]),
    );
    props.insert("size", crate::core::props::Value::Size(16));
    let dev = (CLASS.construct)(&props).expect("a socket");
    assert_eq!(dev.class().name, CLASS_NAME);
}
