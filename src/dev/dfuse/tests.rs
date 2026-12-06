use super::*;
use crate::core::space::{RamStore, Region};
use crate::core::value::Width;

/// A file with one named target and whatever elements are asked for.
fn one_target(elements: &[(u32, &[u8])]) -> Vec<u8> {
    build(0x0483, 0xdf11, &[(0, Some("Internal Flash"), elements)])
}

fn space_with_ram(base: u64, len: u64) -> Arc<AddressSpace> {
    let space = AddressSpace::new("mem", 32);
    let ram = Arc::new(RamStore::new(len));
    space
        .topology()
        .map(Region::ram("ram", ram), base)
        .expect("a fresh space");
    Arc::new(space)
}

fn peek(space: &AddressSpace, addr: u64) -> u8 {
    space
        .read(addr, Width::U8, MemAttrs::DEBUG)
        .expect("mapped") as u8
}

#[test]
fn the_dfu_crc_convention_is_the_uninverted_one() {
    // The check value every CRC-32 implementation states is 0xCBF43926;
    // DFU's suffix omits the final complement, so it is the other one. An
    // implementation that gets this wrong rejects every real file.
    assert_eq!(crc32(b"123456789"), 0x340b_c6d9);
    assert_eq!(crc32(b"123456789"), !0xcbf4_3926u32);
    assert_eq!(crc32(&[]), 0xffff_ffff);
}

#[test]
fn a_built_file_round_trips_through_the_parser() {
    let file = one_target(&[(0x0800_0000, b"AAAA"), (0x0800_8000, b"BBBB")]);
    let image = Image::parse(&file, true).expect("we built it");
    assert_eq!(image.suffix.id_vendor, 0x0483);
    assert_eq!(image.suffix.id_product, 0xdf11);
    assert_eq!(image.suffix.bcd_dfu, BCD_DFU);
    assert_eq!(image.targets.len(), 1);
    let t = &image.targets[0];
    assert_eq!(t.alt, 0);
    assert_eq!(t.name.as_deref(), Some("Internal Flash"));
    assert_eq!(t.elements.len(), 2);
    assert_eq!(t.elements[0].addr, 0x0800_0000);
    assert_eq!(t.elements[0].data(&file), b"AAAA");
    assert_eq!(t.elements[1].addr, 0x0800_8000);
    assert_eq!(t.elements[1].data(&file), b"BBBB");
    assert!(Image::looks_like(&file));
}

#[test]
fn the_elements_land_at_their_stated_addresses_and_not_between_them() {
    let file = one_target(&[(0x0800_0000, b"AAAA"), (0x0800_0010, b"BBBB")]);
    let space = space_with_ram(0x0800_0000, 0x1000);
    // Not zeroed: erased flash is all ones, and a test that cannot tell a
    // gap from a zero byte proves less.
    for a in 0..0x1000 {
        space
            .write(0x0800_0000 + a, Width::U8, 0xff, MemAttrs::DEFAULT)
            .expect("mapped");
    }
    let loader = Loader::from_file(file, None, None, true).expect("a valid file");
    loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect("both elements fit");
    assert_eq!(peek(&space, 0x0800_0000), b'A');
    assert_eq!(peek(&space, 0x0800_0003), b'A');
    assert_eq!(peek(&space, 0x0800_0004), 0xff, "the gap is untouched");
    assert_eq!(peek(&space, 0x0800_000f), 0xff, "and still is here");
    assert_eq!(peek(&space, 0x0800_0010), b'B');
    assert_eq!(peek(&space, 0x0800_0013), b'B');
}

#[test]
fn a_bad_suffix_crc_is_rejected_unless_verification_is_off() {
    let mut file = one_target(&[(0x2000_0000, b"xyz")]);
    let last = file.len() - 1;
    file[last] ^= 0xff;
    let e = Image::parse(&file, true)
        .expect_err("the CRC no longer matches")
        .to_string();
    assert!(e.contains("CRC"), "{e}");
    assert!(e.contains("verify-crc"), "it has to say the way out: {e}");
    Image::parse(&file, false).expect("verification off loads it anyway");
}

#[test]
fn a_bad_signature_or_bcddfu_is_rejected() {
    let good = one_target(&[(0x2000_0000, b"xyz")]);

    let mut file = good.clone();
    file[0] = b'X';
    let e = Image::parse(&file, false)
        .expect_err("not DfuSe")
        .to_string();
    assert!(e.contains("DfuSe"), "{e}");

    let mut file = good.clone();
    file[5] = 2;
    let e = Image::parse(&file, false)
        .expect_err("bVersion")
        .to_string();
    assert!(e.contains("bVersion"), "{e}");

    // ucDfuSignature, eight bytes into the suffix.
    let mut file = good.clone();
    let sig = file.len() - 8;
    file[sig] = b'D';
    let e = Image::parse(&file, false).expect_err("no UFD").to_string();
    assert!(e.contains("UFD"), "{e}");

    // bLength.
    let mut file = good.clone();
    let blen = file.len() - 5;
    file[blen] = 20;
    let e = Image::parse(&file, false).expect_err("bLength").to_string();
    assert!(e.contains("bLength"), "{e}");

    // bcdDFU: a plain DFU 1.1 file with a suffix and no DfuSe body.
    let mut file = good.clone();
    let bcd = file.len() - 10;
    file[bcd..bcd + 2].copy_from_slice(&0x0110u16.to_le_bytes());
    let e = Image::parse(&file, false).expect_err("bcdDFU").to_string();
    assert!(e.contains("bcdDFU"), "{e}");
    assert!(e.contains("raw image"), "it says what to do instead: {e}");

    // The target prefix's own signature.
    let mut file = good.clone();
    file[PREFIX_LEN as usize] = b'X';
    let e = Image::parse(&file, false)
        .expect_err("not Target")
        .to_string();
    assert!(e.contains("Target"), "{e}");
}

#[test]
fn the_selected_alternate_setting_is_the_one_loaded() {
    let file = build(
        0x0483,
        0xdf11,
        &[
            (0, Some("Internal Flash"), &[(0x0800_0000, &b"CODE"[..])]),
            (1, Some("Option Bytes"), &[(0x1fff_c000, &b"OPTS"[..])]),
        ],
    );
    let image = Image::parse(&file, true).expect("valid");

    assert_eq!(image.select(Some(1), None).expect("alt 1").alt, 1);
    assert_eq!(
        image
            .select(None, Some("Internal Flash"))
            .expect("by name")
            .alt,
        0
    );

    // Two targets and no selector is an error that lists them, rather than
    // silently writing option bytes as if they were code.
    let e = image.select(None, None).expect_err("ambiguous").to_string();
    assert!(e.contains("alt = N"), "{e}");
    assert!(
        e.contains("Internal Flash") && e.contains("Option Bytes"),
        "{e}"
    );

    let e = image
        .select(Some(7), None)
        .expect_err("no such")
        .to_string();
    assert!(e.contains("no target matches"), "{e}");

    let loader = Loader::from_file(file, Some(1), None, true).expect("alt 1");
    assert_eq!(loader.elements().len(), 1);
    assert_eq!(loader.elements()[0].addr, 0x1fff_c000);
    assert_eq!(loader.target(), Some("Option Bytes"));
}

#[test]
fn an_element_outside_every_image_region_names_the_address_in_the_error() {
    let file = one_target(&[(0x0800_0000, b"AAAA"), (0x9999_0000, b"BBBB")]);
    // Open bus, which is what a real board does and what makes the write
    // into the hole succeed at the bus level. The loader must not be fooled.
    let space = space_with_ram(0x0800_0000, 0x1000);
    let loader = Loader::from_file(file, None, None, true).expect("valid");
    let e = loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect_err("nothing is mapped at 0x99990000")
        .to_string();
    assert!(e.contains("99990000"), "{e}");
    assert!(e.contains("element 1"), "{e}");
    assert!(e.contains("0483:df11"), "and which part it is for: {e}");
}

#[test]
fn an_element_that_runs_off_the_end_of_its_region_is_refused() {
    // Mapped at the start and not at the end: the chunk-aligned probe alone
    // would miss this, which is why the last byte is probed too.
    let file = one_target(&[(0x0800_0ff0, &[0xaa; 0x20])]);
    let space = space_with_ram(0x0800_0000, 0x1000);
    let loader = Loader::from_file(file, None, None, true).expect("valid");
    let e = loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect_err("it runs past the top of the RAM")
        .to_string();
    assert!(e.contains("element 0"), "{e}");
}

#[test]
fn a_truncated_file_is_rejected_with_the_offset_it_ran_out_at() {
    let file = one_target(&[(0x0800_0000, &[0x5au8; 512][..])]);

    // Short of even a prefix and a suffix.
    let e = Image::parse(&file[..8], false)
        .expect_err("far too short")
        .to_string();
    assert!(e.contains("truncated"), "{e}");

    // Truncated in the middle: DFUImageSize no longer matches, which is the
    // check that catches a half-finished download.
    let e = Image::parse(&file[..file.len() - 64], false)
        .expect_err("short")
        .to_string();
    assert!(e.contains("DFUImageSize"), "{e}");
    assert!(e.contains("truncated"), "{e}");

    // A prefix that promises a target the file does not contain. The
    // DFUImageSize check has to be satisfied for the target walk to be
    // reached at all, so this one is built rather than sliced.
    let mut file = one_target(&[(0x0800_0000, b"AA")]);
    file[10] = 2;
    let e = Image::parse(&file, false)
        .expect_err("one target's worth of bytes, two promised")
        .to_string();
    assert!(e.contains("truncated"), "{e}");
    assert!(e.contains("a target prefix"), "{e}");
}

#[test]
fn a_target_that_lies_about_its_size_is_refused() {
    let mut file = one_target(&[(0x0800_0000, b"AAAA")]);
    // dwTargetSize, 266 bytes into the target prefix.
    let at = PREFIX_LEN as usize + 266;
    file[at..at + 4].copy_from_slice(&0x1000u32.to_le_bytes());
    let e = Image::parse(&file, false).expect_err("too big").to_string();
    assert!(e.contains("past the suffix"), "{e}");

    // And a count that its block has no room for: the allocation guard.
    let mut file = one_target(&[(0x0800_0000, b"AAAA")]);
    let at = PREFIX_LEN as usize + 270;
    file[at..at + 4].copy_from_slice(&0xffff_ffffu32.to_le_bytes());
    let e = Image::parse(&file, false)
        .expect_err("too many")
        .to_string();
    assert!(e.contains("room for at most"), "{e}");
}

#[test]
fn overlapping_elements_are_refused_naming_both() {
    let file = one_target(&[(0x0800_0000, &[0u8; 16][..]), (0x0800_0008, b"XXXX")]);
    // The container itself is well formed; it is the placement that is not.
    Image::parse(&file, true).expect("a valid container");
    let e = Loader::from_file(file, None, None, true)
        .expect_err("they overlap")
        .to_string();
    assert!(e.contains("overlap"), "{e}");
    assert!(e.contains("8000000") && e.contains("8000008"), "{e}");
}

#[test]
fn an_unnamed_target_parses_and_says_so() {
    let file = build(0x0483, 0xdf11, &[(3, None, &[(0x2000_0000, &b"hi"[..])])]);
    let image = Image::parse(&file, true).expect("valid");
    assert_eq!(image.targets[0].name, None);
    assert!(image.describe_targets().contains("alt 3 (unnamed)"));
}

#[test]
fn an_empty_media_slot_loads_nothing_and_is_not_an_error() {
    let loader = Loader::new(
        &Props::new().with("image", crate::core::props::Media::new("firmware", &[][..])),
    )
    .expect("an unbound slot is empty, not wrong");
    assert!(loader.is_empty());
    assert_eq!(loader.summary(), "no image bound");
    let space = space_with_ram(0, 0x100);
    loader
        .load_into(&space, RequesterId::ANONYMOUS)
        .expect("nothing to do");
}

#[test]
fn a_media_slot_is_required() {
    let e = Loader::new(&Props::new())
        .expect_err("no image")
        .to_string();
    assert!(e.contains("image") && e.contains("media"), "{e}");
}

#[test]
fn a_cold_reset_writes_the_elements_in_again_and_a_warm_one_does_not() {
    // A DfuSe image is usually flash, and firmware that reprograms itself
    // and then asks for SYSRESETREQ must not find its work reverted.
    let file = one_target(&[(0x0800_0000, b"AAAA")]);
    let space = space_with_ram(0x0800_0000, 0x1000);
    let loader = Loader::from_file(file, None, None, true).expect("valid");
    loader.binding.lock().space = Some(Arc::clone(&space));

    space
        .write(0x0800_0000, Width::U8, 0x00, MemAttrs::DEFAULT)
        .expect("mapped");
    loader.reset(ResetKind::Warm);
    assert_eq!(
        peek(&space, 0x0800_0000),
        0x00,
        "a warm reset reloads nothing"
    );
    assert_eq!(loader.loads(), 0);

    loader.reset(ResetKind::Cold);
    assert_eq!(peek(&space, 0x0800_0000), b'A');
    assert_eq!(loader.loads(), 1);
    assert_eq!(loader.last_error(), None);
}

#[test]
fn the_class_declares_every_property_the_reader_asks_for() {
    // The reader refuses an unknown property, and the validator refuses one
    // the schema omits; this catches the two lists drifting apart.
    let schema = schema();
    for spec in CLASS.properties {
        assert!(
            schema.props.iter().any(|p| p.name == spec.name),
            "`{}` is in the class and not in the schema",
            spec.name
        );
    }
    assert_eq!(schema.props.len(), CLASS.properties.len());
}
