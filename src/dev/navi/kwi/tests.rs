use super::*;
use alloc::string::ToString;

#[test]
fn crc32_is_zlibs() {
    // The check value every CRC-32 catalogue gives for "123456789".
    assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    assert_eq!(crc32(b""), 0);
}

#[test]
fn a_word_sum_pads_its_tail_with_zeros() {
    assert_eq!(word_sum(&[1, 0, 0, 0, 2, 0, 0, 0]), 3);
    assert_eq!(word_sum(&[1, 0, 0, 0, 0xff]), 0x100);
    assert_eq!(
        word_sum(&0xffff_ffffu32.to_le_bytes().repeat(2)),
        0xffff_fffe
    );
}

#[test]
fn the_manifest_and_the_descriptor_parse() {
    let image = fake::build(b"HC60");
    let kwi = Kwi::parse(&image).expect("a well-formed KWI");
    assert_eq!(kwi.model, "HC60");
    let names: Vec<&str> = kwi.members.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(
        names,
        ["loading.bmp", "pmb", "rootfs", "USRCONF", "xipImage"]
    );
    let (kernel, rootfs, usrconf) = fake::members();
    assert_eq!(kwi.bytes(&image, "xipImage").unwrap(), &kernel[..]);
    assert_eq!(kwi.bytes(&image, "rootfs").unwrap(), &rootfs[..]);
    assert_eq!(kwi.bytes(&image, "USRCONF").unwrap(), &usrconf[..]);
    assert_eq!(kwi.pmb.kernel_load, fake::KERNEL_LOAD);
    assert_eq!(kwi.pmb.rootfs_load, fake::ROOTFS_LOAD);
    assert_eq!(kwi.pmb.load_base, fake::LOAD_BASE);
    assert_eq!(kwi.pmb.usrconf_addr, fake::USRCONF_ADDR);
    assert_eq!(kwi.pmb.cmdline, fake::CMDLINE);
    assert_eq!(&kwi.pmb.tag, b"VC0000KA");
}

#[test]
fn a_file_that_is_not_a_system_kwi_is_refused() {
    let e = Kwi::parse(&[0u8; 64])
        .expect_err("no signature")
        .to_string();
    assert!(e.contains("not a system KWI"), "{e}");
}

#[test]
fn a_modified_kernel_is_refused_as_u_boot_would() {
    let mut image = fake::build(b"HC59");
    let last = image.len() - 1;
    image[last] ^= 1;
    let e = Kwi::parse(&image).expect_err("CRC mismatch").to_string();
    assert!(e.contains("CRC-32"), "{e}");
}

#[test]
fn a_truncated_copy_says_so() {
    let image = fake::build(b"HC59");
    let e = Kwi::parse(&image[..image.len() - 16])
        .expect_err("short")
        .to_string();
    assert!(e.contains("truncated"), "{e}");
}
