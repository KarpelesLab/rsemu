use super::*;

#[test]
fn a_short_package_length_is_one_byte_and_counts_itself() {
    // 10 bytes of contents plus the one-byte field is 11.
    assert_eq!(pkg_length(10), alloc::vec![11]);
    // 62 contents + 1 = 63, the largest a single byte holds.
    assert_eq!(pkg_length(62), alloc::vec![63]);
}

#[test]
fn a_length_that_crosses_the_boundary_widens_and_re_counts() {
    // 63 contents would be 64 in one byte, which does not fit, so the
    // field widens to two and the total becomes 65.
    let encoded = pkg_length(63);
    assert_eq!(encoded.len(), 2);
    let total = usize::from(encoded[0] & 0x0f) | (usize::from(encoded[1]) << 4);
    assert_eq!(total, 65);
    assert_eq!(encoded[0] >> 6, 1, "one following byte");
}

#[test]
fn a_package_length_decodes_back_to_itself_at_every_width() {
    // §20.2.4's field counts itself, so the only check that means anything
    // is a round trip: decode what was encoded and get the total back. The
    // sizes below straddle both boundaries, and the largest is the shape a
    // `_PRT` with one row per device number and pin actually reaches — over
    // a kilobyte, which is the two-byte field.
    for len in [0usize, 1, 61, 62, 63, 64, 4090, 4091, 4092, 5000, 70_000] {
        let encoded = pkg_length(len);
        let follow = usize::from(encoded[0] >> 6);
        assert_eq!(encoded.len(), follow + 1, "len {len}");
        let total = if follow == 0 {
            usize::from(encoded[0])
        } else {
            assert_eq!(encoded[0] & 0x30, 0, "bits 5:4 are zero when bytes follow");
            let mut total = usize::from(encoded[0] & 0x0f);
            for (i, byte) in encoded[1..].iter().enumerate() {
                total |= usize::from(*byte) << (4 + 8 * i);
            }
            total
        };
        assert_eq!(total, len + encoded.len(), "len {len}");
    }
}

#[test]
fn a_name_segment_is_four_characters_padded_with_underscores() {
    assert_eq!(&name_seg("_S5_"), b"_S5_");
    assert_eq!(&name_seg("PCI0"), b"PCI0");
    assert_eq!(&name_seg("SB"), b"SB__");
}

#[test]
fn a_rooted_two_segment_path_takes_the_dual_prefix() {
    assert_eq!(name_string("\\_SB.PCI0"), b"\\\x2e_SB_PCI0".to_vec());
    assert_eq!(name_string("_S5_"), b"_S5_".to_vec());
}

#[test]
fn zero_and_one_are_opcodes_and_everything_else_takes_a_prefix() {
    assert_eq!(integer(0), alloc::vec![0x00]);
    assert_eq!(integer(1), alloc::vec![0x01]);
    assert_eq!(integer(5), alloc::vec![0x0a, 0x05]);
    assert_eq!(integer(0x1234), alloc::vec![0x0b, 0x34, 0x12]);
    assert_eq!(
        integer(0x1234_5678),
        alloc::vec![0x0c, 0x78, 0x56, 0x34, 0x12]
    );
    assert_eq!(integer(1 << 40)[0], 0x0e);
}

#[test]
fn the_eisa_ids_a_pci_host_bridge_uses_are_the_known_constants() {
    // The two every DSDT dump in the world shows.
    assert_eq!(eisa_id("PNP0A03"), Some(0x030a_d041));
    assert_eq!(eisa_id("PNP0A08"), Some(0x080a_d041));
    assert_eq!(eisa_id("PNP0C0F"), Some(0x0f0c_d041));
    assert_eq!(eisa_id("pnp0a03"), None, "the letters are upper case");
    assert_eq!(eisa_id("PNP0A0"), None, "seven characters, not six");
}

#[test]
fn a_package_carries_both_its_count_and_its_length() {
    let mut elements = integer(5);
    elements.extend_from_slice(&integer(0));
    let encoded = package(2, &elements);
    assert_eq!(encoded[0], PACKAGE_OP);
    // One length byte, then the element count, then the two elements.
    assert_eq!(encoded[1], (encoded.len() - 1) as u8);
    assert_eq!(encoded[2], 2);
    assert_eq!(&encoded[3..], &[0x0a, 0x05, 0x00]);
}

#[test]
fn a_device_wraps_its_body_in_a_two_byte_opcode() {
    let body = name("_ADR", &integer(0));
    let encoded = device("PCI0", &body);
    assert_eq!(&encoded[..2], &[EXT_OP_PREFIX, DEVICE_OP]);
    // Opcode, length, name, body — and the length covers everything after
    // the two opcode bytes.
    assert_eq!(usize::from(encoded[2]), encoded.len() - 2);
    assert_eq!(&encoded[3..7], b"PCI0");
}

#[test]
fn a_string_is_null_terminated() {
    assert_eq!(string("hi"), alloc::vec![0x0d, b'h', b'i', 0]);
}
