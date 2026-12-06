use super::*;

#[test]
fn an_image_round_trips_through_the_parser() {
    let img = build_image(
        9,
        0x4037_8000,
        &[
            (0x3fc8_8000, alloc::vec![1, 2, 3]),
            (0x4037_8000, alloc::vec![4; 8]),
        ],
    );
    let parsed = Image::parse(&img).unwrap();
    assert_eq!(parsed.entry, 0x4037_8000);
    assert_eq!(parsed.chip_id, 9);
    assert_eq!(parsed.segments.len(), 2);
    assert!(parsed.checksum_ok);
    assert_eq!(&img[parsed.segments[1].1..][..8], &[4; 8]);
    let mut bad = img.clone();
    bad[parsed.segments[0].1] ^= 1;
    assert!(!Image::parse(&bad).unwrap().checksum_ok);
    assert!(Image::parse(&[0; 24]).is_err());
}

#[test]
fn the_stand_in_has_its_vectors_and_the_one_rom_function() {
    let rom = stand_in(ESP32, None);
    let word = |at: usize| u32::from_le_bytes([rom[at], rom[at + 1], rom[at + 2], 0]);
    assert_eq!(word(0x400), J_SELF, "the reset vector parks");
    assert_eq!(word(0x000), s32e(0, 5, -16));
    let f = (ESP32.set_boot_addr - 0x4000_0000) as usize;
    assert_eq!(word(f), entry(1, 32));
    assert_eq!(
        u32::from_le_bytes(rom[f - 4..f].try_into().unwrap()),
        0x3ff0_0038,
        "DPORT_APPCPU_CTRL_D"
    );
    // l32r a3 at f+3 reaches f-4.
    assert_eq!(
        word(f + 3),
        l32r(3, ESP32.set_boot_addr + 3, ESP32.set_boot_addr - 4)
    );
}

#[test]
fn the_encodings_match_the_manual() {
    // From the xtensa core's own assembler (`cpu::xtensa::asm`), spelt
    // out: `entry a1, 32`, `wsr.ps a2`, `l32i a3, a3, 0`, `s32i a2, a3,
    // 0`, `callx4 a3`.
    assert_eq!(entry(1, 32), 0x004136);
    assert_eq!(wsr_ps(2), 0x13e620);
    assert_eq!(l32i(3, 3, 0), 0x002332);
    assert_eq!(s32i(2, 3, 0), 0x006322);
    assert_eq!(callx4(3), 0x0003d0);
}

#[test]
fn flash_segments_map_to_their_pages_on_both_cpu_tables() {
    assert_eq!(
        mmu_entries(Chip::Esp32, 0x400d_0000, 1),
        [(77, 1), (2048 + 77, 1)]
    );
    assert_eq!(
        mmu_entries(Chip::Esp32, 0x3f40_0000, 2),
        [(0, 2), (2048, 2)]
    );
    assert_eq!(mmu_entries(Chip::Esp32S3, 0x4201_0000, 3), [(1, 3)]);
    assert!(flash_mapped(Chip::Esp32S3, 0x3c00_0020));
    assert!(!flash_mapped(Chip::Esp32, 0x4008_0000));
}
