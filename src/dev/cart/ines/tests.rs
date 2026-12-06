use super::*;
use alloc::vec;

/// Build an image with an iNES 1.0 header.
fn ines1(prg_units: u8, chr_units: u8, flags6: u8, flags7: u8) -> Vec<u8> {
    let mut v = vec![0u8; 16];
    v[..4].copy_from_slice(&MAGIC);
    v[4] = prg_units;
    v[5] = chr_units;
    v[6] = flags6;
    v[7] = flags7;
    if flags6 & 0x04 != 0 {
        v.extend(core::iter::repeat_n(0xaa, TRAINER_LEN as usize));
    }
    v.extend(core::iter::repeat_n(0x5a, usize::from(prg_units) * 16384));
    v.extend(core::iter::repeat_n(0xa5, usize::from(chr_units) * 8192));
    v
}

/// The rejection a malformed image produces.
///
/// `Cartridge` holds `Arc`s and is deliberately not `PartialEq`, so the
/// rejection tests compare the error rather than the whole `Result`.
fn reject(bytes: &[u8]) -> RomError {
    Cartridge::from_ines(bytes).expect_err("must be rejected")
}

/// Build a bare 16-byte NES 2.0 header; the caller appends a body.
fn nes2_header(bytes: [u8; 16]) -> [u8; 16] {
    let mut h = bytes;
    h[..4].copy_from_slice(&MAGIC);
    h[7] = (h[7] & 0xf3) | 0x08;
    h
}

#[test]
fn a_minimal_ines1_image_parses() {
    let img = ines1(1, 1, 0, 0);
    let cart = Cartridge::from_ines(&img).expect("valid image");
    let h = cart.header();
    assert_eq!(h.format, HeaderFormat::Ines);
    assert_eq!(h.mapper, 0);
    assert_eq!(h.prg_rom_len, 16384);
    assert_eq!(h.chr_rom_len, 8192);
    assert_eq!(h.mirroring, Mirroring::Horizontal);
    assert!(!h.battery);
    assert!(!h.trainer);
    assert_eq!(h.console, ConsoleKind::Nes);
    assert_eq!(h.timing, TimingMode::Ntsc);
    assert_eq!(h.image_len, 16 + 16384 + 8192);
    // iNES byte 8 of zero means 8 KiB, not "no RAM".
    assert_eq!(h.work_ram_len(), 8192);
    assert_eq!(cart.chr().len(), 8192);
    assert!(!cart.chr().is_ram());
}

#[test]
fn chr_size_zero_means_the_board_carries_chr_ram() {
    let img = ines1(1, 0, 0, 0);
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert_eq!(cart.header().chr_rom_len, 0);
    assert_eq!(cart.header().chr_ram_total(), 8192);
    assert!(cart.chr().is_ram());
    assert_eq!(cart.chr().len(), 8192);
}

#[test]
fn the_mapper_number_comes_from_both_nibbles() {
    // Low nibble in flags 6 bits 4-7, high nibble in flags 7 bits 4-7.
    let img = ines1(1, 0, 0xa0, 0xb0);
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert_eq!(cart.mapper(), 0xba);
    assert!(!cart.header().archaic);
}

#[test]
fn an_archaic_header_ignores_byte_sevens_mapper_nibble() {
    // A ripper's name across bytes 12-15 is the documented tell.
    let mut img = ines1(1, 0, 0xa0, 0x40);
    img[12] = b'D';
    img[13] = b'i';
    img[14] = b'z';
    img[15] = b'!';
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert!(cart.header().archaic);
    assert_eq!(cart.mapper(), 0x0a, "byte 7 must not contribute");
    // ...and byte 8 is part of the name too, so the RAM size falls back.
    assert_eq!(cart.header().work_ram_len(), 8192);
}

#[test]
fn battery_and_trainer_flags_move_the_prg_offset() {
    let img = ines1(1, 0, 0x02 | 0x04, 0);
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert!(cart.battery());
    assert!(cart.header().trainer);
    assert_eq!(cart.header().prg_rom_offset, 16 + 512);
    assert_eq!(cart.trainer().map(<[u8]>::len), Some(512));
    assert_eq!(cart.trainer().and_then(|t| t.first()).copied(), Some(0xaa));
    // The PRG ROM has to be the bytes *after* the trainer, not through it.
    let mut prg = [0u8; 4];
    cart.prg_rom().read_at(0, &mut prg).expect("in range");
    assert_eq!(prg, [0x5a; 4]);
}

#[test]
fn the_four_mirroring_arrangements() {
    for (flags6, want) in [
        (0x00, Mirroring::Horizontal),
        (0x01, Mirroring::Vertical),
        (0x08, Mirroring::FourScreen),
        // Bit 3 wins over bit 0: the board supplies its own VRAM, so the
        // CIRAM A10 wiring has nothing left to decide.
        (0x09, Mirroring::FourScreen),
    ] {
        let img = ines1(1, 0, flags6, 0);
        let cart = Cartridge::from_ines(&img).expect("valid image");
        assert_eq!(cart.mirroring(), want, "flags6 = {flags6:#04x}");
    }
}

#[test]
fn mirroring_banks_are_the_ciram_a10_wiring() {
    assert_eq!(Mirroring::Horizontal.banks(), [0, 0, 1, 1]);
    assert_eq!(Mirroring::Vertical.banks(), [0, 1, 0, 1]);
    assert_eq!(Mirroring::SingleScreenLower.banks(), [0, 0, 0, 0]);
    assert_eq!(Mirroring::SingleScreenUpper.banks(), [1, 1, 1, 1]);
    assert_eq!(Mirroring::FourScreen.banks(), [0, 1, 2, 3]);
    assert!(Mirroring::FourScreen.needs_cartridge_vram());
    assert!(!Mirroring::Vertical.needs_cartridge_vram());
}

#[test]
fn ines1_reports_pal_from_byte_nine() {
    let mut img = ines1(1, 0, 0, 0);
    img[9] = 0x01;
    assert_eq!(
        Cartridge::from_ines(&img).expect("valid").header().timing,
        TimingMode::Pal
    );
}

#[test]
fn nes2_is_detected_and_widens_the_mapper() {
    let mut h = nes2_header([0; 16]);
    h[4] = 2; // 32 KiB PRG
    h[6] = 0x10; // mapper bits 0-3 = 1
    h[7] |= 0x20; // mapper bits 4-7 = 2
    h[8] = 0x53; // mapper bits 8-11 = 3, submapper = 5
    let mut img = h.to_vec();
    img.extend(core::iter::repeat_n(0u8, 32768));
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert_eq!(cart.header().format, HeaderFormat::Nes2);
    assert_eq!(cart.mapper(), 0x321);
    assert_eq!(cart.header().submapper, 5);
    assert!(!cart.header().archaic, "NES 2.0 defines bytes 12-15");
}

#[test]
fn nes2_takes_the_high_size_bits_from_byte_nine() {
    let mut h = nes2_header([0; 16]);
    h[4] = 0x02;
    h[5] = 0x01;
    h[9] = 0x00;
    let mut img = h.to_vec();
    img.extend(core::iter::repeat_n(0u8, 32768 + 8192));
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert_eq!(cart.header().prg_rom_len, 32768);
    assert_eq!(cart.header().chr_rom_len, 8192);

    // Now with a non-zero MSB nibble the counts become 12-bit.
    let mut h = nes2_header([0; 16]);
    h[4] = 0x00;
    h[9] = 0x01; // PRG MSB = 1 -> 0x100 units of 16 KiB = 4 MiB
    let header = InesHeader::parse(&h).expect("header alone parses");
    assert_eq!(header.prg_rom_len, 0x100 * 16384);
}

#[test]
fn nes2_exponent_sizes_decode() {
    // MSB nibble 0xF switches the LSB byte to EEEEEEMM: 2^E * (2M + 1).
    let mut h = nes2_header([0; 16]);
    h[4] = (10 << 2) | 1; // 2^10 * 3 = 3072 bytes
    h[9] = 0x0f;
    let header = InesHeader::parse(&h).expect("valid header");
    assert_eq!(header.prg_rom_len, 3072);

    let mut h = nes2_header([0; 16]);
    h[4] = 1; // one 16 KiB unit of PRG, so the header is otherwise sane
    h[5] = 12 << 2; // exponent 12, multiplier code 0: 2^12 * 1 = 4096 bytes of CHR
    h[9] = 0xf0;
    let header = InesHeader::parse(&h).expect("valid header");
    assert_eq!(header.chr_rom_len, 4096);
}

#[test]
fn an_exponent_size_that_overflows_is_rejected() {
    let mut h = nes2_header([0; 16]);
    h[4] = (63 << 2) | 3; // 2^63 * 7
    h[9] = 0x0f;
    assert_eq!(
        InesHeader::parse(&h),
        Err(RomError::SizeOverflow {
            what: RomPart::PrgRom,
            exponent: 63,
            multiplier: 3,
        })
    );
}

#[test]
fn nes2_ram_shift_counts_decode() {
    let mut h = nes2_header([0; 16]);
    h[4] = 1;
    h[10] = 0x70; // no volatile PRG RAM, 64 << 7 = 8 KiB of EEPROM
    h[11] = 0x07; // 8 KiB of CHR RAM, no CHR NVRAM
    let header = InesHeader::parse(&h).expect("valid header");
    assert_eq!(header.prg_ram_len, 0);
    assert_eq!(header.prg_nvram_len, 8192);
    assert_eq!(header.work_ram_len(), 8192);
    assert_eq!(header.chr_ram_len, 8192);
    assert_eq!(header.chr_nvram_len, 0);

    // Shift count 0 means none, not 64 bytes.
    let mut h = nes2_header([0; 16]);
    h[4] = 1;
    let header = InesHeader::parse(&h).expect("valid header");
    assert_eq!(header.work_ram_len(), 0);
    assert_eq!(header.chr_ram_total(), 0);
}

#[test]
fn nes2_extended_fields_decode() {
    let mut h = nes2_header([0; 16]);
    h[4] = 1;
    h[7] |= 0x01; // Vs. System
    h[12] = 0x03; // Dendy
    h[13] = 0x42; // Vs. hardware 4, Vs. PPU 2
    h[14] = 0x02; // two miscellaneous ROMs
    h[15] = 0x2f; // expansion device
    let header = InesHeader::parse(&h).expect("valid header");
    assert_eq!(header.console, ConsoleKind::VsSystem);
    assert_eq!(header.timing, TimingMode::Dendy);
    assert_eq!(header.vs_ppu, 2);
    assert_eq!(header.vs_hardware, 4);
    assert_eq!(header.extended_console, 0);
    assert_eq!(header.misc_roms, 2);
    assert_eq!(header.expansion_device, 0x2f);

    let mut h = nes2_header([0; 16]);
    h[4] = 1;
    h[7] |= 0x03; // extended console type
    h[13] = 0x09;
    let header = InesHeader::parse(&h).expect("valid header");
    assert_eq!(header.console, ConsoleKind::Extended);
    assert_eq!(header.extended_console, 9);
    assert_eq!(header.vs_ppu, 0);
}

// -- rejection paths ---------------------------------------------------

#[test]
fn a_file_shorter_than_the_header_is_rejected_at_every_length() {
    let img = ines1(1, 0, 0, 0);
    for n in 0..16 {
        assert_eq!(
            reject(&img[..n]),
            RomError::HeaderTooShort { have: n as u64 },
            "length {n}"
        );
    }
}

#[test]
fn bad_magic_is_rejected() {
    let mut img = ines1(1, 0, 0, 0);
    img[3] = 0x1b;
    assert_eq!(
        reject(&img),
        RomError::BadMagic {
            found: [b'N', b'E', b'S', 0x1b]
        }
    );
    // And an empty-but-long file, which is the common "wrong file" case.
    let zeros = vec![0u8; 64];
    assert!(matches!(reject(&zeros), RomError::BadMagic { .. }));
}

#[test]
fn a_header_with_no_prg_rom_is_rejected() {
    let img = ines1(0, 1, 0, 0);
    assert_eq!(reject(&img), RomError::NoPrgRom);
}

#[test]
fn a_truncated_body_is_rejected_with_the_numbers() {
    let img = ines1(2, 1, 0, 0);
    let short = &img[..16 + 32768 + 4096];
    assert_eq!(
        reject(short),
        RomError::Truncated {
            what: RomPart::ChrRom,
            offset: 16 + 32768,
            need: 8192,
            have: 16 + 32768 + 4096,
        }
    );

    let short = &img[..16 + 1000];
    assert_eq!(
        reject(short),
        RomError::Truncated {
            what: RomPart::PrgRom,
            offset: 16,
            need: 32768,
            have: 16 + 1000,
        }
    );
}

#[test]
fn a_missing_trainer_is_named_as_the_missing_part() {
    let img = ines1(1, 0, 0x04, 0);
    let short = &img[..16 + 100];
    assert_eq!(
        reject(short),
        RomError::Truncated {
            what: RomPart::Trainer,
            offset: 16,
            need: 512,
            have: 16 + 100,
        }
    );
}

#[test]
fn an_enormous_nes2_size_is_truncated_not_an_allocation() {
    // 0xFFF units of 16 KiB is 64 MiB the file does not have. The point of
    // the test is that nothing tries to allocate it first.
    let mut h = nes2_header([0; 16]);
    h[4] = 0xff;
    h[9] = 0x0e; // MSB nibble 0xE, which is a count and not the exponent escape
    let err = Cartridge::from_ines(&h).expect_err("cannot fit");
    assert!(matches!(
        err,
        RomError::Truncated {
            what: RomPart::PrgRom,
            ..
        }
    ));
}

#[test]
fn trailing_bytes_are_allowed() {
    // PlayChoice hint screens, NES 2.0 misc ROMs and title blocks all sit
    // past the end of what the header accounts for.
    let mut img = ines1(1, 1, 0, 0);
    let accounted = img.len() as u64;
    img.extend(core::iter::repeat_n(0xcc, 8192));
    let cart = Cartridge::from_ines(&img).expect("valid image");
    assert_eq!(cart.header().image_len, accounted);
}

#[test]
fn errors_say_something_useful() {
    let text = alloc::format!("{}", RomError::HeaderTooShort { have: 3 });
    assert!(text.contains('3'), "{text}");
    let text = alloc::format!(
        "{}",
        RomError::Truncated {
            what: RomPart::ChrRom,
            offset: 16,
            need: 8192,
            have: 20
        }
    );
    assert!(text.contains("CHR ROM"), "{text}");
    assert!(text.contains("8192"), "{text}");
    // ...and it survives the trip into the crate-level error type.
    let e: Error = RomError::NoPrgRom.into();
    assert!(alloc::format!("{e}").contains("PRG ROM"));
}

// -- fuzz-shaped robustness -------------------------------------------

#[test]
fn no_truncation_of_a_good_image_panics() {
    for flags6 in [0x00u8, 0x01, 0x04, 0x08, 0x0f] {
        let img = ines1(2, 1, flags6, 0);
        for n in 0..=img.len() {
            // The result does not matter; not panicking does.
            let _ = Cartridge::from_ines(&img[..n]);
        }
    }
}

#[test]
fn no_header_bit_pattern_panics() {
    // Every single-byte mutation of every header byte, over a body long
    // enough that some of them are satisfiable and most are not.
    let base = ines1(1, 1, 0, 0);
    for byte in 0..16usize {
        for value in 0..=255u8 {
            let mut img = base.clone();
            img[byte] = value;
            let _ = Cartridge::from_ines(&img);
            let _ = InesHeader::parse(&img);
        }
    }
}

#[test]
fn garbage_does_not_panic() {
    // A deterministic xorshift, so a failure is reproducible — CLAUDE.md
    // forbids run-dependent behaviour even in a test.
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for len in [0usize, 1, 4, 15, 16, 17, 528, 529, 1024] {
        for _ in 0..64 {
            let mut buf = vec![0u8; len];
            for b in &mut buf {
                *b = next() as u8;
            }
            let _ = Cartridge::from_ines(&buf);
            // Half the time, make the magic valid so the rest of the parser
            // is actually reached rather than short-circuited.
            if buf.len() >= 4 {
                buf[..4].copy_from_slice(&MAGIC);
                let _ = Cartridge::from_ines(&buf);
            }
        }
    }
}

// -- a real ROM --------------------------------------------------------

/// Parse a real cartridge, when one is available.
///
/// `AccuracyCoin` is MIT (© 2025 Chris Siebert) and *may* be redistributed,
/// but `CLAUDE.md` keeps conformance corpora out of the repository and
/// behind an environment variable regardless — the rule is about size and
/// reproducibility as much as licensing. Point `RSEMU_NES_TEST_ROM` at an
/// image to run this; without it the test passes trivially, so
/// `cargo test` never needs a download.
#[cfg(feature = "std")]
#[test]
fn a_real_cartridge_parses() {
    let Ok(path) = std::env::var("RSEMU_NES_TEST_ROM") else {
        return;
    };
    let bytes = std::fs::read(&path).expect("RSEMU_NES_TEST_ROM is readable");
    let cart = Cartridge::from_ines(&bytes).expect("a real image parses");
    let h = cart.header();
    assert_eq!(h.format, HeaderFormat::Ines);
    assert_eq!(h.mapper, 0, "AccuracyCoin is an NROM cart");
    assert_eq!(h.prg_rom_len, 32768);
    assert_eq!(h.chr_rom_len, 8192);
    // Byte 6 bit 0 clear is *horizontal* mirroring — "horizontal
    // arrangement" of the nametables, CIRAM A10 tied to PPU A11 (NESdev,
    // "INES", Flags 6). AccuracyCoin's header byte 6 is $00, so this is
    // the case the naming trips everyone on: a vertical *arrangement* of
    // the mirrors is horizontal mirroring and vice versa.
    assert_eq!(h.mirroring, Mirroring::Horizontal);
    assert!(!h.battery);
    assert!(!h.trainer);
    assert_eq!(h.image_len, 16 + 32768 + 8192);
    assert_eq!(h.image_len, bytes.len() as u64);
}
