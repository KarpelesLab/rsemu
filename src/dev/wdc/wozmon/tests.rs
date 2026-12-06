use super::*;

#[test]
fn the_reset_vector_is_the_manuals_own() {
    assert_eq!(WOZMON_PAGE[0xfc], 0x00);
    assert_eq!(WOZMON_PAGE[0xfd], 0xff);
    assert_eq!(&WOZMON_PAGE[0xfa..0xfc], &[0x00, 0x0f], "NMI, as printed");
    assert_eq!(&WOZMON_PAGE[0xfe..], &[0x00, 0x00], "IRQ, as printed");
    assert_eq!(WOZMON_IMAGE[0x7ffc], 0x00);
    assert_eq!(WOZMON_IMAGE[0x7ffd], 0xff);
    assert_eq!(&WOZMON_IMAGE[0x7e00..0x7e1e], &WOZMON_HELPERS[..]);
}

/// The three patched blocks are the only thing that moved.
///
/// Byte for byte against the manual's own object code, which is the claim
/// the whole file rests on: outside `$FF02+13`, `$FF29+8` and `$FFEF+9`,
/// this *is* the 1976 monitor.
#[test]
fn only_the_pia_blocks_were_replaced() {
    const PATCHED: [core::ops::Range<usize>; 3] = [0x02..0x0f, 0x29..0x31, 0xef..0xf8];
    for (i, (&now, &then)) in WOZMON_PAGE.iter().zip(ORIGINAL_PAGE).enumerate() {
        if PATCHED.iter().any(|r| r.contains(&i)) {
            continue;
        }
        assert_eq!(now, then, "${:04x} is not the manual's byte", 0xff00 + i);
    }
    // And the patches themselves, including the `LDY #$7F` that had to stay.
    assert_eq!(
        &WOZMON_PAGE[0x02..0x0e],
        &[
            0xa0, 0x7f, 0xa9, 0x1f, 0x8d, 0x03, 0x50, 0xa9, 0x0b, 0x8d, 0x02, 0x50
        ]
    );
    assert_eq!(WOZMON_PAGE[0x0e], 0xea, "one byte of padding");
    assert_eq!(&WOZMON_PAGE[0x29..0x2c], &[0x20, 0x00, 0xfe], "JSR GETKEY");
    assert_eq!(&WOZMON_PAGE[0xef..0xf2], &[0x4c, 0x0d, 0xfe], "JMP PUTC");
}

/// The transcription check: decoding the bytes must land on exactly the
/// addresses the 1976 manual prints beside them.
///
/// Two independently OCR'd columns of a fifty-year-old scan agreeing
/// instruction by instruction is a far stronger statement than either one
/// alone, and it is the reason this file can claim to *be* the manual's
/// listing rather than to resemble it.
#[cfg(feature = "cpu-mos6502")]
#[test]
fn the_listing_walks_the_manuals_own_addresses() {
    use crate::cpu::mos6502::disasm::disassemble_run;

    // The *unpatched* page, so this says something about the transcription
    // rather than about the surgery. What the surgery preserved is
    // `only_the_pia_blocks_were_replaced`'s business.
    let run = disassemble_run(WOZMON_BASE as u16, MANUAL_ADDRESSES.len(), |addr| {
        ORIGINAL_PAGE
            .get(usize::from(addr.wrapping_sub(WOZMON_BASE as u16)))
            .copied()
    });
    let decoded: alloc::vec::Vec<u16> = run
        .iter()
        .inspect(|d| assert!(!d.truncated, "truncated decode at ${:04x}", d.pc))
        .map(|d| d.pc)
        .collect();
    assert_eq!(decoded, MANUAL_ADDRESSES);
    // And the last of them really is the end of the code: `$FFF7 RTS`,
    // with the unused pair and the three vectors after it.
    assert_eq!(ORIGINAL_PAGE[0xf7], 0x60);
    assert_eq!(&ORIGINAL_PAGE[0xf8..0xfa], &[0x00, 0x00]);
}

/// Nothing here needs a CMOS part.
///
/// The image has to run on the NMOS core as well as on a 65C02, and the one
/// instruction that would break that — `DEC A`, `$3A`, which the NMOS part
/// decodes as an undocumented `NOP` and so never terminates a delay loop
/// built on it — is exactly the instruction Ben Eater's own image uses.
#[test]
fn no_65c02_only_opcode_appears() {
    for (i, &byte) in WOZMON_PAGE.iter().enumerate().take(0xf8) {
        assert_ne!(byte, 0x3a, "DEC A at ${:04x}", 0xff00 + i);
    }
    assert!(!WOZMON_HELPERS.contains(&0x3a));
}
