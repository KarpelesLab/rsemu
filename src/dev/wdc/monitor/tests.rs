use super::*;

#[test]
fn the_vectors_all_point_at_the_entry_point() {
    // The reset vector is what the machine actually follows, and $FFFC is
    // the top of this socket. Get it wrong and nothing runs at all.
    for vector in [0x7ffa, 0x7ffc, 0x7ffe] {
        let target = u16::from(RSMON_IMAGE[vector]) | (u16::from(RSMON_IMAGE[vector + 1]) << 8);
        assert_eq!(u64::from(target), RSMON_BASE, "vector at ${vector:04x}");
    }
}

#[test]
fn the_image_is_the_code_then_unprogrammed_cells() {
    assert_eq!(RSMON.len(), 261);
    assert_eq!(&RSMON_IMAGE[..RSMON.len()], RSMON);
    assert_eq!(RSMON_IMAGE[RSMON.len()], 0xff, "and nothing after it");
    assert_eq!(&RSMON[255..], b"RSMON\0", "the banner ends the listing");
}

/// The listing decodes as one unbroken run of instructions, and reaches for
/// nothing in the I/O window but the four ACIA registers.
///
/// Uses the crate's own disassembler — generated from the same table the
/// interpreter decodes with (`CLAUDE.md`, "CPU cores") — so this is a real
/// decode rather than a scan for byte pairs that look like addresses. A
/// listing whose instruction boundaries had drifted would not end where the
/// message begins, and a typo'd `$5004` would be a register nothing answers
/// and a guest that wedges on it.
#[cfg(feature = "cpu-mos6502")]
#[test]
fn every_instruction_decodes_and_only_the_acia_is_touched() {
    use crate::cpu::mos6502::disasm::disassemble_run;

    let code_end = (RSMON_BASE as u16).wrapping_add(RSMON.len() as u16 - 6);
    let run = disassemble_run(RSMON_BASE as u16, RSMON.len(), |addr| {
        RSMON
            .get(usize::from(addr.wrapping_sub(RSMON_BASE as u16)))
            .copied()
    });

    let mut registers = alloc::vec::Vec::new();
    let mut end = RSMON_BASE as u16;
    for d in &run {
        assert!(!d.truncated, "truncated decode at ${:04x}", d.pc);
        if d.pc >= code_end {
            break;
        }
        end = d.pc.wrapping_add(u16::from(d.len));
        if d.len == 3 {
            let target = d.word();
            // The I/O half of the map: $4000-$7FFF.
            if (0x4000..0x8000).contains(&target) && !registers.contains(&target) {
                registers.push(target);
            }
        }
    }
    assert_eq!(end, code_end, "the code does not end where MSG begins");
    registers.sort_unstable();
    assert_eq!(registers, [0x5000, 0x5001, 0x5002, 0x5003]);
}
