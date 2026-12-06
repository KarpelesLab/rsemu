use super::*;

#[test]
fn the_vectors_all_point_at_the_entry_point() {
    // The reset vector is what the machine actually follows, and $FFFC is
    // inside this ROM. Get it wrong and nothing runs at all.
    for vector in [0xfa, 0xfc, 0xfe] {
        let target = u16::from(RSMON[vector]) | (u16::from(RSMON[vector + 1]) << 8);
        assert_eq!(u64::from(target), RSMON_BASE, "vector at ${vector:02x}");
    }
}

#[test]
fn the_code_stops_short_of_the_vectors() {
    // 250 bytes of code and message, then $FFFA. If the listing ever grows
    // past that it would overwrite the reset vector, which is a failure
    // mode worth naming rather than debugging.
    assert_eq!(RSMON[0xf3], 0x60, "HVBAD's RTS is the last opcode");
    assert_eq!(&RSMON[0xf4..0xfa], b"RSMON\0");
}

/// The listing decodes as one unbroken run of instructions, and reaches
/// for nothing but the four registers the machine file maps.
///
/// Uses the crate's own disassembler — generated from the same table the
/// interpreter decodes with (`CLAUDE.md`, "CPU cores") — so this is a real
/// decode rather than a scan for byte pairs that look like addresses. A
/// listing whose instruction boundaries had drifted would land somewhere
/// other than `$FFF4`, and a typo'd `$D014` would be a register nothing
/// answers and a guest that wedges on it.
#[cfg(feature = "cpu-mos6502")]
#[test]
fn every_instruction_decodes_and_only_the_pia_is_touched() {
    use crate::cpu::mos6502::disasm::disassemble_run;

    let run = disassemble_run(RSMON_BASE as u16, 256, |addr| {
        RSMON
            .get(usize::from(addr.wrapping_sub(RSMON_BASE as u16)))
            .copied()
    });

    let mut registers = alloc::vec::Vec::new();
    let mut end = RSMON_BASE as u16;
    for d in &run {
        assert!(!d.truncated, "truncated decode at ${:04x}", d.pc);
        if d.pc >= 0xfff4 {
            break;
        }
        end = d.pc.wrapping_add(u16::from(d.len));
        if d.len == 3 {
            let target = d.word();
            if (0xd000..0xe000).contains(&target) && !registers.contains(&target) {
                registers.push(target);
            }
        }
    }
    assert_eq!(end, 0xfff4, "the code does not end where MSG begins");
    registers.sort_unstable();
    assert_eq!(registers, [0xd010, 0xd011, 0xd012, 0xd013]);
}
