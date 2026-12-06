use super::*;

fn d(word: u32) -> String {
    format_word(word, 0x8000_0000, Xlen::Rv64)
}

#[test]
fn integer_instructions_print_abi_names() {
    assert_eq!(d(0x00c5_8533), "add a0, a1, a2");
    assert_eq!(d(0xffb5_0513), "addi a0, a0, -5");
    assert_eq!(d(0x0080_a503), "lw a0, 8(ra)");
    assert_eq!(d(0x00b1_2423), "sw a1, 8(sp)");
    assert_eq!(d(0x0000_0013), "addi zero, zero, 0");
}

#[test]
fn branches_and_jumps_resolve_their_targets() {
    // beq a0, a1, +8 from 0x80000000.
    let word = 0x00b5_0463;
    assert_eq!(d(word), "beq a0, a1, 0x80000008");
    // jal ra, +0x10
    let word = 0x0100_00ef;
    assert_eq!(d(word), "jal ra, 0x80000010");
}

#[test]
fn system_instructions_name_their_csrs() {
    assert_eq!(d(0x0000_0073), "ecall");
    assert_eq!(d(0x3020_0073), "mret");
    assert_eq!(d(0x3400_2573), "csrrs a0, mscratch, zero");
    assert_eq!(d(0x3000_5073), "csrrwi zero, mstatus, 0");
}

#[test]
fn atomics_show_their_ordering_bits() {
    // amoadd.w a0, a1, (a2)
    assert_eq!(d(0x00b6_252f), "amoadd.w a0, a1, (a2)");
    // amoadd.w.aqrl
    assert_eq!(d(0x06b6_252f), "amoadd.w.aqrl a0, a1, (a2)");
    // lr.w a0, (a1)
    assert_eq!(d(0x1005_a52f), "lr.w a0, (a1)");
}

#[test]
fn floating_point_prints_its_rounding_mode_only_when_static() {
    // fadd.d fa0, fa1, fa2, dynamic rounding
    assert_eq!(d(0x02c5_f553), "fadd.d fa0, fa1, fa2");
    // the same with round-towards-zero
    assert_eq!(d(0x02c5_9553), "fadd.d fa0, fa1, fa2, rtz");
    // fsgnj.d uses funct3 as an opcode and must not print a mode
    assert_eq!(d(0x22c5_8553), "fsgnj.d fa0, fa1, fa2");
    assert_eq!(d(0xe205_9553), "fclass.d a0, fa1");
}

#[test]
fn fences_decode_their_ordering_sets() {
    // fence rw, rw
    assert_eq!(d(0x0ff0_000f), "fence iorw, iorw");
    assert_eq!(d(0x0330_000f), "fence rw, rw");
}

#[test]
fn an_unknown_encoding_is_printed_as_data() {
    assert!(d(0xffff_ffff).starts_with(".word"));
}

#[test]
fn compressed_instructions_keep_their_own_mnemonic() {
    let mut halves = [0x0505u16, 0x8082].into_iter();
    let out = disassemble_run(0x8000_0000, 2, Xlen::Rv64, |_| {
        halves.next().ok_or(Missing::Unmapped)
    });
    assert_eq!(out[0].len, 2);
    assert_eq!(out[0].text, "c.addi a0, a0, 1");
    assert_eq!(out[1].text, "c.jr zero, 0(ra)");
}

#[test]
fn a_run_carries_on_past_where_memory_stops_and_says_why() {
    let out = disassemble_run(0, 4, Xlen::Rv64, |addr| {
        if addr < 4 {
            Ok(0x0013)
        } else {
            Err(Missing::Untranslated)
        }
    });
    // Four asked for, four returned: the hole is a value, not a shorter
    // answer with no explanation.
    assert_eq!(out.len(), 4);
    assert_eq!(out[0].len, 4);
    assert_eq!(out[0].hole, None);
    for one in &out[1..] {
        assert_eq!(one.hole, Some(Missing::Untranslated));
        assert_eq!(one.len, 2, "a hole advances by the narrowest instruction");
    }
    assert_eq!(out[1].addr, 4);
    assert_eq!(out[2].addr, 6);
}

#[test]
fn the_display_form_lines_up() {
    let one = Disassembled {
        addr: 0x8000_0000,
        len: 4,
        encoding: 0x0000_0013,
        text: "addi zero, zero, 0".into(),
        hole: None,
    };
    assert_eq!(
        one.to_string(),
        "0000000080000000: 00000013  addi zero, zero, 0"
    );
}

#[test]
fn a_hole_names_the_reason_it_is_a_hole() {
    let one = Disassembled::missing(0x8000_0000, Missing::Untranslated);
    assert_eq!(
        one.to_string(),
        "0000000080000000:           ?? <not mapped>"
    );
    let one = Disassembled::missing(0x8000_0000, Missing::Unmapped);
    assert_eq!(
        one.to_string(),
        "0000000080000000:           ?? <no memory>"
    );
}

#[test]
fn every_table_row_disassembles_without_panicking() {
    // A cheap completeness check: build the canonical encoding of every
    // row and make sure the formatter has an arm for its layout.
    for insn in isa::TABLE {
        let word = insn.bits;
        let xlen = if insn.width.allows(Xlen::Rv64) {
            Xlen::Rv64
        } else {
            Xlen::Rv32
        };
        let text = format_decoded(insn.op, insn.fmt, insn.op.mnemonic(), word, 0, xlen);
        assert!(
            text.starts_with(insn.op.mnemonic()),
            "{} formatted as {text}",
            insn.op.mnemonic()
        );
    }
}
