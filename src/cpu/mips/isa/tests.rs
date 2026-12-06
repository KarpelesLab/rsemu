use super::*;
use alloc::vec::Vec;

#[test]
fn every_row_is_reachable_through_the_index() {
    for insn in TABLE {
        let found = decode(insn.bits).expect("its own encoding must decode");
        assert_eq!(
            found.op,
            insn.op,
            "{} decoded as {}",
            insn.op.mnemonic(),
            found.op.mnemonic()
        );
    }
}

#[test]
fn an_overlapping_row_is_always_the_more_specific_one_and_comes_first() {
    // Two rows overlap when every bit both of them pin agrees, and the
    // first one wins. That is a silent bug — the second instruction never
    // happens — *unless* the earlier row is strictly more specific, which
    // is exactly how `BLTZAL` and `BGEZAL` sit inside `BLTZ` and `BGEZ`.
    // So the rule is not "no overlaps": it is "an overlap must narrow".
    for (i, a) in TABLE.iter().enumerate() {
        for b in &TABLE[i + 1..] {
            let common = a.mask & b.mask;
            if a.bits & common != b.bits & common {
                continue;
            }
            assert!(
                a.mask & b.mask == b.mask && a.mask != b.mask,
                "{} and {} overlap without the first being more specific",
                a.op.mnemonic(),
                b.op.mnemonic()
            );
        }
    }
}

#[test]
fn every_regimm_encoding_is_a_branch_and_only_two_of_them_link() {
    // All 32 `rt` values decode; the comparison comes from bit 0 and the
    // link from the whole field being 10000 or 10001. A model that pinned
    // all five bits would raise a reserved instruction on 28 of them, and
    // one that took the link from bit 4 alone would write `$31` on 16.
    for rt in 0..32u32 {
        let word = 0x0400_0000 | (rt << 16);
        let insn = decode(word).unwrap_or_else(|| panic!("rt = {rt:05b} did not decode"));
        let expected = match rt {
            0x10 => Op::Bltzal,
            0x11 => Op::Bgezal,
            _ if rt & 1 == 0 => Op::Bltz,
            _ => Op::Bgez,
        };
        assert_eq!(insn.op, expected, "rt = {rt:05b}");
    }
}

#[test]
fn every_row_pins_the_bits_its_own_encoding_sets() {
    for insn in TABLE {
        assert_eq!(
            insn.bits & !insn.mask,
            0,
            "{} sets a bit outside its own mask",
            insn.op.mnemonic()
        );
    }
}

#[test]
fn mnemonics_are_unique() {
    let mut seen: Vec<&str> = TABLE.iter().map(|i| i.op.mnemonic()).collect();
    seen.sort_unstable();
    let before = seen.len();
    seen.dedup();
    assert_eq!(before, seen.len(), "two rows share a mnemonic");
}

#[test]
fn the_all_zero_word_is_a_nop() {
    // `sll $zero, $zero, 0`. Every MIPS assembler emits this for `nop`, so
    // a table that failed to decode it would fail on the most common
    // instruction in any real program.
    let insn = decode(0).expect("the zero word decodes");
    assert_eq!(insn.op, Op::Sll);
}

#[test]
fn immediates_sign_extend_where_the_manual_says_they_do() {
    // `addiu $t0, $t1, -1`
    let word = 0x2400_0000 | (9 << 21) | (8 << 16) | 0xffff;
    assert_eq!(simm(word), 0xffff_ffff);
    assert_eq!(imm(word), 0xffff);
}

#[test]
fn a_jump_takes_its_high_bits_from_the_delay_slot() {
    // A `j` at 0x0fff_fffc has its delay slot at 0x1000_0000, so the
    // target is formed in the *next* 256 MB region.
    let word = 0x0800_0000 | 0x0000_0100;
    assert_eq!(jump_target(0x1000_0000, word), 0x1000_0400);
    assert_eq!(jump_target(0x0fff_fffc, word), 0x0000_0400);
}

#[test]
fn a_branch_displacement_is_relative_to_the_delay_slot() {
    // `beq $zero, $zero, -1` at 0x1000: the delay slot is 0x1004 and the
    // target is 0x1004 - 4 = 0x1000, the branch itself.
    let word = 0x1000_0000 | 0xffff;
    assert_eq!(branch_target(0x1004, word), 0x1000);
}

// -- the unaligned tables ----------------------------------------------

/// Model the manual's byte tables directly.
///
/// `LWL` takes the byte at the effective address into the register's most
/// significant byte and then walks **towards the most significant end of
/// the word in memory**, which is the low address on a big-endian part and
/// the high address on a little-endian one. `LWR` starts at the same byte
/// and fills the register's least significant end, walking the other way.
///
/// Written from that definition rather than from a shift, so agreeing with
/// [`lwl`] means the shift was derived correctly rather than that the same
/// mistake was made twice.
fn table_transfer(old: u32, mem: [u8; 4], addr: u32, endian: Endian, left: bool) -> u32 {
    let mut out = old.to_be_bytes(); // out[0] is the register's MSB
    let step: isize = match (left, endian.is_big()) {
        (true, true) | (false, false) => 1,
        _ => -1,
    };
    let mut reg: isize = if left { 0 } else { 3 };
    let mut at = (addr & 3) as isize;
    while (0..4).contains(&at) {
        out[reg as usize] = mem[at as usize];
        reg += if left { 1 } else { -1 };
        at += step;
    }
    u32::from_be_bytes(out)
}

/// The bytes of an aligned word as the configured byte order stores them,
/// indexed by offset within the word.
fn word_bytes(word: u32, endian: Endian) -> [u8; 4] {
    if endian.is_big() {
        word.to_be_bytes()
    } else {
        word.to_le_bytes()
    }
}

/// The inverse of [`word_bytes`].
fn bytes_word(bytes: [u8; 4], endian: Endian) -> u32 {
    if endian.is_big() {
        u32::from_be_bytes(bytes)
    } else {
        u32::from_le_bytes(bytes)
    }
}

#[test]
fn the_unaligned_loads_match_the_manuals_byte_tables() {
    let old = 0xaabb_ccdd;
    let word = 0x0123_4567;
    for endian in [Endian::Big, Endian::Little] {
        let mem = word_bytes(word, endian);
        for byte in 0..4u32 {
            let addr = 0x1000 + byte;
            assert_eq!(
                lwl(old, word, addr, endian),
                table_transfer(old, mem, addr, endian, true),
                "lwl {endian} at +{byte}"
            );
            assert_eq!(
                lwr(old, word, addr, endian),
                table_transfer(old, mem, addr, endian, false),
                "lwr {endian} at +{byte}"
            );
        }
    }
}

#[test]
fn a_store_and_the_matching_load_round_trip_the_register() {
    // The two halves of each pair describe the same set of bytes from
    // opposite ends, so storing a register through one and loading it back
    // through the same one has to be the identity — whatever was in memory
    // first, at every offset, in both byte orders.
    for endian in [Endian::Big, Endian::Little] {
        for byte in 0..4u32 {
            let addr = 0x2000 + byte;
            for value in [0x1122_3344u32, 0, u32::MAX] {
                for mem in [0x5566_7788u32, 0, u32::MAX] {
                    assert_eq!(
                        lwl(value, swl(mem, value, addr, endian), addr, endian),
                        value,
                        "swl/lwl at +{byte}, {endian}"
                    );
                    assert_eq!(
                        lwr(value, swr(mem, value, addr, endian), addr, endian),
                        value,
                        "swr/lwr at +{byte}, {endian}"
                    );
                }
            }
        }
    }
}

#[test]
fn each_half_covers_exactly_the_bytes_the_manual_gives_it() {
    // Storing all-ones into all-zeroes makes the covered byte set visible,
    // and the counts are the manual's: the left half runs from the
    // effective address to the most significant end of the word, and the
    // right half from the same address to the least significant end — so
    // the two counts always sum to five, overlapping in the byte they
    // share.
    for endian in [Endian::Big, Endian::Little] {
        for byte in 0..4u32 {
            let addr = 0x2000 + byte;
            let covered = |w: u32| w.to_be_bytes().iter().filter(|b| **b != 0).count();
            let left = covered(swl(0, u32::MAX, addr, endian));
            let right = covered(swr(0, u32::MAX, addr, endian));
            let (want_l, want_r) = if endian.is_big() {
                (4 - byte as usize, byte as usize + 1)
            } else {
                (byte as usize + 1, 4 - byte as usize)
            };
            assert_eq!(left, want_l, "swl at +{byte}, {endian}");
            assert_eq!(right, want_r, "swr at +{byte}, {endian}");
        }
    }
}

#[test]
fn the_store_pair_writes_an_unaligned_word_across_two_aligned_ones() {
    // The compiler idiom for an unaligned 32-bit store, and the mirror of
    // the load-pair test: `swl` at one end of the four bytes and `swr` at
    // the other, which between them touch exactly those four and nothing
    // else. Memory is modelled as bytes so "nothing else" is checkable.
    for endian in [Endian::Big, Endian::Little] {
        for k in 0..4u32 {
            let mut mem = [0xffu8; 8];
            let base = 0x1000 + k;
            let (left_at, right_at) = if endian.is_big() {
                (base, base + 3)
            } else {
                (base + 3, base)
            };
            let read = |mem: &[u8; 8], addr: u32| -> u32 {
                let off = ((addr & !3) - 0x1000) as usize;
                bytes_word([mem[off], mem[off + 1], mem[off + 2], mem[off + 3]], endian)
            };
            let write = |mem: &mut [u8; 8], addr: u32, w: u32| {
                let off = ((addr & !3) - 0x1000) as usize;
                mem[off..off + 4].copy_from_slice(&word_bytes(w, endian));
            };
            let value = 0x1122_3344u32;
            let w = read(&mem, left_at);
            write(&mut mem, left_at, swl(w, value, left_at, endian));
            let w = read(&mem, right_at);
            write(&mut mem, right_at, swr(w, value, right_at, endian));

            let k = k as usize;
            let got = bytes_word([mem[k], mem[k + 1], mem[k + 2], mem[k + 3]], endian);
            assert_eq!(got, value, "unaligned store at +{k}, {endian}");
            for (i, b) in mem.iter().enumerate() {
                if i < k || i > k + 3 {
                    assert_eq!(*b, 0xff, "byte {i} was written and should not have been");
                }
            }
        }
    }
}

#[test]
fn the_load_pair_reads_an_unaligned_word_out_of_two_aligned_ones() {
    // The idiom every MIPS compiler emits for an unaligned 32-bit load:
    // `lwl rt, k(base)` then `lwr rt, k+3(base)` on a big-endian part, and
    // the two addresses swapped on a little-endian one. Model eight bytes
    // of memory and check the register against the four bytes really there.
    let mem: [u8; 8] = [0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef];
    for endian in [Endian::Big, Endian::Little] {
        let w0 = bytes_word([mem[0], mem[1], mem[2], mem[3]], endian);
        let w1 = bytes_word([mem[4], mem[5], mem[6], mem[7]], endian);
        let word_at = |addr: u32| if addr < 0x1004 { w0 } else { w1 };
        for k in 0..4u32 {
            let base = 0x1000 + k;
            let (left_at, right_at) = if endian.is_big() {
                (base, base + 3)
            } else {
                (base + 3, base)
            };
            let mut rt = 0xdead_beefu32;
            rt = lwl(rt, word_at(left_at), left_at, endian);
            rt = lwr(rt, word_at(right_at), right_at, endian);
            let want = bytes_word(
                [
                    mem[k as usize],
                    mem[k as usize + 1],
                    mem[k as usize + 2],
                    mem[k as usize + 3],
                ],
                endian,
            );
            assert_eq!(rt, want, "unaligned load at +{k}, {endian}");
        }
    }
}

#[test]
fn a_transfer_at_the_word_boundary_moves_the_whole_word() {
    assert_eq!(lwl(0, 0x1234_5678, 0x100, Endian::Big), 0x1234_5678);
    assert_eq!(lwl(0, 0x1234_5678, 0x103, Endian::Little), 0x1234_5678);
    assert_eq!(lwr(0, 0x1234_5678, 0x103, Endian::Big), 0x1234_5678);
    assert_eq!(lwr(0, 0x1234_5678, 0x100, Endian::Little), 0x1234_5678);
}

#[test]
fn a_transfer_at_the_far_end_moves_exactly_one_byte() {
    // Big-endian `lwl` at +3 reads the word's low byte into the register's
    // high byte and leaves the other three alone.
    assert_eq!(
        lwl(0x0000_00ff, 0x1234_5678, 0x103, Endian::Big),
        0x7800_00ff
    );
    assert_eq!(
        lwl(0x0000_00ff, 0x1234_5678, 0x100, Endian::Little),
        0x7800_00ff
    );
    // And the store side: big-endian `swr` at +0 writes only the byte at
    // the word boundary, which is the word's high byte.
    assert_eq!(
        swr(0xaabb_ccdd, 0x1122_3344, 0x100, Endian::Big),
        0x44bb_ccdd
    );
    assert_eq!(
        swr(0xaabb_ccdd, 0x1122_3344, 0x103, Endian::Little),
        0x44bb_ccdd
    );
}

#[test]
fn register_names_round_trip() {
    for (i, name) in REG_NAMES.iter().enumerate() {
        assert_eq!(reg_by_name(name), Some(i as u32));
    }
    assert_eq!(reg_by_name("$0"), Some(0));
    assert_eq!(reg_by_name("$31"), Some(31));
    assert_eq!(reg_by_name("fp"), Some(30));
    assert_eq!(reg_by_name("$32"), None);
    assert_eq!(reg_by_name("nonsense"), None);
}

#[test]
fn a_requirement_names_the_coprocessor_that_would_be_unusable() {
    assert_eq!(Req::Base.coprocessor(), None);
    assert_eq!(Req::Cop0.coprocessor(), Some(0));
    assert_eq!(Req::Tlb.coprocessor(), Some(0));
    assert_eq!(Req::Cop2.coprocessor(), Some(2));
}
