//! The register map the gdb stub serves for the Motorola 68000 ([`M68K`]).
//!
//! The types are [`core::debug`](crate::core::debug)'s; the maps live here,
//! beside the `save` whose chunk layout their offsets index, and this
//! family's `register` adds them to a catalog with
//! [`Catalog::add_gdb_arch`](crate::machine::Catalog::add_gdb_arch)
//! (`docs/split/design.md` §2.3). They moved here from `host::gdb::arch`,
//! which still re-exports them.

use alloc::vec::Vec;

use crate::core::debug::{Access, Arch, Computed, Feature, RegDesc, RegType, RetireCounter};

// -- Motorola 68000 ---------------------------------------------------------

/// `src/cpu/m68k/mod.rs`'s `save`: `d[0..8]` then `a[0..8]` as `u32`, the other
/// stack pointer, `pc`, then `sr` as a `u16`.
///
/// gdb's m68k core numbers `d0`-`d7`, `a0`-`a5`, `fp`, `sp`, `ps`, `pc` — so
/// `fp` is `a6` and `sp` is `a7`, and both are slices of the address-register
/// array. `a[7]` is whichever stack pointer the status register's supervisor
/// bit currently selects, with the other one beside it, so gdb's `sp` needs no
/// banking hook. `ps` does need one: gdb declares it thirty-two bits wide and
/// the core keeps sixteen.
static M68K_REGS: [RegDesc; 18] = m68k_regs();

const fn m68k_regs() -> [RegDesc; 18] {
    const D: [&str; 8] = ["d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"];
    const A: [&str; 8] = ["a0", "a1", "a2", "a3", "a4", "a5", "fp", "sp"];
    let mut out = [RegDesc::int("ps", 4, RegDesc::COMPUTED); 18];
    let mut i = 0;
    while i < 8 {
        out[i] = RegDesc::int(D[i], 4, i * 4);
        i += 1;
    }
    let mut i = 0;
    while i < 8 {
        out[8 + i] = RegDesc {
            name: A[i],
            bytes: 4,
            offset: 32 + i * 4,
            ty: if i == 7 {
                RegType::DataPtr
            } else {
                RegType::Int
            },
        };
        i += 1;
    }
    out[17] = RegDesc {
        name: "pc",
        bytes: 4,
        offset: 68,
        ty: RegType::CodePtr,
    };
    out
}

/// Where `SR` lives in the chunk: after `d`, `a`, `other_sp` and `pc`.
const M68K_SR: usize = 72;

/// `ps`, which gdb wants as a word and the core keeps as a halfword.
///
/// Not a banking hook — the chunk's `a[7]` is already the selected stack
/// pointer — but a widening one. Writing `ps` therefore changes the supervisor
/// bit **without** swapping `a[7]` and `other_sp`, because the chunk's contract
/// is "`a[7]` is the active stack pointer": a debugger that flips `S` is telling
/// the core to run in the other mode with the stack pointer it can see, which
/// is what a user typing `set $ps` means and what the core's `load` will do.
static M68K_COMPUTED: Computed = Computed {
    read: m68k_read,
    write: m68k_write,
    reach: M68K_SR + 2,
    selects: &[],
};

fn m68k_read(chunk: &[u8], index: usize, out: &mut Vec<u8>) -> Access {
    if index != 16 {
        return Access::Slice;
    }
    match chunk.get(M68K_SR..M68K_SR + 2) {
        Some(sr) => {
            out.extend_from_slice(&[sr[0], sr[1], 0, 0]);
            Access::Done
        }
        None => Access::Refused,
    }
}

fn m68k_write(chunk: &mut [u8], index: usize, data: &[u8]) -> Access {
    if index != 16 {
        return Access::Slice;
    }
    let (Some(dst), true) = (chunk.get_mut(M68K_SR..M68K_SR + 2), data.len() == 4) else {
        return Access::Refused;
    };
    dst.copy_from_slice(&data[..2]);
    Access::Done
}

/// The MC68000: `m68k-mini`'s core.
///
/// `org.gnu.gdb.m68k.core` with `<architecture>m68k</architecture>`, kept
/// exactly: gdb's m68k gdbarch wants `d0`-`d7`, `a0`-`a5`, `fp`, `sp`, `ps` and
/// `pc` in that feature, which is the eighteen above.
///
/// The floating-point file (`org.gnu.gdb.m68k.fp`) is optional and is **not**
/// published, although the core now models a 68881. Two reasons rather than
/// one: gdb declares `fp0`-`fp7` as ninety-six-bit `i387_ext`, which is the
/// *x87* image — ten little-endian bytes and two of padding — and not the
/// 68881's ninety-six-bit one, so the bytes would need transposing through a
/// computed hook; and the chunk stores each register as a sign-and-exponent
/// halfword beside its significand, which is neither layout. Publishing it
/// means writing that hook and checking it against a real gdb, and a
/// description that is subtly wrong is worse than one that is absent.
/// `M68k::regs` reaches the whole file meanwhile.
pub static M68K: Arch = Arch {
    class: &super::CLASS,
    // 3 re-read against the chunk that gained the 68030's memory management
    // registers and the coprocessor's, and 4 against the one that gained the
    // 68040's. All of them go on the *end*, after the 68010-and-later tail,
    // so every offset below is where version 2 left it — and on a 68000 the
    // chunk still stops where it always did.
    verified_version: 4,
    features: &[Feature::whole("org.gnu.gdb.m68k.core")],
    architecture: Some("m68k"),
    regs: &M68K_REGS,
    pc: 17,
    // `sr` + the two prefetch words.
    retire: Some(RetireCounter {
        offset: 78,
        bytes: 8,
    }),
    computed: Some(&M68K_COMPUTED),
};
