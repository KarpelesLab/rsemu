//! The register map the gdb stub serves for the WDC 65C816 ([`W65C816`]).
//!
//! The types are [`core::debug`](crate::core::debug)'s; the maps live here,
//! beside the `save` whose chunk layout their offsets index, and this
//! family's `register` adds them to a catalog with
//! [`Catalog::add_gdb_arch`](crate::machine::Catalog::add_gdb_arch)
//! (`docs/split/design.md` §2.3). They moved here from `host::gdb::arch`,
//! which still re-exports them.

use crate::core::debug::{Access, Arch, Computed, Feature, RegDesc, RegType, RetireCounter};

// -- WDC 65C816 -------------------------------------------------------------

/// `src/cpu/w65c816/mod.rs`'s `save`: `a x y s d pc` as `u16`s, then `pbr`,
/// `dbr` and `p` as bytes and `e` as a bool, then the cycle counter.
///
/// `pc` is presented as the 24-bit `PBR:PC` — the address a breakpoint is set
/// at — rather than as two registers a client would have to join. It is
/// assembled by [`W65C816_COMPUTED`] into a 32-bit register, because a wire
/// register is a power-of-two width and the chunk byte after `pbr` is `dbr`.
/// Verified at chunk version 1, and again at version 2, which appends the two
/// edge detectors' sampled levels after the line bytes at the very end.
static W65C816_REGS: &[RegDesc] = &[
    RegDesc::int("a", 2, 0),
    RegDesc::int("x", 2, 2),
    RegDesc::int("y", 2, 4),
    RegDesc {
        name: "sp",
        bytes: 2,
        offset: 6,
        ty: RegType::DataPtr,
    },
    RegDesc::int("d", 2, 8),
    RegDesc {
        name: "pc",
        bytes: 4,
        offset: RegDesc::COMPUTED,
        ty: RegType::CodePtr,
    },
    RegDesc::int("pbr", 1, 12),
    RegDesc::int("dbr", 1, 13),
    RegDesc::int("p", 1, 14),
    RegDesc::int("e", 1, 15),
];

/// The WDC 65C816.
///
/// No `<architecture>`: upstream GDB has no 65816 gdbarch, so stock GDB
/// refuses the description, as it does the 6502's.
pub static W65C816: Arch = Arch {
    class: &super::CLASS,
    verified_version: 2,
    features: &[Feature::whole("org.rsemu.w65c816")],
    architecture: None,
    regs: W65C816_REGS,
    pc: 5,
    retire: Some(RetireCounter {
        offset: 16,
        bytes: 8,
    }),
    computed: Some(&W65C816_COMPUTED),
};

/// `pc` as `PBR:PC`: chunk bytes 10-11 are PC and byte 12 is PBR.
static W65C816_COMPUTED: Computed = Computed {
    read: |chunk, index, out| {
        if index != 5 {
            return Access::Slice;
        }
        match chunk.get(10..13) {
            Some(b) => {
                out.extend_from_slice(&[b[0], b[1], b[2], 0]);
                Access::Done
            }
            None => Access::Refused,
        }
    },
    write: |chunk, index, data| {
        if index != 5 {
            return Access::Slice;
        }
        // A 65C816 address is 24 bits; a top byte is not one it can hold.
        if data.len() != 4 || data[3] != 0 || chunk.len() < 13 {
            return Access::Refused;
        }
        chunk[10..13].copy_from_slice(&data[..3]);
        Access::Done
    },
    reach: 24,
    selects: &[],
};

#[cfg(test)]
mod tests;
