//! The register map the gdb stub serves for the Zilog Z80 ([`Z80`]).
//!
//! The types are [`core::debug`](crate::core::debug)'s; the maps live here,
//! beside the `save` whose chunk layout their offsets index, and this
//! family's `register` adds them to a catalog with
//! [`Catalog::add_gdb_arch`](crate::machine::Catalog::add_gdb_arch)
//! (`docs/split/design.md` §2.3). They moved here from `host::gdb::arch`,
//! which still re-exports them.

use crate::core::debug::{Arch, Feature, RegDesc, RegType, RetireCounter};

// -- Zilog Z80 --------------------------------------------------------------

/// `src/cpu/z80/mod.rs`'s `save` writes thirteen `u16`s — `af bc de hl ix iy sp
/// pc wz af' bc' de' hl'` — then `i` and `r`. The order below is the one a Z80
/// programmer reads, which is why it is not the chunk's.
static Z80_REGS: &[RegDesc] = &[
    RegDesc::int("af", 2, 0),
    RegDesc::int("bc", 2, 2),
    RegDesc::int("de", 2, 4),
    RegDesc::int("hl", 2, 6),
    RegDesc {
        name: "sp",
        bytes: 2,
        offset: 12,
        ty: RegType::DataPtr,
    },
    RegDesc {
        name: "pc",
        bytes: 2,
        offset: 14,
        ty: RegType::CodePtr,
    },
    RegDesc::int("ix", 2, 8),
    RegDesc::int("iy", 2, 10),
    RegDesc::int("af_", 2, 18),
    RegDesc::int("bc_", 2, 20),
    RegDesc::int("de_", 2, 22),
    RegDesc::int("hl_", 2, 24),
    RegDesc::int("i", 1, 26),
    RegDesc::int("r", 1, 27),
    // The undocumented internal latch. It is architectural state on this core
    // — flag bits 3 and 5 come out of it — so a debugger that hides it is
    // hiding the thing a Z80 conformance failure is usually about.
    RegDesc::int("wz", 2, 16),
];

/// The Zilog Z80.
pub static Z80: Arch = Arch {
    class: &super::CLASS,
    // 3 appends the pending index prefix after everything else; the register
    // offsets are those of 2.
    verified_version: 3,
    features: &[Feature::whole("org.rsemu.z80")],
    architecture: None,
    regs: Z80_REGS,
    pc: 5,
    // 13 u16 + i + r + iff1 + iff2 + im + halted + ei_pending + after_ld_ir + q
    retire: Some(RetireCounter {
        offset: 35,
        bytes: 8,
    }),
    computed: None,
};
