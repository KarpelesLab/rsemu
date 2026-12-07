//! The register map the gdb stub serves for the Sharp SM83 ([`SM83`]).
//!
//! The types are [`core::debug`](crate::core::debug)'s; the maps live here,
//! beside the `save` whose chunk layout their offsets index, and this
//! family's `register` adds them to a catalog with
//! [`Catalog::add_gdb_arch`](crate::machine::Catalog::add_gdb_arch)
//! (`docs/split/design.md` §2.3). They moved here from `host::gdb::arch`,
//! which still re-exports them.

use crate::core::debug::{Arch, Feature, RegDesc, RegType, RetireCounter};

// -- Sharp SM83 -------------------------------------------------------------

/// `src/cpu/sm83/mod.rs`'s `save`: `a f b c d e h l` as bytes, `sp` and `pc` as
/// `u16`s, then the cycle counter.
///
/// The eight registers are bytes and are presented as bytes, rather than as the
/// `AF`/`BC`/`DE`/`HL` pairs a Game Boy programmer reads. The chunk writes each
/// pair high half first, and the wire format is little-endian, so a two-byte
/// register at offset 0 would be `F:A` rather than `AF` — a pair would have to
/// be a [`Computed`] byte swap, and inventing state that is not in the chunk to
/// present it backwards is worse than showing the eight registers the core
/// actually has.
///
/// Re-verified at chunk version 2, which appends the request lines' levels as
/// the last byte of the chunk; every offset below is where it was.
static SM83_REGS: &[RegDesc] = &[
    RegDesc::int("a", 1, 0),
    RegDesc::int("f", 1, 1),
    RegDesc::int("b", 1, 2),
    RegDesc::int("c", 1, 3),
    RegDesc::int("d", 1, 4),
    RegDesc::int("e", 1, 5),
    RegDesc::int("h", 1, 6),
    RegDesc::int("l", 1, 7),
    RegDesc {
        name: "sp",
        bytes: 2,
        offset: 8,
        ty: RegType::DataPtr,
    },
    RegDesc {
        name: "pc",
        bytes: 2,
        offset: 10,
        ty: RegType::CodePtr,
    },
];

/// The Sharp SM83 — the Game Boy's core.
///
/// No `<architecture>`: the SM83 is not a Z80 and upstream gdb has no gdbarch
/// for it, so stock gdb refuses this description exactly as it refuses the
/// 6502's. Every other client reads the map and works, and everything that does
/// *not* go through the register file — breakpoints, single-stepping, memory
/// reads and writes, watchpoints, `monitor` — works under stock gdb too. That
/// is most of what debugging a Game Boy ROM is, which is why the map is here
/// rather than waiting for a port that is never going to land.
pub static SM83: Arch = Arch {
    class: &super::CLASS,
    verified_version: 2,
    features: &[Feature::whole("org.rsemu.sm83")],
    architecture: None,
    regs: SM83_REGS,
    pc: 9,
    retire: Some(RetireCounter {
        offset: 12,
        bytes: 8,
    }),
    computed: None,
};
