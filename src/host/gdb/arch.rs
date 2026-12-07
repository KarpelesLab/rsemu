//! Per-CPU register maps, and the target descriptions generated from them:
//! the umbrella's view of every map this build has.
//!
//! The types are [`core::debug`](crate::core::debug)'s, and the maps live with
//! their cores (`cpu::<x>::gdb`), each registered into a
//! [`Catalog`](crate::machine::Catalog) by its core's `register`
//! (`docs/split/design.md` §2.3). The stub serves whatever slice of maps it is
//! handed — [`MachineTarget::new`](super::MachineTarget::new) takes one — so it
//! names no core.
//!
//! This module keeps the paths that existed before the maps moved: the types,
//! every map under its old name, and [`for_class`], [`for_cpu`] and [`all`]
//! over the whole build's set. It is the umbrella's, which is why it may name
//! every core; a downstream with its own catalog asks
//! [`Hooks::gdb_arches`](crate::machine::compose::Hooks::gdb_arches) instead.

pub use crate::core::debug::{Access, Arch, Computed, Feature, RegDesc, RegType, RetireCounter};

#[cfg(feature = "cpu-arm-a64")]
pub use crate::cpu::arm::gdb::A64;
#[cfg(feature = "cpu-arm-aprofile")]
pub use crate::cpu::arm::gdb::ARM;
#[cfg(feature = "cpu-arm-v7m")]
pub use crate::cpu::arm::gdb::V7M;
#[cfg(feature = "cpu-m68k")]
pub use crate::cpu::m68k::gdb::M68K;
#[cfg(feature = "cpu-mos6502")]
pub use crate::cpu::mos6502::gdb::MOS6502;
#[cfg(feature = "cpu-riscv")]
pub use crate::cpu::riscv::gdb::RISCV;
#[cfg(feature = "cpu-sm83")]
pub use crate::cpu::sm83::gdb::SM83;
#[cfg(feature = "cpu-w65c816")]
pub use crate::cpu::w65c816::gdb::W65C816;
#[cfg(feature = "cpu-x86")]
pub use crate::cpu::x86::gdb::{AMD64, I386, I8086};
#[cfg(feature = "cpu-z80")]
pub use crate::cpu::z80::gdb::Z80;

/// The register map for a device class, if this build has one.
///
/// [`core::debug::for_class`](crate::core::debug::for_class) over [`all`]:
/// `cpu.x86` answers with its narrow view, which is the safe answer for a
/// caller that knows nothing about the instance; [`for_cpu`] is what a
/// debugger with a machine in front of it should call.
#[must_use]
pub fn for_class(class: &str) -> Option<&'static Arch> {
    crate::core::debug::for_class(ALL, class)
}

/// The register map for one *instance* of a CPU class, if this build has one.
///
/// [`core::debug::for_cpu`](crate::core::debug::for_cpu) over [`all`], which
/// says why the width of the CPU's address space (`space_bits`) decides
/// between `cpu.x86`'s two views.
#[must_use]
pub fn for_cpu(class: &str, space_bits: Option<u32>) -> Option<&'static Arch> {
    crate::core::debug::for_cpu(ALL, class, space_bits)
}

/// Every register map this build knows: the same set the composed catalog's
/// cores register.
#[must_use]
pub fn all() -> &'static [&'static Arch] {
    ALL
}

/// The maps, in no particular order but one; lookup is by class name.
static ALL: &[&Arch] = &[
    #[cfg(feature = "cpu-mos6502")]
    &MOS6502,
    #[cfg(feature = "cpu-w65c816")]
    &W65C816,
    #[cfg(feature = "cpu-z80")]
    &Z80,
    #[cfg(feature = "cpu-arm-aprofile")]
    &ARM,
    #[cfg(feature = "cpu-arm-a64")]
    &A64,
    #[cfg(feature = "cpu-riscv")]
    &RISCV,
    // The narrow x86 view comes first, so `for_class` — which has no instance
    // to look at — answers with the one that is right for a real-mode guest.
    #[cfg(feature = "cpu-x86")]
    &I386,
    #[cfg(feature = "cpu-x86")]
    &AMD64,
    #[cfg(feature = "cpu-x86")]
    &I8086,
    #[cfg(feature = "cpu-sm83")]
    &SM83,
    #[cfg(feature = "cpu-arm-v7m")]
    &V7M,
    #[cfg(feature = "cpu-m68k")]
    &M68K,
];

// -- What is deliberately not here ------------------------------------------

// `cpu.mips` has no map, and it is the one core left out on purpose rather than
// for want of time.
//
// Two things are wrong with it at once. First, **gdb would reject the
// description whatever it said**: `mips_gdbarch_init` requires
// `org.gnu.gdb.mips.cpu`, `org.gnu.gdb.mips.cp0` *and* `org.gnu.gdb.mips.fpu`,
// and returns no gdbarch if any is missing — the FPU feature is not optional,
// with a comment upstream saying it should be and the backend is not ready. The
// core models no FPU, so an honest description cannot be accepted and a
// dishonest one would have gdb read thirty-four registers that are not there.
//
// Second, its **retirement counter has no fixed offset**: `save` writes the
// data and instruction caches with `write_bytes`, which is length-prefixed, and
// `cycles` comes after both. Single-stepping would fall back to comparing the
// program counter, which is wrong for a branch to itself, or need a `Computed`
// for the counter — and `RetireCounter` has no hook. Both are fixable; neither
// is fixable from a map alone, and `mips-mini` is a bring-up board rather
// than something anyone debugs a program on. `gameboy` and `stm32f407` are.

#[cfg(test)]
mod tests;
