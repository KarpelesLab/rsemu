//! The whole build's trace hooks, and [`install`] over them: the umbrella's
//! compatibility surface for `host::trace` (`docs/split/design.md` §2.3).
//!
//! Each hook lives with its core (`cpu::<x>::trace`) and is what that core's
//! `register` adds to a catalog. This list names every one this build has, in
//! the order the collector has always written them, so `install(options)`
//! keeps its signature and its output.

use crate::core::error::Result;
use crate::core::trace::cpu::TraceHook;

/// Every trace hook this build has: the same set the composed catalog's cores
/// register.
pub const TRACE_HOOKS: &[TraceHook] = &[
    #[cfg(all(feature = "cpu-x86", feature = "cpu-x86-lift", feature = "jit"))]
    crate::cpu::x86::trace::HOOK,
    #[cfg(all(feature = "cpu-arm-a64", feature = "cpu-arm-a64-lift", feature = "jit"))]
    crate::cpu::arm::trace::HOOK,
    #[cfg(all(feature = "cpu-riscv", feature = "cpu-riscv-lift", feature = "jit"))]
    crate::cpu::riscv::trace::HOOK,
    #[cfg(feature = "cpu-m68k-lift")]
    crate::cpu::m68k::trace::HOOK,
];

/// Intercept this build's processor constructors, so the `cpu` channel has
/// something to read when the run ends: [`install_hooks`](super::install_hooks)
/// with [`TRACE_HOOKS`].
///
/// Call it on the [`BuildOptions`](crate::machine::BuildOptions) *before*
/// [`crate::machine::build`]. Harmless when the build has no processor classes
/// in it at all: nothing is replaced and [`collect`](super::collect) finds
/// nothing.
///
/// # Errors
///
/// [`Error::Config`](crate::Error::Config) if something else has already
/// claimed this build's capture table under one of these class names.
pub fn install(options: &mut crate::machine::BuildOptions) -> Result<()> {
    super::install_hooks(options, TRACE_HOOKS)
}

#[cfg(test)]
mod tests;
