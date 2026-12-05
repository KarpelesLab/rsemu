//! The Floating-Point Coprocessor Option — not yet.
//!
//! Until it lands, the presets leave the option out and every instruction it
//! adds raises `IllegalInstructionCause`, which is how firmware finds out.

use super::exec::{Exec, Flow, Trap, cause};
use super::isa::Insn;

/// Execute one floating-point instruction: none exist yet.
pub(super) fn execute(_: &mut Exec<'_>, _: &Insn, _: u32) -> Result<Flow, Trap> {
    Err(Trap::cause(cause::ILLEGAL))
}
