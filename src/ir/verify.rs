//! The IR verifier.
//!
//! Runs between a frontend and a backend, and rejects a malformed block before
//! anything lowers it. That ordering is the point: a miscompile found in
//! generated host code costs a day, and the same defect found here names the
//! instruction.
//!
//! The rules it enforces are the ones the rest of the design depends on — SSA,
//! type agreement, and the two invariants that make precise exceptions and
//! exact tick accounting possible at all (see the module docs).

use crate::core::error::{Error, Result};
use crate::ir::block::Block;
use crate::ir::op::Opcode;
use crate::ir::types::{Temp, Type};
use alloc::format;
use alloc::vec;

/// Check a block, or say what is wrong with it.
///
/// # Errors
///
/// [`Error::Ir`] naming the offending instruction by index.
pub fn verify(block: &Block) -> Result<()> {
    let mut defined = vec![false; block.temp_count()];
    let mut seen_insn_start = false;
    let insts = block.insts();

    for (i, inst) in insts.iter().enumerate() {
        let at = |what: &str| Error::Ir(format!("instruction {i} ({}): {what}", inst.op));

        // Every operand must already have been assigned. Straight-line SSA, so
        // "dominates" is simply "earlier".
        for src in block.srcs(i) {
            match defined.get(src.index()) {
                Some(true) => {}
                Some(false) => {
                    return Err(at(&format!("{src} is used before it is assigned")));
                }
                None => return Err(at(&format!("{src} was never allocated in this block"))),
            }
        }

        // Assigned exactly once.
        for dst in [inst.dst, inst.dst2].into_iter().flatten() {
            let slot = defined
                .get_mut(dst.index())
                .ok_or_else(|| at(&format!("{dst} was never allocated in this block")))?;
            if *slot {
                return Err(at(&format!("{dst} is assigned twice; the IR is SSA")));
            }
            *slot = true;
        }

        // A branch is forward, and lands inside the block.
        //
        // Both halves are load-bearing rather than tidiness. `pass`'s liveness
        // is one backward walk, which computes the true live set only because
        // the sole control flow inside a block is a jump *ahead*; a backward
        // one would need a fixpoint and would silently get a wrong answer
        // instead of an error. And a target past the end is a block that runs
        // off into nothing — [`Interp`](crate::ir::Interp) reports it, but a
        // host backend would have emitted a jump to a label it never placed.
        if inst.op == Opcode::BRCOND {
            let target = inst.aux as usize;
            if target <= i {
                return Err(at(
                    "a brcond must branch forward; a loop inside a block needs a fixpoint                      liveness this IR does not have",
                ));
            }
            if target >= insts.len() {
                return Err(at("the branch target is outside the block"));
            }
        }

        // Only the memory ops carry an access descriptor, and they must.
        let is_mem = matches!(inst.op, Opcode::LD | Opcode::ST);
        if is_mem && inst.mem.is_none() {
            return Err(at("a memory op needs a MemOp descriptor"));
        }
        if !is_mem && inst.mem.is_some() {
            return Err(at("only a memory op may carry a MemOp descriptor"));
        }

        match inst.op {
            // A boundary marker must point at a real record, and ticks may
            // never run backwards: they are counted from block entry and are
            // what a mid-block fault reconstructs the cycle counter from.
            Opcode::INSN_START => {
                let mark = block
                    .marks()
                    .get(inst.aux as usize)
                    .ok_or_else(|| at("the boundary marker points at no record"))?;
                if let Some(prev) = block.marks().get(inst.aux.wrapping_sub(1) as usize)
                    && inst.aux > 0
                    && mark.ticks < prev.ticks
                {
                    return Err(at("retired ticks went backwards across a boundary"));
                }
                for (_, temp) in &mark.live {
                    if !defined.get(temp.index()).copied().unwrap_or(false) {
                        return Err(at(&format!(
                            "{temp} is named live at a boundary but is not assigned yet"
                        )));
                    }
                }
                seen_insn_start = true;
            }
            // A charge outside a guest instruction is a tick nothing can
            // attribute, and the tick count is a hashed output.
            Opcode::CHARGE => {
                if !seen_insn_start {
                    return Err(at("a charge before the first guest instruction boundary"));
                }
                if inst.imm.is_none() {
                    return Err(at("a charge needs a tick count"));
                }
            }
            // A slot read takes its slot from `aux` and nothing else: an
            // operand would mean the slot were computed, and a slot is a
            // decode constant on every frontend.
            Opcode::GET_SLOT => {
                if inst.dst.is_none() {
                    return Err(at("a slot read must produce a value"));
                }
                if !block.srcs(i).is_empty() {
                    return Err(at("a slot read takes its slot from aux, not an operand"));
                }
            }
            // The condition ops produce one bit, whatever they compared.
            Opcode::SETCOND => {
                if inst.cond.is_none() {
                    return Err(at("a comparison needs a condition"));
                }
                expect_type(block, inst.dst, Type::I1).map_err(|e| at(&e))?;
            }
            // The width-sensitive ops: their value operands are the
            // instruction's own type, or the answer is not defined.
            //
            // The IR does **not** require an instruction's type to match its
            // operands' in general, and most of the time that is harmless —
            // `add.i32` over an `i64` operand computes at 64 bits and masks to
            // 32, which is the same answer. For these ops it is not the same
            // answer, because the width *is* an operand: a rotate wraps at it,
            // a bit count counts within it, a `bswap` lane divides it, a
            // widening multiply's high half starts at it.
            //
            // [`Interp`](crate::ir::Interp) computes at the operand's width and
            // masks at the instruction's, which for `clz.i32` over an `i64`
            // reaches `a.leading_zeros() - (128 - 32)` and **underflows** — a
            // debug-build panic on a block this verifier used to accept. The
            // interpreter now saturates rather than panicking, and this is the
            // rule that means it never has to: the shape is rejected here, one
            // level above, where the error can name the instruction.
            //
            // `jit::x86`'s `Compiler::src_typed` refuses exactly this list and
            // says the same thing, and neither frontend in the tree emits one.
            Opcode::CLZ
            | Opcode::CTZ
            | Opcode::POPCOUNT
            | Opcode::BSWAP
            | Opcode::ROTL
            | Opcode::ROTR
            | Opcode::MULU2
            | Opcode::MULS2 => {
                // The rotates take their amount from a second operand, which
                // is a count rather than a value and is reduced modulo the
                // width whatever its type. Only the value operands are checked.
                let values = if matches!(inst.op, Opcode::MULU2 | Opcode::MULS2) {
                    2
                } else {
                    1
                };
                for k in 0..values {
                    let src = block.srcs(i).get(k).copied();
                    if src.is_some() {
                        expect_type(block, src, inst.ty).map_err(|e| at(&e))?;
                    }
                }
            }
            // Carry in and carry out are one bit each.
            Opcode::ADDC | Opcode::SUBB | Opcode::ROTLC | Opcode::ROTRC => {
                let srcs = block.srcs(i);
                let carry_in = srcs
                    .last()
                    .copied()
                    .ok_or_else(|| at("a carry op needs a carry in"))?;
                expect_type(block, Some(carry_in), Type::I1).map_err(|e| at(&e))?;
                if inst.dst2.is_none() {
                    return Err(at("a carry op must produce its carry out"));
                }
                expect_type(block, inst.dst2, Type::I1).map_err(|e| at(&e))?;
            }
            _ => {}
        }
    }

    match insts.last() {
        Some(last) if last.op.is_terminator() => Ok(()),
        Some(_) => Err(Error::Ir(format!(
            "block {:#x} does not end in a terminator",
            block.entry_pc
        ))),
        None => Err(Error::Ir(format!("block {:#x} is empty", block.entry_pc))),
    }
}

fn expect_type(
    block: &Block,
    temp: Option<Temp>,
    want: Type,
) -> core::result::Result<(), alloc::string::String> {
    let Some(temp) = temp else {
        return Err(format!("expected a {want} operand and there is none"));
    };
    match block.type_of(temp) {
        Some(got) if got == want => Ok(()),
        Some(got) => Err(format!("{temp} is {got} where {want} is required")),
        None => Err(format!("{temp} was never allocated in this block")),
    }
}

#[cfg(test)]
mod tests;
