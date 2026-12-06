use super::*;
use crate::core::space::{AddressSpace, RamStore, Region};
use crate::cpu::riscv::Hart;
use crate::cpu::riscv::csr::Extensions;
use crate::ir::verify;
use alloc::sync::Arc;
use alloc::vec;

// -- assembly ---------------------------------------------------------
//
// Encoders rather than pasted hex, so a test says what it means. `isa`'s
// own tests already prove they agree with the decoder.

const fn i_type(opcode: u32, funct3: u32, rd: u32, rs1: u32, imm: i32) -> u32 {
    opcode | (rd << 7) | (funct3 << 12) | (rs1 << 15) | (((imm as u32) & 0xfff) << 20)
}
const fn r_type(opcode: u32, funct3: u32, funct7: u32, rd: u32, rs1: u32, rs2: u32) -> u32 {
    opcode | (rd << 7) | (funct3 << 12) | (rs1 << 15) | (rs2 << 20) | (funct7 << 25)
}
const fn s_type(funct3: u32, rs1: u32, rs2: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    0x23 | ((imm & 0x1f) << 7)
        | (funct3 << 12)
        | (rs1 << 15)
        | (rs2 << 20)
        | (((imm >> 5) & 0x7f) << 25)
}
const fn b_type(funct3: u32, rs1: u32, rs2: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    0x63 | (((imm >> 11) & 1) << 7)
        | (((imm >> 1) & 0xf) << 8)
        | (funct3 << 12)
        | (rs1 << 15)
        | (rs2 << 20)
        | (((imm >> 5) & 0x3f) << 25)
        | (((imm >> 12) & 1) << 31)
}
const fn j_type(rd: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    0x6f | (rd << 7)
        | (((imm >> 12) & 0xff) << 12)
        | (((imm >> 11) & 1) << 20)
        | (((imm >> 1) & 0x3ff) << 21)
        | (((imm >> 20) & 1) << 31)
}
const fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x13, 0, rd, rs1, imm)
}
const fn add(rd: u32, rs1: u32, rs2: u32) -> u32 {
    r_type(0x33, 0, 0, rd, rs1, rs2)
}
const fn sub(rd: u32, rs1: u32, rs2: u32) -> u32 {
    r_type(0x33, 0, 0x20, rd, rs1, rs2)
}
const fn sll(rd: u32, rs1: u32, rs2: u32) -> u32 {
    r_type(0x33, 1, 0, rd, rs1, rs2)
}
const fn slt(rd: u32, rs1: u32, rs2: u32) -> u32 {
    r_type(0x33, 2, 0, rd, rs1, rs2)
}
const fn addw(rd: u32, rs1: u32, rs2: u32) -> u32 {
    r_type(0x3b, 0, 0, rd, rs1, rs2)
}
const fn slli(rd: u32, rs1: u32, shamt: u32) -> u32 {
    i_type(0x13, 1, rd, rs1, shamt as i32)
}
const fn lui(rd: u32, imm: u32) -> u32 {
    0x37 | (rd << 7) | (imm & 0xffff_f000)
}
const fn auipc(rd: u32, imm: u32) -> u32 {
    0x17 | (rd << 7) | (imm & 0xffff_f000)
}
const fn lb(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x03, 0, rd, rs1, imm)
}
const fn lwu(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x03, 6, rd, rs1, imm)
}
const fn ld(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x03, 3, rd, rs1, imm)
}
const fn sd(rs1: u32, rs2: u32, imm: i32) -> u32 {
    s_type(3, rs1, rs2, imm)
}
const fn beq(rs1: u32, rs2: u32, imm: i32) -> u32 {
    b_type(0, rs1, rs2, imm)
}
const fn jalr(rd: u32, rs1: u32, imm: i32) -> u32 {
    i_type(0x67, 0, rd, rs1, imm)
}
const ECALL: u32 = 0x0000_0073;
const MUL: u32 = 0x0230_02b3; // mul x5, x0, x0

// -- harness ----------------------------------------------------------

/// Where the test programs live. Deliberately page-aligned and far from
/// `0x8000_0000`, which `lui` would sign-extend.
const BASE: u64 = 0x2000_0000;

/// A program in memory, as the lifter reads it.
struct Bytes {
    base: u64,
    words: Vec<u32>,
}

impl InsnSource for Bytes {
    fn halfword(&mut self, addr: u64) -> Option<u16> {
        let off = addr.checked_sub(self.base)?;
        let word = *self.words.get((off / 4) as usize)?;
        Some(if off % 4 == 0 {
            word as u16
        } else {
            (word >> 16) as u16
        })
    }
}

/// Lift a program at [`BASE`], asserting that the verifier accepts it.
///
/// Every test goes through here, which is how "verify accepts every block
/// this frontend produces" is asserted everywhere rather than once.
fn lift_at(cfg: &Config, base: u64, words: &[u32]) -> Lifted {
    lift_shaped(cfg, base, words, Shape::default())
}

fn lift_shaped(cfg: &Config, base: u64, words: &[u32], shape: Shape) -> Lifted {
    lift_policy(cfg, base, words, shape, Smc::default())
}

fn lift_policy(cfg: &Config, base: u64, words: &[u32], shape: Shape, smc: Smc) -> Lifted {
    let mut src = Bytes {
        base,
        words: words.to_vec(),
    };
    let lifted =
        lift(cfg, Origin::Bare, base, &mut src, MAX_INSNS, shape, smc).expect("RV64 lifts");
    verify(&lifted.block).unwrap_or_else(|e| panic!("{e}\n{}", lifted.block));
    lifted
}

fn rv64i(words: &[u32]) -> Lifted {
    lift_at(&Config::rv64i(), BASE, words)
}

/// The same program under every shape, so a test that names one shape's
/// behaviour is never quietly testing another's.
fn shaped(words: &[u32], shape: Shape) -> Lifted {
    lift_shaped(&Config::rv64i(), BASE, words, shape)
}

/// The ops in a block, as mnemonics, so a test can say what it expects.
fn ops(block: &Block) -> Vec<&'static str> {
    block.insts().iter().map(|i| i.op.name()).collect()
}

/// What the interpreter charges for the first `n` instructions of the same
/// program — the oracle for every tick assertion here.
fn interpreter_ticks(cfg: Config, words: &[u32], n: usize) -> u64 {
    let ram = Arc::new(RamStore::new(0x1_0000));
    for (w, word) in words.iter().enumerate() {
        for (k, byte) in word.to_le_bytes().iter().enumerate() {
            ram.write_u8(w as u64 * 4 + k as u64, *byte).unwrap();
        }
    }
    let space = AddressSpace::new("mem", 64);
    space.topology().map(Region::ram("ram", ram), BASE).unwrap();
    let hart = Hart::new(cfg.with_reset_vector(BASE));
    hart.attach_space(Arc::new(space));
    for _ in 0..n {
        hart.step();
    }
    hart.cycles()
}

/// The cumulative tick column at the block's exit boundary.
fn block_ticks(block: &Block) -> u64 {
    block.marks().last().expect("a block has boundaries").ticks
}

// -- end to end --------------------------------------------------------

/// A guest whose whole state is thirty-four slots and no memory.
///
/// The point of this harness is that it knows nothing about RISC-V: the
/// slot numbering is the frontend's, and the backend treats it as opaque.
#[derive(Debug, Default)]
struct Slots {
    state: alloc::collections::BTreeMap<u16, u128>,
    ticks: u64,
    boundaries: Vec<u64>,
}

impl crate::ir::IrHost for Slots {
    fn read_slot(&mut self, slot: crate::ir::RegSlot) -> u128 {
        self.state.get(&slot.0).copied().unwrap_or(0)
    }

    fn write_slot(&mut self, slot: crate::ir::RegSlot, value: u128) {
        self.state.insert(slot.0, value);
    }

    fn load(&mut self, _mem: &crate::ir::MemOp, _addr: u64) -> crate::core::space::MemResult<u64> {
        Err(crate::core::error::BusError::Unassigned)
    }

    fn store(
        &mut self,
        _mem: &crate::ir::MemOp,
        _addr: u64,
        _value: u64,
    ) -> crate::core::space::MemResult {
        Err(crate::core::error::BusError::Unassigned)
    }

    fn charge(&mut self, ticks: u64) {
        self.ticks += ticks;
    }

    fn insn_start(&mut self, mark: &InsnStart) {
        self.boundaries.push(mark.pc);
    }
}

#[test]
fn a_lifted_block_verifies_and_then_runs_on_the_portable_backend() {
    // The whole phase-5 path in one test: guest bytes in, IR out, the
    // verifier accepts it, the backend executes it, and the answer is the
    // one the guest's own semantics demand.
    let l = rv64i(&[addi(5, 0, 7), addi(6, 5, 3), ECALL]);
    assert_eq!(l.insns, 2);
    verify(&l.block).expect("a lifted block must verify");

    let mut host = Slots::default();
    let outcome = crate::ir::Interp::new()
        .run(&l.block, &mut host)
        .expect("the block executes");
    assert_eq!(outcome, crate::ir::Outcome::Exit);

    // x5 = 0 + 7, x6 = x5 + 3. Published at the exit boundary, which is
    // what makes a write a rebinding rather than a store.
    assert_eq!(host.state.get(&5), Some(&7));
    assert_eq!(host.state.get(&6), Some(&10));
    // Two instructions, two halfword fetches each: the same four ticks the
    // interpreter charges for the same two instructions.
    assert_eq!(host.ticks, 4);
    assert_eq!(
        host.ticks,
        interpreter_ticks(Config::rv64i(), &[addi(5, 0, 7), addi(6, 5, 3)], 2)
    );
}

#[test]
fn dead_code_elimination_preserves_a_lifted_block() {
    // Three pieces written independently — the frontend, the pass, and the
    // backend — meeting for the first time. A slot read whose result is
    // named live at a boundary must survive DCE, or the block stops being
    // able to reconstruct architectural state at a fault.
    let l = rv64i(&[addi(5, 0, 7), addi(6, 5, 3), ECALL]);
    let lean = crate::ir::eliminate_dead_code(&l.block);
    verify(&lean).expect("an optimised block must still verify");

    let mut before = Slots::default();
    let mut after = Slots::default();
    let out_before = crate::ir::Interp::new().run(&l.block, &mut before).unwrap();
    let out_after = crate::ir::Interp::new().run(&lean, &mut after).unwrap();

    assert_eq!(out_before, out_after);
    assert_eq!(before.state, after.state);
    assert_eq!(
        before.ticks, after.ticks,
        "DCE may not change the tick count"
    );
}

// -- the subset --------------------------------------------------------

#[test]
fn a_register_immediate_alu_op_lifts_to_a_read_a_constant_and_an_add() {
    let l = rv64i(&[addi(5, 1, 7), ECALL]);
    assert_eq!(l.insns, 1);
    assert_eq!(l.stop, Stop::Unsupported);
    assert_eq!(
        ops(&l.block),
        // The read of x1 precedes the boundary, so the boundary's live map
        // can name it; the exit boundary's constant is the resume PC.
        vec![
            "get_slot",   // x1 in
            "insn_start", //
            "charge",     // two halfword fetches
            "mov",        // the immediate
            "add",        //
            "mov",        // the exit PC
            "insn_start", // the exit boundary
            "exit_tb",
        ]
    );
    // x5 now lives in the add's result, and x1 in the read.
    let exit = l.block.marks().last().unwrap();
    let slots: Vec<u16> = exit.live.iter().map(|(s, _)| s.0).collect();
    assert_eq!(slots, vec![1, 5, PC.0]);
}

#[test]
fn register_register_and_word_forms_lift() {
    let l = rv64i(&[add(5, 1, 2), sub(6, 1, 2), addw(7, 1, 2), ECALL]);
    assert_eq!(l.insns, 3);
    let names = ops(&l.block);
    assert!(names.contains(&"add"), "{names:?}");
    assert!(names.contains(&"sub"), "{names:?}");
    // The word form truncates, operates in i32, and sign-extends back.
    assert!(names.contains(&"trunc"), "{names:?}");
    assert!(names.contains(&"ext_s"), "{names:?}");
    let word_add = l
        .block
        .insts()
        .iter()
        .find(|i| i.op == Opcode::ADD && i.ty == Type::I32)
        .expect("addw computes in i32");
    assert_eq!(l.block.type_of(word_add.dst.unwrap()), Some(Type::I32));
}

#[test]
fn a_register_shift_masks_its_amount_to_the_register_width() {
    // Volume I masks a register shift amount to xlen-1, and Opcode::SHL is
    // undefined out of range, so the guard has to be explicit.
    let l = rv64i(&[sll(5, 1, 2), ECALL]);
    let and = l
        .block
        .insts()
        .iter()
        .find(|i| i.op == Opcode::AND)
        .expect("the shift amount is masked");
    let mask = l.block.srcs(
        l.block
            .insts()
            .iter()
            .position(|i| core::ptr::eq(i, and))
            .unwrap(),
    )[1];
    let def = l
        .block
        .insts()
        .iter()
        .find(|i| i.dst == Some(mask))
        .expect("the mask is a constant");
    assert_eq!(def.imm, Some(Const::Int(63)));
}

#[test]
fn a_shift_by_an_immediate_needs_no_guard_and_an_out_of_range_one_is_rejected() {
    let l = rv64i(&[slli(5, 1, 63), ECALL]);
    assert_eq!(l.insns, 1);
    assert!(!ops(&l.block).contains(&"and"));
    // shamt 64 is not an RV64 instruction at all: the interpreter raises
    // illegal-instruction, so the block ends rather than lifting a trap.
    let bad = 0x13 | (5 << 7) | (1 << 12) | (1 << 15) | (64 << 20);
    let l = rv64i(&[bad, ECALL]);
    assert_eq!(l.insns, 0);
    assert_eq!(l.stop, Stop::Unsupported);
}

#[test]
fn set_less_than_widens_the_one_bit_result() {
    let l = rv64i(&[slt(5, 1, 2), ECALL]);
    let names = ops(&l.block);
    assert!(names.contains(&"setcond"), "{names:?}");
    assert!(names.contains(&"ext_z"), "{names:?}");
    let cmp = l
        .block
        .insts()
        .iter()
        .find(|i| i.op == Opcode::SETCOND)
        .unwrap();
    assert_eq!(cmp.cond, Some(Cond::LtS));
    assert_eq!(l.block.type_of(cmp.dst.unwrap()), Some(Type::I1));
}

#[test]
fn lui_and_auipc_fold_to_constants() {
    let l = rv64i(&[lui(5, 0x1234_5000), auipc(6, 0x1000), ECALL]);
    assert_eq!(l.insns, 2);
    // Neither reads a register, and neither computes anything: AUIPC's
    // addend is the PC, which the lifter knows.
    assert!(!ops(&l.block).contains(&"add"));
    let constants: Vec<u128> = l
        .block
        .insts()
        .iter()
        .filter(|i| i.op == Opcode::MOV)
        .filter_map(|i| i.imm.map(Const::bits))
        .collect();
    assert!(constants.contains(&0x1234_5000), "{constants:x?}");
    assert!(
        constants.contains(&u128::from(BASE + 4 + 0x1000)),
        "{constants:x?}"
    );
}

// -- x0 ----------------------------------------------------------------

#[test]
fn a_write_to_x0_folds_the_whole_computation_away() {
    let l = rv64i(&[add(0, 1, 2), ECALL]);
    assert_eq!(l.insns, 1);
    // No add, and not even the reads of x1 and x2: nothing observes them.
    assert_eq!(
        ops(&l.block),
        vec!["insn_start", "charge", "mov", "insn_start", "exit_tb"]
    );
    let exit = l.block.marks().last().unwrap();
    assert_eq!(exit.live.len(), 1, "only the PC is live");
    assert_eq!(exit.live[0].0, PC);
}

#[test]
fn a_read_of_x0_is_a_zero_constant_shared_across_the_block() {
    let l = rv64i(&[add(5, 0, 0), add(6, 0, 0), ECALL]);
    assert_eq!(l.insns, 2);
    // One zero, not four reads: x0 is hard-wired, and the number is a
    // decode constant.
    let zeros = l
        .block
        .insts()
        .iter()
        .filter(|i| i.imm == Some(Const::Int(0)))
        .count();
    assert_eq!(zeros, 1);
    // x0 never appears in a live map, because no temporary shadows it.
    for mark in l.block.marks() {
        assert!(mark.live.iter().all(|(s, _)| *s != x_slot(0)));
    }
}

// -- ticks -------------------------------------------------------------

#[test]
fn fetch_charges_match_the_interpreter() {
    let program = [addi(5, 0, 1), add(6, 5, 5), lui(7, 0x1000), ECALL];
    let l = rv64i(&program);
    assert_eq!(l.insns, 3);
    // Two accesses per uncompressed instruction: the two halfword fetches
    // `exec::fetch` makes, because either half may fault on its own page.
    assert_eq!(block_ticks(&l.block), 6);
    assert_eq!(interpreter_ticks(Config::rv64i(), &program, 3), 6);
}

#[test]
fn a_compressed_instruction_charges_one_fetch() {
    // `c.addi x5, 1` in the low halfword, then `ecall`.
    let c_addi: u16 = 0x0285;
    let mut cfg = Config::rv64gc();
    cfg.pmp_count = 0;
    let words = [u32::from(c_addi) | (u32::from(c_addi) << 16), ECALL];
    let l = lift_at(&cfg, BASE, &words);
    assert_eq!(l.insns, 2);
    // One halfword fetched, one access charged — per instruction.
    assert_eq!(block_ticks(&l.block), 2);
    assert_eq!(interpreter_ticks(cfg, &words, 2), 2);
}

#[test]
fn the_tick_column_is_cumulative_and_never_runs_backwards() {
    let l = rv64i(&[addi(5, 0, 1), addi(6, 0, 2), ECALL]);
    let ticks: Vec<u64> = l.block.marks().iter().map(|m| m.ticks).collect();
    assert_eq!(ticks, vec![0, 2, 4]);
}

#[test]
fn a_memory_op_charges_nothing_itself_whatever_the_shape() {
    // The access count is 1 when aligned and `bytes` when not, plus walk
    // reads on a TLB miss, so the LD accounts for itself and this frontend
    // emits no charge for it. What changed with traces is only *where* the
    // block ends, not what it charges.
    let program = [ld(5, 1, 8), addi(6, 0, 1)];
    for shape in [Shape::BasicBlock, Shape::Extended, Shape::Trace] {
        let l = shaped(&program, shape);
        let charges: Vec<u128> = l
            .block
            .insts()
            .iter()
            .filter(|i| i.op == Opcode::CHARGE)
            .filter_map(|i| i.imm.map(Const::bits))
            .collect();
        if shape.access_ends_block() {
            assert_eq!(l.insns, 1, "{shape:?}");
            assert_eq!(l.stop, Stop::Access);
            assert_eq!(block_ticks(&l.block), 2);
            assert_eq!(charges, vec![2]);
        } else {
            // The `addi` after the load is in the block now, and the only
            // charges are still the two fetches.
            assert_eq!(l.insns, 2, "{shape:?}");
            assert_eq!(block_ticks(&l.block), 4, "{shape:?}");
            assert_eq!(charges, vec![2, 2], "{shape:?}");
        }
    }
}

#[test]
fn a_store_ends_its_block_only_under_the_policy_that_says_so() {
    // Not about ticks: a store into the block's own page would make every
    // instruction after it a translation of bytes that no longer exist,
    // and the interpreter — which re-fetches — would see the new ones. The
    // question is *where the boundary goes*, and `Smc` is the two answers.
    let program = [sd(1, 2, 0), addi(6, 0, 1), ECALL];
    let cfg = Config::rv64i();
    for shape in [Shape::BasicBlock, Shape::Extended, Shape::Trace] {
        let ended = lift_policy(&cfg, BASE, &program, shape, Smc::EndBlock);
        assert_eq!(ended.insns, 1, "{shape:?}");
        assert_eq!(ended.stop, Stop::Access, "{shape:?}");
    }
    // Under the default the store is an ordinary instruction, and the host
    // is what notices one that landed in this block's own page. The
    // `ecall` after the `addi` is outside the lifted subset, so the block
    // still stops — three instructions later than it used to.
    let guarded = lift_policy(&cfg, BASE, &program, Shape::Trace, Smc::HostGuard);
    assert_eq!(guarded.insns, 2);
    assert_eq!(guarded.stop, Stop::Unsupported);
    assert_eq!(
        shaped(&program, Shape::Trace).insns,
        2,
        "the default is the guard"
    );
    // and nothing is emitted for it: the whole difference between the two
    // policies is where the block ends.
    assert_eq!(
        guarded
            .block
            .insts()
            .iter()
            .filter(|i| i.op == Opcode::BRCOND)
            .count(),
        0,
        "unlike x86's, this guard costs no IR"
    );
    // A basic block still stops at a store, because a basic block stops at
    // every access whatever the store policy is.
    let basic = lift_policy(&cfg, BASE, &program, Shape::BasicBlock, Smc::HostGuard);
    assert_eq!(basic.insns, 1);
    assert_eq!(basic.stop, Stop::Access);
    // A load does not end a trace, once the shape allows it.
    let l = shaped(&[ld(5, 1, 0), addi(6, 0, 1), ECALL], Shape::Trace);
    assert_eq!(l.insns, 2);
}

#[test]
fn the_static_tick_column_stays_monotonic_across_an_access() {
    // The reason an access used to end a block was this column, so this is
    // the assertion that stands in for the rule that went away: the column
    // counts the *static* charges and nothing else, so it is still exactly
    // two per uncompressed instruction with a load in the middle.
    let l = rv64i(&[addi(5, 0, 1), ld(6, 1, 0), addi(7, 0, 2), ECALL]);
    let ticks: Vec<u64> = l.block.marks().iter().map(|m| m.ticks).collect();
    assert_eq!(ticks, vec![0, 2, 4, 6]);
    assert_eq!(l.insns, 3);
}

// -- loads and stores ---------------------------------------------------

#[test]
fn loads_carry_their_width_sign_and_misalignment_policy() {
    for (word, size, sign) in [
        (lb(5, 1, 4), Width::U8, Sign::Signed),
        (lwu(5, 1, 4), Width::U32, Sign::Unsigned),
        (ld(5, 1, 4), Width::U64, Sign::Signed),
    ] {
        let l = rv64i(&[word]);
        let mem = l
            .block
            .insts()
            .iter()
            .find(|i| i.op == Opcode::LD)
            .and_then(|i| i.mem)
            .expect("a load is in the block");
        assert_eq!(mem.size, size);
        assert_eq!(mem.sign, sign);
        assert_eq!(mem.kind, AccessKind::Load);
        assert_eq!(mem.endian, Endian::Little);
        // rv64i() performs misaligned accesses, so no alignment fault.
        assert_eq!(mem.align, Align::None);
        // The bus cycle is guest-visible: DCE may not remove it.
        assert!(mem.volatile);
    }

    // A core that traps misaligned accesses says so in the descriptor.
    let mut strict = Config::rv64i();
    strict.misaligned = false;
    let l = lift_at(&strict, BASE, &[ld(5, 1, 4)]);
    let mem = l
        .block
        .insts()
        .iter()
        .find(|i| i.op == Opcode::LD)
        .and_then(|i| i.mem)
        .unwrap();
    assert_eq!(mem.align, Align::Fault);
}

#[test]
fn a_store_reads_both_registers_and_writes_none() {
    let l = rv64i(&[sd(1, 2, 16)]);
    // The program is one word long, so under the default store policy the
    // block runs off the end of it rather than stopping at the store —
    // which is what `Stop::Unreadable` means here and nothing more.
    assert_eq!(l.stop, Stop::Unreadable);
    let st = l
        .block
        .insts()
        .iter()
        .find(|i| i.op == Opcode::ST)
        .expect("a store is in the block");
    assert!(st.dst.is_none());
    assert_eq!(st.mem.unwrap().size, Width::U64);
    // x1 and x2 are read; nothing but the PC is written.
    let exit = l.block.marks().last().unwrap();
    let slots: Vec<u16> = exit.live.iter().map(|(s, _)| s.0).collect();
    assert_eq!(slots, vec![1, 2, PC.0]);
}

#[test]
fn a_load_into_x0_still_makes_its_access() {
    // The value is discarded, but the bus cycle and its tick are not.
    let l = rv64i(&[ld(0, 1, 0)]);
    assert!(ops(&l.block).contains(&"ld"));
    let exit = l.block.marks().last().unwrap();
    assert!(exit.live.iter().all(|(s, _)| *s != x_slot(0)));
}

// -- control flow -------------------------------------------------------

#[test]
fn without_merging_a_conditional_branch_selects_between_two_constant_pcs() {
    for shape in [Shape::BasicBlock, Shape::Extended] {
        let l = shaped(&[beq(1, 2, 8), addi(5, 0, 1)], shape);
        assert_eq!(l.insns, 1);
        assert_eq!(l.stop, Stop::Transfer);
        let names = ops(&l.block);
        assert!(names.contains(&"setcond"), "{names:?}");
        assert!(names.contains(&"movcond"), "{names:?}");
        // The selected value is the exit PC.
        let sel = l
            .block
            .insts()
            .iter()
            .find(|i| i.op == Opcode::MOVCOND)
            .unwrap();
        let exit = l.block.marks().last().unwrap();
        assert_eq!(exit.live.last().copied(), Some((PC, sel.dst.unwrap())));
        // The two candidates are the taken target and the fall-through.
        let constants: Vec<u128> = l
            .block
            .insts()
            .iter()
            .filter_map(|i| i.imm.map(Const::bits))
            .collect();
        assert!(constants.contains(&u128::from(BASE + 8)), "{constants:x?}");
        assert!(constants.contains(&u128::from(BASE + 4)), "{constants:x?}");
    }
}

#[test]
fn a_forward_branch_becomes_a_side_exit_and_the_trace_falls_through() {
    // `beq` over one instruction, then two more. A forward branch is an
    // `if`, so the fall-through is inlined and the taken side is the exit.
    let l = shaped(
        &[beq(1, 2, 8), addi(5, 0, 1), addi(6, 0, 2), ECALL],
        Shape::Trace,
    );
    assert_eq!(l.insns, 3, "the branch and both instructions after it");
    let names = ops(&l.block);
    assert!(names.contains(&"brcond"), "{names:?}");
    assert!(
        !names.contains(&"movcond"),
        "no pc select is needed: {names:?}"
    );

    // Two exit boundaries: the side exit at the taken target, and the
    // block's own at the `ecall`.
    let exits: Vec<u64> = l
        .block
        .marks()
        .iter()
        .filter(|m| m.pc == m.next_pc)
        .map(|m| m.pc)
        .collect();
    assert_eq!(exits, vec![BASE + 8, BASE + 12], "{}", l.block);
    // The branch is inverted, so it skips the exit sequence rather than
    // entering it.
    let brcond = l
        .block
        .insts()
        .iter()
        .find(|i| i.op == Opcode::BRCOND)
        .expect("a side exit branches");
    assert_eq!(brcond.cond, Some(Cond::Eq.invert()));
    // Every side exit ends in a terminator of its own.
    assert_eq!(
        l.block
            .insts()
            .iter()
            .filter(|i| i.op == Opcode::EXIT_TB)
            .count(),
        2
    );
}

#[test]
fn a_backward_branch_unrolls_the_loop_it_closes() {
    // A back edge is predicted taken, so the *taken* side is the trace and
    // the fall-through becomes the side exit. Two instructions round the
    // loop and a sixty-four instruction limit is thirty-two iterations.
    let l = shaped(&[addi(5, 5, 1), beq(0, 0, -4)], Shape::Trace);
    assert_eq!(l.insns, MAX_INSNS);
    assert_eq!(l.stop, Stop::Limit);
    // Every side exit leaves for the fall-through, which is the
    // instruction after the branch.
    let exits: Vec<u64> = l
        .block
        .marks()
        .iter()
        .filter(|m| m.pc == m.next_pc)
        .map(|m| m.pc)
        .collect();
    assert_eq!(exits.len(), 33, "one per iteration, plus the block's own");
    assert!(exits[..32].iter().all(|pc| *pc == BASE + 8), "{exits:x?}");
}

#[test]
fn a_backward_branch_off_the_entry_page_is_a_side_exit_rather_than_a_trace() {
    // No instruction outside the entry page may be lifted, so a back edge
    // that leaves it cannot be the inlined side — the fall-through is.
    let base = BASE + 0x1000;
    let l = lift_shaped(
        &Config::rv64i(),
        base,
        &[beq(0, 0, -0x100), addi(5, 0, 1), ECALL],
        Shape::Trace,
    );
    assert_eq!(l.insns, 2, "the branch and the fall-through");
    let exits: Vec<u64> = l
        .block
        .marks()
        .iter()
        .filter(|m| m.pc == m.next_pc)
        .map(|m| m.pc)
        .collect();
    assert_eq!(exits, vec![base - 0x100, base + 8]);
}

#[test]
fn without_merging_jal_links_a_constant_and_exits_at_a_known_pc() {
    for shape in [Shape::BasicBlock, Shape::Extended] {
        let l = shaped(&[j_type(1, 8), addi(5, 0, 1)], shape);
        assert_eq!(l.stop, Stop::Transfer);
        let exit = l.block.marks().last().unwrap();
        // The exit boundary names the target, because JAL's is a constant.
        assert_eq!(exit.pc, BASE + 8);
        // x1 holds the return address.
        assert!(exit.live.iter().any(|(s, _)| *s == x_slot(1)));
    }
}

#[test]
fn a_trace_walks_straight_through_a_direct_jump() {
    // `jal` over one instruction, into two more. The skipped instruction
    // is not in the block at all, and the jump costs nothing but its fetch.
    let l = shaped(
        &[j_type(1, 8), addi(5, 0, 1), addi(6, 0, 2), ECALL],
        Shape::Trace,
    );
    assert_eq!(l.insns, 2, "the jump and the instruction it jumped to");
    let pcs: Vec<u64> = l.block.marks().iter().map(|m| m.pc).collect();
    assert_eq!(pcs, vec![BASE, BASE + 8, BASE + 12]);
    assert_eq!(
        l.block.marks()[2].ticks,
        4,
        "two fetches each, nothing else"
    );
    // x1 still holds the return address the jump linked.
    let exit = l.block.marks().last().unwrap();
    assert!(exit.live.iter().any(|(s, _)| *s == x_slot(1)));
}

#[test]
fn a_slot_a_boundary_shadows_stays_shadowed_at_every_later_boundary() {
    // `InsnStart::live`'s invariant, asserted for this frontend. Lazy
    // publication means a slot dropped from the mapping mid-block silently
    // reverts to whatever the host last held, and nothing would fail —
    // until a fault, on one path, in one program.
    //
    // A trace with a merged jump, a merged backward branch and a load, so
    // the mapping is built up across every kind of merged boundary.
    let l = shaped(
        &[
            addi(5, 0, 1), // 0x00
            addi(6, 5, 2), // 0x04
            ld(7, 1, 0),   // 0x08
            beq(0, 0, -8), // 0x0c  back edge, taken side inlined
        ],
        Shape::Trace,
    );
    let mut seen: Vec<u16> = Vec::new();
    let insts = l.block.insts();
    for (i, inst) in insts.iter().enumerate() {
        if inst.op != Opcode::INSN_START {
            continue;
        }
        let mark = &l.block.marks()[inst.aux as usize];
        let here: Vec<u16> = mark.live.iter().map(|(s, _)| s.0).collect();
        for slot in &seen {
            assert!(
                here.contains(slot),
                "boundary {i} at {:#x} dropped slot {slot}, whose host copy is stale:\n{}",
                mark.pc,
                l.block
            );
        }
        // An exit boundary — one followed straight by a terminator — may
        // name more, because nothing on that path follows it. Its extras
        // are therefore not required of the boundaries after it.
        let is_exit = insts.get(i + 1).is_some_and(|next| next.op.is_terminator());
        if !is_exit {
            for slot in here {
                if !seen.contains(&slot) {
                    seen.push(slot);
                }
            }
        }
    }
    assert!(seen.len() >= 3, "the trace bound x5, x6 and x7: {seen:?}");
}

#[test]
fn a_register_computed_before_a_merged_jump_is_still_in_a_temporary_after_it() {
    // `ROADMAP.md` §9's mechanism 4, second half: *keep guest registers in
    // host registers across block boundaries within a trace*. `x5` is
    // written before the jump and read after it, and the read must reuse
    // the temporary rather than emit a `get_slot`.
    let l = shaped(
        &[
            addi(5, 0, 7),
            j_type(0, 8),
            addi(9, 0, 1),
            addi(6, 5, 1),
            ECALL,
        ],
        Shape::Trace,
    );
    assert_eq!(l.insns, 3);
    let reads: Vec<u32> = l
        .block
        .insts()
        .iter()
        .filter(|i| i.op == Opcode::GET_SLOT)
        .map(|i| i.aux)
        .collect();
    assert!(
        !reads.contains(&5),
        "x5 went out to a slot and came back: {}",
        l.block
    );
}

#[test]
fn jal_with_no_link_register_emits_no_link() {
    for shape in [Shape::BasicBlock, Shape::Extended] {
        let l = shaped(&[j_type(0, 8)], shape);
        let exit = l.block.marks().last().unwrap();
        assert_eq!(exit.live.len(), 1, "only the PC");
    }
}

#[test]
fn jalr_clears_the_low_bit_and_needs_a_core_with_c() {
    // Without C the misalignment check is a run-time test this IR cannot
    // express, so JALR is out of the subset.
    let l = rv64i(&[jalr(1, 2, 4)]);
    assert_eq!(l.insns, 0);
    assert_eq!(l.stop, Stop::Unsupported);

    let mut cfg = Config::rv64gc();
    cfg.pmp_count = 0;
    let l = lift_at(&cfg, BASE, &[jalr(1, 2, 4)]);
    assert_eq!(l.insns, 1);
    assert_eq!(l.stop, Stop::Transfer);
    let masks: Vec<u128> = l
        .block
        .insts()
        .iter()
        .filter_map(|i| i.imm.map(Const::bits))
        .collect();
    assert!(masks.contains(&u128::from(!1u64)), "{masks:x?}");
}

#[test]
fn a_branch_to_a_misaligned_target_is_out_of_the_subset_without_c() {
    // imm 2 is a legal B-type immediate and a four-byte-misaligned target,
    // so a taken branch would raise instruction-address-misaligned.
    let l = rv64i(&[beq(1, 2, 2)]);
    assert_eq!(l.insns, 0);
    assert_eq!(l.stop, Stop::Unsupported);
}

// -- where blocks end ---------------------------------------------------

#[test]
fn a_block_ends_cleanly_at_an_unsupported_opcode() {
    for unsupported in [ECALL, MUL] {
        let l = rv64i(&[addi(5, 0, 1), unsupported, addi(6, 0, 2)]);
        assert_eq!(l.insns, 1);
        assert_eq!(l.stop, Stop::Unsupported);
        // The exit PC is the unsupported instruction's address, so the
        // interpreter picks up exactly where the block gave up.
        let exit = l.block.marks().last().unwrap();
        assert_eq!(exit.pc, BASE + 4);
        assert_eq!(l.block.insts().last().unwrap().op, Opcode::EXIT_TB);
    }
}

#[test]
fn a_block_whose_very_first_instruction_is_unsupported_is_still_well_formed() {
    let l = rv64i(&[ECALL]);
    assert_eq!(l.insns, 0);
    assert_eq!(ops(&l.block), vec!["mov", "insn_start", "exit_tb"]);
    assert_eq!(l.block.marks()[0].pc, BASE);
    assert_eq!(block_ticks(&l.block), 0);
}

#[test]
fn a_block_never_leaves_the_page_it_started_on() {
    // Start two instructions before the page end; the third would cross.
    let base = BASE + 0x1000 - 8;
    let l = lift_at(
        &Config::rv64i(),
        base,
        &[addi(5, 0, 1), addi(6, 0, 2), addi(7, 0, 3)],
    );
    assert_eq!(l.insns, 2);
    assert_eq!(l.stop, Stop::Page);
    assert_eq!(l.block.marks().last().unwrap().pc, base + 8);
}

#[test]
fn the_instruction_limit_ends_a_block() {
    let mut src = Bytes {
        base: BASE,
        words: vec![addi(5, 0, 1); 8],
    };
    let l = lift(
        &Config::rv64i(),
        Origin::Bare,
        BASE,
        &mut src,
        3,
        Shape::default(),
        Smc::default(),
    )
    .expect("RV64 lifts");
    verify(&l.block).expect("a limited block still verifies");
    assert_eq!(l.insns, 3);
    assert_eq!(l.stop, Stop::Limit);
}

#[test]
fn unreadable_bytes_end_a_block_rather_than_inventing_an_encoding() {
    let l = rv64i(&[addi(5, 0, 1)]);
    assert_eq!(l.insns, 1);
    assert_eq!(l.stop, Stop::Unreadable);
}

#[test]
fn rv32_is_refused_rather_than_mis_widened() {
    let mut src = Bytes {
        base: BASE,
        words: vec![addi(5, 0, 1)],
    };
    let err = lift(
        &Config::rv32gc(),
        Origin::Bare,
        BASE,
        &mut src,
        MAX_INSNS,
        Shape::default(),
        Smc::default(),
    )
    .expect_err("RV32 is not lifted yet");
    assert!(matches!(err, Error::Unimplemented(_)), "{err}");
}

// -- the block as a whole ----------------------------------------------

// -- paging ------------------------------------------------------------

/// A hart's CSRs, set up so that translation is on in supervisor mode.
fn paged_csrs() -> Csrs {
    let mut csrs = Csrs::new(Xlen::Rv64, Extensions::GC, 0, 0);
    csrs.priv_mode = Priv::Supervisor;
    // Sv39, root table at physical page 1.
    csrs.satp = (8u64 << 60) | 1;
    csrs
}

#[test]
fn the_origin_agrees_with_the_mmu_about_whether_a_lift_is_virtual() {
    // Machine mode is never translated, whatever `satp` says (Volume II),
    // so a lift there is a bare one even with Sv39 programmed.
    let mut csrs = paged_csrs();
    csrs.priv_mode = Priv::Machine;
    assert_eq!(Origin::of(&csrs, Priv::Machine), Origin::Bare);

    let csrs = paged_csrs();
    assert_eq!(
        Origin::of(&csrs, Priv::Supervisor),
        Origin::Paged {
            generation: csrs.translation_gen
        }
    );

    // And with `satp` bare it is bare again, in every mode.
    let mut off = paged_csrs();
    off.satp = 0;
    assert_eq!(Origin::of(&off, Priv::Supervisor), Origin::Bare);
    assert_eq!(Origin::of(&off, Priv::User), Origin::Bare);
}

#[test]
fn a_virtual_lift_and_a_physical_lift_of_the_same_address_are_different_blocks() {
    // The classic translation-cache bug in its simplest form: the same
    // number means two different things, and a key that cannot tell them
    // apart hands a physical translation to a paged guest.
    let bare = rv64i(&[addi(5, 0, 1)]).block.key;
    let mut src = Bytes {
        base: BASE,
        words: vec![addi(5, 0, 1)],
    };
    let paged = lift(
        &Config::rv64i(),
        Origin::Paged { generation: 7 },
        BASE,
        &mut src,
        MAX_INSNS,
        Shape::default(),
        Smc::default(),
    )
    .expect("RV64 lifts")
    .block
    .key;
    assert_ne!(bare, paged);
}

#[test]
fn changing_the_mapping_invalidates_a_block_lifted_under_the_old_one() {
    // A guest may replace a page table without any address changing, and
    // then `SFENCE.VMA`. `translation_gen` is the counter that fences
    // bumps and the TLB is tagged by; the block key carries it for exactly
    // the same reason, so a cache cannot return the stale translation.
    let mut csrs = paged_csrs();
    let before = Origin::of(&csrs, Priv::Supervisor);
    csrs.bump_translation();
    let after = Origin::of(&csrs, Priv::Supervisor);
    assert_ne!(before, after);

    let words = [addi(5, 0, 1)];
    let key_of = |origin| {
        let mut src = Bytes {
            base: BASE,
            words: words.to_vec(),
        };
        lift(
            &Config::rv64i(),
            origin,
            BASE,
            &mut src,
            MAX_INSNS,
            Shape::default(),
            Smc::default(),
        )
        .expect("RV64 lifts")
        .block
        .key
    };
    assert_ne!(key_of(before), key_of(after));
}

#[test]
fn the_block_bound_is_the_mmus_smallest_page() {
    // `a_block_never_leaves_the_page_it_started_on` is only sound because
    // this holds: a block confined to one 4 KiB page is confined to one
    // PTE's permissions under Sv32 and Sv39 alike, superpages included.
    assert_eq!(PAGE_MASK + 1, crate::cpu::riscv::mmu::PAGE_SIZE);
    assert_eq!(crate::cpu::riscv::mmu::PAGE_BITS, 12);
}

#[test]
fn the_cache_key_separates_configurations_that_lift_differently() {
    let plain = rv64i(&[addi(5, 0, 1)]).block.key;
    let mut with_c = Config::rv64i();
    with_c.ext = Extensions {
        c: true,
        ..Extensions::I
    };
    let compressed = lift_at(&with_c, BASE, &[addi(5, 0, 1)]).block.key;
    assert_ne!(plain, compressed);

    let mut strict = Config::rv64i();
    strict.misaligned = false;
    assert_ne!(plain, lift_at(&strict, BASE, &[addi(5, 0, 1)]).block.key);
}

#[test]
fn every_boundary_names_only_temporaries_that_already_exist() {
    // The verifier checks this, and lift_at asserts the verifier; this
    // says why it matters — a fault at a boundary materializes exactly
    // these temporaries into architectural state.
    let l = rv64i(&[addi(5, 1, 1), add(6, 5, 2), sd(6, 5, 0)]);
    assert_eq!(l.insns, 3);
    for mark in l.block.marks() {
        for (_, t) in &mark.live {
            assert!(t.index() < l.block.temp_count());
        }
    }
    // The reservation is numbered but never bound: a store breaks it at
    // run time, inside the ST, exactly as `exec::store` does.
    for mark in l.block.marks() {
        assert!(mark.live.iter().all(|(s, _)| *s != RESERVATION));
    }
}

#[test]
fn a_longer_straight_line_block_matches_the_interpreter_tick_for_tick() {
    let program = [
        lui(5, 0x1000),
        addi(5, 5, 0x20),
        slli(6, 5, 3),
        slt(7, 5, 6),
        addw(8, 5, 6),
        sub(9, 6, 5),
        ECALL,
    ];
    let l = rv64i(&program);
    assert_eq!(l.insns, 6);
    assert_eq!(block_ticks(&l.block), 12);
    assert_eq!(interpreter_ticks(Config::rv64i(), &program, 6), 12);
}
