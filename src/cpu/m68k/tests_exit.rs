//! The level-3 seam (`core::exec`): which exceptions leave the core, as what,
//! and where the core is left.
//!
//! Every program here is assembled by hand from the encodings in the M68000
//! Family Programmer's Reference Manual (M68000PM) Section 4, and each word
//! is spelled out beside its mnemonic. The 680x0 is big-endian, so a word is
//! written high byte first — `Board::poke_word` does that.

use super::tests_68010::Board;
use super::{Coprocessor, Model, Reg, flags, vector};
use crate::core::exec::{Access, ExitMask, ExitReason, ExitingCore};
use crate::core::sched::Budget;

/// `MOVEQ #n,Dd` — `0111 ddd0 nnnnnnnn`.
const fn moveq(n: u8, d: u16) -> u16 {
    0x7000 | (d << 9) | n as u16
}
/// `TRAP #n` — `0100 1110 0100 nnnn`.
const fn trap(n: u16) -> u16 {
    0x4e40 | n
}
/// `ILLEGAL`.
const ILLEGAL: u16 = 0x4afc;
/// `NOP`.
const NOP: u16 = 0x4e71;

/// A board whose core is in user state at `$400` with `USP` = `$8000`,
/// `words` loaded there, and `mask` armed.
fn user(model: Model, words: &[u16], mask: ExitMask) -> Board {
    let board = Board::new(model);
    board.load(0x400, words);
    board.cpu.set_exit_mask(mask);
    board.cpu.enter_user(0x400, 0x8000);
    board
}

/// Run until something exits, with a budget no test program comes near.
fn exit_of(board: &Board) -> crate::core::exec::Exit {
    board
        .cpu
        .run_to_exit(Budget::of(100_000))
        .exit
        .expect("the program exits")
}

#[test]
fn enter_user_leaves_the_core_in_user_state() {
    let board = user(Model::M68020, &[NOP], ExitMask::USER);
    let regs = board.cpu.regs();
    assert_eq!(regs.sr, 0, "user state, interrupt mask 0, flags clear");
    assert_eq!(regs.usp, 0x8000);
    assert_eq!(regs.a[7], 0x8000, "A7 is USP in user state");
    assert_eq!(regs.pc, 0x400);
    assert_eq!(regs.prefetch, [NOP, 0], "the queue is filled from the pc");
    assert_eq!(board.cpu.sp(), 0x8000);
    assert_eq!(ExitingCore::pc(&*board.cpu), 0x400);
    assert!(!board.cpu.is_halted());
    assert!(!board.cpu.reset_pending(), "no reset sequence is owed");
}

#[test]
fn enter_user_resets_the_floating_point_unit() {
    let board = Board::with_fpu(Model::M68020, Coprocessor::M68881);
    board.cpu.set_reg(Reg::Fpcr, 0x30);
    board.cpu.enter_user(0x400, 0x8000);
    let regs = board.cpu.regs();
    assert_eq!(regs.fpcr, 0);
    assert_eq!(regs.fpsr, 0);
}

#[test]
fn trap_0_exits_as_a_syscall_and_resumes_past_it() {
    let board = user(
        Model::M68020,
        &[moveq(4, 0), trap(0), moveq(5, 1), ILLEGAL],
        ExitMask::USER,
    );
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::SYSCALL);
    assert_eq!(exit.pc, 0x402, "the TRAP's own address");
    assert_eq!(exit.len, 2);
    assert_eq!(exit.detail, 32, "vector 32 + 0");
    assert_eq!(exit.access, Access::None);
    assert_eq!(exit.resume_pc(), 0x404);
    assert_eq!(ExitingCore::pc(&*board.cpu), 0x404, "past the TRAP");
    let regs = board.cpu.regs();
    assert_eq!(regs.d[0], 4);
    assert_eq!(regs.prefetch, [moveq(5, 1), ILLEGAL], "the queue is valid");
    assert_eq!(regs.sr & flags::S, 0, "no exception was taken");
    assert_eq!(regs.a[7], 0x8000, "nothing was pushed");
    // Resuming runs on from the next instruction.
    let exit = exit_of(&board);
    assert_eq!(board.cpu.regs().d[1], 5);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.pc, 0x406);
}

#[test]
fn every_trap_vector_is_a_syscall_with_its_vector_in_the_detail() {
    for n in 0..16 {
        let board = user(Model::M68020, &[trap(n)], ExitMask::USER);
        let exit = exit_of(&board);
        assert_eq!(exit.reason, ExitReason::SYSCALL);
        assert_eq!(exit.detail, 32 + u64::from(n));
    }
}

#[test]
fn trap_exits_on_a_68000_too() {
    let board = user(Model::M68000, &[trap(0), moveq(1, 2)], ExitMask::USER);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::SYSCALL);
    assert_eq!(exit.pc, 0x400);
    assert_eq!(ExitingCore::pc(&*board.cpu), 0x402);
    assert_eq!(board.cpu.regs().prefetch[0], moveq(1, 2));
}

#[test]
fn with_the_mask_clear_a_trap_vectors_through_the_guest_table() {
    for mask in [ExitMask::NONE, ExitMask::NONE.with(ExitReason::BREAKPOINT)] {
        let board = Board::new(Model::M68020);
        board.boot(&[trap(0)]);
        board.handler(0, vector::TRAP_BASE, 0x600);
        board.cpu.set_exit_mask(mask);
        let run = board.cpu.run_to_exit(Budget::of(1));
        assert_eq!(run.exit, None);
        let regs = board.cpu.regs();
        assert_eq!(regs.pc, 0x600, "into the handler");
        assert_ne!(regs.sr & flags::S, 0);
        assert_eq!(board.cpu.last_exception(), Some(vector::TRAP_BASE));
    }
}

#[test]
fn bkpt_exits_as_a_breakpoint_on_the_instruction() {
    // BKPT #3 — `0100 1000 0100 1vvv`.
    let mask = ExitMask::USER.with(ExitReason::BREAKPOINT);
    let board = user(Model::M68020, &[NOP, 0x484b], mask);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::BREAKPOINT);
    assert_eq!(exit.pc, 0x402);
    assert_eq!(exit.len, 2);
    assert_eq!(exit.detail, 3, "the breakpoint number");
    assert_eq!(ExitingCore::pc(&*board.cpu), 0x402, "left on it");
    assert_eq!(board.cpu.regs().prefetch[0], 0x484b);
    // Without BREAKPOINT in the mask it is an illegal instruction, which
    // FAULT catches.
    let board = user(Model::M68020, &[0x484b], ExitMask::USER);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.detail, u64::from(vector::ILLEGAL));
}

#[test]
fn illegal_and_unimplemented_encodings_fault_with_their_vector() {
    for (word, vector) in [
        (ILLEGAL, vector::ILLEGAL),
        (0xa000, vector::LINE_A),
        // FMOVE.X FP0,FP1 with no coprocessor: the line-F exception.
        (0xf200, vector::LINE_F),
    ] {
        let board = user(Model::M68020, &[NOP, word, 0x0080], ExitMask::USER);
        let exit = exit_of(&board);
        assert_eq!(exit.reason, ExitReason::FAULT, "{word:04x}");
        assert_eq!(exit.detail, u64::from(vector), "{word:04x}");
        assert_eq!(exit.access, Access::None);
        assert_eq!(exit.pc, 0x402);
        assert_eq!(ExitingCore::pc(&*board.cpu), 0x402, "left on it");
        assert_eq!(board.cpu.regs().sr & flags::S, 0, "still in user state");
    }
}

#[test]
fn a_privilege_violation_faults_with_the_instruction_length() {
    // MOVE #$2700,SR — `0100 0110 11 111 100` and the immediate.
    let board = user(Model::M68020, &[0x46fc, 0x2700], ExitMask::USER);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.detail, u64::from(vector::PRIVILEGE));
    assert_eq!(exit.pc, 0x400);
    assert_eq!(exit.len, 4);
    assert_eq!(board.cpu.regs().sr, 0);
}

#[test]
fn a_bus_error_on_a_read_faults_with_the_address_and_rewinds() {
    // MOVE.L (A0)+,D1 — `0010 001 000 011 000` — from unmapped memory.
    let board = user(Model::M68020, &[0x2218], ExitMask::USER);
    board.cpu.set_reg(Reg::A(0), 0x0002_0000);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.detail, u64::from(vector::BUS_ERROR));
    assert_eq!(exit.access, Access::Read);
    assert_eq!(exit.address, 0x0002_0000);
    assert_eq!(exit.pc, 0x400);
    assert_eq!(exit.len, 2);
    let regs = board.cpu.regs();
    assert_eq!(regs.a[0], 0x0002_0000, "the postincrement is undone");
    assert_eq!(regs.pc, 0x400);
    assert_eq!(regs.prefetch[0], 0x2218);
}

#[test]
fn a_bus_error_on_a_write_faults_as_a_write() {
    // MOVE.L D1,-(A0) — `0010 000 100 000 001` — into supervisor-only RAM.
    let board = user(Model::M68020, &[0x2101], ExitMask::USER);
    board.cpu.set_reg(Reg::A(0), 0x0001_0010);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.access, Access::Write);
    assert!((0x0001_000c..0x0001_0010).contains(&exit.address));
    assert_eq!(
        board.cpu.regs().a[0],
        0x0001_0010,
        "the predecrement is undone"
    );
}

#[test]
fn a_fault_resumes_once_the_consumer_has_fixed_it() {
    // MOVE.L (A0),D1 then ILLEGAL: the first faults, the consumer points A0
    // somewhere mapped, and resuming re-executes it.
    let board = user(Model::M68020, &[0x2210, ILLEGAL], ExitMask::USER);
    board.cpu.set_reg(Reg::A(0), 0x0002_0000);
    assert_eq!(exit_of(&board).reason, ExitReason::FAULT);
    board.poke_long(0x3000, 0xcafe_f00d);
    board.cpu.set_reg(Reg::A(0), 0x3000);
    let exit = exit_of(&board);
    assert_eq!(board.cpu.regs().d[1], 0xcafe_f00d);
    assert_eq!(exit.detail, u64::from(vector::ILLEGAL));
}

#[test]
fn an_address_error_on_a_68000_faults_with_the_address() {
    // MOVE.W (A0),D1 — `0011 001 000 010 000` — from an odd address.
    let board = user(Model::M68000, &[0x3210], ExitMask::USER);
    board.cpu.set_reg(Reg::A(0), 0x1001);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.detail, u64::from(vector::ADDRESS_ERROR));
    assert_eq!(exit.access, Access::Read);
    assert_eq!(exit.address, 0x1001);
    assert_eq!(ExitingCore::pc(&*board.cpu), 0x400);
}

#[test]
fn jumping_to_an_odd_address_faults_as_an_execute() {
    // JMP (A0) — `0100 1110 11 010 000`.
    let board = user(Model::M68020, &[0x4ed0], ExitMask::USER);
    board.cpu.set_reg(Reg::A(0), 0x1001);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.detail, u64::from(vector::ADDRESS_ERROR));
    assert_eq!(exit.access, Access::Execute);
    assert_eq!(exit.address, 0x1001);
    assert_eq!(exit.pc, 0x400, "the JMP, which re-executes");
}

#[test]
fn running_into_unmapped_code_faults_as_an_execute_there() {
    for model in [Model::M68000, Model::M68020, Model::M68040] {
        let board = user(model, &[0x4ed0], ExitMask::USER);
        board.cpu.set_reg(Reg::A(0), 0x0002_0000);
        let exit = exit_of(&board);
        assert_eq!(exit.reason, ExitReason::FAULT, "{model}");
        assert_eq!(exit.access, Access::Execute, "{model}");
        assert_eq!(exit.address & 0x00ff_ffff, 0x0002_0000, "{model}");
    }
}

#[test]
fn set_pc_to_unmapped_memory_faults_when_it_is_reached() {
    let board = user(Model::M68020, &[NOP], ExitMask::USER);
    board.cpu.set_pc(0x0003_0000);
    assert_eq!(ExitingCore::pc(&*board.cpu), 0x0003_0000);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.pc, 0x0003_0000);
    assert_eq!(exit.address, 0x0003_0000);
    assert_eq!(exit.access, Access::Execute);
    assert_eq!(exit.len, 0, "never read, so of no known length");
    // And back to somewhere real.
    board.load(0x500, &[trap(0)]);
    board.cpu.set_pc(0x500);
    assert_eq!(exit_of(&board).reason, ExitReason::SYSCALL);
}

#[test]
fn set_pc_takes_no_guest_time() {
    let board = user(Model::M68020, &[NOP], ExitMask::USER);
    let before = board.cpu.cycles();
    board.cpu.set_pc(0x500);
    assert_eq!(board.cpu.cycles(), before);
}

#[test]
fn arithmetic_traps_fault_with_their_vector() {
    // DIVU.W D1,D0 — `1000 000 011 000 001` — with D1 zero.
    let board = user(Model::M68020, &[0x80c1], ExitMask::USER);
    let exit = exit_of(&board);
    assert_eq!(exit.reason, ExitReason::FAULT);
    assert_eq!(exit.detail, u64::from(vector::DIVIDE_BY_ZERO));
    assert_eq!(exit.pc, 0x400);
    assert_eq!(exit.len, 2, "the next instruction is pc + len");
    // MOVE #2,CCR (`0100 0100 11 111 100`), then TRAPV with V set.
    let board = user(Model::M68020, &[0x44fc, 0x0002, 0x4e76], ExitMask::USER);
    let exit = exit_of(&board);
    assert_eq!(exit.detail, u64::from(vector::TRAPV));
    assert_eq!(exit.pc, 0x404);
    // CHK.W D1,D0 — `0100 000 110 000 001` — with D0 above D1.
    let board = user(Model::M68020, &[moveq(9, 0), 0x4181], ExitMask::USER);
    let exit = exit_of(&board);
    assert_eq!(exit.detail, u64::from(vector::CHK));
    assert_eq!(exit.pc, 0x402);
}

#[test]
fn a_fault_outside_the_mask_still_vectors() {
    // SYSCALL alone: an ILLEGAL goes to the guest's handler.
    let board = Board::new(Model::M68020);
    board.boot(&[ILLEGAL]);
    board.handler(0, vector::ILLEGAL, 0x600);
    board
        .cpu
        .set_exit_mask(ExitMask::NONE.with(ExitReason::SYSCALL));
    let run = board.cpu.run_to_exit(Budget::of(1));
    assert_eq!(run.exit, None);
    assert_eq!(board.cpu.regs().pc, 0x600);
}

#[test]
fn the_budget_is_respected() {
    // BRA.S * — `0110 0000 1111 1110`.
    let board = user(Model::M68000, &[0x60fe], ExitMask::USER);
    let mut total = 0;
    for _ in 0..10 {
        let run = board.cpu.run_to_exit(Budget::of(101));
        assert_eq!(run.exit, None);
        assert!(run.consumed.ticks <= 101);
        total += run.consumed.ticks;
    }
    assert_eq!(total, 1010, "the overshoot is carried, never lost");
    assert!(board.cpu.cycles() >= 1010);
    assert!(board.cpu.cycles() < 1010 + 10, "at most one branch owed");
}

#[test]
fn an_exit_reports_no_more_than_its_budget() {
    // Ten NOPs and a TRAP, run in budgets too small to reach it at once.
    let mut words = [NOP; 11];
    words[10] = trap(0);
    let board = user(Model::M68000, &words, ExitMask::USER);
    let mut runs = 0;
    let exit = loop {
        let run = board.cpu.run_to_exit(Budget::of(10));
        assert!(run.consumed.ticks <= 10);
        runs += 1;
        if let Some(exit) = run.exit {
            break exit;
        }
        assert!(runs < 100, "never exited");
    };
    assert!(runs > 1);
    assert_eq!(exit.reason, ExitReason::SYSCALL);
    assert_eq!(exit.pc, 0x400 + 20);
}

#[test]
fn a_user_program_makes_system_calls_the_host_services() {
    // Linux/m68k's convention: the number in D0, the arguments in D1-D5 and
    // A0, the result back in D0, `TRAP #0` to make the call. `write` is 4
    // and `exit` is 1.
    let program = [
        moveq(4, 0), // MOVEQ #4,D0          write
        moveq(1, 1), // MOVEQ #1,D1          fd 1
        0x243c,      // MOVE.L #$480,D2      buf
        0x0000,      //   `0010 010 000 111 100`, then the long
        0x0480,
        moveq(6, 3), // MOVEQ #6,D3          count
        0x2f03,      // MOVE.L D3,-(A7)      `0010 111 100 000 011`
        trap(0),     // TRAP #0
        0x281f,      // MOVE.L (A7)+,D4      `0010 100 000 011 111`
        0x2200,      // MOVE.L D0,D1         `0010 001 000 000 000`: status
        moveq(1, 0), // MOVEQ #1,D0          exit
        trap(0),     // TRAP #0
        ILLEGAL,
    ];
    for model in [Model::M68020, Model::M68030, Model::M68040] {
        let board = user(model, &program, ExitMask::USER);
        for (i, byte) in b"hello\n".iter().enumerate() {
            board.ram.write_u8(0x480 + i as u64, *byte).unwrap();
        }
        let mut out = alloc::vec::Vec::new();
        let status = loop {
            let exit = exit_of(&board);
            assert_eq!(exit.reason, ExitReason::SYSCALL, "{model}: {exit:?}");
            let regs = board.cpu.regs();
            match regs.d[0] {
                4 => {
                    assert_eq!(regs.d[1], 1);
                    assert_eq!(regs.a[7], 0x7ffc, "{model}: pushed on USP");
                    for at in regs.d[2]..regs.d[2] + regs.d[3] {
                        out.push(board.ram.read_u8(u64::from(at)).unwrap());
                    }
                    board.cpu.set_reg(Reg::D(0), regs.d[3]);
                }
                1 => break regs.d[1],
                n => panic!("{model}: unexpected system call {n}"),
            }
        };
        assert_eq!(out, b"hello\n", "{model}");
        assert_eq!(status, 6, "{model}: write's result became the status");
        let regs = board.cpu.regs();
        assert_eq!(regs.d[4], 6, "{model}: popped back off USP");
        assert_eq!(regs.a[7], 0x8000, "{model}");
        assert_eq!(regs.sr & flags::S, 0, "{model}");
    }
}

#[test]
fn set_sp_moves_the_active_stack_pointer() {
    let board = user(Model::M68020, &[NOP], ExitMask::USER);
    board.cpu.set_sp(0x7000);
    assert_eq!(board.cpu.sp(), 0x7000);
    assert_eq!(board.cpu.regs().usp, 0x7000);
}

#[test]
fn the_exit_mask_round_trips_and_is_not_in_a_snapshot() {
    use super::tests::{restore, snapshot};
    let board = user(Model::M68020, &[trap(0), NOP], ExitMask::USER);
    assert_eq!(board.cpu.exit_mask(), ExitMask::USER);
    let _ = exit_of(&board);
    let a = snapshot(&board.cpu).unwrap();
    board.cpu.set_exit_mask(ExitMask::NONE);
    board.cpu.set_pc(0x600);
    restore(&board.cpu, &a).unwrap();
    assert_eq!(board.cpu.exit_mask(), ExitMask::NONE, "configuration, kept");
    assert_eq!(ExitingCore::pc(&*board.cpu), 0x402, "the resume point");
    assert_eq!(
        snapshot(&board.cpu).unwrap(),
        a,
        "a snapshot at an exit round-trips"
    );
}

/// The translated engine takes every exception in its interpreter fallback,
/// so the exits come out of it unchanged — including a fault inside a lifted
/// block, which is handed back to the interpreter to take.
#[cfg(all(feature = "cpu-m68k-lift", feature = "jit"))]
#[test]
fn the_translated_engine_exits_the_same_way() {
    use super::{Config, Engine, M68k};
    use crate::core::space::{AddressSpace, RamStore, Region};
    use crate::core::value::Endian;
    use alloc::sync::Arc;
    let program = [
        moveq(3, 0), // MOVEQ #3,D0
        0x5280,      // ADDQ.L #1,D0         `0101 001 0 10 000 000`
        trap(0),     // TRAP #0
        0x5280,      // ADDQ.L #1,D0
        0x3080,      // MOVE.W D0,(A0)       `0011 000 010 000 000`
    ];
    for engine in [Engine::Interp, Engine::Jit, Engine::JitHost] {
        let ram = Arc::new(RamStore::new(0x1_0000));
        let space = AddressSpace::new("cpu", 24).with_endian(Endian::Big);
        space
            .topology()
            .map(Region::ram("ram", ram.clone()).with_endian(Endian::Big), 0)
            .expect("64 KiB fits");
        let cpu = M68k::new(Config::default()).with_engine(engine);
        cpu.attach_space(Arc::new(space));
        for (i, w) in program.iter().enumerate() {
            ram.write_u8(0x400 + 2 * i as u64, (w >> 8) as u8).unwrap();
            ram.write_u8(0x401 + 2 * i as u64, *w as u8).unwrap();
        }
        cpu.set_exit_mask(ExitMask::USER);
        cpu.enter_user(0x400, 0x8000);
        cpu.set_reg(Reg::A(0), 0x1001);
        let exit = cpu.run_to_exit(Budget::of(10_000)).exit.expect("a syscall");
        assert_eq!(exit.reason, ExitReason::SYSCALL, "{engine:?}");
        assert_eq!(exit.pc, 0x404, "{engine:?}");
        assert_eq!(cpu.regs().d[0], 4, "{engine:?}");
        let exit = cpu.run_to_exit(Budget::of(10_000)).exit.expect("a fault");
        assert_eq!(exit.reason, ExitReason::FAULT, "{engine:?}");
        assert_eq!(exit.detail, u64::from(vector::ADDRESS_ERROR), "{engine:?}");
        assert_eq!(exit.access, Access::Write, "{engine:?}");
        assert_eq!(exit.pc, 0x408, "{engine:?}");
        assert_eq!(cpu.regs().d[0], 5, "{engine:?}");
        assert_eq!(ExitingCore::pc(&cpu), 0x408, "{engine:?}");
    }
}
