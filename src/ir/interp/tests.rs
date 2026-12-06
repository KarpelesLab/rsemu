use super::*;
use crate::ir::block::{BlockBuilder, InsnStart};
use crate::ir::op::bitfield_aux;
use crate::ir::types::Const;
use crate::ir::verify::verify;
use alloc::collections::BTreeMap;
use alloc::vec;
use alloc::vec::Vec;

/// A host over a sparse slot space and a sparse byte map.
///
/// Sparse on purpose: the interpreter must never assume a slot number is
/// small or an address is inside anything, because the first belongs to the
/// frontend and the second to the machine.
#[derive(Debug, Default)]
struct Host {
    slots: BTreeMap<u16, u128>,
    mem: BTreeMap<u64, u8>,
    ticks: u64,
    boundaries: Vec<(u64, u64, u64)>,
    published: Vec<(u16, u128)>,
    faults: BTreeMap<u64, BusError>,
    helpers: Vec<(u32, Vec<u128>)>,
    /// How many slots had been published when each helper ran.
    published_at_helper: Vec<usize>,
    fences: u32,
    reserved: Option<u64>,
}

impl Host {
    fn peek(&self, addr: u64, width: Width) -> u64 {
        let mut v = 0u64;
        for i in 0..width.bytes() {
            let byte = self.mem.get(&(addr.wrapping_add(i))).copied().unwrap_or(0);
            v |= u64::from(byte) << (8 * i);
        }
        v
    }

    fn poke(&mut self, addr: u64, width: Width, value: u64) {
        for i in 0..width.bytes() {
            self.mem
                .insert(addr.wrapping_add(i), (value >> (8 * i)) as u8);
        }
    }
}

impl IrHost for Host {
    fn read_slot(&mut self, slot: RegSlot) -> u128 {
        self.slots.get(&slot.0).copied().unwrap_or(0)
    }

    fn write_slot(&mut self, slot: RegSlot, value: u128) {
        self.slots.insert(slot.0, value);
        self.published.push((slot.0, value));
    }

    fn load(&mut self, mem: &MemOp, addr: u64) -> MemResult<u64> {
        match self.faults.get(&addr) {
            Some(e) => Err(*e),
            None => Ok(self.peek(addr, mem.size)),
        }
    }

    fn store(&mut self, mem: &MemOp, addr: u64, value: u64) -> MemResult {
        match self.faults.get(&addr) {
            Some(e) => Err(*e),
            None => {
                self.poke(addr, mem.size, value);
                Ok(())
            }
        }
    }

    fn charge(&mut self, ticks: u64) {
        self.ticks += ticks;
    }

    fn insn_start(&mut self, mark: &InsnStart) {
        self.boundaries.push((mark.pc, mark.next_pc, mark.ticks));
    }

    fn rmw(
        &mut self,
        op: Opcode,
        mem: &MemOp,
        addr: u64,
        arg: u64,
        compare: u64,
    ) -> MemResult<u64> {
        if let Some(e) = self.faults.get(&addr) {
            return Err(*e);
        }
        let bits = mem.size.bits();
        let previous = self.peek(addr, mem.size);
        let next = match op {
            Opcode::CMPXCHG => {
                if previous == compare {
                    arg
                } else {
                    previous
                }
            }
            Opcode::XCHG => arg,
            Opcode::FETCH_ADD => previous.wrapping_add(arg),
            Opcode::FETCH_AND => previous & arg,
            Opcode::FETCH_OR => previous | arg,
            Opcode::FETCH_XOR => previous ^ arg,
            Opcode::FETCH_UMIN => previous.min(arg),
            Opcode::FETCH_UMAX => previous.max(arg),
            Opcode::FETCH_SMIN | Opcode::FETCH_SMAX => {
                let (p, a) = (
                    sext(u128::from(previous), bits),
                    sext(u128::from(arg), bits),
                );
                let take_arg = if op == Opcode::FETCH_SMIN {
                    a < p
                } else {
                    a > p
                };
                if take_arg { arg } else { previous }
            }
            Opcode::LD_EXCL => {
                self.reserved = Some(addr);
                return Ok(previous);
            }
            Opcode::ST_EXCL => {
                let held = self.reserved == Some(addr);
                if held {
                    self.poke(addr, mem.size, arg);
                    self.reserved = None;
                }
                return Ok(u64::from(held));
            }
            _ => return Err(BusError::BadAccess),
        };
        self.poke(addr, mem.size, next);
        Ok(previous)
    }

    fn fence(&mut self) {
        self.fences += 1;
    }

    fn call_helper(&mut self, id: u32, args: &[u128]) -> Result<(u128, u128)> {
        self.helpers.push((id, args.to_vec()));
        self.published_at_helper.push(self.published.len());
        // A soft-float shape: a value and its flags. Deterministic, so the
        // test can assert both results reached their temporaries.
        let sum = args.iter().copied().fold(0u128, u128::wrapping_add);
        Ok((sum, args.len() as u128))
    }
}

fn mark(pc: u64, ticks: u64) -> InsnStart {
    InsnStart {
        pc,
        next_pc: pc + 4,
        ticks,
        live: Vec::new(),
    }
}

/// A builder with its first guest instruction already open, which is what
/// the verifier requires before anything may charge.
fn started() -> BlockBuilder {
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0));
    b
}

/// Verify, then run. Every block in this module goes through the verifier
/// first: a backend that needs something the verifier rejects has invented
/// a dialect, and no host backend would be handed the same block.
fn try_run(b: BlockBuilder, host: &mut Host) -> (Interp, Result<Outcome>) {
    let block = b.finish();
    verify(&block).expect("the verifier accepts what these tests emit");
    let mut interp = Interp::new();
    let outcome = interp.run(&block, host);
    (interp, outcome)
}

fn run(b: BlockBuilder, host: &mut Host) -> (Interp, Outcome) {
    let (interp, outcome) = try_run(b, host);
    let outcome = outcome.expect("the block runs to a stopping point");
    (interp, outcome)
}

#[test]
fn arithmetic_wraps_at_the_guest_width_not_the_hosts() {
    let mut b = started();
    let big = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let one = b.imm(Type::I32, Const::Int(1));
    let sum = b.binary(Opcode::ADD, Type::I32, big, one);
    let diff = b.binary(Opcode::SUB, Type::I32, one, big);
    let product = b.binary(Opcode::MUL, Type::I32, big, big);
    let negated = b.unary(Opcode::NEG, Type::I32, one);
    b.exit_tb();

    let (i, outcome) = run(b, &mut Host::default());
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(i.temp_value(sum), Some(0));
    // 1 - 0xffffffff is 2 in 32 bits, not a negative i128.
    assert_eq!(i.temp_value(diff), Some(2));
    assert_eq!(i.temp_value(product), Some(1));
    assert_eq!(i.temp_value(negated), Some(0xffff_ffff));
}

#[test]
fn logic_extension_and_truncation_stay_within_their_types() {
    let mut b = started();
    let a = b.imm(Type::I32, Const::Int(0xf0f0_ff00));
    let c = b.imm(Type::I32, Const::Int(0x0f0f_00ff));
    let and = b.binary(Opcode::AND, Type::I32, a, c);
    let or = b.binary(Opcode::OR, Type::I32, a, c);
    let xor = b.binary(Opcode::XOR, Type::I32, a, c);
    let not = b.unary(Opcode::NOT, Type::I32, a);
    // ARM's BIC, which is why `andc` survived the cull of §9's list.
    let andc = b.binary(Opcode::ANDC, Type::I32, a, c);
    let narrow = b.imm(Type::I32, Const::Int(0x8000_0001));
    let widened = b.unary(Opcode::EXT_S, Type::I64, narrow);
    let zeroed = b.unary(Opcode::EXT_Z, Type::I64, narrow);
    let cut = b.unary(Opcode::TRUNC, Type::I32, widened);
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(and), Some(0));
    assert_eq!(i.temp_value(or), Some(0xffff_ffff));
    assert_eq!(i.temp_value(xor), Some(0xffff_ffff));
    assert_eq!(i.temp_value(not), Some(0x0f0f_00ff));
    assert_eq!(i.temp_value(andc), Some(0xf0f0_ff00));
    assert_eq!(i.temp_value(widened), Some(0xffff_ffff_8000_0001));
    assert_eq!(i.temp_value(zeroed), Some(0x8000_0001));
    assert_eq!(i.temp_value(cut), Some(0x8000_0001));
}

#[test]
fn add_and_subtract_carry_one_bit_in_and_one_bit_out() {
    let mut b = started();
    let big = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let zero = b.imm(Type::I32, Const::Int(0));
    let one = b.imm(Type::I32, Const::Int(1));
    let set = b.imm(Type::I1, Const::Int(1));
    let clear = b.imm(Type::I1, Const::Int(0));
    // 0xffffffff + 0 + 1 wraps and carries out: the 6502's ADC, exactly.
    let (sum, carry) = b.addc(Opcode::ADDC, Type::I32, big, zero, set);
    // 0 - 1 - 0 borrows.
    let (diff, borrow) = b.addc(Opcode::SUBB, Type::I32, zero, one, clear);
    // 1 - 1 - 1 borrows too, and only the carry in causes it.
    let (edge, edge_borrow) = b.addc(Opcode::SUBB, Type::I32, one, one, set);
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(sum), Some(0));
    assert_eq!(i.temp_value(carry), Some(1));
    assert_eq!(i.temp_value(diff), Some(0xffff_ffff));
    assert_eq!(i.temp_value(borrow), Some(1));
    assert_eq!(i.temp_value(edge), Some(0xffff_ffff));
    assert_eq!(i.temp_value(edge_borrow), Some(1));
}

#[test]
fn the_carry_ops_carry_at_the_widest_type_too() {
    // i128 is where "the bit above the width" and "the host's own overflow"
    // stop being the same expression, so it gets its own case.
    let mut b = started();
    let max = b.imm(Type::I128, Const::Int(u128::MAX));
    let zero = b.imm(Type::I128, Const::Int(0));
    let set = b.imm(Type::I1, Const::Int(1));
    let (sum, carry) = b.addc(Opcode::ADDC, Type::I128, max, zero, set);
    let (diff, borrow) = b.addc(Opcode::SUBB, Type::I128, zero, zero, set);
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(sum), Some(0));
    assert_eq!(i.temp_value(carry), Some(1));
    assert_eq!(i.temp_value(diff), Some(u128::MAX));
    assert_eq!(i.temp_value(borrow), Some(1));
}

#[test]
fn the_rotates_through_carry_are_an_n_plus_one_bit_rotate() {
    let mut b = started();
    let value = b.imm(Type::I32, Const::Int(0x8000_0001));
    let set = b.imm(Type::I1, Const::Int(1));
    let clear = b.imm(Type::I1, Const::Int(0));
    let left = b.temp(Type::I32);
    let left_carry = b.temp(Type::I1);
    b.emit_raw(
        Opcode::ROTLC,
        Type::I32,
        Some(left),
        Some(left_carry),
        &[value, clear],
        None,
        None,
        0,
    );
    let right = b.temp(Type::I32);
    let right_carry = b.temp(Type::I1);
    b.emit_raw(
        Opcode::ROTRC,
        Type::I32,
        Some(right),
        Some(right_carry),
        &[value, set],
        None,
        None,
        0,
    );
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    // The top bit leaves through the carry, the carry enters at the bottom.
    assert_eq!(i.temp_value(left), Some(2));
    assert_eq!(i.temp_value(left_carry), Some(1));
    // ARM's RRX: the carry becomes bit 31, bit 0 becomes the carry.
    assert_eq!(i.temp_value(right), Some(0xc000_0000));
    assert_eq!(i.temp_value(right_carry), Some(1));
}

#[test]
fn deposit_and_extract_move_a_bitfield() {
    // x86's sub-register aliasing: AH is bits 8..16 of EAX, which is what
    // makes these two ops load-bearing rather than decorative.
    let mut b = started();
    let eax = b.imm(Type::I32, Const::Int(0x1234_5678));
    let ah = b.temp(Type::I32);
    b.emit_raw(
        Opcode::EXTRACT,
        Type::I32,
        Some(ah),
        None,
        &[eax],
        None,
        None,
        bitfield_aux(8, 8),
    );
    let new_ah = b.imm(Type::I32, Const::Int(0xff));
    let updated = b.temp(Type::I32);
    b.emit_raw(
        Opcode::DEPOSIT,
        Type::I32,
        Some(updated),
        None,
        &[eax, new_ah],
        None,
        None,
        bitfield_aux(8, 8),
    );
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(ah), Some(0x56));
    assert_eq!(i.temp_value(updated), Some(0x1234_ff78));
}

#[test]
fn the_widening_multiplies_keep_both_halves() {
    let mut b = started();
    let a = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let c = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let (ulo, uhi) = (b.temp(Type::I32), b.temp(Type::I32));
    b.emit_raw(
        Opcode::MULU2,
        Type::I32,
        Some(ulo),
        Some(uhi),
        &[a, c],
        None,
        None,
        0,
    );
    let (slo, shi) = (b.temp(Type::I32), b.temp(Type::I32));
    b.emit_raw(
        Opcode::MULS2,
        Type::I32,
        Some(slo),
        Some(shi),
        &[a, c],
        None,
        None,
        0,
    );
    // mulhsu: -1 as signed times 0xffffffff as unsigned.
    let hsu = b.temp(Type::I32);
    b.emit_raw(
        Opcode::MULHSU,
        Type::I32,
        Some(hsu),
        None,
        &[a, c],
        None,
        None,
        0,
    );
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    // 0xffffffff squared is 0xfffffffe00000001 unsigned.
    assert_eq!(i.temp_value(ulo), Some(1));
    assert_eq!(i.temp_value(uhi), Some(0xffff_fffe));
    // (-1) * (-1) is 1 signed, so the high half is all zeros.
    assert_eq!(i.temp_value(slo), Some(1));
    assert_eq!(i.temp_value(shi), Some(0));
    // (-1) * 0xffffffff is -0xffffffff, whose high 32 bits are 0xffffffff.
    assert_eq!(i.temp_value(hsu), Some(0xffff_ffff));
}

#[test]
fn a_widening_multiply_wider_than_the_product_is_unsupported() {
    let mut b = started();
    let a = b.imm(Type::I128, Const::Int(3));
    let (lo, hi) = (b.temp(Type::I128), b.temp(Type::I128));
    b.emit_raw(
        Opcode::MULU2,
        Type::I128,
        Some(lo),
        Some(hi),
        &[a, a],
        None,
        None,
        0,
    );
    b.exit_tb();

    let (_, outcome) = run(b, &mut Host::default());
    assert_eq!(
        outcome,
        Outcome::Unsupported {
            op: Opcode::MULU2,
            at: 2
        }
    );
}

#[test]
fn division_is_signed_where_it_says_it_is() {
    let mut b = started();
    let minus_seven = b.imm(Type::I32, Const::Int(0xffff_fff9));
    let two = b.imm(Type::I32, Const::Int(2));
    let qs = b.binary(Opcode::DIV_S, Type::I32, minus_seven, two);
    let rs = b.binary(Opcode::REM_S, Type::I32, minus_seven, two);
    let qu = b.binary(Opcode::DIV_U, Type::I32, minus_seven, two);
    let ru = b.binary(Opcode::REM_U, Type::I32, minus_seven, two);
    // The one signed overflow: INT_MIN / -1 must not panic in a debug build.
    let int_min = b.imm(Type::I32, Const::Int(0x8000_0000));
    let minus_one = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let overflow = b.binary(Opcode::DIV_S, Type::I32, int_min, minus_one);
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(qs), Some(0xffff_fffd)); // -3, truncated toward zero
    assert_eq!(i.temp_value(rs), Some(0xffff_ffff)); // -1
    assert_eq!(i.temp_value(qu), Some(0x7fff_fffc));
    assert_eq!(i.temp_value(ru), Some(1));
    assert_eq!(i.temp_value(overflow), Some(0x8000_0000));
}

#[test]
fn divide_by_zero_names_the_frontends_missing_guard() {
    let mut b = started();
    let a = b.imm(Type::I32, Const::Int(1));
    let zero = b.imm(Type::I32, Const::Int(0));
    let _ = b.binary(Opcode::DIV_U, Type::I32, a, zero);
    b.exit_tb();

    let (_, outcome) = try_run(b, &mut Host::default());
    let err = outcome.expect_err("an unguarded divide is a frontend bug");
    assert!(format!("{err}").contains("divide by zero"), "{err}");
}

#[test]
fn an_out_of_range_shift_takes_the_mathematical_answer() {
    // The IR leaves this undefined and each frontend guards it; this backend
    // answers zero (or a sign fill) rather than masking the count like x86,
    // so a missing guard shows up as a differential failure.
    let mut b = started();
    let value = b.imm(Type::I32, Const::Int(0x8000_0001));
    let over = b.imm(Type::I32, Const::Int(32));
    let absurd = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let shl = b.binary(Opcode::SHL, Type::I32, value, over);
    let shr = b.binary(Opcode::SHR, Type::I32, value, over);
    let sar = b.binary(Opcode::SAR, Type::I32, value, over);
    let sar_far = b.binary(Opcode::SAR, Type::I32, value, absurd);
    let positive = b.imm(Type::I32, Const::Int(1));
    let sar_positive = b.binary(Opcode::SAR, Type::I32, positive, over);
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(shl), Some(0));
    assert_eq!(i.temp_value(shr), Some(0));
    // Sign fill, and it does not matter how far past the width the count is.
    assert_eq!(i.temp_value(sar), Some(0xffff_ffff));
    assert_eq!(i.temp_value(sar_far), Some(0xffff_ffff));
    assert_eq!(i.temp_value(sar_positive), Some(0));
}

#[test]
fn in_range_shifts_and_rotates_agree_with_the_arithmetic() {
    let mut b = started();
    let value = b.imm(Type::I32, Const::Int(0x8000_0001));
    let four = b.imm(Type::I32, Const::Int(4));
    let shl = b.binary(Opcode::SHL, Type::I32, value, four);
    let shr = b.binary(Opcode::SHR, Type::I32, value, four);
    let sar = b.binary(Opcode::SAR, Type::I32, value, four);
    let rotl = b.binary(Opcode::ROTL, Type::I32, value, four);
    let rotr = b.binary(Opcode::ROTR, Type::I32, value, four);
    // A rotate is defined at every amount, so a full turn is the identity
    // rather than the shifts' saturating answer.
    let full = b.imm(Type::I32, Const::Int(32));
    let turn = b.binary(Opcode::ROTL, Type::I32, value, full);
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(shl), Some(0x0000_0010));
    assert_eq!(i.temp_value(shr), Some(0x0800_0000));
    assert_eq!(i.temp_value(sar), Some(0xf800_0000));
    assert_eq!(i.temp_value(rotl), Some(0x0000_0018));
    assert_eq!(i.temp_value(rotr), Some(0x1800_0000));
    assert_eq!(i.temp_value(turn), Some(0x8000_0001));
}

#[test]
fn a_bit_count_over_a_wider_operand_saturates_rather_than_panicking() {
    // `verify` rejects this block — the width of these ops is an operand,
    // not just the width the result is masked to — but `Interp` is
    // reachable without it: `jit::Dispatcher` does not verify, and neither
    // does a `no_std` board running the portable backend. This used to be
    // `leading_zeros() - (128 - w)` and it underflowed, which is a panic in
    // a debug build and a nonsense answer in a release one. Saturating is
    // an answer; panicking in the oracle is not.
    let mut b = started();
    let wide = b.imm(Type::I64, Const::Int(0x1_0000_0000));
    let narrow = b.temp(Type::I32);
    b.emit_raw(
        Opcode::CLZ,
        Type::I32,
        Some(narrow),
        None,
        &[wide],
        None,
        None,
        0,
    );
    b.exit_tb();
    let block = b.finish();
    crate::ir::verify(&block).expect_err("the verifier is the real answer");

    let mut i = Interp::new();
    let out = i.run(&block, &mut Host::default());
    assert!(out.is_ok(), "{out:?}");
    assert_eq!(i.temp_value(narrow), Some(0));
}

#[test]
fn bit_counting_is_within_the_type_and_not_the_host_word() {
    let mut b = started();
    let value = b.imm(Type::I32, Const::Int(0x0000_ff00));
    let zero = b.imm(Type::I32, Const::Int(0));
    let clz = b.unary(Opcode::CLZ, Type::I32, value);
    let ctz = b.unary(Opcode::CTZ, Type::I32, value);
    let pop = b.unary(Opcode::POPCOUNT, Type::I32, value);
    // The ops' docs fix the zero case at the type's width, which is the only
    // part of it a guest can disagree about.
    let clz_zero = b.unary(Opcode::CLZ, Type::I32, zero);
    let ctz_zero = b.unary(Opcode::CTZ, Type::I32, zero);
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(clz), Some(16));
    assert_eq!(i.temp_value(ctz), Some(8));
    assert_eq!(i.temp_value(pop), Some(8));
    assert_eq!(i.temp_value(clz_zero), Some(32));
    assert_eq!(i.temp_value(ctz_zero), Some(32));
}

#[test]
fn bswap_reverses_within_a_lane_not_across_the_word() {
    // ARM's REV16 swaps within halfwords; a whole-word swap is the same op
    // with a lane as wide as the type.
    let mut b = started();
    let value = b.imm(Type::I32, Const::Int(0x1122_3344));
    let whole = b.temp(Type::I32);
    b.emit_raw(
        Opcode::BSWAP,
        Type::I32,
        Some(whole),
        None,
        &[value],
        None,
        None,
        0,
    );
    let halves = b.temp(Type::I32);
    b.emit_raw(
        Opcode::BSWAP,
        Type::I32,
        Some(halves),
        None,
        &[value],
        Some(Const::Int(16)),
        None,
        0,
    );
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(whole), Some(0x4433_2211));
    assert_eq!(i.temp_value(halves), Some(0x2211_4433));
}

#[test]
fn setcond_and_movcond_agree_about_signedness() {
    let mut b = started();
    let minus_one = b.imm(Type::I32, Const::Int(0xffff_ffff));
    let one = b.imm(Type::I32, Const::Int(1));
    let signed = b.setcond(Cond::LtS, Type::I32, minus_one, one);
    let unsigned = b.setcond(Cond::LtU, Type::I32, minus_one, one);
    let equal = b.setcond(Cond::Eq, Type::I32, one, one);
    // The three-operand shape: select on a one-bit temporary.
    let picked = b.emit(Opcode::MOVCOND, Type::I32, &[signed, one, minus_one]);
    // The four-operand shape: compare a pair and select, which is what an
    // ISA's conditional move actually is.
    let compared = b.temp(Type::I32);
    b.emit_raw(
        Opcode::MOVCOND,
        Type::I32,
        Some(compared),
        None,
        &[minus_one, one, one, minus_one],
        None,
        Some(Cond::GtU),
        0,
    );
    b.exit_tb();

    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(signed), Some(1));
    assert_eq!(i.temp_value(unsigned), Some(0));
    assert_eq!(i.temp_value(equal), Some(1));
    assert_eq!(i.temp_value(picked), Some(1));
    // 0xffffffff > 1 unsigned, so the true arm wins.
    assert_eq!(i.temp_value(compared), Some(1));
}

#[test]
fn a_taken_branch_skips_what_it_jumps_over() {
    let mut b = started();
    let one = b.imm(Type::I32, Const::Int(1));
    let taken = b.imm(Type::I1, Const::Int(1));
    let br = b.emit_raw(
        Opcode::BRCOND,
        Type::I1,
        None,
        None,
        &[taken],
        None,
        None,
        0,
    );
    // Skipped: if this ran, its temporary would hold 2 rather than 0.
    let doubled = b.binary(Opcode::ADD, Type::I32, one, one);
    let target = b.next_index();
    b.patch_aux(br, target as u32);
    let after = b.binary(Opcode::ADD, Type::I32, one, one);
    b.exit_tb();

    let (i, outcome) = run(b, &mut Host::default());
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(i.temp_value(doubled), Some(0));
    assert_eq!(i.temp_value(after), Some(2));
}

#[test]
fn the_terminators_say_where_they_go() {
    let mut host = Host::default();

    let mut b = started();
    b.emit_raw(
        Opcode::GOTO_TB,
        Type::I64,
        None,
        None,
        &[],
        Some(Const::Int(0x2000)),
        None,
        0,
    );
    let (_, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Goto { pc: 0x2000 });

    let mut b = started();
    let pc = b.imm(Type::I64, Const::Int(0x3000));
    b.emit_raw(
        Opcode::LOOKUP_AND_GOTO,
        Type::I64,
        None,
        None,
        &[pc],
        None,
        None,
        0,
    );
    let (_, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Lookup { pc: 0x3000 });
}

#[test]
fn loads_and_stores_reach_the_host_and_honour_their_descriptor() {
    let mut host = Host::default();
    host.mem.insert(0x40, 0x80);
    host.mem.insert(0x41, 0x12);

    let mut b = started();
    let addr = b.imm(Type::I64, Const::Int(0x40));
    let byte = b.load(Type::I32, addr, MemOp::load(Width::U8));
    let mut signed = MemOp::load(Width::U8);
    signed.sign = Sign::Signed;
    let sbyte = b.load(Type::I32, addr, signed);
    let half = b.load(Type::I32, addr, MemOp::load(Width::U16));
    // A store truncates to the descriptor's width, not the temporary's.
    let wide = b.imm(Type::I32, Const::Int(0xdead_beef));
    let dst = b.imm(Type::I64, Const::Int(0x50));
    b.store(Type::I32, dst, wide, MemOp::store(Width::U8));
    b.exit_tb();

    let (i, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(i.temp_value(byte), Some(0x80));
    assert_eq!(i.temp_value(sbyte), Some(0xffff_ff80));
    assert_eq!(i.temp_value(half), Some(0x1280));
    assert_eq!(host.mem.get(&0x50).copied(), Some(0xef));
    assert_eq!(host.mem.get(&0x51), None);
}

#[test]
fn a_faulting_access_stops_the_block_at_its_boundary() {
    let mut host = Host::default();
    host.faults.insert(0x2000, BusError::Unassigned);

    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0));
    b.charge(2);
    b.insn_start(mark(0x1004, 2));
    b.charge(3);
    let addr = b.imm(Type::I64, Const::Int(0x2000));
    let _ = b.load(Type::I32, addr, MemOp::load(Width::U32));
    // Never reached: the block stops where it faulted.
    let _ = b.binary(Opcode::ADD, Type::I64, addr, addr);
    b.exit_tb();

    let (i, outcome) = run(b, &mut host);
    let Outcome::Fault(fault) = outcome else {
        panic!("a fault, not {outcome:?}");
    };
    assert_eq!(fault.error, BusError::Unassigned);
    assert_eq!(fault.mark, Some(1));
    assert_eq!(fault.pc, 0x1004);
    // The architectural count is the boundary's; the charged count includes
    // what the faulting instruction had already spent.
    assert_eq!(fault.retired_ticks, 2);
    assert_eq!(fault.charged_ticks, 5);
    assert_eq!(i.ticks(), 5);
    // The charge committed, so this fault is not one the guest can restart.
    assert!(!fault.restartable);
}

#[test]
fn a_fault_before_any_boundary_reports_the_blocks_entry_pc() {
    let mut host = Host::default();
    host.faults.insert(0x2000, BusError::Protected);

    let mut b = BlockBuilder::new(0x9000, 0);
    let addr = b.imm(Type::I64, Const::Int(0x2000));
    let _ = b.load(Type::I32, addr, MemOp::load(Width::U8));
    b.exit_tb();

    let (_, outcome) = run(b, &mut host);
    let Outcome::Fault(fault) = outcome else {
        panic!("a fault, not {outcome:?}");
    };
    assert_eq!(fault.mark, None);
    assert_eq!(fault.pc, 0x9000);
    assert_eq!(fault.retired_ticks, 0);
}

#[test]
fn a_retry_is_deliverable_only_before_a_side_effect() {
    let mut host = Host::default();
    host.faults.insert(0x2000, BusError::Retry);

    let mut b = started();
    let addr = b.imm(Type::I64, Const::Int(0x2000));
    let _ = b.load(Type::I32, addr, MemOp::load(Width::U8));
    b.exit_tb();
    let (_, outcome) = run(b, &mut host);
    let Outcome::Fault(fault) = outcome else {
        panic!("a fault, not {outcome:?}");
    };
    assert_eq!(fault.error, BusError::Retry);
    assert!(fault.restartable);

    // Once the guest instruction has charged a tick there is nothing to
    // restart from, and the answer is rejected rather than passed on.
    let mut b = started();
    b.charge(1);
    let addr = b.imm(Type::I64, Const::Int(0x2000));
    let _ = b.load(Type::I32, addr, MemOp::load(Width::U8));
    b.exit_tb();
    let (_, outcome) = try_run(b, &mut host);
    assert_eq!(
        outcome.expect_err("a retry after a commit is not deliverable"),
        Error::Bus(BusError::Retry)
    );
}

#[test]
fn a_boundary_resets_what_a_retry_is_measured_against() {
    // Restart granularity is the guest instruction, so the previous one's
    // commits must stop blocking a retry at the next boundary.
    let mut host = Host::default();
    host.faults.insert(0x2000, BusError::Retry);

    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0));
    b.charge(4);
    b.insn_start(mark(0x1004, 4));
    let addr = b.imm(Type::I64, Const::Int(0x2000));
    let _ = b.load(Type::I32, addr, MemOp::load(Width::U8));
    b.exit_tb();

    let (_, outcome) = run(b, &mut host);
    let Outcome::Fault(fault) = outcome else {
        panic!("a fault, not {outcome:?}");
    };
    assert!(fault.restartable);
    assert_eq!(fault.retired_ticks, 4);
}

#[test]
fn ticks_are_charged_exactly_and_boundaries_are_published_in_order() {
    let mut host = Host::default();
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0));
    b.charge(2);
    b.insn_start(mark(0x1004, 2));
    b.charge(3);
    b.charge(1);
    b.insn_start(mark(0x1008, 6));
    b.charge(4);
    b.exit_tb();

    let (i, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Exit);
    // Exactly, unrounded and unbatched: the count is hashed output.
    assert_eq!(host.ticks, 10);
    assert_eq!(i.ticks(), 10);
    assert_eq!(
        host.boundaries,
        vec![
            (0x1000, 0x1004, 0),
            (0x1004, 0x1008, 2),
            (0x1008, 0x100c, 6)
        ]
    );
}

#[test]
fn guest_state_is_written_out_once_however_many_boundaries_a_trace_has() {
    // The saving superblocks are for: a trace binds the same slot at every
    // boundary and the host must see one write, not one per instruction.
    // Four boundaries, one slot, one `write_slot`.
    let mut host = Host::default();
    let mut b = BlockBuilder::new(0x1000, 0);
    let mut last = b.imm(Type::I64, Const::Int(0));
    for i in 0..4u64 {
        b.insn_start(InsnStart {
            pc: 0x1000 + i * 4,
            next_pc: 0x1004 + i * 4,
            ticks: i,
            live: vec![(RegSlot(3), last)],
        });
        b.charge(1);
        let one = b.imm(Type::I64, Const::Int(1));
        last = b.binary(Opcode::ADD, Type::I64, last, one);
    }
    b.insn_start(InsnStart {
        pc: 0x1010,
        next_pc: 0x1010,
        ticks: 4,
        live: vec![(RegSlot(3), last)],
    });
    b.exit_tb();

    let (_, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(
        host.published,
        vec![(3, 4)],
        "guest state went out once, holding the last boundary's value"
    );
}

#[test]
fn a_fault_materializes_the_boundary_it_faulted_at_and_not_a_later_one() {
    // The precise-exception claim at the level of the backend: two guest
    // instructions, the second faults, and the slot must hold what the
    // *second* boundary named — not the value the first bound and not one
    // the faulting instruction computed.
    let mut host = Host::default();
    host.faults.insert(0x80, BusError::BadAccess);

    let mut b = BlockBuilder::new(0x1000, 0);
    let first = b.imm(Type::I64, Const::Int(0x11));
    b.insn_start(InsnStart {
        pc: 0x1000,
        next_pc: 0x1004,
        ticks: 0,
        live: vec![(RegSlot(3), first)],
    });
    b.charge(1);
    let second = b.imm(Type::I64, Const::Int(0x22));
    b.insn_start(InsnStart {
        pc: 0x1004,
        next_pc: 0x1008,
        ticks: 1,
        live: vec![(RegSlot(3), second)],
    });
    b.charge(1);
    let addr = b.imm(Type::I64, Const::Int(0x80));
    let mut mem = MemOp::load(Width::U64);
    mem.volatile = true;
    let loaded = b.load(Type::I64, addr, mem);
    b.insn_start(InsnStart {
        pc: 0x1008,
        next_pc: 0x1008,
        ticks: 2,
        live: vec![(RegSlot(3), loaded)],
    });
    b.exit_tb();

    let (i, outcome) = run(b, &mut host);
    let Outcome::Fault(fault) = outcome else {
        panic!("the load faults");
    };
    assert_eq!(fault.pc, 0x1004);
    assert_eq!(host.read_slot(RegSlot(3)), 0x22, "the faulting boundary's");
    assert_eq!(host.published, vec![(3, 0x22)], "and only that one");
    // Two boundaries were passed, so one guest instruction retired.
    assert_eq!(i.boundaries(), 2);
    assert_eq!(i.mark(), Some(1));
}

#[test]
fn a_boundary_publishes_its_live_slots_before_it_announces_itself() {
    let mut host = Host::default();
    let mut b = BlockBuilder::new(0x1000, 0);
    b.insn_start(mark(0x1000, 0));
    let a = b.imm(Type::I32, Const::Int(0xaaaa));
    let flag = b.imm(Type::I1, Const::Int(1));
    b.charge(1);
    b.insn_start(InsnStart {
        pc: 0x1004,
        next_pc: 0x1008,
        ticks: 1,
        // A flag is a slot like any other, and the numbering is the
        // frontend's: 0x2000 here is not "register 0x2000".
        live: vec![(RegSlot(3), a), (RegSlot(0x2000), flag)],
    });
    b.exit_tb();

    let (_, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(host.published, vec![(3, 0xaaaa), (0x2000, 1)]);
    assert_eq!(host.read_slot(RegSlot(3)), 0xaaaa);
    assert_eq!(host.read_slot(RegSlot(0x2000)), 1);
    // A slot nobody published reads as whatever the host had.
    assert_eq!(host.read_slot(RegSlot(9)), 0);
}

#[test]
fn a_slot_read_of_a_shadowed_slot_sees_the_temporary_and_not_the_host() {
    // Lazy publication has exactly one way to be observed from inside a
    // block: a `get_slot` naming a slot the current boundary binds. The
    // first frontend never emits one, so this is the guard that keeps a
    // later frontend from finding out the hard way.
    let mut host = Host::default();
    host.slots.insert(3, 0x1111);

    let mut b = BlockBuilder::new(0x1000, 0);
    let fresh = b.imm(Type::I64, Const::Int(0x2222));
    b.insn_start(InsnStart {
        pc: 0x1000,
        next_pc: 0x1004,
        ticks: 0,
        live: vec![(RegSlot(3), fresh)],
    });
    b.charge(1);
    let read_back = b.get_slot(Type::I64, RegSlot(3));
    b.insn_start(InsnStart {
        pc: 0x1004,
        next_pc: 0x1004,
        ticks: 1,
        live: vec![(RegSlot(9), read_back)],
    });
    b.exit_tb();

    let (i, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(
        i.temp_value(read_back),
        Some(0x2222),
        "the slot read saw the value the host still held"
    );
}

#[test]
fn the_atomics_go_out_through_one_host_method() {
    let mut host = Host::default();
    host.poke(0x80, Width::U32, 7);

    let mut b = started();
    let addr = b.imm(Type::I64, Const::Int(0x80));
    let seven = b.imm(Type::I32, Const::Int(7));
    let nine = b.imm(Type::I32, Const::Int(9));
    let previous = b.temp(Type::I32);
    let swapped = b.temp(Type::I1);
    b.emit_raw(
        Opcode::CMPXCHG,
        Type::I32,
        Some(previous),
        Some(swapped),
        &[addr, seven, nine],
        None,
        None,
        0,
    );
    let added = b.temp(Type::I32);
    b.emit_raw(
        Opcode::FETCH_ADD,
        Type::I32,
        Some(added),
        None,
        &[addr, seven],
        None,
        None,
        0,
    );
    let exchanged = b.temp(Type::I32);
    b.emit_raw(
        Opcode::XCHG,
        Type::I32,
        Some(exchanged),
        None,
        &[addr, nine],
        None,
        None,
        0,
    );
    b.emit_raw(Opcode::FENCE, Type::I32, None, None, &[], None, None, 0);
    b.exit_tb();

    let (i, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(i.temp_value(previous), Some(7));
    assert_eq!(i.temp_value(swapped), Some(1));
    assert_eq!(i.temp_value(added), Some(9));
    assert_eq!(i.temp_value(exchanged), Some(16));
    assert_eq!(host.peek(0x80, Width::U32), 9);
    assert_eq!(host.fences, 1);
}

#[test]
fn a_reservation_survives_until_something_takes_it() {
    // The case `cmpxchg` cannot express: the monitor is CPU state, and the
    // store-exclusive reports whether it still held.
    let mut host = Host::default();
    host.poke(0x100, Width::U32, 1);

    let mut b = started();
    let addr = b.imm(Type::I64, Const::Int(0x100));
    let value = b.imm(Type::I32, Const::Int(0x55));
    let loaded = b.temp(Type::I32);
    b.emit_raw(
        Opcode::LD_EXCL,
        Type::I32,
        Some(loaded),
        None,
        &[addr],
        None,
        None,
        0,
    );
    let first = b.temp(Type::I32);
    b.emit_raw(
        Opcode::ST_EXCL,
        Type::I32,
        Some(first),
        None,
        &[addr, value],
        None,
        None,
        0,
    );
    let second = b.temp(Type::I32);
    b.emit_raw(
        Opcode::ST_EXCL,
        Type::I32,
        Some(second),
        None,
        &[addr, value],
        None,
        None,
        0,
    );
    b.exit_tb();

    let (i, _) = run(b, &mut host);
    assert_eq!(i.temp_value(loaded), Some(1));
    // One means the store happened; a frontend inverts for ARM and RISC-V,
    // which both write zero on success.
    assert_eq!(i.temp_value(first), Some(1));
    assert_eq!(i.temp_value(second), Some(0));
    assert_eq!(host.peek(0x100, Width::U32), 0x55);
}

#[test]
fn an_atomic_whose_type_has_no_access_width_is_rejected() {
    let mut b = started();
    let addr = b.imm(Type::I64, Const::Int(0x80));
    let one = b.imm(Type::I128, Const::Int(1));
    let previous = b.temp(Type::I128);
    b.emit_raw(
        Opcode::FETCH_ADD,
        Type::I128,
        Some(previous),
        None,
        &[addr, one],
        None,
        None,
        0,
    );
    b.exit_tb();

    let (_, outcome) = try_run(b, &mut Host::default());
    let err = outcome.expect_err("i128 is not an access width");
    assert!(format!("{err}").contains("must be i32 or i64"), "{err}");
}

#[test]
fn a_helper_call_carries_its_arguments_and_both_results() {
    let mut host = Host::default();
    let mut b = started();
    let a = b.imm(Type::I64, Const::Int(5));
    let c = b.imm(Type::I64, Const::Int(6));
    let value = b.temp(Type::I64);
    let flags = b.temp(Type::I64);
    b.emit_raw(
        Opcode::CALL_HELPER,
        Type::I64,
        Some(value),
        Some(flags),
        &[a, c],
        None,
        None,
        42,
    );
    b.exit_tb();

    let (i, outcome) = run(b, &mut host);
    assert_eq!(outcome, Outcome::Exit);
    assert_eq!(host.helpers, vec![(42, vec![5, 6])]);
    assert_eq!(i.temp_value(value), Some(11));
    // The second result: soft-float returns a value and its flags.
    assert_eq!(i.temp_value(flags), Some(2));
}

#[test]
fn a_pure_helper_publishes_nothing_and_takes_its_id_without_the_flag() {
    // A boundary binding slot 3, then two helpers: the one that is not
    // pure writes the binding out first, the pure one does not, and the
    // host is handed the id without `HELPER_PURE` either way.
    for (aux, published) in [(42, true), (42 | crate::ir::HELPER_PURE, false)] {
        let mut host = Host::default();
        let mut b = BlockBuilder::new(0x1000, 0);
        let x = b.imm(Type::I64, Const::Int(9));
        b.insn_start(InsnStart {
            pc: 0x1000,
            next_pc: 0x1004,
            ticks: 0,
            live: vec![(RegSlot(3), x)],
        });
        let value = b.temp(Type::I64);
        b.emit_raw(
            Opcode::CALL_HELPER,
            Type::I64,
            Some(value),
            None,
            &[x],
            None,
            None,
            aux,
        );
        let (i, outcome) = {
            b.exit_tb();
            run(b, &mut host)
        };
        assert_eq!(outcome, Outcome::Exit);
        assert_eq!(host.helpers, vec![(42, vec![9])]);
        assert_eq!(i.temp_value(value), Some(9));
        // Published ahead of the helper, or only once the run ends.
        assert_eq!(host.published_at_helper, vec![usize::from(published)]);
        assert_eq!(host.published, vec![(3, 9)]);
    }
}

#[test]
fn a_helpers_failure_is_the_blocks_failure() {
    let mut b = started();
    let value = b.temp(Type::I64);
    b.emit_raw(
        Opcode::CALL_HELPER,
        Type::I64,
        Some(value),
        None,
        &[],
        None,
        None,
        1,
    );
    b.exit_tb();

    // The defaulted `call_helper`, which is what a host with none has.
    struct Bare;
    impl IrHost for Bare {
        fn read_slot(&mut self, _: RegSlot) -> u128 {
            0
        }
        fn write_slot(&mut self, _: RegSlot, _: u128) {}
        fn load(&mut self, _: &MemOp, _: u64) -> MemResult<u64> {
            Err(BusError::Unassigned)
        }
        fn store(&mut self, _: &MemOp, _: u64, _: u64) -> MemResult {
            Err(BusError::Unassigned)
        }
        fn charge(&mut self, _: u64) {}
        fn insn_start(&mut self, _: &InsnStart) {}
    }

    let block = b.finish();
    verify(&block).expect("the verifier accepts what these tests emit");
    // Through a trait object, because `run` takes `?Sized` so a dispatcher
    // can hold one host behind a pointer.
    let mut bare = Bare;
    let host: &mut dyn IrHost = &mut bare;
    let err = Interp::new()
        .run(&block, host)
        .expect_err("a host with no helpers says so");
    assert_eq!(err, Error::Unimplemented("an IR helper call"));
}

#[test]
fn the_defaulted_fence_is_a_real_host_fence_and_not_an_error() {
    // The default used to be an empty body, on the argument that a host
    // with one thread of guest execution has nothing to order. It is a
    // `SeqCst` fence now — see `IrHost::fence` — and what is asserted here
    // is the shape of that: a host that overrides nothing still runs a
    // block containing `Opcode::FENCE` to its exit. The fence's *effect*
    // is not assertable from inside one thread, which is what
    // `tests/memory_model_litmus.rs` exists for.
    let mut b = started();
    b.emit_raw(Opcode::FENCE, Type::I64, None, None, &[], None, None, 0);
    b.exit_tb();

    struct Bare;
    impl IrHost for Bare {
        fn read_slot(&mut self, _: RegSlot) -> u128 {
            0
        }
        fn write_slot(&mut self, _: RegSlot, _: u128) {}
        fn load(&mut self, _: &MemOp, _: u64) -> MemResult<u64> {
            Err(BusError::Unassigned)
        }
        fn store(&mut self, _: &MemOp, _: u64, _: u64) -> MemResult {
            Err(BusError::Unassigned)
        }
        fn charge(&mut self, _: u64) {}
        fn insn_start(&mut self, _: &InsnStart) {}
    }

    let block = b.finish();
    verify(&block).expect("a bare fence is a well-formed block");
    let mut bare = Bare;
    let host: &mut dyn IrHost = &mut bare;
    let outcome = Interp::new()
        .run(&block, host)
        .expect("the defaulted fence is not an error");
    assert_eq!(outcome, Outcome::Exit);
}

#[test]
fn an_op_this_backend_does_not_lower_is_reported_rather_than_guessed() {
    // `phi` is real and required — superblocks span branches — but nothing
    // in an instruction records which predecessor each operand came from,
    // so it cannot be executed rather than merely being unimplemented.
    let mut b = started();
    let a = b.imm(Type::I32, Const::Int(1));
    let merged = b.temp(Type::I32);
    b.emit_raw(
        Opcode::PHI,
        Type::I32,
        Some(merged),
        None,
        &[a, a],
        None,
        None,
        0,
    );
    b.exit_tb();
    let (_, outcome) = run(b, &mut Host::default());
    assert_eq!(
        outcome,
        Outcome::Unsupported {
            op: Opcode::PHI,
            at: 2
        }
    );

    // And an opcode from beyond the defined set, which is the whole point of
    // the extensible-enumeration pattern.
    let mut b = started();
    b.emit_void(Opcode(0xfff), Type::I32, &[]);
    b.exit_tb();
    let (_, outcome) = run(b, &mut Host::default());
    assert_eq!(
        outcome,
        Outcome::Unsupported {
            op: Opcode(0xfff),
            at: 1
        }
    );
}

#[test]
fn a_malformed_block_is_a_message_and_not_a_panic() {
    // The fuzz targets run unverified blocks through here, so every bad
    // shape has to come back as an error naming the instruction.
    let mut b = started();
    let a = b.imm(Type::I32, Const::Int(1));
    let _ = b.emit(Opcode::ADD, Type::I32, &[a]);
    b.exit_tb();
    let block = b.finish();
    let err = Interp::new()
        .run(&block, &mut Host::default())
        .expect_err("too few operands");
    assert!(
        format!("{err}").contains("too few source operands"),
        "{err}"
    );

    // A backward branch that never stops.
    let mut b = started();
    let taken = b.imm(Type::I1, Const::Int(1));
    let here = b.next_index();
    b.emit_raw(
        Opcode::BRCOND,
        Type::I1,
        None,
        None,
        &[taken],
        None,
        None,
        here as u32,
    );
    b.exit_tb();
    let block = b.finish();
    let err = Interp::new()
        .run(&block, &mut Host::default())
        .expect_err("a block that never terminates");
    assert!(format!("{err}").contains("did not terminate"), "{err}");
}

#[test]
fn float_types_may_be_carried_but_not_added() {
    let mut b = started();
    // Carrying is fine — a helper call takes and returns these.
    let bits = b.imm(Type::F64, Const::F64Bits(0x7ff0_0000_0000_0001));
    let copied = b.unary(Opcode::MOV, Type::F64, bits);
    b.exit_tb();
    let (i, _) = run(b, &mut Host::default());
    assert_eq!(i.temp_value(copied), Some(0x7ff0_0000_0000_0001));

    let mut b = started();
    let x = b.imm(Type::F64, Const::F64Bits(1));
    let _ = b.binary(Opcode::ADD, Type::F64, x, x);
    b.exit_tb();
    let (_, outcome) = try_run(b, &mut Host::default());
    let err = outcome.expect_err("the IR never does float arithmetic");
    assert!(format!("{err}").contains("non-integer type"), "{err}");
}

#[test]
fn the_bitfield_payload_survives_a_round_trip() {
    assert_eq!(bitfield_parts(bitfield_aux(8, 8)), (8, 8));
    assert_eq!(bitfield_parts(bitfield_aux(0, 128)), (0, 128));
    assert_eq!(bitfield_parts(bitfield_aux(63, 1)), (63, 1));
}

#[test]
fn a_bitfield_that_leaves_its_type_is_rejected() {
    let mut b = started();
    let a = b.imm(Type::I32, Const::Int(0));
    let out = b.temp(Type::I32);
    b.emit_raw(
        Opcode::EXTRACT,
        Type::I32,
        Some(out),
        None,
        &[a],
        None,
        None,
        bitfield_aux(24, 16),
    );
    b.exit_tb();
    let (_, outcome) = try_run(b, &mut Host::default());
    let err = outcome.expect_err("the field runs off the end of the type");
    assert!(format!("{err}").contains("does not fit"), "{err}");
}
