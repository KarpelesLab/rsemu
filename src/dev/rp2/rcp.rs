//! The RP2350's **redundancy coprocessor** (`rp.rcp`, coprocessor 7 of each
//! Cortex-M33). Its siblings are [`dcp`](super::dcp) (coprocessors 4 and 5)
//! and [`gpioc`](super::gpioc) (coprocessor 0), which borrow this module's
//! [`Encoding`].
//!
//! It is not memory-mapped. It is reached by coprocessor instructions and
//! attaches to a core through `cpu::arm::v7m::coproc` — `cp7 = rcp` on the
//! core's object — so the `Coprocessor` implementation here exists only in a
//! build with `cpu-arm-v7m`; without it the class still builds, and nothing
//! can issue it an instruction.
//!
//! # The redundancy coprocessor
//!
//! Hardware-checked assertions for the boot ROM (datasheet §3.6.3): stack
//! canaries derived from a per-boot salt, a sequence counter, checks that a
//! word is one of the two valid boolean patterns, and a panic. Nearly every
//! boot ROM function executes some, so the ROM does not run without it.
//!
//! One object models **both** cores' instances, because they are not
//! independent: core 0 writes core 1's salt (`rcp_salt_core1`) while core 1
//! polls `rcp_canary_status` for it, and a fault on either is a fault on
//! both. Which instance an instruction addresses is the issuing processor —
//! `processors = [cpu0, cpu1]`, resolved to requester ids at bind time, as
//! `arm.mpcore` banks its registers; an instruction from anything else is
//! core 0's.
//!
//! ## Instructions
//!
//! Decoded by exact match against §3.6.3.7's listing; the `2` form of each
//! (no pseudorandom delay) is the same instruction. Anything else on
//! coprocessor 7 — `MRRC`, a wrong parity bit, a non-zero field that should
//! be zero — is an RCP fault. (§3.6.3.3 words the parity rule as "even";
//! every opcode in §3.6.3.7 and in pico-sdk's `hardware/rcp.h` has
//! `popcount(opc1)` plus the parity bit **odd**. Matching the listing
//! sidesteps the question.)
//!
//! | Instruction | Encoding | Does |
//! | --- | --- | --- |
//! | `rcp_salt_core0`/`1` | `MCRR p7, #8, Rt, Rt2, c0`/`c1` | assert that core's salt invalid; write it (`Rt` low); mark valid |
//! | `rcp_canary_status` | `MRC p7, #1, Rt, c0, c0, #0` | `0xA500A500` if this core's salt is valid, else `0x00C300C3` |
//! | `rcp_canary_get` | `MRC p7, #0, Rt, CRn, CRm, #1` | the canary for tag `CRn:CRm` |
//! | `rcp_canary_check` | `MCR p7, #0, Rt, CRn, CRm, #1` | assert `Rt` is that canary |
//! | `rcp_bvalid` / `btrue` / `bfalse` | `MCR p7, #1`/`#2`/`#3, Rt, c0, c0, #0`/`#0`/`#1` | assert `Rt` valid / true / false |
//! | `rcp_b2valid` / `b2and` / `b2or` | `MCRR p7, #0`/`#1`/`#2, Rt, Rt2, c8`/`c0`/`c0` | both valid / both true / both valid and one true |
//! | `rcp_bxorvalid` / `bxortrue` / `bxorfalse` | `MCRR p7, #3`/`#4`/`#5, Rt, Rt2, c8`/`c0`/`c8` | the same of `Rt ^ Rt2` |
//! | `rcp_ivalid` / `iequal` | `MCRR p7, #6`/`#7, Rt, Rt2, c8`/`c0` | `Rt ^ Rt2 == 0x96009600` / `Rt == Rt2` |
//! | `rcp_random_byte` | `MRC p7, #2, Rt, c0, c0, #0` | eight bits of the PRNG, which it advances |
//! | `rcp_count_set` | `MCR p7, #4, r0, CRn, CRm, #0` | counter = `CRn:CRm` |
//! | `rcp_count_check` | `MCR p7, #5, r0, CRn, CRm, #1` | assert counter == `CRn:CRm`; counter += 1, modulo 256 |
//! | `rcp_panic` | `CDP p7, #0, c0, c0, c0, #1` | fault, and never complete |
//!
//! True is `0xA500A500` and false `0x00C300C3`; every other word is invalid.
//! Until a core's salt is valid, only `rcp_canary_status` and the two salt
//! writes are legal on it and anything else faults; writing a salt that is
//! already valid faults too (§3.6.3.1).
//!
//! The canary (§3.6.3.5, from the bullet list — the C listing beside it is
//! typeset with an operator missing): bits 7:0 zero; 15:8 `salt[7:0] ^
//! (salt[31:24] & tag)`; 23:16 `salt[15:8] ^ (salt[39:32] & !tag)`; 31:24
//! `salt[23:16] ^ tag`.
//!
//! The PRNG (§3.6.3.6) lives in the salt's bits 63:40: four LFSRs of 4, 5, 7
//! and 8 bits with taps `0xC`, `0x14`, `0x60` and `0xB4`, each shifting the
//! parity of `state & taps` into its low bit (a one, from the all-zero
//! state), and an output byte each of whose bits is six state bits XORed
//! with the majority of three more (Table 119). It steps for
//! `rcp_random_byte` and for every instruction issued in its delaying form.
//! The datasheet does not say whether the output is taken before or after
//! the step; here it is taken before. **The delay itself is not modelled**:
//! it is 0–127 cycles of timing and nothing reads it.
//!
//! ## Faults
//!
//! On hardware an RCP fault asserts that core's NMI until the processor is
//! reset, makes every later RCP instruction stall its coprocessor port for
//! good, and does both to the other core as well (§3.6.3.4). `rcp_panic`
//! stalls first and asserts NMI only if an interrupt abandons the stalled
//! access. Here:
//!
//! - a failed assertion or an invalid instruction latches the fault on both
//!   cores and raises both `nmi0` and `nmi1`; the instruction that failed
//!   completes, and the NMI is taken at the next instruction boundary;
//! - once latched, every RCP instruction on either core stalls: the core
//!   issues it again each cycle, taking any exception due in between;
//! - `rcp_panic` latches the fault and stalls. The NMI is raised at once
//!   rather than when an interrupt arrives — a panic with interrupts off
//!   would otherwise spin with nothing to show for it.
//!
//! The boot ROM's NMI vector is a `BKPT` followed by `rcp_panic`, so with
//! `nmi0`/`nmi1` wired the core ends locked up at that address, and without
//! them it spins on the faulting instruction; either way it has stopped.
//! **The first fault is recorded** — which core, the address of the
//! instruction, what it was and its operands — and [`Rcp::fault`] returns
//! it; a `std` build also prints it to standard error, once, because a boot
//! that stops here is otherwise indistinguishable from one that hangs.
//!
//! ## Reset
//!
//! The salts, counters and the fault latch are cleared by any reset of the
//! device and by a rising edge on its `reset` input, which also releases the
//! NMIs. The datasheet says a fault lasts "until a warm reset of the
//! processor" and does not say which reset domain clears a salt; the boot
//! ROM skips salting when it finds one valid ("re-entered under debugger
//! control"), so either answer boots. Wire `reset` to whatever resets the
//! processors.
//!
//! ## Non-secure access
//!
//! §3.6.3.2: from Non-secure state reads return zero, writes and checks do
//! nothing, an invalid instruction is UNDEFINED rather than a fault, and the
//! PRNG does not step. Implemented as written, and unexercised — the cores
//! this is attached to stay in Secure state. A core modelled *without* the
//! Security Extension presents every instruction as Non-secure, so the RCP
//! belongs on a `security = "secure-only"` part.
//!
//! # Sources
//!
//! RP2350 datasheet §3.6.3; pico-sdk (BSD-3-Clause)
//! `hardware_rcp/include/hardware/rcp.h` for the encodings;
//! pico-bootrom-rp2350 (BSD-3-Clause) for the order the boot
//! ROM uses them in. No emulator source of any licence was consulted
//! (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::RequesterId;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const RCP_CLASS: &str = "rp.rcp";
const STATE_VERSION: u32 = 1;

/// How many processors, and so RCP instances, an RP2350 has.
pub const CORES: usize = 2;

/// The valid boolean "true".
pub const TRUE: u32 = 0xa500_a500;
/// The valid boolean "false".
pub const FALSE: u32 = 0x00c3_00c3;
/// What `rcp_ivalid` requires its two operands to differ by.
pub const IVALID_XOR: u32 = 0x9600_9600;

/// Which coprocessor instruction form an encoding is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Form {
    /// `MCR`.
    Mcr,
    /// `MRC`.
    Mrc,
    /// `MCRR`.
    Mcrr,
    /// `MRRC`.
    Mrrc,
    /// `CDP`.
    Cdp,
}

/// The fields of a coprocessor instruction the RCP decodes. A field the form
/// does not have is zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Encoding {
    /// The form.
    pub form: Form,
    /// `opc1`.
    pub opc1: u8,
    /// `opc2`.
    pub opc2: u8,
    /// `CRn`.
    pub crn: u8,
    /// `CRm`.
    pub crm: u8,
    /// `CRd` (`CDP`).
    pub crd: u8,
}

/// An RCP instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Op {
    /// `rcp_salt_core0` / `rcp_salt_core1`: write that core's salt.
    Salt(u8),
    /// `rcp_canary_status`.
    CanaryStatus,
    /// `rcp_canary_get` for a tag.
    CanaryGet(u8),
    /// `rcp_canary_check` for a tag.
    CanaryCheck(u8),
    /// `rcp_bvalid`.
    BValid,
    /// `rcp_btrue`.
    BTrue,
    /// `rcp_bfalse`.
    BFalse,
    /// `rcp_b2valid`.
    B2Valid,
    /// `rcp_b2and`.
    B2And,
    /// `rcp_b2or`.
    B2Or,
    /// `rcp_bxorvalid`.
    BXorValid,
    /// `rcp_bxortrue`.
    BXorTrue,
    /// `rcp_bxorfalse`.
    BXorFalse,
    /// `rcp_ivalid`.
    IValid,
    /// `rcp_iequal`.
    IEqual,
    /// `rcp_random_byte`.
    RandomByte,
    /// `rcp_count_set` to a value.
    CountSet(u8),
    /// `rcp_count_check` against a value.
    CountCheck(u8),
    /// `rcp_panic`.
    Panic,
}

impl Op {
    /// Decode an instruction on coprocessor 7, or `None` for one the RCP
    /// does not have — which, executed in Secure state, is a fault.
    #[must_use]
    pub const fn decode(e: Encoding) -> Option<Op> {
        let tag = (e.crn << 4) | (e.crm & 0xf);
        let untagged = e.crn == 0 && e.crm == 0;
        Some(match (e.form, e.opc1, e.opc2) {
            (Form::Mcrr, 8, _) if e.crm == 0 => Op::Salt(0),
            (Form::Mcrr, 8, _) if e.crm == 1 => Op::Salt(1),
            (Form::Mcrr, 0, _) if e.crm == 8 => Op::B2Valid,
            (Form::Mcrr, 1, _) if e.crm == 0 => Op::B2And,
            (Form::Mcrr, 2, _) if e.crm == 0 => Op::B2Or,
            (Form::Mcrr, 3, _) if e.crm == 8 => Op::BXorValid,
            (Form::Mcrr, 4, _) if e.crm == 0 => Op::BXorTrue,
            (Form::Mcrr, 5, _) if e.crm == 8 => Op::BXorFalse,
            (Form::Mcrr, 6, _) if e.crm == 8 => Op::IValid,
            (Form::Mcrr, 7, _) if e.crm == 0 => Op::IEqual,
            (Form::Mrc, 1, 0) if untagged => Op::CanaryStatus,
            (Form::Mrc, 0, 1) => Op::CanaryGet(tag),
            (Form::Mrc, 2, 0) if untagged => Op::RandomByte,
            (Form::Mcr, 0, 1) => Op::CanaryCheck(tag),
            (Form::Mcr, 1, 0) if untagged => Op::BValid,
            (Form::Mcr, 2, 0) if untagged => Op::BTrue,
            (Form::Mcr, 3, 1) if untagged => Op::BFalse,
            (Form::Mcr, 4, 0) => Op::CountSet(tag),
            (Form::Mcr, 5, 1) => Op::CountCheck(tag),
            (Form::Cdp, 0, 1) if untagged && e.crd == 0 => Op::Panic,
            _ => return None,
        })
    }

    /// The pico-sdk macro name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Op::Salt(0) => "rcp_salt_core0",
            Op::Salt(_) => "rcp_salt_core1",
            Op::CanaryStatus => "rcp_canary_status",
            Op::CanaryGet(_) => "rcp_canary_get",
            Op::CanaryCheck(_) => "rcp_canary_check",
            Op::BValid => "rcp_bvalid",
            Op::BTrue => "rcp_btrue",
            Op::BFalse => "rcp_bfalse",
            Op::B2Valid => "rcp_b2valid",
            Op::B2And => "rcp_b2and",
            Op::B2Or => "rcp_b2or",
            Op::BXorValid => "rcp_bxorvalid",
            Op::BXorTrue => "rcp_bxortrue",
            Op::BXorFalse => "rcp_bxorfalse",
            Op::IValid => "rcp_ivalid",
            Op::IEqual => "rcp_iequal",
            Op::RandomByte => "rcp_random_byte",
            Op::CountSet(_) => "rcp_count_set",
            Op::CountCheck(_) => "rcp_count_check",
            Op::Panic => "rcp_panic",
        }
    }
}

/// Why the RCP faulted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cause {
    /// An instruction the RCP does not have.
    Invalid(Encoding),
    /// An instruction other than a status read or a salt write, before this
    /// core's salt was valid.
    Unsalted(Op),
    /// A salt write to a core whose salt was already valid.
    Resalted(Op),
    /// An assertion that did not hold. `expected` is the canary or the
    /// counter the operand was compared with, where there is one.
    Failed {
        /// The instruction.
        op: Op,
        /// What it was compared with, for a canary or a count check.
        expected: Option<u32>,
    },
    /// `rcp_panic`.
    Panic,
}

/// The first RCP fault since reset: the diagnostic for a boot that stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fault {
    /// Which core's instruction.
    pub core: u8,
    /// The address of the instruction.
    pub pc: u32,
    /// What went wrong.
    pub cause: Cause,
    /// The operands: `Rt` in the low word, `Rt2` in the high.
    pub data: u64,
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "RCP fault on core {} at pc {:#010x}: ", self.core, self.pc)?;
        let (lo, hi) = (self.data as u32, (self.data >> 32) as u32);
        match self.cause {
            Cause::Invalid(e) => write!(
                f,
                "invalid coprocessor 7 instruction ({:?} opc1={} CRn={} CRm={} opc2={})",
                e.form, e.opc1, e.crn, e.crm, e.opc2
            ),
            Cause::Unsalted(op) => {
                write!(f, "{} before this core's salt was written", op.name())
            }
            Cause::Resalted(op) => write!(f, "{} with that salt already valid", op.name()),
            Cause::Failed { op, expected } => {
                write!(f, "{} failed, Rt={lo:#010x} Rt2={hi:#010x}", op.name())?;
                match (op, expected) {
                    (Op::CanaryCheck(tag), Some(want)) => {
                        write!(f, ", canary for tag {tag:#04x} is {want:#010x}")
                    }
                    (Op::CountCheck(n), Some(have)) => {
                        write!(f, ", checked {n:#04x} with the counter at {have:#04x}")
                    }
                    _ => Ok(()),
                }
            }
            Cause::Panic => f.write_str("rcp_panic"),
        }
    }
}

/// What the RCP did with an instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// Completed; the value is what a read returns.
    Done(u32),
    /// UNDEFINED: an invalid instruction from Non-secure state.
    Undefined,
    /// Held: the fault latch is set and the instruction never completes.
    Stall,
}

/// One core's RCP instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct CoreState {
    /// The salt. Bits 63:40 are the PRNG's state and change as it steps.
    salt: u64,
    valid: bool,
    count: u8,
    faulted: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    cores: [CoreState; CORES],
    /// The first fault. Diagnostic: in no snapshot.
    first: Option<Fault>,
}

/// The canary for `tag` under `salt` (§3.6.3.5).
#[must_use]
pub const fn canary(salt: u64, tag: u8) -> u32 {
    let lo = salt as u8 ^ ((salt >> 24) as u8 & tag);
    let mid = (salt >> 8) as u8 ^ ((salt >> 32) as u8 & !tag);
    let hi = (salt >> 16) as u8 ^ tag;
    ((hi as u32) << 24) | ((mid as u32) << 16) | ((lo as u32) << 8)
}

/// The PRNG's output byte for a 24-bit state (§3.6.3.6, Table 119).
#[must_use]
pub const fn prng_output(state: u32) -> u8 {
    /// Per output bit, 7 down to 0: the six XOR taps and the three
    /// majority taps.
    const TAPS: [([u8; 6], [u8; 3]); 8] = [
        ([7, 17, 6, 16, 13, 8], [9, 12, 21]),
        ([14, 21, 19, 6, 16, 13], [4, 14, 6]),
        ([7, 5, 2, 18, 11, 1], [18, 14, 7]),
        ([4, 19, 17, 0, 18, 7], [18, 11, 3]),
        ([23, 12, 7, 16, 14, 5], [17, 3, 15]),
        ([15, 13, 20, 21, 8, 12], [7, 22, 9]),
        ([4, 16, 11, 18, 9, 6], [14, 21, 16]),
        ([11, 3, 4, 19, 10, 14], [1, 2, 9]),
    ];
    let mut out = 0u8;
    let mut row = 0;
    while row < 8 {
        let (xor, maj) = TAPS[row];
        let mut bit = 0u32;
        let mut k = 0;
        while k < 6 {
            bit ^= (state >> xor[k]) & 1;
            k += 1;
        }
        let votes =
            ((state >> maj[0]) & 1) + ((state >> maj[1]) & 1) + ((state >> maj[2]) & 1);
        bit ^= (votes >= 2) as u32;
        out |= (bit as u8) << (7 - row);
        row += 1;
    }
    out
}

/// One step of the four LFSRs in a 24-bit state (§3.6.3.6).
#[must_use]
pub const fn prng_step(state: u32) -> u32 {
    /// One LFSR of `width` bits at `shift`: the parity of `state & taps`
    /// goes into the low bit, or a one from the all-zero state.
    const fn lfsr(state: u32, shift: u32, width: u32, taps: u32) -> u32 {
        let mask = (1 << width) - 1;
        let s = (state >> shift) & mask;
        let feed = if s == 0 {
            1
        } else {
            (s & taps).count_ones() & 1
        };
        (((s << 1) | feed) & mask) << shift
    }
    lfsr(state, 20, 4, 0xc) | lfsr(state, 15, 5, 0x14) | lfsr(state, 8, 7, 0x60)
        | lfsr(state, 0, 8, 0xb4)
}

const fn is_bool(v: u32) -> bool {
    v == TRUE || v == FALSE
}

/// What both the device and the handle a core holds share.
#[derive(Debug)]
struct Shared {
    state: Mutex<State>,
    /// Which requester each core's instructions carry; see the module docs.
    owners: [AtomicU32; CORES],
    nmi: [Mutex<Option<WireSource>>; CORES],
}

impl Shared {
    fn new() -> Shared {
        Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            owners: [const { AtomicU32::new(RequesterId::ANONYMOUS.0) }; CORES],
            nmi: [const { Mutex::with_rank(LockRank::WIRE, None) }; CORES],
        }
    }

    fn core_of(&self, requester: RequesterId) -> usize {
        if requester == RequesterId::ANONYMOUS {
            return 0;
        }
        self.owners
            .iter()
            .position(|o| o.load(Ordering::Relaxed) == requester.0)
            .unwrap_or(0)
    }

    /// Drive both NMI outputs to what the fault latches say. **No lock
    /// held.**
    fn publish(&self) {
        let state = *self.state.lock();
        for (core, out) in self.nmi.iter().enumerate() {
            let source = out.lock().clone();
            if let Some(source) = source {
                source.set(Level::from_bool(state.cores[core].faulted));
            }
        }
    }

    fn clear(&self) {
        *self.state.lock() = State::default();
        self.publish();
    }

    /// Execute one instruction; see [`Rcp::execute`].
    fn execute(
        &self,
        core: usize,
        encoding: Encoding,
        delayed: bool,
        data: u64,
        secure: bool,
        pc: u32,
    ) -> Outcome {
        let core = core.min(CORES - 1);
        let op = Op::decode(encoding);
        if !secure {
            // §3.6.3.2: no faults, no data, no delay.
            return if op.is_some() {
                Outcome::Done(0)
            } else {
                Outcome::Undefined
            };
        }
        let (outcome, raised) = {
            let mut state = self.state.lock();
            if state.cores[core].faulted {
                return Outcome::Stall;
            }
            let (outcome, cause) = Self::run(&mut state, core, op, encoding, delayed, data);
            if let Some(cause) = cause {
                for instance in &mut state.cores {
                    instance.faulted = true;
                }
                if state.first.is_none() {
                    let fault = Fault {
                        core: core as u8,
                        pc,
                        cause,
                        data,
                    };
                    state.first = Some(fault);
                    #[cfg(feature = "std")]
                    std::eprintln!("rsemu: rp.rcp: {fault}");
                }
            }
            (outcome, cause.is_some())
        };
        if raised {
            self.publish();
        }
        outcome
    }

    /// The instruction itself, on a core that has not faulted: what it
    /// returns, and why it faulted if it did.
    fn run(
        state: &mut State,
        core: usize,
        op: Option<Op>,
        encoding: Encoding,
        delayed: bool,
        data: u64,
    ) -> (Outcome, Option<Cause>) {
        let Some(op) = op else {
            return (Outcome::Done(0), Some(Cause::Invalid(encoding)));
        };
        let (rt, rt2) = (data as u32, (data >> 32) as u32);
        match op {
            Op::Salt(target) => {
                let target = &mut state.cores[usize::from(target)];
                if target.valid {
                    return (Outcome::Done(0), Some(Cause::Resalted(op)));
                }
                target.salt = data;
                target.valid = true;
                return (Outcome::Done(0), None);
            }
            Op::CanaryStatus => {
                let value = if state.cores[core].valid { TRUE } else { FALSE };
                return (Outcome::Done(value), None);
            }
            _ => {}
        }
        let me = &mut state.cores[core];
        if !me.valid {
            return (Outcome::Done(0), Some(Cause::Unsalted(op)));
        }
        if op == Op::Panic {
            return (Outcome::Stall, Some(Cause::Panic));
        }
        // The PRNG steps for a delayed instruction and for a random byte,
        // which is never delayed. The byte is the output before the step.
        let prng = (me.salt >> 40) as u32;
        if delayed || op == Op::RandomByte {
            me.salt = (me.salt & ((1 << 40) - 1)) | (u64::from(prng_step(prng)) << 40);
        }
        let mut expected = None;
        let mut value = 0;
        let ok = match op {
            Op::CanaryGet(tag) => {
                value = canary(me.salt, tag);
                true
            }
            Op::CanaryCheck(tag) => {
                let want = canary(me.salt, tag);
                expected = Some(want);
                rt == want
            }
            Op::BValid => is_bool(rt),
            Op::BTrue => rt == TRUE,
            Op::BFalse => rt == FALSE,
            Op::B2Valid => is_bool(rt) && is_bool(rt2),
            Op::B2And => rt == TRUE && rt2 == TRUE,
            Op::B2Or => is_bool(rt) && is_bool(rt2) && (rt == TRUE || rt2 == TRUE),
            Op::BXorValid => is_bool(rt ^ rt2),
            Op::BXorTrue => rt ^ rt2 == TRUE,
            Op::BXorFalse => rt ^ rt2 == FALSE,
            Op::IValid => rt ^ rt2 == IVALID_XOR,
            Op::IEqual => rt == rt2,
            Op::RandomByte => {
                value = u32::from(prng_output(prng));
                true
            }
            Op::CountSet(n) => {
                me.count = n;
                true
            }
            Op::CountCheck(n) => {
                let have = me.count;
                expected = Some(u32::from(have));
                me.count = have.wrapping_add(1);
                have == n
            }
            Op::Salt(_) | Op::CanaryStatus | Op::Panic => true,
        };
        if ok {
            (Outcome::Done(value), None)
        } else {
            (Outcome::Done(0), Some(Cause::Failed { op, expected }))
        }
    }
}

/// The `rp.rcp` device: both cores' redundancy coprocessors.
#[derive(Debug)]
pub struct Rcp {
    shared: Arc<Shared>,
    /// The machine-file paths of the processors, core 0 first.
    processors: Vec<String>,
    /// The `reset` input, kept alive for the net that holds it weakly.
    pins: Mutex<Vec<Arc<ResetPin>>>,
}

impl Rcp {
    /// Build one from machine-description properties.
    ///
    /// # Errors
    ///
    /// If `processors` is not a list of at most two links, or a property
    /// nothing here accepts was given.
    pub fn new(props: &Props) -> Result<Rcp> {
        let mut r = props.reader();
        let processors = match r.optional_list("processors")? {
            Some(list) => list
                .iter()
                .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                .collect::<Result<Vec<String>>>()?,
            None => Vec::new(),
        };
        r.finish()?;
        if processors.len() > CORES {
            return Err(Error::Property(alloc::format!(
                "`processors` names {} processors and an RP2350 has {CORES}",
                processors.len()
            )));
        }
        Ok(Rcp {
            shared: Arc::new(Shared::new()),
            processors,
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        })
    }

    /// Say that `requester`'s instructions are core `core`'s. Returns
    /// `false` for a core there is not, or an anonymous requester.
    pub fn attach_processor(&self, core: usize, requester: RequesterId) -> bool {
        if core >= CORES || requester == RequesterId::ANONYMOUS {
            return false;
        }
        self.shared.owners[core].store(requester.0, Ordering::Relaxed);
        true
    }

    /// Which core `requester`'s instructions belong to: the one it was
    /// attached as, and core 0 for anything else.
    #[must_use]
    pub fn core_of(&self, requester: RequesterId) -> usize {
        self.shared.core_of(requester)
    }

    /// Execute one coprocessor-7 instruction issued by `core`.
    ///
    /// `delayed` is the form without the `2` suffix, which steps the PRNG;
    /// `data` is `Rt` in the low word and `Rt2` in the high; `pc` is only
    /// recorded, for [`Rcp::fault`].
    pub fn execute(
        &self,
        core: usize,
        encoding: Encoding,
        delayed: bool,
        data: u64,
        secure: bool,
        pc: u32,
    ) -> Outcome {
        self.shared
            .execute(core, encoding, delayed, data, secure, pc)
    }

    /// The first fault since reset, if there has been one.
    #[must_use]
    pub fn fault(&self) -> Option<Fault> {
        self.shared.state.lock().first
    }

    /// Whether `core`'s fault latch is set, and so its NMI asserted.
    #[must_use]
    pub fn faulted(&self, core: usize) -> bool {
        self.shared.state.lock().cores[core.min(CORES - 1)].faulted
    }

    /// Whether `core`'s salt is valid.
    #[must_use]
    pub fn salted(&self, core: usize) -> bool {
        self.shared.state.lock().cores[core.min(CORES - 1)].valid
    }
}

/// The `reset` input: a rising edge clears both instances.
#[derive(Debug)]
pub struct ResetPin {
    shared: Arc<Shared>,
    inputs: FanIn,
}

impl WireSink for ResetPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        let was = self.inputs.resolve(Resolve::Or).is_high();
        self.inputs.set(src, level);
        if !was && self.inputs.resolve(Resolve::Or).is_high() {
            self.shared.clear();
        }
    }
}

impl Device for Rcp {
    fn class(&self) -> &'static DeviceClass {
        &RCP
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.clear();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.shared.state.lock();
        for core in state.cores {
            w.write_u64(core.salt)?;
            w.write_bool(core.valid)?;
            w.write_u8(core.count)?;
            w.write_bool(core.faulted)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::default();
        for core in &mut state.cores {
            core.salt = r.read_u64()?;
            core.valid = r.read_bool()?;
            core.count = r.read_u8()?;
            core.faulted = r.read_bool()?;
        }
        *self.shared.state.lock() = state;
        self.shared.publish();
        Ok(())
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let core = match port {
            "nmi0" => 0,
            "nmi1" => 1,
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: "an RCP drives `nmi0` and `nmi1`".to_string(),
                });
            }
        };
        *self.shared.nmi[core].lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.publish();
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port != "reset" {
            return None;
        }
        let pin = Arc::new(ResetPin {
            shared: Arc::clone(&self.shared),
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    #[cfg(feature = "cpu-arm-v7m")]
    fn export(&self, which: crate::core::device::ExportId) -> Option<crate::core::device::Export> {
        use crate::cpu::arm::v7m::coproc::{COPROCESSOR, Coprocessor, CoprocessorPort};
        (which == COPROCESSOR).then(|| {
            let port = Arc::clone(&self.shared) as Arc<dyn Coprocessor>;
            crate::core::device::Export::Opaque(Arc::new(CoprocessorPort(port)))
        })
    }
}

impl Instance for Rcp {
    /// Resolve `processors` to requester ids, as `arm.mpcore` does.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        for (core, path) in self.processors.iter().enumerate() {
            let peer = ctx.peer(path)?;
            if !self.attach_processor(core, peer.requester()) {
                return Err(Error::Config {
                    at: ctx.path().to_string(),
                    message: alloc::format!(
                        "`processors` names `{path}` for core {core}, which issues no accesses \
                         of its own to tell it by"
                    ),
                });
            }
        }
        Ok(())
    }
}

#[cfg(feature = "cpu-arm-v7m")]
mod port {
    //! The cores' side: `cpu::arm::v7m::coproc`.

    use super::{Encoding, Form, Outcome, Shared};
    use crate::cpu::arm::v7m::coproc::{Coprocessor, CpAccess, CpInsn, CpKind, CpResult};

    fn encoding(insn: &CpInsn) -> Encoding {
        Encoding {
            form: match insn.kind {
                CpKind::Mcr => Form::Mcr,
                CpKind::Mrc => Form::Mrc,
                CpKind::Mcrr => Form::Mcrr,
                CpKind::Mrrc => Form::Mrrc,
                CpKind::Cdp => Form::Cdp,
            },
            opc1: insn.opc1,
            opc2: insn.opc2,
            crn: insn.crn,
            crm: insn.crm,
            crd: insn.crd,
        }
    }

    impl Coprocessor for Shared {
        fn execute(&self, access: &CpAccess) -> CpResult {
            let core = self.core_of(access.requester);
            let outcome = Shared::execute(
                self,
                core,
                encoding(&access.insn),
                !access.insn.two,
                access.data,
                access.secure,
                access.pc,
            );
            match outcome {
                Outcome::Done(value) => CpResult::Done(u64::from(value)),
                Outcome::Undefined => CpResult::Undefined,
                Outcome::Stall => CpResult::Stall,
            }
        }
    }

}

/// The `rp.rcp` device class.
pub static RCP: DeviceClass = DeviceClass {
    name: RCP_CLASS,
    version: STATE_VERSION,
    summary: "RP2350 redundancy coprocessor (CP7) for both Cortex-M33 cores: salts, canaries, sequence counter, checked booleans, panic",
    properties: &[PropertySpec {
        name: "processors",
        kind: ValueKind::List,
        required: false,
        summary: "the two processors, core 0 first, so each one's instructions reach its own instance (default: everything is core 0)",
    }],
    construct: |props| Ok(Box::new(Rcp::new(props)?)),
};

/// Add [`RCP`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&RCP)
}

/// Bind [`RCP`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(RCP_CLASS, |props| Ok(Arc::new(Rcp::new(props)?)))
}

/// What the validator should know about `rp.rcp`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(RCP_CLASS)
            .prop(PropSchema::new("processors", ValueKind::List))
            .port("nmi0", PortDir::Out)
            .port("nmi1", PortDir::Out)
            .port("reset", PortDir::In),
    ]
}

#[cfg(test)]
mod tests;
