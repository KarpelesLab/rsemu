//! The RP2350's coprocessors: the **redundancy coprocessor** (`rp.rcp`,
//! coprocessor 7 of each Cortex-M33), and a stub of the double-precision
//! coprocessor (`rp.dcp`, coprocessors 4 and 5).
//!
//! Neither is memory-mapped. Each is reached by coprocessor instructions and
//! attaches to a core through `cpu::arm::v7m::coproc` — `cp7 = rcp` on the
//! core's object — so the `Coprocessor` implementations here exist only in a
//! build with `cpu-arm-v7m`; without it the classes still build, and nothing
//! can issue them an instruction.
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
//! # The double-precision coprocessor: a stub
//!
//! `rp.dcp` answers **one** instruction: `MRC p4, #0, Rt, c0, c0, #1`
//! (`RCMP`, "read processed status", and its non-delaying twin `PCMP`),
//! which pico-sdk's `runtime_init_per_core_enable_coprocessors` executes
//! once per core at start-up to clear the "engaged" flag, discarding the
//! result. It returns zero. The datasheet (§3.6.2) names the instruction and
//! does not give the format of the processed status, so zero is a
//! placeholder for a value nothing reads, not a claim about hardware.
//! Everything else on coprocessors 4 and 5 is UNDEFINED: there is no
//! arithmetic here, and firmware built to use the DCP for `double` maths
//! takes a UsageFault at its first operation rather than computing garbage.
//! It has no state.
//!
//! # Sources
//!
//! RP2350 datasheet §3.6.2 (DCP) and §3.6.3 (RCP); pico-sdk (BSD-3-Clause)
//! `hardware_rcp/include/hardware/rcp.h` and `hardware_dcp` for the
//! encodings, and `pico_runtime_init/runtime_init.c` for the one DCP
//! instruction; pico-bootrom-rp2350 (BSD-3-Clause) for the order the boot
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
const DCP_CLASS: &str = "rp.dcp";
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

    use super::{Dcp, Encoding, Form, Outcome, Shared};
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

    impl Coprocessor for Dcp {
        fn execute(&self, access: &CpAccess) -> CpResult {
            if Dcp::is_rcmp(encoding(&access.insn)) {
                CpResult::Done(0)
            } else {
                CpResult::Undefined
            }
        }
    }
}

/// The `rp.dcp` device: a stub of one core's double-precision coprocessor.
/// See the module documentation for the one instruction it answers.
#[derive(Debug, Default, Clone, Copy)]
pub struct Dcp;

impl Dcp {
    /// Build one from machine-description properties: it takes none.
    ///
    /// # Errors
    ///
    /// If any property was given.
    pub fn new(props: &Props) -> Result<Dcp> {
        props.reader().finish()?;
        Ok(Dcp)
    }

    /// Whether an instruction is `RCMP`/`PCMP`: `MRC p4, #0, Rt, c0, c0, #1`.
    #[must_use]
    pub const fn is_rcmp(e: Encoding) -> bool {
        matches!(e.form, Form::Mrc) && e.opc1 == 0 && e.crn == 0 && e.crm == 0 && e.opc2 == 1
    }
}

impl Device for Dcp {
    fn class(&self) -> &'static DeviceClass {
        &DCP
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {}

    #[cfg(feature = "cpu-arm-v7m")]
    fn export(&self, which: crate::core::device::ExportId) -> Option<crate::core::device::Export> {
        use crate::cpu::arm::v7m::coproc::{COPROCESSOR, Coprocessor, CoprocessorPort};
        (which == COPROCESSOR).then(|| {
            let port = Arc::new(*self) as Arc<dyn Coprocessor>;
            crate::core::device::Export::Opaque(Arc::new(CoprocessorPort(port)))
        })
    }
}

impl Instance for Dcp {}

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

/// The `rp.dcp` device class.
pub static DCP: DeviceClass = DeviceClass {
    name: DCP_CLASS,
    version: STATE_VERSION,
    summary: "RP2350 double-precision coprocessor (CP4/CP5), stub: answers the SDK's start-up RCMP and nothing else",
    properties: &[],
    construct: |props| Ok(Box::new(Dcp::new(props)?)),
};

/// Add both classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&RCP)?;
    registry.add(&DCP)
}

/// Bind both classes into the machine graph.
///
/// # Errors
///
/// If one of them is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(RCP_CLASS, |props| Ok(Arc::new(Rcp::new(props)?)))?;
    bindings.bind(DCP_CLASS, |props| Ok(Arc::new(Dcp::new(props)?)))
}

/// What the validator should know about `rp.rcp` and `rp.dcp`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(RCP_CLASS)
            .prop(PropSchema::new("processors", ValueKind::List))
            .port("nmi0", PortDir::Out)
            .port("nmi1", PortDir::Out)
            .port("reset", PortDir::In),
        ClassSchema::new(DCP_CLASS),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rcp() -> Rcp {
        Rcp::new(&Props::new()).unwrap()
    }

    const fn mcr(opc1: u8, tag: u8, opc2: u8) -> Encoding {
        Encoding {
            form: Form::Mcr,
            opc1,
            opc2,
            crn: tag >> 4,
            crm: tag & 0xf,
            crd: 0,
        }
    }

    const fn mrc(opc1: u8, tag: u8, opc2: u8) -> Encoding {
        Encoding {
            form: Form::Mrc,
            ..mcr(opc1, tag, opc2)
        }
    }

    const fn mcrr(opc1: u8, crm: u8) -> Encoding {
        Encoding {
            form: Form::Mcrr,
            opc1,
            opc2: 0,
            crn: 0,
            crm,
            crd: 0,
        }
    }

    const PANIC: Encoding = Encoding {
        form: Form::Cdp,
        opc1: 0,
        opc2: 1,
        crn: 0,
        crm: 0,
        crd: 0,
    };
    const STATUS: Encoding = mrc(1, 0, 0);
    const SALT: u64 = 0x0123_4567_89ab_cdef;

    /// Core `core` executes `e` on `data`, in Secure state, undelayed.
    fn run(dev: &Rcp, core: usize, e: Encoding, data: u64) -> Outcome {
        dev.execute(core, e, false, data, true, 0x1000)
    }

    fn pair(rt: u32, rt2: u32) -> u64 {
        u64::from(rt) | (u64::from(rt2) << 32)
    }

    fn salted() -> Rcp {
        let dev = rcp();
        assert_eq!(run(&dev, 0, mcrr(8, 0), SALT), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcrr(8, 1), !SALT), Outcome::Done(0));
        dev
    }

    #[test]
    fn every_listed_encoding_decodes_and_its_neighbours_do_not() {
        assert_eq!(Op::decode(mcrr(8, 0)), Some(Op::Salt(0)));
        assert_eq!(Op::decode(mcrr(8, 1)), Some(Op::Salt(1)));
        assert_eq!(Op::decode(mcrr(0, 8)), Some(Op::B2Valid));
        assert_eq!(Op::decode(mcrr(1, 0)), Some(Op::B2And));
        assert_eq!(Op::decode(mcrr(2, 0)), Some(Op::B2Or));
        assert_eq!(Op::decode(mcrr(3, 8)), Some(Op::BXorValid));
        assert_eq!(Op::decode(mcrr(4, 0)), Some(Op::BXorTrue));
        assert_eq!(Op::decode(mcrr(5, 8)), Some(Op::BXorFalse));
        assert_eq!(Op::decode(mcrr(6, 8)), Some(Op::IValid));
        assert_eq!(Op::decode(mcrr(7, 0)), Some(Op::IEqual));
        assert_eq!(Op::decode(STATUS), Some(Op::CanaryStatus));
        assert_eq!(Op::decode(mrc(0, 0x6c, 1)), Some(Op::CanaryGet(0x6c)));
        assert_eq!(Op::decode(mrc(2, 0, 0)), Some(Op::RandomByte));
        assert_eq!(Op::decode(mcr(0, 0x6c, 1)), Some(Op::CanaryCheck(0x6c)));
        assert_eq!(Op::decode(mcr(1, 0, 0)), Some(Op::BValid));
        assert_eq!(Op::decode(mcr(2, 0, 0)), Some(Op::BTrue));
        assert_eq!(Op::decode(mcr(3, 0, 1)), Some(Op::BFalse));
        assert_eq!(Op::decode(mcr(4, 0x48, 0)), Some(Op::CountSet(0x48)));
        assert_eq!(Op::decode(mcr(5, 0x48, 1)), Some(Op::CountCheck(0x48)));
        assert_eq!(Op::decode(PANIC), Some(Op::Panic));

        // The parity bit the other way, a tag where there is none, an
        // `opc1` past the last, and `MRRC` at all.
        assert_eq!(Op::decode(mcrr(7, 8)), None);
        assert_eq!(Op::decode(mcrr(8, 2)), None);
        assert_eq!(Op::decode(mcrr(9, 0)), None);
        assert_eq!(Op::decode(mcr(2, 0, 1)), None);
        assert_eq!(Op::decode(mcr(1, 0x10, 0)), None);
        assert_eq!(Op::decode(mcr(6, 0, 0)), None);
        assert_eq!(Op::decode(mrc(1, 0x01, 0)), None);
        assert_eq!(Op::decode(mrc(3, 0, 0)), None);
        assert_eq!(Op::decode(Encoding { opc2: 0, ..PANIC }), None);
        assert_eq!(
            Op::decode(Encoding {
                form: Form::Mrrc,
                ..mcrr(7, 0)
            }),
            None
        );
    }

    #[test]
    fn the_canary_is_the_datasheets_function_of_salt_and_tag() {
        // salt bytes, low first: ef cd ab 89 67 45 23 01.
        let c = canary(SALT, 0x6c);
        assert_eq!(c & 0xff, 0);
        assert_eq!((c >> 8) & 0xff, u32::from(0xefu8 ^ (0x89 & 0x6c)));
        assert_eq!((c >> 16) & 0xff, u32::from(0xcdu8 ^ (0x67 & !0x6cu8)));
        assert_eq!(c >> 24, u32::from(0xabu8 ^ 0x6c));
        // Different tags, different canaries; the PRNG's bits do not count.
        assert_ne!(canary(SALT, 0x40), canary(SALT, 0x41));
        assert_eq!(canary(SALT, 0x40), canary(SALT ^ (0x00ff_ffff_u64 << 40), 0x40));
    }

    #[test]
    fn status_reads_false_until_the_salt_is_written_and_true_after() {
        let dev = rcp();
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Done(FALSE));
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Done(FALSE));
        // Core 0 salts itself, then core 1; core 1 sees its own only then.
        assert_eq!(run(&dev, 0, mcrr(8, 0), SALT), Outcome::Done(0));
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Done(TRUE));
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Done(FALSE));
        assert_eq!(run(&dev, 0, mcrr(8, 1), !SALT), Outcome::Done(0));
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Done(TRUE));
        assert!(dev.fault().is_none());
    }

    #[test]
    fn a_canary_checks_against_its_own_tag_and_cores_salt_only() {
        let dev = salted();
        let Outcome::Done(c0) = run(&dev, 0, mrc(0, 0x6c, 1), 0) else {
            panic!("canary_get completes");
        };
        assert_eq!(c0, canary(SALT, 0x6c));
        assert_eq!(run(&dev, 0, mcr(0, 0x6c, 1), u64::from(c0)), Outcome::Done(0));
        // Core 1's salt differs, so core 0's canary is not core 1's.
        let Outcome::Done(c1) = run(&dev, 1, mrc(0, 0x6c, 1), 0) else {
            panic!("canary_get completes");
        };
        assert_eq!(c1, canary(!SALT, 0x6c));
        assert!(dev.fault().is_none());
        // The wrong tag is a fault, recorded with what was expected.
        assert_eq!(run(&dev, 0, mcr(0, 0x6d, 1), u64::from(c0)), Outcome::Done(0));
        let fault = dev.fault().expect("a fault");
        assert_eq!(fault.core, 0);
        assert_eq!(fault.pc, 0x1000);
        assert_eq!(
            fault.cause,
            Cause::Failed {
                op: Op::CanaryCheck(0x6d),
                expected: Some(canary(SALT, 0x6d)),
            }
        );
        assert!(fault.to_string().contains("rcp_canary_check failed"));
    }

    #[test]
    fn the_boolean_and_integer_assertions_accept_exactly_what_they_say() {
        let cases: &[(Encoding, u64, bool)] = &[
            (mcr(1, 0, 0), u64::from(TRUE), true),
            (mcr(1, 0, 0), u64::from(FALSE), true),
            (mcr(1, 0, 0), 1, false),
            (mcr(2, 0, 0), u64::from(TRUE), true),
            (mcr(2, 0, 0), u64::from(FALSE), false),
            (mcr(3, 0, 1), u64::from(FALSE), true),
            (mcr(3, 0, 1), u64::from(TRUE), false),
            (mcrr(0, 8), pair(TRUE, FALSE), true),
            (mcrr(0, 8), pair(TRUE, 0), false),
            (mcrr(1, 0), pair(TRUE, TRUE), true),
            (mcrr(1, 0), pair(TRUE, FALSE), false),
            (mcrr(2, 0), pair(FALSE, TRUE), true),
            (mcrr(2, 0), pair(FALSE, FALSE), false),
            (mcrr(2, 0), pair(TRUE, 7), false),
            (mcrr(3, 8), pair(TRUE ^ 0x77, 0x77), true),
            (mcrr(3, 8), pair(FALSE ^ 0x77, 0x77), true),
            (mcrr(3, 8), pair(TRUE, 0x77), false),
            (mcrr(4, 0), pair(TRUE ^ 0x13_0013, 0x13_0013), true),
            (mcrr(4, 0), pair(FALSE ^ 0x13_0013, 0x13_0013), false),
            (mcrr(5, 8), pair(FALSE ^ 0x54_0054, 0x54_0054), true),
            (mcrr(5, 8), pair(TRUE ^ 0x54_0054, 0x54_0054), false),
            (mcrr(6, 8), pair(0x1234_5678, 0x1234_5678 ^ IVALID_XOR), true),
            (mcrr(6, 8), pair(0x1234_5678, 0x1234_5678), false),
            (mcrr(7, 0), pair(0xdead_beef, 0xdead_beef), true),
            (mcrr(7, 0), pair(0xdead_beef, 0xdead_bee0), false),
        ];
        for &(e, data, ok) in cases {
            let dev = salted();
            assert_eq!(run(&dev, 0, e, data), Outcome::Done(0), "{e:?}");
            assert_eq!(dev.fault().is_none(), ok, "{e:?} on {data:#x}");
        }
    }

    #[test]
    fn the_sequence_counter_is_per_core_checks_and_then_increments() {
        let dev = salted();
        assert_eq!(run(&dev, 0, mcr(4, 0xfe, 0), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 1, mcr(4, 0x10, 0), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcr(5, 0xfe, 1), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcr(5, 0xff, 1), 0), Outcome::Done(0));
        // Wraps to zero after 0xff.
        assert_eq!(run(&dev, 0, mcr(5, 0x00, 1), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 1, mcr(5, 0x10, 1), 0), Outcome::Done(0));
        assert!(dev.fault().is_none());
        // A step skipped: the counter is at 1 and the check says 2.
        assert_eq!(run(&dev, 0, mcr(5, 0x02, 1), 0), Outcome::Done(0));
        assert_eq!(
            dev.fault().unwrap().cause,
            Cause::Failed {
                op: Op::CountCheck(2),
                expected: Some(1),
            }
        );
    }

    #[test]
    fn before_the_salt_only_status_and_the_salt_writes_are_legal() {
        let dev = rcp();
        assert_eq!(run(&dev, 0, mcr(4, 5, 0), 0), Outcome::Done(0));
        assert_eq!(dev.fault().unwrap().cause, Cause::Unsalted(Op::CountSet(5)));

        // And once it is valid, writing it again is the fault.
        let dev = salted();
        assert_eq!(run(&dev, 0, mcrr(8, 1), 1), Outcome::Done(0));
        assert_eq!(dev.fault().unwrap().cause, Cause::Resalted(Op::Salt(1)));
    }

    #[test]
    fn a_fault_on_one_core_faults_both_and_every_later_instruction_stalls() {
        let dev = salted();
        assert!(!dev.faulted(0) && !dev.faulted(1));
        // An invalid instruction from core 1.
        assert_eq!(run(&dev, 1, mcr(6, 0, 0), 0), Outcome::Done(0));
        assert!(dev.faulted(0) && dev.faulted(1));
        assert_eq!(dev.fault().unwrap().core, 1);
        assert!(matches!(dev.fault().unwrap().cause, Cause::Invalid(_)));
        // Even a status read, on either core.
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Stall);
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Stall);
        // The record is the first fault's.
        assert_eq!(run(&dev, 0, PANIC, 0), Outcome::Stall);
        assert_eq!(dev.fault().unwrap().core, 1);
        // A reset clears it, and the salts with it.
        dev.reset(ResetKind::Warm);
        assert!(!dev.faulted(0) && dev.fault().is_none() && !dev.salted(0));
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Done(FALSE));
    }

    #[test]
    fn panic_faults_and_never_completes() {
        let dev = salted();
        assert_eq!(run(&dev, 0, PANIC, 0), Outcome::Stall);
        assert_eq!(dev.fault().unwrap().cause, Cause::Panic);
        assert!(dev.fault().unwrap().to_string().ends_with("rcp_panic"));
        assert!(dev.faulted(1));
        assert_eq!(run(&dev, 0, PANIC, 0), Outcome::Stall);
    }

    #[test]
    fn a_random_byte_is_a_byte_and_steps_the_prng_as_a_delayed_instruction_does() {
        let dev = salted();
        let mut seen = Vec::new();
        for _ in 0..64 {
            let Outcome::Done(v) = run(&dev, 0, mrc(2, 0, 0), 0) else {
                panic!("random_byte completes");
            };
            assert!(v <= 0xff);
            seen.push(v);
        }
        // Deterministic from the salt, and not a constant.
        let again = salted();
        let replay: Vec<u32> = (0..64)
            .map(|_| match run(&again, 0, mrc(2, 0, 0), 0) {
                Outcome::Done(v) => v,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(seen, replay);
        assert!(seen.iter().any(|&v| v != seen[0]));
        // The first is the output of the salt's own top 24 bits.
        assert_eq!(seen[0], u32::from(prng_output((SALT >> 40) as u32)));
        assert_eq!(
            seen[1],
            u32::from(prng_output(prng_step((SALT >> 40) as u32)))
        );
        // The canary is unmoved by all that stepping.
        assert_eq!(
            run(&dev, 0, mrc(0, 0x40, 1), 0),
            Outcome::Done(canary(SALT, 0x40))
        );
        // A delayed instruction steps it once; an undelayed one does not.
        let dev = salted();
        assert_eq!(dev.execute(0, mcr(4, 0, 0), true, 0, true, 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcr(4, 0, 0), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mrc(2, 0, 0), 0), Outcome::Done(seen[1]));
    }

    #[test]
    fn the_lfsrs_leave_the_all_zero_state_and_stay_in_their_fields() {
        assert_eq!(prng_step(0), (1 << 20) | (1 << 15) | (1 << 8) | 1);
        // The 4-bit one at 23:20, taps 0xc: 0b1000 feeds back a one.
        assert_eq!(prng_step(0b1000 << 20) >> 20, 0b0001);
        assert_eq!(prng_step(0b1100 << 20) >> 20, 0b1000);
        let mut s = 0x00ab_cdef;
        for _ in 0..1000 {
            s = prng_step(s);
            assert_eq!(s >> 24, 0);
        }
    }

    #[test]
    fn non_secure_reads_zero_checks_nothing_and_cannot_fault() {
        let dev = salted();
        let ns = |e, data| dev.execute(0, e, true, data, false, 0);
        assert_eq!(ns(STATUS, 0), Outcome::Done(0));
        assert_eq!(ns(mrc(0, 0x40, 1), 0), Outcome::Done(0));
        assert_eq!(ns(mcr(2, 0, 0), 0), Outcome::Done(0));
        assert_eq!(ns(PANIC, 0), Outcome::Done(0));
        assert_eq!(ns(mcr(6, 0, 0), 0), Outcome::Undefined);
        assert!(dev.fault().is_none());
    }

    #[test]
    fn the_nmi_outputs_follow_the_fault_latch() {
        use crate::core::sync::AtomicBool;
        use crate::core::wire::{Wire, WireIdAllocator};

        #[derive(Debug, Default)]
        struct Probe(AtomicBool);
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.0.store(level.is_high(), Ordering::Relaxed);
            }
        }
        let dev = salted();
        let ids = WireIdAllocator::new();
        let mut probes = Vec::new();
        for port in ["nmi0", "nmi1"] {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(&dev, port, WireSource::new(wire, id)).unwrap();
            probes.push(probe);
        }
        let high = |n: usize| probes[n].0.load(Ordering::Relaxed);
        assert!(!high(0) && !high(1));
        run(&dev, 0, mcrr(7, 0), pair(1, 2));
        assert!(high(0) && high(1));
        dev.reset(ResetKind::Warm);
        assert!(!high(0) && !high(1));
    }

    #[test]
    fn instructions_are_banked_by_the_processor_that_issued_them() {
        let dev = rcp();
        assert!(dev.attach_processor(0, RequesterId(5)));
        assert!(dev.attach_processor(1, RequesterId(9)));
        assert!(!dev.attach_processor(2, RequesterId(11)));
        assert_eq!(dev.core_of(RequesterId(5)), 0);
        assert_eq!(dev.core_of(RequesterId(9)), 1);
        // Anything else is core 0's.
        assert_eq!(dev.core_of(RequesterId(77)), 0);
        assert_eq!(dev.core_of(RequesterId::ANONYMOUS), 0);
    }

    #[test]
    fn the_state_round_trips() {
        let dev = salted();
        run(&dev, 0, mcr(4, 0x42, 0), 0);
        run(&dev, 0, mrc(2, 0, 0), 0);
        run(&dev, 1, mcr(4, 0x17, 0), 0);
        let copy = rcp();
        crate::dev::rp2::round_trip(&dev, &copy);
        // One lock at a time: both are `DEVICE`-ranked.
        let saved = dev.shared.state.lock().cores;
        let loaded = copy.shared.state.lock().cores;
        assert_eq!(loaded, saved);
        // And behaves the same from there.
        assert_eq!(run(&copy, 0, mcr(5, 0x42, 1), 0), Outcome::Done(0));
        assert_eq!(run(&copy, 1, mcr(5, 0x17, 1), 0), Outcome::Done(0));
        let (a, b) = (run(&copy, 0, mrc(2, 0, 0), 0), run(&dev, 0, mrc(2, 0, 0), 0));
        assert_eq!(a, b);
        assert!(copy.fault().is_none());

        // A latched fault survives too.
        run(&dev, 0, PANIC, 0);
        let copy = rcp();
        crate::dev::rp2::round_trip(&dev, &copy);
        assert!(copy.faulted(0) && copy.faulted(1));
        assert_eq!(run(&copy, 1, STATUS, 0), Outcome::Stall);
    }

    #[test]
    fn the_dcp_stub_knows_one_instruction() {
        assert!(Dcp::is_rcmp(mrc(0, 0, 1)));
        assert!(!Dcp::is_rcmp(mrc(0, 0, 0)));
        assert!(!Dcp::is_rcmp(mcr(0, 0, 1)));
        assert!(!Dcp::is_rcmp(PANIC));
    }

    #[test]
    fn the_classes_register_and_validate() {
        let mut registry = crate::core::Registry::new();
        register(&mut registry).unwrap();
        assert_eq!(schemas().len(), 2);
        assert!(Rcp::new(&Props::new().with("bogus", 1u64)).is_err());
    }
}
