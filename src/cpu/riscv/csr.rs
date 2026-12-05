//! The control and status registers, and the privileged architecture's state.
//!
//! *The RISC-V Instruction Set Manual, Volume II: Privileged Architecture*
//! (CC-BY-4.0) is the source for everything here: the machine and supervisor
//! CSR maps, the `mstatus` field layout, trap delegation through `medeleg` and
//! `mideleg`, the exception and interrupt cause numbers, and the `satp` and
//! PMP register formats.
//!
//! # Why the registers are named fields
//!
//! A CSR file is *not* a 4096-entry array. Almost every register is WARL — it
//! silently discards the bits the implementation does not support — and
//! several are windows onto another register rather than storage of their own:
//! `sstatus` is a masked view of `mstatus`, `sie` and `sip` are `mie` and
//! `mip` filtered through `mideleg`, and `fflags` and `frm` are two halves of
//! `fcsr`. Modelled as an array, every one of those becomes a special case in
//! the access path anyway, and the masks stop being visible. Named fields put
//! each register's rules next to it.
//!
//! # What `mip` is not
//!
//! `mip` lives in [`Lines`] rather than here, as an atomic outside the
//! execution lock. A device asserting an external interrupt from inside a
//! write the CPU itself issued would otherwise re-enter the CPU's own critical
//! section, which is a deadlock under `native-std` and a panic under `single`
//! (`ROADMAP.md` §4.7). The 6502's interrupt pins are the same shape for the
//! same reason.
//!
//! # Hazard3
//!
//! [`Part::Hazard3`] is the processor Raspberry Pi puts in the RP2350, and it
//! differs from the generic hart in implementation-defined corners only: which
//! bits of which register hold a value, the identification registers, a PMP
//! with a 32-byte granule and three hardwired regions, and four custom
//! extensions. The sources are the **RP2350 datasheet**, §3.8 — §3.8.9 lists
//! every CSR with its fields and reset values, §3.8.6 the custom extensions —
//! and, where the datasheet does not say, the **Hazard3 RTL** (Luke Wren,
//! Apache-2.0, github.com/Wren6991/Hazard3: `hazard3_csr.v`,
//! `hazard3_irq_ctrl.v`, `hazard3_pmp.v`, `hazard3_power_ctrl.v`), read as
//! hardware documentation: nothing of it is transcribed. Each rule taken from
//! the RTL rather than the datasheet says so where it is applied.
//!
//! # K210: privileged specification 1.9.1
//!
//! [`Part::K210`] is the Kendryte K210's core: an RV64GC hart whose
//! *unprivileged* ISA is the ratified one and whose privileged architecture is
//! the older **version 1.9.1** (*The RISC-V Instruction Set Manual, Volume II:
//! Privileged Architecture, Version 1.9.1*, CC-BY-4.0), which the Kendryte
//! standalone SDK's `encoding.h` (Apache-2.0) also spells out. It is a
//! configuration of this file rather than a second CSR file, because 1.9.1 and
//! the current specification agree on almost every register; where they do
//! not, the difference is one of these, each applied where the register is:
//!
//! | 1.9.1 | Current | Here |
//! | --- | --- | --- |
//! | `sptbr` (0x180): the root page number, no `MODE` | `satp`, with `MODE` | the number is `satp`'s, its `MODE` follows `mstatus.VM` |
//! | `mstatus.VM` (bits 28:24): Mbare 0, Sv39 9 | absent | stored in `mstatus`; WARL over the two this core walks |
//! | `mstatus.PUM` (bit 18): S-mode may *not* touch U pages | `SUM`, the inverse | the same bit, read inverted ([`Csrs::supervisor_user_access`]) |
//! | no `TVM`, `TW`, `TSR`, `UBE`, `UXL`, `SXL` | present | read-only zero |
//! | `mucounteren` (0x320), `mscounteren` (0x321) | `mcounteren` (0x306), `scounteren` (0x106), `mcountinhibit` (0x320) | U-mode gate in [`Csrs::scounteren`], S-mode gate in [`Csrs::mcounteren`]; the new three trap |
//! | no `menvcfg`, `senvcfg`, `mconfigptr`, PMP | present | trap |
//! | `mtvec`/`stvec` have no `MODE` | direct or vectored | direct only |
//! | `sfence.vm rs1` (0x10400073) | `sfence.vma rs1, rs2` | each is illegal on the other (`exec`) |
//!
//! `mbadaddr`/`sbadaddr` are `mtval`/`stval` at the same numbers and need
//! nothing. The SDK traps misaligned loads and stores and emulates them in
//! its handler (`syscalls.c`), so the part traps them (`Config::k210`).

use alloc::string::String;
use alloc::vec::Vec;

use crate::core::sched::TickCursor;
use crate::core::sync::{self, AtomicBool, AtomicU64, LockRank, Ordering};

use super::isa::Xlen;

/// A privilege mode.
///
/// The encoding is the specification's, because it appears directly in
/// `mstatus.MPP` and in the ECALL cause numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Priv {
    /// User mode.
    User = 0,
    /// Supervisor mode.
    Supervisor = 1,
    /// Machine mode: always implemented, and the mode a reset leaves the hart
    /// in.
    Machine = 3,
}

impl Priv {
    /// Decode a two-bit privilege field. Level 2 is reserved.
    #[must_use]
    pub const fn from_bits(bits: u64) -> Option<Priv> {
        match bits {
            0 => Some(Priv::User),
            1 => Some(Priv::Supervisor),
            3 => Some(Priv::Machine),
            _ => None,
        }
    }

    /// The two-bit encoding.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u64 {
        self as u64
    }

    /// The mode's short name, for a trace or the monitor.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Priv::User => "U",
            Priv::Supervisor => "S",
            Priv::Machine => "M",
        }
    }
}

/// Trap cause numbers.
///
/// Volume II, "Machine Cause Register": the exception codes are the value of
/// `mcause` with its interrupt bit clear, the interrupt codes with it set.
pub mod cause {
    /// Instruction address misaligned.
    pub const INSN_MISALIGNED: u64 = 0;
    /// Instruction access fault.
    pub const INSN_ACCESS: u64 = 1;
    /// Illegal instruction.
    pub const ILLEGAL_INSN: u64 = 2;
    /// Breakpoint.
    pub const BREAKPOINT: u64 = 3;
    /// Load address misaligned.
    pub const LOAD_MISALIGNED: u64 = 4;
    /// Load access fault.
    pub const LOAD_ACCESS: u64 = 5;
    /// Store or AMO address misaligned.
    pub const STORE_MISALIGNED: u64 = 6;
    /// Store or AMO access fault.
    pub const STORE_ACCESS: u64 = 7;
    /// Environment call from U-mode.
    pub const ECALL_U: u64 = 8;
    /// Environment call from S-mode.
    pub const ECALL_S: u64 = 9;
    /// Environment call from M-mode.
    pub const ECALL_M: u64 = 11;
    /// Instruction page fault.
    pub const INSN_PAGE_FAULT: u64 = 12;
    /// Load page fault.
    pub const LOAD_PAGE_FAULT: u64 = 13;
    /// Store or AMO page fault.
    pub const STORE_PAGE_FAULT: u64 = 15;

    /// Supervisor software interrupt.
    pub const IRQ_S_SOFT: u64 = 1;
    /// Machine software interrupt.
    pub const IRQ_M_SOFT: u64 = 3;
    /// Supervisor timer interrupt.
    pub const IRQ_S_TIMER: u64 = 5;
    /// Machine timer interrupt.
    pub const IRQ_M_TIMER: u64 = 7;
    /// Supervisor external interrupt.
    pub const IRQ_S_EXT: u64 = 9;
    /// Machine external interrupt.
    pub const IRQ_M_EXT: u64 = 11;
}

/// Bit masks for the interrupt-pending and interrupt-enable registers.
///
/// Each is `1 << cause`, which is how `mip`, `mie`, `sip` and `sie` are laid
/// out.
pub mod irq {
    /// Supervisor software interrupt pending/enable.
    pub const SSI: u64 = 1 << super::cause::IRQ_S_SOFT;
    /// Machine software interrupt pending/enable.
    pub const MSI: u64 = 1 << super::cause::IRQ_M_SOFT;
    /// Supervisor timer interrupt pending/enable.
    pub const STI: u64 = 1 << super::cause::IRQ_S_TIMER;
    /// Machine timer interrupt pending/enable.
    pub const MTI: u64 = 1 << super::cause::IRQ_M_TIMER;
    /// Supervisor external interrupt pending/enable.
    pub const SEI: u64 = 1 << super::cause::IRQ_S_EXT;
    /// Machine external interrupt pending/enable.
    pub const MEI: u64 = 1 << super::cause::IRQ_M_EXT;

    /// Every interrupt a supervisor may see.
    pub const S_MASK: u64 = SSI | STI | SEI;
    /// Every interrupt this core models.
    pub const ALL: u64 = SSI | MSI | STI | MTI | SEI | MEI;

    /// The order interrupts are taken in, highest priority first.
    ///
    /// Volume II, "Machine Interrupt Registers": MEI, MSI, MTI, SEI, SSI, STI.
    /// Not the numeric order, which is why it is written out.
    pub const PRIORITY: [u64; 6] = [
        super::cause::IRQ_M_EXT,
        super::cause::IRQ_M_SOFT,
        super::cause::IRQ_M_TIMER,
        super::cause::IRQ_S_EXT,
        super::cause::IRQ_S_SOFT,
        super::cause::IRQ_S_TIMER,
    ];
}

/// `mstatus` field positions.
///
/// Volume II, "Machine Status Registers": the RV64 layout, which this core
/// stores even when configured for RV32 — the RV32 register is the low 32 bits
/// of the same state, with `SD` moved to bit 31 on the way out.
pub mod status {
    /// Supervisor interrupt enable.
    pub const SIE: u64 = 1 << 1;
    /// Machine interrupt enable.
    pub const MIE: u64 = 1 << 3;
    /// Supervisor previous interrupt enable.
    pub const SPIE: u64 = 1 << 5;
    /// User byte order.
    pub const UBE: u64 = 1 << 6;
    /// Machine previous interrupt enable.
    pub const MPIE: u64 = 1 << 7;
    /// Supervisor previous privilege (one bit: U or S).
    pub const SPP: u64 = 1 << 8;
    /// Shift of the two-bit machine previous privilege field.
    pub const MPP_SHIFT: u32 = 11;
    /// The machine previous privilege field.
    pub const MPP: u64 = 3 << MPP_SHIFT;
    /// Shift of the two-bit floating-point state field.
    pub const FS_SHIFT: u32 = 13;
    /// The floating-point state field.
    pub const FS: u64 = 3 << FS_SHIFT;
    /// Shift of the two-bit extension state field.
    pub const XS_SHIFT: u32 = 15;
    /// The extension state field.
    pub const XS: u64 = 3 << XS_SHIFT;
    /// Modify privilege: loads and stores use `MPP`'s privilege.
    pub const MPRV: u64 = 1 << 17;
    /// Permit supervisor user memory access.
    pub const SUM: u64 = 1 << 18;
    /// Make executable readable.
    pub const MXR: u64 = 1 << 19;
    /// Trap virtual memory.
    pub const TVM: u64 = 1 << 20;
    /// Timeout wait: `WFI` traps below M-mode.
    pub const TW: u64 = 1 << 21;
    /// Trap `SRET`.
    pub const TSR: u64 = 1 << 22;
    /// Privileged specification 1.9.1 only: protect user memory — set, a
    /// supervisor access to a page with `U` faults. The bit is [`SUM`]'s,
    /// with the opposite meaning.
    pub const PUM: u64 = 1 << 18;
    /// Shift of the 1.9.1 virtualization-management field.
    pub const VM_SHIFT: u32 = 24;
    /// Privileged specification 1.9.1 only: the virtualization-management
    /// field, which selects the translation scheme `satp.MODE` later took over.
    pub const VM: u64 = 0x1f << VM_SHIFT;
    /// `VM` = Mbare: no translation.
    pub const VM_MBARE: u64 = 0;
    /// `VM` = Sv39.
    pub const VM_SV39: u64 = 9;
    /// Every bit a write to a 1.9.1 `mstatus` may change: no `UBE`, `TVM`,
    /// `TW` or `TSR`, and `VM`.
    pub const M_WRITABLE_1_9_1: u64 =
        SIE | MIE | SPIE | MPIE | SPP | MPP | FS | MPRV | PUM | MXR | VM;
    /// Every bit a write to a 1.9.1 `sstatus` may change.
    pub const S_WRITABLE_1_9_1: u64 = SIE | SPIE | SPP | FS | PUM | MXR;
    /// Shift of the user XLEN field (RV64 only).
    pub const UXL_SHIFT: u32 = 32;
    /// Shift of the supervisor XLEN field (RV64 only).
    pub const SXL_SHIFT: u32 = 34;

    /// The `FS` value meaning the floating-point unit is off.
    pub const FS_OFF: u64 = 0;
    /// The `FS` value meaning floating-point state has been modified.
    pub const FS_DIRTY: u64 = 3;

    /// Every bit a write to `mstatus` may change.
    ///
    /// `XS` is read-only zero because this core has no other extension state,
    /// and `SD` is derived rather than stored.
    pub const M_WRITABLE: u64 =
        SIE | MIE | SPIE | UBE | MPIE | SPP | MPP | FS | MPRV | SUM | MXR | TVM | TW | TSR;

    /// Every bit `sstatus` exposes — a strict subset, which is what makes
    /// `sstatus` a view rather than a register.
    pub const S_VISIBLE: u64 = SIE | SPIE | UBE | SPP | FS | XS | SUM | MXR;
    /// Every bit a write to `sstatus` may change.
    pub const S_WRITABLE: u64 = SIE | SPIE | UBE | SPP | FS | SUM | MXR;
}

/// CSR numbers, as the specification assigns them.
pub mod num {
    /// Accrued floating-point exception flags.
    pub const FFLAGS: u32 = 0x001;
    /// Floating-point dynamic rounding mode.
    pub const FRM: u32 = 0x002;
    /// Floating-point control and status.
    pub const FCSR: u32 = 0x003;

    /// Supervisor status.
    pub const SSTATUS: u32 = 0x100;
    /// Supervisor interrupt enable.
    pub const SIE: u32 = 0x104;
    /// Supervisor trap vector.
    pub const STVEC: u32 = 0x105;
    /// Supervisor counter enable.
    pub const SCOUNTEREN: u32 = 0x106;
    /// Supervisor environment configuration.
    pub const SENVCFG: u32 = 0x10a;
    /// Supervisor scratch.
    pub const SSCRATCH: u32 = 0x140;
    /// Supervisor exception program counter.
    pub const SEPC: u32 = 0x141;
    /// Supervisor cause.
    pub const SCAUSE: u32 = 0x142;
    /// Supervisor trap value.
    pub const STVAL: u32 = 0x143;
    /// Supervisor interrupt pending.
    pub const SIP: u32 = 0x144;
    /// Supervisor address translation and protection.
    pub const SATP: u32 = 0x180;

    /// Machine status.
    pub const MSTATUS: u32 = 0x300;
    /// Machine ISA.
    pub const MISA: u32 = 0x301;
    /// Machine exception delegation.
    pub const MEDELEG: u32 = 0x302;
    /// Machine interrupt delegation.
    pub const MIDELEG: u32 = 0x303;
    /// Machine interrupt enable.
    pub const MIE: u32 = 0x304;
    /// Machine trap vector.
    pub const MTVEC: u32 = 0x305;
    /// Machine counter enable.
    pub const MCOUNTEREN: u32 = 0x306;
    /// Machine environment configuration.
    pub const MENVCFG: u32 = 0x30a;
    /// Machine status, high half (RV32 only).
    pub const MSTATUSH: u32 = 0x310;
    /// Machine environment configuration, high half (RV32 only).
    pub const MENVCFGH: u32 = 0x31a;
    /// Machine counter inhibit.
    pub const MCOUNTINHIBIT: u32 = 0x320;
    /// Privileged specification 1.9.1: the user counter-enable register, at
    /// the number `mcountinhibit` later took.
    pub const MUCOUNTEREN: u32 = 0x320;
    /// Privileged specification 1.9.1: the supervisor counter-enable register.
    pub const MSCOUNTEREN: u32 = 0x321;
    /// Machine scratch.
    pub const MSCRATCH: u32 = 0x340;
    /// Machine exception program counter.
    pub const MEPC: u32 = 0x341;
    /// Machine cause.
    pub const MCAUSE: u32 = 0x342;
    /// Machine trap value.
    pub const MTVAL: u32 = 0x343;
    /// Machine interrupt pending.
    pub const MIP: u32 = 0x344;

    /// First physical memory protection configuration register.
    pub const PMPCFG0: u32 = 0x3a0;
    /// Last physical memory protection configuration register.
    pub const PMPCFG15: u32 = 0x3af;
    /// First physical memory protection address register.
    pub const PMPADDR0: u32 = 0x3b0;
    /// Last physical memory protection address register.
    pub const PMPADDR63: u32 = 0x3ef;

    /// Trigger select (debug trigger module).
    pub const TSELECT: u32 = 0x7a0;
    /// Trigger data 1.
    pub const TDATA1: u32 = 0x7a1;
    /// Trigger data 2.
    pub const TDATA2: u32 = 0x7a2;
    /// Trigger data 3.
    pub const TDATA3: u32 = 0x7a3;
    /// Trigger information.
    pub const TINFO: u32 = 0x7a4;
    /// Trigger control.
    pub const TCONTROL: u32 = 0x7a5;

    /// Machine cycle counter.
    pub const MCYCLE: u32 = 0xb00;
    /// Machine instructions-retired counter.
    pub const MINSTRET: u32 = 0xb02;
    /// Machine cycle counter, high half (RV32 only).
    pub const MCYCLEH: u32 = 0xb80;
    /// Machine instructions-retired counter, high half (RV32 only).
    pub const MINSTRETH: u32 = 0xb82;

    /// Read-only cycle counter.
    pub const CYCLE: u32 = 0xc00;
    /// Read-only wall-clock counter.
    pub const TIME: u32 = 0xc01;
    /// Read-only instructions-retired counter.
    pub const INSTRET: u32 = 0xc02;
    /// Read-only cycle counter, high half (RV32 only).
    pub const CYCLEH: u32 = 0xc80;
    /// Read-only wall-clock counter, high half (RV32 only).
    pub const TIMEH: u32 = 0xc81;
    /// Read-only instructions-retired counter, high half (RV32 only).
    pub const INSTRETH: u32 = 0xc82;

    /// Vendor identity.
    pub const MVENDORID: u32 = 0xf11;
    /// Architecture identity.
    pub const MARCHID: u32 = 0xf12;
    /// Implementation identity.
    pub const MIMPID: u32 = 0xf13;
    /// Hart identity.
    pub const MHARTID: u32 = 0xf14;
    /// Pointer to the configuration data structure.
    pub const MCONFIGPTR: u32 = 0xf15;

    /// Hazard3 Xh3pmpm: which PMP regions apply to M-mode without a lock.
    pub const PMPCFGM0: u32 = 0xbd0;
    /// Hazard3 Xh3irq: the external interrupt enable array.
    pub const MEIEA: u32 = 0xbe0;
    /// Hazard3 Xh3irq: the external interrupt pending array.
    pub const MEIPA: u32 = 0xbe1;
    /// Hazard3 Xh3irq: the external interrupt force array.
    pub const MEIFA: u32 = 0xbe2;
    /// Hazard3 Xh3irq: the external interrupt priority array.
    pub const MEIPRA: u32 = 0xbe3;
    /// Hazard3 Xh3irq: the next external interrupt.
    pub const MEINEXT: u32 = 0xbe4;
    /// Hazard3 Xh3irq: the external interrupt context.
    pub const MEICONTEXT: u32 = 0xbe5;
    /// Hazard3 Xh3power: sleep control.
    pub const MSLEEP: u32 = 0xbf0;
}

/// The canonical name of a CSR number, for the disassembler and the monitor.
///
/// A second list beside [`num`], which is exactly the drift CLAUDE.md warns
/// about — so `every_named_csr_has_a_name` in this file's tests walks the
/// constants and fails if one gains a number without gaining a name.
/// Unimplemented numbers, and the PMP registers past the first of each kind,
/// return `None` and print as hex.
#[must_use]
pub fn csr_name(number: u32) -> Option<&'static str> {
    let name = match number {
        num::FFLAGS => "fflags",
        num::FRM => "frm",
        num::FCSR => "fcsr",
        num::SSTATUS => "sstatus",
        num::SIE => "sie",
        num::STVEC => "stvec",
        num::SCOUNTEREN => "scounteren",
        num::SENVCFG => "senvcfg",
        num::SSCRATCH => "sscratch",
        num::SEPC => "sepc",
        num::SCAUSE => "scause",
        num::STVAL => "stval",
        num::SIP => "sip",
        num::SATP => "satp",
        num::MSTATUS => "mstatus",
        num::MISA => "misa",
        num::MEDELEG => "medeleg",
        num::MIDELEG => "mideleg",
        num::MIE => "mie",
        num::MTVEC => "mtvec",
        num::MCOUNTEREN => "mcounteren",
        num::MENVCFG => "menvcfg",
        num::MSTATUSH => "mstatush",
        num::MENVCFGH => "menvcfgh",
        num::MCOUNTINHIBIT => "mcountinhibit",
        num::MSCRATCH => "mscratch",
        num::MEPC => "mepc",
        num::MCAUSE => "mcause",
        num::MTVAL => "mtval",
        num::MIP => "mip",
        num::PMPCFG0 => "pmpcfg0",
        num::PMPADDR0 => "pmpaddr0",
        num::TSELECT => "tselect",
        num::TDATA1 => "tdata1",
        num::TDATA2 => "tdata2",
        num::TDATA3 => "tdata3",
        num::TINFO => "tinfo",
        num::TCONTROL => "tcontrol",
        num::MCYCLE => "mcycle",
        num::MINSTRET => "minstret",
        num::MCYCLEH => "mcycleh",
        num::MINSTRETH => "minstreth",
        num::CYCLE => "cycle",
        num::TIME => "time",
        num::INSTRET => "instret",
        num::CYCLEH => "cycleh",
        num::TIMEH => "timeh",
        num::INSTRETH => "instreth",
        num::MVENDORID => "mvendorid",
        num::MARCHID => "marchid",
        num::MIMPID => "mimpid",
        num::MHARTID => "mhartid",
        num::MCONFIGPTR => "mconfigptr",
        num::PMPCFGM0 => "pmpcfgm0",
        num::MEIEA => "meiea",
        num::MEIPA => "meipa",
        num::MEIFA => "meifa",
        num::MEIPRA => "meipra",
        num::MEINEXT => "meinext",
        num::MEICONTEXT => "meicontext",
        num::MSLEEP => "msleep",
        _ => return None,
    };
    Some(name)
}

/// How many PMP entries this core can implement.
///
/// Sixteen is the smallest count real hardware ships and the count OpenSBI
/// expects to find. How many are *actually* implemented is
/// [`Csrs::pmp_count`], a construction property: zero means PMP is absent,
/// which the specification defines as every access passing, and is the right
/// configuration for a hart with no firmware to program it.
pub const PMP_ENTRIES: usize = 16;

/// What a CSR write does to `mip`: the bits it owns, and their new values.
///
/// Volume II, "Machine Interrupt Registers": only some bits of `mip` are
/// writable through the CSR — "MEIP is read-only in mip, and is set and
/// cleared by a platform-specific interrupt controller", and likewise MTIP
/// and MSIP — so a write is a mask and a value rather than a new register.
/// [`Lines::write`] is what applies one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MipWrite {
    /// Which bits the write replaces.
    pub mask: u64,
    /// Their new values. Bits outside `mask` are ignored.
    pub bits: u64,
}

/// A coupled hart's way to the scheduler, and the inputs it is holding back.
///
/// The same arrangement as `cpu::arm::v7m`'s input lines, for the same
/// reason, and `core::sched::TickCursor::couple` has the rules: the
/// deterministic scheduler runs one runnable at a time, so a wire another
/// hart drives part-way through *its* turn would reach this one — whose turn
/// comes next, from where the round began — before, in guest time, it was
/// driven. While this hart waits for its turn the scheduler says *hold*; the
/// write goes to [`Held`], the driving hart ends the round at that
/// instruction, and the held levels are let go as the round closes
/// ([`Lines::release`]).
///
/// What is held is where each input *stands*, not the writes that got it
/// there: the waiting hart may, in the turn it then takes, read the register
/// that lowers the line again, and a queued "raise" replayed after that would
/// leave the input high with nothing driving it.
#[derive(Debug, Default)]
struct Gate {
    cursor: Option<TickCursor>,
    held: Option<Held>,
}

/// The inputs as their drivers have them, while what the hart samples is
/// behind ([`Gate`]).
#[derive(Debug)]
struct Held {
    /// The stored `mip` word, controller's supervisor line and all.
    mip: u64,
    /// The external interrupt levels.
    irq: u64,
    /// An unblock pulse to latch. The latch is the hart's to take, so only
    /// the edge is kept.
    unblock: bool,
    /// A reset request to latch, likewise.
    reset: bool,
    /// The `hold` input's level.
    hold: bool,
}

/// The interrupt and reset inputs, kept outside the execution lock.
///
/// Atomics rather than fields under the mutex, for the reason `core::device`'s
/// re-entrancy contract gives: a PLIC or CLINT raising an interrupt from
/// inside an MMIO write the CPU itself issued must not have to take the lock
/// the CPU is holding. `mip` is the whole of that state, because every
/// interrupt this core can take is one of its bits.
#[derive(Debug)]
pub struct Lines {
    /// Machine interrupt pending, driven by wires and by M-mode CSR writes —
    /// plus, at [`Lines::SEIP_LINE`], the external interrupt controller's
    /// supervisor line, which is *not* the `SEIP` bit software writes.
    mip: AtomicU64,
    /// A reset assertion nobody has acted on yet.
    reset_req: AtomicBool,
    /// The levels of the external interrupt inputs of an Xh3irq controller,
    /// one bit per line ([`Lines::set_irq`]). Unused by a hart without one.
    irq: AtomicU64,
    /// An `h3.unblock` pulse that arrived on the unblock input and has not
    /// been taken yet ([`Lines::set_unblock`]).
    unblock: AtomicBool,
    /// How many times an input above has been written, modulo 2⁶⁴: what lets
    /// a run loop that holds a sample know it still stands
    /// ([`Lines::version`]).
    version: AtomicU64,
    /// Whether the hart is coupled to the other runnables on its board
    /// ([`Lines::couple`]): one load on every write, and all an uncoupled
    /// hart pays.
    coupled: AtomicBool,
    /// What a coupled hart's inputs are being held back with.
    gate: sync::Mutex<Gate>,
    /// For a coupled hart that is asleep: the `mip` bits whose rising would
    /// wake it, as of the last time the scheduler asked
    /// ([`Lines::set_wakes`]).
    wake_mip: AtomicU64,
    /// Likewise the external interrupt inputs whose rising would.
    wake_irq: AtomicU64,
    /// Likewise whether an unblock signal would: the hart is in `h3.block`.
    wake_unblock: AtomicBool,
    /// The `hold` input: the hart's clock or its supply is off, and it
    /// executes nothing until the level falls ([`Lines::set_hold`]).
    hold: AtomicBool,
    /// Traps taken, for the `exc` trace channel ([`Lines::count_trap`]).
    ///
    /// Here rather than on the hart because this is the one piece of wiring
    /// every execution borrow already holds — the interpreter's, each JIT
    /// engine's and every test helper's — so counting needs no new argument
    /// threaded through any of them. Not guest state, like the rest of this
    /// struct's neighbours in `Hart`: it survives a reset and is in no
    /// snapshot.
    exceptions: crate::core::trace::Exceptions,
}

impl Default for Lines {
    fn default() -> Lines {
        Lines {
            mip: AtomicU64::new(0),
            reset_req: AtomicBool::new(false),
            irq: AtomicU64::new(0),
            unblock: AtomicBool::new(false),
            version: AtomicU64::new(0),
            coupled: AtomicBool::new(false),
            gate: sync::Mutex::with_rank(LockRank::LEAF, Gate::default()),
            wake_mip: AtomicU64::new(0),
            wake_irq: AtomicU64::new(0),
            wake_unblock: AtomicBool::new(false),
            hold: AtomicBool::new(false),
            exceptions: crate::core::trace::Exceptions::new(Lines::TRAP_CODES),
        }
    }
}

impl Lines {
    /// The `exc` code space: an exception's cause as itself, an interrupt's
    /// at sixty-four above it — `mcause` with the interrupt bit moved down to
    /// bit 6, so the encoding is the same for RV32 and RV64.
    const TRAP_CODES: u32 = 128;

    /// A trap was taken into the guest: `cause` is the code without the
    /// interrupt bit.
    #[inline]
    pub(super) fn count_trap(&self, cause: u64, interrupt: bool) {
        let code = u32::try_from(cause).unwrap_or(u32::MAX).min(63);
        // A cause above 63 cannot be written into `mcause` on RV64 alongside
        // the interrupt bit and is not one the hart raises; clamped to 63 it
        // still lands on a row rather than vanishing.
        self.exceptions
            .count(if interrupt { code + 64 } else { code });
    }

    /// Every trap taken so far, named the way the privileged spec's `mcause`
    /// table names it.
    pub(super) fn trap_report(&self) -> Vec<crate::core::trace::ExceptionCount> {
        self.exceptions.report(|code| {
            let interrupt = code >= 64;
            let cause = u64::from(code & 63);
            let name = if interrupt {
                match cause {
                    cause::IRQ_S_SOFT => "supervisor-software",
                    cause::IRQ_M_SOFT => "machine-software",
                    cause::IRQ_S_TIMER => "supervisor-timer",
                    cause::IRQ_M_TIMER => "machine-timer",
                    cause::IRQ_S_EXT => "supervisor-external",
                    cause::IRQ_M_EXT => "machine-external",
                    _ => "",
                }
            } else {
                match cause {
                    cause::INSN_MISALIGNED => "fetch-misaligned",
                    cause::INSN_ACCESS => "fetch-access",
                    cause::ILLEGAL_INSN => "illegal-instruction",
                    cause::BREAKPOINT => "breakpoint",
                    cause::LOAD_MISALIGNED => "load-misaligned",
                    cause::LOAD_ACCESS => "load-access",
                    cause::STORE_MISALIGNED => "store-misaligned",
                    cause::STORE_ACCESS => "store-access",
                    cause::ECALL_U => "ecall-u",
                    cause::ECALL_S => "ecall-s",
                    cause::ECALL_M => "ecall-m",
                    cause::INSN_PAGE_FAULT => "fetch-page-fault",
                    cause::LOAD_PAGE_FAULT => "load-page-fault",
                    cause::STORE_PAGE_FAULT => "store-page-fault",
                    _ => "",
                }
            };
            let name = if name.is_empty() {
                alloc::format!("cause-{cause}")
            } else {
                String::from(name)
            };
            (name, interrupt)
        })
    }

    /// How far above `SEIP` the controller's supervisor line is kept.
    const SEIP_LINE_SHIFT: u32 = 16;

    /// Where the external interrupt controller's supervisor line lives in
    /// the word: a bit of its own, well clear of the architectural ones.
    ///
    /// `SEIP` is the one pending bit with two owners. Volume II, "Machine
    /// Interrupt Registers (mip and mie)": "SEIP is writable in mip, and may
    /// be written by M-mode software to indicate to S-mode that an external
    /// interrupt is pending. Additionally, the platform-level interrupt
    /// controller may generate supervisor-level external interrupts.
    /// Supervisor-level external interrupts are made pending based on the
    /// logical-OR of the software-writable SEIP bit and the signal from the
    /// external interrupt controller." Kept as one bit, a CSR write lowered a
    /// line the controller was still asserting, and the controller lowering
    /// its line erased what software had written.
    ///
    /// It shares the word rather than having an atomic of its own so that
    /// [`Lines::pending`], which every step reads, stays one load.
    const SEIP_LINE: u64 = irq::SEI << Self::SEIP_LINE_SHIFT;

    /// Drive one interrupt pin: set or clear what a *wire* owns.
    ///
    /// For `SEI` that is the controller's line, not the software-writable
    /// bit; for every other bit the two are the same thing.
    pub fn set_pending(&self, mask: u64, asserted: bool) {
        let wakes = asserted && mask & self.wake_mip.load(Ordering::Relaxed) != 0;
        let mask = (mask & !irq::SEI) | ((mask & irq::SEI) << Self::SEIP_LINE_SHIFT);
        if self.defer(wakes, |held| {
            if asserted {
                held.mip |= mask;
            } else {
                held.mip &= !mask;
            }
        }) {
            return;
        }
        if asserted {
            self.mip.fetch_or(mask, Ordering::AcqRel);
        } else {
            self.mip.fetch_and(!mask, Ordering::AcqRel);
        }
        self.touch();
    }

    /// Couple these inputs to the scheduler through `cursor`: from here on a
    /// write is held back whenever `cursor` says so ([`Gate`]).
    pub(super) fn couple(&self, cursor: &TickCursor) {
        self.gate.lock().cursor = Some(cursor.clone());
        self.coupled.store(true, Ordering::Relaxed);
    }

    /// Whether a write to an input is to be kept from the hart for now, and
    /// if there is a [`Held`] to keep it in — one already there, or one begun
    /// because the scheduler says to hold — put it there with `apply`.
    ///
    /// `false` means the caller applies the write to what the hart samples,
    /// which it does for every write of an uncoupled hart and for a coupled
    /// one's whenever the scheduler is not holding its inputs back.
    ///
    /// `wakes` is whether the write could end the hart's sleep
    /// (`TickCursor::hold_input`).
    #[inline]
    fn defer(&self, wakes: bool, apply: impl FnOnce(&mut Held)) -> bool {
        if !self.coupled.load(Ordering::Relaxed) {
            return false;
        }
        self.defer_coupled(wakes, apply)
    }

    fn defer_coupled(&self, wakes: bool, apply: impl FnOnce(&mut Held)) -> bool {
        let mut gate = self.gate.lock();
        let hold = gate.cursor.as_ref().is_some_and(|c| c.hold_input(wakes));
        if gate.held.is_none() {
            if !hold {
                return false;
            }
            gate.held = Some(Held {
                mip: self.mip.load(Ordering::Acquire),
                irq: self.irq.load(Ordering::Acquire),
                unblock: false,
                reset: false,
                hold: self.held(),
            });
        }
        if let Some(held) = gate.held.as_mut() {
            apply(held);
        }
        hold
    }

    /// Show the hart the inputs that were held back ([`Gate`]): the
    /// scheduler's call, as the round they were held in closes.
    pub(super) fn release(&self) {
        let Some(held) = self.gate.lock().held.take() else {
            return;
        };
        self.mip.store(held.mip, Ordering::Release);
        self.irq.store(held.irq, Ordering::Release);
        if held.unblock {
            self.unblock.store(true, Ordering::Release);
        }
        if held.reset {
            self.reset_req.store(true, Ordering::Release);
        }
        self.hold.store(held.hold, Ordering::Release);
        self.touch();
    }

    /// Drive the `hold` input: high while the hart's clock is stopped or its
    /// supply is off (an RP2350 that is DORMANT, or whose switched core
    /// POWMAN has powered down). A held hart executes nothing, takes no
    /// interrupt and no latch — not even a reset, which waits for the level
    /// to fall — and its cycle counter stands still; its clock domain's time
    /// passes. Waking is always another input: the level falling.
    pub fn set_hold(&self, asserted: bool) {
        if self.defer(true, |held| held.hold = asserted) {
            return;
        }
        self.hold.store(asserted, Ordering::Release);
        self.touch();
    }

    /// Whether `hold` is asserted. One relaxed load: asked once a budget,
    /// and again only when an input has moved.
    #[inline]
    #[must_use]
    pub fn held(&self) -> bool {
        self.hold.load(Ordering::Relaxed)
    }

    /// Record that an input was written. Always after the write, so that a
    /// reader who sees the new count sees the new value too.
    #[inline]
    fn touch(&self) {
        self.version.fetch_add(1, Ordering::Release);
    }

    /// The count of writes to the inputs: unchanged since a sample means the
    /// sample still stands. On one thread, which is the deterministic
    /// scheduler, that is exact; `cpu::arm::v7m::Lines::version` has the
    /// argument for the other case.
    #[inline]
    pub(super) fn version(&self) -> u64 {
        self.version.load(Ordering::Acquire)
    }

    /// Drive external interrupt input `line` of an Xh3irq controller.
    ///
    /// A level, as every RP2350 interrupt is: `meipa` shows it for as long as
    /// the peripheral asserts it (RP2350 datasheet §3.8.6.1.2).
    pub fn set_irq(&self, line: u32, asserted: bool) {
        if line >= 64 {
            return;
        }
        let bit = 1u64 << line;
        let wakes = asserted && self.wake_irq.load(Ordering::Relaxed) & bit != 0;
        if self.defer(wakes, |held| {
            if asserted {
                held.irq |= bit;
            } else {
                held.irq &= !bit;
            }
        }) {
            return;
        }
        if asserted {
            self.irq.fetch_or(bit, Ordering::AcqRel);
        } else {
            self.irq.fetch_and(!bit, Ordering::AcqRel);
        }
        self.touch();
    }

    /// The external interrupt input levels, one bit per line.
    #[inline]
    #[must_use]
    pub fn irq(&self) -> u64 {
        self.irq.load(Ordering::Acquire)
    }

    /// Replace the external interrupt levels: a snapshot restore.
    pub(super) fn set_all_irq(&self, levels: u64) {
        self.irq.store(levels, Ordering::Release);
        self.touch();
    }

    /// Latch a pulse on the unblock input (RP2350 datasheet §3.4): the
    /// other processor, or this one, executed `h3.unblock`.
    pub fn set_unblock(&self) {
        let wakes = self.wake_unblock.load(Ordering::Relaxed);
        if self.defer(wakes, |held| held.unblock = true) {
            return;
        }
        self.unblock.store(true, Ordering::Release);
        self.touch();
    }

    /// Whether an unblock pulse is waiting to be taken, without taking it.
    #[inline]
    #[must_use]
    pub fn unblock_pending(&self) -> bool {
        self.unblock.load(Ordering::Acquire)
    }

    /// Take the latched unblock pulse, if there is one. A load before the
    /// read-modify-write, because the answer is nearly always "no".
    #[inline]
    pub(super) fn take_unblock(&self) -> bool {
        self.unblock.load(Ordering::Acquire) && self.unblock.swap(false, Ordering::AcqRel)
    }

    /// Tell the inputs which of them would wake the hart, for a coupled hart
    /// that is asleep: the `mip` bits and the external interrupt lines whose
    /// rising ends the sleep, and whether an unblock signal does. A write to
    /// any other is held back without ending anybody's turn
    /// (`TickCursor::hold_input`).
    pub(super) fn set_wakes(&self, mip: u64, irq: u64, unblock: bool) {
        self.wake_mip.store(mip, Ordering::Relaxed);
        self.wake_irq.store(irq, Ordering::Relaxed);
        self.wake_unblock.store(unblock, Ordering::Relaxed);
    }

    /// The whole interrupt-pending register, as a read of `mip` returns it:
    /// `SEIP` is the OR of the software bit and the controller's line.
    #[inline]
    #[must_use]
    pub fn pending(&self) -> u64 {
        let raw = self.mip.load(Ordering::Acquire);
        (raw | (raw >> Self::SEIP_LINE_SHIFT)) & irq::ALL
    }

    /// The register without the controller's line: what a `CSRRS` or `CSRRC`
    /// of `mip` modifies. "Only the software-writable SEIP bit participates
    /// in the read-modify-write sequence of a CSRRS or CSRRC instruction."
    #[must_use]
    pub fn software(&self) -> u64 {
        self.mip.load(Ordering::Acquire) & irq::ALL
    }

    /// The stored word, controller's line and all, for a snapshot.
    #[must_use]
    pub fn raw(&self) -> u64 {
        self.mip.load(Ordering::Acquire)
    }

    /// Replace the whole stored word — what [`Lines::raw`] returned.
    ///
    /// For a reset and a snapshot restore, where nothing else is driving the
    /// lines. A guest's own write to `mip` or `sip` is [`Lines::write`], which
    /// touches only the bits that write owns. A snapshot from before the
    /// controller's line had a bit of its own carries the OR in `SEIP`, and
    /// restores as it always did.
    pub fn set_all_pending(&self, value: u64) {
        // The inputs are being replaced wholesale, and nothing held back from
        // the ones they replace survives that.
        if self.coupled.load(Ordering::Relaxed) {
            self.gate.lock().held = None;
        }
        self.mip
            .store(value & (irq::ALL | Self::SEIP_LINE), Ordering::Release);
        self.touch();
    }

    /// Apply a guest write to `mip` or `sip`: replace the bits `write.mask`
    /// names and leave every other bit exactly as it is *now*.
    ///
    /// An atomic set of the bits being raised and an atomic clear of the bits
    /// being lowered, not a store of a whole register computed from an
    /// earlier read. The two are separate operations and need not be one: no
    /// bit is in both, and nothing reads a pair of these bits as a unit. The
    /// machine bits are driven from other
    /// threads — a sibling hart writing this hart's `msip` in the CLINT, the
    /// PLIC raising `meip` — and a read-modify-write of the whole word would
    /// put back the value it read, erasing an edge that arrived in between. A
    /// CLINT drives its line on a *change* of `msip`, so an inter-processor
    /// interrupt erased that way is never delivered again.
    pub fn write(&self, write: MipWrite) {
        let mask = write.mask & irq::ALL;
        self.mip.fetch_or(write.bits & mask, Ordering::AcqRel);
        self.mip.fetch_and(!(mask & !write.bits), Ordering::AcqRel);
        self.touch();
    }

    /// Latch a reset request. Idempotent: two pulses are one reset.
    pub fn request_reset(&self) {
        if self.defer(true, |held| held.reset = true) {
            return;
        }
        self.reset_req.store(true, Ordering::Release);
        self.touch();
    }

    /// Consume the reset request, reporting whether there was one.
    pub fn take_reset_request(&self) -> bool {
        self.reset_req.swap(false, Ordering::AcqRel)
    }

    /// Whether a reset is latched, without consuming it.
    #[must_use]
    pub fn reset_requested(&self) -> bool {
        self.reset_req.load(Ordering::Acquire)
    }
}

/// Which extensions a core implements, and therefore what `misa` reports and
/// which encodings decode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Extensions {
    /// Integer multiply and divide.
    pub m: bool,
    /// Atomics.
    pub a: bool,
    /// Single-precision floating point.
    pub f: bool,
    /// Double-precision floating point. Implies `f`.
    pub d: bool,
    /// The compressed encodings.
    pub c: bool,
    /// Supervisor mode.
    pub s: bool,
    /// User mode.
    pub u: bool,
    /// Zba: address generation.
    pub zba: bool,
    /// Zbb: basic bit manipulation.
    pub zbb: bool,
    /// Zbs: single-bit manipulation.
    pub zbs: bool,
    /// Zbkb: bit manipulation for cryptography.
    pub zbkb: bool,
    /// Zcb: the additional compressed loads, stores and extensions.
    pub zcb: bool,
    /// Zcmp: compressed push, pop and double move. Not with `d`: it takes the
    /// compressed double-precision stack store's encodings.
    pub zcmp: bool,
    /// Hazard3's Xh3bextm: bit-extract-multiple.
    pub xh3bextm: bool,
    /// Hazard3's Xh3power: `h3.block`, `h3.unblock` and `msleep`.
    pub xh3power: bool,
    /// Hazard3's Xh3irq: the external interrupt controller behind `meip`.
    pub xh3irq: bool,
    /// Hazard3's Xh3pmpm: `pmpcfgm0`.
    pub xh3pmpm: bool,
}

impl Extensions {
    /// Everything RV64GC implies, plus supervisor and user mode: the
    /// configuration a Linux-capable hart needs.
    pub const GC: Extensions = Extensions {
        m: true,
        a: true,
        f: true,
        d: true,
        c: true,
        s: true,
        u: true,
        ..Extensions::I
    };

    /// The bare integer core: no extensions beyond `I`, machine mode only.
    pub const I: Extensions = Extensions {
        m: false,
        a: false,
        f: false,
        d: false,
        c: false,
        s: false,
        u: false,
        zba: false,
        zbb: false,
        zbs: false,
        zbkb: false,
        zcb: false,
        zcmp: false,
        xh3bextm: false,
        xh3power: false,
        xh3irq: false,
        xh3pmpm: false,
    };

    /// What the RP2350 configures its Hazard3 cores with (RP2350 datasheet
    /// §3.8, table 387): RV32IMAC, Zba, Zbb, Zbs, Zbkb, Zcb, Zcmp, machine and
    /// user mode, and all four custom extensions.
    pub const HAZARD3: Extensions = Extensions {
        m: true,
        a: true,
        f: false,
        d: false,
        c: true,
        s: false,
        u: true,
        zba: true,
        zbb: true,
        zbs: true,
        zbkb: true,
        zcb: true,
        zcmp: true,
        xh3bextm: true,
        xh3power: true,
        xh3irq: true,
        xh3pmpm: true,
    };

    /// Which of the `Zc` extensions beyond `C` are present, as the decoder
    /// wants them.
    #[inline]
    #[must_use]
    pub const fn zc(self) -> super::isa::Zc {
        super::isa::Zc {
            zcb: self.zcb,
            zcmp: self.zcmp,
        }
    }

    /// The extension bitmap `misa` reports, one bit per letter from `A`.
    #[must_use]
    pub const fn misa_bits(self) -> u64 {
        let mut bits = 1 << 8; // 'I'
        if self.m {
            bits |= 1 << 12;
        }
        if self.a {
            bits |= 1;
        }
        if self.f {
            bits |= 1 << 5;
        }
        if self.d {
            bits |= 1 << 3;
        }
        if self.c {
            bits |= 1 << 2;
        }
        if self.s {
            bits |= 1 << 18;
        }
        if self.u {
            bits |= 1 << 20;
        }
        // `X`: non-standard extensions are present. `B` is deliberately not
        // derived from Zba, Zbb and Zbs: the letter was defined after the
        // only part here that has all three taped out, and that part reads
        // zero there (RP2350 datasheet, `MISA`).
        if self.xh3bextm || self.xh3power || self.xh3irq || self.xh3pmpm {
            bits |= 1 << 23;
        }
        bits
    }
}

/// Whose implementation-defined corners a hart has.
///
/// A construction property like [`Extensions`]: what is left of the
/// difference between two RISC-V processors once the extension list is
/// taken out — which WARL bits hold a value, what the identification
/// registers read, how the PMP is built.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Part {
    /// No particular processor: the choices the specification leaves open are
    /// made the way this core has always made them.
    #[default]
    Generic,
    /// Hazard3 v1.0-rc1 as the RP2350 configures it (RP2350 datasheet §3.8).
    Hazard3,
    /// The Kendryte K210's RV64GC core, which implements the privileged
    /// architecture of specification version 1.9.1 (see the module docs).
    K210,
}

impl Part {
    /// The name a machine file uses.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Part::Generic => "generic",
            Part::Hazard3 => "hazard3",
            Part::K210 => "k210",
        }
    }
}

/// How many external interrupt lines the RP2350's Xh3irq controller has
/// (`NUM_IRQS`, RP2350 datasheet table 387).
pub const H3_IRQS: u32 = 52;

/// A mask of the implemented external interrupt lines.
const H3_IRQ_MASK: u64 = (1 << H3_IRQS) - 1;

/// How many of a Hazard3's PMP regions software configures; the three above
/// them are hardwired (RP2350 datasheet §3.8.8.1).
const H3_PMP_DYNAMIC: usize = 8;

/// `meicontext` fields (RP2350 datasheet, table 432).
pub mod meicontext {
    /// `MRETEIRQ`: restore the preemption priority stack on the next `mret`.
    pub const MRETEIRQ: u32 = 1 << 0;
    /// `CLEARTS`: write-one, clears `mie.mtie` and `mie.msie`.
    pub const CLEARTS: u32 = 1 << 1;
    /// `MSIESAVE`.
    pub const MSIESAVE: u32 = 1 << 2;
    /// `MTIESAVE`.
    pub const MTIESAVE: u32 = 1 << 3;
    /// `IRQ`: the current interrupt number, nine bits at bit 4.
    pub const IRQ_SHIFT: u32 = 4;
    /// The `IRQ` field's mask, in place.
    pub const IRQ: u32 = 0x1ff << IRQ_SHIFT;
    /// `NOIRQ`: not in an interrupt.
    pub const NOIRQ: u32 = 1 << 15;
    /// `PREEMPT`: five bits at bit 16.
    pub const PREEMPT_SHIFT: u32 = 16;
    /// The `PREEMPT` field's mask, in place.
    pub const PREEMPT: u32 = 0x1f << PREEMPT_SHIFT;
    /// `PPREEMPT`: four bits at bit 24.
    pub const PPREEMPT_SHIFT: u32 = 24;
    /// The `PPREEMPT` field's mask, in place.
    pub const PPREEMPT: u32 = 0xf << PPREEMPT_SHIFT;
    /// `PPPREEMPT`: four bits at bit 28.
    pub const PPPREEMPT_SHIFT: u32 = 28;
    /// The `PPPREEMPT` field's mask, in place.
    pub const PPPREEMPT: u32 = 0xf << PPPREEMPT_SHIFT;
    /// Every bit the register stores.
    pub const STORED: u32 = PPPREEMPT | PPREEMPT | PREEMPT | NOIRQ | IRQ | MRETEIRQ;
}

/// The control and status registers of one hart.
///
/// Everything here is architectural state that a snapshot must carry; nothing
/// here is derived (the TLB, which is, lives in [`super::mmu`]).
#[derive(Debug, Clone)]
pub struct Csrs {
    /// The register width, which decides how wide every CSR reads.
    pub xlen: Xlen,
    /// Which extensions are present.
    pub ext: Extensions,
    /// The current privilege mode.
    pub priv_mode: Priv,

    /// `mstatus`, always in its RV64 layout.
    pub mstatus: u64,
    /// `medeleg`: which exceptions are delegated to S-mode.
    pub medeleg: u64,
    /// `mideleg`: which interrupts are delegated to S-mode.
    pub mideleg: u64,
    /// `mie`.
    pub mie: u64,
    /// `mtvec`.
    pub mtvec: u64,
    /// `mcounteren`.
    pub mcounteren: u64,
    /// `mcountinhibit`.
    pub mcountinhibit: u64,
    /// `mscratch`.
    pub mscratch: u64,
    /// `mepc`.
    pub mepc: u64,
    /// `mcause`.
    pub mcause: u64,
    /// `mtval`.
    pub mtval: u64,
    /// `menvcfg`.
    pub menvcfg: u64,

    /// `stvec`.
    pub stvec: u64,
    /// `scounteren`.
    pub scounteren: u64,
    /// `sscratch`.
    pub sscratch: u64,
    /// `sepc`.
    pub sepc: u64,
    /// `scause`.
    pub scause: u64,
    /// `stval`.
    pub stval: u64,
    /// `satp`.
    pub satp: u64,
    /// `senvcfg`.
    pub senvcfg: u64,

    /// `fcsr`: the rounding mode in bits 7:5 and the sticky flags in bits 4:0.
    pub fcsr: u64,

    /// The hart identity `mhartid` reports.
    pub hartid: u64,
    /// Retired-instruction count, which `minstret` and `instret` report.
    pub minstret: u64,
    /// Cycle count, which `mcycle` and `cycle` report.
    pub mcycle: u64,
    /// The platform timer `time` reports.
    pub mtime: u64,

    /// How many PMP entries are implemented, from 0 to [`PMP_ENTRIES`].
    ///
    /// Zero means PMP is not implemented at all, and Volume II is explicit
    /// that every access then passes. Any other count means an S-mode or
    /// U-mode access matching no entry is *refused*, so a machine whose
    /// firmware does not program PMP must be built with zero.
    pub pmp_count: usize,
    /// PMP configuration bytes, one per entry.
    pub pmpcfg: [u8; PMP_ENTRIES],
    /// PMP address registers.
    pub pmpaddr: [u64; PMP_ENTRIES],

    /// Whose implementation-defined corners this hart has.
    pub part: Part,
    /// Hazard3 Xh3pmpm, `pmpcfgm0`: one bit per PMP region, which makes the
    /// region apply to M-mode as its lock bit would, without locking it.
    /// Always zero on a hart without the extension.
    pub pmpcfgm0: u16,
    /// Hazard3 Xh3power, `msleep`: three bits of storage. How deep the core
    /// sleeps changes its power and its wake-up latency, neither of which is
    /// modelled.
    pub msleep: u8,
    /// Hazard3 Xh3irq, `meiea`: the external interrupt enable array.
    pub meiea: u64,
    /// Hazard3 Xh3irq, `meifa`: the external interrupt force array.
    pub meifa: u64,
    /// Hazard3 Xh3irq, `meipra`: four bits of priority per interrupt, sixteen
    /// interrupts a word.
    pub meipra: [u64; 4],
    /// Hazard3 Xh3irq, `meicontext`: the stored fields ([`meicontext`]).
    pub meicontext: u32,

    /// Bumped whenever a write invalidates address translation, so the
    /// software TLB can be tagged rather than flushed by hand at each site.
    pub translation_gen: u64,
    /// Bumped whenever a write changes what physical memory protection
    /// permits, so a cached PMP answer can be tagged rather than recomputed.
    ///
    /// Deliberately **not** [`Csrs::translation_gen`], although every PMP write
    /// bumps that one too. Translation's counter moves on every `SRET`, every
    /// `MRET` and every `sstatus` write — thousands of times a millisecond
    /// under a supervisor guest — and a PMP cache keyed on it would be thrown
    /// away before it ever answered twice. PMP is programmed by firmware at
    /// boot and then left alone, so its own counter is the one that makes
    /// caching worth anything. Derived state in the sense of `ROADMAP.md`
    /// §4.5: never serialized, and whoever caches against it starts empty.
    pub pmp_gen: u64,
}

impl Csrs {
    /// The reset state.
    ///
    /// Volume II is deliberately sparse about reset values: only `mstatus`'s
    /// `MIE`/`MPRV`, `misa`, `mcause` and the PMP `A` fields are architecturally
    /// required to be reset, and the hart starts in M-mode with `pc` at the
    /// implementation-defined reset vector. Everything else here is zeroed,
    /// which is the reproducible choice (`ROADMAP.md` §0).
    #[must_use]
    pub fn new(xlen: Xlen, ext: Extensions, hartid: u64, pmp_count: usize) -> Csrs {
        Csrs::for_part(Part::Generic, xlen, ext, hartid, pmp_count)
    }

    /// The reset state of a particular processor.
    ///
    /// For [`Part::Hazard3`] the values are the RP2350 datasheet's (§3.8.9):
    /// `mstatus.mpp` at machine mode, `mtvec` at `0x7ffc`, both counters
    /// inhibited, `meicontext.noirq` set,
    /// and PMP regions 8 to 10 hardwired to give U-mode the ROM, the
    /// peripherals and the SIO (§3.8.8.1). `pmp_count` is ignored: the part
    /// has eleven regions.
    #[must_use]
    pub fn for_part(
        part: Part,
        xlen: Xlen,
        ext: Extensions,
        hartid: u64,
        pmp_count: usize,
    ) -> Csrs {
        let mut csrs = Csrs::generic(xlen, ext, hartid, pmp_count);
        csrs.part = part;
        if part == Part::K210 {
            // 1.9.1 has no `UXL`/`SXL`: those bits are WPRI and read zero.
            // It has no PMP either.
            csrs.mstatus &= !((3 << status::UXL_SHIFT) | (3 << status::SXL_SHIFT));
            csrs.pmp_count = 0;
        }
        if part == Part::Hazard3 {
            // `MPP` resets to machine mode on this part, user mode or no
            // (RP2350 datasheet, `MSTATUS`).
            csrs.mstatus |= status::MPP;
            csrs.mtvec = 0x7ffc;
            csrs.mcountinhibit = 0b101;
            csrs.meicontext = meicontext::NOIRQ;
            csrs.pmp_count = H3_PMP_DYNAMIC + 3;
            // Granule 32: the two low bits are ones in every register
            // (`hazard3_pmp.v`; they read as zero while a region is off).
            for addr in &mut csrs.pmpaddr[..H3_PMP_DYNAMIC] {
                *addr = 0b11;
            }
            // 0x0000_0000..0x0fff_ffff, 0x4000_0000..0x5fff_ffff and
            // 0xd000_0000..0xdfff_ffff, NAPOT, with R, W and X.
            csrs.pmpaddr[8] = 0x01ff_ffff;
            csrs.pmpaddr[9] = 0x13ff_ffff;
            csrs.pmpaddr[10] = 0x35ff_ffff;
            for cfg in &mut csrs.pmpcfg[8..11] {
                *cfg = 0x1f;
            }
        }
        csrs
    }

    /// The reset state of a generic hart.
    fn generic(xlen: Xlen, ext: Extensions, hartid: u64, pmp_count: usize) -> Csrs {
        let mut mstatus = 0u64;
        if xlen == Xlen::Rv64 {
            // UXL and SXL report 64-bit and are read-only: this core does not
            // support running S-mode or U-mode in a narrower width than M.
            // Each exists only with its mode — Volume II: "When MXLEN=64, if
            // U-mode is not supported, then UXL is read-only zero."
            if ext.u {
                mstatus |= 2 << status::UXL_SHIFT;
            }
            if ext.s {
                mstatus |= 2 << status::SXL_SHIFT;
            }
        }
        // MPP names a mode this hart has, from the first instruction on: a
        // machine-only hart that reset with MPP = 0 would drop into a user
        // mode it does not implement on its first MRET.
        if !ext.u {
            mstatus |= status::MPP;
        }
        Csrs {
            xlen,
            ext,
            priv_mode: Priv::Machine,
            mstatus,
            medeleg: 0,
            mideleg: 0,
            mie: 0,
            mtvec: 0,
            mcounteren: 0,
            mcountinhibit: 0,
            mscratch: 0,
            mepc: 0,
            mcause: 0,
            mtval: 0,
            menvcfg: 0,
            stvec: 0,
            scounteren: 0,
            sscratch: 0,
            sepc: 0,
            scause: 0,
            stval: 0,
            satp: 0,
            senvcfg: 0,
            fcsr: 0,
            hartid,
            minstret: 0,
            mcycle: 0,
            mtime: 0,
            pmp_count: pmp_count.min(PMP_ENTRIES),
            pmpcfg: [0; PMP_ENTRIES],
            pmpaddr: [0; PMP_ENTRIES],
            part: Part::Generic,
            pmpcfgm0: 0,
            msleep: 0,
            meiea: 0,
            meifa: 0,
            meipra: [0; 4],
            meicontext: 0,
            translation_gen: 1,
            pmp_gen: 1,
        }
    }

    /// Whether this is a Hazard3.
    #[inline]
    #[must_use]
    pub const fn is_hazard3(&self) -> bool {
        matches!(self.part, Part::Hazard3)
    }

    /// Whether this hart implements privileged specification 1.9.1 — a K210.
    #[inline]
    #[must_use]
    pub const fn is_k210(&self) -> bool {
        matches!(self.part, Part::K210)
    }

    /// Whether a supervisor load or store may reach a page with `U` set:
    /// `SUM` set, or under 1.9.1 `PUM` clear.
    #[inline]
    #[must_use]
    pub const fn supervisor_user_access(&self) -> bool {
        if self.is_k210() {
            self.mstatus & status::PUM == 0
        } else {
            self.mstatus & status::SUM != 0
        }
    }

    /// The 1.9.1 `sptbr` root page number: 38 bits on RV64 (version 1.9.1,
    /// "Supervisor Page-Table Base Register"). The `ASID` field above it is
    /// not implemented and reads zero.
    const SPTBR_PPN: u64 = (1 << 38) - 1;

    /// Make `satp.MODE` follow a 1.9.1 `mstatus.VM`.
    fn sync_vm(&mut self) {
        let mode = if (self.mstatus & status::VM) >> status::VM_SHIFT == status::VM_SV39 {
            8u64 << 60
        } else {
            0
        };
        self.satp = (self.satp & Self::SPTBR_PPN) | mode;
    }

    // -----------------------------------------------------------------
    // Xh3irq (RP2350 datasheet §3.8.6.1; `hazard3_irq_ctrl.v`)
    // -----------------------------------------------------------------

    /// The priority `meipra` gives external interrupt `line`.
    #[inline]
    #[must_use]
    pub const fn irq_priority(&self, line: u32) -> u32 {
        ((self.meipra[(line as usize / 16) & 3] >> (4 * (line % 16))) & 0xf) as u32
    }

    /// The external interrupts that are pending and enabled, given the input
    /// `levels`: `meipa` filtered by `meiea`.
    #[inline]
    #[must_use]
    pub const fn irq_active(&self, levels: u64) -> u64 {
        (levels | self.meifa) & self.meiea & H3_IRQ_MASK
    }

    /// The subset of `active` whose priority is at least `threshold`.
    #[must_use]
    pub fn irq_at_or_above(&self, active: u64, threshold: u32) -> u64 {
        if threshold == 0 {
            return active;
        }
        let mut out = 0;
        let mut left = active;
        while left != 0 {
            let line = left.trailing_zeros();
            left &= left - 1;
            if self.irq_priority(line) >= threshold {
                out |= 1 << line;
            }
        }
        out
    }

    /// Whether the controller asserts `mip.meip` for these input `levels`: an
    /// interrupt is pending, enabled, and of priority at least
    /// `meicontext.preempt`.
    #[inline]
    #[must_use]
    pub fn meip(&self, levels: u64) -> bool {
        let active = self.irq_active(levels);
        if active == 0 {
            return false;
        }
        let preempt = (self.meicontext & meicontext::PREEMPT) >> meicontext::PREEMPT_SHIFT;
        preempt == 0 || self.irq_at_or_above(active, preempt) != 0
    }

    /// What `meinext` shows for these input `levels`: the highest-priority
    /// interrupt that is pending, enabled and of priority at least
    /// `meicontext.ppreempt` — the lowest-numbered of them when several share
    /// it — or `None` when there is none (`NOIRQ`).
    #[must_use]
    pub fn meinext(&self, levels: u64) -> Option<u32> {
        let ppreempt = (self.meicontext & meicontext::PPREEMPT) >> meicontext::PPREEMPT_SHIFT;
        let mut left = self.irq_at_or_above(self.irq_active(levels), ppreempt);
        let mut best: Option<(u32, u32)> = None;
        while left != 0 {
            let line = left.trailing_zeros();
            left &= left - 1;
            let priority = self.irq_priority(line);
            if best.is_none_or(|(_, p)| priority > p) {
                best = Some((line, priority));
            }
        }
        best.map(|(line, _)| line)
    }

    /// `meicontext.preempt` as hardware sets it for the interrupt `meinext`
    /// shows: one above its priority, or `0x10` — above every priority —
    /// when there is none.
    fn preempt_for(&self, next: Option<u32>) -> u32 {
        next.map_or(0x10, |line| self.irq_priority(line) + 1)
    }

    /// The `meicontext` half of entering a trap: an entry to the external
    /// interrupt vector pushes the preemption priority stack and sets
    /// `MRETEIRQ`; any other trap clears `MRETEIRQ`.
    pub fn meicontext_enter(&mut self, external: bool, levels: u64) {
        use meicontext as f;
        if !external {
            self.meicontext &= !f::MRETEIRQ;
            return;
        }
        let ppreempt = (self.meicontext & f::PPREEMPT) >> f::PPREEMPT_SHIFT;
        // Four bits of `preempt` are saved: with the fifth set nothing can
        // preempt, so this entry would not be happening.
        let preempt = (self.meicontext & f::PREEMPT) >> f::PREEMPT_SHIFT & 0xf;
        let next = self.preempt_for(self.meinext(levels));
        self.meicontext = (self.meicontext & (f::NOIRQ | f::IRQ))
            | (ppreempt << f::PPPREEMPT_SHIFT)
            | (preempt << f::PPREEMPT_SHIFT)
            | (next << f::PREEMPT_SHIFT)
            | f::MRETEIRQ;
    }

    /// The `meicontext` half of `mret`: `MRETEIRQ` is cleared, and if it was
    /// set the preemption priority stack is popped.
    pub fn meicontext_exit(&mut self) {
        use meicontext as f;
        if self.meicontext & f::MRETEIRQ == 0 {
            return;
        }
        let pppreempt = (self.meicontext & f::PPPREEMPT) >> f::PPPREEMPT_SHIFT;
        let ppreempt = (self.meicontext & f::PPREEMPT) >> f::PPREEMPT_SHIFT;
        self.meicontext = (self.meicontext & (f::NOIRQ | f::IRQ))
            | (pppreempt << f::PPREEMPT_SHIFT)
            | (ppreempt << f::PREEMPT_SHIFT);
    }

    /// One access to an Xh3irq register: `raw` is the instruction's operand
    /// (the register or the immediate, zero when it writes nothing), `value`
    /// what it writes if `write`, and `levels` the interrupt inputs. Returns
    /// what the instruction reads.
    ///
    /// The array registers are windows: the low bits of the **operand**
    /// select sixteen bits of the array, which appear in the top half of the
    /// value read and are what the top half of the value written replaces
    /// (§3.8.6.1.1). The RTL indexes by the raw operand and not by the value
    /// a set or a clear computes from it, which is what makes
    /// `csrs meiea, index | mask << 16` set bits of the window it names.
    ///
    /// `read` is whether the instruction reads the register at all: a
    /// `meinext` that is read clears the force bit of the interrupt it shows.
    /// `clear` is whether the instruction is a `csrrc`/`csrrci`, which
    /// `meicontext.clearts` is not taken from.
    #[allow(clippy::too_many_arguments)]
    pub fn h3_irq_access(
        &mut self,
        num: u32,
        raw: u64,
        compute: impl FnOnce(u64) -> u64,
        write: bool,
        read: bool,
        clear: bool,
        levels: u64,
    ) -> u64 {
        use meicontext as f;
        let window = |array: u64, index: u64| (array >> (16 * (index & 3))) & 0xffff;
        let index = raw & 0x1f;
        // Sixty-four interrupts fit one word; windows 4 to 31 are of the
        // lines this part does not have and read zero.
        let bits = |array: u64| if index < 4 { window(array, index) } else { 0 };
        let next = self.meinext(levels);
        let clearts = write && !clear && num == num::MEICONTEXT && raw & 2 != 0;
        let old = match num {
            num::MEIEA => bits(self.meiea) << 16,
            num::MEIPA => bits((levels | self.meifa) & H3_IRQ_MASK) << 16,
            num::MEIFA => bits(self.meifa) << 16,
            num::MEIPRA => {
                let index = raw & 0x7f;
                let word = (index / 4) as usize;
                if word < 4 {
                    window(self.meipra[word], index) << 16
                } else {
                    0
                }
            }
            num::MEINEXT => match next {
                Some(line) => u64::from(line) << 2,
                None => 1 << 31,
            },
            _ => {
                let mut v = u64::from(self.meicontext & f::STORED);
                if clearts {
                    if self.mie & irq::MTI != 0 {
                        v |= u64::from(f::MTIESAVE);
                    }
                    if self.mie & irq::MSI != 0 {
                        v |= u64::from(f::MSIESAVE);
                    }
                }
                v
            }
        };
        if read
            && num == num::MEINEXT
            && let Some(line) = next
        {
            // Sampled, so no longer forced: a forced interrupt is taken once.
            self.meifa &= !(1 << line);
        }
        if !write {
            return old;
        }
        let value = compute(old) & 0xffff_ffff;
        let top = (value >> 16) & 0xffff;
        let put = |array: u64| {
            let shift = 16 * (index & 3);
            ((array & !(0xffff << shift)) | (top << shift)) & H3_IRQ_MASK
        };
        match num {
            num::MEIEA if index < 4 => self.meiea = put(self.meiea),
            num::MEIFA if index < 4 => self.meifa = put(self.meifa),
            num::MEIPRA => {
                let index = raw & 0x7f;
                let word = (index / 4) as usize;
                if word < 4 {
                    let shift = 16 * (index & 3);
                    self.meipra[word] = (self.meipra[word] & !(0xffff << shift)) | (top << shift);
                    // Lines 52 to 63 do not exist.
                    self.meipra[3] &= 0xffff;
                }
            }
            num::MEINEXT => {
                if value & 1 != 0 {
                    // `UPDATE`: the context takes the interrupt shown.
                    let preempt = self.preempt_for(next);
                    self.meicontext = (self.meicontext & !(f::PREEMPT | f::NOIRQ | f::IRQ))
                        | (preempt << f::PREEMPT_SHIFT)
                        | match next {
                            Some(line) => line << f::IRQ_SHIFT,
                            None => f::NOIRQ,
                        };
                }
            }
            num::MEICONTEXT => {
                let value = value as u32;
                self.meicontext = value & f::STORED;
                // `mtiesave`/`msiesave` written back are ORed into `mie`, and
                // `clearts` wins over both.
                for (save, bit) in [(f::MTIESAVE, irq::MTI), (f::MSIESAVE, irq::MSI)] {
                    if clearts {
                        self.mie &= !bit;
                    } else if value & save != 0 {
                        self.mie |= bit;
                    }
                }
            }
            _ => {}
        }
        old
    }

    /// A mask of every bit a CSR of this width holds.
    #[inline]
    #[must_use]
    pub const fn xmask(&self) -> u64 {
        match self.xlen {
            Xlen::Rv32 => 0xffff_ffff,
            Xlen::Rv64 => u64::MAX,
        }
    }

    /// Whether this hart implements a privilege mode.
    #[must_use]
    pub const fn implements(&self, mode: Priv) -> bool {
        match mode {
            Priv::Machine => true,
            Priv::Supervisor => self.ext.s,
            Priv::User => self.ext.u,
        }
    }

    /// The `misa` value: the width in the top two bits, the extensions below.
    #[must_use]
    pub fn misa(&self) -> u64 {
        let mxl: u64 = match self.xlen {
            Xlen::Rv32 => 1,
            Xlen::Rv64 => 2,
        };
        (mxl << (self.xlen.bits() - 2)) | self.ext.misa_bits()
    }

    /// The current floating-point state field.
    #[inline]
    #[must_use]
    pub fn fs(&self) -> u64 {
        (self.mstatus & status::FS) >> status::FS_SHIFT
    }

    /// Whether floating-point instructions may execute at all.
    ///
    /// Volume II: with `mstatus.FS` off, every FP instruction — including a
    /// read of `fcsr` — raises an illegal-instruction exception. That is what
    /// lets an operating system defer saving the FP registers until a process
    /// actually uses them.
    #[inline]
    #[must_use]
    pub fn fp_enabled(&self) -> bool {
        self.ext.f && self.fs() != status::FS_OFF
    }

    /// Mark the floating-point state dirty, which every FP write must do.
    #[inline]
    pub fn dirty_fp(&mut self) {
        self.mstatus = (self.mstatus & !status::FS) | (status::FS_DIRTY << status::FS_SHIFT);
    }

    /// `mstatus` as read, with the derived `SD` summary bit added.
    #[must_use]
    pub fn read_mstatus(&self) -> u64 {
        let mut v = self.mstatus;
        if (v & status::FS) == status::FS || (v & status::XS) == status::XS {
            v |= 1 << (self.xlen.bits() - 1);
        }
        v & self.xmask()
    }

    /// Note that address translation may have changed.
    #[inline]
    pub fn bump_translation(&mut self) {
        self.translation_gen = self.translation_gen.wrapping_add(1);
    }

    /// Note that physical memory protection may have changed.
    ///
    /// Bumps [`Csrs::translation_gen`] as well, because a cached *translation*
    /// carries no PMP answer of its own only as long as nothing caches one:
    /// `mmu::Tlb`'s shadow admits a page on `pmp_page_uniform`, so a PMP write
    /// has to reach that table too. One call at each of the two PMP write
    /// sites, rather than two, so the pair cannot drift.
    #[inline]
    pub fn bump_pmp(&mut self) {
        self.pmp_gen = self.pmp_gen.wrapping_add(1);
        self.bump_translation();
    }

    /// Whether `num` names a register that exists and may be accessed from
    /// `priv_mode`.
    ///
    /// Volume II, "CSR Address Mapping Conventions": bits 9:8 of the address
    /// are the lowest privilege that may access it, and bits 11:10 being `11`
    /// marks it read-only.
    fn accessible(&self, num: u32, write: bool) -> bool {
        if write && (num >> 10) & 3 == 3 {
            return false;
        }
        let needed = (num >> 8) & 3;
        u64::from(needed) <= self.priv_mode.bits()
    }

    /// Whether a counter is readable from the current privilege.
    ///
    /// `mcounteren` gates S-mode and, together with `scounteren`, U-mode —
    /// where there is an S-mode. On a hart without one `scounteren` does not
    /// exist and `mcounteren` speaks for U-mode directly: "When one of these
    /// bits is set, access to the corresponding register is permitted in the
    /// next implemented privilege mode (S-mode if implemented, otherwise
    /// U-mode)" (Volume II, "Machine Counter-Enable Register").
    fn counter_enabled(&self, bit: u32) -> bool {
        // 1.9.1 gives each mode its own enable, `mscounteren` (stored in
        // `mcounteren`) and `mucounteren` (stored in `scounteren`), and
        // neither depends on the other ("Counter-Enable Registers").
        if self.is_k210() {
            return match self.priv_mode {
                Priv::Machine => true,
                Priv::Supervisor => self.mcounteren & (1 << bit) != 0,
                Priv::User => self.scounteren & (1 << bit) != 0,
            };
        }
        let m = self.mcounteren & (1 << bit) != 0;
        match self.priv_mode {
            Priv::Machine => true,
            Priv::Supervisor => m,
            Priv::User => m && (!self.ext.s || self.scounteren & (1 << bit) != 0),
        }
    }

    /// Read a CSR.
    ///
    /// `None` means the access raises an illegal-instruction exception:
    /// the register does not exist, the privilege is too low, or a counter is
    /// disabled by `mcounteren`.
    #[must_use]
    pub fn read(&self, num: u32, pending: u64) -> Option<u64> {
        if !self.accessible(num, false) {
            return None;
        }
        let mask = self.xmask();
        if self.is_k210() {
            match num {
                num::SATP => return self.s_reg(self.satp & Self::SPTBR_PPN),
                num::MUCOUNTEREN => return Some(self.scounteren),
                num::MSCOUNTEREN => return Some(self.mcounteren),
                num::MCOUNTEREN
                | num::SCOUNTEREN
                | num::MENVCFG
                | num::SENVCFG
                | num::MCONFIGPTR
                | num::PMPCFG0..=num::PMPCFG15
                | num::PMPADDR0..=num::PMPADDR63 => return None,
                _ => {}
            }
        }
        let v = match num {
            num::FFLAGS => {
                if !self.fp_enabled() {
                    return None;
                }
                self.fcsr & 0x1f
            }
            num::FRM => {
                if !self.fp_enabled() {
                    return None;
                }
                (self.fcsr >> 5) & 7
            }
            num::FCSR => {
                if !self.fp_enabled() {
                    return None;
                }
                self.fcsr & 0xff
            }

            num::SSTATUS => {
                if !self.ext.s {
                    return None;
                }
                let mut v = self.mstatus & status::S_VISIBLE;
                if self.xlen == Xlen::Rv64 {
                    v |= self.mstatus & (3 << status::UXL_SHIFT);
                }
                if (self.mstatus & status::FS) == status::FS {
                    v |= 1 << (self.xlen.bits() - 1);
                }
                v
            }
            num::SIE => self.s_view(self.mie)?,
            num::STVEC => self.s_reg(self.stvec)?,
            num::SCOUNTEREN => self.s_reg(self.scounteren)?,
            num::SENVCFG => self.s_reg(self.senvcfg)?,
            num::SSCRATCH => self.s_reg(self.sscratch)?,
            num::SEPC => self.s_reg(self.sepc)?,
            num::SCAUSE => self.s_reg(self.scause)?,
            num::STVAL => self.s_reg(self.stval)?,
            num::SIP => self.s_view(pending)?,
            num::SATP => {
                if !self.ext.s {
                    return None;
                }
                // TVM makes a supervisor read of satp trap, so a hypervisor
                // can intercept it.
                if self.priv_mode == Priv::Supervisor && self.mstatus & status::TVM != 0 {
                    return None;
                }
                self.satp
            }

            num::MSTATUS => self.read_mstatus(),
            num::MSTATUSH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                self.mstatus >> 32
            }
            num::MISA => self.misa(),
            // "In harts without S-mode, the medeleg and mideleg registers
            // should not exist" (Volume II), and on a Hazard3 they do not.
            num::MEDELEG | num::MIDELEG if self.is_hazard3() => return None,
            num::MEDELEG => self.medeleg,
            num::MIDELEG => self.mideleg,
            num::MIE => self.mie,
            num::MTVEC => self.mtvec,
            num::MCOUNTEREN => self.mcounteren,
            num::MCOUNTINHIBIT => self.mcountinhibit,
            num::MENVCFG => self.menvcfg,
            num::MENVCFGH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                self.menvcfg >> 32
            }
            num::MSCRATCH => self.mscratch,
            num::MEPC => self.mepc,
            num::MCAUSE => self.mcause,
            num::MTVAL => self.mtval,
            num::MIP => pending,

            num::MCYCLE | num::CYCLE => {
                if num == num::CYCLE && !self.counter_enabled(0) {
                    return None;
                }
                self.mcycle
            }
            // A Hazard3 has no `time`: `mcounteren.TM` is there for M-mode
            // software that emulates one (RP2350 datasheet, `MCOUNTEREN`).
            num::TIME | num::TIMEH if self.is_hazard3() => return None,
            num::TIME => {
                if !self.counter_enabled(1) {
                    return None;
                }
                self.mtime
            }
            num::MINSTRET | num::INSTRET => {
                if num == num::INSTRET && !self.counter_enabled(2) {
                    return None;
                }
                self.minstret
            }
            num::MCYCLEH | num::CYCLEH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                if num == num::CYCLEH && !self.counter_enabled(0) {
                    return None;
                }
                self.mcycle >> 32
            }
            num::TIMEH => {
                if self.xlen != Xlen::Rv32 || !self.counter_enabled(1) {
                    return None;
                }
                self.mtime >> 32
            }
            num::MINSTRETH | num::INSTRETH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                if num == num::INSTRETH && !self.counter_enabled(2) {
                    return None;
                }
                self.minstret >> 32
            }

            // The debug trigger module, reporting that this hart implements
            // no triggers. Volume II leaves the module optional, and the debug
            // specification defines a zero `tdata1` type field as exactly
            // that — so these read as zero rather than raising illegal
            // instruction, which lets debug-aware software discover the answer
            // instead of trapping on the question.
            num::TSELECT | num::TDATA1 | num::TDATA2 | num::TDATA3 | num::TCONTROL => 0,
            // `tinfo` bit 0 says trigger type 0 — "none" — is what is
            // supported.
            num::TINFO => 1,

            // RP2350 datasheet, `MVENDORID`, `MARCHID`, `MIMPID`: Raspberry
            // Pi's JEP106 code, Hazard3's architecture id, and the v1.0-rc1
            // release.
            num::MVENDORID if self.is_hazard3() => 0x493,
            num::MARCHID if self.is_hazard3() => 0x1b,
            num::MIMPID if self.is_hazard3() => 0x86fc_4e3f,
            num::MVENDORID | num::MARCHID | num::MIMPID => 0,
            num::MHARTID => self.hartid,
            // No configuration structure: Volume II lets it read zero.
            num::MCONFIGPTR => 0,

            num::PMPCFG0..=num::PMPCFG15 => self.read_pmpcfg(num - num::PMPCFG0)?,
            num::PMPADDR0..=num::PMPADDR63 => {
                let i = (num - num::PMPADDR0) as usize;
                if i >= self.pmp_count {
                    0
                } else if self.is_hazard3() && i < H3_PMP_DYNAMIC && self.pmpcfg[i] & 0x10 == 0 {
                    // Granule 32: the low three bits read zero while the
                    // region is off (`hazard3_pmp.v`, and Volume II's rule for
                    // a granule above the minimum).
                    self.pmpaddr[i] & !0b111
                } else {
                    self.pmpaddr[i]
                }
            }

            num::PMPCFGM0 if self.ext.xh3pmpm => u64::from(self.pmpcfgm0),
            num::MSLEEP if self.ext.xh3power => u64::from(self.msleep),

            // The hardware performance monitors are architecturally required
            // to exist and are allowed to be hard-wired to zero. Linux reads
            // them; refusing would be a spurious trap.
            0xb03..=0xb1f | 0x323..=0x33f => 0,
            // The high halves exist only where a register is too narrow for
            // the counter, exactly as `mcycleh` does above.
            0xb83..=0xb9f => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                0
            }
            // The unprivileged shadows are counters like `cycle` and are
            // gated like it: "When the CY, TM, IR, or HPMn bit in the
            // mcounteren register is clear, attempts to read the cycle, time,
            // instret, or hpmcountern register while executing in S-mode or
            // U-mode will cause an illegal-instruction exception" (Volume
            // II, "Machine Counter-Enable Register"). Bit `n` is counter `n`.
            0xc03..=0xc1f => {
                if !self.counter_enabled(num - num::CYCLE) {
                    return None;
                }
                0
            }
            0xc83..=0xc9f => {
                if self.xlen != Xlen::Rv32 || !self.counter_enabled(num - num::CYCLEH) {
                    return None;
                }
                0
            }

            _ => return None,
        };
        Some(v & mask)
    }

    /// A supervisor register, or `None` when S-mode is not implemented.
    fn s_reg(&self, value: u64) -> Option<u64> {
        if self.ext.s { Some(value) } else { None }
    }

    /// `sie`/`sip`: the machine register filtered through `mideleg`.
    fn s_view(&self, value: u64) -> Option<u64> {
        if self.ext.s {
            Some(value & self.mideleg & irq::S_MASK)
        } else {
            None
        }
    }

    /// Assemble a `pmpcfg` register from the per-entry bytes.
    ///
    /// On RV64 only the even-numbered registers exist and each holds eight
    /// entries; on RV32 every register exists and each holds four.
    fn read_pmpcfg(&self, index: u32) -> Option<u64> {
        let (per, first) = match self.xlen {
            Xlen::Rv32 => (4usize, index as usize * 4),
            Xlen::Rv64 => {
                if index & 1 != 0 {
                    return None;
                }
                (8usize, index as usize / 2 * 8)
            }
        };
        let mut v = 0u64;
        for i in 0..per {
            let entry = first + i;
            if entry < self.pmp_count {
                v |= u64::from(self.pmpcfg[entry]) << (8 * i);
            }
        }
        Some(v)
    }

    /// Write the per-entry bytes of a `pmpcfg` register.
    ///
    /// A locked entry (`L` set) ignores writes until the hart is reset, which
    /// is the whole point of the bit.
    fn write_pmpcfg(&mut self, index: u32, value: u64) -> Option<()> {
        let (per, first) = match self.xlen {
            Xlen::Rv32 => (4usize, index as usize * 4),
            Xlen::Rv64 => {
                if index & 1 != 0 {
                    return None;
                }
                (8usize, index as usize / 2 * 8)
            }
        };
        for i in 0..per {
            let entry = first + i;
            if entry >= self.pmp_count {
                break;
            }
            if self.pmpcfg[entry] & 0x80 != 0 {
                continue;
            }
            let mut byte = ((value >> (8 * i)) & 0xff) as u8;
            // Bits 6:5 are reserved and read as zero.
            byte &= 0x9f;
            if self.is_hazard3() {
                // Regions 8 and up are hardwired and ignore writes. Below
                // them the address-matching field holds OFF or NAPOT:
                // "Writing an unsupported value (TOR) will set the region to
                // OFF", and NA4 is one too under a 32-byte granule (RP2350
                // datasheet §3.8.3.1, `hazard3_pmp.v`). The permission bits
                // are stored as written — on this part in the order R, W, X
                // from bit 2 down (erratum RP2350-E6), which
                // `mmu::pmp_perms` undoes.
                if entry >= H3_PMP_DYNAMIC {
                    continue;
                }
                if byte & 0x18 != 0x18 {
                    byte &= !0x18;
                }
                self.pmpcfg[entry] = byte;
                continue;
            }
            // W without R is reserved; the specification says such an encoding
            // must not be produced, so it is cleared rather than honoured.
            if byte & 0b11 == 0b10 {
                byte &= !0b10;
            }
            self.pmpcfg[entry] = byte;
        }
        Some(())
    }

    /// Write a CSR.
    ///
    /// `None` means the access raises an illegal-instruction exception. A
    /// `Some(Some(write))` is a write to `mip` or `sip`, which lives in
    /// [`Lines`] rather than here: the caller hands it to [`Lines::write`].
    #[must_use]
    pub fn write(&mut self, num: u32, value: u64) -> Option<Option<MipWrite>> {
        if !self.accessible(num, true) {
            return None;
        }
        let value = value & self.xmask();
        if self.is_k210()
            && let Some(done) = self.write_1_9_1(num, value)
        {
            return done.then_some(None);
        }
        let mut new_pending = None;
        match num {
            num::FFLAGS => {
                if !self.fp_enabled() {
                    return None;
                }
                self.fcsr = (self.fcsr & !0x1f) | (value & 0x1f);
                self.dirty_fp();
            }
            num::FRM => {
                if !self.fp_enabled() {
                    return None;
                }
                self.fcsr = (self.fcsr & !0xe0) | ((value & 7) << 5);
                self.dirty_fp();
            }
            num::FCSR => {
                if !self.fp_enabled() {
                    return None;
                }
                self.fcsr = value & 0xff;
                self.dirty_fp();
            }

            num::SSTATUS => {
                if !self.ext.s {
                    return None;
                }
                self.mstatus = (self.mstatus & !status::S_WRITABLE) | (value & status::S_WRITABLE);
                self.bump_translation();
            }
            num::SIE => {
                if !self.ext.s {
                    return None;
                }
                let m = self.mideleg & irq::S_MASK;
                self.mie = (self.mie & !m) | (value & m);
            }
            num::STVEC => {
                if !self.ext.s {
                    return None;
                }
                self.stvec = value & !2;
            }
            num::SCOUNTEREN => {
                if !self.ext.s {
                    return None;
                }
                self.scounteren = value & 0xffff_ffff;
            }
            num::SENVCFG => {
                if !self.ext.s {
                    return None;
                }
                self.senvcfg = value & 1;
            }
            num::SSCRATCH => {
                if !self.ext.s {
                    return None;
                }
                self.sscratch = value;
            }
            num::SEPC => {
                if !self.ext.s {
                    return None;
                }
                self.sepc = self.align_epc(value);
            }
            num::SCAUSE => {
                if !self.ext.s {
                    return None;
                }
                self.scause = value;
            }
            num::STVAL => {
                if !self.ext.s {
                    return None;
                }
                self.stval = value;
            }
            num::SIP => {
                if !self.ext.s {
                    return None;
                }
                // A supervisor may only clear its own software interrupt.
                new_pending = Some(MipWrite {
                    mask: self.mideleg & irq::SSI,
                    bits: value,
                });
            }
            num::SATP => {
                if !self.ext.s {
                    return None;
                }
                if self.priv_mode == Priv::Supervisor && self.mstatus & status::TVM != 0 {
                    return None;
                }
                // MODE is WARL: an unsupported mode leaves satp unchanged
                // rather than half-applying, which is what stops a guest
                // enabling Sv48 on a core that only walks Sv39.
                if self.satp_mode_supported(value) {
                    self.satp = value;
                    self.bump_translation();
                }
            }

            num::MSTATUS => {
                // A Hazard3 holds `MIE`, `MPIE`, `MPP`, `MPRV` and `TW`, and
                // nothing else (RP2350 datasheet, `MSTATUS`).
                let writable = if self.is_hazard3() {
                    status::MIE | status::MPIE | status::MPP | status::MPRV | status::TW
                } else {
                    status::M_WRITABLE
                };
                self.mstatus = (self.mstatus & !writable) | (value & writable);
                // Volume II: "xPP fields are WARL fields that can hold only
                // privilege mode x and any implemented privilege mode lower
                // than x." The reserved encoding and a mode this hart was
                // built without are both illegal values; the specification
                // lets an implementation pick what a WARL field reads back
                // as, and machine mode is the safe pick — it is always
                // implemented, and it is the answer that tells the probe the
                // specification describes ("writing that mode to MPP then
                // reading it back") that the mode is not there.
                let held = Priv::from_bits((self.mstatus & status::MPP) >> status::MPP_SHIFT);
                if !held.is_some_and(|mode| self.implements(mode)) {
                    self.mstatus |= status::MPP;
                }
                // A field that only a missing mode would read is read-only
                // zero, each in the specification's own words (Volume II,
                // "Machine Status Registers (mstatus and mstatush)"): "MXR is
                // read-only 0 if S-mode is not supported", "SUM is read-only
                // 0 if S-mode is not supported", "TVM is read-only 0 when
                // S-mode is not supported", "TSR is read-only 0 when S-mode
                // is not supported"; "MPRV is read-only 0 if U-mode is not
                // supported", "If U-mode is not supported, UBE is read-only
                // 0", "TW is read-only 0 when there are no modes less
                // privileged than M"; and "If neither the F extension nor
                // S-mode is implemented, then FS is read-only zero".
                if !self.ext.s {
                    self.mstatus &= !(status::SPP
                        | status::SIE
                        | status::SPIE
                        | status::TVM
                        | status::TSR
                        | status::SUM
                        | status::MXR);
                }
                if !self.ext.u {
                    self.mstatus &= !(status::MPRV | status::TW | status::UBE);
                }
                if !self.ext.f && !self.ext.s {
                    self.mstatus &= !status::FS;
                }
                self.bump_translation();
            }
            num::MSTATUSH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                // Only SBE and MBE live here, and this core is little-endian
                // throughout, so both are read-only zero.
            }
            // misa is WARL and this core cannot turn an extension off at
            // runtime, so a write is legal and does nothing.
            num::MISA => {}
            num::MEDELEG => {
                if !self.ext.s {
                    return None;
                }
                // An M-mode ECALL can never be delegated: there is nothing
                // above M to delegate from.
                self.medeleg = value & !(1 << cause::ECALL_M);
            }
            num::MIDELEG => {
                if !self.ext.s {
                    return None;
                }
                self.mideleg = value & irq::S_MASK;
            }
            // The three machine bits are all a Hazard3's `mie` has.
            num::MIE if self.is_hazard3() => self.mie = value & (irq::MEI | irq::MTI | irq::MSI),
            num::MIE => self.mie = value & irq::ALL,
            num::MTVEC => self.mtvec = value & !2,
            // `CY`, `TM` and `IR`; `IR` and `CY` (RP2350 datasheet).
            num::MCOUNTEREN if self.is_hazard3() => self.mcounteren = value & 0b111,
            num::MCOUNTINHIBIT if self.is_hazard3() => self.mcountinhibit = value & 0b101,
            num::MCOUNTEREN => self.mcounteren = value & 0xffff_ffff,
            num::MCOUNTINHIBIT => self.mcountinhibit = value & 0xffff_fffd,
            // `FIOM` is hardwired to zero on a Hazard3.
            num::MENVCFG if self.is_hazard3() => {}
            num::MENVCFG => self.menvcfg = value,
            num::MENVCFGH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
            }
            num::MSCRATCH => self.mscratch = value,
            num::MEPC => self.mepc = self.align_epc(value),
            // The interrupt bit and a four-bit code are all that is stored.
            num::MCAUSE if self.is_hazard3() => self.mcause = value & 0x8000_000f,
            num::MCAUSE => self.mcause = value,
            // "Hazard3 hardwires mtval to zero" (RP2350 datasheet §3.8.4.1).
            num::MTVAL if self.is_hazard3() => {}
            num::MTVAL => self.mtval = value,
            // Entirely read-only on a Hazard3: there are no supervisor bits
            // for software to own.
            num::MIP if self.is_hazard3() => {}
            num::MIP => {
                // MSIP, MTIP and MEIP are driven by the platform, not by
                // software; only the supervisor bits are writable here.
                new_pending = Some(MipWrite {
                    mask: irq::S_MASK,
                    bits: value,
                });
            }

            num::MCYCLE => self.mcycle = value,
            num::MINSTRET => self.minstret = value,
            num::MCYCLEH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                self.mcycle = (self.mcycle & 0xffff_ffff) | (value << 32);
            }
            num::MINSTRETH => {
                if self.xlen != Xlen::Rv32 {
                    return None;
                }
                self.minstret = (self.minstret & 0xffff_ffff) | (value << 32);
            }

            num::PMPCFG0..=num::PMPCFG15 => {
                self.write_pmpcfg(num - num::PMPCFG0, value)?;
                self.bump_pmp();
            }
            num::PMPADDR0..=num::PMPADDR63 if self.is_hazard3() => {
                let i = (num - num::PMPADDR0) as usize;
                // Thirty bits — the address space is 4 GiB — with the two
                // low ones hardwired to one by the 32-byte granule.
                if i < H3_PMP_DYNAMIC && self.pmpcfg[i] & 0x80 == 0 {
                    self.pmpaddr[i] = (value & 0x3fff_ffff) | 0b11;
                    self.bump_pmp();
                }
            }
            num::PMPCFGM0 if self.ext.xh3pmpm => {
                // The hardwired regions have no bit (`hazard3_pmp.v`).
                self.pmpcfgm0 = (value & ((1 << H3_PMP_DYNAMIC) - 1)) as u16;
                self.bump_pmp();
            }
            num::MSLEEP if self.ext.xh3power => self.msleep = (value & 0b111) as u8,
            num::PMPADDR0..=num::PMPADDR63 => {
                let i = (num - num::PMPADDR0) as usize;
                if i < self.pmp_count {
                    // A locked entry is immutable, and so is the entry below a
                    // locked TOR entry, whose base address it supplies.
                    let locked = self.pmpcfg[i] & 0x80 != 0;
                    let next_tor_locked = i + 1 < self.pmp_count
                        && self.pmpcfg[i + 1] & 0x80 != 0
                        && (self.pmpcfg[i + 1] >> 3) & 3 == 1;
                    if !locked && !next_tor_locked {
                        self.pmpaddr[i] = value & 0x003f_ffff_ffff_ffff;
                        self.bump_pmp();
                    }
                }
            }

            // No triggers exist, so there is nothing for a write to select or
            // configure.
            num::TSELECT | num::TDATA1 | num::TDATA2 | num::TDATA3 | num::TCONTROL => {}

            0xb03..=0xb1f | 0xb83..=0xb9f | 0x323..=0x33f => {}

            _ => return None,
        }
        Some(new_pending)
    }

    /// A write a 1.9.1 hart treats differently from the current
    /// specification: `Some(true)` done, `Some(false)` illegal, `None` the
    /// ordinary path.
    fn write_1_9_1(&mut self, num: u32, value: u64) -> Option<bool> {
        match num {
            num::SATP => {
                if !self.ext.s {
                    return Some(false);
                }
                // `sptbr`: the page number only; the scheme is `mstatus.VM`'s.
                self.satp = (self.satp & !Self::SPTBR_PPN) | (value & Self::SPTBR_PPN);
                self.bump_translation();
            }
            num::MSTATUS => {
                let old_vm = self.mstatus & status::VM;
                let writable = status::M_WRITABLE_1_9_1;
                self.mstatus = (self.mstatus & !writable) | (value & writable);
                // `VM` is WARL over the schemes implemented, Mbare and Sv39:
                // anything else keeps the old one, as an unsupported
                // `satp.MODE` does on a current hart.
                let vm = (self.mstatus & status::VM) >> status::VM_SHIFT;
                if vm != status::VM_MBARE && vm != status::VM_SV39 {
                    self.mstatus = (self.mstatus & !status::VM) | old_vm;
                }
                // `MPP` holds only an implemented mode, as on a current hart.
                let held = Priv::from_bits((self.mstatus & status::MPP) >> status::MPP_SHIFT);
                if !held.is_some_and(|mode| self.implements(mode)) {
                    self.mstatus |= status::MPP;
                }
                if !self.ext.s {
                    self.mstatus &= !(status::SPP
                        | status::SIE
                        | status::SPIE
                        | status::PUM
                        | status::MXR
                        | status::VM);
                }
                if !self.ext.u {
                    self.mstatus &= !status::MPRV;
                }
                if !self.ext.f && !self.ext.s {
                    self.mstatus &= !status::FS;
                }
                self.sync_vm();
                self.bump_translation();
            }
            num::SSTATUS => {
                if !self.ext.s {
                    return Some(false);
                }
                let writable = status::S_WRITABLE_1_9_1;
                self.mstatus = (self.mstatus & !writable) | (value & writable);
                self.bump_translation();
            }
            // No vectored mode in 1.9.1: the two low bits are zero.
            num::MTVEC => self.mtvec = value & !3,
            num::STVEC => {
                if !self.ext.s {
                    return Some(false);
                }
                self.stvec = value & !3;
            }
            num::MUCOUNTEREN => self.scounteren = value & 0xffff_ffff,
            num::MSCOUNTEREN => self.mcounteren = value & 0xffff_ffff,
            num::MCOUNTEREN
            | num::SCOUNTEREN
            | num::MENVCFG
            | num::SENVCFG
            | num::PMPCFG0..=num::PMPCFG15
            | num::PMPADDR0..=num::PMPADDR63 => return Some(false),
            _ => return None,
        }
        Some(true)
    }

    /// Whether the `MODE` field of a proposed `satp` names a scheme this core
    /// walks.
    fn satp_mode_supported(&self, value: u64) -> bool {
        match self.xlen {
            // RV32 has exactly one scheme, Sv32, plus Bare.
            Xlen::Rv32 => true,
            Xlen::Rv64 => matches!(value >> 60, 0 | 8),
        }
    }

    /// Force `mepc`/`sepc` to a legal instruction address.
    ///
    /// Volume II: the low bit is always zero, and the second-lowest is too
    /// unless `C` is implemented — writing an unaligned value must not be able
    /// to make a return jump to one.
    fn align_epc(&self, value: u64) -> u64 {
        if self.ext.c { value & !1 } else { value & !3 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn csrs() -> Csrs {
        Csrs::new(Xlen::Rv64, Extensions::GC, 0, PMP_ENTRIES)
    }

    #[test]
    fn reset_starts_in_machine_mode_with_a_64_bit_misa() {
        let c = csrs();
        assert_eq!(c.priv_mode, Priv::Machine);
        assert_eq!(c.misa() >> 62, 2, "MXL must say 64-bit");
        // "imafdcsu"
        for letter in ['i', 'm', 'a', 'f', 'd', 'c', 's', 'u'] {
            let bit = 1u64 << (letter as u32 - 'a' as u32);
            assert_ne!(c.misa() & bit, 0, "misa is missing {letter}");
        }
    }

    #[test]
    fn read_only_csrs_reject_writes() {
        let mut c = csrs();
        assert!(c.read(num::MHARTID, 0).is_some());
        assert!(c.write(num::MHARTID, 1).is_none());
        assert!(c.read(num::CYCLE, 0).is_some());
        assert!(c.write(num::CYCLE, 1).is_none());
    }

    #[test]
    fn privilege_gates_the_machine_registers() {
        let mut c = csrs();
        c.priv_mode = Priv::Supervisor;
        assert!(c.read(num::MSTATUS, 0).is_none());
        assert!(c.write(num::MSTATUS, 0).is_none());
        assert!(c.read(num::SSTATUS, 0).is_some());
        c.priv_mode = Priv::User;
        assert!(c.read(num::SSTATUS, 0).is_none());
    }

    #[test]
    fn sstatus_is_a_masked_view_of_mstatus() {
        let mut c = csrs();
        c.write(num::MSTATUS, status::MIE | status::SIE | status::MPP)
            .unwrap();
        let s = c.read(num::SSTATUS, 0).unwrap();
        assert_ne!(s & status::SIE, 0);
        assert_eq!(s & status::MIE, 0, "MIE is not visible in sstatus");
        assert_eq!(s & status::MPP, 0, "MPP is not visible in sstatus");
        // Writing sstatus must not disturb the machine-only fields.
        c.write(num::SSTATUS, 0).unwrap();
        assert_ne!(c.mstatus & status::MIE, 0);
        assert_eq!(c.mstatus & status::SIE, 0);
    }

    #[test]
    fn sie_and_sip_are_filtered_through_mideleg() {
        let mut c = csrs();
        c.write(num::MIDELEG, irq::SSI | irq::STI).unwrap();
        c.write(num::MIE, irq::ALL).unwrap();
        let sie = c.read(num::SIE, 0).unwrap();
        assert_eq!(sie, irq::SSI | irq::STI);
        // A supervisor write can only reach the delegated bits.
        c.priv_mode = Priv::Supervisor;
        c.write(num::SIE, 0).unwrap();
        assert_eq!(c.mie & (irq::SSI | irq::STI), 0);
        assert_ne!(c.mie & irq::MEI, 0, "the machine bits survive");
    }

    #[test]
    fn mip_writes_reach_the_lines_not_the_csr_file() {
        let mut c = csrs();
        let out = c.write(num::MIP, irq::SSI | irq::MEI).unwrap().unwrap();
        // Only the supervisor bits are writable; MEIP belongs to the platform.
        assert_eq!(out.mask, irq::S_MASK);
        let lines = Lines::default();
        lines.write(out);
        assert_eq!(lines.pending(), irq::SSI);
    }

    /// The controller's supervisor line and the software `SEIP` bit are two
    /// pieces of state, and a snapshot carries both — as does one taken
    /// before they were told apart, whose single bit restores as the
    /// software half.
    #[test]
    fn the_seip_line_and_the_software_bit_survive_a_snapshot_separately() {
        let lines = Lines::default();
        lines.set_pending(irq::SEI | irq::MTI, true);
        assert_eq!(lines.pending(), irq::SEI | irq::MTI);
        assert_eq!(lines.software(), irq::MTI, "the line is not software's");
        let restored = Lines::default();
        restored.set_all_pending(lines.raw());
        assert_eq!(restored.raw(), lines.raw());
        // The line can still be lowered by whoever drives it.
        restored.set_pending(irq::SEI, false);
        assert_eq!(restored.pending(), irq::MTI);

        // The old encoding: `SEIP` itself, with nothing above it.
        let old = Lines::default();
        old.set_all_pending(irq::SEI);
        assert_eq!(old.pending(), irq::SEI);
        assert_eq!(old.software(), irq::SEI);
    }

    #[test]
    fn a_mip_write_keeps_a_machine_bit_raised_since_the_instruction_read_it() {
        // The interleaving a parallel machine produces: this hart's `csrw sip`
        // has read `mip` and decided what to write, and before it writes, a
        // sibling's store to the CLINT raises this hart's MSIP. The write owns
        // SSIP alone, so MSIP has to survive it.
        let mut c = csrs();
        c.write(num::MIDELEG, irq::S_MASK).unwrap();
        c.priv_mode = Priv::Supervisor;
        let lines = Lines::default();
        lines.set_pending(irq::SSI, true);
        let write = c.write(num::SIP, 0).unwrap().unwrap();
        lines.set_pending(irq::MSI, true);
        lines.set_pending(irq::SEI, true);
        lines.write(write);
        assert_eq!(
            lines.pending(),
            irq::MSI | irq::SEI,
            "SSIP is cleared and nothing else is touched"
        );
        // And the machine register's own write owns the three supervisor bits.
        c.priv_mode = Priv::Machine;
        let write = c.write(num::MIP, irq::STI).unwrap().unwrap();
        lines.set_pending(irq::MTI, true);
        lines.write(write);
        // `SEIP` was raised by `set_pending`, which is the controller's
        // line: the write cleared the software half of that bit, which was
        // already clear, and the line is not a CSR write's to lower.
        assert_eq!(lines.pending(), irq::MSI | irq::MTI | irq::STI | irq::SEI);
        assert_eq!(lines.software(), irq::MSI | irq::MTI | irq::STI);
    }

    #[test]
    fn medeleg_cannot_delegate_a_machine_ecall() {
        let mut c = csrs();
        c.write(num::MEDELEG, u64::MAX).unwrap();
        assert_eq!(c.medeleg & (1 << cause::ECALL_M), 0);
    }

    /// Volume II, "Privilege and Global Interrupt-Enable Stack in mstatus
    /// register": "xPP fields are WARL fields that can hold only privilege
    /// mode x and any implemented privilege mode lower than x."
    /// The `mstatus` fields that only mean something to a mode the hart does
    /// not have are read-only zero.
    ///
    /// Volume II (20240411), "Machine Status Registers (mstatus and
    /// mstatush)", field by field: "MPRV is read-only 0 if U-mode is not
    /// supported."; "MXR is read-only 0 if S-mode is not supported."; "SUM is
    /// read-only 0 if S-mode is not supported or if satp.MODE is read-only
    /// 0."; "If U-mode is not supported, UBE is read-only 0."; "TVM is
    /// read-only 0 when S-mode is not supported."; "TW is read-only 0 when
    /// there are no modes less privileged than M."; "TSR is read-only 0 when
    /// S-mode is not supported."; and "If neither the F extension nor S-mode
    /// is implemented, then FS is read-only zero."
    ///
    /// They were all writable, so M-mode software probing what the hart has
    /// by writing ones and reading back was told it had every one of them.
    #[test]
    fn mstatus_fields_of_an_absent_mode_are_read_only_zero() {
        let all = status::M_WRITABLE;
        let probe = |ext: Extensions| {
            let mut c = Csrs::new(Xlen::Rv64, ext, 0, 0);
            c.write(num::MSTATUS, all).unwrap();
            c.read(num::MSTATUS, 0).unwrap()
        };
        let s_only = status::SUM | status::MXR | status::TVM | status::TSR;
        let s_only = s_only | status::SIE | status::SPIE | status::SPP;
        let u_only = status::MPRV | status::TW | status::UBE;

        // Machine mode alone, no F: nothing but MIE, MPIE and MPP.
        let v = probe(Extensions::I);
        assert_eq!(v & (s_only | u_only | status::FS), 0, "{v:#x}");
        assert_eq!(v & (status::MIE | status::MPIE), status::MIE | status::MPIE);

        // M and U: the U-mode fields appear, the S-mode ones do not, and FS
        // is still nobody's.
        let mut mu = Extensions::I;
        mu.u = true;
        let v = probe(mu);
        assert_eq!(v & u_only, u_only, "{v:#x}");
        assert_eq!(v & (s_only | status::FS), 0, "{v:#x}");

        // F without S: FS "shall not be read-only zero".
        let mut mf = Extensions::I;
        mf.f = true;
        assert_eq!(probe(mf) & status::FS, status::FS);

        // Everything: every field is there.
        let v = probe(Extensions::GC);
        assert_eq!(
            v & (s_only | u_only | status::FS),
            s_only | u_only | status::FS
        );
    }

    #[test]
    fn mpp_holds_only_a_privilege_mode_the_hart_implements() {
        let mpp = |c: &Csrs| (c.read(num::MSTATUS, 0).unwrap() & status::MPP) >> status::MPP_SHIFT;

        // Machine mode only: M is the one mode there is, from reset onwards.
        let mut c = Csrs::new(Xlen::Rv64, Extensions::I, 0, 0);
        assert_eq!(mpp(&c), 3, "reset must not name a mode that does not exist");
        c.write(num::MSTATUS, 0).unwrap();
        assert_eq!(mpp(&c), 3, "U is not implemented");
        c.write(num::MSTATUS, 1 << status::MPP_SHIFT).unwrap();
        assert_eq!(mpp(&c), 3, "S is not implemented");

        // M and U: the probe the specification describes — "M-mode software
        // can determine whether a privilege mode is implemented by writing
        // that mode to MPP then reading it back" — has to say no to S.
        let mut mu = Extensions::I;
        mu.u = true;
        let mut c = Csrs::new(Xlen::Rv64, mu, 0, 0);
        assert_eq!(mpp(&c), 0);
        c.write(num::MSTATUS, 1 << status::MPP_SHIFT).unwrap();
        assert_ne!(mpp(&c), 1, "S is not implemented");
        c.write(num::MSTATUS, 0).unwrap();
        assert_eq!(mpp(&c), 0, "U is");

        // And a full hart holds all three.
        let mut c = csrs();
        for mode in [0, 1, 3] {
            c.write(num::MSTATUS, mode << status::MPP_SHIFT).unwrap();
            assert_eq!(mpp(&c), mode);
        }
    }

    /// Volume II, "Base ISA Control in mstatus Register": "When MXLEN=64, if
    /// U-mode is not supported, then UXL is read-only zero."
    #[test]
    fn uxl_is_zero_on_a_hart_with_no_user_mode() {
        let c = Csrs::new(Xlen::Rv64, Extensions::I, 0, 0);
        assert_eq!(
            (c.read(num::MSTATUS, 0).unwrap() >> status::UXL_SHIFT) & 3,
            0
        );
        assert_eq!(
            (csrs().read(num::MSTATUS, 0).unwrap() >> status::UXL_SHIFT) & 3,
            2
        );
    }

    #[test]
    fn satp_rejects_a_mode_this_core_cannot_walk() {
        let mut c = csrs();
        // Sv48 is mode 9, which this core does not implement.
        c.write(num::SATP, 9 << 60).unwrap();
        assert_eq!(c.satp, 0, "an unsupported mode leaves satp unchanged");
        c.write(num::SATP, 8 << 60 | 0x1234).unwrap();
        assert_eq!(c.satp >> 60, 8);
    }

    #[test]
    fn epc_is_forced_to_an_aligned_address() {
        let mut c = csrs();
        c.write(num::MEPC, 0x1003).unwrap();
        assert_eq!(c.mepc, 0x1002, "C is present, so bit 1 survives");
        let mut c = Csrs::new(Xlen::Rv64, Extensions::I, 0, PMP_ENTRIES);
        c.write(num::MEPC, 0x1003).unwrap();
        assert_eq!(c.mepc, 0x1000, "without C the low two bits are zero");
    }

    #[test]
    fn floating_point_csrs_need_fs_on() {
        let mut c = csrs();
        assert_eq!(c.fs(), status::FS_OFF);
        assert!(c.read(num::FCSR, 0).is_none());
        c.write(num::MSTATUS, 1 << status::FS_SHIFT).unwrap();
        assert!(c.read(num::FCSR, 0).is_some());
        c.write(num::FRM, 3).unwrap();
        assert_eq!(c.read(num::FRM, 0).unwrap(), 3);
        assert_eq!(c.read(num::FCSR, 0).unwrap(), 3 << 5);
        assert_eq!(c.fs(), status::FS_DIRTY, "an FP write dirties the state");
        // SD summarises FS being dirty.
        assert_ne!(c.read_mstatus() >> 63, 0);
    }

    #[test]
    fn counters_are_gated_by_mcounteren() {
        let mut c = csrs();
        c.priv_mode = Priv::Supervisor;
        assert!(c.read(num::CYCLE, 0).is_none());
        c.priv_mode = Priv::Machine;
        c.write(num::MCOUNTEREN, 1).unwrap();
        c.priv_mode = Priv::Supervisor;
        assert!(c.read(num::CYCLE, 0).is_some());
        assert!(c.read(num::TIME, 0).is_none());
    }

    /// Volume II, "Machine Counter-Enable Register": "When the CY, TM, IR, or
    /// HPMn bit in the mcounteren register is clear, attempts to read the
    /// cycle, time, instret, or hpmcountern register while executing in S-mode
    /// or U-mode will cause an illegal-instruction exception."
    #[test]
    fn the_hpm_counter_shadows_are_gated_like_the_other_counters() {
        const HPMCOUNTER3: u32 = 0xc03;
        const HPMCOUNTER31: u32 = 0xc1f;
        let mut c = csrs();
        assert_eq!(c.read(HPMCOUNTER3, 0), Some(0), "M-mode is never gated");
        c.priv_mode = Priv::Supervisor;
        assert!(c.read(HPMCOUNTER3, 0).is_none(), "HPM3 is clear");
        c.priv_mode = Priv::Machine;
        c.write(num::MCOUNTEREN, 1 << 3).unwrap();
        c.priv_mode = Priv::Supervisor;
        assert_eq!(c.read(HPMCOUNTER3, 0), Some(0));
        assert!(c.read(HPMCOUNTER31, 0).is_none(), "one bit per counter");
        // And U-mode needs scounteren as well.
        c.priv_mode = Priv::User;
        assert!(c.read(HPMCOUNTER3, 0).is_none());
        c.priv_mode = Priv::Supervisor;
        c.write(num::SCOUNTEREN, 1 << 3).unwrap();
        c.priv_mode = Priv::User;
        assert_eq!(c.read(HPMCOUNTER3, 0), Some(0));
        // The high halves are RV32 registers.
        c.priv_mode = Priv::Machine;
        assert!(c.read(0xc83, 0).is_none());
        assert!(c.read(0xb83, 0).is_none());
        let mut c = Csrs::new(Xlen::Rv32, Extensions::GC, 0, 0);
        assert_eq!(c.read(0xb83, 0), Some(0));
        assert_eq!(c.read(0xc83, 0), Some(0));
        c.priv_mode = Priv::Supervisor;
        assert!(c.read(0xc83, 0).is_none(), "and gated the same way");
    }

    /// Volume II, "Machine Counter-Enable Register": "When one of these bits
    /// is set, access to the corresponding register is permitted in the next
    /// implemented privilege mode (S-mode if implemented, otherwise U-mode)."
    #[test]
    fn mcounteren_alone_gates_user_mode_on_a_hart_with_no_supervisor() {
        let mut mu = Extensions::I;
        mu.u = true;
        let mut c = Csrs::new(Xlen::Rv64, mu, 0, 0);
        c.priv_mode = Priv::User;
        assert!(c.read(num::CYCLE, 0).is_none());
        assert!(c.read(num::TIME, 0).is_none());
        c.priv_mode = Priv::Machine;
        // There is no scounteren to set: the register does not exist here.
        assert!(c.write(num::SCOUNTEREN, 7).is_none());
        c.write(num::MCOUNTEREN, 0b011).unwrap();
        c.priv_mode = Priv::User;
        assert!(c.read(num::CYCLE, 0).is_some());
        assert!(c.read(num::TIME, 0).is_some());
        assert!(c.read(num::INSTRET, 0).is_none(), "IR is still clear");
    }

    #[test]
    fn pmp_configuration_packs_eight_entries_per_register_on_rv64() {
        let mut c = csrs();
        c.write(num::PMPCFG0, 0x0f0f_0f0f_0f0f_0f0f).unwrap();
        assert_eq!(c.pmpcfg[0], 0x0f);
        assert_eq!(c.pmpcfg[7], 0x0f);
        assert_eq!(c.read(num::PMPCFG0, 0).unwrap(), 0x0f0f_0f0f_0f0f_0f0f);
        // The odd-numbered registers do not exist on RV64.
        assert!(c.read(num::PMPCFG0 + 1, 0).is_none());
        // A locked entry ignores further writes.
        c.write(num::PMPCFG0 + 2, 0x8f).unwrap();
        assert_eq!(c.pmpcfg[8], 0x8f);
        c.write(num::PMPCFG0 + 2, 0x00).unwrap();
        assert_eq!(c.pmpcfg[8], 0x8f);
    }

    #[test]
    fn every_named_csr_has_a_name() {
        // The one guard against `num` and `csr_name` drifting apart.
        for (number, expected) in [
            (num::MSTATUS, "mstatus"),
            (num::SATP, "satp"),
            (num::MHARTID, "mhartid"),
            (num::FCSR, "fcsr"),
            (num::PMPADDR0, "pmpaddr0"),
        ] {
            assert_eq!(csr_name(number), Some(expected));
        }
        assert_eq!(csr_name(0x7ff), None);
        // Every register the access path knows must also have a name, or the
        // monitor prints a bare number for something this core implements.
        let c = csrs();
        for number in 0u32..0x1000 {
            // The counters and the performance monitors are deliberately
            // nameless past the first few, and the PMP banks past entry zero.
            let banked = (num::PMPCFG0..=num::PMPADDR63).contains(&number)
                || (0xb03..=0xc9f).contains(&number)
                || (0x323..=0x33f).contains(&number);
            if c.read(number, 0).is_some() && !banked {
                assert!(csr_name(number).is_some(), "csr {number:#x} has no name");
            }
        }
    }

    #[test]
    fn unknown_csrs_are_illegal() {
        let c = csrs();
        assert!(c.read(0x7ff, 0).is_none());
        assert!(c.read(0x200, 0).is_none());
    }

    #[test]
    fn interrupt_lines_are_atomic_and_outside_the_lock() {
        let lines = Lines::default();
        lines.set_pending(irq::MTI, true);
        assert_eq!(lines.pending(), irq::MTI);
        lines.set_pending(irq::MEI, true);
        assert_eq!(lines.pending(), irq::MTI | irq::MEI);
        lines.set_pending(irq::MTI, false);
        assert_eq!(lines.pending(), irq::MEI);
        assert!(!lines.take_reset_request());
        lines.request_reset();
        assert!(lines.take_reset_request());
        assert!(!lines.take_reset_request());
    }
}
