//! The KVM acceleration backend: `/dev/kvm` by raw `ioctl`.
//!
//! `ROADMAP.md` §10's first item, and the substance of phase 7: *"`/dev/kvm`,
//! vCPU fd, the `kvm_run` shared page, MMIO/PIO exits routed back into the
//! address-space layer"*. Guest code runs on the host's own silicon; every
//! access the guest makes that is not plain RAM comes back out as an exit and
//! is served by the same [`AddressSpace`] and the same device models the
//! interpreter uses. That last clause is the whole point — an accelerated
//! machine is the same machine, running faster.
//!
//! # Sources
//!
//! Everything here was written from the published KVM ABI. The `ioctl`
//! numbers, the structure layouts and the exit-reason values are stable ABI
//! and are cited where they appear:
//!
//! * `Documentation/virt/kvm/api.rst` — the normative description of every
//!   `ioctl` used below, the `kvm_run` fields, and the capability numbers.
//! * `include/uapi/linux/kvm.h` — the numbers themselves, which are
//!   **transcribed** rather than included: `ROADMAP.md` §0 forbids a C
//!   toolchain in the tree, so there is no header to `#include` and no
//!   `bindgen` to run.
//! * `include/uapi/asm-generic/ioctl.h` for the `_IOC` encoding, which is
//!   reproduced as a `const fn` rather than as a table of magic constants — a
//!   number derived from its direction, type, ordinal and struct size is a
//!   number that can be checked by reading it.
//!
//! Every transcribed structure is followed by a `const` assertion on its size,
//! because the size is *part of* the `ioctl` number: a field of the wrong width
//! produces a request the kernel does not recognise, and the assertion turns
//! that into a compile error rather than an `ENOTTY` at run time.
//!
//! # A vCPU is not a processor until it has been told what it is
//!
//! `KVM_CREATE_VCPU` produces a processor whose every `CPUID` leaf answers
//! zero, and a guest reads that table before it does anything else: an x86-64
//! kernel's own entry path checks the long-mode bit, and the kernel refuses
//! `EFER.LME` for a guest whose `CPUID` does not claim long mode. So
//! [`Vm::create_vcpu`] installs one — `KVM_GET_SUPPORTED_CPUID` from
//! `/dev/kvm`, filtered by [`board_cpuid`], `KVM_SET_CPUID2` onto the vCPU
//! before its first entry, which is also the last moment the kernel accepts
//! one. The filter is where the board gets a say in what its processor claims
//! to be, and [`board_cpuid`] argues each removal.
//!
//! # The exit flag, and why there is no signal here
//!
//! `CLAUDE.md`: *"Stopping the world … uses the safe-point protocol: a
//! generation counter plus a per-CPU exit flag checked at block boundaries.
//! Never a signal — wasm has none."* The conventional way to pull a KVM vCPU
//! out of the guest is exactly a signal: block `SIGUSR1`, hand KVM a signal
//! mask with `KVM_SET_SIGNAL_MASK`, and `kill` the thread. That design is
//! unavailable here, and the resolution is worth stating rather than hiding.
//!
//! Three facts make the signal unnecessary for correctness:
//!
//! 1. **A `KVM_RUN` return *is* a block boundary.** The safe-point contract
//!    asks a core to check its flag between blocks and unwind. Under KVM the
//!    guest leaves hardware on every MMIO access, every port access, every
//!    `HLT`, every interrupt window and every timer tick, and
//!    [`Vcpu::run_to_exit`] checks [`ExitFlag::raised`] at each of those points
//!    before re-entering. So a stop request is honoured at the next exit,
//!    which on any machine with a running timer is microseconds away.
//! 2. **`immediate_exit` closes the race the signal existed to close.** The
//!    reason the conventional design needs a signal *mask* at all is that a
//!    flag checked in userspace can be set in the window between the check and
//!    the `VMENTER`, and the run would then not see it. `KVM_CAP_IMMEDIATE_EXIT`
//!    (capability 136) is a byte in the shared `kvm_run` page that the kernel
//!    itself re-checks with interrupts disabled just before entry, returning
//!    `EINTR` instead of entering. Writing the exit flag through to that byte
//!    makes the check-then-enter sequence atomic **with no signal and no
//!    signal mask**, which is strictly better than the usual arrangement, not
//!    a workaround for it.
//! 3. **Nothing in the crate above this needs anything else.** A retopology, a
//!    snapshot or a reset waits on [`SafePoint`](crate::core::sched::SafePoint),
//!    and this backend reaches that state by returning from `run_to_exit`.
//!
//! What this mechanism genuinely does not do, said plainly: **it cannot end a
//! guest entry that is already under way.** A vCPU spinning in a
//! register-only loop touches no device, so it reaches none of the three
//! points above and the flag it would honour is never looked at. The stop
//! therefore arrives at the next exit, which on any machine with a running
//! timer is microseconds away — bounded in practice, unbounded in theory.
//!
//! That is a statement about *stopping the world*, and it is still true.
//! What used to follow it — that a guest taking no exits is not preemptible
//! at all, because forcing one would need the signal this project has ruled
//! out — is no longer true, and [`preempt`](super::preempt) is why:
//! [`Vcpu::set_preempt_nanos`] arms a per-thread interval timer for the length
//! of a run loop, so an entry ends within a bounded span whether or not the
//! guest cooperates. Its module documentation works through why every
//! signal-free alternative fails and why the rule that forbids a signal here
//! does not reach it. The two mechanisms are separate on purpose: a
//! preemption is *"come back, time has moved"* and resumes immediately, while
//! a safe point is *"stay out until told"*, and the exit flag remains the only
//! thing that says the second.
//!
//! # Determinism
//!
//! An accelerated run is **not reproducible** and this module never pretends
//! otherwise. Instruction counts, the instant an interrupt is taken and the
//! host TSC are all outside our control, so the state hash of an accelerated
//! run is meaningless. [`Vcpu::into_runnable`] therefore *refuses* a
//! deterministic [`ThreadingMode`], which is the same structural refusal
//! `Machine::set_recorder` makes rather than a comment asking callers to be
//! careful.

use alloc::sync::Arc;
use alloc::vec::Vec;
use core::marker::PhantomData;
use core::mem::size_of;

use crate::core::exec::{Access, Exit, ExitMask, ExitReason, ExitingCore, Run};
use crate::core::sched::{Budget, Consumed, ExitFlag, ThreadingMode};
use crate::core::space::{AddressSpace, HOST_PAGE, MemAttrs, RamStore, RequesterId, RomStore};
use crate::core::sync::{LockRank, Mutex};

use super::preempt::Kicker;
use super::sys::{self, Fd, PAGE_SIZE, SysResult, errno};
use super::{AccelError, AccelResult};

// ---------------------------------------------------------------------------
// the ABI, transcribed
// ---------------------------------------------------------------------------

/// The `ioctl` type byte KVM claims: `'K' << 1 | 0x2e`… in practice the
/// literal `0xAE`, which `include/uapi/linux/kvm.h` spells `KVMIO`.
const KVMIO: u64 = 0xAE;

/// `_IOC_NONE`: the request carries no argument, or an integer one.
const DIR_NONE: u64 = 0;
/// `_IOC_WRITE`: userspace hands the kernel a structure.
const DIR_WRITE: u64 = 1;
/// `_IOC_READ`: the kernel fills a structure in.
const DIR_READ: u64 = 2;
/// `_IOC_READ | _IOC_WRITE`: userspace fills part of a structure in and the
/// kernel fills the rest. `KVM_GET_MSRS` is the one request here that is both.
const DIR_RW: u64 = DIR_READ | DIR_WRITE;

/// The `_IOC` encoding from `asm-generic/ioctl.h`, for the "asm-generic"
/// architectures — which x86, ARM and RISC-V all are.
///
/// `dir` occupies bits 30-31, the argument `size` bits 16-29, the type byte
/// bits 8-15 and the ordinal bits 0-7.
#[must_use]
const fn ioc(dir: u64, nr: u64, size: u64) -> u64 {
    (dir << 30) | (size << 16) | (KVMIO << 8) | nr
}

/// A request whose argument is an integer, or which takes none.
#[derive(Debug, Clone, Copy)]
struct ReqVal(u64);

/// A request whose argument is a pointer to `T`.
///
/// The pairing of the request number with the structure type is established
/// **once**, in the constant table below, and carried by the type system from
/// there. That is what makes [`ioctl_struct`] a safe function: its `unsafe`
/// block's invariant — *this number's UAPI argument is this Rust type* — is
/// upheld by construction rather than by every call site remembering.
#[derive(Debug)]
struct Req<T>(u64, PhantomData<fn() -> T>);

impl<T> Clone for Req<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T> Copy for Req<T> {}

impl<T> Req<T> {
    const fn new(nr: u64) -> Req<T> {
        Req(nr, PhantomData)
    }
}

/// `KVM_GET_API_VERSION`. Must answer 12; it has since 2.6.22 and the
/// documentation says an older number means "do not use this interface".
const KVM_GET_API_VERSION: ReqVal = ReqVal(ioc(DIR_NONE, 0x00, 0));
/// `KVM_CREATE_VM`. The argument is the machine type; 0 on x86.
const KVM_CREATE_VM: ReqVal = ReqVal(ioc(DIR_NONE, 0x01, 0));
/// `KVM_CHECK_EXTENSION`. The argument is a `KVM_CAP_*` number.
const KVM_CHECK_EXTENSION: ReqVal = ReqVal(ioc(DIR_NONE, 0x03, 0));
/// `KVM_GET_VCPU_MMAP_SIZE`: how much of the vCPU descriptor to map.
const KVM_GET_VCPU_MMAP_SIZE: ReqVal = ReqVal(ioc(DIR_NONE, 0x04, 0));
/// `KVM_CREATE_VCPU`. The argument is the vCPU id.
const KVM_CREATE_VCPU: ReqVal = ReqVal(ioc(DIR_NONE, 0x41, 0));
/// `KVM_SET_TSS_ADDR`: three pages of scratch an Intel part without
/// unrestricted-guest support needs to run real mode at all.
const KVM_SET_TSS_ADDR: ReqVal = ReqVal(ioc(DIR_NONE, 0x47, 0));
/// `KVM_RUN`: enter the guest. No argument.
const KVM_RUN: ReqVal = ReqVal(ioc(DIR_NONE, 0x80, 0));
/// `KVM_NMI`: queue a non-maskable interrupt. No argument, and no vector —
/// `NMI` is vectored through entry 2 by the architecture, which is why it has
/// its own request rather than travelling through `KVM_INTERRUPT`.
const KVM_NMI: ReqVal = ReqVal(ioc(DIR_NONE, 0x9a, 0));
/// `KVM_GET_TSC_KHZ`: the frequency the guest's time-stamp counter advances
/// at. The other half of what makes a `RDTSC` reading mean anything on the far
/// side of an engine switch.
const KVM_GET_TSC_KHZ: ReqVal = ReqVal(ioc(DIR_NONE, 0xa3, 0));

/// `KVM_SET_USER_MEMORY_REGION`.
const KVM_SET_USER_MEMORY_REGION: Req<KvmUserspaceMemoryRegion> = Req::new(ioc(
    DIR_WRITE,
    0x46,
    size_of::<KvmUserspaceMemoryRegion>() as u64,
));
/// `KVM_SET_IDENTITY_MAP_ADDR`: one page, likewise for real mode on VMX.
const KVM_SET_IDENTITY_MAP_ADDR: Req<u64> = Req::new(ioc(DIR_WRITE, 0x48, size_of::<u64>() as u64));
/// `KVM_GET_REGS`.
const KVM_GET_REGS: Req<KvmRegs> = Req::new(ioc(DIR_READ, 0x81, size_of::<KvmRegs>() as u64));
/// `KVM_SET_REGS`.
const KVM_SET_REGS: Req<KvmRegs> = Req::new(ioc(DIR_WRITE, 0x82, size_of::<KvmRegs>() as u64));
/// `KVM_GET_SREGS`.
const KVM_GET_SREGS: Req<KvmSregs> = Req::new(ioc(DIR_READ, 0x83, size_of::<KvmSregs>() as u64));
/// `KVM_SET_SREGS`.
const KVM_SET_SREGS: Req<KvmSregs> = Req::new(ioc(DIR_WRITE, 0x84, size_of::<KvmSregs>() as u64));
/// `KVM_INTERRUPT`: inject one vector, for a VM whose interrupt controller
/// lives in userspace — which every board in this crate's does.
const KVM_INTERRUPT: Req<KvmInterrupt> =
    Req::new(ioc(DIR_WRITE, 0x86, size_of::<KvmInterrupt>() as u64));
/// `KVM_GET_FPU`.
const KVM_GET_FPU: Req<KvmFpu> = Req::new(ioc(DIR_READ, 0x8c, size_of::<KvmFpu>() as u64));
/// `KVM_SET_FPU`.
const KVM_SET_FPU: Req<KvmFpu> = Req::new(ioc(DIR_WRITE, 0x8d, size_of::<KvmFpu>() as u64));
/// `KVM_GET_XSAVE`: the vCPU's whole extended-state image.
///
/// `api.rst` section 4.42: capability `KVM_CAP_XSAVE`, a vcpu ioctl, parameter
/// `struct kvm_xsave` (out). Used for one thing here — see
/// [`Vcpu::set_fpu`] — and that thing is not reading it.
const KVM_GET_XSAVE: Req<KvmXsave> = Req::new(ioc(DIR_READ, 0xa4, size_of::<KvmXsave>() as u64));
/// `KVM_SET_XSAVE` (`api.rst` section 4.43).
const KVM_SET_XSAVE: Req<KvmXsave> = Req::new(ioc(DIR_WRITE, 0xa5, size_of::<KvmXsave>() as u64));
/// `KVM_GET_DEBUGREGS`.
const KVM_GET_DEBUGREGS: Req<KvmDebugregs> =
    Req::new(ioc(DIR_READ, 0xa1, size_of::<KvmDebugregs>() as u64));
/// `KVM_SET_DEBUGREGS`.
const KVM_SET_DEBUGREGS: Req<KvmDebugregs> =
    Req::new(ioc(DIR_WRITE, 0xa2, size_of::<KvmDebugregs>() as u64));
/// `KVM_GET_VCPU_EVENTS`: the interruptibility state — the pending exception,
/// the pending and blocked `NMI`, and the **interrupt shadow**.
///
/// None of it is reachable through any other request. `KVM_GET_SREGS` reports
/// `RFLAGS.IF`, which says whether the guest *wants* interrupts; this says
/// whether the processor is currently allowed to take one, which is a
/// different question for exactly one instruction after a `STI`, a `MOV SS`
/// or a `POP SS` (*Intel SDM* volume 2B, `STI`; volume 3A §6.8.3).
const KVM_GET_VCPU_EVENTS: Req<KvmVcpuEvents> =
    Req::new(ioc(DIR_READ, 0x9f, size_of::<KvmVcpuEvents>() as u64));
/// `KVM_SET_VCPU_EVENTS`.
const KVM_SET_VCPU_EVENTS: Req<KvmVcpuEvents> =
    Req::new(ioc(DIR_WRITE, 0xa0, size_of::<KvmVcpuEvents>() as u64));

/// `KVM_GET_MSRS`, and `KVM_SET_MSRS` below it.
///
/// **The size in these two numbers is eight, not the size of the argument**,
/// and that is the ABI rather than a mistake: `struct kvm_msrs` ends in a
/// flexible array, so the `_IOC` size is the *header's* — two `__u32` — and
/// the entry count in the header says how much more the kernel may touch.
/// They are therefore plain `u64`s rather than [`Req`] values, because the
/// invariant `Req` exists to carry (*the number names this exact type*) is not
/// true of either.
const KVM_GET_MSRS: u64 = ioc(DIR_RW, 0x88, 8);
/// See [`KVM_GET_MSRS`].
const KVM_SET_MSRS: u64 = ioc(DIR_WRITE, 0x89, 8);

/// `KVM_GET_SUPPORTED_CPUID`, on the `/dev/kvm` handle, and `KVM_SET_CPUID2`
/// on a vCPU below it.
///
/// Both encode the size of `struct kvm_cpuid2`'s **header** — two `__u32` —
/// for [`KVM_GET_MSRS`]'s reason: the structure ends in a flexible array and
/// `nent` says how far into it the kernel may reach. So, like the MSR pair,
/// they are plain `u64`s rather than [`Req`]s.
const KVM_GET_SUPPORTED_CPUID: u64 = ioc(DIR_RW, 0x05, 8);
/// See [`KVM_GET_SUPPORTED_CPUID`].
const KVM_SET_CPUID2: u64 = ioc(DIR_WRITE, 0x90, 8);

const _: () = assert!(
    PAGE_SIZE == HOST_PAGE,
    "core::space aligns its stores to a different page than this backend asks for"
);

/// `KVM_CAP_USER_MEMORY`: the memory-slot interface exists. Without it there
/// is nothing to run out of.
pub const KVM_CAP_USER_MEMORY: u64 = 3;
/// `KVM_CAP_SET_TSS_ADDR`.
pub const KVM_CAP_SET_TSS_ADDR: u64 = 4;
/// `KVM_CAP_NR_MEMSLOTS`: how many memory regions this VM may hold.
pub const KVM_CAP_NR_MEMSLOTS: u64 = 10;
/// `KVM_CAP_READONLY_MEM`: a memory slot may be marked read-only, so that a
/// guest *write* to it leaves hardware as an MMIO exit while reads and
/// **instruction fetches** are served straight from the host pages.
///
/// The capability firmware needs. KVM's instruction emulator declines to fetch
/// through an MMIO exit, so a ROM that is not a slot is a board that cannot
/// execute its own reset vector.
pub const KVM_CAP_READONLY_MEM: u64 = 81;
/// `KVM_CAP_IMMEDIATE_EXIT`: the signal-free way to decline to enter the
/// guest. See the module documentation.
pub const KVM_CAP_IMMEDIATE_EXIT: u64 = 136;
/// `KVM_CAP_XSAVE`: `KVM_GET_XSAVE` and `KVM_SET_XSAVE` exist.
pub const KVM_CAP_XSAVE: u64 = 55;
/// `KVM_CAP_XSAVE2`: asked of the **VM** descriptor, how many bytes
/// `KVM_SET_XSAVE` reads from its argument. See `Vm::xsave_fits`.
pub const KVM_CAP_XSAVE2: u64 = 208;

/// `KVM_MEM_READONLY`, the flag that makes a slot's pages read-only to the
/// guest.
const KVM_MEM_READONLY: u32 = 1 << 1;

/// The API version every kernel since 2.6.22 reports.
pub const KVM_API_VERSION: i64 = 12;

/// `struct kvm_userspace_memory_region`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct KvmUserspaceMemoryRegion {
    slot: u32,
    flags: u32,
    guest_phys_addr: u64,
    memory_size: u64,
    userspace_addr: u64,
}
const _: () = assert!(size_of::<KvmUserspaceMemoryRegion>() == 32);

/// `struct kvm_regs` — the general-purpose file plus `rip` and `rflags`.
///
/// The field *order* is the UAPI's (`rax, rbx, rcx, rdx` — note that `rbx`
/// comes second, not `rcx`), not the encoding order the ModRM byte uses.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmRegs {
    /// Accumulator.
    pub rax: u64,
    /// Base.
    pub rbx: u64,
    /// Count.
    pub rcx: u64,
    /// Data.
    pub rdx: u64,
    /// Source index.
    pub rsi: u64,
    /// Destination index.
    pub rdi: u64,
    /// Stack pointer.
    pub rsp: u64,
    /// Base pointer.
    pub rbp: u64,
    /// `R8` through `R15`, in that order.
    pub r: [u64; 8],
    /// Instruction pointer.
    pub rip: u64,
    /// The flags register, zero-extended.
    pub rflags: u64,
}
const _: () = assert!(size_of::<KvmRegs>() == 144);

/// `struct kvm_segment` — a selector with the descriptor cached behind it.
///
/// `limit` is the **expanded, inclusive** byte limit, the same convention
/// [`cpu::x86::prot::SegReg`](crate::cpu::x86::prot::SegReg) uses, with `g`
/// reported separately as the granularity bit that produced it.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmSegment {
    /// The cached base address.
    pub base: u64,
    /// The cached limit, expanded and inclusive.
    pub limit: u32,
    /// The selector last loaded.
    pub selector: u16,
    /// The descriptor's four-bit type field.
    pub kind: u8,
    /// Present.
    pub present: u8,
    /// Descriptor privilege level.
    pub dpl: u8,
    /// Default operand size, or "big" for a stack segment.
    pub db: u8,
    /// Not a system descriptor.
    pub s: u8,
    /// A 64-bit code segment.
    pub l: u8,
    /// Granularity: the stored limit counted 4 KiB pages.
    pub g: u8,
    /// Available to software.
    pub avl: u8,
    /// The segment is unusable — a null selector loaded into a data register.
    pub unusable: u8,
    /// Padding to the structure's 8-byte alignment.
    pub padding: u8,
}
const _: () = assert!(size_of::<KvmSegment>() == 24);

/// `struct kvm_dtable` — the GDT and IDT registers.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmDtable {
    /// The table's linear base.
    pub base: u64,
    /// Its inclusive byte limit.
    pub limit: u16,
    /// Padding to the structure's 8-byte alignment.
    pub padding: [u16; 3],
}
const _: () = assert!(size_of::<KvmDtable>() == 16);

/// `struct kvm_sregs` — segments, descriptor tables, control registers.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmSregs {
    /// Code segment.
    pub cs: KvmSegment,
    /// Data segment.
    pub ds: KvmSegment,
    /// Extra segment.
    pub es: KvmSegment,
    /// The 386's first extra segment.
    pub fs: KvmSegment,
    /// The 386's second extra segment.
    pub gs: KvmSegment,
    /// Stack segment.
    pub ss: KvmSegment,
    /// The task register.
    pub tr: KvmSegment,
    /// The local descriptor table register.
    pub ldt: KvmSegment,
    /// The global descriptor table register.
    pub gdt: KvmDtable,
    /// The interrupt descriptor table register.
    pub idt: KvmDtable,
    /// Control register 0.
    pub cr0: u64,
    /// Control register 2: the last faulting linear address.
    pub cr2: u64,
    /// Control register 3: the page-table base.
    pub cr3: u64,
    /// Control register 4: the extension enables.
    pub cr4: u64,
    /// Control register 8: the task-priority register.
    pub cr8: u64,
    /// `IA32_EFER`.
    pub efer: u64,
    /// The local APIC's base address register.
    pub apic_base: u64,
    /// Which of the 256 interrupt vectors are pending injection.
    pub interrupt_bitmap: [u64; 4],
}
const _: () = assert!(size_of::<KvmSregs>() == 312);

/// `struct kvm_interrupt` — the vector to inject.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmInterrupt {
    /// The interrupt vector, 0-255.
    pub irq: u32,
}
const _: () = assert!(size_of::<KvmInterrupt>() == 4);

/// `struct kvm_fpu` — the x87 and SSE register files, in `FXSAVE` shape.
///
/// The tag word is the **abridged** one `FXSAVE` writes — one bit per physical
/// register, set when the register is not empty — rather than the two-bits-per
/// register word `FNSTENV` produces. Converting between them is
/// [`state::fpu_from_kvm`](crate::accel::state::fpu_from_kvm)'s job, and it is
/// not lossless in the direction that matters: recovering *valid* from *zero*
/// from *special* means re-examining the register's own encoding, which is
/// exactly what `FXRSTOR` does (*Intel SDM* volume 1 §8.1.7).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmFpu {
    /// The eight data registers in **stack** order — `fpr[0]` is `ST(0)` —
    /// each a 10-byte extended value in the low bytes of a 16-byte slot.
    pub fpr: [[u8; 16]; 8],
    /// The control word.
    pub fcw: u16,
    /// The status word.
    pub fsw: u16,
    /// The abridged tag word: bit `i` set means **physical** register `i` is
    /// not empty. Not the same index as [`fpr`](KvmFpu::fpr)'s unless `TOP`
    /// is zero.
    pub ftwx: u8,
    /// Padding.
    pub pad1: u8,
    /// The last escape opcode, eleven bits.
    pub last_opcode: u16,
    /// The last instruction pointer.
    pub last_ip: u64,
    /// The last data pointer.
    pub last_dp: u64,
    /// `XMM0` through `XMM15`, little-endian.
    pub xmm: [[u8; 16]; 16],
    /// The SSE control and status register.
    pub mxcsr: u32,
    /// Padding.
    pub pad2: u32,
}
const _: () = assert!(size_of::<KvmFpu>() == 416);

/// `struct kvm_xsave` — the extended-state image, `__u32 region[1024]`.
///
/// Bytes rather than the UAPI's words, because every field this crate touches
/// in it is at a byte offset from a manual and none of them is a `__u32`; the
/// alignment is kept the same. The first 512 bytes are the `FXSAVE` image and
/// the 64 after them the `XSAVE` header, whose first eight bytes are
/// `XSTATE_BV` — one bit per state component, saying whether the area holds
/// that component or the component is in its **initial configuration** and the
/// area is to be ignored (*Intel SDM* volume 1 §13.4.1 and §13.4.2).
#[repr(C, align(4))]
#[derive(Clone, Copy)]
struct KvmXsave {
    region: [u8; 4096],
}
const _: () = assert!(size_of::<KvmXsave>() == 4096);

/// Offsets into the `FXSAVE` image at the head of a [`KvmXsave`], 64-bit form
/// (*Intel SDM* volume 1 Table 10-2), and of `XSTATE_BV` behind it.
mod xsave {
    pub(super) const FCW: usize = 0;
    pub(super) const FSW: usize = 2;
    pub(super) const FTW: usize = 4;
    pub(super) const FOP: usize = 6;
    pub(super) const FIP: usize = 8;
    pub(super) const FDP: usize = 16;
    pub(super) const MXCSR: usize = 24;
    pub(super) const ST: usize = 32;
    pub(super) const XMM: usize = 160;
    pub(super) const XSTATE_BV: usize = 512;
    /// `XSTATE_BV` bit 0, x87 state, and bit 1, SSE state.
    pub(super) const X87_AND_SSE: u8 = 0b11;
}

impl KvmXsave {
    /// Write a [`KvmFpu`] over the legacy region, and mark the x87 and SSE
    /// components present. Everything else in the image — `MXCSR_MASK`, the
    /// `YMM` halves, whatever further components this host has — is left as
    /// the kernel handed it over.
    fn put_legacy(&mut self, fpu: &KvmFpu) {
        let r = &mut self.region;
        r[xsave::FCW..xsave::FCW + 2].copy_from_slice(&fpu.fcw.to_le_bytes());
        r[xsave::FSW..xsave::FSW + 2].copy_from_slice(&fpu.fsw.to_le_bytes());
        r[xsave::FTW] = fpu.ftwx;
        r[xsave::FOP..xsave::FOP + 2].copy_from_slice(&fpu.last_opcode.to_le_bytes());
        r[xsave::FIP..xsave::FIP + 8].copy_from_slice(&fpu.last_ip.to_le_bytes());
        r[xsave::FDP..xsave::FDP + 8].copy_from_slice(&fpu.last_dp.to_le_bytes());
        r[xsave::MXCSR..xsave::MXCSR + 4].copy_from_slice(&fpu.mxcsr.to_le_bytes());
        for (i, st) in fpu.fpr.iter().enumerate() {
            r[xsave::ST + 16 * i..xsave::ST + 16 * (i + 1)].copy_from_slice(st);
        }
        for (i, xmm) in fpu.xmm.iter().enumerate() {
            r[xsave::XMM + 16 * i..xsave::XMM + 16 * (i + 1)].copy_from_slice(xmm);
        }
        r[xsave::XSTATE_BV] |= xsave::X87_AND_SSE;
    }
}

/// `struct kvm_debugregs` — `DR0`-`DR3`, `DR6` and `DR7`.
///
/// `DR4` and `DR5` are aliases of `DR6` and `DR7` on every part that has them,
/// which is why neither the structure nor the hardware carries them.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmDebugregs {
    /// `DR0` through `DR3`: the four breakpoint addresses.
    pub db: [u64; 4],
    /// `DR6`, the status register.
    pub dr6: u64,
    /// `DR7`, the control register.
    pub dr7: u64,
    /// Flags; none are defined and it must be zero.
    pub flags: u64,
    /// Reserved.
    pub reserved: [u64; 9],
}
const _: () = assert!(size_of::<KvmDebugregs>() == 128);

/// `struct kvm_vcpu_events`'s `exception` member: an exception the processor
/// owes the guest but has not delivered.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmEventException {
    /// Whether one is queued for injection on the next entry.
    pub injected: u8,
    /// Its vector.
    pub nr: u8,
    /// Whether [`error_code`](KvmEventException::error_code) means anything.
    pub has_error_code: u8,
    /// Whether one is pending. Valid only with
    /// [`VCPUEVENT_VALID_PAYLOAD`](events::VCPUEVENT_VALID_PAYLOAD).
    pub pending: u8,
    /// The error code the exception pushes.
    pub error_code: u32,
}

/// `struct kvm_vcpu_events`'s `interrupt` member.
///
/// The one this crate reads: [`shadow`](KvmEventInterrupt::shadow) is the
/// state that makes `STI; HLT` a race-free idiom and that nothing else in the
/// ABI reports.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmEventInterrupt {
    /// Whether a vector is queued for injection on the next entry.
    pub injected: u8,
    /// That vector.
    pub nr: u8,
    /// Whether it is a software interrupt rather than an external one.
    pub soft: u8,
    /// The interrupt shadow: a mask of
    /// [`SHADOW_INT_MOV_SS`](events::SHADOW_INT_MOV_SS) and
    /// [`SHADOW_INT_STI`](events::SHADOW_INT_STI). Valid only when the kernel
    /// sets [`VCPUEVENT_VALID_SHADOW`](events::VCPUEVENT_VALID_SHADOW) in
    /// [`KvmVcpuEvents::flags`], which is how a host without
    /// `KVM_CAP_INTR_SHADOW` says so without a separate capability probe.
    pub shadow: u8,
}

/// `struct kvm_vcpu_events`'s `nmi` member.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmEventNmi {
    /// Whether one is queued for injection on the next entry.
    pub injected: u8,
    /// Whether one is latched and owed. Written back only with
    /// [`VCPUEVENT_VALID_NMI_PENDING`](events::VCPUEVENT_VALID_NMI_PENDING).
    pub pending: u8,
    /// Whether `NMI` is blocked — the processor is between an `NMI` and the
    /// `IRET` that ends it (*Intel SDM* volume 3A section 6.7.1).
    pub masked: u8,
    /// Padding.
    pub pad: u8,
}

/// `struct kvm_vcpu_events`'s `smi` member: system-management mode.
///
/// Nothing in this crate models it. It is transcribed because the structure
/// has to be the right size and because a *load* must hand every one of these
/// bytes back unchanged.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmEventSmi {
    /// Whether the processor is in system-management mode.
    pub smm: u8,
    /// Whether an `SMI` is pending.
    pub pending: u8,
    /// Whether the `SMI` arrived inside an `NMI` handler.
    pub smm_inside_nmi: u8,
    /// Whether an `INIT` was latched while in system-management mode.
    pub latched_init: u8,
}

/// `struct kvm_vcpu_events` — the processor's **interruptibility**, which is
/// architectural state no other request reports.
///
/// Transcribed from `Documentation/virt/kvm/api.rst` section 4.31, which
/// prints the structure. `triple_fault`, which later kernels carve out of
/// [`reserved`](KvmVcpuEvents::reserved), is deliberately left inside it: the
/// size is part of the `ioctl` number, so the structure cannot grow, and a
/// backend that does not model a triple-fault *event* has nothing to put in
/// the field but has to hand its bytes back untouched.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmVcpuEvents {
    /// The pending or injected exception.
    pub exception: KvmEventException,
    /// The pending or injected interrupt, and the interrupt shadow.
    pub interrupt: KvmEventInterrupt,
    /// The non-maskable interrupt's pending and blocked state.
    pub nmi: KvmEventNmi,
    /// The Start-Up vector a processor waiting for one would take.
    pub sipi_vector: u32,
    /// Which of the members above the kernel filled in, and — on the way back
    /// — which of them it should take. See [`events`].
    pub flags: u32,
    /// System-management mode.
    pub smi: KvmEventSmi,
    /// Reserved, and later kernels' `triple_fault` member. Round-tripped.
    pub reserved: [u8; 27],
    /// Whether [`exception_payload`](KvmVcpuEvents::exception_payload) means
    /// anything.
    pub exception_has_payload: u8,
    /// The exception's payload — `CR2` for a page fault, `DR6` for a debug
    /// exception — held back until the exception is actually delivered.
    pub exception_payload: u64,
}
const _: () = assert!(size_of::<KvmVcpuEvents>() == 64);

impl KvmVcpuEvents {
    /// Whether the kernel filled [`KvmEventInterrupt::shadow`] in.
    ///
    /// A host without `KVM_CAP_INTR_SHADOW` leaves the flag clear and the
    /// field meaningless, so this is the capability probe — asked of the
    /// answer rather than of the device, which is one fewer number to
    /// transcribe and cannot go stale.
    #[must_use]
    pub const fn shadow_valid(&self) -> bool {
        self.flags & events::VCPUEVENT_VALID_SHADOW != 0
    }

    /// Whether the processor is inside an interrupt shadow: the one
    /// instruction after a `STI`, a `MOV SS` or a `POP SS` during which an
    /// external interrupt is not recognised.
    ///
    /// `false` on a host that does not report the shadow, which is the same
    /// answer as *not shadowed* and is the only safe one — there is nothing
    /// to carry.
    #[must_use]
    pub const fn interrupt_shadow(&self) -> bool {
        self.shadow_valid() && self.interrupt.shadow != 0
    }
}

/// The bits of [`KvmVcpuEvents::flags`], and of
/// [`KvmEventInterrupt::shadow`].
///
/// The flags are a **two-way** field and that is the part worth reading twice.
/// On the way out the kernel sets a bit to say *this member is filled in*; on
/// the way in the bit says *take this member from me*, and a bit left clear
/// means *keep whatever you have*. `api.rst` section 4.32 names the four
/// members that are only written on request — `nmi.pending`, `sipi_vector`,
/// `smi.smm` and `smi.pending` — because a running processor changes them
/// underneath userspace, so a client that echoed them back would be undoing
/// the kernel's own work.
pub mod events {
    /// Take `nmi.pending` from the structure.
    pub const VCPUEVENT_VALID_NMI_PENDING: u32 = 1 << 0;
    /// Take `sipi_vector` from the structure.
    pub const VCPUEVENT_VALID_SIPI_VECTOR: u32 = 1 << 1;
    /// `interrupt.shadow` is valid, in whichever direction it is travelling.
    pub const VCPUEVENT_VALID_SHADOW: u32 = 1 << 2;
    /// The `smi` member is valid.
    pub const VCPUEVENT_VALID_SMM: u32 = 1 << 3;
    /// `exception.pending`, `exception_has_payload` and `exception_payload`
    /// are valid.
    pub const VCPUEVENT_VALID_PAYLOAD: u32 = 1 << 4;
    /// The triple-fault member inside `reserved` is valid.
    pub const VCPUEVENT_VALID_TRIPLE_FAULT: u32 = 1 << 5;

    /// The shadow a `MOV SS` or a `POP SS` casts over the next instruction.
    pub const SHADOW_INT_MOV_SS: u8 = 1 << 0;
    /// The shadow a `STI` casts over the next instruction.
    pub const SHADOW_INT_STI: u8 = 1 << 1;
}

/// One entry of `struct kvm_msrs`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmMsrEntry {
    /// The model-specific register's number, as `RDMSR` takes it in `ECX`.
    pub index: u32,
    /// Reserved; zero.
    pub reserved: u32,
    /// The value.
    pub data: u64,
}
const _: () = assert!(size_of::<KvmMsrEntry>() == 16);

/// `struct kvm_msrs`, with the flexible array given a length.
///
/// The kernel reads `nmsrs` and touches exactly that many entries, so a
/// `const` generic is a faithful transcription rather than an approximation of
/// one: the type *is* the header plus `N` entries.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct KvmMsrs<const N: usize> {
    nmsrs: u32,
    pad: u32,
    entries: [KvmMsrEntry; N],
}

/// One entry of `struct kvm_cpuid2`: what one `CPUID` leaf answers with.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct KvmCpuidEntry2 {
    /// The leaf, as `CPUID` takes it in `EAX`.
    pub function: u32,
    /// The sub-leaf in `ECX`, meaningful when [`flags`](Self::flags) says so.
    pub index: u32,
    /// `KVM_CPUID_FLAG_*`: whether `index` matters, and whether this is the
    /// significant entry of a stateful leaf.
    pub flags: u32,
    /// What the leaf answers in `EAX`.
    pub eax: u32,
    /// `EBX`.
    pub ebx: u32,
    /// `ECX`.
    pub ecx: u32,
    /// `EDX`.
    pub edx: u32,
    /// Padding the kernel requires to be zero.
    pub padding: [u32; 3],
}
const _: () = assert!(size_of::<KvmCpuidEntry2>() == 40);

/// `struct kvm_cpuid2`, with the flexible array given a length.
///
/// [`KvmMsrs`]'s shape and for its reason: `nent` bounds what the kernel
/// touches, so the type *is* the header plus `N` entries.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct KvmCpuid2<const N: usize> {
    nent: u32,
    pad: u32,
    entries: [KvmCpuidEntry2; N],
}

/// How many `CPUID` entries a table is read into.
///
/// `KVM_MAX_CPUID_ENTRIES` in the kernel, which has been 256 since 5.7 and 80
/// before it. Asking for more than the kernel will write is harmless — it
/// reports how many it wrote — and asking for fewer than it has is `E2BIG`,
/// so the ceiling is the safe direction to err in.
const CPUID_ENTRIES: usize = 256;

/// Byte offsets into the `kvm_run` page.
///
/// Read as a table rather than transcribed as a `#[repr(C)]` struct on
/// purpose: `kvm_run`'s body is a union with dozens of arms, most of them for
/// architectures this build cannot target, and reproducing all of them to
/// reach four fields would be more ABI surface to get wrong, not less. The
/// header of the structure — everything up to the union at offset 32 — is
/// fixed, and so is each arm's own layout.
mod run {
    /// `__u8 request_interrupt_window`: ask to be let out when the guest can
    /// take an interrupt. The other field userspace writes.
    pub(super) const REQUEST_INTERRUPT_WINDOW: u64 = 0;
    /// `__u8 immediate_exit`: set before `KVM_RUN` to decline to enter the
    /// guest. The one field userspace *writes*.
    pub(super) const IMMEDIATE_EXIT: u64 = 1;
    /// `__u8 ready_for_interrupt_injection`: whether `KVM_INTERRUPT` would be
    /// accepted right now.
    pub(super) const READY_FOR_INTERRUPT: u64 = 12;
    /// `__u32 exit_reason`.
    pub(super) const EXIT_REASON: u64 = 8;
    /// `__u8 if_flag`: whether the guest has interrupts enabled.
    pub(super) const IF_FLAG: u64 = 13;
    /// `__u64 cr8`, and **both an input and an output** (`api.rst`'s
    /// description of `struct kvm_run`). The kernel writes the guest's `CR8`
    /// here after every exit and reads it back before every entry, but only
    /// *"if in-kernel local APIC is not used"* — which is this backend, which
    /// never issues `KVM_CREATE_IRQCHIP`. So it is the seam through which a
    /// board's own local APIC and the processor's task-priority register stay
    /// one value, and it costs no `ioctl` in either direction.
    pub(super) const CR8: u64 = 16;

    /// `io.direction`: 0 in (`IN`), 1 out (`OUT`).
    pub(super) const IO_DIRECTION: u64 = 32;
    /// `io.size`, in bytes.
    pub(super) const IO_SIZE: u64 = 33;
    /// `io.port`.
    pub(super) const IO_PORT: u64 = 34;
    /// `io.count`: how many transfers, for a string instruction.
    pub(super) const IO_COUNT: u64 = 36;
    /// `io.data_offset`: where in this same page the data sits.
    pub(super) const IO_DATA_OFFSET: u64 = 40;

    /// `mmio.phys_addr`.
    pub(super) const MMIO_PHYS_ADDR: u64 = 32;
    /// `mmio.data[8]`.
    pub(super) const MMIO_DATA: u64 = 40;
    /// `mmio.len`.
    pub(super) const MMIO_LEN: u64 = 48;
    /// `mmio.is_write`.
    pub(super) const MMIO_IS_WRITE: u64 = 52;

    /// `fail_entry.hardware_entry_failure_reason`, and `hw.hardware_exit_reason`
    /// — the same offset, the first word of the union.
    pub(super) const HARDWARE_REASON: u64 = 32;
}

/// `KVM_EXIT_*`, the values `kvm_run.exit_reason` takes.
mod exit {
    pub(super) const UNKNOWN: u32 = 0;
    pub(super) const EXCEPTION: u32 = 1;
    pub(super) const IO: u32 = 2;
    pub(super) const HLT: u32 = 5;
    pub(super) const MMIO: u32 = 6;
    pub(super) const IRQ_WINDOW_OPEN: u32 = 7;
    pub(super) const SHUTDOWN: u32 = 8;
    pub(super) const FAIL_ENTRY: u32 = 9;
    pub(super) const INTR: u32 = 10;
    pub(super) const INTERNAL_ERROR: u32 = 17;
    pub(super) const SYSTEM_EVENT: u32 = 24;
}

/// `KVM_EXIT_IO_OUT`. The other direction is 0.
const IO_OUT: u8 = 1;

// ---------------------------------------------------------------------------
// the two ioctl wrappers
// ---------------------------------------------------------------------------

/// Perform a request whose argument is an integer.
#[allow(unsafe_code)]
fn ioctl_val(fd: &Fd, req: ReqVal, arg: u64) -> SysResult<i64> {
    // The integer travels in the pointer-typed argument register, without
    // provenance, because it is not an address of anything.
    #[allow(clippy::cast_possible_truncation)]
    let arg = core::ptr::without_provenance_mut(arg as usize);
    // SAFETY: `req` is one of the `ReqVal` constants above, every one of which
    // is `_IOC_NONE`-encoded and takes its argument by value — an id, a
    // capability number, a physical address, or nothing at all. No pointer is
    // passed, so there is no memory for the kernel to touch and nothing for
    // this frame to keep alive.
    unsafe { sys::ioctl(fd, req.0, arg) }
}

/// Perform a request that returns a new descriptor — `KVM_CREATE_VM` and
/// `KVM_CREATE_VCPU` — and take ownership of it.
#[allow(unsafe_code)]
fn ioctl_new_fd(fd: &Fd, req: ReqVal, arg: u64) -> SysResult<Fd> {
    debug_assert!(req.0 == KVM_CREATE_VM.0 || req.0 == KVM_CREATE_VCPU.0);
    let raw = ioctl_val(fd, req, arg)?;
    #[allow(clippy::cast_possible_truncation)]
    let raw = raw as i32;
    // SAFETY: both requests that reach here answer a successful call with a
    // descriptor the kernel has just installed in this process's table, and
    // nothing else in the process has been handed its number — so it is open,
    // and the `Fd` built here is its only owner and its only closer.
    Ok(unsafe { Fd::from_raw(raw) })
}

/// Perform a request whose argument is a `T`.
#[allow(unsafe_code)]
fn ioctl_struct<T>(fd: &Fd, req: Req<T>, arg: &mut T) -> SysResult<i64> {
    // SAFETY: `Req<T>` can only be built by the constant table above, and each
    // entry there pairs the UAPI request number with the Rust transcription of
    // exactly that request's argument type — the size of which is *part of*
    // the number, so a mismatched transcription would be rejected by the
    // kernel as an unknown request rather than silently mis-parsed. `arg` is a
    // live, aligned, uniquely borrowed `T` for the whole call, which covers
    // both the read and the write direction.
    unsafe { sys::ioctl(fd, req.0, core::ptr::from_mut(arg).cast()) }
}

/// Perform `KVM_GET_MSRS` or `KVM_SET_MSRS`.
///
/// Separate from [`ioctl_struct`] because those two numbers encode the size of
/// the *header* rather than of the argument — see [`KVM_GET_MSRS`] — so the
/// type-carrying [`Req`] would be claiming something untrue.
#[allow(unsafe_code)]
fn ioctl_msrs<const N: usize>(fd: &Fd, req: u64, arg: &mut KvmMsrs<N>) -> SysResult<i64> {
    // SAFETY: `req` is one of the two constants above, whose UAPI argument is
    // `struct kvm_msrs`; `KvmMsrs<N>` is its `#[repr(C)]` transcription with
    // the flexible array given the length `arg.nmsrs` reports, and the caller
    // below is the only constructor — it sets `nmsrs` to `N` and never to more.
    // The kernel therefore touches the header plus exactly `N` entries, all of
    // which are inside this live, aligned, uniquely borrowed value for the
    // whole call.
    unsafe { sys::ioctl(fd, req, core::ptr::from_mut(arg).cast()) }
}

/// Perform `KVM_GET_SUPPORTED_CPUID` or `KVM_SET_CPUID2`.
///
/// Separate from [`ioctl_struct`] for [`ioctl_msrs`]'s reason: the two numbers
/// encode the size of the header rather than of the argument.
#[allow(unsafe_code)]
fn ioctl_cpuid<const N: usize>(fd: &Fd, req: u64, arg: &mut KvmCpuid2<N>) -> SysResult<i64> {
    // SAFETY: `req` is one of the two constants above, whose UAPI argument is
    // `struct kvm_cpuid2`; `KvmCpuid2<N>` is its `#[repr(C)]` transcription
    // with the flexible array given the length `arg.nent` reports, and both
    // callers below set `nent` to `N` and never to more. The kernel therefore
    // touches the header plus at most `N` entries, all of which are inside
    // this live, aligned, uniquely borrowed value for the whole call.
    unsafe { sys::ioctl(fd, req, core::ptr::from_mut(arg).cast()) }
}

fn sys_err(what: &'static str) -> impl Fn(sys::Error) -> AccelError {
    move |errno| AccelError::Sys { what, errno }
}

// ---------------------------------------------------------------------------
// /dev/kvm
// ---------------------------------------------------------------------------

/// The path this backend opens. Not configurable: it is the device node's
/// name, not a preference.
pub const DEV_KVM: &str = "/dev/kvm";

/// An open handle on `/dev/kvm`.
#[derive(Debug)]
pub struct Kvm {
    fd: Fd,
    vcpu_mmap_size: u64,
}

impl Kvm {
    /// Open `/dev/kvm` and check that its ABI is the one this code was written
    /// against.
    ///
    /// # Errors
    ///
    /// [`AccelError::Unavailable`] where there is no `/dev/kvm` or this user
    /// cannot open it — which is the case every test in this module treats as
    /// *skip*, not as *fail*. [`AccelError::Sys`] for anything else.
    pub fn open() -> AccelResult<Kvm> {
        let fd = sys::open_rw(DEV_KVM).map_err(|errno| match sys::is_unavailable(errno) {
            true => AccelError::Unavailable(errno),
            false => AccelError::Sys {
                what: "open /dev/kvm",
                errno,
            },
        })?;

        let version =
            ioctl_val(&fd, KVM_GET_API_VERSION, 0).map_err(sys_err("KVM_GET_API_VERSION"))?;
        if version != KVM_API_VERSION {
            return Err(AccelError::Unsupported(
                "the kernel reports a KVM API version other than 12",
            ));
        }

        let kvm = Kvm {
            fd,
            vcpu_mmap_size: 0,
        };
        if kvm.check_extension(KVM_CAP_USER_MEMORY) == 0 {
            return Err(AccelError::Unsupported(
                "this kernel has no KVM_CAP_USER_MEMORY, so there is no way to give a guest RAM",
            ));
        }
        let size = ioctl_val(&kvm.fd, KVM_GET_VCPU_MMAP_SIZE, 0)
            .map_err(sys_err("KVM_GET_VCPU_MMAP_SIZE"))?;
        #[allow(clippy::cast_sign_loss)]
        let vcpu_mmap_size = size as u64;
        if vcpu_mmap_size < PAGE_SIZE || !vcpu_mmap_size.is_multiple_of(PAGE_SIZE) {
            return Err(AccelError::Unsupported(
                "KVM_GET_VCPU_MMAP_SIZE is not a whole number of pages",
            ));
        }
        Ok(Kvm {
            vcpu_mmap_size,
            ..kvm
        })
    }

    /// Whether this host has a usable `/dev/kvm`.
    ///
    /// What every test in this crate gates on, and what a front end should ask
    /// before offering `--accel kvm`.
    #[must_use]
    pub fn is_available() -> bool {
        Kvm::open().is_ok()
    }

    /// Ask whether an extension is present. Zero means no; the value otherwise
    /// depends on the capability.
    #[must_use]
    pub fn check_extension(&self, cap: u64) -> i64 {
        ioctl_val(&self.fd, KVM_CHECK_EXTENSION, cap).unwrap_or(0)
    }

    /// How large the per-vCPU shared mapping is.
    #[must_use]
    pub const fn vcpu_mmap_size(&self) -> u64 {
        self.vcpu_mmap_size
    }

    /// Every `CPUID` leaf this host's KVM will let a guest see.
    ///
    /// The kernel's own answer to *"what can I safely tell a guest about this
    /// processor?"* — the host's leaves with the ones a hypervisor cannot
    /// honour removed and the paravirtual ones added. It is not what a guest
    /// is given; [`board_cpuid`] decides that.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if the ioctl fails, and
    /// [`AccelError::Unsupported`] if this host reports more leaves than
    /// `CPUID_ENTRIES` — which would mean the table was truncated, and a
    /// truncated `CPUID` is a different processor.
    pub fn supported_cpuid(&self) -> AccelResult<Vec<KvmCpuidEntry2>> {
        let mut table = alloc::boxed::Box::new(KvmCpuid2::<CPUID_ENTRIES> {
            nent: CPUID_ENTRIES as u32,
            pad: 0,
            entries: [KvmCpuidEntry2::default(); CPUID_ENTRIES],
        });
        ioctl_cpuid(&self.fd, KVM_GET_SUPPORTED_CPUID, &mut table).map_err(|e| {
            match e.raw_os_error() {
                errno::E2BIG => AccelError::Unsupported(
                    "this host reports more CPUID leaves than this backend reads",
                ),
                _ => AccelError::Sys {
                    what: "KVM_GET_SUPPORTED_CPUID",
                    errno: e,
                },
            }
        })?;
        let nent = (table.nent as usize).min(CPUID_ENTRIES);
        Ok(table.entries[..nent].to_vec())
    }

    /// Create a virtual machine.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_CREATE_VM` fails.
    pub fn create_vm(&self) -> AccelResult<Vm> {
        let fd = ioctl_new_fd(&self.fd, KVM_CREATE_VM, 0).map_err(sys_err("KVM_CREATE_VM"))?;
        let vm = Vm {
            fd,
            vcpu_mmap_size: self.vcpu_mmap_size,
            cpuid: board_cpuid(&self.supported_cpuid()?),
            immediate_exit: self.check_extension(KVM_CAP_IMMEDIATE_EXIT) != 0,
            readonly_mem: self.check_extension(KVM_CAP_READONLY_MEM) != 0,
            xsave: false,
            slots: Arc::new(Mutex::with_rank(LockRank::MACHINE, Vec::new())),
        };
        let vm = Vm {
            xsave: self.check_extension(KVM_CAP_XSAVE) != 0 && vm.xsave_fits(),
            ..vm
        };
        vm.prepare_x86()?;
        Ok(vm)
    }
}

// ---------------------------------------------------------------------------
// what a board's processor says it is
// ---------------------------------------------------------------------------

/// `CPUID.01H:ECX[3]`, `MONITOR`/`MWAIT`.
const CPUID1_ECX_MONITOR: u32 = 1 << 3;
/// `CPUID.01H:ECX[21]`, x2APIC.
const CPUID1_ECX_X2APIC: u32 = 1 << 21;
/// `CPUID.01H:ECX[24]`, the local APIC's TSC-deadline timer mode.
const CPUID1_ECX_TSC_DEADLINE: u32 = 1 << 24;
/// `CPUID.01H:ECX[31]`, which no processor sets and every hypervisor does.
const CPUID1_ECX_HYPERVISOR: u32 = 1 << 31;

/// The `CPUID` leaves rsemu's own emulated hypervisor-interface range would
/// occupy. Nothing publishes one; the range is dropped so that a *host's*
/// paravirtual leaves cannot be mistaken for the board's.
const PARAVIRT_LEAVES: core::ops::RangeInclusive<u32> = 0x4000_0000..=0x4000_00ff;

/// What a board's processor reports, out of what this host's KVM supports.
///
/// A guest asks `CPUID` and then *uses what it is told*, so this table is the
/// contract between the hypervisor and the rest of the machine — and three of
/// the answers KVM offers describe facilities that live in this crate's
/// **device models** rather than in the processor, and that those models do
/// not have. They are removed here rather than discovered as a `#GP` in a
/// kernel's timer setup:
///
/// | leaf | bit | why it goes |
/// | --- | --- | --- |
/// | `01H:ECX` | 21, x2APIC | `dev::pc::apic` is an xAPIC: the MSR window at `0x800` is not decoded and `IA32_APIC_BASE.EXTD` is refused (its module documentation says so). A guest told otherwise would enable a mode the board has not got. |
/// | `01H:ECX` | 24, TSC-deadline | the same model's timer runs in one-shot and periodic mode only, *"because nothing here has a time-stamp counter to compare against"*. |
/// | `01H:ECX` | 3, `MONITOR` | `MWAIT` is intercepted and retired as a no-op, so an idle loop built on it becomes a **spin** — and under [`ThreadingMode::Parallel`] a spinning guest holds up the whole board's virtual time. `HLT` leaves hardware and is what the board's idle path wants. |
/// | `4000_0000H`-`4000_00FFH` | all | the host's *paravirtual* leaves. Advertising them invites a guest to take its time from `kvmclock` — the **host's** clock — while every other clock on the board is virtual time. One machine, one time base. |
///
/// Bit 31 of `01H:ECX` is *set*: the guest is being virtualized and telling it
/// otherwise buys nothing. With the paravirtual leaves gone it finds no
/// signature behind the bit, which is the same thing a guest under an
/// unrecognised hypervisor sees and is a case every operating system handles.
///
/// # What this does **not** do, and it matters
///
/// It does not make an accelerated processor the same *part* as an interpreted
/// one. `cpu::x86`'s own `CPUID` answers from its
/// [`Variant`](crate::cpu::x86::Variant) — a declared point in the extension
/// lattice — and this table answers from the silicon the host happens to have.
/// A guest therefore sees a different processor under the two engines, takes
/// different paths through its own feature dispatch, and prints a different
/// model name. Deriving the table from `Variant` instead is the deliverable
/// that would close it, and it is a change to `cpu::x86`'s feature model
/// rather than to this file.
///
/// [`ThreadingMode::Parallel`]: crate::core::sched::ThreadingMode::Parallel
#[must_use]
pub fn board_cpuid(supported: &[KvmCpuidEntry2]) -> Vec<KvmCpuidEntry2> {
    supported
        .iter()
        .filter(|entry| !PARAVIRT_LEAVES.contains(&entry.function))
        .map(|entry| {
            let mut entry = *entry;
            if entry.function == 1 {
                entry.ecx &= !(CPUID1_ECX_MONITOR | CPUID1_ECX_X2APIC | CPUID1_ECX_TSC_DEADLINE);
                entry.ecx |= CPUID1_ECX_HYPERVISOR;
            }
            entry
        })
        .collect()
}

// ---------------------------------------------------------------------------
// a VM
// ---------------------------------------------------------------------------

/// One virtual machine: its memory slots and its vCPUs.
#[derive(Debug)]
pub struct Vm {
    fd: Fd,
    vcpu_mmap_size: u64,
    /// What every vCPU on this VM is told it is, decided once by
    /// [`board_cpuid`] from what the host supports.
    ///
    /// Per VM rather than per vCPU because a board's processors are one part:
    /// a guest that found two of them answering `CPUID` differently would be
    /// looking at a machine nobody built.
    cpuid: Vec<KvmCpuidEntry2>,
    immediate_exit: bool,
    readonly_mem: bool,
    /// Whether a vCPU's floating-point state can be written through
    /// `KVM_SET_XSAVE` — the capability is there *and* the image is the 4096
    /// bytes [`KvmXsave`] is. See [`Vcpu::set_fpu`].
    xsave: bool,
    /// The stores backing each slot, kept alive for as long as the kernel
    /// holds their addresses. Dropping a store whose slot is still installed
    /// would free memory the guest is executing out of, so the VM owns a
    /// reference to it.
    ///
    /// **And so does every vCPU**, which is why this is behind an [`Arc`]. The
    /// kernel's VM is not destroyed when this descriptor closes: each vCPU
    /// descriptor holds it open, slots and all, and a [`Vcpu`] outliving its
    /// [`Vm`] is something safe code can arrange. If the table died with the
    /// `Vm`, the guest would go on reading and writing host memory the
    /// allocator had already handed to somebody else.
    slots: Arc<Mutex<Vec<Slot>>>,
}

/// Which of `core::space`'s stores a slot is backed by.
#[derive(Debug, Clone)]
enum Store {
    Ram(Arc<RamStore>),
    Rom(Arc<RomStore>),
}

/// A window onto a backing store, as a hypervisor sees it.
///
/// The store is `core::space`'s own, which is the point: the guest's hardware,
/// the interpreter, the debugger, a DMA master and a snapshot all reach *the
/// same bytes*, with no copy and no second RAM type. That is what
/// [`RamStore::host_addr`] made possible — before it a board's declared `ram`
/// had allocation alignment 1 and could not be a memory slot at all.
///
/// A *window* rather than the whole store, because a board's flat view is
/// entitled to map part of one: an aliased aperture, a shadowed ROM, a region
/// split by a device that sits in the middle of it.
#[derive(Debug, Clone)]
pub struct Backing {
    store: Store,
    offset: u64,
    len: u64,
}

impl Backing {
    /// The whole of a [`RamStore`], read/write.
    #[must_use]
    pub fn ram(store: &Arc<RamStore>) -> Backing {
        Backing {
            len: store.len(),
            store: Store::Ram(Arc::clone(store)),
            offset: 0,
        }
    }

    /// The whole of a [`RomStore`], read-only.
    #[must_use]
    pub fn rom(store: &Arc<RomStore>) -> Backing {
        Backing {
            len: store.len(),
            store: Store::Rom(Arc::clone(store)),
            offset: 0,
        }
    }

    /// `len` bytes starting `offset` into the same store.
    ///
    /// # Errors
    ///
    /// [`AccelError::Unsupported`] if the window leaves the store.
    pub fn window(self, offset: u64, len: u64) -> AccelResult<Backing> {
        let whole = match &self.store {
            Store::Ram(r) => r.len(),
            Store::Rom(r) => r.len(),
        };
        let end = offset.saturating_add(len);
        if end > whole {
            return Err(AccelError::Unsupported(
                "a memory-slot window that leaves its backing store",
            ));
        }
        Ok(Backing {
            store: self.store,
            offset,
            len,
        })
    }

    /// Size of the window in bytes.
    #[must_use]
    pub const fn len(&self) -> u64 {
        self.len
    }

    /// Whether the window holds no bytes. A zero-length region is how the ABI
    /// spells *delete a slot*, so it is refused before the ioctl.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Whether the guest may write here.
    #[must_use]
    pub const fn is_writable(&self) -> bool {
        matches!(self.store, Store::Ram(_))
    }

    /// The host address the kernel is given.
    #[must_use]
    pub fn host_addr(&self) -> u64 {
        let base = match &self.store {
            Store::Ram(r) => r.host_addr(),
            Store::Rom(r) => r.host_addr(),
        };
        base + self.offset
    }

    /// The slot flags this backing needs.
    const fn flags(&self) -> u32 {
        match self.store {
            Store::Ram(_) => 0,
            Store::Rom(_) => KVM_MEM_READONLY,
        }
    }
}

/// One installed memory region.
#[derive(Debug)]
struct Slot {
    index: u32,
    guest_phys_addr: u64,
    backing: Backing,
}

impl Vm {
    /// Whether `KVM_CAP_IMMEDIATE_EXIT` is available, and therefore whether a
    /// stop request can be made race-free without a signal.
    #[must_use]
    pub const fn has_immediate_exit(&self) -> bool {
        self.immediate_exit
    }

    /// Whether `KVM_SET_XSAVE` reads no more than a [`KvmXsave`] holds.
    ///
    /// The one request here whose argument size is not in its number.
    /// `api.rst` section 4.43: "It copies as many bytes as are returned by
    /// KVM_CHECK_EXTENSION(KVM_CAP_XSAVE2), when invoked on the vm file
    /// descriptor" — a size that is at least 4096 and grows past it only on a
    /// host where a dynamically enabled state component has been turned on
    /// for guests. Zero is a kernel that predates the capability and copies
    /// the structure's own 4096. Anything larger and the request is not made
    /// at all: handing the kernel a buffer shorter than it will read is the
    /// one mistake `ioctl_struct`'s size argument cannot catch.
    fn xsave_fits(&self) -> bool {
        let reads = ioctl_val(&self.fd, KVM_CHECK_EXTENSION, KVM_CAP_XSAVE2).unwrap_or(0);
        reads == 0 || reads == size_of::<KvmXsave>() as i64
    }

    /// The scratch areas an Intel part without unrestricted-guest support
    /// needs before it can run 16-bit code.
    ///
    /// A failure is *not* an error: on AMD, and on Intel with unrestricted
    /// guest, the ioctls are either absent or unnecessary.
    ///
    /// # Where they go, and why not where they used to
    ///
    /// The kernel turns each of these into a **private memory slot**, and a
    /// user slot may not overlap one. They were placed *just under 4 GiB* —
    /// which is precisely where every PC board in this crate puts the second
    /// copy of its firmware socket, so that `CS:IP = f000:fff0` finds a reset
    /// vector. Installing that ROM as a slot would have been refused, on any
    /// host old enough to need the scratch at all, with an `EEXIST` naming
    /// neither party.
    ///
    /// They now sit in the **PCI memory hole** immediately below the local
    /// APIC's page. That range is decoded by devices on every board this crate
    /// describes, never by RAM or ROM, so it is never a user slot — which is
    /// the property that actually matters, and "somewhere nothing is mapped"
    /// was never it.
    fn prepare_x86(&self) -> AccelResult<()> {
        // `KVM_SET_TSS_ADDR` wants three consecutive pages; the identity map
        // sits immediately below them.
        const TSS_ADDR: u64 = 0xfeff_c000;
        const IDENTITY_MAP_ADDR: u64 = 0xfeff_b000;
        let _ = ioctl_val(&self.fd, KVM_SET_TSS_ADDR, TSS_ADDR);
        let mut addr = IDENTITY_MAP_ADDR;
        let _ = ioctl_struct(&self.fd, KVM_SET_IDENTITY_MAP_ADDR, &mut addr);
        Ok(())
    }

    /// Whether this kernel can mark a slot read-only, and therefore whether
    /// [`set_rom_region`](Vm::set_rom_region) will work.
    #[must_use]
    pub const fn has_readonly_mem(&self) -> bool {
        self.readonly_mem
    }

    /// Install a board's [`RamStore`] as guest physical memory at
    /// `guest_phys_addr`.
    ///
    /// The store is kept alive by the VM: the kernel holds its host address
    /// until the slot is removed, so dropping it early would hand the guest a
    /// window onto whatever the allocator did next.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if the kernel refuses the region — which it does
    /// for an unaligned guest address, a size that is not a whole number of
    /// pages, or a slot index above `KVM_CAP_NR_MEMSLOTS`.
    pub fn set_memory_region(
        &self,
        index: u32,
        guest_phys_addr: u64,
        store: &Arc<RamStore>,
    ) -> AccelResult<()> {
        self.set_region(index, guest_phys_addr, Backing::ram(store))
    }

    /// Install a [`RomStore`] as a **read-only** slot.
    ///
    /// Reads and instruction fetches are served by hardware; a guest write
    /// leaves as an MMIO exit and is routed into the address space, where the
    /// region's [`RomWrite`](crate::core::space::RomWrite) policy decides what
    /// it does — the same answer the interpreter gives.
    ///
    /// # Errors
    ///
    /// [`AccelError::Unsupported`] if this kernel has no
    /// [`KVM_CAP_READONLY_MEM`], because installing firmware as writable
    /// memory instead would be a silently different machine.
    pub fn set_rom_region(
        &self,
        index: u32,
        guest_phys_addr: u64,
        store: &Arc<RomStore>,
    ) -> AccelResult<()> {
        if !self.readonly_mem {
            return Err(AccelError::Unsupported(
                "this kernel has no KVM_CAP_READONLY_MEM, so a ROM cannot be a memory slot",
            ));
        }
        self.set_region(index, guest_phys_addr, Backing::rom(store))
    }

    /// The general form both of the above are.
    ///
    /// # Errors
    ///
    /// [`AccelError::Unsupported`] for a misaligned region, [`AccelError::Sys`]
    /// if the kernel refuses it.
    pub fn set_region(
        &self,
        index: u32,
        guest_phys_addr: u64,
        backing: Backing,
    ) -> AccelResult<()> {
        if !backing.is_writable() && !self.readonly_mem {
            return Err(AccelError::Unsupported(
                "this kernel has no KVM_CAP_READONLY_MEM, so a ROM cannot be a memory slot",
            ));
        }
        // Zero is a multiple of the page size, so the size check below would
        // let an empty store through — and a zero `memory_size` is how the ABI
        // spells *delete this slot*. Installing nothing must not quietly
        // remove something.
        if backing.is_empty() {
            return Err(AccelError::Unsupported(
                "an empty backing store: a zero-length region is the ABI's way of deleting a slot",
            ));
        }
        if !guest_phys_addr.is_multiple_of(PAGE_SIZE) || !backing.len().is_multiple_of(PAGE_SIZE) {
            return Err(AccelError::Unsupported(
                "a KVM memory region needs a page-aligned guest address and a page-multiple size",
            ));
        }
        if !backing.host_addr().is_multiple_of(PAGE_SIZE) {
            return Err(AccelError::Unsupported(
                "a backing store whose allocation is not host-page aligned",
            ));
        }
        // A slot whose *geometry* changes has to be deleted and recreated: the
        // kernel accepts an in-place update only when the guest address and the
        // size are unchanged (it is then a flags-or-host-address move), and
        // refuses anything else with `EINVAL`. Doing the delete here rather
        // than making every caller remember is the whole point of a wrapper.
        let stale = {
            let slots = self.slots.lock();
            slots
                .iter()
                .find(|s| s.index == index)
                .map(|s| (s.guest_phys_addr, s.backing.len()))
        };
        if let Some((old_addr, old_len)) = stale
            && (old_addr != guest_phys_addr || old_len != backing.len())
        {
            self.delete_memory_region(index)?;
        }

        let mut region = KvmUserspaceMemoryRegion {
            slot: index,
            flags: backing.flags(),
            guest_phys_addr,
            memory_size: backing.len(),
            userspace_addr: backing.host_addr(),
        };
        ioctl_struct(&self.fd, KVM_SET_USER_MEMORY_REGION, &mut region)
            .map_err(sys_err("KVM_SET_USER_MEMORY_REGION"))?;
        let mut slots = self.slots.lock();
        slots.retain(|s| s.index != index);
        slots.push(Slot {
            index,
            guest_phys_addr,
            backing,
        });
        Ok(())
    }

    /// Remove a memory region.
    ///
    /// A zero `memory_size` is how the ABI spells "delete this slot"; the store
    /// is released with it, so a caller must be sure the guest is not running
    /// out of it.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if the kernel refuses.
    pub fn delete_memory_region(&self, index: u32) -> AccelResult<()> {
        let mut region = KvmUserspaceMemoryRegion {
            slot: index,
            flags: 0,
            guest_phys_addr: 0,
            memory_size: 0,
            userspace_addr: 0,
        };
        ioctl_struct(&self.fd, KVM_SET_USER_MEMORY_REGION, &mut region)
            .map_err(sys_err("KVM_SET_USER_MEMORY_REGION (delete)"))?;
        self.slots.lock().retain(|s| s.index != index);
        Ok(())
    }

    /// The guest-physical bases of the installed slots, lowest index first.
    #[must_use]
    pub fn memory_regions(&self) -> Vec<(u32, u64, u64)> {
        let mut slots: Vec<(u32, u64, u64)> = self
            .slots
            .lock()
            .iter()
            .map(|s| (s.index, s.guest_phys_addr, s.backing.len()))
            .collect();
        slots.sort_unstable();
        slots
    }

    /// The frequency the guest's time-stamp counter runs at, in kHz.
    ///
    /// Needed to make a `RDTSC` value mean the same thing on both sides of an
    /// engine switch: the counter is a *rate* plus an offset, and carrying the
    /// offset without the rate would move a guest's idea of elapsed time.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if the kernel has no `KVM_GET_TSC_KHZ`.
    pub fn tsc_khz(&self) -> AccelResult<u64> {
        let khz = ioctl_val(&self.fd, KVM_GET_TSC_KHZ, 0).map_err(sys_err("KVM_GET_TSC_KHZ"))?;
        #[allow(clippy::cast_sign_loss)]
        Ok(khz as u64)
    }

    /// What every vCPU on this VM answers `CPUID` with.
    #[must_use]
    pub fn cpuid(&self) -> &[KvmCpuidEntry2] {
        &self.cpuid
    }

    /// Tell a freshly created vCPU what processor it is.
    ///
    /// **Before its first `KVM_RUN`, and it cannot wait.** A vCPU with no
    /// `CPUID` table answers every leaf with zeros, and a guest that reads
    /// zeros there is not looking at a processor: an x86-64 kernel's own
    /// entry path checks the long-mode bit before anything else, and `EFER`'s
    /// `LME` is refused by the kernel for a guest whose `CPUID` does not
    /// claim long mode. The table is also refused *after* the vCPU has run,
    /// which is the other half of why this is here and not later.
    fn set_cpuid(&self, fd: &Fd) -> AccelResult<()> {
        if self.cpuid.is_empty() {
            return Ok(());
        }
        let mut table = alloc::boxed::Box::new(KvmCpuid2::<CPUID_ENTRIES> {
            nent: self.cpuid.len().min(CPUID_ENTRIES) as u32,
            pad: 0,
            entries: [KvmCpuidEntry2::default(); CPUID_ENTRIES],
        });
        for (slot, entry) in table.entries.iter_mut().zip(self.cpuid.iter()) {
            *slot = *entry;
        }
        ioctl_cpuid(fd, KVM_SET_CPUID2, &mut table).map_err(sys_err("KVM_SET_CPUID2"))?;
        Ok(())
    }

    /// Create a vCPU, mapping its shared `kvm_run` page.
    ///
    /// `memory` is the address space MMIO exits are routed into and `io` the
    /// one port accesses reach — the same spaces the interpreter is attached
    /// to, which is what makes an accelerated guest and an interpreted one see
    /// one machine.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if the vCPU cannot be created or its page mapped.
    pub fn create_vcpu(
        &self,
        id: u32,
        memory: Arc<AddressSpace>,
        io: Option<Arc<AddressSpace>>,
    ) -> AccelResult<Vcpu> {
        let fd = ioctl_new_fd(&self.fd, KVM_CREATE_VCPU, u64::from(id))
            .map_err(sys_err("KVM_CREATE_VCPU"))?;
        self.set_cpuid(&fd)?;
        let run = sys::map_shared(&fd, self.vcpu_mmap_size, 0)
            .map_err(sys_err("mmap the kvm_run page"))?;
        Ok(Vcpu {
            id,
            immediate_exit: self.immediate_exit,
            xsave: self.xsave,
            inner: Mutex::with_rank(LockRank::BUS, Inner { fd, run }),
            memory,
            io,
            requester: RequesterId::ANONYMOUS,
            exit_flag: ExitFlag::default(),
            mask: Mutex::with_rank(LockRank::LEAF, ExitMask::NONE),
            stats: Mutex::with_rank(LockRank::LEAF, VcpuStats::default()),
            // Off unless a caller asks. `ThreadingMode::Parallel` behaves
            // exactly as it did; only `Accel` turns it on, because only `Accel`
            // has anywhere to put the time a preemption hands back.
            preempt: Kicker::new(0),
            _slots: Arc::clone(&self.slots),
        })
    }
}

// ---------------------------------------------------------------------------
// a vCPU
// ---------------------------------------------------------------------------

/// The descriptor and the shared page, together.
///
/// One lock covers both because they are one resource: KVM requires that a
/// vCPU be driven by one thread at a time, and the `kvm_run` page is only
/// meaningful between that thread's `KVM_RUN` calls.
#[derive(Debug)]
struct Inner {
    fd: Fd,
    run: sys::Mapping,
}

/// How much a vCPU has done. Diagnostics only — none of it reaches the guest.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VcpuStats {
    /// How many times `KVM_RUN` has returned.
    pub entries: u64,
    /// How many port accesses were routed into the I/O space.
    pub pio: u64,
    /// How many MMIO accesses were routed into the memory space.
    pub mmio: u64,
    /// How many times a stop request kept the guest from being entered.
    pub declined: u64,
}

/// One virtual CPU, running on the host's own silicon.
///
/// Implements [`ExitingCore`] — `ROADMAP.md` §4.6's execution-engine seam, and
/// the one `core::exec` was written for: *"an accel backend implements it by
/// translating its own exit structure into an [`Exit`]"*. It is therefore
/// interchangeable with an interpreter at the type level, which is what §4.6
/// means by *"the choice is a per-CPU config property"*.
#[derive(Debug)]
pub struct Vcpu {
    id: u32,
    immediate_exit: bool,
    /// Whether [`set_fpu`](Vcpu::set_fpu) may go through `KVM_SET_XSAVE`.
    xsave: bool,
    inner: Mutex<Inner>,
    memory: Arc<AddressSpace>,
    io: Option<Arc<AddressSpace>>,
    requester: RequesterId,
    exit_flag: ExitFlag,
    mask: Mutex<ExitMask>,
    stats: Mutex<VcpuStats>,
    preempt: Kicker,
    /// The VM's slot table, held only so that it outlives this descriptor.
    ///
    /// Declared last on purpose: fields drop in declaration order, so the
    /// descriptor in [`inner`](Vcpu::inner) — the thing keeping the kernel's
    /// VM and its view of these stores alive — is closed before the stores
    /// can be.
    _slots: Arc<Mutex<Vec<Slot>>>,
}

impl Vcpu {
    /// This vCPU's index within its VM.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// Counters, for a test or a monitor.
    #[must_use]
    pub fn stats(&self) -> VcpuStats {
        *self.stats.lock()
    }

    /// Set the requester id every routed exit carries into the address space.
    ///
    /// The machine layer allocates one per initiator; until an accelerated CPU
    /// is a machine-file device this is how a caller supplies it.
    pub fn set_requester(&mut self, id: RequesterId) {
        self.requester = id;
    }

    /// Give this vCPU the scheduler's per-CPU exit flag.
    ///
    /// The safe-point protocol's other half. See the module documentation for
    /// what honouring it does and does not bound.
    pub fn set_exit_flag(&mut self, flag: ExitFlag) {
        self.exit_flag = flag;
    }

    /// The flag this vCPU checks between guest entries.
    #[must_use]
    pub fn exit_flag(&self) -> ExitFlag {
        self.exit_flag.clone()
    }

    /// Bound how long this vCPU may stay inside `KVM_RUN`, in nanoseconds.
    ///
    /// Zero — the default — is *no bound*, which is the behaviour every
    /// earlier round had and what the module documentation's "a guest that
    /// takes no exits is not preemptible" describes. A non-zero value arms a
    /// per-thread interval timer for the length of each run loop; see
    /// [`preempt`](super::preempt) for what forces the exit and why nothing
    /// cheaper does.
    ///
    /// Only worth setting under
    /// [`ThreadingMode::Accel`],
    /// where the scheduler has somewhere to put the virtual time the guest
    /// consumed. Under
    /// [`Parallel`](crate::core::sched::ThreadingMode::Parallel) an early
    /// return costs an entry and buys nothing.
    pub fn set_preempt_nanos(&mut self, nanos: u64) {
        self.preempt = Kicker::new(nanos);
    }

    /// The bound in force, in nanoseconds. Zero if there is none.
    #[must_use]
    pub const fn preempt_nanos(&self) -> u64 {
        self.preempt.nanos()
    }

    /// The general-purpose registers.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_GET_REGS` fails.
    pub fn regs(&self) -> AccelResult<KvmRegs> {
        let inner = self.inner.lock();
        let mut regs = KvmRegs::default();
        ioctl_struct(&inner.fd, KVM_GET_REGS, &mut regs).map_err(sys_err("KVM_GET_REGS"))?;
        Ok(regs)
    }

    /// Set the general-purpose registers.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_SET_REGS` fails.
    pub fn set_regs(&self, regs: &KvmRegs) -> AccelResult<()> {
        let inner = self.inner.lock();
        let mut regs = *regs;
        ioctl_struct(&inner.fd, KVM_SET_REGS, &mut regs).map_err(sys_err("KVM_SET_REGS"))?;
        Ok(())
    }

    /// The segment and control registers.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_GET_SREGS` fails.
    pub fn sregs(&self) -> AccelResult<KvmSregs> {
        let inner = self.inner.lock();
        let mut sregs = KvmSregs::default();
        ioctl_struct(&inner.fd, KVM_GET_SREGS, &mut sregs).map_err(sys_err("KVM_GET_SREGS"))?;
        Ok(sregs)
    }

    /// Set the segment and control registers.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_SET_SREGS` fails.
    pub fn set_sregs(&self, sregs: &KvmSregs) -> AccelResult<()> {
        let inner = self.inner.lock();
        let mut sregs = *sregs;
        ioctl_struct(&inner.fd, KVM_SET_SREGS, &mut sregs).map_err(sys_err("KVM_SET_SREGS"))?;
        Ok(())
    }

    /// The x87 and SSE register files.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_GET_FPU` fails.
    pub fn fpu(&self) -> AccelResult<KvmFpu> {
        let inner = self.inner.lock();
        let mut fpu = KvmFpu::default();
        ioctl_struct(&inner.fd, KVM_GET_FPU, &mut fpu).map_err(sys_err("KVM_GET_FPU"))?;
        Ok(fpu)
    }

    /// Set the x87 and SSE register files.
    ///
    /// **Through `KVM_SET_XSAVE` where the host has it, because `KVM_SET_FPU`
    /// alone does not reach the guest.** A vCPU's floating-point state is an
    /// `XSAVE` image, and its header says per component whether the image
    /// holds that component or the component is in its initial configuration.
    /// `KVM_SET_FPU` rewrites the legacy bytes and leaves the header alone, so
    /// on a vCPU that has not yet used its x87 unit the bytes are stored, read
    /// back faithfully by `KVM_GET_FPU`, and then ignored on entry: the guest
    /// finds an empty stack. Measured on this backend's own test host — a
    /// guest handed `ST(0) = pi` this way stored the *indefinite* from `FSTP`
    /// with `IE` and `SF` set, and stored pi once it had executed a single
    /// `FLD1` beforehand.
    ///
    /// So the image is read, the legacy region overwritten, the x87 and SSE
    /// bits of `XSTATE_BV` set, and the whole thing written back. A host
    /// without the capability, or one that refuses the image, gets the old
    /// request and its limitation.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_SET_FPU` fails.
    pub fn set_fpu(&self, fpu: &KvmFpu) -> AccelResult<()> {
        let inner = self.inner.lock();
        if self.xsave {
            let mut image = alloc::boxed::Box::new(KvmXsave { region: [0; 4096] });
            if ioctl_struct(&inner.fd, KVM_GET_XSAVE, &mut *image).is_ok() {
                image.put_legacy(fpu);
                if ioctl_struct(&inner.fd, KVM_SET_XSAVE, &mut *image).is_ok() {
                    return Ok(());
                }
            }
        }
        let mut fpu = *fpu;
        ioctl_struct(&inner.fd, KVM_SET_FPU, &mut fpu).map_err(sys_err("KVM_SET_FPU"))?;
        Ok(())
    }

    /// The debug registers.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_GET_DEBUGREGS` fails.
    pub fn debugregs(&self) -> AccelResult<KvmDebugregs> {
        let inner = self.inner.lock();
        let mut dregs = KvmDebugregs::default();
        ioctl_struct(&inner.fd, KVM_GET_DEBUGREGS, &mut dregs)
            .map_err(sys_err("KVM_GET_DEBUGREGS"))?;
        Ok(dregs)
    }

    /// Set the debug registers.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_SET_DEBUGREGS` fails.
    pub fn set_debugregs(&self, dregs: &KvmDebugregs) -> AccelResult<()> {
        let inner = self.inner.lock();
        let mut dregs = *dregs;
        ioctl_struct(&inner.fd, KVM_SET_DEBUGREGS, &mut dregs)
            .map_err(sys_err("KVM_SET_DEBUGREGS"))?;
        Ok(())
    }

    /// The interruptibility state: the pending exception, the pending and
    /// blocked `NMI`, and the interrupt shadow.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_GET_VCPU_EVENTS` fails.
    pub fn events(&self) -> AccelResult<KvmVcpuEvents> {
        let inner = self.inner.lock();
        let mut events = KvmVcpuEvents::default();
        ioctl_struct(&inner.fd, KVM_GET_VCPU_EVENTS, &mut events)
            .map_err(sys_err("KVM_GET_VCPU_EVENTS"))?;
        Ok(events)
    }

    /// Set the interruptibility state.
    ///
    /// **What is written is decided by [`KvmVcpuEvents::flags`]**, not by this
    /// call: a member whose flag is clear keeps whatever the kernel has. A
    /// caller that has not just read the structure out of this same vCPU is
    /// almost certainly writing four zeroed members it did not mean to.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_SET_VCPU_EVENTS` fails.
    pub fn set_events(&self, events: &KvmVcpuEvents) -> AccelResult<()> {
        let inner = self.inner.lock();
        let mut events = *events;
        ioctl_struct(&inner.fd, KVM_SET_VCPU_EVENTS, &mut events)
            .map_err(sys_err("KVM_SET_VCPU_EVENTS"))?;
        Ok(())
    }

    /// Read `N` model-specific registers, in the order asked for.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if the ioctl fails, [`AccelError::Unsupported`] if
    /// the kernel read fewer than asked — which is how it reports an MSR this
    /// host does not implement, and which a caller must not read as a zero.
    pub fn msrs<const N: usize>(&self, indices: [u32; N]) -> AccelResult<[u64; N]> {
        let inner = self.inner.lock();
        let mut msrs = KvmMsrs::<N> {
            nmsrs: N as u32,
            pad: 0,
            entries: indices.map(|index| KvmMsrEntry {
                index,
                reserved: 0,
                data: 0,
            }),
        };
        let read =
            ioctl_msrs(&inner.fd, KVM_GET_MSRS, &mut msrs).map_err(sys_err("KVM_GET_MSRS"))?;
        if read != N as i64 {
            return Err(AccelError::Unsupported(
                "this host does not implement one of the model-specific registers asked for",
            ));
        }
        Ok(msrs.entries.map(|e| e.data))
    }

    /// Write `N` model-specific registers.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if the ioctl fails, [`AccelError::Unsupported`] if
    /// the kernel accepted fewer than were offered.
    pub fn set_msrs<const N: usize>(&self, values: [(u32, u64); N]) -> AccelResult<()> {
        let inner = self.inner.lock();
        let mut msrs = KvmMsrs::<N> {
            nmsrs: N as u32,
            pad: 0,
            entries: values.map(|(index, data)| KvmMsrEntry {
                index,
                reserved: 0,
                data,
            }),
        };
        let set =
            ioctl_msrs(&inner.fd, KVM_SET_MSRS, &mut msrs).map_err(sys_err("KVM_SET_MSRS"))?;
        if set != N as i64 {
            return Err(AccelError::Unsupported(
                "this host refused one of the model-specific registers offered",
            ));
        }
        Ok(())
    }

    /// `CR8` — the task-priority class — as the guest last had it.
    ///
    /// Read out of the shared page rather than out of `kvm_sregs`, because the
    /// page is where the kernel *puts* it for a VM whose local APIC is in
    /// userspace, and reading it there costs nothing. Only the low four bits
    /// are architectural: `CR8` is the top nibble of the local APIC's
    /// task-priority register seen through the processor (*Intel SDM* volume
    /// 3A §11.8.6.1), and `MOV CR8` with anything above bit 3 raises `#GP(0)`.
    #[must_use]
    pub fn cr8(&self) -> u8 {
        let inner = self.inner.lock();
        match inner.run.load_le::<8>(run::CR8) {
            Some(bytes) => (u64::from_le_bytes(bytes) & 0xf) as u8,
            None => 0,
        }
    }

    /// Write it, to be taken by the next entry.
    ///
    /// Reports whether the shared page was big enough to hold the field, which
    /// it is on every kernel that answers `KVM_GET_API_VERSION` with 12.
    pub fn set_cr8(&self, class: u8) -> bool {
        let inner = self.inner.lock();
        inner
            .run
            .store_le::<8>(run::CR8, u64::from(class & 0xf).to_le_bytes())
    }

    /// Whether the guest currently has interrupts enabled, as of the last
    /// exit.
    #[must_use]
    pub fn interrupts_enabled(&self) -> bool {
        self.inner.lock().run.load_u8(run::IF_FLAG) == Some(1)
    }

    /// Whether the guest would accept an injected vector right now, as of the
    /// last exit.
    #[must_use]
    pub fn ready_for_interrupt(&self) -> bool {
        self.inner.lock().run.load_u8(run::READY_FOR_INTERRUPT) == Some(1)
    }

    /// Ask to be let out of the guest as soon as it can take an interrupt.
    ///
    /// The userspace-interrupt-controller half of the design: a board's
    /// 8259A or local APIC is a [`Device`](crate::core::Device) here, so KVM
    /// has no interrupt state of its own to consult and has to be told when
    /// there is something waiting. Setting this produces a
    /// `KVM_EXIT_IRQ_WINDOW_OPEN` the moment `IF` and the interrupt shadow
    /// allow, and [`inject`](Vcpu::inject) is then accepted.
    pub fn request_interrupt_window(&self, want: bool) {
        let inner = self.inner.lock();
        inner
            .run
            .store_u8(run::REQUEST_INTERRUPT_WINDOW, u8::from(want));
    }

    /// Inject one interrupt vector.
    ///
    /// The vector is the one the board's own interrupt controller supplied on
    /// its acknowledge cycle — nothing here invents it.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_INTERRUPT` fails, which it does with
    /// `EEXIST` when one is already pending and `EINVAL` for a vector above
    /// 255.
    pub fn inject(&self, vector: u8) -> AccelResult<()> {
        let inner = self.inner.lock();
        let mut irq = KvmInterrupt {
            irq: u32::from(vector),
        };
        ioctl_struct(&inner.fd, KVM_INTERRUPT, &mut irq).map_err(sys_err("KVM_INTERRUPT"))?;
        Ok(())
    }

    /// Queue a non-maskable interrupt.
    ///
    /// No vector, because `NMI` does not carry one: the architecture vectors it
    /// through entry 2 of the interrupt-descriptor table (*Intel SDM* Vol 3A
    /// §6.3.1). The pin is edge-triggered on the board's side, so this is
    /// called once per edge and never per entry.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_NMI` fails.
    pub fn nmi(&self) -> AccelResult<()> {
        let inner = self.inner.lock();
        ioctl_val(&inner.fd, KVM_NMI, 0).map_err(sys_err("KVM_NMI"))?;
        Ok(())
    }

    /// One round of interrupt bookkeeping, between guest entries.
    ///
    /// Split out of [`run_until_exit_with`](Vcpu::run_until_exit_with) so that
    /// it is visibly a thing that happens with no lock held: every call it
    /// makes into `source` may reach a sibling device.
    fn offer_interrupt(&self, source: &dyn IntrSource) -> AccelResult<()> {
        if !source.intr_asserted() {
            self.request_interrupt_window(false);
            return Ok(());
        }
        if !self.ready_for_interrupt() {
            // Not yet: `IF` is clear, an interrupt shadow is up, or one is
            // already in flight. Ask to be let out the moment that changes.
            self.request_interrupt_window(true);
            return Ok(());
        }
        // The acknowledge cycle proper, outside every lock this type holds:
        // the controller answers with a vector *and* moves the request from
        // pending to in service on its own side.
        let vector = source.acknowledge();
        self.request_interrupt_window(false);
        self.inject(vector)
    }

    /// Enter the guest once and report what came back, **without** routing
    /// anything.
    ///
    /// The raw form, for a test that wants to see an exit before this module
    /// has interpreted it. [`Vcpu::run_to_exit`] is what a machine uses.
    ///
    /// # Errors
    ///
    /// [`AccelError::Sys`] if `KVM_RUN` fails for a reason other than being
    /// interrupted.
    pub fn run_once(&self) -> AccelResult<RawExit> {
        let inner = self.inner.lock();
        self.enter(&inner, false)
    }

    /// One `KVM_RUN`, with the stop flag written through to `immediate_exit`
    /// first.
    ///
    /// `finish` asks for an entry that runs **no guest instruction**: it sets
    /// `immediate_exit` whatever the stop flag says, so that the kernel
    /// completes the port or MMIO access the previous exit left half done and
    /// comes straight back. Only meaningful with `KVM_CAP_IMMEDIATE_EXIT`, and
    /// the caller checks for it.
    fn enter(&self, inner: &Inner, finish: bool) -> AccelResult<RawExit> {
        let stopping = finish || self.exit_flag.raised();
        // The signal-free half of the safe-point protocol: the kernel re-reads
        // this byte with interrupts disabled immediately before entering the
        // guest, so setting it here cannot lose a race against a stop request
        // the way a purely userspace check would. See the module docs.
        if self.immediate_exit {
            inner.run.store_u8(run::IMMEDIATE_EXIT, u8::from(stopping));
        } else if stopping {
            // No `KVM_CAP_IMMEDIATE_EXIT` on this kernel. Declining to enter at
            // all is still correct — it is only the *race* that is no longer
            // closed, and the window is one userspace check wide.
            self.stats.lock().declined += 1;
            return Ok(RawExit::Interrupted);
        }

        let result = ioctl_val(&inner.fd, KVM_RUN, 0);
        if self.immediate_exit {
            inner.run.store_u8(run::IMMEDIATE_EXIT, 0);
        }
        match result {
            Ok(_) => {}
            Err(e) if e.raw_os_error() == errno::EINTR => {
                // A finishing entry was never going to run the guest, so it
                // is not a stop request that kept it out.
                if !finish {
                    self.stats.lock().declined += 1;
                }
                return Ok(RawExit::Interrupted);
            }
            Err(errno) => {
                return Err(AccelError::Sys {
                    what: "KVM_RUN",
                    errno,
                });
            }
        }
        self.stats.lock().entries += 1;

        let reason = u32::from_le_bytes(
            inner
                .run
                .load_le::<4>(run::EXIT_REASON)
                .ok_or(AccelError::Unsupported("the kvm_run page is too small"))?,
        );
        Ok(RawExit::Reason(reason))
    }

    /// Service a `KVM_EXIT_IO`, routing it into the I/O address space.
    fn service_pio(&self, inner: &Inner) -> AccelResult<()> {
        let direction = inner.run.load_u8(run::IO_DIRECTION).unwrap_or(0);
        let size = u64::from(inner.run.load_u8(run::IO_SIZE).unwrap_or(0));
        let port = u64::from(u16::from_le_bytes(
            inner.run.load_le::<2>(run::IO_PORT).unwrap_or_default(),
        ));
        let count = u64::from(u32::from_le_bytes(
            inner.run.load_le::<4>(run::IO_COUNT).unwrap_or_default(),
        ));
        let data_offset = u64::from_le_bytes(
            inner
                .run
                .load_le::<8>(run::IO_DATA_OFFSET)
                .unwrap_or_default(),
        );
        if size == 0 || size > 8 {
            return Err(AccelError::Unsupported(
                "a port access of an implausible width",
            ));
        }
        let Some(io) = self.io.as_ref() else {
            return Err(AccelError::Unsupported(
                "the guest touched a port and this vCPU was given no I/O address space",
            ));
        };

        let attrs = MemAttrs::DEFAULT.with_requester(self.requester);
        let mut buf = [0u8; 8];
        for i in 0..count {
            // A string instruction's transfers sit end to end in the page.
            let at = data_offset + i * size;
            if direction == IO_OUT {
                for b in 0..size {
                    buf[b as usize] = inner.run.load_u8(at + b).unwrap_or(0);
                }
                io.write_bytes(port, &buf[..size as usize], attrs)
                    .map_err(|err| AccelError::Bus { addr: port, err })?;
            } else {
                io.read_bytes(port, &mut buf[..size as usize], attrs)
                    .map_err(|err| AccelError::Bus { addr: port, err })?;
                for b in 0..size {
                    inner.run.store_u8(at + b, buf[b as usize]);
                }
            }
        }
        self.stats.lock().pio += count;
        Ok(())
    }

    /// Service a `KVM_EXIT_MMIO`, routing it into the memory address space.
    fn service_mmio(&self, inner: &Inner) -> AccelResult<()> {
        let addr = u64::from_le_bytes(
            inner
                .run
                .load_le::<8>(run::MMIO_PHYS_ADDR)
                .unwrap_or_default(),
        );
        let len = u32::from_le_bytes(inner.run.load_le::<4>(run::MMIO_LEN).unwrap_or_default());
        let is_write = inner.run.load_u8(run::MMIO_IS_WRITE) == Some(1);
        if len == 0 || len > 8 {
            return Err(AccelError::Unsupported(
                "an MMIO access of an implausible width",
            ));
        }
        let len = len as usize;

        let attrs = MemAttrs::DEFAULT.with_requester(self.requester);
        let mut buf = [0u8; 8];
        if is_write {
            for (b, slot) in buf[..len].iter_mut().enumerate() {
                *slot = inner.run.load_u8(run::MMIO_DATA + b as u64).unwrap_or(0);
            }
            self.memory
                .write_bytes(addr, &buf[..len], attrs)
                .map_err(|err| AccelError::Bus { addr, err })?;
        } else {
            self.memory
                .read_bytes(addr, &mut buf[..len], attrs)
                .map_err(|err| AccelError::Bus { addr, err })?;
            for (b, byte) in buf[..len].iter().enumerate() {
                inner.run.store_u8(run::MMIO_DATA + b as u64, *byte);
            }
        }
        self.stats.lock().mmio += 1;
        Ok(())
    }

    /// Run, servicing MMIO and PIO in place, until something the caller has to
    /// deal with happens.
    ///
    /// # Errors
    ///
    /// [`AccelError`] for a failure of the backend itself. A *guest*-caused
    /// stop is not an error: it comes back as an [`Exit`].
    pub fn run_until_exit(&self, max_entries: u64) -> AccelResult<Run> {
        self.run_until_exit_with(max_entries, None)
    }

    /// The same, with a board on the far end of the `INTR` pin.
    ///
    /// **This is the half [`accel`](crate::accel)'s module documentation said
    /// was missing.** A vector reaches a guest only through an acknowledge
    /// cycle, and the controller that answers one is a
    /// [`Device`](crate::core::Device) in this crate rather than state inside
    /// the kernel — so the hypervisor has to be *told* there is something
    /// waiting, and told what its number is once it can be taken.
    ///
    /// Between entries, with **no lock of this vCPU's held**, the loop asks
    /// `intr` whether the pin is asserted. If it is and the guest can take an
    /// interrupt — `IF` set, no interrupt shadow, nothing already injected,
    /// which is what `kvm_run.ready_for_interrupt_injection` reports — it runs
    /// the acknowledge cycle and injects the vector the board answered with.
    /// If it is asserted and the guest cannot take it yet, it asks for an
    /// interrupt window instead and the very next entry comes straight back
    /// out with `KVM_EXIT_IRQ_WINDOW_OPEN`.
    ///
    /// The lock is taken per entry rather than held across the loop precisely
    /// so that the acknowledge cycle — which calls *into another device*, and
    /// which that device answers under its own lock — happens outside it. That
    /// is `ROADMAP.md` §4.7's re-entrancy contract, and it is the same
    /// discipline `cpu::x86` follows around its own `INTA`.
    ///
    /// # Errors
    ///
    /// As [`run_until_exit`](Vcpu::run_until_exit).
    pub fn run_until_exit_with(
        &self,
        max_entries: u64,
        intr: Option<&dyn IntrSource>,
    ) -> AccelResult<Run> {
        // Armed for the length of the loop and disarmed by the guard, however
        // this returns. A kick arrives as `RawExit::Interrupted` below, which
        // is already the "nothing happened, resume unconditionally" path — so
        // the only thing this changes is that a guest which takes no exits of
        // its own now has one taken for it.
        let _bound = self.preempt.hold();
        let mut entries = 0u64;
        // Whether the last exit was a port or MMIO access this loop answered
        // in the shared page and the kernel has not yet *taken*. `api.rst`,
        // on `KVM_EXIT_IO` and `KVM_EXIT_MMIO`: the operation is complete, and
        // the guest's state consistent, only after userspace has re-entered
        // the kernel with `KVM_RUN` — until then an `IN` has not written its
        // register and `RIP` still names the instruction. The same note says
        // how to finish one without running anything further: re-enter "with
        // the immediate_exit field set".
        //
        // So an allowance that runs out on such an exit is not returned from
        // as it stands. Every caller reads the register file next — a slice
        // boundary stores it into the interpreter shell, which is what a
        // snapshot saves and what the other engine resumes from — and a
        // register file that still has the `IN` ahead of it replays an access
        // the device has already answered.
        let mut owed = false;
        loop {
            let finishing = entries >= max_entries;
            if finishing && !(owed && self.immediate_exit) {
                return Ok(Run::completed(Consumed::new(entries)));
            }
            if !finishing {
                if let Some(source) = intr {
                    self.offer_interrupt(source)?;
                }
                entries += 1;
            }
            let inner = self.inner.lock();
            let raw = self.enter(&inner, finishing)?;
            owed = false;
            let reason = match raw {
                // A stop request, honoured. Not an exit: nothing happened to
                // the guest and resuming is unconditional, which is exactly
                // what `Run::completed` means (`core::exec`).
                RawExit::Interrupted => return Ok(Run::completed(Consumed::new(entries))),
                RawExit::Reason(reason) => reason,
            };
            // `RIP` costs a `KVM_GET_REGS`, and only an exit that is reported
            // needs it. The two that are not — a port or MMIO access serviced
            // right here — are nearly every exit a booting guest takes, so it
            // is asked for per arm rather than per entry.
            let pc = || self.rip(&inner);
            match reason {
                exit::IO => {
                    self.service_pio(&inner)?;
                    owed = true;
                }
                exit::MMIO => {
                    self.service_mmio(&inner)?;
                    owed = true;
                }
                // Nothing to do and nothing to report: the guest was let out so
                // an interrupt could be injected, and the next entry does it.
                exit::IRQ_WINDOW_OPEN => {}
                exit::HLT => {
                    return Ok(Run::exited(
                        Consumed::new(entries),
                        Exit::new(ExitReason::HALT, pc(), 0),
                    ));
                }
                exit::SHUTDOWN | exit::SYSTEM_EVENT => {
                    return Ok(Run::exited(
                        Consumed::new(entries),
                        Exit::new(ExitReason::SHUTDOWN, pc(), 0),
                    ));
                }
                exit::INTR => return Ok(Run::completed(Consumed::new(entries))),
                exit::EXCEPTION => {
                    let detail = u64::from_le_bytes(
                        inner
                            .run
                            .load_le::<8>(run::HARDWARE_REASON)
                            .unwrap_or_default(),
                    );
                    return Ok(Run::exited(
                        Consumed::new(entries),
                        Exit::new(ExitReason::FAULT, pc(), 0)
                            .with_detail(detail)
                            .with_access(0, Access::None),
                    ));
                }
                exit::FAIL_ENTRY | exit::INTERNAL_ERROR | exit::UNKNOWN => {
                    let detail = u64::from_le_bytes(
                        inner
                            .run
                            .load_le::<8>(run::HARDWARE_REASON)
                            .unwrap_or_default(),
                    );
                    return Ok(Run::exited(
                        Consumed::new(entries),
                        Exit::new(ExitReason::INTERNAL, pc(), 0).with_detail(detail),
                    ));
                }
                other => {
                    // An exit this build does not know. `ExitReason` is an open
                    // enumeration precisely so that reporting it is better than
                    // pretending it did not happen (`core::exec`).
                    return Ok(Run::exited(
                        Consumed::new(entries),
                        Exit::new(ExitReason::INTERNAL, pc(), 0).with_detail(u64::from(other)),
                    ));
                }
            }
        }
    }

    /// `RIP`, for an [`Exit`]'s `pc`. Zero if the register file cannot be read,
    /// which would already have failed the run.
    fn rip(&self, inner: &Inner) -> u64 {
        let mut regs = KvmRegs::default();
        match ioctl_struct(&inner.fd, KVM_GET_REGS, &mut regs) {
            Ok(_) => regs.rip,
            Err(_) => 0,
        }
    }

    /// Turn this vCPU into something [`Scheduler::add_runnable`] accepts —
    /// **only** in a threading mode that does not claim reproducibility.
    ///
    /// The refusal is structural on purpose. An accelerated run's instruction
    /// timing, interrupt instants and TSC all come from the host, so a state
    /// hash taken over one would be a number a regression suite would then
    /// bless. `ROADMAP.md` §0 makes determinism a property of the *mode*, and
    /// [`ThreadingMode::is_deterministic`] is the predicate everything that
    /// depends on it asks; this asks the same one.
    ///
    /// [`Scheduler::add_runnable`]: crate::core::sched::Scheduler::add_runnable
    ///
    /// # Errors
    ///
    /// [`AccelError::Nondeterministic`] for a mode that claims reproducibility.
    pub fn into_runnable(self, mode: ThreadingMode) -> AccelResult<VcpuRunnable> {
        if mode.is_deterministic() {
            return Err(AccelError::Nondeterministic(mode));
        }
        Ok(VcpuRunnable { vcpu: self })
    }
}

/// The board on the far end of a vCPU's `INTR` pin.
///
/// Two questions, which are the two halves of what a processor does with that
/// pin — *"is anything asserted?"*, asked every entry, and *"what is its
/// number?"*, asked once, at the instant the guest can take it. They are
/// separate because the second has side effects on the controller that answers
/// it: an 8259A or a local APIC moves the request from pending to in service
/// during the acknowledge, so asking it speculatively would lose interrupts.
///
/// This is deliberately *not* [`IntAck`](crate::core::wire::IntAck) itself. A
/// board's `INTR` net may have several controllers on it and the level comes
/// from the wire rather than from any one of them, so the thing that can answer
/// both questions is the **processor**, which is where
/// [`cpu`](crate::accel::cpu) implements it.
pub trait IntrSource: Send + Sync + core::fmt::Debug {
    /// Whether the `INTR` pin is asserted, as of now.
    ///
    /// Level-sensitive and free of side effects: it is asked before every
    /// guest entry.
    fn intr_asserted(&self) -> bool;

    /// Run the acknowledge cycle and report the vector.
    ///
    /// Called only when the guest can actually take the interrupt, because it
    /// changes the controller's state.
    fn acknowledge(&self) -> u8;
}

/// What one `KVM_RUN` produced, before it is interpreted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RawExit {
    /// The guest was not entered, or was interrupted before it could run.
    Interrupted,
    /// `kvm_run.exit_reason`.
    Reason(u32),
}

impl ExitingCore for Vcpu {
    fn exit_mask(&self) -> ExitMask {
        *self.mask.lock()
    }

    fn set_exit_mask(&self, mask: ExitMask) {
        *self.mask.lock() = mask;
    }

    fn run_to_exit(&self, budget: Budget) -> Run {
        // `Budget` is in ticks of the core's own clock domain, and a KVM vCPU
        // has no such counter — the host's silicon is the clock. In
        // `ThreadingMode::Accel` virtual time is slaved to the host clock and
        // the scheduler is a deadline service (`ROADMAP.md` §4.2), so the
        // budget is used for what it can honestly mean here: a bound on how
        // many guest entries one call makes before returning to the caller.
        match self.run_until_exit(budget.ticks.max(1)) {
            Ok(run) => run,
            Err(_) => Run::exited(
                Consumed::new(0),
                Exit::new(ExitReason::INTERNAL, self.pc(), 0),
            ),
        }
    }

    fn pc(&self) -> u64 {
        self.regs().map(|r| r.rip).unwrap_or(0)
    }

    fn set_pc(&self, pc: u64) {
        if let Ok(mut regs) = self.regs() {
            regs.rip = pc;
            let _ = self.set_regs(&regs);
        }
    }

    fn sp(&self) -> u64 {
        self.regs().map(|r| r.rsp).unwrap_or(0)
    }

    fn set_sp(&self, sp: u64) {
        if let Ok(mut regs) = self.regs() {
            regs.rsp = sp;
            let _ = self.set_regs(&regs);
        }
    }
}

/// A [`Vcpu`] the scheduler can hand budgets to.
///
/// Only reachable through [`Vcpu::into_runnable`], which refuses a
/// deterministic threading mode — so this type existing at all is evidence
/// that the caller asked for a non-reproducible run.
#[derive(Debug)]
pub struct VcpuRunnable {
    vcpu: Vcpu,
}

impl VcpuRunnable {
    /// The vCPU underneath, for register access and diagnostics.
    #[must_use]
    pub const fn vcpu(&self) -> &Vcpu {
        &self.vcpu
    }
}

impl crate::core::sched::Runnable for VcpuRunnable {
    fn run(&mut self, budget: Budget) -> Consumed {
        // Report the whole budget however many entries it took: under
        // `ThreadingMode::Accel` the guest's progress is measured by the host
        // clock, not by a tick counter this backend could produce, and
        // reporting *less* than the budget would make virtual time crawl while
        // the guest ran at full speed.
        let _ = self.vcpu.run_until_exit(budget.ticks.max(1));
        Consumed::new(budget.ticks)
    }
}

#[cfg(test)]
mod tests;
