//! Address translation: the Sv39 and Sv32 page-table walk, PMP, and the
//! software TLB that sits in front of both.
//!
//! *The RISC-V Instruction Set Manual, Volume II: Privileged Architecture*
//! (CC-BY-4.0) — the "Supervisor Address Translation and Protection" chapter
//! for `satp` and the Sv32/Sv39 walk algorithm, and the "Physical Memory
//! Protection" chapter for the `pmpcfg`/`pmpaddr` matching rules.
//!
//! # Why the TLB is unconditional
//!
//! `ROADMAP.md` §4.1 makes the software TLB part of every CPU, not an
//! MMU-only feature, and this is the core it was designed for. It is
//! **derived state**: never serialized, and invalidated wholesale by a
//! generation counter that `SFENCE.VMA`, a `satp` write and any `mstatus`
//! change that alters translation all bump. A snapshot restores the
//! generation and the TLB comes back empty, which is always correct and never
//! stale.
//!
//! # Structure
//!
//! [`Tlb`] is direct-mapped and **split by access type**, which is what makes
//! caching safe: an entry only exists because a walk for *that* access type
//! succeeded, so a cached store translation has already had its dirty bit set
//! and a cached fetch translation has already been checked for execute
//! permission. One shared array would need the permission bits re-checked on
//! every hit, which is most of the walk's cost back again.

use crate::core::space::{AccessCache, AddressSpace, DirectSpan, MemAttrs, MemResult, ReadCache};
use crate::core::value::Width;

use super::csr::{Csrs, Priv, status};
use super::isa::Xlen;

/// What an access is for.
///
/// The three cases differ in which PTE permission bit they need, which fault
/// they raise, and which half of the TLB they use.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Access {
    /// An instruction fetch.
    Fetch,
    /// A load, or the read half of an atomic.
    Load,
    /// A store, or the write half of an atomic.
    Store,
}

impl Access {
    /// The index of this access type's half of the TLB.
    #[inline]
    const fn slot(self) -> usize {
        match self {
            Access::Fetch => 0,
            Access::Load => 1,
            Access::Store => 2,
        }
    }
}

/// Why a translation failed.
///
/// The distinction matters to the guest: a page fault means "the tables say
/// no" and a well-written kernel will handle it, while an access fault means
/// "the physical memory protection says no" and normally will not.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The page tables refused, or a PTE is malformed.
    Page,
    /// PMP refused, or a page-table read itself faulted.
    Access,
}

/// PTE bit positions, shared by Sv32 and Sv39.
pub mod pte {
    /// Valid.
    pub const V: u64 = 1 << 0;
    /// Readable.
    pub const R: u64 = 1 << 1;
    /// Writable.
    pub const W: u64 = 1 << 2;
    /// Executable.
    pub const X: u64 = 1 << 3;
    /// Accessible from user mode.
    pub const U: u64 = 1 << 4;
    /// Global: valid in every address space.
    pub const G: u64 = 1 << 5;
    /// Accessed.
    pub const A: u64 = 1 << 6;
    /// Dirty.
    pub const D: u64 = 1 << 7;
}

/// The size of a page, in bytes and in bits.
pub const PAGE_BITS: u32 = 12;
/// The number of bytes in a page.
pub const PAGE_SIZE: u64 = 1 << PAGE_BITS;

/// Physical memory as the page-table walk *reads* it.
///
/// Split out of [`PhysMem`] so that the debug walk can demand this and only
/// this. Setting the accessed and dirty bits is the one side effect a RISC-V
/// translation has, and [`translate_debug`] must not have it — so rather than
/// asking the walk to remember a flag, the debug entry point takes a memory
/// handle that **cannot write**. A caller that gets it wrong does not compile.
pub trait ReadPte {
    /// Read a `bytes`-wide page-table entry from a physical address.
    fn read_pte(&mut self, addr: u64, bytes: u32) -> Option<u64>;
}

/// Physical memory as a *guest* page-table walk needs to see it.
///
/// A trait rather than two closures because a walk both reads a PTE and may
/// write it back to set the accessed and dirty bits, and threading two
/// `FnMut`s through a loop is worse than one object.
pub trait PhysMem: ReadPte {
    /// Write a `bytes`-wide page-table entry back to a physical address.
    fn write_pte(&mut self, addr: u64, bytes: u32, value: u64) -> Option<()>;
}

/// The parameters of one translation scheme.
struct Scheme {
    /// How many levels the walk has.
    levels: u32,
    /// How many bits of virtual page number each level consumes.
    vpn_bits: u32,
    /// How wide a page-table entry is, in bytes.
    pte_bytes: u32,
    /// How many bits of the virtual address are significant.
    va_bits: u32,
    /// How wide a physical page number is, in both `satp` and a PTE.
    ///
    /// This is a *field width*, and reading it as anything wider silently
    /// folds the neighbouring field into the address: in `satp` the neighbour
    /// is `ASID`, and software probes `ASID`'s width by writing all ones to
    /// it (Volume II, "Supervisor Address Translation and Protection").
    ppn_bits: u32,
}

/// Sv32: two levels of 10-bit indices over a 32-bit address space.
const SV32: Scheme = Scheme {
    levels: 2,
    vpn_bits: 10,
    pte_bytes: 4,
    va_bits: 32,
    ppn_bits: 22,
};

/// Sv39: three levels of 9-bit indices over a 39-bit sign-extended address
/// space.
const SV39: Scheme = Scheme {
    levels: 3,
    vpn_bits: 9,
    pte_bytes: 8,
    va_bits: 39,
    ppn_bits: 44,
};

/// The translation scheme this `XLEN` walks.
const fn scheme(xlen: Xlen) -> &'static Scheme {
    match xlen {
        Xlen::Rv32 => &SV32,
        Xlen::Rv64 => &SV39,
    }
}

/// A mask of the low `bits` bits.
const fn mask(bits: u32) -> u64 {
    (1u64 << bits) - 1
}

/// Whether address translation is switched on for `mode`.
///
/// Machine mode is never translated — Volume II is explicit that `satp` has no
/// effect on M-mode accesses — which is why the effective privilege that
/// `MPRV` produces is what this takes, not the current mode.
#[must_use]
pub fn translation_active(csrs: &Csrs, mode: Priv) -> bool {
    if mode == Priv::Machine {
        return false;
    }
    match csrs.xlen {
        Xlen::Rv32 => csrs.satp >> 31 != 0,
        Xlen::Rv64 => csrs.satp >> 60 == 8,
    }
}

/// The address-space identifier currently installed, for tagging TLB entries.
#[must_use]
pub fn asid(csrs: &Csrs) -> u64 {
    match csrs.xlen {
        Xlen::Rv32 => (csrs.satp >> 22) & 0x1ff,
        Xlen::Rv64 => (csrs.satp >> 44) & 0xffff,
    }
}

/// The root page table's physical address.
///
/// `satp.PPN` is 22 bits under Sv32 and **44** under Sv39; `ASID` sits
/// directly above it. Masking wider than the field moves the root page table
/// the moment a guest writes a non-zero `ASID` — which every Linux kernel
/// does at boot, writing all ones to discover how many `ASID` bits the
/// hardware implements.
fn root(csrs: &Csrs) -> u64 {
    (csrs.satp & mask(scheme(csrs.xlen).ppn_bits)) << PAGE_BITS
}

/// What a walk found, and what the architecture would write on the way.
///
/// The walk itself is pure: it reads descriptors and reports the accessed and
/// dirty update its leaf *would* need, and the caller decides whether to make
/// it. That is what lets one description of Sv32/Sv39 serve both a guest access
/// — which sets those bits — and a debugger's, which must not.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Walked {
    /// The physical address the virtual one names.
    phys: u64,
    /// `(address, width, new value)` for the accessed/dirty write-back, when
    /// the leaf needs one and the walk was a guest's.
    update: Option<(u64, u32, u64)>,
}

/// Translate a virtual address, walking the page tables.
///
/// Returns the physical address, or the fault to raise. The caller is
/// responsible for the PMP check on the result — [`pmp_allows`] — because the
/// walk itself must also PMP-check every table read, and doing both here would
/// hide which one refused.
///
/// # Panics
///
/// Never: every array index is derived from a masked field.
pub fn translate<M: PhysMem>(
    csrs: &Csrs,
    mem: &mut M,
    addr: u64,
    kind: Access,
    mode: Priv,
) -> Result<u64, Fault> {
    let walked = walk(csrs, mem, addr, Some(kind), mode)?;
    // The specification allows either raising a page fault when A or D is
    // clear, or setting them in hardware. Setting them is what real
    // implementations do and what lets an operating system leave them out of
    // its fault handler entirely.
    if let Some((at, bytes, value)) = walked.update {
        if !pmp_allows(csrs, at, u64::from(bytes), Access::Store, mode) {
            return Err(Fault::Access);
        }
        mem.write_pte(at, bytes, value).ok_or(Fault::Access)?;
    }
    Ok(walked.phys)
}

/// Resolve a virtual address for a debugger: the same tables, no side effects,
/// and no permission check.
///
/// Three differences from [`translate`], and each of them is the point:
///
/// * **`mem` is [`ReadPte`], not [`PhysMem`]**, so the accessed and dirty bits
///   cannot be set — not "are not", *cannot be*. A debugger read that marked a
///   page accessed would be changing the thing it came to look at, and on a
///   guest that reclaims pages by their accessed bit it would change what the
///   guest then does.
/// * **No [`Access`] kind and no permission check.** The question is where the
///   page is, not whether some access to it would be allowed; a debugger has no
///   privilege level of its own. Without this, a supervisor with `SUM` clear
///   could not be asked to show a user page, which is most of what a kernel
///   debugger is for.
/// * **No PMP check on the descriptor reads.** PMP is a protection, and this
///   call is not an access.
///
/// `mode` is still needed, because whether translation happens at all is a
/// property of the privilege the hart is running at: machine mode is never
/// translated.
///
/// # Errors
///
/// A [`Fault`] meaning "nothing is mapped there", which a debugger reports
/// rather than raises.
pub fn translate_debug<M: ReadPte>(
    csrs: &Csrs,
    mem: &mut M,
    addr: u64,
    mode: Priv,
) -> Result<u64, Fault> {
    Ok(walk(csrs, mem, addr, None, mode)?.phys)
}

/// The Sv32/Sv39 walk itself, shared by both entry points.
///
/// `kind` is `None` for a debugger's walk: no permission check, no PMP on the
/// descriptor reads, and no accessed/dirty update reported. It is private
/// precisely so that "which kind of walk is this" is never a parameter anyone
/// outside this module has to remember to pass — the two public functions above
/// are the whole surface.
fn walk<M: ReadPte>(
    csrs: &Csrs,
    mem: &mut M,
    addr: u64,
    kind: Option<Access>,
    mode: Priv,
) -> Result<Walked, Fault> {
    if !translation_active(csrs, mode) {
        return Ok(Walked {
            phys: addr,
            update: None,
        });
    }
    let s = scheme(csrs.xlen);
    // Sv39 requires bits 63:39 of the virtual address to be a sign extension
    // of bit 38. An address that is not is not merely unmapped, it is
    // malformed, and faults without a walk.
    if csrs.xlen == Xlen::Rv64 {
        let shift = 64 - s.va_bits;
        if ((addr as i64) << shift) >> shift != addr as i64 {
            return Err(Fault::Page);
        }
    }

    let mut table = root(csrs);
    let mut level = s.levels;
    loop {
        level -= 1;
        let shift = PAGE_BITS + s.vpn_bits * level;
        let index = (addr >> shift) & ((1 << s.vpn_bits) - 1);
        let entry_addr = table + index * u64::from(s.pte_bytes);
        // Every page-table read is itself a physical access and is subject to
        // PMP; a walk that reads outside the permitted region is an access
        // fault, not a page fault. A debugger's walk is not an access, so PMP —
        // a protection — does not apply to it.
        if kind.is_some()
            && !pmp_allows(csrs, entry_addr, u64::from(s.pte_bytes), Access::Load, mode)
        {
            return Err(Fault::Access);
        }
        let pte = mem.read_pte(entry_addr, s.pte_bytes).ok_or(Fault::Access)?;

        if pte & pte::V == 0 || (pte & pte::R == 0 && pte & pte::W != 0) {
            // Invalid, or the reserved write-without-read encoding.
            return Err(Fault::Page);
        }
        // A PTE's `PPN` is the same width as `satp`'s, and everything above it
        // is reserved: bits 63:54 of an Sv39 PTE belong to `N` (Svnapot) and
        // `PBMT` (Svpbmt), neither of which this core implements. Volume II
        // says a guest must leave a reserved bit zero and that setting one
        // raises a page fault, so this refuses rather than translating with a
        // physical address that has a reserved bit folded into it.
        if csrs.xlen == Xlen::Rv64 && pte >> (10 + s.ppn_bits) != 0 {
            return Err(Fault::Page);
        }
        let ppn = (pte >> 10) & mask(s.ppn_bits);
        if pte & (pte::R | pte::X) == 0 {
            // A pointer to the next level down.
            if level == 0 {
                return Err(Fault::Page);
            }
            table = ppn << PAGE_BITS;
            continue;
        }

        // A leaf. Check the permissions before anything else, so a
        // permission failure never sets the accessed bit. A debugger's walk
        // skips this entirely: it asked where the page is.
        if let Some(kind) = kind
            && !permitted(csrs, pte, kind, mode)
        {
            return Err(Fault::Page);
        }
        // A superpage whose low physical page-number bits are not zero is
        // misaligned and faults.
        if level > 0 && ppn & ((1 << (s.vpn_bits * level)) - 1) != 0 {
            return Err(Fault::Page);
        }

        // Which accessed/dirty bits the leaf is missing, reported rather than
        // written: the walk stays pure and the caller decides. A debugger's
        // walk reports none, and could not perform one anyway — `mem` is
        // [`ReadPte`].
        let update = kind.and_then(|kind| {
            let need = pte::A | if kind == Access::Store { pte::D } else { 0 };
            if pte & need == need {
                None
            } else {
                Some((entry_addr, s.pte_bytes, pte | need))
            }
        });

        // Assemble the physical address: the untranslated low bits of the
        // virtual address for the levels the superpage spans, then the PTE's
        // page number above.
        let low_bits = PAGE_BITS + s.vpn_bits * level;
        let phys = (ppn << PAGE_BITS) & !((1u64 << low_bits) - 1);
        return Ok(Walked {
            phys: phys | (addr & ((1u64 << low_bits) - 1)),
            update,
        });
    }
}

/// Whether a leaf PTE permits this access from this privilege.
fn permitted(csrs: &Csrs, pte: u64, kind: Access, mode: Priv) -> bool {
    let user_page = pte & pte::U != 0;
    match mode {
        Priv::User => {
            if !user_page {
                return false;
            }
        }
        Priv::Supervisor => {
            if user_page {
                // A supervisor may never *execute* from a user page, and may
                // only read or write one when SUM permits it.
                if kind == Access::Fetch || !csrs.supervisor_user_access() {
                    return false;
                }
            }
        }
        // Machine mode does not translate, so it never reaches this function.
        Priv::Machine => {}
    }
    match kind {
        Access::Fetch => pte & pte::X != 0,
        // MXR makes an execute-only page readable, which is how a kernel
        // inspects code it has mapped without execute-and-read permission.
        Access::Load => pte & pte::R != 0 || (csrs.mstatus & status::MXR != 0 && pte & pte::X != 0),
        Access::Store => pte & pte::W != 0,
    }
}

/// Whether physical memory protection permits an access.
///
/// Volume II, "Physical Memory Protection": entries are matched in order and
/// the **first** match decides, whether it grants or refuses. An M-mode access
/// that matches an unlocked entry is permitted regardless of the entry's
/// permission bits; a locked entry constrains M-mode too, which is what makes
/// the lock bit useful. An S-mode or U-mode access that matches nothing is
/// refused, because at least one entry is implemented.
#[must_use]
pub fn pmp_allows(csrs: &Csrs, addr: u64, len: u64, kind: Access, mode: Priv) -> bool {
    let last = addr.wrapping_add(len.saturating_sub(1));
    let mut matched = None;
    for i in 0..csrs.pmp_count {
        let Some((lo, hi)) = pmp_range(csrs, i) else {
            continue;
        };
        // An access that straddles the edge of a region is refused rather than
        // split: the specification requires the whole access to match one
        // entry.
        if addr >= lo && addr < hi {
            if last >= hi {
                return false;
            }
            matched = Some(i);
            break;
        }
        if last >= lo && last < hi {
            return false;
        }
    }
    match matched {
        Some(i) => pmp_perms(csrs, i, mode) & pmp_bit(kind) != 0,
        // No entry matched: machine mode may do anything, and so may everyone
        // else if PMP is not implemented at all.
        None => mode == Priv::Machine || csrs.pmp_count == 0,
    }
}

/// What entry `i` permits an access from `mode`, one bit per [`Access`] as
/// [`pmp_bit`] numbers them.
///
/// An M-mode access is constrained by an entry only when the entry is locked
/// — or, on a Hazard3, when its bit in `pmpcfgm0` is set, which is the whole
/// of the Xh3pmpm extension (RP2350 datasheet §3.8.6.2). `pmpcfgm0` is zero
/// on every other hart.
///
/// On the RP2350 the three permission bits are stored transposed: R, W, X from
/// bit 2 down rather than X, W, R (erratum RP2350-E6, datasheet §3.8.3.2 and
/// the `PMPCFG0` field table). Firmware writes them in that order, so this is
/// where they are put back.
#[inline]
fn pmp_perms(csrs: &Csrs, i: usize, mode: Priv) -> u8 {
    let cfg = csrs.pmpcfg[i];
    let enforced = mode != Priv::Machine || cfg & 0x80 != 0 || (csrs.pmpcfgm0 >> i) & 1 != 0;
    if !enforced {
        0b111
    } else if csrs.is_hazard3() {
        ((cfg & 0b001) << 2) | (cfg & 0b010) | ((cfg & 0b100) >> 2)
    } else {
        cfg & 0b111
    }
}

/// The bit [`pmp_allows`] tests for an access kind, and the bit position the
/// same permission occupies in a `pmpcfg` byte.
///
/// The two are the same number by the specification's own encoding — `R` is
/// bit 0, `W` bit 1, `X` bit 2 — which is why [`PmpSpan`] can carry a three-bit
/// answer for all three kinds at once rather than one bool per kind.
#[inline]
const fn pmp_bit(kind: Access) -> u8 {
    match kind {
        Access::Load => 0b001,
        Access::Store => 0b010,
        Access::Fetch => 0b100,
    }
}

/// A span of physical addresses over which PMP gives one answer, and that
/// answer.
///
/// [`pmp_allows`] is a linear scan of up to [`PMP_ENTRIES`] entries, each of
/// which decodes an address register, and it is asked once per guest access —
/// on a real boot that measured at 265 host instructions a call and a fifth of
/// all emulation. It is also, almost always, the *same* question: firmware
/// programs PMP once and a supervisor then runs for seconds inside one entry's
/// range.
///
/// So the scan's result is memoized over the largest interval it is provably
/// constant on. The interval is built during the same scan that answers the
/// question, and the construction is the whole correctness argument:
///
/// * If entry `k` matched, start from `[lo_k, hi_k)` — every address in it
///   reaches `k` unless something earlier claims it first.
/// * For each entry `j` examined *before* `k` (or every entry, when none
///   matched), `j` does not contain `addr`, so it lies entirely below it or
///   entirely above it. Clip the interval to exclude it: `lo = max(lo, hi_j)`
///   or `hi = min(hi, lo_j)`.
/// * Entries *after* `k` never matter: `k` matches everywhere in `[lo_k, hi_k)`
///   and the scan stops there.
///
/// An access wholly inside the resulting interval therefore reaches exactly the
/// entries the original scan reached, in the same order, with the same verdict
/// — including [`pmp_allows`]'s refusal of an access that straddles an entry's
/// edge, because a straddle needs one endpoint outside the interval and the
/// containment check rules that out. `the_span_memo_answers_what_the_scan_
/// answers` asserts that against the scan over random configurations rather
/// than trusting the argument.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PmpSpan {
    /// The lowest address this answer covers.
    lo: u64,
    /// One past the highest. `hi == lo` marks a slot that holds nothing.
    hi: u64,
    /// One bit per [`Access`], as [`pmp_bit`] numbers them.
    perms: u8,
}

impl PmpSpan {
    /// A slot holding no answer. `lo == hi` fails every containment test.
    const EMPTY: PmpSpan = PmpSpan {
        lo: 0,
        hi: 0,
        perms: 0,
    };

    /// Whether `[addr, last]` lies wholly inside this span.
    #[inline]
    const fn covers(&self, addr: u64, last: u64) -> bool {
        addr >= self.lo && last < self.hi
    }
}

/// The largest span around `addr` that [`pmp_allows`] answers uniformly for
/// `mode`, together with that answer.
///
/// The scan is [`pmp_allows`]'s, with the interval bookkeeping added; see
/// [`PmpSpan`] for why the bookkeeping is exactly this and not more.
fn pmp_span(csrs: &Csrs, addr: u64, mode: Priv) -> PmpSpan {
    let mut lo = 0u64;
    let mut hi = u64::MAX;
    let mut matched = None;
    for i in 0..csrs.pmp_count {
        let Some((l, h)) = pmp_range(csrs, i) else {
            continue;
        };
        if addr >= l && addr < h {
            matched = Some(i);
            lo = lo.max(l);
            hi = hi.min(h);
            break;
        }
        // Examined before the match and not containing `addr`, so it lies
        // wholly on one side of it. The span must stop short of it, or an
        // access inside the span would reach this entry first and could be
        // refused by it.
        if h <= addr {
            lo = lo.max(h);
        } else {
            hi = hi.min(l);
        }
    }
    let perms = match matched {
        Some(i) => pmp_perms(csrs, i, mode),
        None if mode == Priv::Machine || csrs.pmp_count == 0 => 0b111,
        None => 0,
    };
    PmpSpan { lo, hi, perms }
}

/// One remembered [`PmpSpan`] per privilege mode, and the configuration they
/// were computed under.
///
/// Three modes, so three slots and no eviction policy: a trap into M-mode and
/// the `SRET` back is the one alternation that happens at any rate, and a
/// single-entry cache would thrash on it. Derived state (`ROADMAP.md` §4.5) —
/// never serialized, thrown away whenever [`Csrs::pmp_gen`] moves, and
/// reconstructed by the scan it stands in front of.
#[derive(Debug, Clone, Copy)]
struct PmpCache {
    /// Indexed by [`Priv::bits`], which is 0, 1 or 3.
    spans: [PmpSpan; 4],
    /// The [`Csrs::pmp_gen`] these were computed under.
    generation: u64,
}

impl PmpCache {
    /// An empty cache, belonging to no configuration.
    ///
    /// The generation is zero and [`Csrs::new`] starts the counter at one, so
    /// the first question always misses rather than reading a span nothing
    /// computed.
    const fn new() -> PmpCache {
        PmpCache {
            spans: [PmpSpan::EMPTY; 4],
            generation: 0,
        }
    }
}

/// Entry `i`'s half-open physical range, or `None` when it matches nothing.
///
/// `A = OFF` matches nothing, and so does a TOR entry whose top is not above
/// its bottom. Written once because [`pmp_allows`] and [`pmp_page_uniform`]
/// must agree about every edge: the second exists to say that the first gives
/// one answer for a whole page, and two copies of the decoding are two
/// opportunities for it to be wrong about that.
fn pmp_range(csrs: &Csrs, i: usize) -> Option<(u64, u64)> {
    let cfg = csrs.pmpcfg[i];
    let (lo, hi) = match (cfg >> 3) & 3 {
        0 => return None,
        // TOR: the previous entry's address is the bottom of the range.
        1 => {
            let lo = if i == 0 { 0 } else { csrs.pmpaddr[i - 1] << 2 };
            (lo, csrs.pmpaddr[i] << 2)
        }
        2 => {
            let base = csrs.pmpaddr[i] << 2;
            (base, base + 4)
        }
        _ => napot(csrs.pmpaddr[i]),
    };
    (hi > lo).then_some((lo, hi))
}

/// Whether PMP gives the *same* answer for every access inside one page.
///
/// [`pmp_allows`] asked about a whole page is not this question, and the
/// difference is a silent wrong answer rather than a slow one. Its loop takes
/// the **first** entry that contains the access's start, and an entry that
/// lies wholly *inside* the page contains neither the page's first byte nor
/// its last — so it is skipped for the page and matched for an access in the
/// middle of it. A page-wide grant can therefore sit in front of a byte-wide
/// refusal.
///
/// So the condition here is stronger: no active entry may **partially** overlap
/// the page. With that, every access inside the page reaches the same entry the
/// page-wide question reached, and its answer is the page-wide answer.
///
/// This is what a caller needs before it may cache "this page is fast" —
/// [`Tlb`]'s shadow does, because the compiled fast path skips the PMP check
/// entirely and a page PMP is not uniform over cannot be cached at all.
#[must_use]
pub fn pmp_page_uniform(csrs: &Csrs, page: u64, kind: Access, mode: Priv) -> bool {
    let end = match page.checked_add(PAGE_SIZE) {
        Some(end) => end,
        None => return false,
    };
    for i in 0..csrs.pmp_count {
        let Some((lo, hi)) = pmp_range(csrs, i) else {
            continue;
        };
        // Disjoint is fine; containing the page is fine; anything else is an
        // edge inside the page.
        if hi <= page || lo >= end {
            continue;
        }
        if lo > page || hi < end {
            return false;
        }
    }
    pmp_allows(csrs, page, PAGE_SIZE, kind, mode)
}

/// Decode a NAPOT `pmpaddr` into a half-open physical range.
///
/// The encoding is a run of low ones marking the size: `yyyy0` is 8 bytes,
/// `yyy01` is 16, and so on, with an all-ones register covering everything.
fn napot(addr: u64) -> (u64, u64) {
    let ones = (!addr).trailing_zeros();
    if ones >= 62 {
        return (0, u64::MAX);
    }
    let size_bits = ones + 3;
    let base = (addr & !((1u64 << ones) - 1)) << 2;
    (base, base + (1u64 << size_bits))
}

/// How many entries each half of the TLB holds.
///
/// Direct-mapped and a power of two, so a lookup is a mask and a compare —
/// `ROADMAP.md` §9's fast path is "mask, compare, add" and this is the
/// interpreter's version of it.
pub const TLB_ENTRIES: usize = 256;

/// One cached translation.
#[derive(Debug, Clone, Copy, Default)]
struct Entry {
    /// The virtual page number, whole.
    vpn: u64,
    /// The translation generation the entry was made in.
    generation: u64,
    /// The ASID and the privilege mode, with [`Entry::VALID`] set — see
    /// [`Tlb::context`]. Zero in an empty slot, which no lookup asks for.
    context: u64,
    /// The physical address of the page this maps to.
    base: u64,
}

impl Entry {
    /// Set in the `context` of every slot that holds something.
    const VALID: u64 = 1 << 63;
}

/// The per-hart software TLB.
///
/// Derived state in the strict sense of `ROADMAP.md` §4.5: never serialized,
/// and safe to throw away at any moment.
#[derive(Debug)]
pub struct Tlb {
    slots: [[Entry; TLB_ENTRIES]; 3],
    hits: u64,
    misses: u64,
    /// The last physical-memory-protection answer, per privilege mode.
    ///
    /// Here rather than beside [`pmp_allows`] because it is per hart and
    /// mutable, and this is the hart's one piece of derived translation state
    /// — so it is flushed, reset and left out of a snapshot by the code that
    /// already does all three. PMP is not translation and does not live in the
    /// entries above; it is checked on every access, hit or miss, because a
    /// PMP region may be smaller than a page.
    pmp: PmpCache,
    /// The physical pages this hart has read lately, resolved to the stores
    /// behind them — the interpreter's half of what the shadow below is for
    /// compiled code. See [`Tlb::read_phys`].
    reads: ReadCache,
    /// The space's plain RAM, for the stores this hart makes. See
    /// [`Tlb::write_phys`].
    stores: AccessCache,
    /// The host half of the same answers, for a code generator that inlines a
    /// load. See [`Tlb::attach_shadow`].
    #[cfg(feature = "jit")]
    shadow: Option<alloc::boxed::Box<crate::jit::Tlb>>,
}

impl Default for Tlb {
    fn default() -> Self {
        Tlb::new()
    }
}

impl Tlb {
    /// An empty TLB.
    #[must_use]
    pub fn new() -> Tlb {
        Tlb {
            slots: [[Entry::default(); TLB_ENTRIES]; 3],
            hits: 0,
            misses: 0,
            pmp: PmpCache::new(),
            reads: ReadCache::new(),
            stores: AccessCache::new(),
            #[cfg(feature = "jit")]
            shadow: None,
        }
    }

    /// Write `width` bytes at a **physical** address: [`AddressSpace::write`],
    /// made straight into the store where the address is plain RAM.
    ///
    /// Every store the interpreter makes ends in one of these, after the
    /// translation and the PMP check. [`AccessCache`] makes the same store —
    /// the same bytes, the same dirty page, the same two calls to the space's
    /// exclusive monitor, the same error — without taking the topology guard,
    /// and anything that is not plain RAM is handed to the space unchanged.
    /// The guard was two locked read-modify-writes per store: on the
    /// frame-time bench's `riscv-virt` loop, which stores once every seven
    /// instructions, going around it took the row from 146 to 138 ms a frame
    /// (p50, the two binaries interleaved).
    ///
    /// What it does **not** do is what the caller did around
    /// [`AddressSpace::write`] and still does around this: break the
    /// reservation, and record the page for the block cache
    /// (`Exec::note_write`). `cpu::arm::a64` stores the same way.
    ///
    /// # Errors
    ///
    /// Exactly those of [`AddressSpace::write`].
    #[inline]
    pub fn write_phys(
        &mut self,
        space: &AddressSpace,
        phys: u64,
        width: Width,
        value: u64,
        attrs: MemAttrs,
    ) -> MemResult {
        self.stores.write(space, phys, width, value, attrs)
    }

    /// Read `width` bytes at a **physical** address: [`AddressSpace::read`],
    /// served from a remembered store where the page is plain memory.
    ///
    /// Every fetch and every load the interpreter makes ends in one of these,
    /// after the translation and the PMP check, and a fetch is two of them.
    /// [`ReadCache`] makes the same read with the same errors; what it skips
    /// is finding the page in the space again.
    ///
    /// It lives here for the reason the PMP memo does: it is per hart, it is
    /// derived, and this is the object that is already replaced when the hart
    /// is attached to another space — which a cache keyed on one space's
    /// topology generation requires.
    ///
    /// # Errors
    ///
    /// Exactly those of [`AddressSpace::read`].
    #[inline]
    pub fn read_phys(
        &mut self,
        space: &AddressSpace,
        phys: u64,
        width: Width,
        attrs: MemAttrs,
    ) -> MemResult<u64> {
        self.reads.read(space, phys, width, attrs)
    }

    /// The store behind the page holding physical address `phys`, as
    /// [`Tlb::read_phys`] would resolve it for a read carrying `attrs`, or
    /// `None` where that read goes to the space.
    ///
    /// A copy for a caller that reads the same page many times in a row and
    /// would rather keep the answer than ask for it each time. It is good
    /// for as long as the space's topology generation is the span's own
    /// ([`DirectSpan::generation`]), which the caller checks before each
    /// use, exactly as the cache does.
    pub fn span_phys(
        &mut self,
        space: &AddressSpace,
        phys: u64,
        attrs: MemAttrs,
    ) -> Option<DirectSpan> {
        self.reads.span_at(space, phys, attrs.read_perm()).cloned()
    }

    /// Throw everything away.
    ///
    /// Cheaper than it looks and used rarely: the generation counter in the
    /// tag already invalidates entries logically, so this exists for reset and
    /// for a snapshot restore.
    pub fn flush(&mut self) {
        self.slots = [[Entry::default(); TLB_ENTRIES]; 3];
        // A snapshot restore replaces the whole `Csrs`, and its `pmp_gen`
        // comes back at whatever `Csrs::new` starts it at rather than at the
        // saved hart's — so a span left here could be tagged with a generation
        // that now means a different configuration. It goes with everything
        // else derived.
        self.pmp = PmpCache::new();
        // Never stale within one space, but a flush is also what a restore and
        // a reset do, and holding sixty-four stores alive across either would
        // be keeping derived state for no reason.
        self.reads.clear();
        self.stores.clear();
        // The shadow is only ever as live as this table is, so it goes with
        // it. Losing it costs a refill; keeping it after a flush would let a
        // compiled load skip a walk this table would have charged for.
        #[cfg(feature = "jit")]
        if let Some(shadow) = self.shadow.as_mut() {
            shadow.flush();
        }
    }

    /// Give this TLB a [`jit::Tlb`](crate::jit::Tlb) shadow over `space`.
    ///
    /// # What the shadow is
    ///
    /// This table answers *virtual page → physical page*, which is half of what
    /// a compiled load needs; the other half is *physical page → host address*,
    /// and that is what `jit::Tlb` caches. The shadow is that second half,
    /// indexed by the **same** virtual page, in the same slot, so that a
    /// compiled load can go from a guest address to a host one in a mask, a
    /// compare and an add — `ROADMAP.md` §9.1's first mechanism, inlined.
    ///
    /// # Why it has to be here rather than beside the engine
    ///
    /// A compiled load that hits the shadow charges **one** tick and skips the
    /// walk. That is only right if this table would have hit too, so the two
    /// have to stay in lockstep — and lockstep is a property of *every* path
    /// that can insert here, not only of the translated one. An interpreted
    /// `amoadd` inserts, a trap handler outside the lifted subset inserts, a
    /// debugger's single step inserts; each of those evicts a slot, and a
    /// shadow living next to the engine would not hear about any of them.
    /// Owning it here means `Exec::translate` maintains both at once and there
    /// is no other way in.
    ///
    /// The two are the same size for the same reason: the slot a page lands in
    /// must be the same slot in both, or an eviction here would leave a shadow
    /// entry alive that promises a hit this table no longer has.
    #[cfg(feature = "jit")]
    pub fn attach_shadow(&mut self, space: alloc::sync::Arc<crate::core::space::AddressSpace>) {
        let shadow = crate::jit::Tlb::with_entries(space, TLB_ENTRIES as u64);
        debug_assert_eq!(
            shadow.entries(),
            TLB_ENTRIES as u64,
            "the shadow must index exactly as this table does"
        );
        self.shadow = Some(alloc::boxed::Box::new(shadow));
    }

    /// The shadow, if one was attached.
    #[cfg(feature = "jit")]
    #[inline]
    pub fn shadow_mut(&mut self) -> Option<&mut crate::jit::Tlb> {
        self.shadow.as_deref_mut()
    }

    /// Whether a shadow is attached.
    #[cfg(feature = "jit")]
    #[inline]
    #[must_use]
    pub fn has_shadow(&self) -> bool {
        self.shadow.is_some()
    }

    /// How many lookups hit and how many missed, for `rsemu` statistics.
    #[must_use]
    pub fn stats(&self) -> (u64, u64) {
        (self.hits, self.misses)
    }

    /// [`pmp_allows`], remembering the span the answer holds over.
    ///
    /// Exactly [`pmp_allows`]'s answer for every input — the span is a memo of
    /// that function and nothing else, and the private `PmpSpan` carries the
    /// argument for why. Anything the memo cannot represent falls through to
    /// the scan rather than being approximated: an access whose length wraps
    /// the address space, and one that leaves the span the scan was valid
    /// over.
    ///
    /// `#[inline]` is deliberate: a hit is a compare and a bit test, this is
    /// asked once per guest access, and the whole point is that the caller
    /// pays no call for it.
    #[inline]
    #[must_use]
    pub fn pmp_allows(
        &mut self,
        csrs: &Csrs,
        addr: u64,
        len: u64,
        kind: Access,
        mode: Priv,
    ) -> bool {
        let last = addr.wrapping_add(len.saturating_sub(1));
        if last < addr {
            // The access wraps the top of the address space, which no span
            // describes. `pmp_allows` has its own answer for it.
            return pmp_allows(csrs, addr, len, kind, mode);
        }
        if self.pmp.generation != csrs.pmp_gen {
            self.pmp = PmpCache::new();
            self.pmp.generation = csrs.pmp_gen;
        }
        let slot = (mode.bits() & 3) as usize;
        let bit = pmp_bit(kind);
        let span = self.pmp.spans[slot];
        if span.covers(addr, last) {
            return span.perms & bit != 0;
        }
        let span = pmp_span(csrs, addr, mode);
        self.pmp.spans[slot] = span;
        if span.covers(addr, last) {
            span.perms & bit != 0
        } else {
            // The access straddles the edge of the span — an entry starts or
            // ends inside it. The span is still worth keeping for the next
            // access, but this one is the scan's to answer, because straddling
            // is precisely the case `pmp_allows` refuses rather than resolves.
            pmp_allows(csrs, addr, len, kind, mode)
        }
    }

    /// The span around physical address `addr` over which PMP lets `mode`
    /// fetch, if the memo holds one: `[lo, hi)`, every access wholly inside
    /// which [`Tlb::pmp_allows`] answers `true` for [`Access::Fetch`] while
    /// [`Csrs::pmp_gen`] stands where it does now (see the private
    /// `PmpSpan` for why a span's answer is uniform).
    ///
    /// `None` when the memo has no span for this configuration and mode that
    /// holds `addr`, or the span refuses a fetch. It only reads the memo, so
    /// a caller asks it after the check that fills it.
    #[must_use]
    pub fn pmp_fetch_span(&self, csrs: &Csrs, addr: u64, mode: Priv) -> Option<(u64, u64)> {
        if self.pmp.generation != csrs.pmp_gen {
            return None;
        }
        let span = self.pmp.spans[(mode.bits() & 3) as usize];
        (span.covers(addr, addr) && span.perms & pmp_bit(Access::Fetch) != 0)
            .then_some((span.lo, span.hi))
    }

    /// The ASID and privilege mode of an entry, as one word.
    ///
    /// The fields are **kept**, not hashed: a hit has to mean the same page
    /// in the same address space at the same privilege in the same
    /// generation, and a false one is a silent wrong translation. The old
    /// tag XORed a multiplied page number with `generation << 40`, which let
    /// a page and a generation trade off against each other (see the test)
    /// and kept only twenty-four bits of the generation. Three compares
    /// against three stored words cost less than the multiply did: two
    /// million lookups, half of them hits, are 35.0 million instructions
    /// under callgrind where the hashed tag took 47.0 million.
    #[inline]
    fn context(asid: u64, mode: Priv) -> u64 {
        // `satp.ASID` is at most sixteen bits, so nothing reaches the top
        // bit; the mask says so rather than assuming it.
        Entry::VALID | ((asid & 0xffff) << 2) | mode.bits()
    }

    /// Look a page up.
    #[inline]
    pub fn lookup(
        &mut self,
        kind: Access,
        vpn: u64,
        asid: u64,
        mode: Priv,
        generation: u64,
    ) -> Option<u64> {
        let context = Self::context(asid, mode);
        let slot = &self.slots[kind.slot()][(vpn as usize) & (TLB_ENTRIES - 1)];
        if slot.vpn == vpn && slot.generation == generation && slot.context == context {
            self.hits += 1;
            Some(slot.base)
        } else {
            self.misses += 1;
            None
        }
    }

    /// Record a successful translation.
    #[inline]
    pub fn insert(
        &mut self,
        kind: Access,
        vpn: u64,
        asid: u64,
        mode: Priv,
        generation: u64,
        base: u64,
    ) {
        self.slots[kind.slot()][(vpn as usize) & (TLB_ENTRIES - 1)] = Entry {
            vpn,
            generation,
            context: Self::context(asid, mode),
            base,
        };
    }
}

#[cfg(test)]
mod tests;
