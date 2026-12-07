//! The interpreter.
//!
//! # One cycle is one bus access
//!
//! There is no cycle table here (CLAUDE.md, "CPU cores"). An instruction
//! fetch is one access, a load or a store is one more, `S32C1I` is two when it
//! stores and one when it does not, and a step that executes nothing — an
//! interrupt entry, a cycle spent asleep in `WAITI` — is one. `CCOUNT` counts
//! those accesses, because on an Xtensa it counts processor clocks and an
//! access is the only clock this model can justify. An LX6 issues about one
//! instruction a clock from local memory, so the two agree closely for code
//! that does not touch memory and overcount by one per load or store for code
//! that does; that is a fact about this accounting, said here rather than
//! papered over with an invented pipeline.
//!
//! # The register window
//!
//! The 64 physical address registers are reached through `WindowBase`:
//! `a(i)` is `AR[(WindowBase * 4 + i) mod 64]` (§4.7.1.2). Before an
//! instruction executes, every address-register field it names is put
//! through `WindowCheck` (§4.7.1.3); the first reference to a quad still
//! owned by a caller raises the overflow, the handler spills it with
//! `S32E`, and `RFWO` re-executes the instruction. `RETW` raises the
//! underflow the same way from the other side (§4.7.1.4).
//!
//! # Sources
//!
//! Tensilica, *Xtensa ISA Reference Manual* (2010): §4.4.1 (the exception
//! procedure and `EXCCAUSE`), §4.4.4–4.4.6 (interrupts, high-priority
//! levels, `CCOUNT`/`CCOMPARE`), §4.3.2.4 (loop-back), §4.7.1 (windows),
//! §4.6.3 (region protection), and chapter 6's per-instruction operations,
//! which the arms below follow line for line. Specific citations sit next
//! to the rules they justify. No emulator source of any licence was opened
//! for any part of this core.

use crate::core::exec::{Access as ExitAccess, Exit, ExitMask, ExitReason};
use crate::core::space::{AccessCache, AccessPurpose, AddressSpace, MemAttrs};
use crate::core::value::Width;

use super::fpu;
use super::isa::{self, Insn, Op};
use super::{Config, Lines, Unaligned};

/// `EXCCAUSE` values (*ISA Reference Manual*, Table 4–64).
pub mod cause {
    /// An illegal instruction, or a legal one under illegal conditions.
    pub const ILLEGAL: u32 = 0;
    /// `SYSCALL`.
    pub const SYSCALL: u32 = 1;
    /// An instruction fetch the bus refused.
    pub const INSTR_FETCH_ERROR: u32 = 2;
    /// A load or store the bus refused.
    pub const LOAD_STORE_ERROR: u32 = 3;
    /// A level-1 interrupt.
    pub const LEVEL1_INTERRUPT: u32 = 4;
    /// `MOVSP` while the caller's registers are not in the register file.
    pub const ALLOCA: u32 = 5;
    /// `QUOS`, `QUOU`, `REMS` or `REMU` with a zero divisor.
    pub const DIVIDE_BY_ZERO: u32 = 6;
    /// An unaligned load or store, under the Unaligned Exception Option.
    pub const LOAD_STORE_ALIGNMENT: u32 = 9;
    /// A fetch from a region whose attribute forbids it.
    pub const INSTR_FETCH_PROHIBITED: u32 = 20;
    /// A load from a region whose attribute forbids it.
    pub const LOAD_PROHIBITED: u32 = 28;
    /// A store to a region whose attribute forbids it.
    pub const STORE_PROHIBITED: u32 = 29;
    /// Coprocessor 0 disabled; coprocessor `n` is `32 + n`.
    pub const COPROCESSOR0_DISABLED: u32 = 32;
}

/// `PS` fields (Figure 4–8).
pub mod ps {
    /// `INTLEVEL`, bits 3..0.
    pub const INTLEVEL: u32 = 0xf;
    /// `EXCM`, bit 4.
    pub const EXCM: u32 = 1 << 4;
    /// `UM`, bit 5.
    pub const UM: u32 = 1 << 5;
    /// `RING`, bits 7..6 — always zero without the MMU Option.
    pub const RING: u32 = 3 << 6;
    /// `OWB`, bits 11..8.
    pub const OWB_SHIFT: u32 = 8;
    /// `CALLINC`, bits 17..16.
    pub const CALLINC_SHIFT: u32 = 16;
    /// `WOE`, bit 18.
    pub const WOE: u32 = 1 << 18;
    /// Every bit this core keeps; the rest read as zero.
    pub const WRITABLE: u32 =
        INTLEVEL | EXCM | UM | (0xf << OWB_SHIFT) | (3 << CALLINC_SHIFT) | WOE;
}

/// `DEBUGCAUSE` bits (*ISA Reference Manual*, §4.7.6.2).
pub mod debugcause {
    /// `BREAK` raised the debug exception.
    pub const BREAK: u32 = 1 << 3;
    /// `BREAK.N` raised the debug exception.
    pub const BREAKN: u32 = 1 << 4;
}

/// Codes in the `exc` trace channel beyond the 64 `EXCCAUSE` values.
pub(super) mod trace_code {
    /// An interrupt taken at level `n` is counted at `INTERRUPT + n`.
    pub(crate) const INTERRUPT: u32 = 64;
    /// A window overflow of four, eight or twelve registers: `+ 0..2`.
    pub(crate) const OVERFLOW: u32 = 72;
    /// A window underflow of four, eight or twelve registers: `+ 0..2`.
    pub(crate) const UNDERFLOW: u32 = 75;
    /// A debug exception (`BREAK`, `BREAK.N`).
    pub(crate) const DEBUG: u32 = 78;
    /// Width of the code space.
    pub(crate) const WIDTH: u32 = 80;
}

/// Why an instruction did not complete.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Trap {
    /// `Exception(cause)` through the general vector, with `EXCVADDR` set
    /// where the cause loads it.
    General {
        /// The `EXCCAUSE` value.
        cause: u32,
        /// The address for `EXCVADDR`, if this cause reports one.
        vaddr: Option<u32>,
    },
    /// A window overflow of `n` quads (§4.7.1.3).
    Overflow(u32),
    /// A debug exception with these `DEBUGCAUSE` bits.
    Debug(u32),
}

impl Trap {
    pub(super) const fn cause(cause: u32) -> Trap {
        Trap::General { cause, vaddr: None }
    }

    const fn at(cause: u32, vaddr: u32) -> Trap {
        Trap::General {
            cause,
            vaddr: Some(vaddr),
        }
    }
}

/// The architectural state of one processor.
#[derive(Debug, Clone)]
pub(super) struct State {
    /// The 64 physical address registers.
    pub ar: [u32; 64],
    /// The address of the instruction about to execute.
    pub pc: u32,
    /// `WindowBase`, 0..15.
    pub windowbase: u32,
    /// `WindowStart`, one bit per quad.
    pub windowstart: u32,
    /// `SAR`, 0..63.
    pub sar: u32,
    /// `LBEG`.
    pub lbeg: u32,
    /// `LEND`.
    pub lend: u32,
    /// `LCOUNT`.
    pub lcount: u32,
    /// The sixteen Boolean registers.
    pub br: u32,
    /// `SCOMPARE1`.
    pub scompare1: u32,
    /// The 40-bit MAC16 accumulator, kept sign-extended in a 64-bit word's
    /// low 40 bits.
    pub acc: u64,
    /// `M0`..`M3`.
    pub m: [u32; 4],
    /// `PS`.
    pub ps: u32,
    /// `EPC1`..`EPC7`; index 0 is unused.
    pub epc: [u32; 8],
    /// `EPS2`..`EPS7`; indices 0 and 1 are unused.
    pub eps: [u32; 8],
    /// `EXCSAVE1`..`EXCSAVE7`; index 0 is unused.
    pub excsave: [u32; 8],
    /// `DEPC`.
    pub depc: u32,
    /// `EXCCAUSE`.
    pub exccause: u32,
    /// `EXCVADDR`.
    pub excvaddr: u32,
    /// `VECBASE`.
    pub vecbase: u32,
    /// `INTENABLE`.
    pub intenable: u32,
    /// The latched half of `INTERRUPT`: software, edge, timer and profiling
    /// bits. Level-sensitive bits are the live pin and are not stored.
    pub interrupt: u32,
    /// `CCOUNT`.
    pub ccount: u32,
    /// `CCOMPARE0`..`CCOMPARE2`.
    pub ccompare: [u32; 3],
    /// `CPENABLE`.
    pub cpenable: u32,
    /// `MISC0`..`MISC3`.
    pub misc: [u32; 4],
    /// `THREADPTR`.
    pub threadptr: u32,
    /// `DEBUGCAUSE`.
    pub debugcause: u32,
    /// `ICOUNT`.
    pub icount: u32,
    /// `ICOUNTLEVEL`.
    pub icountlevel: u32,
    /// `IBREAKENABLE`.
    pub ibreakenable: u32,
    /// `IBREAKA0`, `IBREAKA1`.
    pub ibreaka: [u32; 2],
    /// `DBREAKA0`, `DBREAKA1`.
    pub dbreaka: [u32; 2],
    /// `DBREAKC0`, `DBREAKC1`.
    pub dbreakc: [u32; 2],
    /// `DDR`.
    pub ddr: u32,
    /// `MEMCTL`.
    pub memctl: u32,
    /// The ESP32-S3's PIE register file (coprocessor 3).
    pub pie: super::pie::PieState,
    /// The region-protection attributes of the eight instruction regions.
    pub itlb: [u8; 8],
    /// The region-protection attributes of the eight data regions.
    pub dtlb: [u8; 8],
    /// The floating-point registers.
    pub fr: [u32; 16],
    /// `FCR`.
    pub fcr: u32,
    /// `FSR`.
    pub fsr: u32,
    /// The ESP32's `F64R_LO`, `F64R_HI` and `F64S` user registers.
    pub f64: [u32; 3],
    /// Asleep in `WAITI`.
    pub waiting: bool,
    /// An NMI edge not yet taken.
    pub nmi_pending: bool,
    /// Bus accesses since reset.
    pub cycles: u64,
    /// Accesses already executed past the last budget, owed to the next one.
    pub debt: u64,
    /// How many accesses the address space refused.
    pub faults: u64,
}

impl State {
    /// The reset state (*ISA Reference Manual* §3.6 and the per-register
    /// reset values of chapter 5): `PS.INTLEVEL = 15`, `PS.EXCM = 1`,
    /// `WindowBase = 0`, `WindowStart = 1`, `LCOUNT = 0`, every region
    /// attribute bypass (2), and the rest zero where the manual leaves it
    /// undefined — a deterministic choice, not a claim about silicon.
    pub(super) fn new(cfg: &Config) -> State {
        State {
            ar: [0; 64],
            pc: cfg.reset_vector,
            windowbase: 0,
            windowstart: 1,
            sar: 0,
            lbeg: 0,
            lend: 0,
            lcount: 0,
            br: 0,
            scompare1: 0,
            acc: 0,
            m: [0; 4],
            ps: ps::INTLEVEL | ps::EXCM,
            epc: [0; 8],
            eps: [0; 8],
            excsave: [0; 8],
            depc: 0,
            exccause: 0,
            excvaddr: 0,
            vecbase: cfg.vectors.vecbase_reset,
            intenable: 0,
            interrupt: 0,
            ccount: 0,
            ccompare: [0; 3],
            cpenable: 0,
            misc: [0; 4],
            threadptr: 0,
            debugcause: 0,
            icount: 0,
            icountlevel: 0,
            ibreakenable: 0,
            ibreaka: [0; 2],
            dbreaka: [0; 2],
            dbreakc: [0; 2],
            ddr: 0,
            memctl: 0,
            pie: super::pie::PieState::default(),
            itlb: [2; 8],
            dtlb: [2; 8],
            fr: [0; 16],
            fcr: 0,
            fsr: 0,
            f64: [0; 3],
            waiting: false,
            nmi_pending: false,
            cycles: 0,
            debt: 0,
            faults: 0,
        }
    }

    /// Address register `i` of the current window.
    #[inline]
    pub(super) fn a(&self, i: u32) -> u32 {
        self.ar[((self.windowbase * 4 + (i & 15)) & 63) as usize]
    }

    /// Write address register `i` of the current window.
    #[inline]
    pub(super) fn set_a(&mut self, i: u32, v: u32) {
        self.ar[((self.windowbase * 4 + (i & 15)) & 63) as usize] = v;
    }

    /// Whether `WindowStart` has the bit for quad `wb + k`.
    #[inline]
    fn ws(&self, k: u32) -> bool {
        self.windowstart >> ((self.windowbase + k) & 15) & 1 != 0
    }

    /// `PS.EXCM`.
    #[inline]
    pub(super) fn excm(&self) -> bool {
        self.ps & ps::EXCM != 0
    }

    /// `PS.INTLEVEL`.
    #[inline]
    pub(super) fn intlevel(&self) -> u32 {
        self.ps & ps::INTLEVEL
    }

    /// `PS.CALLINC`.
    #[inline]
    fn callinc(&self) -> u32 {
        (self.ps >> ps::CALLINC_SHIFT) & 3
    }

    /// `CINTLEVEL` (§4.4.1.4): `max(PS.EXCM * EXCMLEVEL, PS.INTLEVEL)`.
    #[inline]
    pub(super) fn cintlevel(&self, cfg: &Config) -> u32 {
        let excm = if self.excm() {
            u32::from(cfg.interrupts.excm_level)
        } else {
            0
        };
        excm.max(self.intlevel())
    }

    /// The `INTERRUPT` register as software reads it: the latched bits
    /// plus the live level of the level-sensitive pins.
    pub(super) fn interrupt_reg(&self, cfg: &Config, pins: u32) -> u32 {
        (self.interrupt & !cfg.interrupts.level_mask()) | (pins & cfg.interrupts.level_mask())
    }

    /// The 40-bit accumulator, sign-extended.
    #[inline]
    fn acc40(&self) -> i64 {
        ((self.acc << 24) as i64) >> 24
    }

    fn set_acc40(&mut self, v: i64) {
        self.acc = (v as u64) & 0xff_ffff_ffff;
    }
}

/// What a successfully executed instruction does to control flow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Flow {
    /// Fall through to the next instruction — the only case the zero-overhead
    /// loop's `nextPC = LEND` check applies to (§4.3.2.4).
    Next,
    /// A taken transfer, to here.
    Jump(u32),
}

/// One step's worth of execution, borrowing everything it needs.
pub(super) struct Exec<'a> {
    pub(super) st: &'a mut State,
    space: &'a AddressSpace,
    /// This core's guard-free path to the space's plain memory: every fetch,
    /// load and store goes through it, and is the access the space would
    /// have made ([`AccessCache`]).
    cache: &'a mut AccessCache,
    cfg: &'a Config,
    lines: &'a Lines,
    exits: ExitMask,
    exit: Option<Exit>,
    attrs: MemAttrs,
    /// Accesses charged by this step.
    used: u64,
    /// `CCOUNT` when this step began, for the timer comparison.
    cc0: u32,
    /// The address of the instruction being executed.
    pc: u32,
    /// Its length.
    len: u32,
    /// The board's native stand-in, if it installed one.
    native: Option<&'a dyn super::native::Native>,
    /// Where a native call sent the core, once it has.
    native_next: Option<u32>,
}

impl<'a> Exec<'a> {
    /// Borrow a processor for one step.
    pub(super) fn new(
        st: &'a mut State,
        space: &'a AddressSpace,
        cache: &'a mut AccessCache,
        cfg: &'a Config,
        lines: &'a Lines,
        exits: ExitMask,
    ) -> Exec<'a> {
        let attrs = MemAttrs::DEFAULT.with_requester(cfg.requester);
        let pc = st.pc;
        let cc0 = st.ccount;
        Exec {
            st,
            space,
            cache,
            cfg,
            lines,
            exits,
            exit: None,
            attrs,
            used: 0,
            cc0,
            pc,
            len: 3,
            native: None,
            native_next: None,
        }
    }

    /// Consult `native` before taking an illegal-instruction exception.
    pub(super) fn with_native(mut self, native: Option<&'a dyn super::native::Native>) -> Self {
        self.native = native;
        self
    }

    /// This configuration's `PRID`.
    pub(super) fn prid(&self) -> u32 {
        self.cfg.prid
    }

    /// Spend `n` cycles on a native call's behalf.
    pub(super) fn charge_cycles(&mut self, n: u64) {
        self.charge_n(n);
    }

    /// The space and the attributes this core's accesses carry.
    pub(super) fn space_and_attrs(&self) -> (&AddressSpace, MemAttrs) {
        (self.space, self.attrs)
    }

    /// Where a native call continues.
    pub(super) fn set_next_pc(&mut self, to: u32) {
        self.native_next = Some(to);
    }

    /// Whether the configuration's `LSIP`-slot instructions post-increment
    /// (the current Floating-Point Coprocessor Option) rather than
    /// pre-update (the older option's `LSIU`).
    pub(super) fn cfg_fp_post_increment(&self) -> bool {
        self.cfg.options.fp_post_increment
    }

    /// Reset the per-step bookkeeping, so one borrow can run many steps.
    fn begin(&mut self) {
        self.used = 0;
        self.cc0 = self.st.ccount;
        self.pc = self.st.pc;
        self.len = 3;
    }

    /// Take the exit this step produced, if it produced one.
    pub(super) fn take_exit(&mut self) -> Option<Exit> {
        self.exit.take()
    }

    /// Asleep in `WAITI` with nothing that could wake it pending.
    pub(super) fn idle(&mut self) -> bool {
        self.sample_edges();
        self.st.waiting && self.pending_interrupt().is_none()
    }

    /// Spend up to `ticks` cycles asleep, stopping early at the next
    /// `CCOMPARE` match: exactly what stepping one idle cycle at a time
    /// would have done, because nothing else inside the processor moves
    /// while it sleeps. Returns the cycles spent.
    pub(super) fn sleep(&mut self, ticks: u64) -> u64 {
        let skip = self.sleep_room(ticks);
        self.begin();
        self.charge_n(skip);
        self.finish()
    }

    /// How many of `ticks` cycles [`Exec::sleep`] would spend: up to the
    /// next `CCOMPARE` match, and at least one.
    pub(super) fn sleep_room(&self, ticks: u64) -> u64 {
        let mut skip = ticks.max(1);
        for i in 0..usize::from(self.cfg.options.ccompare) {
            let d = self.st.ccompare[i].wrapping_sub(self.st.ccount);
            let d = if d == 0 { 1u64 << 32 } else { u64::from(d) };
            skip = skip.min(d);
        }
        skip
    }

    /// Execute one instruction, or take one interrupt.
    ///
    /// Returns the accesses charged, which is never zero.
    pub(super) fn step(&mut self) -> u64 {
        self.begin();
        self.sample_edges();
        if let Some(level) = self.pending_interrupt() {
            self.charge();
            self.take_interrupt(level);
            return self.finish();
        }
        if self.st.waiting {
            self.charge();
            return self.finish();
        }
        match self.execute() {
            Ok(flow) => {
                let next = match flow {
                    Flow::Jump(to) => to,
                    Flow::Next => self.sequential_next(),
                };
                self.st.pc = next;
            }
            Err(trap) => self.raise(trap),
        }
        self.finish()
    }

    /// The program counter after a fall-through, with the loop-back applied
    /// (§4.3.2.4): `if LCOUNT != 0 and CLOOPENABLE and nextPC = LEND`.
    fn sequential_next(&mut self) -> u32 {
        let next = self.pc.wrapping_add(self.len);
        if self.cfg.options.loops && self.st.lcount != 0 && !self.st.excm() && next == self.st.lend
        {
            self.st.lcount -= 1;
            return self.st.lbeg;
        }
        next
    }

    /// Close the step: advance `CCOUNT`'s comparisons over the cycles it
    /// charged, and report them.
    fn finish(&mut self) -> u64 {
        let n = self.st.ccount.wrapping_sub(self.cc0);
        // A comparator matches when `CCOUNT` *becomes* equal to it (§4.4.6.2):
        // some cycle in `(cc0, cc0 + n]`.
        for i in 0..usize::from(self.cfg.options.ccompare) {
            let d = self.st.ccompare[i].wrapping_sub(self.cc0);
            if d != 0 && d <= n {
                self.st.interrupt |= 1 << self.cfg.interrupts.timer[i];
            }
        }
        self.used.max(1)
    }

    // -----------------------------------------------------------------
    // The clock
    // -----------------------------------------------------------------

    /// Charge one bus access.
    #[inline]
    fn charge(&mut self) {
        self.charge_n(1);
    }

    fn charge_n(&mut self, n: u64) {
        self.used += n;
        self.st.cycles = self.st.cycles.wrapping_add(n);
        self.st.ccount = self.st.ccount.wrapping_add(n as u32);
    }

    // -----------------------------------------------------------------
    // Interrupts and exceptions
    // -----------------------------------------------------------------

    /// Fold rising edges latched by the pins into `INTERRUPT` and the NMI.
    fn sample_edges(&mut self) {
        let edges = self.lines.take_edges();
        if edges == 0 {
            return;
        }
        let ints = &self.cfg.interrupts;
        self.st.interrupt |= edges & ints.edge_mask();
        if edges & ints.nmi_mask() != 0 {
            self.st.nmi_pending = true;
        }
    }

    /// The highest level with an interrupt to take, if any (§4.4.5.4,
    /// `checkInterrupts`): the NMI unconditionally, then each level above
    /// `CINTLEVEL` with a pending, enabled interrupt.
    fn pending_interrupt(&self) -> Option<u32> {
        let ints = &self.cfg.interrupts;
        if self.st.nmi_pending {
            return Some(u32::from(ints.nmi_level));
        }
        let ready = self.st.interrupt_reg(self.cfg, self.lines.pins())
            & self.st.intenable
            & !ints.nmi_mask();
        if ready == 0 {
            return None;
        }
        let cint = self.st.cintlevel(self.cfg);
        let mut best = 0;
        let mut bits = ready;
        while bits != 0 {
            let i = bits.trailing_zeros();
            bits &= bits - 1;
            let level = u32::from(ints.level[i as usize]);
            if level > cint && level > best {
                best = level;
            }
        }
        (best != 0).then_some(best)
    }

    /// `takeinterrupt(level)` (§4.4.5.4), or `Exception(Level1InterruptCause)`
    /// for level 1 (§4.4.4.3). The program counter saved is that of the
    /// instruction not yet executed.
    fn take_interrupt(&mut self, level: u32) {
        self.st.waiting = false;
        self.lines.count(trace_code::INTERRUPT + level);
        if level == u32::from(self.cfg.interrupts.nmi_level) && self.st.nmi_pending {
            self.st.nmi_pending = false;
        }
        if level == 1 {
            self.exception(cause::LEVEL1_INTERRUPT, None);
            return;
        }
        let l = level as usize;
        self.st.epc[l] = self.st.pc;
        self.st.eps[l] = self.st.ps;
        self.st.ps = (self.st.ps & !ps::INTLEVEL) | level | ps::EXCM;
        self.st.pc = self.vector_level(level);
    }

    /// The vector for interrupt level 2..7.
    fn vector_level(&self, level: u32) -> u32 {
        self.st
            .vecbase
            .wrapping_add(self.cfg.vectors.level[(level as usize).min(7)])
    }

    /// `Exception(cause)` (§4.4.1.10).
    fn exception(&mut self, cause: u32, vaddr: Option<u32>) {
        let v = &self.cfg.vectors;
        let offset = if self.st.excm() {
            if self.cfg.options.depc {
                self.st.depc = self.st.pc;
            } else {
                self.st.epc[1] = self.st.pc;
            }
            v.double
        } else {
            self.st.epc[1] = self.st.pc;
            if self.st.ps & ps::UM != 0 {
                v.user
            } else {
                v.kernel
            }
        };
        self.st.exccause = cause;
        if let Some(addr) = vaddr {
            self.st.excvaddr = addr;
        }
        self.st.ps |= ps::EXCM;
        self.st.pc = self.st.vecbase.wrapping_add(offset);
    }

    /// Deliver a trap: as an exit if the consumer armed one, otherwise into
    /// the guest.
    fn raise(&mut self, trap: Trap) {
        if let Trap::General {
            cause: cause::ILLEGAL,
            ..
        } = trap
            && let Some(native) = self.native
            && native.covers(self.pc)
        {
            self.native_next = None;
            let pc = self.pc;
            let outcome = native.call(&mut super::native::NativeCall::new(self, pc));
            if outcome == super::native::Outcome::Done {
                // A handler that set nothing parks the core where it was,
                // which re-runs the call: say where to go instead.
                self.st.pc = self.native_next.take().unwrap_or(pc);
                return;
            }
        }
        if let Some(exit) = self.exit_for(trap) {
            // The faulting instruction is re-executed: the program counter
            // stays on it.
            self.st.pc = self.pc;
            self.exit = Some(exit);
            return;
        }
        // The exception is taken on the faulting instruction.
        self.st.pc = self.pc;
        match trap {
            Trap::General { cause, vaddr } => {
                self.lines.count(cause & 63);
                self.exception(cause, vaddr);
            }
            Trap::Overflow(n) => {
                self.lines.count(trace_code::OVERFLOW + n - 1);
                self.window_overflow(n);
            }
            Trap::Debug(bits) => {
                self.lines.count(trace_code::DEBUG);
                let level = u32::from(self.cfg.interrupts.debug_level);
                let l = level as usize;
                self.st.epc[l] = self.pc;
                self.st.eps[l] = self.st.ps;
                self.st.debugcause = bits;
                self.st.ps = (self.st.ps & !ps::INTLEVEL) | level | ps::EXCM;
                self.st.pc = self.vector_level(level);
            }
        }
    }

    /// Whether `trap` should leave the core rather than vector into the
    /// guest, and as what.
    fn exit_for(&self, trap: Trap) -> Option<Exit> {
        let (reason, access, detail, addr) = match trap {
            Trap::General { cause, vaddr } => {
                let (reason, access) = match cause {
                    cause::SYSCALL => (ExitReason::SYSCALL, ExitAccess::None),
                    cause::ILLEGAL | cause::DIVIDE_BY_ZERO => (ExitReason::FAULT, ExitAccess::None),
                    c if (cause::COPROCESSOR0_DISABLED..cause::COPROCESSOR0_DISABLED + 8)
                        .contains(&c) =>
                    {
                        (ExitReason::FAULT, ExitAccess::None)
                    }
                    cause::INSTR_FETCH_ERROR | cause::INSTR_FETCH_PROHIBITED => {
                        (ExitReason::FAULT, ExitAccess::Execute)
                    }
                    cause::LOAD_PROHIBITED => (ExitReason::FAULT, ExitAccess::Read),
                    cause::STORE_PROHIBITED => (ExitReason::FAULT, ExitAccess::Write),
                    cause::LOAD_STORE_ERROR | cause::LOAD_STORE_ALIGNMENT => {
                        (ExitReason::FAULT, ExitAccess::Read)
                    }
                    _ => return None,
                };
                (reason, access, u64::from(cause), vaddr)
            }
            Trap::Debug(bits) => (
                ExitReason::BREAKPOINT,
                ExitAccess::None,
                u64::from(bits),
                None,
            ),
            Trap::Overflow(_) => return None,
        };
        if !self.exits.contains(reason) {
            return None;
        }
        let exit = Exit::new(reason, u64::from(self.pc), self.len as u8).with_detail(detail);
        Some(match addr {
            Some(a) if access != ExitAccess::None => exit.with_access(u64::from(a), access),
            _ => exit,
        })
    }

    /// The window-overflow exception (`WindowCheck`, §4.7.1.3).
    fn window_overflow(&mut self, n: u32) {
        let st = &mut *self.st;
        st.ps = (st.ps & !(0xf << ps::OWB_SHIFT)) | (st.windowbase << ps::OWB_SHIFT);
        let m = (st.windowbase + n) & 15;
        st.ps |= ps::EXCM;
        st.epc[1] = self.pc;
        let ws = |k: u32| st.windowstart >> ((m + k) & 15) & 1 != 0;
        let v = &self.cfg.vectors;
        let offset = if ws(1) {
            v.overflow[0]
        } else if ws(2) {
            v.overflow[1]
        } else {
            v.overflow[2]
        };
        st.windowbase = m;
        st.pc = st.vecbase.wrapping_add(offset);
    }

    /// `WindowCheck` for the quad `q` an instruction reaches (§4.7.1.3),
    /// returning how far the overflow has to rotate.
    fn window_check(&self, q: u32) -> Option<u32> {
        if q == 0 || self.st.excm() || self.st.ps & ps::WOE == 0 {
            return None;
        }
        if self.st.ws(1) {
            Some(1)
        } else if q >= 2 && self.st.ws(2) {
            Some(2)
        } else if q == 3 && self.st.ws(3) {
            Some(3)
        } else {
            None
        }
    }

    // -----------------------------------------------------------------
    // Memory
    // -----------------------------------------------------------------

    /// The region-protection rights for `addr` (Table 4–104):
    /// `(load, store, fetch)`.
    fn rights(attr: u8) -> (bool, bool, bool) {
        match attr {
            0 | 14 => (true, true, false),
            1 | 2 | 4 | 5 => (true, true, true),
            3 => (false, false, true),
            _ => (false, false, false),
        }
    }

    /// Apply the configured alignment rule to a data address.
    fn align(&self, vaddr: u32, bytes: u32) -> Result<u32, Trap> {
        if vaddr & (bytes - 1) == 0 {
            return Ok(vaddr);
        }
        match self.cfg.options.unaligned {
            Unaligned::Ignore => Ok(vaddr & !(bytes - 1)),
            Unaligned::Exception => Err(Trap::at(cause::LOAD_STORE_ALIGNMENT, vaddr)),
            Unaligned::Hardware => Ok(vaddr),
        }
    }

    /// Whether a data access of `bytes` at `vaddr` breaks the configuration's
    /// word-only window ([`Config::word_only`]).
    fn word_only_refuses(&self, vaddr: u32, bytes: u32) -> bool {
        self.cfg
            .word_only
            .is_some_and(|(lo, hi)| (lo..hi).contains(&vaddr) && (bytes != 4 || vaddr & 3 != 0))
    }

    /// Load `bytes` (1, 2 or 4) from `vaddr`, zero-extended.
    pub(super) fn load(&mut self, vaddr: u32, bytes: u32) -> Result<u32, Trap> {
        if self.cfg.options.region_protection
            && !Self::rights(self.st.dtlb[(vaddr >> 29) as usize]).0
        {
            return Err(Trap::at(cause::LOAD_PROHIBITED, vaddr));
        }
        if self.word_only_refuses(vaddr, bytes) {
            return Err(Trap::at(cause::LOAD_STORE_ERROR, vaddr));
        }
        let addr = self.align(vaddr, bytes)?;
        self.charge();
        let width = Width::from_bytes(u64::from(bytes)).unwrap_or(Width::U32);
        match self
            .cache
            .load(self.space, u64::from(addr), width, self.attrs)
        {
            Ok(v) => Ok(v as u32),
            Err(_) => {
                self.st.faults = self.st.faults.wrapping_add(1);
                Err(Trap::at(cause::LOAD_STORE_ERROR, vaddr))
            }
        }
    }

    /// Store the low `bytes` of `value` at `vaddr`.
    pub(super) fn store(&mut self, vaddr: u32, bytes: u32, value: u32) -> Result<(), Trap> {
        if self.cfg.options.region_protection
            && !Self::rights(self.st.dtlb[(vaddr >> 29) as usize]).1
        {
            return Err(Trap::at(cause::STORE_PROHIBITED, vaddr));
        }
        if self.word_only_refuses(vaddr, bytes) {
            return Err(Trap::at(cause::LOAD_STORE_ERROR, vaddr));
        }
        let addr = self.align(vaddr, bytes)?;
        self.charge();
        let width = Width::from_bytes(u64::from(bytes)).unwrap_or(Width::U32);
        match self.cache.write(
            self.space,
            u64::from(addr),
            width,
            u64::from(value),
            self.attrs,
        ) {
            Ok(()) => Ok(()),
            Err(_) => {
                self.st.faults = self.st.faults.wrapping_add(1);
                Err(Trap::at(cause::LOAD_STORE_ERROR, vaddr))
            }
        }
    }

    /// Fetch the instruction at `pc`: one access, however many bytes.
    ///
    /// Read a byte at a time because an Xtensa instruction has no alignment
    /// at all — a 24-bit instruction may straddle two words and two regions —
    /// and charged once, because an instruction fetch is one transaction on
    /// the instruction bus however the bytes fall.
    ///
    /// Out of plain memory the whole instruction comes from one lookup
    /// ([`AccessCache::fetch_span`]) when it lies inside one region, which
    /// is the same bytes the byte-at-a-time reads below would have found.
    fn fetch(&mut self, pc: u32) -> Result<u32, Trap> {
        if self.cfg.options.region_protection && !Self::rights(self.st.itlb[(pc >> 29) as usize]).2
        {
            return Err(Trap::at(cause::INSTR_FETCH_PROHIBITED, pc));
        }
        self.charge();
        let o = &self.cfg.options;
        let (density, pie) = (o.density, o.pie);
        if let Some(span) = self.cache.fetch_span(self.space, u64::from(pc))
            && let Some(b0) = span.read_u8(0)
        {
            let len = u32::from(isa::length_with(b0, density, pie));
            // Every byte of the instruction, and no byte past it: a span
            // that ends inside the instruction goes the long way below.
            let mut word = u32::from(b0);
            let mut whole = true;
            for i in 1..len {
                match span.read_u8(u64::from(i)) {
                    Some(b) => word |= u32::from(b) << (8 * i),
                    None => {
                        whole = false;
                        break;
                    }
                }
            }
            if whole {
                self.len = len;
                return Ok(word);
            }
        }
        let attrs = self.attrs.with_purpose(AccessPurpose::FETCH);
        let byte = |cache: &mut AccessCache, space: &AddressSpace, at: u32| {
            cache
                .fetch(space, u64::from(at), Width::U8, attrs)
                .map(|v| v as u32)
        };
        let Ok(b0) = byte(self.cache, self.space, pc) else {
            self.st.faults = self.st.faults.wrapping_add(1);
            return Err(Trap::at(cause::INSTR_FETCH_ERROR, pc));
        };
        let o = &self.cfg.options;
        let len = u32::from(isa::length_with(b0 as u8, o.density, o.pie));
        self.len = len;
        let mut word = b0;
        for i in 1..len {
            let at = pc.wrapping_add(i);
            match byte(self.cache, self.space, at) {
                Ok(b) => word |= b << (8 * i),
                Err(_) => {
                    self.st.faults = self.st.faults.wrapping_add(1);
                    return Err(Trap::at(cause::INSTR_FETCH_ERROR, at));
                }
            }
        }
        Ok(word)
    }

    // -----------------------------------------------------------------
    // Decode and dispatch
    // -----------------------------------------------------------------

    /// Fetch, decode, check, execute.
    fn execute(&mut self) -> Result<Flow, Trap> {
        let pc = self.pc;
        let w = self.fetch(pc)?;
        let Some(insn) = isa::decode(w) else {
            return Err(Trap::cause(cause::ILLEGAL));
        };
        if usize::from(insn.len) != self.len as usize || !self.cfg.options.has(insn.req) {
            return Err(Trap::cause(cause::ILLEGAL));
        }
        if let Some(cp) = insn.req.coprocessor()
            && self.st.cpenable & (1 << cp) == 0
        {
            return Err(Trap::cause(cause::COPROCESSOR0_DISABLED + cp));
        }
        if self.cfg.options.windowed
            && let Some(n) = self.window_check(Self::quad(insn, w, self.st.callinc()))
        {
            return Err(Trap::Overflow(n));
        }
        self.dispatch(insn, w)
    }

    /// The highest register quad an instruction names (§4.7.1.3's
    /// arguments to `WindowCheck`). `CALLn` and `CALLXn` check the quad of
    /// the register they write the return address to; `ENTRY` checks
    /// `PS.CALLINC`.
    fn quad(insn: &Insn, w: u32, callinc: u32) -> u32 {
        match insn.op {
            Op::Call4 | Op::Callx4 => return 1,
            Op::Call8 | Op::Callx8 => return 2,
            Op::Call12 | Op::Callx12 => return 3,
            Op::Entry => return callinc,
            _ => {}
        }
        if insn.fmt == isa::Fmt::Pie {
            return super::pie::ar_quad(insn.op, w);
        }
        let f = insn.fmt.ar_fields();
        let mut q = 0;
        if f & isa::ar::R != 0 {
            q = q.max(isa::r(w) >> 2);
        }
        if f & isa::ar::S != 0 {
            q = q.max(isa::s(w) >> 2);
        }
        if f & isa::ar::T != 0 {
            q = q.max(isa::t(w) >> 2);
        }
        q
    }

    #[allow(clippy::too_many_lines)]
    fn dispatch(&mut self, insn: &Insn, w: u32) -> Result<Flow, Trap> {
        let (r, s, t) = (isa::r(w), isa::s(w), isa::t(w));
        let pc = self.pc;
        if insn.fmt == isa::Fmt::Pie {
            self.pie_op(insn.op, w)?;
            return Ok(Flow::Next);
        }
        match insn.op {
            // -- control -------------------------------------------------
            Op::Ill | Op::IllN => return Err(Trap::cause(cause::ILLEGAL)),
            Op::Ret | Op::RetN => return Ok(Flow::Jump(self.st.a(0))),
            Op::Retw | Op::RetwN => return self.retw(),
            Op::Jx => return Ok(Flow::Jump(self.st.a(s))),
            Op::Callx0 => {
                let to = self.st.a(s);
                self.st.set_a(0, pc.wrapping_add(3));
                return Ok(Flow::Jump(to));
            }
            Op::Callx4 | Op::Callx8 | Op::Callx12 => {
                let n = match insn.op {
                    Op::Callx4 => 1,
                    Op::Callx8 => 2,
                    _ => 3,
                };
                let to = self.st.a(s);
                self.windowed_call(n, pc.wrapping_add(3));
                return Ok(Flow::Jump(to));
            }
            Op::Call0 => {
                self.st.set_a(0, pc.wrapping_add(3));
                return Ok(Flow::Jump(isa::call_target(pc, w)));
            }
            Op::Call4 | Op::Call8 | Op::Call12 => {
                let n = match insn.op {
                    Op::Call4 => 1,
                    Op::Call8 => 2,
                    _ => 3,
                };
                self.windowed_call(n, pc.wrapping_add(3));
                return Ok(Flow::Jump(isa::call_target(pc, w)));
            }
            Op::J => return Ok(Flow::Jump(isa::jump_target(pc, w))),
            Op::Entry => {
                // §6, ENTRY: undefined (and here illegal) unless `as` is
                // a0..a3, `PS.WOE` is set and `PS.EXCM` is clear.
                if s > 3 || self.st.ps & ps::WOE == 0 || self.st.excm() {
                    return Err(Trap::cause(cause::ILLEGAL));
                }
                let callinc = self.st.callinc();
                let frame = ((w >> 12) & 0xfff) << 3;
                let v = self.st.a(s).wrapping_sub(frame);
                // The write lands in the *new* window: AR[CALLINC || s].
                self.st.set_a((callinc << 2) | s, v);
                self.st.windowbase = (self.st.windowbase + callinc) & 15;
                self.st.windowstart |= 1 << self.st.windowbase;
            }
            Op::Movsp => {
                let wb = self.st.windowbase;
                let below = (1..=3).any(|k| self.st.windowstart >> ((wb + 16 - k) & 15) & 1 != 0);
                if !below {
                    return Err(Trap::cause(cause::ALLOCA));
                }
                let v = self.st.a(s);
                self.st.set_a(t, v);
            }
            Op::Rotw => {
                self.st.windowbase = self.st.windowbase.wrapping_add(isa::sext(t, 4)) & 15;
            }
            Op::Rfe => {
                self.st.ps &= !ps::EXCM;
                return Ok(Flow::Jump(self.st.epc[1]));
            }
            Op::Rfde => {
                let to = if self.cfg.options.depc {
                    self.st.depc
                } else {
                    self.st.epc[1]
                };
                return Ok(Flow::Jump(to));
            }
            Op::Rfwo | Op::Rfwu => {
                self.st.ps &= !ps::EXCM;
                let wb = self.st.windowbase;
                if insn.op == Op::Rfwo {
                    self.st.windowstart &= !(1 << wb);
                } else {
                    self.st.windowstart |= 1 << wb;
                }
                self.st.windowbase = (self.st.ps >> ps::OWB_SHIFT) & 15;
                return Ok(Flow::Jump(self.st.epc[1]));
            }
            Op::Rfi => {
                let level = s as usize;
                if !(2..=usize::from(self.cfg.interrupts.nmi_level)).contains(&level) {
                    return Err(Trap::cause(cause::ILLEGAL));
                }
                self.st.ps = self.st.eps[level] & ps::WRITABLE;
                return Ok(Flow::Jump(self.st.epc[level]));
            }
            Op::Break | Op::BreakN => {
                // §6, BREAK: taken only while `PS.INTLEVEL < DEBUGLEVEL`;
                // otherwise a no-op.
                if self.st.intlevel() < u32::from(self.cfg.interrupts.debug_level) {
                    let bits = if insn.op == Op::Break {
                        debugcause::BREAK
                    } else {
                        debugcause::BREAKN
                    };
                    return Err(Trap::Debug(bits));
                }
            }
            Op::Syscall => return Err(Trap::cause(cause::SYSCALL)),
            Op::Rsil => {
                let old = self.st.ps;
                self.st.set_a(t, old);
                self.st.ps = (old & !ps::INTLEVEL) | s;
            }
            Op::Waiti => {
                self.st.ps = (self.st.ps & !ps::INTLEVEL) | s;
                self.st.waiting = true;
            }
            Op::Isync
            | Op::Rsync
            | Op::Esync
            | Op::Dsync
            | Op::Excw
            | Op::Memw
            | Op::Extw
            | Op::Nop
            | Op::NopN => {}

            // -- booleans ------------------------------------------------
            Op::Any4 | Op::All4 | Op::Any8 | Op::All8 => {
                let (width, all) = match insn.op {
                    Op::Any4 => (4, false),
                    Op::All4 => (4, true),
                    Op::Any8 => (8, false),
                    _ => (8, true),
                };
                let mask = (1u32 << width) - 1;
                let field = (self.st.br >> (s & !(width - 1))) & mask;
                let v = if all { field == mask } else { field != 0 };
                self.set_b(t, v);
            }
            Op::Andb | Op::Andbc | Op::Orb | Op::Orbc | Op::Xorb => {
                let (x, y) = (self.b(s), self.b(t));
                let v = match insn.op {
                    Op::Andb => x & y,
                    Op::Andbc => x & !y,
                    Op::Orb => x | y,
                    Op::Orbc => x | !y,
                    _ => x ^ y,
                };
                self.set_b(r, v);
            }
            Op::Movf | Op::Movt => {
                if self.b(t) == (insn.op == Op::Movt) {
                    let v = self.st.a(s);
                    self.st.set_a(r, v);
                }
            }
            Op::Bf | Op::Bt => {
                if self.b(s) == (insn.op == Op::Bt) {
                    return Ok(Flow::Jump(isa::bri8_target(pc, w)));
                }
            }

            // -- ALU -----------------------------------------------------
            Op::And
            | Op::Or
            | Op::Xor
            | Op::Add
            | Op::Addx2
            | Op::Addx4
            | Op::Addx8
            | Op::Sub
            | Op::Subx2
            | Op::Subx4
            | Op::Subx8
            | Op::AddN => {
                let (x, y) = (self.st.a(s), self.st.a(t));
                let v = match insn.op {
                    Op::And => x & y,
                    Op::Or => x | y,
                    Op::Xor => x ^ y,
                    Op::Add | Op::AddN => x.wrapping_add(y),
                    Op::Addx2 => (x << 1).wrapping_add(y),
                    Op::Addx4 => (x << 2).wrapping_add(y),
                    Op::Addx8 => (x << 3).wrapping_add(y),
                    Op::Sub => x.wrapping_sub(y),
                    Op::Subx2 => (x << 1).wrapping_sub(y),
                    Op::Subx4 => (x << 2).wrapping_sub(y),
                    _ => (x << 3).wrapping_sub(y),
                };
                self.st.set_a(r, v);
            }
            Op::Neg => {
                let v = self.st.a(t).wrapping_neg();
                self.st.set_a(r, v);
            }
            Op::Abs => {
                let v = (self.st.a(t) as i32).wrapping_abs() as u32;
                self.st.set_a(r, v);
            }
            Op::Addi => {
                let v = self.st.a(s).wrapping_add(isa::sext(isa::imm8(w), 8));
                self.st.set_a(t, v);
            }
            Op::Addmi => {
                let v = self.st.a(s).wrapping_add(isa::sext(isa::imm8(w), 8) << 8);
                self.st.set_a(t, v);
            }
            Op::AddiN => {
                let v = self.st.a(s).wrapping_add(isa::addi_n_imm(w));
                self.st.set_a(r, v);
            }
            Op::Movi => self.st.set_a(t, isa::movi_imm(w)),
            Op::MoviN => self.st.set_a(s, isa::movi_n_imm(w)),
            Op::MovN => {
                let v = self.st.a(s);
                self.st.set_a(t, v);
            }
            Op::Moveqz | Op::Movnez | Op::Movltz | Op::Movgez => {
                let test = self.st.a(t) as i32;
                let take = match insn.op {
                    Op::Moveqz => test == 0,
                    Op::Movnez => test != 0,
                    Op::Movltz => test < 0,
                    _ => test >= 0,
                };
                if take {
                    let v = self.st.a(s);
                    self.st.set_a(r, v);
                }
            }
            Op::Salt | Op::Saltu => {
                let (x, y) = (self.st.a(s), self.st.a(t));
                let less = if insn.op == Op::Salt {
                    (x as i32) < (y as i32)
                } else {
                    x < y
                };
                self.st.set_a(r, u32::from(less));
            }
            Op::Min | Op::Max | Op::Minu | Op::Maxu => {
                let (x, y) = (self.st.a(s), self.st.a(t));
                let v = match insn.op {
                    Op::Min => (x as i32).min(y as i32) as u32,
                    Op::Max => (x as i32).max(y as i32) as u32,
                    Op::Minu => x.min(y),
                    _ => x.max(y),
                };
                self.st.set_a(r, v);
            }
            Op::Sext => {
                let bits = t + 8;
                let v = isa::sext(self.st.a(s), bits);
                self.st.set_a(r, v);
            }
            Op::Clamps => {
                let x = self.st.a(s) as i32;
                let hi = (1i32 << (t + 7)) - 1;
                let lo = -(1i32 << (t + 7));
                self.st.set_a(r, x.clamp(lo, hi) as u32);
            }
            Op::Nsa => {
                let x = self.st.a(s);
                let x = if (x as i32) < 0 { !x } else { x };
                let v = if x == 0 { 31 } else { x.leading_zeros() - 1 };
                self.st.set_a(t, v);
            }
            Op::Nsau => {
                let v = self.st.a(s).leading_zeros();
                self.st.set_a(t, v);
            }
            Op::Extui => {
                let bits = isa::extui_bits(w);
                let v = (self.st.a(t) >> isa::extui_shift(w)) & ((1u32 << bits) - 1);
                self.st.set_a(r, v);
            }

            // -- shifts --------------------------------------------------
            Op::Slli => {
                let v = self.st.a(s).checked_shl(isa::slli_amount(w)).unwrap_or(0);
                self.st.set_a(r, v);
            }
            Op::Srai => {
                let v = ((self.st.a(t) as i32) >> isa::srai_amount(w)) as u32;
                self.st.set_a(r, v);
            }
            Op::Srli => {
                let v = self.st.a(t) >> s;
                self.st.set_a(r, v);
            }
            Op::Src => {
                let wide = (u64::from(self.st.a(s)) << 32) | u64::from(self.st.a(t));
                self.st.set_a(r, (wide >> (self.st.sar & 63)) as u32);
            }
            Op::Srl => {
                let v = (u64::from(self.st.a(t)) >> (self.st.sar & 63)) as u32;
                self.st.set_a(r, v);
            }
            Op::Sll => {
                let v = ((u64::from(self.st.a(s)) << 32) >> (self.st.sar & 63)) as u32;
                self.st.set_a(r, v);
            }
            Op::Sra => {
                let v = (i64::from(self.st.a(t) as i32) >> (self.st.sar & 63)) as u32;
                self.st.set_a(r, v);
            }
            Op::Ssr => self.st.sar = self.st.a(s) & 31,
            Op::Ssl => self.st.sar = 32 - (self.st.a(s) & 31),
            Op::Ssa8l => self.st.sar = (self.st.a(s) & 3) << 3,
            Op::Ssa8b => self.st.sar = 32 - ((self.st.a(s) & 3) << 3),
            Op::Ssai => self.st.sar = isa::ssai_amount(w),

            // -- multiply and divide -------------------------------------
            Op::Mul16u => {
                let v = (self.st.a(s) & 0xffff) * (self.st.a(t) & 0xffff);
                self.st.set_a(r, v);
            }
            Op::Mul16s => {
                let v = i32::from(self.st.a(s) as i16) * i32::from(self.st.a(t) as i16);
                self.st.set_a(r, v as u32);
            }
            Op::Mull => {
                let v = self.st.a(s).wrapping_mul(self.st.a(t));
                self.st.set_a(r, v);
            }
            Op::Muluh => {
                let v = (u64::from(self.st.a(s)) * u64::from(self.st.a(t))) >> 32;
                self.st.set_a(r, v as u32);
            }
            Op::Mulsh => {
                let v = (i64::from(self.st.a(s) as i32) * i64::from(self.st.a(t) as i32)) >> 32;
                self.st.set_a(r, v as u32);
            }
            Op::Quou | Op::Quos | Op::Remu | Op::Rems => {
                let (x, y) = (self.st.a(s), self.st.a(t));
                if y == 0 {
                    return Err(Trap::cause(cause::DIVIDE_BY_ZERO));
                }
                // The signed overflow case, `0x80000000 / -1`, is defined by
                // the operation's 32-bit result: the quotient wraps to
                // 0x80000000 and the remainder is 0.
                let v = match insn.op {
                    Op::Quou => x / y,
                    Op::Quos => (x as i32).wrapping_div(y as i32) as u32,
                    Op::Remu => x % y,
                    _ => (x as i32).wrapping_rem(y as i32) as u32,
                };
                self.st.set_a(r, v);
            }

            // -- special and user registers ------------------------------
            Op::Rsr => {
                let v = self
                    .read_sr(isa::sr(w))
                    .ok_or(Trap::cause(cause::ILLEGAL))?;
                self.st.set_a(t, v);
            }
            Op::Wsr => {
                let v = self.st.a(t);
                if !self.write_sr(isa::sr(w), v) {
                    return Err(Trap::cause(cause::ILLEGAL));
                }
            }
            Op::Xsr => {
                let n = isa::sr(w);
                if !Self::xsr_legal(n) {
                    return Err(Trap::cause(cause::ILLEGAL));
                }
                let old = self.read_sr(n).ok_or(Trap::cause(cause::ILLEGAL))?;
                let new = self.st.a(t);
                if !self.write_sr(n, new) {
                    return Err(Trap::cause(cause::ILLEGAL));
                }
                self.st.set_a(t, old);
            }
            Op::Rur => {
                let v = self.read_ur(isa::ur_read(w))?;
                self.st.set_a(r, v);
            }
            Op::Wur => {
                let v = self.st.a(t);
                self.write_ur(isa::sr(w), v)?;
            }
            // Nothing is behind the external register bus: a read is zero,
            // a write is dropped ([`super::Options::extern_regs`]).
            Op::Rer => {
                self.charge();
                self.st.set_a(t, 0);
            }
            Op::Wer => self.charge(),

            // -- region protection ---------------------------------------
            Op::Witlb | Op::Wdtlb => {
                let idx = (self.st.a(s) >> 29) as usize;
                let attr = (self.st.a(t) & 0xf) as u8;
                if insn.op == Op::Witlb {
                    self.st.itlb[idx] = attr;
                } else {
                    self.st.dtlb[idx] = attr;
                }
            }
            Op::Ritlb0 | Op::Rdtlb0 => self.st.set_a(t, 0),
            Op::Ritlb1 | Op::Rdtlb1 => {
                let vpn = self.st.a(s) & 0xe000_0000;
                let idx = (vpn >> 29) as usize;
                let attr = if insn.op == Op::Ritlb1 {
                    self.st.itlb[idx]
                } else {
                    self.st.dtlb[idx]
                };
                self.st.set_a(t, vpn | u32::from(attr));
            }
            Op::Pitlb | Op::Pdtlb => {
                let v = (self.st.a(s) & 0xe000_0000) | 1;
                self.st.set_a(t, v);
            }
            Op::Iitlb | Op::Idtlb => {}

            // -- loads and stores ----------------------------------------
            Op::L32r => {
                let v = self.load(isa::l32r_addr(pc, w), 4)?;
                self.st.set_a(t, v);
            }
            Op::L8ui | Op::L16ui | Op::L16si | Op::L32i | Op::L32ai => {
                let (bytes, scale) = match insn.op {
                    Op::L8ui => (1, 0),
                    Op::L16ui | Op::L16si => (2, 1),
                    _ => (4, 2),
                };
                let addr = self.st.a(s).wrapping_add(isa::imm8(w) << scale);
                let mut v = self.load(addr, bytes)?;
                if insn.op == Op::L16si {
                    v = isa::sext(v, 16);
                }
                self.st.set_a(t, v);
            }
            Op::S8i | Op::S16i | Op::S32i | Op::S32ri => {
                let (bytes, scale) = match insn.op {
                    Op::S8i => (1, 0),
                    Op::S16i => (2, 1),
                    _ => (4, 2),
                };
                let addr = self.st.a(s).wrapping_add(isa::imm8(w) << scale);
                let v = self.st.a(t);
                self.store(addr, bytes, v)?;
            }
            Op::L32iN => {
                let addr = self.st.a(s).wrapping_add(r << 2);
                let v = self.load(addr, 4)?;
                self.st.set_a(t, v);
            }
            Op::S32iN => {
                let addr = self.st.a(s).wrapping_add(r << 2);
                let v = self.st.a(t);
                self.store(addr, 4, v)?;
            }
            Op::L32e => {
                let addr = self.st.a(s).wrapping_add(isa::e32_offset(w));
                let v = self.load(addr, 4)?;
                self.st.set_a(t, v);
            }
            Op::S32e => {
                let addr = self.st.a(s).wrapping_add(isa::e32_offset(w));
                let v = self.st.a(t);
                self.store(addr, 4, v)?;
            }
            Op::S32c1i => {
                let addr = self.st.a(s).wrapping_add(isa::imm8(w) << 2);
                let new = self.st.a(t);
                // §4.3.13: the read and the conditional write are one
                // indivisible transaction against every other master, which
                // is what the bus lock is for (`cpu::riscv`'s AMOs use the
                // same guard and explain it at length).
                let space: &'a AddressSpace = self.space;
                let _bus = space.bus_lock().acquire();
                let old = self.load(addr, 4)?;
                if old == self.st.scompare1 {
                    self.store(addr, 4, new)?;
                }
                self.st.set_a(t, old);
            }

            // -- branches ------------------------------------------------
            Op::Beqz | Op::Bnez | Op::Bltz | Op::Bgez => {
                let x = self.st.a(s) as i32;
                let take = match insn.op {
                    Op::Beqz => x == 0,
                    Op::Bnez => x != 0,
                    Op::Bltz => x < 0,
                    _ => x >= 0,
                };
                if take {
                    return Ok(Flow::Jump(isa::bri12_target(pc, w)));
                }
            }
            Op::BeqzN | Op::BnezN => {
                let zero = self.st.a(s) == 0;
                if zero == (insn.op == Op::BeqzN) {
                    return Ok(Flow::Jump(isa::narrow_branch_target(pc, w)));
                }
            }
            Op::Beqi | Op::Bnei | Op::Blti | Op::Bgei => {
                let x = self.st.a(s) as i32;
                let c = isa::B4CONST[r as usize] as i32;
                let take = match insn.op {
                    Op::Beqi => x == c,
                    Op::Bnei => x != c,
                    Op::Blti => x < c,
                    _ => x >= c,
                };
                if take {
                    return Ok(Flow::Jump(isa::bri8_target(pc, w)));
                }
            }
            Op::Bltui | Op::Bgeui => {
                let x = self.st.a(s);
                let c = isa::B4CONSTU[r as usize];
                if (x < c) == (insn.op == Op::Bltui) {
                    return Ok(Flow::Jump(isa::bri8_target(pc, w)));
                }
            }
            Op::Bnone
            | Op::Beq
            | Op::Blt
            | Op::Bltu
            | Op::Ball
            | Op::Bbc
            | Op::Bany
            | Op::Bne
            | Op::Bge
            | Op::Bgeu
            | Op::Bnall
            | Op::Bbs => {
                let (x, y) = (self.st.a(s), self.st.a(t));
                let take = match insn.op {
                    Op::Bnone => x & y == 0,
                    Op::Beq => x == y,
                    Op::Blt => (x as i32) < (y as i32),
                    Op::Bltu => x < y,
                    Op::Ball => !x & y == 0,
                    Op::Bbc => x >> (y & 31) & 1 == 0,
                    Op::Bany => x & y != 0,
                    Op::Bne => x != y,
                    Op::Bge => (x as i32) >= (y as i32),
                    Op::Bgeu => x >= y,
                    Op::Bnall => !x & y != 0,
                    _ => x >> (y & 31) & 1 != 0,
                };
                if take {
                    return Ok(Flow::Jump(isa::bri8_target(pc, w)));
                }
            }
            Op::Bbci | Op::Bbsi => {
                let set = self.st.a(s) >> isa::bbi_bit(w) & 1 != 0;
                if set == (insn.op == Op::Bbsi) {
                    return Ok(Flow::Jump(isa::bri8_target(pc, w)));
                }
            }

            // -- zero-overhead loops (§6, LOOP) --------------------------
            Op::Loop | Op::Loopnez | Op::Loopgtz => {
                let count = self.st.a(s);
                let end = isa::loop_end(pc, w);
                self.st.lcount = count.wrapping_sub(1);
                self.st.lbeg = pc.wrapping_add(3);
                self.st.lend = end;
                let skip = match insn.op {
                    Op::Loopnez => count == 0,
                    Op::Loopgtz => (count as i32) <= 0,
                    _ => false,
                };
                if skip {
                    return Ok(Flow::Jump(end));
                }
            }

            // -- MAC16 ---------------------------------------------------
            Op::MulDd
            | Op::MulaDd
            | Op::MulsDd
            | Op::MulAd
            | Op::MulaAd
            | Op::MulsAd
            | Op::MulDa
            | Op::MulaDa
            | Op::MulsDa
            | Op::UmulAa
            | Op::MulAa
            | Op::MulaAa
            | Op::MulsAa => {
                self.mac16(insn.op, w);
            }
            Op::MulaDdLdinc
            | Op::MulaDdLddec
            | Op::MulaDaLdinc
            | Op::MulaDaLddec
            | Op::Ldinc
            | Op::Lddec => {
                let inc = matches!(insn.op, Op::MulaDdLdinc | Op::MulaDaLdinc | Op::Ldinc);
                let base = self.st.a(s);
                let addr = if inc {
                    base.wrapping_add(4)
                } else {
                    base.wrapping_sub(4)
                };
                let v = self.load(addr, 4)?;
                if !matches!(insn.op, Op::Ldinc | Op::Lddec) {
                    // The multiply reads the MAC16 register *before* the
                    // load lands in it (§6: the operands are read, then
                    // `ACC`, `AR[s]` and `MR[w]` are written together).
                    self.mac16(insn.op, w);
                }
                self.st.set_a(s, addr);
                self.st.m[(r & 3) as usize] = v;
            }

            // -- the floating-point coprocessor --------------------------
            _ => return fpu::execute(self, insn, w),
        }
        Ok(Flow::Next)
    }

    /// The register-window half of `CALLn` and `CALLXn` (§4.7.1.4): the
    /// return address carries the window increment in its top two bits.
    fn windowed_call(&mut self, n: u32, ret: u32) {
        self.st.set_a(n << 2, (n << 30) | (ret & 0x3fff_ffff));
        self.st.ps = (self.st.ps & !(3 << ps::CALLINC_SHIFT)) | (n << ps::CALLINC_SHIFT);
    }

    /// `RETW` (§4.7.1.4).
    fn retw(&mut self) -> Result<Flow, Trap> {
        let ra = self.st.a(0);
        let n = ra >> 30;
        let to = (self.pc & 0xc000_0000) | (ra & 0x3fff_ffff);
        let owb = self.st.windowbase;
        let m = if self.st.windowstart >> ((owb + 15) & 15) & 1 != 0 {
            1
        } else if self.st.windowstart >> ((owb + 14) & 15) & 1 != 0 {
            2
        } else if self.st.windowstart >> ((owb + 13) & 15) & 1 != 0 {
            3
        } else {
            0
        };
        // "Undefined operation; may raise illegal instruction": this core
        // raises it, because silently returning somewhere is worse.
        if n == 0 || (m != 0 && m != n) || self.st.ps & ps::WOE == 0 || self.st.excm() {
            return Err(Trap::cause(cause::ILLEGAL));
        }
        self.st.windowbase = (owb + 16 - n) & 15;
        if self.st.windowstart >> self.st.windowbase & 1 != 0 {
            self.st.windowstart &= !(1 << owb);
            return Ok(Flow::Jump(to));
        }
        // The underflow exception: `WindowBase` stays where the return put
        // it, and `RFWU` restores `PS.OWB` after the handler refills it.
        self.lines.count(trace_code::UNDERFLOW + n - 1);
        self.st.ps |= ps::EXCM;
        self.st.epc[1] = self.pc;
        self.st.ps = (self.st.ps & !(0xf << ps::OWB_SHIFT)) | (owb << ps::OWB_SHIFT);
        let offset = self.cfg.vectors.underflow[(n - 1) as usize];
        Ok(Flow::Jump(self.st.vecbase.wrapping_add(offset)))
    }

    /// The MAC16 multiplies (§6, `MUL.*`/`MULA.*`/`MULS.*`/`UMUL.AA.*`).
    fn mac16(&mut self, op: Op, w: u32) {
        let (r, s, t) = (isa::r(w), isa::s(w), isa::t(w));
        // Which registers: `x` is bit 14 (`r[2]`) naming m0/m1, `y` is bit 6
        // (`t[2]`) naming m2/m3.
        let mx = self.st.m[((r >> 2) & 1) as usize];
        let my = self.st.m[2 + ((t >> 2) & 1) as usize];
        let (first, second) = match op {
            Op::MulDd | Op::MulaDd | Op::MulsDd | Op::MulaDdLdinc | Op::MulaDdLddec => (mx, my),
            Op::MulAd | Op::MulaAd | Op::MulsAd => (self.st.a(s), my),
            Op::MulDa | Op::MulaDa | Op::MulsDa | Op::MulaDaLdinc | Op::MulaDaLddec => {
                (mx, self.st.a(t))
            }
            _ => (self.st.a(s), self.st.a(t)),
        };
        let (h0, h1) = isa::mac_halves(w);
        let half = |v: u32, high: bool| if high { v >> 16 } else { v & 0xffff };
        let (m1, m2) = (half(first, h0), half(second, h1));
        let product = if op == Op::UmulAa {
            i64::from(m1 * m2)
        } else {
            i64::from(i32::from(m1 as i16) * i32::from(m2 as i16))
        };
        let acc = self.st.acc40();
        let v = match op {
            Op::MulaDd
            | Op::MulaAd
            | Op::MulaDa
            | Op::MulaAa
            | Op::MulaDdLdinc
            | Op::MulaDdLddec
            | Op::MulaDaLdinc
            | Op::MulaDaLddec => acc.wrapping_add(product),
            Op::MulsDd | Op::MulsAd | Op::MulsDa | Op::MulsAa => acc.wrapping_sub(product),
            _ => product,
        };
        self.st.set_acc40(v);
    }

    /// Boolean register `i`.
    #[inline]
    pub(super) fn b(&self, i: u32) -> bool {
        self.st.br >> (i & 15) & 1 != 0
    }

    /// Write Boolean register `i`.
    #[inline]
    pub(super) fn set_b(&mut self, i: u32, v: bool) {
        let bit = 1 << (i & 15);
        if v {
            self.st.br |= bit;
        } else {
            self.st.br &= !bit;
        }
    }

    // -----------------------------------------------------------------
    // Special registers (Table 5–128)
    // -----------------------------------------------------------------

    /// Whether `XSR` is legal on special register `n` — the "XSR Legal?"
    /// column of chapter 5's tables. `INTERRUPT`/`INTSET`, `INTCLEAR`,
    /// `PRID` and `DEBUGCAUSE` are read-only or write-only.
    const fn xsr_legal(n: u32) -> bool {
        !matches!(n, 226 | 227 | 233 | 235)
    }

    /// `RSR`: the value, or `None` for a register this configuration does
    /// not have or that cannot be read.
    pub(super) fn read_sr(&self, n: u32) -> Option<u32> {
        let o = &self.cfg.options;
        let st = &*self.st;
        Some(match n {
            0 if o.loops => st.lbeg,
            1 if o.loops => st.lend,
            2 if o.loops => st.lcount,
            3 => st.sar,
            4 if o.booleans => st.br,
            12 if o.s32c1i => st.scompare1,
            16 if o.mac16 => st.acc as u32,
            17 if o.mac16 => (st.acc40() >> 32) as u32,
            32..=35 if o.mac16 => st.m[(n - 32) as usize],
            72 if o.windowed => st.windowbase,
            73 if o.windowed => st.windowstart,
            96 if o.debug => st.ibreakenable,
            97 if o.memctl => st.memctl,
            104 if o.debug => st.ddr,
            128 | 129 if o.debug => st.ibreaka[(n - 128) as usize],
            144 | 145 if o.debug => st.dbreaka[(n - 144) as usize],
            160 | 161 if o.debug => st.dbreakc[(n - 160) as usize],
            177..=183 if n - 176 <= u32::from(self.cfg.interrupts.nmi_level) => {
                st.epc[(n - 176) as usize]
            }
            192 if o.depc => st.depc,
            194..=199 if n - 192 <= u32::from(self.cfg.interrupts.nmi_level) => {
                st.eps[(n - 192) as usize]
            }
            209..=215 if n - 208 <= u32::from(self.cfg.interrupts.nmi_level) => {
                st.excsave[(n - 208) as usize]
            }
            224 if o.coprocessors != 0 => st.cpenable,
            226 => st.interrupt_reg(self.cfg, self.lines.pins()),
            228 => st.intenable,
            230 => st.ps,
            231 => st.vecbase,
            232 => st.exccause,
            233 if o.debug => st.debugcause,
            234 => st.ccount,
            235 => self.cfg.prid,
            236 if o.debug => st.icount,
            237 if o.debug => st.icountlevel,
            238 => st.excvaddr,
            240..=242 if n - 240 < u32::from(o.ccompare) => st.ccompare[(n - 240) as usize],
            244..=247 if n - 244 < u32::from(o.misc) => st.misc[(n - 244) as usize],
            _ => return None,
        })
    }

    /// `WSR`: `false` for a register this configuration does not have or
    /// that cannot be written.
    pub(super) fn write_sr(&mut self, n: u32, v: u32) -> bool {
        let o = self.cfg.options;
        let ints = self.cfg.interrupts;
        let nmi = u32::from(ints.nmi_level);
        let st = &mut *self.st;
        match n {
            0 if o.loops => st.lbeg = v,
            1 if o.loops => st.lend = v,
            2 if o.loops => st.lcount = v,
            3 => st.sar = v & 63,
            4 if o.booleans => st.br = v & 0xffff,
            12 if o.s32c1i => st.scompare1 = v,
            16 if o.mac16 => st.acc = (st.acc & !0xffff_ffff) | u64::from(v),
            17 if o.mac16 => st.acc = (st.acc & 0xffff_ffff) | (u64::from(v & 0xff) << 32),
            32..=35 if o.mac16 => st.m[(n - 32) as usize] = v,
            72 if o.windowed => st.windowbase = v & 15,
            73 if o.windowed => st.windowstart = v & 0xffff,
            96 if o.debug => st.ibreakenable = v & 3,
            97 if o.memctl => st.memctl = v,
            104 if o.debug => st.ddr = v,
            128 | 129 if o.debug => st.ibreaka[(n - 128) as usize] = v,
            144 | 145 if o.debug => st.dbreaka[(n - 144) as usize] = v,
            160 | 161 if o.debug => st.dbreakc[(n - 160) as usize] = v,
            177..=183 if n - 176 <= nmi => st.epc[(n - 176) as usize] = v,
            192 if o.depc => st.depc = v,
            194..=199 if n - 192 <= nmi => st.eps[(n - 192) as usize] = v & ps::WRITABLE,
            209..=215 if n - 208 <= nmi => st.excsave[(n - 208) as usize] = v,
            224 if o.coprocessors != 0 => st.cpenable = v & 0xff,
            // INTSET sets software interrupts and nothing else (Table 4–73).
            226 => st.interrupt |= v & ints.software_mask(),
            // INTCLEAR clears software and edge-triggered requests; a timer
            // is cleared by writing its comparator, a level by its device.
            227 => st.interrupt &= !(v & (ints.software_mask() | ints.edge_mask())),
            228 => st.intenable = v,
            230 => st.ps = v & ps::WRITABLE,
            231 => st.vecbase = v,
            232 => st.exccause = v & 63,
            234 => {
                st.ccount = v;
                // A write is not a match: count the rest of this step from
                // the written value.
                self.cc0 = v;
            }
            236 if o.debug => st.icount = v,
            237 if o.debug => st.icountlevel = v & 15,
            238 => st.excvaddr = v,
            240..=242 if n - 240 < u32::from(o.ccompare) => {
                let i = (n - 240) as usize;
                st.ccompare[i] = v;
                st.interrupt &= !(1 << ints.timer[i]);
            }
            244..=247 if n - 244 < u32::from(o.misc) => st.misc[(n - 244) as usize] = v,
            _ => return false,
        }
        true
    }

    /// `RUR`.
    fn read_ur(&self, n: u32) -> Result<u32, Trap> {
        let o = &self.cfg.options;
        if o.pie && n <= 18 {
            if self.st.cpenable & (1 << 3) == 0 {
                return Err(Trap::cause(cause::COPROCESSOR0_DISABLED + 3));
            }
            return self.st.pie.ur(n).ok_or(Trap::cause(cause::ILLEGAL));
        }
        match n {
            231 if o.threadptr => Ok(self.st.threadptr),
            232..=236 if o.fp => {
                if n >= 234 && !o.dfp_regs {
                    return Err(Trap::cause(cause::ILLEGAL));
                }
                // FCR and FSR are coprocessor 0's; F64R_LO/HI and F64S are
                // not: the ESP32's TIE description lists them with the
                // non-coprocessor state (`XCHAL_NCP_SA_LIST` in its
                // `tie.h`), which ESP-IDF saves and restores on every
                // context switch with CPENABLE clear.
                if n < 234 && self.st.cpenable & 1 == 0 {
                    return Err(Trap::cause(cause::COPROCESSOR0_DISABLED));
                }
                Ok(match n {
                    232 => self.st.fcr,
                    233 => self.st.fsr,
                    _ => self.st.f64[(n - 234) as usize],
                })
            }
            _ => Err(Trap::cause(cause::ILLEGAL)),
        }
    }

    // -----------------------------------------------------------------
    // The ESP32-S3's PIE (pie/mod.rs; TRM v1.8 §1.8)
    // -----------------------------------------------------------------

    /// Load `words` little-endian words from `addr`, aligned down to their
    /// combined size.
    fn load_wide(&mut self, addr: u32, words: u32) -> Result<u128, Trap> {
        let base = addr & !(words * 4 - 1);
        let mut v = 0u128;
        for i in 0..words {
            v |= u128::from(self.load(base.wrapping_add(4 * i), 4)?) << (32 * i);
        }
        Ok(v)
    }

    /// Store the low `words` words of `v` at `addr`, aligned down likewise.
    fn store_wide(&mut self, addr: u32, words: u32, v: u128) -> Result<(), Trap> {
        let base = addr & !(words * 4 - 1);
        for i in 0..words {
            self.store(base.wrapping_add(4 * i), 4, (v >> (32 * i)) as u32)?;
        }
        Ok(())
    }

    /// Execute one PIE row. The coprocessor-3 check has been made.
    fn pie_op(&mut self, op: Op, w: u32) -> Result<(), Trap> {
        use super::pie::{F, field, funnel, offset, pair_shl, pair_shr};
        let f = |x: F| field(op, w, x);
        let q = |x: F| f(x) as usize & 7;
        let a = |x: F| f(x) & 15;
        let off = offset(op, w);
        let as_ = a(F::As);
        let base = self.st.a(as_);
        // `as += offset` (`.IP`) or `as += ad` (`.XP`), after the access.
        let bump = |ex: &mut Self, by: u32| {
            ex.st.set_a(as_, base.wrapping_add(by));
        };
        match op {
            Op::EeZeroQ => self.st.pie.q[q(F::Qa)] = 0,
            Op::EeZeroQacc => {
                self.st.pie.qacc_h = [0; 5];
                self.st.pie.qacc_l = [0; 5];
            }
            Op::EeZeroAccx => self.st.pie.accx = 0,
            Op::EeMovi32Q => {
                let sh = 32 * f(F::Sel4);
                let r = &mut self.st.pie.q[q(F::Qu)];
                *r = (*r & !(0xffff_ffff_u128 << sh)) | (u128::from(base) << sh);
            }
            Op::EeMovi32A => {
                let v = (self.st.pie.q[q(F::Qs)] >> (32 * f(F::Sel4))) as u32;
                self.st.set_a(a(F::Au), v);
            }
            Op::MvQr => self.st.pie.q[q(F::Qu)] = self.st.pie.q[q(F::Qs)],
            Op::EeAndq | Op::EeOrq | Op::EeXorq => {
                let (x, y) = (self.st.pie.q[q(F::Qx)], self.st.pie.q[q(F::Qy)]);
                self.st.pie.q[q(F::Qa)] = match op {
                    Op::EeAndq => x & y,
                    Op::EeOrq => x | y,
                    _ => x ^ y,
                };
            }
            Op::EeNotq => self.st.pie.q[q(F::Qa)] = !self.st.pie.q[q(F::Qx)],
            Op::EeVld128Ip | Op::EeVld128Xp | Op::EeLd128UsarIp | Op::EeLd128UsarXp => {
                let v = self.load_wide(base, 4)?;
                self.st.pie.q[q(F::Qu)] = v;
                if matches!(op, Op::EeLd128UsarIp | Op::EeLd128UsarXp) {
                    self.st.pie.sar_byte = base & 15;
                }
                let by = if matches!(op, Op::EeVld128Xp | Op::EeLd128UsarXp) {
                    self.st.a(a(F::Ad))
                } else {
                    off
                };
                bump(self, by);
            }
            Op::EeVldL64Ip | Op::EeVldL64Xp | Op::EeVldH64Ip | Op::EeVldH64Xp => {
                let v = self.load_wide(base, 2)?;
                let high = matches!(op, Op::EeVldH64Ip | Op::EeVldH64Xp);
                let r = &mut self.st.pie.q[q(F::Qu)];
                *r = if high {
                    (*r & u128::from(u64::MAX)) | (v << 64)
                } else {
                    (*r & !u128::from(u64::MAX)) | v
                };
                let by = if matches!(op, Op::EeVldL64Xp | Op::EeVldH64Xp) {
                    self.st.a(a(F::Ad))
                } else {
                    off
                };
                bump(self, by);
            }
            Op::EeVst128Ip | Op::EeVst128Xp => {
                self.store_wide(base, 4, self.st.pie.q[q(F::Qv)])?;
                let by = if op == Op::EeVst128Xp {
                    self.st.a(a(F::Ad))
                } else {
                    off
                };
                bump(self, by);
            }
            Op::EeVstL64Ip | Op::EeVstL64Xp | Op::EeVstH64Ip | Op::EeVstH64Xp => {
                let v = self.st.pie.q[q(F::Qv)];
                let v = if matches!(op, Op::EeVstH64Ip | Op::EeVstH64Xp) {
                    v >> 64
                } else {
                    v
                };
                self.store_wide(base, 2, v)?;
                let by = if matches!(op, Op::EeVstL64Xp | Op::EeVstH64Xp) {
                    self.st.a(a(F::Ad))
                } else {
                    off
                };
                bump(self, by);
            }
            Op::LdQr => {
                let v = self.load_wide(base.wrapping_add(off), 4)?;
                self.st.pie.q[q(F::Qu)] = v;
            }
            Op::StQr => self.store_wide(base.wrapping_add(off), 4, self.st.pie.q[q(F::Qs)])?,
            Op::EeVldbc8 => {
                let b = u128::from(self.load(base, 1)? as u8);
                self.st.pie.q[q(F::Qu)] = b * 0x0101_0101_0101_0101_0101_0101_0101_0101;
            }
            Op::EeVldbc16 => {
                let h = u128::from(self.load(base & !1, 2)? as u16);
                self.st.pie.q[q(F::Qu)] = h * 0x0001_0001_0001_0001_0001_0001_0001_0001;
            }
            Op::EeVldbc32 => {
                let x = u128::from(self.load(base & !3, 4)?);
                self.st.pie.q[q(F::Qu)] = x * 0x0000_0001_0000_0001_0000_0001_0000_0001;
            }
            Op::EeSrcQ | Op::EeSrcQQup => {
                let (lo, hi) = (self.st.pie.q[q(F::Qs0)], self.st.pie.q[q(F::Qs1)]);
                self.st.pie.q[q(F::Qa)] = funnel(lo, hi, self.st.pie.sar_byte);
                if op == Op::EeSrcQQup {
                    self.st.pie.q[q(F::Qs0)] = hi;
                }
            }
            Op::EeSrcQLdIp | Op::EeSrcQLdXp => {
                let (lo, hi) = (self.st.pie.q[q(F::Qs0)], self.st.pie.q[q(F::Qs1)]);
                let shifted = funnel(lo, hi, self.st.pie.sar_byte);
                let v = self.load_wide(base, 4)?;
                self.st.pie.q[q(F::Qs0)] = shifted;
                self.st.pie.q[q(F::Qu)] = v;
                let by = if op == Op::EeSrcQLdXp {
                    self.st.a(a(F::Ad))
                } else {
                    off
                };
                bump(self, by);
            }
            Op::EeSlci2q | Op::EeSrci2q | Op::EeSlcxxp2q | Op::EeSrcxxp2q => {
                let bytes = match op {
                    Op::EeSlci2q | Op::EeSrci2q => f(F::Sar16) + 1,
                    _ => (base & 15) + 1,
                };
                let (i0, i1) = (q(F::Qs0), q(F::Qs1));
                let (lo, hi) = (self.st.pie.q[i0], self.st.pie.q[i1]);
                let (lo, hi) = if matches!(op, Op::EeSlci2q | Op::EeSlcxxp2q) {
                    pair_shl(lo, hi, bytes)
                } else {
                    pair_shr(lo, hi, bytes)
                };
                self.st.pie.q[i0] = lo;
                self.st.pie.q[i1] = hi;
                if matches!(op, Op::EeSlcxxp2q | Op::EeSrcxxp2q) {
                    bump(self, self.st.a(a(F::Ad)));
                }
            }
            Op::EeLdAccxIp => {
                let v = self.load_wide(base, 2)? as u64;
                self.st.pie.accx = v & super::pie::ACCX_MASK;
                bump(self, off);
            }
            Op::EeStAccxIp => {
                self.store_wide(base, 2, u128::from(self.st.pie.accx))?;
                bump(self, off);
            }
            Op::EeLdUaStateIp => {
                self.st.pie.ua_state = self.load_wide(base, 4)?;
                bump(self, off);
            }
            Op::EeStUaStateIp => {
                self.store_wide(base, 4, self.st.pie.ua_state)?;
                bump(self, off);
            }
            Op::EeLdQaccHH32Ip | Op::EeLdQaccLH32Ip => {
                let v = self.load(base & !3, 4)?;
                if op == Op::EeLdQaccHH32Ip {
                    self.st.pie.qacc_h[4] = v;
                } else {
                    self.st.pie.qacc_l[4] = v;
                }
                bump(self, off);
            }
            Op::EeLdQaccHL128Ip | Op::EeLdQaccLL128Ip => {
                let v = self.load_wide(base, 4)?;
                let r = if op == Op::EeLdQaccHL128Ip {
                    &mut self.st.pie.qacc_h
                } else {
                    &mut self.st.pie.qacc_l
                };
                for (i, word) in r.iter_mut().take(4).enumerate() {
                    *word = (v >> (32 * i)) as u32;
                }
                bump(self, off);
            }
            Op::EeStQaccHH32Ip | Op::EeStQaccLH32Ip => {
                let v = if op == Op::EeStQaccHH32Ip {
                    self.st.pie.qacc_h[4]
                } else {
                    self.st.pie.qacc_l[4]
                };
                self.store(base & !3, 4, v)?;
                bump(self, off);
            }
            Op::EeStQaccHL128Ip | Op::EeStQaccLL128Ip => {
                let r = if op == Op::EeStQaccHL128Ip {
                    self.st.pie.qacc_h
                } else {
                    self.st.pie.qacc_l
                };
                let v = r
                    .iter()
                    .take(4)
                    .enumerate()
                    .fold(0u128, |acc, (i, w)| acc | (u128::from(*w) << (32 * i)));
                self.store_wide(base, 4, v)?;
                bump(self, off);
            }
            Op::EeSrsAccx => {
                // Arithmetic shift of the 40-bit ACCX by as[5:0], then a
                // 32-bit signed saturation into au.
                let signed = ((self.st.pie.accx << 24) as i64) >> 24;
                let shifted = signed >> (base & 63).min(63);
                self.st.pie.accx = shifted as u64 & super::pie::ACCX_MASK;
                let sat = shifted.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
                self.st.set_a(a(F::Au), sat as u32);
            }
            // The dedicated-GPIO port is not wired out (pie/mod.rs): GPIO_IN
            // reads 0, GPIO_OUT is held.
            Op::EeGetGpioIn => self.st.set_a(a(F::Au), 0),
            Op::EeSetBitGpioOut => self.st.pie.gpio_out |= f(F::Imm) & 0xff,
            Op::EeClrBitGpioOut => self.st.pie.gpio_out &= !f(F::Imm),
            Op::EeWrMaskGpioOut => {
                let m = self.st.a(a(F::Ax)) & 0xff;
                let g = &mut self.st.pie.gpio_out;
                *g = (*g & !m) | (base & m);
            }
            _ => return self.pie_arith(op, w),
        }
        Ok(())
    }

    /// The memory half ([`Mem`](super::pie::Mem)) of an arithmetic row,
    /// made before any register is written so that a faulting access leaves
    /// them as they were. A load's value comes back for the caller to write
    /// last.
    fn pie_access(
        &mut self,
        op: Op,
        w: u32,
        mem: super::pie::Mem,
        bits: u32,
    ) -> Result<Option<u128>, Trap> {
        use super::pie::{F, Mem, field, offset, splat};
        let as_ = field(op, w, F::As) & 15;
        let base = self.st.a(as_);
        let (v, by) = match mem {
            Mem::None => return Ok(None),
            Mem::StIncp => {
                let v = self.st.pie.q[field(op, w, F::Qv) as usize & 7];
                self.store_wide(base, 4, v)?;
                self.st.set_a(as_, base.wrapping_add(16));
                return Ok(None);
            }
            Mem::LdIncp => (self.load_wide(base, 4)?, 16),
            Mem::LdIp => (self.load_wide(base, 4)?, offset(op, w)),
            Mem::LdXp => {
                let by = self.st.a(field(op, w, F::Ad) & 15);
                (self.load_wide(base, 4)?, by)
            }
            Mem::LdbcIncp => {
                let bytes = bits / 8;
                let e = self.load(base & !(bytes - 1), bytes)?;
                (splat(u64::from(e), bits), bytes)
            }
        };
        self.st.set_a(as_, base.wrapping_add(by));
        Ok(Some(v))
    }

    /// The PIE rows that compute (TRM v1.8 §1.8's operations; the lane
    /// arithmetic is in `pie/mod.rs`).
    #[allow(clippy::too_many_lines)]
    fn pie_arith(&mut self, op: Op, w: u32) -> Result<(), Trap> {
        use super::pie::{self, Bin, F, field, offset};
        let f = |x: F| field(op, w, x);
        let q = |x: F| f(x) as usize & 7;
        let a = |x: F| f(x) & 15;
        let sar = self.st.sar & 63;
        let as_ = a(F::As);
        let base = self.st.a(as_);
        let off = offset(op, w);
        let reg = |ex: &Self, x: F| ex.st.pie.q[q(x)];
        let bump = |ex: &mut Self, by: u32| ex.st.set_a(as_, base.wrapping_add(by));

        if let Some((kind, bits, mem)) = pie::binop(op) {
            let dst = if matches!(kind, Bin::MulS | Bin::MulU | Bin::Cmul) {
                F::Qz
            } else {
                F::Qa
            };
            let (x, y, old) = (reg(self, F::Qx), reg(self, F::Qy), reg(self, dst));
            let loaded = self.pie_access(op, w, mem, bits)?;
            self.st.pie.q[q(dst)] = pie::binary(kind, bits, x, y, sar, f(F::Sel4), old);
            if let Some(v) = loaded {
                self.st.pie.q[q(F::Qu)] = v;
            }
            return Ok(());
        }
        if let Some(m) = pie::mac_of(op) {
            let (x, mut y) = (reg(self, F::Qx), reg(self, F::Qy));
            if m.scalar {
                let sel = if m.bits == 8 { f(F::Sel16) } else { f(F::Sel8) };
                y = pie::broadcast(y, m.bits, sel);
            }
            let (s0, s1) = (reg(self, F::Qs0), reg(self, F::Qs1));
            let loaded = self.pie_access(op, w, m.mem, m.bits)?;
            let p = &mut self.st.pie;
            if m.accx {
                p.accx = pie::mac_accx(p.accx, x, y, m.bits, m.signed);
            } else {
                p.mac_qacc(x, y, m.bits, m.signed);
            }
            if m.qup {
                p.q[q(F::Qs0)] = pie::funnel(s0, s1, p.sar_byte);
            }
            if let Some(v) = loaded {
                p.q[q(F::Qu)] = v;
            }
            return Ok(());
        }
        match op {
            Op::EeBitrev => {
                if let Some(v) = pie::bitrev(base, self.st.pie.fft_bit_width) {
                    self.st.pie.q[q(F::Qa)] = v;
                }
                bump(self, 8);
            }
            Op::EeVsl32 | Op::EeVsr32 => {
                let v = pie::shift32(reg(self, F::Qs), sar, op == Op::EeVsl32);
                self.st.pie.q[q(F::Qa)] = v;
            }
            Op::EeVpreluS16 | Op::EeVpreluS8 => {
                let (bits, sh) = if op == Op::EeVpreluS16 {
                    (16, 63)
                } else {
                    (8, 31)
                };
                let sh = self.st.a(a(F::Ay)) & sh;
                let v = pie::prelu(reg(self, F::Qx), reg(self, F::Qy), bits, sh);
                self.st.pie.q[q(F::Qz)] = v;
            }
            Op::EeVreluS16 | Op::EeVreluS8 => {
                let (bits, sh) = if op == Op::EeVreluS16 {
                    (16, 63)
                } else {
                    (8, 31)
                };
                let y = pie::splat(u64::from(self.st.a(a(F::Ax))), bits);
                let sh = self.st.a(a(F::Ay)) & sh;
                let v = pie::prelu(reg(self, F::Qs), y, bits, sh);
                self.st.pie.q[q(F::Qs)] = v;
            }
            Op::EeVzip8
            | Op::EeVzip16
            | Op::EeVzip32
            | Op::EeVunzip8
            | Op::EeVunzip16
            | Op::EeVunzip32 => {
                let bits = match op {
                    Op::EeVzip8 | Op::EeVunzip8 => 8,
                    Op::EeVzip16 | Op::EeVunzip16 => 16,
                    _ => 32,
                };
                let (s0, s1) = (reg(self, F::Qs0), reg(self, F::Qs1));
                let (lo, hi) = if matches!(op, Op::EeVzip8 | Op::EeVzip16 | Op::EeVzip32) {
                    pie::zip(s0, s1, bits)
                } else {
                    pie::unzip(s0, s1, bits)
                };
                self.st.pie.q[q(F::Qs0)] = lo;
                self.st.pie.q[q(F::Qs1)] = hi;
            }
            Op::EeMovS8Qacc | Op::EeMovS16Qacc | Op::EeMovU8Qacc | Op::EeMovU16Qacc => {
                let bits = if matches!(op, Op::EeMovS8Qacc | Op::EeMovU8Qacc) {
                    8
                } else {
                    16
                };
                let signed = matches!(op, Op::EeMovS8Qacc | Op::EeMovS16Qacc);
                let v = reg(self, F::Qs);
                self.st.pie.set_qacc_from(v, bits, signed);
            }
            Op::EeLdqaS8128Ip
            | Op::EeLdqaS8128Xp
            | Op::EeLdqaS16128Ip
            | Op::EeLdqaS16128Xp
            | Op::EeLdqaU8128Ip
            | Op::EeLdqaU8128Xp
            | Op::EeLdqaU16128Ip
            | Op::EeLdqaU16128Xp => {
                let bits = if matches!(
                    op,
                    Op::EeLdqaS8128Ip | Op::EeLdqaS8128Xp | Op::EeLdqaU8128Ip | Op::EeLdqaU8128Xp
                ) {
                    8
                } else {
                    16
                };
                let signed = matches!(
                    op,
                    Op::EeLdqaS8128Ip | Op::EeLdqaS8128Xp | Op::EeLdqaS16128Ip | Op::EeLdqaS16128Xp
                );
                let xp = matches!(
                    op,
                    Op::EeLdqaS8128Xp | Op::EeLdqaS16128Xp | Op::EeLdqaU8128Xp | Op::EeLdqaU16128Xp
                );
                let by = if xp { self.st.a(a(F::Ad)) } else { off };
                let v = self.load_wide(base, 4)?;
                self.st.pie.set_qacc_from(v, bits, signed);
                bump(self, by);
            }
            Op::EeSrcmbS8Qacc | Op::EeSrcmbS16Qacc => {
                let (bits, sh) = if op == Op::EeSrcmbS8Qacc {
                    (8, base & 31)
                } else {
                    (16, base & 63)
                };
                let v = self.st.pie.srcmb(bits, sh);
                self.st.pie.q[q(F::Qu)] = v;
            }
            Op::EeSrcq128StIncp => {
                let v = pie::funnel(reg(self, F::Qs0), reg(self, F::Qs1), self.st.pie.sar_byte);
                self.store_wide(base, 4, v)?;
                bump(self, 16);
            }
            Op::EeLdxq32 | Op::EeStxq32 => {
                let index = pie::lane_u(reg(self, F::Qs), 16, f(F::Sel8)) as u32;
                let at = base.wrapping_add(index << 2) & !3;
                let word = f(F::Sel4);
                if op == Op::EeLdxq32 {
                    let v = self.load(at, 4)?;
                    let r = &mut self.st.pie.q[q(F::Qu)];
                    *r = pie::set_lane(*r, 32, word, u64::from(v));
                } else {
                    let v = pie::lane_u(reg(self, F::Qv), 32, word) as u32;
                    self.store(at, 4, v)?;
                }
            }
            Op::EeVldbc8Ip
            | Op::EeVldbc8Xp
            | Op::EeVldbc16Ip
            | Op::EeVldbc16Xp
            | Op::EeVldbc32Ip
            | Op::EeVldbc32Xp => {
                let bits = match op {
                    Op::EeVldbc8Ip | Op::EeVldbc8Xp => 8,
                    Op::EeVldbc16Ip | Op::EeVldbc16Xp => 16,
                    _ => 32,
                };
                let xp = matches!(op, Op::EeVldbc8Xp | Op::EeVldbc16Xp | Op::EeVldbc32Xp);
                let by = if xp { self.st.a(a(F::Ad)) } else { off };
                let bytes = bits / 8;
                let e = self.load(base & !(bytes - 1), bytes)?;
                self.st.pie.q[q(F::Qu)] = pie::splat(u64::from(e), bits);
                bump(self, by);
            }
            Op::EeVldhbc16Incp => {
                let v = self.load_wide(base, 4)?;
                let pairs = |half: u32| {
                    (0..4).fold(0u128, |acc, i| {
                        let e = pie::lane_u(v, 16, 4 * half + i);
                        pie::set_lane(pie::set_lane(acc, 16, 2 * i, e), 16, 2 * i + 1, e)
                    })
                };
                self.st.pie.q[q(F::Qu)] = pairs(0);
                self.st.pie.q[q(F::Qu1)] = pairs(1);
                bump(self, 16);
            }
            Op::EeLdf128Ip | Op::EeLdf128Xp | Op::EeLdf64Ip | Op::EeLdf64Xp => {
                self.pie_fp_enabled()?;
                let words = if matches!(op, Op::EeLdf128Ip | Op::EeLdf128Xp) {
                    4
                } else {
                    2
                };
                let by = if matches!(op, Op::EeLdf128Xp | Op::EeLdf64Xp) {
                    self.st.a(a(F::Ad))
                } else {
                    off
                };
                let v = self.load_wide(base, words)?;
                let regs = [F::F0, F::F1, F::F2, F::F3];
                for (i, r) in regs.into_iter().take(words as usize).enumerate() {
                    self.st.fr[f(r) as usize & 15] = (v >> (32 * i)) as u32;
                }
                bump(self, by);
            }
            Op::EeStf128Ip | Op::EeStf128Xp | Op::EeStf64Ip | Op::EeStf64Xp => {
                self.pie_fp_enabled()?;
                let words = if matches!(op, Op::EeStf128Ip | Op::EeStf128Xp) {
                    4
                } else {
                    2
                };
                let by = if matches!(op, Op::EeStf128Xp | Op::EeStf64Xp) {
                    self.st.a(a(F::Ad))
                } else {
                    off
                };
                let v = [F::F0, F::F1, F::F2, F::F3]
                    .into_iter()
                    .take(words as usize)
                    .enumerate()
                    .fold(0u128, |acc, (i, r)| {
                        acc | (u128::from(self.st.fr[f(r) as usize & 15]) << (32 * i))
                    });
                self.store_wide(base, words, v)?;
                bump(self, by);
            }
            Op::EeFftR2bfS16 => {
                let (a0, a1) = pie::r2bf(reg(self, F::Qx), reg(self, F::Qy), f(F::Sel2));
                self.st.pie.q[q(F::Qa0)] = a0;
                self.st.pie.q[q(F::Qa1)] = a1;
            }
            Op::EeFftR2bfS16StIncp => {
                let (x, y) = (reg(self, F::Qx), reg(self, F::Qy));
                let sh = f(F::Sar4);
                let (mut diff, mut sum) = (0, 0);
                for i in 0..8 {
                    let (l, r) = (pie::lane_s(x, 16, i), pie::lane_s(y, 16, i));
                    diff = pie::set_lane(diff, 16, i, (l - r) as u64);
                    sum = pie::set_lane(sum, 16, i, ((l + r) >> sh) as u64);
                }
                self.store_wide(base, 4, sum)?;
                self.st.pie.q[q(F::Qa0)] = diff;
                bump(self, 16);
            }
            Op::EeFftVstR32Decp => {
                let v = pie::words_reversed(pie::sra16(reg(self, F::Qv), f(F::Sar2)));
                self.store_wide(base, 4, v)?;
                bump(self, 16u32.wrapping_neg());
            }
            Op::EeFftAmsS16LdIncp | Op::EeFftAmsS16LdIncpUaup | Op::EeFftAmsS16LdR32Decp => {
                let pair = match op {
                    Op::EeFftAmsS16LdIncpUaup => 0,
                    Op::EeFftAmsS16LdIncp => 1,
                    _ => 2,
                };
                let (x, y, m) = (reg(self, F::Qx), reg(self, F::Qy), reg(self, F::Qm));
                let (sum, diff) = pie::fft_ams(x, y, m, pair, f(F::Sel2), sar);
                let data = self.load_wide(base, 4)?;
                let p = &mut self.st.pie;
                let (loaded, by) = match op {
                    Op::EeFftAmsS16LdIncpUaup => {
                        let v = pie::funnel(p.ua_state, data, p.sar_byte);
                        p.ua_state = data;
                        (v, 16)
                    }
                    Op::EeFftAmsS16LdIncp => (data, 16),
                    _ => (pie::words_reversed(data), 16u32.wrapping_neg()),
                };
                let (z, z1) = (q(F::Qz), q(F::Qz1));
                p.q[z] = pie::set_lane(p.q[z], 32, pair, u64::from(sum));
                p.q[z1] = pie::set_lane(p.q[z1], 32, pair, u64::from(diff));
                p.q[q(F::Qu)] = loaded;
                bump(self, by);
            }
            Op::EeFftAmsS16StIncp => {
                let (x, y, m) = (reg(self, F::Qx), reg(self, F::Qy), reg(self, F::Qm));
                let at_ = a(F::At);
                let at = self.st.a(at_);
                let sel = f(F::Sel2);
                let (sum, diff) = pie::fft_ams(x, y, m, 3, sel, sar);
                // `{qv[95:0], at}`, each halfword halved when `sel2` is 0.
                let mut v = (reg(self, F::Qv) << 32) | u128::from(at);
                if sel & 1 == 0 {
                    v = pie::sra16(v, 1);
                }
                self.store_wide(base, 4, v)?;
                let z1 = q(F::Qz1);
                self.st.pie.q[z1] = pie::set_lane(self.st.pie.q[z1], 32, 3, u64::from(diff));
                self.st.set_a(at_, sum);
                bump(self, 16);
            }
            Op::EeFftCmulS16LdXp => {
                let sel = f(F::Sel8);
                let r = pie::fft_cmul(reg(self, F::Qx), reg(self, F::Qy), sar, sel);
                let by = self.st.a(a(F::Ad));
                let v = self.load_wide(base, 4)?;
                let z = q(F::Qz);
                let lane = (sel >> 1) & 3;
                self.st.pie.q[z] = pie::set_lane(self.st.pie.q[z], 32, lane, u64::from(r));
                self.st.pie.q[q(F::Qu)] = v;
                bump(self, by);
            }
            Op::EeFftCmulS16StXp => {
                let x = reg(self, F::Qx);
                let r = pie::fft_cmul(x, reg(self, F::Qy), sar, f(F::Sel8));
                let qv = reg(self, F::Qv);
                let xs = pie::sra16(x, f(F::Sar4));
                let word = |v: u128, k: u32| u128::from((v >> (32 * k)) as u32);
                // upd4 1 is the radix-2 "last second stage", 2 the "last
                // stage"; 0 (and the undefined 3) the normal store.
                let low = match f(F::Upd4) {
                    1 => word(xs, 0) | (word(xs, 1) << 32) | (word(qv, 2) << 64),
                    2 => word(xs, 0) | (word(qv, 2) << 32) | (word(xs, 1) << 64),
                    _ => qv & ((1 << 96) - 1),
                };
                let by = self.st.a(a(F::Ad));
                self.store_wide(base, 4, low | (u128::from(r) << 96))?;
                bump(self, by);
            }
            _ => return Err(Trap::cause(cause::ILLEGAL)),
        }
        Ok(())
    }

    /// `EE.LDF`/`EE.STF` move coprocessor 0's registers, so they need it
    /// enabled as well (pie/mod.rs).
    fn pie_fp_enabled(&self) -> Result<(), Trap> {
        if self.st.cpenable & 1 == 0 {
            return Err(Trap::cause(cause::COPROCESSOR0_DISABLED));
        }
        Ok(())
    }

    /// `WUR`.
    fn write_ur(&mut self, n: u32, v: u32) -> Result<(), Trap> {
        let o = self.cfg.options;
        if o.pie && n <= 18 {
            if self.st.cpenable & (1 << 3) == 0 {
                return Err(Trap::cause(cause::COPROCESSOR0_DISABLED + 3));
            }
            return if self.st.pie.set_ur(n, v) {
                Ok(())
            } else {
                Err(Trap::cause(cause::ILLEGAL))
            };
        }
        match n {
            231 if o.threadptr => self.st.threadptr = v,
            232..=236 if o.fp => {
                if n >= 234 && !o.dfp_regs {
                    return Err(Trap::cause(cause::ILLEGAL));
                }
                // As in `read_ur`: only FCR and FSR are coprocessor 0's.
                if n < 234 && self.st.cpenable & 1 == 0 {
                    return Err(Trap::cause(cause::COPROCESSOR0_DISABLED));
                }
                match n {
                    // §4.3.11.3: RM and the five enables; bits 7..11 are
                    // "ignore", so a combined FCR|FSR value can be written.
                    232 => self.st.fcr = v & 0x7f,
                    233 => self.st.fsr = v & 0xf80,
                    _ => self.st.f64[(n - 234) as usize] = v,
                }
            }
            _ => return Err(Trap::cause(cause::ILLEGAL)),
        }
        Ok(())
    }
}
