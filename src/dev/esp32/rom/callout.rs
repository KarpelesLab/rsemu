//! Calling back into guest code from a modelled ROM function.
//!
//! Some ROM functions call functions of the guest's: `ets_printf` a `putc`
//! the guest installed, `qsort` its comparator, newlib's stdio the
//! `_write_r` and lock functions in ESP-IDF's syscall table. A native
//! handler cannot run guest code in the middle of itself, so those
//! functions run as small state machines inside rsemu's **call-out helper**
//! in the stand-in ROM:
//!
//! ```text
//! entry_k: entry  a1, 96        ; the function's own ENTRY: the native code
//!          ill                  ;   jumped here from the function's address
//!          j      next          ; setup: kind k, a2..a7 saved in the frame
//! next:    mov    a15, a15      ; WindowCheck: a8..a15 are ours to write
//!          ill                  ; step: a3 != 0 -> call a8(a10..a13)
//!          beqz   a3, done      ;       a3 == 0 -> return a2
//!          callx8 a8
//! result:  ill                  ; a10 (the callee's a2) saved in the frame
//!          j      next
//! done:    retw
//! ```
//!
//! Every step runs the kind's [`Step`] function on its **frame** — word 0
//! the kind, words 1..6 the arguments as they arrived (`a2..a7`), words
//! 7..13 the kind's own state, word 14 whether a call has returned and word
//! 15 what it returned — which the model keeps in [`RomState`] by the
//! helper's stack pointer, so the helper's own stack frame is the windowed
//! ABI's minimum of 32 bytes (a ROM function's, roughly) and a task with a
//! tight stack does not notice the model. The frames are in the snapshot: one
//! taken between two steps resumes between them.
//!
//! [`RomState`]: super::RomState
//!
//! The target of a call may itself be a ROM address: the core traps there
//! like anywhere else, so a modelled function can call another (newlib's
//! flush calls `fp->_write`, which is normally the ROM's own `__swrite`).

use alloc::vec::Vec;

use super::{Rom, libc, newlib, printf};
use crate::cpu::xtensa::asm::Asm;
use crate::cpu::xtensa::native::NativeCall;

/// The helper's stack frame.
pub(super) const FRAME: u32 = 32;
/// Words the model keeps in it.
pub(super) const WORDS: usize = 16;

/// The frame's slots.
pub(super) const W_KIND: usize = 0;
/// The first saved argument (`a2`); `a3..a7` follow.
pub(super) const W_ARG: usize = 1;
/// The first word of the kind's own state.
pub(super) const W_STATE: usize = 7;
const W_HAS: usize = 14;
const W_RESULT: usize = 15;

/// What a step asks for next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Step {
    /// Call the function at the first word with up to four argument words.
    Call(u32, [u32; 4]),
    /// Return this from the ROM function.
    Return(u32),
}

/// The kinds of function the helper runs, each with its own entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub(super) enum Kind {
    Printf = 1,
    Qsort,
    Sfp,
    Sread,
    Sseek,
    Sflush,
    Flush,
    Fflush,
    Fclose,
    FcloseNr,
    Swbuf,
    SwbufNr,
    Strdup,
    StrdupNr,
    Strndup,
    StrndupNr,
    SysOpen,
    SysClose,
    SysRead,
    SysWrite,
    SysSbrk,
    SysTimes,
    Creat,
    Sinit,
}

/// Every kind, in entry order.
pub(super) const KINDS: [Kind; 24] = [
    Kind::Printf,
    Kind::Qsort,
    Kind::Sfp,
    Kind::Sread,
    Kind::Sseek,
    Kind::Sflush,
    Kind::Flush,
    Kind::Fflush,
    Kind::Fclose,
    Kind::FcloseNr,
    Kind::Swbuf,
    Kind::SwbufNr,
    Kind::Strdup,
    Kind::StrdupNr,
    Kind::Strndup,
    Kind::StrndupNr,
    Kind::SysOpen,
    Kind::SysClose,
    Kind::SysRead,
    Kind::SysWrite,
    Kind::SysSbrk,
    Kind::SysTimes,
    Kind::Creat,
    Kind::Sinit,
];

impl Kind {
    fn from_word(w: u32) -> Option<Kind> {
        KINDS.iter().copied().find(|k| *k as u32 == w)
    }
}

/// The frame, as words.
#[derive(Debug, Clone, Copy)]
pub(super) struct Frame {
    pub(super) w: [u32; WORDS],
}

impl Frame {
    fn load(rom: &Rom, sp: u32) -> Frame {
        let w = rom.with_state(|s| s.callouts.get(&sp).copied().unwrap_or([0; WORDS]));
        Frame { w }
    }

    fn store(&self, rom: &Rom, sp: u32) {
        rom.with_state(|s| s.callouts.insert(sp, self.w));
    }

    /// Saved argument `n` (0 is `a2`).
    pub(super) fn arg(&self, n: usize) -> u32 {
        self.w[W_ARG + n]
    }

    /// State word `n`.
    pub(super) fn st(&self, n: usize) -> u32 {
        self.w[W_STATE + n]
    }

    /// Set state word `n`.
    pub(super) fn set(&mut self, n: usize, v: u32) {
        self.w[W_STATE + n] = v;
    }
}

/// The helper's addresses.
#[derive(Debug, Clone, Default)]
pub(super) struct Helpers {
    /// `ets_delay_us`'s spin: `a3` ticks of `CCOUNT`.
    pub(super) delay: u32,
    /// Each kind's entry and setup trap, by `KINDS` order.
    pub(super) entries: Vec<(u32, u32)>,
    /// The loop's step and result traps.
    pub(super) next: u32,
    pub(super) result: u32,
}

impl Helpers {
    /// Where `kind` enters.
    pub(super) fn entry(&self, kind: Kind) -> u32 {
        let i = KINDS.iter().position(|k| *k == kind).unwrap_or(0);
        self.entries.get(i).map_or(0, |e| e.0)
    }
}

/// Assemble the helpers at `base`.
///
/// The **delay** spins until `CCOUNT` has moved `a3` ticks past where it
/// was — `ets_delay_us`, done in the guest so the other core and the
/// interrupts go on while it waits. The **call-out** is above.
pub(super) fn assemble(base: u32) -> (Helpers, Vec<u8>) {
    let mut a = Asm::new(base);
    let mut h = Helpers {
        delay: a.here(),
        ..Helpers::default()
    };
    a.entry(1, 32);
    a.rsr(4, 234);
    let spin = a.mark();
    a.rsr(5, 234);
    a.sub(5, 5, 4);
    a.bltu(5, 3, spin);
    a.retw();
    a.align(4, 0);
    let next = a.label();
    let done = a.label();
    for _ in KINDS {
        let entry = a.here();
        a.entry(1, FRAME);
        let setup = a.here();
        a.ill();
        a.j(next);
        a.align(4, 0);
        h.entries.push((entry, setup));
    }
    a.bind(next);
    // Name a15 before the trap writes a8..a13: the reference makes the
    // core's WindowCheck spill any older frame still holding those
    // registers, which a native write would otherwise clobber (§4.7.1.3).
    a.mov(15, 15);
    h.next = a.here();
    a.ill();
    a.beqz(3, done);
    // CALLX8 a8: `n` is the window increment in quads.
    a.callx(2, 8);
    h.result = a.here();
    a.ill();
    a.j(next);
    a.bind(done);
    a.retw();
    (h, a.finish())
}

/// Handle a trap in the helper at `pc`; `false` if `pc` is none of its
/// traps.
pub(super) fn trap(rom: &Rom, c: &mut NativeCall<'_, '_>, pc: u32) -> bool {
    let h = &rom.helpers;
    if let Some(i) = h.entries.iter().position(|e| e.1 == pc) {
        let mut f = Frame { w: [0; WORDS] };
        f.w[W_KIND] = KINDS[i] as u32;
        for n in 0..6 {
            f.w[W_ARG + n as usize] = c.a(2 + n);
        }
        f.store(rom, c.a(1));
        c.jump(pc + 3);
        return true;
    }
    if pc == h.result {
        let r = c.a(10);
        let sp = c.a(1);
        rom.with_state(|s| {
            if let Some(w) = s.callouts.get_mut(&sp) {
                w[W_RESULT] = r;
                w[W_HAS] = 1;
            }
        });
        c.jump(pc + 3);
        return true;
    }
    if pc != h.next {
        return false;
    }
    let sp = c.a(1);
    let mut f = Frame::load(rom, sp);
    let result = (f.w[W_HAS] != 0).then_some(f.w[W_RESULT]);
    f.w[W_HAS] = 0;
    let step = match Kind::from_word(f.w[W_KIND]) {
        Some(Kind::Printf) => printf::step(rom, c, &mut f),
        Some(Kind::Qsort) => libc::qsort_step(c, &mut f, result),
        Some(k) => newlib::step(rom, c, k, &mut f, result),
        None => Step::Return(0),
    };
    match step {
        Step::Call(..) => f.store(rom, sp),
        Step::Return(_) => {
            rom.with_state(|s| s.callouts.remove(&sp));
        }
    }
    match step {
        Step::Call(target, args) => {
            c.set_a(8, target);
            for (i, v) in args.iter().enumerate() {
                c.set_a(10 + i as u32, *v);
            }
            c.set_a(3, 1);
        }
        Step::Return(v) => {
            c.set_a(2, v);
            c.set_a(3, 0);
        }
    }
    c.jump(pc + 3);
    true
}
