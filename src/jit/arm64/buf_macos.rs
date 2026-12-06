//! The code buffer on macOS: a `MAP_JIT` mapping, a per-thread write toggle,
//! and libSystem's instruction-cache invalidation.
//!
//! **This is still the JIT code buffer** — CLAUDE.md's second sanctioned
//! `unsafe` subsystem, on a third host. It exposes exactly the API of the
//! Linux [`buf`](super::buf) (the module `rt` imports is this one or that one,
//! never both), so the code generator, the runtime and every caller are
//! unchanged. Only three things differ, and each is forced by the platform:
//!
//! * **How the memory is mapped.** On Apple silicon a page may only become
//!   executable if it is code-signed or was mapped with `MAP_JIT`; an
//!   anonymous mapping `mprotect`ed to `PROT_EXEC` the way the Linux buffer
//!   does is refused. So the mapping is created once, `MAP_JIT`, with
//!   `PROT_READ|PROT_WRITE|PROT_EXEC`, and never `mprotect`ed.
//! * **How W^X is kept.** With `MAP_JIT` the page tables do not carry the
//!   write/execute choice; the *thread* does. `pthread_jit_write_protect_np(0)`
//!   makes every `MAP_JIT` region writable and non-executable **for the
//!   calling thread**, and `pthread_jit_write_protect_np(1)` makes them
//!   executable and non-writable again. The property is the same as the Linux
//!   buffer's — no address is ever writable and executable at once from any
//!   one thread's point of view — but the switch is per thread, not per page.
//! * **How the instruction cache is synchronised.** `sys_icache_invalidate`
//!   does the clean-and-invalidate DDI 0487 requires (the sequence the Linux
//!   buffer spells out by hand) and is what Apple documents for JIT code.
//!
//! # Why the window is closed at the end of every push
//!
//! The Linux buffer keeps a write window open from a push until the next
//! [`CodeBuf::entry`], because an `mprotect` costs a system call and touches
//! only this buffer's pages. Neither is true here. The toggle is a couple of
//! register writes, not a system call, and it is **thread-wide**: a window
//! left open would make *every* `MAP_JIT` region non-executable for this
//! thread — another engine's buffer on the same thread, or this engine
//! entered after its CPU model moved threads with the window still open on
//! the old one. Closing it before `push` returns makes the state machine
//! trivial: outside the body of `push`, every thread is in the execute state,
//! which is also the state a thread starts in. That is the "per-thread state
//! machine" the Linux `CodeBuf` design did not express, reduced to a scope.
//!
//! The cache maintenance is still deferred to [`CodeBuf::entry`], as on
//! Linux, so a compile-then-run pair synchronises once however many pushes
//! made it.
//!
//! # libSystem, not raw syscalls
//!
//! CLAUDE.md's dependency policy is *raw syscalls, not `libc`*. On Darwin
//! that is not available for this: system call numbers are not a stable ABI
//! there (Apple supports only libSystem as the interface to the kernel), and
//! `pthread_jit_write_protect_np` and `sys_icache_invalidate` are not system
//! calls at all — they are libSystem functions. So the four entry points
//! below are declared `extern "C"` and resolved against libSystem, which
//! every macOS binary links already. No crate is added; this is an owner-
//! approved exception recorded in CLAUDE.md's `unsafe` section, inside this
//! same subsystem.
//!
//! ## Sources
//!
//! * Apple, *Porting just-in-time compilers to Apple silicon* (developer
//!   documentation): `MAP_JIT`, `pthread_jit_write_protect_np` and the
//!   write-then-protect-then-`sys_icache_invalidate` order.
//! * The macOS SDK's public headers for the values and signatures:
//!   `<sys/mman.h>` (`PROT_*`, `MAP_PRIVATE` 0x0002, `MAP_ANON` 0x1000,
//!   `MAP_JIT` 0x0800, `MAP_FAILED` = `(void *)-1`), `<pthread.h>` and
//!   `<libkern/OSCacheControl.h>`.
//!
//! # The Darwin arm64 ABI
//!
//! Generated code calls back into Rust only through the `extern "C"` thunks
//! in [`abi`](super::abi), each with at most four integer arguments and none
//! variadic, so the places where Apple's arm64 ABI departs from AAPCS64 —
//! variadic arguments always on the stack, stack arguments packed at their
//! natural size — are never reached. The one departure that does matter is
//! that `x18` is reserved by the platform, and the code generator never
//! touches it on any host (`compile`'s register table).

#![allow(unsafe_code)]

#[cfg(test)]
use alloc::vec::Vec;
use core::ffi::{c_int, c_void};

/// The default code buffer: one mebibyte. See the Linux buffer.
pub const DEFAULT_CAPACITY: u64 = 1 << 20;

const PROT_READ: c_int = 0x1;
const PROT_WRITE: c_int = 0x2;
const PROT_EXEC: c_int = 0x4;
const MAP_PRIVATE: c_int = 0x0002;
const MAP_JIT: c_int = 0x0800;
const MAP_ANON: c_int = 0x1000;

/// The alignment every mapping is rounded to: 64 KiB, as on Linux. Apple
/// silicon's pages are 16 KiB, which divides it.
const GRANULE: u64 = 65536;

// SAFETY: these are the libSystem declarations from the public SDK headers
// named in the module's Sources, transcribed with the Rust types that have
// the same size and signedness on aarch64-apple-darwin (`size_t` is `usize`,
// `off_t` is `i64`, `int` is `c_int`). libSystem is linked into every macOS
// binary, so each symbol resolves. Calling any of them is still `unsafe`;
// each call site states what it upholds.
unsafe extern "C" {
    fn mmap(
        addr: *mut c_void,
        len: usize,
        prot: c_int,
        flags: c_int,
        fd: c_int,
        off: i64,
    ) -> *mut c_void;
    fn munmap(addr: *mut c_void, len: usize) -> c_int;
    fn pthread_jit_write_protect_supported_np() -> c_int;
    fn pthread_jit_write_protect_np(enabled: c_int);
    fn sys_icache_invalidate(start: *mut c_void, len: usize);
}

/// An executable code buffer with a write phase and an execute phase.
///
/// Not `Clone`, not `Copy`, and its address is never handed out except as a
/// function pointer through [`CodeBuf::entry`], so the mapping's lifetime is
/// exactly this value's.
#[derive(Debug)]
pub struct CodeBuf {
    addr: u64,
    len: u64,
    used: u64,
    /// The byte range written since the last [`CodeBuf::entry`], which is what
    /// has to be made visible to instruction fetch before anything in it runs.
    dirty: Option<(u64, u64)>,
    generation: u64,
    flips: u64,
    syncs: u64,
}

impl CodeBuf {
    /// Map `len` bytes, rounded up to a granule, as a `MAP_JIT` region.
    ///
    /// `None` if the system refused — a hardened-runtime binary without the
    /// `com.apple.security.cs.allow-jit` entitlement, or a system without the
    /// per-thread toggle — which a caller treats as *no compiled backend on
    /// this host*: the IR interpreter is always the fallback.
    #[must_use]
    pub fn new(len: u64) -> Option<CodeBuf> {
        // SAFETY: takes no arguments and reads no memory of ours.
        if unsafe { pthread_jit_write_protect_supported_np() } == 0 {
            return None;
        }
        let len = len.max(GRANULE).next_multiple_of(GRANULE);
        let host_len = usize::try_from(len).ok()?;
        // SAFETY: a null hint lets the kernel choose the address, so no
        // existing mapping of this process can be replaced. `host_len` is a
        // non-zero multiple of the page size. The descriptor is -1 and the
        // offset 0, which is what `MAP_ANON` requires. `mmap` dereferences
        // nothing, and the region it returns is owned by the `CodeBuf` built
        // from it and unmapped in its `Drop`.
        let ret = unsafe {
            mmap(
                core::ptr::null_mut(),
                host_len,
                PROT_READ | PROT_WRITE | PROT_EXEC,
                MAP_PRIVATE | MAP_ANON | MAP_JIT,
                -1,
                0,
            )
        };
        // `MAP_FAILED` is `(void *)-1`.
        if ret as usize == usize::MAX || ret.is_null() {
            return None;
        }
        Some(CodeBuf {
            addr: ret as u64,
            len,
            used: 0,
            dirty: None,
            generation: 1,
            flips: 0,
            syncs: 0,
        })
    }

    /// How many write-protection toggles this buffer has made: two per
    /// non-empty push.
    #[inline]
    #[must_use]
    pub fn flips(&self) -> u64 {
        self.flips
    }

    /// How many instruction-cache synchronisations it has run.
    #[inline]
    #[must_use]
    pub fn syncs(&self) -> u64 {
        self.syncs
    }

    /// The address the mapping starts at. See the Linux buffer.
    #[inline]
    #[must_use]
    pub fn base(&self) -> u64 {
        self.addr
    }

    /// How many bytes are committed.
    #[inline]
    #[must_use]
    pub fn used(&self) -> u64 {
        self.used
    }

    /// How many bytes the mapping holds.
    #[inline]
    #[must_use]
    pub fn capacity(&self) -> u64 {
        self.len
    }

    /// Which generation of code this buffer is serving. See the Linux buffer.
    #[inline]
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.generation
    }

    /// Forget every byte, and every offset handed out so far.
    pub fn reset(&mut self) {
        self.used = 0;
        self.generation = self.generation.wrapping_add(1);
    }

    /// Append `code`, returning the offset it landed at.
    ///
    /// `None` when it does not fit; the caller resets and tries again, or gives
    /// up and interprets. The calling thread is in the execute state again by
    /// the time this returns, whatever happens.
    pub fn push(&mut self, code: &[u8]) -> Option<u64> {
        let len = code.len() as u64;
        if self.used.checked_add(len)? > self.len {
            return None;
        }
        if len == 0 {
            return Some(self.used);
        }
        let at = self.used;
        // SAFETY: `self.addr` is a live `MAP_JIT` mapping of `self.len` bytes,
        // and `at + len <= self.len` was checked above, so the destination is
        // wholly inside it. The toggle to writable is this thread's alone and
        // is undone before the block ends, with nothing in between but the
        // copy — which executes no generated code, so the thread being unable
        // to execute `MAP_JIT` memory for that span cannot matter. The source
        // is a `&[u8]` of exactly `len` bytes and cannot overlap a private
        // anonymous mapping; `u8` needs no alignment. `copy_nonoverlapping`
        // does not unwind, so the second toggle is always reached.
        unsafe {
            pthread_jit_write_protect_np(0);
            core::ptr::copy_nonoverlapping(code.as_ptr(), (self.addr + at) as *mut u8, code.len());
            pthread_jit_write_protect_np(1);
        }
        self.flips += 2;
        self.used += len;
        self.dirty = Some(match self.dirty {
            Some((lo, hi)) => (lo.min(at), hi.max(self.used)),
            None => (at, self.used),
        });
        Some(at)
    }

    /// The function at `offset`, ready to call.
    ///
    /// Runs the instruction-cache synchronisation for everything pushed since
    /// the last call first, so the bytes behind the returned pointer are the
    /// bytes an instruction fetch will see.
    ///
    /// # Safety
    ///
    /// As for the Linux buffer: `offset` must name the first byte of a
    /// function this buffer holds, pushed in the current
    /// [`CodeBuf::generation`], that follows the platform's C ABI for
    /// [`Entry`] and that is sound to execute with the argument the caller
    /// passes.
    pub unsafe fn entry(&mut self, offset: u64) -> Option<Entry> {
        if offset >= self.used {
            return None;
        }
        if let Some((lo, hi)) = self.dirty.take() {
            self.syncs += 1;
            // SAFETY: `[lo, hi)` is inside the live mapping this value owns
            // (both are at most `used <= len`). `sys_icache_invalidate` only
            // performs cache maintenance over the range and writes no memory.
            unsafe {
                sys_icache_invalidate((self.addr + lo) as *mut c_void, (hi - lo) as usize);
            }
        }
        let addr = self.addr + offset;
        // SAFETY: `addr` is inside a live `MAP_JIT` mapping; every `push`
        // returned this thread to the execute state, and any other thread
        // calling this holds `&mut self` and so is not inside a push either,
        // so the page is executable for the caller. The cache maintenance for
        // everything written has run just above. That the bytes there are a
        // function of this signature is the caller's obligation, restated in
        // this function's `# Safety` section.
        Some(unsafe { core::mem::transmute::<u64, Entry>(addr) })
    }
}

/// A compiled block's entry point. See the Linux buffer.
pub type Entry = unsafe extern "C" fn(*mut c_void) -> u64;

impl Drop for CodeBuf {
    fn drop(&mut self) {
        // SAFETY: `addr`/`len` are exactly what a successful `mmap` in this
        // module returned and have never been unmapped before — `CodeBuf` is
        // not `Copy` and offers no way to unmap early. The only things that
        // escape are `Entry` function pointers from `entry`, which borrow
        // `&mut self` and so cannot outlive this drop.
        unsafe {
            let _ = munmap(self.addr as *mut c_void, self.len as usize);
        }
    }
}

/// `mov w0, w0; ret`, for testing the buffer without the code generator.
#[cfg(test)]
pub(crate) fn identity_stub() -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&0x2a00_03e0u32.to_le_bytes());
    out.extend_from_slice(&0xd65f_03c0u32.to_le_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_buffer_maps_writes_and_executes() {
        let mut buf = CodeBuf::new(GRANULE).expect("mmap MAP_JIT");
        let at = buf.push(&identity_stub()).expect("it fits");
        assert_eq!(at, 0);
        // SAFETY: `at` names `identity_stub`, pushed in this generation, a
        // function of exactly this signature that dereferences nothing.
        let f = unsafe { buf.entry(at) }.expect("entry");
        // SAFETY: as above; the stub does not dereference its argument.
        let got = unsafe { f(0x1234 as *mut c_void) };
        assert_eq!(got, 0x1234);
    }

    #[test]
    fn a_compile_then_run_pair_toggles_twice_and_synchronises_once() {
        let mut buf = CodeBuf::new(16 * GRANULE).expect("mmap MAP_JIT");
        let at = buf.push(&identity_stub()).expect("it fits");
        // SAFETY: as in the first test.
        let _ = unsafe { buf.entry(at) }.expect("entry");
        assert_eq!(buf.flips(), 2, "writable for the copy, executable after");
        assert_eq!(buf.syncs(), 1, "one invalidation, at the entry");
        // SAFETY: as above.
        let _ = unsafe { buf.entry(at) }.expect("entry");
        assert_eq!(buf.flips(), 2, "a second run of compiled code is free");
        assert_eq!(buf.syncs(), 1);
    }

    #[test]
    fn code_pushed_after_a_run_is_the_code_that_runs() {
        // The stale-instruction-cache failure: run one stub, overwrite the
        // same offset after a reset with a different one, and run again.
        let mut buf = CodeBuf::new(GRANULE).expect("mmap MAP_JIT");
        let at = buf.push(&identity_stub()).expect("it fits");
        // SAFETY: as in the first test.
        let f = unsafe { buf.entry(at) }.expect("entry");
        // SAFETY: as above.
        assert_eq!(unsafe { f(7 as *mut c_void) }, 7);
        buf.reset();
        // `mov w0, #42; ret`: MOVZ W0, #42 is 0x52800540.
        let mut other = Vec::new();
        other.extend_from_slice(&0x5280_0540u32.to_le_bytes());
        other.extend_from_slice(&0xd65f_03c0u32.to_le_bytes());
        assert_eq!(buf.push(&other), Some(at));
        // SAFETY: `at` now names `other`, pushed in this generation, a
        // function of this signature that ignores its argument.
        let g = unsafe { buf.entry(at) }.expect("entry");
        // SAFETY: as above.
        assert_eq!(unsafe { g(7 as *mut c_void) }, 42);
    }

    #[test]
    fn a_full_buffer_refuses_rather_than_growing() {
        let mut buf = CodeBuf::new(GRANULE).expect("mmap MAP_JIT");
        let big = alloc::vec![0u8; GRANULE as usize];
        assert_eq!(buf.push(&big), Some(0));
        assert_eq!(buf.push(&[0]), None);
        let before = buf.generation();
        buf.reset();
        assert_eq!(buf.generation(), before + 1);
        assert_eq!(buf.push(&[0]), Some(0));
    }

    #[test]
    fn an_offset_past_the_end_has_no_entry_point() {
        let mut buf = CodeBuf::new(GRANULE).expect("mmap MAP_JIT");
        buf.push(&identity_stub()).expect("it fits");
        // SAFETY: the call refuses before forming a pointer.
        assert!(unsafe { buf.entry(99) }.is_none());
    }
}
