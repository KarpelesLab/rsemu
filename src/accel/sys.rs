//! The Linux services the acceleration backends need, reached through
//! [`oscall`].
//!
//! `CLAUDE.md`, "Dependency policy": *OS interaction is by raw syscall (the
//! `purestd` pattern), not via `libc`*. `ROADMAP.md` §10 says the same thing
//! about this subsystem in particular — KVM is *"reachable with raw `ioctl`
//! syscalls only, so it fits the no-foreign-code rule exactly"*. The raw
//! syscalls themselves now live in `oscall`, the first-party crate whose Linux
//! backend is exactly that — inline `syscall` instructions, no libc — so this
//! file no longer carries an `asm!` block, a syscall-number table or an errno
//! table of its own. What is left is the part that is KVM's rather than the
//! operating system's: the page-size contract `KVM_SET_USER_MEMORY_REGION`
//! imposes, the atomic view of the shared pages, and the per-thread interval
//! timer `oscall` has no portable spelling of.
//!
//! # Sources
//!
//! * `openat(2)`, `ioctl(2)`, `mmap(2)`, `munmap(2)`, `close(2)` man pages for
//!   the argument order and the error set; `oscall` makes the calls.
//! * For the interval timer that bounds a guest entry ([`IntervalTimer`], and
//!   [`preempt`](super::preempt) for why it exists): `timer_create(2)`,
//!   `timer_settime(2)` and `timer_delete(2)`. The kernel's
//!   `struct sigevent` is **not** glibc's — the raw one is an eight-byte
//!   `sigval_t`, then `sigev_signo` and `sigev_notify` as `int`s, then a union
//!   whose first member is the thread id, padded to `SIGEV_MAX_SIZE` of 64
//!   bytes (`include/uapi/asm-generic/siginfo.h`, where the preamble size is
//!   `sizeof(int) * 2 + sizeof(sigval_t)`). `SIGEV_THREAD_ID` is 4 and
//!   `CLOCK_MONOTONIC` is 1 (`include/uapi/linux/time.h`). The kernel's
//!   `timer_t` is a plain `int` in the raw ABI, which is why nothing here is
//!   pointer-sized.
//!
//! # `unsafe`
//!
//! This file is one of the two sanctioned sites this subsystem uses — *"the
//! raw-syscall accel backends"* (`ROADMAP.md` §0's list of seven). The
//! syscall instruction is `oscall`'s; what stays here is what no wrapper can
//! make safe: an `ioctl` whose argument is whatever the request says it is,
//! the three timer syscalls `oscall` does not wrap, and the one
//! `from_raw_parts` that views a mapping as atomics. Every block carries its
//! invariant.

use core::ffi::c_void;

use oscall::mem::{Protection, Sharing};
pub use oscall::raw::linux::errno;

// ---------------------------------------------------------------------------
// errors
// ---------------------------------------------------------------------------

/// What the kernel said, as `oscall` reports it: the raw `errno`, unchanged,
/// with [`raw_os_error`](oscall::Error::raw_os_error) to get it back and
/// [`kind`](oscall::Error::kind) to classify it.
pub type Error = oscall::Error;

/// The result of a system call.
pub type SysResult<T> = oscall::Result<T>;

/// The error for a raw `errno`, for the checks this file makes before a call.
#[must_use]
pub const fn os_err(code: i32) -> Error {
    Error::from_raw_os_error(code)
}

/// Whether `err` is the "there is no usable KVM here" family — no such file,
/// permission denied, no such device — which callers treat as *skip* rather
/// than as *fail*.
///
/// By raw number rather than by [`ErrorKind`](oscall::ErrorKind): `ENODEV`
/// has no portable kind of its own, and the set is the one this subsystem has
/// always branched on.
#[must_use]
pub const fn is_unavailable(err: Error) -> bool {
    matches!(
        err.raw_os_error(),
        errno::ENOENT | errno::EACCES | errno::ENODEV
    )
}

// ---------------------------------------------------------------------------
// file descriptors
// ---------------------------------------------------------------------------

/// An owned file descriptor that closes itself: `oscall`'s handle.
pub type Fd = oscall::OwnedHandle;

/// Open a path for reading and writing.
///
/// Close-on-exec always: a forked child inheriting a vCPU descriptor is a bug
/// that only shows up under a test harness that shells out, and `oscall`
/// opens nothing any other way.
///
/// # Errors
///
/// Whatever `openat` returns — `ENOENT` where there is no KVM module, `EACCES`
/// where the caller is not in the `kvm` group — and `EINVAL` for a path with a
/// NUL in it, which `oscall` refuses before the call.
pub fn open_rw(path: &str) -> SysResult<Fd> {
    const RW: oscall::fs::OpenOptions = oscall::fs::OpenOptions::new().read(true).write(true);
    oscall::fs::open(path, &RW)
}

/// Perform an `ioctl` whose argument is an integer or a pointer.
///
/// An integer argument is passed as a pointer without provenance
/// ([`core::ptr::without_provenance_mut`]); the kernel sees the same register
/// either way.
///
/// # Safety
///
/// `request` and `arg` must agree: if the request's UAPI definition names a
/// struct, `arg` must be the address of a live, correctly sized, correctly
/// aligned value of exactly that struct, writable if the request has the read
/// direction. None of that is checkable here — [`crate::accel::kvm`] pairs the
/// two in one place with a typed request table, and that is where the
/// obligation is discharged.
///
/// # Errors
///
/// Whatever the driver returns.
#[allow(unsafe_code)]
#[inline]
pub unsafe fn ioctl(fd: &Fd, request: u64, arg: *mut c_void) -> SysResult<i64> {
    // SAFETY: `fd` is open for as long as the borrow lasts, which is what the
    // descriptor argument requires. The pairing of `request` with `arg` is the
    // caller's obligation, restated in this function's own `# Safety` section,
    // and there is nothing further this frame can establish.
    unsafe { oscall::io::unix::ioctl(fd, request, arg) }.map(i64::from)
}

// ---------------------------------------------------------------------------
// memory maps
// ---------------------------------------------------------------------------

/// The page size this module assumes, and the granularity every KVM memory
/// region is required to have.
///
/// Hard-coded rather than asked of the kernel: `KVM_SET_USER_MEMORY_REGION`
/// rejects a guest address, a size or a host address that is not page aligned,
/// and x86-64 Linux has a 4 KiB base page. A host with a larger one would need
/// this file recompiled anyway.
pub const PAGE_SIZE: u64 = 4096;

/// An owned `mmap` region that unmaps itself.
///
/// The address is page aligned by construction, which is the property
/// `KVM_SET_USER_MEMORY_REGION` demands of `userspace_addr` and the whole
/// reason this type exists rather than a `Vec`.
#[derive(Debug)]
pub struct Mapping {
    map: oscall::mem::Mapping,
}

impl Mapping {
    /// The host address of the first byte. Page aligned.
    #[must_use]
    pub fn addr(&self) -> u64 {
        self.map.as_ptr().addr() as u64
    }

    /// The length in bytes. A whole number of pages.
    #[must_use]
    pub const fn len(&self) -> u64 {
        self.map.len() as u64
    }

    /// Whether the mapping is empty.
    ///
    /// Never true — a zero-length `mmap` is refused — but clippy asks for it
    /// beside `len`.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.map.is_empty()
    }

    /// The mapped bytes, as a slice of atomics.
    ///
    /// **The only place in `accel/` a host pointer is dereferenced.** Both
    /// users need it — guest RAM, which hardware writes while a vCPU is in the
    /// guest, and the `kvm_run` page, which the kernel writes on every exit —
    /// so keeping it in one function keeps the crate to a single
    /// `from_raw_parts`.
    ///
    /// `AtomicU8` rather than `u8` is the load-bearing choice: the other writer
    /// is outside this program entirely, and per-byte relaxed atomics are the
    /// strongest thing the Rust abstract machine can be told about that. It is
    /// also exactly the element type
    /// [`RamStore`](crate::core::space::RamStore) uses, for the same reason.
    /// (`oscall::mem::Mapping::as_slice` hands out `&[u8]`, which would be a
    /// claim that nothing else writes the bytes — untrue here.)
    #[allow(unsafe_code)]
    #[inline]
    #[must_use]
    pub fn cells(&self) -> &[core::sync::atomic::AtomicU8] {
        // SAFETY: `self.map` owns a live `mmap` of exactly `self.map.len()`
        // readable and writable bytes (both constructors below ask for
        // `Protection::READ_WRITE`) at `self.map.as_ptr()`, held for as long
        // as the returned borrow — `oscall::mem::Mapping` unmaps only in its
        // own `Drop`, which cannot run while `&self` is alive. `AtomicU8` is
        // `#[repr(transparent)]` over `UnsafeCell<u8>`, so it has size 1 and
        // alignment 1 and every readable byte is a valid one; an `mmap` region
        // is page aligned, so the whole slice is aligned. The length is a
        // multiple of `PAGE_SIZE` and came from a successful `mmap`, so it is
        // far below `isize::MAX` and the slice cannot wrap the address space.
        // The reference is shared, never `&mut`, so concurrent writes by guest
        // hardware or by the kernel are expressed as relaxed atomic traffic
        // rather than as a data race.
        unsafe {
            core::slice::from_raw_parts(
                self.map.as_ptr().cast::<core::sync::atomic::AtomicU8>(),
                self.map.len(),
            )
        }
    }

    /// Load a little-endian `u8` at `offset`, or `None` if it is out of range.
    #[inline]
    #[must_use]
    pub fn load_u8(&self, offset: u64) -> Option<u8> {
        let at = usize::try_from(offset).ok()?;
        Some(
            self.cells()
                .get(at)?
                .load(core::sync::atomic::Ordering::Relaxed),
        )
    }

    /// Store a `u8` at `offset`, reporting whether it was in range.
    #[inline]
    pub fn store_u8(&self, offset: u64, value: u8) -> bool {
        let Ok(at) = usize::try_from(offset) else {
            return false;
        };
        match self.cells().get(at) {
            Some(cell) => {
                cell.store(value, core::sync::atomic::Ordering::Relaxed);
                true
            }
            None => false,
        }
    }

    /// Load `N` bytes at `offset` as a little-endian integer.
    ///
    /// Every field of `struct kvm_run` this crate reads goes through here, so
    /// the layout knowledge stays as a table of offsets rather than as a
    /// `#[repr(C)]` transcription of a union whose arms this build does not
    /// use.
    #[inline]
    #[must_use]
    pub fn load_le<const N: usize>(&self, offset: u64) -> Option<[u8; N]> {
        let at = usize::try_from(offset).ok()?;
        let cells = self.cells();
        let end = at.checked_add(N)?;
        if end > cells.len() {
            return None;
        }
        let mut out = [0u8; N];
        for (i, b) in out.iter_mut().enumerate() {
            *b = cells[at + i].load(core::sync::atomic::Ordering::Relaxed);
        }
        Some(out)
    }

    /// Store `N` bytes at `offset`, reporting whether they were in range.
    ///
    /// [`load_le`](Mapping::load_le)'s inverse, byte by byte for the same
    /// reason: the region is shared with the kernel and there is no alignment
    /// guarantee to justify a wider access.
    #[inline]
    pub fn store_le<const N: usize>(&self, offset: u64, value: [u8; N]) -> bool {
        let Ok(at) = usize::try_from(offset) else {
            return false;
        };
        let cells = self.cells();
        let Some(end) = at.checked_add(N) else {
            return false;
        };
        if end > cells.len() {
            return false;
        }
        for (i, b) in value.iter().enumerate() {
            cells[at + i].store(*b, core::sync::atomic::Ordering::Relaxed);
        }
        true
    }
}

/// `len` as a mapping length: a non-zero whole number of pages, or `EINVAL`.
///
/// Checked here rather than left to `oscall`, which rounds a length up to the
/// next page: a KVM memory region must *be* whole pages, and a short one is a
/// caller's mistake to report rather than to paper over.
fn page_len(len: u64) -> SysResult<usize> {
    if len == 0 || !len.is_multiple_of(PAGE_SIZE) {
        return Err(os_err(errno::EINVAL));
    }
    usize::try_from(len).map_err(|_| os_err(errno::EINVAL))
}

/// Map anonymous, zeroed, private memory.
///
/// # Errors
///
/// `EINVAL` for a zero or unaligned length; otherwise whatever `mmap` returns.
pub fn map_anonymous(len: u64) -> SysResult<Mapping> {
    let len = page_len(len)?;
    let map = oscall::mem::Mapping::anonymous(len, Protection::READ_WRITE)?;
    Ok(Mapping { map })
}

/// Map `len` bytes of `fd` shared, starting at `offset`.
///
/// # Errors
///
/// `EINVAL` for a zero or unaligned length; otherwise whatever `mmap` returns.
pub fn map_shared(fd: &Fd, len: u64, offset: u64) -> SysResult<Mapping> {
    let len = page_len(len)?;
    let map = oscall::mem::Mapping::file(fd, offset, len, Protection::READ_WRITE, Sharing::Shared)?;
    Ok(Mapping { map })
}

// ---------------------------------------------------------------------------
// per-thread interval timers
// ---------------------------------------------------------------------------

/// `CLOCK_MONOTONIC`. Not `CLOCK_REALTIME`: a preemption interval must not
/// change length because somebody stepped the wall clock.
const CLOCK_MONOTONIC: usize = 1;

/// `SIGEV_THREAD_ID`: deliver to the thread named in `sigev_notify_thread_id`
/// rather than to the process, so a two-processor board's vCPUs get their own
/// kicks instead of racing for one.
const SIGEV_THREAD_ID: i32 = 4;

/// A POSIX interval timer that signals **one thread**.
///
/// The kernel's `timer_t` is an `int` in the raw ABI (`__kernel_timer_t`);
/// glibc's opaque pointer is its own wrapper and does not apply here.
///
/// By raw syscall through `oscall::raw::linux`, because `oscall` has no
/// POSIX-timer API: its timers are a poller's, armed on a `timerfd`, which
/// wakes a thread that waits rather than interrupting one that is inside
/// `KVM_RUN` — and interrupting is the whole job.
///
/// Dropping it deletes the timer, so a thread that armed one and then went
/// away leaves nothing behind to fire at a tid the kernel has reused.
#[derive(Debug)]
pub struct IntervalTimer(i32);

/// The kernel's `struct sigevent`, x86-64.
///
/// `SIGEV_MAX_SIZE` is 64 bytes: an eight-byte `sigval_t`, two `int`s, and a
/// twelve-`int` union whose first member is the thread id
/// (`include/uapi/asm-generic/siginfo.h`). Written out as a struct with a
/// padding array because only three fields carry anything and the rest must
/// read as zero.
#[repr(C, align(8))]
struct Sigevent {
    value: u64,
    signo: i32,
    notify: i32,
    tid: i32,
    pad: [i32; 11],
}

/// The kernel's `struct __kernel_itimerspec`: interval, then initial
/// expiration, each a `timespec` of two 64-bit words.
#[repr(C)]
struct Itimerspec {
    interval_sec: i64,
    interval_nsec: i64,
    value_sec: i64,
    value_nsec: i64,
}

/// This thread's kernel thread id, which is what [`IntervalTimer::for_this_thread`]
/// aims a timer at.
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub fn thread_id() -> i32 {
    // `gettid`. A Linux tid is a `pid_t`, so the narrowing is exact.
    oscall::thread::id() as i32
}

impl IntervalTimer {
    /// Create a timer that delivers `signal` to **the calling thread**.
    ///
    /// Must be called on the thread that is to be interrupted: the target is
    /// fixed at creation and there is no way to re-aim one afterwards.
    ///
    /// # Errors
    ///
    /// Whatever `timer_create(2)` returns — `EAGAIN` if the process is at its
    /// timer limit, `EINVAL` for a signal number the kernel will not take.
    #[allow(unsafe_code)]
    pub fn for_this_thread(signal: i32) -> SysResult<IntervalTimer> {
        let event = Sigevent {
            value: 0,
            signo: signal,
            notify: SIGEV_THREAD_ID,
            tid: thread_id(),
            pad: [0; 11],
        };
        let mut id: i32 = -1;
        // SAFETY: `timer_create`'s second argument is a `struct sigevent` the
        // kernel reads and its third an `int` the kernel writes; both locals
        // are live, correctly typed and correctly aligned for the length of
        // the call, and the kernel keeps no pointer into either. The first
        // argument is a clock id the kernel validates itself. No libc state is
        // involved: a timer is the kernel's alone.
        unsafe {
            oscall::raw::linux::syscall!(
                TIMER_CREATE,
                CLOCK_MONOTONIC,
                &raw const event,
                &raw mut id
            )
        }?;
        Ok(IntervalTimer(id))
    }

    /// Fire every `nanos` from now until [`IntervalTimer::disarm`].
    ///
    /// **Periodic rather than one-shot, deliberately.** A signal delivered in
    /// the window between a userspace check and the entry it was meant to
    /// prevent is consumed and lost; with an interval the next expiry recovers
    /// it, so the bound holds without any of the signal-mask machinery a
    /// one-shot design would need to close that race.
    ///
    /// A zero or sub-nanosecond interval is refused rather than silently
    /// turned into "never", which is what the kernel would make of it.
    ///
    /// # Errors
    ///
    /// `EINVAL` for a zero interval; otherwise whatever `timer_settime(2)`
    /// returns.
    #[allow(clippy::cast_possible_wrap)]
    pub fn arm(&self, nanos: u64) -> SysResult<()> {
        if nanos == 0 {
            return Err(os_err(errno::EINVAL));
        }
        let sec = (nanos / 1_000_000_000) as i64;
        let nsec = (nanos % 1_000_000_000) as i64;
        let spec = Itimerspec {
            interval_sec: sec,
            interval_nsec: nsec,
            value_sec: sec,
            value_nsec: nsec,
        };
        self.settime(&spec)
    }

    /// Stop it firing. Idempotent.
    ///
    /// # Errors
    ///
    /// Whatever `timer_settime(2)` returns.
    pub fn disarm(&self) -> SysResult<()> {
        self.settime(&Itimerspec {
            interval_sec: 0,
            interval_nsec: 0,
            value_sec: 0,
            value_nsec: 0,
        })
    }

    #[allow(unsafe_code)]
    fn settime(&self, spec: &Itimerspec) -> SysResult<()> {
        // SAFETY: `timer_settime`'s third argument is a `struct itimerspec`
        // the kernel reads; `spec` is a live, correctly typed and aligned
        // borrow for the length of the call. The fourth is a null `old_value`,
        // which the manual page documents as "do not report the previous
        // setting" rather than as a pointer the kernel writes. `self.0` is a
        // timer this process created and has not deleted, because deletion
        // consumes the `IntervalTimer`.
        unsafe {
            oscall::raw::linux::syscall!(
                TIMER_SETTIME,
                self.0,
                0usize,
                core::ptr::from_ref(spec),
                0usize
            )
        }
        .map(|_| ())
    }
}

impl Drop for IntervalTimer {
    #[allow(unsafe_code)]
    fn drop(&mut self) {
        // SAFETY: `timer_delete` takes one integer and dereferences nothing.
        // `self.0` is this process's own timer id, obtained from a checked
        // `timer_create` and deleted exactly once, since `IntervalTimer` is
        // neither `Copy` nor `Clone`.
        let _ = unsafe { oscall::raw::linux::syscall!(TIMER_DELETE, self.0) };
    }
}

#[cfg(test)]
mod tests;
