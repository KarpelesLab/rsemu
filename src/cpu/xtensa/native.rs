//! Native code at fixed addresses: how a board stands in for a mask ROM it
//! cannot ship.
//!
//! A board that models a ROM's *behaviour* rather than running its bytes
//! fills the ROM with zeros, which decode as `ILL`, and installs a
//! [`Native`] handler on the core through its [`NativeSlot`]
//! ([`ExportId::NATIVE_CODE`](crate::core::device::ExportId::NATIVE_CODE)).
//! When the core raises `IllegalInstructionCause` at an address the handler
//! [covers](Native::covers), it asks the handler first; the handler reads the
//! arguments of the call that brought the core there, does the work, and
//! returns to the caller ([`NativeCall::ret`]) — or declines, and the
//! exception is taken as it would have been.
//!
//! The hook is on the exception path, not the fetch path: code that never
//! raises an illegal instruction pays nothing for it.
//!
//! # The calling convention
//!
//! Every function a ROM exports is called with the windowed ABI's `CALL4`,
//! `CALL8` or `CALL12` (*Xtensa ISA Reference Manual* §4.7.1.5; the
//! convention itself is the windowed ABI of the Xtensa compiler
//! documentation): the caller puts the first six argument words in its
//! `a(n+2)`..`a(n+7)`, where `n` is `4 × PS.CALLINC`, further words on its
//! stack from its `a1` up, and the return address with the window increment
//! in its top two bits in `a(n)`. The handler runs *instead of* the callee's
//! `ENTRY`, so the window is never rotated: [`NativeCall::arg`] reads the
//! caller's registers where the callee would have found them, and
//! [`NativeCall::ret`] puts the result where the callee's `a2` (and `a3`) would
//! have been and jumps to the return address, which is exactly what the
//! callee's `RETW` would have left.

use alloc::sync::Arc;
use core::fmt;

use super::exec::Exec;
use crate::core::space::{AddressSpace, MemAttrs};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;

/// A board's native stand-in for code at fixed addresses.
pub trait Native: Send + Sync + fmt::Debug {
    /// Whether an illegal instruction at `pc` is this handler's to look at.
    fn covers(&self, pc: u32) -> bool;

    /// Run in place of the code at `pc`. [`Outcome::Raise`] takes the
    /// illegal-instruction exception after all.
    fn call(&self, call: &mut NativeCall<'_, '_>) -> Outcome;
}

/// What a [`Native::call`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Outcome {
    /// The handler set where the core goes next ([`NativeCall::ret`],
    /// [`NativeCall::jump`]).
    Done,
    /// Take the exception the instruction raised, as if no handler were
    /// installed.
    Raise,
}

/// Where a board installs its [`Native`] handler on one core; published by
/// the core as
/// [`ExportId::NATIVE_CODE`](crate::core::device::ExportId::NATIVE_CODE).
///
/// Configuration, not architectural state: it is in no snapshot, and a reset
/// keeps it.
pub struct NativeSlot {
    handler: Mutex<Option<Arc<dyn Native>>>,
}

impl fmt::Debug for NativeSlot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("NativeSlot")
            .field("installed", &self.handler.lock().is_some())
            .finish()
    }
}

impl Default for NativeSlot {
    fn default() -> NativeSlot {
        NativeSlot::new()
    }
}

impl NativeSlot {
    /// An empty slot.
    #[must_use]
    pub fn new() -> NativeSlot {
        NativeSlot {
            // Taken before the core's own session lock, never inside it.
            handler: Mutex::with_rank(LockRank::DEVICE, None),
        }
    }

    /// Install `handler`, replacing any other; `None` removes it.
    pub fn install(&self, handler: Option<Arc<dyn Native>>) {
        *self.handler.lock() = handler;
    }

    /// The installed handler.
    #[must_use]
    pub fn get(&self) -> Option<Arc<dyn Native>> {
        self.handler.lock().clone()
    }
}

/// The core, as a [`Native`] handler sees it for one call.
pub struct NativeCall<'e, 'a> {
    ex: &'e mut Exec<'a>,
    pc: u32,
}

impl fmt::Debug for NativeCall<'_, '_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("NativeCall").field("pc", &self.pc).finish()
    }
}

impl<'e, 'a> NativeCall<'e, 'a> {
    pub(super) fn new(ex: &'e mut Exec<'a>, pc: u32) -> NativeCall<'e, 'a> {
        NativeCall { ex, pc }
    }

    /// The address of the illegal instruction: the function called.
    #[must_use]
    pub fn pc(&self) -> u32 {
        self.pc
    }

    /// This core's `PRID`.
    #[must_use]
    pub fn prid(&self) -> u32 {
        self.ex.prid()
    }

    /// `PS.CALLINC`: the window increment of the call that got here.
    #[must_use]
    pub fn callinc(&self) -> u32 {
        (self.ex.st.ps >> super::ps::CALLINC_SHIFT) & 3
    }

    /// Address register `i` of the current (the caller's) window.
    #[must_use]
    pub fn a(&self, i: u32) -> u32 {
        self.ex.st.a(i)
    }

    /// Write address register `i` of the current window.
    pub fn set_a(&mut self, i: u32, v: u32) {
        self.ex.st.set_a(i, v);
    }

    /// The physical register the callee would see as its `a(i)`.
    fn callee_index(&self, i: u32) -> usize {
        ((self.ex.st.windowbase * 4 + self.callinc() * 4 + i) & 63) as usize
    }

    /// Argument word `n` of the call: the callee's `a(2+n)` for the first
    /// six, then the caller's stack from its `a1` up. An unreadable stack
    /// word reads as zero.
    pub fn arg(&mut self, n: u32) -> u32 {
        if n < 6 {
            return self.ex.st.ar[self.callee_index(2 + n)];
        }
        let sp = self.ex.st.a(1);
        self.read(sp.wrapping_add(4 * (n - 6)), 4).unwrap_or(0)
    }

    /// Return `value` (in the callee's `a2`) to the caller.
    pub fn ret(&mut self, value: u32) {
        self.ret2(value, 0);
    }

    /// Return a 64-bit value, low word in the callee's `a2`, high in `a3`.
    pub fn ret64(&mut self, value: u64) {
        self.ret2(value as u32, (value >> 32) as u32);
    }

    /// Return two words.
    pub fn ret2(&mut self, lo: u32, hi: u32) {
        let n = self.callinc();
        let ra = self.ex.st.ar[self.callee_index(0)];
        let i2 = self.callee_index(2);
        let i3 = self.callee_index(3);
        self.ex.st.ar[i2] = lo;
        self.ex.st.ar[i3] = hi;
        // A `CALL0`-convention caller leaves `PS.CALLINC` as it was; a
        // windowed one puts the increment in the return address's top bits.
        // RETW's rule: the high two bits come from the PC (§4.7.1.4).
        let to = if n == 0 {
            ra
        } else {
            (ra & 0x3fff_ffff) | (self.pc & 0xc000_0000)
        };
        self.ex.set_next_pc(to);
    }

    /// Continue at `to` without returning: the call's registers and
    /// `PS.CALLINC` are as the caller left them, so code there that begins
    /// with `ENTRY` runs as the called function would have.
    pub fn jump(&mut self, to: u32) {
        self.ex.set_next_pc(to);
    }

    /// `PS`.
    #[must_use]
    pub fn ps(&self) -> u32 {
        self.ex.st.ps
    }

    /// Write `PS`, with the bits this core keeps.
    pub fn set_ps(&mut self, v: u32) {
        let _ = self.ex.write_sr(230, v);
    }

    /// Read special register `n`, as `RSR` would.
    #[must_use]
    pub fn sr(&self, n: u32) -> Option<u32> {
        self.ex.read_sr(n)
    }

    /// Write special register `n`, as `WSR` would.
    pub fn set_sr(&mut self, n: u32, v: u32) -> bool {
        self.ex.write_sr(n, v)
    }

    /// `CCOUNT`.
    #[must_use]
    pub fn ccount(&self) -> u32 {
        self.ex.st.ccount
    }

    /// Spend `cycles` processor cycles, as that many bus accesses would.
    pub fn charge(&mut self, cycles: u64) {
        self.ex.charge_cycles(cycles);
    }

    /// The address space the core executes from, and the attributes its
    /// accesses carry — for bulk work a handler charges for itself.
    #[must_use]
    pub fn space(&self) -> (&AddressSpace, MemAttrs) {
        self.ex.space_and_attrs()
    }

    /// Load `bytes` (1, 2 or 4) from `addr`: one access. `None` if the bus
    /// refused it.
    pub fn read(&mut self, addr: u32, bytes: u32) -> Option<u32> {
        self.ex.charge_cycles(1);
        let (space, attrs) = self.ex.space_and_attrs();
        let w = Width::from_bytes(u64::from(bytes)).unwrap_or(Width::U32);
        space.read(u64::from(addr), w, attrs).ok().map(|v| v as u32)
    }

    /// Store the low `bytes` of `value` at `addr`: one access. `false` if the
    /// bus refused it.
    pub fn write(&mut self, addr: u32, bytes: u32, value: u32) -> bool {
        self.ex.charge_cycles(1);
        let (space, attrs) = self.ex.space_and_attrs();
        let w = Width::from_bytes(u64::from(bytes)).unwrap_or(Width::U32);
        space
            .write(u64::from(addr), w, u64::from(value), attrs)
            .is_ok()
    }

    /// Read `buf.len()` bytes from `addr`, a word access per four bytes.
    ///
    /// Memory takes the run whole. A device's registers refuse a run of
    /// arbitrary length, so there the bytes are read as a `memcpy` reads
    /// them: aligned words, and single bytes before and after — ESP-IDF
    /// copies a flash controller's data registers out with the ROM's
    /// `memcpy`.
    pub fn read_bytes(&mut self, addr: u32, buf: &mut [u8]) -> bool {
        self.ex.charge_cycles(buf.len().div_ceil(4) as u64);
        let (space, attrs) = self.ex.space_and_attrs();
        if space.read_bytes(u64::from(addr), buf, attrs).is_ok() {
            return true;
        }
        let mut at = 0usize;
        while at < buf.len() {
            let a = addr.wrapping_add(at as u32);
            if a.is_multiple_of(4) && buf.len() - at >= 4 {
                let Ok(v) = space.read(u64::from(a), Width::U32, attrs) else {
                    return false;
                };
                buf[at..at + 4].copy_from_slice(&(v as u32).to_le_bytes());
                at += 4;
            } else {
                let Ok(v) = space.read(u64::from(a), Width::U8, attrs) else {
                    return false;
                };
                buf[at] = v as u8;
                at += 1;
            }
        }
        true
    }

    /// Write `buf` at `addr`, a word access per four bytes; to a device's
    /// registers as [`read_bytes`](Self::read_bytes) reads them.
    pub fn write_bytes(&mut self, addr: u32, buf: &[u8]) -> bool {
        self.ex.charge_cycles(buf.len().div_ceil(4) as u64);
        let (space, attrs) = self.ex.space_and_attrs();
        if space.write_bytes(u64::from(addr), buf, attrs).is_ok() {
            return true;
        }
        let mut at = 0usize;
        while at < buf.len() {
            let a = addr.wrapping_add(at as u32);
            if a.is_multiple_of(4) && buf.len() - at >= 4 {
                let v = u32::from_le_bytes([buf[at], buf[at + 1], buf[at + 2], buf[at + 3]]);
                if space
                    .write(u64::from(a), Width::U32, u64::from(v), attrs)
                    .is_err()
                {
                    return false;
                }
                at += 4;
            } else {
                if space
                    .write(u64::from(a), Width::U8, u64::from(buf[at]), attrs)
                    .is_err()
                {
                    return false;
                }
                at += 1;
            }
        }
        true
    }
}
