//! The hypervisor debug console: one byte-wide I/O port a firmware writes its
//! whole `DEBUG()` log to, and reads a magic byte back from to find out whether
//! anybody is listening.
//!
//! # Sources
//!
//! The port is a virtual-machine convention rather than a part anyone soldered,
//! so there is no datasheet to work from and the *consumer* is the
//! specification. That consumer is EDK II, which is BSD-2-Clause-Patent and
//! therefore a permitted reference (`CLAUDE.md`, provenance):
//!
//! * `OvmfPkg/Library/PlatformDebugLibIoPort/DebugIoPortQemu.c` — the whole
//!   detect, in one expression:
//!
//!   ```c
//!   #define BOCHS_DEBUG_PORT_MAGIC  0xE9
//!
//!   BOOLEAN
//!   EFIAPI
//!   PlatformDebugLibIoPortDetect (
//!     VOID
//!     )
//!   {
//!     return IoRead8 (PcdGet16 (PcdDebugIoPort)) == BOCHS_DEBUG_PORT_MAGIC;
//!   }
//!   ```
//!
//! * `OvmfPkg/Library/PlatformDebugLibIoPort/DebugLib.c` — the output, in
//!   `DebugPrintMarker` and again in `DebugAssert`:
//!   `IoWriteFifo8 (PcdGet16 (PcdDebugIoPort), Length, Buffer)`, guarded by
//!   `PlatformDebugLibIoPortFound ()`. `IoWriteFifo8` is `rep outsb`: `Length`
//!   **byte** writes to one port, in order, and nothing is read back between
//!   them.
//! * `OvmfPkg/Library/PlatformDebugLibIoPort/DebugLibDetect.c` and
//!   `DebugLibDetectRom.c` — who asks, and how often. The DXE instance caches
//!   the answer in a static after the first read; the SEC/`ROM` instance cannot
//!   (it runs before writable globals exist) and so re-reads the port on
//!   **every** `DEBUG()`. Both are wired to the same `PlatformDebugLibIoPortDetect`.
//! * `OvmfPkg/OvmfPkg.dec` — `gUefiOvmfPkgTokenSpaceGuid.PcdDebugIoPort|0x402|UINT16|4`,
//!   which is where `0x402` comes from. It is a build-time token, so the port
//!   is the *firmware's* choice and belongs in the machine file rather than
//!   here.
//!
//! **The interface originated in QEMU (and in Bochs before it, which is where
//! the magic byte's name comes from), and both are copyleft and were not
//! opened** (`CLAUDE.md`, provenance). Everything above is EDK II's own account
//! of what it does to the port, which is the only account this device has to
//! satisfy.
//!
//! # The protocol, complete
//!
//! ```text
//!   read  (byte)   ->  0xe9, always, with no side effect
//!   write (byte)   ->  one character of the log
//! ```
//!
//! That is the whole of it, and each half is worth stating precisely:
//!
//! * **A read answers `0xe9` unconditionally.** It is not a status register and
//!   there is nothing to poll: the firmware compares the byte against a
//!   constant and either uses the port for the rest of the boot or never
//!   touches it again. A board whose I/O space is `read-as-ones` — which
//!   `machines/q35-uefi.machine`'s is — answers `0xff` at an unmapped address,
//!   the compare fails, and the entire log is dropped. That is exactly the
//!   state `docs/platforms/q35-uefi.md` recorded before this device existed.
//! * **A write is a character and never fails.** There is no busy bit, no
//!   handshake and no back pressure in the protocol, because `rep outsb` has
//!   nowhere to put one. So a byte the host will not take is *dropped* rather
//!   than retried: the alternative is a device that stalls a guest which has no
//!   way of learning it is stalled, on a diagnostic channel. [`dropped`] counts
//!   them so a truncated log is visible rather than silent.
//!
//!   [`dropped`]: DebugConsole::dropped
//!
//! * **Byte accesses only.** `IoRead8` and `IoWriteFifo8` are both byte-wide,
//!   and the port is one address; a wider access is a decode question for the
//!   address space, not something this device should invent an answer for.
//!
//! # `MemAttrs::debug`, and why a read has anything to suppress
//!
//! Reading the port has no guest-visible effect — the answer is a constant —
//! so there is nothing for a debugger to disturb in the guest. What it *can*
//! disturb is the record of the detect: [`probes`](DebugConsole::probes) counts
//! how many times the guest asked, and a monitor that peeked at `0x402` while a
//! run was stopped would otherwise make it look as though the firmware had
//! asked once more than it did. A debug read therefore answers the same byte
//! and counts nothing, which is the contract in its narrowest useful form.
//!
//! A debug *write* is refused outright: it would put a byte into the guest's
//! log that the guest did not write.
//!
//! # Where the bytes go
//!
//! To a [`CharDevice`] named by the `port` property, the same seam a 16550's
//! transmitter uses — so the log is one more character stream the host can
//! attach a terminal to, pipe to a file, or read out of a `CharPort` in a test.
//! It is deliberately **not** the console the board's serial port is on: the
//! firmware writes both at once, and interleaving a `DEBUG()` log into a UEFI
//! shell's line editor would corrupt both. `machines/q35-uefi.machine` gives it
//! its own name, and
//!
//! ```console
//! rsemu run q35-uefi --capture debug=boot.log --flash0 … --for 1400s
//! ```
//!
//! is how a run keeps it. `--capture` rather than `--console debug`, because a
//! terminal session is paced to wall clock and a capture is not: the same log
//! costs 1 400 seconds of somebody's afternoon through a terminal and under two
//! minutes drained to a file. Every other port the board opened is drained and
//! discarded by that same loop, which is what keeps a 16550 nobody is watching
//! from filling its 64 KiB and holding `THRE` clear.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::realize::Instance;
use crate::machine::validate::ClassSchema;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "pc.debugcon";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much I/O space the port decodes: one byte.
///
/// `PcdDebugIoPort` is a single `UINT16` address and both accessors are
/// byte-wide, so there is no second register to decode and no mirroring to
/// describe.
pub const REGISTER_WINDOW_LEN: u64 = 1;

/// What a read answers: EDK II's `BOCHS_DEBUG_PORT_MAGIC`.
///
/// `DebugIoPortQemu.c` compares the byte it reads against exactly this, and
/// anything else means "no debug port here". It is a constant rather than a
/// property because the firmware's constant is not configurable either: a board
/// that answered something else would be a board with no debug console, which
/// is what leaving the port unmapped already says.
pub const MAGIC: u8 = 0xe9;

/// The character port a machine file gets if it names none.
const DEFAULT_PORT: &str = "debug";

/// What a snapshot carries, and nothing else.
///
/// Both counters are functions of what the *guest* did — a read the firmware
/// issued, a byte the firmware wrote — so they are the same on every host and
/// under every engine, which is what lets them into `Machine::state_hash`.
/// Whether the host was draining the far end of the port is emphatically not,
/// and [`dropped`](DebugConsole::dropped) is therefore not in here.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct State {
    /// How many times the guest has read the port — that is, how many times
    /// something asked whether a debug console is fitted.
    probes: u64,
    /// How many bytes the guest has written to it.
    written: u64,
}

/// The port, its counters, and the far end of the character stream.
struct Registers {
    state: Mutex<State>,
    /// Bytes the host would not take, counted but not kept.
    ///
    /// Derived rather than architectural: it depends on when the host drained
    /// the port, which is not the guest's business and not deterministic. Never
    /// serialized (`CLAUDE.md`, Devices, invariant 3).
    dropped: Mutex<u64>,
    /// Where the log goes.
    out: Arc<dyn CharDevice>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<in use>"),
        };
        s.finish_non_exhaustive()
    }
}

impl Registers {
    fn new(out: Arc<dyn CharDevice>) -> Registers {
        Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            dropped: Mutex::with_rank(LockRank::LEAF, 0),
            out,
        }
    }

    /// Answer the detect. `debug` suppresses the count and nothing else,
    /// because there is nothing else: the byte is a constant.
    fn read(&self, debug: bool) -> u8 {
        if !debug {
            self.state.lock().probes += 1;
        }
        MAGIC
    }

    /// One character of the log.
    ///
    /// The counter moves whether or not the host took the byte: it is what the
    /// *guest* wrote, and a snapshot that varied with the host's draining would
    /// not be a snapshot of the machine.
    fn write(&self, byte: u8) {
        self.state.lock().written += 1;
        // Outside the critical section — the re-entrancy contract — because a
        // `CharDevice` is a host object and this is a call out of the device.
        if !self.out.write_byte(byte) {
            *self.dropped.lock() += 1;
        }
    }
}

/// The one port.
#[derive(Debug)]
struct Portmap(Arc<Registers>);

impl MemOps for Portmap {
    fn read(&self, _offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [byte] = dst else {
            return Err(BusError::BadAccess);
        };
        *byte = self.0.read(attrs.debug);
        Ok(())
    }

    fn write(&self, _offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [byte] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write would put a character into the guest's own log that
            // the guest never wrote, which is precisely what `MemAttrs::debug`
            // exists to prevent.
            return Err(BusError::BadAccess);
        }
        self.0.write(*byte);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U8, Endian::Little)
    }
}

/// The hypervisor debug console.
#[derive(Debug)]
pub struct DebugConsole {
    regs: Arc<Registers>,
    port: RegionRef,
    /// The character port's name, kept for [`Debug`](fmt::Debug) and for the
    /// machine's own description of itself.
    name: String,
}

impl DebugConsole {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::Error::Property) if a property this
    /// class does not know was given, or one has the wrong type.
    pub fn new(props: &Props) -> Result<DebugConsole> {
        let mut r = props.reader();
        let name = r.or("port", String::from(DEFAULT_PORT))?;
        r.finish()?;
        let out = ports::attach(props, &name)?;
        Ok(DebugConsole::with_device(out, name))
    }

    /// Build one against a character device the caller already has.
    ///
    /// The unit-test and embedder door, and the same one
    /// [`Uart16550`](crate::dev::uart::ns16550::Uart16550) opens.
    #[must_use]
    pub fn with_device(out: Arc<dyn CharDevice>, name: impl Into<String>) -> DebugConsole {
        let regs = Arc::new(Registers::new(out));
        let port: RegionRef = Arc::new(Region::io(
            "pc.debugcon.regs",
            REGISTER_WINDOW_LEN,
            Arc::new(Portmap(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        DebugConsole {
            regs,
            port,
            name: name.into(),
        }
    }

    /// The character port this console writes to, by name.
    #[must_use]
    pub fn port_name(&self) -> &str {
        &self.name
    }

    /// How many times the guest has read the port looking for the magic byte.
    ///
    /// Non-zero is the evidence that the firmware ran `PlatformDebugLibIoPortDetect`
    /// and got an answer; zero after a boot means the log never had a chance.
    #[must_use]
    pub fn probes(&self) -> u64 {
        self.regs.state.lock().probes
    }

    /// How many bytes of log the guest has written.
    #[must_use]
    pub fn written(&self) -> u64 {
        self.regs.state.lock().written
    }

    /// How many of those the host would not take.
    ///
    /// Non-zero means the log is truncated because nobody was draining the
    /// character port fast enough — the diagnostic that keeps a short log from
    /// looking like a short boot.
    #[must_use]
    pub fn dropped(&self) -> u64 {
        *self.regs.dropped.lock()
    }
}

/// The `pc.debugcon` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "the hypervisor debug console: a byte-wide port answering 0xe9, at 0x402",
    properties: &[PropertySpec {
        name: "port",
        kind: ValueKind::Str,
        required: false,
        summary: "the character port the log goes to, by name (default \"debug\")",
    }],
    construct: |props| Ok(Box::new(DebugConsole::new(props)?)),
};

impl Device for DebugConsole {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The counters are a record of the run rather than machine state a
        // guest can see, but a reset starts the machine again and a firmware
        // that reboots re-runs the detect — so they go back to zero along with
        // everything else, and `probes` after a warm reset counts that boot's
        // detects rather than every boot's.
        *self.regs.state.lock() = State::default();
        *self.regs.dropped.lock() = 0;
    }

    fn flush(&self) -> Result<()> {
        // Whatever the backend is still holding, on its way out. A run that
        // ends mid-line must not lose the line.
        self.regs.out.flush();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.port)),
            _ => None,
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        w.write_u64(s.probes)?;
        w.write_u64(s.written)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let state = State {
            probes: r.read_u64()?,
            written: r.read_u64()?,
        };
        *self.regs.state.lock() = state;
        // `dropped` is derived and is not in the chunk; a restored machine has
        // dropped nothing yet, which is true of it.
        *self.regs.dropped.lock() = 0;
        Ok(())
    }
}

impl Instance for DebugConsole {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`](crate::core::Error::Config) if the name is claimed.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS_NAME`] so a machine description can instantiate it.
///
/// # Errors
///
/// [`Error::Config`](crate::core::Error::Config) if the name is bound twice.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(DebugConsole::new(props)?)))
}

/// What the validator should know about this class.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME).region("").region("regs").prop(
        crate::machine::validate::PropSchema::new("port", ValueKind::Str),
    )
}

#[cfg(test)]
mod tests;
