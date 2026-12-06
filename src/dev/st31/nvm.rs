//! The ST31 non-volatile memory and its controller, `st31.nvm`.
//!
//! # The arrays
//!
//! | Region | Address | Size | |
//! | --- | --- | --- | --- |
//! | `flash` | `0x0010_0000` | 320 KiB | user flash: OTP (`0x00`–`0x7F`), safe-state pages, then code and data. The `image` slot |
//! | `sys` | `0x0080_0000` | 28 KiB | the vendor read-only area (traceability) and system flash. The `sys-image` slot, or — without one — the stand-in [`sysarea`](super::sysarea) builds; read-only |
//! | `protected` | `0x0080_7000` | `0xF80` | read-protected: any access is a bad address (observed) |
//! | `otp` | `0x0080_7F80` | 128 B | vendor OTP: readable, programmable through the controller. The optional `otp-image` slot, erased (`0xFF`) without one |
//!
//! `docs/platforms/st31h320.md`, "Memory map" and "Flash". Flash is 64-byte pages,
//! erased to `0xFF`; programming can only clear bits.
//!
//! # The controller
//!
//! The registers at `0x4000_2400` are "driver-owned" in the hardware notes:
//! nothing documents them, and the vendor ROM's flash services are their only
//! client. The model below is what those services need, worked out from the
//! readable ROM's code (every step of it read from the disassembly of a
//! user-readable ROM dump; the bit names are ours):
//!
//! | Offset | Name | Reset | |
//! | --- | --- | --- | --- |
//! | `0x00` | `FCTL` | 0 | `[0]` program, `[1]` erase, `[3]` chained page write, `[4]` block (with erase), `[7]` unknown |
//! | `0x04` | `FSTAT` | `0x41` | `[6]` ready, `[3]`/`[7]`/`[9]` errors; writing 0 to bits 3, 5, 7, 8, 9 clears them |
//! | `0x08` | `FCFG` | `0x22` | timing/read mode; stored |
//! | `0x0C` | `NVM_PROTECT` | 0 | set-only sector protection (documented) |
//! | `0x10` | `FSOP` | `0x480` | a multi-sector scan firmware has not been seen to start |
//! | `0x14` | `FSRES` | 0 | its result |
//! | `0x18` | `FSADDR` | 0 | its start address |
//!
//! Reset values are what the ST31H320 reads at runtime (observed). `0x1C` is a
//! bad address (observed).
//!
//! The protocol is "mode bit, then an ordinary store":
//!
//! * with `FCTL[1]` (erase), a store anywhere in a page erases it to `0xFF` —
//!   the 256-byte block with `FCTL[4]`, the 32 KiB sector with `FAUX[7]`;
//! * with `FCTL[0]` (program), each byte stored is ANDed into flash;
//! * a store with neither is not a flash operation: it is reported as a bad
//!   address. (What silicon does is unknown; the ROM never does it.)
//!
//! Operations complete at once, so `FSTAT[6]` always reads 1 and the ROM's
//! wait callback returns on its first poll. No interrupt is raised: the ROM
//! masks IRQ 4 around every operation, and firmware has been seen to treat
//! any unexpected interrupt as fatal. The sector scan sets
//! `FSTAT[5]` ("done, clean") when started and is acknowledged by `FSOP[0]`.
//!
//! `FAUX`, at `0x4000_1400` outside the documented map, is a single register
//! the ROM sets bit 7 of around a sector erase and bit 4 of from a system-flash
//! helper; it is the `faux` region and is only stored.
//!
//! **Protection.** A store into the vendor area or system flash raises the
//! NVM-protect event (`nvm-err`, to `st31.sec`: `SEC_ICR.NVM_PROTECT_ERR`
//! and the reaction), as the notes' special-area table says; the
//! read-protected range is a bad address (observed). **Vendor OTP is
//! programmable** through the controller, against the notes' "user write: no"
//! (a G-family statement never tested on the ST31H320). The only evidence
//! either way is ST's system-flash routine at `0x0080_391B` (op 0, reached from
//! the service slot `0x0080_6EEC`): when the vendor-OTP state byte at
//! `0x0080_7FBC` reads `0x96` or `0xFF` it calls the ROM's program-byte writer
//! on `0x0080_7FBD`. That shows the vendor
//! code *attempts* the write in some life-cycle states, not that silicon
//! accepts it. The path exists only with the vendor system-area image (the
//! stand-in's slot returns 0), and the firmware observed calling it does so
//! only on a recovery path and ignores the result.
//!
//! **Not modelled**: encryption and EDC (invisible to software that does not
//! corrupt flash), the user OTP's erase protection and `NVM_PROTECT`
//! enforcement (the ROM checks ranges in software before every operation),
//! wear, timing.
//!
//! # Loader door
//!
//! A debug write to an array is a direct poke, as rsemu's `st.flash` does.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, Mapping, MemAttrs, MemOps, MemResult, Perms, RamStore, Region, RegionRef,
    RomStore, RomWrite,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

use super::common::{self, Common};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.nvm";
const STATE_VERSION: u32 = 1;

/// The controller window.
pub const REGISTER_BYTES: u64 = 0x1c;
/// User flash size on the ST31H320.
pub const FLASH_BYTES: u64 = 320 * 1024;
/// The vendor area and system flash.
pub const SYS_BYTES: u64 = 0x7000;
/// The read-protected hole.
pub const PROTECTED_BYTES: u64 = 0xf80;
/// Vendor OTP.
pub const OTP_BYTES: u64 = 0x80;
/// A page.
pub const PAGE: u64 = 64;

const FCTL_PROGRAM: u32 = 1 << 0;
const FCTL_ERASE: u32 = 1 << 1;
const FCTL_BLOCK: u32 = 1 << 4;
const FSTAT_READY: u32 = 1 << 6;
const FSTAT_W0C: u32 = 0x3a8;
const FSOP_ACK: u32 = 1 << 0;
const FSOP_START: u32 = 1 << 5;
const FAUX_SECTOR: u32 = 1 << 7;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    fctl: u32,
    fstat: u32,
    fcfg: u32,
    protect: u32,
    fsop: u32,
    fsaddr: u32,
    faux: u32,
}

impl Default for State {
    fn default() -> State {
        State {
            fctl: 0,
            fstat: 0x41,
            fcfg: 0x22,
            protect: 0,
            fsop: 0x480,
            fsaddr: 0,
            faux: 0,
        }
    }
}

struct Shared {
    common: Arc<Common>,
    state: Mutex<State>,
    flash: Arc<RamStore>,
    otp: Mutex<Vec<u8>>,
    /// The NVM-protect event output.
    nvm_err: Mutex<Option<crate::core::wire::WireSource>>,
}

impl Shared {
    /// A program/erase of a protected area: `NVM_PROTECT_ERR` and the
    /// reaction, through `st31.sec`. Never with a lock held.
    fn protect_error(&self) {
        let src = self.nvm_err.lock().clone();
        if let Some(src) = src {
            src.pulse(crate::core::wire::Level::High);
        }
    }
}

/// Stores into the vendor area and system flash: read-only to user code.
struct SysWrite(Arc<Shared>);

impl fmt::Debug for SysWrite {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SysWrite").finish_non_exhaustive()
    }
}

impl MemOps for SysWrite {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0xff);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.0.protect_error();
        Ok(())
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared").finish_non_exhaustive()
    }
}

impl Shared {
    /// What a store at `offset` of an array of `len` bytes does, given the
    /// controller's mode: `Some((base, len))` to erase, `None` to program,
    /// `Err` when it is no flash operation at all.
    fn mode(&self, offset: u64) -> core::result::Result<Option<(u64, u64)>, ()> {
        let st = self.state.lock();
        if st.fctl & FCTL_ERASE != 0 {
            let unit = if st.faux & FAUX_SECTOR != 0 {
                0x8000
            } else if st.fctl & FCTL_BLOCK != 0 {
                0x100
            } else {
                PAGE
            };
            Ok(Some((offset & !(unit - 1), unit)))
        } else if st.fctl & FCTL_PROGRAM != 0 {
            Ok(None)
        } else {
            Err(())
        }
    }

    fn read_reg(&self, offset: u64) -> Option<u32> {
        let st = self.state.lock();
        Some(match offset {
            0x00 => st.fctl,
            0x04 => st.fstat | FSTAT_READY,
            0x08 => st.fcfg,
            0x0c => st.protect,
            0x10 => st.fsop,
            0x14 => 0,
            0x18 => st.fsaddr,
            _ => return None,
        })
    }

    fn write_reg(&self, offset: u64, value: u32) -> bool {
        let mut st = self.state.lock();
        match offset {
            0x00 => st.fctl = value & 0xff,
            0x04 => st.fstat &= value | !FSTAT_W0C,
            0x08 => st.fcfg = value & 0xff,
            0x0c => st.protect |= value & 0xffff,
            0x10 => {
                let rising = value & !st.fsop;
                if rising & FSOP_START != 0 {
                    st.fstat = (st.fstat | (1 << 5)) & !(1 << 8);
                }
                if rising & FSOP_ACK != 0 {
                    st.fstat &= !((1 << 5) | (1 << 9));
                }
                st.fsop = value & 0x7ff;
            }
            0x14 => {}
            0x18 => st.fsaddr = value,
            _ => return false,
        }
        true
    }
}

/// The controller registers.
struct Regs(Arc<Shared>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        match self.0.read_reg(offset) {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.0.common.refuse(Some(dst), attrs),
        }
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        if self.0.write_reg(offset, common::word(src)) {
            Ok(())
        } else {
            self.0.common.refuse(None, attrs)
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// `FAUX` at `0x4000_1400`.
struct Faux(Arc<Shared>);

impl fmt::Debug for Faux {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Faux").finish_non_exhaustive()
    }
}

impl MemOps for Faux {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        common::put(dst, self.0.state.lock().faux);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.0.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        self.0.state.lock().faux = common::word(src) & 0xff;
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The write side of user flash: every store goes through the controller.
struct Program(Arc<Shared>);

impl fmt::Debug for Program {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Program").finish_non_exhaustive()
    }
}

impl MemOps for Program {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        self.0.flash.read_at(offset, dst)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return self.0.flash.write_at(offset, src);
        }
        match self.0.mode(offset) {
            Ok(Some((base, len))) => {
                let len = len.min(FLASH_BYTES - base);
                self.0.flash.fill(base, len, 0xff)
            }
            Ok(None) => {
                let mut cur = alloc::vec![0u8; src.len()];
                self.0.flash.read_at(offset, &mut cur)?;
                for (c, s) in cur.iter_mut().zip(src) {
                    *c &= *s;
                }
                self.0.flash.write_at(offset, &cur)
            }
            Err(()) => self.0.common.refuse(None, attrs),
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// Vendor OTP: readable, programmed through the controller.
struct Otp(Arc<Shared>);

impl fmt::Debug for Otp {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Otp").finish_non_exhaustive()
    }
}

impl MemOps for Otp {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let otp = self.0.otp.lock();
        let at = offset as usize;
        dst.copy_from_slice(&otp[at..at + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let mode = self.0.mode(offset);
        let mut otp = self.0.otp.lock();
        let at = offset as usize;
        match (attrs.debug, mode) {
            (true, _) => otp[at..at + src.len()].copy_from_slice(src),
            // One-time: programming clears bits, nothing erases.
            (false, Ok(None)) => {
                for (c, s) in otp[at..at + src.len()].iter_mut().zip(src) {
                    *c &= *s;
                }
            }
            _ => {
                drop(otp);
                return self.0.common.refuse(None, attrs);
            }
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The read-protected hole.
struct Protected(Arc<Common>);

impl fmt::Debug for Protected {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Protected").finish_non_exhaustive()
    }
}

impl MemOps for Protected {
    fn read(&self, _offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.0.refuse(Some(dst), attrs)
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        self.0.refuse(None, attrs)
    }
}

/// The ST31 NVM: user flash, the vendor areas and the flash controller.
#[derive(Debug)]
pub struct Nvm {
    shared: Arc<Shared>,
    regs: RegionRef,
    faux: RegionRef,
    flash: RegionRef,
    sys: RegionRef,
    protected: RegionRef,
    otp: RegionRef,
}

impl Nvm {
    /// Validate `props` and build the NVM.
    ///
    /// # Errors
    ///
    /// A missing `sys-image`, an image of the wrong size, an unknown property.
    pub fn new(props: &Props) -> Result<Nvm> {
        let mut r = props.reader();
        let flash = r
            .optional_media("image")?
            .filter(|m| !m.is_empty())
            .map(|m| m.to_bytes());
        let sys = r
            .optional_media("sys-image")?
            .filter(|m| !m.is_empty())
            .map(|m| m.to_bytes());
        let otp = r
            .optional_media("otp-image")?
            .filter(|m| !m.is_empty())
            .map(|m| m.to_bytes());
        let seed: u64 = r.or("seed", 1u64)?;
        r.finish()?;
        let sys = match sys {
            Some(image) => image.to_vec(),
            None => super::sysarea::build(seed),
        };
        Nvm::build(flash.as_deref(), &sys, otp.as_deref())
    }

    /// Build one from its images. Missing user flash or OTP is erased.
    ///
    /// # Errors
    ///
    /// An image larger than its array, or a system image that is not 28 KiB.
    pub fn build(flash: Option<&[u8]>, sys: &[u8], otp: Option<&[u8]>) -> Result<Nvm> {
        if sys.len() as u64 != SYS_BYTES {
            return Err(Error::Property(alloc::format!(
                "the ST31 system image is {SYS_BYTES} bytes (0x0080_0000-0x0080_6FFF), not {}",
                sys.len()
            )));
        }
        let store = Arc::new(RamStore::try_new(FLASH_BYTES)?);
        store
            .fill(0, FLASH_BYTES, 0xff)
            .map_err(|_| Error::Property("flash".into()))?;
        if let Some(image) = flash {
            if image.len() as u64 > FLASH_BYTES {
                return Err(Error::Property(alloc::format!(
                    "the user flash image is {} bytes, more than the {FLASH_BYTES} the part has",
                    image.len()
                )));
            }
            store
                .write_at(0, image)
                .map_err(|_| Error::Property("flash".into()))?;
        }
        let mut otp_bytes = alloc::vec![0xffu8; OTP_BYTES as usize];
        if let Some(image) = otp {
            if image.len() as u64 > OTP_BYTES {
                return Err(Error::Property(
                    "the vendor OTP image is more than 128 bytes".into(),
                ));
            }
            otp_bytes[..image.len()].copy_from_slice(image);
        }
        let shared = Arc::new(Shared {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            flash: Arc::clone(&store),
            otp: Mutex::with_rank(LockRank::DEVICE, otp_bytes),
            nvm_err: Mutex::with_rank(LockRank::WIRE, None),
        });
        let regs = Arc::new(Region::io(
            "nvm.regs",
            REGISTER_BYTES,
            Arc::new(Regs(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let faux = Arc::new(Region::io(
            "nvm.faux",
            4,
            Arc::new(Faux(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let read_side: RegionRef = Arc::new(Region::ram("nvm.flash.array", store));
        let write_side: RegionRef = Arc::new(Region::io(
            "nvm.flash.program",
            FLASH_BYTES,
            Arc::new(Program(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let flash: RegionRef = Arc::new(Region::container(
            "nvm.flash",
            FLASH_BYTES,
            alloc::vec![
                Mapping::new(read_side, 0).with_perms(Perms::RX),
                Mapping::new(write_side, 0).with_perms(Perms::WRITE),
            ],
        ));
        let sys_read: RegionRef = Arc::new(Region::rom(
            "nvm.sys.array",
            Arc::new(RomStore::from_slice(sys)),
            RomWrite::Ignore,
        ));
        let sys_write: RegionRef = Arc::new(Region::io(
            "nvm.sys.protect",
            SYS_BYTES,
            Arc::new(SysWrite(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let sys: RegionRef = Arc::new(Region::container(
            "nvm.sys",
            SYS_BYTES,
            alloc::vec![
                Mapping::new(sys_read, 0).with_perms(Perms::RX),
                Mapping::new(sys_write, 0).with_perms(Perms::WRITE),
            ],
        ));
        let protected = Arc::new(Region::io(
            "nvm.protected",
            PROTECTED_BYTES,
            Arc::new(Protected(Arc::clone(&shared.common))) as Arc<dyn MemOps>,
        ));
        let otp = Arc::new(Region::io(
            "nvm.otp",
            OTP_BYTES,
            Arc::new(Otp(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        Ok(Nvm {
            shared,
            regs,
            faux,
            flash,
            sys,
            protected,
            otp,
        })
    }

    /// The user flash, as it stands.
    #[must_use]
    pub fn flash_bytes(&self) -> Vec<u8> {
        let mut v = alloc::vec![0u8; FLASH_BYTES as usize];
        let _ = self.shared.flash.read_at(0, &mut v);
        v
    }

    /// Overwrite user flash at `offset` (a loader's or a test's door).
    ///
    /// # Errors
    ///
    /// Past the end of flash.
    pub fn poke_flash(&self, offset: u64, bytes: &[u8]) -> MemResult {
        self.shared.flash.write_at(offset, bytes)
    }
}

impl Device for Nvm {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The arrays are non-volatile; the controller, NVM_PROTECT included
        // (POR/RST 0x0000 in the register map), goes back to its reset state.
        *self.shared.state.lock() = State::default();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.shared.state.lock();
        for v in [
            st.fctl, st.fstat, st.fcfg, st.protect, st.fsop, st.fsaddr, st.faux,
        ] {
            w.write_u32(v)?;
        }
        w.write_bytes(&self.flash_bytes())?;
        w.write_bytes(&self.shared.otp.lock())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let st = State {
            fctl: r.read_u32()?,
            fstat: r.read_u32()?,
            fcfg: r.read_u32()?,
            protect: r.read_u32()?,
            fsop: r.read_u32()?,
            fsaddr: r.read_u32()?,
            faux: r.read_u32()?,
        };
        let flash = r.read_bytes()?;
        let otp = r.read_bytes()?;
        if flash.len() as u64 != FLASH_BYTES || otp.len() as u64 != OTP_BYTES {
            return Err(Error::State(
                "snapshot has an ST31 NVM of the wrong size".into(),
            ));
        }
        self.shared
            .flash
            .write_at(0, flash)
            .map_err(|_| Error::State("flash".into()))?;
        self.shared.otp.lock().copy_from_slice(otp);
        *self.shared.state.lock() = st;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        Some(Arc::clone(match name {
            "" | "regs" => &self.regs,
            "faux" => &self.faux,
            "flash" => &self.flash,
            "sys" => &self.sys,
            "protected" => &self.protected,
            "otp" => &self.otp,
            _ => return None,
        }))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "nvm-err" {
            *self.shared.nvm_err.lock() = Some(source);
            return Ok(());
        }
        common::ok_or_unknown(self.shared.common.connect(port, &source), port, CLASS_NAME)
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let weak = Arc::downgrade(&self.shared);
        Common::sink(
            &self.shared.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(shared) = weak.upgrade() {
                    *shared.state.lock() = State::default();
                }
            })),
        )
    }
}

impl Instance for Nvm {}

/// The `st31.nvm` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 user flash, vendor area, vendor OTP and the flash controller the ROM drives",
    properties: &[
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "the user flash, 0x0010_0000-0x0014_FFFF (erased if absent)",
        },
        PropertySpec {
            name: "sys-image",
            kind: ValueKind::Media,
            required: false,
            summary: "the vendor area and system flash, 0x0080_0000-0x0080_6FFF (a stand-in without it)",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "what the stand-in system area's serial number is drawn from (default 1)",
        },
        PropertySpec {
            name: "otp-image",
            kind: ValueKind::Media,
            required: false,
            summary: "vendor OTP, 0x0080_7F80-0x0080_7FFF (erased if absent)",
        },
    ],
    construct: |props| Ok(Box::new(Nvm::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Nvm::new(props)?)))
}

/// What the validator should know about `st31.nvm`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("image", ValueKind::Media))
            .prop(PropSchema::new("sys-image", ValueKind::Media))
            .prop(PropSchema::new("seed", ValueKind::Uint))
            .prop(PropSchema::new("otp-image", ValueKind::Media))
            .region("")
            .region("regs")
            .region("faux")
            .region("flash")
            .region("sys")
            .region("protected")
            .region("otp")
            .port("nvm-err", crate::machine::validate::PortDir::Out),
        false,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nvm() -> Nvm {
        Nvm::build(None, &[0u8; SYS_BYTES as usize], None).unwrap()
    }

    fn reg(n: &Nvm, off: u64, v: u32) {
        Regs(Arc::clone(&n.shared))
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn store(n: &Nvm, off: u64, bytes: &[u8]) {
        Program(Arc::clone(&n.shared))
            .write(off, bytes, MemAttrs::DEFAULT)
            .unwrap();
    }

    /// The ROM's page program, then page and block erase, in the order the
    /// readable ROM's flash services drive the controller.
    #[test]
    fn a_snapshot_round_trips() {
        let n = nvm();
        reg(&n, 0x00, FCTL_PROGRAM);
        store(&n, 0x140, &0x1234_5678u32.to_le_bytes());
        reg(&n, 0x00, 0);
        reg(&n, 0x08, 0x23);
        crate::dev::st31::common::assert_round_trip(&n, &nvm());
    }

    #[test]
    fn program_and_erase_as_the_rom_does() {
        let n = nvm();
        reg(&n, 0x00, FCTL_PROGRAM);
        reg(&n, 0x00, FCTL_PROGRAM | 8);
        store(&n, 0x140, &0x1234_5678u32.to_le_bytes());
        store(&n, 0x144, &[0x0f]);
        reg(&n, 0x00, FCTL_PROGRAM);
        reg(&n, 0x00, 0);
        let f = n.flash_bytes();
        assert_eq!(&f[0x140..0x146], &[0x78, 0x56, 0x34, 0x12, 0x0f, 0xff]);
        // Programming only clears bits.
        reg(&n, 0x00, FCTL_PROGRAM);
        store(&n, 0x140, &[0xff, 0x00]);
        reg(&n, 0x00, 0);
        assert_eq!(&n.flash_bytes()[0x140..0x142], &[0x78, 0x00]);
        // Page erase from an unaligned address.
        reg(&n, 0x00, FCTL_ERASE);
        store(&n, 0x145, &[0]);
        reg(&n, 0x00, 0);
        assert!(n.flash_bytes()[0x140..0x180].iter().all(|&b| b == 0xff));
        // Block erase.
        n.poke_flash(0x200, &[0; 0x100]).unwrap();
        reg(&n, 0x00, FCTL_ERASE | FCTL_BLOCK);
        store(&n, 0x2c0, &[0]);
        reg(&n, 0x00, 0);
        assert!(n.flash_bytes()[0x200..0x300].iter().all(|&b| b == 0xff));
    }

    #[test]
    fn fstat_is_always_ready_and_its_errors_clear_on_zero() {
        let n = nvm();
        let regs = Regs(Arc::clone(&n.shared));
        let mut b = [0u8; 4];
        regs.read(0x04, &mut b, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u32::from_le_bytes(b), 0x41);
        n.shared.state.lock().fstat |= 0x288;
        reg(&n, 0x04, !0x288);
        regs.read(0x04, &mut b, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u32::from_le_bytes(b) & 0x288, 0);
    }
}
