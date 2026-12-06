//! The ST31's core, `st31.core`: rsemu's SC000 with the vendor code that is
//! not in the machine handled in Rust.
//!
//! Two places in the ST31 map hold vendor code a board may not have an image
//! of, and that the firmware enters anyway:
//!
//! * **the hidden boot ROM**, which the ROM vector table sends every reset to
//!   (`0x0004_2081`) and which nobody can read;
//! * **the system-area service table** at `0x0080_6E90`, 25 four-byte entry
//!   points through which firmware erases and programs its flash
//!   (`docs/platforms/st31h320.md`, "Vendor services") — when the board
//!   has no image of the system area ([`sysarea`](super::sysarea)).
//!
//! Rather than putting code of our own there, which would be an
//! implementation of ST's routines in their instruction set, those entry
//! points hold a branch-to-self (`b .`, the only instruction either stand-in
//! contains), and this class — which **is** rsemu's `cpu.arm.v7m`, every
//! property, pin and behaviour forwarded — checks after each run slice
//! whether the core is sitting on one of them. If it is, the service runs
//! here, in Rust, against the core's registers and the machine's bus, and the
//! core is sent on: to the caller (`lr`) with the result in `r0`, or, for the
//! reset entry, to the user code.
//!
//! A core that reaches a trap spins on it until its slice ends, so a service
//! takes up to one slice of virtual time; the vendor routines take time too.
//! Nothing traps unless the instruction at the entry point is the stand-in's
//! `b .`: with the vendor's system-area image in place its real table runs.
//!
//! # The services
//!
//! **Reset** (`0x0004_2080`): zero `0x2000_0000`–`0x2000_027F` and install
//! the values the vendor loader leaves for the ROM flash driver (`[0x70] =
//! 0xB5`, `[0x60..0x68] = -1`, `[0x1C4] = 0x0010_0000`, `[0x1C8] =
//! 0x0010_007F`; harmless without the vendor ROM, needed with it), then
//! enter the user code at `0x0010_0100` with the stack pointer the vector
//! table gave. The NMI entry (`0x0004_2084`) is left spinning: firmware that
//! takes NMIs installs its own vector table first.
//!
//! **System-area slots** (vendor convention: arguments in `r0`–`r2`, status
//! in `r0`, 0 for success; `0x80` for a target outside user flash, as the
//! vendor's range-checked wrappers answer):
//!
//! | Entry | Service |
//! | --- | --- |
//! | `0x0080_6E9C` | erase the 64-byte page holding `r0` |
//! | `0x0080_6EA0` | erase the 256-byte block holding `r0` |
//! | `0x0080_6EA4` | erase the 32 KiB sector holding `r0` |
//! | `0x0080_6EA8` | program `r1` bytes at `r2` from `r0` (zeros if `r0` = 0) |
//! | `0x0080_6EAC` | program the 64-byte page holding `r1` from `r0` |
//! | `0x0080_6EB0` | program the word `r0` at `r1` |
//! | `0x0080_6EB4` | program the byte `r0` at `r1` |
//! | every other slot | nothing to do: return 0 ("ready, no error") |
//!
//! Erasing and programming go through the modelled flash controller exactly
//! as the ROM drives it — the mode bit in `FCTL` (`0x4000_2400`), an ordinary
//! store, the mode bit cleared — so `st31.nvm` applies its own rules.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::sched::{Budget, Consumed, TickCursor};
use crate::core::space::MemAttrs;
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::core::value::Width;
use crate::core::wire::{WireId, WireSource};
use crate::cpu::arm::v7m::ArmV7m;
use crate::machine::validate::ClassSchema;
use crate::machine::{BindCtx, Instance};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.core";

/// The instruction a stand-in entry point holds: `b .`.
pub const SPIN: u16 = 0xe7fe;

/// The hidden reset entry (the vector's target, less the Thumb bit).
pub const RESET_ENTRY: u32 = 0x0004_2080;
/// The user code entry point.
pub const USER_ENTRY: u32 = 0x0010_0100;
/// The first system-area service slot.
pub const SLOTS: u32 = 0x0080_6e90;
/// How many service slots there are.
pub const SLOT_COUNT: u32 = 25;

const FCTL: u64 = 0x4000_2400;
const FAUX: u64 = 0x4000_1400;
const FLASH_START: u32 = 0x0010_0000;
const FLASH_END: u32 = 0x0015_0000;

/// The ST31 core: rsemu's ARMv7-M core plus the stand-in services.
#[derive(Debug)]
pub struct Core {
    inner: Arc<ArmV7m>,
}

impl Core {
    /// Build the core from the same properties `cpu.arm.v7m` takes.
    ///
    /// # Errors
    ///
    /// Whatever the core refuses.
    pub fn new(props: &Props) -> Result<Core> {
        Ok(Core {
            inner: Arc::new(ArmV7m::from_props(props)?),
        })
    }

    /// The wrapped core.
    #[must_use]
    pub fn inner(&self) -> &Arc<ArmV7m> {
        &self.inner
    }

    fn read(&self, addr: u32, width: Width) -> Option<u32> {
        let space = self.inner.space()?;
        space
            .read(u64::from(addr), width, MemAttrs::DEFAULT)
            .ok()
            .map(|v| v as u32)
    }

    fn write(&self, addr: u64, width: Width, value: u32) {
        if let Some(space) = self.inner.space() {
            let _ = space.write(addr, width, u64::from(value), MemAttrs::DEFAULT);
        }
    }

    /// If the core sits on a stand-in entry point, run its service.
    fn service(&self) {
        let pc = self.inner.pc() & !1;
        let is_slot = (SLOTS..SLOTS + 4 * SLOT_COUNT).contains(&pc) && pc.is_multiple_of(4);
        if pc != RESET_ENTRY && !is_slot {
            return;
        }
        // Only a stand-in's `b .` is ours to answer. A debug read: an
        // ordinary data read of the hidden ROM is a bad address.
        let here = self
            .inner
            .space()
            .and_then(|s| s.read(u64::from(pc), Width::U16, MemAttrs::DEBUG).ok());
        if here != Some(u64::from(SPIN)) {
            return;
        }
        if pc == RESET_ENTRY {
            self.reset_service();
            return;
        }
        let r = |n: u8| self.inner.reg(n);
        let status = match pc {
            0x0080_6e9c => self.erase(r(0), 64, 2, false),
            0x0080_6ea0 => self.erase(r(0), 256, 0x12, false),
            0x0080_6ea4 => self.erase(r(0), 0x8000, 2, true),
            0x0080_6ea8 => self.program(Source::Memory(r(0)), r(1), r(2)),
            0x0080_6eac => self.program(Source::Memory(r(0)), 64, r(1) & !63),
            0x0080_6eb0 => self.program(Source::Bytes(r(0).to_le_bytes().to_vec()), 4, r(1)),
            0x0080_6eb4 => self.program(Source::Bytes(alloc::vec![r(0) as u8]), 1, r(1)),
            _ => 0,
        };
        self.inner.set_reg(0, status);
        self.inner.set_pc(self.inner.reg(14) & !1);
    }

    fn reset_service(&self) {
        for a in (0x2000_0000u64..0x2000_0280).step_by(4) {
            self.write(a, Width::U32, 0);
        }
        self.write(0x2000_0070, Width::U32, 0xb5);
        for a in [0x2000_0060u64, 0x2000_0064, 0x2000_0068] {
            self.write(a, Width::U32, u32::MAX);
        }
        self.write(0x2000_01c4, Width::U32, FLASH_START);
        self.write(0x2000_01c8, Width::U32, FLASH_START + 0x7f);
        self.inner.set_pc(USER_ENTRY);
    }

    fn in_flash(start: u32, len: u32) -> bool {
        start >= FLASH_START && u64::from(start) + u64::from(len) <= u64::from(FLASH_END)
    }

    fn erase(&self, addr: u32, unit: u32, mode: u32, sector: bool) -> u32 {
        let base = addr & !(unit - 1);
        if !Core::in_flash(base, unit) {
            return 0x80;
        }
        if sector {
            self.write(FAUX, Width::U32, 0x80);
        }
        self.write(FCTL, Width::U32, mode);
        self.write(u64::from(base), Width::U8, 0);
        self.write(FCTL, Width::U32, 0);
        if sector {
            self.write(FAUX, Width::U32, 0);
        }
        0
    }

    fn program(&self, src: Source, len: u32, dst: u32) -> u32 {
        if !Core::in_flash(dst, len) {
            return 0x80;
        }
        let bytes: Vec<u8> = match src {
            Source::Bytes(b) => b,
            Source::Memory(0) => alloc::vec![0; len as usize],
            Source::Memory(at) => (0..len)
                .map(|i| self.read(at.wrapping_add(i), Width::U8).unwrap_or(0) as u8)
                .collect(),
        };
        self.write(FCTL, Width::U32, 1);
        for (i, b) in bytes.iter().enumerate() {
            self.write(u64::from(dst) + i as u64, Width::U8, u32::from(*b));
        }
        self.write(FCTL, Width::U32, 0);
        0
    }
}

enum Source {
    Memory(u32),
    Bytes(Vec<u8>),
}

impl Device for Core {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn set_spin_detector(
        &self,
        cpu: u32,
        detector: Option<Arc<crate::core::spin::Detector>>,
    ) -> bool {
        self.inner.set_spin_detector(cpu, detector)
    }

    fn exceptions(&self) -> Option<Vec<crate::core::trace::ExceptionCount>> {
        self.inner.exceptions()
    }

    fn attach_cursor(&self, cursor: TickCursor) {
        Device::attach_cursor(&*self.inner, cursor);
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.inner.realize(ctx)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        self.inner.connect(port, source)
    }

    fn announce(&self, port: &str) {
        self.inner.announce(port);
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        self.inner.sink(port, sources)
    }

    fn reset(&self, kind: ResetKind) {
        self.inner.reset(kind);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.inner.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.inner.load(r)
    }

    fn is_runnable(&self) -> bool {
        self.inner.is_runnable()
    }

    fn run_parked(&self) -> Option<u64> {
        self.inner.run_parked()
    }

    fn run(&self, budget: Budget) -> Consumed {
        let consumed = Device::run(&*self.inner, budget);
        self.service();
        consumed
    }
}

impl Instance for Core {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        self.inner.bind(ctx)
    }
}

/// The `st31.core` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "ST31 SC000 core: cpu.arm.v7m with the stand-in vendor entry points serviced in Rust",
    properties: &[],
    construct: |props| Ok(Box::new(Core::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Core::new(props)?)))
}

/// What the validator should know about `st31.core`: everything
/// `cpu.arm.v7m` takes.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut s = crate::cpu::arm::v7m::schema();
    s.class = alloc::string::String::from(CLASS_NAME);
    s
}
