//! The RP2350 boot RAM (`BOOTRAM`, datasheet §4.3).
//!
//! 1 kB of SRAM on the APB segment that the boot ROM keeps its stack, its
//! "always" block and the XIP setup stub in, plus a handful of registers on
//! the same endpoint:
//!
//! | Offset | What | |
//! | --- | --- | --- |
//! | `0x000..0x3ff` | the RAM | memory, see below |
//! | `0x800`, `0x804` | `WRITE_ONCE0/1` | a write ORs in; only a reset clears |
//! | `0x808` | `BOOTLOCK_STAT` | bit *n* set = lock *n* unclaimed. Resets to `0xff` |
//! | `0x80c..0x828` | `BOOTLOCK0..7` | read = try to claim (`1 << n`, or 0 if taken); write = release |
//!
//! and the whole 4 kB again at `+0x1000` (XOR), `+0x2000` (SET) and `+0x3000`
//! (CLR), as on every RP2350 block (§2.1.3).
//!
//! # The RAM is memory, not an IO register
//!
//! §2.1.5 says an IO register ignores the access width and sees a narrow
//! write replicated across all 32 bits. Boot RAM cannot work that way, and
//! the boot ROM is the evidence: it keeps a 32-bit `boot_diagnostic` word as
//! two 16-bit halves, one per flash slot, and sets bits in *one half* with a
//! halfword store through the SET alias (`strh` to `0x400e235c` for slot 0,
//! `0x400e235e` for slot 1 — `varm_flash_boot.c`, `ctx->diagnostic++`). Under
//! replication every such store would mark both slots. So here a write to the
//! RAM, through any alias, touches **only the bytes addressed**: the alias
//! operation is applied byte lane by byte lane. The registers at `0x800` are
//! IO registers and do follow §2.1.5.
//!
//! # Speed
//!
//! The ROM runs its whole boot path with the stack in this RAM and reads the
//! "always" block with ordinary loads, so the un-aliased RAM is a real RAM
//! region laid over the device's IO aperture: a plain access never reaches
//! this module. Only the aliases and the registers are calls.
//!
//! # Resets
//!
//! The RAM's contents survive a warm reset and are zeroed at power-on. That
//! is what the ROM's own logic assumes: it re-initialises its "always" block
//! only when `WATCHDOG.REASON` says the chip powered up, and keeps it across
//! a watchdog reboot. (Silicon powers up with noise in it; zero is this
//! model's deterministic stand-in.) The registers reset on every kind — "once
//! a bit is set, it can only be cleared by a reset".
//!
//! # Not modelled
//!
//! * **Secure-only access.** Boot RAM is hardwired Secure/Machine-mode only;
//!   every access is answered here.
//! * **Execution.** Nothing stops a fetch, where the silicon has no fetch
//!   port to this bus segment at all.
//! * `0x400..0x7ff` and everything above `BOOTLOCK7` read zero and ignore
//!   writes. `BOOTLOCK_STAT` is listed RW; writes to it are ignored here, as
//!   with the SIO spinlock status it is modelled on.
//! * `WRITE_ONCE` through the CLR alias is ignored (nothing but a reset
//!   clears a bit); through the other three the data is ORed in.
//!
//! Sources: the RP2350 datasheet §4.3 and §2.1.3/§2.1.5; pico-sdk
//! `hardware/regs/bootram.h` (BSD-3-Clause); pico-bootrom-rp2350
//! (BSD-3-Clause) for how the ROM uses the block. No emulator source of any
//! licence was consulted.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{
    AccessConstraints, Mapping, MemAttrs, MemOps, MemResult, RamStore, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::machine::Instance;
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "rp.bootram";
const STATE_VERSION: u32 = 1;

/// How many bytes of RAM there are.
pub const RAM_BYTES: u64 = 0x400;

const WRITE_ONCE0: u64 = 0x800;
const WRITE_ONCE1: u64 = 0x804;
const BOOTLOCK_STAT: u64 = 0x808;
const BOOTLOCK0: u64 = 0x80c;
const BOOTLOCK7: u64 = 0x828;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct State {
    write_once: [u32; 2],
    /// Bit *n* set = boot lock *n* is claimed.
    claimed: u8,
}

#[derive(Debug)]
struct Registers {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    state: Mutex<State>,
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let mut state = self.state.lock();
        Ok(match offset {
            WRITE_ONCE0 => state.write_once[0],
            WRITE_ONCE1 => state.write_once[1],
            BOOTLOCK_STAT => u32::from(!state.claimed),
            BOOTLOCK0..=BOOTLOCK7 => {
                let bit = 1u8 << ((offset - BOOTLOCK0) / 4);
                if state.claimed & bit != 0 {
                    0
                } else {
                    // A debugger sees what a claim would return and takes
                    // nothing.
                    if !attrs.debug {
                        state.claimed |= bit;
                    }
                    u32::from(bit)
                }
            }
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        let mut state = self.state.lock();
        match offset {
            WRITE_ONCE0 | WRITE_ONCE1 if op != AliasOp::Clear => {
                state.write_once[((offset - WRITE_ONCE0) / 4) as usize] |= wdata;
            }
            // Any write releases, whatever the data and the alias.
            BOOTLOCK0..=BOOTLOCK7 => state.claimed &= !(1u8 << ((offset - BOOTLOCK0) / 4)),
            _ => {}
        }
        Ok(())
    }
}

/// The whole 16 kB aperture as a call: the RAM through its aliases, byte
/// lane by byte lane, and the registers through [`Aliased`].
#[derive(Debug)]
struct Aperture {
    ram: Arc<RamStore>,
    regs: Aliased<Registers>,
}

impl MemOps for Aperture {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let (reg, _) = AliasOp::split(offset);
        if reg >= RAM_BYTES {
            return self.regs.read(offset, dst, attrs);
        }
        if (offset & 3) as usize + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        self.ram.read_at(reg, dst)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let (reg, op) = AliasOp::split(offset);
        if reg >= RAM_BYTES {
            return self.regs.write(offset, src, attrs);
        }
        if (offset & 3) as usize + src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let mut bytes = [0u8; 4];
        let bytes = &mut bytes[..src.len()];
        self.ram.read_at(reg, bytes)?;
        for (old, new) in bytes.iter_mut().zip(src) {
            *old = op.apply(u32::from(*old), u32::from(*new)) as u8;
        }
        self.ram.write_at(reg, bytes)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The RP2350 boot RAM.
#[derive(Debug)]
pub struct BootRam {
    ram: Arc<RamStore>,
    regs: Arc<Registers>,
    region: RegionRef,
}

impl BootRam {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property
    /// was given: this class takes none.
    pub fn new(props: &Props) -> Result<BootRam> {
        props.reader().finish()?;
        let ram = Arc::new(RamStore::try_new(RAM_BYTES)?);
        let regs = Arc::new(Registers {
            strobes: Strobes::new(),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
        });
        let aperture = Region::io(
            "bootram.io",
            BLOCK_BYTES,
            Arc::new(Aperture {
                ram: Arc::clone(&ram),
                regs: Aliased(Arc::clone(&regs)),
            }),
        );
        // The plain RAM lies over the aperture's first kilobyte, so an
        // ordinary load or store is a memory access and not a device call.
        let region = Arc::new(Region::container(
            "bootram",
            BLOCK_BYTES,
            vec![
                Mapping::new(Arc::new(aperture), 0),
                Mapping::new(Arc::new(Region::ram("bootram.ram", Arc::clone(&ram))), 0)
                    .with_priority(1),
            ],
        ));
        Ok(BootRam { ram, regs, region })
    }
}

impl Strobed for Registers {
    /// The block's stage of the power-on state machine restarted: what a
    /// warm reset does to it.
    fn strobe(&self, _which: u32) {
        *self.state.lock() = State::default();
    }
}

impl Device for BootRam {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        *self.regs.state.lock() = State::default();
        if kind.is_power_on() {
            // In range by construction.
            let _ = self.ram.fill(0, RAM_BYTES, 0);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let mut ram = vec![0u8; RAM_BYTES as usize];
        self.ram
            .read_at(0, &mut ram)
            .map_err(|_| Error::State("boot RAM is unreadable".into()))?;
        w.write_bytes(&ram)?;
        let state = *self.regs.state.lock();
        w.write_u32(state.write_once[0])?;
        w.write_u32(state.write_once[1])?;
        w.write_u8(state.claimed)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ram = r.read_bytes()?;
        if ram.len() as u64 != RAM_BYTES {
            return Err(Error::State("boot RAM snapshot is the wrong size".into()));
        }
        self.ram
            .write_at(0, ram)
            .map_err(|_| Error::State("boot RAM is unwritable".into()))?;
        let state = State {
            write_once: [r.read_u32()?, r.read_u32()?],
            claimed: r.read_u8()?,
        };
        *self.regs.state.lock() = state;
        Ok(())
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        (port == RESTART_PIN).then(|| self.regs.strobes.sink(&self.regs, 0, sources))
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }
}

impl Instance for BootRam {}

/// The `rp.bootram` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 boot RAM: 1 kB of RAM with the atomic aliases, WRITE_ONCE and the boot locks",
    properties: &[],
    construct: |props| Ok(Box::new(BootRam::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(BootRam::new(props)?)))
}

/// What the validator should know about `rp.bootram`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In).region("").region("regs")]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{AddressSpace, Perms};
    use crate::core::value::Width;

    const BASE: u64 = 0x400e_0000;

    fn machine() -> (BootRam, AddressSpace) {
        let dev = BootRam::new(&Props::new()).unwrap();
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(dev.region("").unwrap(), BASE)
            .unwrap();
        (dev, space)
    }

    fn rd(space: &AddressSpace, addr: u64, width: Width) -> u64 {
        space.read(addr, width, MemAttrs::DEFAULT).unwrap()
    }

    fn wr(space: &AddressSpace, addr: u64, width: Width, value: u64) {
        space.write(addr, width, value, MemAttrs::DEFAULT).unwrap();
    }

    #[test]
    fn plain_ram_reads_back_and_is_a_memory_leaf() {
        let (_dev, space) = machine();
        wr(&space, BASE + 0x208, Width::U32, 0xdead_beef);
        assert_eq!(rd(&space, BASE + 0x208, Width::U32), 0xdead_beef);
        assert_eq!(rd(&space, BASE + 0x20a, Width::U16), 0xdead);
        // The stack and the ROM's `ldm`s must not be device calls.
        assert!(
            space
                .direct_span(BASE, RAM_BYTES, Perms::READ)
                .is_some()
        );
    }

    #[test]
    fn a_halfword_set_touches_only_its_half() {
        let (_dev, space) = machine();
        // The ROM: `*diagnostic = 0x4000` with diagnostic the SET alias of
        // `always.boot_diagnostic`, slot 0 then slot 1.
        wr(&space, BASE + 0x235c, Width::U16, 0x0001);
        wr(&space, BASE + 0x235c, Width::U16, 0x4000);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0x0000_4001);
        wr(&space, BASE + 0x235e, Width::U16, 0x0008);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0x0008_4001);
        // CLR and XOR, a byte and a word.
        wr(&space, BASE + 0x335d, Width::U8, 0x40);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0x0008_0001);
        wr(&space, BASE + 0x135c, Width::U32, 0xffff_ffff);
        assert_eq!(rd(&space, BASE + 0x35c, Width::U32), 0xfff7_fffe);
        // A read through an alias is a plain read.
        assert_eq!(rd(&space, BASE + 0x235c, Width::U32), 0xfff7_fffe);
    }

    #[test]
    fn write_once_bits_only_accumulate() {
        let (dev, space) = machine();
        wr(&space, BASE + 0x800, Width::U32, 1);
        wr(&space, BASE + 0x800, Width::U32, 0x10);
        wr(&space, BASE + 0x3800, Width::U32, 0xffff_ffff);
        wr(&space, BASE + 0x800, Width::U32, 0);
        assert_eq!(rd(&space, BASE + 0x800, Width::U32), 0x11);
        wr(&space, BASE + 0x2804, Width::U32, 0x8000_0000);
        assert_eq!(rd(&space, BASE + 0x804, Width::U32), 0x8000_0000);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(rd(&space, BASE + 0x800, Width::U32), 0);
        assert_eq!(rd(&space, BASE + 0x804, Width::U32), 0);
    }

    #[test]
    fn boot_locks_claim_on_read_and_release_on_write() {
        let (_dev, space) = machine();
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0xff);
        // A debugger looking does not take the lock.
        assert_eq!(
            space
                .read(BASE + 0x814, Width::U32, MemAttrs::DEBUG)
                .unwrap(),
            4
        );
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0xff);
        assert_eq!(rd(&space, BASE + 0x814, Width::U32), 4);
        assert_eq!(rd(&space, BASE + 0x814, Width::U32), 0);
        assert_eq!(rd(&space, BASE + 0x828, Width::U32), 0x80);
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0x7b);
        wr(&space, BASE + 0x814, Width::U32, 0);
        assert_eq!(rd(&space, BASE + 0x808, Width::U32), 0x7f);
        assert_eq!(rd(&space, BASE + 0x814, Width::U32), 4);
    }

    #[test]
    fn the_ram_survives_a_warm_reset_and_not_power_on() {
        let (dev, space) = machine();
        wr(&space, BASE + 0x328, Width::U32, 0x1234_5678);
        Device::reset(&dev, ResetKind::Warm);
        assert_eq!(rd(&space, BASE + 0x328, Width::U32), 0x1234_5678);
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(rd(&space, BASE + 0x328, Width::U32), 0);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let (saved, space) = machine();
        wr(&space, BASE + 0x3fc, Width::U32, 0xcafe_f00d);
        wr(&space, BASE + 0x800, Width::U32, 5);
        assert_eq!(rd(&space, BASE + 0x80c, Width::U32), 1);
        let (restored, other) = machine();
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(rd(&other, BASE + 0x3fc, Width::U32), 0xcafe_f00d);
        // One lock at a time: both are DEVICE rank.
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::default());
    }
}
