//! The STM32U5 Chrom-GRC graphic MMU (GFXMMU): four virtual frame buffers
//! whose lines a look-up table maps onto physical memory, so that a round
//! or odd-shaped display stores only its visible pixels.
//!
//! One class, `st.gfxmmu`, with two regions: `regs` (also `""`), the
//! register block at `GFXMMU_BASE` (`0x4002_C000`, 12 KiB), and `vb`, the
//! four virtual buffers at `GFXMMU_VIRTUAL_BUFFERS_BASE` (`0x2400_0000`,
//! 16 MiB; `0x3400_0000` is the Secure alias). Any master — the core, the
//! DMA2D, the LTDC — reads and writes a virtual buffer as plain memory, and
//! the GFXMMU turns each access into one on the bus its object names
//! (`space = mem`).
//!
//! # The mapping (RM0456 Rev 7 §21.4.1, §21.4.2)
//!
//! The 16 MiB window is four 4 MiB virtual buffers, selected by address
//! bits 23:22. A buffer is 1024 lines of 256 sixteen-byte blocks (4096 bytes
//! a line) or, with `CR.192BM`, of 192 (3072 bytes a line; the buffer's
//! last megabyte then maps nothing). The look-up table is one entry per line,
//! shared by all four buffers:
//!
//! * `LUTxL`: `EN` (bit 0), the first valid block `FVB` (15:8), the last
//!   valid block `LVB` (23:16);
//! * `LUTxH`: the line offset `LO[21:4]`, "the offset of block 0 of line x"
//!   within the physical buffer.
//!
//! A block is valid when its line is enabled and `FVB` ≤ block ≤ `LVB`.
//! For a valid block, the block offset within the buffer is
//! `LO + 16 × block` **without carry** in 22 bits ("Carry is not taken into
//! account at this stage to be able to perform negative offset
//! calculations"), and the physical address is the buffer's 8 MiB zone
//! `BxCR.PBBA` (bits 31:23) plus `BxCR.PBO` (22:4) plus that block offset,
//! in 23 bits — a carry out of them is the buffer's overflow, `SR.BxOF`
//! — plus the byte within the block. RM0456's own worked example (§21.4.2,
//! lines 0 and 1 of buffer 0 at `0xC020_0000`) is a unit test here.
//!
//! An access to a block that is not valid does not reach the bus: "the
//! write operations are ignored, and read operations return the default
//! 32-bit value stored in ... `GFXMMU_DVR`", each byte the `DV` byte of its
//! lane.
//!
//! **An overflowing access** sets `BxOF` (and the interrupt, if `BxOIE`)
//! and is treated as an invalid one: the manual says the flag rises, not
//! where the access then goes, and keeping it inside the 8 MiB zone or
//! letting it out would each be a guess.
//!
//! **A bus error** on the physical access sets `SR.AMEF` ("an AHB error
//! happens during a transaction"), and the error goes back to the master
//! that asked.
//!
//! The LUT is written "in two steps": `LUTxL` is held in an internal buffer
//! and the entry is written, both words at once, by the `LUTxH` write. A
//! `LUTxL` read returns the entry, not the buffer.
//!
//! # A master on the bus
//!
//! On a `TZEN = 1` part the GFXMMU is a securable master that is not
//! TrustZone-aware: its physical accesses carry the security and privilege
//! its `GFXMMUSEC`/`GFXMMUPRIV` bits in `GTZC1_TZSC_SECCFGR3`/`PRIVCFGR3`
//! (bit 24) give it, through the [`MasterAttrs`] this device publishes as
//! [`TZSC_MASTER`] for the `gfxmmu-vb` port of an `st.gtzc` to set. A debug
//! access ([`MemAttrs::debug`]) is translated and forwarded as a debug
//! access: it raises no flag and is judged by nothing behind.
//!
//! # Registers
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x000` | `CR` | the interrupt enables, `192BM`, the cache controls (`CE`, `CL`, `CLB`, `FC`, `PD`, `OC`, `OB`, `ACE`, `ACLB`) |
//! | `0x004` | `SR` | `B0OF`…`B3OF`, `AMEF`, read-only |
//! | `0x008` | `FCR` | write one to clear, reads zero |
//! | `0x00C` | `CCR` | `FF`, `FI`: reset by hardware when done, which here is at once |
//! | `0x010` | `DVR` | the default value |
//! | `0x020`–`0x02C` | `B0CR`–`B3CR` | `PBBA[31:23]`, `PBO[22:4]` |
//! | `0x1000 + 8x` | `LUTxL` | x = 0 … 1023 |
//! | `0x1004 + 8x` | `LUTxH` | |
//!
//! Word accesses only. The cache, its prefetch and the address cache are
//! performance features with no effect a program can see once the cache
//! maintenance completes, so their bits are storage and `CCR` reads zero
//! (the flush and invalidate are done before the next access). `FC` clears
//! when `CL` does ("automatically reset when the cache lock (CL) bit ... is
//! reset"). CMSIS's `HWCFGR`, `VERR`, `IPIDR` and `SIDR` at `0xFF0`–`0xFFC`
//! are reserved in RM0456's register map and read zero here.
//!
//! The clock gate is `RCC_AHB1ENR.GFXMMUEN` and `RCC_AHB1RSTR.GFXMMURST`,
//! bit 19; `GFXMMU_IRQn` is 134. With the clock off the registers read zero
//! and ignore writes, and the virtual buffers read zero and ignore writes.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §21 (Chrom-GRC), Table 6 for the addresses, §5 for
//! the TZSC bits; ST's CMSIS `stm32u5g9xx.h` (cmsis-device-u5 v1.4.3,
//! Apache-2.0) for `GFXMMU_TypeDef`, the `GFXMMU_*_Pos` bit positions,
//! `GFXMMU_VIRTUAL_BUFFERS_BASE`, `GFXMMU_IRQn` and `RCC_AHB1ENR_GFXMMUEN`.
//! No emulator, driver or HAL source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, Export, ExportId, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::dev::stm32::master::{MasterAttrs, TZSC_MASTER};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir};

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.gfxmmu";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The register block: 12 KiB, `0x4002_C000`–`0x4002_EFFF` (RM0456 Table 6).
pub const REGS_WINDOW: u64 = 0x3000;

/// The four virtual buffers: 16 MiB from `GFXMMU_VIRTUAL_BUFFERS_BASE`.
pub const VB_WINDOW: u64 = 0x100_0000;

/// One virtual buffer: 4 MiB.
pub const BUFFER_BYTES: u64 = 0x40_0000;

/// "GFXMMU global interrupt".
pub const IRQ_PIN: &str = "irq";

/// The lines a buffer has, and the LUT's entries.
pub const LINES: usize = 1024;

/// `CR`.
pub const CR: u64 = 0x00;
/// `SR`.
pub const SR: u64 = 0x04;
/// `FCR`.
pub const FCR: u64 = 0x08;
/// `CCR`.
pub const CCR: u64 = 0x0c;
/// `DVR`.
pub const DVR: u64 = 0x10;
/// `B0CR`; `B1CR`…`B3CR` follow a word apart.
pub const B0CR: u64 = 0x20;
/// `LUT0L`; `LUTxL` is at `LUT + 8x`, `LUTxH` four bytes after it.
pub const LUT: u64 = 0x1000;

/// `CR.192BM`: 192 blocks a line.
pub const CR_192BM: u32 = 1 << 6;
/// `CR.CL`: the cache locked.
const CR_CL: u32 = 1 << 8;
/// `CR.FC`: force caching.
const CR_FC: u32 = 1 << 11;
/// Every `CR` bit RM0456 §21.6.1 defines.
const CR_MASK: u32 = 0x0073_1fdf;
/// `SR`'s flags (and `CR`'s enables, bits 4:0): `B0OF`…`B3OF`, `AMEF`.
const FLAGS: u32 = 0x1f;
/// `SR.AMEF`.
pub const SR_AMEF: u32 = 1 << 4;
/// `BxCR`: `PBBA[31:23]` and `PBO[22:4]`.
const BCR_MASK: u32 = 0xffff_fff0;
/// `LUTxL`: `LVB` (23:16), `FVB` (15:8), `EN` (0).
const LUTL_MASK: u32 = 0x00ff_ff01;
/// `LUTxL.EN`.
pub const LUTL_EN: u32 = 1 << 0;
/// `LUTxH.LO[21:4]`.
const LUTH_MASK: u32 = 0x003f_fff0;

/// Everything a snapshot carries.
#[derive(Clone, PartialEq, Eq)]
struct State {
    cr: u32,
    sr: u32,
    dvr: u32,
    bcr: [u32; 4],
    /// `LUTxL` as last written, waiting for its `LUTxH`.
    pending: u32,
    /// The table: `(LUTxL, LUTxH)` per line.
    lut: Vec<(u32, u32)>,
}

impl fmt::Debug for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("State")
            .field("cr", &self.cr)
            .field("sr", &self.sr)
            .field("dvr", &self.dvr)
            .field("bcr", &self.bcr)
            .finish_non_exhaustive()
    }
}

impl State {
    fn reset() -> State {
        State {
            cr: 0,
            sr: 0,
            dvr: 0,
            bcr: [0; 4],
            pending: 0,
            lut: vec![(0, 0); LINES],
        }
    }

    fn irq(&self) -> bool {
        self.sr & self.cr & FLAGS != 0
    }
}

/// Where a virtual address lands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Translation {
    /// A valid block: this physical address.
    Mapped(u64),
    /// No physical block: writes are dropped, reads return `DVR`.
    Unmapped,
    /// The block's address overflowed its buffer's 8 MiB zone: `BxOF` for
    /// buffer `.0`.
    Overflow(usize),
}

/// Translate `offset` (into the 16 MiB window) through `st`'s registers.
fn translate(st: &State, offset: u64) -> Translation {
    let buffer = ((offset >> 22) & 3) as usize;
    let within = offset & (BUFFER_BYTES - 1);
    let (line, block) = if st.cr & CR_192BM != 0 {
        (within / 3072, (within % 3072) / 16)
    } else {
        (within >> 12, (within >> 4) & 0xff)
    };
    let Some(&(low, high)) = st.lut.get(line as usize) else {
        // 192-block mode's last megabyte: lines 1024 and up.
        return Translation::Unmapped;
    };
    let first = u64::from((low >> 8) & 0xff);
    let last = u64::from((low >> 16) & 0xff);
    if low & LUTL_EN == 0 || block < first || block > last {
        return Translation::Unmapped;
    }
    // The block's offset in the buffer, in 22 bits and without carry.
    let block_offset = (u64::from(high & LUTH_MASK) + block * 16) & 0x3f_fff0;
    let bcr = u64::from(st.bcr[buffer]);
    let sum = (bcr & 0x7f_fff0) + block_offset;
    if sum > 0x7f_ffff {
        return Translation::Overflow(buffer);
    }
    Translation::Mapped((bcr & 0xff80_0000) | sum | (offset & 0xf))
}

// ---------------------------------------------------------------------------
// the shared core
// ---------------------------------------------------------------------------

struct Shared {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    /// The bus the physical accesses go out on, weakly: the machine owns it.
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    /// What the TZSC makes of this master.
    master: Arc<MasterAttrs>,
    /// `RCC_AHB1ENR.GFXMMUEN`, `RCC_AHB1RSTR.GFXMMURST`.
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state).finish_non_exhaustive(),
            None => s.field("state", &"<in use>").finish_non_exhaustive(),
        }
    }
}

impl Shared {
    fn bus(&self) -> Option<(Arc<AddressSpace>, RequesterId)> {
        let handle = self.bus.lock().clone()?;
        Some((handle.0.upgrade()?, handle.1))
    }

    fn refresh_irq(&self) {
        let level = Level::from_bool(self.state.lock().irq());
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    fn read_register(&self, offset: u64) -> u32 {
        let st = self.state.lock();
        match offset {
            CR => st.cr,
            SR => st.sr,
            DVR => st.dvr,
            o if (B0CR..B0CR + 16).contains(&o) => st.bcr[((o - B0CR) / 4) as usize],
            o if (LUT..LUT + 8 * LINES as u64).contains(&o) => {
                let (low, high) = st.lut[((o - LUT) / 8) as usize];
                if o & 4 == 0 { low } else { high }
            }
            // `FCR` and `CCR` read zero; so does everything reserved.
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, value: u32) {
        {
            let mut st = self.state.lock();
            match offset {
                CR => {
                    let mut cr = value & CR_MASK;
                    if cr & CR_CL == 0 {
                        cr &= !CR_FC;
                    }
                    st.cr = cr;
                }
                FCR => st.sr &= !(value & FLAGS),
                DVR => st.dvr = value,
                o if (B0CR..B0CR + 16).contains(&o) => {
                    st.bcr[((o - B0CR) / 4) as usize] = value & BCR_MASK;
                }
                o if (LUT..LUT + 8 * LINES as u64).contains(&o) => {
                    let line = ((o - LUT) / 8) as usize;
                    if o & 4 == 0 {
                        st.pending = value & LUTL_MASK;
                    } else {
                        let low = st.pending;
                        st.lut[line] = (low, value & LUTH_MASK);
                    }
                }
                // `SR` is read-only; `CCR`'s operations complete at once.
                _ => {}
            }
        }
        self.refresh_irq();
    }

    /// Raise `flags` in `SR`. Never for a debug access.
    fn raise(&self, flags: u32) {
        self.state.lock().sr |= flags;
        self.refresh_irq();
    }

    /// The physical attributes of an access a master made with `attrs`.
    fn physical(&self, attrs: MemAttrs, requester: RequesterId) -> MemAttrs {
        let attrs = attrs.with_requester(requester);
        if attrs.debug {
            attrs
        } else {
            self.master.apply(attrs)
        }
    }

    /// One access to the virtual buffers, a block at a time. `read` fills
    /// `buf`; otherwise `buf` is written.
    fn virtual_access(
        &self,
        offset: u64,
        buf: &mut [u8],
        attrs: MemAttrs,
        read: bool,
    ) -> MemResult {
        if !self.gate.live() {
            if read {
                buf.fill(0);
            }
            return Ok(());
        }
        let bus = self.bus();
        let mut done = 0usize;
        while done < buf.len() {
            let at = (offset + done as u64) & (VB_WINDOW - 1);
            let room = (16 - (at & 0xf)) as usize;
            let len = room.min(buf.len() - done);
            let chunk = &mut buf[done..done + len];
            let (translation, dvr) = {
                let st = self.state.lock();
                (translate(&st, at), st.dvr)
            };
            match translation {
                Translation::Mapped(phys) => {
                    let Some((space, requester)) = &bus else {
                        return Err(BusError::Unassigned);
                    };
                    let pattrs = self.physical(attrs, *requester);
                    let result = if read {
                        space.read_bytes(phys, chunk, pattrs)
                    } else {
                        space.write_bytes(phys, chunk, pattrs)
                    };
                    if let Err(e) = result {
                        if !attrs.debug {
                            self.raise(SR_AMEF);
                        }
                        return Err(e);
                    }
                }
                Translation::Unmapped | Translation::Overflow(_) => {
                    if let Translation::Overflow(b) = translation
                        && !attrs.debug
                    {
                        self.raise(1 << b);
                    }
                    if read {
                        let lanes = dvr.to_le_bytes();
                        for (i, byte) in chunk.iter_mut().enumerate() {
                            *byte = lanes[((at as usize) + i) & 3];
                        }
                    }
                }
            }
            done += len;
        }
        Ok(())
    }

    fn reset_state(&self) {
        *self.state.lock() = State::reset();
        self.refresh_irq();
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        self.reset_state();
    }
}

// ---------------------------------------------------------------------------
// the two regions
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        let value = if self.shared.gate.live() {
            // Nothing here moves on a read, so a debug read is a read.
            self.shared.read_register(offset & !3)
        } else {
            0
        };
        [*a, *b, *c, *d] = value.to_le_bytes();
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug && offset & !3 == FCR {
            // A debugger clearing a flag the guest has not seen.
            return Err(BusError::BadAccess);
        }
        if self.shared.gate.live() {
            self.shared
                .write_register(offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

#[derive(Debug)]
struct VirtualBuffers {
    shared: Arc<Shared>,
}

impl MemOps for VirtualBuffers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.shared.virtual_access(offset, dst, attrs, true)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let mut buf = src.to_vec();
        self.shared.virtual_access(offset, &mut buf, attrs, false)
    }

    fn constraints(&self) -> AccessConstraints {
        // Memory to every master: any width, and a line at a time.
        AccessConstraints::ANY
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32U5 GFXMMU.
#[derive(Debug)]
pub struct Gfxmmu {
    shared: Arc<Shared>,
    regs: RegionRef,
    vb: RegionRef,
}

impl Gfxmmu {
    /// Validate `props` and build the device. It has no properties of its
    /// own; `space` (the bus it masters) is the machine's.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property.
    pub fn new(props: &Props) -> Result<Gfxmmu> {
        props.reader().finish()?;
        Ok(Gfxmmu::build())
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn build() -> Gfxmmu {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            master: Arc::new(MasterAttrs::new()),
            gate: ClockGate::new(),
        });
        let regs = Arc::new(Region::io(
            "gfxmmu",
            REGS_WINDOW,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        let vb = Arc::new(Region::io(
            "gfxmmu.vb",
            VB_WINDOW,
            Arc::new(VirtualBuffers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Gfxmmu { shared, regs, vb }
    }

    /// Point the GFXMMU at the space its physical accesses go to.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some((Arc::downgrade(space), requester));
    }

    /// Where virtual offset `offset` (into the 16 MiB window) lands now.
    #[must_use]
    pub fn translate(&self, offset: u64) -> Translation {
        translate(&self.shared.state.lock(), offset & (VB_WINDOW - 1))
    }

    /// The level the interrupt pin is at.
    #[must_use]
    pub fn irq_level(&self) -> Level {
        Level::from_bool(self.shared.state.lock().irq())
    }
}

impl Device for Gfxmmu {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `bind` takes the space and `map` places the
        // regions.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_state();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.shared.state.lock().clone();
        for word in [st.cr, st.sr, st.dvr, st.pending] {
            w.write_u32(word)?;
        }
        for word in st.bcr {
            w.write_u32(word)?;
        }
        for (low, high) in &st.lut {
            w.write_u32(*low)?;
            w.write_u32(*high)?;
        }
        // The bus, the TZSC's cell and the wire are wiring.
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::reset();
        st.cr = r.read_u32()? & CR_MASK;
        st.sr = r.read_u32()? & FLAGS;
        st.dvr = r.read_u32()?;
        st.pending = r.read_u32()? & LUTL_MASK;
        for word in &mut st.bcr {
            *word = r.read_u32()? & BCR_MASK;
        }
        for entry in &mut st.lut {
            *entry = (r.read_u32()? & LUTL_MASK, r.read_u32()? & LUTH_MASK);
        }
        *self.shared.state.lock() = st;
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            "vb" => Some(Arc::clone(&self.vb)),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a `{CLASS_NAME}` drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.shared.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == TZSC_MASTER).then(|| Export::Opaque(Arc::clone(&self.shared.master) as _))
    }
}

impl Instance for Gfxmmu {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the GFXMMU turns virtual-buffer accesses into accesses on the bus: add \
                 `space = ...` to the object that declares it",
            ),
        })?;
        self.attach_bus(space, ctx.requester());
        Ok(())
    }
}

/// The `st.gfxmmu` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 Chrom-GRC graphic MMU: four virtual frame buffers mapped onto physical \
              memory line by line through a look-up table (RM0456 §21)",
    properties: &[],
    construct: |props| Ok(Box::new(Gfxmmu::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gfxmmu::new(props)?)))
}

/// What the validator should know about `st.gfxmmu`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .region("vb")
        .port(IRQ_PIN, PortDir::Out);
    gate::ports(schema)
}
