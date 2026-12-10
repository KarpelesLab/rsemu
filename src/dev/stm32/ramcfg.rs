//! The STM32U5 SRAM configuration controller, RAMCFG.
//!
//! One class, `st.ramcfg`: a bank of identical register sets, one per SRAM,
//! each `0x40` bytes (`RAMCFG_TypeDef` and `RAMCFG_*_BASE_NS` in ST CMSIS
//! `stm32u5g9xx.h`, Apache-2.0; behaviour from RM0456 Rev 7 §6):
//!
//! | Set | Offset | SRAM |
//! | --- | --- | --- |
//! | 0 | `+0x000` | SRAM1 |
//! | 1 | `+0x040` | SRAM2 |
//! | 2 | `+0x080` | SRAM3 |
//! | 3 | `+0x0C0` | SRAM4 |
//! | 4 | `+0x100` | the backup SRAM |
//! | 5 | `+0x140` | SRAM5 (U59x/5Ax/5Fx/5Gx) |
//! | 6 | `+0x180` | SRAM6 (U59x/5Ax/5Fx/5Gx) |
//!
//! A U575/U585 has the first five; a machine file maps `0x140` bytes there
//! and `0x1C0` on the larger die.
//!
//! Within a set:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CR` | `ECCE` 0, `ALE` 4, `SRAMER` 8, `WSC[18:16]` |
//! | `0x04` | `IER` | `SEIE` 0, `DEIE` 1, `ECCNMI` 3 |
//! | `0x08` | `ISR` | `SEDC` 0, `DED` 1, `SRAMBUSY` 8; read-only |
//! | `0x0C` | `SEAR` | the single-error address; read-only |
//! | `0x10` | `DEAR` | the double-error address; read-only |
//! | `0x14` | `ICR` | `CSEDC` 0, `CDED` 1: write one to clear |
//! | `0x18` | `WPR1` | write protection, pages 0–31 |
//! | `0x1C` | `WPR2` | write protection, pages 32–63 |
//! | `0x24` | `ECCKEY` | `0xCA` then `0x53` lets `CR.ECCE` be set |
//! | `0x28` | `ERKEYR` | `0xCA` then `0x53` lets `CR.SRAMER` start an erase |
//!
//! # What it does
//!
//! * **Read-back.** `ALE`, `WSC`, `IER`, `WPR1` and `WPR2` are storage.
//! * **The ECC enable** is behind its key: `ECCKEY` written `0xCA` then
//!   `0x53` lets the next `CR` write set `ECCE`, and any other key value, or
//!   that `CR` write, closes it again. Software sets `ECCE` and does not
//!   clear it; a reset does. No error is ever detected, so `SEDC`, `DED`,
//!   `SEAR` and `DEAR` stay zero and `ICR` has nothing to clear.
//! * **The erase** is behind `ERKEYR`'s pair the same way: `SRAMER` written
//!   with the key open erases the SRAM the set belongs to — every byte zero —
//!   through the `ram` object the machine file links to it (`sram1 = sram1`,
//!   …), and closes the key. The erase completes within the write, so
//!   `SRAMBUSY` and `SRAMER` read zero by the time firmware polls them; the
//!   part takes a few cycles per word, which no driver depends on beyond
//!   waiting for `SRAMBUSY` to clear. `SRAMER` written with the key shut does
//!   nothing.
//!
//! # Not modelled
//!
//! ECC itself (no error is injected, so no `NMI`, no interrupt — the class
//! has no `irq` pin, `RAMCFG_IRQn` is unwired), the write protection
//! `WPRx` describe (stored, not enforced on the SRAM), the wait states `WSC`
//! asks for, and the option-byte `SRAMx_ECC` bits that would set `ECCE` out
//! of reset: the factory option bytes leave it clear.
//!
//! # The clock gate
//!
//! `enable` and `reset` are `RCC_AHB1ENR.RAMCFGEN` and
//! `RCC_AHB1RSTR.RAMCFGRST`, bit 17 (`stm32u5g9xx.h`).
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §6 (RAMCFG) and ST CMSIS `stm32u5g9xx.h`
//! (cmsis-device-u5, Apache-2.0) for the offsets and bit positions. No
//! emulator, HAL or firmware source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, MemAttrs, MemOps, MemResult, RamStore, Region, RegionKind, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::WireId;
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::realize::BindCtx;
use crate::machine::validate::{ClassSchema, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.ramcfg";

/// The snapshot chunk version.
const STATE_VERSION: u32 = 1;

/// How many register sets there are at most: SRAM1–4, the backup SRAM,
/// SRAM5 and SRAM6.
pub const SETS: usize = 7;

/// How many bytes one register set occupies.
pub const SET_BYTES: u64 = 0x40;

/// How many bytes the whole block occupies.
pub const REGISTER_BYTES: u64 = SETS as u64 * SET_BYTES;

/// The link property naming each set's SRAM, in set order.
pub const LINKS: [&str; SETS] = [
    "sram1", "sram2", "sram3", "sram4", "bkpsram", "sram5", "sram6",
];

const CR: u64 = 0x00;
const IER: u64 = 0x04;
const ISR: u64 = 0x08;
const ICR: u64 = 0x14;
const WPR1: u64 = 0x18;
const WPR2: u64 = 0x1c;
const ECCKEY: u64 = 0x24;
const ERKEYR: u64 = 0x28;

/// `CR.ECCE`.
const CR_ECCE: u32 = 1 << 0;
/// `CR.ALE`.
const CR_ALE: u32 = 1 << 4;
/// `CR.SRAMER`.
const CR_SRAMER: u32 = 1 << 8;
/// `CR.WSC[18:16]`.
const CR_WSC: u32 = 0x7 << 16;
/// `IER`: `SEIE`, `DEIE`, `ECCNMI`.
const IER_MASK: u32 = 0b1011;

/// The first and second key of either pair.
const KEY1: u32 = 0xca;
const KEY2: u32 = 0x53;

/// One SRAM's register set.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Set {
    /// `CR`, less `SRAMER`, which is never seen standing.
    cr: u32,
    ier: u32,
    wpr1: u32,
    wpr2: u32,
    /// How far into `0xCA`, `0x53` `ECCKEY` is: 0, 1, or 2 (open).
    ecc_key: u8,
    /// The same for `ERKEYR`.
    erase_key: u8,
}

/// Advance a key pair by one written value.
fn key_step(step: u8, value: u32) -> u8 {
    match (step, value & 0xff) {
        (0, KEY1) => 1,
        (1, KEY2) => 2,
        // A second `0xCA` restarts the sequence rather than breaking it.
        (_, KEY1) => 1,
        _ => 0,
    }
}

/// The register block.
#[derive(Debug)]
struct Registers {
    sets: Mutex<[Set; SETS]>,
    gate: ClockGate,
    /// Each set's SRAM, as the machine file linked it. Wiring, not state.
    rams: Mutex<[Option<Arc<RamStore>>; SETS]>,
}

impl Registers {
    fn read_register(&self, offset: u64) -> u32 {
        let set = (offset / SET_BYTES) as usize;
        let Some(s) = self.sets.lock().get(set).copied() else {
            return 0;
        };
        match offset % SET_BYTES {
            CR => s.cr,
            IER => s.ier,
            // `SRAMBUSY` is never seen: the erase is over within its write.
            // `SEDC`/`DED` never set, and `SEAR`/`DEAR` never latch.
            ISR => 0,
            WPR1 => s.wpr1,
            WPR2 => s.wpr2,
            // `ICR` and the keys are write-only; the rest is reserved.
            _ => 0,
        }
    }

    /// Write one register; returns the SRAM to erase, if this starts one.
    fn write_register(&self, offset: u64, value: u32) -> Option<Arc<RamStore>> {
        let set = (offset / SET_BYTES) as usize;
        let erase = {
            let mut sets = self.sets.lock();
            let s = sets.get_mut(set)?;
            match offset % SET_BYTES {
                CR => {
                    // `ECCE` is set with its key open and stays set.
                    let ecce = if s.ecc_key == 2 { value & CR_ECCE } else { 0 };
                    s.cr = (s.cr & CR_ECCE) | ecce | (value & (CR_ALE | CR_WSC));
                    s.ecc_key = 0;
                    let erase = value & CR_SRAMER != 0 && s.erase_key == 2;
                    if value & CR_SRAMER != 0 {
                        s.erase_key = 0;
                    }
                    erase
                }
                IER => {
                    s.ier = value & IER_MASK;
                    false
                }
                WPR1 => {
                    s.wpr1 = value;
                    false
                }
                WPR2 => {
                    s.wpr2 = value;
                    false
                }
                ECCKEY => {
                    s.ecc_key = key_step(s.ecc_key, value);
                    false
                }
                ERKEYR => {
                    s.erase_key = key_step(s.erase_key, value);
                    false
                }
                // `CSEDC`/`CDED`: nothing ever sets what they clear.
                ICR => false,
                // `ISR`, `SEAR`, `DEAR`: read-only.
                _ => false,
            }
        };
        if erase {
            self.rams.lock()[set].clone()
        } else {
            None
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        // Nothing here moves on a read, so a debug read is the same read.
        let value = if self.gate.live() {
            self.read_register(offset & !3)
        } else {
            0
        };
        let bytes = value.to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if !self.gate.live() {
            return Ok(());
        }
        let value = u32::from_le_bytes([*a, *b, *c, *d]);
        if let Some(ram) = self.write_register(offset & !3, value) {
            // Outside the register lock: the store is the SRAM's.
            let _ = ram.fill(0, ram.len(), 0);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        *self.sets.lock() = [Set::default(); SETS];
    }
}

/// An STM32U5 SRAM configuration controller.
#[derive(Debug)]
pub struct Ramcfg {
    regs: Arc<Registers>,
    region: RegionRef,
    /// Each set's `ram` link, resolved at bind.
    links: [Option<String>; SETS],
}

impl Ramcfg {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a link is malformed or a property is unknown.
    pub fn new(props: &Props) -> Result<Ramcfg> {
        let mut r = props.reader();
        let mut links: [Option<String>; SETS] = Default::default();
        for (link, name) in links.iter_mut().zip(LINKS) {
            *link = r.optional_link(name)?.map(ToString::to_string);
        }
        r.finish()?;
        let mut ramcfg = Ramcfg::build();
        ramcfg.links = links;
        Ok(ramcfg)
    }

    fn build() -> Ramcfg {
        let regs = Arc::new(Registers {
            sets: Mutex::with_rank(LockRank::DEVICE, [Set::default(); SETS]),
            gate: ClockGate::new(),
            rams: Mutex::with_rank(LockRank::DEVICE, Default::default()),
        });
        let region = Arc::new(Region::io(
            "ramcfg",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Ramcfg {
            regs,
            region,
            links: Default::default(),
        }
    }

    /// Give set `set` the SRAM an erase clears — what a link does at bind.
    pub fn attach_ram(&self, set: usize, ram: Arc<RamStore>) {
        if let Some(slot) = self.regs.rams.lock().get_mut(set) {
            *slot = Some(ram);
        }
    }
}

impl Default for Ramcfg {
    fn default() -> Ramcfg {
        Ramcfg::build()
    }
}

impl Device for Ramcfg {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.gate_reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let sets = *self.regs.sets.lock();
        for s in sets {
            w.write_u32(s.cr)?;
            w.write_u32(s.ier)?;
            w.write_u32(s.wpr1)?;
            w.write_u32(s.wpr2)?;
            w.write_u8(s.ecc_key)?;
            w.write_u8(s.erase_key)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut sets = [Set::default(); SETS];
        for s in &mut sets {
            *s = Set {
                cr: r.read_u32()?,
                ier: r.read_u32()?,
                wpr1: r.read_u32()?,
                wpr2: r.read_u32()?,
                ecc_key: r.read_u8()?,
                erase_key: r.read_u8()?,
            };
            if s.cr & !(CR_ECCE | CR_ALE | CR_WSC) != 0
                || s.ier & !IER_MASK != 0
                || s.ecc_key > 2
                || s.erase_key > 2
            {
                return Err(Error::State(format!(
                    "snapshot has a RAMCFG set with CR {:#x}, IER {:#x}, keys {}/{}",
                    s.cr, s.ier, s.ecc_key, s.erase_key
                )));
            }
        }
        *self.regs.sets.lock() = sets;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.regs, port, sources)
    }
}

impl Instance for Ramcfg {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        for (set, link) in self.links.iter().enumerate() {
            let Some(link) = link else {
                continue;
            };
            let region = ctx.region(link, "")?;
            let RegionKind::Ram(store) = region.kind() else {
                return Err(Error::Config {
                    at: ctx.path().to_string(),
                    message: format!("`{}` must name a `ram`: {link} is not one", LINKS[set]),
                });
            };
            self.attach_ram(set, Arc::clone(store));
        }
        Ok(())
    }
}

/// The link properties' specs, in set order.
static PROPERTIES: [PropertySpec; SETS] = {
    const fn link(name: &'static str) -> PropertySpec {
        PropertySpec {
            name,
            kind: ValueKind::Link,
            required: false,
            summary: "the `ram` this register set's SRAMER erases",
        }
    }
    [
        link("sram1"),
        link("sram2"),
        link("sram3"),
        link("sram4"),
        link("bkpsram"),
        link("sram5"),
        link("sram6"),
    ]
};

/// The `st.ramcfg` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 SRAM configuration controller: per-SRAM register sets, the ECC and \
              erase keys, and the erase",
    properties: &PROPERTIES,
    construct: |props| Ok(Box::new(Ramcfg::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ramcfg::new(props)?)))
}

/// What the validator should know about `st.ramcfg`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME).region("").region("regs");
    for name in LINKS {
        schema = schema.prop(PropSchema::new(name, ValueKind::Link));
    }
    // `RCC_AHB1ENR.RAMCFGEN` and `RCC_AHB1RSTR.RAMCFGRST`, bit 17.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
