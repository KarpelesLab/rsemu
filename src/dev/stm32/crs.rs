//! The STM32 clock recovery system.
//!
//! One class, `st.crs`: the block that trims the 48 MHz internal oscillator
//! (HSI48) against a reference that arrives once a period — the USB start of
//! frame by default, or LSE, or a pin — so that a crystal-less board can
//! clock its USB device. Firmware that runs USB from HSI48 pulses the block's
//! reset, writes `CFGR`, then sets `CEN` and `AUTOTRIMEN` in `CR` on its way
//! through clock setup; a board with nothing at the address takes a bus fault
//! there, before USB is ever touched.
//!
//! # The register map
//!
//! ST RM0434, "Clock recovery system (CRS)":
//!
//! | Offset | Register | Reset | What is modelled |
//! | --- | --- | --- | --- |
//! | `0x00` | `CR` | `0x0000_2000` | the interrupt enables `SYNCOKIE`, `SYNCWARNIE`, `ERRIE`, `ESYNCIE` (bits 3:0), `CEN` (5), `AUTOTRIMEN` (6) and `TRIM` (13:8) are stored; `SWSYNC` (7) is a strobe that raises a sync event and reads as zero |
//! | `0x04` | `CFGR` | `0x2022_BB7F` | `RELOAD` (15:0), `FELIM` (23:16), `SYNCDIV` (26:24), `SYNCSRC` (29:28) and `SYNCPOL` (31), stored; writable only while `CR.CEN` is clear |
//! | `0x08` | `ISR` | `0` | read-only status: `SYNCOKF` (0), `SYNCWARNF` (1), `ERRF` (2), `ESYNCF` (3), the error detail, and the captured frequency error `FEDIR`/`FECAP` |
//! | `0x0C` | `ICR` | `0` | write one to clear `ISR` bits 3:0; reads as zero |
//!
//! Reserved bits are not stored and read as zero. Byte and half-word accesses
//! are taken on the lanes they cover.
//!
//! # What a sync does here
//!
//! **No oscillator is measured.** There is no HSI48 whose frequency drifts
//! and no counter running against a reference, so `CFGR` and `CR.TRIM` are
//! storage: firmware reads back what it wrote, and nothing changes the trim
//! on its own, `AUTOTRIMEN` or not. No hardware sync source is connected
//! either — the block has no input for a start of frame.
//!
//! The one sync event is the software one. Writing `CR.SWSYNC` is answered as
//! an ideal oscillator would answer it: the expected-sync flag `ESYNCF` and
//! the in-tolerance flag `SYNCOKF` set, and the captured error is zero
//! (`FECAP = 0`, `FEDIR = 0`). It is answered whether or not `CEN` is set;
//! the model has no counter for `CEN` to start. `SYNCWARNF`, `ERRF` and the
//! error detail bits (`SYNCERR`, `SYNCMISS`, `TRIMOVF`) are therefore never
//! set — a sync that is always on time has nothing to warn about.
//!
//! # The interrupt
//!
//! `irq` is high while a flag in `ISR` bits 3:0 has its enable set in `CR`
//! bits 3:0 — the two fields line up bit for bit. So `SWSYNC` with
//! `SYNCOKIE` set raises it, `ICR` or clearing the enable lowers it, and
//! enabling over a flag that is already standing raises it at once. On an
//! STM32WB55 it is NVIC line 42 (`CRS_IRQn`); the board file draws the wire.
//!
//! # The clock
//!
//! `enable` and `reset` are the block's `RCC` clock-enable and reset bits —
//! `APB1ENR1.CRSEN` and `APB1RSTR1.CRSRST`, bit 24 of each, on an STM32WB.
//! [`gate`] has what a gated block does; a rising `reset` puts every register
//! back to the values in the table above.
//!
//! # Sources
//!
//! ST **RM0434**, chapter "Clock recovery system (CRS)", for the register
//! map, the field positions, the reset values, the `CFGR` write protection
//! and the flag-clear register; its RCC chapter for the clock bits and its
//! interrupt table for the vector. No emulator source of any licence was
//! consulted (`ROADMAP.md` §1).
//!
//! Checked afterwards against three reference manuals, whose CRS chapters
//! describe the same block:
//!
//! - **RM0434 Rev 16** (STM32WB), §7. §7.7.1–§7.7.5 give the register map,
//!   reset values and access types in the table above, including `SWSYNC` as
//!   `rt_w1` (set by software, cleared by hardware) and §7.7.2's write
//!   protection of `CFGR` while `CEN` is set; §7.7.4 has `ICR`, where `ERRC`
//!   clears `TRIMOVF`, `SYNCMISS` and `SYNCERR` with `ERRF`; §7.6, Table 43,
//!   pairs each `ISR` flag with the `CR` enable at the same bit, which is the
//!   `irq` rule above. §6.4.13 and §6.4.20 put `CRSRST` and `CRSEN` at bit 24
//!   of `RCC_APB1RSTR1` and `RCC_APB1ENR1`; §2.2.2 puts the block at
//!   `0x4000_6000`; §15.4, Table 72, has `CRS_IT` at CPU1 position 42.
//! - **RM0351 Rev 11** (STM32L4), §7, word for word the RM0434 chapter, and
//!   present on STM32L49x/L4Ax only. The block is at `0x4000_6000` and the RCC
//!   bits are bit 24 of `RCC_APB1RSTR1`/`RCC_APB1ENR1` (§6.4.13, §6.4.19),
//!   but the interrupt is **shared**: §13.3 puts it at position 82 with
//!   HASH, so the two blocks share one NVIC line.
//! - **RM0432 Rev 9** (STM32L4+), §7: the same registers, with one variant
//!   (§7.3, Table 39). STM32L4R/L4S have the 6-bit `TRIM` modelled here;
//!   STM32L4P5/L4Q5 have a 7-bit `TRIM` (bits 14:8) whose reset value is 64,
//!   so `CR` resets to `0x0000_4000`. The default `variant = "l4"` is the
//!   6-bit block; `variant = "u5"` is the 7-bit one. RM0432 also names the
//!   shared vector 82, `HASH_CRS`.
//! - **RM0456 Rev 7** (STM32U5), chapter "Clock recovery system (CRS)": the
//!   same registers with the 7-bit `TRIM` resetting to 64 (`variant =
//!   "u5"`; `CRS_CR_TRIM_Msk` is `0x7F << 8` in `stm32u585xx.h`). §2.3 puts
//!   the block at `0x4000_6000` (Secure alias `0x5000_6000`), the RCC bits
//!   are bit 24 of `RCC_APB1ENR1`/`RCC_APB1RSTR1`, GTZC1 gates it at
//!   `SECCFGR1`/`PRIVCFGR1` bit 15 (`GTZC_CFGR1_CRS_Pos`), and its vector
//!   is `CRS_IRQn`, 74, of its own.
//!
//! # Known differences from the reference manuals
//!
//! The model is confirmed against firmware on the real part on the paths it
//! is used for, and these are left as they are rather than changed from the
//! text; each is a place the manuals say more than the model does.
//!
//! - **Access width.** RM0434 §7.7 (and RM0351/RM0432 §7.7): "The peripheral
//!   registers can be accessed only by words (32-bit)." The model also takes
//!   byte and half-word accesses, on the lanes they cover.
//! - **`TRIM` under `AUTOTRIMEN`.** §7.4.5 and §7.7.1: while `AUTOTRIMEN` is
//!   set, `TRIM` is under hardware control and read-only. The model stores a
//!   `TRIM` write whether or not `AUTOTRIMEN` is set.
//! - **No counter, so no periodic events.** §7.4.4: with `CEN` set the
//!   frequency error counter reloads with `RELOAD` on each `SYNC`, raises
//!   `ESYNC` when it reaches zero, and raises `SYNCMISS` (and so `ERRF`) if it
//!   counts up to `128 × FELIM` with no `SYNC`. On a real part with the USB
//!   start of frame selected and no host sending one, that is `ESYNCF`
//!   followed by `SYNCMISS`/`ERRF`. The model raises flags only on
//!   `SWSYNC`, never on its own.
//! - **`SWSYNC` without `CEN`.** §7.7.1 says `CEN` "enables the oscillator
//!   clock for the frequency error counter"; the manuals do not say what a
//!   software sync reports with the counter stopped. The model answers it as
//!   with the counter running.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.crs";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The interrupt output (`CRS_IRQn`, NVIC 42 on a WB55).
pub const IRQ_PIN: &str = "irq";

/// The aperture: four word registers.
pub const REGISTER_BYTES: u64 = 0x10;

/// `CR`'s reset value: `TRIM = 32`, the middle of its range.
pub const CR_RESET: u32 = 0x0000_2000;
/// `CFGR`'s reset value: `SYNCSRC = 2` (USB start of frame), `FELIM = 0x22`,
/// `RELOAD = 0xBB7F` — 48 MHz against a 1 kHz reference.
pub const CFGR_RESET: u32 = 0x2022_bb7f;

/// `CR.CEN`, bit 5: the frequency error counter enable, which also
/// write-protects `CFGR`.
pub const CR_CEN: u32 = 1 << 5;
/// `CR.AUTOTRIMEN`, bit 6.
pub const CR_AUTOTRIMEN: u32 = 1 << 6;
/// `CR.SWSYNC`, bit 7: write one for a software sync event.
pub const CR_SWSYNC: u32 = 1 << 7;
/// `CR`'s reset value on the `u5` variant: `TRIM = 64`, the middle of its
/// 7-bit range (RM0456, `CRS_CR`).
pub const CR_RESET_U5: u32 = 0x0000_4000;
/// The four interrupt enables in `CR`, and the four flags in `ISR` they
/// enable: `SYNCOK`, `SYNCWARN`, `ERR`, `ESYNC`.
const EVENTS: u32 = 0x0f;

/// Which `TRIM` field the block has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Variant {
    /// A 6-bit `TRIM` (bits 13:8) resetting to 32: the WB, the L4 and the
    /// L4R/L4S.
    #[default]
    L4,
    /// A 7-bit `TRIM` (bits 14:8) resetting to 64: the STM32U5 (RM0456,
    /// `CRS_CR`; `CRS_CR_TRIM_Msk` is `0x7F << 8` in `stm32u585xx.h`), and
    /// the L4P5/L4Q5 block RM0432 §7.3 describes.
    U5,
}

impl Variant {
    /// `CR.TRIM`'s mask.
    const fn trim(self) -> u32 {
        match self {
            Variant::L4 => 0x3f << 8,
            Variant::U5 => 0x7f << 8,
        }
    }

    /// Every `CR` bit that is stored. `SWSYNC` is not: it is a strobe.
    const fn cr_stored(self) -> u32 {
        EVENTS | CR_CEN | CR_AUTOTRIMEN | self.trim()
    }

    /// `CR`'s reset value.
    const fn cr_reset(self) -> u32 {
        match self {
            Variant::L4 => CR_RESET,
            Variant::U5 => CR_RESET_U5,
        }
    }
}

/// Every bit `CFGR` implements: `RELOAD`, `FELIM`, `SYNCDIV`, `SYNCSRC`,
/// `SYNCPOL`. Bits 27 and 30 are reserved.
const CFGR_MASK: u32 = 0xb7ff_ffff;

/// `ISR.SYNCOKF`, bit 0: the last sync was within tolerance.
pub const ISR_SYNCOKF: u32 = 1 << 0;
/// `ISR.ESYNCF`, bit 3: the expected-sync point was reached.
pub const ISR_ESYNCF: u32 = 1 << 3;
/// The `ISR` bits a sync on an ideal oscillator can leave set.
const ISR_REACHABLE: u32 = ISR_SYNCOKF | ISR_ESYNCF;

/// The register file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cr: u32,
    cfgr: u32,
    isr: u32,
}

impl State {
    /// The register file out of reset.
    const fn reset(variant: Variant) -> State {
        State {
            cr: variant.cr_reset(),
            cfgr: CFGR_RESET,
            isr: 0,
        }
    }

    /// Whether an enabled flag is standing, which is the interrupt.
    const fn irq(&self) -> bool {
        self.isr & self.cr & EVENTS != 0
    }

    /// A sync event on an oscillator that is exactly on frequency: in step,
    /// in tolerance, and no error captured.
    fn sync(&mut self) {
        // `FECAP` and `FEDIR` become the new capture, zero; the flags that
        // were standing stay until `ICR` clears them.
        self.isr = (self.isr & EVENTS) | ISR_ESYNCF | ISR_SYNCOKF;
    }

    /// Read the word at `offset` (a multiple of four).
    const fn read(&self, offset: u64) -> u32 {
        match offset {
            0x00 => self.cr,
            0x04 => self.cfgr,
            0x08 => self.isr,
            // `ICR` reads as zero.
            _ => 0,
        }
    }

    /// Write the bits of `value` that `mask` covers to the word at `offset`.
    fn write(&mut self, variant: Variant, offset: u64, value: u32, mask: u32) {
        let value = value & mask;
        match offset {
            0x00 => {
                let stored = mask & variant.cr_stored();
                self.cr = (self.cr & !stored) | (value & stored);
                if value & CR_SWSYNC != 0 {
                    self.sync();
                }
            }
            0x04 => {
                // Write-protected while the counter runs.
                if self.cr & CR_CEN == 0 {
                    let stored = mask & CFGR_MASK;
                    self.cfgr = (self.cfgr & !stored) | (value & stored);
                }
            }
            0x0c => self.isr &= !(value & EVENTS),
            // `ISR` is read-only.
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// The `TRIM` width, fixed at construction.
    variant: Variant,
    /// The interrupt output, taken at `connect`.
    irq: Mutex<Option<WireSource>>,
    /// The block's `RCC` enable and reset bits, as a board's wires deliver
    /// them.
    gate: ClockGate,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    /// Drive the output to what the flags and enables say.
    ///
    /// Called with **no lock of this device held**, as the re-entrancy
    /// contract requires.
    fn refresh_irq(&self) {
        let high = self.state.lock().irq();
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(high));
        }
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // The peripheral reset: every register to its reset value, which is
        // what firmware pulses before it configures the block.
        *self.state.lock() = State::reset(self.variant);
        self.refresh_irq();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let lane = offset & 3;
        if offset >= REGISTER_BYTES || lane + dst.len() as u64 > 4 {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // No clock, or held in reset: the block reads as zero
            // ([`gate`](super::gate)).
            dst.fill(0);
            return Ok(());
        }
        // No register here changes on a read, so a debug read is the same
        // read (`MemAttrs::debug`).
        let word = self.state.lock().read(offset & !3) >> (8 * lane);
        for (slot, byte) in dst.iter_mut().zip(word.to_le_bytes()) {
            *slot = byte;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        let lane = offset & 3;
        if offset >= REGISTER_BYTES || lane + src.len() as u64 > 4 {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: a write to an unclocked block is lost.
            return Ok(());
        }
        // The bytes written, on the lanes of the word they belong to.
        let mut value = 0u32;
        let mut mask = 0u32;
        for (i, byte) in src.iter().enumerate() {
            let shift = 8 * (lane as u32 + i as u32);
            value |= u32::from(*byte) << shift;
            mask |= 0xff << shift;
        }
        self.state
            .lock()
            .write(self.variant, offset & !3, value, mask);
        // Outside the critical section, as the re-entrancy contract requires.
        self.refresh_irq();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // Byte, half-word and word, naturally aligned.
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 clock recovery system block.
#[derive(Debug)]
pub struct Crs {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Crs {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property this class does not know was given,
    /// or `variant` is neither `l4` nor `u5`.
    pub fn new(props: &Props) -> Result<Crs> {
        let mut r = props.reader();
        r.touch("clock");
        let variant = match r.or_enum("variant", "l4", &["l4", "u5"])? {
            "u5" => Variant::U5,
            _ => Variant::L4,
        };
        r.finish()?;
        Ok(Crs::build_variant(variant))
    }

    /// Build one directly — the route a test takes — with the 6-bit `TRIM`.
    #[must_use]
    pub fn build() -> Crs {
        Crs::build_variant(Variant::L4)
    }

    /// Build one of `variant` directly.
    #[must_use]
    pub fn build_variant(variant: Variant) -> Crs {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(variant)),
            variant,
            irq: Mutex::with_rank(LockRank::WIRE, None),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "crs",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Crs { regs, region }
    }

    /// `CR.TRIM`, the oscillator trim firmware last wrote (32 out of reset,
    /// 64 on the `u5` variant).
    #[must_use]
    pub fn trim(&self) -> u32 {
        (self.regs.state.lock().cr & self.regs.variant.trim()) >> 8
    }

    /// Which `TRIM` field the block has.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.regs.variant
    }

    /// Whether `CR.CEN` is set: the block is enabled and `CFGR` is locked.
    #[must_use]
    pub fn enabled(&self) -> bool {
        self.regs.state.lock().cr & CR_CEN != 0
    }

    /// The level the interrupt is driven to.
    #[must_use]
    pub fn irq_level(&self) -> Level {
        Level::from_bool(self.regs.state.lock().irq())
    }
}

impl Device for Crs {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the region and the board's
        // `wire` statements reach the pins through `connect`.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds: APB register state with no battery behind it.
        *self.regs.state.lock() = State::reset(self.regs.variant);
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.cr)?;
        w.write_u32(state.cfgr)?;
        w.write_u32(state.isr)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let state = State {
            cr: r.read_u32()?,
            cfgr: r.read_u32()?,
            isr: r.read_u32()?,
        };
        if state.cr & !self.regs.variant.cr_stored() != 0 {
            return Err(Error::State(format!(
                "snapshot has CRS CR at {:#010x}, with bits the register does not store",
                state.cr
            )));
        }
        if state.cfgr & !CFGR_MASK != 0 {
            return Err(Error::State(format!(
                "snapshot has CRS CFGR at {:#010x}, with reserved bits set",
                state.cfgr
            )));
        }
        if state.isr & !ISR_REACHABLE != 0 {
            return Err(Error::State(format!(
                "snapshot has CRS ISR at {:#010x}, which no sync here produces",
                state.isr
            )));
        }
        *self.regs.state.lock() = state;
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: String::from(port),
                message: format!("a CRS drives `{IRQ_PIN}`"),
            });
        }
        *self.regs.irq.lock() = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`; the interrupt is an output.
        gate::sink(&self.regs, port, sources)
    }
}

impl Instance for Crs {}

/// The `st.crs` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 clock recovery system: the HSI48 trim registers, a software sync, and its \
              interrupt",
    properties: &[PropertySpec {
        name: "variant",
        kind: ValueKind::Str,
        required: false,
        summary: "`l4` (default; 6-bit TRIM, CR resets to 0x2000) or `u5` (7-bit TRIM, CR resets \
                  to 0x4000)",
    }],
    construct: |props| Ok(Box::new(Crs::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Crs::new(props)?)))
}

/// What the validator should know about `st.crs`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["l4", "u5"]))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out);
    // The block's `RCC` clock-enable and reset bits.
    gate::ports(schema)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicBool, Ordering};
    use crate::core::wire::{Wire, WireIdAllocator, WireSink};
    use alloc::vec::Vec;

    const CR: u64 = 0x00;
    const CFGR: u64 = 0x04;
    const ISR: u64 = 0x08;
    const ICR: u64 = 0x0c;

    const SYNCOKIE: u32 = 1 << 0;
    const ESYNCIE: u32 = 1 << 3;

    fn read(d: &Crs, offset: u64) -> u32 {
        let mut buf = [0u8; 4];
        d.regs
            .read(offset, &mut buf, MemAttrs::DEFAULT)
            .expect("a word read is legal");
        u32::from_le_bytes(buf)
    }

    fn write(d: &Crs, offset: u64, value: u32) {
        d.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
    }

    fn peek(d: &Crs, offset: u64) -> u32 {
        let mut buf = [0u8; 4];
        d.regs
            .read(offset, &mut buf, MemAttrs::DEBUG)
            .expect("a debug word read is legal");
        u32::from_le_bytes(buf)
    }

    #[derive(Debug, Default)]
    struct Probe {
        high: AtomicBool,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.high.store(level.is_high(), Ordering::Relaxed);
        }
    }

    impl Probe {
        fn high(&self) -> bool {
            self.high.load(Ordering::Relaxed)
        }
    }

    fn watch(d: &Crs) -> Arc<Probe> {
        let id = WireIdAllocator::new().alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(d, IRQ_PIN, WireSource::new(wire, id)).expect("the CRS output");
        probe
    }

    // -----------------------------------------------------------------------
    // The register face
    // -----------------------------------------------------------------------

    #[test]
    fn reset_values_are_the_reference_manuals() {
        let d = Crs::build();
        assert_eq!(read(&d, CR), 0x0000_2000);
        assert_eq!(read(&d, CFGR), 0x2022_bb7f);
        assert_eq!(read(&d, ISR), 0);
        assert_eq!(read(&d, ICR), 0);
        assert_eq!(d.trim(), 32);
        assert!(!d.enabled());
        let mut buf = [0u8; 4];
        assert!(d.regs.read(0x10, &mut buf, MemAttrs::DEFAULT).is_err());
        assert!(d.regs.write(0x10, &buf, MemAttrs::DEFAULT).is_err());
    }

    #[test]
    fn cr_stores_its_fields_and_nothing_reserved() {
        let d = Crs::build();
        write(&d, CR, !CR_SWSYNC);
        assert_eq!(read(&d, CR), 0x0000_3f6f);
        assert_eq!(d.trim(), 0x3f);
        assert!(d.enabled());
        write(&d, CR, 0x0000_2a00);
        assert_eq!(read(&d, CR), 0x0000_2a00);
        assert_eq!(d.trim(), 0x2a);
    }

    #[test]
    fn cfgr_takes_writes_only_while_the_counter_is_disabled() {
        let d = Crs::build();
        write(&d, CFGR, 0x2022_bb7e);
        assert_eq!(read(&d, CFGR), 0x2022_bb7e);
        // Reserved bits 27 and 30 are not stored.
        write(&d, CFGR, u32::MAX);
        assert_eq!(read(&d, CFGR), 0xb7ff_ffff);
        write(&d, CFGR, 0x2022_bb7e);
        // Once the counter is enabled the register is locked...
        write(&d, CR, CR_CEN | 0x2a00);
        write(&d, CFGR, 0);
        assert_eq!(read(&d, CFGR), 0x2022_bb7e);
        assert_eq!(read(&d, CR), CR_CEN | 0x2a00);
        // ...until it is disabled again.
        write(&d, CR, 0x2a00);
        write(&d, CFGR, 0x0001_0000);
        assert_eq!(read(&d, CFGR), 0x0001_0000);
    }

    #[test]
    fn a_software_sync_is_in_step_with_no_frequency_error() {
        let d = Crs::build();
        write(&d, CR, CR_CEN | CR_SWSYNC | 0x2000);
        assert_eq!(read(&d, CR), CR_CEN | 0x2000, "SWSYNC reads as zero");
        let isr = read(&d, ISR);
        assert_eq!(isr, ISR_ESYNCF | ISR_SYNCOKF);
        assert_eq!(isr >> 16, 0, "FECAP: no error captured");
        assert_eq!(isr & (1 << 15), 0, "FEDIR");
        assert_eq!(d.trim(), 32, "and nothing retrims");
        // Without CEN it is answered the same way.
        let d = Crs::build();
        write(&d, CR, CR_SWSYNC | 0x2000);
        assert_eq!(read(&d, ISR), ISR_ESYNCF | ISR_SYNCOKF);
    }

    #[test]
    fn icr_clears_the_flags_written_and_isr_is_read_only() {
        let d = Crs::build();
        write(&d, ISR, u32::MAX);
        assert_eq!(read(&d, ISR), 0, "a write to ISR sets nothing");
        write(&d, CR, CR_SWSYNC | 0x2000);
        write(&d, ISR, 0);
        assert_eq!(
            read(&d, ISR),
            ISR_ESYNCF | ISR_SYNCOKF,
            "and clears nothing"
        );
        write(&d, ICR, ISR_SYNCOKF);
        assert_eq!(read(&d, ISR), ISR_ESYNCF, "only the bit written");
        assert_eq!(read(&d, ICR), 0);
        write(&d, ICR, u32::MAX);
        assert_eq!(read(&d, ISR), 0);
    }

    #[test]
    fn bytes_and_halfwords_reach_only_their_lanes() {
        let d = Crs::build();
        // TRIM alone, as a byte at CR + 1: the enables and CEN are untouched.
        write(&d, CR, CR_CEN | SYNCOKIE | 0x2000);
        d.regs.write(CR + 1, &[0x15], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&d, CR), CR_CEN | SYNCOKIE | 0x1500);
        let mut byte = [0u8; 1];
        d.regs.read(CR + 1, &mut byte, MemAttrs::DEFAULT).unwrap();
        assert_eq!(byte[0], 0x15);
        // A byte that does not cover SWSYNC raises no sync.
        d.regs.write(CR + 1, &[0xff], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&d, ISR), 0);
        // The upper half of CFGR, with the counter off.
        write(&d, CR, 0x2000);
        d.regs
            .write(CFGR + 2, &[0x34, 0x12], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&d, CFGR), 0x1234_bb7f);
        let mut half = [0u8; 2];
        d.regs.read(CFGR + 2, &mut half, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u16::from_le_bytes(half), 0x1234);
        // An access that runs off the end of its word is refused.
        let mut word = [0u8; 4];
        assert!(d.regs.read(CR + 2, &mut word, MemAttrs::DEFAULT).is_err());
        assert!(d.regs.write(CR + 2, &word, MemAttrs::DEFAULT).is_err());
        let c = d.regs.constraints();
        for width in [Width::U8, Width::U16, Width::U32] {
            assert!(c.check(CR, width, MemAttrs::DEFAULT).is_ok());
        }
    }

    #[test]
    fn a_debug_read_is_the_same_read_and_changes_nothing() {
        let d = Crs::build();
        write(&d, CR, CR_CEN | CR_SWSYNC | 0x2000);
        let before = *d.regs.state.lock();
        for offset in [CR, CFGR, ISR, ICR] {
            assert_eq!(peek(&d, offset), read(&d, offset));
        }
        assert_eq!(*d.regs.state.lock(), before);
    }

    // -----------------------------------------------------------------------
    // The interrupt
    // -----------------------------------------------------------------------

    #[test]
    fn the_interrupt_follows_a_flag_and_its_enable() {
        let d = Crs::build();
        let probe = watch(&d);
        assert!(!probe.high());
        // A sync with nothing enabled sets the flags and not the line.
        write(&d, CR, CR_CEN | CR_SWSYNC | 0x2000);
        assert!(!probe.high());
        assert_eq!(d.irq_level(), Level::Low);
        // Enabling over a standing flag raises it at once.
        write(&d, CR, CR_CEN | SYNCOKIE | 0x2000);
        assert!(probe.high());
        assert_eq!(d.irq_level(), Level::High);
        // Clearing the other flag changes nothing; clearing this one lowers it.
        write(&d, ICR, ISR_ESYNCF);
        assert!(probe.high());
        write(&d, ICR, ISR_SYNCOKF);
        assert!(!probe.high());
        // A sync with the enable already set raises it, and dropping the
        // enable masks the flag without clearing it.
        write(&d, CR, CR_CEN | ESYNCIE | CR_SWSYNC | 0x2000);
        assert!(probe.high());
        write(&d, CR, CR_CEN | 0x2000);
        assert!(!probe.high());
        assert_eq!(read(&d, ISR), ISR_ESYNCF | ISR_SYNCOKF);
    }

    #[test]
    fn the_output_is_one_and_the_gate_adds_two_inputs() {
        let d = Crs::build();
        let id = WireId::new(9);
        let dummy = || WireSource::new(Wire::builder().source(id).build_shared(), id);
        assert!(Device::connect(&d, "sync", dummy()).is_err());
        assert_eq!(
            schema().port_named(IRQ_PIN).map(|p| p.dir),
            Some(PortDir::Out)
        );
        assert!(Device::sink(&d, IRQ_PIN, &[id]).is_none(), "an output");
        for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
            assert!(schema().port_named(pin).is_some());
            assert!(Device::sink(&d, pin, &[id]).is_some());
        }
        assert!(Device::region(&d, "").is_some());
        assert!(Device::region(&d, "regs").is_some());
        assert!(Device::region(&d, "pma").is_none());
    }

    // -----------------------------------------------------------------------
    // The clock gate and reset
    // -----------------------------------------------------------------------

    #[test]
    fn a_gated_block_reads_zero_and_drops_writes() {
        let d = Crs::build();
        write(&d, CFGR, 0x2022_bb7e);
        let id = WireId::new(1);
        let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("`enable`");
        assert_eq!(read(&d, CR), 0);
        assert_eq!(read(&d, CFGR), 0);
        write(&d, CFGR, 0);
        write(&d, CR, CR_SWSYNC);
        pin.sink.set_level(id, 0, Level::High);
        assert_eq!(read(&d, CFGR), 0x2022_bb7e, "kept");
        assert_eq!(read(&d, CR), CR_RESET);
        assert_eq!(read(&d, ISR), 0, "the gated SWSYNC raised nothing");
    }

    #[test]
    fn the_reset_pin_and_device_reset_restore_the_reset_values() {
        // What firmware does first: pulse the peripheral reset, then
        // configure.
        let d = Crs::build();
        let probe = watch(&d);
        write(&d, CFGR, 0x0001_0000);
        write(&d, CR, CR_CEN | SYNCOKIE | CR_SWSYNC | 0x1500);
        assert!(probe.high());
        let id = WireId::new(2);
        let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("`reset`");
        pin.sink.set_level(id, 0, Level::High);
        assert_eq!(read(&d, CR), 0, "deaf while held in reset");
        pin.sink.set_level(id, 0, Level::Low);
        assert_eq!(*d.regs.state.lock(), State::reset(Variant::L4));
        assert!(!probe.high());
        // And CFGR is writable again: the reset cleared CEN.
        write(&d, CFGR, 0x2022_bb7e);
        assert_eq!(read(&d, CFGR), 0x2022_bb7e);

        write(&d, CR, CR_CEN | SYNCOKIE | CR_SWSYNC | 0x1500);
        Device::reset(&d, ResetKind::Cold);
        assert_eq!(*d.regs.state.lock(), State::reset(Variant::L4));
        assert!(!probe.high());
    }

    // -----------------------------------------------------------------------
    // Snapshots and properties
    // -----------------------------------------------------------------------

    fn chunk_of(words: [u32; 3]) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("crs", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("crs", CLASS_NAME, STATE_VERSION).unwrap();
            for word in words {
                chunk.write_u32(word).unwrap();
            }
        }
        w.to_vec().unwrap()
    }

    fn snapshot(d: &Crs) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("crs", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("crs", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(d, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    }

    fn restore(d: &Crs, bytes: &[u8]) -> Result<()> {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("crs", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(d, &mut chunk.reader())
    }

    #[test]
    fn a_snapshot_round_trips_to_an_identical_state() {
        let saved = Crs::build();
        write(&saved, CFGR, 0x2022_bb7e);
        write(
            &saved,
            CR,
            CR_CEN | CR_AUTOTRIMEN | SYNCOKIE | CR_SWSYNC | 0x1500,
        );
        write(&saved, ICR, ISR_ESYNCF);
        let bytes = snapshot(&saved);

        let restored = Crs::build();
        let probe = watch(&restored);
        restore(&restored, &bytes).unwrap();
        let before = *saved.regs.state.lock();
        let after = *restored.regs.state.lock();
        assert_eq!(after, before);
        assert!(probe.high(), "the pending flag survives and is driven");
        assert_eq!(restored.irq_level(), saved.irq_level());
        assert_eq!(snapshot(&restored), bytes, "the state hash");
        // CEN came back with it, so CFGR is still locked.
        write(&restored, CFGR, 0);
        assert_eq!(read(&restored, CFGR), 0x2022_bb7e);
    }

    #[test]
    fn a_snapshot_no_register_could_hold_is_refused() {
        let d = Crs::build();
        // SWSYNC stored in CR, a reserved CFGR bit, an error flag in ISR.
        for words in [
            [CR_RESET | CR_SWSYNC, CFGR_RESET, 0],
            [CR_RESET, CFGR_RESET | (1 << 27), 0],
            [CR_RESET, CFGR_RESET, 1 << 2],
        ] {
            assert!(restore(&d, &chunk_of(words)).is_err());
            assert_eq!(
                *d.regs.state.lock(),
                State::reset(Variant::L4),
                "and nothing moved"
            );
        }
        assert!(restore(&d, &chunk_of([CR_RESET, CFGR_RESET, ISR_SYNCOKF])).is_ok());
    }

    #[test]
    fn the_class_takes_a_clock_and_a_variant() {
        assert!(Crs::new(&Props::new()).is_ok());
        assert!(Crs::new(&Props::new().with("clock", 48_000_000u64)).is_ok());
        assert!(Crs::new(&Props::new().with("trim", 32u64)).is_err());
        assert!(Crs::new(&Props::new().with("variant", "h7")).is_err());
        assert_eq!(
            Crs::new(&Props::new().with("variant", "u5"))
                .expect("u5")
                .variant(),
            Variant::U5
        );
        assert_eq!(CLASS.name, "st.crs");
        assert_eq!(CLASS.properties.len(), 1);
    }

    #[test]
    fn the_u5_variant_has_a_seven_bit_trim_resetting_to_64() {
        // RM0456 `CRS_CR`: TRIM is bits 14:8, reset 64 (`CRS_CR_TRIM_Msk`,
        // 0x7F << 8, in stm32u585xx.h).
        let d = Crs::build_variant(Variant::U5);
        assert_eq!(read(&d, CR), 0x0000_4000);
        assert_eq!(d.trim(), 64);
        write(&d, CR, !CR_SWSYNC);
        assert_eq!(read(&d, CR), 0x0000_7f6f);
        assert_eq!(d.trim(), 0x7f);
        Device::reset(&d, ResetKind::Cold);
        assert_eq!(read(&d, CR), CR_RESET_U5);
        // A snapshot with bit 14 set is one the u5 block can hold.
        write(&d, CR, 0x0000_4a00);
        let bytes = snapshot(&d);
        let restored = Crs::build_variant(Variant::U5);
        restore(&restored, &bytes).expect("a u5 CR round-trips");
        assert_eq!(read(&restored, CR), 0x0000_4a00);
        // The 6-bit block refuses it.
        assert!(restore(&Crs::build(), &bytes).is_err());
    }
}
