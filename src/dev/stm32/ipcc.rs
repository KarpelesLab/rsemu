//! The STM32WB inter-processor communication controller.
//!
//! One class, `st.ipcc`: the doorbell block between the WB's two cores — the
//! Cortex-M4 that runs the application (processor 1, CPU1) and the Cortex-M0+
//! that runs the radio stack (processor 2, CPU2). It carries no data. Each of
//! its six channels is one flag per direction, and the mailbox itself is a
//! table in shared SRAM2 that the two sides agree on; the IPCC only says
//! "there is something in channel *n* for you" and "you may write channel *n*
//! again".
//!
//! # The register map
//!
//! RM0434 Rev 16 §9.4 (Table 50 is the map), which agrees with ST CMSIS
//! `stm32wb55xx.h` (`IPCC_TypeDef`, `IPCC_CommonTypeDef`) on every offset and
//! bit. The first four registers are processor 1's and the next four the same
//! four for processor 2:
//!
//! | Offset | Register | What it holds |
//! | --- | --- | --- |
//! | `0x00` / `0x10` | `C1CR` / `C2CR` | `RXOIE` (bit 0) and `TXFIE` (bit 16): the two interrupt enables; reset 0 (§9.4.1, §9.4.5) |
//! | `0x04` / `0x14` | `C1MR` / `C2MR` | `CHnOM` (bits 0–5) masks channel *n*'s RX-occupied interrupt, `CHnFM` (bits 16–21) its TX-free one; reset `0xFFFF_FFFF` (§9.4.2, §9.4.6) |
//! | `0x08` / `0x18` | `C1SCR` / `C2SCR` | `CHnC` (bit *n*) clears the *other* side's flag, `CHnS` (bit 16+*n*) sets this side's; "reading this register always returns 0x0000 0000" (§9.4.3, §9.4.7) |
//! | `0x0C` / `0x1C` | `C1TOC2SR` / `C2TOC1SR` | read-only: `CHnF` (bits 0–5), set while channel *n* holds a message for the other side; reset 0 (§9.4.4, §9.4.8) |
//! | `0x3F0` | `HWCFGR` | `0x0000_0006`: six channels (SVD) |
//! | `0x3F4` | `VERR` | `0x0000_0010`: revision 1.0 (SVD) |
//! | `0x3F8` | `IPIDR` | `0x0010_0071` (SVD) |
//! | `0x3FC` | `SIDR` | `0xA3C5_DD01` (SVD) |
//!
//! RM0434 gives each mask register's reset value as `0xFFFF_FFFF`, reserved
//! bits included, and says reserved bits "must be kept at reset value"; so
//! they read back set, and writes do not move them. Table 50 stops at
//! `C2TOC1SR`: the identification block is ST's `STM32WB55_CM4.svd`
//! (Apache-2.0) alone, and RM0434 does not say what the gaps do. Every other
//! offset in the kilobyte reads as zero and ignores writes.
//!
//! The registers "must be accessed by words (32-bit). Byte (8-bit) and
//! half-word (16-bit) accesses are not permitted and do not generate a bus
//! error" (§9.4) — unlike the HSEM's, which do. What such an access does
//! instead RM0434 does not say. Here an aligned byte or halfword access
//! completes without a fault and does nothing: a write is dropped, so a byte
//! of `CxSCR` rings no doorbell, and a read answers zero.
//!
//! # A channel, end to end
//!
//! What ST's WPAN transport does with channel *n* in the CPU1→CPU2 direction:
//!
//! 1. CPU1 fills the mailbox slot in SRAM2, then writes `C1SCR.CHnS`.
//!    `C1TOC2SR.CHnF` sets.
//! 2. CPU2 sees it — its `RXOIE` interrupt, if it unmasked `CHnOM` in
//!    `C2MR`, or a poll of `C1TOC2SR` — reads the slot, and writes
//!    `C2SCR.CHnC`. `C1TOC2SR.CHnF` clears.
//! 3. CPU1, waiting with `TXFIE` set and `CHnFM` clear in `C1MR`, takes its
//!    TX-free interrupt and may write the channel again.
//!
//! The other direction is the mirror image through `C2SCR.CHnS`,
//! `C2TOC1SR` and `C1SCR.CHnC`.
//!
//! # The four interrupts
//!
//! RM0434 §9.3.4: the RX-occupied line "indicates when an unmasked channel
//! status indicates occupied (CHnF = 1)" and the TX-free line "when an
//! unmasked channel status indicates free (CHnF = 0)", each behind its
//! processor's enable — levels, not edges. Table 49 and §9.4 say which status
//! register each enable and mask goes with. Recomputed after every write:
//!
//! | Output | High while |
//! | --- | --- |
//! | `c1-rx` | `C1CR.RXOIE` and some channel has `C2TOC1SR.CHnF` set with `C1MR.CHnOM` clear |
//! | `c1-tx` | `C1CR.TXFIE` and some channel has `C1TOC2SR.CHnF` clear with `C1MR.CHnFM` clear |
//! | `c2-rx` | `C2CR.RXOIE` and some channel has `C1TOC2SR.CHnF` set with `C2MR.CHnOM` clear |
//! | `c2-tx` | `C2CR.TXFIE` and some channel has `C2TOC1SR.CHnF` clear with `C2MR.CHnFM` clear |
//!
//! On an STM32WB55 `c1-rx` is NVIC line 44 (`IPCC_C1_RX_IT`) and `c1-tx`
//! line 45 (`IPCC_C1_TX_IT`), RM0434 §15.4 Table 72, and the two `c2` lines
//! go to CPU2, which has them both on its line 19 (Table 73). The board file
//! draws those wires; nothing here knows the numbers.
//!
//! # Which processor is asking
//!
//! None of these registers is banked by bus master: processor 1 drives the
//! `C1*` registers and processor 2 the `C2*` ones by address alone, which is
//! all a CPU2 model needs — it reaches `0x10`–`0x1C` through the ordinary
//! memory space like any other bus master. The block therefore ignores
//! `MemAttrs::requester`. A firmware on one core that writes the other core's
//! registers gets exactly what the hardware would give it.
//!
//! # The clock
//!
//! `enable` is `RCC_AHB3ENR.IPCCEN`, bit 20, and `reset` is
//! `RCC_AHB3RSTR.IPCCRST`, the same bit (RM0434 §6.4.19, §6.4.12). CPU2 has
//! its own enable for the block in `RCC_C2AHB3ENR`, bit 20 again (§6.4.37); the `enable` pin ORs
//! every wire drawn to it, so a board that models both draws both. [`gate`]
//! has what a gated block does. The interrupt outputs hold their level while
//! the gate is shut, which is what most of the family's models do (see
//! [`gate`]'s note on level outputs).
//!
//! # Sources
//!
//! ST **RM0434 Rev 16**, chapter 9 "Inter-processor communication controller
//! (IPCC)", for the register map, the reset values, the channel protocol, the
//! interrupt equations and the access width; §6.4 (RCC) for the clock bits;
//! §15.4 for the interrupt lines. ST CMSIS `stm32wb55xx.h` (Apache-2.0) for
//! the same offsets and bits as names; ST `STM32WB55_CM4.svd` (Apache-2.0)
//! for the identification values, which RM0434 does not list. ST's BSD-3 WB HAL (`stm32wbxx_hal_ipcc.c`) was read
//! for what firmware polls, not copied. No emulator source of any licence was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.ipcc";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// Processor 1's RX-occupied interrupt (`IPCC_C1_RX`, NVIC 44 on a WB55).
pub const C1_RX_PIN: &str = "c1-rx";
/// Processor 1's TX-free interrupt (`IPCC_C1_TX`, NVIC 45 on a WB55).
pub const C1_TX_PIN: &str = "c1-tx";
/// Processor 2's RX-occupied interrupt.
pub const C2_RX_PIN: &str = "c2-rx";
/// Processor 2's TX-free interrupt.
pub const C2_TX_PIN: &str = "c2-tx";

/// The four outputs, in [`Output`] order.
const PINS: [&str; 4] = [C1_RX_PIN, C1_TX_PIN, C2_RX_PIN, C2_TX_PIN];

/// The aperture: one kilobyte, the identification block at its top.
pub const REGISTER_BYTES: u64 = 0x400;

/// How many channels each direction has (`HWCFGR.CHANNELS`).
pub const CHANNELS: u32 = 6;

/// One bit per channel.
const CH_MASK: u32 = (1 << CHANNELS) - 1;

/// `CxCR.RXOIE`, bit 0.
const CR_RXOIE: u32 = 1 << 0;
/// `CxCR.TXFIE`, bit 16.
const CR_TXFIE: u32 = 1 << 16;
/// The bits `CxCR` implements.
const CR_MASK: u32 = CR_RXOIE | CR_TXFIE;

/// Where `CxMR.CHnFM` and `CxSCR.CHnS` start.
const HIGH_SHIFT: u32 = 16;
/// The bits `CxMR` implements: `CHnOM` and `CHnFM`.
const MR_MASK: u32 = CH_MASK | (CH_MASK << HIGH_SHIFT);
/// `CxMR`'s reset value, every interrupt masked (RM0434 §9.4.2, §9.4.6).
const MR_RESET: u32 = 0xffff_ffff;

/// `HWCFGR`: `CHANNELS = 6`.
const HWCFGR: u32 = 0x0000_0006;
/// `VERR`: `MAJREV = 1`, `MINREV = 0`.
const VERR: u32 = 0x0000_0010;
/// `IPIDR`.
const IPIDR: u32 = 0x0010_0071;
/// `SIDR`.
const SIDR: u32 = 0xa3c5_dd01;

/// The IPCC's register file.
///
/// Indexed by processor: `[0]` is processor 1's, `[1]` processor 2's. `sr[0]`
/// is `C1TOC2SR` — the channels processor 1 has filled — and `sr[1]` is
/// `C2TOC1SR`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cr: [u32; 2],
    mr: [u32; 2],
    sr: [u32; 2],
}

impl Default for State {
    fn default() -> State {
        State {
            cr: [0; 2],
            mr: [MR_RESET; 2],
            sr: [0; 2],
        }
    }
}

impl State {
    /// Processor `p`'s RX-occupied level: a channel the *other* side filled,
    /// not masked here.
    const fn rx(&self, p: usize) -> bool {
        let other = self.sr[1 - p];
        self.cr[p] & CR_RXOIE != 0 && other & !self.mr[p] & CH_MASK != 0
    }

    /// Processor `p`'s TX-free level: a channel of *its own* that is empty,
    /// not masked here.
    const fn tx(&self, p: usize) -> bool {
        let free = !self.sr[p];
        self.cr[p] & CR_TXFIE != 0 && free & !(self.mr[p] >> HIGH_SHIFT) & CH_MASK != 0
    }

    /// All four outputs, in [`PINS`] order.
    const fn levels(&self) -> [bool; 4] {
        [self.rx(0), self.tx(0), self.rx(1), self.tx(1)]
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    /// The four interrupt outputs, in [`PINS`] order, taken at realize.
    irq: Mutex<[Option<WireSource>; 4]>,
    /// `RCC_AHB3ENR.IPCCEN` (and `RCC_C2AHB3ENR.IPCCEN`) and
    /// `RCC_AHB3RSTR.IPCCRST`, as a board's wires deliver them.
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
    /// Drive every connected output to what the flags now say.
    ///
    /// Called with **no lock of this device held**, as the re-entrancy
    /// contract requires: a sink may call straight back in. A wire suppresses
    /// a repeat of its current level, so driving all four is cheap.
    fn refresh_irq(&self) {
        let levels = self.state.lock().levels();
        let sources = self.irq.lock().clone();
        for (source, high) in sources.iter().zip(levels) {
            if let Some(source) = source {
                source.set(Level::from_bool(high));
            }
        }
    }

    /// One register's value. Nothing here has a read side effect.
    fn read_register(&self, offset: u64) -> u32 {
        let state = self.state.lock();
        match offset {
            0x00 => state.cr[0],
            0x04 => state.mr[0],
            0x0c => state.sr[0],
            0x10 => state.cr[1],
            0x14 => state.mr[1],
            0x1c => state.sr[1],
            0x3f0 => HWCFGR,
            0x3f4 => VERR,
            0x3f8 => IPIDR,
            0x3fc => SIDR,
            // `CxSCR` is write-only, and the rest of the kilobyte is reserved.
            _ => 0,
        }
    }

    /// Write one register.
    fn write_register(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        match offset {
            0x00 | 0x10 => state.cr[side(offset)] = value & CR_MASK,
            0x04 | 0x14 => {
                let p = side(offset);
                state.mr[p] = (state.mr[p] & !MR_MASK) | (value & MR_MASK);
            }
            0x08 | 0x18 => {
                let p = side(offset);
                // `CHnC` frees a channel the *other* side filled; `CHnS` fills
                // one of this side's own. Different flags, so one write may
                // carry both without an order between them mattering.
                state.sr[1 - p] &= !(value & CH_MASK);
                state.sr[p] |= (value >> HIGH_SHIFT) & CH_MASK;
            }
            // The status registers and the identification block are
            // read-only; everything else is reserved.
            _ => {}
        }
    }
}

/// Which processor's register `offset` is: 0 below `0x10`, 1 from it.
const fn side(offset: u64) -> usize {
    if offset < 0x10 { 0 } else { 1 }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB3RSTR.IPCCRST`: every channel empty, every interrupt masked
        // and disabled — which is what `Device::reset` does.
        *self.state.lock() = State::default();
        self.refresh_irq();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if offset >= REGISTER_BYTES {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // No `IPCCEN`, or `IPCCRST` standing: the block reads as zero
            // ([`gate`](super::gate)), for a debugger too.
            dst.fill(0);
            return Ok(());
        }
        if dst.len() != 4 {
            // A byte or halfword: "not permitted and do not generate a bus
            // error" (RM0434 §9.4). No value is promised, so none is given.
            dst.fill(0);
            return Ok(());
        }
        // No register here changes on a read, so a debug read is the same
        // read (`MemAttrs::debug`, `ROADMAP.md` §15 invariant 5).
        let bytes = self.read_register(offset).to_le_bytes();
        for (slot, byte) in dst.iter_mut().zip(bytes) {
            *slot = byte;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if offset >= REGISTER_BYTES {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write to `CxSCR` would ring a doorbell the other core
            // acts on. There is no harmless version.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: a doorbell rung at an unclocked block is lost.
            return Ok(());
        }
        if src.len() != 4 {
            // A byte or halfword: not permitted, but no bus error either
            // (RM0434 §9.4). It does nothing — half a `CxSCR` word is not a
            // doorbell anybody rang on purpose.
            return Ok(());
        }
        let mut word = [0u8; 4];
        for (slot, byte) in word.iter_mut().zip(src) {
            *slot = *byte;
        }
        self.write_register(offset, u32::from_le_bytes(word));
        // Outside the critical section, as the re-entrancy contract requires.
        self.refresh_irq();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // Bytes and halfwords reach the block, which drops them: RM0434 §9.4
        // forbids them but says they raise no bus error. Alignment is still
        // required — a misaligned word is the core's to split or fault on.
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32WB inter-processor communication controller.
#[derive(Debug)]
pub struct Ipcc {
    regs: Arc<Registers>,
    region: RegionRef,
}

/// One of the four interrupt outputs, for [`Ipcc::level`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    /// `c1-rx`.
    C1Rx,
    /// `c1-tx`.
    C1Tx,
    /// `c2-rx`.
    C2Rx,
    /// `c2-tx`.
    C2Tx,
}

impl Ipcc {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Ipcc> {
        let mut r = props.reader();
        // `clock` belongs to the machine and every class accepts it.
        r.touch("clock");
        r.finish()?;
        Ok(Ipcc::build())
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn build() -> Ipcc {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            irq: Mutex::with_rank(LockRank::WIRE, [None, None, None, None]),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "ipcc",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Ipcc { regs, region }
    }

    /// The level `output` is being driven to.
    #[must_use]
    pub fn level(&self, output: Output) -> Level {
        Level::from_bool(self.regs.state.lock().levels()[output as usize])
    }

    /// `C1TOC2SR`: the channels processor 1 has filled for processor 2.
    #[must_use]
    pub fn c1_to_c2(&self) -> u32 {
        self.regs.state.lock().sr[0]
    }

    /// `C2TOC1SR`: the channels processor 2 has filled for processor 1.
    #[must_use]
    pub fn c2_to_c1(&self) -> u32 {
        self.regs.state.lock().sr[1]
    }
}

impl Device for Ipcc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a `map` statement places the region and the board's
        // `wire` statements reach the pins through `connect`.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds: AHB register state with no battery behind it.
        *self.regs.state.lock() = State::default();
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for p in 0..2 {
            w.write_u32(state.cr[p])?;
            w.write_u32(state.mr[p])?;
            w.write_u32(state.sr[p])?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::default();
        for p in 0..2 {
            state.cr[p] = r.read_u32()?;
            state.mr[p] = r.read_u32()?;
            state.sr[p] = r.read_u32()?;
        }
        for p in 0..2 {
            if state.cr[p] & !CR_MASK != 0
                || state.mr[p] & !MR_MASK != MR_RESET & !MR_MASK
                || state.sr[p] & !CH_MASK != 0
            {
                return Err(Error::State(format!(
                    "snapshot has IPCC processor {} with CR={:#x} MR={:#x} SR={:#x}, \
                     which sets bits the block does not have",
                    p + 1,
                    state.cr[p],
                    state.mr[p],
                    state.sr[p]
                )));
            }
        }
        *self.regs.state.lock() = state;
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: String::from(port),
                message: format!(
                    "an IPCC drives `{C1_RX_PIN}`, `{C1_TX_PIN}`, `{C2_RX_PIN}` and `{C2_TX_PIN}`"
                ),
            });
        };
        self.regs.irq.lock()[n] = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if PINS.contains(&port) {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`; the four interrupts are outputs.
        gate::sink(&self.regs, port, sources)
    }
}

impl Instance for Ipcc {}

/// The `st.ipcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32WB inter-processor communication controller: six doorbell channels each way",
    properties: &[],
    construct: |props| Ok(Box::new(Ipcc::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ipcc::new(props)?)))
}

/// What the validator should know about `st.ipcc`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME).region("").region("regs");
    for pin in PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    // `RCC_AHB3ENR.IPCCEN` and `RCC_AHB3RSTR.IPCCRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
