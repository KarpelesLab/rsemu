//! The STM32U5 general-purpose DMA controller (GPDMA).
//!
//! One class, `st.gpdma`: GPDMA1 of an STM32U5 (RM0456 Rev 7 §17), sixteen
//! channels, each programmed directly or by a **linked list** of transfers
//! read from memory, with a TrustZone and privilege state per channel. It is
//! a different machine from the F4/L4 controllers `st.dma` models — no
//! stream/channel split, no `NDTR`, a source and a destination data width of
//! its own each, and the register file reloaded from memory between blocks —
//! so it is a class of its own rather than a third face of that one.
//!
//! # The registers
//!
//! Offsets are the CMSIS `DMA_TypeDef` and `DMA_Channel_TypeDef` of
//! `stm32u585xx.h`; channel *x*'s block starts at `0x50 + 0x80·x`.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `SECCFGR` | `SECx`; Secure privileged writes, a locked or enabled channel's bit kept |
//! | `0x04` | `PRIVCFGR` | `PRIVx`; privileged writes, a Secure channel's bit by Secure ones only |
//! | `0x08` | `RCFGLOCKR` | `LOCKx`, set-only, Secure privileged, nothing with `TZEN = 0` |
//! | `0x0C` | `MISR` | the Non-secure channels' masked interrupt status |
//! | `0x10` | `SMISR` | the Secure channels' |
//! | `+0x00` | `CxLBAR` | `LBA[31:16]`, the linked list's 64 KiB window |
//! | `+0x0C` | `CxFCR` | write one to clear a flag |
//! | `+0x10` | `CxSR` | `IDLEF` (resets set), `TCF`, `HTF`, `DTEF`, `ULEF`, `USEF`, `SUSPF`, `TOF` |
//! | `+0x14` | `CxCR` | `EN`, `RESET`, `SUSP`, the seven enables, `LSM`, `LAP`, `PRIO` |
//! | `+0x40` | `CxTR1` | widths, increments, burst lengths, `PAM`, the exchanges, `SSEC`/`DSEC` |
//! | `+0x44` | `CxTR2` | `REQSEL`, `SWREQ`, `DREQ`, `BREQ`, the trigger fields, `TCEM` |
//! | `+0x48` | `CxBR1` | `BNDT`, and on channels 12–15 `BRC` and the four decrement bits |
//! | `+0x4C`/`+0x50` | `CxSAR`/`CxDAR` | the addresses, moving as the transfer does |
//! | `+0x54`/`+0x58` | `CxTR3`/`CxBR2` | channels 12–15: the burst and block address offsets |
//! | `+0x7C` | `CxLLR` | the update bits and `LA[15:2]` |
//!
//! A channel's registers are "secure or nonsecure depending on the secure
//! state of channel x" and likewise privileged (§17.4.14–15): a Non-secure
//! access to a Secure channel's registers reads zero and is ignored, as is an
//! unprivileged one to a privileged channel's. `TR1`, `TR2`, `BR1`, `SAR`,
//! `DAR`, `TR3`, `BR2` and `LLR` are read-only while `EN` is set.
//!
//! # A transfer
//!
//! Writing `EN` starts the channel. It first checks the user settings
//! §17.4.16 lists — a double-word width, an address or offset not aligned
//! to its width, a block that is not a whole number of source items (or of
//! destination items when packing), a null block with no `UB1` to replace
//! it — and on any of them sets `USEF` and stops. Then:
//!
//! * **one beat is one source item**: `SDW` bytes read at `SAR` with the
//!   channel's source attributes, `SAR` stepped by `SDW` if `SINC`, `BNDT`
//!   down by `SDW`. The item reaches the destination as `PAM` says
//!   (`TR1` bits 12:11): equal widths as they are; a wider destination
//!   zero- or sign-extended (`00`/`01`), a narrower one keeping the low or
//!   the high bytes (`00`/`01`); `1x` packs or unpacks through the FIFO,
//!   little-endian. `SBX`, `DBX` and `DHX` exchange bytes and half-words as
//!   the register says. Each destination item is written at `DAR`, stepped
//!   by `DDW` if `DINC`;
//! * on channels 12–15, `TR3.SAO`/`DAO` are added (or, with `SDEC`/`DDEC`,
//!   subtracted) after every `SBL_1 + 1` source or `DBL_1 + 1` destination
//!   items, and a block repeats `BRC` more times with `BR2.BRSAO`/`BRDAO`
//!   applied between blocks (`BRSDEC`/`BRDDEC` for the sign);
//! * at the end of the block the **link transfer**: if `LLR` is zero the
//!   channel is done; otherwise each register whose update bit is set — in
//!   the order `TR1`, `TR2`, `BR1`, `SAR`, `DAR`, then `TR3`, `BR2` on 12–15,
//!   then `LLR` — is read from `LBAR[31:16] + LA[15:2]·4` onward, with the
//!   channel's own security and privilege (§17.4.5–17.4.6). In link step
//!   mode (`LSM`) the channel stops after each LLI; otherwise it runs the
//!   list to its end.
//!
//! `TCF` and `HTF` follow `TR2.TCEM` (§17.8.11): `00` at each block and its
//! half, `01` likewise on 0–11 and at the repeated block's on 12–15, `10` at
//! each LLI (the complete flag after its link transfer), `11` at the end of
//! the list. Stopping clears `EN` and sets `IDLEF`. A bus error on the data
//! is `DTEF`, on the list `ULEF`, and stops the channel.
//!
//! `SWREQ` makes a memory-to-memory channel, which moves a beat every tick.
//! Otherwise the channel waits on its request line `REQSEL` (Table 137): the
//! pin `req<n>`, a level a peripheral holds high while it wants service, or
//! pulses once a beat. `BREQ` (a request is a whole block) is honoured by
//! running the block once the line has been seen.
//!
//! `SUSP` stops the channel at the next beat with `SUSPF` and `IDLEF` set,
//! `EN` kept; clearing it resumes. `RESET` (write-only) stops it, clears
//! `EN` and `SUSP` and drops the FIFO; the registers are as they were, as
//! §17.4.4's restart sequence expects.
//!
//! Every flag with its enable drives the channel's `irq<x>`, GPDMA1
//! channel *x*'s vector.
//!
//! # Time
//!
//! The controller is **runnable**: one tick of its clock domain is one beat,
//! the channels served in `PRIO` order then by number, one beat each in
//! turn. The burst lengths and the two master ports are not modelled beyond
//! that, nor is the 1 KiB AHB burst boundary: they change when the bytes
//! arrive, not which.
//!
//! # Not modelled, stated plainly
//!
//! * **Triggers** (`TR2.TRIGM`/`TRIGSEL`/`TRIGPOL`): no trigger input is
//!   wired, so a channel runs as if every trigger it waits for had come, and
//!   `TOF` never rises.
//! * The **illegal-access event** to the TZIC on a Non-secure access to a
//!   Secure channel's register: the access is refused, the flag is not raised.
//! * **Autonomous mode** and the low-power interaction (§17.4.17, §17.6),
//!   and `FIFOL`, which reads zero.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §17 (GPDMA) and §3.5.5 Table 11 (secure and
//! non-secure channels); CMSIS `stm32u585xx.h` (Apache-2.0) for the
//! register structures and bit positions. No emulator, HAL, LL or TF-M
//! source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::realize::BindCtx;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.gpdma";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many channels GPDMA1 has (§17.3.1).
pub const CHANNELS: usize = 16;

/// The first channel with 2D addressing and a 32-byte FIFO (Table 135).
pub const FIRST_2D: usize = 12;

/// How many request lines `REQSEL[6:0]` can name.
pub const REQUESTS: usize = 128;

/// How many bytes the block decodes: through channel 15's `LLR`, rounded to
/// the 4 KiB the memory map gives it.
pub const REGISTER_BYTES: u64 = 0x1000;

/// The most beats one `run` moves before it hands the quantum back.
const MAX_BEATS_PER_RUN: u64 = 4096;

// -- global registers ------------------------------------------------------------

const SECCFGR: u64 = 0x00;
const PRIVCFGR: u64 = 0x04;
const RCFGLOCKR: u64 = 0x08;
const MISR: u64 = 0x0c;
const SMISR: u64 = 0x10;
const CH_BASE: u64 = 0x50;
const CH_STRIDE: u64 = 0x80;

// -- channel registers, relative to the channel's block --------------------------

const LBAR: u64 = 0x00;
const FCR: u64 = 0x0c;
const SR: u64 = 0x10;
const CR: u64 = 0x14;
const TR1: u64 = 0x40;
const TR2: u64 = 0x44;
const BR1: u64 = 0x48;
const SAR: u64 = 0x4c;
const DAR: u64 = 0x50;
const TR3: u64 = 0x54;
const BR2: u64 = 0x58;
const LLR: u64 = 0x7c;

/// `CxSR.IDLEF`.
pub const SR_IDLEF: u32 = 1 << 0;
/// `CxSR.TCF`.
pub const SR_TCF: u32 = 1 << 8;
/// `CxSR.HTF`.
pub const SR_HTF: u32 = 1 << 9;
/// `CxSR.DTEF`.
pub const SR_DTEF: u32 = 1 << 10;
/// `CxSR.ULEF`.
pub const SR_ULEF: u32 = 1 << 11;
/// `CxSR.USEF`.
pub const SR_USEF: u32 = 1 << 12;
/// `CxSR.SUSPF`.
pub const SR_SUSPF: u32 = 1 << 13;
/// `CxSR.TOF`.
pub const SR_TOF: u32 = 1 << 14;
/// The seven flags `CxFCR` clears and `CxCR` enables.
const FLAGS: u32 = 0x7f00;

/// `CxCR.EN`.
pub const CR_EN: u32 = 1 << 0;
/// `CxCR.RESET`.
pub const CR_RESET: u32 = 1 << 1;
/// `CxCR.SUSP`.
pub const CR_SUSP: u32 = 1 << 2;
/// `CxCR.LSM`: link step mode.
pub const CR_LSM: u32 = 1 << 16;
/// `CxCR`'s storage bits: `SUSP`, the enables, `LSM`, `LAP`, `PRIO`.
const CR_MASK: u32 = CR_SUSP | FLAGS | CR_LSM | (1 << 17) | (0b11 << 22);

/// `CxTR1` fields.
const TR1_SINC: u32 = 1 << 3;
const TR1_SBL_SHIFT: u32 = 4;
const TR1_PAM_SHIFT: u32 = 11;
const TR1_SBX: u32 = 1 << 13;
/// `CxTR1.SSEC`.
pub const TR1_SSEC: u32 = 1 << 15;
const TR1_DDW_SHIFT: u32 = 16;
const TR1_DINC: u32 = 1 << 19;
const TR1_DBL_SHIFT: u32 = 20;
const TR1_DBX: u32 = 1 << 26;
const TR1_DHX: u32 = 1 << 27;
/// `CxTR1.DSEC`.
pub const TR1_DSEC: u32 = 1 << 31;
/// Every `CxTR1` bit (bits 2, 10, 18, 28 and 29 are reserved).
const TR1_MASK: u32 = 0xcfff_7bfb;

/// `CxTR2` fields.
const TR2_REQSEL: u32 = 0x7f;
/// `CxTR2.SWREQ`: a software request, memory to memory.
pub const TR2_SWREQ: u32 = 1 << 9;
const TR2_BREQ: u32 = 1 << 11;
const TR2_TCEM_SHIFT: u32 = 30;
/// `REQSEL`, `SWREQ`, `DREQ`, `BREQ`, `TRIGM`, `TRIGSEL`, `TRIGPOL`, `TCEM`.
const TR2_MASK: u32 = 0xc33f_ce7f;

/// `CxBR1` fields.
const BR1_BNDT: u32 = 0xffff;
const BR1_BRC_SHIFT: u32 = 16;
const BR1_BRC: u32 = 0x7ff << BR1_BRC_SHIFT;
const BR1_SDEC: u32 = 1 << 28;
const BR1_DDEC: u32 = 1 << 29;
const BR1_BRSDEC: u32 = 1 << 30;
const BR1_BRDDEC: u32 = 1 << 31;

/// `CxLLR` update bits.
const LLR_ULL: u32 = 1 << 16;
const LLR_UB2: u32 = 1 << 25;
const LLR_UT3: u32 = 1 << 26;
const LLR_UDA: u32 = 1 << 27;
const LLR_USA: u32 = 1 << 28;
const LLR_UB1: u32 = 1 << 29;
const LLR_UT2: u32 = 1 << 30;
const LLR_UT1: u32 = 1 << 31;
/// `LA[15:2]`.
const LLR_LA: u32 = 0xfffc;

// ---------------------------------------------------------------------------
// One channel
// ---------------------------------------------------------------------------

/// A channel's registers and the state behind them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Channel {
    lbar: u32,
    sr: u32,
    cr: u32,
    tr1: u32,
    tr2: u32,
    br1: u32,
    sar: u32,
    dar: u32,
    tr3: u32,
    br2: u32,
    llr: u32,
    /// `BNDT` as the block started: what a repeated block reloads, and what
    /// half of is the half-transfer point.
    block: u16,
    /// The half-transfer flag was raised for this block.
    half: bool,
    /// The settings were checked since `EN` or the last link transfer.
    checked: bool,
    /// A `BREQ` channel has seen its request for this block.
    block_go: bool,
    /// Source items since the last source burst boundary, and destination.
    src_beats: u8,
    dst_beats: u8,
    /// The packing FIFO, little-endian, oldest byte first.
    fifo: [u8; 32],
    fifo_len: u8,
}

impl Channel {
    const fn reset() -> Channel {
        Channel {
            lbar: 0,
            sr: SR_IDLEF,
            cr: 0,
            tr1: 0,
            tr2: 0,
            br1: 0,
            sar: 0,
            dar: 0,
            tr3: 0,
            br2: 0,
            llr: 0,
            block: 0,
            half: false,
            checked: false,
            block_go: false,
            src_beats: 0,
            dst_beats: 0,
            fifo: [0; 32],
            fifo_len: 0,
        }
    }

    fn sdw(&self) -> u32 {
        1 << (self.tr1 & 3)
    }

    fn ddw(&self) -> u32 {
        1 << ((self.tr1 >> TR1_DDW_SHIFT) & 3)
    }

    fn bndt(&self) -> u32 {
        self.br1 & BR1_BNDT
    }

    fn tcem(&self) -> u32 {
        self.tr2 >> TR2_TCEM_SHIFT
    }

    fn pam(&self) -> u32 {
        (self.tr1 >> TR1_PAM_SHIFT) & 3
    }

    /// Stop: `EN` clear, `IDLEF` set, `flag` raised.
    fn stop(&mut self, flag: u32) {
        self.cr &= !CR_EN;
        self.sr |= SR_IDLEF | flag;
        self.checked = false;
    }

    /// §17.4.16's user setting errors, for channel `n`.
    fn settings_ok(&self, n: usize) -> bool {
        let sdw_log2 = self.tr1 & 3;
        let ddw_log2 = (self.tr1 >> TR1_DDW_SHIFT) & 3;
        if sdw_log2 == 3 || ddw_log2 == 3 {
            return false;
        }
        let (sdw, ddw) = (self.sdw(), self.ddw());
        let bndt = self.bndt();
        if bndt == 0 && self.llr & LLR_UB1 == 0 {
            return false;
        }
        if !bndt.is_multiple_of(sdw) {
            return false;
        }
        if self.pam() & 2 != 0 && sdw != ddw && !bndt.is_multiple_of(ddw) {
            return false;
        }
        if !self.sar.is_multiple_of(sdw) || !self.dar.is_multiple_of(ddw) {
            return false;
        }
        if n >= FIRST_2D {
            let (sao, dao) = (self.tr3 & 0x1fff, (self.tr3 >> 16) & 0x1fff);
            let (brsao, brdao) = (self.br2 & 0xffff, self.br2 >> 16);
            if !sao.is_multiple_of(sdw)
                || !brsao.is_multiple_of(sdw)
                || !dao.is_multiple_of(ddw)
                || !brdao.is_multiple_of(ddw)
            {
                return false;
            }
        }
        true
    }
}

/// The global registers and every channel.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    seccfgr: u32,
    privcfgr: u32,
    lock: u32,
    ch: [Channel; CHANNELS],
    /// Which channel was served last, for the round-robin within a priority.
    last: u8,
    /// Bumped by every register write that changes a channel's program, so a
    /// beat in flight across a write can tell (`Shared::beat`).
    generation: [u32; CHANNELS],
}

impl State {
    fn reset() -> State {
        State {
            seccfgr: 0,
            privcfgr: 0,
            lock: 0,
            ch: [Channel::reset(); CHANNELS],
            last: CHANNELS as u8 - 1,
            generation: [0; CHANNELS],
        }
    }
}

/// What one beat needs from the state, taken under the lock.
#[derive(Debug, Clone, Copy)]
struct BeatPlan {
    n: usize,
    generation: u32,
    ch: Channel,
    src: MemAttrs,
    dst: MemAttrs,
    link: MemAttrs,
}

/// The register file, the request lines, and the bus.
struct Shared {
    tzen: bool,
    state: Mutex<State>,
    /// Each request line's level, from its pin.
    held: [AtomicBool; REQUESTS],
    /// A rising edge seen on each request line and not yet served.
    ///
    /// An atomic per line rather than a field of [`State`], because a
    /// request pin's `set_level` runs inside the wire's delivery, with the
    /// driving wire's lock held: taking the `DEVICE`-ranked state lock there
    /// is a lock-order violation (`core::sync`), which a hash processor
    /// raising its request from its own `DIN` write was the first to hit
    /// (#148). `st.dma`'s request latch is likewise lock-free.
    pending: [AtomicBool; REQUESTS],
    irq: Vec<Mutex<Option<WireSource>>>,
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("tzen", &self.tzen)
            .finish_non_exhaustive()
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        *self.state.lock() = State::reset();
        self.clear_pending();
        for n in 0..CHANNELS {
            self.refresh_irq(n);
        }
    }
}

/// Whether an access may see channel `n` at all (§17.4.14–15).
fn may_touch(state: &State, n: usize, attrs: MemAttrs) -> bool {
    if attrs.debug {
        return true;
    }
    let bit = 1 << n;
    (state.seccfgr & bit == 0 || attrs.secure) && (state.privcfgr & bit == 0 || attrs.privileged)
}

impl Shared {
    fn bus(&self) -> Option<(Arc<AddressSpace>, RequesterId)> {
        let handle = self.bus.lock().clone()?;
        Some((handle.0.upgrade()?, handle.1))
    }

    fn pending(ch: &Channel) -> bool {
        ch.sr & ch.cr & FLAGS != 0
    }

    /// Drive `irq<n>`. Called with no lock held.
    fn refresh_irq(&self, n: usize) {
        let level = Self::pending(&self.state.lock().ch[n]);
        let source = self.irq[n].lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(level));
        }
    }

    // -- registers -------------------------------------------------------

    fn read_register(&self, offset: u64, attrs: MemAttrs) -> u32 {
        let state = self.state.lock();
        let secure = attrs.secure || attrs.debug;
        let privileged = attrs.privileged || attrs.debug;
        match offset {
            SECCFGR => state.seccfgr,
            PRIVCFGR => state.privcfgr,
            RCFGLOCKR => state.lock,
            MISR | SMISR => {
                let want_secure = offset == SMISR;
                if want_secure && !secure {
                    return 0;
                }
                (0..CHANNELS)
                    .filter(|&n| {
                        let bit = 1 << n;
                        (state.seccfgr & bit != 0) == want_secure
                            && (privileged || state.privcfgr & bit == 0)
                            && Self::pending(&state.ch[n])
                    })
                    .fold(0, |acc, n| acc | 1 << n)
            }
            o if o >= CH_BASE && o < CH_BASE + CH_STRIDE * CHANNELS as u64 => {
                let n = ((o - CH_BASE) / CH_STRIDE) as usize;
                if !may_touch(&state, n, attrs) {
                    return 0;
                }
                let ch = &state.ch[n];
                let twod = n >= FIRST_2D;
                match (o - CH_BASE) % CH_STRIDE {
                    LBAR => ch.lbar,
                    SR => ch.sr,
                    CR => ch.cr,
                    TR1 => {
                        // SSEC and DSEC "can only be read by a secure software".
                        if secure {
                            ch.tr1
                        } else {
                            ch.tr1 & !(TR1_SSEC | TR1_DSEC)
                        }
                    }
                    TR2 => ch.tr2,
                    BR1 => ch.br1,
                    SAR => ch.sar,
                    DAR => ch.dar,
                    TR3 if twod => ch.tr3,
                    BR2 if twod => ch.br2,
                    LLR => ch.llr,
                    // `FCR` is write-only and reads zero, as do the gaps.
                    _ => 0,
                }
            }
            _ => 0,
        }
    }

    /// One register write. Returns the channel whose `irq` may have moved.
    fn write_register(&self, offset: u64, value: u32, attrs: MemAttrs) -> Option<usize> {
        let mut state = self.state.lock();
        let secure = attrs.secure && self.tzen;
        let privileged = attrs.privileged;
        let enabled = (0..CHANNELS)
            .filter(|&n| state.ch[n].cr & CR_EN != 0)
            .fold(0u32, |acc, n| acc | 1 << n);
        match offset {
            SECCFGR => {
                if secure && privileged {
                    let writable = 0xffff & !state.lock & !enabled;
                    let before = state.seccfgr;
                    state.seccfgr = (before & !writable) | (value & writable);
                    // A channel made Non-secure drops SSEC and DSEC.
                    for n in 0..CHANNELS {
                        if before & !state.seccfgr & (1 << n) != 0 {
                            state.ch[n].tr1 &= !(TR1_SSEC | TR1_DSEC);
                        }
                    }
                }
                None
            }
            PRIVCFGR => {
                if privileged {
                    let mut writable = 0xffff & !state.lock & !enabled;
                    if !secure {
                        writable &= !state.seccfgr;
                    }
                    state.privcfgr = (state.privcfgr & !writable) | (value & writable);
                }
                None
            }
            RCFGLOCKR => {
                if secure && privileged {
                    state.lock |= value & 0xffff;
                }
                None
            }
            o if o >= CH_BASE && o < CH_BASE + CH_STRIDE * CHANNELS as u64 => {
                let n = ((o - CH_BASE) / CH_STRIDE) as usize;
                if !may_touch(&state, n, attrs) {
                    return None;
                }
                let channel_secure = state.seccfgr & (1 << n) != 0;
                let twod = n >= FIRST_2D;
                let ch = &mut state.ch[n];
                let running = ch.cr & CR_EN != 0;
                let reg = (o - CH_BASE) % CH_STRIDE;
                match reg {
                    FCR => {
                        ch.sr &= !(value & FLAGS);
                        return Some(n);
                    }
                    CR => {
                        self.write_cr(ch, value);
                        state.generation[n] = state.generation[n].wrapping_add(1);
                        return Some(n);
                    }
                    _ => {}
                }
                if running {
                    // "This register is read-only when GPDMA_CxCR.EN = 1."
                    return None;
                }
                match reg {
                    LBAR => ch.lbar = value & 0xffff_0000,
                    TR1 => {
                        // SSEC and DSEC are the Secure world's, and only on a
                        // Secure channel: "A secure write is ignored when
                        // GPDMA_SECCFGR.SECx = 0".
                        let sec = TR1_SSEC | TR1_DSEC;
                        let kept = if secure && channel_secure {
                            value & sec
                        } else {
                            0
                        };
                        ch.tr1 = (value & TR1_MASK & !sec) | kept;
                    }
                    TR2 => ch.tr2 = value & TR2_MASK,
                    BR1 => {
                        let mask = if twod { 0xf7ff_ffff } else { BR1_BNDT };
                        ch.br1 = value & mask;
                    }
                    SAR => ch.sar = value,
                    DAR => ch.dar = value,
                    TR3 if twod => ch.tr3 = value & 0x1fff_1fff,
                    BR2 if twod => ch.br2 = value,
                    LLR => {
                        let mask = if twod { 0xfe01_fffc } else { 0xf801_fffc };
                        ch.llr = value & mask;
                    }
                    _ => {}
                }
                state.generation[n] = state.generation[n].wrapping_add(1);
                None
            }
            _ => None,
        }
    }

    fn write_cr(&self, ch: &mut Channel, value: u32) {
        if value & CR_RESET != 0 {
            // §17.4.4: the FIFO, the internal state, EN and SUSP.
            ch.cr &= !(CR_EN | CR_SUSP);
            ch.cr = (ch.cr & !CR_MASK) | (value & CR_MASK & !CR_SUSP);
            ch.sr = (ch.sr & FLAGS & !SR_SUSPF) | SR_IDLEF;
            ch.fifo_len = 0;
            ch.checked = false;
            ch.block_go = false;
            ch.src_beats = 0;
            ch.dst_beats = 0;
            return;
        }
        let was_on = ch.cr & CR_EN != 0;
        let was_susp = ch.cr & CR_SUSP != 0;
        // EN is set by software and cleared only by hardware.
        ch.cr = (ch.cr & CR_EN) | (value & CR_MASK) | (value & CR_EN);
        if !was_on && value & CR_EN != 0 {
            ch.sr &= !(SR_IDLEF | SR_SUSPF);
            ch.checked = false;
            ch.half = false;
            ch.block = ch.bndt() as u16;
        }
        if ch.cr & CR_EN != 0 && ch.cr & CR_SUSP != 0 && !was_susp {
            // Nothing is ever half-way through a beat between two calls, so
            // the suspension completes at once.
            ch.sr |= SR_SUSPF | SR_IDLEF;
        }
        if was_susp && ch.cr & CR_SUSP == 0 && ch.cr & CR_EN != 0 {
            ch.sr &= !SR_IDLEF;
        }
    }

    // -- transfers ---------------------------------------------------------

    /// Whether channel `n` can move a beat now, by its request.
    fn requested(&self, state: &mut State, n: usize) -> bool {
        let ch = &state.ch[n];
        if ch.tr2 & TR2_SWREQ != 0 {
            return true;
        }
        if ch.tr2 & TR2_BREQ != 0 && ch.block_go {
            return true;
        }
        let line = (ch.tr2 & TR2_REQSEL) as usize;
        let held = self.held[line].load(Ordering::SeqCst);
        let seen = self.pending[line].swap(false, Ordering::SeqCst) || held;
        if seen && ch.tr2 & TR2_BREQ != 0 {
            state.ch[n].block_go = true;
        }
        seen
    }

    /// The next channel to serve: the highest `PRIO`, then round-robin.
    fn pick(&self, state: &mut State) -> Option<usize> {
        let mut best: Option<(u32, usize)> = None;
        for k in 1..=CHANNELS {
            let n = (state.last as usize + k) % CHANNELS;
            let ch = &state.ch[n];
            if ch.cr & CR_EN == 0 || ch.cr & CR_SUSP != 0 {
                continue;
            }
            let prio = (ch.cr >> 22) & 3;
            if best.is_none_or(|(p, _)| prio > p) && self.requested(state, n) {
                best = Some((prio, n));
            }
        }
        let n = best?.1;
        state.last = n as u8;
        Some(n)
    }

    /// Plan one beat on whichever channel is due. `None` if nothing is.
    fn plan(&self, requester: RequesterId) -> Option<BeatPlan> {
        let mut state = self.state.lock();
        let n = self.pick(&mut state)?;
        let bit = 1 << n;
        let secure = self.tzen && state.seccfgr & bit != 0;
        let privileged = state.privcfgr & bit != 0;
        let ch = &mut state.ch[n];
        if !ch.checked {
            if !ch.settings_ok(n) {
                ch.stop(SR_USEF);
                drop(state);
                self.refresh_irq(n);
                return self.plan(requester);
            }
            ch.checked = true;
        }
        let ch = state.ch[n];
        let base = MemAttrs::DEFAULT
            .with_requester(requester)
            .with_privileged(privileged);
        Some(BeatPlan {
            n,
            generation: state.generation[n],
            ch,
            src: base.with_secure(secure && ch.tr1 & TR1_SSEC != 0),
            dst: base.with_secure(secure && ch.tr1 & TR1_DSEC != 0),
            link: base.with_secure(secure),
        })
    }

    /// Move one beat. Returns whether anything moved.
    fn beat(&self, bus: &AddressSpace, requester: RequesterId) -> bool {
        let Some(plan) = self.plan(requester) else {
            return false;
        };
        let mut ch = plan.ch;
        let n = plan.n;
        if ch.bndt() != 0 {
            self.data_beat(bus, &plan, &mut ch);
        } else {
            // A null block (LLI0 with UB1): straight to the link transfer.
            self.end_of_block(bus, &plan, &mut ch);
        }
        {
            let mut state = self.state.lock();
            if state.generation[n] != plan.generation {
                // Reprogrammed, reset or stopped by a write while the beat
                // was on the bus: the write wins.
                return true;
            }
            state.ch[n] = ch;
        }
        self.refresh_irq(n);
        true
    }

    /// One source item to the destination, then whatever the end of the
    /// block calls for.
    fn data_beat(&self, bus: &AddressSpace, plan: &BeatPlan, ch: &mut Channel) {
        let n = plan.n;
        let sdw = ch.sdw();
        let ddw = ch.ddw();
        let mut item = [0u8; 4];
        if bus
            .read_bytes(u64::from(ch.sar), &mut item[..sdw as usize], plan.src)
            .is_err()
        {
            ch.stop(SR_DTEF);
            return;
        }
        if sdw == 4 && ch.tr1 & TR1_SBX != 0 {
            item.swap(1, 2);
        }
        if ch.tr1 & TR1_SINC != 0 {
            ch.sar = ch.sar.wrapping_add(sdw);
        }
        // Only the 2D channels have burst counters (RM0456 §17.4): a linear
        // channel's would only ever grow, and overflow its `u8` at the
        // 256th beat.
        if n >= FIRST_2D {
            ch.src_beats += 1;
        }
        if n >= FIRST_2D && u32::from(ch.src_beats) > (ch.tr1 >> TR1_SBL_SHIFT) & 0x3f {
            ch.src_beats = 0;
            let sao = ch.tr3 & 0x1fff;
            ch.sar = if ch.br1 & BR1_SDEC != 0 {
                ch.sar.wrapping_sub(sao)
            } else {
                ch.sar.wrapping_add(sao)
            };
        }
        // Into the FIFO, in the destination's shape.
        let pam = ch.pam();
        if sdw == ddw || pam & 2 != 0 {
            for &b in &item[..sdw as usize] {
                ch.fifo[ch.fifo_len as usize] = b;
                ch.fifo_len += 1;
            }
        } else if ddw > sdw {
            let sign = pam & 1 != 0 && item[sdw as usize - 1] & 0x80 != 0;
            let fill = if sign { 0xff } else { 0 };
            let widened = item[..sdw as usize]
                .iter()
                .copied()
                .chain(core::iter::repeat(fill))
                .take(ddw as usize);
            for b in widened {
                ch.fifo[ch.fifo_len as usize] = b;
                ch.fifo_len += 1;
            }
        } else {
            // Narrower: the low bytes (right-aligned) or the high (left).
            let from = if pam & 1 != 0 { sdw - ddw } else { 0 } as usize;
            for &b in &item[from..from + ddw as usize] {
                ch.fifo[ch.fifo_len as usize] = b;
                ch.fifo_len += 1;
            }
        }
        while u32::from(ch.fifo_len) >= ddw {
            let mut out = [0u8; 4];
            out[..ddw as usize].copy_from_slice(&ch.fifo[..ddw as usize]);
            ch.fifo.copy_within(ddw as usize..ch.fifo_len as usize, 0);
            ch.fifo_len -= ddw as u8;
            if ddw >= 2 && ch.tr1 & TR1_DBX != 0 {
                out.swap(0, 1);
                out.swap(2, 3);
            }
            if ddw == 4 && ch.tr1 & TR1_DHX != 0 {
                out = [out[2], out[3], out[0], out[1]];
            }
            if bus
                .write_bytes(u64::from(ch.dar), &out[..ddw as usize], plan.dst)
                .is_err()
            {
                ch.stop(SR_DTEF);
                return;
            }
            if ch.tr1 & TR1_DINC != 0 {
                ch.dar = ch.dar.wrapping_add(ddw);
            }
            if n >= FIRST_2D {
                ch.dst_beats += 1;
            }
            if n >= FIRST_2D && u32::from(ch.dst_beats) > (ch.tr1 >> TR1_DBL_SHIFT) & 0x3f {
                ch.dst_beats = 0;
                let dao = (ch.tr3 >> 16) & 0x1fff;
                ch.dar = if ch.br1 & BR1_DDEC != 0 {
                    ch.dar.wrapping_sub(dao)
                } else {
                    ch.dar.wrapping_add(dao)
                };
            }
        }
        let bndt = ch.bndt() - sdw;
        ch.br1 = (ch.br1 & !BR1_BNDT) | bndt;
        // The half-transfer point of the block.
        let last_lli = ch.llr == 0;
        let ht_here = match ch.tcem() {
            0..=2 => true,
            _ => last_lli,
        };
        if ht_here && !ch.half && bndt <= u32::from(ch.block) / 2 {
            ch.half = true;
            ch.sr |= SR_HTF;
        }
        if bndt == 0 {
            self.end_of_block(bus, plan, ch);
        }
    }

    /// A block has ended: repeat it, or take the link transfer, or stop.
    fn end_of_block(&self, bus: &AddressSpace, plan: &BeatPlan, ch: &mut Channel) {
        let n = plan.n;
        ch.block_go = false;
        ch.src_beats = 0;
        ch.dst_beats = 0;
        let brc = (ch.br1 & BR1_BRC) >> BR1_BRC_SHIFT;
        if ch.block != 0 && n >= FIRST_2D && brc != 0 {
            // Another block of the repeated block.
            ch.br1 = (ch.br1 & !(BR1_BRC | BR1_BNDT))
                | ((brc - 1) << BR1_BRC_SHIFT)
                | u32::from(ch.block);
            let (brsao, brdao) = (ch.br2 & 0xffff, ch.br2 >> 16);
            ch.sar = if ch.br1 & BR1_BRSDEC != 0 {
                ch.sar.wrapping_sub(brsao)
            } else {
                ch.sar.wrapping_add(brsao)
            };
            ch.dar = if ch.br1 & BR1_BRDDEC != 0 {
                ch.dar.wrapping_sub(brdao)
            } else {
                ch.dar.wrapping_add(brdao)
            };
            ch.half = false;
            if ch.tcem() == 0 {
                ch.sr |= SR_TCF;
            }
            return;
        }
        if ch.block != 0 && ch.tcem() <= 1 {
            ch.sr |= SR_TCF;
        }
        if ch.llr == 0 {
            // The last LLI: the channel is done, whatever TCEM says.
            if ch.tcem() >= 2 || ch.block == 0 {
                ch.sr |= SR_TCF;
            }
            ch.stop(0);
            return;
        }
        if !self.link(bus, plan, ch) {
            ch.stop(SR_ULEF);
            return;
        }
        if ch.tcem() == 2 {
            ch.sr |= SR_TCF;
        }
        ch.block = ch.bndt() as u16;
        ch.half = false;
        ch.checked = false;
        if ch.cr & CR_LSM != 0 {
            ch.stop(0);
        }
    }

    /// The link transfer: reload the register file from the next LLI.
    fn link(&self, bus: &AddressSpace, plan: &BeatPlan, ch: &mut Channel) -> bool {
        let llr = ch.llr;
        let twod = plan.n >= FIRST_2D;
        let mut at = (ch.lbar & 0xffff_0000) | (llr & LLR_LA);
        let mut next = |bus: &AddressSpace| -> Option<u32> {
            let mut word = [0u8; 4];
            bus.read_bytes(u64::from(at), &mut word, plan.link).ok()?;
            at = at.wrapping_add(4);
            Some(u32::from_le_bytes(word))
        };
        let secure_bits = if plan.link.secure {
            TR1_SSEC | TR1_DSEC
        } else {
            0
        };
        if llr & LLR_UT1 != 0 {
            let Some(v) = next(bus) else { return false };
            ch.tr1 = v & TR1_MASK & !(TR1_SSEC | TR1_DSEC) | (v & secure_bits);
        }
        if llr & LLR_UT2 != 0 {
            let Some(v) = next(bus) else { return false };
            ch.tr2 = v & TR2_MASK;
        }
        if llr & LLR_UB1 != 0 {
            let Some(v) = next(bus) else { return false };
            // Only BNDT is updated from the list on channels 0-11; on 12-15
            // the whole register.
            ch.br1 = if twod { v & 0xf7ff_ffff } else { v & BR1_BNDT };
        }
        if llr & LLR_USA != 0 {
            let Some(v) = next(bus) else { return false };
            ch.sar = v;
        }
        if llr & LLR_UDA != 0 {
            let Some(v) = next(bus) else { return false };
            ch.dar = v;
        }
        if twod && llr & LLR_UT3 != 0 {
            let Some(v) = next(bus) else { return false };
            ch.tr3 = v & 0x1fff_1fff;
        }
        if twod && llr & LLR_UB2 != 0 {
            let Some(v) = next(bus) else { return false };
            ch.br2 = v;
        }
        if llr & LLR_ULL != 0 {
            let Some(v) = next(bus) else { return false };
            ch.llr = v & if twod { 0xfe01_fffc } else { 0xf801_fffc };
        } else {
            ch.llr = 0;
        }
        true
    }

    /// Move up to `beats` beats. Returns how many moved.
    fn pump(&self, beats: u64) -> u64 {
        if !self.gate.live() {
            return 0;
        }
        let Some((bus, requester)) = self.bus() else {
            return 0;
        };
        let mut moved = 0;
        while moved < beats && self.beat(&bus, requester) {
            moved += 1;
        }
        moved
    }

    /// Every latched edge, as one word: bit `n` is request line `n`.
    fn pending_word(&self) -> u128 {
        self.pending
            .iter()
            .enumerate()
            .filter(|(_, p)| p.load(Ordering::SeqCst))
            .fold(0, |w, (n, _)| w | 1u128 << n)
    }

    fn set_pending_word(&self, word: u128) {
        for (n, p) in self.pending.iter().enumerate() {
            p.store(word & (1u128 << n) != 0, Ordering::SeqCst);
        }
    }

    fn clear_pending(&self) {
        self.set_pending_word(0);
    }

    fn set_request(&self, line: usize, level: bool) {
        let was = self.held[line].swap(level, Ordering::SeqCst);
        if level && !was {
            self.pending[line].store(true, Ordering::SeqCst);
        }
    }
}

// ---------------------------------------------------------------------------
// The MMIO face
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if !self.shared.gate.live() {
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        let [w, x, y, z] = self.shared.read_register(offset & !3, attrs).to_le_bytes();
        (*a, *b, *c, *d) = (w, x, y, z);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write would start a channel or clear a flag.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            return Ok(());
        }
        let value = u32::from_le_bytes([*a, *b, *c, *d]);
        if let Some(n) = self.shared.write_register(offset & !3, value, attrs) {
            self.shared.refresh_irq(n);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// One request pin, the wired-OR of what drives it.
struct RequestPin {
    shared: Arc<Shared>,
    line: usize,
    drivers: FanIn,
}

impl fmt::Debug for RequestPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RequestPin")
            .field("line", &self.line)
            .finish_non_exhaustive()
    }
}

impl WireSink for RequestPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        // No outward call: the beat happens in `run`.
        self.drivers.set(src, level);
        let high = self.drivers.resolve(Resolve::Or).is_high();
        self.shared.set_request(self.line, high);
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// GPDMA1 of an STM32U5.
#[derive(Debug)]
pub struct Gpdma {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The request pins a board wired, kept alive here.
    pins: Mutex<Vec<Arc<RequestPin>>>,
}

impl Gpdma {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or one this
    /// class does not know was given.
    pub fn new(props: &Props) -> Result<Gpdma> {
        let mut r = props.reader();
        let tzen = r.or("tzen", false)?;
        r.finish()?;
        Ok(Gpdma::with_config(tzen))
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn with_config(tzen: bool) -> Gpdma {
        let shared = Arc::new(Shared {
            tzen,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            held: [const { AtomicBool::new(false) }; REQUESTS],
            pending: [const { AtomicBool::new(false) }; REQUESTS],
            irq: (0..CHANNELS)
                .map(|_| Mutex::with_rank(LockRank::WIRE, None))
                .collect(),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_BYTES,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Gpdma {
            shared,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Give the controller the bus it masters.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some((Arc::downgrade(space), requester));
    }

    /// Move up to `beats` beats, as [`Device::run`] does per quantum,
    /// exposed so a test can pace a transfer without a scheduler.
    pub fn pump(&self, beats: u64) -> u64 {
        self.shared.pump(beats)
    }

    fn pin_number(port: &str, prefix: &str, limit: usize) -> Option<usize> {
        let n: usize = port.strip_prefix(prefix)?.parse().ok()?;
        (n < limit && port == format!("{prefix}{n}")).then_some(n)
    }
}

impl Device for Gpdma {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.shared.state.lock() = State::reset();
        self.shared.clear_pending();
        for n in 0..CHANNELS {
            self.shared.refresh_irq(n);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock().clone();
        w.write_u32(state.seccfgr)?;
        w.write_u32(state.privcfgr)?;
        w.write_u32(state.lock)?;
        w.write_u128(self.shared.pending_word())?;
        w.write_u8(state.last)?;
        for ch in &state.ch {
            for v in [
                ch.lbar, ch.sr, ch.cr, ch.tr1, ch.tr2, ch.br1, ch.sar, ch.dar, ch.tr3, ch.br2,
                ch.llr,
            ] {
                w.write_u32(v)?;
            }
            w.write_u16(ch.block)?;
            w.write_bool(ch.half)?;
            w.write_bool(ch.checked)?;
            w.write_bool(ch.block_go)?;
            w.write_u8(ch.src_beats)?;
            w.write_u8(ch.dst_beats)?;
            w.write_u8(ch.fifo_len)?;
            w.write_all(&ch.fifo)?;
        }
        // The request levels are wiring, re-driven by their sources; the
        // generation counters are derived.
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::reset();
        state.seccfgr = r.read_u32()? & 0xffff;
        state.privcfgr = r.read_u32()? & 0xffff;
        state.lock = r.read_u32()? & 0xffff;
        let pending = r.read_u128()?;
        state.last = r.read_u8()? % CHANNELS as u8;
        for ch in &mut state.ch {
            for v in [
                &mut ch.lbar,
                &mut ch.sr,
                &mut ch.cr,
                &mut ch.tr1,
                &mut ch.tr2,
                &mut ch.br1,
                &mut ch.sar,
                &mut ch.dar,
                &mut ch.tr3,
                &mut ch.br2,
                &mut ch.llr,
            ] {
                *v = r.read_u32()?;
            }
            ch.block = r.read_u16()?;
            ch.half = r.read_bool()?;
            ch.checked = r.read_bool()?;
            ch.block_go = r.read_bool()?;
            ch.src_beats = r.read_u8()?;
            ch.dst_beats = r.read_u8()?;
            let len = r.read_u8()?;
            if usize::from(len) > ch.fifo.len() {
                return Err(Error::State(format!(
                    "{CLASS_NAME}: a FIFO of {len} bytes in a 32-byte channel"
                )));
            }
            ch.fifo_len = len;
            ch.fifo.copy_from_slice(r.take(32)?);
        }
        *self.shared.state.lock() = state;
        self.shared.set_pending_word(pending);
        for n in 0..CHANNELS {
            self.shared.refresh_irq(n);
        }
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = Self::pin_number(port, "irq", CHANNELS) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("{CLASS_NAME} drives one interrupt per channel: `irq0`..`irq15`"),
            });
        };
        *self.shared.irq[n].lock() = Some(source);
        self.shared.refresh_irq(n);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if let Some(n) = Self::pin_number(port, "irq", CHANNELS) {
            self.shared.refresh_irq(n);
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = gate::sink(&self.shared, port, sources) {
            return Some(pin);
        }
        let line = Self::pin_number(port, "req", REQUESTS)?;
        let pin = Arc::new(RequestPin {
            shared: Arc::clone(&self.shared),
            line,
            drivers: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn is_runnable(&self) -> bool {
        // A beat costs bus time and the scheduler owns time.
        true
    }

    fn run_idle(&self) -> bool {
        // EN goes 0 -> 1 only through a write to CxCR.
        let state = self.shared.state.lock();
        state.ch.iter().all(|c| c.cr & CR_EN == 0)
    }

    fn run(&self, budget: Budget) -> Consumed {
        let cap = budget.ticks.min(MAX_BEATS_PER_RUN);
        let moved = self.shared.pump(cap);
        Consumed::new(if moved < cap { budget.ticks } else { cap })
    }
}

impl Instance for Gpdma {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "a DMA controller masters the bus it transfers across: add `space = mem`",
            ),
        })?;
        self.attach_bus(space, ctx.requester());
        Ok(())
    }
}

/// The `st.gpdma` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 GPDMA1: sixteen channels, direct or linked-list programming, packing, \
              2D addressing on channels 12-15, and a Secure and privileged state per channel",
    properties: &[PropertySpec {
        name: "tzen",
        kind: ValueKind::Bool,
        required: false,
        summary: "the TZEN option bit: Secure channels exist (default false)",
    }],
    construct: |props| Ok(Box::new(Gpdma::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpdma::new(props)?)))
}

/// What the validator should know about `st.gpdma`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("tzen", ValueKind::Bool))
        .region("")
        .region("regs");
    for n in 0..CHANNELS {
        schema = schema.port(format!("irq{n}"), PortDir::Out);
    }
    for n in 0..REQUESTS {
        schema = schema.port(format!("req{n}"), PortDir::In);
    }
    gate::ports(schema)
}
