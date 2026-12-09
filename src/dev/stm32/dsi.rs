//! ST's DSI Host: the MIPI DSI controller and its wrapper on the STM32F469/F479
//! (and the F769 and H747 after them), modelled at the transaction level.
//!
//! # Sources
//!
//! * ST **RM0386** (STM32F469xx/F479xx), the DSI Host chapter: the wrapper
//!   (`DSI_WCFGR`, `WCR`, `WIER`, `WISR`, `WIFCR`, `WPCRx`, `WRPCR`) and the
//!   host (`DSI_VR` … `DSI_TDCCR`), video mode, adapted command mode with the
//!   LTDC as its pixel source, the generic interface and its FIFOs, and the
//!   regulator and D-PHY PLL.
//! * ST's CMSIS device header `stm32f469xx.h` (cmsis-device-f4, Apache-2.0)
//!   for `DSI_TypeDef`'s offsets — `VR` at `0x00` through `WRPCR` at `0x430` —
//!   and every bit position below: `DSI_GHCR_DT`/`VCID`/`WCLSB`/`WCMSB`, the
//!   seven `DSI_GPSR` flags, `DSI_CMCR_TEARE`, `DSI_PCTLR_DEN`/`CKE`, the
//!   `DSI_PSR` lane states, `DSI_WCFGR_DSIM`/`COLMUX`/`TESRC`/`AR`,
//!   `DSI_WCR_COLM`/`SHTDN`/`LTDCEN`/`DSIEN`, the `DSI_WISR` flags and their
//!   `WIER`/`WIFCR` twins, `DSI_WRPCR_PLLEN`/`NDIV`/`IDF`/`ODF`/`REGEN`, and
//!   `DSI_VR`'s value, `0x3133302A`.
//! * The MIPI DSI data types and DCS commands as RM0386 and the panel
//!   datasheets restate them ([`crate::bus::dsi`]).
//!
//! **No emulator source of any licence was consulted, and no driver, HAL or
//! LL source either** (`CLAUDE.md`, provenance).
//!
//! # What reaches the panel
//!
//! The link is [`crate::bus::dsi`]: a packet at a time, no D-PHY. The panel
//! is the object the machine file names in `panel` (anything that publishes
//! a [`DsiPort`]), and the pixel source the one it names in `ltdc` (anything
//! that publishes a [`SourcePort`] — the `st.ltdc`).
//!
//! * **The generic interface.** Firmware writes a long packet's payload into
//!   `GPDR` a word at a time, least significant byte first, and then its
//!   header into `GHCR`; a short packet is the header alone, its two data
//!   bytes in `WCLSB`/`WCMSB`. Writing `GHCR` sends the packet. A read data
//!   type (generic read, DCS read) is answered at once and the answer lands
//!   in the read FIFO, which `GPDR` reads drain. Both FIFOs are unbounded
//!   here and the command FIFO is always empty, so `GPSR` reads `CMDFE`,
//!   `PWRFE` while nothing is queued for a long write, and `PRDFE` while
//!   nothing is waiting to be read — and never a full flag or `RCB`. A packet
//!   sent while `CR.EN` is clear goes nowhere.
//! * **Video mode** (`MCR.CMDM` clear, `WCFGR.DSIM` clear): with `CR.EN` and
//!   `WCR.DSIEN` set, the panel is handed a [`VideoFeed`] — the LTDC's
//!   output in the coding `LCOLCR.COLC` names — and shows it, a dumb panel.
//!   Nothing is clocked per line; the feed is the stream.
//! * **Adapted command mode** (`WCFGR.DSIM` set): setting `WCR.LTDCEN`
//!   starts one refresh. `WISR.BUSY` rises, and the frame takes the time two
//!   (or one, `PCONFR.NL`) lanes of the lane byte clock need for its pixels:
//!   `w × h × bytes ÷ lanes` ticks of this device's clock domain, which a
//!   board sets to the lane byte clock. At the end the LTDC's active area as
//!   it then stands is sent as DCS long writes, one per line, `2Ch` first and
//!   `3Ch` after, in `LCOLCR`'s coding; `LTDCEN` and `BUSY` fall and `ERIF`
//!   (end of refresh) is raised.
//! * **Tearing effect.** With `CMCR.TEARE` set the host asks the panel for a
//!   TE report at the start of each refresh, and `TEIF` rises if the panel's
//!   tearing-effect output is on. The panel's scan is not modelled, so the
//!   report comes at once and the refresh does not wait for it.
//!   `WCFGR.TESRC` = external pin is stored and acts the same way.
//!
//! # The regulator and the PLL
//!
//! `WRPCR.REGEN` rising starts the regulator: `WISR.RRS` and `RRIF` rise
//! `ready-delay` ticks later (default sixteen, as `st.rcc`'s oscillators).
//! `PLLEN` rising starts the PLL, which locks `ready-delay` ticks after both
//! it and the regulator are on: `PLLLS` and `PLLLIF`. Clearing `PLLEN` drops
//! the lock and raises `PLLUIF`; clearing `REGEN` drops both. `NDIV`, `IDF`
//! and `ODF` are stored: the lane byte clock is the board's clock domain, not
//! derived from them.
//!
//! `PSR` reports the lanes in stop state (`PSSC`, `PSS0`, `PSS1`) once
//! `PCTLR.DEN` and `CKE` are both set, and nothing else.
//!
//! # Everything else
//!
//! Every other register is stored and read back, at its full width; the
//! `xxCCR` "current" registers at `0x10C`-`0x190` read the value of the
//! register `0x100` below them. **The reset values of the stored registers
//! are taken as zero**; RM0386 gives a few non-zero ones that drivers
//! overwrite, and they are not modelled. `ISR0`/`ISR1` are clear-on-read and
//! nothing but `FIR0`/`FIR1` sets them; `IER0`/`IER1` enable them onto the
//! one interrupt line beside `WIER`'s.
//!
//! Low-power command transmission, the timeouts, ULPS, the video pattern
//! generator, the D-PHY timings and `WCFGR.AR`'s automatic refresh are
//! stored and act on nothing.
//!
//! # The clock gate
//!
//! `enable` and `reset` are `RCC_APB2ENR.DSIEN` and `RCC_APB2RSTR.DSIRST`
//! (bit 27 of each on an F469), as [`gate`] describes them; on an H747/H757
//! they are `RCC_APB3ENR.DSIEN` and `RCC_APB3RSTR.DSIRST`, bit 4.
//!
//! # The H747/H757
//!
//! ST **RM0399** Rev 5 §34 gives the STM32H747/H757's DSI Host the same
//! register map — host `VR` … `TDCCR`, wrapper `WCFGR` … `WRPCR` — the same
//! `DSI_VR` (`0x3133302A`) and the same behaviour, and CMSIS
//! `stm32h747xx.h`'s `DSI_TypeDef` lays it out offset for offset as
//! `stm32f469xx.h`'s does, so the one class serves both: at `DSI_BASE`
//! 0x50000000 there, on `DSI_IRQn` 123.
//!
//! # The STM32U5 (`variant = "u5"`)
//!
//! ST **RM0456** Rev 7 §44 gives the STM32U59x/5Ax/5Fx/5Gx's DSI Host the
//! same host registers and wrapper flags, with a different D-PHY around it,
//! and CMSIS `stm32u5g9xx.h`'s `DSI_TypeDef` lays the host out as the F469's.
//! What `variant = "u5"` changes:
//!
//! * **`DSI_VR` reads `0x3134312A`** (§44.15.1).
//! * **There is no regulator.** `WRPCR` is `PLLEN` (bit 0), `NDIV[8:0]`
//!   (10:2), `IDF[8:0]` (19:11), `ODF[8:0]` (28:20) and `BC[1:0]` (30:29)
//!   (§44.16.7): bit 24 is an `ODF` bit, not `REGEN`, and `WISR` has no
//!   `RRS`/`RRIF` (§44.16.4). The PLL locks `ready-delay` ticks after
//!   `PLLEN` rises, on its own.
//! * **The block is 4 KiB** (`0x4001_6C00`–`0x4001_7BFF`, RM0456 Table 6)
//!   and carries the PLL tuning register `WPTR` (`0x434`), the bias register
//!   `BCFGR` (`0x808`, `PWRUP`) and the D-PHY's band, slew and offset
//!   registers (`DPCBCR` … `DPDL1SRCR`, `0xC04`–`0xD38`, §44.18). Those are
//!   storage, read back as written: analogue settings with no digital
//!   consequence here.
//!
//! Everything else — the generic interface, video and adapted command mode,
//! TE — is the F469's behaviour above. The `enable`/`reset` pins are
//! `RCC_APB2ENR.DSIHOSTEN`/`RCC_APB2RSTR.DSIHOSTRST`, bit 27, as on the F469;
//! `DSI_IRQn` is 137.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::dsi::{
    ColorCoding, DataType, DsiPeripheral, DsiPort, Packet, PixelSource, Response, SourcePort,
    VideoFeed, dcs,
};
use crate::core::device::{
    Device, DeviceClass, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.dsi";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block decodes: `DSI_BASE` to the end of the
/// wrapper's `WRPCR`, rounded to the 2 KiB RM0386's memory map gives it.
pub const WINDOW: u64 = 0x800;

/// How much the STM32U5's block decodes: 4 KiB, through the D-PHY
/// registers (RM0456 Table 6).
pub const U5_WINDOW: u64 = 0x1000;

/// "DSI global interrupt".
pub const IRQ_PIN: &str = "irq";

/// How many ticks the regulator and the PLL take, by default.
const DEFAULT_READY_DELAY: u64 = 16;

/// "No event pending."
const NO_EVENT: u64 = u64::MAX;

/// The words the register file holds: `0x00`-`0x430`.
const WORDS: usize = 0x434 / 4;

/// The words a U5's register file holds: `0x00`-`0xD38` (`DPDL1SRCR`).
const U5_WORDS: usize = 0xd3c / 4;

/// `DSI_VR` on an STM32U5 (RM0456 §44.15.1).
pub const U5_VERSION: u32 = 0x3134_312a;

/// Which DSI Host.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Variant {
    /// The F469/F479's, the H747/H757's: `VR` `0x3133302A`, the regulator.
    F469,
    /// The STM32U59x/5Ax/5Fx/5Gx's (RM0456 §44): `VR` `0x3134312A`, no
    /// regulator, the D-PHY registers.
    U5,
}

impl Variant {
    /// Every spelling a machine file may write.
    pub const NAMES: &'static [&'static str] = &["f469", "u5"];

    /// The spelling a machine file writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::F469 => "f469",
            Variant::U5 => "u5",
        }
    }

    fn from_name(name: &str) -> Option<Variant> {
        match name {
            "f469" => Some(Variant::F469),
            "u5" => Some(Variant::U5),
            _ => None,
        }
    }

    /// `DSI_VR`.
    #[must_use]
    pub const fn version(self) -> u32 {
        match self {
            Variant::F469 => VERSION,
            Variant::U5 => U5_VERSION,
        }
    }

    /// The bytes the block decodes.
    #[must_use]
    pub const fn window(self) -> u64 {
        match self {
            Variant::F469 => WINDOW,
            Variant::U5 => U5_WINDOW,
        }
    }

    const fn words(self) -> usize {
        match self {
            Variant::F469 => WORDS,
            Variant::U5 => U5_WORDS,
        }
    }

    /// Whether `WRPCR.REGEN` and `WISR.RRS`/`RRIF` exist.
    const fn has_regulator(self) -> bool {
        matches!(self, Variant::F469)
    }
}

// ---------------------------------------------------------------------------
// registers (`DSI_TypeDef`, stm32f469xx.h)
// ---------------------------------------------------------------------------

/// `VR`: the host's version, read-only.
pub const VR: u64 = 0x00;
/// `CR`: `EN`, bit 0.
pub const CR: u64 = 0x04;
/// `LVCIDR`: the virtual channel the LTDC's pixels go out on.
pub const LVCIDR: u64 = 0x0c;
/// `LCOLCR`: `COLC` 3:0.
pub const LCOLCR: u64 = 0x10;
/// `MCR`: `CMDM`, bit 0.
pub const MCR: u64 = 0x34;
/// `CMCR`: `TEARE`, bit 0.
pub const CMCR: u64 = 0x68;
/// `GHCR`: the generic packet header.
pub const GHCR: u64 = 0x6c;
/// `GPDR`: the generic payload, both directions.
pub const GPDR: u64 = 0x70;
/// `GPSR`: the generic interface's FIFO flags.
pub const GPSR: u64 = 0x74;
/// `PCTLR`: `DEN` bit 1, `CKE` bit 2.
pub const PCTLR: u64 = 0xa0;
/// `PCONFR`: `NL` 1:0, the data lanes less one.
pub const PCONFR: u64 = 0xa4;
/// `PSR`: the lanes' states.
pub const PSR: u64 = 0xb0;
/// `ISR0`, `ISR1`: clear-on-read error flags.
pub const ISR0: u64 = 0xbc;
/// `ISR1`.
pub const ISR1: u64 = 0xc0;
/// `IER0`, `IER1`.
pub const IER0: u64 = 0xc4;
/// `IER1`.
pub const IER1: u64 = 0xc8;
/// `FIR0`, `FIR1`: force an `ISRx` flag.
pub const FIR0: u64 = 0xd8;
/// `FIR1`.
pub const FIR1: u64 = 0xdc;
/// `WCFGR`: `DSIM` bit 0, `COLMUX` 3:1, `TESRC` 4, `TEPOL` 5, `AR` 6.
pub const WCFGR: u64 = 0x400;
/// `WCR`: `COLM` 0, `SHTDN` 1, `LTDCEN` 2, `DSIEN` 3.
pub const WCR: u64 = 0x404;
/// `WIER`.
pub const WIER: u64 = 0x408;
/// `WISR`.
pub const WISR: u64 = 0x40c;
/// `WIFCR`.
pub const WIFCR: u64 = 0x410;
/// `WRPCR`: `PLLEN` 0, `NDIV` 8:2, `IDF` 14:11, `ODF` 17:16, `REGEN` 24.
pub const WRPCR: u64 = 0x430;

/// `DSI_VR`'s value: `0x18999815 << 1`, which is "130*" in ASCII.
pub const VERSION: u32 = 0x3133_302a;

const CR_EN: u32 = 1 << 0;
const MCR_CMDM: u32 = 1 << 0;
const CMCR_TEARE: u32 = 1 << 0;
const PCTLR_DEN: u32 = 1 << 1;
const PCTLR_CKE: u32 = 1 << 2;
const PSR_PSSC: u32 = 1 << 2;
const PSR_PSS0: u32 = 1 << 4;
const PSR_PSS1: u32 = 1 << 7;

const GPSR_CMDFE: u32 = 1 << 0;
const GPSR_PWRFE: u32 = 1 << 2;
const GPSR_PRDFE: u32 = 1 << 4;

const WCFGR_DSIM: u32 = 1 << 0;
const WCR_LTDCEN: u32 = 1 << 2;
const WCR_DSIEN: u32 = 1 << 3;

/// `WISR`'s flags, each with its `WIER` enable and `WIFCR` clear at the same
/// position.
const WISR_TEIF: u32 = 1 << 0;
const WISR_ERIF: u32 = 1 << 1;
const WISR_BUSY: u32 = 1 << 2;
const WISR_PLLLS: u32 = 1 << 8;
const WISR_PLLLIF: u32 = 1 << 9;
const WISR_PLLUIF: u32 = 1 << 10;
const WISR_RRS: u32 = 1 << 12;
const WISR_RRIF: u32 = 1 << 13;
const WISR_FLAGS: u32 = WISR_TEIF | WISR_ERIF | WISR_PLLLIF | WISR_PLLUIF | WISR_RRIF;

const WRPCR_PLLEN: u32 = 1 << 0;
const WRPCR_REGEN: u32 = 1 << 24;

/// The link's pixel coding for `LCOLCR.COLC`: 0-2 are the three 16-bit
/// configurations, 3-4 the two 18-bit ones, 5 is 24-bit.
fn coding(lcolcr: u32) -> ColorCoding {
    match lcolcr & 0xf {
        0..=2 => ColorCoding::Rgb565,
        3 | 4 => ColorCoding::Rgb666,
        _ => ColorCoding::Rgb888,
    }
}

/// Bytes a pixel takes on the link.
const fn coding_bytes(coding: ColorCoding) -> u64 {
    match coding {
        ColorCoding::Rgb565 => 2,
        _ => 3,
    }
}

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

/// Everything a snapshot carries.
#[derive(Clone, PartialEq, Eq)]
struct State {
    /// The stored registers, a word per offset.
    regs: Vec<u32>,
    /// `WISR`'s flags, without the status bits.
    flags: u32,
    /// `ISR0`, `ISR1`.
    isr: [u32; 2],
    /// `WISR.RRS`.
    regulator_ready: bool,
    /// `WISR.PLLLS`.
    pll_locked: bool,
    /// When the regulator becomes ready, the PLL locks, and the refresh in
    /// flight ends: ticks, or [`NO_EVENT`].
    regulator_at: u64,
    pll_at: u64,
    refresh_at: u64,
    /// The long-write payload queued in `GPDR`.
    tx: Vec<u8>,
    /// The read answers waiting in `GPDR`.
    rx: VecDeque<u8>,
    /// Where the device stands, in ticks of its domain.
    tick: u64,
}

impl fmt::Debug for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("State")
            .field("flags", &self.flags)
            .field("tick", &self.tick)
            .field("tx", &self.tx.len())
            .field("rx", &self.rx.len())
            .finish_non_exhaustive()
    }
}

impl State {
    fn reset(tick: u64, words: usize) -> State {
        State {
            regs: vec![0; words],
            flags: 0,
            isr: [0; 2],
            regulator_ready: false,
            pll_locked: false,
            regulator_at: NO_EVENT,
            pll_at: NO_EVENT,
            refresh_at: NO_EVENT,
            tx: Vec::new(),
            rx: VecDeque::new(),
            tick,
        }
    }

    fn reg(&self, offset: u64) -> u32 {
        self.regs[(offset / 4) as usize]
    }

    fn set(&mut self, offset: u64, value: u32) {
        self.regs[(offset / 4) as usize] = value;
    }

    fn busy(&self) -> bool {
        self.refresh_at != NO_EVENT
    }

    fn wisr(&self) -> u32 {
        let mut v = self.flags;
        if self.busy() {
            v |= WISR_BUSY;
        }
        if self.pll_locked {
            v |= WISR_PLLLS;
        }
        if self.regulator_ready {
            v |= WISR_RRS;
        }
        v
    }

    fn gpsr(&self) -> u32 {
        let mut v = GPSR_CMDFE;
        if self.tx.is_empty() {
            v |= GPSR_PWRFE;
        }
        if self.rx.is_empty() {
            v |= GPSR_PRDFE;
        }
        v
    }

    fn psr(&self) -> u32 {
        let pctlr = self.reg(PCTLR);
        if pctlr & (PCTLR_DEN | PCTLR_CKE) == PCTLR_DEN | PCTLR_CKE {
            PSR_PSSC | PSR_PSS0 | PSR_PSS1
        } else {
            0
        }
    }

    fn irq(&self) -> bool {
        self.flags & self.reg(WIER) & WISR_FLAGS != 0
            || self.isr[0] & self.reg(IER0) != 0
            || self.isr[1] & self.reg(IER1) != 0
    }

    fn host_on(&self) -> bool {
        self.reg(CR) & CR_EN != 0 && self.reg(WCR) & WCR_DSIEN != 0
    }

    /// Whether the panel should be receiving the LTDC as a video stream.
    fn video(&self) -> bool {
        self.host_on() && self.reg(MCR) & MCR_CMDM == 0 && self.reg(WCFGR) & WCFGR_DSIM == 0
    }

    fn next_event(&self) -> Option<u64> {
        let at = self.regulator_at.min(self.pll_at).min(self.refresh_at);
        (at != NO_EVENT).then_some(at)
    }

    /// The data lanes `PCONFR.NL` turns on: one or two on an F469.
    fn lanes(&self) -> u64 {
        u64::from(self.reg(PCONFR) & 0x3) + 1
    }
}

/// What a register access asks for once the state lock is released.
#[derive(Debug)]
enum After {
    Nothing,
    /// Send a packet.
    Send(Packet),
    /// Start a refresh: ask the panel for TE if `TEARE` says so.
    Refresh {
        tearing: bool,
    },
}

// ---------------------------------------------------------------------------
// the shared core
// ---------------------------------------------------------------------------

struct Shared {
    /// Which host.
    variant: Variant,
    /// Every register, at `DEVICE` rank. Never held across a call into the
    /// panel, the pixel source or a wire.
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    panel: Mutex<Option<Arc<dyn DsiPeripheral>>>,
    source: Mutex<Option<Arc<dyn PixelSource>>>,
    /// Whether the panel is being fed video now: derived from the
    /// registers, kept so the panel is told only on a change.
    feeding: Mutex<bool>,
    ready_delay: u64,
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// `RCC_APB2ENR.DSIEN` and `RCC_APB2RSTR.DSIRST`.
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
    fn read_register(&self, st: &mut State, offset: u64, debug: bool) -> u32 {
        match offset {
            VR => self.variant.version(),
            GPDR => {
                let mut word = [0u8; 4];
                if debug {
                    for (slot, byte) in word.iter_mut().zip(st.rx.iter()) {
                        *slot = *byte;
                    }
                } else {
                    for slot in &mut word {
                        *slot = st.rx.pop_front().unwrap_or(0);
                    }
                }
                u32::from_le_bytes(word)
            }
            GPSR => st.gpsr(),
            PSR => st.psr(),
            ISR0 | ISR1 => {
                let i = ((offset - ISR0) / 4) as usize;
                let v = st.isr[i];
                if !debug {
                    st.isr[i] = 0;
                }
                v
            }
            FIR0 | FIR1 | WIFCR => 0,
            WISR => st.wisr(),
            WCR => {
                let v = st.reg(WCR) & !WCR_LTDCEN;
                if st.busy() { v | WCR_LTDCEN } else { v }
            }
            0x10c..=0x193 => st.reg(offset - 0x100),
            _ if offset < (st.regs.len() as u64) * 4 => st.reg(offset),
            _ => 0,
        }
    }

    fn write_register(&self, st: &mut State, offset: u64, value: u32) -> After {
        match offset {
            VR | GPSR | PSR | WISR | ISR0 | ISR1 => After::Nothing,
            0x10c..=0x193 => After::Nothing,
            GPDR => {
                st.tx.extend_from_slice(&value.to_le_bytes());
                After::Nothing
            }
            GHCR => {
                st.set(GHCR, value);
                let dt = DataType((value & 0x3f) as u8);
                let vc = ((value >> 6) & 0x3) as u8;
                let data = if dt.is_long() {
                    let wc = ((value >> 8) & 0xffff) as usize;
                    // The FIFO is words: a packet takes the words that hold
                    // its bytes, and the pad of the last one goes with it.
                    let n = wc.next_multiple_of(4).min(st.tx.len());
                    let mut payload: Vec<u8> = st.tx.drain(..n).collect();
                    // A word count past what was queued: the rest of the
                    // packet is what an empty FIFO gives, zero.
                    payload.resize(wc, 0);
                    payload
                } else {
                    let bytes = [(value >> 8) as u8, (value >> 16) as u8];
                    bytes[..dt.short_len()].to_vec()
                };
                if st.reg(CR) & CR_EN == 0 {
                    return After::Nothing;
                }
                After::Send(Packet::new(vc, dt, data))
            }
            FIR0 | FIR1 => {
                st.isr[((offset - FIR0) / 4) as usize] |= value;
                After::Nothing
            }
            WIFCR => {
                st.flags &= !(value & WISR_FLAGS);
                After::Nothing
            }
            WCR => {
                let start = value & WCR_LTDCEN != 0
                    && !st.busy()
                    && st.host_on_with(value)
                    && st.reg(WCFGR) & WCFGR_DSIM != 0;
                st.set(WCR, value & !WCR_LTDCEN);
                if start {
                    // Until the refresh has a size, it ends on the next tick;
                    // `begin_refresh` moves the end once it knows the frame.
                    st.refresh_at = st.tick + 1;
                    After::Refresh {
                        tearing: st.reg(CMCR) & CMCR_TEARE != 0,
                    }
                } else {
                    After::Nothing
                }
            }
            WRPCR if !self.variant.has_regulator() => {
                // A U5: no regulator, so the PLL alone (RM0456 §44.16.7).
                let old = st.reg(WRPCR);
                st.set(WRPCR, value);
                if value & WRPCR_PLLEN == 0 {
                    if st.pll_locked {
                        st.flags |= WISR_PLLUIF;
                    }
                    st.pll_locked = false;
                    st.pll_at = NO_EVENT;
                } else if old & WRPCR_PLLEN == 0 {
                    st.pll_at = st.tick.saturating_add(self.ready_delay);
                }
                After::Nothing
            }
            WRPCR => {
                let old = st.reg(WRPCR);
                st.set(WRPCR, value);
                let delay = self.ready_delay;
                if value & WRPCR_REGEN == 0 {
                    st.regulator_ready = false;
                    st.regulator_at = NO_EVENT;
                } else if old & WRPCR_REGEN == 0 {
                    st.regulator_at = st.tick + delay;
                }
                if value & WRPCR_PLLEN == 0 || value & WRPCR_REGEN == 0 {
                    if st.pll_locked {
                        st.flags |= WISR_PLLUIF;
                    }
                    st.pll_locked = false;
                    st.pll_at = NO_EVENT;
                } else if old & WRPCR_PLLEN == 0 || old & WRPCR_REGEN == 0 {
                    // The PLL locks `delay` after it and the regulator are
                    // both on.
                    let from = if st.regulator_ready {
                        st.tick
                    } else {
                        st.regulator_at
                    };
                    st.pll_at = from.saturating_add(delay);
                }
                After::Nothing
            }
            _ if offset < (st.regs.len() as u64) * 4 => {
                st.set(offset, value);
                After::Nothing
            }
            _ => After::Nothing,
        }
    }

    // -- the outward half ------------------------------------------------------

    fn panel(&self) -> Option<Arc<dyn DsiPeripheral>> {
        self.panel.lock().clone()
    }

    fn source(&self) -> Option<Arc<dyn PixelSource>> {
        self.source.lock().clone()
    }

    fn perform(&self, after: After) {
        match after {
            After::Nothing => {}
            After::Send(packet) => {
                let answer = self.panel().map_or(Response::None, |p| p.packet(&packet));
                if let Response::Read(bytes) = answer {
                    self.state.lock().rx.extend(bytes);
                }
            }
            After::Refresh { tearing } => self.begin_refresh(tearing),
        }
    }

    /// Size the refresh just started and ask for TE.
    fn begin_refresh(&self, tearing: bool) {
        let te = tearing && self.panel().is_some_and(|p| p.tearing_effect());
        let (w, h) = self.source().map_or((0, 0), |s| s.active_size());
        let mut st = self.state.lock();
        if te {
            st.flags |= WISR_TEIF;
        }
        let bytes = u64::from(w) * u64::from(h) * coding_bytes(coding(st.reg(LCOLCR)));
        let ticks = bytes.div_ceil(st.lanes()).max(1);
        st.refresh_at = st.tick + ticks;
        self.republish(&st);
    }

    /// Send the LTDC's active area as DCS memory writes, one per line.
    fn transfer(&self) {
        let (Some(panel), Some(source)) = (self.panel(), self.source()) else {
            return;
        };
        let (coding, vc) = {
            let st = self.state.lock();
            (coding(st.reg(LCOLCR)), (st.reg(LVCIDR) & 3) as u8)
        };
        let (w, h) = source.active_size();
        let mut line = vec![[0u8; 3]; w as usize];
        for y in 0..h {
            source.read_line(y, &mut line);
            let mut payload = Vec::with_capacity(1 + line.len() * 3);
            payload.push(if y == 0 { dcs::RAMWR } else { dcs::RAMWRC });
            for px in &line {
                coding.pack(*px, &mut payload);
            }
            let _ = panel.packet(&Packet::new(vc, DataType::DCS_LONG_WRITE, payload));
        }
    }

    /// Tell the panel whether it is being fed video, if that changed.
    fn refresh_feed(&self) {
        let (want, coding) = {
            let st = self.state.lock();
            (st.video() && self.gate.live(), coding(st.reg(LCOLCR)))
        };
        let changed = {
            let mut feeding = self.feeding.lock();
            let changed = *feeding != want;
            *feeding = want;
            changed
        };
        if !changed {
            return;
        }
        let Some(panel) = self.panel() else {
            return;
        };
        let feed = if want {
            self.source().map(|s| VideoFeed::new(s, coding))
        } else {
            None
        };
        panel.video(feed);
    }

    fn refresh_irq(&self) {
        let level = Level::from_bool(self.state.lock().irq());
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    // -- the lazy surface ------------------------------------------------------

    fn sync(&self, attrs: MemAttrs) {
        if !attrs.debug {
            self.lazy.sync(self.tick.load(Ordering::Relaxed));
        }
    }

    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    fn republish(&self, st: &State) {
        self.tick.store(st.tick, Ordering::Relaxed);
        let next = if self.gate.live() {
            st.next_event()
        } else {
            None
        };
        self.next_event
            .store(next.unwrap_or(NO_EVENT), Ordering::Relaxed);
    }

    /// Simulate forward to `tick`: every event at or before it, in order.
    fn advance_to(&self, tick: u64) {
        loop {
            let refresh_done = {
                let mut st = self.state.lock();
                let next = if self.gate.live() {
                    st.next_event()
                } else {
                    None
                };
                match next {
                    Some(at) if at <= tick => {
                        st.tick = st.tick.max(at);
                        if st.regulator_at <= at {
                            st.regulator_at = NO_EVENT;
                            st.regulator_ready = true;
                            st.flags |= WISR_RRIF;
                        }
                        if st.pll_at <= at {
                            st.pll_at = NO_EVENT;
                            st.pll_locked = true;
                            st.flags |= WISR_PLLLIF;
                        }
                        self.republish(&st);
                        st.refresh_at <= at
                    }
                    _ => {
                        st.tick = st.tick.max(tick);
                        self.republish(&st);
                        break;
                    }
                }
            };
            if refresh_done {
                // The frame goes out with no lock held, then the refresh ends.
                self.transfer();
                let mut st = self.state.lock();
                st.refresh_at = NO_EVENT;
                st.flags |= WISR_ERIF;
                self.republish(&st);
            }
        }
        self.refresh_irq();
    }

    fn reset_state(&self) {
        {
            let mut st = self.state.lock();
            *st = State::reset(st.tick, self.variant.words());
            self.republish(&st);
        }
        self.refresh_feed();
        self.refresh_irq();
    }
}

impl State {
    /// [`State::host_on`] with `WCR` about to become `wcr`.
    fn host_on_with(&self, wcr: u32) -> bool {
        self.reg(CR) & CR_EN != 0 && wcr & WCR_DSIEN != 0
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// Either level about to move: the deadlines before the edge are met
    /// by the level they had, and a reset clears them (`Gated::gate_edge`).
    fn gate_edge(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn gate_reset(&self) {
        self.reset_state();
    }

    fn gate_enable(&self, high: bool) {
        if self.gate.clocked() == high {
            self.gate.set_enable(high);
            return;
        }
        // Caught up by `gate_edge`, before the level moved.
        self.gate.set_enable(high);
        {
            let st = self.state.lock();
            self.republish(&st);
        }
        if let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
        self.refresh_feed();
    }
}

// ---------------------------------------------------------------------------
// the MMIO face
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
        self.shared.sync(attrs);
        let value = {
            let mut st = self.shared.state.lock();
            self.shared.read_register(&mut st, offset & !3, attrs.debug)
        };
        [*a, *b, *c, *d] = value.to_le_bytes();
        self.shared.settle();
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `GHCR` would send a packet to the panel, and
            // one to `WIFCR` drop a flag the guest has not seen.
            return Err(BusError::BadAccess);
        }
        if !self.shared.gate.live() {
            return Ok(());
        }
        self.shared.sync(attrs);
        let after = {
            let mut st = self.shared.state.lock();
            let after = self.shared.write_register(
                &mut st,
                offset & !3,
                u32::from_le_bytes([*a, *b, *c, *d]),
            );
            self.shared.republish(&st);
            after
        };
        self.shared.perform(after);
        self.shared.refresh_feed();
        self.shared.refresh_irq();
        self.shared.settle();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// An STM32 DSI Host and its wrapper.
#[derive(Debug)]
pub struct Dsi {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The objects `panel` and `ltdc` name, looked up at bind.
    panel_path: Option<String>,
    ltdc_path: Option<String>,
}

impl Dsi {
    /// Validate `props` and build the host.
    ///
    /// * `panel` — the object on the link: anything that publishes a
    ///   [`DsiPort`]. Optional; without it packets go nowhere.
    /// * `ltdc` — the pixel source: anything that publishes a
    ///   [`SourcePort`]. Optional; without it there is no video and a refresh
    ///   sends nothing.
    /// * `ready-delay` — ticks the regulator and the PLL take (default 16).
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or unknown.
    pub fn new(props: &Props) -> Result<Dsi> {
        let mut r = props.reader();
        let panel_path = r.optional_link("panel")?.map(|l| l.as_str().to_string());
        let ltdc_path = r.optional_link("ltdc")?.map(|l| l.as_str().to_string());
        let ready_delay: u64 = r.or("ready-delay", DEFAULT_READY_DELAY)?;
        let name = r.or_enum("variant", "f469", Variant::NAMES)?;
        let variant = Variant::from_name(name)
            .ok_or_else(|| Error::Property(format!("st.dsi: no variant `{name}`")))?;
        r.finish()?;
        let mut dsi = Dsi::build_variant(variant, ready_delay);
        dsi.panel_path = panel_path;
        dsi.ltdc_path = ltdc_path;
        Ok(dsi)
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn build(ready_delay: u64) -> Dsi {
        Dsi::build_variant(Variant::F469, ready_delay)
    }

    /// Build one of `variant` directly.
    #[must_use]
    pub fn build_variant(variant: Variant, ready_delay: u64) -> Dsi {
        let shared = Arc::new(Shared {
            variant,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(0, variant.words())),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            panel: Mutex::with_rank(LockRank::LEAF, None),
            source: Mutex::with_rank(LockRank::LEAF, None),
            feeding: Mutex::with_rank(LockRank::LEAF, false),
            ready_delay,
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: LazyLink::new(),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "dsi",
            variant.window(),
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Dsi {
            shared,
            region,
            panel_path: None,
            ltdc_path: None,
        }
    }

    /// Put `panel` on the link.
    pub fn attach_panel(&self, panel: Arc<dyn DsiPeripheral>) {
        *self.shared.panel.lock() = Some(panel);
        *self.shared.feeding.lock() = false;
        self.shared.refresh_feed();
    }

    /// Feed the host from `source`.
    pub fn attach_source(&self, source: Arc<dyn PixelSource>) {
        *self.shared.source.lock() = Some(source);
    }

    /// The level the interrupt pin is at.
    #[must_use]
    pub fn irq_level(&self) -> Level {
        Level::from_bool(self.shared.state.lock().irq())
    }
}

impl Device for Dsi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `bind` finds the panel and the source.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_state();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.shared.state.lock().clone();
        for word in &st.regs {
            w.write_u32(*word)?;
        }
        w.write_u32(st.flags)?;
        w.write_u32(st.isr[0])?;
        w.write_u32(st.isr[1])?;
        w.write_bool(st.regulator_ready)?;
        w.write_bool(st.pll_locked)?;
        w.write_u64(st.regulator_at)?;
        w.write_u64(st.pll_at)?;
        w.write_u64(st.refresh_at)?;
        w.write_bytes(&st.tx)?;
        let rx: Vec<u8> = st.rx.iter().copied().collect();
        w.write_bytes(&rx)?;
        w.write_u64(st.tick)
        // The panel, the source and the wires are wiring.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::reset(0, self.shared.variant.words());
        for word in &mut st.regs {
            *word = r.read_u32()?;
        }
        st.flags = r.read_u32()? & WISR_FLAGS;
        st.isr = [r.read_u32()?, r.read_u32()?];
        st.regulator_ready = r.read_bool()?;
        st.pll_locked = r.read_bool()?;
        st.regulator_at = r.read_u64()?;
        st.pll_at = r.read_u64()?;
        st.refresh_at = r.read_u64()?;
        st.tx = r.read_bytes()?.to_vec();
        st.rx = r.read_bytes()?.iter().copied().collect();
        st.tick = r.read_u64()?;
        {
            let mut held = self.shared.state.lock();
            *held = st;
            self.shared.republish(&held);
        }
        self.shared.refresh_feed();
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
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

    fn is_lazy(&self) -> bool {
        // The regulator, the PLL and a refresh take time on the lane byte
        // clock, and the scheduler owns time.
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }

    /// Yes (#219). The events are the regulator and PLL locking and a
    /// command-mode refresh ending; short of them a catch-up moves the tick
    /// and nothing else, and each lands on its own tick however the walk is
    /// cut. A video-mode panel reads the pixel source itself. The event
    /// moves only through a register access (caught up and settled through
    /// the link) or a gate edge (caught up and noted first,
    /// `Gated::gate_edge`, then republished).
    fn quiet_between_events(&self) -> bool {
        true
    }
}

/// The machine layer's half: the panel and the pixel source are named
/// objects.
impl Instance for Dsi {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.panel_path {
            let port = ctx.export_as::<DsiPort>(path, ExportId::DSI_PERIPHERAL)?;
            self.attach_panel(Arc::clone(&port.0));
        }
        if let Some(path) = &self.ltdc_path {
            let port = ctx.export_as::<SourcePort>(path, ExportId::PIXEL_SOURCE)?;
            self.attach_source(Arc::clone(&port.0));
        }
        Ok(())
    }
}

/// The `st.dsi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 DSI Host and wrapper (RM0386): the generic/DCS packet interface, video \
              and adapted command mode from the LTDC, TE, the regulator and the D-PHY PLL, at \
              the transaction level",
    properties: &[
        PropertySpec {
            name: "panel",
            kind: ValueKind::Link,
            required: false,
            summary: "the DSI peripheral on the link (an `orise.otm8009a`, a `novatek.nt35510`)",
        },
        PropertySpec {
            name: "ltdc",
            kind: ValueKind::Link,
            required: false,
            summary: "the pixel source, an `st.ltdc`",
        },
        PropertySpec {
            name: "ready-delay",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks the regulator and the PLL take to become ready (default 16)",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "\"f469\" (default: the F469/F479 and H747/H757 host) or \"u5\" (the \
                      STM32U5's, RM0456 §44: no regulator, the D-PHY registers)",
        },
    ],
    construct: |props| Ok(Box::new(Dsi::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dsi::new(props)?)))
}

/// What the validator should know about `st.dsi`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("panel", ValueKind::Link))
        .prop(PropSchema::new("ltdc", ValueKind::Link))
        .prop(PropSchema::new("ready-delay", ValueKind::Uint))
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out);
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
