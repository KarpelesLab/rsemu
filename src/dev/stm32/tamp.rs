//! The STM32U5 tamper and backup registers (TAMP).
//!
//! One class, `st.tamp`: the block a U5 firmware writes before anything else
//! (RM0456 Rev 7 §64). On the U5 the thirty-two backup registers and the
//! tamper detection left the RTC for a block of their own at `0x46007C00`,
//! with `TAMP_IRQn` (4), a TrustZone and privilege configuration of their
//! own, a monotonic counter, and the boot hardware key the secure AES
//! coprocessor loads over a dedicated bus.
//!
//! # The registers
//!
//! Offsets are Table 652's and the CMSIS `TAMP_TypeDef` of `stm32u585xx.h`.
//! "The peripheral registers can be accessed by words (32-bit)" (§64.7):
//! anything narrower is a bus error. Every register is in the backup
//! domain: a system reset changes none of them, a backup-domain reset (the
//! `bdrst` pin, `RCC_BDCR.BDRST`, or a power-on) puts them all back.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CR1` | `TAMP1E`..`TAMP8E`, the eleven `ITAMPyE` |
//! | `0x04` | `CR2` | `TAMPxNOER`, `TAMP1..3MSK`, `BKBLOCK`, `BKERASE` (write one, reads zero), `TAMPxTRG` |
//! | `0x08` | `CR3` | the `ITAMPyNOER` |
//! | `0x0C` | `FLTCR` | `TAMPFREQ`, `TAMPFLT`, `TAMPPRCH`, `TAMPPUDIS` |
//! | `0x10` | `ATCR1` | resets to `0x0007_0000`; stored |
//! | `0x14` | `ATSEEDR` | write-only, reads zero; stored nowhere |
//! | `0x18` | `ATOR` | reads zero |
//! | `0x1C` | `ATCR2` | stored |
//! | `0x20` | `SECCFGR` | `BKPRWSEC`, `CNT1SEC`, `BKPWSEC`, `BHKLOCK` (set-only), `TAMPSEC` |
//! | `0x24` | `PRIVCFGR` | `CNT1PRIV`, `BKPRWPRIV`, `BKPWPRIV`, `TAMPPRIV` |
//! | `0x2C` | `IER` | one enable per flag |
//! | `0x30` | `SR` | `TAMPxF`, `ITAMPyF` |
//! | `0x34` | `MISR` | `SR & IER` when the tampers are Non-secure (`TAMPSEC = 0`) |
//! | `0x38` | `SMISR` | `SR & IER` when they are Secure |
//! | `0x3C` | `SCR` | write one to clear a flag |
//! | `0x40` | `COUNT1R` | the monotonic counter |
//! | `0x54` | `ERCFGR` | `ERCFG0`; stored |
//! | `0x100 + 4·x` | `BKPxR` | thirty-two words of backup storage |
//!
//! # Write protection
//!
//! §64.4.4: "After system reset, the TAMP registers (including backup
//! registers) are protected against parasitic write access by the DBP bit in
//! the power control peripheral". The `dbp` input is `PWR_DBPR.DBP`: while a
//! board drives it low every write is dropped. An undrawn `dbp` leaves the
//! block writable, the accommodation `st.rcc` makes for the same pin.
//!
//! The APB clock is `RCC_APB3ENR.RTCAPBEN`, the `enable` input, with
//! [`gate`]'s rules: gated, the registers read zero and drop writes. Tamper
//! detection is not on that clock — "Internal tampers detection and external
//! tampers inputs edge detection are functional without requiring any kernel
//! clock" (§64.4.2) — and goes on.
//!
//! # TrustZone and privilege (§64.4.5–§64.4.7)
//!
//! `tzen` is the option bit. With it clear "the APB access to the TAMP
//! registers are nonsecure" and nothing Secure-only exists: every access is
//! taken as Secure for the rules below, and the protection zones of the
//! backup registers do not apply ("If TZEN=0: the protection zone 1 can be
//! read and written with nonsecure access"). The privilege half applies
//! either way.
//!
//! * **`TAMPSEC`**: the configuration and interrupt registers are written
//!   only by Secure accesses and read only by them, except `SECCFGR`,
//!   `PRIVCFGR` and `MISR`, which anyone reads. **`TAMPPRIV`**: likewise
//!   for privilege.
//! * **`CNT1SEC`/`CNT1PRIV`**: `COUNT1R` reads and writes only Secure /
//!   privileged.
//! * **The backup registers' zones** (Figure 775): `BKP0R` up to
//!   `BKPRWSEC − 1` are zone 1, read and written by Secure accesses only
//!   (and, with `BKPRWPRIV`, privileged ones only); from `BKPRWSEC` up to
//!   `BKPWSEC − 1` zone 2, read by anyone, written Secure only (and, with
//!   `BKPWPRIV`, privileged); the rest zone 3, anyone's.
//! * `SECCFGR` takes Secure writes; its `BKPRWSEC` only privileged ones when
//!   `BKPRWPRIV` or `BKPWPRIV` is set, its `BKPWSEC` when `BKPWPRIV` is, its
//!   `CNT1SEC` when `CNT1PRIV` is (§64.7.9). `PRIVCFGR` takes privileged
//!   writes; `BKPWPRIV` and `BKPRWPRIV` Secure ones only, `TAMPPRIV` Secure
//!   ones while `TAMPSEC`, `CNT1PRIV` while `CNT1SEC` (§64.7.10).
//!
//! A refused access "is denied: there is no bus error generated … when write
//! protected, the bits are not written … when read protected they are read
//! as 0". The notification to the TZIC is not modelled: no TrustZone-aware
//! peripheral here raises one (see `st.gtzc`).
//!
//! # Tamper detection (§64.4.9–§64.4.11)
//!
//! `in1`..`in8` are the `TAMP_INx` pins. On a U5 `TAMP_IN1` is PC13
//! (RM0456 §63.3.3); where the others are is the datasheet's business, and
//! the board's. With `TAMPxE` set:
//!
//! * `FLTCR.TAMPFLT = 00` is **edge** detection: a rising edge with
//!   `TAMPxTRG = 0`, a falling one with `TAMPxTRG = 1`;
//! * otherwise **level** detection: the input "staying low" with
//!   `TAMPxTRG = 0`, high with `1`. The sampling — two, four or eight samples
//!   at `TAMPFREQ` with a `TAMPPRCH` precharge — takes RTCCLK time on the
//!   part; here the level is seen the moment it is reached, or the moment
//!   detection is enabled with the input already there.
//!
//! A detection sets `TAMPxF` — or, for tamper 1–3 with `TAMPxMSK`, only
//! generates the trigger, leaving the flag clear and erasing nothing. In
//! **confirmed** mode (`TAMPxNOER = 0`) the backup registers are erased and
//! `BHKLOCK` cleared at once (§64.4.10), and so are the other device
//! secrets ([`DeviceSecrets::erase`]). In **potential** mode nothing is
//! erased, but "the read and write accesses to these device secrets are
//! blocked as soon as the tamper detection flag is set": while any flag
//! stands — or `BKBLOCK` is set — every `BKPxR` reads zero and drops
//! writes, and the boot hardware key is withheld from SAES. `BKERASE` erases
//! as a confirmed tamper does.
//!
//! Of the internal tampers, **ITAMP8, the monotonic counter's overflow**, is
//! the one this block generates itself (Table 644 note 3): `COUNT1R`
//! "increments by one when a write access to this register occurs …
//! freezes upon reaching its maximum value", and a write that finds it
//! there raises `ITAMP8F` with `ITAMP8E` set, confirmed or potential by
//! `ITAMP8NOER`.
//!
//! `irq` is `TAMP_IRQn`: high while any flag and its enable are set, in
//! whichever of `MISR`/`SMISR` `TAMPSEC` puts it.
//!
//! # The boot hardware key
//!
//! §64.4.8: `BKP0R`..`BKP7R` hold the BHK, and once `BHKLOCK` is set
//! "they are read as 0 and write to these registers is ignored" until a
//! tamper or `BKERASE` clears it. The key reaches SAES over its bus,
//! published as [`TAMP_SECRETS`] for an `st.saes` that links this object.
//!
//! # Not modelled, stated plainly
//!
//! * **Active tamper mode** (`ATCR1.TAMPxAM`, `ATCR2`, `ATSEEDR`, `ATOR`):
//!   stored, with no output pins and no comparison; an input in active mode
//!   detects nothing.
//! * **The other internal tampers** (voltage, temperature, LSE, the RTC's
//!   calendar overflow, JTAG, the ADC watchdogs, the crypto peripherals'
//!   faults, the IWDG timeout): their sources are not modelled, so their
//!   flags rise only through the enables and never by themselves.
//! * **`ERCFG0`**, the backup SRAM's place among the device secrets, and the
//!   erasure of SRAM2, the caches, HASH and PKA: stored, and only TAMP's own
//!   registers and SAES's keys are erased.
//! * **The trigger outputs** (`tamp_trg`, to the LPTIMs and GPDMA1) and the
//!   timestamp event to the RTC.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §64 (TAMP) whole, §63.3.3 for PC13, and §50.4.12
//! for the BHK's use; CMSIS `stm32u585xx.h` (Apache-2.0) for the register
//! structure and bit positions. No emulator, HAL, LL or TF-M source was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::dev::stm32::secrets::{DeviceSecrets, TAMP_SECRETS};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.tamp";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes the block decodes: the 1 KiB the memory map gives it.
pub const REGISTER_BYTES: u64 = 0x400;

/// How many backup registers (§64.7.18).
pub const BACKUP_REGISTERS: usize = 32;

/// How many tamper input pins (§64.1).
pub const INPUTS: usize = 8;

/// The pin names a machine description wires.
pub mod pin {
    /// `TAMP_IRQn`.
    pub const IRQ: &str = "irq";
    /// `RCC_BDCR.BDRST`: high resets the backup domain.
    pub const BDRST: &str = "bdrst";
    /// `PWR_DBPR.DBP`: low write-protects every register.
    pub const DBP: &str = "dbp";
    /// The prefix of the tamper inputs, `in1`..`in8`.
    pub const IN_PREFIX: &str = "in";
}

// -- registers -------------------------------------------------------------------

const CR1: u64 = 0x00;
const CR2: u64 = 0x04;
const CR3: u64 = 0x08;
const FLTCR: u64 = 0x0c;
const ATCR1: u64 = 0x10;
const ATSEEDR: u64 = 0x14;
const ATOR: u64 = 0x18;
const ATCR2: u64 = 0x1c;
const SECCFGR: u64 = 0x20;
const PRIVCFGR: u64 = 0x24;
const IER: u64 = 0x2c;
const SR: u64 = 0x30;
const MISR: u64 = 0x34;
const SMISR: u64 = 0x38;
const SCR: u64 = 0x3c;
const COUNT1R: u64 = 0x40;
const ERCFGR: u64 = 0x54;
const BKP0R: u64 = 0x100;
const BKP_END: u64 = BKP0R + 4 * BACKUP_REGISTERS as u64;

/// `CR1`'s defined bits, and those of `IER`, `SR` and `SCR`, which match:
/// `TAMP1..8` at 7:0, `ITAMP1..3` at 18:16, `ITAMP5..9` at 24:20,
/// `ITAMP11..13` at 28:26 (§64.7.1).
const FLAGS: u32 = 0x1df7_00ff;
/// `CR2`'s stored bits: `TAMPxNOER`, `TAMP1..3MSK`, `BKBLOCK`, `TAMPxTRG`.
const CR2_MASK: u32 = 0xff47_00ff;
/// `CR2.BKBLOCK`.
pub const CR2_BKBLOCK: u32 = 1 << 22;
/// `CR2.BKERASE`: write one to erase, reads zero.
pub const CR2_BKERASE: u32 = 1 << 23;
/// `CR3`'s defined bits: the `ITAMPyNOER` (§64.7.3).
const CR3_MASK: u32 = 0x0000_1df7;
/// `FLTCR`'s defined bits.
const FLTCR_MASK: u32 = 0xff;
/// `FLTCR.TAMPFLT`.
const FLTCR_TAMPFLT: u32 = 0x18;
/// `ATCR1` out of reset (§64.7.5) and its defined bits.
const ATCR1_RESET: u32 = 0x0007_0000;
const ATCR1_MASK: u32 = 0xc70f_ffff;
/// `ATCR2`'s defined bits.
const ATCR2_MASK: u32 = 0xffff_ff00;
/// `SECCFGR` fields (§64.7.9).
pub const SECCFGR_TAMPSEC: u32 = 1 << 31;
/// `SECCFGR.BHKLOCK`: set-only.
pub const SECCFGR_BHKLOCK: u32 = 1 << 30;
const SECCFGR_BKPWSEC: u32 = 0xff << 16;
const SECCFGR_CNT1SEC: u32 = 1 << 15;
const SECCFGR_BKPRWSEC: u32 = 0xff;
/// `PRIVCFGR` fields (§64.7.10).
pub const PRIVCFGR_TAMPPRIV: u32 = 1 << 31;
const PRIVCFGR_BKPWPRIV: u32 = 1 << 30;
const PRIVCFGR_BKPRWPRIV: u32 = 1 << 29;
const PRIVCFGR_CNT1PRIV: u32 = 1 << 15;
/// `SR.ITAMP8F`, the monotonic counter's overflow, and its `CR3` mode bit.
const ITAMP8: u32 = 1 << 23;
const CR3_ITAMP8NOER: u32 = 1 << 7;

/// Who is asking: the access's security (as this block takes it) and
/// privilege.
#[derive(Debug, Clone, Copy)]
struct Who {
    secure: bool,
    privileged: bool,
    debug: bool,
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// The backup domain's registers.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cr1: u32,
    cr2: u32,
    cr3: u32,
    fltcr: u32,
    atcr1: u32,
    atcr2: u32,
    seccfgr: u32,
    privcfgr: u32,
    ier: u32,
    sr: u32,
    count1: u32,
    ercfgr: u32,
    bkp: [u32; BACKUP_REGISTERS],
    /// The level each `TAMP_INx` was last seen at: what an edge is measured
    /// from.
    inputs: [bool; INPUTS],
}

impl State {
    fn reset() -> State {
        State {
            cr1: 0,
            cr2: 0,
            cr3: 0,
            fltcr: 0,
            atcr1: ATCR1_RESET,
            atcr2: 0,
            seccfgr: 0,
            privcfgr: 0,
            ier: 0,
            sr: 0,
            count1: 0,
            ercfgr: 0,
            bkp: [0; BACKUP_REGISTERS],
            inputs: [false; INPUTS],
        }
    }

    /// The backup registers and the device secrets are blocked: a tamper
    /// flag stands, or `BKBLOCK` (§64.4.10).
    fn blocked(&self) -> bool {
        self.sr != 0 || self.cr2 & CR2_BKBLOCK != 0
    }

    fn tamp_ok(&self, who: Who) -> bool {
        (self.seccfgr & SECCFGR_TAMPSEC == 0 || who.secure)
            && (self.privcfgr & PRIVCFGR_TAMPPRIV == 0 || who.privileged)
    }

    fn count_ok(&self, who: Who) -> bool {
        (self.seccfgr & SECCFGR_CNT1SEC == 0 || who.secure)
            && (self.privcfgr & PRIVCFGR_CNT1PRIV == 0 || who.privileged)
    }

    /// Backup register `x`'s protection zone (Figure 775): 1, 2 or 3.
    fn zone(&self, x: usize) -> u8 {
        let rw = (self.seccfgr & SECCFGR_BKPRWSEC) as usize;
        let w = ((self.seccfgr & SECCFGR_BKPWSEC) >> 16) as usize;
        if x < rw {
            1
        } else if x < w {
            2
        } else {
            3
        }
    }

    fn bkp_read_ok(&self, x: usize, who: Who) -> bool {
        match self.zone(x) {
            1 => who.secure && (self.privcfgr & PRIVCFGR_BKPRWPRIV == 0 || who.privileged),
            _ => true,
        }
    }

    fn bkp_write_ok(&self, x: usize, who: Who) -> bool {
        match self.zone(x) {
            1 => who.secure && (self.privcfgr & PRIVCFGR_BKPRWPRIV == 0 || who.privileged),
            2 => who.secure && (self.privcfgr & PRIVCFGR_BKPWPRIV == 0 || who.privileged),
            _ => true,
        }
    }

    /// The boot hardware key's eight registers are locked away (§64.4.8).
    fn bhk_locked(&self, x: usize) -> bool {
        x < 8 && self.seccfgr & SECCFGR_BHKLOCK != 0
    }

    /// Erase the backup registers, as a confirmed tamper or `BKERASE` does:
    /// they go to their reset value and `BHKLOCK` with them.
    fn erase(&mut self) {
        self.bkp = [0; BACKUP_REGISTERS];
        self.seccfgr &= !SECCFGR_BHKLOCK;
    }

    /// A detection on flag `bit` (its `SR` position), in confirmed mode
    /// unless `noer`, masked for tamper 1–3 by `TAMPxMSK`. Whether the
    /// device secrets were erased.
    fn detect(&mut self, bit: u32, noer: bool, masked: bool) -> bool {
        if masked {
            // "TAMPxF is masked and internally cleared by hardware. The
            // backup registers and device secrets are not erased."
            return false;
        }
        self.sr |= 1 << bit;
        if noer {
            return false;
        }
        self.erase();
        true
    }

    /// Whether external tamper `x` sees a detection, going from `was` to
    /// `level` (or, with `enabling`, being switched on at `level`).
    fn external_event(&self, x: usize, was: bool, level: bool, enabling: bool) -> bool {
        if self.cr1 & (1 << x) == 0 || self.atcr1 & (1 << x) != 0 {
            return false;
        }
        let trg_high = self.cr2 & (1 << (24 + x)) != 0;
        if self.fltcr & FLTCR_TAMPFLT == 0 {
            // Edge: rising with TRG = 0, falling with TRG = 1.
            !enabling && was != level && level != trg_high
        } else {
            // Level: low with TRG = 0, high with TRG = 1.
            level == trg_high && (enabling || was != level)
        }
    }

    /// Run external tamper `x`'s detection. Whether the secrets were erased.
    fn external(&mut self, x: usize, was: bool, level: bool, enabling: bool) -> bool {
        if !self.external_event(x, was, level, enabling) {
            return false;
        }
        let masked = x < 3 && self.cr2 & (1 << (16 + x)) != 0;
        let noer = self.cr2 & (1 << x) != 0;
        self.detect(x as u32, noer, masked)
    }

    fn irq(&self) -> bool {
        self.sr & self.ier != 0
    }
}

// ---------------------------------------------------------------------------
// The shared half
// ---------------------------------------------------------------------------

/// What to do once the state lock is released.
#[derive(Debug, Default, Clone, Copy)]
struct After {
    erased: bool,
}

struct Shared {
    tzen: bool,
    state: Mutex<State>,
    /// Whether a board drew the `dbp` wire, and the level it holds.
    dbp_wired: AtomicBool,
    dbp: AtomicBool,
    irq: Mutex<Option<WireSource>>,
    irq_level: AtomicBool,
    secrets: Arc<DeviceSecrets>,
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

    // `RTCAPBEN` has no reset bit beside it: the backup domain is reset by
    // `BDRST` alone, so `gate_reset` keeps the default, which does nothing.
}

impl Shared {
    fn who(&self, attrs: MemAttrs) -> Who {
        Who {
            secure: attrs.secure || attrs.debug || !self.tzen,
            privileged: attrs.privileged || attrs.debug,
            debug: attrs.debug,
        }
    }

    fn writable(&self) -> bool {
        !self.dbp_wired.load(Ordering::Relaxed) || self.dbp.load(Ordering::Relaxed)
    }

    /// Re-drive `irq` and republish the secrets. Called with no lock held.
    fn settle(&self, after: After) {
        let (level, bhk, blocked) = {
            let state = self.state.lock();
            let bhk: [u32; 8] = core::array::from_fn(|i| state.bkp[i]);
            (state.irq(), bhk, state.blocked())
        };
        if after.erased {
            self.secrets.erase();
        }
        self.secrets.publish(bhk, blocked);
        self.irq_level.store(level, Ordering::Relaxed);
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(level));
        }
    }

    fn read_register(&self, offset: u64, who: Who) -> u32 {
        let state = self.state.lock();
        let tamp = state.tamp_ok(who);
        let gated = |v: u32| if tamp { v } else { 0 };
        match offset {
            CR1 => gated(state.cr1),
            CR2 => gated(state.cr2),
            CR3 => gated(state.cr3),
            FLTCR => gated(state.fltcr),
            ATCR1 => gated(state.atcr1),
            ATCR2 => gated(state.atcr2),
            // `ATSEEDR` is write-only; `ATOR`'s PRNG and its flags are not
            // modelled.
            ATSEEDR | ATOR => 0,
            SECCFGR => state.seccfgr,
            PRIVCFGR => state.privcfgr,
            IER => gated(state.ier),
            SR => gated(state.sr),
            MISR => {
                if state.seccfgr & SECCFGR_TAMPSEC == 0 {
                    state.sr & state.ier
                } else {
                    0
                }
            }
            SMISR => {
                if state.seccfgr & SECCFGR_TAMPSEC != 0 && who.secure {
                    gated(state.sr & state.ier)
                } else {
                    0
                }
            }
            COUNT1R => {
                if state.count_ok(who) {
                    state.count1
                } else {
                    0
                }
            }
            ERCFGR => gated(state.ercfgr),
            o if (BKP0R..BKP_END).contains(&o) => {
                let x = ((o - BKP0R) / 4) as usize;
                if who.debug {
                    // A debugger sees what is stored.
                    return state.bkp[x];
                }
                if !state.bkp_read_ok(x, who) || state.blocked() || state.bhk_locked(x) {
                    0
                } else {
                    state.bkp[x]
                }
            }
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, value: u32, who: Who) -> After {
        let mut after = After::default();
        let mut state = self.state.lock();
        let tamp = state.tamp_ok(who);
        match offset {
            CR1 if tamp => {
                let before = state.cr1;
                state.cr1 = value & FLAGS;
                // A level detection enabled with the input already there.
                for x in 0..INPUTS {
                    if before & (1 << x) == 0 && state.cr1 & (1 << x) != 0 {
                        let level = state.inputs[x];
                        after.erased |= state.external(x, level, level, true);
                    }
                }
            }
            CR2 if tamp => {
                if value & CR2_BKERASE != 0 {
                    state.erase();
                    after.erased = true;
                }
                state.cr2 = value & CR2_MASK;
            }
            CR3 if tamp => state.cr3 = value & CR3_MASK,
            FLTCR if tamp => state.fltcr = value & FLTCR_MASK,
            ATCR1 if tamp => state.atcr1 = value & ATCR1_MASK,
            ATCR2 if tamp => state.atcr2 = value & ATCR2_MASK,
            IER if tamp => state.ier = value & FLAGS,
            SCR if tamp => state.sr &= !(value & FLAGS),
            ERCFGR if tamp => state.ercfgr = value & 1,
            SECCFGR if who.secure => {
                let mut v = state.seccfgr & !(SECCFGR_TAMPSEC | SECCFGR_BHKLOCK);
                v |= value & SECCFGR_TAMPSEC;
                // BHKLOCK "can only be written to 1 by software".
                v |= (state.seccfgr | value) & SECCFGR_BHKLOCK;
                let priv_bits = state.privcfgr;
                if priv_bits & PRIVCFGR_CNT1PRIV == 0 || who.privileged {
                    v = (v & !SECCFGR_CNT1SEC) | (value & SECCFGR_CNT1SEC);
                }
                if priv_bits & (PRIVCFGR_BKPRWPRIV | PRIVCFGR_BKPWPRIV) == 0 || who.privileged {
                    v = (v & !SECCFGR_BKPRWSEC) | (value & SECCFGR_BKPRWSEC);
                }
                if priv_bits & PRIVCFGR_BKPWPRIV == 0 || who.privileged {
                    v = (v & !SECCFGR_BKPWSEC) | (value & SECCFGR_BKPWSEC);
                }
                state.seccfgr = v;
            }
            PRIVCFGR if who.privileged => {
                let mut writable =
                    PRIVCFGR_TAMPPRIV | PRIVCFGR_BKPWPRIV | PRIVCFGR_BKPRWPRIV | PRIVCFGR_CNT1PRIV;
                if !who.secure {
                    writable &= !(PRIVCFGR_BKPWPRIV | PRIVCFGR_BKPRWPRIV);
                    if state.seccfgr & SECCFGR_TAMPSEC != 0 {
                        writable &= !PRIVCFGR_TAMPPRIV;
                    }
                    if state.seccfgr & SECCFGR_CNT1SEC != 0 {
                        writable &= !PRIVCFGR_CNT1PRIV;
                    }
                }
                state.privcfgr = (state.privcfgr & !writable) | (value & writable);
            }
            COUNT1R if state.count_ok(who) => {
                if state.count1 == u32::MAX {
                    // "does not roll-over and freezes upon reaching its
                    // maximum value"; the overflow is internal tamper 8.
                    if state.cr1 & ITAMP8 != 0 {
                        let noer = state.cr3 & CR3_ITAMP8NOER != 0;
                        after.erased |= state.detect(23, noer, false);
                    }
                } else {
                    state.count1 += 1;
                }
            }
            o if (BKP0R..BKP_END).contains(&o) => {
                let x = ((o - BKP0R) / 4) as usize;
                if state.bkp_write_ok(x, who) && !state.blocked() && !state.bhk_locked(x) {
                    state.bkp[x] = value;
                }
            }
            _ => {}
        }
        after
    }

    /// `TAMP_INx` moved to `level`.
    fn input(&self, x: usize, level: bool) {
        let after = {
            let mut state = self.state.lock();
            let was = state.inputs[x];
            state.inputs[x] = level;
            After {
                erased: state.external(x, was, level, false),
            }
        };
        self.settle(after);
    }

    /// A backup-domain reset.
    fn backup_reset(&self) {
        {
            let mut state = self.state.lock();
            let inputs = state.inputs;
            *state = State {
                inputs,
                ..State::reset()
            };
        }
        self.settle(After::default());
    }
}

impl MemOps for Shared {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            dst.fill(0);
            return Ok(());
        }
        // Nothing here moves on a read, so a debug read is the same read.
        let value = self.read_register(offset, self.who(attrs));
        dst.copy_from_slice(&value.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write would clear a flag, bump the monotonic counter
            // or erase the backup domain: nothing here is harmless to poke.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() || !self.writable() {
            return Ok(());
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let after = self.write_register(offset, value, self.who(attrs));
        self.settle(after);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The input pins
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Input {
    Bdrst,
    Dbp,
    Tamper(usize),
}

struct InputPin {
    shared: Arc<Shared>,
    which: Input,
    inputs: FanIn,
}

impl fmt::Debug for InputPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InputPin")
            .field("which", &self.which)
            .finish_non_exhaustive()
    }
}

impl WireSink for InputPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let high = self.inputs.resolve(Resolve::Or).is_high();
        match self.which {
            Input::Bdrst => {
                if high {
                    self.shared.backup_reset();
                }
            }
            Input::Dbp => self.shared.dbp.store(high, Ordering::Relaxed),
            Input::Tamper(x) => self.shared.input(x, high),
        }
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32U5 TAMP block.
#[derive(Debug)]
pub struct Tamp {
    shared: Arc<Shared>,
    region: RegionRef,
    pins: Mutex<Vec<Arc<InputPin>>>,
}

impl Tamp {
    /// Validate `props` and build the block.
    ///
    /// * `tzen` — the TZEN option bit (default false): see the module docs.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or malformed property.
    pub fn new(props: &Props) -> Result<Tamp> {
        let mut r = props.reader();
        let tzen = r.or("tzen", false)?;
        r.finish()?;
        Ok(Tamp::build(tzen))
    }

    /// Build one directly.
    #[must_use]
    pub fn build(tzen: bool) -> Tamp {
        let shared = Arc::new(Shared {
            tzen,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            dbp_wired: AtomicBool::new(false),
            dbp: AtomicBool::new(false),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            irq_level: AtomicBool::new(false),
            secrets: Arc::new(DeviceSecrets::new()),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "tamp",
            REGISTER_BYTES,
            Arc::clone(&shared) as Arc<dyn MemOps>,
        ));
        Tamp {
            shared,
            region,
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// Backup register `x`, as stored.
    #[must_use]
    pub fn backup(&self, x: usize) -> u32 {
        self.shared.state.lock().bkp[x]
    }

    /// `TAMP_SR`.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.state.lock().sr
    }

    /// Whether `irq` is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.shared.irq_level.load(Ordering::Relaxed)
    }

    /// Drive `TAMP_IN{x + 1}` to `high`, as a wire on `in{x + 1}` would.
    pub fn set_input(&self, x: usize, high: bool) {
        if x < INPUTS {
            self.shared.input(x, high);
        }
    }

    /// The cell an `st.saes` reads the boot hardware key through.
    #[must_use]
    pub fn secrets(&self) -> &Arc<DeviceSecrets> {
        &self.shared.secrets
    }
}

/// `in1`..`in8` to an input index.
fn tamper_index(port: &str) -> Option<usize> {
    let n: usize = port.strip_prefix(pin::IN_PREFIX)?.parse().ok()?;
    (1..=INPUTS).contains(&n).then(|| n - 1)
}

impl Device for Tamp {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `map` places the region and `wire` the pins.
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // Every register is in the backup domain: a system reset — Warm, a
        // bus reset, a wake from Standby — leaves all of them; power-on is
        // the backup-domain reset.
        if kind == ResetKind::Cold {
            self.shared.backup_reset();
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock().clone();
        for word in [
            state.cr1,
            state.cr2,
            state.cr3,
            state.fltcr,
            state.atcr1,
            state.atcr2,
            state.seccfgr,
            state.privcfgr,
            state.ier,
            state.sr,
            state.count1,
            state.ercfgr,
        ] {
            w.write_u32(word)?;
        }
        for word in state.bkp {
            w.write_u32(word)?;
        }
        // The sampled input levels: what the next edge is measured from, so
        // a restored block sees no edge when its drivers re-announce.
        let mut levels = 0u8;
        for (x, &high) in state.inputs.iter().enumerate() {
            levels |= u8::from(high) << x;
        }
        w.write_u8(levels)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::reset();
        state.cr1 = r.read_u32()? & FLAGS;
        state.cr2 = r.read_u32()? & CR2_MASK;
        state.cr3 = r.read_u32()? & CR3_MASK;
        state.fltcr = r.read_u32()? & FLTCR_MASK;
        state.atcr1 = r.read_u32()? & ATCR1_MASK;
        state.atcr2 = r.read_u32()? & ATCR2_MASK;
        state.seccfgr = r.read_u32()?;
        state.privcfgr = r.read_u32()?;
        state.ier = r.read_u32()? & FLAGS;
        state.sr = r.read_u32()? & FLAGS;
        state.count1 = r.read_u32()?;
        state.ercfgr = r.read_u32()? & 1;
        for word in &mut state.bkp {
            *word = r.read_u32()?;
        }
        let levels = r.read_u8()?;
        for (x, high) in state.inputs.iter_mut().enumerate() {
            *high = levels & (1 << x) != 0;
        }
        if state.seccfgr & !0xc0ff_80ff != 0 || state.privcfgr & !0xe000_8000 != 0 {
            return Err(Error::State(format!(
                "st.tamp: SECCFGR {:#x} / PRIVCFGR {:#x} with bits no write sets",
                state.seccfgr, state.privcfgr
            )));
        }
        *self.shared.state.lock() = state;
        self.shared.settle(After::default());
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = gate::sink(&self.shared, port, sources) {
            return Some(pin);
        }
        let which = match port {
            pin::BDRST => Input::Bdrst,
            pin::DBP => {
                self.shared.dbp_wired.store(true, Ordering::Relaxed);
                Input::Dbp
            }
            other => Input::Tamper(tamper_index(other)?),
        };
        let p = Arc::new(InputPin {
            shared: Arc::clone(&self.shared),
            which,
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&p));
        Some(SinkPin { sink: p, line: 0 })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != pin::IRQ {
            return Err(Error::Config {
                at: String::from(port),
                message: format!("st.tamp drives one pin, `{}`", pin::IRQ),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.settle(After::default());
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.settle(After::default());
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == TAMP_SECRETS).then(|| Export::Opaque(Arc::clone(&self.shared.secrets) as _))
    }
}

impl Instance for Tamp {}

/// The `st.tamp` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 tamper and backup registers: thirty-two backup words with their \
              TrustZone zones, eight tamper inputs (edge or level, confirmed or potential), \
              BKERASE/BKBLOCK, the monotonic counter and the boot hardware key for SAES",
    properties: &[PropertySpec {
        name: "tzen",
        kind: ValueKind::Bool,
        required: false,
        summary: "the TZEN option bit: Secure-only registers and backup zones exist \
                  (default false)",
    }],
    construct: |props| Ok(Box::new(Tamp::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Tamp::new(props)?)))
}

/// What the validator should know about `st.tamp`.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("tzen", ValueKind::Bool))
        .region("")
        .region("regs")
        .port(pin::IRQ, PortDir::Out)
        .port(pin::BDRST, PortDir::In)
        .port(pin::DBP, PortDir::In);
    for n in 1..=INPUTS {
        schema = schema.port(format!("{}{n}", pin::IN_PREFIX), PortDir::In);
    }
    // `RCC_APB3ENR.RTCAPBEN`; there is no reset bit beside it.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
