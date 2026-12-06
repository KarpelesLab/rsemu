//! `variant = "u5"`: the STM32U5's register map (RM0456 Rev 7 §63.6) over
//! the calendar, divider chain and alarms the parent module models.
//!
//! The block keeps the L4's counters and changes where software meets them:
//! the flags left `ISR` for `SR`, with `SCR` to clear them and `MISR`/`SMISR`
//! to say which interrupt line each is on; `ICSR` keeps the initialisation
//! and status bits plus `BIN`/`BCDU`; `PRIVCFGR` and `SECCFGR` split the
//! block into functions with their own privilege and security; and the
//! backup registers and tamper detection are TAMP's (`st.tamp`). Internally
//! every flag stays at its L4 `ISR` position and is translated at the
//! register, so the counting code is one code path for both variants.

use super::{
    CR_ADD1H, CR_ALRAE, CR_ALRAIE, CR_ALRBE, CR_ALRBIE, CR_FMT, CR_REFCKON, CR_SUB1H, CR_TSE,
    CR_TSEDGE, CR_TSIE, CR_WUCKSEL, CR_WUTE, CR_WUTIE, ISR_ALRAF, ISR_ALRBF, ISR_INIT, ISR_INITF,
    ISR_ITSF, ISR_RSF, ISR_SSRUF, ISR_TSF, ISR_TSOVF, ISR_WUTF, Outputs, Registers, State,
    WPR_KEY1, WPR_KEY2,
};
use crate::core::space::MemAttrs;

/// How many bytes of registers `variant = "u5"` decodes: the whole 1 KiB
/// slot of RM0456 §2.3; `ALRBBINR` at `+0x74` is the last register.
pub const REGISTER_BYTES_U5: u64 = 0x400;

// --- offsets (RM0456 Table 642; CMSIS `RTC_TypeDef`) ------------------------

/// Time register.
pub(super) const TR: u64 = 0x00;
/// Date register.
pub(super) const DR: u64 = 0x04;
/// Sub-second register.
pub(super) const SSR: u64 = 0x08;
/// Initialisation control and status register.
pub(super) const ICSR: u64 = 0x0c;
/// Prescaler register.
pub(super) const PRER: u64 = 0x10;
/// Wakeup timer register.
pub(super) const WUTR: u64 = 0x14;
/// Control register.
pub(super) const CR: u64 = 0x18;
/// Privilege configuration register.
pub(super) const PRIVCFGR: u64 = 0x1c;
/// Secure configuration register.
pub(super) const SECCFGR: u64 = 0x20;
/// Write-protection register.
pub(super) const WPR: u64 = 0x24;
/// Calibration register.
pub(super) const CALR: u64 = 0x28;
/// Shift control register.
pub(super) const SHIFTR: u64 = 0x2c;
/// Timestamp time register.
pub(super) const TSTR: u64 = 0x30;
/// Timestamp date register.
pub(super) const TSDR: u64 = 0x34;
/// Timestamp sub-second register.
pub(super) const TSSSR: u64 = 0x38;
/// Alarm A register.
pub(super) const ALRMAR: u64 = 0x40;
/// Alarm A sub-second register.
pub(super) const ALRMASSR: u64 = 0x44;
/// Alarm B register.
pub(super) const ALRMBR: u64 = 0x48;
/// Alarm B sub-second register.
pub(super) const ALRMBSSR: u64 = 0x4c;
/// Alarm A binary mode register.
pub(super) const ALRABINR: u64 = 0x70;
/// Alarm B binary mode register.
pub(super) const ALRBBINR: u64 = 0x74;
/// Status register.
pub(super) const SR: u64 = 0x50;
/// Non-secure masked interrupt status register.
pub(super) const MISR: u64 = 0x54;
/// Secure masked interrupt status register.
pub(super) const SMISR: u64 = 0x58;
/// Status clear register.
pub(super) const SCR: u64 = 0x5c;

// --- bits -------------------------------------------------------------------

/// `ICSR.BIN[1:0]` and `ICSR.BCDU[2:0]`.
pub(super) const ICSR_MODE: u32 = 0x1f00;
/// `ICSR` bits 0-7 and 16 the parent's `isr_read` computes, less the two
/// alarm write flags bits 1:0 the U5's field table reserves.
const ICSR_STATUS: u32 = 0x0001_00fc;
/// `CR.SSRUIE`: the binary counter's underflow interrupt enable.
pub(super) const CR_SSRUIE: u32 = 1 << 7;
/// `CR.ITSE`: timestamp on an internal event.
const CR_ITSE: u32 = 1 << 24;
/// `CR.TAMPTS`: timestamp on a tamper event.
const CR_TAMPTS: u32 = 1 << 25;
/// `CR.ALRAFCLR`: alarm A's flag clears itself.
pub(super) const CR_ALRAFCLR: u32 = 1 << 27;
/// `CR.ALRBFCLR`: alarm B's flag clears itself.
pub(super) const CR_ALRBFCLR: u32 = 1 << 28;
/// Everything `CR` keeps: all of it but the `ADD1H`/`SUB1H` actions.
const CR_KEEP: u32 = !(CR_ADD1H | CR_SUB1H);
/// `ALRMxSSR.SSCLR`.
pub(super) const ALRMSSR_SSCLR: u32 = 1 << 31;
/// What `ALRMxSSR` keeps itself; its `SS[14:0]` is `ALRxBINR`'s.
const ALRMSSR_CTRL: u32 = ALRMSSR_SSCLR | (0x3f << 24);
/// `CALR`: `CALP`, `CALW8`, `CALW16`, `LPCAL`, `CALM[8:0]`.
const CALR_MASK: u32 = 0x0000_f1ff;
/// `SECCFGR.SEC` / `PRIVCFGR.PRIV`: the whole block.
const GLOBAL: u32 = 1 << 15;
/// The bits `SECCFGR` and `PRIVCFGR` have: the global one, `INIT` 14, `CAL`
/// 13, `TS` 3, `WUT` 2, `ALRB` 1, `ALRA` 0.
const CFGR_MASK: u32 = 0xe00f;

// `SR`/`MISR`/`SMISR`/`SCR` bits.
const SR_ALRAF: u32 = 1 << 0;
const SR_ALRBF: u32 = 1 << 1;
const SR_WUTF: u32 = 1 << 2;
const SR_TSF: u32 = 1 << 3;
const SR_TSOVF: u32 = 1 << 4;
const SR_ITSF: u32 = 1 << 5;
const SR_SSRUF: u32 = 1 << 6;

/// `SR` bit and the parent's internal `ISR` bit it is.
const FLAGS: [(u32, u32); 7] = [
    (SR_ALRAF, ISR_ALRAF),
    (SR_ALRBF, ISR_ALRBF),
    (SR_WUTF, ISR_WUTF),
    (SR_TSF, ISR_TSF),
    (SR_TSOVF, ISR_TSOVF),
    (SR_ITSF, ISR_ITSF),
    (SR_SSRUF, ISR_SSRUF),
];

/// One of the functions `SECCFGR`/`PRIVCFGR` protect separately (§63.3.4,
/// §63.3.5): its bit in both registers, the `CR` bits and `SR` flags it
/// owns, and whether its registers are read-protected too (the alarms, the
/// wakeup timer and the timestamp) or only write-protected (`INIT`, `CAL`).
#[derive(Debug, Clone, Copy)]
struct Function {
    bit: u32,
    cr: u32,
    sr: u32,
    read_protected: bool,
}

const ALRA: Function = Function {
    bit: 1 << 0,
    cr: CR_ALRAE | CR_ALRAFCLR | CR_ALRAIE | CR_SSRUIE,
    sr: SR_ALRAF | SR_SSRUF,
    read_protected: true,
};
const ALRB: Function = Function {
    bit: 1 << 1,
    cr: CR_ALRBE | CR_ALRBFCLR | CR_ALRBIE,
    sr: SR_ALRBF,
    read_protected: true,
};
const WUT: Function = Function {
    bit: 1 << 2,
    cr: CR_WUTE | CR_WUTIE | CR_WUCKSEL,
    sr: SR_WUTF,
    read_protected: true,
};
const TS: Function = Function {
    bit: 1 << 3,
    cr: CR_TAMPTS | CR_ITSE | CR_TSE | CR_TSIE | CR_TSEDGE,
    sr: SR_TSF | SR_TSOVF | SR_ITSF,
    read_protected: true,
};
const CAL: Function = Function {
    bit: 1 << 13,
    cr: CR_ADD1H | CR_SUB1H | CR_REFCKON,
    sr: 0,
    read_protected: false,
};
const INIT: Function = Function {
    bit: 1 << 14,
    cr: CR_FMT,
    sr: 0,
    read_protected: false,
};
const FUNCTIONS: [Function; 6] = [ALRA, ALRB, WUT, TS, CAL, INIT];

/// Who is asking: the access's security (as this block takes it) and
/// privilege.
#[derive(Debug, Clone, Copy)]
pub(super) struct Who {
    secure: bool,
    privileged: bool,
    debug: bool,
}

impl State {
    /// Whether `who` may write what `bit` (a function's, or zero for the
    /// block-wide `SEC`/`PRIV` alone) protects.
    fn allowed(&self, who: Who, bit: u32) -> bool {
        (self.seccfgr & (GLOBAL | bit) == 0 || who.secure)
            && (self.privcfgr & (GLOBAL | bit) == 0 || who.privileged)
    }

    /// Whether `who` may read a register outside every function, which is
    /// what `SEC`/`PRIV` alone protect.
    fn global_read(&self, who: Who) -> bool {
        self.allowed(who, 0)
    }

    /// Whether `who` may read `f`'s registers and flags.
    fn readable(&self, who: Who, f: Function) -> bool {
        if f.read_protected {
            self.allowed(who, f.bit)
        } else {
            self.global_read(who)
        }
    }

    /// The `SR` flags `who` may see.
    fn visible_flags(&self, who: Who) -> u32 {
        FUNCTIONS
            .iter()
            .filter(|f| self.readable(who, **f))
            .fold(0, |m, f| m | f.sr)
    }

    /// The `CR` bits `who` may see: everything, less the read-protected
    /// functions' bits it may not.
    fn visible_cr(&self, who: Who) -> u32 {
        FUNCTIONS
            .iter()
            .filter(|f| !self.readable(who, **f))
            .fold(self.cr, |cr, f| cr & !f.cr)
    }

    /// `SR`, from the internal `ISR` bits.
    pub(super) fn sr(&self) -> u32 {
        FLAGS
            .iter()
            .filter(|(_, isr)| self.isr & isr != 0)
            .fold(0, |sr, (bit, _)| sr | bit)
    }

    /// The `SR` flags whose interrupt is enabled.
    fn enabled_flags(&self) -> u32 {
        let mut ie = 0;
        for (cr, flags) in [
            (CR_ALRAIE, SR_ALRAF),
            (CR_SSRUIE, SR_SSRUF),
            (CR_ALRBIE, SR_ALRBF),
            (CR_WUTIE, SR_WUTF),
            (CR_TSIE, SR_TSF | SR_TSOVF | SR_ITSF),
        ] {
            if self.cr & cr != 0 {
                ie |= flags;
            }
        }
        ie
    }

    /// The `SR` flags of the functions made Secure, by `SEC` or their own bit.
    fn secure_flags(&self) -> u32 {
        FUNCTIONS
            .iter()
            .filter(|f| self.seccfgr & (GLOBAL | f.bit) != 0)
            .fold(0, |m, f| m | f.sr)
    }

    /// `MISR`: the Non-secure functions' enabled flags, `RTC_IRQn`.
    pub(super) fn misr(&self) -> u32 {
        self.sr() & self.enabled_flags() & !self.secure_flags()
    }

    /// `SMISR`: the Secure functions' enabled flags, `RTC_S_IRQn`.
    pub(super) fn smisr(&self) -> u32 {
        self.sr() & self.enabled_flags() & self.secure_flags()
    }

    /// `ICSR` as the guest reads it.
    fn icsr(&self) -> u32 {
        (self.isr_read() & ICSR_STATUS) | self.icsr_mode
    }
}

impl Registers {
    /// The access as this block takes it. With TZEN clear every access is
    /// Secure, as `st.tamp` has it; a debugger is both.
    pub(super) fn who(&self, attrs: MemAttrs) -> Who {
        Who {
            secure: attrs.secure || attrs.debug || !self.tzen,
            privileged: attrs.privileged || attrs.debug,
            debug: attrs.debug,
        }
    }

    /// Read one U5 register. A refused read is zero (§63.3.4: "When read
    /// protected they are read as 0").
    pub(super) fn read_u5(&self, offset: u64, who: Who) -> u32 {
        let mut state = self.state.lock();
        let ampm = state.cr & CR_FMT != 0;
        let shadowed = !state.bypshad();
        let gated = |ok: bool, v: u32| if ok { v } else { 0 };
        match offset {
            // `TR`, `DR`, `SSR`, `PRER`, `CALR`, `SECCFGR` and `PRIVCFGR` are
            // readable by anyone, whatever the configuration.
            TR => {
                if shadowed && !who.debug {
                    state.readout_lock = true;
                }
                (if shadowed { state.shadow } else { state.live }).to_tr(ampm)
            }
            DR => {
                let value = (if shadowed { state.shadow } else { state.live }).to_dr();
                if shadowed && !who.debug && state.readout_lock {
                    state.readout_lock = false;
                    state.arm_shadow();
                }
                value
            }
            SSR => {
                if shadowed && !who.debug {
                    state.readout_lock = true;
                }
                let ss = if shadowed { state.shadow_ss } else { state.ss };
                state.ssr_of(ss)
            }
            PRER => state.prer,
            CALR => state.calr,
            SECCFGR => state.seccfgr,
            PRIVCFGR => state.privcfgr,
            ICSR => gated(state.global_read(who), state.icsr()),
            WUTR => gated(state.readable(who, WUT), state.wutr),
            CR => gated(state.global_read(who), state.visible_cr(who)),
            TSTR => gated(state.readable(who, TS), state.tstr),
            TSDR => gated(state.readable(who, TS), state.tsdr),
            TSSSR => gated(state.readable(who, TS), state.tsssr),
            ALRMAR => gated(state.readable(who, ALRA), state.alrmar),
            ALRMASSR => gated(
                state.readable(who, ALRA),
                state.alrmassr | (state.alrabin & 0x7fff),
            ),
            ALRABINR => gated(state.readable(who, ALRA), state.alrabin),
            ALRMBR => gated(state.readable(who, ALRB), state.alrmbr),
            ALRMBSSR => gated(
                state.readable(who, ALRB),
                state.alrmbssr | (state.alrbbin & 0x7fff),
            ),
            ALRBBINR => gated(state.readable(who, ALRB), state.alrbbin),
            SR => gated(
                state.global_read(who),
                state.sr() & state.visible_flags(who),
            ),
            MISR => state.misr() & state.visible_flags(who),
            SMISR => gated(who.secure, state.smisr() & state.visible_flags(who)),
            // `WPR` and `SHIFTR` are write-only, `SCR` is clear-only, and the
            // rest of the slot is reserved.
            _ => 0,
        }
    }

    /// Write one U5 register, returning the levels the outputs should now be
    /// at. A refused write is dropped (§63.3.4: "When write protected, the
    /// bits are not written").
    pub(super) fn write_u5(&self, offset: u64, value: u32, who: Who) -> Outputs {
        let mut state = self.state.lock();
        // The key register opens what RM0456 §63.3.11 lists: the
        // initialisation registers (`TR`, `DR`, `PRER`, `ICSR`'s `INIT`,
        // `BIN` and `BCDU`, `CR.FMT`) and the calibration ones (`CALR`,
        // `SHIFTR`, `CR`'s `ADD1H`, `SUB1H` and `REFCKON`). Alarms, the
        // wakeup timer and the rest of `CR` need no key on a U5.
        let unlocked = !state.locked;
        match offset {
            WPR => {
                // "Those two write accesses must be performed with the
                // privilege and security mode defined by PRIV, INITPRIV, SEC,
                // INITSEC" (or the CAL ones); any other is ignored.
                if state.allowed(who, INIT.bit) || state.allowed(who, CAL.bit) {
                    let key = value & 0xff;
                    state.locked = !(key == WPR_KEY2 && state.wpr_stage == 1);
                    state.wpr_stage = u8::from(key == WPR_KEY1);
                }
            }
            ICSR => {
                if state.allowed(who, 0) {
                    state.write_rsf(value);
                }
                if unlocked && state.allowed(who, INIT.bit) {
                    // `BIN` and `BCDU` are programmed in initialisation mode
                    // (§63.3.11, step 3).
                    if state.initf() {
                        state.icsr_mode = value & ICSR_MODE;
                    }
                    state.request_init(value & ISR_INIT != 0);
                }
            }
            TR | DR | PRER if unlocked && state.initf() && state.allowed(who, INIT.bit) => {
                let ampm = state.cr & CR_FMT != 0;
                match offset {
                    TR => state.live.set_tr(value, ampm),
                    DR => state.live.set_dr(value),
                    _ => state.write_prer(value),
                }
                state.refresh_shadow_in_init();
            }
            WUTR if state.cr & CR_WUTE == 0 && state.allowed(who, WUT.bit) => {
                state.wutr = value;
                state.wut = state.wut_reload();
                state.wut_prescale = 0;
            }
            CR => {
                let mut open = 0;
                if state.allowed(who, 0) {
                    open = FUNCTIONS.iter().fold(CR_KEEP, |m, f| m & !f.cr);
                }
                for f in FUNCTIONS {
                    if state.allowed(who, f.bit) {
                        open |= f.cr;
                    }
                }
                // `FMT` and `REFCKON` "can be written in initialization mode
                // only", and both, with the hour actions, behind the key.
                if !unlocked {
                    open &= !(CR_FMT | CR_REFCKON | CR_ADD1H | CR_SUB1H);
                } else if !state.initf() {
                    open &= !(CR_FMT | CR_REFCKON);
                }
                let next = (state.cr & !open) | (value & open & CR_KEEP);
                state.write_cr(next, value & open & (CR_ADD1H | CR_SUB1H));
            }
            PRIVCFGR if who.privileged => {
                // Each bit is Secure-only while its function is Secure.
                let mut open = 0;
                for bit in (0..16).map(|b| 1u32 << b).filter(|b| CFGR_MASK & b != 0) {
                    let f = if bit == GLOBAL { 0 } else { bit };
                    if state.seccfgr & (GLOBAL | f) == 0 || who.secure {
                        open |= bit;
                    }
                }
                state.privcfgr = (state.privcfgr & !open) | (value & open);
            }
            SECCFGR if who.secure => {
                // Each bit is privileged-only while its function is.
                let mut open = 0;
                for bit in (0..16).map(|b| 1u32 << b).filter(|b| CFGR_MASK & b != 0) {
                    let f = if bit == GLOBAL { 0 } else { bit };
                    if state.privcfgr & (GLOBAL | f) == 0 || who.privileged {
                        open |= bit;
                    }
                }
                state.seccfgr = (state.seccfgr & !open) | (value & open);
            }
            CALR if unlocked && state.allowed(who, CAL.bit) => {
                state.write_calr(value & CALR_MASK);
            }
            SHIFTR if unlocked && state.allowed(who, CAL.bit) => state.write_shiftr(value),
            ALRMAR | ALRMASSR | ALRABINR
                if state.cr & CR_ALRAE == 0 && state.allowed(who, ALRA.bit) =>
            {
                match offset {
                    ALRMAR => state.alrmar = value,
                    ALRMASSR => {
                        state.alrmassr = value & ALRMSSR_CTRL;
                        state.alrabin = (state.alrabin & !0x7fff) | (value & 0x7fff);
                    }
                    _ => state.alrabin = value,
                }
                state.alra_matched = false;
            }
            ALRMBR | ALRMBSSR | ALRBBINR
                if state.cr & CR_ALRBE == 0 && state.allowed(who, ALRB.bit) =>
            {
                match offset {
                    ALRMBR => state.alrmbr = value,
                    ALRMBSSR => {
                        state.alrmbssr = value & ALRMSSR_CTRL;
                        state.alrbbin = (state.alrbbin & !0x7fff) | (value & 0x7fff);
                    }
                    _ => state.alrbbin = value,
                }
                state.alrb_matched = false;
            }
            SCR => {
                let mut clear = 0;
                for f in FUNCTIONS {
                    if state.allowed(who, f.bit) {
                        clear |= value & f.sr;
                    }
                }
                for (bit, isr) in FLAGS {
                    if clear & bit != 0 {
                        state.isr &= !isr;
                    }
                }
                if clear & SR_TSF != 0 {
                    // "The content of this register is valid only when TSF
                    // is set to 1 in RTC_SR. It is cleared when TSF bit is
                    // reset" (§63.6.13, and its two siblings).
                    state.tstr = 0;
                    state.tsdr = 0;
                    state.tsssr = 0;
                }
                if clear & SR_ALRAF != 0 {
                    state.alra_clr_due = None;
                }
                if clear & SR_ALRBF != 0 {
                    state.alrb_clr_due = None;
                }
            }
            _ => {}
        }
        state.check_alarms();
        self.publish(&state);
        state.outputs()
    }

    /// A system reset: "not affected except INIT, INITF, and RSF bits which
    /// are cleared to 0" (§63.6.4), and the shadow registers are refilled
    /// before `RSF` returns (§63.3.12).
    pub(super) fn system_reset_u5(&self) {
        let out = {
            let mut state = self.state.lock();
            if state.isr & ISR_INIT != 0 {
                state.request_init(false);
            }
            state.isr &= !(ISR_INIT | ISR_INITF | ISR_RSF);
            state.initf_due = None;
            state.readout_lock = false;
            if !state.bypshad() {
                state.arm_shadow();
            }
            self.publish(&state);
            state.outputs()
        };
        self.drive(out);
    }
}
