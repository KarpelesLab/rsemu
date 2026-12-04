//! The security and privilege a TrustZone-unaware bus master's accesses carry.
//!
//! An STM32U5 bus master that is not TrustZone-aware has no secure state of
//! its own: the TZSC decides it (RM0456 Rev 7 §5, the GTZC chapter, and the
//! securable peripherals of Table 4). The DMA2D — like the OTG, the SDMMCs
//! and the other securable masters — drives its transactions Secure when its
//! bit in `GTZC1_TZSC_SECCFGRx` is set and Non-secure otherwise, and
//! privileged when its bit in `GTZC1_TZSC_PRIVCFGRx` is set (`DMA2DSEC` and
//! `DMA2DPRIV`, bit 5 of `SECCFGR3`/`PRIVCFGR3` in CMSIS
//! `stm32u585xx.h`'s `GTZC_CFGR3_DMA2D_Pos`). Those are the same bits that
//! gate its registers as a slave; out of reset both are clear, so the master
//! is Non-secure and unprivileged, and every SRAM block — Secure and
//! privileged out of reset on a `TZEN = 1` part — refuses it until the Secure
//! image opens one or makes the master Secure.
//!
//! [`MasterAttrs`] is the cell between the two devices. The master publishes
//! one as [`TZSC_MASTER`] and stamps every access it makes with it
//! ([`MasterAttrs::apply`]); `st.gtzc` takes it at bind time from whichever
//! object its port link names and writes it whenever `SECCFGRx`/`PRIVCFGRx`
//! move, on reset and on load. A master that no GTZC links — every board with
//! `TZEN = 0` — keeps the reset value, which is what such a part's masters
//! drive anyway.
//!
//! The cell is **derived** state: it is the TZSC's registers seen from the
//! master's side. Neither device serializes it, and the GTZC republishes it
//! after a load, so the master's snapshot encoding does not move.
//!
//! Always compiled with the STM32 module, because both sides of the contract
//! — a master class and `st.gtzc` — are separately feature-gated.

use crate::core::device::ExportId;
use crate::core::space::MemAttrs;
use crate::core::sync::{AtomicBool, Ordering};

/// The export a TrustZone-unaware master publishes its [`MasterAttrs`] under.
pub const TZSC_MASTER: ExportId = ExportId(0x5300);

/// The security and privilege attribute a TZSC gives one master.
#[derive(Debug, Default)]
pub struct MasterAttrs {
    secure: AtomicBool,
    privileged: AtomicBool,
}

impl MasterAttrs {
    /// Non-secure and unprivileged: the TZSC's reset value (RM0456 §5.4.6).
    #[must_use]
    pub const fn new() -> MasterAttrs {
        MasterAttrs {
            secure: AtomicBool::new(false),
            privileged: AtomicBool::new(false),
        }
    }

    /// What the TZSC now says.
    pub fn set(&self, secure: bool, privileged: bool) {
        self.secure.store(secure, Ordering::Relaxed);
        self.privileged.store(privileged, Ordering::Relaxed);
    }

    /// Whether the master's accesses are Secure.
    #[must_use]
    pub fn secure(&self) -> bool {
        self.secure.load(Ordering::Relaxed)
    }

    /// Whether the master's accesses are privileged.
    #[must_use]
    pub fn privileged(&self) -> bool {
        self.privileged.load(Ordering::Relaxed)
    }

    /// `attrs` with this master's security and privilege.
    #[must_use]
    pub fn apply(&self, attrs: MemAttrs) -> MemAttrs {
        attrs
            .with_secure(self.secure())
            .with_privileged(self.privileged())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reset_is_non_secure_and_unprivileged_and_set_carries_through() {
        let m = MasterAttrs::new();
        let a = m.apply(MemAttrs::DEFAULT.with_secure(true).with_privileged(true));
        assert!(!a.secure && !a.privileged);
        m.set(true, false);
        let a = m.apply(MemAttrs::DEFAULT);
        assert!(a.secure && !a.privileged);
    }
}
