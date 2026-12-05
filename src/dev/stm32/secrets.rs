//! The device secrets the STM32U5's TAMP guards, as another block sees them.
//!
//! RM0456 Rev 7 §64.4.8 and Table 644: the first eight backup registers can
//! hold the **boot hardware key** (BHK), which reaches the secure AES
//! coprocessor over a dedicated bus (`tamp_bhk` → `saes_bhk`) rather than
//! through software; and a tamper event — or the `BKERASE`/`BKBLOCK` commands
//! — erases or blocks "the device secrets", SAES among them. Two classes,
//! `st.tamp` and `st.saes`, separately feature-gated, are the two ends of
//! that bus, so the contract between them lives here and is always compiled
//! with the STM32 module, like [`master`](super::master).
//!
//! [`DeviceSecrets`] is the cell. TAMP publishes one as [`TAMP_SECRETS`] and
//! rewrites it whenever a register it is derived from moves — `TAMP_BKP0R` to
//! `BKP7R`, a tamper flag, `BKBLOCK` — and after reset and load; SAES takes it
//! at bind time from the object its `tamp` link names. It is **derived**
//! state: neither device serializes it, and TAMP republishes it after a
//! load.

use crate::core::device::ExportId;
use crate::core::sync::{AtomicBool, AtomicU32, Ordering};

/// The export TAMP publishes its [`DeviceSecrets`] under.
pub const TAMP_SECRETS: ExportId = ExportId(0x5301);

/// The boot hardware key and the state of the secrets' protection.
#[derive(Debug, Default)]
pub struct DeviceSecrets {
    bhk: [AtomicU32; 8],
    blocked: AtomicBool,
    erasures: AtomicU32,
}

impl DeviceSecrets {
    /// No key, nothing blocked, nothing erased: a backup domain out of reset.
    #[must_use]
    pub const fn new() -> DeviceSecrets {
        DeviceSecrets {
            bhk: [const { AtomicU32::new(0) }; 8],
            blocked: AtomicBool::new(false),
            erasures: AtomicU32::new(0),
        }
    }

    /// What `TAMP_BKP0R`..`BKP7R` now hold, and whether the secrets are
    /// blocked (a tamper flag standing, or `BKBLOCK`).
    pub fn publish(&self, bhk: [u32; 8], blocked: bool) {
        for (cell, word) in self.bhk.iter().zip(bhk) {
            cell.store(word, Ordering::Relaxed);
        }
        self.blocked.store(blocked, Ordering::Relaxed);
    }

    /// A confirmed tamper event or `BKERASE`: every device secret is erased.
    pub fn erase(&self) {
        self.erasures.fetch_add(1, Ordering::Relaxed);
    }

    /// The boot hardware key, `BKP0R` first, or `None` while the secrets are
    /// blocked: "the BHK hardware bus to SAES is blocked" (Table 644).
    #[must_use]
    pub fn bhk(&self) -> Option<[u32; 8]> {
        if self.blocked.load(Ordering::Relaxed) {
            return None;
        }
        Some(core::array::from_fn(|i| {
            self.bhk[i].load(Ordering::Relaxed)
        }))
    }

    /// How many erasures there have been since the machine was built. A
    /// holder of a secret compares it with the count it last saw.
    #[must_use]
    pub fn erasures(&self) -> u32 {
        self.erasures.load(Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_blocked_key_is_not_handed_out_and_erasures_count() {
        let s = DeviceSecrets::new();
        assert_eq!(s.bhk(), Some([0; 8]));
        s.publish([1, 2, 3, 4, 5, 6, 7, 8], false);
        assert_eq!(s.bhk(), Some([1, 2, 3, 4, 5, 6, 7, 8]));
        s.publish([1, 2, 3, 4, 5, 6, 7, 8], true);
        assert_eq!(s.bhk(), None);
        assert_eq!(s.erasures(), 0);
        s.erase();
        assert_eq!(s.erasures(), 1);
    }
}
