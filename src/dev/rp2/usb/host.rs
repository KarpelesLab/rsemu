//! Host mode of the RP2350 USB controller — **not built yet**.
//!
//! `MAIN_CTRL.HOST_NDEVICE` selects it, and with it set the device side goes
//! off the bus; every host-mode register is storage and nothing reaches the
//! bus. This module is the seam the engine goes behind: the register file in
//! [`super`] calls it at each point host mode will need.

use crate::core::error::Result;
use crate::core::state::{ChunkReader, ChunkWriter};

use super::{NO_EVENT, Registers, State};

/// What host mode keeps between register accesses: nothing yet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct HostState;

impl HostState {
    pub(super) fn idle() -> HostState {
        HostState
    }

    /// The tick of the engine's next event, or [`NO_EVENT`].
    pub(super) fn next_event(&self) -> u64 {
        NO_EVENT
    }

    /// `clk_usb` stood still for `ticks`.
    pub(super) fn slide(&mut self, ticks: u64) {
        let _ = ticks;
    }

    /// Whether there is something to do on the bus now.
    pub(super) fn work_due(&self) -> bool {
        false
    }

    /// Whether a write to the control words could be what it is waiting for.
    pub(super) fn waiting(&self) -> bool {
        false
    }

    /// The `SIE_STATUS` bits host mode computes: `SPEED`, `LINE_STATE`.
    pub(super) fn status_bits(&self) -> u32 {
        0
    }

    /// `NAK_POLL`'s read-only retry count.
    pub(super) fn retry_bits(&self) -> u32 {
        0
    }

    /// A write to `SOF_WR`.
    pub(super) fn set_frame(&mut self, frame: u32) {
        let _ = frame;
    }

    pub(super) fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let _ = w;
        Ok(())
    }

    pub(super) fn load(r: &mut ChunkReader<'_>) -> Result<HostState> {
        let _ = r;
        Ok(HostState)
    }
}

/// An event of the engine's came due at `at`.
pub(super) fn event(state: &mut State, at: u64) {
    let _ = (state, at);
}

/// The strobes of a `SIE_CTRL` write at `now`; whether [`run`] has work.
pub(super) fn strobe(state: &mut State, strobes: u32, now: u64) -> bool {
    let _ = (state, strobes, now);
    false
}

/// The mode, the power or the socket may have changed. No lock held.
pub(super) fn settle(regs: &Registers, live: bool, now: Option<u64>) {
    let _ = (regs, live, now);
}

/// The control words were written while the engine waited. No lock held.
pub(super) fn poke(regs: &Registers, now: Option<u64>) {
    let _ = (regs, now);
}

/// Do what is due on the bus. No lock held.
pub(super) fn run(regs: &Registers) {
    let _ = regs;
}

/// A snapshot was restored: put the bus where the host had it.
pub(super) fn after_load(regs: &Registers) {
    let _ = regs;
}
