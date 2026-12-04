//! The nRF52 event generator unit, which is also the software interrupt
//! (`nrf.egu`; nRF52832 PS v1.4 §43, nRF52840 PS v1.7 §6.6).
//!
//! Sixteen tasks that each do nothing but generate the event beside them:
//! `TASKS_TRIGGER[n]` at `0x000 + 4n` generates `EVENTS_TRIGGERED[n]` at
//! `0x100 + 4n`, which raises the instance's interrupt through `INTEN` (at
//! `0x300`, with `INTENSET`/`INTENCLR`) and reaches the PPI like any other
//! event. Firmware uses it as a software interrupt (the `SWIn_EGUn` vectors)
//! and as a way to start PPI chains by hand.
//!
//! Sources: the PS sections above; offsets from `nrf52840.svd` (nrfx v4.7.1,
//! BSD-3-Clause, © Nordic Semiconductor ASA). No emulator source of any
//! licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, EVENTS, Peripheral};

const CLASS_NAME: &str = "nrf.egu";
const STATE_VERSION: u32 = 1;

/// Trigger channels.
pub const CHANNELS: u32 = 16;

/// An nRF52 EGU. It has no state beyond its event flags.
#[derive(Debug)]
pub struct Egu;

impl Peripheral for Egu {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        if offset < 4 * CHANNELS {
            ctx.fire(EVENTS + offset);
        }
    }

    fn read(&self, _offset: u32, _debug: bool) -> u32 {
        0
    }

    fn write(&self, _ctx: &mut Ctx<'_>, _offset: u32, _value: u32) {}

    fn reset(&self, _kind: ResetKind) {}

    fn save(&self, _w: &mut ChunkWriter<'_>) -> Result<()> {
        Ok(())
    }

    fn load(&self, _r: &mut ChunkReader<'_>) -> Result<()> {
        Ok(())
    }
}

/// The `nrf.egu` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 EGU/SWI: sixteen trigger tasks, each generating its own event and interrupt",
    properties: &[COMMON_PROPERTIES[0], COMMON_PROPERTIES[1]],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Egu>> {
    periph::build(props, |_, _| Ok(Egu))
}

glue!(build, periph::schema(CLASS_NAME));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_trigger_raises_its_event_and_interrupt() {
        let e = build(&Props::new()).unwrap();
        e.poke(0x300, 1 << 5);
        e.poke(0x14, 1);
        assert_eq!(e.peek(0x114), 1);
        assert!(e.shared().common().irq());
        e.poke(0x114, 0);
        assert!(!e.shared().common().irq());
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&e, &b);
    }
}
