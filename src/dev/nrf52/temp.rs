//! The nRF52 die temperature sensor (`nrf.temp`; nRF52832 PS v1.4 §32,
//! nRF52840 PS v1.7 §6.29).
//!
//! `TASKS_START` takes a measurement and `EVENTS_DATARDY` says it is in
//! `TEMP`, in quarter degrees Celsius. The die here is at the `celsius`
//! property's temperature (25 by default) and the measurement is ready inside
//! the task: the PS's conversion time (36 µs) is not waited for, since a
//! driver can only wait for the event. The linearisation registers
//! (`A0`–`A5`, `B0`–`B5`, `T0`–`T4`) are storage with the MDK's reset values;
//! they calibrate an analogue front end this model does not have.
//!
//! The SoftDevice and the LFRC calibration logic of the Zephyr and nrfx clock
//! drivers read this block, which is why it is here at all.
//!
//! Sources: the PS sections above; offsets and reset values from
//! `nrf52840.svd` (nrfx v4.7.1, BSD-3-Clause, © Nordic Semiconductor ASA). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "nrf.temp";
const STATE_VERSION: u32 = 1;

const START: u32 = 0x000;
const DATARDY: u32 = 0x100;
const TEMP: u32 = 0x508;
const CAL: u32 = 0x520;
const CAL_WORDS: usize = 21;

/// `A0`…`T4`'s reset values, in address order (`0x520`–`0x570`).
const CAL_RESET: [u32; CAL_WORDS] = [
    0x326, 0x348, 0x3aa, 0x40e, 0x4bd, 0x5a3, 0, 0, // A0-A5, two holes
    0x3fef, 0x3fbe, 0x3fbe, 0x12, 0x124, 0x27c, 0, 0, // B0-B5, two holes
    0xe2, 0, 0x19, 0x3c, 0x50, // T0-T4
];

/// An nRF52 TEMP.
#[derive(Debug)]
pub struct Temp {
    celsius: i32,
    state: Mutex<(u32, [u32; CAL_WORDS])>,
}

impl Peripheral for Temp {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        if offset == START {
            self.state.lock().0 = (self.celsius * 4) as u32;
            ctx.fire(DATARDY);
        }
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            TEMP => s.0,
            o if (CAL..CAL + 4 * CAL_WORDS as u32).contains(&o) => s.1[((o - CAL) / 4) as usize],
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        if (CAL..CAL + 4 * CAL_WORDS as u32).contains(&offset) {
            self.state.lock().1[((offset - CAL) / 4) as usize] = value & 0x3fff;
        }
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = (0, CAL_RESET);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(s.0)?;
        for v in s.1 {
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = (r.read_u32()?, CAL_RESET);
        for v in &mut s.1 {
            *v = r.read_u32()? & 0x3fff;
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `nrf.temp` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 TEMP: a die temperature measurement in quarter degrees, ready inside its task",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "celsius",
            kind: ValueKind::Int,
            required: false,
            summary: "the die temperature, whole degrees Celsius (default 25)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Temp>> {
    periph::build(props, |r, _| {
        let celsius = r.or_range("celsius", 25i64, -40..=125)? as i32;
        Ok(Temp {
            celsius,
            state: Mutex::with_rank(LockRank::DEVICE, (0, CAL_RESET)),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME).prop(PropSchema::new("celsius", ValueKind::Int)));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_measurement_reads_quarter_degrees() {
        let t = build(&Props::new().with("celsius", -3i64)).unwrap();
        assert_eq!(t.peek(CAL), 0x326);
        t.poke(START, 1);
        assert_eq!(t.peek(DATARDY), 1);
        assert_eq!(t.peek(TEMP) as i32, -12);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&t, &b);
    }
}
