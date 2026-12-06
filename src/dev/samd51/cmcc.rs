//! The SAM D5x Cortex-M cache controller (`samd51.cmcc`; DS60001507N §11).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `TYPE`: read-only, `0x12d2` (4 KiB, four ways, 16-byte lines) |
//! | `0x04` | `CFG`: `ICDIS`, `DCDIS`, `CSIZESW` (reset `0x20`) |
//! | `0x08` | `CTRL`: `CEN` |
//! | `0x0c` | `SR`: `CSTS`, which follows `CEN` |
//! | `0x10` | `LCKWAY` |
//! | `0x20`, `0x24` | `MAINT0` (`INVALL`), `MAINT1` (`INDEX`, `WAY`): write-only |
//! | `0x28`…`0x34` | `MCFG`, `MEN`, `MCTRL`, `MSR`: the monitor |
//!
//! The emulated core reads memory directly, so there is no cache to keep
//! coherent: enabling it, invalidating lines or ways and locking ways change
//! nothing a program can measure except the registers, which read back as
//! §11 describes. The hit monitor counts nothing — `MSR` reads zero — and
//! the cache's own RAM at `0x03000000` is not mapped.
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/cmcc.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge};

const CLASS_NAME: &str = "samd51.cmcc";
const STATE_VERSION: u32 = 1;

const TYPE: u32 = 0x12d2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cfg: u32,
    ctrl: u32,
    lckway: u32,
    mcfg: u32,
    men: u32,
}

impl State {
    const RESET: State = State {
        cfg: 0x20,
        ctrl: 0,
        lckway: 0,
        mcfg: 0,
        men: 0,
    };
}

/// A SAM D5x CMCC.
#[derive(Debug)]
pub struct Cmcc {
    state: Mutex<State>,
}

impl Peripheral for Cmcc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, _offset: u32) -> u32 {
        // "Register Access Protection: Not applicable" (§11.5.8).
        u32::MAX
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, _mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            0x00 => TYPE,
            0x04 => s.cfg,
            0x0c => s.ctrl & 1,
            0x10 => s.lckway,
            0x28 => s.mcfg,
            0x2c => s.men,
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        match offset {
            0x04 => s.cfg = merge(s.cfg, value, mask) & 0x76,
            0x08 => s.ctrl = merge(s.ctrl, value, mask) & 1,
            0x10 => s.lckway = merge(s.lckway, value, mask) & 0xf,
            0x28 => s.mcfg = merge(s.mcfg, value, mask) & 3,
            0x2c => s.men = merge(s.men, value, mask) & 1,
            // MAINT0, MAINT1 and MCTRL: invalidations and a counter reset,
            // with nothing behind them to act on.
            _ => {}
        }
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &[]
    }

    fn irq(&self) -> u32 {
        0
    }

    fn steady(&self, _offset: u32) -> bool {
        true
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.cfg, s.ctrl, s.lckway, s.mcfg, s.men] {
            w.write_u32(v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            cfg: r.read_u32()? & 0x76,
            ctrl: r.read_u32()? & 1,
            lckway: r.read_u32()? & 0xf,
            mcfg: r.read_u32()? & 3,
            men: r.read_u32()? & 1,
        };
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.cmcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x CMCC: the cache controller's registers (no cache to keep coherent)",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Cmcc>> {
    periph::build(props, |_, _| {
        Ok(Cmcc {
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &[]));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csts_follows_cen() {
        let c = build(&Props::new()).unwrap();
        assert_eq!(c.peek(0x00), TYPE);
        assert_eq!(c.peek(0x0c), 0);
        c.poke(0x08, 1);
        assert_eq!(c.peek(0x0c), 1);
        c.poke(0x20, 1); // INVALL
        assert_eq!(c.peek(0x20), 0, "write-only");
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x08, 1);
        a.poke(0x10, 3);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x10), 3);
    }
}
