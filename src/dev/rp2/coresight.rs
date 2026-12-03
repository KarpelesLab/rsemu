//! The RP2350's debug and trace hardware as firmware's bus sees it
//! (`rp.coresight`, datasheet §3.5.6 and §3.5.7).
//!
//! Two address ranges, neither of which does anything here, and both of
//! which answer on the part:
//!
//! | Region | RP2350 address | What |
//! | --- | --- | --- |
//! | `trace` | `0x50700000` | the trace FIFO's two registers (Table 96), with the atomic aliases |
//! | `debug` | `0x40140000` | the self-hosted debug window: the CoreSight ROM table, both AHB-APs, the timestamp generator, the ATB funnel, the TPIU, the CTI and the RISC-V APB-AP |
//!
//! # The trace FIFO
//!
//! `CTRL_STATUS.TRACE_CAPTURE_FIFO_FLUSH` is storage, and resets to 1 — the
//! FIFO held flushed. No trace source is modelled, so with it clear the FIFO
//! is simply empty for ever: `TRACE_CAPTURE_FIFO` reads zero, the overflow
//! flag never sets (a write of 1 to it, which is how it is acknowledged,
//! leaves it clear), and `DREQ_CORESIGHT` (53) is never raised — a DMA
//! channel waiting on it waits.
//!
//! # The debug window
//!
//! Every word reads zero and ignores writes, without the aliases (§2.1.3
//! lists the window among the registers with no atomic access). That is not
//! what the part returns — a CoreSight ROM table has entries and component
//! IDs, and the datasheet does not print them — but it is nearer than the
//! bus fault an unmapped address gives: firmware that programs the TPIU for
//! trace output, or walks the window looking for a component, carries on as
//! it would with nothing listening. A debugger running *on* the part and
//! driving the other core through its AHB-AP gets nothing back.
//!
//! Sources: the RP2350 datasheet §2.1.3, §2.2.4, §3.5.6, §3.5.7.3; pico-sdk
//! `hardware/regs/coresight_trace.h` and `addressmap.h` (BSD-3-Clause). No
//! emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, Ordering};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::machine::Instance;
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "rp.coresight";
const STATE_VERSION: u32 = 1;

/// How much of the address space the self-hosted debug window decodes:
/// `CORESIGHT_PERIPH_BASE` to the end of the RISC-V APB-AP's 4 kB.
pub const DEBUG_BYTES: u64 = 0xb000;

const CTRL_STATUS: u64 = 0x0;
const FLUSH: u32 = 1;

#[derive(Debug)]
struct Trace {
    /// `CTRL_STATUS.TRACE_CAPTURE_FIFO_FLUSH`.
    flush: AtomicU32,
}

impl RegBlock for Trace {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(match offset {
            CTRL_STATUS => self.flush.load(Ordering::Relaxed),
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        if offset == CTRL_STATUS {
            let old = self.flush.load(Ordering::Relaxed);
            self.flush.store(op.apply(old, wdata) & FLUSH, Ordering::Relaxed);
        }
        Ok(())
    }
}

/// The self-hosted debug window: zeros.
#[derive(Debug)]
struct Window;

impl MemOps for Window {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The trace FIFO registers and the self-hosted debug window.
#[derive(Debug)]
pub struct Coresight {
    trace: Arc<Trace>,
    trace_region: RegionRef,
    debug_region: RegionRef,
}

impl Coresight {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// was given: this class takes none.
    pub fn new(props: &Props) -> Result<Coresight> {
        props.reader().finish()?;
        Ok(Coresight::default())
    }
}

impl Default for Coresight {
    fn default() -> Coresight {
        let trace = Arc::new(Trace {
            flush: AtomicU32::new(FLUSH),
        });
        Coresight {
            trace_region: Arc::new(Region::io(
                "coresight-trace",
                BLOCK_BYTES,
                Arc::new(Aliased(Arc::clone(&trace))),
            )),
            debug_region: Arc::new(Region::io("coresight-debug", DEBUG_BYTES, Arc::new(Window))),
            trace,
        }
    }
}

impl Device for Coresight {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.trace.flush.store(FLUSH, Ordering::Relaxed);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u32(self.trace.flush.load(Ordering::Relaxed))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.trace.flush.store(r.read_u32()? & FLUSH, Ordering::Relaxed);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "trace" => Some(Arc::clone(&self.trace_region)),
            "debug" => Some(Arc::clone(&self.debug_region)),
            _ => None,
        }
    }
}

impl Instance for Coresight {}

/// The `rp.coresight` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "the RP2350 trace FIFO registers and the self-hosted debug window, with nothing behind them",
    properties: &[],
    construct: |props| Ok(Box::new(Coresight::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Coresight::new(props)?)))
}

/// What the validator should know about `rp.coresight`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("trace")
            .region("debug"),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn word(ops: &dyn MemOps, offset: u64) -> u32 {
        let mut w = [0xaau8; 4];
        ops.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    #[test]
    fn the_fifo_is_held_flushed_at_reset_and_never_overflows() {
        let dev = Coresight::default();
        let ops = Aliased(Arc::clone(&dev.trace));
        assert_eq!(word(&ops, CTRL_STATUS), 1);
        // Start capturing: the CLR alias on FLUSH.
        ops.write(0x3000, &1u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&ops, CTRL_STATUS), 0);
        assert_eq!(word(&ops, 4), 0, "nothing is ever captured");
        // Acknowledging an overflow that never happened leaves it clear.
        ops.write(0, &3u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&ops, CTRL_STATUS), 1);
        dev.reset(ResetKind::Cold);
        assert_eq!(word(&ops, CTRL_STATUS), 1);
    }

    #[test]
    fn the_debug_window_reads_zero_and_ignores_writes() {
        let window = Window;
        for offset in [0u64, 0x2000, 0x8004, DEBUG_BYTES - 4] {
            window.write(offset, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
            assert_eq!(word(&window, offset), 0);
        }
    }

    #[test]
    fn a_snapshot_round_trips() {
        let saved = Coresight::default();
        saved.trace.flush.store(0, Ordering::Relaxed);
        let restored = Coresight::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(restored.trace.flush.load(Ordering::Relaxed), 0);
    }
}
