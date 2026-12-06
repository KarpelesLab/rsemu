//! The K210's I2C0–I2C2 (`0x5028_0000`, `0x5029_0000`, `0x502A_0000`; PLIC
//! sources 8–10): Synopsys `DW_apb_i2c`.
//!
//! The same IP as the RP2350's I2C, so this class is the shared controller
//! (`dev::dw_apb_i2c`) in the K210's configuration, on a named
//! [`crate::bus::i2c`] bus — no atomic-alias interposer, no pins (the
//! FPIOA's routing of SCL and SDA is not modelled: the controller is always
//! connected to its bus), no reset line. How the controller behaves —
//! the command FIFO, timed transactions, transmit aborts, the interrupt and
//! DMA requests — is documented on `rp.i2c`.
//!
//! # The K210's configuration (SDK `i2c.h`)
//!
//! * **Eight-entry FIFOs** (`IC_RX_TL`, `IC_TX_TL`, `IC_TXFLR` and
//!   `IC_RXFLR` are three bits wide; the SDK's `i2c_send_data` fills
//!   `8 - txflr`).
//! * **No `IC_EMPTYFIFO_HOLD_MASTER_EN`.** `IC_DATA_CMD` has no `STOP` or
//!   `RESTART` bit (the SDK defines only `CMD`), so the master ends a
//!   transfer with a STOP once the last command has finished and the TX
//!   FIFO is empty, and the read it leaves last is NACKed. A change of
//!   direction is a repeated START with `IC_CON.IC_RESTART_EN`, as ever —
//!   which is what `i2c_recv_data`'s register-address write followed by its
//!   reads rests on.
//! * **Dynamic `IC_TAR` update**: ten-bit master addressing is `IC_TAR`
//!   bit 12 (`I2C_TAR_10BITADDR_MASTER`), and `IC_CON` bit 4 does not exist.
//! * **Standard speed only** `[?]`: the fast-mode count registers
//!   (0x1c–0x28) are reserved in `i2c.h`, so `IC_MAX_SPEED_MODE` is taken
//!   to be standard and `IC_CON.SPEED` always reads 1. The SDK computes the
//!   SS counts for whatever rate it is asked for, which is how the K210 runs
//!   at 400 kHz anyway.
//! * Neither `IC_SLV_DATA_NACK_ONLY` (0x84) nor `IC_CLR_RESTART_DET` (0xa8):
//!   both read zero, and `RESTART_DET` is not an interrupt.
//! * `IC_CON` resets to `0x63` and `IC_COMP_PARAM_1` reads `0x000707e6`
//!   (32-bit APB, standard speed, combined interrupt, DMA, encoded
//!   parameters, eight-deep FIFOs), `IC_COMP_VERSION` `0x3131342a` — the
//!   databook's encodings for this configuration; the SDK gives no values
//!   `[?]`. `IC_COMP_TYPE` is the DesignWare `0x44570140`.
//!
//! # Time
//!
//! **One tick of this device's clock domain is one cycle of `ic_clk`** —
//! the per-block I2C clock the sysctl derives from APB0 (the SDK's
//! `i2c_init` divides `sysctl_clock_get_freq(SYSCTL_CLOCK_I2C0 + n)`). An
//! SCL period is `IC_SS_SCL_HCNT + IC_FS_SPKLEN + 7 + IC_SS_SCL_LCNT + 1`
//! ticks, and each command costs its bus events' share of them.
//!
//! # Outputs
//!
//! `irq` (`IC_INTR_STAT != 0`), and the DMA requests `tx-req` (`TDMAE`, the
//! TX FIFO at or below `IC_DMA_TDLR`, no abort pending) and `rx-req`
//! (`RDMAE`, the RX FIFO above `IC_DMA_RDLR`), levels.
//!
//! # Sources
//!
//! The Kendryte K210 datasheet (memory map, interrupts 8–10); the Kendryte
//! standalone SDK (Copyright 2018 Canaan Inc., Apache-2.0),
//! `lib/drivers/include/i2c.h` for the register map and field widths and
//! `lib/drivers/i2c.c` for how firmware drives it — transcribed as facts,
//! no code reproduced; the Synopsys DW_apb_i2c databook for the
//! configuration parameters. No emulator source was consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::bus::i2c::{I2cBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::core::sync::Ordering;
use crate::core::value::{Endian, Width};
use crate::core::wire::WireSource;
use crate::dev::dw_apb_i2c::{Config, Engine};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "k210.i2c";

/// The snapshot chunk version.
const STATE_VERSION: u32 = 1;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";
/// The transmit DMA request.
pub const TX_REQ_PIN: &str = "tx-req";
/// The receive DMA request.
pub const RX_REQ_PIN: &str = "rx-req";

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x100;

/// The K210's configuration of the controller (module docs).
static K210: Config = Config {
    depth: 8,
    hold_on_empty: false,
    tar_10bit: true,
    max_speed: 1,
    // IC_CON bits 0-3 and 5-8: no IC_10BITADDR_MASTER (it is in IC_TAR),
    // no RX_FIFO_FULL_HLD_CTRL.
    con_mask: 0x1ef,
    con_reset: 0x63,
    int_mask: 0xfff,
    holes: &[0x1c, 0x20, 0x84, 0xa8],
    comp_param_1: 0x0007_07e6,
    comp_version: 0x3131_342a,
    comp_type: 0x4457_0140,
};

/// The register window, as an address space dispatches to it.
#[derive(Debug)]
struct Regs(Arc<Engine>);

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        dst.copy_from_slice(&self.0.reg_read(offset, attrs).to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.0.reg_write(offset, attrs, |_| value)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// One of the K210's I2C controllers: a DW_apb_i2c master on a named bus.
#[derive(Debug)]
pub struct I2c {
    engine: Arc<Engine>,
    region: RegionRef,
}

impl I2c {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property.
    pub fn new(props: &Props) -> Result<I2c> {
        let mut r = props.reader();
        let bus_name = r.require_str("bus")?.to_string();
        r.finish()?;
        Ok(I2c::with_bus(buses::attach(props, &bus_name)?))
    }

    /// A controller on a bus the caller already holds.
    #[must_use]
    pub fn with_bus(bus: Arc<I2cBus>) -> I2c {
        let engine = Arc::new(Engine::new(bus, &K210));
        let region = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::new(Regs(Arc::clone(&engine))),
        ));
        I2c { engine, region }
    }

    /// The bus this controller is the master of.
    #[must_use]
    pub fn bus(&self) -> &Arc<I2cBus> {
        &self.engine.bus
    }
}

/// The `k210.i2c` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 I2C0-2: the DW_apb_i2c controller rp.i2c shares, in the K210's \
              configuration (8-deep FIFOs, STOP on an empty FIFO), master of a named I2C bus",
    properties: &[PropertySpec {
        name: "bus",
        kind: ValueKind::Str,
        required: true,
        summary: "the named I2C bus this controller is the master of",
    }],
    construct: |props| Ok(Box::new(I2c::new(props)?)),
};

impl Device for I2c {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.engine.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.engine.save_state(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.engine.load_state(r)
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let which = match port {
            IRQ_PIN => 0,
            TX_REQ_PIN => 1,
            RX_REQ_PIN => 2,
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "the I2C drives `{IRQ_PIN}`, `{TX_REQ_PIN}` and `{RX_REQ_PIN}`"
                    ),
                });
            }
        };
        self.engine.set_output(which, source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | TX_REQ_PIN | RX_REQ_PIN) {
            self.engine.refresh_outputs();
        }
    }

    fn is_lazy(&self) -> bool {
        // A command ends at a tick, and the guest's poll of IC_STATUS or
        // IC_RXFLR is what has to see it end.
        true
    }

    fn quiet_between_events(&self) -> bool {
        // As rp.i2c: between events the bus is idle and the outputs are
        // re-driven unchanged.
        true
    }

    fn current_tick(&self) -> u64 {
        self.engine.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.engine.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.engine.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.engine.lazy.attach(handle);
    }
}

impl Instance for I2c {}

/// Add this module's classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this module's classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(I2c::new(props)?)))
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("bus", ValueKind::Str).required())
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(TX_REQ_PIN, PortDir::Out)
            .port(RX_REQ_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests;
