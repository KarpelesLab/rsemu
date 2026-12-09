//! The STM32U5 Neo-Chrom graphic processor (GPU2D): its register block, and
//! nothing behind it.
//!
//! RM0456 Rev 7 §45 describes the GPU2D — a licensed 2.5D graphics core
//! that "works together with an optimized software stack" — by its features,
//! its block diagram, its signals and its triggers, and **documents no
//! register**: there is no register map, no reset value and no bit in the
//! manual, and the command-list format its DMAs fetch is the software
//! stack's, not ST's to publish. What the manual does give is modelled:
//!
//! * the **4 KiB register block** at `0x4002_F000` (`GPU2D_BASE`, RM0456
//!   Table 6), a 32-bit AHB slave "for register bank access";
//! * its **two interrupt outputs**, `gpu2d_it` (`GPU2D_IRQn`, 132) and
//!   `gpu2d_sys_it` (`GPU2D_ER_IRQn` in CMSIS, 133; RM0456 Table 449 calls
//!   it the system interrupt): the `irq` and `irq-sys` pins;
//! * its **clock gate and reset**, `RCC_AHB1ENR.GPU2DEN` and
//!   `RCC_AHB1RSTR.GPU2DRST`, bit 20 (`stm32u5g9xx.h`);
//! * on a `TZEN = 1` part, its TZSC bit, `GPU2DSEC`/`GPU2DPRIV`
//!   (`SECCFGR3`/`PRIVCFGR3` bit 23), which is `st.gtzc`'s business.
//!
//! The register block is **storage**: every word reads back what was last
//! written to it and resets to zero. That is enough for firmware that
//! probes, initialises or saves and restores the block not to fault.
//!
//! **Command execution is not emulated.** Nothing written here draws a
//! pixel, fetches a command list, raises an interrupt or moves a flag
//! (`gpu2d_flag[3:0]`, GPDMA triggers 53–56, are not driven). Software that
//! submits work and waits for the GPU2D to finish it waits forever; a
//! graphics stack with a software or DMA2D fallback should be configured to
//! use it.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §45 (GPU2D), Table 6 (the address), §5 (the TZSC
//! bit); ST's CMSIS `stm32u5g9xx.h` (cmsis-device-u5 v1.4.3, Apache-2.0)
//! for `GPU2D_BASE`, `GPU2D_IRQn`, `GPU2D_ER_IRQn` and
//! `RCC_AHB1ENR_GPU2DEN`. No emulator, driver, HAL or graphics-library
//! source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.gpu2d";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The register block: 4 KiB (RM0456 Table 6).
pub const WINDOW: u64 = 0x1000;

/// `gpu2d_it`, `GPU2D_IRQn`.
pub const IRQ_PIN: &str = "irq";

/// `gpu2d_sys_it`, `GPU2D_ER_IRQn`.
pub const IRQ_SYS_PIN: &str = "irq-sys";

const WORDS: usize = (WINDOW / 4) as usize;

#[derive(Debug)]
struct Shared {
    words: Mutex<Vec<u32>>,
    irq: Mutex<Vec<WireSource>>,
    gate: ClockGate,
}

impl Shared {
    fn reset_state(&self) {
        self.words.lock().fill(0);
    }

    /// Both outputs are held low: nothing here ever completes or fails.
    fn drive_low(&self) {
        let sources = self.irq.lock().clone();
        for source in sources {
            source.set(Level::Low);
        }
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        self.reset_state();
    }
}

#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        let value = if self.shared.gate.live() {
            self.shared.words.lock()[(offset / 4) as usize % WORDS]
        } else {
            0
        };
        [*a, *b, *c, *d] = value.to_le_bytes();
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if self.shared.gate.live() {
            self.shared.words.lock()[(offset / 4) as usize % WORDS] =
                u32::from_le_bytes([*a, *b, *c, *d]);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// An STM32U5 GPU2D register block.
#[derive(Debug)]
pub struct Gpu2d {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Gpu2d {
    /// Validate `props` and build the block. It has no properties.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property.
    pub fn new(props: &Props) -> Result<Gpu2d> {
        props.reader().finish()?;
        Ok(Gpu2d::build())
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn build() -> Gpu2d {
        let shared = Arc::new(Shared {
            words: Mutex::with_rank(LockRank::DEVICE, vec![0; WORDS]),
            irq: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "gpu2d",
            WINDOW,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Gpu2d { shared, region }
    }
}

impl Device for Gpu2d {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_state();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let words = self.shared.words.lock().clone();
        for word in words {
            w.write_u32(word)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut words = vec![0u32; WORDS];
        for word in &mut words {
            *word = r.read_u32()?;
        }
        *self.shared.words.lock() = words;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN && port != IRQ_SYS_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!(
                    "a `{CLASS_NAME}` drives two pins, `{IRQ_PIN}` and `{IRQ_SYS_PIN}`"
                ),
            });
        }
        self.shared.irq.lock().push(source);
        self.shared.drive_low();
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }
}

impl Instance for Gpu2d {
    fn bind(&self, _ctx: &BindCtx<'_>) -> Result<()> {
        Ok(())
    }
}

/// The `st.gpu2d` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 Neo-Chrom GPU2D register block (RM0456 §45): storage, its interrupt \
              pins and clock gate; command execution is not emulated",
    properties: &[],
    construct: |props| Ok(Box::new(Gpu2d::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpu2d::new(props)?)))
}

/// What the validator should know about `st.gpu2d`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(IRQ_SYS_PIN, PortDir::Out);
    gate::ports(schema)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    fn ops(g: &Gpu2d) -> Arc<dyn MemOps> {
        match g.region.kind() {
            crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
            _ => panic!("an I/O region"),
        }
    }

    fn peek(g: &Gpu2d, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        ops(g).read(offset, &mut b, MemAttrs::DEBUG).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(g: &Gpu2d, offset: u64, value: u32) {
        ops(g)
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn snapshot(g: &Gpu2d) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("gpu2d", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("gpu2d", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(g, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    }

    #[test]
    fn the_register_block_is_word_storage_that_resets_to_zero() {
        let g = Gpu2d::build();
        assert_eq!(peek(&g, 0), 0);
        poke(&g, 0x10, 0xdead_beef);
        poke(&g, 0xffc, 7);
        assert_eq!(peek(&g, 0x10), 0xdead_beef);
        assert_eq!(peek(&g, 0xffc), 7);
        let mut byte = [0u8; 1];
        assert_eq!(
            ops(&g).read(0, &mut byte, MemAttrs::DEFAULT),
            Err(BusError::BadAccess),
            "word accesses only"
        );
        Device::reset(&g, ResetKind::Cold);
        assert_eq!(peek(&g, 0x10), 0);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_bytes() {
        let g = Gpu2d::build();
        poke(&g, 0x40, 0x1234_5678);
        let bytes = snapshot(&g);
        let restored = Gpu2d::build();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("gpu2d", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        assert_eq!(peek(&restored, 0x40), 0x1234_5678);
        assert_eq!(snapshot(&restored), bytes);
    }
}
